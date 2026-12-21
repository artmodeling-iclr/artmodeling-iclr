"""Blender regression checks for solid, textured, recovered and mixed materials."""
from pathlib import Path
import json
import sys
import tempfile
from types import SimpleNamespace
import unittest

import bpy
import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import usd_core_v7 as core
import usd_finalize_v7 as finalizer
import isaac_texture_export_v10_2 as materials


def make_asset(folder, mixed=False):
    folder.mkdir(parents=True)
    stage = Usd.Stage.CreateNew(str(folder / "model.usda"))
    UsdGeom.SetStageUpAxis(stage, "Z")
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    root = UsdGeom.Xform.Define(stage, "/root")
    stage.SetDefaultPrim(root.GetPrim())
    def material(name, color, image=False):
        mat = UsdShade.Material.Define(stage, "/root/Materials/" + name)
        shader = UsdShade.Shader.Define(stage, mat.GetPath().AppendChild("Shader"))
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(color)
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(.5)
        shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(.09)
        shader.CreateInput("ior", Sdf.ValueTypeNames.Float).Set(1.)
        # Unrelated coat roughness must never overwrite the native base shader.
        shader.CreateInput("clearcoatRoughness", Sdf.ValueTypeNames.Float).Set(.05)
        mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        if image:
            png = bpy.data.images.new(name + "_fixture", width=2, height=2, alpha=False)
            png.pixels = [*color, 1.] * 4
            png.filepath_raw = str(folder / (name + ".png"))
            png.file_format = "PNG"
            png.save()
            bpy.data.images.remove(png)
            uv = UsdShade.Shader.Define(stage, mat.GetPath().AppendChild("UV"))
            uv.CreateIdAttr("UsdPrimvarReader_float2")
            uv.CreateInput("varname", Sdf.ValueTypeNames.Token).Set("st")
            uv.CreateOutput("result", Sdf.ValueTypeNames.Float2)
            tex = UsdShade.Shader.Define(stage, mat.GetPath().AppendChild("Texture"))
            tex.CreateIdAttr("UsdUVTexture")
            tex.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(name + ".png"))
            tex.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(uv.ConnectableAPI(), "result")
            tex.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
            shader.GetInput("diffuseColor").ConnectToSource(tex.ConnectableAPI(), "rgb")
        return mat
    solid = material("Solid", (.13286172, .19471949, .12467189))
    label = material("Label", (.2, .4, .8), True) if mixed else None
    recovered = material("Recovered", (.8, .2, .1), True) if mixed else None
    for name in ("Base", "Door"):
        body = UsdGeom.Xform.Define(stage, "/root/" + name)
        UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
        mesh = UsdGeom.Mesh.Define(stage, body.GetPath().AppendChild("Mesh"))
        mesh.CreatePointsAttr([Gf.Vec3f(*p) for p in
                              [(-1,-1,-1),(1,-1,-1),(1,1,-1),(-1,1,-1),(-1,-1,1),(1,-1,1),(1,1,1),(-1,1,1)]])
        mesh.CreateFaceVertexCountsAttr([4] * 6)
        mesh.CreateFaceVertexIndicesAttr([0,1,2,3,4,7,6,5,0,4,5,1,1,5,6,2,2,6,7,3,4,0,3,7])
        mesh.CreateSubdivisionSchemeAttr("none")
        UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray,
                                              UsdGeom.Tokens.faceVarying).Set([(0,0),(1,0),(1,1),(0,1)] * 6)
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(solid)
        if mixed and name == "Base":
            for subset_name, indices, mat in (("SolidFaces", [0,1], solid), ("LabelFaces", [2,3], label), ("RecoveredFaces", [4,5], recovered)):
                subset = UsdGeom.Subset.Define(stage, mesh.GetPath().AppendChild(subset_name))
                subset.CreateElementTypeAttr("face")
                subset.CreateFamilyNameAttr("materialBind")
                subset.CreateIndicesAttr(indices)
                UsdShade.MaterialBindingAPI.Apply(subset.GetPrim()).Bind(mat)
    joint = UsdPhysics.RevoluteJoint.Define(stage, "/root/Hinge")
    joint.CreateBody0Rel().SetTargets(["/root/Base"])
    joint.CreateBody1Rel().SetTargets(["/root/Door"])
    joint.CreateAxisAttr("Z")
    joint.CreateLowerLimitAttr(0.)
    joint.CreateUpperLimitAttr(55.)
    stage.GetRootLayer().Save()
    return folder / "model.usda"


def signature(mat):
    def value(socket):
        raw = getattr(socket, "default_value", None)
        try:
            return tuple(raw)
        except TypeError:
            return raw
    return {
        "name": mat.name, "nodes": [(n.name, n.type, [(s.name, value(s)) for s in n.inputs])
                                     for n in mat.node_tree.nodes],
        "links": [(l.from_node.name, l.from_socket.name, l.to_node.name, l.to_socket.name)
                  for l in mat.node_tree.links],
    }


class MaterialTests(unittest.TestCase):
    def setUp(self):
        core.clear_scene()
        # Avoid reusing cached Blender materials/images from another test.
        for collection in (bpy.data.materials, bpy.data.images):
            for item in list(collection):
                collection.remove(item, do_unlink=True)
        self.temp = tempfile.TemporaryDirectory(prefix="material-regression-")
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.args = SimpleNamespace(**{
            "texture_map": None, "texture_search_root": [], "allow_missing_textures": False,
            "mdl_textures": "auto", "uv_fallback": "auto", "generated_uv_tiling": 1.,
            "force_smart_uv": False, "smart_uv_angle_limit": 66.,
            "smart_uv_island_margin": .02, "smart_uv_area_weight": 0.,
        })

    def load(self, mixed=False):
        self.usd = make_asset(self.root / "usd", mixed)
        self.objects = core.import_usd(self.usd)
        self.meshes = [o for o in self.objects if o.type == "MESH"]

    def context(self):
        return finalizer.build_texture_context(self.usd, self.root / "gt", self.args, self.objects, self.meshes)

    def test_constant_color_keeps_original_shader_and_parameters(self):
        self.load()
        solid = next(s.material for o in self.meshes for s in o.material_slots)
        before = signature(solid)
        self.context()
        self.assertEqual(signature(solid), before)
        self.assertEqual(materials.inspect_material_texture_state(solid)["classification"], "base_color")
        self.assertFalse(list((self.root / "gt").rglob("*.png")))
        self.assertFalse((self.root / "gt/generated_material_textures").exists())

    def test_unsupported_constant_material_recovers_without_images_or_new_uv(self):
        self.load()
        for obj in self.meshes:
            for slot in obj.material_slots:
                slot.material.use_nodes = False
        before_uv = [tuple(item.uv) for item in self.meshes[0].data.uv_layers[0].data]
        self.context()
        restored = self.meshes[0].material_slots[0].material
        shader = next(n for n in restored.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
        np.testing.assert_allclose(shader.inputs["Base Color"].default_value[:3], (.13286172, .19471949, .12467189), atol=1e-6)
        self.assertAlmostEqual(shader.inputs["Roughness"].default_value, .5, places=6)
        self.assertFalse(any(n.type == "TEX_IMAGE" for n in restored.node_tree.nodes))
        self.assertEqual(before_uv, [tuple(item.uv) for item in self.meshes[0].data.uv_layers[0].data])
        self.assertFalse(list((self.root / "gt").rglob("*.png")))

    def test_mixed_mesh_repairs_one_slot_preserves_colors_mapping_faces_and_native_scene(self):
        self.load(True)
        base = next(o for o in self.meshes if o.parent.name == "Base")
        originals = [slot.material for slot in base.material_slots]
        label = next(m for m in originals if m.name == "Label")
        solid = next(m for m in originals if m.name == "Solid")
        missing = next(m for m in originals if m.name == "Recovered")
        missing.use_nodes = False  # Simulate a Blender importer without this shader.
        tex = next(n for n in label.node_tree.nodes if n.type == "TEX_IMAGE")
        mapping = label.node_tree.nodes.new("ShaderNodeMapping")
        mapping.inputs["Scale"].default_value = (3.571, 2.778, 1.)
        old_link = tex.inputs["Vector"].links[0]
        label.node_tree.links.new(old_link.from_socket, mapping.inputs["Vector"])
        label.node_tree.links.remove(old_link)
        label.node_tree.links.new(mapping.outputs["Vector"], tex.inputs["Vector"])
        # Retain an unused empty slot between the actual face materials.
        old_indices = [p.material_index for p in base.data.polygons]
        base.data.materials.clear()
        base.data.materials.append(None)
        for mat in originals:
            base.data.materials.append(mat)
        for polygon, index in zip(base.data.polygons, old_indices):
            polygon.material_index = index + 1
        face_indices = [p.material_index for p in base.data.polygons]
        solid_before, label_before = signature(solid), signature(label)
        uv_before = [tuple(item.uv) for item in base.data.uv_layers[0].data]
        self.assertIsNone(materials.material_base_color_texture_path(solid))
        texture_index, bindings, profiles = self.context()
        self.assertEqual(signature(solid), solid_before)
        self.assertEqual(signature(label), label_before)
        self.assertEqual(face_indices, [p.material_index for p in base.data.polygons])
        self.assertEqual(uv_before, [tuple(item.uv) for item in base.data.uv_layers[0].data])
        self.assertIsNone(base.material_slots[0].material)
        restored = base.material_slots[originals.index(missing) + 1].material
        self.assertIn("Recovered", bindings[restored.name].name)
        self.assertTrue(bindings[restored.name].is_file())
        self.assertEqual(materials.inspect_object_texture_state(base)["classification"], "mixed")
        finalizer.export_state_files_textured(self.root / "gt", "start", self.meshes, {base},
                                             np.eye(4), np.eye(4), False, True,
                                             texture_index, bindings, profiles)
        bpy.ops.wm.open_mainfile(filepath=str(self.root / "gt/start/start_scene.blend"))
        self.assertEqual(signature(bpy.data.materials[solid_before["name"]]), solid_before)
        self.assertEqual(signature(bpy.data.materials[label_before["name"]]), label_before)
        baked = next(o for o in bpy.data.objects if o.type == "MESH" and not o.hide_render and len(o.material_slots) == 4)
        self.assertIsNone(baked.material_slots[0].material)
        self.assertEqual(face_indices, [p.material_index for p in baked.data.polygons])

    def test_missing_declared_image_fails_without_recoloring_valid_slots(self):
        self.load(True)
        material = next(m for m in bpy.data.materials if m.name == "Recovered")
        tex = next(n for n in material.node_tree.nodes if n.type == "TEX_IMAGE")
        tex.image = None
        (self.root / "usd/Recovered.png").unlink()
        solid = bpy.data.materials["Solid"]
        before = signature(solid)
        with self.assertRaisesRegex(RuntimeError, "Missing declared texture"):
            self.context()
        self.assertEqual(signature(solid), before)

    def mdl_asset(self, albedo=True):
        self.usd = make_asset(self.root / "usd")
        folder = self.usd.parent
        names = ("Metal_BaseColor", "Metal_ORM", "Metal_Normal")
        for name, color in zip(names, ((.9,.9,.9), (1.,.2,1.), (.5,.5,1.))):
            image = bpy.data.images.new(name, width=2, height=2, alpha=False)
            image.pixels = [*color, 1.] * 4
            image.file_format = "PNG"
            image.filepath_raw = str(folder / (name + ".png"))
            image.save()
            bpy.data.images.remove(image)
        text = '''mdl 1.4;
using ::OmniPBR import OmniPBR;
export material Metal(*) = OmniPBR(
    diffuse_color_constant: color(0.5f),
    diffuse_tint: color(1.f, 1.f, 1.f),
    diffuse_texture: texture_2d("./Metal_BaseColor.png", ::tex::gamma_srgb),
    reflection_roughness_constant: 0.f,
    reflection_roughness_texture_influence: 1.f,
    metallic_constant: 0.f,
    metallic_texture_influence: 1.f,
    enable_ORM_texture: true,
    ORM_texture: texture_2d("./Metal_ORM.png", ::tex::gamma_linear),
    normalmap_texture: texture_2d("./Metal_Normal.png", ::tex::gamma_linear),
    bump_factor: 1.f);
// diffuse_tint: color(1.f, 0.f, 1.f)
/* normalmap_texture: texture_2d("./Inactive_Normal.png") */
'''
        if not albedo:
            text = text.replace('diffuse_texture: texture_2d("./Metal_BaseColor.png", ::tex::gamma_srgb),', '')
        (folder / "Metal.mdl").write_text(text, encoding="utf-8")
        stage = Usd.Stage.Open(str(self.usd))
        mat = UsdShade.Material.Define(stage, "/root/Materials/Metal")
        shader = UsdShade.Shader.Define(stage, mat.GetPath().AppendChild("Shader"))
        shader.SetSourceAsset(Sdf.AssetPath("Metal.mdl"), "mdl")
        shader.SetSourceAssetSubIdentifier("Metal", "mdl")
        shader.CreateOutput("out", Sdf.ValueTypeNames.Token)
        shader.CreateInput("diffuse_tint", Sdf.ValueTypeNames.Color3f).Set((.9,.8,.7))
        shader.CreateInput("reflection_roughness_constant", Sdf.ValueTypeNames.Float).Set(.45)
        shader.CreateInput("reflection_roughness_texture_influence", Sdf.ValueTypeNames.Float).Set(.4)
        mat.CreateSurfaceOutput("mdl").ConnectToSource(shader.ConnectableAPI(), "out")
        UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath("/root/Base/Mesh")).Bind(mat)
        stage.GetRootLayer().Save()
        self.objects = core.import_usd(self.usd)
        self.meshes = [o for o in self.objects if o.type == "MESH"]
        return next(o for o in self.meshes if o.parent.name == "Base")

    def test_mdl_roles_do_not_use_orm_or_normals_as_base_color(self):
        base = self.mdl_asset()
        self.assertEqual(materials.inspect_object_texture_state(base)["classification"], "missing")
        solid_before = signature(bpy.data.materials["Solid"])
        self.context()
        mat = base.material_slots[0].material
        bsdf = next(n for n in mat.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
        color_images = [n.image.name for n in materials._upstream_nodes_from_socket(bsdf.inputs["Base Color"])
                        if n.type == "TEX_IMAGE"]
        self.assertEqual(len(color_images), 1)
        self.assertIn("BaseColor", color_images[0])
        self.assertEqual(len(materials.inspect_material_texture_state(mat)["textures"]), 1)
        for node in mat.node_tree.nodes:
            if node.type == "TEX_IMAGE" and ("ORM" in node.image.name or "Normal" in node.image.name):
                self.assertEqual(node.image.colorspace_settings.name, "Non-Color")
        roughness = bsdf.inputs["Roughness"].links[0].from_node
        self.assertEqual(roughness.operation, "MULTIPLY_ADD")
        self.assertAlmostEqual(roughness.inputs[1].default_value, .4, places=6)
        self.assertAlmostEqual(roughness.inputs[2].default_value, .27, places=6)
        self.assertEqual(bsdf.inputs["Metallic"].links[0].from_socket.name, "Blue")
        self.assertEqual(bsdf.inputs["Normal"].links[0].from_node.type, "NORMAL_MAP")
        tint = bsdf.inputs["Base Color"].links[0].from_node
        np.testing.assert_allclose(tint.inputs[2].default_value[:3], (.9,.8,.7), atol=1e-6)
        self.assertEqual(signature(bpy.data.materials["Solid"]), solid_before)
        profile = materials.extract_mdl_parameter_profile(self.usd.parent / "Metal.mdl")
        self.assertEqual(profile["base_color"], (.5,.5,.5))
        self.assertTrue(profile["pbr_inputs"]["enable_ORM_texture"])
        self.assertNotIn("Inactive_Normal.png", materials.extract_mdl_image_references(self.usd.parent / "Metal.mdl"))

    def test_orm_only_mdl_keeps_constant_base_color(self):
        base = self.mdl_asset(albedo=False)
        self.context()
        mat = base.material_slots[0].material
        bsdf = next(n for n in mat.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
        self.assertFalse(bsdf.inputs["Base Color"].is_linked)
        np.testing.assert_allclose(bsdf.inputs["Base Color"].default_value[:3], (.45,.4,.35), atol=1e-6)
        self.assertTrue(bsdf.inputs["Metallic"].is_linked)
        self.assertTrue(bsdf.inputs["Normal"].is_linked)


if __name__ == "__main__":
    result = unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(MaterialTests))
    if not result.wasSuccessful():
        raise RuntimeError("Material regression checks failed")
