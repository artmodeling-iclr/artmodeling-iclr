#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Manual-refine GT renderer.

Uses the final saved GT OBJ files and canonical real-camera transforms.  It never
changes GT alignment, never creates random cameras, and never uses TRACK_TO.

The color output follows the user's reference blender_cam.py style: transparent
RGBA foreground render plus alpha-masked depth.  Resolution is still fixed by the
caller, and PNG channel depth remains 8 bit.
"""
from __future__ import annotations

import argparse
import json
import math
import shutil
from pathlib import Path
from typing import Any

import bpy
from mathutils import Matrix
import numpy as np

DEPTH_SCALE_MM = 1000.0
DEPTH_MAX_MM = 65535.0


def log(msg: str) -> None:
    print(f"[blender_cam_manual_v8] {msg}", flush=True)


def parse_args() -> argparse.Namespace:
    argv = __import__("sys").argv
    raw = argv[argv.index("--") + 1:] if "--" in argv else []
    p = argparse.ArgumentParser()
    p.add_argument('--gt',type=Path,required=True)
    p.add_argument('--manifest',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--frames',type=int,required=True)
    p.add_argument("--engine", choices=("eevee", "cycles"), default="eevee")
    p.add_argument("--samples", type=int, default=64)
    return p.parse_args(raw)


def delete_render_objects() -> None:
    for obj in list(bpy.data.objects):
        if obj.type in {"MESH", "CURVE", "SURFACE", "META", "FONT"}:
            bpy.data.objects.remove(obj, do_unlink=True)


def import_obj(path: Path) -> None:
    before = {o.as_pointer() for o in bpy.data.objects}
    if hasattr(bpy.ops.wm, "obj_import"):
        result = bpy.ops.wm.obj_import(
            filepath=str(path),
            forward_axis="Y",
            up_axis="Z",
        )
    elif hasattr(bpy.ops.import_scene, "obj"):
        result = bpy.ops.import_scene.obj(
            filepath=str(path),
            axis_forward="Y",
            axis_up="Z",
        )
    else:
        raise RuntimeError("当前 Blender 没有 OBJ import operator")
    if "FINISHED" not in result:
        raise RuntimeError(f"OBJ 导入失败: {path}")
    if not any(o.type == "MESH" and o.as_pointer() not in before for o in bpy.data.objects):
        raise RuntimeError(f"OBJ 没有 mesh: {path}")


def ensure_camera() -> bpy.types.Object:
    cam = next((o for o in bpy.data.objects if o.type == "CAMERA"), None)
    if cam is None:
        data = bpy.data.cameras.new("Camera")
        cam = bpy.data.objects.new("Camera", data)
        bpy.context.scene.collection.objects.link(cam)
    for c in list(cam.constraints):
        cam.constraints.remove(c)
    bpy.context.scene.camera = cam
    return cam


def add_lighting() -> None:
    for obj in list(bpy.data.objects):
        if obj.type == "LIGHT":
            bpy.data.objects.remove(obj, do_unlink=True)
    for i, loc in enumerate(((8, 0, 0), (-8, 0, 0), (0, 8, 0), (0, -8, 0), (0, 0, 8), (0, 0, -8))):
        ld = bpy.data.lights.new(f"Manual_Light_{i}", "POINT")
        ld.energy = 1000.0
        ld.use_shadow = False
        lo = bpy.data.objects.new(f"Manual_Light_{i}", ld)
        lo.location = loc
        bpy.context.scene.collection.objects.link(lo)


def configure_engine(engine: str, samples: int) -> None:
    scene = bpy.context.scene
    if engine == "cycles":
        scene.render.engine = "CYCLES"
        if hasattr(scene, "cycles"):
            scene.cycles.samples = max(1, int(samples))
    elif engine == "workbench":
        scene.render.engine = "BLENDER_WORKBENCH"
        if hasattr(scene.display, "render_aa"):
            scene.display.render_aa = "FXAA"
        if hasattr(scene.display, "shading"):
            scene.display.shading.light = "STUDIO"
            scene.display.shading.color_type = "TEXTURE"
    else:
        try:
            scene.render.engine = "BLENDER_EEVEE_NEXT"
        except Exception:
            scene.render.engine = "BLENDER_EEVEE"
        eevee = getattr(scene, "eevee", None)
        if eevee is not None:
            for attr in ("use_ssr", "use_ssr_refraction", "use_soft_shadows"):
                if hasattr(eevee, attr):
                    try:
                        setattr(eevee, attr, True)
                    except Exception:
                        pass


def configure_intrinsics(camera: bpy.types.Object, data: dict[str, Any], w: int, h: int) -> None:
    scene = bpy.context.scene
    scene.render.resolution_x = int(w)
    scene.render.resolution_y = int(h)
    scene.render.resolution_percentage = 100
    cd = camera.data
    cd.type = "PERSP"
    cd.sensor_fit = "HORIZONTAL"
    cd.sensor_width = 36.0
    fx, fy = float(data["fx"]), float(data["fy"])
    scene.render.pixel_aspect_x = max(1.,fy/fx)
    scene.render.pixel_aspect_y = max(1.,fx/fy)
    cd.lens = fx*cd.sensor_width/w
    cd.shift_x = (w/2-float(data["cx"]))/w
    cd.shift_y = (float(data["cy"])-h/2)*(fx/fy)/w
    cd.clip_start = 1.e-5
    cd.clip_end = 1.e6


def setup_depth(depth_dir: Path) -> None:
    scene = bpy.context.scene
    bpy.context.view_layer.use_pass_z = True
    scene.use_nodes = True
    if hasattr(scene.render, "use_compositing"):
        scene.render.use_compositing = True
    tree = scene.node_tree
    tree.nodes.clear()
    nodes = tree.nodes
    links = tree.links
    rl = nodes.new("CompositorNodeRLayers")
    comp = nodes.new("CompositorNodeComposite")
    links.new(rl.outputs["Image"], comp.inputs["Image"])
    mul = nodes.new("CompositorNodeMath")
    mul.operation = "MULTIPLY"
    mul.inputs[1].default_value = DEPTH_SCALE_MM
    links.new(rl.outputs["Depth"], mul.inputs[0])
    mn = nodes.new("CompositorNodeMath")
    mn.operation = "MINIMUM"
    mn.inputs[1].default_value = DEPTH_MAX_MM
    links.new(mul.outputs[0], mn.inputs[0])
    mx = nodes.new("CompositorNodeMath")
    mx.operation = "MAXIMUM"
    mx.inputs[1].default_value = 0.0
    links.new(mn.outputs[0], mx.inputs[0])
    div = nodes.new("CompositorNodeMath")
    div.operation = "DIVIDE"
    div.inputs[1].default_value = DEPTH_MAX_MM
    links.new(mx.outputs[0], div.inputs[0])
    mask = nodes.new("CompositorNodeMath")
    mask.operation = "GREATER_THAN"
    mask.inputs[1].default_value = 0.5
    links.new(rl.outputs["Alpha"], mask.inputs[0])
    prod = nodes.new("CompositorNodeMath")
    prod.operation = "MULTIPLY"
    links.new(div.outputs[0], prod.inputs[0])
    links.new(mask.outputs[0], prod.inputs[1])
    out = nodes.new("CompositorNodeOutputFile")
    depth_dir.mkdir(parents=True, exist_ok=True)
    out.base_path = str(depth_dir)
    out.file_slots[0].path = ""
    out.format.file_format = "PNG"
    out.format.color_mode = "BW"
    try:
        out.format.color_depth = "16"
    except Exception:
        pass
    links.new(prod.outputs[0], out.inputs[0])


def parse_mtl_file(mtl_path: Path) -> dict[str, dict[str, Any]]:
    materials: dict[str, dict[str, Any]] = {}
    current: str | None = None
    if not mtl_path.is_file():
        return materials
    for line in mtl_path.read_text(encoding="utf-8", errors="ignore").splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        parts = line.split()
        if not parts:
            continue
        if parts[0] == "newmtl" and len(parts) > 1:
            current = " ".join(parts[1:])
            materials[current] = {"diffuse_texture": None, "kd": [0.8, 0.8, 0.8]}
        elif current and parts[0] == "Kd" and len(parts) >= 4:
            try:
                materials[current]["kd"] = [float(parts[1]), float(parts[2]), float(parts[3])]
            except ValueError:
                pass
        elif current and parts[0] == "map_Kd" and len(parts) > 1:
            vals = parts[1:]
            while vals and vals[0].startswith("-"):
                vals = vals[1:]
                while vals and not vals[0].startswith("-") and len(vals) > 1:
                    vals = vals[1:]
            materials[current]["diffuse_texture"] = " ".join(vals) if vals else " ".join(parts[1:])
    return materials


def resolve_mtl_path(obj_path: Path) -> Path | None:
    try:
        for line in obj_path.read_text(encoding="utf-8", errors="ignore").splitlines():
            line = line.strip()
            if line.startswith("mtllib "):
                ref = line.split(None, 1)[1].strip()
                p = (obj_path.parent / ref).resolve()
                if p.is_file():
                    return p
                p = obj_path.parent / Path(ref).name
                if p.is_file():
                    return p
                break
    except Exception:
        pass
    fallback = obj_path.with_suffix(".mtl")
    return fallback if fallback.is_file() else None


def resolve_texture_path(texture_ref: str, mtl_dir: Path) -> Path | None:
    raw = texture_ref.strip().strip('"')
    if not raw:
        return None
    p = Path(raw)
    if p.is_absolute() and p.is_file():
        return p
    q = (mtl_dir / raw).resolve()
    if q.is_file():
        return q
    return None


def material_has_valid_base_color_image(material) -> bool:
    """True when the current Principled Base Color is driven by a readable image."""
    if material is None or not material.use_nodes or material.node_tree is None:
        return False
    nodes = material.node_tree.nodes
    links = material.node_tree.links
    bsdf = next((node for node in nodes if node.type == "BSDF_PRINCIPLED"), None)
    if bsdf is None:
        return False
    socket = bsdf.inputs.get("Base Color")
    if socket is None:
        return False
    for link in links:
        if link.to_socket != socket:
            continue
        source = link.from_node
        if source is None or source.type != "TEX_IMAGE" or source.image is None:
            continue
        image = source.image
        try:
            image_path = Path(bpy.path.abspath(image.filepath))
            if image_path.is_file() and image.size[0] > 0 and image.size[1] > 0:
                return True
        except Exception:
            continue
    return False


def repair_loaded_materials_from_mtl(obj_path: Path) -> None:
    mtl_path = resolve_mtl_path(obj_path)
    if mtl_path is None:
        log(f"MTL not found for texture repair: {obj_path}")
        return
    materials = parse_mtl_file(mtl_path)
    if not materials:
        return
    for mat in bpy.data.materials:
        data = materials.get(mat.name)
        if data is None:
            continue
        mat.use_nodes = True
        # OBJ import may already have restored a valid MTL texture. Never replace
        # that working image with a flat Kd value or stack duplicate image nodes.
        if material_has_valid_base_color_image(mat):
            log(f"existing OBJ/MTL texture preserved: {mat.name}")
            continue
        nodes = mat.node_tree.nodes
        links = mat.node_tree.links
        bsdf = next((n for n in nodes if n.type == "BSDF_PRINCIPLED"), None)
        if bsdf is None:
            bsdf = nodes.new(type="ShaderNodeBsdfPrincipled")
        kd = data.get("kd") or [0.8, 0.8, 0.8]
        if "Base Color" in bsdf.inputs:
            bsdf.inputs["Base Color"].default_value = (float(kd[0]), float(kd[1]), float(kd[2]), 1.0)
        tex_ref = data.get("diffuse_texture")
        tex_path = resolve_texture_path(str(tex_ref), mtl_path.parent) if tex_ref else None
        if tex_path is None:
            continue
        try:
            image = bpy.data.images.load(str(tex_path), check_existing=True)
            image.colorspace_settings.name = "sRGB"
            tex = nodes.new(type="ShaderNodeTexImage")
            tex.image = image
            if hasattr(tex, "interpolation"):
                tex.interpolation = "Linear"
            base_socket = bsdf.inputs["Base Color"]
            for old_link in list(base_socket.links):
                links.remove(old_link)
            links.new(tex.outputs["Color"], base_socket)
            if image.channels == 4 and bsdf.inputs.get("Alpha") is not None:
                alpha_socket = bsdf.inputs["Alpha"]
                for old_link in list(alpha_socket.links):
                    links.remove(old_link)
                links.new(tex.outputs["Alpha"], alpha_socket)
            if hasattr(mat, "surface_render_method"):
                mat.surface_render_method = "DITHERED"
            elif hasattr(mat, "blend_method"):
                mat.blend_method = "HASHED" if image.channels == 4 else "OPAQUE"
            mat.use_backface_culling = False
            log(f"texture loaded: {tex_path}")
        except Exception as exc:
            log(f"texture load failed {tex_path}: {exc}")


def import_world(obj_path, state):
    delete_render_objects()
    for collection in (bpy.data.meshes,bpy.data.materials):
        for value in list(collection):
            if value.users==0:
                collection.remove(value)
    before={obj.as_pointer() for obj in bpy.data.objects}
    import_obj(obj_path)
    transform=Matrix(state['obj_to_world']).to_4x4()
    from mathutils import Vector
    objects=[obj for obj in bpy.data.objects if obj.type=='MESH' and obj.as_pointer() not in before]
    for obj in objects:
        obj.matrix_world=transform@obj.matrix_world
    bpy.context.view_layer.update()
    points=np.asarray([tuple(obj.matrix_world@Vector(p)) for obj in objects for p in obj.bound_box])
    if not np.allclose(np.stack((points.min(0),points.max(0))),state['bounds'],atol=state['tolerance'],rtol=0):
        raise ValueError('Imported Blender geometry does not match saved PLY world coordinates')
    repair_loaded_materials_from_mtl(obj_path)


def place_camera(camera, frame):
    from bpy_extras.object_utils import world_to_camera_view
    from mathutils import Vector
    c=frame['camera']; w,h=c['w'],c['h']
    configure_intrinsics(camera,c,w,h)
    camera.matrix_world=Matrix(frame['transform_matrix'])
    bpy.context.view_layer.update()
    for x,y,z in ((0,0,-1),(.21,.13,-1),(-.12,.23,-2)):
        uv=world_to_camera_view(bpy.context.scene,camera,camera.matrix_world@Vector((x,y,z)))
        expected=(c['fx']*x/-z+c['cx'],-c['fy']*y/-z+c['cy'])
        if not np.allclose((uv.x*w,(1-uv.y)*h),expected,atol=.05,rtol=0):
            raise ValueError(f'Blender intrinsic projection mismatch: {frame["file_name"]}')


def main():
    args = parse_args()
    data = json.loads(args.manifest.read_text(encoding="utf-8"))
    args.output.mkdir(parents=True, exist_ok=True)

    for name in ("start", "end"):
        state = data["states"][name]
        scene_file = args.gt / name / f"{name}_scene.blend"
        if scene_file.is_file():
            # Preferred path: render the native Blender scene saved from the USD
            # import/export stage. This preserves USD material node graphs and
            # avoids lossy OBJ/MTL material conversion.
            log(f"{name}: loading native USD-derived Blender scene: {scene_file}")
            bpy.ops.wm.open_mainfile(filepath=str(scene_file))
            camera = ensure_camera()
            configure_engine(args.engine, args.samples)
            add_lighting()
        else:
            # Backward-compatible fallback for older datasets without a saved
            # native scene. This path uses OBJ/MTL and may not preserve complex USD
            # materials; new exports always create *_scene.blend.
            log(f"{name}: native scene not found; falling back to OBJ/MTL import")
            camera = ensure_camera()
            configure_engine(args.engine, args.samples)
            add_lighting()
            import_world(args.gt / name / f"{name}.obj", state)

        scene = bpy.context.scene
        scene.render.image_settings.file_format = "PNG"
        scene.render.image_settings.color_mode = "RGBA"
        scene.render.image_settings.color_depth = "8"
        scene.render.film_transparent = True

        rgba = args.output / name / "train" / "rgba"
        depth = rgba.parent / "depth"
        rgba.mkdir(parents=True, exist_ok=True)
        setup_depth(depth)
        node = next(n for n in scene.node_tree.nodes if n.type == "OUTPUT_FILE")
        node.file_slots[0].path = "_frame_"

        for i, frame in enumerate(state["frames"][:args.frames]):
            scene.frame_set(i)
            place_camera(camera, frame)
            scene.render.filepath = str(rgba / frame["file_name"])
            bpy.ops.render.render(write_still=True)
            depth_tmp = depth / f"_frame_{i:04d}.png"
            if depth_tmp.exists():
                depth_tmp.replace(depth / frame["file_name"])
            log(f"{name} {i+1}/{args.frames}: {frame['file_name']}")


if __name__=='__main__':
    main()
