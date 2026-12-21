"""Run with blender --background --factory-startup --python-exit-code 1 --python <this file>."""
from pathlib import Path
import hashlib
import sys
import tempfile
import unittest
from unittest.mock import patch

import bpy
import numpy as np
from pxr import Gf, Usd, UsdGeom

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "src"))
sys.path.insert(0, str(HERE))
import build_fixture_blender as fixture
import usd_core_v7 as core


class BodyMappingTests(unittest.TestCase):
    def setUp(self):
        core.clear_scene()

    def empty(self, name, parent=None):
        obj = bpy.data.objects.new(name, None)
        bpy.context.scene.collection.objects.link(obj)
        obj.parent = parent
        return obj

    def test_unrelated_empty_cannot_match_either_body(self):
        hinge = self.empty("Hinge")
        self.assertEqual(core.body_object_score("/root/Base", hinge), 0)
        self.assertEqual(core.body_object_score("/root/Door", hinge), 0)
        with self.assertRaisesRegex(RuntimeError, "/root/Base"):
            core.find_body_objects(["/root/Base", "/root/Door"], [hinge])

    def test_different_paths_with_same_leaf_use_full_hierarchy(self):
        root = self.empty("root")
        left = self.empty("Left", root)
        right = self.empty("Right", root)
        left_door = self.empty("Door", left)
        right_door = self.empty("Door", right)
        objects = [root, left, right, left_door, right_door]
        mapped = core.find_body_objects(["/root/Left/Door", "/root/Right/Door"], objects)
        self.assertEqual(mapped["/root/Left/Door"], left_door)
        self.assertEqual(mapped["/root/Right/Door"], right_door)

    def test_exact_usd_path_outranks_name_and_partial_paths_do_not_match(self):
        renamed = self.empty("RenamedBody")
        renamed["usd_path"] = "/root/Door"
        misleading = self.empty("Door")
        misleading["usd_path"] = "/root/Other"
        prefix = self.empty("Unrelated")
        prefix["usd_path"] = "/root/DoorExtra"
        descendant = self.empty("Another")
        descendant["usd_path"] = "/root/Door/Mesh"
        self.assertEqual(core.body_object_score("/root/Door", prefix), 0)
        self.assertEqual(core.body_object_score("/root/Door", descendant), 0)
        mapped = core.find_body_objects(["/root/Door"], [renamed, misleading, prefix, descendant])
        self.assertEqual(mapped["/root/Door"], renamed)

    def test_equal_candidates_fail_instead_of_picking_by_name(self):
        first = self.empty("Door")
        second = self.empty("Door")
        with self.assertRaisesRegex(RuntimeError, "匹配歧义"):
            core.find_body_objects(["/root/Door"], [first, second])

    def test_two_bodies_cannot_use_the_same_object(self):
        mesh = bpy.data.meshes.new("Door")
        obj = bpy.data.objects.new("Base", mesh)
        bpy.context.scene.collection.objects.link(obj)
        with self.assertRaisesRegex(RuntimeError, "匹配冲突"):
            core.find_body_objects(["/root/Base", "/root/Door"], [obj])
        with self.assertRaisesRegex(RuntimeError, "匹配冲突"):
            core.assign_meshes_to_bodies([obj], {"/root/Base": obj, "/root/Door": obj})

    def test_legacy_import_preserves_body_frames_geometry_and_source_usd(self):
        with tempfile.TemporaryDirectory(prefix="body-mapping-test-") as temporary:
            folder = Path(temporary) / "usd"
            fixture.main(folder)
            source = folder / "model.usda"
            stage = Usd.Stage.Open(str(source))
            for name, shift, rotation in (
                ("Base", (.2, -.3, .1), -10.),
                ("Door", (1.2, .4, .2), 25.),
            ):
                body = UsdGeom.Xformable(stage.GetPrimAtPath("/root/" + name))
                body.AddTranslateOp().Set(shift)
                body.AddRotateYOp().Set(rotation)
            stage.GetRootLayer().Save()
            digest = hashlib.sha256(source.read_bytes()).digest()
            # Exercise the older importer path even on Blender versions that
            # provide a native merge_parent_xform option.
            original_kwargs = core.operator_kwargs
            def legacy_kwargs(operator, **kwargs):
                result = original_kwargs(operator, **kwargs)
                result.pop("merge_parent_xform", None)
                return result
            with patch.object(core, "operator_kwargs", side_effect=legacy_kwargs):
                objects = core.import_usd(source)
            mapped = core.find_body_objects(["/root/Base", "/root/Door"], objects)
            self.assertNotEqual(mapped["/root/Base"], mapped["/root/Door"])
            self.assertEqual(mapped["/root/Base"].name, "Base")
            self.assertEqual(mapped["/root/Door"].name, "Door")
            self.assertFalse(any(o.name.startswith("__gt_body_anchor_") for o in bpy.data.objects))
            meshes = [o for o in objects if o.type == "MESH"]
            assignment, _ = core.assign_meshes_to_bodies(meshes, mapped)
            self.assertEqual(len(assignment), 2)
            self.assertEqual(set(assignment.values()), {"/root/Base", "/root/Door"})

            cache = UsdGeom.XformCache()
            for path, obj in mapped.items():
                expected = np.asarray(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(path))).T
                np.testing.assert_allclose(np.asarray(obj.matrix_world), expected, atol=1e-6)
            expected_points = []
            for prim in stage.Traverse():
                if prim.IsA(UsdGeom.Mesh):
                    transform = cache.GetLocalToWorldTransform(prim)
                    expected_points.extend(transform.Transform(Gf.Vec3d(*p)) for p in UsdGeom.Mesh(prim).GetPointsAttr().Get())
            actual_points = np.asarray([
                obj.matrix_world @ vertex.co for obj in meshes for vertex in obj.data.vertices
            ])
            expected_points = np.asarray(expected_points)
            np.testing.assert_allclose(actual_points.min(0), expected_points.min(0), atol=1e-6)
            np.testing.assert_allclose(actual_points.max(0), expected_points.max(0), atol=1e-6)

            joint = core.read_joints(stage)[0]
            pivot, axis, _ = core.joint_frame_in_blender(joint, mapped, preferred_side="body1")
            body_matrix = cache.GetLocalToWorldTransform(stage.GetPrimAtPath("/root/Door"))
            np.testing.assert_allclose(pivot, body_matrix.Transform(Gf.Vec3d(0, -.05, .5)), atol=1e-6)
            expected_axis = np.asarray(body_matrix.TransformDir(Gf.Vec3d(0, 0, 1)))
            expected_axis /= np.linalg.norm(expected_axis)
            np.testing.assert_allclose(axis, expected_axis, atol=1e-6)
            self.assertEqual(hashlib.sha256(source.read_bytes()).digest(), digest)


if __name__ == "__main__":
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(BodyMappingTests)
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    if not result.wasSuccessful():
        raise RuntimeError("Joint body mapping regression checks failed")
