"""Regression tests for fixed-size alignment and joint motion."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np
from scipy.spatial.distance import pdist

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import gt_refine_core as core


class RigidAlignmentTests(unittest.TestCase):
    def setUp(self):
        vertices = np.array([[0., 0., 0.], [.6, 0., 0.], [0., .4, 0.], [0., 0., .1]])
        faces = np.array([[0, 1, 2], [0, 1, 3]])
        static = core.MeshArrays(vertices, faces)
        dynamic = core.MeshArrays(vertices + [.2, .3, .1], faces)
        meta = dict(joint_index=1, joint_type="p", moving_body="body1", low=0., up=.2,
                    pivot=[.2, .3, 0.], axis=[1., 0., 0.])
        # A size mismatch must remain a residual, even during joint refinement.
        real = {f"{state}_{part}": core.MeshArrays(mesh.vertices * 1.25, faces)
                for state in ("start", "end")
                for part, mesh in (("static", static), ("dynamic", dynamic))}
        self.geom = core.SceneGeometry(static, dynamic, real, meta)
        self.pose = core.RefineParams(rotation_deg=np.array([0., 0., 90.]),
                                      translation=np.array([.1, .2, .3]), q_start=.03, q_end=.15)

    def test_no_manual_size_setting(self):
        with self.assertRaises(TypeError):
            core.RefineParams(scale=1.25)
        config = self.pose.to_config(self.geom.meta)
        self.assertNotIn("scale", config)
        rotation = np.asarray(config["rigid_transform"])[:3, :3]
        np.testing.assert_allclose(rotation.T @ rotation, np.eye(3), atol=1e-12)
        self.assertAlmostEqual(np.linalg.det(rotation), 1.)

    def test_preserves_dimensions_and_slide_distance(self):
        start, end = [core.compose_state_arrays(self.geom, self.pose, state)
                      for state in ("start", "end")]
        for result in (start, end):
            for part in ("static", "dynamic"):
                source = getattr(self.geom, "source_" + part)
                np.testing.assert_allclose(pdist(result[part].vertices), pdist(source.vertices))
        delta = end["dynamic"].vertices - start["dynamic"].vertices
        np.testing.assert_allclose(delta, np.tile([0., .12, 0.], (len(delta), 1)), atol=1e-12)

    def test_joint_refinement_only_optimizes_pose_and_two_joint_values(self):
        def check_optimizer(objective, x0, *, bounds, **kwargs):
            np.testing.assert_allclose(x0, [0., 0., 90., .1, .2, .3, .03, .15])
            self.assertEqual(len(bounds), 8)
            x = np.array([1., 2., 89., .12, .23, .29, .04, .14])
            return SimpleNamespace(x=x, fun=objective(x), success=True)

        with patch("scipy.optimize.minimize", side_effect=check_optimizer):
            result = core.refine_all_params(self.geom, self.pose)
        np.testing.assert_allclose(result.rotation_deg, [1., 2., 89.])
        np.testing.assert_allclose(result.translation, [.12, .23, .29])
        np.testing.assert_allclose([result.q_start, result.q_end], [.04, .14])
        self.assertNotIn("scale", result.to_config(self.geom.meta))


if __name__ == "__main__":
    unittest.main()
