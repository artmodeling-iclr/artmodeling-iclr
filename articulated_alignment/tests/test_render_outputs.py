"""Regression checks for preview output retention and USD discovery.

Run with: python -m unittest discover -s tests -p "test_*.py"
Blender subprocesses are replaced here; smoke_portable.py covers real rendering.
"""
from pathlib import Path
from types import SimpleNamespace
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import camera_views
import gt_export_core as exporter
import gt_refine_core as core
import project_config as settings


class RenderOutputTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="articulated-output-test-")
        self.addCleanup(self.temporary.cleanup)
        self.model = SimpleNamespace(
            name="fixture", model_dir=Path(self.temporary.name) / "fixture"
        )
        self.output = self.model.model_dir / "sim"
        self.alignment = {"gt": str(self.output / "gt"), "swapped": False}
        self.manifest = {
            "states": {
                state: {"frames": [{"file_name": f"{i:04d}.png"} for i in range(100)]}
                for state in ("start", "end")
            }
        }
        self.missing_output = None
        patches = (
            patch.dict(settings.CONFIG, frames_per_state=100, render_engine="eevee"),
            patch.object(camera_views, "build_manifest", return_value=self.manifest),
            patch.object(core, "find_blender", return_value=Path(sys.executable)),
            patch.object(core, "run_capture", side_effect=self.render_candidate),
        )
        for item in patches:
            item.start()
            self.addCleanup(item.stop)

    def folders(self):
        for state in ("start", "end"):
            for channel in ("rgba", "depth"):
                yield state, channel, self.output / state / "train" / channel

    def render_candidate(self, command, *args, **kwargs):
        output = Path(command[command.index("--output") + 1])
        count = int(command[command.index("--frames") + 1])
        for state in ("start", "end"):
            for channel in ("rgba", "depth"):
                folder = output / state / "train" / channel
                folder.mkdir(parents=True)
                for i in range(count):
                    if (state, channel, i) != self.missing_output:
                        (folder / f"{i:04d}.png").write_bytes(b"new-frame")

    def seed_full_render(self):
        for state, channel, folder in self.folders():
            folder.mkdir(parents=True)
            for i in range(100):
                (folder / f"{i:04d}.png").write_bytes(
                    f"original-{state}-{channel}-{i}".encode()
                )

    def snapshot(self):
        return {
            path.relative_to(self.output): path.read_bytes()
            for path in self.output.rglob("*.png")
        }

    def test_preview_preserves_all_other_99_frames(self):
        self.seed_full_render()
        before = self.snapshot()
        result = exporter.render_refined_gt(self.model, alignment=self.alignment, frames=1)
        self.assertEqual(result, self.output)
        after = self.snapshot()
        self.assertEqual(before.keys(), after.keys())
        for path, content in before.items():
            self.assertEqual(after[path], b"new-frame" if path.name == "0000.png" else content)
        self.assertFalse((self.output / ".work").exists())
        self.assertFalse(list(self.output.rglob("*.partial")))

    def test_preview_without_previous_render_creates_only_frame_zero(self):
        exporter.render_refined_gt(self.model, alignment=self.alignment, frames=1)
        for _, _, folder in self.folders():
            self.assertEqual({p.name for p in folder.iterdir()}, {"0000.png"})

    def test_incomplete_preview_preserves_previous_output(self):
        self.seed_full_render()
        before = self.snapshot()
        self.missing_output = ("end", "depth", 0)
        with self.assertRaisesRegex(RuntimeError, "Incomplete end depth output"):
            exporter.render_refined_gt(self.model, alignment=self.alignment, frames=1)
        self.assertEqual(before, self.snapshot())
        self.assertFalse((self.output / ".work").exists())

    def test_full_render_still_replaces_channel_directories(self):
        self.seed_full_render()
        for _, _, folder in self.folders():
            (folder / "obsolete.png").write_bytes(b"obsolete")
        exporter.render_refined_gt(self.model, alignment=self.alignment)
        for _, _, folder in self.folders():
            self.assertEqual(len(list(folder.glob("*.png"))), 100)
            self.assertFalse((folder / "obsolete.png").exists())
            self.assertTrue(all(p.read_bytes() == b"new-frame" for p in folder.glob("*.png")))


class UsdDiscoveryTests(unittest.TestCase):
    def test_all_supported_usd_extensions_are_discovered(self):
        with tempfile.TemporaryDirectory(prefix="articulated-usd-test-") as tmp:
            root = Path(tmp)
            for index, extension in enumerate((".usd", ".usda", ".usdc", ".USDA")):
                model = root / f"model_{index}"
                usd = model / "usd"
                usd.mkdir(parents=True)
                (usd / ("asset" + extension)).write_text("#usda 1.0", encoding="utf-8")
                meshes = model / "real" / "meshes"
                meshes.mkdir(parents=True)
                for filename in core.REQUIRED_REAL_MESHES.values():
                    (meshes / filename).write_text("ply\n", encoding="utf-8")
            discovered = core.scan_models(root)
            self.assertEqual(len(discovered), 4)
            self.assertEqual(
                {m.usd_paths[0].suffix for m in discovered}, {".usd", ".usda", ".usdc", ".USDA"}
            )


if __name__ == "__main__":
    unittest.main()
