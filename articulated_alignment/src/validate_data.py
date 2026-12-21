"""Validate the USD, real meshes, and camera calibration inputs."""
import json
from pathlib import Path

import numpy as np


def check_model(model: Path, count: int = 100):
    errors = []
    usd = model / "usd"
    if not usd.is_dir() or not any(p.suffix.lower() in (".usd", ".usdc", ".usda") for p in usd.iterdir()):
        errors.append("usd/: missing top-level main USD file")
    for state in ("start", "end"):
        for suffix in ("0", "1", "-1"):
            mesh = model / "real" / "meshes" / f"{state}_{suffix}.ply"
            if not mesh.is_file():
                errors.append(f"missing {mesh.relative_to(model)}")
            else:
                with mesh.open("rb") as stream:
                    if stream.readline().strip() != b"ply":
                        errors.append(f"invalid PLY header: {mesh.relative_to(model)}")
        path = model / "real" / f"transforms_train_{state}.json"
        try:
            data = json.loads(path.read_text(encoding="utf-8-sig"))
            frames = data["frames"]
            if len(frames) != count:
                errors.append(f"{path.name}: expected {count} camera poses, got {len(frames)}")
            for index, frame in enumerate(frames):
                pose = np.asarray(frame["transform_matrix"], dtype=float)
                if (pose.shape != (4, 4) or not np.isfinite(pose).all()
                        or not np.allclose(pose[3], [0, 0, 0, 1], atol=1e-6)
                        or not np.allclose(pose[:3, :3].T @ pose[:3, :3], np.eye(3), atol=1e-3)
                        or np.linalg.det(pose[:3, :3]) <= 0):
                    raise ValueError(f"frame {index}: invalid rigid camera-to-world transform")
                layers = (data, frame, frame.get("camera", {}))
                def find(*keys):
                    for layer in layers:
                        for key in keys:
                            if key in layer:
                                return layer[key]
                    return None
                w, h = find("w", "width"), find("h", "height")
                fx, fy = find("fl_x", "fx"), find("fl_y", "fy")
                angle_x = find("camera_angle_x")
                if not w or not h:
                    raise ValueError(f"frame {index}: camera JSON must include w and h")
                if fx is None and angle_x is None:
                    raise ValueError(f"frame {index}: provide fl_x/fx or camera_angle_x")
                if fx is not None and float(fx) <= 0 or fy is not None and float(fy) <= 0:
                    raise ValueError(f"frame {index}: focal lengths must be positive")
        except (OSError, ValueError, KeyError, TypeError) as exc:
            errors.append(f"{state}: {exc}")
    return errors


def check_root(root, model_name=None, count=100):
    root = Path(root).resolve()
    if model_name:
        model = (root / model_name).resolve()
        if not model.is_relative_to(root):
            raise ValueError("Model name must stay inside data_root")
        models = [model]
    else:
        models = [p for p in sorted(root.iterdir()) if p.is_dir()] if root.is_dir() else []
    if not models:
        print("No model directories found under data_root")
        return False
    success = True
    for model in models:
        errors = check_model(model, count)
        print(f"{model.name}: " + ("OK" if not errors else "INVALID"))
        for error in errors:
            print("  " + error)
        success = success and not errors
    return success
