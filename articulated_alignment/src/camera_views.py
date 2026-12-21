"""Camera-pose manifest construction for rendering without source photographs."""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np


STATES = ("start", "end")
BASES = {
    "Y/Z": np.eye(3),
    "-Z/Y": np.array([[1., 0, 0], [0, 0, -1.], [0, 1., 0]]),
    "Z/-Y": np.array([[1., 0, 0], [0, 0, 1.], [0, -1., 0]]),
}


def vertices(path: Path) -> np.ndarray:
    path = Path(path)
    if path.suffix.lower() == ".obj":
        with path.open(encoding="utf-8", errors="replace") as stream:
            points = np.asarray([[float(x) for x in line.split()[1:4]] for line in stream if line.startswith("v ")])
    else:
        import open3d as o3d
        points = np.asarray(o3d.io.read_triangle_mesh(str(path), enable_post_processing=False).vertices)
    if len(points) < 3 or not np.isfinite(points).all():
        raise ValueError(f"Empty or invalid mesh: {path}")
    return points


def sample(points, count=4000):
    return points[np.linspace(0, len(points) - 1, min(count, len(points)), dtype=int)]


def verify_obj_world(obj_path: Path, ply_path: Path, preferred=None):
    from scipy.spatial import cKDTree
    source, target = vertices(obj_path), vertices(ply_path)
    expected = np.stack((target.min(0), target.max(0)))
    tolerance = max(3e-6, np.linalg.norm(np.ptp(target, axis=0)) * 5e-5)
    tree = cKDTree(target)
    matches = []
    for name, rotation in BASES.items():
        points = source @ rotation.T
        if np.max(np.abs(np.stack((points.min(0), points.max(0))) - expected)) > tolerance:
            continue
        error = max(tree.query(sample(points))[0].max(),
                    cKDTree(points).query(sample(target))[0].max())
        if error <= tolerance:
            matches.append((name, rotation, float(error)))
    if preferred and any(m[0] == preferred for m in matches):
        matches = [m for m in matches if m[0] == preferred]
    if len(matches) != 1:
        raise ValueError(f"Cannot uniquely match OBJ/PLY coordinate axes: {obj_path}. Save GT again.")
    name, matrix, error = matches[0]
    return {"obj_basis": name, "obj_to_world": matrix.tolist(), "bounds": expected.tolist(),
            "vertex_error": error, "tolerance": float(tolerance)}, target


def intrinsics(data: dict, frame: dict) -> dict:
    """Read image dimensions and camera intrinsics from calibration JSON."""
    camera = {}
    for layer in (data, frame, frame.get("camera", {})):
        for key in ("w", "h", "width", "height", "cx", "cy", "camera_angle_x", "camera_angle_y"):
            if key in layer:
                camera[key] = layer[key]
        for key, alias in (("fx", "fl_x"), ("fy", "fl_y")):
            if key in layer or alias in layer:
                camera[key] = layer.get(key, layer.get(alias))
    w = int(camera.get("w", camera.get("width", 0)))
    h = int(camera.get("h", camera.get("height", 0)))
    if w <= 0 or h <= 0:
        raise ValueError("Camera JSON must provide image width (w) and height (h)")
    fx = camera.get("fx")
    if fx is None:
        if camera.get("camera_angle_x") is None:
            raise ValueError("Camera JSON must provide fl_x/fx or camera_angle_x")
        fx = w / (2 * math.tan(float(camera["camera_angle_x"]) / 2))
    fy = camera.get("fy")
    if fy is None:
        if camera.get("camera_angle_y") is not None:
            fy = h / (2 * math.tan(float(camera["camera_angle_y"]) / 2))
        else:
            fy = fx
    result = {"w": w, "h": h, "fx": float(fx), "fy": float(fy),
              "cx": float(camera.get("cx", w / 2)), "cy": float(camera.get("cy", h / 2))}
    if not np.isfinite(list(result.values())).all() or min(result["fx"], result["fy"]) <= 0:
        raise ValueError("Invalid camera intrinsics")
    return result


def project_box(points: np.ndarray, frame: dict):
    pose = np.asarray(frame["transform_matrix"], dtype=float)
    local = (np.asarray(points, dtype=float) - pose[:3, 3]) @ pose[:3, :3]
    local = local[local[:, 2] < -1e-5]
    if not len(local):
        return None
    camera = frame["camera"]
    u = camera["fx"] * local[:, 0] / -local[:, 2] + camera["cx"]
    v = -camera["fy"] * local[:, 1] / -local[:, 2] + camera["cy"]
    return np.array([u.min(), v.min(), u.max(), v.max()])


def build_manifest(model, gt, swapped, count, log=print):
    states = {}
    for state in ("start", "end"):
        real_label = ("end" if state == "start" else "start") if swapped else state
        payload_path = model.real_dir / f"transforms_train_{real_label}.json"
        payload = json.loads(payload_path.read_text(encoding="utf-8-sig"))
        entries = payload.get("frames", [])[:count]
        if len(entries) != count:
            raise ValueError(f"REAL {real_label}: expected {count} camera poses, got {len(entries)}")
        world, gt_points = verify_obj_world(
            gt / state / f"{state}.obj", gt / state / f"{state}_rotate.ply", preferred="-Z/Y"
        )
        real_points = vertices(model.mesh_dir / f"{real_label}_-1.ply")
        rows = []
        for index, entry in enumerate(entries):
            pose = np.asarray(entry.get("transform_matrix"), dtype=float)
            if (pose.shape != (4, 4) or not np.isfinite(pose).all()
                    or not np.allclose(pose[3], [0, 0, 0, 1], atol=1e-6)
                    or not np.allclose(pose[:3, :3].T @ pose[:3, :3], np.eye(3), atol=1e-3)
                    or np.linalg.det(pose[:3, :3]) <= 0):
                raise ValueError(f"Invalid OpenGL camera-to-world pose: {real_label}, frame {index}")
            row = {
                "file_name": f"{index:04d}.png",
                "camera": intrinsics(payload, entry),
                "transform_matrix": pose.tolist(),
            }
            # Validate that both real and generated geometry can be projected.
            # No source RGB/RGBA image is loaded or required.
            real_box = project_box(real_points, row)
            gt_box = project_box(gt_points, row)
            camera = row["camera"]
            def in_frame(box):
                return box is not None and box[2] > 0 and box[3] > 0 and box[0] < camera["w"] and box[1] < camera["h"]
            if not in_frame(real_box) or not in_frame(gt_box):
                raise ValueError(
                    f"Camera {real_label}/{index:04d} does not see the real or GT mesh; "
                    "check camera poses, intrinsics, and coordinate systems."
                )
            rows.append(row)
        states[state] = {**world, "real_state": real_label, "frames": rows}
        log(f"GT {state.upper()} <- REAL {real_label.upper()}; {count} camera poses; source images not required.")
    return {"states": states, "frames_per_state": count, "swapped": bool(swapped)}
