#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Shared helpers for the V7 manual-refine GUI.

This module intentionally keeps USD authoring inside the existing Blender helpers.
The GUI previews geometry from the selected-joint probe meshes, and final saving
still calls usd_finalize_v7.py so GT is regenerated from the original USD.
"""
from __future__ import annotations

import copy
import itertools
import json
import math
import os
import shutil
import subprocess
import tempfile
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable

import numpy as np

import project_config as settings
TOOLS_ROOT = Path(__file__).resolve().parent

MANUAL_Q_MIN = -10000.0
MANUAL_Q_MAX = 10000.0
SUPPORTED_USD_EXTS = {".usd", ".usda", ".usdc"}
REAL_MESH_REL = Path("real") / "meshes"
REQUIRED_REAL_MESHES = {
    "start_static": "start_0.ply",
    "start_dynamic": "start_1.ply",
    "start_whole": "start_-1.ply",
    "end_static": "end_0.ply",
    "end_dynamic": "end_1.ply",
    "end_whole": "end_-1.ply",
}


def log_line(cb: Callable[[str], None] | None, msg: str) -> None:
    if cb:
        cb(str(msg))


def norm(path: str | Path) -> Path:
    return Path(os.path.expandvars(os.path.expanduser(str(path)))).resolve()


def find_blender(raw=None):
    return settings.find_blender(raw)


def run_capture(
    cmd: list[str],
    log_cb: Callable[[str], None] | None = None,
    *,
    work_dir: Path | None = None,
) -> str:
    log_line(log_cb, "执行: " + subprocess.list2cmdline(cmd))
    child_env = os.environ.copy()
    if work_dir is not None:
        work_dir = Path(work_dir).resolve()
        work_dir.mkdir(parents=True, exist_ok=True)
        # Blender and libraries may create their own temporary files. Keep
        # those files under this object's sim/.work rather than the user's
        # profile Temp directory on another drive.
        child_env["TEMP"] = str(work_dir)
        child_env["TMP"] = str(work_dir)
        child_env["TMPDIR"] = str(work_dir)
    proc = subprocess.Popen(
        cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        encoding="utf-8",
        errors="replace",
        env=child_env,
    )
    chunks: list[str] = []
    assert proc.stdout is not None
    for line in proc.stdout:
        chunks.append(line)
        log_line(log_cb, line.rstrip())
    rc = proc.wait()
    text = "".join(chunks)
    if rc != 0:
        raise RuntimeError(f"命令失败 returncode={rc}")
    return text


@dataclass
class ModelInfo:
    name: str
    model_dir: Path
    real_dir: Path
    mesh_dir: Path
    usd_paths: list[Path]


@dataclass
class RefineParams:
    scale: float = 1.0
    rotation_deg: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    translation: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    q_start: float = 0.0
    q_end: float = 0.0
    base_value: float = 0.0
    swapped: bool = False
    angle_unit: str = "deg"
    whole_rigid_gt: bool = False
    axis_translation: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    axis_rotation_deg: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    axis_flipped: bool = False
    axis_center_rotation_deg: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    dynamic_translation_start: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    dynamic_rotation_deg_start: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    dynamic_translation_end: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))
    dynamic_rotation_deg_end: np.ndarray = field(default_factory=lambda: np.zeros(3, dtype=np.float64))

    def rigid_transform(self) -> np.ndarray:
        from scipy.spatial.transform import Rotation

        T = np.eye(4, dtype=np.float64)
        T[:3, :3] = Rotation.from_euler("xyz", self.rotation_deg, degrees=True).as_matrix()
        T[:3, 3] = np.asarray(self.translation, dtype=np.float64).reshape(3)
        return T

    @classmethod
    def from_scale_and_rigid(
        cls,
        scale: float,
        rigid: np.ndarray,
        *,
        q_start: float,
        q_end: float,
        base_value: float,
        swapped: bool,
        angle_unit: str = "deg",
    ) -> "RefineParams":
        from scipy.spatial.transform import Rotation

        T = np.asarray(rigid, dtype=np.float64).reshape(4, 4)
        return cls(
            scale=float(scale),
            rotation_deg=Rotation.from_matrix(T[:3, :3]).as_euler("xyz", degrees=True),
            translation=T[:3, 3].astype(np.float64, copy=True),
            q_start=float(q_start),
            q_end=float(q_end),
            base_value=float(base_value),
            swapped=bool(swapped),
            angle_unit=angle_unit,
        )

    def to_config(self, joint: dict[str, Any]) -> dict[str, Any]:
        return {
            "joint_index": int(joint["joint_index"]),
            "joint_name": str(joint.get("joint_name", "")),
            "joint_type": str(joint["joint_type"]),
            "moving_body": str(joint["moving_body"]),
            "scale": float(self.scale),
            "rigid_transform": self.rigid_transform().tolist(),
            "base_value": float(self.base_value),
            "q_start": float(self.q_start),
            "q_end": float(self.q_end),
            "swapped": bool(self.swapped),
            "angle_unit": self.angle_unit,
            "whole_rigid_gt": bool(self.whole_rigid_gt),
            "axis_translation": np.asarray(self.axis_translation, dtype=np.float64).reshape(3).tolist(),
            "axis_rotation_deg": np.asarray(self.axis_rotation_deg, dtype=np.float64).reshape(3).tolist(),
            "axis_flipped": bool(self.axis_flipped),
            "axis_center_rotation_deg": np.asarray(self.axis_center_rotation_deg, dtype=np.float64).reshape(3).tolist(),
            "dynamic_translation_start": np.asarray(self.dynamic_translation_start, dtype=np.float64).reshape(3).tolist(),
            "dynamic_rotation_deg_start": np.asarray(self.dynamic_rotation_deg_start, dtype=np.float64).reshape(3).tolist(),
            "dynamic_translation_end": np.asarray(self.dynamic_translation_end, dtype=np.float64).reshape(3).tolist(),
            "dynamic_rotation_deg_end": np.asarray(self.dynamic_rotation_deg_end, dtype=np.float64).reshape(3).tolist(),
        }


@dataclass
class MeshArrays:
    vertices: np.ndarray
    faces: np.ndarray


@dataclass
class SceneGeometry:
    source_static: MeshArrays
    source_dynamic: MeshArrays
    real: dict[str, MeshArrays]
    meta: dict[str, Any]


def model_has_real_meshes(model_dir):
    return all((model_dir / "real" / "meshes" / name).is_file() for name in REQUIRED_REAL_MESHES.values())


def scan_models(pair_root=None):
    root = Path(pair_root) if pair_root is not None else settings.data_root()
    if not root.is_dir():
        return []
    result = []
    for directory in sorted(root.iterdir()):
        if not directory.is_dir():
            continue
        usd = directory / "usd"
        paths = sorted([p for p in usd.iterdir() if p.suffix.lower() in SUPPORTED_USD_EXTS]) if usd.is_dir() else []
        if paths and model_has_real_meshes(directory):
            result.append(ModelInfo(directory.name, directory, directory/"real", directory/"real"/"meshes", paths))
    return result


def load_joint_legend(usd_path: Path) -> list[dict[str, Any]]:
    legend_path = usd_path.parent.parent / "sim" / "joint_preview_v7" / "joint_colors.json"
    if not legend_path.is_file():
        return []
    data = json.loads(legend_path.read_text(encoding="utf-8"))
    rows = []
    for row in data.get("colors", []):
        if "joint_index" in row and "moving_body" in row:
            rows.append(dict(row))
    return rows


def joint_display(row: dict[str, Any]) -> str:
    jt = "revolute" if row.get("joint_type") == "r" else "prismatic"
    selector = row.get("selector") or row.get("color", "?")
    return (
        f"#{selector} | joint[{row.get('joint_index')}] | "
        f"{row.get('joint_name', '')} | {jt} | {row.get('moving_body', '')}"
    )


def generate_joint_preview(
    usd_path: Path,
    *,
    blender: Path | None = None,
    source_frame: float = 0.0,
    log_cb: Callable[[str], None] | None = None,
) -> list[dict[str, Any]]:
    blender = find_blender(blender)
    sim = usd_path.parent.parent / "sim"
    work_root = sim / ".work"
    work_root.mkdir(parents=True, exist_ok=True)
    blender_temp = Path(tempfile.mkdtemp(prefix="blender_temp_", dir=str(work_root)))
    preview_output = Path(tempfile.mkdtemp(prefix="joint_preview_output_", dir=str(work_root)))
    out = sim / "joint_preview_v7"
    helper = TOOLS_ROOT / "usd_joint_colors_v7.py"
    try:
        run_capture([
            str(blender), "--background", "--factory-startup", "--python-exit-code", "1",
            "--python", str(helper), "--",
            "--usd", str(usd_path),
            "--out-dir", str(preview_output),
            "--source-frame", str(source_frame),
        ], log_cb, work_dir=blender_temp)
        if out.exists():
            shutil.rmtree(out)
        os.replace(preview_output, out)
        return load_joint_legend(usd_path)
    finally:
        shutil.rmtree(blender_temp, ignore_errors=True)
        if preview_output.exists():
            shutil.rmtree(preview_output, ignore_errors=True)
        try:
            work_root.rmdir()
        except OSError:
            pass


def real_mesh_paths(mesh_dir: Path) -> dict[str, Path]:
    return {key: mesh_dir / name for key, name in REQUIRED_REAL_MESHES.items()}


def probe_selected_joint(
    usd_path: Path,
    joint: dict[str, Any],
    *,
    blender: Path | None = None,
    source_frame: float = 0.0,
    log_cb: Callable[[str], None] | None = None,
) -> tuple[Path, dict[str, Any]]:
    blender = find_blender(blender)
    # Probe files are temporary and live under this object's sim/.work directory.
    work_root = usd_path.parent.parent / "sim" / ".work"
    work_root.mkdir(parents=True, exist_ok=True)
    probe_dir = Path(tempfile.mkdtemp(
        prefix=f"probe_joint_{int(joint['joint_index'])}_", dir=str(work_root)
    ))
    meta_path = probe_dir / "selected_joint.json"
    helper = TOOLS_ROOT / "usd_probe_selected_v7.py"
    try:
        output = run_capture([
            str(blender), "--background", "--factory-startup",
            "--python-exit-code", "1",
            "--python", str(helper), "--",
            "--usd", str(usd_path),
            "--out-dir", str(probe_dir),
            "--meta", str(meta_path),
            "--joint-index", str(joint["joint_index"]),
            "--moving-body", str(joint["moving_body"]),
            "--source-frame", str(source_frame),
        ], log_cb, work_dir=probe_dir)
    except Exception:
        shutil.rmtree(probe_dir, ignore_errors=True)
        try:
            work_root.rmdir()
        except OSError:
            pass
        raise
    if not meta_path.is_file():
        tail = "\\n".join(output.splitlines()[-40:])
        shutil.rmtree(probe_dir, ignore_errors=True)
        try:
            work_root.rmdir()
        except OSError:
            pass
        raise RuntimeError(
            "Blender selected-joint probe finished without creating selected_joint.json. "
            "The Blender log immediately above should contain the original Python/USD error.\\n"
            f"Probe directory: {probe_dir}\\n{tail}"
        )
    return probe_dir, json.loads(meta_path.read_text(encoding="utf-8"))


def load_o3d_mesh(path: Path):
    import open3d as o3d

    mesh = o3d.io.read_triangle_mesh(str(path), enable_post_processing=False)
    if mesh is None or mesh.is_empty() or len(mesh.vertices) == 0:
        raise RuntimeError(f"Mesh 无法读取: {path}")
    return mesh


def mesh_arrays(path: Path) -> MeshArrays:
    mesh = load_o3d_mesh(path)
    vertices = np.asarray(mesh.vertices, dtype=np.float64)
    faces = np.asarray(mesh.triangles, dtype=np.int64)
    return MeshArrays(vertices=vertices, faces=faces)


def load_scene_geometry(model: ModelInfo, probe_dir: Path, meta: dict[str, Any]) -> SceneGeometry:
    real = {key: mesh_arrays(path) for key, path in real_mesh_paths(model.mesh_dir).items()}
    return SceneGeometry(
        source_static=mesh_arrays(probe_dir / "source_static.ply"),
        source_dynamic=mesh_arrays(probe_dir / "source_dynamic.ply"),
        real=real,
        meta=meta,
    )


def normalize(v: np.ndarray) -> np.ndarray:
    v = np.asarray(v, dtype=np.float64).reshape(3)
    n = float(np.linalg.norm(v))
    if n < 1e-12:
        raise ValueError("degenerate vector")
    return v / n


def rotate_points(points: np.ndarray, pivot: np.ndarray, axis: np.ndarray, angle_rad: float) -> np.ndarray:
    p = np.asarray(points, dtype=np.float64)
    a = normalize(axis)
    x = p - pivot
    c = math.cos(angle_rad)
    s = math.sin(angle_rad)
    return pivot + x * c + np.cross(a, x) * s + a * (x @ a)[:, None] * (1.0 - c)


def move_dynamic(points: np.ndarray, meta: dict[str, Any], value: float, base_value: float, angle_unit: str) -> np.ndarray:
    jt = meta["joint_type"]
    side = meta["moving_body"]
    sign = 1.0 if side == "body1" else -1.0
    delta = (float(value) - float(base_value)) * sign
    axis = normalize(np.asarray(meta["axis"], dtype=np.float64))
    if jt == "r":
        angle = math.radians(delta) if angle_unit == "deg" else delta
        return rotate_points(points, np.asarray(meta["pivot"], dtype=np.float64), axis, angle)
    return np.asarray(points, dtype=np.float64) + axis[None, :] * delta


def apply_global(points: np.ndarray, params: RefineParams) -> np.ndarray:
    T = params.rigid_transform()
    return (np.asarray(points, dtype=np.float64) * float(params.scale)) @ T[:3, :3].T + T[:3, 3]


def euler_xyz_matrix(rotation_deg: np.ndarray) -> np.ndarray:
    from scipy.spatial.transform import Rotation

    return Rotation.from_euler("xyz", np.asarray(rotation_deg, dtype=np.float64).reshape(3), degrees=True).as_matrix()


def axis_centered_basis(axis: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    w = normalize(axis)
    helper = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    if abs(float(np.dot(w, helper))) > 0.90:
        helper = np.array([0.0, 1.0, 0.0], dtype=np.float64)
    u = normalize(np.cross(helper, w))
    v = normalize(np.cross(w, u))
    return u, v, w


def axis_centered_transform(pivot: np.ndarray, axis: np.ndarray, rotation_deg: np.ndarray) -> np.ndarray:
    u, v, w = axis_centered_basis(axis)
    basis = np.column_stack([u, v, w])
    local = euler_xyz_matrix(rotation_deg)
    Rm = basis @ local @ basis.T
    p = np.asarray(pivot, dtype=np.float64).reshape(3)
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = Rm
    T[:3, 3] = p - Rm @ p
    return T


def apply_transform(points: np.ndarray, transform: np.ndarray) -> np.ndarray:
    p = np.asarray(points, dtype=np.float64)
    T = np.asarray(transform, dtype=np.float64).reshape(4, 4)
    return p @ T[:3, :3].T + T[:3, 3]


def adjusted_axis_final(meta: dict[str, Any], params: RefineParams) -> tuple[np.ndarray, np.ndarray]:
    T = params.rigid_transform()
    pivot = np.asarray(meta["pivot"], dtype=np.float64).reshape(3)
    axis = normalize(np.asarray(meta["axis"], dtype=np.float64))
    p_final = apply_global(pivot.reshape(1, 3), params)[0]
    p_final = p_final + np.asarray(params.axis_translation, dtype=np.float64).reshape(3)
    a_final = normalize(T[:3, :3] @ axis)
    a_final = normalize(euler_xyz_matrix(params.axis_rotation_deg) @ a_final)
    if params.axis_flipped:
        a_final = -a_final
    return p_final, a_final


def axis_after_center_rotation(meta: dict[str, Any], params: RefineParams) -> tuple[np.ndarray, np.ndarray]:
    pivot, axis = adjusted_axis_final(meta, params)
    T = axis_centered_transform(pivot, axis, params.axis_center_rotation_deg)
    p_final = apply_transform(pivot.reshape(1, 3), T)[0]
    a_final = normalize(T[:3, :3] @ axis)
    return p_final, a_final


def move_dynamic_final(
    points: np.ndarray,
    meta: dict[str, Any],
    value: float,
    base_value: float,
    angle_unit: str,
    pivot: np.ndarray,
    axis: np.ndarray,
    scale: float,
) -> np.ndarray:
    jt = meta["joint_type"]
    side = meta["moving_body"]
    sign = 1.0 if side == "body1" else -1.0
    delta = (float(value) - float(base_value)) * sign
    axis = normalize(axis)
    if jt == "r":
        angle = math.radians(delta) if angle_unit == "deg" else delta
        return rotate_points(points, np.asarray(pivot, dtype=np.float64), axis, angle)
    return np.asarray(points, dtype=np.float64) + axis[None, :] * (delta * float(scale))


def dynamic_correction_for_state(params: RefineParams, state: str) -> tuple[np.ndarray, np.ndarray]:
    if state == "start":
        return params.dynamic_translation_start, params.dynamic_rotation_deg_start
    return params.dynamic_translation_end, params.dynamic_rotation_deg_end


def apply_dynamic_correction_final(points: np.ndarray, translation: np.ndarray, rotation_deg: np.ndarray, center: np.ndarray) -> np.ndarray:
    p = np.asarray(points, dtype=np.float64)
    c = np.asarray(center, dtype=np.float64).reshape(3)
    Rm = euler_xyz_matrix(rotation_deg)
    moved = (p - c) @ Rm.T + c
    return moved + np.asarray(translation, dtype=np.float64).reshape(3)


def compose_state_arrays(geom: SceneGeometry, params: RefineParams, state: str) -> dict[str, MeshArrays]:
    q = params.q_start if state == "start" else params.q_end
    pivot, axis = adjusted_axis_final(geom.meta, params)
    axis_center_T = axis_centered_transform(pivot, axis, params.axis_center_rotation_deg)
    sta = apply_transform(apply_global(geom.source_static.vertices, params), axis_center_T)
    dyn_base = apply_global(geom.source_dynamic.vertices, params)
    if params.whole_rigid_gt:
        dyn = dyn_base
    else:
        dyn = move_dynamic_final(dyn_base, geom.meta, q, params.base_value, params.angle_unit, pivot, axis, params.scale)
    dyn = apply_transform(dyn, axis_center_T)
    pivot_after = apply_transform(pivot.reshape(1, 3), axis_center_T)[0]
    dyn_t, dyn_r = dynamic_correction_for_state(params, state)
    dyn = apply_dynamic_correction_final(dyn, dyn_t, dyn_r, pivot_after)
    vertices = np.vstack([sta, dyn])
    faces = np.vstack([
        geom.source_static.faces,
        geom.source_dynamic.faces + len(sta),
    ]) if len(geom.source_static.faces) and len(geom.source_dynamic.faces) else np.empty((0, 3), dtype=np.int64)
    return {
        "static": MeshArrays(sta, geom.source_static.faces),
        "dynamic": MeshArrays(dyn, geom.source_dynamic.faces),
        "whole": MeshArrays(vertices, faces),
    }


def axis_geometry(meta: dict[str, Any], params: RefineParams, diag: float) -> tuple[np.ndarray, np.ndarray]:
    p_final, a_final = axis_after_center_rotation(meta, params)
    length = max(float(diag) * 0.72, 0.05)
    return np.vstack([p_final, p_final + a_final * length]), np.vstack([p_final, p_final - a_final * length])


def sample_vertices(vertices: np.ndarray, n: int, seed: int) -> np.ndarray:
    arr = np.asarray(vertices, dtype=np.float64)
    if len(arr) <= n:
        return arr
    rng = np.random.default_rng(seed)
    return arr[rng.choice(len(arr), int(n), replace=False)]


def bbox_diag(points: np.ndarray) -> float:
    p = np.asarray(points, dtype=np.float64)
    if len(p) == 0:
        return 1.0
    lo = np.quantile(p, 0.01, axis=0)
    hi = np.quantile(p, 0.99, axis=0)
    return max(float(np.linalg.norm(hi - lo)), 1e-9)


def real_label_for_state(state: str, swapped: bool) -> str:
    if state == "start":
        return "end" if swapped else "start"
    return "start" if swapped else "end"


def geometry_metrics(real_pts: np.ndarray, gt_pts: np.ndarray, diag: float, threshold: float) -> dict[str, float]:
    from scipy.spatial import cKDTree

    if len(real_pts) < 3 or len(gt_pts) < 3:
        return {
            "rmse": float("inf"),
            "p95": float("inf"),
            "coverage": 0.0,
            "center_error": float("inf"),
            "extent_ratio": float("inf"),
        }
    tree = cKDTree(gt_pts)
    d, _ = tree.query(real_pts, k=1, workers=-1)
    keep = max(1, int(len(d) * 0.95))
    dd = np.partition(d, keep - 1)[:keep]
    real_ext = np.maximum(real_pts.max(axis=0) - real_pts.min(axis=0), 1e-9)
    gt_ext = np.maximum(gt_pts.max(axis=0) - gt_pts.min(axis=0), 1e-9)
    return {
        "rmse": float(np.sqrt(np.mean(dd * dd))),
        "p95": float(np.quantile(d, 0.95)),
        "coverage": float(np.mean(d <= threshold)),
        "center_error": float(np.linalg.norm(real_pts.mean(axis=0) - gt_pts.mean(axis=0))),
        "extent_ratio": float(np.exp(np.mean(np.abs(np.log(gt_ext / real_ext))))),
    }


def compute_metrics(geom: SceneGeometry, params: RefineParams, *, samples: int = 24000) -> dict[str, Any]:
    real_whole = np.vstack([
        sample_vertices(geom.real["start_whole"].vertices, samples, 7101),
        sample_vertices(geom.real["end_whole"].vertices, samples, 7102),
    ])
    diag = bbox_diag(real_whole)
    threshold = diag * 0.03
    out: dict[str, Any] = {"diag": diag, "threshold": threshold, "states": {}}
    for state in ("start", "end"):
        label = real_label_for_state(state, params.swapped)
        gt_parts = compose_state_arrays(geom, params, state)
        rows = {}
        for i, part in enumerate(("static", "dynamic", "whole")):
            real_pts = sample_vertices(geom.real[f"{label}_{part}"].vertices, samples, 7200 + i)
            gt_pts = sample_vertices(gt_parts[part].vertices, samples, 7300 + i)
            rows[part] = geometry_metrics(real_pts, gt_pts, diag, threshold)
        out["states"][state] = {"real_label": label, "parts": rows}
    return out


def format_metrics(metrics: dict[str, Any]) -> str:
    lines = [
        f"threshold = {metrics.get('threshold', 0):.6g} m  (3% real bbox diag)",
        "",
    ]
    for state in ("end", "start"):
        item = metrics["states"].get(state, {})
        lines.append(f"{state.upper()} <- REAL {item.get('real_label', '?').upper()}")
        for part in ("static", "dynamic", "whole"):
            m = item.get("parts", {}).get(part, {})
            warn = "OK" if m.get("coverage", 0.0) >= 0.95 else "WARN"
            lines.append(
                f"  {part:7s} RMSE95={m.get('rmse', float('inf')):.6g}  "
                f"P95={m.get('p95', float('inf')):.6g}  "
                f"cov={m.get('coverage', 0.0)*100:6.2f}%  "
                f"center={m.get('center_error', float('inf')):.6g}  "
                f"extent={m.get('extent_ratio', float('inf')):.4g}  {warn}"
            )
        lines.append("")
    return "\n".join(lines)


def pca_axes(points: np.ndarray) -> np.ndarray:
    pts = np.asarray(points, dtype=np.float64)
    c = pts - pts.mean(axis=0)
    cov = (c.T @ c) / max(1, len(c) - 1)
    vals, vecs = np.linalg.eigh(cov)
    axes = vecs[:, np.argsort(vals)[::-1]]
    if np.linalg.det(axes) < 0:
        axes[:, -1] *= -1.0
    return axes


def proper_axis_permutations() -> list[np.ndarray]:
    eye = np.eye(3)
    out = []
    for perm in itertools.permutations(range(3)):
        p = eye[:, perm]
        for signs in itertools.product((-1.0, 1.0), repeat=3):
            q = p @ np.diag(signs)
            if np.linalg.det(q) > 0.5:
                out.append(q)
    return out


def quick_nn_score(src: np.ndarray, dst: np.ndarray) -> float:
    from scipy.spatial import cKDTree

    if len(src) == 0 or len(dst) == 0:
        return float("inf")
    tree = cKDTree(dst)
    d, _ = tree.query(src, k=1, workers=-1)
    keep = max(1, int(len(d) * 0.90))
    dd = np.partition(d, keep - 1)[:keep]
    return float(np.sqrt(np.mean(dd * dd)))


def solve_fast_static_sim3(
    S: Any,
    source_static_mesh: Any,
    real_meshes: dict[str, Any],
    *,
    log_cb: Callable[[str], None] | None = None,
) -> dict[str, Any]:
    src_pts = S.pcd_np(S.mesh_sample(source_static_mesh, 12000))
    rs_pts = S.pcd_np(S.mesh_sample(real_meshes["start_static"], 7000))
    re_pts = S.pcd_np(S.mesh_sample(real_meshes["end_static"], 7000))
    target_pts = np.vstack([rs_pts, re_pts])

    scale_rows = S.estimate_scale_candidates(src_pts, target_pts, None)
    base = float(np.median(scale_rows)) if scale_rows else 1.0
    scale_candidates = []
    for s in [base, base * 0.96, base * 1.04, 1.0]:
        if s > 1e-8 and all(abs(math.log(s / q)) > 0.018 for q in scale_candidates):
            scale_candidates.append(float(s))
    log_line(log_cb, "[manual GUI] fast static scale candidates: " + ", ".join(f"{x:.8g}" for x in scale_candidates))

    src_axes = pca_axes(src_pts)
    dst_axes = pca_axes(target_pts)
    target_center = target_pts.mean(axis=0)
    rough = []
    src_eval = sample_vertices(src_pts, 5000, 6101)
    dst_eval = sample_vertices(target_pts, 9000, 6102)
    for scale in scale_candidates:
        scaled = src_eval * scale
        sc = scaled.mean(axis=0)
        for qi, q in enumerate(proper_axis_permutations()):
            Rm = dst_axes @ q @ src_axes.T
            if np.linalg.det(Rm) < 0:
                continue
            T = np.eye(4, dtype=np.float64)
            T[:3, :3] = Rm
            T[:3, 3] = target_center - Rm @ sc
            moved = scaled @ Rm.T + T[:3, 3]
            rough.append({"scale": scale, "T": T, "rough": quick_nn_score(moved, dst_eval), "method": f"pca{qi}"})
        T = np.eye(4, dtype=np.float64)
        T[:3, 3] = target_center - (src_eval * scale).mean(axis=0)
        rough.append({"scale": scale, "T": T, "rough": quick_nn_score(src_eval * scale + T[:3, 3], dst_eval), "method": "centroid"})
    rough.sort(key=lambda x: x["rough"])

    refined = []
    src_ref = S.make_pcd(sample_vertices(src_pts, 10000, 6201))
    tgt_ref = S.make_pcd(sample_vertices(target_pts, 12000, 6202))
    for row in rough[:6]:
        try:
            scaled_pcd = S.make_pcd(np.asarray(src_ref.points) * float(row["scale"]))
            T = S.multiscale_icp(scaled_pcd, tgt_ref, row["T"], 0.025)
            met = S.static_pair_score(src_pts * float(row["scale"]), rs_pts, re_pts, T, 0.025, 0.15)
            refined.append({"scale": float(row["scale"]), "T": T, "method": "fast_" + row["method"], **met})
        except Exception as exc:
            log_line(log_cb, f"[manual GUI] fast static candidate failed: {exc}")
    if not refined:
        raise RuntimeError("快速 static 初值失败，没有可用 Sim(3) 候选")
    refined.sort(key=lambda x: x["score"])
    pool = refined[:4]
    best = dict(pool[0])
    best["candidate_pool"] = pool
    for i, row in enumerate(pool, 1):
        log_line(log_cb, f"[manual GUI] fast static#{i}: scale={row['scale']:.9g} score={row['score']:.6g} method={row['method']}")
    return best


def solve_fast_global_and_joint_pose(
    S: Any,
    meta: dict[str, Any],
    source_dynamic_mesh: Any,
    source_static_mesh: Any,
    real_meshes: dict[str, Any],
    static_best: dict[str, Any],
    *,
    angle_unit: str,
    log_cb: Callable[[str], None] | None = None,
) -> tuple[dict[str, Any], dict[str, Any], list[dict[str, Any]]]:
    pool = list(static_best.get("candidate_pool") or [static_best])[:4]
    rows = []
    best_static = min(float(x["score"]) for x in pool)
    for i, cand in enumerate(pool, 1):
        pose = S.solve_joint_base(
            meta, source_dynamic_mesh, source_static_mesh, real_meshes,
            cand["scale"], cand["T"],
            dynamic_samples=7000,
            whole_samples=5000,
            angle_unit=angle_unit,
            fixed_base=None,
            base_search_extension=0.50,
            grid_steps=25,
            do_refine=False,
            quiet=True,
        )
        static_rel = float(cand["score"]) / max(best_static, 1e-12)
        combined = float(pose["score"]) + 0.20 * static_rel
        rows.append({"static": cand, "pose": pose, "combined": combined})
        log_line(log_cb, f"[manual GUI] fast joint-aware#{i}: total={combined:.6g} q_base={pose['base_value']:.6g} swapped={pose['swapped']}")
    rows.sort(key=lambda x: x["combined"])
    cand = rows[0]["static"]
    pose = S.solve_joint_base(
        meta, source_dynamic_mesh, source_static_mesh, real_meshes,
        cand["scale"], cand["T"],
        dynamic_samples=10000,
        whole_samples=8000,
        angle_unit=angle_unit,
        fixed_base=None,
        base_search_extension=0.50,
        grid_steps=35,
        do_refine=True,
        quiet=True,
    )
    log_line(
        log_cb,
        f"[manual GUI] fast selected: scale={cand['scale']:.9g}, q_base={pose['base_value']:.9g}, swapped={pose['swapped']}, score={pose['score']:.6g}",
    )
    return cand, pose, rows


def solve_fast_fixed_q_sim3(
    S: Any,
    meta: dict[str, Any],
    source_dynamic_mesh: Any,
    source_static_mesh: Any,
    real_meshes: dict[str, Any],
    static_best: dict[str, Any],
    *,
    q_start: float,
    q_end: float,
    base_value: float,
    angle_unit: str,
    swapped: bool,
    log_cb: Callable[[str], None] | None = None,
) -> dict[str, Any]:
    sta_src = S.pcd_np(S.mesh_sample(source_static_mesh, 9000))
    dyn_src = S.pcd_np(S.mesh_sample(source_dynamic_mesh, 9000))
    dyn_start = move_dynamic(dyn_src, meta, q_start, base_value, angle_unit)
    dyn_end = move_dynamic(dyn_src, meta, q_end, base_value, angle_unit)
    start_label = real_label_for_state("start", swapped)
    end_label = real_label_for_state("end", swapped)
    rs_sta = S.pcd_np(S.mesh_sample(real_meshes[f"{start_label}_static"], 7000))
    re_sta = S.pcd_np(S.mesh_sample(real_meshes[f"{end_label}_static"], 7000))
    rs_dyn = S.pcd_np(S.mesh_sample(real_meshes[f"{start_label}_dynamic"], 7000))
    re_dyn = S.pcd_np(S.mesh_sample(real_meshes[f"{end_label}_dynamic"], 7000))

    src_union = np.vstack([sta_src, sta_src, dyn_start, dyn_end])
    dst_union = np.vstack([rs_sta, re_sta, rs_dyn, re_dyn])
    src_eval = sample_vertices(src_union, 22000, 6401)
    dst_eval = sample_vertices(dst_union, 22000, 6402)
    src_ref = S.make_pcd(src_eval)
    tgt_ref = S.make_pcd(dst_eval)

    pool = list(static_best.get("candidate_pool") or [static_best])[:4]
    refined = []
    for i, cand in enumerate(pool, 1):
        try:
            scale = float(cand["scale"])
            scaled_ref = S.make_pcd(np.asarray(src_ref.points) * scale)
            T = S.multiscale_icp(scaled_ref, tgt_ref, cand["T"], 0.025)
            moved = (src_eval * scale) @ T[:3, :3].T + T[:3, 3]
            rmse = quick_nn_score(moved, dst_eval)
            static_met = S.static_pair_score(sta_src * scale, rs_sta, re_sta, T, 0.025, 0.15)
            row = {
                "scale": scale,
                "T": T,
                "method": "fast_static_dynamic_fixed_q_" + str(cand.get("method", i)),
                "score": float(rmse + 0.20 * float(static_met.get("score", rmse))),
                "fixed_q_rmse": float(rmse),
                "static_score": float(static_met.get("score", rmse)),
            }
            refined.append(row)
            log_line(
                log_cb,
                f"[manual GUI] fixed-q ICP#{i}: score={row['score']:.6g} "
                f"rmse={row['fixed_q_rmse']:.6g} static={row['static_score']:.6g}",
            )
        except Exception as exc:
            log_line(log_cb, f"[manual GUI] fixed-q ICP candidate failed: {exc}")
    if not refined:
        raise RuntimeError("固定 q 的 static+dynamic ICP 初值失败")
    refined.sort(key=lambda x: x["score"])
    best = dict(refined[0])
    best["candidate_pool"] = refined[:4]
    return best


def run_v7_auto_initial_guess(
    model: ModelInfo,
    usd_path: Path,
    joint: dict[str, Any],
    *,
    blender: Path | None = None,
    source_frame: float = 0.0,
    angle_unit: str = "deg",
    fast: bool = True,
    q_start: float | None = None,
    q_end: float | None = None,
    swapped: bool = False,
    log_cb: Callable[[str], None] | None = None,
) -> tuple[RefineParams, Path, dict[str, Any], dict[str, Any]]:
    import stage2_generate_gt_v7 as S

    old_stage2_log = S.log
    if log_cb is not None:
        S.log = lambda msg: log_line(log_cb, f"[stage2_generate_gt_v7] {msg}")

    try:
        probe_dir, meta = probe_selected_joint(
            usd_path, joint, blender=blender, source_frame=source_frame, log_cb=log_cb
        )
        real_meshes = S.load_real_meshes(model.mesh_dir)
        source_static = S.load_mesh(probe_dir / "source_static.ply")
        source_dynamic = S.load_mesh(probe_dir / "source_dynamic.ply")
        q_start_fixed = float(meta["low"]) if q_start is None else float(q_start)
        q_end_fixed = float(meta["up"]) if q_end is None else float(q_end)
        base_fixed = 0.0
        if fast:
            log_line(log_cb, "[manual GUI] 使用快速自动初值：static + fixed-q dynamic 共同 ICP；q 只使用输入框数值，不自动搜索。")
            static_best = solve_fast_static_sim3(S, source_static, real_meshes, log_cb=log_cb)
            static_selected = solve_fast_fixed_q_sim3(
                S, meta, source_dynamic, source_static, real_meshes, static_best,
                q_start=q_start_fixed,
                q_end=q_end_fixed,
                base_value=base_fixed,
                angle_unit=angle_unit,
                swapped=swapped,
                log_cb=log_cb,
            )
            pose_best = {
                "base_value": base_fixed,
                "swapped": bool(swapped),
                "score": float(static_best.get("score", float("inf"))),
                "q_start": q_start_fixed,
                "q_end": q_end_fixed,
                "mode": "static_dynamic_fixed_q_manual_initial_guess",
            }
            rows = []
        else:
            static_best = S.solve_static_sim3(
                source_static,
                real_meshes["start_static"],
                real_meshes["end_static"],
                static_samples=100000,
                voxel=0.015,
                trim_ratio=0.10,
                explicit_scale=None,
            )
            static_selected, pose_best, rows = S.solve_global_and_joint_pose(
                meta,
                source_dynamic,
                source_static,
                real_meshes,
                static_best,
                dynamic_samples=50000,
                whole_samples=50000,
                angle_unit=angle_unit,
                fixed_base=None,
                base_search_extension=0.50,
            )
    finally:
        S.log = old_stage2_log
        # On failure, no GUI callback will consume the probe PLYs.
        if __import__("sys").exc_info()[0] is not None and "probe_dir" in locals():
            shutil.rmtree(probe_dir, ignore_errors=True)
            try:
                probe_dir.parent.rmdir()
            except OSError:
                pass
    params = RefineParams.from_scale_and_rigid(
        float(static_selected["scale"]),
        np.asarray(static_selected["T"], dtype=np.float64),
        q_start=float(meta["low"]) if q_start is None else float(q_start),
        q_end=float(meta["up"]) if q_end is None else float(q_end),
        base_value=float(pose_best["base_value"]),
        swapped=bool(pose_best["swapped"]),
        angle_unit=angle_unit,
    )
    detail = {
        "static": {k: v for k, v in static_selected.items() if k != "candidate_pool" and k != "T"},
        "pose": pose_best,
        "joint_aware_count": len(rows),
    }
    return params, probe_dir, meta, detail


def optimize_single_q(
    geom: SceneGeometry,
    params: RefineParams,
    state: str,
    *,
    samples: int = 14000,
    log_cb: Callable[[str], None] | None = None,
) -> float:
    from scipy.optimize import minimize_scalar

    low = float(geom.meta["low"])
    up = float(geom.meta["up"])
    span = max(abs(up - low), 1e-6)
    lo = MANUAL_Q_MIN
    hi = MANUAL_Q_MAX
    label = real_label_for_state(state, params.swapped)
    real = sample_vertices(geom.real[f"{label}_dynamic"].vertices, samples, 8101)
    diag = bbox_diag(real)

    def objective(q: float) -> float:
        p = copy.deepcopy(params)
        if state == "start":
            p.q_start = float(q)
        else:
            p.q_end = float(q)
        gt = compose_state_arrays(geom, p, state)["dynamic"].vertices
        gt = sample_vertices(gt, samples, 8102)
        return geometry_metrics(real, gt, diag, diag * 0.03)["rmse"]

    res = minimize_scalar(objective, bounds=(lo, hi), method="bounded", options={"xatol": max(span, 1.0) * 1e-5, "maxiter": 80})
    log_line(log_cb, f"Auto fit {state.upper()} q = {float(res.x):.9g}, rmse={float(res.fun):.6g}")
    return float(res.x)


def refine_all_params(
    geom: SceneGeometry,
    params: RefineParams,
    *,
    samples: int = 7000,
    log_cb: Callable[[str], None] | None = None,
) -> RefineParams:
    from scipy.optimize import minimize

    low = float(geom.meta["low"])
    up = float(geom.meta["up"])
    span = max(abs(up - low), 1e-6)
    q_lo = MANUAL_Q_MIN
    q_hi = MANUAL_Q_MAX
    base = copy.deepcopy(params)
    real_cache = {
        f"{state}_{part}": sample_vertices(
            geom.real[f"{real_label_for_state(state, params.swapped)}_{part}"].vertices,
            samples,
            9000 + i,
        )
        for i, state in enumerate(("start", "end"))
        for part in ("static", "dynamic")
    }
    diag = bbox_diag(np.vstack([real_cache["start_static"], real_cache["end_static"]]))
    x0 = np.r_[
        math.log(max(base.scale, 1e-12)),
        base.rotation_deg,
        base.translation,
        [base.q_start, base.q_end],
    ]
    trans_pad = max(diag * 0.18, 0.03)
    bounds = [
        (math.log(base.scale * 0.80), math.log(base.scale * 1.20)),
        (base.rotation_deg[0] - 18.0, base.rotation_deg[0] + 18.0),
        (base.rotation_deg[1] - 18.0, base.rotation_deg[1] + 18.0),
        (base.rotation_deg[2] - 18.0, base.rotation_deg[2] + 18.0),
        (base.translation[0] - trans_pad, base.translation[0] + trans_pad),
        (base.translation[1] - trans_pad, base.translation[1] + trans_pad),
        (base.translation[2] - trans_pad, base.translation[2] + trans_pad),
        (q_lo, q_hi),
        (q_lo, q_hi),
    ]

    def decode(x: np.ndarray) -> RefineParams:
        p = copy.deepcopy(base)
        p.scale = float(math.exp(x[0]))
        p.rotation_deg = np.asarray(x[1:4], dtype=np.float64)
        p.translation = np.asarray(x[4:7], dtype=np.float64)
        p.q_start = float(x[7])
        p.q_end = float(x[8])
        return p

    def objective(x: np.ndarray) -> float:
        p = decode(x)
        score = 0.0
        for state in ("start", "end"):
            gt = compose_state_arrays(geom, p, state)
            for part, weight in (("static", 0.35), ("dynamic", 0.65)):
                r = real_cache[f"{state}_{part}"]
                g = sample_vertices(gt[part].vertices, samples, 9100)
                score += weight * geometry_metrics(r, g, diag, diag * 0.03)["rmse"]
        return float(score)

    res = minimize(objective, x0, method="Powell", bounds=bounds, options={"maxiter": 70, "xtol": 1e-5, "ftol": 1e-5})
    p = decode(np.asarray(res.x, dtype=np.float64))
    log_line(log_cb, f"Joint-aware refine all: score={float(res.fun):.6g}, success={bool(res.success)}")
    return p
