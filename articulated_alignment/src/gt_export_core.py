#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Final save and render helpers for the V7 manual-refine GUI."""
from __future__ import annotations

import json
import os
import math
import shutil
import tempfile
import time
from pathlib import Path
from typing import Any, Callable

import numpy as np

import gt_refine_core as R
import project_config as settings


def _relative(path, root):
    import os
    return Path(os.path.relpath(Path(path).resolve(), Path(root).resolve())).as_posix()


def _fix_mtl_paths(root, images):
    lookup={p.name:p for p in Path(images).rglob('*') if p.is_file()}
    for path in Path(root).rglob('*.mtl'):
        lines=[]
        for line in path.read_text(encoding='utf-8',errors='replace').splitlines():
            fields=line.strip().split(maxsplit=1)
            if len(fields)==2 and fields[0].lower().startswith(('map_','bump','norm','disp')):
                name=Path(fields[1].strip('"').replace('\\','/')).name
                if name in lookup:
                    line=fields[0]+' '+_relative(lookup[name],path.parent)
            lines.append(line)
        path.write_text('\n'.join(lines)+'\n',encoding='utf-8')


def save_json(path: Path, payload: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")


def copy_file_to_destination(source: Path, destination: Path) -> None:
    """Copy a generated file to its final location, even across Windows drives.

    The temporary copy is created beside the destination so os.replace() is
    always same-volume and the final file is never exposed partially written.
    """
    import os
    import shutil

    source = Path(source)
    destination = Path(destination)
    destination.parent.mkdir(parents=True, exist_ok=True)
    fd, temporary_name = tempfile.mkstemp(
        prefix=f".{destination.stem}_", suffix=".partial", dir=str(destination.parent)
    )
    os.close(fd)
    temporary = Path(temporary_name)
    try:
        shutil.copy2(source, temporary)
        os.replace(temporary, destination)
    finally:
        temporary.unlink(missing_ok=True)


def sim_dir(model: R.ModelInfo) -> Path:
    """Directory for every generated artifact belonging to this object."""
    path = model.model_dir / "sim"
    path.mkdir(parents=True, exist_ok=True)
    return path


def model_work_dir(model_dir: Path, prefix: str) -> Path:
    """Create temporary work data under this object's sim/.work directory."""
    work_root = Path(model_dir) / "sim" / ".work"
    work_root.mkdir(parents=True, exist_ok=True)
    return Path(tempfile.mkdtemp(prefix=prefix, dir=str(work_root)))


def cleanup_model_work(path: Path) -> None:
    """Remove a temporary work directory and its empty .work parent."""
    path = Path(path)
    shutil.rmtree(path, ignore_errors=True)
    parent = path.parent
    try:
        parent.rmdir()
    except OSError:
        pass


def backup_gt(model_dir: Path, log_cb: Callable[[str], None] | None = None) -> Path | None:
    sim = Path(model_dir) / "sim"
    gt = sim / "gt"
    if not gt.exists():
        return None
    stamp = time.strftime("%Y%m%d_%H%M%S")
    dst = sim / "gt_backups" / f"gt_{stamp}"
    dst.parent.mkdir(parents=True, exist_ok=True)
    shutil.copytree(gt, dst)
    R.log_line(log_cb, f"已备份旧 GT: {dst}")
    return dst


def _sample_mesh_vertices(mesh, n: int, seed: int) -> np.ndarray:
    import open3d as o3d

    if isinstance(mesh, o3d.geometry.TriangleMesh) and len(mesh.triangles) > 0:
        pts = np.asarray(mesh.sample_points_uniformly(number_of_points=n).points, dtype=np.float64)
    else:
        pts = np.asarray(mesh.vertices if hasattr(mesh, "vertices") else mesh.points, dtype=np.float64)
    if len(pts) > n:
        rng = np.random.default_rng(seed)
        pts = pts[rng.choice(len(pts), n, replace=False)]
    return pts


def validate_obj_ply_pair(obj_path: Path, ply_path: Path) -> dict[str, float]:
    import open3d as o3d
    from scipy.spatial import cKDTree

    obj = o3d.io.read_triangle_mesh(str(obj_path), enable_post_processing=False)
    ply = o3d.io.read_triangle_mesh(str(ply_path), enable_post_processing=False)
    if obj is None or obj.is_empty() or ply is None or ply.is_empty():
        raise RuntimeError(f"OBJ/PLY 无法读取: {obj_path} / {ply_path}")
    ov = np.asarray(obj.vertices, dtype=np.float64)
    pv = np.asarray(ply.vertices, dtype=np.float64)
    diag = R.bbox_diag(pv)
    ob = (ov.min(axis=0), ov.max(axis=0))
    pb = (pv.min(axis=0), pv.max(axis=0))
    center_error = float(np.linalg.norm(0.5 * (ob[0] + ob[1]) - 0.5 * (pb[0] + pb[1])))
    extent_error = float(np.linalg.norm((ob[1] - ob[0]) - (pb[1] - pb[0])))
    os = ov if len(ov) <= 30000 else ov[np.random.default_rng(3301).choice(len(ov), 30000, replace=False)]
    d1, _ = cKDTree(pv).query(os, k=1, workers=-1)
    p95 = float(np.quantile(d1, 0.95))
    tol = max(diag * 1e-4, 1e-5)
    if center_error > tol or extent_error > tol * 2.0 or p95 > tol * 2.0:
        raise RuntimeError(
            "OBJ 与 PLY 坐标复检失败: "
            f"{obj_path.name} vs {ply_path.name}, center={center_error:.6g}, "
            f"extent={extent_error:.6g}, p95={p95:.6g}, tol={tol:.6g}"
        )
    return {"center_error": center_error, "extent_error": extent_error, "p95": p95, "tol": tol}


def validate_obj_ply_tree(gt_root: Path, log_cb: Callable[[str], None] | None = None) -> dict[str, dict[str, float]]:
    out = {}
    for state in ("start", "end"):
        row = validate_obj_ply_pair(gt_root / state / f"{state}.obj", gt_root / state / f"{state}_rotate.ply")
        out[state] = row
        R.log_line(log_cb, f"OBJ==PLY {state}: center={row['center_error']:.6g}, extent={row['extent_error']:.6g}, p95={row['p95']:.6g}")
    return out


def validate_v7_export_files(gt_root: Path, log_cb: Callable[[str], None] | None = None) -> dict[str, Any]:
    """Check the V7 Blender-exported assets without rewriting OBJ/MTL/UV data."""
    out: dict[str, Any] = {}
    for state in ("start", "end"):
        state_dir = gt_root / state
        obj_path = state_dir / f"{state}.obj"
        mtl_path = state_dir / f"{state}.mtl"
        ply_path = state_dir / f"{state}_rotate.ply"
        dyn_path = state_dir / f"{state}_dynamic_rotate.ply"
        sta_path = state_dir / f"{state}_static_rotate.ply"
        for p in (obj_path, ply_path, dyn_path, sta_path):
            if not p.is_file():
                raise FileNotFoundError(p)
        text = obj_path.read_text(encoding="utf-8", errors="replace")
        row = {
            "obj": str(obj_path),
            "mtl": str(mtl_path) if mtl_path.is_file() else None,
            "has_mtllib": "mtllib " in text,
            "has_usemtl": "usemtl " in text,
            "has_uv": "\nvt " in "\n" + text,
            "ply": str(ply_path),
        }
        out[state] = row
        R.log_line(
            log_cb,
            f"V7 OBJ kept: {state}.obj mtl={bool(row['mtl'])} uv={row['has_uv']} usemtl={row['has_usemtl']}",
        )
    for p in (gt_root / "axis_rotate.ply", gt_root / "axis_rotate_oppo.ply", gt_root / "trans.json"):
        if not p.is_file():
            raise FileNotFoundError(p)
    return out


def compute_disk_metrics(model: R.ModelInfo, gt_root: Path, swapped: bool, samples: int = 24000) -> dict[str, Any]:
    real = {key: R.mesh_arrays(path) for key, path in R.real_mesh_paths(model.mesh_dir).items()}
    gt = {}
    for state in ("start", "end"):
        gt[f"{state}_static"] = R.mesh_arrays(gt_root / state / f"{state}_static_rotate.ply")
        gt[f"{state}_dynamic"] = R.mesh_arrays(gt_root / state / f"{state}_dynamic_rotate.ply")
        gt[f"{state}_whole"] = R.mesh_arrays(gt_root / state / f"{state}_rotate.ply")
    real_whole = np.vstack([
        R.sample_vertices(real["start_whole"].vertices, samples, 4101),
        R.sample_vertices(real["end_whole"].vertices, samples, 4102),
    ])
    diag = R.bbox_diag(real_whole)
    threshold = diag * 0.03
    out: dict[str, Any] = {"diag": diag, "threshold": threshold, "states": {}}
    for state in ("start", "end"):
        label = R.real_label_for_state(state, swapped)
        parts = {}
        for i, part in enumerate(("static", "dynamic", "whole")):
            rp = R.sample_vertices(real[f"{label}_{part}"].vertices, samples, 4200 + i)
            gp = R.sample_vertices(gt[f"{state}_{part}"].vertices, samples, 4300 + i)
            parts[part] = R.geometry_metrics(rp, gp, diag, threshold)
        out["states"][state] = {"real_label": label, "parts": parts}
    return out


def fill_images(gt_root, joint_type):
    # Textures come from this USD only; never borrow unrelated local assets.
    (gt_root / "images").mkdir(parents=True, exist_ok=True)


def load_json(path: Path) -> dict[str, Any]:
    return json.loads(path.read_text(encoding="utf-8"))


def split_combined(payload: dict[str, Any]) -> tuple[dict[str, Any], dict[str, Any]]:
    import copy

    start, end = [], []
    for fr in payload.get("frames", []):
        txt = str(fr.get("file_path", "")).replace("\\", "/").lower()
        tv = fr.get("time")
        if txt.startswith("start/") or "/start/" in "/" + txt:
            start.append(fr)
        elif txt.startswith("end/") or "/end/" in "/" + txt:
            end.append(fr)
        elif tv is not None:
            (start if float(tv) <= 0.5 else end).append(fr)
    if not start or not end:
        raise RuntimeError("transforms_train.json 无法区分 start/end")
    base = {k: copy.deepcopy(v) for k, v in payload.items() if k != "frames"}
    a = copy.deepcopy(base)
    b = copy.deepcopy(base)
    a["frames"] = copy.deepcopy(start)
    b["frames"] = copy.deepcopy(end)
    return a, b


def observed_transforms(real_dir: Path) -> dict[str, dict[str, Any]]:
    ps = real_dir / "transforms_train_start.json"
    pe = real_dir / "transforms_train_end.json"
    pc = real_dir / "transforms_train.json"
    if ps.is_file() and pe.is_file():
        return {"start": load_json(ps), "end": load_json(pe)}
    if pc.is_file():
        s, e = split_combined(load_json(pc))
        return {"start": s, "end": e}
    raise FileNotFoundError(f"缺少真机 transforms: {pc}")


def canonical(payload: dict[str, Any], state: str, n: int) -> dict[str, Any]:
    import copy

    out = {k: copy.deepcopy(v) for k, v in payload.items() if k != "frames"}
    # Preserve supplied calibration/resolution; never silently force 1280x720.
    frames = []
    for i, fr0 in enumerate(payload.get("frames", [])[:n]):
        fr = copy.deepcopy(fr0)
        fr["file_path"] = f"{state}/train/rgba/{i:04d}"
        fr["time"] = 0.0 if state == "start" else 1.0
        frames.append(fr)
    out["frames"] = frames
    return out


def write_canonical_transforms(model_dir: Path, real_dir: Path, swapped: bool, frames: int) -> dict[str, Path]:
    obs = observed_transforms(real_dir)
    start_label = "end" if swapped else "start"
    end_label = "start" if swapped else "end"
    s = canonical(obs[start_label], "start", frames)
    e = canonical(obs[end_label], "end", frames)
    output_dir = Path(model_dir) / "sim"
    output_dir.mkdir(parents=True, exist_ok=True)
    ps = output_dir / "transforms_train_start.json"
    pe = output_dir / "transforms_train_end.json"
    pc = output_dir / "transforms_train.json"
    save_json(ps, s)
    save_json(pe, e)
    combined = {k: v for k, v in s.items() if k != "frames"}
    combined["frames"] = s["frames"] + e["frames"]
    save_json(pc, combined)
    return {"start": ps, "end": pe, "combined": pc}


def save_refined_gt(
    model: R.ModelInfo,
    usd_path: Path,
    joint: dict[str, Any],
    params: R.RefineParams,
    metrics: dict[str, Any] | None,
    *,
    blender: Path | None = None,
    frames: int = 100,
    source_frame: float = 0.0,
    log_cb: Callable[[str], None] | None = None,
) -> dict[str, Any]:
    usd_path = Path(usd_path).resolve()
    if usd_path.suffix.casefold() not in R.SUPPORTED_USD_EXTS:
        raise ValueError(f"Save Refined GT 只支持 .usd/.usda/.usdc: {usd_path}")
    if not usd_path.is_file():
        raise FileNotFoundError(usd_path)
    blender = R.find_blender(blender)
    output_dir = sim_dir(model)
    work_root = model_work_dir(model.model_dir, "save_")
    cfg = params.to_config(joint)
    cfg["source_frame"] = float(source_frame)
    cfg["real_mapping"] = {
        "gt_start_from_real": R.real_label_for_state("start", params.swapped),
        "gt_end_from_real": R.real_label_for_state("end", params.swapped),
    }
    cfg_path = work_root / "final_config.json"
    save_json(cfg_path, cfg)

    tmp_root = Path(tempfile.mkdtemp(prefix="gt_candidate_", dir=str(work_root)))
    candidate = tmp_root / "gt_candidate"
    finalizer = R.TOOLS_ROOT / "usd_finalize_v7.py"
    try:
        R.run_capture([
            str(blender), "--background", "--factory-startup", "--python", str(finalizer), "--",
            "--usd", str(usd_path),
            "--output-root", str(candidate),
            "--config", str(cfg_path),
            "--source-frame", str(source_frame),
            "--angle-unit", params.angle_unit,
        ], log_cb, work_dir=work_root)
        validate_v7_export_files(candidate, log_cb)
        # Keep the source and state mapping with the exported joint. Rendering
        # uses the baked geometry and never needs a saved GUI transform.
        joint_file = candidate / "trans.json"
        motion = load_json(joint_file)
        motion["input"].update(
            usd=_relative(usd_path, model.model_dir),
            moving_body=joint.get("moving_body"),
            swapped=bool(params.swapped),
        )
        save_json(joint_file, motion)
        backup_gt(model.model_dir, log_cb)
        gt = output_dir / "gt"
        if gt.exists():
            shutil.rmtree(gt)
        shutil.copytree(candidate, gt)
        # Normalize material texture paths inside the primary GT output only.
        _fix_mtl_paths(gt, gt / "images")
        transforms = write_canonical_transforms(model.model_dir, model.real_dir, params.swapped, frames)
        disk_metrics = compute_disk_metrics(model, gt, params.swapped)
        R.log_line(log_cb, "保存后已从磁盘重新读取 GT/REAL 并复算 overlay metrics。")
        R.log_line(log_cb, f"Refined GT 已保存: {gt}")
        return {"gt": str(gt), "swapped": bool(params.swapped), "disk_metrics": disk_metrics,
                "transforms": {k: str(v) for k, v in transforms.items()}}
    finally:
        shutil.rmtree(tmp_root, ignore_errors=True)
        cleanup_model_work(work_root)


def saved_alignment(model, usd_path=None):
    """Discover renderable geometry without restoring the editor's settings."""
    gt = model.model_dir / "sim" / "gt"
    path = gt / "trans.json"
    if not path.is_file():
        return None
    for state in ("start", "end"):
        if not all((gt / state / f"{state}{suffix}").is_file() for suffix in (".obj", "_rotate.ply")):
            return None
    source = load_json(path)["input"]
    if source.get("usd"):
        usd = (model.model_dir / source["usd"]).resolve()
    elif len(model.usd_paths) == 1:
        usd = model.usd_paths[0].resolve()
    else:
        return None
    if usd_path is not None and usd != Path(usd_path).resolve():
        return None
    swapped = source.get("swapped")
    if swapped is None:
        # Older exports only identify the real view by its camera poses.
        saved = gt.parent / "transforms_train_start.json"
        if not saved.is_file():
            return None
        poses = [frame["transform_matrix"] for frame in load_json(saved)["frames"]]
        real = observed_transforms(model.real_dir)
        matches = [state for state, views in real.items()
                   if [f["transform_matrix"] for f in views["frames"][:len(poses)]] == poses]
        if not matches:
            return None
        swapped = matches == ["end"]
    return {"gt": str(gt), "usd": str(usd), "swapped": bool(swapped), "joint": source}


def render_refined_gt(model, *, alignment=None, blender=None, frames=None, engine=None, log_cb=None):
    from camera_views import build_manifest
    count = int(settings.CONFIG['frames_per_state'])
    frames = count if frames is None else int(frames)
    if not 1 <= frames <= count:
        raise ValueError('Render frame count outside configured range')
    alignment = alignment or saved_alignment(model)
    if alignment is None:
        raise ValueError('Save Refined GT before rendering')

    output_dir = sim_dir(model)
    gt = Path(alignment['gt'])
    work = model_work_dir(model.model_dir, 'render_')
    try:
        manifest = build_manifest(
            model, gt, alignment['swapped'], count,
            log=lambda message: R.log_line(log_cb, message)
        )
        manifest_path = work / 'cameras.json'
        candidate = work / 'images'
        save_json(manifest_path, manifest)

        # Blender writes directly to a temporary candidate inside this model's sim/.
        # No render artifacts are written to the user's OS-wide Temp directory.
        R.run_capture([
            str(R.find_blender(blender)), '--background', '--factory-startup',
            '--python-exit-code', '1',
            '--python', str(R.TOOLS_ROOT / 'blender_cam_verified.py'), '--',
            '--gt', str(gt), '--manifest', str(manifest_path),
            '--output', str(candidate), '--frames', str(frames),
            '--engine', engine or settings.CONFIG['render_engine']
        ], log_cb, work_dir=work)

        # Validate the complete candidate before replacing any previous render.
        for state in ('start', 'end'):
            expected = {
                frame['file_name']
                for frame in manifest['states'][state]['frames'][:frames]
            }
            for channel in ('rgba', 'depth'):
                folder = candidate / state / 'train' / channel
                actual = {
                    file.name for file in folder.glob('*.png')
                    if file.is_file() and file.stat().st_size > 0
                }
                if actual != expected:
                    raise RuntimeError(
                        f'Incomplete {state} {channel} output: '
                        f'expected {len(expected)}, found {len(actual)}'
                    )

        # A one-frame preview updates only that frame, retaining any complete
        # render already present. Full renders still replace each channel folder.
        for state in ('start', 'end'):
            for channel in ('rgba', 'depth'):
                source = candidate / state / 'train' / channel
                target = output_dir / state / 'train' / channel
                if frames == 1:
                    for frame in manifest['states'][state]['frames'][:frames]:
                        filename = frame['file_name']
                        copy_file_to_destination(source / filename, target / filename)
                    continue

                # Keep an old directory until its replacement is installed.
                target.parent.mkdir(parents=True, exist_ok=True)
                previous = work / 'previous' / state / 'train' / channel
                if target.exists():
                    previous.parent.mkdir(parents=True, exist_ok=True)
                    os.replace(target, previous)
                try:
                    os.replace(source, target)
                except Exception:
                    if previous.exists() and not target.exists():
                        target.parent.mkdir(parents=True, exist_ok=True)
                        os.replace(previous, target)
                    raise

        R.log_line(
            log_cb,
            f'Rendered {frames}+{frames} images into {model.name}/sim/start and {model.name}/sim/end'
        )
        return output_dir
    finally:
        cleanup_model_work(work)
