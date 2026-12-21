#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""GT Pair V7 / Stage 2.

V7 only solves alignment for the *manually selected* joint.  It does not predict or
choose a joint, and it never uses ArtGS predicted axis files.

ArtGS mesh semantics are fixed and explicit:
    *_0.ply   = static
    *_1.ply   = dynamic
    *_-1.ply  = whole

Core V7 idea:
1) The selected joint is fixed by the user. Predicted ArtGS axis is never used.
2) Static geometry proposes global Sim(3) candidates using the successful refine logic:
   FPFH/RANSAC/FGR + multi-scale point-to-plane ICP.
3) Because cabinet static geometry can be 180-degree ambiguous, V7 keeps several
   near-best static hypotheses and explicitly adds 180-degree symmetry hypotheses.
   BOTH real dynamic states plus the exact selected USD joint kinematics then choose
   the final global orientation and q_base jointly.
4) There is one global scale+R+t and one q_base only. No per-state rigid correction.
5) GT start/end are generated directly from USD lowerLimit/upperLimit. Validation warns
   by default, but the best candidate is still saved.
"""
from __future__ import annotations

import argparse
import copy
import json
import math
import os
import shutil
import subprocess
import tempfile
import traceback
from pathlib import Path

import numpy as np
try:
    import open3d as o3d
except ImportError:
    raise SystemExit("缺少 open3d。请执行：python -m pip install open3d scipy")
try:
    from scipy.optimize import minimize_scalar
    from scipy.spatial import cKDTree
except ImportError:
    raise SystemExit("缺少 scipy。请执行：python -m pip install scipy")

VERSION = "7.0.0-manual-joint-joint-aware-global-registration"



def log(msg: str) -> None:
    print(f"[stage2_generate_gt_v7] {msg}", flush=True)


def norm(x) -> Path:
    return Path(os.path.expandvars(os.path.expanduser(str(x)))).resolve()


def qcmd(cmd) -> str:
    return subprocess.list2cmdline(cmd) if os.name == "nt" else " ".join(repr(x) for x in cmd)



def run_capture(cmd):
    log("执行：" + qcmd(cmd))
    r = subprocess.run(
        cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        encoding="utf-8",
        errors="replace",
    )
    print(r.stdout, end="" if r.stdout.endswith("\n") else "\n")
    if r.returncode != 0:
        raise RuntimeError(f"命令失败 returncode={r.returncode}")
    return r.stdout


# -----------------------------------------------------------------------------
# Mesh / point-cloud basics
# -----------------------------------------------------------------------------

def load_mesh(path: Path):
    mesh = o3d.io.read_triangle_mesh(str(path), enable_post_processing=False)
    if mesh is None or mesh.is_empty() or len(mesh.vertices) == 0:
        raise RuntimeError(f"Mesh 无法读取：{path}")
    if len(mesh.triangles) == 0:
        raise RuntimeError(f"Mesh 没有 triangles：{path}")
    return mesh


def mesh_sample(mesh, n: int):
    return mesh.sample_points_uniformly(number_of_points=max(100, int(n)))


def pcd_np(pcd) -> np.ndarray:
    return np.asarray(pcd.points, dtype=np.float64)


def make_pcd(points: np.ndarray):
    p = o3d.geometry.PointCloud()
    arr = np.asarray(points, dtype=np.float64)
    p.points = o3d.utility.Vector3dVector(arr)
    return p


def transform_pcd(pcd, T):
    out = copy.deepcopy(pcd)
    out.transform(np.asarray(T, dtype=np.float64))
    return out


def apply_tf(points: np.ndarray, T: np.ndarray) -> np.ndarray:
    points = np.asarray(points, dtype=np.float64)
    if len(points) == 0:
        return points.copy()
    return points @ T[:3, :3].T + T[:3, 3]


def normalize(v):
    v = np.asarray(v, dtype=np.float64).reshape(3)
    n = float(np.linalg.norm(v))
    if n < 1e-12:
        raise ValueError("degenerate vector")
    return v / n


def bbox_diag_points(points: np.ndarray) -> float:
    p = np.asarray(points, dtype=np.float64)
    if len(p) == 0:
        return 1.0
    lo = np.quantile(p, 0.01, axis=0)
    hi = np.quantile(p, 0.99, axis=0)
    return max(float(np.linalg.norm(hi - lo)), 1e-9)


def robust_extent(points: np.ndarray) -> np.ndarray:
    p = np.asarray(points, dtype=np.float64)
    c = np.median(p, axis=0)
    x = p - c
    cov = x.T @ x / max(1, len(x) - 1)
    vals, V = np.linalg.eigh(cov)
    V = V[:, np.argsort(vals)[::-1]]
    q = x @ V
    e = np.quantile(q, 0.98, axis=0) - np.quantile(q, 0.02, axis=0)
    return np.maximum(np.sort(e), 1e-9)


def pair_distance_scale(src: np.ndarray, dst: np.ndarray, seed=7001) -> float:
    rng = np.random.default_rng(seed)
    def qdist(x):
        n = len(x)
        if n < 20:
            return None
        m = min(50000, max(5000, n * 8))
        i = rng.integers(0, n, size=m)
        j = rng.integers(0, n, size=m)
        d = np.linalg.norm(x[i] - x[j], axis=1)
        d = d[np.isfinite(d) & (d > 1e-9)]
        if len(d) < 100:
            return None
        return np.quantile(d, [0.35, 0.50, 0.70])
    a = qdist(src)
    b = qdist(dst)
    if a is None or b is None:
        return float("nan")
    ratios = b / np.maximum(a, 1e-12)
    return float(np.median(ratios))


# -----------------------------------------------------------------------------
# Registration logic copied in structure from the user's successful refine script
# -----------------------------------------------------------------------------

def estimate_normals(pcd, radius):
    out = copy.deepcopy(pcd)
    out.estimate_normals(
        o3d.geometry.KDTreeSearchParamHybrid(radius=float(radius), max_nn=60)
    )
    return out


def preprocess_fpfh(pcd, voxel):
    down = pcd.voxel_down_sample(float(voxel))
    if len(down.points) < 30:
        raise RuntimeError(f"Too few FPFH points: {len(down.points)}")
    down.estimate_normals(
        o3d.geometry.KDTreeSearchParamHybrid(radius=float(voxel) * 3.0, max_nn=60)
    )
    feat = o3d.pipelines.registration.compute_fpfh_feature(
        down,
        o3d.geometry.KDTreeSearchParamHybrid(radius=float(voxel) * 6.0, max_nn=120),
    )
    return down, feat


def centroid_init(source, target):
    T = np.eye(4, dtype=np.float64)
    T[:3, 3] = np.mean(pcd_np(target), axis=0) - np.mean(pcd_np(source), axis=0)
    return T


def global_candidates(source, target, voxel, include_identity=True):
    out = []
    if include_identity:
        out.append(("identity", np.eye(4, dtype=np.float64)))
    out.append(("centroid", centroid_init(source, target)))
    try:
        sd, sf = preprocess_fpfh(source, voxel)
        td, tf = preprocess_fpfh(target, voxel)
        dist = float(voxel) * 3.0
        rr = o3d.pipelines.registration.registration_ransac_based_on_feature_matching(
            sd, td, sf, tf, True, dist,
            o3d.pipelines.registration.TransformationEstimationPointToPoint(False),
            4,
            [
                o3d.pipelines.registration.CorrespondenceCheckerBasedOnEdgeLength(0.80),
                o3d.pipelines.registration.CorrespondenceCheckerBasedOnDistance(dist),
            ],
            o3d.pipelines.registration.RANSACConvergenceCriteria(150000, 0.999),
        )
        out.append(("ransac", rr.transformation))
        option = o3d.pipelines.registration.FastGlobalRegistrationOption(
            maximum_correspondence_distance=dist
        )
        fr = o3d.pipelines.registration.registration_fgr_based_on_feature_matching(
            sd, td, sf, tf, option
        )
        out.append(("fgr", fr.transformation))
    except Exception as exc:
        log(f"[WARN] feature registration: {exc}")
    return out


def multiscale_icp(source, target, init_T, voxel):
    T = np.asarray(init_T, dtype=np.float64)
    for factor, corr_factor, iters in (
        (1.0, 3.0, 100),
        (0.5, 2.0, 80),
        (0.25, 1.5, 60),
    ):
        v = max(float(voxel) * factor, 0.001)
        s = estimate_normals(source.voxel_down_sample(v), v * 3.0)
        t = estimate_normals(target.voxel_down_sample(v), v * 3.0)
        r = o3d.pipelines.registration.registration_icp(
            s, t, v * corr_factor, T,
            o3d.pipelines.registration.TransformationEstimationPointToPlane(),
            o3d.pipelines.registration.ICPConvergenceCriteria(
                relative_fitness=1e-8, relative_rmse=1e-8, max_iteration=iters
            ),
        )
        T = r.transformation
    return T


def robust_cd(a, b, trim_ratio):
    a = np.asarray(a, dtype=np.float64)
    b = np.asarray(b, dtype=np.float64)
    tb = cKDTree(b)
    d1, _ = tb.query(a, k=1, workers=-1)
    ta = cKDTree(a)
    d2, _ = ta.query(b, k=1, workers=-1)
    def m(v):
        v = v ** 2
        if trim_ratio > 0:
            keep = max(1, int(len(v) * (1.0 - trim_ratio)))
            v = np.partition(v, keep - 1)[:keep]
        return float(v.mean())
    return (m(d1) + m(d2)) * 1000.0


def eval_reg(source, target, T, threshold):
    r = o3d.pipelines.registration.evaluate_registration(
        source, target, float(threshold), np.asarray(T, dtype=np.float64)
    )
    return float(r.fitness), float(r.inlier_rmse)


def register_pcds(source, target, *, voxel, trim_ratio, include_identity=True):
    results = []
    for method, T0 in global_candidates(source, target, voxel, include_identity=include_identity):
        try:
            T = multiscale_icp(source, target, T0, voxel)
            moved = transform_pcd(source, T)
            cd = robust_cd(pcd_np(moved), pcd_np(target), trim_ratio)
            fitness, rmse = eval_reg(source, target, T, max(voxel * 1.5, 0.008))
            score = cd / max(fitness, 0.05)
            results.append({
                "method": method,
                "T": T,
                "fitness": fitness,
                "rmse": rmse,
                "cd": cd,
                "score": score,
            })
        except Exception as exc:
            log(f"[WARN] {method}: {exc}")
    if not results:
        raise RuntimeError("No registration result")
    results.sort(key=lambda x: x["score"])
    return results[0], results


# -----------------------------------------------------------------------------
# Uniform-scale + static-only global registration
# -----------------------------------------------------------------------------

def estimate_scale_candidates(src_pts, target_pts, explicit_scale=None):
    if explicit_scale is not None:
        if explicit_scale <= 0:
            raise ValueError("--scale 必须 > 0")
        return [float(explicit_scale)]
    ratios = []
    try:
        es = robust_extent(src_pts)
        et = robust_extent(target_pts)
        ratios.extend((et / es).tolist())
        ratios.append(float(np.exp(np.mean(np.log(et / es)))))
    except Exception:
        pass
    ratios.append(bbox_diag_points(target_pts) / bbox_diag_points(src_pts))
    p = pair_distance_scale(src_pts, target_pts)
    if np.isfinite(p) and p > 0:
        ratios.append(p)
    ratios = [float(x) for x in ratios if np.isfinite(x) and x > 1e-8]
    base = float(np.median(ratios)) if ratios else 1.0
    vals = [base * f for f in (0.88, 0.94, 1.0, 1.06, 1.12)] + [1.0]
    out = []
    for v in sorted(vals):
        if not out or abs(math.log(v / out[-1])) > 0.018:
            out.append(float(v))
    return out


def static_pair_score(src_scaled_pts, rs_pts, re_pts, T, voxel, trim_ratio):
    src = make_pcd(src_scaled_pts)
    moved = apply_tf(src_scaled_pts, T)
    target_union = np.concatenate([rs_pts, re_pts], axis=0)
    cd = robust_cd(moved, target_union, trim_ratio)
    # Use both static observations separately; source->real fitness is useful because
    # these are static scans of the same physical surfaces.
    fs, rms = eval_reg(src, make_pcd(rs_pts), T, max(voxel * 1.5, 0.008))
    fe, rme = eval_reg(src, make_pcd(re_pts), T, max(voxel * 1.5, 0.008))
    fitness = 0.5 * (fs + fe)
    rmse = 0.5 * (rms + rme)
    return {
        "score": float(cd / max(fitness, 0.05)),
        "cd": float(cd),
        "fitness": float(fitness),
        "rmse": float(rmse),
    }


def pca_axes_points(points: np.ndarray) -> np.ndarray:
    pts = np.asarray(points, dtype=np.float64)
    c = pts - np.mean(pts, axis=0)
    cov = (c.T @ c) / max(1, len(c) - 1)
    vals, vecs = np.linalg.eigh(cov)
    axes = vecs[:, np.argsort(vals)[::-1]]
    if np.linalg.det(axes) < 0:
        axes[:, -1] *= -1.0
    return axes


def rotation_pi(axis: np.ndarray) -> np.ndarray:
    a = normalize(axis)
    return 2.0 * np.outer(a, a) - np.eye(3, dtype=np.float64)


def post_rotate_T_about_center(T: np.ndarray, R_extra: np.ndarray, center: np.ndarray) -> np.ndarray:
    H = np.eye(4, dtype=np.float64)
    H[:3, :3] = np.asarray(R_extra, dtype=np.float64)
    c = np.asarray(center, dtype=np.float64).reshape(3)
    H[:3, 3] = c - H[:3, :3] @ c
    return H @ np.asarray(T, dtype=np.float64)


def rotation_distance_deg(Ta: np.ndarray, Tb: np.ndarray) -> float:
    R = np.asarray(Ta)[:3, :3] @ np.asarray(Tb)[:3, :3].T
    x = float(np.clip((np.trace(R) - 1.0) * 0.5, -1.0, 1.0))
    return math.degrees(math.acos(x))


def diverse_static_pool(rows, max_count=12):
    rows = sorted(rows, key=lambda x: x["score"])
    out = []
    for row in rows:
        duplicate = False
        for q in out:
            if abs(math.log(row["scale"] / q["scale"])) < 0.01 and rotation_distance_deg(row["T"], q["T"]) < 8.0:
                duplicate = True
                break
        if duplicate:
            continue
        out.append(row)
        if len(out) >= int(max_count):
            break
    return out


def solve_static_sim3(source_static_mesh, real_start_static_mesh, real_end_static_mesh,
                      *, static_samples, voxel, trim_ratio, explicit_scale=None):
    src_pcd_a = mesh_sample(source_static_mesh, max(static_samples // 2, 30000))
    src_pcd_b = mesh_sample(source_static_mesh, max(static_samples // 2, 30000))
    rs_pcd = mesh_sample(real_start_static_mesh, max(static_samples // 2, 30000))
    re_pcd = mesh_sample(real_end_static_mesh, max(static_samples // 2, 30000))
    src_pts = pcd_np(src_pcd_a)
    src_pts_b = pcd_np(src_pcd_b)
    rs_pts = pcd_np(rs_pcd)
    re_pts = pcd_np(re_pcd)
    target_pts = np.concatenate([rs_pts, re_pts], axis=0)

    scales = estimate_scale_candidates(src_pts, target_pts, explicit_scale)
    log("static scale 候选：" + ", ".join(f"{x:.9g}" for x in scales))
    candidates = []
    for si, scale in enumerate(scales, 1):
        scaled_pts = src_pts * scale
        scaled = make_pcd(scaled_pts)
        initials = []
        for label, target in (("real_start_static", rs_pcd), ("real_end_static", re_pcd)):
            try:
                _best, all_regs = register_pcds(
                    scaled, target, voxel=voxel, trim_ratio=trim_ratio, include_identity=False
                )
                # Keep all successful global methods, not only the static winner.
                for r in all_regs:
                    initials.append((label + "/" + r["method"], r["T"]))
            except Exception as exc:
                log(f"scale={scale:.8g} {label} global registration failed: {exc}")
        for method, T0 in initials:
            try:
                src_joint = make_pcd(np.concatenate([scaled_pts, src_pts_b * scale], axis=0))
                tgt_joint = make_pcd(target_pts)
                T = multiscale_icp(src_joint, tgt_joint, T0, voxel)
                met = static_pair_score(scaled_pts, rs_pts, re_pts, T, voxel, trim_ratio)
                candidates.append({"scale": scale, "T": T, "method": method, **met})
            except Exception as exc:
                log(f"scale={scale:.8g} joint refine failed: {exc}")
        rows = [x for x in candidates if abs(x["scale"] - scale) < 1e-12]
        if rows:
            b = min(rows, key=lambda x: x["score"])
            log(f"  scale[{si}/{len(scales)}]={scale:.9g} score={b['score']:.7g} fitness={b['fitness']:.5f} rmse={b['rmse']:.7g} method={b['method']}")

    if not candidates:
        raise RuntimeError("static 全局配准失败：没有任何 scale/FPFH/RANSAC/FGR 候选成功")
    candidates.sort(key=lambda x: x["score"])
    best = candidates[0]

    # Refine scale around several orientation-diverse static candidates, not just one.
    seed_rows = diverse_static_pool(candidates, max_count=6)
    target_center = np.mean(target_pts, axis=0)
    local = []
    for seed_i, seed in enumerate(seed_rows):
        R = seed["T"][:3, :3].copy()
        for f in (0.97, 0.985, 1.0, 1.015, 1.03):
            scale = seed["scale"] * f
            pts = src_pts * scale
            T0 = np.eye(4, dtype=np.float64)
            T0[:3, :3] = R
            T0[:3, 3] = target_center - R @ np.mean(pts, axis=0)
            try:
                src_joint = make_pcd(np.concatenate([pts, src_pts_b * scale], axis=0))
                tgt_joint = make_pcd(target_pts)
                T = multiscale_icp(src_joint, tgt_joint, T0, voxel)
                met = static_pair_score(pts, rs_pts, re_pts, T, voxel, trim_ratio)
                local.append({"scale": scale, "T": T, "method": f"local_scale_seed{seed_i}", **met})
            except Exception:
                pass

    # Explicit 180-degree alternatives. Static can be symmetric; dynamic will decide later.
    base_rows = diverse_static_pool(candidates + local, max_count=8)
    target_axes = pca_axes_points(target_pts)
    axes = [target_axes[:, i] for i in range(3)] + [
        np.array([1.0, 0.0, 0.0]),
        np.array([0.0, 1.0, 0.0]),
        np.array([0.0, 0.0, 1.0]),
    ]
    symmetry_rows = []
    for seed_i, seed in enumerate(base_rows):
        scale = float(seed["scale"])
        pts = src_pts * scale
        src_joint = make_pcd(np.concatenate([pts, src_pts_b * scale], axis=0))
        tgt_joint = make_pcd(target_pts)
        for axis_i, ax in enumerate(axes):
            T0 = post_rotate_T_about_center(seed["T"], rotation_pi(ax), target_center)
            try:
                T = multiscale_icp(src_joint, tgt_joint, T0, voxel)
                met = static_pair_score(pts, rs_pts, re_pts, T, voxel, trim_ratio)
                symmetry_rows.append({"scale": scale, "T": T, "method": f"sym180_seed{seed_i}_axis{axis_i}", **met})
            except Exception:
                pass

    all_rows = candidates + local + symmetry_rows
    all_rows.sort(key=lambda x: x["score"])
    best = all_rows[0]
    pool0 = diverse_static_pool(all_rows, max_count=16)
    score_cut = best["score"] * 3.0 + 1e-12
    fit_cut = max(0.30, best["fitness"] - 0.30)
    pool = [x for x in pool0 if x["score"] <= score_cut and x["fitness"] >= fit_cut]
    if not pool:
        pool = [best]

    best = dict(best)
    best["candidate_pool"] = pool
    log("================ V7 STATIC GLOBAL ALIGNMENT CANDIDATES ================")
    for i, row in enumerate(pool, 1):
        log(f"static#{i}: scale={row['scale']:.12g} score={row['score']:.8g} fitness={row['fitness']:.6f} rmse={row['rmse']:.8g} method={row['method']}")
    log("static 只产生候选；最终方向会由 selected joint 的两个 dynamic 状态一起决定。")
    return best


# -----------------------------------------------------------------------------
# Selected-joint exact kinematic state fitting: solve ONE q_base, no post-warp
# -----------------------------------------------------------------------------

def rotate_points(points, pivot, axis, angle_rad):
    p = np.asarray(points, dtype=np.float64)
    a = normalize(axis)
    x = p - pivot
    c = math.cos(angle_rad)
    s = math.sin(angle_rad)
    # Rodrigues for row vectors.
    return pivot + x * c + np.cross(a, x) * s + a * (x @ a)[:, None] * (1.0 - c)


def move_dynamic(points, *, jt, value, base_value, pivot, axis, angle_unit, moving_body):
    sign = 1.0 if moving_body == "body1" else -1.0
    delta = (float(value) - float(base_value)) * sign
    if jt == "r":
        angle = math.radians(delta) if angle_unit == "deg" else delta
        return rotate_points(points, np.asarray(pivot), np.asarray(axis), angle)
    return np.asarray(points, dtype=np.float64) + normalize(axis)[None, :] * delta


def trim_rmse_real_to_sim(real_pts, sim_pts, trim=0.95):
    tree = cKDTree(sim_pts)
    d, _ = tree.query(real_pts, k=1, workers=-1)
    keep = max(1, int(len(d) * float(trim)))
    d = np.partition(d, keep - 1)[:keep]
    return float(np.sqrt(np.mean(d * d)))


def aligned_geometry_metrics(real_pts, sim_pts, model_diag, threshold):
    tree_s = cKDTree(sim_pts)
    dr, _ = tree_s.query(real_pts, k=1, workers=-1)
    tree_r = cKDTree(real_pts)
    ds, _ = tree_r.query(sim_pts, k=1, workers=-1)
    keep_r = max(1, int(len(dr) * 0.95))
    keep_s = max(1, int(len(ds) * 0.90))
    rr = np.partition(dr, keep_r - 1)[:keep_r]
    ss = np.partition(ds, keep_s - 1)[:keep_s]
    rmse_real = float(np.sqrt(np.mean(rr * rr)))
    rmse_sym = 0.5 * (rmse_real + float(np.sqrt(np.mean(ss * ss))))
    cov_real = float(np.mean(dr <= threshold))
    cov_sim = float(np.mean(ds <= threshold))
    return {
        "rmse_real": rmse_real,
        "rmse_sym": rmse_sym,
        "rmse_real_pct": 100.0 * rmse_real / max(model_diag, 1e-12),
        "rmse_sym_pct": 100.0 * rmse_sym / max(model_diag, 1e-12),
        "coverage_real": cov_real,
        "coverage_sim": cov_sim,
        "p95_real_pct": 100.0 * float(np.quantile(dr, 0.95)) / max(model_diag, 1e-12),
    }


def solve_joint_base(meta, source_dynamic_mesh, source_static_mesh, real_meshes, global_scale, global_T,
                     *, dynamic_samples, whole_samples, angle_unit, fixed_base=None,
                     base_search_extension=0.50, grid_steps=81, do_refine=True, quiet=False):
    # q_base is one-dimensional, so 12k surface samples are enough for the search;
    # the final exported PLY is validated again at much higher density.
    fit_dyn = min(int(dynamic_samples), 12000)
    fit_whole = min(int(whole_samples), 12000)
    dyn_src = pcd_np(mesh_sample(source_dynamic_mesh, fit_dyn))
    sta_src = pcd_np(mesh_sample(source_static_mesh, max(fit_whole, 12000)))
    sta_global = apply_tf(sta_src * global_scale, global_T)

    real_dyn = {
        "start": pcd_np(mesh_sample(real_meshes["start_dynamic"], fit_dyn)),
        "end": pcd_np(mesh_sample(real_meshes["end_dynamic"], fit_dyn)),
    }
    real_whole = {
        "start": pcd_np(mesh_sample(real_meshes["start_whole"], fit_whole)),
        "end": pcd_np(mesh_sample(real_meshes["end_whole"], fit_whole)),
    }
    model_diag = bbox_diag_points(np.concatenate([real_whole["start"], real_whole["end"]], axis=0))
    threshold = max(model_diag * 0.03, 1e-6)

    jt = meta["joint_type"]
    low = float(meta["low"])
    up = float(meta["up"])
    pivot = np.asarray(meta["pivot"], dtype=np.float64)
    axis = normalize(meta["axis"])
    side = meta["moving_body"]

    def sim_state(value, base):
        d = move_dynamic(
            dyn_src, jt=jt, value=value, base_value=base,
            pivot=pivot, axis=axis, angle_unit=angle_unit, moving_body=side,
        )
        d = apply_tf(d * global_scale, global_T)
        # whole comparison only needs a surface point union; static is invariant.
        if len(sta_global) > fit_whole:
            rng = np.random.default_rng(9100)
            s = sta_global[rng.choice(len(sta_global), fit_whole, replace=False)]
        else:
            s = sta_global
        w = np.concatenate([s, d], axis=0)
        return d, w

    cache = {}
    def state_pair(base, swapped):
        key = (round(float(base), 10), bool(swapped))
        if key in cache:
            return cache[key]
        dl, wl = sim_state(low, base)
        du, wu = sim_state(up, base)
        lo_label = "end" if swapped else "start"
        up_label = "start" if swapped else "end"
        md0 = aligned_geometry_metrics(real_dyn[lo_label], dl, model_diag, threshold)
        md1 = aligned_geometry_metrics(real_dyn[up_label], du, model_diag, threshold)
        mw0 = aligned_geometry_metrics(real_whole[lo_label], wl, model_diag, threshold)
        mw1 = aligned_geometry_metrics(real_whole[up_label], wu, model_diag, threshold)
        # Authoritative objective is REAL->GT geometry.  Whole is secondary because real
        # whole reconstruction can be incomplete; no per-state rigid correction is allowed.
        err = (
            0.38 * md0["rmse_real_pct"] +
            0.38 * md1["rmse_real_pct"] +
            0.08 * mw0["rmse_real_pct"] +
            0.08 * mw1["rmse_real_pct"] +
            4.0 * (1.0 - md0["coverage_real"]) +
            4.0 * (1.0 - md1["coverage_real"])
        )
        row = {
            "base_value": float(base),
            "swapped": bool(swapped),
            "score": float(err),
            "low_dynamic": md0,
            "up_dynamic": md1,
            "low_whole": mw0,
            "up_whole": mw1,
        }
        cache[key] = row
        return row

    if fixed_base is not None:
        rows = [state_pair(float(fixed_base), False), state_pair(float(fixed_base), True)]
        rows.sort(key=lambda x: x["score"])
        return rows[0]

    span = abs(up - low)
    if span < 1e-12:
        raise RuntimeError("selected joint lower/upper limit 相同")
    lo_search = min(low, up) - span * float(base_search_extension)
    hi_search = max(low, up) + span * float(base_search_extension)
    grid = np.linspace(lo_search, hi_search, max(9, int(grid_steps)))
    rows = []
    for swapped in (False, True):
        coarse = [state_pair(float(b), swapped) for b in grid]
        coarse.sort(key=lambda x: x["score"])
        best = coarse[0]
        # Bounded 1D refinement around the nearest grid interval.
        idx = int(np.argmin(np.abs(grid - best["base_value"])))
        a = float(grid[max(0, idx - 2)])
        b = float(grid[min(len(grid) - 1, idx + 2)])
        if do_refine and b > a + 1e-12:
            try:
                res = minimize_scalar(
                    lambda x: state_pair(float(x), swapped)["score"],
                    bounds=(a, b), method="bounded",
                    options={"xatol": span * 1e-5, "maxiter": 80},
                )
                best = state_pair(float(res.x), swapped)
            except Exception as exc:
                log(f"q_base local refine warning: {exc}")
        rows.append(best)
    rows.sort(key=lambda x: x["score"])
    best = rows[0]
    if not quiet:
        log("================ V7 DIRECT JOINT POSE ================")
        log(f"q_base={best['base_value']:.12g}, swapped={best['swapped']}, score={best['score']:.7g}")
        log("没有 start/end dynamic rigid correction；最终 PLY 直接按 lowerLimit/upLimit + q_base 从 USD 关节运动生成。")
    return best


def solve_global_and_joint_pose(meta, source_dynamic_mesh, source_static_mesh, real_meshes,
                                static_best, *, dynamic_samples, whole_samples, angle_unit,
                                fixed_base=None, base_search_extension=0.50):
    pool = list(static_best.get("candidate_pool") or [static_best])[:12]
    rows = []
    best_static_score = min(float(x["score"]) for x in pool)
    log("================ V7 JOINT-AWARE GLOBAL ORIENTATION ================")
    for i, cand in enumerate(pool, 1):
        try:
            pose = solve_joint_base(
                meta, source_dynamic_mesh, source_static_mesh, real_meshes,
                cand["scale"], cand["T"],
                dynamic_samples=min(int(dynamic_samples), 7000),
                whole_samples=min(int(whole_samples), 6000),
                angle_unit=angle_unit, fixed_base=fixed_base,
                base_search_extension=base_search_extension,
                grid_steps=31, do_refine=False, quiet=True,
            )
        except Exception as exc:
            log(f"joint-aware candidate#{i} failed: {exc}")
            continue
        static_rel = float(cand["score"]) / max(best_static_score, 1e-12)
        combined = float(pose["score"]) + 0.20 * static_rel
        rows.append({"static": cand, "pose": pose, "combined": combined})
        log(f"joint-aware#{i}: total={combined:.7g} dynamicPose={pose['score']:.7g} staticRel={static_rel:.4f} q_base={pose['base_value']:.8g} swapped={pose['swapped']} method={cand['method']}")
    if not rows:
        raise RuntimeError("V7 joint-aware 全局方向选择失败")
    rows.sort(key=lambda x: x["combined"])
    cand = rows[0]["static"]
    pose = solve_joint_base(
        meta, source_dynamic_mesh, source_static_mesh, real_meshes,
        cand["scale"], cand["T"],
        dynamic_samples=dynamic_samples, whole_samples=whole_samples,
        angle_unit=angle_unit, fixed_base=fixed_base,
        base_search_extension=base_search_extension,
        grid_steps=81, do_refine=True, quiet=False,
    )
    log("================ V7 SELECTED GLOBAL + JOINT ================")
    log(f"scale={cand['scale']:.12g}, method={cand['method']}, staticScore={cand['score']:.7g}, q_base={pose['base_value']:.12g}, swapped={pose['swapped']}, dynamicScore={pose['score']:.7g}")
    return cand, pose, rows


# -----------------------------------------------------------------------------
# Real file semantics and output validation
# -----------------------------------------------------------------------------

def load_real_meshes(mesh_dir: Path):
    # This is the corrected ArtGS semantic mapping confirmed by the user's refine code.
    paths = {
        "start_static": mesh_dir / "start_0.ply",
        "start_dynamic": mesh_dir / "start_1.ply",
        "start_whole": mesh_dir / "start_-1.ply",
        "end_static": mesh_dir / "end_0.ply",
        "end_dynamic": mesh_dir / "end_1.ply",
        "end_whole": mesh_dir / "end_-1.ply",
    }
    missing = [str(p) for p in paths.values() if not p.is_file()]
    if missing:
        raise FileNotFoundError("V7 需要完整 ArtGS 六个 PLY（0=static,1=dynamic,-1=whole）：\n" + "\n".join(missing))
    return {k: load_mesh(p) for k, p in paths.items()}


def sample_file(path: Path, n: int):
    return pcd_np(mesh_sample(load_mesh(path), n))


def validate_export(gt_candidate: Path, real_meshes, swapped, *, samples, max_error_pct, min_coverage):
    labels = {
        "start": "end" if swapped else "start",
        "end": "start" if swapped else "end",
    }
    rw_s = pcd_np(mesh_sample(real_meshes["start_whole"], samples))
    rw_e = pcd_np(mesh_sample(real_meshes["end_whole"], samples))
    model_diag = bbox_diag_points(np.concatenate([rw_s, rw_e], axis=0))
    threshold = model_diag * float(max_error_pct) / 100.0
    rows = []
    for state in ("start", "end"):
        real_label = labels[state]
        for part, suffix in (("static", "static_rotate"), ("dynamic", "dynamic_rotate"), ("whole", "rotate")):
            rp = pcd_np(mesh_sample(real_meshes[f"{real_label}_{part}"], samples))
            gp = sample_file(gt_candidate / state / f"{state}_{suffix}.ply", samples * 2)
            m = aligned_geometry_metrics(rp, gp, model_diag, threshold)
            m.update({"state": state, "real_label": real_label, "part": part})
            rows.append(m)

    log("================ V7 POST-EXPORT VALIDATION ================")
    ok = True
    for r in rows:
        good = r["coverage_real"] >= min_coverage and r["rmse_real_pct"] <= max_error_pct
        ok &= good
        log(
            f"{r['state']:5s}/{r['part']:7s} <- REAL {r['real_label']:5s}: "
            f"coverage={r['coverage_real']*100:6.2f}%  "
            f"RMSE95={r['rmse_real_pct']:6.3f}%diag  "
            f"P95={r['p95_real_pct']:6.3f}%diag  {'PASS' if good else 'FAIL'}"
        )
    return ok, rows, model_diag


# -----------------------------------------------------------------------------
# Transforms / output helpers
# -----------------------------------------------------------------------------

def load_json(p):
    return json.loads(p.read_text(encoding="utf-8"))


def save_json(p, x):
    p.write_text(json.dumps(x, ensure_ascii=False, indent=4), encoding="utf-8")


def split_combined(payload):
    s, e = [], []
    for fr in payload.get("frames", []):
        txt = str(fr.get("file_path", "")).replace("\\", "/").lower()
        tv = fr.get("time")
        if txt.startswith("start/") or "/start/" in "/" + txt:
            s.append(fr)
        elif txt.startswith("end/") or "/end/" in "/" + txt:
            e.append(fr)
        elif tv is not None:
            try:
                (s if float(tv) <= 0.5 else e).append(fr)
            except Exception:
                pass
    if not s or not e:
        raise RuntimeError("transforms_train.json 无法区分 observed start/end")
    b = {k: copy.deepcopy(v) for k, v in payload.items() if k != "frames"}
    c = copy.deepcopy(b)
    b["frames"] = copy.deepcopy(s)
    c["frames"] = copy.deepcopy(e)
    return b, c
