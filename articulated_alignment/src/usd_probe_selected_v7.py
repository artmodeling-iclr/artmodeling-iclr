#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Blender helper for V7 stage 2.

Exports the selected joint's source-frame STATIC / DYNAMIC / WHOLE meshes as real
triangle PLYs (not vertex-only samples), plus exact USD joint metadata.  Stage 2 then
uses Open3D surface sampling just like refine_real_and_prepare_gt.py.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
import usd_core_v7 as C
from pxr import Usd

VERSION = "7.0.0-selected-joint-source-mesh-probe"


def parse_args():
    argv = sys.argv
    raw = argv[argv.index("--") + 1:] if "--" in argv else []
    p = argparse.ArgumentParser()
    p.add_argument("--usd", required=True)
    p.add_argument("--out-dir", required=True)
    p.add_argument("--meta", required=True)
    p.add_argument("--joint-index", type=int, required=True)
    p.add_argument("--moving-body", choices=("body0", "body1"), required=True)
    p.add_argument("--source-frame", type=float, default=0.0)
    p.add_argument("--triangulate", action="store_true", default=True)
    return p.parse_args(raw)


def main():
    a = parse_args()
    usd = Path(a.usd).resolve()
    out_dir = Path(a.out_dir).resolve()
    meta_path = Path(a.meta).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    if not usd.is_file():
        raise FileNotFoundError(usd)

    C.clear_scene()
    imported = C.import_usd(usd)
    C.freeze_reference_frame(imported, a.source_frame)
    meshes = [o for o in imported if o.type == "MESH"]
    if not meshes:
        C.fail("USD 导入后没有 Mesh")

    stage = Usd.Stage.Open(str(usd))
    joints = C.read_joints(stage)
    selected = [j for j in joints if int(j["index"]) == int(a.joint_index)]
    if len(selected) != 1:
        C.fail(f"找不到唯一 joint index={a.joint_index}")
    j = selected[0]
    if j.get("cli") not in {"r", "p"}:
        C.fail("selected joint 不是 revolute/prismatic")
    low = float(j["low"])
    up = float(j["up"])
    if not (math.isfinite(low) and math.isfinite(up) and abs(up - low) > 1e-12):
        C.fail(f"joint limit 无效：low={j['low']} up={j['up']}")

    body_paths = set()
    for jj in joints:
        body_paths.update(jj.get("body0") or [])
        body_paths.update(jj.get("body1") or [])
    body_objects = C.find_body_objects(body_paths, imported)
    mesh_assignment, _ = C.assign_meshes_to_bodies(meshes, body_objects)
    graph = C.build_body_graph(joints)

    side = a.moving_body
    pivot, axis, frame_src = C.joint_frame_in_blender(j, body_objects, preferred_side=side)
    side_node = C.first_target(j, side) or C.WORLD_NODE
    comp = C.component_after_cut(graph, side_node, int(j["index"]))
    if C.WORLD_NODE in comp:
        C.fail(f"{side} 是 world/base side，不能作为 moving subtree")

    dyn = {m for m, b in mesh_assignment.items() if b in comp}
    for bp in comp:
        bo = body_objects.get(bp)
        if bo is None:
            continue
        stack = [bo]
        while stack:
            x = stack.pop()
            if x.type == "MESH" and x in meshes:
                dyn.add(x)
            stack.extend(list(x.children))
    sta = set(meshes) - dyn
    if not dyn or not sta:
        C.fail("selected joint dynamic/static 无法分离")

    I = np.eye(4, dtype=np.float64)
    for subset, filename in (
        ("static", "source_static.ply"),
        ("dynamic", "source_dynamic.ply"),
        ("all", "source_whole.ply"),
    ):
        verts, faces = C.collect_geometry_arrays(
            meshes, dyn, I, I, subset, triangulate=True
        )
        if len(verts) == 0:
            C.fail(f"{filename} 为空")
        C.write_ply(out_dir / filename, verts, faces, ascii_format=False)

    # The probe metadata lives in the system temp directory, which may be on
    # a different Windows drive from the USD asset. relpath() raises ValueError
    # across drive letters, so retain an absolute path in that case. This
    # metadata is temporary and is consumed immediately by the current run.
    import os
    try:
        usd_reference = os.path.relpath(usd, meta_path.parent).replace('\\', '/')
    except ValueError:
        usd_reference = usd.as_posix()

    meta = {
        "version": VERSION,
        "usd": usd_reference,
        "joint_index": int(j["index"]),
        "joint_name": str(j["name"]),
        "joint_type": str(j["cli"]),
        "moving_body": side,
        "low": low,
        "up": up,
        "pivot": [float(pivot.x), float(pivot.y), float(pivot.z)],
        "axis": [float(axis.x), float(axis.y), float(axis.z)],
        "frame_source": str(frame_src),
        "dynamic_meshes": sorted(o.name for o in dyn),
        "static_meshes": sorted(o.name for o in sta),
        "source_frame": float(a.source_frame),
        "source_static": "source_static.ply",
        "source_dynamic": "source_dynamic.ply",
        "source_whole": "source_whole.ply",
    }
    meta_path.parent.mkdir(parents=True, exist_ok=True)
    meta_path.write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
    C.log(
        f"V7 selected joint[{j['index']}] {j['name']} type={j['cli']} "
        f"moving={side} dyn={len(dyn)} sta={len(sta)}"
    )
    print("__GT_V7_SELECTED_PROBE__=" + str(meta_path), flush=True)


if __name__ == "__main__":
    main()
