#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Blender 内部核心（V7）：
- USD 导入后保持原始整体世界位姿，不直接修改源对象 matrix_world。
- 用 USD Physics body/joint 语义建立刚体图；每次只测试一个可动 joint。
- USD lowerLimit -> canonical GT start；upperLimit -> canonical GT end。
- 真机 start/end 文件名只当 observed label，自动判断是否写反。
- ArtGS 语义由 V7 上层固定为：*_0=static、*_1=dynamic、*_-1=whole。
- 上层只用 static 求全局位姿；selected joint 的 low/up 直接按 USD 运动学导出。
- 最终所有 OBJ/PLY 都从“世界坐标烘焙副本”导出，避免父子层级/局部矩阵导致模型散开。
- GT 目录严格保持旧格式：
    start/start.obj + start_rotate/dynamic/static PLY,
    end/end.obj + end_rotate/dynamic/static PLY,
    images/, axis_rotate.ply / axis_rotate_oppo.ply, trans.json（V7 对 prismatic 也使用该文件名）。
  不生成 URDF、meshes 目录、调试 report。

V7 的 joint-color / selected-joint probe / finalizer 共同复用这里的 USD Physics 与世界坐标烘焙逻辑。
"""
from __future__ import annotations

import argparse
import itertools
import json
import math
import os
import re
import struct
import sys
import traceback
from collections import defaultdict, deque
from contextlib import contextmanager
from pathlib import Path
import tempfile
from typing import Any, Iterable, Sequence
import uuid

import bpy
import numpy as np
from mathutils import Matrix, Quaternion, Vector, kdtree

try:
    from pxr import Gf, Usd, UsdGeom, UsdPhysics
except Exception as exc:  # Blender 应自带 pxr
    raise RuntimeError(f"Blender Python 无法导入 pxr：{exc}")

VERSION = "6.0.0-manual-joint-direct-limit-pose"
WORLD_NODE = "__WORLD__"
OBJ_FORWARD_AXIS = "NEGATIVE_Z"
OBJ_UP_AXIS = "Y"


def log(msg: str) -> None:
    print(f"[gt_v7] {msg}", flush=True)


def fail(msg: str) -> "NoReturn":
    raise RuntimeError(msg)


def operator_kwargs(operator: Any, **kwargs: Any) -> dict[str, Any]:
    try:
        supported = {prop.identifier for prop in operator.get_rna_type().properties}
        return {k: v for k, v in kwargs.items() if k in supported}
    except Exception:
        return kwargs


def parse_args() -> argparse.Namespace:
    argv = sys.argv
    raw = argv[argv.index("--") + 1:] if "--" in argv else []
    p = argparse.ArgumentParser(description="USD pair GT V7 internal core")
    p.add_argument("--usd", required=True)
    p.add_argument("--real-start", required=True)
    p.add_argument("--real-end", required=True)
    p.add_argument("--real-start-dynamic")
    p.add_argument("--real-start-static")
    p.add_argument("--real-end-dynamic")
    p.add_argument("--real-end-static")
    p.add_argument("--real-axis-r")
    p.add_argument("--real-axis-p")
    p.add_argument("--output-root", required=True)
    p.add_argument("--source-frame", type=float, default=0.0)
    p.add_argument("--base-value", type=float, default=0.0)
    p.add_argument("--angle-unit", choices=("deg", "rad"), default="deg")
    p.add_argument("--body", choices=("auto", "body0", "body1"), default="auto")
    p.add_argument("--joint-index", action="append", type=int, default=[])
    p.add_argument("--match-samples", type=int, default=3500)
    p.add_argument("--real-samples", type=int, default=7000)
    p.add_argument("--coarse-samples", type=int, default=700)
    p.add_argument("--icp-samples", type=int, default=18000)
    p.add_argument("--icp-coarse-samples", type=int, default=1800)
    p.add_argument("--match-iter", type=int, default=9)
    p.add_argument("--icp-iter", type=int, default=50)
    p.add_argument("--trim", type=float, default=0.80)
    p.add_argument("--part-weight", type=float, default=0.78,
                   help="存在真机 _1/-1 PLY 时，dynamic/static 对 joint 选择的总权重")
    p.add_argument("--scale", type=float, default=None, help="显式 USD->真机统一缩放；省略时自动估计")
    p.add_argument("--scale-min", type=float, default=1e-4)
    p.add_argument("--scale-max", type=float, default=1e4)
    p.add_argument("--no-scale-refine", action="store_true", help="关闭选中 joint 后利用 static 部分的小范围缩放细化")
    p.add_argument("--ascii-ply", action="store_true")
    p.add_argument("--no-triangulate", action="store_true")
    args = p.parse_args(raw)
    if args.match_samples < 600 or args.real_samples < 600:
        p.error("采样数量过小")
    if not (0.4 <= args.trim <= 1.0):
        p.error("--trim 建议在 [0.4, 1.0]")
    if not (0.0 <= args.part_weight <= 0.95):
        p.error("--part-weight 应在 [0, 0.95]")
    if args.scale is not None and args.scale <= 0:
        p.error("--scale 必须 > 0")
    if args.scale_min <= 0 or args.scale_max <= args.scale_min:
        p.error("--scale-min/--scale-max 无效")
    return args


# ---------------------------
# PLY raw reader（保持真机原坐标）
# ---------------------------
_PLY_DTYPES = {
    "char": "i1", "int8": "i1",
    "uchar": "u1", "uint8": "u1",
    "short": "i2", "int16": "i2",
    "ushort": "u2", "uint16": "u2",
    "int": "i4", "int32": "i4",
    "uint": "u4", "uint32": "u4",
    "float": "f4", "float32": "f4",
    "double": "f8", "float64": "f8",
}


def read_ply_xyz(path: Path, max_points: int, seed: int) -> np.ndarray:
    path = Path(path)
    if not path.is_file():
        fail(f"PLY 不存在：{path}")
    with path.open("rb") as fh:
        first = fh.readline().strip().lower()
        if first != b"ply":
            fail(f"不是 PLY：{path}")
        fmt = None
        vertex_count = None
        vertex_props: list[tuple[str, str]] = []
        current_element = None
        while True:
            line_b = fh.readline()
            if not line_b:
                fail(f"PLY header 不完整：{path}")
            line = line_b.decode("ascii", errors="replace").strip()
            if not line or line.startswith("comment") or line.startswith("obj_info"):
                continue
            parts = line.split()
            if parts[0] == "format":
                fmt = parts[1]
            elif parts[0] == "element":
                current_element = parts[1]
                if current_element == "vertex":
                    vertex_count = int(parts[2])
            elif parts[0] == "property" and current_element == "vertex":
                if parts[1] == "list":
                    fail(f"暂不支持 vertex list property：{path}")
                vertex_props.append((parts[2], parts[1]))
            elif parts[0] == "end_header":
                break
        if fmt is None or vertex_count is None:
            fail(f"PLY 缺少 format/vertex：{path}")
        names = [n for n, _ in vertex_props]
        for xyz in ("x", "y", "z"):
            if xyz not in names:
                fail(f"PLY vertex 缺少 {xyz}：{path}")
        ix, iy, iz = names.index("x"), names.index("y"), names.index("z")

        if fmt == "ascii":
            arr = np.empty((vertex_count, 3), dtype=np.float64)
            for i in range(vertex_count):
                line = fh.readline().decode("ascii", errors="replace").strip()
                vals = line.split()
                arr[i] = (float(vals[ix]), float(vals[iy]), float(vals[iz]))
        elif fmt in ("binary_little_endian", "binary_big_endian"):
            endian = "<" if fmt == "binary_little_endian" else ">"
            dtype_fields = []
            for name, typ in vertex_props:
                if typ not in _PLY_DTYPES:
                    fail(f"不支持的 PLY property type={typ}：{path}")
                dtype_fields.append((name, endian + _PLY_DTYPES[typ]))
            data = np.fromfile(fh, dtype=np.dtype(dtype_fields), count=vertex_count)
            arr = np.column_stack((data["x"], data["y"], data["z"])).astype(np.float64, copy=False)
        else:
            fail(f"不支持的 PLY format={fmt}：{path}")

    if len(arr) > max_points:
        rng = np.random.default_rng(seed)
        arr = arr[rng.choice(len(arr), size=max_points, replace=False)]
    return np.ascontiguousarray(arr, dtype=np.float64)


# ---------------------------
# Blender USD：只读取，不移动源对象
# ---------------------------
def clear_scene() -> None:
    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.object.delete(use_global=False)
    for collection in (bpy.data.meshes, bpy.data.curves, bpy.data.armatures, bpy.data.cameras, bpy.data.lights):
        for block in list(collection):
            try:
                if block.users == 0:
                    collection.remove(block)
            except Exception:
                pass


@contextmanager
def body_preserving_import_source(usd_path: Path, preserve_body_frames: bool):
    """Keep joint body Xforms on importers without merge_parent_xform=False.

    Older Blender importers collapse a body with a single Mesh child into the
    child, losing the body's name and local joint frame. Identity Xform siblings
    prevent that collapse. They exist only in a flattened temporary USD and are
    removed from Blender immediately after import; source assets stay untouched.
    Flattening resolves referenced assets before relocating the temporary layer.
    """
    if not preserve_body_frames:
        yield usd_path, set()
        return
    stage = Usd.Stage.Open(str(usd_path))
    if stage is None:
        fail(f"Usd.Stage.Open 失败：{usd_path}")
    body_paths = set()
    for prim in stage.Traverse():
        if prim.IsA(UsdPhysics.Joint):
            joint = UsdPhysics.Joint(prim)
            body_paths.update(joint.GetBody0Rel().GetTargets())
            body_paths.update(joint.GetBody1Rel().GetTargets())
    collapsed = [
        path for path in sorted(body_paths)
        if (body := stage.GetPrimAtPath(path)) and body.IsA(UsdGeom.Xform)
        and len(body.GetChildren()) == 1
    ]
    if not collapsed:
        yield usd_path, set()
        return
    layer = stage.Flatten()
    prepared = Usd.Stage.Open(layer)
    token = uuid.uuid4().hex[:12]
    anchor_names = set()
    for index, path in enumerate(collapsed):
        name = f"__gt_body_anchor_{token}_{index}"
        UsdGeom.Xform.Define(prepared, path.AppendChild(name))
        anchor_names.add(name)
    with tempfile.TemporaryDirectory(prefix="usd_body_frames_") as temporary:
        import_path = Path(temporary) / "body_frames.usdc"
        if not layer.Export(str(import_path)):
            fail("无法创建保留 Body 层级的临时 USD")
        log(f"保留 {len(collapsed)} 个 joint Body 层级以兼容当前 Blender USD importer")
        yield import_path, anchor_names


def import_usd(usd_path: Path) -> list[bpy.types.Object]:
    before = {o.as_pointer() for o in bpy.data.objects}
    kwargs = operator_kwargs(
        bpy.ops.wm.usd_import,
        filepath=str(usd_path),
        import_meshes=True,
        import_materials=True,
        import_cameras=False,
        import_lights=False,
        import_curves=True,
        import_volumes=False,
        import_shapes=True,
        import_skeletons=True,
        import_blendshapes=True,
        merge_parent_xform=False,
        relative_path=False,
        set_frame_range=False,
    )
    with body_preserving_import_source(
        usd_path, preserve_body_frames="merge_parent_xform" not in kwargs
    ) as (import_path, anchor_names):
        kwargs["filepath"] = str(import_path)
        result = bpy.ops.wm.usd_import(**kwargs)
    if "FINISHED" not in result:
        fail(f"USD 导入失败：{result}")
    imported = []
    for obj in list(bpy.data.objects):
        if obj.as_pointer() in before:
            continue
        if obj.name in anchor_names:
            bpy.data.objects.remove(obj, do_unlink=True)
        else:
            imported.append(obj)
    if not imported:
        fail("USD 导入后没有对象")
    return imported


def freeze_reference_frame(objects: Sequence[bpy.types.Object], frame: float) -> None:
    scene = bpy.context.scene
    scene.frame_set(int(frame), subframe=float(frame) - int(frame))
    bpy.context.view_layer.update()
    matrices = {o.name: o.matrix_world.copy() for o in objects}
    for o in objects:
        if o.animation_data:
            o.animation_data_clear()
    for o in objects:
        o.matrix_world = matrices[o.name]
    bpy.context.view_layer.update()


def remove_dup_suffix(name: str) -> str:
    return re.sub(r"\.\d{3}$", "", str(name or ""))


def norm_name(text: str) -> str:
    return re.sub(r"[^a-zA-Z0-9]+", "", remove_dup_suffix(text)).lower()


def path_parts(path: str) -> list[str]:
    return [p for p in str(path).replace("\\", "/").split("/") if p]


def object_chain(obj: bpy.types.Object) -> list[str]:
    out = []
    cur = obj
    while cur is not None:
        out.append(remove_dup_suffix(cur.name))
        cur = cur.parent
    out.reverse()
    return out


def string_custom_values(obj: bpy.types.Object) -> list[str]:
    vals: list[str] = []
    for target in (obj, getattr(obj, "data", None)):
        if target is None:
            continue
        try:
            keys = list(target.keys())
        except Exception:
            keys = []
        for key in keys:
            try:
                value = target[key]
            except Exception:
                continue
            if isinstance(value, str):
                vals.append(value)
    return vals


def body_object_score(body_path: str, obj: bpy.types.Object) -> int:
    parts = path_parts(body_path)
    if not parts:
        return -1
    leaf = parts[-1]
    leaf_n = norm_name(leaf)
    if not leaf_n:
        return 0
    chain = object_chain(obj)
    chain_n = [norm_name(x) for x in chain]
    score = 0

    # 最强：对象或 data 中保留完整 USD path。
    for value in string_custom_values(obj):
        v = value.replace("\\", "/")
        if v == body_path:
            score = max(score, 500)

    on = norm_name(obj.name)
    dn = norm_name(obj.data.name if getattr(obj, "data", None) else "")
    if on == leaf_n:
        score = max(score, 260)
    if dn == leaf_n:
        score = max(score, 240)

    # chain 尾部与 USD path 尾部尽量一致。
    usd_n = [norm_name(x) for x in parts]
    if chain_n == usd_n:
        score = max(score, 400)
    match_len = 0
    for a, b in zip(reversed(chain_n), reversed(usd_n)):
        if a == b:
            match_len += 1
        else:
            break
    if match_len:
        score = max(score, 180 + 25 * match_len)

    if leaf_n in chain_n:
        # 越靠近当前对象越强。
        rev_index = list(reversed(chain_n)).index(leaf_n)
        score = max(score, 170 - min(80, rev_index * 10))

    # Type is a preference only after a name/path/hierarchy match exists.
    if score > 0 and obj.type == "EMPTY":
        score += 30
    return score


def find_body_objects(body_paths: Iterable[str], objects: Sequence[bpy.types.Object]) -> dict[str, bpy.types.Object]:
    result: dict[str, bpy.types.Object] = {}
    errors = []
    for path in sorted(set(body_paths), key=lambda x: (-len(path_parts(x)), x)):
        ranked = []
        for obj in objects:
            s = body_object_score(path, obj)
            if s > 0:
                ranked.append((s, obj.type == "EMPTY", -len(object_chain(obj)), obj.name.casefold(), obj))
        if ranked:
            ranked.sort(key=lambda t: (-t[0], -int(t[1]), t[2], t[3]))
            winners = [row[-1] for row in ranked if row[0] == ranked[0][0]]
            if len(winners) != 1:
                errors.append(f"{path}: 匹配歧义，同分候选为 {', '.join(o.name for o in winners)}")
                continue
            result[path] = ranked[0][-1]
            log(f"body map: {path} -> {result[path].name} ({result[path].type}, score={ranked[0][0]})")
        else:
            errors.append(f"{path}: 没有名称、USD 路径或父子层级匹配依据")
    if errors:
        fail("USD joint Body 匹配失败；请检查部件名称与导入层级：\n" + "\n".join(errors))
    validate_body_object_mapping(result)
    return result


def validate_body_object_mapping(body_objects: dict[str, bpy.types.Object]) -> None:
    owners = {}
    for path, obj in body_objects.items():
        previous = owners.get(obj.as_pointer())
        if previous is not None and previous != path:
            fail(f"USD joint Body 匹配冲突：{previous} 和 {path} 都指向 Blender 对象 {obj.name}")
        owners[obj.as_pointer()] = path


def assign_meshes_to_bodies(
    meshes: Sequence[bpy.types.Object],
    body_objects: dict[str, bpy.types.Object],
) -> tuple[dict[bpy.types.Object, str], dict[str, set[bpy.types.Object]]]:
    validate_body_object_mapping(body_objects)
    reverse = {obj.as_pointer(): path for path, obj in body_objects.items()}
    assignment: dict[bpy.types.Object, str] = {}
    by_body: dict[str, set[bpy.types.Object]] = defaultdict(set)

    for mesh in meshes:
        cur: bpy.types.Object | None = mesh
        chosen = None
        while cur is not None:
            p = reverse.get(cur.as_pointer())
            if p is not None:
                chosen = p
                break
            cur = cur.parent
        if chosen is None:
            # hierarchy 不完整时回退到直接打分，选择最具体且得分最高的 body。
            ranked = []
            for path, body_obj in body_objects.items():
                s = body_object_score(path, mesh)
                if s > 0:
                    ranked.append((s, len(path_parts(path)), path))
            if ranked:
                ranked.sort(key=lambda x: (-x[0], -x[1], x[2]))
                if len(ranked) > 1 and ranked[0][0] == ranked[1][0]:
                    fail(f"Mesh {mesh.name} 的 Body 匹配歧义：{ranked[0][2]} / {ranked[1][2]}")
                chosen = ranked[0][2]
        if chosen is not None:
            assignment[mesh] = chosen
            by_body[chosen].add(mesh)
    return assignment, by_body


# ---------------------------
# USD joint 语义
# ---------------------------
def usd_attr(prim: Usd.Prim, name: str) -> Any:
    try:
        a = prim.GetAttribute(name)
        return a.Get() if a and a.IsValid() else None
    except Exception:
        return None


def rel_targets(prim: Usd.Prim, name: str) -> list[str]:
    try:
        rel = prim.GetRelationship(name)
        return [str(p) for p in rel.GetTargets()] if rel and rel.IsValid() else []
    except Exception:
        return []


def read_joints(stage: Usd.Stage) -> list[dict[str, Any]]:
    joints = []
    for prim in stage.Traverse():
        kind = None
        cli = None
        if prim.IsA(UsdPhysics.RevoluteJoint):
            kind, cli = "revolute", "r"
        elif prim.IsA(UsdPhysics.PrismaticJoint):
            kind, cli = "prismatic", "p"
        elif prim.IsA(UsdPhysics.FixedJoint):
            kind = "fixed"
        elif prim.IsA(UsdPhysics.Joint):
            kind = "generic"
        if kind is None:
            continue
        joints.append({
            "index": len(joints) + 1,
            "name": prim.GetName(),
            "path": str(prim.GetPath()),
            "kind": kind,
            "cli": cli,
            "axis": str(usd_attr(prim, "physics:axis") or "X"),
            "low": usd_attr(prim, "physics:lowerLimit"),
            "up": usd_attr(prim, "physics:upperLimit"),
            "body0": rel_targets(prim, "physics:body0"),
            "body1": rel_targets(prim, "physics:body1"),
            "local_pos0": usd_attr(prim, "physics:localPos0"),
            "local_pos1": usd_attr(prim, "physics:localPos1"),
            "local_rot0": usd_attr(prim, "physics:localRot0"),
            "local_rot1": usd_attr(prim, "physics:localRot1"),
        })
    return joints


def first_target(joint: dict[str, Any], side: str) -> str | None:
    vals = list(joint.get(side) or [])
    return vals[0] if vals else None


def build_body_graph(joints: Sequence[dict[str, Any]]) -> dict[str, list[tuple[str, int]]]:
    graph: dict[str, list[tuple[str, int]]] = defaultdict(list)
    graph[WORLD_NODE] = []
    for j in joints:
        b0 = first_target(j, "body0") or WORLD_NODE
        b1 = first_target(j, "body1") or WORLD_NODE
        if b0 == b1:
            continue
        idx = int(j["index"])
        graph[b0].append((b1, idx))
        graph[b1].append((b0, idx))
    return graph


def component_after_cut(graph: dict[str, list[tuple[str, int]]], start: str, cut_joint: int) -> set[str]:
    if start == WORLD_NODE:
        return {WORLD_NODE}
    seen = {start}
    q = deque([start])
    while q:
        node = q.popleft()
        for nxt, edge_idx in graph.get(node, []):
            if edge_idx == cut_joint or nxt in seen:
                continue
            seen.add(nxt)
            q.append(nxt)
    return seen


def vec3(value: Any) -> Vector:
    if value is None:
        return Vector((0.0, 0.0, 0.0))
    vals = list(value)
    return Vector((float(vals[0]), float(vals[1]), float(vals[2])))


def quat(value: Any) -> Quaternion:
    if value is None:
        return Quaternion((1.0, 0.0, 0.0, 0.0))
    # pxr Gf.Quat*: GetReal / GetImaginary
    try:
        imag = value.GetImaginary()
        return Quaternion((float(value.GetReal()), float(imag[0]), float(imag[1]), float(imag[2])))
    except Exception:
        vals = list(value)
        if len(vals) == 4:
            # 保守：按 wxyz
            return Quaternion((float(vals[0]), float(vals[1]), float(vals[2]), float(vals[3])))
        return Quaternion((1.0, 0.0, 0.0, 0.0))


def axis_token(token: str) -> Vector:
    t = str(token or "X").strip().upper()
    return {
        "X": Vector((1, 0, 0)),
        "Y": Vector((0, 1, 0)),
        "Z": Vector((0, 0, 1)),
    }.get(t, Vector((1, 0, 0))).copy()


def joint_frame_in_blender(
    joint: dict[str, Any],
    body_objects: dict[str, bpy.types.Object],
    preferred_side: str | None = None,
) -> tuple[Vector, Vector, str]:
    # 使用 localPos + localRot，避免只按 axis token 猜方向。Isaac/URDF 两侧
    # joint frame 都有效；手动指定 moving side 时优先用同侧 frame，避免箱体类
    # 模型固定走 body0 后拿到和 Blender 视觉关节不一致的轴心。
    order = [(0, "body0"), (1, "body1")]
    if preferred_side in {"body0", "body1"}:
        pref_idx = 0 if preferred_side == "body0" else 1
        order = [(pref_idx, preferred_side)] + [x for x in order if x[1] != preferred_side]
    for side_idx, side in order:
        path = first_target(joint, side)
        if not path:
            continue
        body_obj = body_objects.get(path)
        if body_obj is None:
            continue
        lp = vec3(joint.get(f"local_pos{side_idx}"))
        lr = quat(joint.get(f"local_rot{side_idx}"))
        a_body = lr @ axis_token(joint.get("axis", "X"))
        pivot = body_obj.matrix_world @ lp
        axis_world = body_obj.matrix_world.to_3x3() @ a_body
        if axis_world.length < 1e-12:
            continue
        return pivot, axis_world.normalized(), f"{side}:{path}->{body_obj.name}"
    fail(f"joint[{joint['index']}] 无法通过 body local frame 映射 pivot/axis 到 Blender")


# ---------------------------
# 采样 + joint motion + ICP
# ---------------------------
def sample_world_vertices(objects: Iterable[bpy.types.Object], max_points: int, seed: int) -> np.ndarray:
    objs = [o for o in objects if o.type == "MESH"]
    if not objs:
        return np.empty((0, 3), dtype=np.float64)
    rng = np.random.default_rng(seed)
    dg = bpy.context.evaluated_depsgraph_get()
    chunks = []
    per_cap = max(400, int(math.ceil(max_points * 1.4 / max(1, len(objs)))))
    for obj in sorted(objs, key=lambda o: o.name.casefold()):
        ev = obj.evaluated_get(dg)
        try:
            mesh = ev.to_mesh(preserve_all_data_layers=False, depsgraph=dg)
        except TypeError:
            mesh = ev.to_mesh()
        if mesh is None or len(mesh.vertices) == 0:
            if mesh is not None:
                ev.to_mesh_clear()
            continue
        n = len(mesh.vertices)
        take = min(n, per_cap)
        ids = np.arange(n, dtype=np.int64) if take == n else np.sort(rng.choice(n, size=take, replace=False))
        mw = ev.matrix_world
        arr = np.empty((len(ids), 3), dtype=np.float64)
        for k, idx in enumerate(ids):
            co = mw @ mesh.vertices[int(idx)].co
            arr[k] = (co.x, co.y, co.z)
        chunks.append(arr)
        ev.to_mesh_clear()
    if not chunks:
        return np.empty((0, 3), dtype=np.float64)
    pts = np.concatenate(chunks, axis=0)
    if len(pts) > max_points:
        pts = pts[rng.choice(len(pts), size=max_points, replace=False)]
    return np.ascontiguousarray(pts, dtype=np.float64)


def matrix_np(m: Matrix) -> np.ndarray:
    return np.array([[float(m[r][c]) for c in range(4)] for r in range(4)], dtype=np.float64)


def apply_np(points: np.ndarray, transform: np.ndarray) -> np.ndarray:
    if len(points) == 0:
        return points.copy()
    return points @ transform[:3, :3].T + transform[:3, 3]


def motion_matrix_np(
    joint_type: str,
    value: float,
    base_value: float,
    pivot: Vector,
    axis: Vector,
    angle_unit: str,
    moving_side: str,
) -> np.ndarray:
    # USD joint coordinate通常描述 body1 相对 body0；若反过来移动 body0，使用逆运动。
    sign = 1.0 if moving_side == "body1" else -1.0
    delta = (float(value) - float(base_value)) * sign
    if joint_type == "r":
        angle = math.radians(delta) if angle_unit == "deg" else delta
        m = Matrix.Translation(pivot) @ Matrix.Rotation(angle, 4, axis.normalized()) @ Matrix.Translation(-pivot)
    else:
        m = Matrix.Translation(axis.normalized() * delta)
    return matrix_np(m)


def compose_state(dynamic_base: np.ndarray, static_base: np.ndarray, motion: np.ndarray, max_points: int, seed: int) -> np.ndarray:
    dyn = apply_np(dynamic_base, motion)
    pts = np.concatenate([dyn, static_base], axis=0)
    if len(pts) > max_points:
        rng = np.random.default_rng(seed)
        pts = pts[rng.choice(len(pts), size=max_points, replace=False)]
    return np.ascontiguousarray(pts, dtype=np.float64)


def make_tree(points: np.ndarray) -> kdtree.KDTree:
    tree = kdtree.KDTree(int(len(points)))
    for i, p in enumerate(points):
        tree.insert((float(p[0]), float(p[1]), float(p[2])), i)
    tree.balance()
    return tree


def nearest(src: np.ndarray, dst: np.ndarray, tree: kdtree.KDTree | None = None) -> tuple[np.ndarray, np.ndarray]:
    tree = tree or make_tree(dst)
    matched = np.empty_like(src)
    dist = np.empty((len(src),), dtype=np.float64)
    for i, p in enumerate(src):
        co, idx, d = tree.find((float(p[0]), float(p[1]), float(p[2])))
        matched[i] = dst[int(idx)]
        dist[i] = float(d)
    return matched, dist


def rigid_fit(src: np.ndarray, dst: np.ndarray) -> np.ndarray:
    cs = src.mean(axis=0)
    ct = dst.mean(axis=0)
    a = src - cs
    b = dst - ct
    u, _, vt = np.linalg.svd(a.T @ b)
    r = vt.T @ u.T
    if np.linalg.det(r) < 0:
        vt[-1, :] *= -1
        r = vt.T @ u.T
    t = ct - r @ cs
    out = np.eye(4, dtype=np.float64)
    out[:3, :3] = r
    out[:3, 3] = t
    return out


def trim_mask(d: np.ndarray, trim: float) -> np.ndarray:
    if trim >= 0.999999:
        return np.ones(len(d), dtype=bool)
    q = float(np.quantile(d, trim))
    return d <= q


def icp_two_states(
    s0: np.ndarray, s1: np.ndarray, d0: np.ndarray, d1: np.ndarray,
    initial: np.ndarray, trim: float, max_iter: int,
) -> tuple[np.ndarray, float]:
    td0 = make_tree(d0)
    td1 = make_tree(d1)
    T = initial.copy()
    prev = None
    score = float("inf")
    for _ in range(max_iter):
        a0 = apply_np(s0, T)
        a1 = apply_np(s1, T)
        m0, e0 = nearest(a0, d0, td0)
        m1, e1 = nearest(a1, d1, td1)
        all_e = np.concatenate([e0, e1])
        mask = trim_mask(all_e, trim)
        k0 = mask[:len(e0)]
        k1 = mask[len(e0):]
        src_corr = np.concatenate([a0[k0], a1[k1]], axis=0)
        dst_corr = np.concatenate([m0[k0], m1[k1]], axis=0)
        if len(src_corr) < 20:
            fail("ICP 对应点过少")
        dT = rigid_fit(src_corr, dst_corr)
        T = dT @ T
        score = float(np.sqrt(np.mean(all_e[mask] ** 2)))
        if prev is not None and abs(prev - score) < 1e-8:
            break
        prev = score
    return T, score


def principal_axes(points: np.ndarray) -> np.ndarray:
    c = points - points.mean(axis=0)
    cov = c.T @ c / max(1, len(points) - 1)
    vals, vecs = np.linalg.eigh(cov)
    return vecs[:, np.argsort(vals)[::-1]]


def proper_axis_permutations() -> list[np.ndarray]:
    out = []
    eye = np.eye(3)
    for perm in itertools.permutations(range(3)):
        p = eye[:, perm]
        for signs in itertools.product((-1.0, 1.0), repeat=3):
            q = p @ np.diag(signs)
            if np.linalg.det(q) > 0.5:
                out.append(q)
    return out


def subsample(points: np.ndarray, n: int, seed: int) -> np.ndarray:
    if len(points) <= n:
        return points
    rng = np.random.default_rng(seed)
    return points[rng.choice(len(points), size=n, replace=False)]


def shared_rigid_icp(
    s0: np.ndarray, s1: np.ndarray, d0: np.ndarray, d1: np.ndarray,
    trim: float, coarse_samples: int, max_iter: int,
    initial_hint: np.ndarray | None = None,
) -> tuple[np.ndarray, float]:
    cs0 = subsample(s0, coarse_samples, 101)
    cs1 = subsample(s1, coarse_samples, 102)
    cd0 = subsample(d0, coarse_samples, 201)
    cd1 = subsample(d1, coarse_samples, 202)
    sa = np.concatenate([cs0, cs1], axis=0)
    da = np.concatenate([cd0, cd1], axis=0)
    sc, dc = sa.mean(axis=0), da.mean(axis=0)
    candidates = []
    if initial_hint is not None:
        candidates.append(initial_hint.copy())
    base = np.eye(4)
    base[:3, 3] = dc - sc
    candidates.append(base)
    asrc, adst = principal_axes(sa), principal_axes(da)
    for q in proper_axis_permutations():
        r = adst @ q @ asrc.T
        if np.linalg.det(r) < 0:
            continue
        T = np.eye(4)
        T[:3, :3] = r
        T[:3, 3] = dc - r @ sc
        candidates.append(T)

    best_T = None
    best_score = float("inf")
    for cand in candidates:
        try:
            T, s = icp_two_states(cs0, cs1, cd0, cd1, cand, trim, min(6, max_iter))
        except Exception:
            continue
        if s < best_score:
            best_T, best_score = T, s
    if best_T is None:
        fail("没有得到共享 ICP 初值")
    return icp_two_states(s0, s1, d0, d1, best_T, trim, max_iter)


def trimmed_rmse_one(src: np.ndarray, dst: np.ndarray, T: np.ndarray, trim: float) -> float:
    if len(src) == 0 or len(dst) == 0:
        return float("inf")
    a = apply_np(src, T)
    _, d = nearest(a, dst)
    m = trim_mask(d, trim)
    return float(np.sqrt(np.mean(d[m] ** 2)))


def symmetric_rmse(src: np.ndarray, dst: np.ndarray, T: np.ndarray, trim: float) -> float:
    if len(src) == 0 or len(dst) == 0:
        return float("inf")
    a = apply_np(src, T)
    f = trimmed_rmse_one(src, dst, T, trim)
    # backward 已在相同 target 坐标，所以对 a 建 tree
    _, db = nearest(dst, a)
    mb = trim_mask(db, trim)
    b = float(np.sqrt(np.mean(db[mb] ** 2)))
    return 0.5 * (f + b)


def bbox_diag(points: np.ndarray) -> float:
    if len(points) == 0:
        return 1.0
    e = points.max(axis=0) - points.min(axis=0)
    return max(float(np.linalg.norm(e)), 1e-9)


def robust_pca_extents(points: np.ndarray, qlo: float = 0.02, qhi: float = 0.98) -> np.ndarray:
    """旋转不敏感的稳健三轴尺寸，用于 USD->真机统一 scale。"""
    if len(points) < 20:
        return np.ones(3, dtype=np.float64)
    pts = np.asarray(points, dtype=np.float64)
    c = np.median(pts, axis=0)
    x = pts - c
    cov = (x.T @ x) / max(1, len(x) - 1)
    vals, vecs = np.linalg.eigh(cov)
    axes = vecs[:, np.argsort(vals)[::-1]]
    proj = x @ axes
    lo = np.quantile(proj, qlo, axis=0)
    hi = np.quantile(proj, qhi, axis=0)
    ext = np.maximum(hi - lo, 1e-9)
    return np.sort(ext)[::-1]


def robust_size(points: np.ndarray) -> float:
    e = robust_pca_extents(points)
    # 几何平均比 bbox diagonal 更不容易被一块打开的门/少量离群点支配。
    return float(np.exp(np.mean(np.log(np.maximum(e, 1e-9)))))


def estimate_global_scale(src: np.ndarray, real_a: np.ndarray, real_b: np.ndarray, lo: float, hi: float) -> float:
    se = robust_pca_extents(src)
    ratios = []
    for tgt in (real_a, real_b):
        te = robust_pca_extents(tgt)
        for a, b in zip(se, te):
            if a > 1e-9 and b > 1e-9:
                ratios.append(float(b / a))
        ss = robust_size(src)
        ts = robust_size(tgt)
        if ss > 1e-9:
            ratios.append(float(ts / ss))
    if not ratios:
        return 1.0
    value = float(np.median(np.asarray(ratios, dtype=np.float64)))
    return float(np.clip(value, lo, hi))


def scale_np(scale: float) -> np.ndarray:
    m = np.eye(4, dtype=np.float64)
    m[0, 0] = m[1, 1] = m[2, 2] = float(scale)
    return m


def one_state_rigid_icp(src: np.ndarray, dst: np.ndarray, trim: float, coarse_samples: int, max_iter: int, initial_hint: np.ndarray | None = None) -> tuple[np.ndarray, float]:
    return shared_rigid_icp(src, src, dst, dst, trim, coarse_samples, max_iter, initial_hint=initial_hint)


def dynamic_motion_error(src_low: np.ndarray, src_up: np.ndarray, dst_low: np.ndarray, dst_up: np.ndarray, T: np.ndarray, diag: float) -> float:
    if min(len(src_low), len(src_up), len(dst_low), len(dst_up)) < 5:
        return 1e6
    a = apply_np(src_low, T).mean(axis=0)
    b = apply_np(src_up, T).mean(axis=0)
    c = np.asarray(dst_low).mean(axis=0)
    d = np.asarray(dst_up).mean(axis=0)
    return float(np.linalg.norm((b - a) - (d - c)) / max(diag, 1e-9))


def size_ratio_penalty(src_a: np.ndarray, src_b: np.ndarray, dst_a: np.ndarray, dst_b: np.ndarray) -> float:
    ss = 0.5 * (robust_size(src_a) + robust_size(src_b))
    tt = 0.5 * (robust_size(dst_a) + robust_size(dst_b))
    if ss <= 1e-12 or tt <= 1e-12:
        return 1.0
    return float(abs(math.log(ss / tt)))


def fit_axis_line(points: np.ndarray) -> tuple[np.ndarray, np.ndarray] | None:
    if points is None or len(points) < 5:
        return None
    pts = np.asarray(points, dtype=np.float64)
    c = np.median(pts, axis=0)
    x = pts - c
    cov = x.T @ x / max(1, len(x) - 1)
    vals, vecs = np.linalg.eigh(cov)
    d = vecs[:, int(np.argmax(vals))]
    d = d / max(np.linalg.norm(d), 1e-12)
    return c, d


def axis_alignment_penalty(pivot_scaled: np.ndarray, axis: np.ndarray, T: np.ndarray, real_axis_points: np.ndarray | None, diag: float) -> float:
    line = fit_axis_line(real_axis_points) if real_axis_points is not None else None
    if line is None:
        return 0.0
    c, dreal = line
    p = apply_np(np.asarray(pivot_scaled, dtype=np.float64).reshape(1, 3), T)[0]
    d = T[:3, :3] @ np.asarray(axis, dtype=np.float64)
    d = d / max(np.linalg.norm(d), 1e-12)
    pos = np.linalg.norm(np.cross(p - c, dreal)) / max(diag, 1e-9)
    ang = 1.0 - abs(float(np.clip(np.dot(d, dreal), -1.0, 1.0)))
    return float(pos + 0.35 * ang)


# ---------------------------
# 世界烘焙导出：源对象从不被移动
# ---------------------------
def combined_matrix_for_obj(
    obj: bpy.types.Object,
    dynamic: bool,
    motion_np: np.ndarray,
    global_np: np.ndarray,
) -> Matrix:
    M = Matrix([[float(global_np[r, c]) for c in range(4)] for r in range(4)])
    if dynamic:
        J = Matrix([[float(motion_np[r, c]) for c in range(4)] for r in range(4)])
        return M @ J @ obj.matrix_world
    return M @ obj.matrix_world


def collect_geometry_arrays(
    objects: Sequence[bpy.types.Object],
    dynamic_set: set[bpy.types.Object],
    motion_np: np.ndarray,
    global_np: np.ndarray,
    subset: str,
    triangulate: bool,
) -> tuple[np.ndarray, list[tuple[int, ...]]]:
    dg = bpy.context.evaluated_depsgraph_get()
    vertices: list[tuple[float, float, float]] = []
    faces: list[tuple[int, ...]] = []
    offset = 0
    for obj in sorted(objects, key=lambda o: o.name.casefold()):
        is_dyn = obj in dynamic_set
        if subset == "dynamic" and not is_dyn:
            continue
        if subset == "static" and is_dyn:
            continue
        ev = obj.evaluated_get(dg)
        try:
            mesh = ev.to_mesh(preserve_all_data_layers=False, depsgraph=dg)
        except TypeError:
            mesh = ev.to_mesh()
        if mesh is None or len(mesh.vertices) == 0:
            if mesh is not None:
                ev.to_mesh_clear()
            continue
        C = combined_matrix_for_obj(obj, is_dyn, motion_np, global_np)
        for v in mesh.vertices:
            co = C @ v.co
            vertices.append((float(co.x), float(co.y), float(co.z)))
        if triangulate:
            try:
                mesh.calc_loop_triangles()
                for tri in mesh.loop_triangles:
                    faces.append(tuple(offset + int(i) for i in tri.vertices))
            except Exception:
                for poly in mesh.polygons:
                    inds = [offset + int(i) for i in poly.vertices]
                    for k in range(1, len(inds) - 1):
                        faces.append((inds[0], inds[k], inds[k + 1]))
        else:
            for poly in mesh.polygons:
                faces.append(tuple(offset + int(i) for i in poly.vertices))
        offset += len(mesh.vertices)
        ev.to_mesh_clear()
    return np.asarray(vertices, dtype=np.float32), faces


def write_ply(path: Path, verts: np.ndarray, faces: Sequence[tuple[int, ...]], ascii_format: bool) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    if ascii_format:
        with path.open("w", encoding="ascii", newline="\n") as fh:
            fh.write("ply\nformat ascii 1.0\n")
            fh.write(f"element vertex {len(verts)}\nproperty float x\nproperty float y\nproperty float z\n")
            fh.write(f"element face {len(faces)}\nproperty list uchar int vertex_indices\nend_header\n")
            for v in verts:
                fh.write(f"{float(v[0]):.9g} {float(v[1]):.9g} {float(v[2]):.9g}\n")
            for f in faces:
                fh.write(str(len(f)) + " " + " ".join(str(int(i)) for i in f) + "\n")
    else:
        with path.open("wb") as fh:
            header = (
                "ply\nformat binary_little_endian 1.0\n"
                f"element vertex {len(verts)}\nproperty float x\nproperty float y\nproperty float z\n"
                f"element face {len(faces)}\nproperty list uchar int vertex_indices\nend_header\n"
            )
            fh.write(header.encode("ascii"))
            np.asarray(verts, dtype="<f4").tofile(fh)
            for f in faces:
                if len(f) > 255:
                    fail("PLY face 顶点数 >255")
                fh.write(struct.pack("<B", len(f)))
                fh.write(struct.pack("<" + "i" * len(f), *[int(i) for i in f]))
    log(f"PLY: {path.name} verts={len(verts)} faces={len(faces)}")


def make_baked_objects_for_obj(
    objects: Sequence[bpy.types.Object],
    dynamic_set: set[bpy.types.Object],
    motion_np: np.ndarray,
    global_np: np.ndarray,
) -> tuple[list[bpy.types.Object], bpy.types.Collection]:
    dg = bpy.context.evaluated_depsgraph_get()
    collection = bpy.data.collections.new("__GT_V3_BAKED__")
    bpy.context.scene.collection.children.link(collection)
    result = []
    for idx, obj in enumerate(sorted(objects, key=lambda o: o.name.casefold())):
        ev = obj.evaluated_get(dg)
        mesh = bpy.data.meshes.new_from_object(ev, depsgraph=dg, preserve_all_data_layers=True)
        if len(mesh.materials) == 0 and getattr(obj.data, "materials", None):
            for mat in obj.data.materials:
                mesh.materials.append(mat)
        C = combined_matrix_for_obj(obj, obj in dynamic_set, motion_np, global_np)
        mesh.transform(C)
        mesh.update()
        dup = bpy.data.objects.new(f"__GT_V3_{idx:04d}__", mesh)
        collection.objects.link(dup)
        dup.matrix_world = Matrix.Identity(4)
        result.append(dup)
    return result, collection


def cleanup_collection(collection: bpy.types.Collection) -> None:
    for obj in list(collection.objects):
        mesh = obj.data if obj.type == "MESH" else None
        bpy.data.objects.remove(obj, do_unlink=True)
        if mesh is not None and mesh.users == 0:
            bpy.data.meshes.remove(mesh)
    if collection.name in bpy.data.collections:
        bpy.data.collections.remove(collection)


def select_many(objects: Iterable[bpy.types.Object]) -> list[bpy.types.Object]:
    objs = [o for o in objects if o.type == "MESH"]
    bpy.ops.object.select_all(action="DESELECT")
    for o in objs:
        o.hide_viewport = False
        o.hide_render = False
        try:
            o.hide_set(False)
        except Exception:
            pass
        o.select_set(True)
    if objs:
        bpy.context.view_layer.objects.active = objs[0]
    return objs


def export_joined_obj(path: Path, baked: Sequence[bpy.types.Object], state_name: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    for stale in (path, path.with_suffix(".mtl")):
        if stale.exists():
            stale.unlink()
    # Join 在临时 collection 内进行；全部顶点已经烘焙到 target world，所以不会再散。
    select_many(baked)
    if not baked:
        fail("OBJ 没有 baked mesh")
    bpy.context.view_layer.objects.active = baked[0]
    if len(baked) > 1:
        bpy.ops.object.join()
    joined = bpy.context.view_layer.objects.active
    joined.name = state_name
    joined.data.name = f"{state_name}_mesh"
    joined.matrix_world = Matrix.Identity(4)
    # IMPORTANT V7: use the exact OBJ axis convention from the user's original
    # usd_joint_export_v10_2.py.  The PLY vertices are already baked in Blender world
    # coordinates; Blender's OBJ exporter/importer must use its normal -Z/Y exchange,
    # otherwise re-importing OBJ beside PLY produces an apparent 90/180-degree mismatch.
    kwargs = operator_kwargs(
        bpy.ops.wm.obj_export,
        filepath=str(path),
        check_existing=False,
        forward_axis=OBJ_FORWARD_AXIS,
        up_axis=OBJ_UP_AXIS,
        global_scale=1.0,
        apply_modifiers=True,
        apply_transform=False,
        export_selected_objects=True,
        export_materials=True,
        export_uv=True,
        export_normals=True,
        export_triangulated_mesh=True,
        path_mode="RELATIVE",
    )
    try:
        result = bpy.ops.wm.obj_export(**kwargs)
    except TypeError:
        # Older Blender API: fall through to legacy exporter below if needed.
        result = bpy.ops.wm.obj_export(**operator_kwargs(
            bpy.ops.wm.obj_export,
            filepath=str(path),
            export_selected_objects=True,
            export_materials=True,
            export_uv=True,
            export_normals=True,
            export_triangulated_mesh=True,
        ))
    except AttributeError:
        result = bpy.ops.export_scene.obj(
            filepath=str(path), use_selection=True, use_materials=True, use_uvs=True,
            use_normals=True, use_triangles=True, axis_forward=OBJ_FORWARD_AXIS,
            axis_up=OBJ_UP_AXIS, path_mode="RELATIVE")
    if "FINISHED" not in result or not path.is_file():
        fail(f"OBJ 导出失败：{path}")
    log(f"OBJ: {path.name}")


def write_axis_ply(path: Path, pivot: np.ndarray, axis: np.ndarray, diag: float, ascii_format: bool) -> None:
    """从 pivot 沿 axis 画带箭头的 PLY；axis_rotate_oppo 传 -axis 即可。"""
    d = np.asarray(axis, dtype=np.float64).copy()
    d /= max(np.linalg.norm(d), 1e-12)
    helper = np.array([0.0, 0.0, 1.0]) if abs(d[2]) < 0.9 else np.array([0.0, 1.0, 0.0])
    u = np.cross(d, helper); u /= max(np.linalg.norm(u), 1e-12)
    v = np.cross(d, u); v /= max(np.linalg.norm(v), 1e-12)
    n = 32
    length = max(diag * 0.72, 0.05)
    shaft_len = length * 0.82
    radius = max(diag * 0.0045, 0.0008)
    cone_radius = radius * 2.8
    cone_len = length - shaft_len
    verts: list[tuple[float, float, float]] = []
    faces: list[tuple[int, ...]] = []

    # shaft: 从 pivot 开始，避免箭头中心偏离关节原点。
    for center in (pivot, pivot + d * shaft_len):
        for i in range(n):
            a = 2.0 * math.pi * i / n
            q = center + radius * (math.cos(a) * u + math.sin(a) * v)
            verts.append(tuple(float(x) for x in q))
    for i in range(n):
        j = (i + 1) % n
        faces.append((i, j, n + j, n + i))
    verts.append(tuple(float(x) for x in pivot)); c0 = len(verts) - 1
    for i in range(n):
        j = (i + 1) % n
        faces.append((c0, j, i))

    # cone base + tip
    base_center = pivot + d * shaft_len
    base_start = len(verts)
    for i in range(n):
        a = 2.0 * math.pi * i / n
        q = base_center + cone_radius * (math.cos(a) * u + math.sin(a) * v)
        verts.append(tuple(float(x) for x in q))
    tip = len(verts)
    tip_pos = pivot + d * (shaft_len + cone_len)
    verts.append(tuple(float(x) for x in tip_pos))
    for i in range(n):
        j = (i + 1) % n
        faces.append((base_start + i, base_start + j, tip))

    write_ply(path, np.asarray(verts, dtype=np.float32), faces, ascii_format)


def write_trans_json(path: Path, joint_idx: int, joint_type: str, low: float, up: float, pivot: np.ndarray, axis: np.ndarray) -> None:
    motion_type = "rotate" if joint_type == "r" else "translate"
    payload = {
        "input": {
            "joint_id": int(joint_idx),
            "motion": {
                "type": motion_type,
                "rotate": [float(low), float(up)] if joint_type == "r" else [0.0, 0.0],
                "translate": [float(low), float(up)] if joint_type == "p" else [0.0, 0.0],
            },
        },
        "trans_info": {
            "axis": {
                "o": [float(x) for x in pivot],
                "d": [float(x) for x in axis],
            },
            motion_type: {"l": float(low), "r": float(up)},
            "type": motion_type,
        },
    }
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=4), encoding="utf-8")


def export_state_files(
    out_root: Path,
    state_name: str,
    objects: Sequence[bpy.types.Object],
    dynamic_set: set[bpy.types.Object],
    motion_np: np.ndarray,
    global_np: np.ndarray,
    ascii_ply: bool,
    triangulate: bool,
) -> None:
    """严格复现用户原 GT 布局：gt/start/* 与 gt/end/*。"""
    state_dir = out_root / state_name
    state_dir.mkdir(parents=True, exist_ok=True)
    name_map = (
        ("all", f"{state_name}_rotate.ply"),
        ("dynamic", f"{state_name}_dynamic_rotate.ply"),
        ("static", f"{state_name}_static_rotate.ply"),
    )
    for subset, filename in name_map:
        verts, faces = collect_geometry_arrays(objects, dynamic_set, motion_np, global_np, subset, triangulate)
        if len(verts) == 0:
            fail(f"{filename} 对应 subset={subset} 为空")
        write_ply(state_dir / filename, verts, faces, ascii_ply)

    baked, coll = make_baked_objects_for_obj(objects, dynamic_set, motion_np, global_np)
    try:
        export_joined_obj(state_dir / f"{state_name}.obj", baked, state_name)
    finally:
        cleanup_collection(coll)


# ---------------------------
# 主流程
# ---------------------------
def optional_ply(path_text: str | None, max_points: int, seed: int) -> np.ndarray | None:
    if not path_text:
        return None
    p = Path(path_text).resolve()
    if not p.is_file():
        return None
    return read_ply_xyz(p, max_points, seed)


def main() -> None:
    args = parse_args()
    usd_path = Path(args.usd).resolve()
    out_root = Path(args.output_root).resolve()
    real_start_path = Path(args.real_start).resolve()
    real_end_path = Path(args.real_end).resolve()
    if not usd_path.is_file():
        fail(f"USD 不存在：{usd_path}")

    log(f"version={VERSION}")
    log("固定规则：USD lowerLimit -> GT start；upperLimit -> GT end；真机 start/end 标签允许写反")
    log("V3：先统一缩放 USD 到真机尺寸，再逐关节/逐 moving-side 匹配；有 _1/-1 与真实 axis 时优先用它们判别正确关节")

    # 真机 PLY 坐标就是最终 GT 坐标系。
    real_start = read_ply_xyz(real_start_path, args.real_samples, 9001)
    real_end = read_ply_xyz(real_end_path, args.real_samples, 9002)
    rs_dyn = optional_ply(args.real_start_dynamic, args.real_samples, 9101)
    rs_sta = optional_ply(args.real_start_static, args.real_samples, 9102)
    re_dyn = optional_ply(args.real_end_dynamic, args.real_samples, 9201)
    re_sta = optional_ply(args.real_end_static, args.real_samples, 9202)
    real_axis_r = optional_ply(args.real_axis_r, min(args.real_samples, 12000), 9301)
    real_axis_p = optional_ply(args.real_axis_p, min(args.real_samples, 12000), 9302)
    has_parts = all(x is not None and len(x) > 20 for x in (rs_dyn, rs_sta, re_dyn, re_sta))
    log(f"真机 dynamic/static(_1/-1)={'ON' if has_parts else 'OFF'}")
    log(f"真机 axis: revolute={'ON' if real_axis_r is not None else 'OFF'}, prismatic={'ON' if real_axis_p is not None else 'OFF'}")

    clear_scene()
    imported = import_usd(usd_path)
    freeze_reference_frame(imported, args.source_frame)
    meshes = [o for o in imported if o.type == "MESH"]
    if not meshes:
        fail("USD 没有 Mesh")
    log(f"USD intact import: objects={len(imported)}, meshes={len(meshes)}")

    stage = Usd.Stage.Open(str(usd_path))
    if stage is None:
        fail("Usd.Stage.Open 失败")
    joints = read_joints(stage)
    movable = [j for j in joints if j["cli"] in {"r", "p"}]
    if args.joint_index:
        allowed = set(args.joint_index)
        movable = [j for j in movable if int(j["index"]) in allowed]
    if not movable:
        fail("没有可测试的 Revolute/Prismatic joint")
    for j in movable:
        log(f"joint[{j['index']}] {j['name']} {j['kind']} low={j['low']} up={j['up']} body0={j['body0']} body1={j['body1']}")

    body_paths = set()
    for j in joints:
        body_paths.update(j.get("body0") or [])
        body_paths.update(j.get("body1") or [])
    body_objects = find_body_objects(body_paths, imported)
    mesh_assignment, _by_body = assign_meshes_to_bodies(meshes, body_objects)
    log(f"mesh->body mapped={len(mesh_assignment)}/{len(meshes)}")
    graph = build_body_graph(joints)

    # ------------------------------------------------------------------
    # STEP A. 先把 USD 整体统一缩放到真机尺寸。
    # ------------------------------------------------------------------
    base_all = sample_world_vertices(meshes, max(args.match_samples * 2, 7000), 7000)
    if len(base_all) < 50:
        fail("USD 采样点太少")
    if args.scale is not None:
        global_scale = float(args.scale)
        log(f"使用显式统一 scale={global_scale:.12g}")
    else:
        global_scale = estimate_global_scale(base_all, real_start, real_end, args.scale_min, args.scale_max)
        log(f"自动统一 scale(USD->REAL)={global_scale:.12g}")

    base_all_scaled = base_all * global_scale
    try:
        T_hint_start, s_hint_start = one_state_rigid_icp(
            base_all_scaled, real_start, args.trim, min(args.coarse_samples, 900), 9
        )
    except Exception:
        T_hint_start, s_hint_start = np.eye(4), float("inf")
    try:
        T_hint_end, s_hint_end = one_state_rigid_icp(
            base_all_scaled, real_end, args.trim, min(args.coarse_samples, 900), 9
        )
    except Exception:
        T_hint_end, s_hint_end = np.eye(4), float("inf")
    T_hint = T_hint_start if s_hint_start <= s_hint_end else T_hint_end
    log(f"scale-first intact rigid hint: observed_start={s_hint_start:.6g}, observed_end={s_hint_end:.6g}")

    target_diag = bbox_diag(np.concatenate([real_start, real_end], axis=0))
    target_static_union = None
    if has_parts:
        target_static_union = np.concatenate([rs_sta, re_sta], axis=0)
        target_static_union = subsample(target_static_union, max(args.real_samples, 5000), 9400)

    candidates = []
    sides = [args.body] if args.body in {"body0", "body1"} else ["body1", "body0"]

    # ------------------------------------------------------------------
    # STEP B. 一个 joint 一个 joint 测。每个候选严格 low/up，不拟合任意 q。
    # ------------------------------------------------------------------
    for joint in movable:
        try:
            low = float(joint["low"]); up = float(joint["up"])
        except Exception:
            log(f"跳过 joint[{joint['index']}]：limit 无效")
            continue
        if not (math.isfinite(low) and math.isfinite(up)) or abs(up - low) < 1e-12:
            log(f"跳过 joint[{joint['index']}]：limit 无效 {low}~{up}")
            continue
        for side in sides:
            try:
                pivot, axis, frame_src = joint_frame_in_blender(joint, body_objects, preferred_side=side)
            except Exception as exc:
                log(f"跳过 joint[{joint['index']}] side={side}：joint frame 失败：{exc}")
                continue
            side_node = first_target(joint, side) or WORLD_NODE
            comp = component_after_cut(graph, side_node, int(joint["index"]))
            # 如果该侧切断后仍连着 WORLD，它通常是固定基座侧，不应作为 moving subtree。
            if WORLD_NODE in comp:
                log(f"joint[{joint['index']}] side={side}: component 仍连接 WORLD，跳过作为 moving side")
                continue

            dyn = {m for m, b in mesh_assignment.items() if b in comp}
            # hierarchy fallback：把 component 中 body object 的 mesh descendants 加进来。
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
                log(f"joint[{joint['index']}] side={side} dynamic/static 无法分开，跳过")
                continue

            log(f"测试 joint[{joint['index']}] {joint['name']} side={side}: dynamic={len(dyn)}, static={len(sta)}")
            log("  dynamic meshes=" + ", ".join(sorted(o.name for o in dyn)[:24]))

            dyn_base = sample_world_vertices(
                dyn, max(1000, args.match_samples // 2),
                10000 + int(joint["index"]) * 10 + (0 if side == "body0" else 1),
            )
            sta_base = sample_world_vertices(
                sta, max(1400, args.match_samples // 2),
                11000 + int(joint["index"]) * 10 + (0 if side == "body0" else 1),
            )
            if len(dyn_base) < 20 or len(sta_base) < 20:
                continue

            M_low = motion_matrix_np(joint["cli"], low, args.base_value, pivot, axis, args.angle_unit, side)
            M_up = motion_matrix_np(joint["cli"], up, args.base_value, pivot, axis, args.angle_unit, side)
            dyn_low = apply_np(dyn_base, M_low) * global_scale
            dyn_up = apply_np(dyn_base, M_up) * global_scale
            sta_scaled = sta_base * global_scale
            src_low = compose_state(dyn_base, sta_base, M_low, args.match_samples, 12001) * global_scale
            src_up = compose_state(dyn_base, sta_base, M_up, args.match_samples, 12002) * global_scale

            # 有 static GT 时，先只用静态部分求世界刚体位姿；这样错误 drawer/door 很难靠 whole ICP 硬贴过去。
            if has_parts:
                try:
                    T_static, static_fit = one_state_rigid_icp(
                        sta_scaled, target_static_union,
                        args.trim, max(900, args.coarse_samples), max(12, args.match_iter),
                        initial_hint=T_hint,
                    )
                except Exception as exc:
                    log(f"  static ICP 失败：{exc}")
                    continue
            else:
                T_static, static_fit = T_hint.copy(), float("nan")

            for swapped in (False, True):
                tgt_low = real_end if swapped else real_start
                tgt_up = real_start if swapped else real_end
                try:
                    if has_parts:
                        T = T_static.copy()
                    else:
                        T, _ = shared_rigid_icp(
                            src_low, src_up, tgt_low, tgt_up,
                            args.trim, args.coarse_samples, args.match_iter,
                            initial_hint=T_hint,
                        )

                    whole_low = symmetric_rmse(src_low, tgt_low, T, args.trim)
                    whole_up = symmetric_rmse(src_up, tgt_up, T, args.trim)
                    whole = 0.5 * (whole_low + whole_up) / target_diag

                    dyn_score = sta_score = motion_score = size_pen = axis_pen = 0.0
                    part_score = None
                    if has_parts:
                        tgt_low_dyn = re_dyn if swapped else rs_dyn
                        tgt_up_dyn = rs_dyn if swapped else re_dyn
                        tgt_low_sta = re_sta if swapped else rs_sta
                        tgt_up_sta = rs_sta if swapped else re_sta
                        d1 = symmetric_rmse(dyn_low, tgt_low_dyn, T, args.trim)
                        d2 = symmetric_rmse(dyn_up, tgt_up_dyn, T, args.trim)
                        s1 = symmetric_rmse(sta_scaled, tgt_low_sta, T, args.trim)
                        s2 = symmetric_rmse(sta_scaled, tgt_up_sta, T, args.trim)
                        dyn_score = 0.5 * (d1 + d2) / target_diag
                        sta_score = 0.5 * (s1 + s2) / target_diag
                        motion_score = dynamic_motion_error(dyn_low, dyn_up, tgt_low_dyn, tgt_up_dyn, T, target_diag)
                        size_pen = size_ratio_penalty(dyn_low, dyn_up, tgt_low_dyn, tgt_up_dyn)
                        part_score = 0.62 * dyn_score + 0.16 * sta_score + 0.12 * motion_score + 0.10 * size_pen

                    real_axis_pts = real_axis_r if joint["cli"] == "r" else real_axis_p
                    pivot_scaled = np.array([pivot.x, pivot.y, pivot.z], dtype=np.float64) * global_scale
                    axis_np = np.array([axis.x, axis.y, axis.z], dtype=np.float64)
                    axis_pen = axis_alignment_penalty(pivot_scaled, axis_np, T, real_axis_pts, target_diag)

                    if has_parts:
                        # dynamic/static 是判定“到底动的是门还是抽屉”的主信号；whole 只辅助。
                        score = (1.0 - args.part_weight) * whole + args.part_weight * part_score
                    else:
                        score = whole
                    if real_axis_pts is not None:
                        score = 0.88 * score + 0.12 * axis_pen

                    row = {
                        "score": float(score),
                        "whole": float(whole),
                        "part": None if part_score is None else float(part_score),
                        "dyn_score": float(dyn_score),
                        "sta_score": float(sta_score),
                        "motion_score": float(motion_score),
                        "size_pen": float(size_pen),
                        "axis_pen": float(axis_pen),
                        "joint": joint,
                        "side": side,
                        "swapped": swapped,
                        "pivot": pivot.copy(),
                        "axis": axis.copy(),
                        "frame_src": frame_src,
                        "dyn": dyn,
                        "sta": sta,
                        "T": T,
                    }
                    candidates.append(row)
                    log(
                        f"  candidate swapped={swapped} score={score:.7g} whole={whole:.7g} "
                        f"dyn={dyn_score:.7g} sta={sta_score:.7g} motion={motion_score:.7g} "
                        f"size={size_pen:.7g} axis={axis_pen:.7g}"
                    )
                except Exception as exc:
                    log(f"  candidate swapped={swapped} 失败：{exc}")

    if not candidates:
        fail("所有 joint 候选都失败")
    candidates.sort(key=lambda r: (r["score"], int(r["joint"]["index"]), r["side"], r["swapped"]))
    best = candidates[0]
    log("================ TOP candidates ================")
    for rank, row in enumerate(candidates[:12], 1):
        jj = row["joint"]
        log(
            f"#{rank} score={row['score']:.8g} joint[{jj['index']}] {jj['name']} "
            f"type={jj['cli']} side={row['side']} swapped={row['swapped']} "
            f"whole={row['whole']:.6g} dyn={row['dyn_score']:.6g} static={row['sta_score']:.6g} axis={row['axis_pen']:.6g}"
        )

    j = best["joint"]
    side = best["side"]
    swapped = bool(best["swapped"])
    low = float(j["low"]); up = float(j["up"])
    pivot: Vector = best["pivot"]
    axis: Vector = best["axis"]
    dyn: set[bpy.types.Object] = best["dyn"]
    sta: set[bpy.types.Object] = best["sta"]

    # ------------------------------------------------------------------
    # STEP C. 选中 joint 后，允许用真实 static 对 scale 做小范围细化；再做高精度刚体 ICP。
    # ------------------------------------------------------------------
    scale_final = global_scale
    sta_hi = sample_world_vertices(sta, max(4500, args.icp_samples // 2), 30002)
    if has_parts and not args.no_scale_refine:
        src_static_size = robust_size(sta_hi * scale_final)
        dst_static_size = robust_size(target_static_union)
        if src_static_size > 1e-12 and dst_static_size > 1e-12:
            correction = float(np.clip(dst_static_size / src_static_size, 0.85, 1.15))
            scale_final *= correction
            log(f"selected-joint static scale refine: correction={correction:.9g}, final_scale={scale_final:.12g}")

    dyn_hi = sample_world_vertices(dyn, max(4500, args.icp_samples // 2), 30001)
    M_low = motion_matrix_np(j["cli"], low, args.base_value, pivot, axis, args.angle_unit, side)
    M_up = motion_matrix_np(j["cli"], up, args.base_value, pivot, axis, args.angle_unit, side)
    dyn_low_hi = apply_np(dyn_hi, M_low) * scale_final
    dyn_up_hi = apply_np(dyn_hi, M_up) * scale_final
    sta_hi_scaled = sta_hi * scale_final
    s_low = compose_state(dyn_hi, sta_hi, M_low, args.icp_samples, 31001) * scale_final
    s_up = compose_state(dyn_hi, sta_hi, M_up, args.icp_samples, 31002) * scale_final
    tgt_low = real_end if swapped else real_start
    tgt_up = real_start if swapped else real_end

    if has_parts:
        T_static_final, static_rmse0 = one_state_rigid_icp(
            sta_hi_scaled, target_static_union,
            args.trim, args.icp_coarse_samples, args.icp_iter,
            initial_hint=best["T"],
        )
        # 再尝试 whole-pair 小步 refinement；只有不破坏 static 对齐时才接受。
        try:
            T_pair, pair_rmse = shared_rigid_icp(
                s_low, s_up, tgt_low, tgt_up,
                args.trim, args.icp_coarse_samples, min(args.icp_iter, 18),
                initial_hint=T_static_final,
            )
            static_before = 0.5 * (
                symmetric_rmse(sta_hi_scaled, rs_sta, T_static_final, args.trim) +
                symmetric_rmse(sta_hi_scaled, re_sta, T_static_final, args.trim)
            )
            static_after = 0.5 * (
                symmetric_rmse(sta_hi_scaled, rs_sta, T_pair, args.trim) +
                symmetric_rmse(sta_hi_scaled, re_sta, T_pair, args.trim)
            )
            if static_after <= max(static_before * 1.15, static_before + target_diag * 0.004):
                T_final = T_pair
                final_score = pair_rmse
                log(f"接受 whole-pair refinement: static {static_before:.6g}->{static_after:.6g}")
            else:
                T_final = T_static_final
                final_score = static_rmse0
                log(f"拒绝 whole-pair refinement（会破坏 static）: {static_before:.6g}->{static_after:.6g}")
        except Exception as exc:
            T_final = T_static_final
            final_score = static_rmse0
            log(f"whole-pair refinement 失败，保留 static ICP：{exc}")
    else:
        T_final, final_score = shared_rigid_icp(
            s_low, s_up, tgt_low, tgt_up,
            args.trim, args.icp_coarse_samples, args.icp_iter,
            initial_hint=best["T"],
        )

    det = float(np.linalg.det(T_final[:3, :3]))
    if abs(det - 1.0) > 1e-3:
        fail(f"最终 rigid 部分不是 proper rotation，det={det}")

    log("================ SELECTED ================")
    log(f"joint[{j['index']}] {j['name']} type={j['kind']} side={side}")
    log(f"USD scale={scale_final:.12g}")
    log(f"low={low} -> REAL {'end' if swapped else 'start'} -> GT start")
    log(f"up ={up} -> REAL {'start' if swapped else 'end'} -> GT end")
    log(f"dynamic meshes={len(dyn)}, static meshes={len(sta)}, final_fit={final_score:.9g}")

    # ------------------------------------------------------------------
    # STEP D. 严格按用户旧 GT 目录格式导出。
    # ------------------------------------------------------------------
    out_root.mkdir(parents=True, exist_ok=True)
    (out_root / "images").mkdir(parents=True, exist_ok=True)
    for state in ("start", "end"):
        state_dir = out_root / state
        if state_dir.exists():
            import shutil
            shutil.rmtree(state_dir)
        state_dir.mkdir(parents=True, exist_ok=True)
    for name in (
        "axis_rotate.ply", "axis_rotate_oppo.ply",
        "axis_translate.ply", "axis_translate_oppo.ply", "trans.json",
    ):
        p = out_root / name
        if p.exists():
            p.unlink()

    tri = not args.no_triangulate
    global_np = T_final @ scale_np(scale_final)
    export_state_files(out_root, "start", meshes, dyn, M_low, global_np, args.ascii_ply, tri)
    export_state_files(out_root, "end", meshes, dyn, M_up, global_np, args.ascii_ply, tri)

    p0 = np.array([pivot.x, pivot.y, pivot.z], dtype=np.float64) * scale_final
    a0 = np.array([axis.x, axis.y, axis.z], dtype=np.float64)
    p_final = apply_np(p0.reshape(1, 3), T_final)[0]
    a_final = T_final[:3, :3] @ a0
    a_final /= max(np.linalg.norm(a_final), 1e-12)
    diag = bbox_diag(read_ply_xyz(out_root / "start" / "start_rotate.ply", 22000, 40001))
    axis_stem = "axis_rotate"
    write_axis_ply(out_root / f"{axis_stem}.ply", p_final, a_final, diag, args.ascii_ply)
    write_axis_ply(out_root / f"{axis_stem}_oppo.ply", p_final, -a_final, diag, args.ascii_ply)

    if j["cli"] == "p":
        low_out = low * scale_final
        up_out = up * scale_final
    else:
        low_out = low
        up_out = up
    write_trans_json(out_root / "trans.json", int(j["index"]), j["cli"], low_out, up_out, p_final, a_final)

    payload = {
        "joint_index": int(j["index"]),
        "joint_name": str(j["name"]),
        "joint_type": str(j["cli"]),
        "moving_body": side,
        "low": low,
        "up": up,
        "scale": float(scale_final),
        "low_real_label": "end" if swapped else "start",
        "up_real_label": "start" if swapped else "end",
        "swapped": swapped,
        "score": float(best["score"]),
        "final_fit": float(final_score),
    }
    print("__GT_V3_RESULT__=" + json.dumps(payload, ensure_ascii=False), flush=True)
    log(f"完成：{out_root}")
    log("GT 根目录仅保留 start/ end/ images/ axis_* / trans.json；不写 debug report")


if __name__ == "__main__":
    print("usd_core_v7.py is an internal Blender helper; run stage1_joint_colors_v7.py or stage2_generate_gt_v7.py instead.")
