#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Blender helper: list every USD movable joint by its moving mesh subtree.

This stage is deliberately *manual*: it does not look at any real ArtGS mesh or
predicted axis.  It only reads the USD Physics graph, finds the moving subtree for
each limited Revolute/Prismatic joint, paints that subtree a stable preview color,
renders preview PNGs, saves a .blend, and writes a JSON legend consumed by stage 2.
"""
from __future__ import annotations

import argparse
import colorsys
import json
import math
import sys
from pathlib import Path

import bpy
from mathutils import Vector

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
import usd_core_v7 as C
from pxr import Usd

VERSION = "7.1.0-all-joint-index-preview"


def preview_rgba(slot: int) -> tuple[float, float, float, float]:
    # Golden-ratio hue stepping gives many distinguishable preview colors without
    # limiting the number of selectable joints.  The selector stored in JSON is the
    # sequence number, not this visual color.
    hue = (0.02 + (max(0, int(slot)) * 0.61803398875)) % 1.0
    # Use a deep, saturated palette so the moving joint subtree is easy to
    # distinguish from the light neutral body in the generated preview renders.
    r, g, b = colorsys.hsv_to_rgb(hue, 0.82, 0.48)
    return float(r), float(g), float(b), 1.0


def parse_args():
    argv = sys.argv
    raw = argv[argv.index("--") + 1:] if "--" in argv else []
    p = argparse.ArgumentParser()
    p.add_argument("--usd", required=True)
    p.add_argument("--out-dir", required=True)
    p.add_argument("--source-frame", type=float, default=0.0)
    p.add_argument("--offset", type=int, default=0)
    p.add_argument("--max-joints", type=int, default=0, help="0 means all movable joints")
    p.add_argument("--resolution", type=int, default=900)
    return p.parse_args(raw)


def choose_side_and_dyn(j, graph, mesh_assignment, body_objects, meshes):
    # body1 is the USD convention used by the user's exporter for the moving side.
    # If it is the world/base side, fall back to body0.  The chosen side is stored
    # in the legend, so stage 2 moves *exactly* the colored subtree.
    for side in ("body1", "body0"):
        side_node = C.first_target(j, side) or C.WORLD_NODE
        comp = C.component_after_cut(graph, side_node, int(j["index"]))
        if C.WORLD_NODE in comp:
            continue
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
        if dyn and sta:
            return side, dyn, sta
    return None, set(), set()


def material(name, rgba, metallic=0.0):
    m = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    m.diffuse_color = rgba
    m.use_nodes = True
    bsdf = m.node_tree.nodes.get("Principled BSDF") if m.node_tree else None
    if bsdf:
        bsdf.inputs["Base Color"].default_value = rgba
        bsdf.inputs["Roughness"].default_value = 0.42
        bsdf.inputs["Metallic"].default_value = metallic
    return m


def set_mat(obj, mat):
    if obj.type != "MESH":
        return
    obj.data.materials.clear()
    obj.data.materials.append(mat)
    for p in obj.data.polygons:
        p.material_index = 0


def world_bbox(objects):
    pts = []
    for o in objects:
        if o.type != "MESH":
            continue
        for c in o.bound_box:
            pts.append(o.matrix_world @ Vector(c))
    if not pts:
        return Vector((0, 0, 0)), 1.0
    mn = Vector((min(p.x for p in pts), min(p.y for p in pts), min(p.z for p in pts)))
    mx = Vector((max(p.x for p in pts), max(p.y for p in pts), max(p.z for p in pts)))
    center = (mn + mx) * 0.5
    diag = max((mx - mn).length, 1e-4)
    return center, diag


def look_at(cam, target):
    direction = Vector(target) - cam.location
    cam.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()


def setup_scene(objects, out_dir: Path, res: int):
    scene = bpy.context.scene
    try:
        scene.render.engine = "BLENDER_EEVEE_NEXT"
    except Exception:
        scene.render.engine = "BLENDER_EEVEE"
    scene.render.resolution_x = res
    scene.render.resolution_y = int(res * 0.78)
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    scene.render.film_transparent = False
    # A light neutral background keeps the dark joint colors legible.
    scene.world.color = (0.82, 0.82, 0.82)

    for o in list(bpy.data.objects):
        if o.type in {"LIGHT", "CAMERA"}:
            bpy.data.objects.remove(o, do_unlink=True)

    center, diag = world_bbox(objects)
    cdata = bpy.data.cameras.new("V7_JointPreviewCamera")
    cam = bpy.data.objects.new("V7_JointPreviewCamera", cdata)
    scene.collection.objects.link(cam)
    scene.camera = cam
    d = Vector((1.35, -1.55, 1.10)).normalized()
    cam.location = center + d * (diag * 1.65)
    cdata.lens = 52
    look_at(cam, center)

    for i, (vec, energy, size) in enumerate([
        ((1.2, -1.0, 1.6), 1250, 4.0),
        ((-1.2, -0.3, 0.7), 850, 3.0),
        ((0.1, 1.4, 1.1), 900, 3.5),
    ]):
        ld = bpy.data.lights.new(f"V7_Key_{i}", "AREA")
        ld.energy = energy
        ld.shape = "DISK"
        ld.size = size
        lo = bpy.data.objects.new(f"V7_Key_{i}", ld)
        lo.location = center + Vector(vec).normalized() * diag * 1.7
        scene.collection.objects.link(lo)
        look_at(lo, center)
    return scene


def render(scene, path: Path):
    scene.render.filepath = str(path)
    bpy.ops.render.render(write_still=True)


def main():
    a = parse_args()
    usd = Path(a.usd).resolve()
    out_dir = Path(a.out_dir).resolve()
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
    if stage is None:
        C.fail(f"Usd.Stage.Open 失败：{usd}")
    joints = C.read_joints(stage)
    movable = [j for j in joints if j.get("cli") in {"r", "p"}]
    if not movable:
        C.fail("USD 没有 Revolute/Prismatic joint")

    body_paths = set()
    for j in joints:
        body_paths.update(j.get("body0") or [])
        body_paths.update(j.get("body1") or [])
    body_objects = C.find_body_objects(body_paths, imported)
    mesh_assignment, _ = C.assign_meshes_to_bodies(meshes, body_objects)
    graph = C.build_body_graph(joints)

    entries = []
    for j in movable:
        side, dyn, sta = choose_side_and_dyn(j, graph, mesh_assignment, body_objects, meshes)
        if not side:
            C.log(f"joint[{j['index']}] {j['name']} 无法确定独立 moving subtree，跳过颜色预览")
            continue
        entries.append((j, side, dyn, sta))

    if not entries:
        C.fail("没有可颜色预览的 joint")
    start = max(0, int(a.offset))
    if int(a.max_joints) > 0:
        entries = entries[start: start + int(a.max_joints)]
    else:
        entries = entries[start:]

    neutral = material("V7_NEUTRAL", (0.72, 0.72, 0.74, 1.0))
    scene = setup_scene(meshes, out_dir, max(400, a.resolution))

    legend = []
    # One image per joint: full USD gray, only that moving subtree colored.  This avoids
    # ambiguity when two joint subtrees overlap/nest.
    for slot, (j, side, dyn, sta) in enumerate(entries):
        selector = str(start + slot + 1)
        rgba = preview_rgba(start + slot)
        color_mat = material(f"V7_JOINT_{int(selector):03d}", rgba)
        for o in meshes:
            set_mat(o, neutral)
        for o in dyn:
            set_mat(o, color_mat)
        img = out_dir / f"{int(selector):03d}_joint_{int(j['index'])}.png"
        render(scene, img)
        row = {
            "color": selector,
            "selector": selector,
            "rgba": [float(x) for x in rgba],
            "joint_index": int(j["index"]),
            "joint_name": str(j["name"]),
            "joint_type": str(j["cli"]),
            "moving_body": side,
            "low": None if j.get("low") is None else float(j["low"]),
            "up": None if j.get("up") is None else float(j["up"]),
            "dynamic_meshes": sorted(o.name for o in dyn),
            "preview": img.name,
        }
        legend.append(row)
        C.log(f"SELECT {selector:>3s} -> joint[{row['joint_index']}] {row['joint_name']} type={row['joint_type']} side={side}")
        C.log("  meshes=" + ", ".join(row["dynamic_meshes"][:30]))

    # Overview: paint each joint's subtree in its assigned color.  Individual images are
    # the authoritative preview when subtrees overlap.
    for o in meshes:
        set_mat(o, neutral)
    for slot, (_, _, dyn, _) in enumerate(entries):
        selector = str(start + slot + 1)
        color_mat = material(f"V7_JOINT_{int(selector):03d}", preview_rgba(start + slot))
        for o in dyn:
            set_mat(o, color_mat)
    render(scene, out_dir / "00_overview.png")

    import os
    try:
        usd_reference = os.path.relpath(usd, out_dir).replace('\\', '/')
    except ValueError:
        # USD and preview output may be on different Windows drive letters.
        usd_reference = usd.as_posix()

    payload = {
        "version": VERSION,
        "usd": usd_reference,
        "source_frame": float(a.source_frame),
        "offset": int(a.offset),
        "max_joints": int(a.max_joints),
        "colors": legend,
        "note": "Stage2 --joint/--jonit NUMBER selects exactly this joint_index + moving_body. No real predicted axis is used.",
    }
    (out_dir / "joint_colors.json").write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    lines = ["GT Pair V7 joint color legend", "=" * 68]
    for r in legend:
        t = "revolute" if r["joint_type"] == "r" else "prismatic"
        lines.append(f"{r['color']:>3s} -> joint[{r['joint_index']}] {r['joint_name']} | {t} | moving={r['moving_body']} | low={r['low']} up={r['up']}")
    if int(a.max_joints) > 0 and len(movable) > a.offset + len(entries):
        lines += ["", f"还有 {len(movable) - (a.offset + len(entries))} 个 movable joint 未显示；可用 --offset {a.offset + len(entries)} 再生成下一组，或 --max-joints 0 显示全部。"]
    (out_dir / "legend.txt").write_text("\n".join(lines) + "\n", encoding="utf-8")

    # Save the overview scene so the user can orbit it in Blender if desired.
    bpy.ops.wm.save_as_mainfile(filepath=str(out_dir / "joint_colors.blend"))
    print("__GT_V7_JOINT_COLORS__=" + str(out_dir / "joint_colors.json"), flush=True)


if __name__ == "__main__":
    main()
