#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Blender finalizer for GT Pair V7.

The final start/end geometry is generated from the selected USD joint and one
shared global scale+R+t.  Manual axis correction and one shared dynamic correction
can be baked after the global transform, so GUI preview and saved GT stay matched.

The original V7 config used USD lowerLimit / upperLimit relative to q_base.  The
manual-refine GUI extends that config with explicit q_start / q_end while keeping the
old fields valid.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import shutil
import sys
from pathlib import Path

import numpy as np
from mathutils import Euler, Vector

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
import usd_core_v7 as C
import isaac_texture_export_v10_2 as V10
from pxr import Usd

VERSION = "7.4.0-articulated-mdl-pbr-texture-roles"


def cfg_vec(cfg: dict, key: str, fallback_key: str | None = None) -> np.ndarray:
    value = cfg.get(key)
    if value is None and fallback_key is not None:
        value = cfg.get(fallback_key)
    if value is None:
        value = [0.0, 0.0, 0.0]
    arr = np.asarray(value, dtype=np.float64).reshape(3)
    if not np.all(np.isfinite(arr)):
        C.fail(f"V7 config 中 {key} 无效")
    return arr


def rot_xyz_np(deg: np.ndarray) -> np.ndarray:
    e = Euler(tuple(math.radians(float(x)) for x in np.asarray(deg, dtype=np.float64).reshape(3)), "XYZ")
    m = e.to_matrix()
    return np.array([[float(m[r][c]) for c in range(3)] for r in range(3)], dtype=np.float64)


def translate_np(vec: np.ndarray) -> np.ndarray:
    M = np.eye(4, dtype=np.float64)
    M[:3, 3] = np.asarray(vec, dtype=np.float64).reshape(3)
    return M


def normalize_np(vec: np.ndarray) -> np.ndarray:
    v = np.asarray(vec, dtype=np.float64).reshape(3)
    n = float(np.linalg.norm(v))
    if n < 1e-12:
        C.fail("V7 config 中 axis 方向退化")
    return v / n


def axis_centered_basis_np(axis: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    w = normalize_np(axis)
    helper = np.array([0.0, 0.0, 1.0], dtype=np.float64)
    if abs(float(np.dot(w, helper))) > 0.90:
        helper = np.array([0.0, 1.0, 0.0], dtype=np.float64)
    u = normalize_np(np.cross(helper, w))
    v = normalize_np(np.cross(w, u))
    return u, v, w


def axis_centered_transform_np(pivot: np.ndarray, axis: np.ndarray, rotation_deg: np.ndarray) -> np.ndarray:
    u, v, w = axis_centered_basis_np(axis)
    basis = np.column_stack([u, v, w])
    local = rot_xyz_np(rotation_deg)
    Rm = basis @ local @ basis.T
    p = np.asarray(pivot, dtype=np.float64).reshape(3)
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = Rm
    T[:3, 3] = p - Rm @ p
    return T


def rotate_about_np(center: np.ndarray, rotation_deg: np.ndarray) -> np.ndarray:
    M = np.eye(4, dtype=np.float64)
    M[:3, :3] = rot_xyz_np(rotation_deg)
    c = np.asarray(center, dtype=np.float64).reshape(3)
    return translate_np(c) @ M @ translate_np(-c)


def parse_args():
    argv = sys.argv
    raw = argv[argv.index("--") + 1:] if "--" in argv else []
    p = argparse.ArgumentParser()
    p.add_argument("--usd", required=True)
    p.add_argument("--output-root", required=True)
    p.add_argument("--config", required=True)
    p.add_argument("--source-frame", type=float, default=0.0)
    p.add_argument("--angle-unit", choices=("deg", "rad"), default="deg")
    p.add_argument("--ascii-ply", action="store_true")
    p.add_argument("--no-triangulate", action="store_true")
    p.add_argument("--texture-map")
    p.add_argument("--texture-search-root", action="append", default=[])
    p.add_argument("--mdl-textures", choices=("auto", "force", "off"), default="auto")
    p.add_argument("--uv-fallback", choices=("auto", "smart", "box", "none"), default="auto")
    p.add_argument("--force-smart-uv", action="store_true")
    p.add_argument("--smart-uv-angle-limit", type=float, default=66.0)
    p.add_argument("--smart-uv-island-margin", type=float, default=0.02)
    p.add_argument("--smart-uv-area-weight", type=float, default=0.0)
    p.add_argument("--generated-uv-tiling", type=float, default=1.0)
    p.add_argument("--allow-missing-textures", action="store_true",
                   help="Continue with explicit warnings when a referenced texture cannot be recovered.")
    return p.parse_args(raw)



def _safe_texture_name(src: Path, used: set[str]) -> str:
    base = re.sub(r'[<>:"/\\|?*\x00-\x1f]+', "_", src.name).strip(" ._") or "texture"
    stem = Path(base).stem or "texture"
    suffix = Path(base).suffix or src.suffix
    candidate = stem + suffix
    idx = 2
    while candidate.casefold() in used:
        candidate = f"{stem}_{idx}{suffix}"
        idx += 1
    used.add(candidate.casefold())
    return candidate


def copy_material_textures_into_gt(
    gt_root: Path,
    material_textures: dict[str, Path],
) -> tuple[dict[str, Path], list[Path]]:
    """Copy source images under sim/gt/images/textures and relink Blender images.

    The Start and End .blend files are siblings, so image paths are authored
    relative to either state directory as ``//../images/textures/<file>``.
    Packed images remain embedded as an additional portability safeguard.
    """
    texture_dir = gt_root / "images" / "textures"
    texture_dir.mkdir(parents=True, exist_ok=True)
    used_names: set[str] = set()
    copied_by_source: dict[str, Path] = {}
    local_bindings: dict[str, Path] = {}
    copied_files: list[Path] = []

    def copy_source(src: Path) -> Path | None:
        if not src.is_file():
            return None
        key = os.path.normcase(str(src.resolve()))
        dst = copied_by_source.get(key)
        if dst is None:
            dst = texture_dir / _safe_texture_name(src, used_names)
            shutil.copy2(src, dst)
            copied_by_source[key] = dst.resolve()
            copied_files.append(dst.resolve())
        return dst.resolve()

    for material_name, raw_path in material_textures.items():
        dst = copy_source(Path(raw_path))
        if dst is not None:
            local_bindings[material_name] = dst

    for image in V10.bpy.data.images:
        if image.source in {"GENERATED", "VIEWER"}:
            continue
        raw = str(image.filepath or "")
        if not raw:
            # Packed image data is preserved inside the native .blend.
            continue
        try:
            src = Path(V10.bpy.path.abspath(raw))
        except Exception:
            continue
        dst = copy_source(src)
        if dst is None:
            # Do not break a packed image whose original source file has vanished.
            if getattr(image, "packed_file", None) is not None:
                continue
            continue
        # Pack from the valid absolute copy before authoring state-relative paths.
        # The current .blend has not yet been saved under gt/start or gt/end.
        image.filepath = str(dst)
        try:
            image.pack()
        except Exception as exc:
            C.log(f"Warning: image packing failed; relative texture copy is retained: {exc}")
        # Both state .blend files live in gt/start and gt/end respectively.
        # A shared relative reference works from either sibling directory.
        relative = os.path.relpath(dst, gt_root / "start").replace("\\", "/")
        image.filepath = "//" + relative
        try:
            image.filepath_raw = image.filepath
        except Exception:
            pass

    return local_bindings, copied_files


def texture_repair_is_needed(
    usd: Path,
    imported: list,
    meshes: list,
    texture_index: dict[str, list[Path]],
    texture_map: dict | None,
    texture_map_path: Path | None,
    search_roots: list[Path],
) -> bool:
    """Recover only slots whose Blender material or declared image is absent.

    A valid image already connected in Blender is authoritative. USD/MDL paths can
    be stale (for example, authored under another machine's Temp directory), and
    must never cause a working Blender material to be replaced.
    """
    records, _missing = V10.collect_usd_material_records(usd, texture_index, search_roots)
    object_map, _ = V10.match_usd_records_to_blender(records, imported)
    for obj in meshes:
        for slot_index, material in V10.object_material_slots(obj):
            record = V10.usd_record_for_material_slot(obj, slot_index, object_map.get(obj))
            _map_record, map_texture, _score, _reason = V10.choose_texture_map_record_for_object(
                obj, texture_map, texture_map_path, texture_index, search_roots,
                slot_index=slot_index,
            )
            if V10.material_recovery_needed(material, record, map_texture):
                C.log(f"Material recovery needed: {obj.name} slot={slot_index}")
                return True

    return False


def build_texture_context(
    usd: Path,
    out_root: Path,
    args: argparse.Namespace,
    imported: list,
    meshes: list,
) -> tuple[dict[str, list[Path]], dict[str, Path], dict[str, dict]]:
    images_dir = out_root / "images"
    images_dir.mkdir(parents=True, exist_ok=True)
    explicit_map = Path(args.texture_map).resolve() if args.texture_map else None
    if explicit_map is None:
        for candidate in (
            usd.parent / V10.TEXTURE_MAP_FILENAME,
            usd.parent / "gt" / V10.TEXTURE_MAP_FILENAME,
            usd.parent / "gt" / "images" / V10.TEXTURE_MAP_FILENAME,
        ):
            if candidate.is_file():
                explicit_map = candidate.resolve()
                break
    extra_roots = [Path(p).resolve() for p in args.texture_search_root]
    texture_map, texture_map_path = V10.discover_texture_map(explicit_map, usd, images_dir, out_root)
    search_roots = V10.unique_existing_directories([
        images_dir,
        images_dir.parent,
        usd.parent / "gt" / "images",
        usd.parent / "gt",
        usd.parent,
        usd.parent.parent,
        *( [texture_map_path.parent] if texture_map_path else [] ),
        *extra_roots,
    ])
    texture_index = V10.build_texture_index_from_roots(search_roots)
    texture_states = [V10.inspect_object_texture_state(obj) for obj in meshes]
    classification_report = {
        "version": 2,
        "policy": "preserve_native_materials_recover_only_missing_slots",
        "objects": texture_states,
        "summary": {
            key: sum(1 for item in texture_states if item.get("classification") == key)
            for key in ("missing", "base_color", "direct_texture", "uv_mapped_texture", "mixed")
        },
    }
    (out_root / "texture_classification.json").write_text(
        json.dumps(classification_report, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    for item in texture_states:
        C.log(
            f"Texture classification: {item['object']} -> {item['classification']} "
            f"| UV={item.get('uv_layers', [])} | Mapping={item.get('mapping_nodes', [])}"
        )
    repair_needed = texture_repair_is_needed(
        usd, imported, meshes, texture_index, texture_map, texture_map_path, search_roots
    )
    if repair_needed:
        C.log("Missing or unresolved USD texture detected; running automatic texture recovery.")
        if texture_index:
            # Missing images are checked per active slot below. Unused images or
            # a valid constant-color material must not make the whole asset fail.
            V10.remap_textures(images_dir, False, texture_index)
        V10.repair_mdl_textures(
            usd_path=usd,
            images_dir=images_dir,
            output_root=out_root,
            imported_objects=imported,
            mode=args.mdl_textures,
            strict=not args.allow_missing_textures,
            uv_fallback=args.uv_fallback,
            generated_uv_tiling=args.generated_uv_tiling,
            force_smart_uv=args.force_smart_uv,
            smart_uv_angle_limit=args.smart_uv_angle_limit,
            smart_uv_island_margin=args.smart_uv_island_margin,
            smart_uv_area_weight=args.smart_uv_area_weight,
            texture_index=texture_index,
            texture_map=texture_map,
            texture_map_path=texture_map_path,
            texture_search_roots=search_roots,
        )
    else:
        C.log("All used Blender materials are valid; preserving native colors, textures and shader parameters.")
    post_states = [V10.inspect_object_texture_state(obj) for obj in meshes]
    classification_report["post_recovery_objects"] = post_states
    classification_report["post_recovery_summary"] = {
        key: sum(1 for item in post_states if item.get("classification") == key)
        for key in ("missing", "base_color", "direct_texture", "uv_mapped_texture", "mixed")
    }
    (out_root / "texture_classification.json").write_text(
        json.dumps(classification_report, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    material_textures = V10.collect_material_texture_bindings(meshes)
    material_profiles = V10.collect_material_export_profiles(meshes)
    local_textures, copied_files = copy_material_textures_into_gt(out_root, material_textures)
    texture_index = V10.build_texture_index_from_roots([images_dir, images_dir / "textures", *search_roots])
    C.log(
        "textured V7 material assets: "
        f"materials={sum(not k.startswith('__norm__') for k in local_textures)} "
        f"copied_textures={len(copied_files)}"
    )
    return texture_index, local_textures, material_profiles


def export_state_files_textured(
    out_root: Path,
    state_name: str,
    objects,
    dynamic_set: set,
    motion_np: np.ndarray,
    global_np: np.ndarray,
    ascii_ply: bool,
    triangulate: bool,
    texture_index: dict[str, list[Path]],
    material_textures: dict[str, Path],
    material_profiles: dict[str, dict],
) -> None:
    state_dir = out_root / state_name
    state_dir.mkdir(parents=True, exist_ok=True)
    for subset, filename in (
        ("all", f"{state_name}_rotate.ply"),
        ("dynamic", f"{state_name}_dynamic_rotate.ply"),
        ("static", f"{state_name}_static_rotate.ply"),
    ):
        verts, faces = C.collect_geometry_arrays(objects, dynamic_set, motion_np, global_np, subset, triangulate)
        if len(verts) == 0:
            C.fail(f"{filename} 对应 subset={subset} 为空")
        C.write_ply(state_dir / filename, verts, faces, ascii_ply)

    baked, coll = C.make_baked_objects_for_obj(objects, dynamic_set, motion_np, global_np)
    try:
        source_order = sorted((o for o in objects if o.type == "MESH"), key=lambda o: o.name.casefold())
        for idx, source in enumerate(source_order):
            if idx >= len(baked):
                continue
            baked_obj = baked[idx]
            source_materials = [slot.material for slot in source.material_slots]
            material_indices = [polygon.material_index for polygon in baked_obj.data.polygons]
            baked_obj.data.materials.clear()
            for material in source_materials:
                # Retain empty slots too: removing one shifts every subsequent
                # polygon.material_index and paints faces with the wrong material.
                baked_obj.data.materials.append(material)
            # Clearing Blender's material table resets polygon indices to zero.
            for polygon, material_index in zip(baked_obj.data.polygons, material_indices):
                polygon.material_index = material_index
            baked_obj.data.update()
            # Guard against losing UV/material data while duplicating evaluated
            # meshes for the articulated state. A source mesh with UVs must keep
            # the same UV layer names on its baked counterpart.
            source_uvs = [layer.name for layer in getattr(source.data, "uv_layers", [])]
            baked_uvs = [layer.name for layer in getattr(baked_obj.data, "uv_layers", [])]
            if source_uvs and not set(source_uvs).issubset(set(baked_uvs)):
                C.fail(
                    f"Baked mesh lost UV layers: object={source.name}, "
                    f"source={source_uvs}, baked={baked_uvs}"
                )
            source_state = V10.inspect_object_texture_state(source)
            baked_state = V10.inspect_object_texture_state(baked_obj)
            if source_state.get("classification") in {"direct_texture", "uv_mapped_texture"}:
                if baked_state.get("classification") == "missing":
                    C.fail(
                        f"Baked mesh lost its connected image material: "
                        f"object={source.name}, source={source_state.get('classification')}"
                    )
        # Save a native Blender scene before the OBJ exporter joins/converts the
        # baked meshes. This preserves the original USD-imported material node
        # graphs, image textures, UV layers and per-face material assignments.
        # The final renderer can use this scene directly instead of round-tripping
        # fridge3 through OBJ/MTL.
        scene_path = state_dir / f"{state_name}_scene.blend"
        original_hide_render = {obj: obj.hide_render for obj in objects}
        try:
            for source in objects:
                source.hide_render = True
            for baked_obj in baked:
                baked_obj.hide_render = False
                baked_obj.hide_set(False)
            # Embed referenced image data in the .blend so the scene remains
            # portable even if the original USD/MDL texture path was temporary.
            try:
                V10.bpy.ops.file.pack_all()
            except Exception as exc:
                C.log(f"Warning: Blender image packing failed; relative texture copies remain available: {exc}")
            V10.bpy.ops.wm.save_as_mainfile(filepath=str(scene_path), check_existing=False, relative_remap=False)
            if not scene_path.is_file() or scene_path.stat().st_size <= 0:
                C.fail(f"Native Blender scene was not saved correctly: {scene_path}")
            C.log(f"Native Blender scene saved with UV/material graph: {scene_path}")
        finally:
            for source, was_hidden in original_hide_render.items():
                source.hide_render = was_hidden

        obj_path = state_dir / f"{state_name}.obj"
        V10.export_joined_obj(obj_path, baked, triangulate, state_name)
        V10.patch_mtl_relative_paths(obj_path.with_suffix(".mtl"), texture_index, material_textures, material_profiles)
        usage = V10.validate_obj_material_usage(obj_path)
        V10.validate_obj_texture_chain(obj_path, usage, material_textures)
    finally:
        C.cleanup_collection(coll)



def main():
    a = parse_args()
    usd = Path(a.usd).resolve()
    if usd.suffix.casefold() not in {".usd", ".usda", ".usdc"}:
        C.fail(f"只支持 .usd/.usda/.usdc 输入：{usd}")
    out_root = Path(a.output_root).resolve()
    cfg = json.loads(Path(a.config).read_text(encoding="utf-8"))
    joint_index = int(cfg["joint_index"])
    moving_side = str(cfg["moving_body"])
    scale = float(cfg["scale"])
    T = np.asarray(cfg["rigid_transform"], dtype=np.float64).reshape(4, 4)
    base_value = float(cfg["base_value"])
    swapped = bool(cfg.get("swapped", False))
    if scale <= 0 or not np.all(np.isfinite(T)) or not math.isfinite(base_value):
        C.fail("V7 config 中 scale/T/base_value 无效")
    axis_translation = cfg_vec(cfg, "axis_translation")
    axis_rotation_deg = cfg_vec(cfg, "axis_rotation_deg")
    axis_flipped = bool(cfg.get("axis_flipped", False))
    axis_center_rotation_deg = cfg_vec(cfg, "axis_center_rotation_deg")
    dynamic_translation_start = cfg_vec(cfg, "dynamic_translation_start", "dynamic_translation")
    dynamic_rotation_deg_start = cfg_vec(cfg, "dynamic_rotation_deg_start", "dynamic_rotation_deg")
    dynamic_translation_end = cfg_vec(cfg, "dynamic_translation_end", "dynamic_translation")
    dynamic_rotation_deg_end = cfg_vec(cfg, "dynamic_rotation_deg_end", "dynamic_rotation_deg")

    C.clear_scene()
    imported = C.import_usd(usd)
    C.freeze_reference_frame(imported, a.source_frame)
    meshes = [o for o in imported if o.type == "MESH"]
    if not meshes:
        C.fail("USD 导入后没有 Mesh")

    stage = Usd.Stage.Open(str(usd))
    joints = C.read_joints(stage)
    selected = [j for j in joints if int(j["index"]) == joint_index]
    if len(selected) != 1:
        C.fail(f"找不到唯一 joint index={joint_index}")
    j = selected[0]
    if j.get("cli") not in {"r", "p"}:
        C.fail(f"joint[{joint_index}] 不是 revolute/prismatic")
    low = float(j["low"])
    up = float(j["up"])
    if not (math.isfinite(low) and math.isfinite(up)):
        C.fail("selected joint limit 无效")

    body_paths = set()
    for jj in joints:
        body_paths.update(jj.get("body0") or [])
        body_paths.update(jj.get("body1") or [])
    body_objects = C.find_body_objects(body_paths, imported)
    mesh_assignment, _ = C.assign_meshes_to_bodies(meshes, body_objects)
    graph = C.build_body_graph(joints)

    pivot, axis, frame_src = C.joint_frame_in_blender(j, body_objects, preferred_side=moving_side)
    side_node = C.first_target(j, moving_side) or C.WORLD_NODE
    comp = C.component_after_cut(graph, side_node, joint_index)
    if C.WORLD_NODE in comp:
        C.fail(f"selected moving side {moving_side} 仍连接 WORLD")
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

    q_start = float(cfg.get("q_start", low))
    q_end = float(cfg.get("q_end", up))
    if not (math.isfinite(q_start) and math.isfinite(q_end)):
        C.fail("V7 manual config 中 q_start/q_end 无效")

    global_np = T @ C.scale_np(scale)

    p0 = np.asarray([pivot.x, pivot.y, pivot.z], dtype=np.float64) * scale
    p_final = C.apply_np(p0.reshape(1, 3), T)[0] + axis_translation
    a0 = np.asarray([axis.x, axis.y, axis.z], dtype=np.float64)
    a_final = T[:3, :3] @ a0
    a_final = rot_xyz_np(axis_rotation_deg) @ a_final
    a_final /= max(np.linalg.norm(a_final), 1e-12)
    if axis_flipped:
        a_final = -a_final
    axis_center_np = axis_centered_transform_np(p_final, a_final, axis_center_rotation_deg)
    global_export_np = axis_center_np @ global_np
    global_export_inv = np.linalg.inv(global_export_np)
    p_axis_out = C.apply_np(p_final.reshape(1, 3), axis_center_np)[0]
    a_axis_out = axis_center_np[:3, :3] @ a_final
    a_axis_out /= max(np.linalg.norm(a_axis_out), 1e-12)

    def dynamic_motion_for_state(q_value: float, state_name: str) -> np.ndarray:
        if bool(cfg.get("whole_rigid_gt", False)):
            joint_final = np.eye(4, dtype=np.float64)
        else:
            if j["cli"] == "p":
                q_motion = float(q_value) * scale
                base_motion = float(base_value) * scale
            else:
                q_motion = float(q_value)
                base_motion = float(base_value)
            joint_final = C.motion_matrix_np(
                j["cli"], q_motion, base_motion,
                Vector(tuple(float(x) for x in p_final)),
                Vector(tuple(float(x) for x in a_final)),
                a.angle_unit, moving_side,
            )
        if state_name == "start":
            dyn_t = dynamic_translation_start
            dyn_r = dynamic_rotation_deg_start
        else:
            dyn_t = dynamic_translation_end
            dyn_r = dynamic_rotation_deg_end
        final_delta = translate_np(dyn_t) @ rotate_about_np(p_axis_out, dyn_r) @ axis_center_np @ joint_final
        return global_export_inv @ final_delta @ global_np

    M_start = dynamic_motion_for_state(q_start, "start")
    M_end = dynamic_motion_for_state(q_end, "end")

    out_root.mkdir(parents=True, exist_ok=True)
    (out_root / "images").mkdir(parents=True, exist_ok=True)
    for state in ("start", "end"):
        p = out_root / state
        if p.exists():
            shutil.rmtree(p)
        p.mkdir(parents=True, exist_ok=True)
    for name in (
        "axis_rotate.ply", "axis_rotate_oppo.ply",
        "axis_translate.ply", "axis_translate_oppo.ply", "trans.json",
    ):
        p = out_root / name
        if p.exists():
            p.unlink()

    texture_index, material_textures, material_profiles = build_texture_context(
        usd, out_root, a, imported, meshes
    )
    tri = not a.no_triangulate
    export_state_files_textured(
        out_root, "start", meshes, dyn, M_start, global_export_np, a.ascii_ply, tri,
        texture_index, material_textures, material_profiles,
    )
    export_state_files_textured(
        out_root, "end", meshes, dyn, M_end, global_export_np, a.ascii_ply, tri,
        texture_index, material_textures, material_profiles,
    )
    # Axis follows the shared global scale/R/t plus the manual axis correction.
    diag = C.bbox_diag(C.read_ply_xyz(out_root / "start" / "start_rotate.ply", 24000, 41001))
    C.write_axis_ply(out_root / "axis_rotate.ply", p_axis_out, a_axis_out, diag, a.ascii_ply)
    C.write_axis_ply(out_root / "axis_rotate_oppo.ply", p_axis_out, -a_axis_out, diag, a.ascii_ply)

    # For prismatic, scale length-valued limits into the final real metric space.
    q_start_out = q_start * scale if j["cli"] == "p" else q_start
    q_end_out = q_end * scale if j["cli"] == "p" else q_end
    C.write_trans_json(out_root / "trans.json", joint_index, j["cli"], q_start_out, q_end_out, p_axis_out, a_axis_out)

    result = {
        "version": VERSION,
        "joint_index": joint_index,
        "joint_name": str(j["name"]),
        "joint_type": str(j["cli"]),
        "moving_body": moving_side,
        "low": low,
        "up": up,
        "q_start": q_start,
        "q_end": q_end,
        "base_value": base_value,
        "scale": scale,
        "low_real_label": "end" if swapped else "start",
        "up_real_label": "start" if swapped else "end",
        "swapped": swapped,
        "frame_source": frame_src,
        "dynamic_meshes": sorted(o.name for o in dyn),
    }
    print("__GT_V7_RESULT__=" + json.dumps(result, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    main()
