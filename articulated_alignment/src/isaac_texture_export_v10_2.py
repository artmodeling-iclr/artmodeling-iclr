#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Blender 后台脚本：USD -> start/end OBJ + whole/dynamic/static PLY

核心约定：
1. 导入 USD 后，把所有已加载纹理按“文件名”重定向到 --images-dir。
2. --dynamic 指定活动部件；可以重复传入，默认包含其全部子对象。
3. --joint-object 用于确定关节原点；若不传 --pivot，则使用该对象的世界坐标原点。
4. --axis 表示原始关节轴，默认把整个模型绕关节原点旋转，使该轴对齐世界 +X。
5. 导入时的姿态被视为 --base-value（默认 0）；low/up 会相对该基准施加运动。
6. type=r 时 low/up 默认单位为度；type=p 时单位是 Blender 场景单位（通常为米）。
7. start/end OBJ 导出前会把全部 Mesh 按 Ctrl+J 逻辑合并为单一对象，分别命名 start/end；材质槽保留，并各自只生成一个同名 MTL。
8. V10.2.2 同时尝试 Blender 已加载图片、--images-dir、USD 图片 AssetPath、外部 MDL 中的图片引用、已有 usd_texture_map.json 与额外纹理搜索目录；对于没有任何图片引用的参数型 MDL，会提取颜色/透明度/粗糙度/金属度/IOR，自动生成兼容 OBJ 的贴图和 MTL 参数。

推荐先执行 --list-only，查看 USD 导入 Blender 后的对象名称和层级，再选择 joint/dynamic。

示例：
blender.exe --background --python usd_joint_export.py -- ^
  --usd "path/to/object/model.usd" ^
  --images-dir "path/to/object/gt/images" ^
  --list-only

blender.exe --background --python usd_joint_export.py -- ^
  --usd "path/to/object/model.usd" ^
  --images-dir "path/to/object/gt/images" ^
  --joint-object "RevoluteJoint" ^
  --dynamic "door" ^
  --type r --low 0 --up 90 ^
  --axis z --axis-space joint-local
"""

from __future__ import annotations

import argparse
import fnmatch
import hashlib
import json
import math
import os
import re
import sys
import traceback
from pathlib import Path
from typing import Any, Iterable, Sequence

import bpy
from mathutils import Euler, Matrix, Vector


SCRIPT_VERSION = "10.2.3-separate-textured-parts"


IMAGE_EXTENSIONS = {
    ".png", ".jpg", ".jpeg", ".tif", ".tiff", ".bmp", ".tga", ".webp",
    ".exr", ".hdr", ".dds", ".jp2",
}


def log(message: str) -> None:
    print(f"[usd_joint_export] {message}", flush=True)


def fail(message: str) -> "NoReturn":
    raise RuntimeError(message)


def parse_blender_args() -> argparse.Namespace:
    argv = sys.argv
    script_args = argv[argv.index("--") + 1:] if "--" in argv else []

    parser = argparse.ArgumentParser(
        description="Import USD, remap textures, move one joint and export start/end OBJ/PLY.",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--usd", required=True, help="输入 USD/USDZ/USDA/USDC 路径")
    parser.add_argument("--images-dir", required=True, help="按同名文件重定向纹理的目录，可递归搜索")
    parser.add_argument(
        "--texture-map",
        help=(
            "可选 usd_texture_map.json 路径；省略时会依次检查 USD 目录、"
            "gt 目录和 images 目录的上级目录。文件不存在时仍继续使用其他纹理策略"
        ),
    )
    parser.add_argument(
        "--texture-search-root",
        action="append",
        default=[],
        help="额外递归搜索纹理的目录，可重复传入；gt/images 始终保留并具有最高优先级",
    )
    parser.add_argument(
        "--output-root",
        help="输出根目录；默认是 <USD目录>/gt，内部自动创建 start 和 end",
    )
    parser.add_argument(
        "--textured-obj-dir",
        help=(
            "按部件拆分 OBJ 的输出目录；默认 <USD目录>/textured_obj，"
            "内部创建 start 和 end。每个 Mesh 单独生成 OBJ/MTL"
        ),
    )
    parser.add_argument(
        "--no-part-objs",
        action="store_true",
        help="关闭默认的 textured_obj/start|end 按部件 OBJ 导出",
    )

    parser.add_argument(
        "--list-only",
        action="store_true",
        help="只导入、重定向纹理并生成对象报告，不执行关节运动和导出",
    )
    parser.add_argument(
        "--report",
        help="对象报告 JSON 路径；默认 <output-root>/usd_scene_report.json",
    )

    parser.add_argument(
        "--joint",
        help="选择 USD Physics 关节：可填写报告中的序号、完整 prim 路径或关节名称",
    )
    parser.add_argument(
        "--joint-index",
        type=int,
        help="按 --list-only 输出的 1 开始序号选择 USD Physics 关节",
    )
    parser.add_argument(
        "--moving-body",
        choices=("body0", "body1"),
        default="body1",
        help="未显式传 --dynamic 时，自动把所选关节的哪一侧作为活动部件",
    )
    parser.add_argument(
        "--joint-object",
        help="Blender 中的关节参考对象；一般无需填写，脚本会根据 --joint 自动匹配",
    )
    parser.add_argument(
        "--dynamic",
        action="append",
        default=[],
        help="活动部件对象名称/通配符，可重复；默认包含子对象。也支持逗号分隔",
    )
    parser.add_argument(
        "--exclude",
        action="append",
        default=[],
        help="从全部导出网格中排除的对象名称/通配符，可重复",
    )
    parser.add_argument(
        "--no-descendants",
        action="store_true",
        help="--dynamic 只选择对象本身，不自动包含子对象",
    )

    parser.add_argument("--type", choices=("r", "p"), help="r=revolute，p=prismatic")
    parser.add_argument("--low", type=float, help="start 状态的关节值，可为负数")
    parser.add_argument("--up", type=float, help="end 状态的关节值，可为负数")
    parser.add_argument(
        "--base-value",
        type=float,
        default=0.0,
        help="USD 导入姿态对应的关节值；实际施加 delta = state - base-value",
    )
    parser.add_argument(
        "--angle-unit",
        choices=("deg", "rad"),
        default="deg",
        help="revolute 的 low/up/base-value 单位",
    )
    parser.add_argument(
        "--axis",
        default=None,
        help="关节轴：x/y/z/-x/-y/-z，或逗号分隔向量；省略时从 USD 关节读取",
    )
    parser.add_argument(
        "--axis-space",
        choices=("world", "joint-local"),
        default=None,
        help="--axis 所处坐标系；从 USD 读取轴时默认 joint-local，否则默认 world",
    )
    parser.add_argument(
        "--pivot",
        nargs=3,
        type=float,
        metavar=("X", "Y", "Z"),
        help="关节世界坐标原点；不传则使用 joint-object 原点，再不传则用首个动态根对象原点",
    )
    parser.add_argument(
        "--keep-original-axis",
        action="store_true",
        help="兼容旧命令；V6 默认本来就不自动对齐关节轴",
    )
    parser.add_argument(
        "--canonical-pose",
        choices=("none", "revolute_upright"),
        default="none",
        help="旧版自动统一姿态；V9 默认关闭，建议直接使用 --rotate X Y Z 手动指定整体旋转",
    )
    parser.add_argument(
        "--origin-mode",
        choices=("static-center", "pivot-ground"),
        default="static-center",
        help="统一姿态后的平移方式：static-center=静态部分居中并落地；pivot-ground=保留关节在 X/Y 的相对位置，仅把静态部分落地",
    )
    parser.add_argument(
        "--rotate",
        nargs=3,
        type=float,
        default=(0.0, 0.0, 0.0),
        metavar=("X", "Y", "Z"),
        help="导出前整体绕世界 XYZ 轴旋转的角度（度），例如 --rotate 180 0 90",
    )
    parser.add_argument(
        "--translate",
        nargs=3,
        type=float,
        default=(0.0, 0.0, 0.0),
        metavar=("X", "Y", "Z"),
        help="导出前整体沿世界 XYZ 轴移动的距离，例如 --translate 0 0 -0.35",
    )
    # 兼容 V8 旧命令；V9 推荐统一使用 --rotate X Y Z / --translate X Y Z。
    parser.add_argument("--rotate-x", type=float, default=None, help=argparse.SUPPRESS)
    parser.add_argument("--rotate-y", type=float, default=None, help=argparse.SUPPRESS)
    parser.add_argument("--rotate-z", type=float, default=None, help=argparse.SUPPRESS)
    parser.add_argument("--translate-x", type=float, default=None, help=argparse.SUPPRESS)
    parser.add_argument("--translate-y", type=float, default=None, help=argparse.SUPPRESS)
    parser.add_argument("--translate-z", type=float, default=None, help=argparse.SUPPRESS)
    parser.add_argument(
        "--rotate-order",
        choices=("XYZ", "XZY", "YXZ", "YZX", "ZXY", "ZYX"),
        default="XYZ",
        help="整体旋转的欧拉角顺序",
    )
    parser.add_argument(
        "--rotate-pivot",
        choices=("origin", "joint", "model-center"),
        default="origin",
        help="整体 XYZ 旋转中心：世界原点、所选关节原点或完整模型包围盒中心",
    )
    parser.add_argument(
        "--align-joint-axis-x",
        action="store_true",
        help="在手动 XYZ 旋转后，再自动把关节轴对齐世界 +X；V6 默认不自动对齐",
    )
    parser.add_argument(
        "--source-frame",
        type=float,
        default=0.0,
        help="若 USD 有动画，使用该帧作为参考姿态，然后冻结对象世界矩阵",
    )

    parser.add_argument(
        "--mdl-textures",
        choices=("auto", "force", "off"),
        default="auto",
        help=(
            "MDL/未被 Blender 正确导入的图片材质处理："
            "auto=仅对缺少 Image Texture 的 Mesh 重建材质；"
            "force=只要 USD 找到基础色图片就强制重建；off=关闭"
        ),
    )
    parser.add_argument(
        "--uv-fallback",
        choices=("auto", "smart", "box", "none"),
        default="auto",
        help=(
            "带图片的 Mesh 没有可用 UV 时：优先从 USD 恢复；"
            "auto/smart=恢复失败后执行 Blender 智能 UV 投影；"
            "box=生成旧版 Box UV；none=直接报错"
        ),
    )
    parser.add_argument(
        "--force-smart-uv",
        action="store_true",
        help="忽略 Blender/USD 已有 UV，对所有已匹配图片纹理的 Mesh 强制执行智能 UV 投影",
    )
    parser.add_argument(
        "--smart-uv-angle-limit",
        type=float,
        default=66.0,
        help="智能 UV 投影的 Angle Limit，单位为度，范围 (0, 180)",
    )
    parser.add_argument(
        "--smart-uv-island-margin",
        type=float,
        default=0.02,
        help="智能 UV 投影的岛屿间距，建议 0.01~0.05",
    )
    parser.add_argument(
        "--smart-uv-area-weight",
        type=float,
        default=0.0,
        help="智能 UV 投影的 Area Weight，范围 0~1",
    )
    parser.add_argument(
        "--generated-uv-tiling",
        type=float,
        default=1.0,
        help="仅 --uv-fallback box 使用的平铺系数，必须大于 0",
    )
    parser.add_argument(
        "--strict-textures",
        action="store_true",
        help="存在无法按同名文件匹配的外部纹理时直接失败",
    )
    parser.add_argument(
        "--ascii-ply",
        action="store_true",
        help="导出 ASCII PLY；默认使用体积更小的二进制 PLY",
    )
    parser.add_argument(
        "--triangulate",
        action="store_true",
        help="OBJ 和 PLY 导出时三角化网格",
    )
    parser.add_argument(
        "--save-blend",
        action="store_true",
        help="额外保存 <output-root>/debug_export_scene.blend，便于检查",
    )

    args = parser.parse_args(script_args)

    # V9 统一参数：--rotate X Y Z、--translate X Y Z。
    # 若仍使用 V8 的分轴参数，则自动兼容；禁止新旧写法同时给非零值，避免歧义。
    rotate_values = [float(value) for value in args.rotate]
    legacy_rotate = [args.rotate_x, args.rotate_y, args.rotate_z]
    if any(value is not None for value in legacy_rotate):
        if any(abs(value) > 1e-12 for value in rotate_values):
            parser.error("--rotate 不能与旧参数 --rotate-x/--rotate-y/--rotate-z 同时使用")
        rotate_values = [float(value) if value is not None else 0.0 for value in legacy_rotate]

    translate_values = [float(value) for value in args.translate]
    legacy_translate = [args.translate_x, args.translate_y, args.translate_z]
    if any(value is not None for value in legacy_translate):
        if any(abs(value) > 1e-12 for value in translate_values):
            parser.error("--translate 不能与旧参数 --translate-x/--translate-y/--translate-z 同时使用")
        translate_values = [float(value) if value is not None else 0.0 for value in legacy_translate]

    args.rotate_x, args.rotate_y, args.rotate_z = rotate_values
    args.translate_x, args.translate_y, args.translate_z = translate_values

    if args.generated_uv_tiling <= 0:
        parser.error("--generated-uv-tiling 必须大于 0")
    if not (0.0 < args.smart_uv_angle_limit < 180.0):
        parser.error("--smart-uv-angle-limit 必须在 0 到 180 之间")
    if args.smart_uv_island_margin < 0.0:
        parser.error("--smart-uv-island-margin 不能小于 0")
    if not (0.0 <= args.smart_uv_area_weight <= 1.0):
        parser.error("--smart-uv-area-weight 必须在 0 到 1 之间")

    if args.joint and args.joint_index is not None:
        parser.error("--joint 和 --joint-index 只能使用一个")

    if not args.list_only and not args.dynamic and not args.joint and args.joint_index is None and not args.joint_object:
        parser.error("必须通过 --joint/--joint-index 选择 USD 关节，或通过 --dynamic 手动选择活动部件")

    return args


def normalized_path(raw: str | Path) -> Path:
    return Path(os.path.expandvars(os.path.expanduser(str(raw)))).resolve()


def clear_scene() -> None:
    try:
        if bpy.context.object and bpy.context.object.mode != "OBJECT":
            bpy.ops.object.mode_set(mode="OBJECT")
    except Exception:
        pass
    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.object.delete(use_global=False)

    # 清理默认场景残留，避免同名材质/图片被 Blender 自动追加 .001。
    for datablocks in (
        bpy.data.meshes,
        bpy.data.curves,
        bpy.data.armatures,
        bpy.data.cameras,
        bpy.data.lights,
        bpy.data.materials,
        bpy.data.images,
    ):
        for block in list(datablocks):
            try:
                datablocks.remove(block)
            except Exception:
                pass


def operator_kwargs(operator: Any, **kwargs: Any) -> dict[str, Any]:
    """只向当前 Blender 版本传递实际支持的 operator 参数。"""
    try:
        supported = {prop.identifier for prop in operator.get_rna_type().properties}
        return {key: value for key, value in kwargs.items() if key in supported}
    except Exception:
        return kwargs


def import_usd(usd_path: Path) -> list[bpy.types.Object]:
    before = {obj.as_pointer() for obj in bpy.data.objects}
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
        relative_path=False,
        set_frame_range=False,
    )
    result = bpy.ops.wm.usd_import(**kwargs)
    if "FINISHED" not in result:
        fail(f"USD 导入失败：{result}")

    imported = [obj for obj in bpy.data.objects if obj.as_pointer() not in before]
    if not imported:
        fail("USD 导入后没有产生任何 Blender 对象")
    return imported


def freeze_reference_frame(objects: Sequence[bpy.types.Object], frame: float) -> None:
    scene = bpy.context.scene
    scene.frame_set(int(frame), subframe=frame - int(frame))
    bpy.context.view_layer.update()
    matrices = {obj.name: obj.matrix_world.copy() for obj in objects}

    for obj in objects:
        if obj.animation_data:
            obj.animation_data_clear()
        # USD 导入的约束可能在更新时重新覆盖 matrix_world；这里保留约束，
        # 但将 reference frame 的结果重新写回对象矩阵。
    for obj in objects:
        obj.matrix_world = matrices[obj.name]
    bpy.context.view_layer.update()


def image_name_candidates(image: bpy.types.Image) -> list[str]:
    raw_values = [image.filepath, getattr(image, "filepath_raw", ""), image.name]
    candidates: list[str] = []
    for raw in raw_values:
        if not raw:
            continue
        text = str(raw).replace("\\", "/")
        name = text.rsplit("/", 1)[-1]
        candidates.append(name)

        # Blender 常把同名 datablock 变成 image.png.001。
        match = re.match(r"^(.*\.(?:png|jpe?g|tiff?|bmp|tga|webp|exr|hdr|dds|jp2))\.\d{3}$", name, re.I)
        if match:
            candidates.append(match.group(1))

    unique: list[str] = []
    seen: set[str] = set()
    for item in candidates:
        key = item.casefold()
        if key not in seen:
            seen.add(key)
            unique.append(item)
    return unique


def build_texture_index(images_dir: Path) -> dict[str, list[Path]]:
    return build_texture_index_from_roots([images_dir])


_TEXTURE_PATH_PRIORITY: dict[str, int] = {}
TEXTURE_MAP_FILENAME = "usd_texture_map.json"


def unique_existing_directories(paths: Iterable[Path]) -> list[Path]:
    result: list[Path] = []
    seen: set[str] = set()
    for raw in paths:
        try:
            path = Path(raw).resolve()
        except OSError:
            path = Path(raw)
        key = os.path.normcase(str(path))
        if key in seen or not path.is_dir():
            continue
        seen.add(key)
        result.append(path)
    return result


def build_texture_index_from_roots(roots: Iterable[Path]) -> dict[str, list[Path]]:
    """按 roots 顺序建立同名纹理索引；越靠前优先级越高。"""
    index: dict[str, list[Path]] = {}
    for priority, root in enumerate(unique_existing_directories(roots)):
        log(f"纹理搜索目录[{priority}]：{root}")
        try:
            iterator = root.rglob("*")
            for path in iterator:
                if not path.is_file() or path.suffix.casefold() not in IMAGE_EXTENSIONS:
                    continue
                resolved = path.resolve()
                key = os.path.normcase(str(resolved))
                previous = _TEXTURE_PATH_PRIORITY.get(key)
                if previous is None or priority < previous:
                    _TEXTURE_PATH_PRIORITY[key] = priority
                bucket = index.setdefault(path.name.casefold(), [])
                if all(os.path.normcase(str(existing)) != key for existing in bucket):
                    bucket.append(resolved)
        except OSError as exc:
            log(f"警告：扫描纹理目录失败：{root}：{exc}")
    return index


def choose_best_texture_path(paths: Iterable[Path]) -> Path | None:
    candidates = [Path(path).resolve() for path in paths if Path(path).is_file()]
    if not candidates:
        return None
    return sorted(
        candidates,
        key=lambda path: (
            _TEXTURE_PATH_PRIORITY.get(os.path.normcase(str(path)), 10**9),
            len(path.parts),
            len(str(path)),
            str(path).casefold(),
        ),
    )[0]


def resolve_texture_asset(
    raw_asset: Any,
    texture_index: dict[str, list[Path]],
    base_dirs: Iterable[Path],
) -> tuple[Path | None, str, str]:
    """先尝试原始/相对路径，再按文件名从所有纹理目录匹配。"""
    cleaned = clean_asset_path(raw_asset)
    filename = Path(cleaned).name
    if not cleaned:
        return None, filename, "empty"

    raw_path = Path(cleaned)
    direct_candidates: list[Path] = []
    if raw_path.is_absolute():
        direct_candidates.append(raw_path)
    else:
        for base in base_dirs:
            direct_candidates.append(Path(base) / raw_path)

    for candidate in direct_candidates:
        try:
            resolved = candidate.resolve()
        except OSError:
            resolved = candidate
        if resolved.is_file() and resolved.suffix.casefold() in IMAGE_EXTENSIONS:
            return resolved, filename or resolved.name, "direct"

    matches = texture_index.get(filename.casefold(), []) if filename else []
    chosen = choose_best_texture_path(matches)
    if chosen is not None:
        return chosen, filename, "filename-index"

    # UDIM 文件名：foo.<UDIM>.png -> foo.1001.png 等。
    if filename and "<udim>" in filename.casefold():
        escaped = re.escape(filename.casefold()).replace(re.escape("<udim>"), r"\d{4}")
        pattern = re.compile(rf"^{escaped}$", re.I)
        udim_matches = [path for key, paths in texture_index.items() if pattern.match(key) for path in paths]
        chosen = choose_best_texture_path(udim_matches)
        if chosen is not None:
            return chosen, filename, "udim-index"

    return None, filename, "missing"




def remap_textures(
    images_dir: Path,
    strict: bool,
    texture_index: dict[str, list[Path]] | None = None,
) -> tuple[dict[str, Path], list[str]]:
    texture_index = texture_index if texture_index is not None else build_texture_index(images_dir)
    if not texture_index:
        message = f"纹理搜索目录中没有找到支持的图片：{images_dir}"
        if strict:
            fail(message)
        log("警告：" + message + "；继续尝试 usd_texture_map.json/原始材质")
        return {}, []

    remapped: dict[str, Path] = {}
    unresolved: list[str] = []
    for image in bpy.data.images:
        if image.source in {"GENERATED", "VIEWER"}:
            continue
        # A mixed asset may trigger recovery for another material. Never redirect
        # an already usable image merely because an indexed file has its name.
        if _image_is_usable(image):
            original = Path(bpy.path.abspath(image.filepath)) if image.filepath else None
            if original is not None and original.is_file():
                remapped[image.name] = original.resolve()
            continue
        match_path: Path | None = None
        for candidate in image_name_candidates(image):
            match_path = choose_best_texture_path(texture_index.get(candidate.casefold(), []))
            if match_path is not None:
                break
        if match_path is None:
            # 已有原始绝对路径仍然可用时直接保留。
            original = Path(bpy.path.abspath(image.filepath)) if image.filepath else None
            if original is not None and original.is_file():
                log(f"保留 Blender 已加载原始纹理：{image.name} -> {original}")
                remapped[image.name] = original.resolve()
                continue
            unresolved.append(f"{image.name} -> {image.filepath}")
            continue
        image.filepath = str(match_path)
        try:
            image.filepath_raw = str(match_path)
        except Exception:
            pass
        try:
            image.reload()
        except Exception as exc:
            log(f"警告：纹理重新加载失败，但仍保留新路径：{image.name}: {exc}")
        remapped[image.name] = match_path
        log(f"纹理重定向：{image.name} -> {match_path}")

    if unresolved:
        message = "无法按同名图片匹配、且原路径无效的 Blender 纹理：\n  " + "\n  ".join(unresolved)
        if strict:
            fail(message)
        log("警告：" + message)
    return remapped, unresolved




# -----------------------------------------------------------------------------
# V10: MDL / USD 图片材质恢复，仅允许使用 --images-dir（通常为 gt/images）
# -----------------------------------------------------------------------------

BASE_COLOR_HINTS = (
    "diffuse_texture", "diffusetexture", "base_color_texture",
    "basecolortexture", "base_color", "basecolor", "albedo",
    "diffuse", "color_texture", "colortexture",
)
NON_BASE_COLOR_HINTS = (
    "normal", "bump", "roughness", "metallic", "metalness",
    "specular", "opacity", "alpha", "emissive", "emission",
    "occlusion", "ambient_occlusion", "ao_texture", "height",
    "displacement",
)


def normalize_match_name(value: Any) -> str:
    return re.sub(r"[^a-zA-Z0-9]+", "", str(value or "")).casefold()


def clean_asset_path(value: Any) -> str:
    text = str(value or "").strip().strip("@").strip('"').replace("\\", "/")
    if text.casefold().startswith("file:///"):
        text = text[8:]
    elif text.casefold().startswith("file://"):
        text = text[7:]
    return text


def iter_usd_asset_paths(value: Any) -> Iterable[str]:
    if value is None:
        return
    try:
        from pxr import Sdf
    except Exception:
        Sdf = None
    if Sdf is not None and isinstance(value, Sdf.AssetPath):
        seen: set[str] = set()
        for candidate in (value.resolvedPath, value.path):
            if candidate and candidate not in seen:
                seen.add(candidate)
                yield candidate
        return
    if isinstance(value, str):
        yield value
        return
    if isinstance(value, (bytes, bytearray, int, float, bool)):
        return
    try:
        for item in value:
            yield from iter_usd_asset_paths(item)
    except TypeError:
        return



def is_image_asset_path(raw: str) -> bool:
    cleaned = clean_asset_path(raw)
    if not cleaned:
        return False
    lowered = cleaned.casefold()
    if Path(cleaned).suffix.casefold() in IMAGE_EXTENSIONS:
        return True
    return "<udim>" in lowered and any(lowered.endswith(ext) for ext in IMAGE_EXTENSIONS)


def choose_gt_image(
    raw_asset: str,
    texture_index: dict[str, list[Path]],
    base_dirs: Iterable[Path] = (),
) -> tuple[Path | None, str]:
    resolved, filename, _ = resolve_texture_asset(raw_asset, texture_index, base_dirs)
    return resolved, filename


def resolve_mdl_asset(raw_asset: Any, base_dirs: Iterable[Path]) -> Path | None:
    cleaned = clean_asset_path(raw_asset)
    if not cleaned or Path(cleaned).suffix.casefold() != ".mdl":
        return None
    raw = Path(cleaned)
    candidates = [raw] if raw.is_absolute() else [Path(base) / raw for base in base_dirs]
    for candidate in candidates:
        try:
            candidate = candidate.resolve()
        except OSError:
            pass
        if candidate.is_file():
            return candidate
    return None


def read_mdl_text(mdl_path: Path) -> str:
    """Remove comments without stripping URL strings or commented-out materials."""
    content = mdl_path.read_text(encoding="utf-8", errors="ignore")
    return re.sub(r'"(?:\\.|[^"\\])*"|/\*.*?\*/|//[^\n]*',
                  lambda m: m.group(0) if m.group(0).startswith('"') else " ",
                  content, flags=re.S)


def extract_mdl_texture_inputs(mdl_path: Path) -> list[dict[str, str]]:
    """Retain the named MDL input: ORM and normal images are not albedo images."""
    try:
        content = read_mdl_text(mdl_path)
    except OSError:
        return []
    pattern = r'(?P<name>[A-Za-z_]\w*)\s*(?::|=)\s*texture_2d\s*\(\s*"(?P<path>[^"\n]+)"'
    return [{"parameter": m.group("name"), "path": m.group("path")}
            for m in re.finditer(pattern, content) if is_image_asset_path(m.group("path"))]


def extract_mdl_image_references(mdl_path: Path) -> list[str]:
    """启发式读取外部 MDL 文本中的 PNG/JPG 等路径；二进制/程序化 MDL 会自然返回空。"""
    try:
        content = read_mdl_text(mdl_path)
    except OSError as exc:
        log(f"警告：无法读取 MDL：{mdl_path}：{exc}")
        return []
    extensions = "|".join(re.escape(ext.lstrip(".")) for ext in sorted(IMAGE_EXTENSIONS))
    pattern = re.compile(rf"[\"']([^\"']+\.(?:{extensions}))[\"']", re.I)
    result: list[str] = []
    seen: set[str] = set()
    for match in pattern.finditer(content):
        value = match.group(1).strip()
        key = value.casefold()
        if key not in seen:
            seen.add(key)
            result.append(value)
    return result




def usd_texture_candidate_score(prim: Any, attr_name: str) -> tuple[int, str]:
    text = " ".join((str(attr_name or ""), prim.GetName(), str(prim.GetPath()))).casefold()
    compact = normalize_match_name(text)
    score = 100
    role = "unknown"
    if str(attr_name).casefold().endswith("inputs:file"):
        score += 40
    for hint in BASE_COLOR_HINTS:
        if normalize_match_name(hint) in compact:
            score += 1000
            role = "base_color"
            break
    for hint in NON_BASE_COLOR_HINTS:
        if normalize_match_name(hint) in compact:
            score -= 700
            role = hint
            break
    return score, role


def texture_role_hint(value: str) -> str | None:
    key = normalize_match_name(value)
    if any(token in key for token in ("occlusionroughnessmetallic", "ormtexture")) or re.search(r"(?:^|[_\W])orm(?:$|[_\W])", value, re.I):
        return "orm"
    for role, hints in (("normal", ("normal", "bump")),
                        ("roughness", ("roughness", "reflectionroughness")),
                        ("metallic", ("metallic", "metalness")),
                        ("occlusion", ("occlusion", "ambientocclusion")),
                        ("opacity", ("opacity", "alpha")),
                        ("emission", ("emissive", "emission")),
                        ("base_color", ("basecolor", "albedo", "diffuse", "colortexture", "colour"))):
        if any(hint in key for hint in hints):
            return role
    return None


def find_material_image_candidates(
    material_prim: Any,
    texture_index: dict[str, list[Path]],
    base_dirs: Iterable[Path],
) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    """扫描 USD/MDL 材质下的 AssetPath，并继续解析可读取的外部 .mdl 文本。"""
    try:
        from pxr import Usd
    except Exception as exc:
        fail(f"Blender Python 无法导入 pxr.Usd：{exc}")

    base_dirs = list(base_dirs)
    matched: list[dict[str, Any]] = []
    missing: list[dict[str, Any]] = []
    seen: set[tuple[str, str]] = set()

    def append_image(prim: Any, attr_name: str, raw: str, extra_score: int = 0, source: str = "usd") -> None:
        cleaned = clean_asset_path(raw)
        key = (str(prim.GetPath()) + ":" + str(attr_name), cleaned.casefold())
        if not cleaned or key in seen:
            return
        seen.add(key)
        resolved, filename, resolution_source = resolve_texture_asset(cleaned, texture_index, base_dirs)
        score, role = usd_texture_candidate_score(prim, attr_name)
        role = (texture_role_hint(str(attr_name).split(":")[-1])
                or texture_role_hint(filename) or texture_role_hint(prim.GetName()) or role)
        if role == "base_color":
            score = max(score, 1100)
        elif role != "unknown":
            score = min(score, -500)
        item = {
            "raw_path": cleaned,
            "filename": filename,
            "texture": str(resolved) if resolved else None,
            "attr": str(attr_name),
            "shader_prim": str(prim.GetPath()),
            "score": score + extra_score,
            "role": role,
            "source": source,
            "resolution_source": resolution_source,
        }
        (matched if resolved else missing).append(item)

    for prim in Usd.PrimRange(material_prim):
        for attr in prim.GetAttributes():
            attr_name = attr.GetName()
            try:
                value = attr.Get()
            except Exception:
                continue
            for raw in iter_usd_asset_paths(value):
                if not raw:
                    continue
                if is_image_asset_path(raw):
                    append_image(prim, attr_name, raw)
                    continue
                mdl_path = resolve_mdl_asset(raw, base_dirs)
                if mdl_path is None:
                    continue
                mdl_base_dirs = [mdl_path.parent, *base_dirs]
                inputs = extract_mdl_texture_inputs(mdl_path)
                named_paths = {item["path"] for item in inputs}
                inputs.extend({"path": ref, "parameter": str(attr_name)}
                              for ref in extract_mdl_image_references(mdl_path) if ref not in named_paths)
                for texture_input in inputs:
                    image_ref = texture_input["path"]
                    # 先把相对 MDL 的路径展开，找不到时仍按文件名索引匹配。
                    expanded = str((mdl_path.parent / image_ref).resolve()) if not Path(image_ref).is_absolute() else image_ref
                    append_image(prim, texture_input["parameter"], expanded, extra_score=200, source=f"mdl:{mdl_path}")

    matched.sort(key=lambda x: (int(x["score"]), str(x["texture"])), reverse=True)
    return matched, missing



def choose_base_color_texture(candidates: Sequence[dict[str, Any]]) -> dict[str, Any] | None:
    if not candidates:
        return None
    explicit = [item for item in candidates if item.get("role") == "base_color"]
    # Never use a packed ORM, normal or other data map as a fallback base color.
    unknown = [item for item in candidates if item.get("role", "unknown") == "unknown"]
    return explicit[0] if explicit else unknown[0] if unknown else None


def uv_primvar_score(primvar: Any, value_count: int, loop_count: int, point_count: int) -> int:
    try:
        base_name = str(primvar.GetBaseName())
    except Exception:
        base_name = str(primvar.GetPrimvarName() if hasattr(primvar, "GetPrimvarName") else "")
    normalized = normalize_match_name(base_name)
    score = 0
    if normalized == "st":
        score += 10000
    elif normalized in {"uv", "uvmap", "map1", "texcoord", "texcoords"}:
        score += 9000
    elif "texcoord" in normalized or normalized.endswith("uv"):
        score += 5000
    interpolation = str(primvar.GetInterpolation())
    expected = {
        "faceVarying": loop_count,
        "vertex": point_count,
        "varying": point_count,
        "constant": 1,
    }.get(interpolation, 0)
    if expected and value_count == expected:
        score += 2000
    elif value_count:
        score += 100
    return score


def is_vec2_primvar(primvar: Any) -> bool:
    try:
        type_name = str(primvar.GetTypeName()).casefold().replace(" ", "")
    except Exception:
        return False
    return type_name.endswith("[]") and any(
        token in type_name for token in ("texcoord2", "float2", "double2", "half2", "vec2")
    )


def flatten_primvar_values(primvar: Any) -> list[Any] | None:
    try:
        raw_values = primvar.Get()
    except Exception:
        return None
    if raw_values is None or isinstance(raw_values, (bool, int, float, str, bytes, bytearray)):
        return None
    try:
        raw_values = list(raw_values)
    except TypeError:
        return None
    if not raw_values:
        return None

    indices = None
    try:
        attr = primvar.GetIndicesAttr()
        if attr and attr.IsValid():
            indices = attr.Get()
    except Exception:
        pass
    if indices is None or isinstance(indices, (bool, int, float, str, bytes, bytearray)):
        return raw_values
    try:
        indices = list(indices)
    except TypeError:
        return raw_values
    if not indices:
        return raw_values
    try:
        unauthored = int(primvar.GetUnauthoredValuesIndex())
    except Exception:
        unauthored = -1
    result = []
    for raw_index in indices:
        try:
            index = int(raw_index)
        except (TypeError, ValueError):
            return None
        if index == unauthored or index < 0 or index >= len(raw_values):
            return None
        result.append(raw_values[index])
    return result


def extract_usd_uv_record(mesh_prim: Any) -> dict[str, Any] | None:
    try:
        from pxr import UsdGeom
    except Exception as exc:
        fail(f"Blender Python 无法导入 pxr.UsdGeom：{exc}")
    mesh = UsdGeom.Mesh(mesh_prim)
    face_counts = [int(v) for v in (mesh.GetFaceVertexCountsAttr().Get() or [])]
    face_indices = [int(v) for v in (mesh.GetFaceVertexIndicesAttr().Get() or [])]
    points_raw = mesh.GetPointsAttr().Get() or []
    points = [[float(v[0]), float(v[1]), float(v[2])] for v in points_raw]
    loop_count = sum(face_counts)
    point_count = len(points)
    candidates: list[dict[str, Any]] = []
    try:
        primvars = UsdGeom.PrimvarsAPI(mesh_prim).GetPrimvars()
    except Exception:
        primvars = []
    for primvar in primvars:
        if not is_vec2_primvar(primvar):
            continue
        flattened = flatten_primvar_values(primvar)
        if not flattened:
            continue
        values: list[list[float]] = []
        valid = True
        for value in flattened:
            try:
                if len(value) != 2:
                    valid = False
                    break
                values.append([float(value[0]), float(value[1])])
            except Exception:
                valid = False
                break
        if not valid or not values:
            continue
        try:
            name = str(primvar.GetPrimvarName())
        except Exception:
            name = str(primvar.GetBaseName())
        interpolation = str(primvar.GetInterpolation())
        candidates.append({
            "primvar_name": name,
            "interpolation": interpolation,
            "values": values,
            "score": uv_primvar_score(primvar, len(values), loop_count, point_count),
        })
    if not candidates:
        return None
    candidates.sort(key=lambda x: (int(x["score"]), len(x["values"])), reverse=True)
    chosen = candidates[0]
    chosen.update({
        "mesh_name": mesh_prim.GetName(),
        "mesh_path": str(mesh_prim.GetPath()),
        "point_count": point_count,
        "polygon_count": len(face_counts),
        "loop_count": loop_count,
        "points": points,
        "face_vertex_counts": face_counts,
        "face_vertex_indices": face_indices,
    })
    return chosen


# -----------------------------------------------------------------------------
# V10.2.2: 参数型 MDL / 无图片材质恢复
# -----------------------------------------------------------------------------

PARAM_BASE_COLOR_HINTS = (
    "base_color", "basecolor", "diffuse_color", "diffusecolor", "albedo",
    "tint_color", "tintcolor", "tint", "glass_color", "glasscolor",
    "transmission_color", "transmissioncolor", "color_constant", "colorconstant",
)
PARAM_COLOR_EXCLUDES = (
    "normal", "emission", "emissive", "coat", "sheen", "subsurface",
    "attenuation", "absorption", "scatter", "ambient", "specular_color",
)
PARAM_OPACITY_HINTS = ("opacity", "cutout_opacity", "cutoutopacity", "alpha")
PARAM_TRANSPARENCY_HINTS = ("transparency", "transparent")
PARAM_ROUGHNESS_HINTS = ("roughness", "reflection_roughness", "reflectionroughness")
PARAM_GLOSS_HINTS = ("glossiness", "glossy", "gloss")
PARAM_METALLIC_HINTS = ("metallic", "metalness", "metal_weight", "metalweight")
PARAM_IOR_HINTS = ("index_of_refraction", "indexofrefraction", "ior")
PARAM_TRANSMISSION_HINTS = (
    "transmission_weight", "transmissionweight", "transmission", "refraction_weight",
    "refractionweight", "refraction", "glass_weight", "glassweight",
)


def clamp_float(value: Any, low: float = 0.0, high: float = 1.0) -> float:
    return max(low, min(high, float(value)))


def value_as_float(value: Any) -> float | None:
    if value is None or isinstance(value, (str, bytes, bytearray, bool)):
        return None
    if isinstance(value, (int, float)):
        number = float(value)
        return number if math.isfinite(number) else None
    try:
        number = float(value)
        return number if math.isfinite(number) else None
    except (TypeError, ValueError, OverflowError):
        return None


def value_as_color(value: Any) -> tuple[float, float, float] | None:
    if value is None or isinstance(value, (str, bytes, bytearray)):
        return None
    try:
        values = list(value)
    except TypeError:
        return None
    if len(values) not in {3, 4}:
        return None
    try:
        rgb = tuple(float(values[index]) for index in range(3))
    except (TypeError, ValueError, OverflowError):
        return None
    if not all(math.isfinite(component) for component in rgb):
        return None
    # 部分材质可能用 0~255；统一转换到 0~1。
    if max(rgb) > 1.000001 and max(rgb) <= 255.0:
        rgb = tuple(component / 255.0 for component in rgb)
    return tuple(clamp_float(component) for component in rgb)


def normalized_label(*parts: Any) -> str:
    return normalize_match_name(" ".join(str(part or "") for part in parts))


def profile_set_best(
    profile: dict[str, Any],
    scores: dict[str, int],
    key: str,
    value: Any,
    score: int,
    source: str,
) -> None:
    if value is None or score <= scores.get(key, -10**9):
        return
    profile[key] = value
    scores[key] = score
    profile.setdefault("sources", {})[key] = source


def mdl_literal_parameters(content: str) -> dict[str, Any]:
    """Read literal defaults and named call arguments, including 1.f and color(1.f)."""
    number = r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?[fFdD]?"
    pattern = (r"\b(?P<name>[A-Za-z_]\w*)\s*(?::|=)\s*"
               r"(?P<value>(?:color|float[234]|double[234])\s*\([^()]*\)|true\b|false\b|" + number + r")")
    values = {}
    for match in re.finditer(pattern, content, re.I):
        raw = match.group("value").strip()
        if raw.lower() in {"true", "false"}:
            value = raw.lower() == "true"
        elif "(" in raw:
            kind, body = raw.split("(", 1)
            parts = [p.strip() for p in body.rstrip(")").split(",")]
            if not all(re.fullmatch(number, p) for p in parts):
                continue
            components = [float(p.rstrip("fFdD")) for p in parts]
            size = 3 if kind.strip().lower() == "color" else int(kind.strip()[-1])
            if len(components) == 1:
                components *= size
            if len(components) != size:
                continue
            value = components
        else:
            value = float(raw.rstrip("fFdD"))
        values[match.group("name")] = value
    return values


def extract_mdl_parameter_profile(mdl_path: Path) -> dict[str, Any]:
    """从可读取的 .mdl 源码中启发式提取常见常量参数。"""
    try:
        content = read_mdl_text(mdl_path)
    except OSError:
        return {}

    profile: dict[str, Any] = {"sources": {}}
    scores: dict[str, int] = {}
    inputs = mdl_literal_parameters(content)
    profile["pbr_inputs"] = inputs
    for name, value in inputs.items():
        key = normalize_match_name(name)
        source = f"mdl:{mdl_path}:{name}"
        if isinstance(value, list) and len(value) == 3:
            if key in {"diffusecolorconstant", "basecolor", "albedo", "glasscolor"}:
                profile_set_best(profile, scores, "base_color", tuple(value), 1300, source)
        elif isinstance(value, (int, float)) and not isinstance(value, bool):
            scalar_keys = {"reflectionroughnessconstant": "roughness", "roughnessconstant": "roughness",
                           "roughness": "roughness", "frostingroughness": "roughness",
                           "metallicconstant": "metallic", "metallic": "metallic",
                           "glassior": "ior", "ior": "ior", "opacityconstant": "alpha",
                           "opacity": "alpha", "transmission": "transmission"}
            if key in scalar_keys:
                profile_set_best(profile, scores, scalar_keys[key], float(value), 1300, source)
    number = r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?"
    color_pattern = re.compile(
        rf"(?P<name>[A-Za-z_][A-Za-z0-9_:]*)[^;=\n]*?=\s*(?:color|float3|double3)\s*\(\s*"
        rf"(?P<r>{number})\s*,\s*(?P<g>{number})\s*,\s*(?P<b>{number})",
        re.I,
    )
    scalar_pattern = re.compile(
        rf"(?P<name>[A-Za-z_][A-Za-z0-9_:]*)[^;=\n]*?=\s*(?P<value>{number})",
        re.I,
    )

    for match in color_pattern.finditer(content):
        label = normalized_label(match.group("name"))
        if any(normalize_match_name(item) in label for item in PARAM_COLOR_EXCLUDES):
            continue
        if not any(normalize_match_name(item) in label for item in PARAM_BASE_COLOR_HINTS):
            continue
        color = tuple(clamp_float(float(match.group(channel))) for channel in ("r", "g", "b"))
        score = 950 if "basecolor" in label or "diffusecolor" in label else 750
        profile_set_best(profile, scores, "base_color", color, score, f"mdl:{mdl_path}:{match.group('name')}")

    for match in scalar_pattern.finditer(content):
        name = match.group("name")
        label = normalized_label(name)
        value = float(match.group("value"))
        source = f"mdl:{mdl_path}:{name}"
        if any(normalize_match_name(item) in label for item in PARAM_OPACITY_HINTS):
            profile_set_best(profile, scores, "alpha", clamp_float(value), 900, source)
        elif any(normalize_match_name(item) in label for item in PARAM_TRANSPARENCY_HINTS):
            profile_set_best(profile, scores, "alpha", clamp_float(1.0 - value), 850, source)
        elif any(normalize_match_name(item) in label for item in PARAM_ROUGHNESS_HINTS):
            profile_set_best(profile, scores, "roughness", clamp_float(value), 900, source)
        elif any(normalize_match_name(item) in label for item in PARAM_GLOSS_HINTS):
            profile_set_best(profile, scores, "roughness", clamp_float(1.0 - value), 700, source)
        elif any(normalize_match_name(item) in label for item in PARAM_METALLIC_HINTS):
            profile_set_best(profile, scores, "metallic", clamp_float(value), 900, source)
        elif any(normalize_match_name(item) in label for item in PARAM_IOR_HINTS):
            profile_set_best(profile, scores, "ior", max(1.0, min(3.0, value)), 900, source)
        elif any(normalize_match_name(item) in label for item in PARAM_TRANSMISSION_HINTS):
            profile_set_best(profile, scores, "transmission", clamp_float(value), 900, source)

    return profile


def merge_parameter_profile_values(target: dict[str, Any], source: dict[str, Any], prefer: bool = True) -> None:
    if not source:
        return
    for key in ("base_color", "alpha", "roughness", "metallic", "ior", "transmission"):
        if source.get(key) is not None and (prefer or target.get(key) is None):
            target[key] = source[key]
            if key in source.get("sources", {}):
                target.setdefault("sources", {})[key] = source["sources"][key]
    destination_inputs = target.setdefault("pbr_inputs", {})
    for key, value in source.get("pbr_inputs", {}).items():
        if prefer or key not in destination_inputs:
            destination_inputs[key] = value


def extract_usd_material_profile(material_prim: Any, base_dirs: Iterable[Path]) -> dict[str, Any]:
    """扫描材质子树中的常量输入；适用于 MDL、UsdPreviewSurface 和 MaterialX。"""
    try:
        from pxr import Usd
    except Exception:
        return {}

    profile: dict[str, Any] = {
        "material_name": material_prim.GetName() if material_prim and material_prim.IsValid() else "",
        "material_path": str(material_prim.GetPath()) if material_prim and material_prim.IsValid() else "",
        "sources": {},
    }
    scores: dict[str, int] = {}
    mdl_paths: set[Path] = set()

    for prim in Usd.PrimRange(material_prim):
        for attr in prim.GetAttributes():
            try:
                value = attr.Get()
            except Exception:
                continue
            attr_name = str(attr.GetName())
            if attr_name.startswith("inputs:") and value is not None:
                profile.setdefault("pbr_inputs", {})[attr_name[len("inputs:"):]] = json_safe_usd_value(value)
            source = f"usd:{prim.GetPath()}:{attr_name}"
            label = normalized_label(attr_name, prim.GetName(), prim.GetPath())

            for raw in iter_usd_asset_paths(value):
                mdl_path = resolve_mdl_asset(raw, base_dirs)
                if mdl_path is not None:
                    mdl_paths.add(mdl_path)

            color = value_as_color(value)
            if color is not None:
                if not any(normalize_match_name(item) in label for item in PARAM_COLOR_EXCLUDES):
                    score = 0
                    if "basecolor" in label or "diffusecolor" in label or "albedo" in label:
                        score = 1200
                    elif "tint" in label or "glasscolor" in label:
                        score = 900
                    elif "transmissioncolor" in label:
                        score = 800
                    elif label.endswith("color") or "colorconstant" in label:
                        score = 450
                    profile_set_best(profile, scores, "base_color", color, score, source)

            scalar = value_as_float(value)
            if scalar is None:
                continue
            if any(normalize_match_name(item) in label for item in PARAM_OPACITY_HINTS):
                profile_set_best(profile, scores, "alpha", clamp_float(scalar), 1200, source)
            elif any(normalize_match_name(item) in label for item in PARAM_TRANSPARENCY_HINTS):
                profile_set_best(profile, scores, "alpha", clamp_float(1.0 - scalar), 1050, source)
            elif any(normalize_match_name(item) in label for item in PARAM_ROUGHNESS_HINTS):
                parameter_name = normalize_match_name(attr_name)
                if any(part in parameter_name for part in ("clearcoat", "coatroughness", "sheen")):
                    continue
                profile_set_best(profile, scores, "roughness", clamp_float(scalar), 1200, source)
            elif any(normalize_match_name(item) in label for item in PARAM_GLOSS_HINTS):
                profile_set_best(profile, scores, "roughness", clamp_float(1.0 - scalar), 800, source)
            elif any(normalize_match_name(item) in label for item in PARAM_METALLIC_HINTS):
                profile_set_best(profile, scores, "metallic", clamp_float(scalar), 1200, source)
            elif any(normalize_match_name(item) in label for item in PARAM_IOR_HINTS):
                profile_set_best(profile, scores, "ior", max(1.0, min(3.0, scalar)), 1200, source)
            elif any(normalize_match_name(item) in label for item in PARAM_TRANSMISSION_HINTS):
                profile_set_best(profile, scores, "transmission", clamp_float(scalar), 1200, source)

    # USD 实例值优先；MDL 源码仅补缺失字段。
    for mdl_path in sorted(mdl_paths):
        merge_parameter_profile_values(profile, extract_mdl_parameter_profile(mdl_path), prefer=False)
    if mdl_paths:
        profile["mdl_paths"] = [str(path) for path in sorted(mdl_paths)]
    return profile


def principled_input_value(material: bpy.types.Material, names: Sequence[str]) -> Any:
    if not material.use_nodes or material.node_tree is None:
        return None
    bsdf = material.node_tree.nodes.get("Principled BSDF") or next(
        (node for node in material.node_tree.nodes if node.type == "BSDF_PRINCIPLED"), None
    )
    if bsdf is None:
        return None
    for name in names:
        socket = bsdf.inputs.get(name)
        if socket is not None:
            return socket.default_value
    return None


def blender_material_profile(material: bpy.types.Material | None) -> dict[str, Any]:
    if material is None:
        return {"sources": {}}
    profile: dict[str, Any] = {"material_name": material.name, "sources": {}}
    try:
        diffuse = tuple(float(value) for value in material.diffuse_color)
        if len(diffuse) >= 3:
            profile["base_color"] = tuple(clamp_float(value) for value in diffuse[:3])
            profile["alpha"] = clamp_float(diffuse[3] if len(diffuse) > 3 else 1.0)
            profile["sources"].update({"base_color": "blender:diffuse_color", "alpha": "blender:diffuse_color"})
    except Exception:
        pass

    base = value_as_color(principled_input_value(material, ("Base Color",)))
    if base is not None:
        profile["base_color"] = base
        profile["sources"]["base_color"] = "blender:Principled Base Color"
    for key, names in (
        ("alpha", ("Alpha",)),
        ("roughness", ("Roughness",)),
        ("metallic", ("Metallic",)),
        ("ior", ("IOR",)),
        ("transmission", ("Transmission Weight", "Transmission")),
    ):
        value = value_as_float(principled_input_value(material, names))
        if value is None:
            continue
        if key in {"alpha", "roughness", "metallic", "transmission"}:
            value = clamp_float(value)
        elif key == "ior":
            value = max(1.0, min(3.0, value))
        profile[key] = value
        profile["sources"][key] = f"blender:Principled {names[0]}"
    return profile


def material_name_is_glass(name: str) -> bool:
    normalized = normalize_match_name(name)
    return any(token in normalized for token in ("glass", "clearglass", "window", "lens", "eyeglass"))


def finalize_material_profile(
    usd_profile: dict[str, Any] | None,
    blender_profile: dict[str, Any] | None,
    material_name: str,
) -> dict[str, Any]:
    result: dict[str, Any] = {"material_name": material_name, "sources": {}}
    merge_parameter_profile_values(result, blender_profile or {}, prefer=True)
    merge_parameter_profile_values(result, usd_profile or {}, prefer=True)

    usd_sources = (usd_profile or {}).get("sources", {}) or {}
    is_glass = material_name_is_glass(material_name) or material_name_is_glass(str((usd_profile or {}).get("material_name") or ""))
    base = result.get("base_color")
    if base is None:
        base = (0.92, 0.97, 1.0) if is_glass else (0.8, 0.8, 0.8)
    if is_glass and "base_color" not in usd_sources:
        # Blender 对未支持 MDL 常返回默认灰；透明玻璃使用中性浅蓝白更接近原材质。
        if max(base) - min(base) < 0.03 and 0.65 <= sum(base) / 3.0 <= 0.9:
            base = (0.92, 0.97, 1.0)
    result["base_color"] = tuple(clamp_float(value) for value in base)

    if is_glass:
        result["alpha"] = clamp_float(result.get("alpha", 0.18)) if "alpha" in usd_sources else 0.18
        result["roughness"] = clamp_float(result.get("roughness", 0.05)) if "roughness" in usd_sources else 0.05
        result["metallic"] = clamp_float(result.get("metallic", 0.0))
        result["ior"] = max(1.0, min(3.0, float(result.get("ior", 1.45))))
        result["transmission"] = clamp_float(result.get("transmission", 1.0)) if "transmission" in usd_sources else 1.0
        result["is_glass"] = True
    else:
        result["alpha"] = clamp_float(result.get("alpha", 1.0))
        result["roughness"] = clamp_float(result.get("roughness", 0.45))
        result["metallic"] = clamp_float(result.get("metallic", 0.0))
        result["ior"] = max(1.0, min(3.0, float(result.get("ior", 1.45))))
        result["transmission"] = clamp_float(result.get("transmission", 0.0))
        result["is_glass"] = bool(result["transmission"] > 0.05 or result["alpha"] < 0.999)
    return result


def safe_material_filename(name: str) -> str:
    safe = re.sub(r"[^a-zA-Z0-9_.-]+", "_", name or "Material").strip("._")
    return safe[:96] or "Material"


def generate_parameter_texture(output_root: Path, material_name: str, profile: dict[str, Any]) -> Path:
    texture_dir = output_root / "generated_material_textures"
    texture_dir.mkdir(parents=True, exist_ok=True)
    payload = json.dumps(
        {
            "name": material_name,
            "base_color": profile.get("base_color"),
            "alpha": profile.get("alpha"),
        },
        ensure_ascii=True,
        sort_keys=True,
    ).encode("utf-8")
    digest = hashlib.sha256(payload).hexdigest()[:12]
    output_path = texture_dir / f"{safe_material_filename(material_name)}_{digest}.png"
    if output_path.is_file():
        return output_path.resolve()

    rgba = tuple(profile.get("base_color") or (0.8, 0.8, 0.8)) + (float(profile.get("alpha", 1.0)),)
    image_name = f"V10_PARAM_IMAGE_{safe_material_filename(material_name)}_{digest}"
    image = bpy.data.images.get(image_name)
    if image is not None:
        bpy.data.images.remove(image)
    image = bpy.data.images.new(image_name, width=8, height=8, alpha=True, float_buffer=False)
    try:
        image.colorspace_settings.name = "sRGB"
    except Exception:
        pass
    pixels = list(rgba) * (8 * 8)
    try:
        image.pixels.foreach_set(pixels)
    except Exception:
        image.pixels = pixels
    image.filepath_raw = str(output_path)
    image.file_format = "PNG"
    image.alpha_mode = "STRAIGHT"
    image.save()
    log(f"已生成参数材质贴图：{material_name!r} -> {output_path.name} RGBA={tuple(round(v, 4) for v in rgba)}")
    return output_path.resolve()


def set_bsdf_default(bsdf: Any, names: Sequence[str], value: Any) -> None:
    for name in names:
        socket = bsdf.inputs.get(name)
        if socket is not None:
            socket.default_value = value
            return


def create_parameter_texture_material(
    texture_path: Path,
    material_name: str,
    profile: dict[str, Any],
) -> bpy.types.Material:
    digest = hashlib.sha256(json.dumps(profile, sort_keys=True, default=str).encode("utf-8")).hexdigest()[:10]
    name = f"V10_PARAM_{safe_material_filename(material_name)}_{digest}"
    existing = bpy.data.materials.get(name)
    if existing is not None:
        return existing

    color = tuple(profile["base_color"])
    alpha = float(profile["alpha"])
    roughness = float(profile["roughness"])
    metallic = float(profile["metallic"])
    ior = float(profile["ior"])
    transmission = float(profile["transmission"])

    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    mat.diffuse_color = (*color, alpha)
    try:
        mat.roughness = roughness
        mat.metallic = metallic
    except Exception:
        pass
    nodes = mat.node_tree.nodes
    links = mat.node_tree.links
    nodes.clear()
    output = nodes.new("ShaderNodeOutputMaterial")
    bsdf = nodes.new("ShaderNodeBsdfPrincipled")
    tex = nodes.new("ShaderNodeTexImage")
    image = bpy.data.images.load(str(texture_path), check_existing=True)
    image.filepath = str(texture_path)
    try:
        image.filepath_raw = str(texture_path)
        image.colorspace_settings.name = "sRGB"
    except Exception:
        pass
    tex.image = image
    tex.extension = "REPEAT"
    tex.interpolation = "Linear"
    links.new(tex.outputs["Color"], bsdf.inputs["Base Color"])
    if bsdf.inputs.get("Alpha") is not None and tex.outputs.get("Alpha") is not None:
        links.new(tex.outputs["Alpha"], bsdf.inputs["Alpha"])
    set_bsdf_default(bsdf, ("Roughness",), roughness)
    set_bsdf_default(bsdf, ("Metallic",), metallic)
    set_bsdf_default(bsdf, ("IOR",), ior)
    set_bsdf_default(bsdf, ("Transmission Weight", "Transmission"), transmission)
    links.new(bsdf.outputs["BSDF"], output.inputs["Surface"])

    if alpha < 0.999:
        try:
            mat.blend_method = "BLEND"
            mat.use_screen_refraction = transmission > 0.0
            mat.show_transparent_back = False
        except Exception:
            pass
    mat["v10_material_profile"] = json.dumps(profile, ensure_ascii=False, sort_keys=True)
    mat["v10_generated_texture"] = str(texture_path)
    return mat


def create_parameter_material(material_name: str, profile: dict[str, Any]) -> bpy.types.Material:
    """Keep linear constant colors as shader values, without an sRGB image roundtrip."""
    digest = hashlib.sha256(json.dumps(profile, sort_keys=True, default=str).encode("utf-8")).hexdigest()[:10]
    name = f"V10_PARAM_{safe_material_filename(material_name)}_{digest}"
    existing = bpy.data.materials.get(name)
    if existing is not None:
        return existing
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    bsdf = next(n for n in mat.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
    color = (*profile["base_color"], float(profile["alpha"]))
    mat.diffuse_color = color
    set_bsdf_default(bsdf, ("Base Color",), color)
    for names, key in ((("Alpha",), "alpha"), (("Roughness",), "roughness"),
                       (("Metallic",), "metallic"), (("IOR",), "ior"),
                       (("Transmission Weight", "Transmission"), "transmission")):
        set_bsdf_default(bsdf, names, float(profile[key]))
    if float(profile["alpha"]) < .999 and hasattr(mat, "blend_method"):
        mat.blend_method = "BLEND"
    mat["v10_material_profile"] = json.dumps(profile, ensure_ascii=False, sort_keys=True)
    return mat


def create_mdl_pbr_material(material_name, profile, image_records, base_texture, uv_name):
    """Translate common MDL PBR maps; preserve data-map roles and linear values."""
    payload = {"profile": profile, "maps": image_records, "base": str(base_texture), "uv": uv_name}
    digest = hashlib.sha256(json.dumps(payload, sort_keys=True, default=str).encode()).hexdigest()[:12]
    mat = create_parameter_material(material_name + "_PBR_" + digest, profile)
    if mat.get("v10_mdl_pbr_ready"):
        return mat
    nodes, links = mat.node_tree.nodes, mat.node_tree.links
    bsdf = next(n for n in nodes if n.type == "BSDF_PRINCIPLED")
    parameters = profile.get("pbr_inputs", {})
    roles = {}
    for record in image_records:
        if record.get("texture") and Path(record["texture"]).is_file():
            roles.setdefault(record.get("role", "unknown"), record)
    uv = nodes.new("ShaderNodeUVMap")
    uv.uv_map = uv_name
    vector = uv.outputs["UV"]
    scale = parameters.get("texture_scale", (1., 1.))
    translate = parameters.get("texture_translate", (0., 0.))
    rotation = float(parameters.get("texture_rotate", 0.))
    if tuple(scale) != (1., 1.) or tuple(translate) != (0., 0.) or rotation:
        mapping = nodes.new("ShaderNodeMapping")
        mapping.inputs["Scale"].default_value = (*scale[:2], 1.)
        mapping.inputs["Location"].default_value = (*translate[:2], 0.)
        mapping.inputs["Rotation"].default_value[2] = math.radians(rotation)
        links.new(vector, mapping.inputs["Vector"])
        vector = mapping.outputs["Vector"]

    def image_node(path, role, color_space):
        image = bpy.data.images.load(str(path), check_existing=True)
        if image.colorspace_settings.name != color_space:
            # The same file can appear in an existing material with a different
            # interpretation. Do not change that material's image color space.
            if image.users:
                image = image.copy()
            image.colorspace_settings.name = color_space
        node = nodes.new("ShaderNodeTexImage")
        node.label = role
        node.image = image
        links.new(vector, node.inputs["Vector"])
        return node

    color = None
    tint = parameters.get("diffuse_tint", (1., 1., 1.))
    brightness = float(parameters.get("albedo_brightness", 1.))
    if base_texture is not None:
        color = image_node(base_texture, "Base Color", "sRGB").outputs["Color"]
        multiplier = tuple(float(value) * brightness for value in tint[:3])
        if multiplier != (1., 1., 1.):
            multiply = nodes.new("ShaderNodeMixRGB")
            multiply.label = "MDL diffuse tint and brightness"
            multiply.blend_type = "MULTIPLY"
            multiply.inputs[0].default_value = 1.
            multiply.inputs[2].default_value = (*multiplier, 1.)
            links.new(color, multiply.inputs[1])
            color = multiply.outputs["Color"]
    else:
        constant = parameters.get("diffuse_color_constant", profile["base_color"])
        bsdf.inputs["Base Color"].default_value = (
            *(float(c) * float(t) * brightness for c, t in zip(constant[:3], tint[:3])),
            float(profile["alpha"]),
        )

    def channel_to_socket(channel, socket_name, influence_name):
        socket = bsdf.inputs[socket_name]
        influence = max(0., min(1., float(parameters.get(influence_name, 1.))))
        if influence == 0.:
            return
        if influence != 1.:
            blend = nodes.new("ShaderNodeMath")
            blend.operation = "MULTIPLY_ADD"
            blend.inputs[1].default_value = influence
            blend.inputs[2].default_value = float(socket.default_value) * (1. - influence)
            links.new(channel, blend.inputs[0])
            channel = blend.outputs[0]
        links.new(channel, socket)

    orm = roles.get("orm") if parameters.get("enable_ORM_texture", True) else None
    if orm:
        texture = image_node(orm["texture"], "ORM (R=AO, G=roughness, B=metallic)", "Non-Color")
        separate = nodes.new("ShaderNodeSeparateColor")
        links.new(texture.outputs["Color"], separate.inputs["Color"])
        channel_to_socket(separate.outputs["Green"], "Roughness", "reflection_roughness_texture_influence")
        channel_to_socket(separate.outputs["Blue"], "Metallic", "metallic_texture_influence")
        ao = max(0., min(1., float(parameters.get("ao_to_diffuse", 0.))))
        if color is not None and ao:
            multiply = nodes.new("ShaderNodeMixRGB")
            multiply.blend_type = "MULTIPLY"
            multiply.inputs[0].default_value = ao
            links.new(color, multiply.inputs[1])
            links.new(separate.outputs["Red"], multiply.inputs[2])
            color = multiply.outputs["Color"]
    else:
        for role, socket, influence in (("roughness", "Roughness", "reflection_roughness_texture_influence"),
                                        ("metallic", "Metallic", "metallic_texture_influence")):
            if role in roles:
                texture = image_node(roles[role]["texture"], role, "Non-Color")
                channel_to_socket(texture.outputs["Color"], socket, influence)
    if color is not None:
        links.new(color, bsdf.inputs["Base Color"])
    if "normal" in roles:
        texture = image_node(roles["normal"]["texture"], "Normal", "Non-Color")
        normal = nodes.new("ShaderNodeNormalMap")
        normal.uv_map = uv_name
        normal.inputs["Strength"].default_value = max(0., float(parameters.get("bump_factor", 1.)))
        links.new(texture.outputs["Color"], normal.inputs["Color"])
        links.new(normal.outputs["Normal"], bsdf.inputs["Normal"])
    set_bsdf_default(bsdf, ("Specular IOR Level", "Specular"), float(parameters.get("specular_level", .5)))
    mat["v10_mdl_pbr_ready"] = True
    return mat


def repair_parameter_materials(
    output_root: Path,
    imported_objects: Sequence[bpy.types.Object],
    usd_object_map: dict[bpy.types.Object, dict[str, Any]],
    uv_fallback: str,
    generated_uv_tiling: float,
    force_smart_uv: bool,
    smart_uv_angle_limit: float,
    smart_uv_island_margin: float,
    smart_uv_area_weight: float,
    report: dict[str, Any],
) -> int:
    """Restore unsupported constant materials, retaining all usable native slots."""
    repaired = 0
    report.setdefault("parameter_assignments", [])
    for obj in sorted((item for item in imported_objects if item.type == "MESH"), key=lambda item: item.name.casefold()):
        candidates: list[tuple[int, bpy.types.Material | None, dict[str, Any]]] = []
        for slot_index, source_material in object_material_slots(obj):
            usd_record = usd_record_for_material_slot(obj, slot_index, usd_object_map.get(obj))
            if not material_recovery_needed(source_material, usd_record):
                continue
            if usd_record and (usd_record.get("base_color") or usd_record.get("missing_images")):
                # A missing declared image must not silently become a solid color.
                continue
            source_name = source_material.name if source_material else str((usd_record or {}).get("material_name") or obj.name)
            profile = finalize_material_profile(
                (usd_record or {}).get("material_profile") or {},
                blender_material_profile(source_material),
                source_name,
            )
            candidates.append((slot_index, source_material, profile))

        if not candidates:
            continue

        for slot_index, source_material, profile in candidates:
            source_name = source_material.name if source_material else profile.get("material_name") or obj.name
            replacement = create_parameter_material(str(source_name), profile)
            if slot_index < len(obj.material_slots):
                obj.material_slots[slot_index].link = "OBJECT"
                obj.material_slots[slot_index].material = replacement
            else:
                obj.data.materials.append(replacement)
                for polygon in obj.data.polygons:
                    polygon.material_index = 0
            repaired += 1
            item = {
                "object": obj.name,
                "slot": slot_index,
                "source_material": source_name,
                "export_material": replacement.name,
                "profile": profile,
                "action": "restored-parameter-material",
            }
            report["parameter_assignments"].append(item)
            report.setdefault("assignments", []).append(item)
            log(
                f"参数材质已恢复：object={obj.name!r} slot={slot_index} "
                f"material={source_name!r} -> {replacement.name!r} "
                f"alpha={profile['alpha']:.4f} "
                f"roughness={profile['roughness']:.4f} ior={profile['ior']:.4f}"
            )
        obj.data.update()
    return repaired


def collect_usd_material_records(
    usd_path: Path,
    texture_index: dict[str, list[Path]],
    texture_search_roots: Iterable[Path] = (),
) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    try:
        from pxr import Usd, UsdGeom, UsdShade
    except Exception as exc:
        fail(f"MDL 材质恢复需要 Blender 自带 pxr，导入失败：{exc}")
    stage = Usd.Stage.Open(str(usd_path))
    if not stage:
        fail(f"无法打开 USD：{usd_path}")

    base_dirs = unique_existing_directories([usd_path.parent, *texture_search_roots])
    records: list[dict[str, Any]] = []
    all_missing: list[dict[str, Any]] = []
    for prim in stage.Traverse():
        if not prim.IsA(UsdGeom.Mesh):
            continue
        material = None
        try:
            bound = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
            material = bound[0] if bound else None
        except Exception as exc:
            log(f"警告：读取材质绑定失败：{prim.GetPath()}：{exc}")
        material_prim = material.GetPrim() if material else None
        candidates: list[dict[str, Any]] = []
        missing: list[dict[str, Any]] = []
        if material_prim and material_prim.IsValid():
            candidates, missing = find_material_image_candidates(material_prim, texture_index, base_dirs)
            for item in missing:
                all_missing.append({
                    **item,
                    "mesh_path": str(prim.GetPath()),
                    "material_path": str(material_prim.GetPath()),
                })
        chosen = choose_base_color_texture(candidates)
        uv_record = extract_usd_uv_record(prim)
        material_profile = (
            extract_usd_material_profile(material_prim, base_dirs)
            if material_prim and material_prim.IsValid()
            else {}
        )
        records.append({
            "mesh_name": prim.GetName(),
            "mesh_path": str(prim.GetPath()),
            "material_name": material_prim.GetName() if material_prim else "",
            "material_path": str(material_prim.GetPath()) if material_prim else "",
            "base_color": chosen,
            "material_profile": material_profile,
            "all_images": candidates,
            "missing_images": missing,
            "uv": uv_record,
        })
        # Face subsets can bind different materials on one Mesh. Keep those
        # records separate so repairing one slot cannot recolor the entire Mesh.
        bindings = []
        bound_prims = [material_prim] if material_prim and material_prim.IsValid() else []
        for child in prim.GetChildren():
            if child.IsA(UsdGeom.Subset):
                bound = UsdShade.MaterialBindingAPI(child).ComputeBoundMaterial()[0]
                if bound and bound.GetPrim() not in bound_prims:
                    bound_prims.append(bound.GetPrim())
        for bound_prim in bound_prims:
            if material_prim and bound_prim == material_prim:
                images, unresolved, profile = candidates, missing, material_profile
            else:
                images, unresolved = find_material_image_candidates(bound_prim, texture_index, base_dirs)
                profile = extract_usd_material_profile(bound_prim, base_dirs)
                all_missing.extend({**item, "mesh_path": str(prim.GetPath()),
                                    "material_path": str(bound_prim.GetPath())} for item in unresolved)
            bindings.append({"material_name": bound_prim.GetName(),
                             "material_path": str(bound_prim.GetPath()),
                             "base_color": choose_base_color_texture(images),
                             "all_images": images, "missing_images": unresolved,
                             "material_profile": profile})
        records[-1]["material_bindings"] = bindings
    return records, all_missing


def usd_record_for_material_slot(obj, slot_index, mesh_record):
    if mesh_record is None:
        return None
    bindings = mesh_record.get("material_bindings") or [mesh_record]
    mat = obj.material_slots[slot_index].material if slot_index < len(obj.material_slots) else None
    key = normalize_match_name(blender_name_without_suffix(mat.name)) if mat else ""
    matches = [r for r in bindings if key and normalize_match_name(r.get("material_name")) == key]
    if len(matches) == 1:
        return {**mesh_record, **matches[0]}
    if len(bindings) == 1 and len(object_material_slots(obj)) == 1:
        return {**mesh_record, **bindings[0]}
    return None


def material_recovery_needed(material, usd_record=None, map_texture=None):
    state = inspect_material_texture_state(material)
    if state["classification"] in {"direct_texture", "uv_mapped_texture"}:
        return False
    expected_image = bool(usd_record and (usd_record.get("base_color") or usd_record.get("missing_images")))
    return expected_image or map_texture is not None or state["classification"] == "missing"



def blender_object_chain(obj: bpy.types.Object) -> list[str]:
    names: list[str] = []
    current: bpy.types.Object | None = obj
    while current is not None:
        names.append(blender_name_without_suffix(current.name))
        current = current.parent
    names.reverse()
    return names


def usd_record_object_score(obj: bpy.types.Object, record: dict[str, Any]) -> int:
    obj_name = blender_name_without_suffix(obj.name)
    data_name = blender_name_without_suffix(obj.data.name if obj.data else "")
    mesh_name = str(record.get("mesh_name") or "")
    score = 0
    if obj_name == mesh_name:
        score += 20000
    elif obj_name.casefold() == mesh_name.casefold():
        score += 19000
    if data_name == mesh_name:
        score += 18000
    elif data_name.casefold() == mesh_name.casefold():
        score += 17000

    chain = blender_object_chain(obj)
    chain_norm = normalize_match_name("/".join(chain))
    mesh_path_norm = normalize_match_name(record.get("mesh_path"))
    if mesh_path_norm and chain_norm:
        if chain_norm.endswith(mesh_path_norm) or mesh_path_norm.endswith(chain_norm):
            score += 12000 + min(len(chain_norm), len(mesh_path_norm))
        elif normalize_match_name(mesh_name) in chain_norm:
            score += 2000

    material_name = normalize_match_name(record.get("material_name"))
    if material_name:
        for slot in obj.material_slots:
            if slot.material and normalize_match_name(slot.material.name) == material_name:
                score += 8000
                break
    return score


def match_usd_records_to_blender(
    records: Sequence[dict[str, Any]],
    imported_objects: Sequence[bpy.types.Object],
) -> tuple[dict[bpy.types.Object, dict[str, Any]], list[dict[str, Any]]]:
    meshes = [obj for obj in imported_objects if obj.type == "MESH"]
    assigned: dict[bpy.types.Object, tuple[int, dict[str, Any]]] = {}
    unmatched: list[dict[str, Any]] = []
    for record in records:
        scored = sorted(
            ((usd_record_object_score(obj, record), obj) for obj in meshes),
            key=lambda item: (item[0], item[1].name.casefold()),
            reverse=True,
        )
        if not scored or scored[0][0] <= 0:
            unmatched.append(record)
            continue
        best_score, obj = scored[0]
        previous = assigned.get(obj)
        if previous is None or best_score > previous[0]:
            assigned[obj] = (best_score, record)
    return {obj: record for obj, (_, record) in assigned.items()}, unmatched


def material_has_base_color_image(material: bpy.types.Material | None) -> bool:
    if material is None or not material.use_nodes or material.node_tree is None:
        return False
    nodes = material.node_tree.nodes
    links = material.node_tree.links
    bsdf = nodes.get("Principled BSDF")
    if bsdf is None:
        bsdf = next((node for node in nodes if node.type == "BSDF_PRINCIPLED"), None)
    if bsdf is None:
        return False
    base = bsdf.inputs.get("Base Color")
    if base is None:
        return False
    for link in links:
        if link.to_socket == base and link.from_node and link.from_node.type == "TEX_IMAGE":
            if getattr(link.from_node, "image", None) is not None:
                return True
    return False


def object_has_base_color_image(obj: bpy.types.Object) -> bool:
    return any(material_has_base_color_image(slot.material) for slot in obj.material_slots)


def create_image_material(texture_path: Path, material_name: str) -> bpy.types.Material:
    texture_path = texture_path.resolve()
    safe = re.sub(r"[^a-zA-Z0-9_]+", "_", material_name or texture_path.stem)
    name = f"V10_TEX_{safe}_{abs(hash(str(texture_path).casefold())) & 0xfffffff:x}"
    existing = bpy.data.materials.get(name)
    if existing is not None:
        return existing
    mat = bpy.data.materials.new(name=name)
    mat.use_nodes = True
    mat.diffuse_color = (1.0, 1.0, 1.0, 1.0)
    nodes = mat.node_tree.nodes
    links = mat.node_tree.links
    nodes.clear()
    output = nodes.new("ShaderNodeOutputMaterial")
    bsdf = nodes.new("ShaderNodeBsdfPrincipled")
    tex = nodes.new("ShaderNodeTexImage")
    image = bpy.data.images.load(str(texture_path), check_existing=True)
    image.filepath = str(texture_path)
    try:
        image.filepath_raw = str(texture_path)
        image.colorspace_settings.name = "sRGB"
    except Exception:
        pass
    tex.image = image
    tex.extension = "REPEAT"
    tex.interpolation = "Linear"
    links.new(tex.outputs["Color"], bsdf.inputs["Base Color"])
    if bsdf.inputs.get("Alpha") is not None:
        bsdf.inputs["Alpha"].default_value = 1.0
    links.new(bsdf.outputs["BSDF"], output.inputs["Surface"])
    return mat


def quantized_xyz(value: Any, digits: int = 6) -> tuple[float, float, float]:
    return (round(float(value[0]), digits), round(float(value[1]), digits), round(float(value[2]), digits))


def build_blender_to_usd_vertex_map(mesh: bpy.types.Mesh, record: dict[str, Any]) -> dict[int, int]:
    usd_points = record.get("points") or []
    if len(mesh.vertices) != len(usd_points):
        raise RuntimeError(f"顶点数量不一致：Blender={len(mesh.vertices)} USD={len(usd_points)}")
    face_counts = [int(v) for v in (record.get("face_vertex_counts") or [])]
    face_indices = [int(v) for v in (record.get("face_vertex_indices") or [])]
    face_multiset: dict[tuple[int, ...], int] = {}
    offset = 0
    for count in face_counts:
        key = tuple(sorted(face_indices[offset:offset + count]))
        face_multiset[key] = face_multiset.get(key, 0) + 1
        offset += count
    identity_valid = len(mesh.polygons) == len(face_counts)
    if identity_valid:
        remaining = dict(face_multiset)
        for polygon in mesh.polygons:
            key = tuple(sorted(int(v) for v in polygon.vertices))
            if remaining.get(key, 0) <= 0:
                identity_valid = False
                break
            remaining[key] -= 1
    if identity_valid:
        return {i: i for i in range(len(mesh.vertices))}

    same_order = all(
        quantized_xyz(vertex.co) == quantized_xyz(usd_points[index])
        for index, vertex in enumerate(mesh.vertices)
    )
    if same_order:
        return {i: i for i in range(len(mesh.vertices))}
    by_coord: dict[tuple[float, float, float], list[int]] = {}
    for usd_index, point in enumerate(usd_points):
        by_coord.setdefault(quantized_xyz(point), []).append(usd_index)
    mapping: dict[int, int] = {}
    used: set[int] = set()
    for vertex in mesh.vertices:
        candidates = [idx for idx in by_coord.get(quantized_xyz(vertex.co), []) if idx not in used]
        if len(candidates) != 1:
            raise RuntimeError(f"无法按坐标唯一匹配 Blender 顶点 {vertex.index}")
        mapping[vertex.index] = candidates[0]
        used.add(candidates[0])
    return mapping


def cyclic_corner_mapping(blender_face_usd_indices: Sequence[int], usd_face_indices: Sequence[int]) -> list[int] | None:
    count = len(usd_face_indices)
    if len(blender_face_usd_indices) != count:
        return None
    for reverse in (False, True):
        sequence = list(reversed(usd_face_indices)) if reverse else list(usd_face_indices)
        for shift in range(count):
            rotated = sequence[shift:] + sequence[:shift]
            if rotated == list(blender_face_usd_indices):
                if not reverse:
                    return [(shift + corner) % count for corner in range(count)]
                return [count - 1 - ((shift + corner) % count) for corner in range(count)]
    return None


def apply_usd_uv_record(obj: bpy.types.Object, record: dict[str, Any]) -> str:
    mesh = obj.data
    values = record.get("values") or []
    interpolation = str(record.get("interpolation") or "")
    face_counts = [int(v) for v in (record.get("face_vertex_counts") or [])]
    face_indices = [int(v) for v in (record.get("face_vertex_indices") or [])]
    if not values:
        raise RuntimeError("USD UV 记录没有 values")
    if len(mesh.polygons) != len(face_counts) or len(mesh.loops) != sum(face_counts):
        raise RuntimeError(
            f"拓扑数量不一致：Blender faces/loops={len(mesh.polygons)}/{len(mesh.loops)} "
            f"USD={len(face_counts)}/{sum(face_counts)}"
        )
    blender_to_usd = build_blender_to_usd_vertex_map(mesh, record)
    usd_faces: list[tuple[int, list[int]]] = []
    face_lookup: dict[tuple[int, ...], list[int]] = {}
    offset = 0
    for face_index, count in enumerate(face_counts):
        indices = face_indices[offset:offset + count]
        usd_faces.append((offset, indices))
        face_lookup.setdefault(tuple(sorted(indices)), []).append(face_index)
        offset += count
    polygon_matches: dict[int, tuple[int, list[int]]] = {}
    used_faces: set[int] = set()
    for polygon in mesh.polygons:
        mapped = [blender_to_usd[int(v)] for v in polygon.vertices]
        candidates = [idx for idx in face_lookup.get(tuple(sorted(mapped)), []) if idx not in used_faces]
        selected = None
        corner_map = None
        for face_index in candidates:
            mapping = cyclic_corner_mapping(mapped, usd_faces[face_index][1])
            if mapping is not None:
                selected, corner_map = face_index, mapping
                break
        if selected is None or corner_map is None:
            raise RuntimeError(f"无法把 Blender polygon {polygon.index} 对应回 USD face")
        used_faces.add(selected)
        polygon_matches[polygon.index] = (selected, corner_map)

    while len(mesh.uv_layers) > 0:
        mesh.uv_layers.remove(mesh.uv_layers[0])
    uv_layer = mesh.uv_layers.new(name=str(record.get("primvar_name") or "st"))
    if interpolation in {"vertex", "varying"}:
        for loop in mesh.loops:
            uv_layer.data[loop.index].uv = values[blender_to_usd[int(loop.vertex_index)]]
    elif interpolation == "faceVarying":
        for polygon in mesh.polygons:
            usd_face_index, corner_map = polygon_matches[polygon.index]
            usd_offset, _ = usd_faces[usd_face_index]
            for blender_corner, loop_index in enumerate(polygon.loop_indices):
                uv_layer.data[loop_index].uv = values[usd_offset + corner_map[blender_corner]]
    elif interpolation == "uniform":
        for polygon in mesh.polygons:
            usd_face_index, _ = polygon_matches[polygon.index]
            for loop_index in polygon.loop_indices:
                uv_layer.data[loop_index].uv = values[usd_face_index]
    elif interpolation == "constant":
        for item in uv_layer.data:
            item.uv = values[0]
    else:
        raise RuntimeError(f"不支持 USD UV interpolation：{interpolation}")
    try:
        uv_layer.active_render = True
    except Exception:
        pass
    mesh.update()
    return uv_layer.name



def uv_layer_is_usable(mesh: bpy.types.Mesh, uv_layer: bpy.types.MeshUVLoopLayer | None) -> bool:
    """Reject empty or degenerate UV layers before deciding that a mesh is textured."""
    if uv_layer is None or len(mesh.loops) == 0 or len(uv_layer.data) != len(mesh.loops):
        return False

    coords: list[tuple[float, float]] = []
    for item in uv_layer.data:
        u = float(item.uv.x)
        v = float(item.uv.y)
        if not math.isfinite(u) or not math.isfinite(v):
            return False
        coords.append((u, v))

    if not coords:
        return False
    min_u = min(value[0] for value in coords)
    max_u = max(value[0] for value in coords)
    min_v = min(value[1] for value in coords)
    max_v = max(value[1] for value in coords)
    if max_u - min_u < 1e-7 or max_v - min_v < 1e-7:
        return False

    # At least several distinct loop coordinates are required; a layer where all
    # corners collapse onto one line/point is not useful for an image texture.
    unique = {(round(u, 7), round(v, 7)) for u, v in coords}
    if len(unique) < min(4, len(coords)):
        return False

    total_uv_area = 0.0
    for polygon in mesh.polygons:
        loop_indices = list(polygon.loop_indices)
        if len(loop_indices) < 3:
            continue
        points = [coords[index] for index in loop_indices]
        area2 = 0.0
        for index, (u1, v1) in enumerate(points):
            u2, v2 = points[(index + 1) % len(points)]
            area2 += u1 * v2 - u2 * v1
        total_uv_area += abs(area2) * 0.5
    return total_uv_area > 1e-10


def generate_smart_uv(
    obj: bpy.types.Object,
    angle_limit_degrees: float,
    island_margin: float,
    area_weight: float,
) -> str:
    """Run Blender's Smart UV Project in a background-safe object/edit context."""
    mesh = obj.data
    if len(mesh.vertices) == 0 or len(mesh.loops) == 0:
        raise RuntimeError(f"Mesh 为空，无法执行智能 UV：{obj.name}")

    previous_active = bpy.context.view_layer.objects.active
    previous_selected = list(bpy.context.selected_objects)
    previous_mode = bpy.context.object.mode if bpy.context.object else "OBJECT"

    try:
        if bpy.context.object and bpy.context.object.mode != "OBJECT":
            bpy.ops.object.mode_set(mode="OBJECT")
        bpy.ops.object.select_all(action="DESELECT")
        try:
            obj.hide_set(False)
        except Exception:
            pass
        obj.hide_viewport = False
        obj.hide_render = False
        obj.select_set(True)
        bpy.context.view_layer.objects.active = obj

        while len(mesh.uv_layers) > 0:
            mesh.uv_layers.remove(mesh.uv_layers[0])
        mesh.uv_layers.new(name="SmartUV")

        bpy.ops.object.mode_set(mode="EDIT")
        bpy.ops.mesh.select_all(action="SELECT")
        kwargs = operator_kwargs(
            bpy.ops.uv.smart_project,
            angle_limit=math.radians(float(angle_limit_degrees)),
            island_margin=float(island_margin),
            area_weight=float(area_weight),
            correct_aspect=True,
            scale_to_bounds=True,
        )
        result = bpy.ops.uv.smart_project(**kwargs)
        if "FINISHED" not in result:
            raise RuntimeError(f"智能 UV operator 返回：{result}")
        bpy.ops.object.mode_set(mode="OBJECT")
        mesh.update()

        active = mesh.uv_layers.active or (mesh.uv_layers[0] if mesh.uv_layers else None)
        if active is None or not uv_layer_is_usable(mesh, active):
            raise RuntimeError("智能 UV 执行后仍未生成可用 UV")
        active.name = "SmartUV"
        try:
            active.active_render = True
        except Exception:
            pass
        return active.name
    finally:
        try:
            if bpy.context.object and bpy.context.object.mode != "OBJECT":
                bpy.ops.object.mode_set(mode="OBJECT")
        except Exception:
            pass
        bpy.ops.object.select_all(action="DESELECT")
        for selected in previous_selected:
            if selected.name in bpy.data.objects:
                try:
                    selected.select_set(True)
                except Exception:
                    pass
        if previous_active and previous_active.name in bpy.data.objects:
            bpy.context.view_layer.objects.active = previous_active
        if previous_mode != "OBJECT" and previous_active and previous_active.name in bpy.data.objects:
            try:
                bpy.ops.object.mode_set(mode=previous_mode)
            except Exception:
                pass


def generate_box_uv(obj: bpy.types.Object, tiling: float) -> str:
    mesh = obj.data
    if len(mesh.vertices) == 0 or len(mesh.loops) == 0:
        raise RuntimeError(f"Mesh 为空，无法生成 UV：{obj.name}")
    coords = [vertex.co for vertex in mesh.vertices]
    mins = [min(float(co[axis]) for co in coords) for axis in range(3)]
    maxs = [max(float(co[axis]) for co in coords) for axis in range(3)]
    extents = [maxs[axis] - mins[axis] for axis in range(3)]
    scale = max(max(extents), 1e-8) / float(tiling)
    while len(mesh.uv_layers) > 0:
        mesh.uv_layers.remove(mesh.uv_layers[0])
    uv_layer = mesh.uv_layers.new(name="GeneratedBoxUV")
    for polygon in mesh.polygons:
        normal = polygon.normal
        axis = max(range(3), key=lambda i: abs(float(normal[i])))
        for loop_index in polygon.loop_indices:
            co = mesh.vertices[mesh.loops[loop_index].vertex_index].co
            if axis == 0:
                u, v = (float(co.y) - mins[1]) / scale, (float(co.z) - mins[2]) / scale
                if normal.x < 0:
                    u = extents[1] / scale - u
            elif axis == 1:
                u, v = (float(co.x) - mins[0]) / scale, (float(co.z) - mins[2]) / scale
                if normal.y > 0:
                    u = extents[0] / scale - u
            else:
                u, v = (float(co.x) - mins[0]) / scale, (float(co.y) - mins[1]) / scale
                if normal.z < 0:
                    u = extents[0] / scale - u
            uv_layer.data[loop_index].uv = (u, v)
    try:
        uv_layer.active_render = True
    except Exception:
        pass
    mesh.update()
    return uv_layer.name


def ensure_object_uv(
    obj: bpy.types.Object,
    uv_record: dict[str, Any] | None,
    fallback: str,
    tiling: float,
    force_smart: bool,
    smart_angle_limit: float,
    smart_island_margin: float,
    smart_area_weight: float,
) -> tuple[str, str]:
    if force_smart:
        return (
            generate_smart_uv(obj, smart_angle_limit, smart_island_margin, smart_area_weight),
            "smart-forced",
        )

    if obj.data.uv_layers and len(obj.data.uv_layers) > 0:
        active = obj.data.uv_layers.active or obj.data.uv_layers[0]
        if active and uv_layer_is_usable(obj.data, active):
            try:
                active.active_render = True
            except Exception:
                pass
            return active.name, "blender"
        log(f"警告：{obj.name} 的 Blender UV 为空或退化，将尝试恢复/重新展开")

    if uv_record is not None:
        try:
            name = apply_usd_uv_record(obj, uv_record)
            active = obj.data.uv_layers.active or obj.data.uv_layers.get(name)
            if active and uv_layer_is_usable(obj.data, active):
                return name, "usd"
            log(f"警告：{obj.name} 从 USD 恢复出的 UV 不可用，将执行 fallback")
        except Exception as exc:
            log(f"警告：{obj.name} 从 USD 恢复 UV 失败：{exc}")

    if fallback in {"auto", "smart"}:
        return (
            generate_smart_uv(obj, smart_angle_limit, smart_island_margin, smart_area_weight),
            "smart",
        )
    if fallback == "box":
        return generate_box_uv(obj, tiling), "box"
    fail(f"Mesh {obj.name!r} 没有可用 UV，USD 恢复失败且 --uv-fallback=none")


def discover_texture_map(
    explicit_path: Path | None,
    usd_path: Path,
    images_dir: Path,
    output_root: Path,
) -> tuple[dict[str, Any] | None, Path | None]:
    candidates: list[Path] = []
    if explicit_path is not None:
        candidates.append(explicit_path)
    candidates.extend([
        usd_path.parent / TEXTURE_MAP_FILENAME,
        images_dir.parent.parent / TEXTURE_MAP_FILENAME,
        images_dir.parent / TEXTURE_MAP_FILENAME,
        output_root / TEXTURE_MAP_FILENAME,
    ])
    seen: set[str] = set()
    for candidate in candidates:
        try:
            candidate = candidate.resolve()
        except OSError:
            pass
        key = os.path.normcase(str(candidate))
        if key in seen:
            continue
        seen.add(key)
        if not candidate.is_file():
            continue
        try:
            payload = json.loads(candidate.read_text(encoding="utf-8"))
        except Exception as exc:
            log(f"警告：读取纹理映射失败：{candidate}：{exc}")
            if explicit_path is not None and candidate == explicit_path:
                fail(f"--texture-map 无法读取：{candidate}")
            continue
        if not isinstance(payload, dict):
            log(f"警告：纹理映射顶层不是对象，忽略：{candidate}")
            continue
        log(
            f"已读取纹理映射：{candidate} | entries={len(payload.get('entries', []) or [])} "
            f"bindings={len(payload.get('bindings', []) or [])} "
            f"assignments={len(payload.get('assignments', []) or [])} "
            f"uv_maps={len(payload.get('uv_maps', []) or [])}"
        )
        return payload, candidate
    if explicit_path is not None:
        log(f"警告：--texture-map 不存在：{explicit_path}；继续使用其他方法")
    else:
        log("未发现已有 usd_texture_map.json；继续使用 Blender/USD/MDL/目录搜索")
    return None, None


def texture_record_candidates(texture_map: dict[str, Any] | None) -> list[dict[str, Any]]:
    if not texture_map:
        return []
    result: list[dict[str, Any]] = []
    for field, priority in (("bindings", 300000), ("entries", 200000), ("assignments", 100000)):
        for raw in texture_map.get(field, []) or []:
            if isinstance(raw, dict):
                item = dict(raw)
                item["__priority"] = priority
                item["__source_field"] = field
                result.append(item)
    # 兼容旧 V10 报告中的 records/base_color。
    for raw in texture_map.get("records", []) or []:
        if not isinstance(raw, dict):
            continue
        base = raw.get("base_color") or {}
        if isinstance(base, dict) and base.get("texture"):
            item = dict(raw)
            item["texture"] = base.get("texture")
            item["score"] = max(int(base.get("score", 0) or 0), int(raw.get("score", 0) or 0))
            item["__priority"] = 50000
            item["__source_field"] = "records"
            result.append(item)
    return result


def object_texture_candidate_names(obj: bpy.types.Object) -> list[str]:
    names = [obj.name, obj.data.name if obj.data else ""]
    names.extend(blender_object_chain(obj))
    names.append("/".join(blender_object_chain(obj)))
    for slot in obj.material_slots:
        if slot.material:
            names.append(slot.material.name)
    unique: list[str] = []
    seen: set[str] = set()
    for name in names:
        key = str(name or "").casefold()
        if name and key not in seen:
            seen.add(key)
            unique.append(str(name))
    return unique


def score_texture_map_record(record: dict[str, Any], candidate_names: Iterable[str]) -> tuple[int, str]:
    keys: list[str] = []
    for field in (
        "object", "object_name", "mtl_stem", "material_name", "mesh_name",
        "mesh_path", "material_path", "prim_path", "filename",
    ):
        value = record.get(field)
        if value:
            keys.append(str(value))
    keys.extend(str(value) for value in (record.get("keys", []) or []))
    keys.extend(str(value) for value in (record.get("source_keys", []) or []))
    normalized_candidates = [normalize_match_name(value) for value in candidate_names if value]
    best_score = 0
    best_reason = ""
    for raw_key in keys:
        key = normalize_match_name(raw_key)
        if not key:
            continue
        for candidate in normalized_candidates:
            if not candidate:
                continue
            if key == candidate:
                score = 20000 + len(key)
            elif key in candidate:
                score = 10000 + len(key)
            elif candidate in key:
                score = 7000 + len(candidate)
            else:
                score = 0
            if score:
                score += max(int(record.get("score", 0) or 0), 0)
            if score > best_score:
                best_score, best_reason = score, raw_key
    return best_score, best_reason


def resolve_texture_map_record(
    record: dict[str, Any],
    texture_index: dict[str, list[Path]],
    map_path: Path | None,
    search_roots: Iterable[Path],
) -> Path | None:
    texture_value: Any = record.get("texture")
    if not texture_value and isinstance(record.get("base_color"), dict):
        texture_value = record["base_color"].get("texture")
    if not texture_value:
        for field in ("image", "image_path", "file", "path"):
            if record.get(field):
                texture_value = record[field]
                break
    if not texture_value:
        return None
    base_dirs = [map_path.parent] if map_path else []
    base_dirs.extend(search_roots)
    resolved, _, _ = resolve_texture_asset(texture_value, texture_index, base_dirs)
    return resolved


def choose_texture_map_record_for_object(
    obj: bpy.types.Object,
    texture_map: dict[str, Any] | None,
    map_path: Path | None,
    texture_index: dict[str, list[Path]],
    search_roots: Iterable[Path],
    slot_index: int | None = None,
) -> tuple[dict[str, Any] | None, Path | None, int, str]:
    best_record = None
    best_texture = None
    best_score = 0
    best_reason = ""
    candidates = object_texture_candidate_names(obj)
    if slot_index is not None and len(object_material_slots(obj)) > 1:
        mat = obj.material_slots[slot_index].material if slot_index < len(obj.material_slots) else None
        candidates = [mat.name, blender_name_without_suffix(mat.name)] if mat else []
    for record in texture_record_candidates(texture_map):
        texture = resolve_texture_map_record(record, texture_index, map_path, search_roots)
        if texture is None:
            continue
        score, reason = score_texture_map_record(record, candidates)
        if score <= 0:
            continue
        score += int(record.get("__priority", 0) or 0)
        if score > best_score:
            best_record, best_texture, best_score, best_reason = record, texture, score, reason
    return best_record, best_texture, best_score, best_reason


def score_uv_map_record(record: dict[str, Any], candidate_names: Iterable[str]) -> tuple[int, str]:
    keys: list[str] = []
    for field in ("mesh_name", "mesh_path", "primvar_name"):
        if record.get(field):
            keys.append(str(record[field]))
    keys.extend(str(value) for value in (record.get("keys", []) or []))
    normalized_candidates = [normalize_match_name(value) for value in candidate_names if value]
    best_score = 0
    best_reason = ""
    for raw_key in keys:
        key = normalize_match_name(raw_key)
        for candidate in normalized_candidates:
            if not key or not candidate:
                continue
            if key == candidate:
                score = 20000 + len(key)
            elif key in candidate:
                score = 10000 + len(key)
            elif candidate in key:
                score = 7000 + len(candidate)
            else:
                score = 0
            if score:
                score += max(int(record.get("score", 0) or 0), 0)
            if score > best_score:
                best_score, best_reason = score, raw_key
    return best_score, best_reason


def choose_uv_map_record(obj: bpy.types.Object, texture_map: dict[str, Any] | None) -> tuple[dict[str, Any] | None, int, str]:
    if not texture_map:
        return None, 0, ""
    best_record = None
    best_score = 0
    best_reason = ""
    candidates = object_texture_candidate_names(obj)
    for record in texture_map.get("uv_maps", []) or []:
        if not isinstance(record, dict):
            continue
        score, reason = score_uv_map_record(record, candidates)
        if score > best_score:
            best_record, best_score, best_reason = record, score, reason
    return best_record, best_score, best_reason


def _image_is_usable(image: bpy.types.Image | None) -> bool:
    """Accept existing files, packed images, and generated in-memory images."""
    if image is None:
        return False
    try:
        if image.size[0] <= 0 or image.size[1] <= 0:
            return False
    except Exception:
        pass
    if getattr(image, "packed_file", None) is not None:
        return True
    try:
        if len(getattr(image, "packed_files", [])) > 0:
            return True
    except Exception:
        pass
    if getattr(image, "source", "") == "GENERATED":
        return True
    if bool(getattr(image, "has_data", False)):
        # Blender may already have decoded the image into memory even if its
        # original absolute path is no longer available on this machine.
        return True
    raw = str(getattr(image, "filepath", "") or "")
    if not raw:
        return False
    try:
        return Path(bpy.path.abspath(raw)).is_file()
    except Exception:
        return False


def _upstream_nodes_from_socket(socket, visited=None):
    """Walk all upstream shader nodes, including Mapping/UV/Vector-Reroute nodes."""
    if visited is None:
        visited = set()
    result = []
    for link in getattr(socket, "links", []):
        node = link.from_node
        if node is None:
            continue
        ptr = node.as_pointer()
        if ptr in visited:
            continue
        visited.add(ptr)
        result.append(node)
        for input_socket in getattr(node, "inputs", []):
            result.extend(_upstream_nodes_from_socket(input_socket, visited))
    return result


def inspect_material_texture_state(mat: bpy.types.Material | None) -> dict[str, Any]:
    """Inspect one material, retaining constant colors and connected image graphs."""
    result: dict[str, Any] = {
        "material": mat.name if mat else None,
        "classification": "missing",
        "textures": [],
        "mapping_nodes": [],
        "uv_map_nodes": [],
        "reason": "no usable surface material",
    }
    if mat is None or not mat.use_nodes or mat.node_tree is None:
        return result
    output = next((n for n in mat.node_tree.nodes if n.type == "OUTPUT_MATERIAL" and n.is_active_output), None)
    output = output or next((n for n in mat.node_tree.nodes if n.type == "OUTPUT_MATERIAL"), None)
    if output is None or output.inputs.get("Surface") is None:
        return result
    surface_nodes = _upstream_nodes_from_socket(output.inputs["Surface"])
    if not surface_nodes:
        return result
    color_sources = []
    for node in surface_nodes:
        color = (node.inputs.get("Base Color") if node.type == "BSDF_PRINCIPLED"
                 else node.inputs.get("Color") if node.type in {"BSDF_DIFFUSE", "BSDF_GLASS", "EMISSION"}
                 else None)
        if color is not None:
            color_sources.extend(_upstream_nodes_from_socket(color))
    candidate_nodes = list(color_sources)
    if any(n.type == "GROUP" for n in surface_nodes):
        candidate_nodes.extend(surface_nodes)
    expanded_nodes = list(candidate_nodes)
    for node in candidate_nodes:
        if node.type == "GROUP" and getattr(node, "node_tree", None) is not None:
            expanded_nodes.extend(node.node_tree.nodes)
    broken = []
    found = []
    for node in expanded_nodes:
        if node.type == "TEX_IMAGE":
            image = node.image
            if not _image_is_usable(image):
                broken.append(node.name)
                continue
            image_path = Path(bpy.path.abspath(image.filepath)) if image.filepath else None
            found.append({"material": mat.name, "image": image.name,
                          "path": str(image_path) if image_path else "<packed/generated>",
                          "packed": bool(getattr(image, "packed_file", None))})
        elif node.type == "MAPPING":
            result["mapping_nodes"].append(node.name)
        elif node.type in {"UVMAP", "TEX_COORD"}:
            result["uv_map_nodes"].append(str(node.uv_map) if node.type == "UVMAP" else "Texture Coordinate")
    unique = {}
    for item in found:
        unique[(item["material"], item["image"], item["path"])] = item
    result["textures"] = list(unique.values())
    if broken:
        result["reason"] = "unreadable connected image nodes: " + ", ".join(broken)
    elif result["textures"]:
        result["classification"] = "uv_mapped_texture" if result["mapping_nodes"] or result["uv_map_nodes"] else "direct_texture"
        result["reason"] = "valid connected image texture; preserve native shader graph"
    elif any(n.type in {"BSDF_PRINCIPLED", "BSDF_DIFFUSE", "BSDF_GLASS", "EMISSION"} for n in surface_nodes):
        result["classification"] = "base_color"
        result["reason"] = "valid surface shader without a missing base-color image; preserve native parameters"
    return result


def object_material_slots(obj):
    """Only material slots actually referenced by faces need recovery."""
    indices = sorted({p.material_index for p in obj.data.polygons})
    return [(i, obj.material_slots[i].material if i < len(obj.material_slots) else None) for i in indices]


def inspect_object_texture_state(obj: bpy.types.Object) -> dict[str, Any]:
    result = {"object": getattr(obj, "name", ""), "classification": "not_mesh",
              "textures": [], "materials": [], "material_states": [],
              "uv_layers": [layer.name for layer in getattr(getattr(obj, "data", None), "uv_layers", [])],
              "mapping_nodes": [], "uv_map_nodes": []}
    if getattr(obj, "type", None) != "MESH":
        return result
    for index, mat in object_material_slots(obj):
        state = {**inspect_material_texture_state(mat), "slot": index}
        result["material_states"].append(state)
        if mat is not None:
            result["materials"].append(mat.name)
        for key in ("textures", "mapping_nodes", "uv_map_nodes"):
            result[key].extend(state[key])
    classes = {s["classification"] for s in result["material_states"]}
    result["classification"] = next(iter(classes)) if len(classes) == 1 else "mixed" if classes else "missing"
    result["reason"] = "material slots are classified independently"
    return result


def material_base_color_texture_path(material: bpy.types.Material | None) -> Path | None:
    # Inspect this slot's material only, never another slot on the same mesh.
    state = inspect_material_texture_state(material)
    for item in state["textures"]:
        raw = item.get("path")
        if raw and raw != "<packed/generated>" and Path(raw).is_file():
            return Path(raw).resolve()
    return None


def object_base_color_texture_path(obj: bpy.types.Object) -> Path | None:
    state = inspect_object_texture_state(obj)
    for item in state.get("textures", []):
        raw = item.get("path")
        if raw and raw != "<packed/generated>":
            path = Path(raw)
            if path.is_file():
                return path.resolve()
    # Packed images are valid even if their original external path is gone.
    for slot in obj.material_slots:
        mat = slot.material
        if mat and mat.use_nodes and mat.node_tree:
            for node in mat.node_tree.nodes:
                if node.type == "TEX_IMAGE" and _image_is_usable(getattr(node, "image", None)):
                    image = node.image
                    if image.filepath:
                        try:
                            path = Path(bpy.path.abspath(image.filepath))
                            if path.is_file():
                                return path.resolve()
                        except Exception:
                            pass
    return None


def repair_mdl_textures(
    usd_path: Path,
    images_dir: Path,
    output_root: Path,
    imported_objects: Sequence[bpy.types.Object],
    mode: str,
    strict: bool,
    uv_fallback: str,
    generated_uv_tiling: float,
    force_smart_uv: bool,
    smart_uv_angle_limit: float,
    smart_uv_island_margin: float,
    smart_uv_area_weight: float,
    texture_index: dict[str, list[Path]],
    texture_map: dict[str, Any] | None,
    texture_map_path: Path | None,
    texture_search_roots: Sequence[Path],
) -> dict[str, Any]:
    report: dict[str, Any] = {
        "version": 3,
        "mode": mode,
        "images_dir": str(images_dir),
        "texture_search_roots": [str(path) for path in texture_search_roots],
        "input_texture_map": str(texture_map_path) if texture_map_path else None,
        "records": [],
        "assignments": [],
        "missing_images": [],
        "unmatched_records": [],
        "parameter_assignments": [],
    }
    if mode == "off":
        log("MDL/映射图片材质恢复：off；仅保留 Blender 已导入材质")
        return report

    records, missing = collect_usd_material_records(usd_path, texture_index, texture_search_roots)
    report["records"] = records
    report["missing_images"] = missing
    textured_records = [record for record in records if record.get("base_color")]
    log(
        f"USD/MDL 材质扫描：Mesh={len(records)}，找到基础色图片={len(textured_records)}，"
        f"未解析图片引用={len(missing)}"
    )
    usd_object_map, unmatched = match_usd_records_to_blender(records, imported_objects)
    report["unmatched_records"] = [
        {"mesh_name": r.get("mesh_name"), "mesh_path": r.get("mesh_path")}
        for r in unmatched
    ]
    for obj in sorted((item for item in imported_objects if item.type == "MESH"), key=lambda item: item.name.casefold()):
        for slot_index, source_material in object_material_slots(obj):
            usd_record = usd_record_for_material_slot(obj, slot_index, usd_object_map.get(obj))
            map_record, map_texture, map_score, map_reason = choose_texture_map_record_for_object(
                obj, texture_map, texture_map_path, texture_index, texture_search_roots,
                slot_index=slot_index,
            )
            state = inspect_material_texture_state(source_material)
            if mode != "force" and not material_recovery_needed(source_material, usd_record, map_texture):
                report["assignments"].append({
                    "object": obj.name, "slot": slot_index,
                    "material": source_material.name if source_material else None,
                    "texture_classification": state["classification"],
                    "action": "kept-existing-blender-material",
                })
                continue

            base_record = (usd_record or {}).get("base_color") or {}
            image_records = (usd_record or {}).get("all_images") or []
            has_pbr_maps = any(r.get("role") in {"orm", "normal", "roughness", "metallic"}
                               for r in image_records)
            texture_path = Path(map_texture).resolve() if map_texture else None
            texture_source = "texture-map" if texture_path else "usd"
            if texture_path is None and base_record.get("texture"):
                candidate = Path(base_record["texture"])
                if not candidate.is_absolute():
                    candidate = usd_path.parent / candidate
                if candidate.is_file():
                    texture_path = candidate.resolve()
            if texture_path is None and base_record:
                filename = str(base_record.get("filename") or Path(str(base_record.get("texture", ""))).name)
                texture_path = choose_best_texture_path(texture_index.get(filename.casefold(), []))
                texture_source = "filename-search" if texture_path else texture_source
            if texture_path is None:
                if base_record or (usd_record or {}).get("missing_images"):
                    message = f"Missing declared texture: object={obj.name}, slot={slot_index}, material={(source_material.name if source_material else None)}"
                    if strict:
                        fail(message)
                    log("Warning: " + message)
                if not has_pbr_maps:
                    continue

            uv_record = (usd_record or {}).get("uv")
            if uv_record is None:
                uv_record, _, _ = choose_uv_map_record(obj, texture_map)
            usable = [layer for layer in obj.data.uv_layers if uv_layer_is_usable(obj.data, layer)]
            if usable and not force_smart_uv:
                requested = (uv_record or {}).get("primvar_name")
                layer = next((layer for layer in usable if layer.name == requested), None) or usable[0]
                uv_name, uv_source = layer.name, "blender-existing"
            else:
                uv_name, uv_source = ensure_object_uv(
                    obj, uv_record, uv_fallback, generated_uv_tiling, force_smart_uv,
                    smart_uv_angle_limit, smart_uv_island_margin, smart_uv_area_weight,
                )

            # Copy a native shader when possible, preserving its parameters and
            # auxiliary maps. Only the missing base-color image is restored.
            bsdf = next((n for n in source_material.node_tree.nodes if n.type == "BSDF_PRINCIPLED"), None) if source_material and source_material.use_nodes and source_material.node_tree else None
            if bsdf is not None and texture_path is not None:
                mat = source_material.copy()
                mat.name = "V10_RECOVERED_" + source_material.name
                bsdf = mat.node_tree.nodes.get(bsdf.name)
                upstream = _upstream_nodes_from_socket(bsdf.inputs["Base Color"])
                broken = [n for n in upstream if n.type == "TEX_IMAGE" and not _image_is_usable(n.image)]
                if len(broken) == 1:
                    tex = broken[0]
                else:
                    tex = mat.node_tree.nodes.new("ShaderNodeTexImage")
                    for link in list(bsdf.inputs["Base Color"].links):
                        mat.node_tree.links.remove(link)
                    mat.node_tree.links.new(tex.outputs["Color"], bsdf.inputs["Base Color"])
                tex.image = bpy.data.images.load(str(texture_path), check_existing=True)
                if not tex.inputs["Vector"].is_linked:
                    uv = mat.node_tree.nodes.new("ShaderNodeUVMap")
                    uv.uv_map = uv_name
                    mat.node_tree.links.new(uv.outputs["UV"], tex.inputs["Vector"])
            else:
                material_name = str((usd_record or {}).get("material_name") or obj.name)
                if has_pbr_maps:
                    profile = finalize_material_profile((usd_record or {}).get("material_profile"),
                                                        blender_material_profile(source_material), material_name)
                    mat = create_mdl_pbr_material(material_name, profile, image_records, texture_path, uv_name)
                else:
                    mat = create_image_material(texture_path, material_name + "_" + uv_name)
                    tex = next(n for n in mat.node_tree.nodes if n.type == "TEX_IMAGE")
                    uv = mat.node_tree.nodes.new("ShaderNodeUVMap")
                    uv.uv_map = uv_name
                    mat.node_tree.links.new(uv.outputs["UV"], tex.inputs["Vector"])
            if slot_index < len(obj.material_slots):
                obj.material_slots[slot_index].link = "OBJECT"
                obj.material_slots[slot_index].material = mat
            else:
                obj.data.materials.append(mat)
            obj.data.update()
            report["assignments"].append({
                "object": obj.name, "slot": slot_index,
                "mesh_path": (usd_record or {}).get("mesh_path"),
                "material_path": (usd_record or {}).get("material_path"),
                "material": mat.name, "texture": str(texture_path) if texture_path else None,
                "texture_source": texture_source, "action": "repaired-material-slot",
                "uv": uv_name, "uv_source": uv_source,
                "texture_map_match": map_reason, "texture_map_score": map_score,
            })
            log(f"Material slot repaired: {obj.name} slot={slot_index} texture={texture_path.name if texture_path else 'constant + PBR maps'}")

    parameter_count = repair_parameter_materials(
        output_root=output_root,
        imported_objects=imported_objects,
        usd_object_map=usd_object_map,
        uv_fallback=uv_fallback,
        generated_uv_tiling=generated_uv_tiling,
        force_smart_uv=force_smart_uv,
        smart_uv_angle_limit=smart_uv_angle_limit,
        smart_uv_island_margin=smart_uv_island_margin,
        smart_uv_area_weight=smart_uv_area_weight,
        report=report,
    )
    log(f"参数型/无图片材质转换数量：{parameter_count}")

    output_root.mkdir(parents=True, exist_ok=True)
    report_path = output_root / "usd_texture_repair_report.json"
    report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    log(f"已生成纹理修复报告：{report_path}")
    return report



def json_safe_usd_value(value: Any) -> Any:
    if value is None or isinstance(value, (str, int, float, bool)):
        return value
    if hasattr(value, "pathString"):
        return str(value.pathString)
    try:
        return [json_safe_usd_value(item) for item in value]
    except TypeError:
        return str(value)


def usd_attr(prim: Any, name: str) -> Any:
    try:
        attr = prim.GetAttribute(name)
        return json_safe_usd_value(attr.Get()) if attr and attr.IsValid() else None
    except Exception:
        return None


def usd_relationship_targets(prim: Any, name: str) -> list[str]:
    try:
        rel = prim.GetRelationship(name)
        if not rel or not rel.IsValid():
            return []
        return [str(path) for path in rel.GetTargets()]
    except Exception:
        return []


def read_usd_physics_joints(usd_path: Path) -> tuple[list[dict[str, Any]], str | None]:
    """直接读取 USD Physics schema，避免只根据 Blender EMPTY 名称猜关节。"""
    try:
        from pxr import Usd, UsdPhysics
    except Exception as exc:
        return [], f"Blender Python 无法导入 pxr.Usd/UsdPhysics：{exc}"

    try:
        stage = Usd.Stage.Open(str(usd_path))
    except Exception as exc:
        return [], f"无法打开 USD Stage：{exc}"
    if not stage:
        return [], "Usd.Stage.Open 返回空 Stage"

    joints: list[dict[str, Any]] = []
    for prim in stage.Traverse():
        joint_kind: str | None = None
        cli_type: str | None = None
        try:
            if prim.IsA(UsdPhysics.RevoluteJoint):
                joint_kind, cli_type = "revolute", "r"
            elif prim.IsA(UsdPhysics.PrismaticJoint):
                joint_kind, cli_type = "prismatic", "p"
            elif prim.IsA(UsdPhysics.FixedJoint):
                joint_kind = "fixed"
            elif prim.IsA(UsdPhysics.SphericalJoint):
                joint_kind = "spherical"
            elif prim.IsA(UsdPhysics.DistanceJoint):
                joint_kind = "distance"
            elif prim.IsA(UsdPhysics.Joint):
                joint_kind = "generic"
        except Exception:
            type_name = str(prim.GetTypeName())
            type_map = {
                "PhysicsRevoluteJoint": ("revolute", "r"),
                "PhysicsPrismaticJoint": ("prismatic", "p"),
                "PhysicsFixedJoint": ("fixed", None),
                "PhysicsSphericalJoint": ("spherical", None),
                "PhysicsDistanceJoint": ("distance", None),
                "PhysicsJoint": ("generic", None),
            }
            joint_kind, cli_type = type_map.get(type_name, (None, None))

        if joint_kind is None:
            continue

        joints.append(
            {
                "index": len(joints) + 1,
                "name": prim.GetName(),
                "prim_path": str(prim.GetPath()),
                "usd_type_name": str(prim.GetTypeName()),
                "joint_type": joint_kind,
                "cli_type": cli_type,
                "axis": usd_attr(prim, "physics:axis"),
                "lower_limit": usd_attr(prim, "physics:lowerLimit"),
                "upper_limit": usd_attr(prim, "physics:upperLimit"),
                "body0": usd_relationship_targets(prim, "physics:body0"),
                "body1": usd_relationship_targets(prim, "physics:body1"),
                "local_pos0": usd_attr(prim, "physics:localPos0"),
                "local_pos1": usd_attr(prim, "physics:localPos1"),
                "local_rot0": usd_attr(prim, "physics:localRot0"),
                "local_rot1": usd_attr(prim, "physics:localRot1"),
                "joint_enabled": usd_attr(prim, "physics:jointEnabled"),
                "exclude_from_articulation": usd_attr(prim, "physics:excludeFromArticulation"),
            }
        )

    return joints, None


def blender_name_without_suffix(name: str) -> str:
    return re.sub(r"\.\d{3}$", "", name)


def usd_path_leaf(path: str) -> str:
    return path.rstrip("/").rsplit("/", 1)[-1] if path else ""


def object_candidates_for_usd_path(
    usd_path: str,
    objects: Sequence[bpy.types.Object],
    *,
    prefer_empty: bool,
) -> list[bpy.types.Object]:
    leaf = usd_path_leaf(usd_path)
    if not leaf:
        return []

    ranked: list[tuple[int, str, bpy.types.Object]] = []
    for obj in objects:
        base = blender_name_without_suffix(obj.name)
        score = 0
        if obj.name == leaf:
            score += 100
        elif obj.name.casefold() == leaf.casefold():
            score += 90
        elif base == leaf:
            score += 80
        elif base.casefold() == leaf.casefold():
            score += 70
        else:
            continue
        if prefer_empty and obj.type == "EMPTY":
            # USD Xform 与同名 Mesh 同时导入时，Blender 常把 Xform 命名为 .001。
            # 活动侧应优先选择 EMPTY/Xform，才能包含该刚体下的全部网格。
            score += 40
        if not prefer_empty and obj.type == "MESH":
            score += 5
        ranked.append((-score, obj.name.casefold(), obj))
    ranked.sort(key=lambda item: (item[0], item[1]))
    return [item[2] for item in ranked]


def meshes_under(objects: Iterable[bpy.types.Object]) -> list[str]:
    found: set[bpy.types.Object] = set()
    for obj in objects:
        if obj.type == "MESH":
            found.add(obj)
        for child in descendants(obj):
            if child.type == "MESH":
                found.add(child)
    return [obj.name for obj in sorted(found, key=lambda item: item.name.casefold())]


def enrich_usd_joints_with_blender_candidates(
    joints: list[dict[str, Any]],
    objects: Sequence[bpy.types.Object],
) -> None:
    for joint in joints:
        joint_candidates = object_candidates_for_usd_path(joint["prim_path"], objects, prefer_empty=True)
        joint["joint_object_candidates"] = [obj.name for obj in joint_candidates]

        for side in ("body0", "body1"):
            side_paths = joint.get(side) or []
            candidates: list[bpy.types.Object] = []
            seen: set[bpy.types.Object] = set()
            for path in side_paths:
                for obj in object_candidates_for_usd_path(path, objects, prefer_empty=True):
                    if obj not in seen:
                        seen.add(obj)
                        candidates.append(obj)
            joint[f"{side}_object_candidates"] = [obj.name for obj in candidates]
            joint[f"{side}_mesh_candidates"] = meshes_under(candidates)


def find_usd_joint(
    selector: str | None,
    index: int | None,
    joints: Sequence[dict[str, Any]],
) -> dict[str, Any] | None:
    if index is not None:
        if index < 1 or index > len(joints):
            fail(f"--joint-index 超出范围：{index}，可选范围 1..{len(joints)}")
        return joints[index - 1]
    if not selector:
        return None

    stripped = selector.strip()
    if stripped.isdigit():
        numeric = int(stripped)
        if 1 <= numeric <= len(joints):
            return joints[numeric - 1]

    folded = stripped.casefold()
    exact = [j for j in joints if j["name"].casefold() == folded or j["prim_path"].casefold() == folded]
    if len(exact) == 1:
        return exact[0]
    contains = [j for j in joints if folded in j["name"].casefold() or folded in j["prim_path"].casefold()]
    if len(contains) == 1:
        return contains[0]
    if not exact and not contains:
        fail(f"--joint 没有匹配 USD 关节：{selector!r}")
    matches = exact or contains
    fail(f"--joint 必须唯一，{selector!r} 匹配：{[j['prim_path'] for j in matches]}")


def print_usd_joint_list(joints: Sequence[dict[str, Any]], parse_error: str | None) -> None:
    if parse_error:
        log(f"警告：无法读取 USD Physics 关节：{parse_error}")
    if not joints:
        log("USD Physics 关节数量：0")
        return

    log(f"USD Physics 关节数量：{len(joints)}")
    for joint in joints:
        type_cli = f"--type {joint['cli_type']}" if joint.get("cli_type") else "不支持当前运动导出"
        log(
            f"关节 [{joint['index']}] name={joint['name']!r}, type={joint['joint_type']} ({type_cli}), "
            f"axis={joint.get('axis')}, lower={joint.get('lower_limit')}, upper={joint.get('upper_limit')}"
        )
        log(f"  prim={joint['prim_path']}")
        log(
            f"  body0={joint.get('body0')} -> objects={joint.get('body0_object_candidates')} "
            f"meshes={joint.get('body0_mesh_candidates')}"
        )
        log(
            f"  body1={joint.get('body1')} -> objects={joint.get('body1_object_candidates')} "
            f"meshes={joint.get('body1_mesh_candidates')}"
        )
        log(f"  joint object candidates={joint.get('joint_object_candidates')}")


def custom_properties(obj: bpy.types.Object) -> dict[str, Any]:
    result: dict[str, Any] = {}
    for key in obj.keys():
        if key == "_RNA_UI":
            continue
        value = obj.get(key)
        if isinstance(value, (str, int, float, bool)) or value is None:
            result[key] = value
        else:
            try:
                result[key] = list(value)
            except Exception:
                result[key] = str(value)
    return result


def write_scene_report(
    path: Path,
    objects: Sequence[bpy.types.Object],
    usd_joints: Sequence[dict[str, Any]],
    usd_joint_parse_error: str | None,
) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    rows = []
    for obj in sorted(objects, key=lambda item: item.name.casefold()):
        material_names = [slot.material.name if slot.material else None for slot in obj.material_slots]
        rows.append(
            {
                "name": obj.name,
                "type": obj.type,
                "data_name": getattr(obj.data, "name", None),
                "parent": obj.parent.name if obj.parent else None,
                "children": [child.name for child in obj.children],
                "world_location": [round(v, 9) for v in obj.matrix_world.translation],
                "materials": material_names,
                "custom_properties": custom_properties(obj),
                "joint_name_candidate": "joint" in obj.name.casefold(),
            }
        )

    report = {
        "blender_version": bpy.app.version_string,
        "object_count": len(objects),
        "mesh_count": sum(1 for obj in objects if obj.type == "MESH"),
        "objects": rows,
        "usd_physics_joint_count": len(usd_joints),
        "usd_physics_joint_parse_error": usd_joint_parse_error,
        "usd_physics_joints": list(usd_joints),
        "images": [
            {
                "name": image.name,
                "filepath": image.filepath,
                "source": image.source,
            }
            for image in bpy.data.images
        ],
    }
    path.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    log(f"对象报告：{path}")


def split_selectors(values: Sequence[str]) -> list[str]:
    result: list[str] = []
    for value in values:
        for part in value.split(","):
            stripped = part.strip()
            if stripped:
                result.append(stripped)
    return result


def object_search_fields(obj: bpy.types.Object) -> list[str]:
    fields = [obj.name, getattr(obj.data, "name", "") if obj.data else ""]
    for key, value in custom_properties(obj).items():
        fields.append(str(key))
        fields.append(str(value))
    return [field for field in fields if field]


def match_objects(selector: str, objects: Sequence[bpy.types.Object]) -> list[bpy.types.Object]:
    # 1. 对象名精确匹配。
    exact = [obj for obj in objects if obj.name == selector]
    if exact:
        return exact

    # 2. 忽略大小写精确匹配。
    folded = selector.casefold()
    exact_ci = [obj for obj in objects if obj.name.casefold() == folded]
    if exact_ci:
        return exact_ci

    # 3. 通配符匹配对象名、data name 和自定义属性。
    if any(char in selector for char in "*?["):
        wildcard = [
            obj for obj in objects
            if any(fnmatch.fnmatchcase(field.casefold(), folded) for field in object_search_fields(obj))
        ]
        if wildcard:
            return wildcard

    # 4. 包含匹配。允许一次选中多个明确相关部件。
    contains = [
        obj for obj in objects
        if any(folded in field.casefold() for field in object_search_fields(obj))
    ]
    if contains:
        return contains

    return []


def resolve_many(selectors: Sequence[str], objects: Sequence[bpy.types.Object], label: str) -> set[bpy.types.Object]:
    resolved: set[bpy.types.Object] = set()
    for selector in split_selectors(selectors):
        matches = match_objects(selector, objects)
        if not matches:
            nearby = [obj.name for obj in objects if selector.casefold()[:4] in obj.name.casefold()][:20]
            hint = f"；相近对象：{nearby}" if nearby else ""
            fail(f"{label} 选择器没有匹配任何对象：{selector}{hint}")
        log(f"{label} 选择器 {selector!r} 匹配：{[obj.name for obj in matches]}")
        resolved.update(matches)
    return resolved


def resolve_one(selector: str, objects: Sequence[bpy.types.Object], label: str) -> bpy.types.Object:
    matches = match_objects(selector, objects)
    if not matches:
        fail(f"{label} 没有匹配对象：{selector}")
    if len(matches) > 1:
        fail(f"{label} 必须唯一，但 {selector!r} 匹配了：{[obj.name for obj in matches]}")
    return matches[0]


def descendants(obj: bpy.types.Object) -> set[bpy.types.Object]:
    result: set[bpy.types.Object] = set()
    stack = list(obj.children)
    while stack:
        child = stack.pop()
        if child in result:
            continue
        result.add(child)
        stack.extend(child.children)
    return result


def top_level_roots(objects: Iterable[bpy.types.Object]) -> list[bpy.types.Object]:
    object_set = set(objects)
    return [obj for obj in object_set if obj.parent not in object_set]


def parse_axis(text: str) -> Vector:
    aliases = {
        "x": (1.0, 0.0, 0.0),
        "+x": (1.0, 0.0, 0.0),
        "-x": (-1.0, 0.0, 0.0),
        "y": (0.0, 1.0, 0.0),
        "+y": (0.0, 1.0, 0.0),
        "-y": (0.0, -1.0, 0.0),
        "z": (0.0, 0.0, 1.0),
        "+z": (0.0, 0.0, 1.0),
        "-z": (0.0, 0.0, -1.0),
    }
    key = text.strip().casefold()
    if key in aliases:
        vector = Vector(aliases[key])
    else:
        parts = [part.strip() for part in re.split(r"[,;\s]+", text.strip()) if part.strip()]
        if len(parts) != 3:
            fail(f"无法解析 --axis {text!r}，应为 x/y/z/-x... 或 0,0,1")
        try:
            vector = Vector(tuple(float(part) for part in parts))
        except ValueError as exc:
            fail(f"无法解析 --axis {text!r}: {exc}")
    if vector.length < 1e-12:
        fail("关节轴不能是零向量")
    return vector.normalized()


def rotation_from_to(source: Vector, target: Vector) -> Matrix:
    source = source.normalized()
    target = target.normalized()
    dot = max(-1.0, min(1.0, source.dot(target)))
    if dot > 1.0 - 1e-10:
        return Matrix.Identity(4)
    if dot < -1.0 + 1e-10:
        # 180 度时任选与 source 垂直的稳定轴。
        helper = Vector((0.0, 1.0, 0.0)) if abs(source.y) < 0.9 else Vector((0.0, 0.0, 1.0))
        axis = source.cross(helper).normalized()
        return Matrix.Rotation(math.pi, 4, axis)
    axis = source.cross(target).normalized()
    angle = math.acos(dot)
    return Matrix.Rotation(angle, 4, axis)


def apply_world_transform_to_scene(objects: Sequence[bpy.types.Object], transform: Matrix) -> None:
    for root in top_level_roots(objects):
        root.matrix_world = transform @ root.matrix_world
    bpy.context.view_layer.update()


def model_bbox_center(objects: Iterable[bpy.types.Object]) -> Vector:
    points = world_bbox_points(objects)
    if not points:
        return Vector((0.0, 0.0, 0.0))
    min_x, max_x, min_y, max_y, min_z, max_z = bbox_extents(points)
    return Vector(((min_x + max_x) * 0.5, (min_y + max_y) * 0.5, (min_z + max_z) * 0.5))


def build_manual_rotation_transform(
    rotate_x: float,
    rotate_y: float,
    rotate_z: float,
    order: str,
    pivot: Vector,
) -> Matrix:
    rotation = Euler(
        (math.radians(rotate_x), math.radians(rotate_y), math.radians(rotate_z)),
        order,
    ).to_matrix().to_4x4()
    return Matrix.Translation(pivot) @ rotation @ Matrix.Translation(-pivot)


def create_baked_mesh_copies(objects: Iterable[bpy.types.Object]) -> tuple[list[bpy.types.Object], dict[str, bpy.types.Object]]:
    """
    把当前场景中网格的最终世界坐标烘焙进临时 Mesh。
    OBJ 和 PLY 都从同一批临时网格导出，避免父子矩阵、实例或 modifier
    在两个 exporter 中计算不一致。
    """
    depsgraph = bpy.context.evaluated_depsgraph_get()
    collection = bpy.data.collections.new("__USD_EXPORT_BAKED__")
    bpy.context.scene.collection.children.link(collection)
    copies: list[bpy.types.Object] = []
    mapping: dict[str, bpy.types.Object] = {}

    for index, obj in enumerate(sorted(objects, key=lambda item: item.name.casefold())):
        evaluated = obj.evaluated_get(depsgraph)
        try:
            mesh = bpy.data.meshes.new_from_object(
                evaluated,
                preserve_all_data_layers=True,
                depsgraph=depsgraph,
            )
        except TypeError:
            mesh = bpy.data.meshes.new_from_object(evaluated, depsgraph=depsgraph)
        if mesh is None:
            fail(f"无法烘焙网格：{obj.name}")

        mesh.transform(evaluated.matrix_world)
        mesh.update()
        baked = bpy.data.objects.new(f"{obj.name}__baked_{index}", mesh)
        collection.objects.link(baked)
        baked.matrix_world = Matrix.Identity(4)

        # Blender 4.1 的 evaluated mesh/new_from_object 有时会携带修复前的旧材质槽。
        # 不能只在 baked.data.materials 为空时才复制，否则会出现：MTL 中存在
        # V10_TEX_* 和 map_Kd，但 OBJ 的面仍然 usemtl Material。
        forced_material_name = str(obj.get("v10_export_material", "") or "")
        forced_material = bpy.data.materials.get(forced_material_name) if forced_material_name else None

        if forced_material is not None:
            baked.data.materials.clear()
            baked.data.materials.append(forced_material)
            for polygon in baked.data.polygons:
                polygon.material_index = 0
            log(
                f"烘焙材质强制同步：{obj.name!r} -> {forced_material.name!r}, "
                f"faces={len(baked.data.polygons)}"
            )
        else:
            # 对非 MDL 重建对象也始终按源对象槽位顺序同步，避免 evaluated mesh
            # 的旧槽、空槽或顺序变化破坏 polygon.material_index 的含义。
            source_materials = [
                slot.material for slot in obj.material_slots if slot.material is not None
            ]
            baked.data.materials.clear()
            for material in source_materials:
                baked.data.materials.append(material)
            if source_materials:
                for polygon in baked.data.polygons:
                    if polygon.material_index >= len(source_materials):
                        polygon.material_index = 0
            else:
                for polygon in baked.data.polygons:
                    polygon.material_index = 0
            baked.data.update()

        copies.append(baked)
        mapping[obj.name] = baked

    bpy.context.view_layer.update()
    return copies, mapping


def remove_baked_mesh_copies(copies: Sequence[bpy.types.Object]) -> None:
    collections = {collection for obj in copies for collection in obj.users_collection}
    for obj in copies:
        mesh = obj.data if obj.type == "MESH" else None
        if obj.name in bpy.data.objects:
            bpy.data.objects.remove(obj, do_unlink=True)
        if mesh is not None and mesh.name in bpy.data.meshes:
            bpy.data.meshes.remove(mesh)
    for collection in collections:
        if collection.name in bpy.data.collections:
            bpy.data.collections.remove(collection)


def select_only(objects: Iterable[bpy.types.Object]) -> list[bpy.types.Object]:
    selected = [obj for obj in objects if obj.type == "MESH"]
    bpy.ops.object.select_all(action="DESELECT")
    for obj in selected:
        try:
            obj.hide_set(False)
        except Exception:
            pass
        obj.hide_viewport = False
        obj.hide_render = False
        obj.select_set(True)
    if selected:
        bpy.context.view_layer.objects.active = selected[0]
    bpy.context.view_layer.update()
    return selected


def ensure_parent(path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)


def export_obj(path: Path, objects: Iterable[bpy.types.Object], triangulate: bool) -> None:
    ensure_parent(path)
    selected = select_only(objects)
    if not selected:
        fail(f"OBJ 没有可导出的网格：{path}")

    if hasattr(bpy.ops.wm, "obj_export"):
        kwargs = operator_kwargs(
            bpy.ops.wm.obj_export,
            filepath=str(path),
            check_existing=False,
            forward_axis="NEGATIVE_Z",
            up_axis="Y",
            global_scale=1.0,
            apply_modifiers=True,
            apply_transform=False,
            export_selected_objects=True,
            export_uv=True,
            export_normals=True,
            export_colors=False,
            export_materials=True,
            export_pbr_extensions=False,
            path_mode="RELATIVE",
            export_triangulated_mesh=triangulate,
            export_curves_as_nurbs=False,
            export_object_groups=False,
            export_material_groups=True,
            export_vertex_groups=False,
            export_smooth_groups=False,
        )
        result = bpy.ops.wm.obj_export(**kwargs)
    elif hasattr(bpy.ops.export_scene, "obj"):
        kwargs = operator_kwargs(
            bpy.ops.export_scene.obj,
            filepath=str(path),
            check_existing=False,
            use_selection=True,
            use_mesh_modifiers=True,
            use_edges=True,
            use_smooth_groups=False,
            use_normals=True,
            use_uvs=True,
            use_materials=True,
            use_triangles=triangulate,
            use_blen_objects=False,
            group_by_object=False,
            group_by_material=True,
            keep_vertex_order=True,
            axis_forward="-Z",
            axis_up="Y",
            path_mode="RELATIVE",
        )
        result = bpy.ops.export_scene.obj(**kwargs)
    else:
        fail("当前 Blender 没有 OBJ 导出 operator")

    if "FINISHED" not in result or not path.exists():
        fail(f"OBJ 导出失败：{path}，operator={result}")
    log(f"已导出 OBJ：{path}")


def safe_part_filename(name: str) -> str:
    """生成可在 Windows 中使用的稳定 OBJ 文件名。"""
    value = str(name or "part").strip()
    value = re.sub(r'[<>:"/\\|?*\x00-\x1f]+', "_", value)
    value = re.sub(r"\s+", "_", value)
    value = re.sub(r"_+", "_", value).strip(" ._")
    if not value:
        value = "part"
    reserved = {
        "con", "prn", "aux", "nul",
        *(f"com{i}" for i in range(1, 10)),
        *(f"lpt{i}" for i in range(1, 10)),
    }
    if value.casefold() in reserved:
        value = f"_{value}"
    return value[:180]


def unique_part_filename(name: str, used: set[str]) -> str:
    base = safe_part_filename(name)
    candidate = base
    index = 2
    while candidate.casefold() in used:
        candidate = f"{base}_{index}"
        index += 1
    used.add(candidate.casefold())
    return candidate


def normalize_obj_identity(obj_path: Path, object_name: str) -> None:
    """确保 OBJ 只声明一个统一对象名，并引用同名 MTL。"""
    if not obj_path.exists():
        return

    mtl_name = obj_path.with_suffix(".mtl").name
    lines = obj_path.read_text(encoding="utf-8", errors="replace").splitlines()
    output: list[str] = []
    wrote_mtllib = False
    wrote_object = False

    for line in lines:
        stripped = line.lstrip()
        if stripped.startswith("mtllib "):
            if not wrote_mtllib:
                output.append(f"mtllib {mtl_name}")
                wrote_mtllib = True
            continue
        if stripped.startswith("o "):
            if not wrote_object:
                output.append(f"o {object_name}")
                wrote_object = True
            continue
        output.append(line)

    insert_at = 0
    while insert_at < len(output) and output[insert_at].startswith("#"):
        insert_at += 1
    if not wrote_mtllib:
        output.insert(insert_at, f"mtllib {mtl_name}")
        insert_at += 1
    if not wrote_object:
        output.insert(insert_at, f"o {object_name}")

    obj_path.write_text("\n".join(output) + "\n", encoding="utf-8")


def export_joined_obj(
    path: Path,
    objects: Iterable[bpy.types.Object],
    triangulate: bool,
    object_name: str,
) -> None:
    """
    复制当前烘焙网格，然后执行与 Blender Ctrl+J 等价的 object.join。

    - 最终 OBJ 只有一个对象：start 或 end；
    - 所有原材质槽会由 Blender Join 合并并重新映射 polygon.material_index；
    - OBJ 仍按材质组输出，MTL 保留所有实际使用的材质和纹理。
    """
    source_objects = sorted(
        [obj for obj in objects if obj.type == "MESH"],
        key=lambda item: item.name.casefold(),
    )
    if not source_objects:
        fail(f"OBJ 没有可合并导出的网格：{path}")

    # 避免上一次运行遗留文件造成误判。
    for stale in (path, path.with_suffix(".mtl")):
        try:
            if stale.exists():
                stale.unlink()
        except OSError:
            pass

    temp_collection = bpy.data.collections.new(f"__OBJ_JOIN_{object_name}__")
    bpy.context.scene.collection.children.link(temp_collection)
    duplicates: list[bpy.types.Object] = []
    joined: bpy.types.Object | None = None

    try:
        bpy.ops.object.select_all(action="DESELECT")
        for index, source in enumerate(source_objects):
            duplicate = source.copy()
            duplicate.data = source.data.copy()
            duplicate.name = f"{object_name}__join_source_{index}"
            duplicate.data.name = f"{object_name}__join_mesh_{index}"
            duplicate.matrix_world = source.matrix_world.copy()
            temp_collection.objects.link(duplicate)
            duplicate.hide_viewport = False
            duplicate.hide_render = False
            try:
                duplicate.hide_set(False)
            except Exception:
                pass
            duplicate.select_set(True)
            duplicates.append(duplicate)

        bpy.context.view_layer.objects.active = duplicates[0]
        bpy.ops.object.join()
        joined = bpy.context.view_layer.objects.active
        if joined is None or joined.type != "MESH":
            fail(f"Ctrl+J 合并失败：{path}")

        joined.name = object_name
        joined.data.name = f"{object_name}_mesh"
        joined.matrix_world = Matrix.Identity(4)
        bpy.context.view_layer.update()

        export_obj(path, [joined], triangulate)
        normalize_obj_identity(path, object_name)
        log(
            f"OBJ Mesh 已 Ctrl+J 合并：object={object_name!r}, "
            f"source_meshes={len(source_objects)}, materials={len(joined.data.materials)}"
        )
    finally:
        bpy.ops.object.select_all(action="DESELECT")
        # Join 后通常只剩一个对象；异常中断时则可能仍有多个副本。
        for obj in list(temp_collection.objects):
            mesh = obj.data if obj.type == "MESH" else None
            bpy.data.objects.remove(obj, do_unlink=True)
            if mesh is not None and mesh.users == 0:
                bpy.data.meshes.remove(mesh)
        if temp_collection.name in bpy.data.collections:
            bpy.data.collections.remove(temp_collection)
        bpy.context.view_layer.update()


def export_ply(path: Path, objects: Iterable[bpy.types.Object], ascii_format: bool, triangulate: bool) -> None:
    ensure_parent(path)
    selected = select_only(objects)
    if not selected:
        fail(f"PLY 没有可导出的网格：{path}")

    if hasattr(bpy.ops.wm, "ply_export"):
        kwargs = operator_kwargs(
            bpy.ops.wm.ply_export,
            filepath=str(path),
            check_existing=False,
            forward_axis="Y",
            up_axis="Z",
            global_scale=1.0,
            apply_modifiers=True,
            export_selected_objects=True,
            export_uv=True,
            export_normals=True,
            export_colors="SRGB",
            export_attributes=True,
            export_triangulated_mesh=triangulate,
            ascii_format=ascii_format,
        )
        result = bpy.ops.wm.ply_export(**kwargs)
    elif hasattr(bpy.ops.export_mesh, "ply"):
        # Blender 3.x 旧接口。旧接口通常只处理 active object；这里先临时复制并合并。
        result = export_ply_legacy_joined(path, selected, ascii_format, triangulate)
    else:
        fail("当前 Blender 没有 PLY 导出 operator")

    if "FINISHED" not in result or not path.exists():
        fail(f"PLY 导出失败：{path}，operator={result}")
    log(f"已导出 PLY：{path}")


def export_ply_legacy_joined(
    path: Path,
    selected: Sequence[bpy.types.Object],
    ascii_format: bool,
    triangulate: bool,
) -> set[str]:
    original_selection = list(bpy.context.selected_objects)
    original_active = bpy.context.view_layer.objects.active
    duplicates: list[bpy.types.Object] = []
    try:
        bpy.ops.object.select_all(action="DESELECT")
        for obj in selected:
            dup = obj.copy()
            dup.data = obj.data.copy()
            bpy.context.collection.objects.link(dup)
            dup.matrix_world = obj.matrix_world.copy()
            dup.select_set(True)
            duplicates.append(dup)
        bpy.context.view_layer.objects.active = duplicates[0]
        bpy.ops.object.convert(target="MESH")
        bpy.ops.object.join()
        joined = bpy.context.view_layer.objects.active
        kwargs = operator_kwargs(
            bpy.ops.export_mesh.ply,
            filepath=str(path),
            check_existing=False,
            use_selection=True,
            use_mesh_modifiers=True,
            use_normals=True,
            use_uv_coords=True,
            use_colors=True,
            use_ascii=ascii_format,
            use_mesh_edges=False,
            axis_forward="Y",
            axis_up="Z",
        )
        if triangulate:
            modifier = joined.modifiers.new(name="__temporary_triangulate__", type="TRIANGULATE")
            bpy.context.view_layer.objects.active = joined
        return bpy.ops.export_mesh.ply(**kwargs)
    finally:
        bpy.ops.object.select_all(action="DESELECT")
        for obj in duplicates:
            if obj.name in bpy.data.objects:
                obj.select_set(True)
        if bpy.context.selected_objects:
            bpy.ops.object.delete(use_global=False)
        bpy.ops.object.select_all(action="DESELECT")
        for obj in original_selection:
            if obj.name in bpy.data.objects:
                obj.select_set(True)
        if original_active and original_active.name in bpy.data.objects:
            bpy.context.view_layer.objects.active = original_active


def validate_obj_material_usage(obj_path: Path) -> dict[str, int]:
    """统计 OBJ 中每个 usemtl 实际对应的面数，避免只看 MTL 文件误判。"""
    if not obj_path.exists():
        return {}
    counts: dict[str, int] = {}
    current: str | None = None
    for line in obj_path.read_text(encoding="utf-8", errors="replace").splitlines():
        stripped = line.strip()
        if stripped.startswith("usemtl "):
            current = stripped.split(None, 1)[1].strip()
            counts.setdefault(current, 0)
        elif stripped.startswith("f ") and current:
            counts[current] = counts.get(current, 0) + 1
    if counts:
        summary = ", ".join(f"{name}={face_count} faces" for name, face_count in counts.items())
        log(f"OBJ 实际材质使用：{obj_path.name}: {summary}")
    else:
        log(f"警告：OBJ 中没有 usemtl/f 面统计：{obj_path}")
    return counts


def collect_material_texture_bindings(objects: Iterable[bpy.types.Object]) -> dict[str, Path]:
    bindings: dict[str, Path] = {}
    normalized_unique: dict[str, Path | None] = {}
    for obj in objects:
        forced_name = str(obj.get("v10_export_material", "") or "")
        forced_texture = str(obj.get("v10_export_texture", "") or "")
        if forced_name and forced_texture and Path(forced_texture).is_file():
            bindings[forced_name] = Path(forced_texture).resolve()
        for slot in obj.material_slots:
            material = slot.material
            texture = material_base_color_texture_path(material)
            if material is None or texture is None:
                continue
            bindings[material.name] = texture

    for name, path in bindings.items():
        key = normalize_match_name(re.sub(r"\.\d{3}$", "", name))
        if key not in normalized_unique:
            normalized_unique[key] = path
        elif normalized_unique[key] != path:
            normalized_unique[key] = None
    for key, path in normalized_unique.items():
        if path is not None:
            bindings[f"__norm__{key}"] = path
    return bindings



def material_export_profile(material: bpy.types.Material | None) -> dict[str, Any] | None:
    if material is None:
        return None
    raw = material.get("v10_material_profile")
    if isinstance(raw, str):
        try:
            profile = json.loads(raw)
            if isinstance(profile, dict):
                return profile
        except Exception:
            pass
    # 普通 Blender 材质也提供参数，用于没有自定义记录时兜底写 MTL。
    profile = blender_material_profile(material)
    return finalize_material_profile({}, profile, material.name)


def collect_material_export_profiles(objects: Iterable[bpy.types.Object]) -> dict[str, dict[str, Any]]:
    profiles: dict[str, dict[str, Any]] = {}
    normalized_unique: dict[str, dict[str, Any] | None] = {}
    for obj in objects:
        for slot in obj.material_slots:
            material = slot.material
            profile = material_export_profile(material)
            if material is None or profile is None:
                continue
            profiles[material.name] = profile
    for name, profile in profiles.items():
        key = normalize_match_name(re.sub(r"\.\d{3}$", "", name))
        if key not in normalized_unique:
            normalized_unique[key] = profile
        elif normalized_unique[key] != profile:
            normalized_unique[key] = None
    for key, profile in normalized_unique.items():
        if profile is not None:
            profiles[f"__norm__{key}"] = profile
    return profiles


def resolve_material_profile(
    material_name: str,
    profiles: dict[str, dict[str, Any]],
) -> dict[str, Any] | None:
    if material_name in profiles:
        return profiles[material_name]
    no_suffix = re.sub(r"\.\d{3}$", "", material_name)
    if no_suffix in profiles:
        return profiles[no_suffix]
    return profiles.get(f"__norm__{normalize_match_name(no_suffix)}")


def resolve_material_texture(material_name: str, bindings: dict[str, Path]) -> Path | None:
    if material_name in bindings:
        return bindings[material_name]
    no_suffix = re.sub(r"\.\d{3}$", "", material_name)
    if no_suffix in bindings:
        return bindings[no_suffix]
    return bindings.get(f"__norm__{normalize_match_name(no_suffix)}")


def texture_reference_for_mtl(texture: Path, mtl_path: Path) -> str:
    try:
        return os.path.relpath(texture, mtl_path.parent).replace("\\", "/")
    except ValueError:
        # Windows 跨盘符时无法生成 relpath，退回绝对路径。
        return str(texture.resolve()).replace("\\", "/")


def parse_mtl_map_kd_by_material(mtl_path: Path) -> dict[str, Path]:
    result: dict[str, Path] = {}
    current: str | None = None
    for line in mtl_path.read_text(encoding="utf-8", errors="replace").splitlines():
        stripped = line.strip()
        if stripped.startswith("newmtl "):
            current = stripped.split(None, 1)[1].strip()
        elif current and stripped.casefold().startswith("map_kd "):
            raw = stripped.split(None, 1)[1].strip().strip('"')
            target = Path(raw.replace("\\", "/"))
            if not target.is_absolute():
                target = mtl_path.parent / target
            result[current] = target.resolve()
    return result


def validate_obj_texture_chain(
    obj_path: Path,
    material_usage: dict[str, int],
    material_textures: dict[str, Path],
) -> None:
    expected = {
        name: resolve_material_texture(name, material_textures)
        for name, count in material_usage.items()
        if count > 0 and resolve_material_texture(name, material_textures) is not None
    }
    if not expected:
        log(f"OBJ 没有需要图片纹理校验的已用材质：{obj_path.name}")
        return
    mtl_path = obj_path.with_suffix(".mtl")
    if not mtl_path.is_file():
        fail(f"OBJ 使用图片材质但 MTL 不存在：{mtl_path}")
    mappings = parse_mtl_map_kd_by_material(mtl_path)
    errors: list[str] = []
    for material_name, expected_texture in expected.items():
        actual = mappings.get(material_name)
        if actual is None:
            # Blender 可能为重复材质追加 .001，按规范化名称再查一次。
            norm = normalize_match_name(re.sub(r"\.\d{3}$", "", material_name))
            matches = [path for name, path in mappings.items() if normalize_match_name(re.sub(r"\.\d{3}$", "", name)) == norm]
            actual = matches[0] if len(matches) == 1 else None
        if actual is None:
            errors.append(f"材质 {material_name!r} 缺少 map_Kd")
        elif not actual.is_file():
            errors.append(f"材质 {material_name!r} 的 map_Kd 不存在：{actual}")
    vt_count = sum(
        1 for line in obj_path.read_text(encoding="utf-8", errors="replace").splitlines()
        if line.lstrip().startswith("vt ")
    )
    if vt_count <= 0:
        errors.append("OBJ 没有 vt UV 坐标")
    if errors:
        fail(f"OBJ 纹理链不完整：{obj_path}\n  " + "\n  ".join(errors))
    log(f"OBJ 纹理链完整：{obj_path.name} | textured_materials={len(expected)} vt={vt_count}")



def patch_mtl_relative_paths(
    mtl_path: Path,
    texture_index: dict[str, list[Path]],
    material_textures: dict[str, Path] | None = None,
    material_profiles: dict[str, dict[str, Any]] | None = None,
) -> None:
    """修正纹理路径，并把参数型 MDL 转换成标准 OBJ/MTL 参数。"""
    if not mtl_path.exists():
        log(f"警告：没有生成 MTL：{mtl_path}")
        return
    material_textures = material_textures or {}
    material_profiles = material_profiles or {}
    original_lines = mtl_path.read_text(encoding="utf-8", errors="replace").splitlines()
    preamble: list[str] = []
    sections: list[tuple[str, list[str]]] = []
    current_name: str | None = None
    current_lines: list[str] = []
    for line in original_lines:
        stripped = line.strip()
        if stripped.startswith("newmtl "):
            if current_name is None:
                preamble.extend(current_lines)
            else:
                sections.append((current_name, current_lines))
            current_name = stripped.split(None, 1)[1].strip()
            current_lines = [line]
        else:
            current_lines.append(line)
    if current_name is None:
        preamble.extend(current_lines)
    else:
        sections.append((current_name, current_lines))

    output = list(preamble)
    changed = False
    map_prefixes = ("map_", "bump", "disp", "decal", "refl", "norm")
    profile_property_prefixes = ("ka ", "kd ", "ks ", "ke ", "ns ", "ni ", "d ", "tr ", "illum ", "pm ", "pr ")

    for material_name, section in sections:
        forced_texture = resolve_material_texture(material_name, material_textures)
        profile = resolve_material_profile(material_name, material_profiles)
        rewritten: list[str] = []

        for line in section:
            stripped = line.strip()
            lowered = stripped.casefold()
            if profile is not None and lowered.startswith(profile_property_prefixes):
                changed = True
                continue
            if forced_texture is not None and (lowered.startswith("map_kd ") or lowered.startswith("map_d ")):
                changed = True
                continue
            if not stripped or not lowered.startswith(map_prefixes):
                rewritten.append(line)
                continue
            parts = stripped.split(maxsplit=1)
            if len(parts) != 2:
                rewritten.append(line)
                continue
            keyword, raw_path = parts
            candidate = Path(raw_path.strip().strip('"').replace("\\", "/"))
            if not candidate.is_absolute() and (mtl_path.parent / candidate).exists():
                rewritten.append(line.replace("\\", "/"))
                continue
            target = choose_best_texture_path(texture_index.get(candidate.name.casefold(), []))
            if target is None:
                rewritten.append(line)
                continue
            indent = line[: len(line) - len(line.lstrip())]
            rewritten.append(f"{indent}{keyword} {texture_reference_for_mtl(target, mtl_path)}")
            changed = True

        if not rewritten or not rewritten[0].strip().startswith("newmtl "):
            rewritten.insert(0, f"newmtl {material_name}")

        if profile is not None:
            color = tuple(float(value) for value in profile.get("base_color", (0.8, 0.8, 0.8)))
            alpha = clamp_float(profile.get("alpha", 1.0))
            roughness = clamp_float(profile.get("roughness", 0.45))
            metallic = clamp_float(profile.get("metallic", 0.0))
            ior = max(1.0, min(3.0, float(profile.get("ior", 1.45))))
            transmission = clamp_float(profile.get("transmission", 0.0))
            ns = max(0.0, min(1000.0, 2.0 / max(roughness * roughness, 1e-4) - 2.0))
            illum = 4 if alpha < 0.999 or transmission > 0.05 or profile.get("is_glass") else 2
            specular = max(0.04 * (1.0 - metallic), metallic)
            parameter_lines = [
                "Ka 0.000000 0.000000 0.000000",
                f"Kd {color[0]:.6f} {color[1]:.6f} {color[2]:.6f}",
                f"Ks {specular:.6f} {specular:.6f} {specular:.6f}",
                "Ke 0.000000 0.000000 0.000000",
                f"Ns {ns:.6f}",
                f"Ni {ior:.6f}",
                f"d {alpha:.6f}",
                f"illum {illum}",
                f"Pm {metallic:.6f}",
                f"Pr {roughness:.6f}",
            ]
            rewritten[1:1] = parameter_lines
            changed = True

        if forced_texture is not None:
            texture_ref = texture_reference_for_mtl(forced_texture, mtl_path)
            insert_at = 2
            for index, line in enumerate(rewritten[1:], start=1):
                if line.strip().startswith("Kd "):
                    insert_at = index + 1
                    break
            rewritten.insert(insert_at, f"map_Kd {texture_ref}")
            alpha = clamp_float((profile or {}).get("alpha", 1.0))
            if alpha < 0.999:
                rewritten.insert(insert_at + 1, f"map_d {texture_ref}")
            changed = True
            log(
                f"MTL 强制写入材质：{material_name!r} -> {forced_texture.name} "
                f"alpha={alpha:.4f}"
            )
        elif any(line.strip().casefold().startswith("map_kd ") for line in rewritten) and not any(
            line.strip().startswith("Kd ") for line in rewritten
        ):
            rewritten.insert(1, "Kd 1.000000 1.000000 1.000000")
            changed = True
        output.extend(rewritten)

    if changed:
        mtl_path.write_text("\n".join(output) + "\n", encoding="utf-8")
        log(f"已修正 MTL 材质/纹理路径：{mtl_path}")


def world_bbox_points(objects: Iterable[bpy.types.Object]) -> list[Vector]:
    points: list[Vector] = []
    for obj in objects:
        if obj.type != "MESH":
            continue
        try:
            for corner in obj.bound_box:
                points.append(obj.matrix_world @ Vector(corner))
        except Exception:
            continue
    return points


def transformed_points(points: Sequence[Vector], transform: Matrix) -> list[Vector]:
    return [transform @ point for point in points]


def bbox_extents(points: Sequence[Vector]) -> tuple[float, float, float, float, float, float]:
    if not points:
        fail("无法计算包围盒：点集为空")
    xs = [point.x for point in points]
    ys = [point.y for point in points]
    zs = [point.z for point in points]
    return (min(xs), max(xs), min(ys), max(ys), min(zs), max(zs))


def center_of_points(points: Sequence[Vector]) -> Vector:
    if not points:
        fail("无法计算中心：点集为空")
    accum = Vector((0.0, 0.0, 0.0))
    for point in points:
        accum += point
    return accum / len(points)


def build_revolute_canonical_transform(
    static_meshes: Sequence[bpy.types.Object],
    dynamic_meshes: Sequence[bpy.types.Object],
    pivot: Vector,
    axis: Vector,
    origin_mode: str,
) -> Matrix:
    """
    为旋转关节建立统一姿态：
    1. 关节轴 -> 世界 +X；
    2. 进一步消除绕 X 的任意翻滚，使静态部分的“厚度最小方向”成为 +Z；
    3. 若动态部分位于静态部分下方，则再绕 X 翻 180°，保证盖子朝上；
    4. 最后把静态部分落到 Z=0，并按 origin_mode 决定是否居中。
    """
    static_pts_world = world_bbox_points(static_meshes)
    dynamic_pts_world = world_bbox_points(dynamic_meshes)
    if not static_pts_world or not dynamic_pts_world:
        fail("无法建立统一姿态：静态或动态网格为空")

    # 第一步：关节轴对齐到 +X，且先把 pivot 移到局部原点来分析。
    r_align = rotation_from_to(axis, Vector((1.0, 0.0, 0.0)))
    m_align_local = r_align @ Matrix.Translation(-pivot)

    static_pts = transformed_points(static_pts_world, m_align_local)
    dynamic_pts = transformed_points(dynamic_pts_world, m_align_local)

    # 第二步：消除绕 X 的任意翻滚。
    min_x, max_x, min_y, max_y, min_z, max_z = bbox_extents(static_pts)
    extent_y = max_y - min_y
    extent_z = max_z - min_z

    r_roll = Matrix.Identity(4)
    if extent_y < extent_z:
        # 让更薄的方向变成 Z，从而让底座“平放”。
        r_roll = Matrix.Rotation(math.radians(90.0), 4, 'X')
        static_pts = transformed_points(static_pts, r_roll)
        dynamic_pts = transformed_points(dynamic_pts, r_roll)

    # 第三步：保证动态部分朝上（例如盒盖朝上打开）。
    static_center = center_of_points(static_pts)
    dynamic_center = center_of_points(dynamic_pts)
    if dynamic_center.z < static_center.z:
        r_flip = Matrix.Rotation(math.radians(180.0), 4, 'X')
        r_roll = r_flip @ r_roll
        static_pts = transformed_points(static_pts, r_flip)
        dynamic_pts = transformed_points(dynamic_pts, r_flip)

    r_total = r_roll @ r_align

    # 第四步：落地与平移。
    min_x, max_x, min_y, max_y, min_z, max_z = bbox_extents(static_pts)
    if origin_mode == 'static-center':
        tx = -(min_x + max_x) * 0.5
        ty = -(min_y + max_y) * 0.5
    else:  # pivot-ground
        tx = 0.0
        ty = 0.0
    tz = -min_z

    translation = Matrix.Translation((tx, ty, tz))
    final_transform = translation @ r_total @ Matrix.Translation(-pivot)
    return final_transform


def joint_motion_matrix(
    joint_type: str,
    value: float,
    base_value: float,
    axis: Vector,
    pivot: Vector,
    angle_unit: str,
) -> Matrix:
    delta = value - base_value
    if joint_type == "r":
        angle = math.radians(delta) if angle_unit == "deg" else delta
        return (
            Matrix.Translation(pivot)
            @ Matrix.Rotation(angle, 4, axis.normalized())
            @ Matrix.Translation(-pivot)
        )
    return Matrix.Translation(axis.normalized() * delta)


def restore_matrices(base_matrices: dict[str, Matrix], roots: Sequence[bpy.types.Object]) -> None:
    for obj in roots:
        obj.matrix_world = base_matrices[obj.name].copy()
    bpy.context.view_layer.update()


def export_state(
    state_name: str,
    state_value: float,
    output_dir: Path,
    joint_type: str,
    base_value: float,
    axis: Vector,
    pivot: Vector,
    angle_unit: str,
    dynamic_roots: Sequence[bpy.types.Object],
    base_matrices: dict[str, Matrix],
    all_meshes: set[bpy.types.Object],
    dynamic_meshes: set[bpy.types.Object],
    static_meshes: set[bpy.types.Object],
    texture_index: dict[str, list[Path]],
    material_textures: dict[str, Path],
    material_profiles: dict[str, dict[str, Any]],
    part_obj_output_dir: Path | None,
    ascii_ply: bool,
    triangulate: bool,
) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    restore_matrices(base_matrices, dynamic_roots)
    movement = joint_motion_matrix(joint_type, state_value, base_value, axis, pivot, angle_unit)
    for root in dynamic_roots:
        root.matrix_world = movement @ base_matrices[root.name]
    bpy.context.view_layer.update()

    obj_path = output_dir / f"{state_name}.obj"
    whole_ply = output_dir / f"{state_name}_rotate.ply"
    dynamic_ply = output_dir / f"{state_name}_dynamic_rotate.ply"
    static_ply = output_dir / f"{state_name}_static_rotate.ply"

    baked_copies, baked_map = create_baked_mesh_copies(all_meshes)
    try:
        baked_all = set(baked_copies)
        baked_dynamic = {baked_map[obj.name] for obj in dynamic_meshes}
        baked_static = {baked_map[obj.name] for obj in static_meshes}

        # 先按 part 分别导出，便于用户只修改某个 Mesh 的 MTL 或纹理图片；
        # 然后继续生成原来的完整 PLY 和 Ctrl+J 合并 OBJ。
        if part_obj_output_dir is not None:
            export_separate_part_objs(
                state_name=state_name,
                output_dir=part_obj_output_dir,
                source_meshes=all_meshes,
                baked_map=baked_map,
                dynamic_meshes=dynamic_meshes,
                texture_index=texture_index,
                material_textures=material_textures,
                material_profiles=material_profiles,
                triangulate=triangulate,
            )

        export_ply(whole_ply, baked_all, ascii_ply, triangulate)
        export_ply(dynamic_ply, baked_dynamic, ascii_ply, triangulate)
        export_ply(static_ply, baked_static, ascii_ply, triangulate)
        export_joined_obj(obj_path, baked_all, triangulate, state_name)
        patch_mtl_relative_paths(
            obj_path.with_suffix(".mtl"),
            texture_index,
            material_textures,
            material_profiles,
        )
        material_usage = validate_obj_material_usage(obj_path)
        validate_obj_texture_chain(obj_path, material_usage, material_textures)
    finally:
        remove_baked_mesh_copies(baked_copies)



def main() -> None:
    args = parse_blender_args()
    usd_path = normalized_path(args.usd)
    images_dir = normalized_path(args.images_dir)
    output_root = normalized_path(args.output_root) if args.output_root else usd_path.parent / "gt"
    textured_obj_root = (
        normalized_path(args.textured_obj_dir)
        if args.textured_obj_dir
        else usd_path.parent / "textured_obj"
    )
    report_path = normalized_path(args.report) if args.report else output_root / "usd_scene_report.json"
    explicit_texture_map = normalized_path(args.texture_map) if args.texture_map else None
    extra_texture_roots = [normalized_path(path) for path in args.texture_search_root]

    if not usd_path.is_file():
        fail(f"USD 文件不存在：{usd_path}")
    if not images_dir.is_dir():
        fail(f"纹理目录不存在：{images_dir}")

    log(f"脚本版本：{SCRIPT_VERSION}")
    log(f"脚本文件：{Path(__file__).resolve()}")
    log(f"Blender：{bpy.app.version_string}")
    log(f"USD：{usd_path}")
    log(f"纹理目录：{images_dir}")
    log(f"输出目录：{output_root}")
    if args.no_part_objs:
        log("按部件 OBJ：已通过 --no-part-objs 关闭")
    else:
        log(f"按部件 OBJ 目录：{textured_obj_root}")
    log("OBJ/PLY 重合模式：OBJ 使用 -Z Forward/Y Up，PLY 使用 Y Forward/Z Up；按 Blender 默认导入时应重合")

    usd_joints, usd_joint_parse_error = read_usd_physics_joints(usd_path)

    clear_scene()
    imported_objects = import_usd(usd_path)
    freeze_reference_frame(imported_objects, args.source_frame)

    texture_map, texture_map_path = discover_texture_map(
        explicit_texture_map, usd_path, images_dir, output_root
    )
    texture_search_roots = unique_existing_directories([
        images_dir,
        usd_path.parent,
        *( [texture_map_path.parent] if texture_map_path else [] ),
        *extra_texture_roots,
    ])
    texture_index = build_texture_index_from_roots(texture_search_roots)

    # 第一层：Blender 已经加载的普通图片材质，优先重定向到 gt/images；找不到则保留有效原路径。
    remap_textures(images_dir, args.strict_textures, texture_index)

    # 第二层：综合已有 usd_texture_map.json、USD AssetPath、外部 MDL 图片引用、
    # Blender 已有材质和所有纹理搜索目录，必要时恢复/生成 UV 并重建标准图片材质。
    repair_mdl_textures(
        usd_path=usd_path,
        images_dir=images_dir,
        output_root=output_root,
        imported_objects=imported_objects,
        mode=args.mdl_textures,
        strict=args.strict_textures,
        uv_fallback=args.uv_fallback,
        generated_uv_tiling=args.generated_uv_tiling,
        force_smart_uv=args.force_smart_uv,
        smart_uv_angle_limit=args.smart_uv_angle_limit,
        smart_uv_island_margin=args.smart_uv_island_margin,
        smart_uv_area_weight=args.smart_uv_area_weight,
        texture_index=texture_index,
        texture_map=texture_map,
        texture_map_path=texture_map_path,
        texture_search_roots=texture_search_roots,
    )
    bpy.context.view_layer.update()
    enrich_usd_joints_with_blender_candidates(usd_joints, imported_objects)
    write_scene_report(report_path, imported_objects, usd_joints, usd_joint_parse_error)

    log(f"导入对象：{len(imported_objects)}，网格：{sum(obj.type == 'MESH' for obj in imported_objects)}")
    print_usd_joint_list(usd_joints, usd_joint_parse_error)
    for obj in sorted(imported_objects, key=lambda item: item.name.casefold()):
        log(
            f"对象 name={obj.name!r}, type={obj.type}, "
            f"parent={obj.parent.name if obj.parent else None!r}, children={len(obj.children)}"
        )

    if args.list_only:
        log("--list-only 完成；优先使用上面的关节序号执行 --joint-index N，不再需要猜 joint 类型")
        return

    selected_usd_joint = find_usd_joint(args.joint, args.joint_index, usd_joints)

    joint_obj = resolve_one(args.joint_object, imported_objects, "joint-object") if args.joint_object else None
    if joint_obj is None and selected_usd_joint:
        candidates = selected_usd_joint.get("joint_object_candidates") or []
        if candidates:
            joint_obj = resolve_one(candidates[0], imported_objects, "自动 joint-object")
            log(f"根据 USD 关节自动选择 joint-object：{joint_obj.name}")

    dynamic_selected = resolve_many(args.dynamic, imported_objects, "dynamic") if args.dynamic else set()
    if not dynamic_selected and selected_usd_joint:
        side_key = f"{args.moving_body}_object_candidates"
        candidate_names = selected_usd_joint.get(side_key) or []
        if not candidate_names:
            fail(
                f"所选 USD 关节的 {args.moving_body} 无法映射到 Blender 对象；"
                f"请查看 --list-only 中的 meshes，并显式传入 --dynamic"
            )
        # 排名第一的候选通常是与 USD Xform 对应的 EMPTY，包含整侧层级。
        dynamic_selected = {resolve_one(candidate_names[0], imported_objects, f"自动 {args.moving_body}")}
        log(
            f"根据 USD 关节自动选择活动侧 {args.moving_body}："
            f"root={candidate_names[0]!r}, meshes={selected_usd_joint.get(f'{args.moving_body}_mesh_candidates')}"
        )
    if not dynamic_selected and joint_obj:
        dynamic_selected = descendants(joint_obj)
        if not dynamic_selected:
            fail(f"joint-object {joint_obj.name!r} 没有子对象，请显式传入 --dynamic")
        log(f"未显式传 --dynamic，使用 joint-object 的全部子对象：{[obj.name for obj in dynamic_selected]}")

    dynamic_objects = set(dynamic_selected)
    if not args.no_descendants:
        for obj in list(dynamic_selected):
            dynamic_objects.update(descendants(obj))

    excluded = resolve_many(args.exclude, imported_objects, "exclude") if args.exclude else set()
    for obj in list(excluded):
        excluded.update(descendants(obj))

    all_meshes = {obj for obj in imported_objects if obj.type == "MESH" and obj not in excluded}
    dynamic_meshes = {obj for obj in dynamic_objects if obj.type == "MESH" and obj in all_meshes}
    static_meshes = all_meshes - dynamic_meshes

    if not all_meshes:
        fail("排除后没有任何网格可导出")
    if not dynamic_meshes:
        fail("活动部件中没有网格；请检查 --dynamic 对象及其层级")
    if not static_meshes:
        fail("静态部分为空；无法生成 *_static_rotate.ply")

    dynamic_roots = top_level_roots(dynamic_objects)
    if not dynamic_roots:
        fail("无法确定活动部件根对象")

    joint_type = args.type or (selected_usd_joint.get("cli_type") if selected_usd_joint else None)
    if joint_type not in {"r", "p"}:
        fail("无法确定可导出的关节类型；请显式传入 --type r 或 --type p")

    low = args.low if args.low is not None else (selected_usd_joint.get("lower_limit") if selected_usd_joint else None)
    up = args.up if args.up is not None else (selected_usd_joint.get("upper_limit") if selected_usd_joint else None)
    if low is None or up is None:
        fail("USD 关节没有完整 lower/upper limit；请显式传入 --low 和 --up")
    try:
        low = float(low)
        up = float(up)
    except (TypeError, ValueError):
        fail(f"无法解析 limit：low={low!r}, up={up!r}")

    axis_text = args.axis or (str(selected_usd_joint.get("axis")) if selected_usd_joint and selected_usd_joint.get("axis") else "x")
    axis_space = args.axis_space or ("joint-local" if selected_usd_joint and selected_usd_joint.get("axis") else "world")
    axis = parse_axis(axis_text)
    if axis_space == "joint-local":
        if not joint_obj:
            fail("关节轴来自 joint-local，但没有匹配到 joint-object；请显式传 --joint-object 或 --axis-space world")
        axis = (joint_obj.matrix_world.to_3x3() @ axis).normalized()

    if args.pivot is not None:
        pivot = Vector(args.pivot)
    elif joint_obj is not None:
        pivot = joint_obj.matrix_world.translation.copy()
    else:
        pivot = dynamic_roots[0].matrix_world.translation.copy()
        log(f"警告：未提供 joint-object/pivot，使用动态根对象 {dynamic_roots[0].name!r} 的原点作为 pivot")

    original_axis = axis.copy()

    # V9：先按 --rotate X Y Z 整体旋转，再进行关节状态导出。
    if any(abs(value) > 1e-12 for value in (args.rotate_x, args.rotate_y, args.rotate_z)):
        if args.rotate_pivot == "joint":
            manual_pivot = pivot.copy()
        elif args.rotate_pivot == "model-center":
            manual_pivot = model_bbox_center(all_meshes)
        else:
            manual_pivot = Vector((0.0, 0.0, 0.0))

        manual_transform = build_manual_rotation_transform(
            args.rotate_x,
            args.rotate_y,
            args.rotate_z,
            args.rotate_order,
            manual_pivot,
        )
        apply_world_transform_to_scene(imported_objects, manual_transform)
        pivot = manual_transform @ pivot
        axis = (manual_transform.to_3x3() @ axis).normalized()
        log(
            f"已应用手动整体旋转：X={args.rotate_x}°, Y={args.rotate_y}°, "
            f"Z={args.rotate_z}°, order={args.rotate_order}, pivot={args.rotate_pivot}"
        )

    # 只有显式传 --align-joint-axis-x 时才自动对齐；默认完全按手动 XYZ 结果导出。
    if args.align_joint_axis_x:
        align_rotation = rotation_from_to(axis, Vector((1.0, 0.0, 0.0)))
        align_transform = Matrix.Translation(pivot) @ align_rotation @ Matrix.Translation(-pivot)
        apply_world_transform_to_scene(imported_objects, align_transform)
        axis = Vector((1.0, 0.0, 0.0))
        log(f"已显式把关节轴对齐 +X：原轴={tuple(round(v, 9) for v in original_axis)}")

    # 统一姿态：V6 默认关闭；仅兼容旧参数 --canonical-pose revolute_upright。
    if (
        args.canonical_pose == "revolute_upright"
        and joint_type == "r"
        and not args.keep_original_axis
    ):
        pre_canonical_base = {obj.name: obj.matrix_world.copy() for obj in dynamic_roots}
        low_preview = joint_motion_matrix(joint_type, low, args.base_value, axis, pivot, args.angle_unit)
        restore_matrices(pre_canonical_base, dynamic_roots)
        for root in dynamic_roots:
            root.matrix_world = low_preview @ pre_canonical_base[root.name]
        bpy.context.view_layer.update()

        canonical_transform = build_revolute_canonical_transform(
            static_meshes=sorted(static_meshes, key=lambda x: x.name.casefold()),
            dynamic_meshes=sorted(dynamic_meshes, key=lambda x: x.name.casefold()),
            pivot=pivot.copy(),
            axis=axis.copy(),
            origin_mode=args.origin_mode,
        )

        restore_matrices(pre_canonical_base, dynamic_roots)
        apply_world_transform_to_scene(imported_objects, canonical_transform)
        pivot = canonical_transform @ pivot
        axis = (canonical_transform.to_3x3() @ axis).normalized()
        log(
            "已应用统一旋转姿态：关节轴 -> +X，"
            f"静态底座平放，origin_mode={args.origin_mode}"
        )
        log(f"统一前原轴={tuple(round(v, 9) for v in original_axis)}；统一后轴={tuple(round(v, 9) for v in axis)}")

    else:
        log(f"未启用自动姿态推断；当前关节轴={tuple(round(v, 9) for v in axis)}")

    # V9：所有旋转/姿态处理结束后，再按 --translate X Y Z 整体平移。
    # OBJ、完整 PLY、dynamic PLY、static PLY 都使用平移后的同一批几何。
    if any(abs(value) > 1e-12 for value in (args.translate_x, args.translate_y, args.translate_z)):
        translate_transform = Matrix.Translation((args.translate_x, args.translate_y, args.translate_z))
        apply_world_transform_to_scene(imported_objects, translate_transform)
        pivot = translate_transform @ pivot
        log(
            f"已应用最终整体移动：X={args.translate_x}, "
            f"Y={args.translate_y}, Z={args.translate_z}（Blender 场景单位）"
        )
    else:
        log("最终整体移动：X=0, Y=0, Z=0")

    # 对齐/统一姿态/整体移动后重新获取动态根的基准世界矩阵。
    base_matrices = {obj.name: obj.matrix_world.copy() for obj in dynamic_roots}

    material_textures = collect_material_texture_bindings(all_meshes)
    material_profiles = collect_material_export_profiles(all_meshes)
    log(f"可强制写入 MTL 的图片材质数量：{sum(not key.startswith('__norm__') for key in material_textures)}")
    log(f"可强制写入 MTL 的参数材质数量：{sum(not key.startswith('__norm__') for key in material_profiles)}")

    log(f"pivot={tuple(round(v, 9) for v in pivot)}")
    log(f"dynamic roots={[obj.name for obj in dynamic_roots]}")
    log(f"dynamic meshes={[obj.name for obj in sorted(dynamic_meshes, key=lambda x: x.name.casefold())]}")
    log(f"static mesh count={len(static_meshes)}")
    log(
        f"joint type={joint_type}, low={low}, up={up}, "
        f"base={args.base_value}, unit={args.angle_unit if joint_type == 'r' else 'Blender unit'}"
    )

    export_state(
        state_name="start",
        state_value=low,
        output_dir=output_root / "start",
        joint_type=joint_type,
        base_value=args.base_value,
        axis=axis,
        pivot=pivot,
        angle_unit=args.angle_unit,
        dynamic_roots=dynamic_roots,
        base_matrices=base_matrices,
        all_meshes=all_meshes,
        dynamic_meshes=dynamic_meshes,
        static_meshes=static_meshes,
        texture_index=texture_index,
        material_textures=material_textures,
        material_profiles=material_profiles,
        part_obj_output_dir=None if args.no_part_objs else textured_obj_root / "start",
        ascii_ply=args.ascii_ply,
        triangulate=args.triangulate,
    )
    export_state(
        state_name="end",
        state_value=up,
        output_dir=output_root / "end",
        joint_type=joint_type,
        base_value=args.base_value,
        axis=axis,
        pivot=pivot,
        angle_unit=args.angle_unit,
        dynamic_roots=dynamic_roots,
        base_matrices=base_matrices,
        all_meshes=all_meshes,
        dynamic_meshes=dynamic_meshes,
        static_meshes=static_meshes,
        texture_index=texture_index,
        material_textures=material_textures,
        material_profiles=material_profiles,
        part_obj_output_dir=None if args.no_part_objs else textured_obj_root / "end",
        ascii_ply=args.ascii_ply,
        triangulate=args.triangulate,
    )

    if args.save_blend:
        blend_path = output_root / "debug_export_scene.blend"
        bpy.ops.wm.save_as_mainfile(filepath=str(blend_path), check_existing=False)
        log(f"已保存调试 Blend：{blend_path}")

    log("全部导出完成")


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        log(f"失败：{exc}")
        traceback.print_exc()
        # 后台模式必须返回非 0，便于批处理判断失败。
        sys.exit(1)
