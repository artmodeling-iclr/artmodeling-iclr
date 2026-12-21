"""Package one articulated-object dataset without requiring source photographs."""
import argparse
import json
from pathlib import Path
import shutil
import sys

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "src"))
from validate_data import check_model


def prepare(args):
    destination = (args.output_root / args.name).resolve()
    if Path(args.name).name != args.name or args.name in (".", ".."):
        raise ValueError("name must be a single folder name")
    if destination.exists():
        raise FileExistsError(f"Destination already exists: {destination}")
    args.output_root.mkdir(parents=True, exist_ok=True)
    usd_dir = args.usd_dir.resolve()
    main = Path(args.main_usd)
    if main.is_absolute() or ".." in main.parts or not (usd_dir / main).is_file():
        raise ValueError("main-usd must be relative to usd-dir and exist")
    if len(main.parts) != 1:
        raise ValueError("Place the main USD directly inside usd-dir; resources may be in subdirectories")
    if destination.is_relative_to(usd_dir):
        raise ValueError("Output must not be inside the source USD directory")

    # Build directly inside the final object folder. If validation fails, remove
    # that incomplete object folder; never stage dataset contents beside it.
    destination.mkdir(parents=True)
    try:
        shutil.copytree(usd_dir, destination / "usd")
        real_dir = destination / "real"
        meshes = real_dir / "meshes"
        meshes.mkdir(parents=True)
        for state in ("start", "end"):
            for suffix in ("0", "1", "-1"):
                filename = f"{state}_{suffix}.ply"
                shutil.copy2(args.mesh_dir / filename, meshes / filename)
            original = json.loads(
                (args.poses / f"transforms_train_{state}.json").read_text(encoding="utf-8-sig")
            )
            if len(original.get("frames", [])) != args.frames:
                raise ValueError(f"{state}: expected exactly {args.frames} camera poses")
            (real_dir / f"transforms_train_{state}.json").write_text(
                json.dumps(original, ensure_ascii=False, indent=2), encoding="utf-8"
            )
        errors = check_model(destination, args.frames)
        if errors:
            raise ValueError("\\n".join(errors))
    except Exception:
        shutil.rmtree(destination, ignore_errors=True)
        raise
    print(f"Prepared: {destination}")
    print("Source photographs are not required. USD asset references must be portable.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--name", required=True)
    parser.add_argument("--mesh-dir", required=True, type=Path)
    parser.add_argument("--poses", required=True, type=Path,
                        help="Directory containing transforms_train_start.json and transforms_train_end.json")
    parser.add_argument("--usd-dir", required=True, type=Path,
                        help="A dedicated USD asset directory including all referenced resources")
    parser.add_argument("--main-usd", required=True)
    parser.add_argument("--output-root", default=ROOT / "data", type=Path)
    parser.add_argument("--frames", type=int, default=100)
    prepare(parser.parse_args())
