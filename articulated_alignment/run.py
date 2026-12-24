"""Portable entry point: GUI, data check, or saved-GT rendering."""
import argparse
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent/'src'))
import project_config as config


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path)
    parser.add_argument('--data-root', type=Path)
    parser.add_argument('--blender')
    parser.add_argument('--check-data', action='store_true')
    parser.add_argument('--check-assets', action='store_true', help='Use Blender to check local USD references and textures')
    parser.add_argument('--model', help='Model directory name under data_root')
    parser.add_argument('--render', action='store_true', help='Render already saved GT without opening the GUI')
    parser.add_argument('--preview', action='store_true', help='Render the first frame of both saved states')
    args = parser.parse_args()
    config.configure(args.config, data_root=args.data_root, blender=args.blender)
    if args.check_data:
        from validate_data import check_root
        return 0 if check_root(config.data_root(), args.model, config.CONFIG['frames_per_state']) else 1
    if args.check_assets:
        import subprocess
        import gt_refine_core as core
        models=[m for m in core.scan_models() if not args.model or m.name==args.model]
        if not models:
            parser.error('No model found; prepare mesh files and main USD first')
        for model in models:
            for usd in model.usd_paths:
                subprocess.run([str(config.find_blender()),'--background','--factory-startup','--python-exit-code','1',
                    '--python',str(config.PROJECT_ROOT/'src/check_usd_assets.py'),'--',str(usd)],check=True)
        return 0
    if args.render or args.preview:
        if not args.model:
            parser.error('--render / --preview requires --model')
        import gt_refine_core as core
        import gt_export_core as exporter
        model = next((m for m in core.scan_models() if m.name == args.model), None)
        if model is None:
            parser.error('Model not found; run --check-data first')
        alignment = exporter.saved_alignment(model)
        if alignment is None:
            parser.error('No exported GT found. Align and save in the GUI first.')
        exporter.render_refined_gt(model, alignment=alignment, frames=1 if args.preview else config.CONFIG['frames_per_state'], log_cb=print)
        return 0
    from gt_refine_gui import main as gui
    return gui()


if __name__ == '__main__':
    raise SystemExit(main())
