"""All relative paths are anchored at the configuration file, never at cwd."""
from pathlib import Path
import json
import os
import shutil

PROJECT_ROOT = Path(__file__).resolve().parent.parent
CONFIG = {"data_root": "data", "blender": "blender", "frames_per_state": 100, "render_engine": "eevee"}
CONFIG_DIR = PROJECT_ROOT


def configure(path=None, *, data_root=None, blender=None):
    global CONFIG, CONFIG_DIR
    location = Path(path).expanduser().resolve() if path else PROJECT_ROOT/'config.json'
    CONFIG_DIR = location.parent if location.is_file() else PROJECT_ROOT
    CONFIG = {"data_root": "data", "blender": "blender", "frames_per_state": 100, "render_engine": "eevee"}
    if location.is_file():
        CONFIG.update(json.loads(location.read_text(encoding='utf-8-sig')))
    elif path:
        raise FileNotFoundError(location)
    if data_root is not None:
        CONFIG['data_root'] = str(Path(data_root).expanduser().resolve())
    if blender is not None:
        CONFIG['blender'] = str(blender)
    if int(CONFIG['frames_per_state']) <= 0 or CONFIG['render_engine'] not in ('eevee', 'cycles'):
        raise ValueError('Invalid frames_per_state or render_engine')
    return CONFIG


def relative_path(raw):
    path = Path(raw).expanduser()
    return (CONFIG_DIR/path).resolve() if not path.is_absolute() else path.resolve()


def data_root():
    return relative_path(CONFIG['data_root'])


def find_blender(raw=None):
    command = str(raw or os.environ.get('BLENDER_EXE') or CONFIG['blender'])
    found = shutil.which(command)
    if found:
        return Path(found).resolve()
    candidate = relative_path(command)
    if candidate.is_file():
        return candidate
    raise FileNotFoundError('Blender not found. Set "blender" in config.json, BLENDER_EXE, or --blender.')
