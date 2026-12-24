# Articulated Alignment

[ArtModeling](../) · [Input layout](#required-input-data) · [Installation](#installation) · [Launch](#launch-the-gui) · [Outputs](#generated-outputs) · [Advanced options](#optional-utilities)

Use Articulated Alignment to register a USD asset to the start and end states of a real object. The GUI saves the aligned reference and renders both states from calibrated camera poses.

## First run

**[Example files and reference renders](data/cabinet20/) · [Download the example ZIP](https://artmodeling-iclr.github.io/artmodeling-iclr/assets/examples/cabinet20.zip)**

1. Follow [Installation](#installation) to install Blender and the Python dependencies.
2. Use the example provided in `data/`. If your checkout predates this example, extract the ZIP into `articulated_alignment/data/` once.
3. Run `python run.py --check-data` in this directory. Confirm that validation reports `OK` for the example, then run `python run.py`.
4. Select the example and the main USD file in its `usd/` folder. Click **Generate / Refresh Joint Preview**. When the joint list is ready, select the revolute joint for the left door with moving body `body1`.
5. Set the Start and End angles to −90° and −30° respectively. Choose **Fast V7 Auto Align As Initial Guess** and inspect both states. Adjust the alignment as needed.
6. Choose **Save Refined GT**, then **Render 1 + 1**. Compare frame `0000` in [the generated outputs](#generated-outputs) with the [reference renders](data/cabinet20/README.md#reference-outputs).

For a new object, supply a USD bundle, six PLY meshes and two camera JSON files in the [input layout](#required-input-data). Blender uses the geometry, intrinsics and camera poses to generate RGBA and depth images. Source photographs are unnecessary. The [SolverAdapt samples](../solveradapt/) are for physics editing and contain USD assets only.

## Features

- Browse object datasets and USD assets.
- Inspect USD articulation and joint information.
- Preview static, dynamic, and whole-object geometry.
- Align USD geometry to real Start / End meshes in the GUI.
- Adjust global and joint-related parameters interactively.
- Export the aligned geometry and joint parameters for both states.
- Render Start / End RGBA and depth images using camera calibration JSON files.
- Operate without source RGB/RGBA photographs.

## Repository layout

```text
articulated_alignment/
├── README.md
├── requirements.txt
├── config.example.json
├── .gitignore
├── run.py
├── prepare_data.py
├── data/
│   └── <object_name>/                  # One folder per object, including the example
│       ├── usd/                         # Main USD and referenced assets
│       └── real/
│           ├── meshes/
│           │   ├── start_0.ply
│           │   ├── start_1.ply
│           │   ├── start_-1.ply
│           │   ├── end_0.ply
│           │   ├── end_1.ply
│           │   └── end_-1.ply
│           ├── transforms_train_start.json
│           └── transforms_train_end.json
├── src/
│   ├── gt_refine_gui.py
│   ├── gt_refine_core.py
│   ├── gt_export_core.py
│   ├── project_config.py
│   ├── validate_data.py
│   ├── camera_views.py
│   ├── blender_cam_verified.py
│   ├── usd_core_v7.py
│   ├── usd_joint_colors_v7.py
│   ├── usd_probe_selected_v7.py
│   ├── usd_finalize_v7.py
│   ├── usd_materials.py
│   ├── check_usd_assets.py
│   └── stage2_generate_gt_v7.py
└── tests/
    ├── build_fixture_blender.py
    └── smoke_portable.py
```

## Required input data

Each object has one directory under `data/`. The application requires only the USD asset bundle, six real meshes, and two camera-calibration JSON files.

### USD asset

Place the main `.usd`, `.usda`, or `.usdc` file and all referenced textures, materials, child USD files, and geometry under:

```text
data/<object_name>/usd/
```

Keep USD asset references relative so the dataset remains portable when moved to another computer.

Joint Body matching requires a name, USD path, or hierarchy match. Unrelated
Empty objects are never treated as a Body solely because of their type. Ambiguous
matches and two Bodies pointing to the same object stop with an explicit error.
On older Blender importers that merge a Body with its only Mesh child, the loader
preserves the Body frame through a temporary USD copy; the source USD is unchanged.

### Real Start / End meshes

Store the six PLY files in `real/meshes/`:

| File | Meaning |
|---|---|
| `start_0.ply` | Start-state static geometry |
| `start_1.ply` | Start-state dynamic geometry |
| `start_-1.ply` | Start-state whole geometry |
| `end_0.ply` | End-state static geometry |
| `end_1.ply` | End-state dynamic geometry |
| `end_-1.ply` | End-state whole geometry |

The suffix convention is `0 = static`, `1 = dynamic`, and `-1 = whole`.

### Camera calibration and poses

Provide one JSON file per state:

```text
real/
├── transforms_train_start.json
└── transforms_train_end.json
```

Each JSON contains a `frames` array. By default, each state contains 100 camera entries. Every entry must include a 4 × 4 OpenGL camera-to-world `transform_matrix`. The JSON must also provide camera intrinsics and image dimensions, either at the top level or in each frame:

- `w`, `h`: output image width and height.
- `fl_x` / `fx`, `fl_y` / `fy`: focal lengths in pixels; alternatively, `camera_angle_x` can be supplied.
- `cx`, `cy`: principal point in pixels; defaults to the image center if omitted.

The Start poses must correspond to the Start state, and the End poses to the End state. The frame count is configurable through `frames_per_state`.

**No `real/start/rgba/` or `real/end/rgba/` folders are needed.** No source photographs or alpha masks are loaded. Rendered images are generated by Blender and written to the output directory.

## Installation

Install Blender with USD import support. In your Python environment, run:

```bash
git clone https://github.com/artmodeling-iclr/artmodeling-iclr.git
cd artmodeling-iclr/articulated_alignment
python -m pip install -r requirements.txt
```

Create a local `config.json` by copying `config.example.json` and set the Blender executable if Blender is not on `PATH`. Do not commit machine-specific paths.

## Launch the GUI

Prepare the USD bundle, six real PLY meshes, and two camera calibration files as described under [Required input data](#required-input-data). From the `articulated_alignment/` directory, validate the inputs and then launch the GUI:

```bash
python run.py --check-data
python run.py
```

The unified GUI is the primary user interface:

1. Select the object dataset.
2. Inspect its USD asset and click **Generate / Refresh Joint Preview** to populate the joint list.
3. Select the target joint.
4. Set the joint values and run **Fast V7 Auto Align As Initial Guess** to align the Start and End meshes with the USD geometry.
5. Adjust alignment and joint parameters.
6. Click **Save Refined GT**.
7. Run **Render 1 + 1** to inspect one view per state, then use the full render button (**Render 100 + 100** at the default setting).

Users do not need to run separate scripts for each alignment stage.

## Optional utilities

The following command-line options are intended for maintainers and automation, not the normal interactive workflow:

- `python run.py --check-data`: validate USD presence, six meshes, camera poses, and intrinsics.
- `python run.py --check-assets --model <object_name>`: inspect USD asset references using Blender.
- `python run.py --preview --model <object_name>`: render `0000.png` for each state from the exported geometry. Like the GUI's Render 1 + 1 button, this updates only that frame's RGBA/depth files and preserves all other rendered frames.
- `python run.py --render --model <object_name>`: render the configured number of frames for each state.

`prepare_data.py` is an optional packaging utility. It copies a USD asset bundle, six meshes, and camera JSON files into the standard layout. It does not copy or require source photographs.

## Generated outputs

All generated artifacts for an object are stored under that object's `sim/` directory. The original `real/` and `usd/` inputs are never used as output locations.

```text
data/<object_name>/
├── usd/                                  # Original USD asset bundle
├── real/                                 # Original meshes and camera calibration
│   ├── meshes/
│   ├── transforms_train_start.json
│   └── transforms_train_end.json
└── sim/                                  # All generated results
    ├── gt/                               # Refined GT geometry and materials
    ├── gt_backups/                       # Previous GT versions, when replaced
    ├── start/
    │   └── train/
    │       ├── rgba/                     # Blender-rendered RGBA images
    │       └── depth/                    # Blender-rendered depth images
    ├── end/
    │   └── train/
    │       ├── rgba/
    │       └── depth/
    ├── transforms_train_start.json       # Canonical Start camera poses
    ├── transforms_train_end.json         # Canonical End camera poses
    ├── transforms_train.json            # Combined camera-pose file
    └── screenshots/                      # Optional GUI screenshots
```

Choose **Save Refined GT** to write the aligned geometry and joint parameters to `sim/gt/`. You can reopen the project and render from those files. The editor does not restore individual adjustment values.

The `sim/` directory is created automatically when results are saved. Blender renders directly into a temporary candidate under this object's `sim/.work/`; the application does not use the user's profile Temp directory for project work. The object directory remains the dataset root; only generated artifacts are redirected into `sim/`. No source photographs are required. Blender renders new RGBA and depth images from the refined GT geometry and the camera calibration supplied under `real/`.

Temporary USD probe, save, and rendering intermediates are created only under `sim/.work/` for the current object. Blender subprocesses receive `TEMP`, `TMP`, and `TMPDIR` pointing to that model-local work directory. Temporary files are removed after the operation succeeds or fails; only final outputs remain under `sim/`. The application does not create `manual_refine/`, `texturd_objs/`, or `textured_objs/` directories.

## Portability and release checklist

- Source-code paths are anchored to the project location rather than the shell's current working directory.
- Dataset paths should be relative to the repository or configuration file.
- USD-internal asset references should be relative.
- Blender executable paths belong in local configuration only.
- Do not commit private datasets, generated outputs, caches, or local configuration files.
- Test the GUI and Blender rendering pipeline on a second machine before publishing.

## Current release status

The [provided example](data/cabinet20/) includes all alignment inputs and a small set of reference outputs. The application writes new results to the object’s `sim/` folder and leaves the reference folder untouched.


## USD texture recovery for articulated assets

The articulated GT finalizer includes the V10.2.3 USD/MDL texture recovery implementation. It does not use the separate rigid-object `single_state_blender.py` workflow.

Texture handling is conditional:

- If USD texture references resolve and Blender materials already have the matching base-color images connected, the recovery/rebuild pass is skipped.
- If a referenced image is missing, unresolved, or not connected to the imported material, the finalizer searches the USD asset directory, the object data directory, existing texture maps, and configured search roots.
- Recovered texture images are copied into `sim/gt/images/textures/`; OBJ/MTL references are rewritten relative to the exported OBJ/MTL files.
- The finalizer validates the OBJ material assignments and texture files before completing GT export. Missing referenced textures are errors by default; `--allow-missing-textures` is an explicit opt-out.

The recovery is applied to the articulated Start/End export only. It does not change joint motion, mesh transforms, camera poses, or the GUI alignment parameters. Per-part `texturd_objs/` and `textured_objs/` exports are not used.

<a name="texture-recovery-fix-basket1-report"></a>

## Texture recovery for missing files

The USD texture recovery path now validates each candidate before selecting it.
If a USD AssetPath points to a stale authoring temporary directory, the exporter
falls back to a valid image already loaded in Blender, then (only if needed)
searches indexed texture roots by the referenced filename. A stale USD path can
no longer block an existing Blender image from being exported into the simulation
GT assets.


## Texture handling: preserve first, recover only when missing

The exporter classifies each used material slot independently:

- `base_color`: preserve the working Blender shader, its linear base color,
  roughness, metallic value, opacity and other native parameters.
- `direct_texture` / `uv_mapped_texture`: preserve connected images and their
  existing UV/Mapping nodes.
- Missing material or declared image: recover only the affected slot using the
  USD/MDL references and texture search. Unsupported constant
  materials are restored as shader parameters, without generating color images.

These types can coexist on different parts or different faces of one mesh.
Face material indices and empty slot positions are preserved during state baking.
A missing declared image remains an error instead of silently becoming a color.

During final OBJ rendering, an already valid image connected to Principled BSDF
is preserved instead of being overwritten by a flat MTL `Kd` color. MTL texture
recovery is used only when the imported OBJ material has no valid image.

All persistent exported textures and render outputs remain inside the current
model's `sim/` directory. Temporary workspaces are model-local and cleaned up.


## Native Blender scene rendering (USD material preservation)

For every articulated state, the USD finalizer now saves
`gt/<state>/<state>_scene.blend` before the baked meshes are joined for OBJ export.
The saved scene contains the state-specific baked geometry and the original
Blender material node graphs, UV layers, image textures, and material assignments.
Image assets are packed into the scene when Blender permits it.

The final camera renderer prefers this native `.blend` scene for both Start and
End. It therefore avoids OBJ/MTL material conversion for final RGBA/depth output.
OBJ/MTL files remain available as geometry interchange/debug outputs and as a
backward-compatible fallback for older datasets that do not contain native scenes.

This design supports all three cases, including mixed assets:
- Preserve valid textures already visible in Blender.
- For missing textures, run recovery first, then
  save and render the repaired native Blender scene.
- Preserve native constant-color shaders without
  converting their colors into small sRGB image textures.

After updating the material handling code, save Refined GT again before rendering
an existing alignment. Render reads the saved state scenes, so an old scene keeps
its old materials until it is regenerated. Different render engines and lighting
can still produce different pixels; preserving materials is not a guarantee of
pixel-identical Blender and Isaac Sim output.

## MDL metal materials without Blender nodes

An asset can bind a valid MDL material even when Blender imports
an empty, non-node material. The recovery reads named MDL texture inputs and
literal defaults, with USD shader inputs overriding those defaults.

- Base-color images feed Base Color in sRGB.
- Packed ORM images use Non-Color data: R is occlusion, G is roughness and B is
  metallic. Roughness/metallic map influences are retained.
- Normal images use Non-Color data through a Normal Map node.
- MDL color tint and UV scale/rotation/translation are retained in the recovered
  graph. ORM/normal-only materials keep a constant base color.

An ORM, normal, roughness or metallic map is never substituted for an albedo map.
This follows the [OmniPBR parameter roles](https://docs.omniverse.nvidia.com/materials-and-rendering/latest/templates/OmniPBR.html).
Working native Blender materials continue to be preserved per slot.
