# ArtModeling

ArtModeling connects real-world observations of articulated objects with their digital assets. This repository hosts the [project website](https://artmodeling-iclr.github.io/artmodeling-iclr/) and research code for articulated alignment.

**[Project Page](https://artmodeling-iclr.github.io/artmodeling-iclr/)**

## Articulated alignment

The [`articulated_alignment/`](articulated_alignment/) directory contains a GUI-based workflow for aligning an articulated USD asset to real start- and end-state geometry. It supports inspecting joints, refining geometry alignment, saving the resulting ground-truth asset, and rendering calibrated RGBA and depth views.

### Installation

Use a Python environment with the dependencies in [`articulated_alignment/requirements.txt`](articulated_alignment/requirements.txt) and install Blender with USD import support:

```bash
git clone https://github.com/artmodeling-iclr/artmodeling-iclr.git
cd artmodeling-iclr/articulated_alignment
python -m pip install -r requirements.txt
```

Copy `config.example.json` to `config.json` and set the Blender executable if it is not on `PATH`. The local configuration is ignored by Git.

### Quick start

Place each object's USD bundle, six real meshes, and start/end camera calibration files under `data/<object_name>/`. The [alignment guide](articulated_alignment/README.md) describes the required layout and file formats. Then run:

```bash
python run.py --check-data
python run.py
```

The GUI lets you select an object, inspect its joints, align the USD asset to the real geometry, and save and render refined output. Source photographs are not required by this alignment workflow. The repository does not bundle an object dataset; provide your own compatible input files before running the GUI.

## Repository structure

| Path | Contents |
| --- | --- |
| [`articulated_alignment/`](articulated_alignment/) | Articulated alignment code and documentation |
| [`solveradapt/`](solveradapt/) | SolverAdapt resources |
| [`assets/`](assets/) | Project website media |
| [`index.html`](index.html) | Project website entry point |
