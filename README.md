<a name="artmodeling-an-instance-matched-dataset-and-benchmark-for-articulated-object-perception-and-dynamics"></a>

<h1 align="center"><img src="docs/figures/wordmark.svg" width="330" alt="ArtModeling"></h1>

<h3 align="center">An Instance-Matched Dataset and Benchmark for<br>Articulated-Object Perception and Dynamics</h3>

<p align="center">
  <strong><a href="https://artmodeling-iclr.github.io/artmodeling-iclr/">Project Page</a></strong> ·
  <a href="https://artmodeling-iclr.github.io/artmodeling-iclr/#digital-assets">Dataset Showcase</a> ·
  <a href="#benchmark">Benchmark</a> ·
  <a href="articulated_alignment/">Alignment code</a> ·
  <a href="solveradapt/">SolverAdapt</a>
</p>

ArtModeling pairs **497 physical objects across 43 categories** with their articulated digital twins from a collection of **1,500 simulation-ready USD assets**. We build each reference model from independent scans and physical measurements. This lets us evaluate geometry, joint estimates and simulated motion against the same physical object.

## Start here

| Goal | First step | Result |
| --- | --- | --- |
| Explore an object | Open the [showcase](https://artmodeling-iclr.github.io/artmodeling-iclr/#digital-assets) and select a model. | Inspect real captures, motion, the USD asset and estimated physical properties. |
| Prepare a geometric reference | Use [Articulated Alignment](#articulated-alignment) with your USD, meshes and camera calibration. | Export aligned geometry, joint parameters and paired RGBA and depth renders. |
| Test a joint drive | Run [SolverAdapt](#solveradapt) on a copy of a sample USD. | Preview motion and save reviewed physics edits to the selected file. |

The tools run independently. **SolverAdapt includes sample USD models.** Alignment also needs matching real meshes and calibration files. The full dataset release on Hugging Face is planned.

## One object across observations and simulation

Follow the cabinet from its [start and end states](https://artmodeling-iclr.github.io/artmodeling-iclr/#real-world-captures) to a recorded [RGB and depth interaction](https://artmodeling-iclr.github.io/artmodeling-iclr/#interaction-sequences). The USD reference describes the same cabinet, including its moving parts and joint axes.

![A cabinet and its USD counterpart, with RGB-D observations, articulation states, part geometry, and interaction data](docs/figures/overview.png)

## Benchmark

| Evaluation | Protocol | Examples |
| --- | --- | --- |
| **Real-input accuracy** | Reconstruct geometry and estimate joints from observations of two articulation states. Compare predictions with the registered USD reference. | [Reference alignment](#articulated-alignment) |
| **Real versus rendered inputs** | Vary the input source while keeping the object, camera pose, joint state and reference fixed. | [Part pose estimates](#part-pose-estimates) |
| **Physical consistency** | Calibrate on one recorded interaction. Evaluate the simulated joint trajectory against a second repetition under the same evaluation excitation. | [Physical fidelity experiments](https://artmodeling-iclr.github.io/artmodeling-iclr/#physical-fidelity-evaluation) |

For reconstruction and articulation estimation, the first two protocols evaluate [ArtGS](https://github.com/YuLiu-LY/ArtGS), [PARIS](https://github.com/3dlg-hcvc/PARIS), [SplArt](https://github.com/ripl/splart) and [DigitalTwinArt](https://github.com/NVlabs/DigitalTwinArt).

For a separate visual comparison, inspect [ArtModeling assets alongside Astra reconstructions](https://artmodeling-iclr.github.io/artmodeling-iclr/#asset-comparison) from 30 and 240 images.

### Part pose estimates

We also evaluate [GAPartNet](https://github.com/PKU-EPIC/GAPartNet) and [CAP-Net](https://github.com/ShaneHuangHZ/CAPNet) under the paired-input protocol. Each example below shows the real observation on the left and the corresponding rendering on the right.

![Three paired real and rendered RGB-D views with 3D part boxes predicted by GAPartNet and CAP-Net](docs/figures/part-pose.png)

## Articulated Alignment

Use this tool to prepare the registered reference for real-input accuracy. Install Blender with USD support and make the Blender executable available on your PATH, or copy [config.example.json](articulated_alignment/config.example.json) to `articulated_alignment/config.json` and set the path there.

**1. Install the Python dependencies** from the repository root.

```bash
cd articulated_alignment
python -m pip install -r requirements.txt
```

**2. Prepare one object** under `data/<object_name>/`. Follow the [input layout](articulated_alignment/README.md#required-input-data) for the USD bundle, six PLY meshes and two camera JSON files. The tool does not require source photographs.

**3. Validate the inputs and open the GUI** from the same directory.

```bash
python run.py --check-data
python run.py
```

**4. Align and export.** Select the object and joint, fit the start and end meshes, then choose **Save Refined GT**. Use **Render 1 + 1** to check one view per state before rendering the full set. Find the [outputs](articulated_alignment/README.md#generated-outputs) under `data/<object_name>/sim/`.

[Full alignment guide](articulated_alignment/) · [Command-line options](articulated_alignment/README.md#optional-utilities)

## SolverAdapt

[Preview the interface](https://artmodeling-iclr.github.io/artmodeling-iclr/solveradapt/index.html) · [Download the local workbench](https://artmodeling-iclr.github.io/artmodeling-iclr/solveradapt/solveradapt-local.zip) · [Download sample USD models](https://artmodeling-iclr.github.io/artmodeling-iclr/solveradapt/model.zip)

The web preview shows the controls. To load or save a USD, run the local service on **Windows 10 or later with 64-bit Python 3.11**.

1. Extract both ZIPs. Keep the model folders intact so their relative references resolve.
2. Run `setup_solveradapt.bat` once with an internet connection. Run `run_solveradapt.bat` each time you start the editor.
3. Keep the console open and visit the local URL it prints. Open a working copy of `oven4/model_oven.usd`.
4. Select a joint, inspect the axis and limits, then change one drive parameter and compare the preview. **Saving writes directly to the selected file.** Verify the saved motion in Isaac Sim or PhysX.

[SolverAdapt guide and troubleshooting](solveradapt/) · [Interactive drawer example](https://artmodeling-iclr.github.io/artmodeling-iclr/#solveradapt)
