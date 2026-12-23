<a name="artmodeling-an-instance-matched-dataset-and-benchmark-for-articulated-object-perception-and-dynamics"></a>

<h1 align="center"><img src="docs/figures/wordmark.svg" width="330" alt="ArtModeling"></h1>

<h3 align="center">An Instance-Matched Dataset and Benchmark for<br>Articulated-Object Perception and Dynamics</h3>

<p align="center">
  <strong><a href="https://artmodeling-iclr.github.io/artmodeling-iclr/">Project Page</a></strong> ·
  <a href="https://artmodeling-iclr.github.io/artmodeling-iclr/#digital-assets">Online object gallery</a> ·
  <a href="#benchmark">Benchmark</a> ·
  <a href="https://artmodeling-iclr.github.io/artmodeling-iclr/#asset-comparison">Asset comparison</a> ·
  <a href="articulated_alignment/">Articulated Alignment</a> ·
  <a href="solveradapt/">SolverAdapt</a>
</p>

ArtModeling pairs **497 physical objects across 43 categories** with their articulated digital twins from a collection of **1,500 simulation-ready USD assets**. We build each reference model from independent scans and physical measurements. This lets us evaluate geometry, joint estimates and simulated motion against the same physical object.

## Start here

| Goal | First step | Result |
| --- | --- | --- |
| Run the **[alignment example](articulated_alignment/data/cabinet20/)** | [Download the example ZIP](https://artmodeling-iclr.github.io/artmodeling-iclr/assets/examples/cabinet20.zip) or use the folder included in this repository. Follow the [alignment steps](#articulated-alignment). | Align a moving part in two states and compare the results with the reference renders. |
| Edit a joint drive in **SolverAdapt** | [Download the workbench](https://artmodeling-iclr.github.io/artmodeling-iclr/solveradapt/solveradapt-local.zip) and [sample USD models](https://artmodeling-iclr.github.io/artmodeling-iclr/solveradapt/model.zip). Follow the [local setup](#solveradapt). | Inspect the oven or drawer cabinet, preview a drive change and save it to a working copy. |

## One object across observations and simulation

Explore the cabinet’s [start and end states](https://artmodeling-iclr.github.io/artmodeling-iclr/#real-world-captures) and a recorded [RGB and depth interaction](https://artmodeling-iclr.github.io/artmodeling-iclr/#interaction-sequences). The USD reference describes the same cabinet, including its moving parts and joint axes.

![A cabinet and its USD counterpart, with RGB-D observations, articulation states, part geometry, and interaction data](docs/figures/overview.png)

## Benchmark

| Evaluation | Protocol | Related material |
| --- | --- | --- |
| **Real-input accuracy** | Reconstruct geometry and estimate joints from observations of two articulation states. Compare predictions with the registered USD reference. | [Alignment example outputs](articulated_alignment/data/cabinet20/README.md#reference-outputs) |
| **Real versus rendered inputs** | Vary the input source while keeping the object, camera pose, joint state and reference fixed. | [Part pose estimates](#part-pose-estimates) |
| **Physical consistency** | Calibrate on one recorded interaction. Evaluate the simulated joint trajectory against a second repetition under the same evaluation excitation. | [Physical fidelity experiments](https://artmodeling-iclr.github.io/artmodeling-iclr/#physical-fidelity-evaluation) |

For reconstruction and articulation estimation, the first two protocols evaluate [ArtGS](https://github.com/YuLiu-LY/ArtGS), [PARIS](https://github.com/3dlg-hcvc/PARIS), [SplArt](https://github.com/ripl/splart) and [DigitalTwinArt](https://github.com/NVlabs/DigitalTwinArt).

### Part pose estimates

We also evaluate [GAPartNet](https://github.com/PKU-EPIC/GAPartNet) and [CAP-Net](https://github.com/ShaneHuangHZ/CAPNet) under the paired-input protocol. Each example below shows the real observation on the left and the corresponding rendering on the right.

![Three paired real and rendered RGB-D views with 3D part boxes predicted by GAPartNet and CAP-Net](docs/figures/part-pose.png)

## Articulated Alignment

**[Browse the example files](articulated_alignment/data/cabinet20/) · [Download the example ZIP](https://artmodeling-iclr.github.io/artmodeling-iclr/assets/examples/cabinet20.zip) · [Full alignment guide](articulated_alignment/)**

We provide an example with a textured USD asset, measured meshes and calibrated cameras. The reference renders below show the two articulation states at camera frame `0000`.

| Start · −90° | End · −30° |
| :---: | :---: |
| ![Start state reference render](articulated_alignment/data/cabinet20/reference/start/rgba.png) | ![End state reference render](articulated_alignment/data/cabinet20/reference/end/rgba.png) |

**1. Install the tool.** From the repository root, run the commands below. Use Blender with USD support. If Blender is outside your PATH, copy [config.example.json](articulated_alignment/config.example.json) to `articulated_alignment/config.json` and set the executable path there.

```bash
cd articulated_alignment
python -m pip install -r requirements.txt
```

**2. Check the example.** A fresh clone includes the example in `articulated_alignment/data/`. If you downloaded it separately, extract the ZIP into that directory and keep the folder structure intact. From `articulated_alignment/`, validate the inputs and start the tool.

```bash
python run.py --check-data
python run.py
```

Confirm that the data check reports `OK` for the example. For your own object, follow the [required input layout](articulated_alignment/README.md#required-input-data).

**3. Align and render.** Select the included example and click **Generate / Refresh Joint Preview**. Select the revolute joint for the left door. Follow the [example walkthrough](articulated_alignment/data/cabinet20/README.md#run-the-example) to fit both states. Choose **Save Refined GT**, then **Render 1 + 1**. Compare the [generated files](articulated_alignment/README.md#generated-outputs) in the object’s `sim/` folder with the [reference outputs](articulated_alignment/data/cabinet20/README.md#reference-outputs).

[Command-line options](articulated_alignment/README.md#optional-utilities)

## SolverAdapt

[Preview the interface](https://artmodeling-iclr.github.io/artmodeling-iclr/solveradapt/index.html) · [Download the local workbench](https://artmodeling-iclr.github.io/artmodeling-iclr/solveradapt/solveradapt-local.zip) · [Download sample USD models](https://artmodeling-iclr.github.io/artmodeling-iclr/solveradapt/model.zip)

The web preview shows the controls. To load or save a USD, run the local service on **Windows 10 or later with 64-bit Python 3.11**.

1. Extract both ZIPs. Keep the model folders intact so their relative references resolve.
2. Run `setup_solveradapt.bat` once with an internet connection. Run `run_solveradapt.bat` each time you start the editor.
3. Keep the console open and visit the local URL it prints. In a working copy of the oven folder, open the top-level USD file.
4. Select a joint, inspect the axis and limits, then change one drive parameter and compare the preview. **Saving writes directly to the selected file.** Verify the saved motion in Isaac Sim or PhysX.

[SolverAdapt guide and troubleshooting](solveradapt/) · [Interactive drawer example](https://artmodeling-iclr.github.io/artmodeling-iclr/#solveradapt)
