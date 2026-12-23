<a name="artmodeling-an-instance-matched-dataset-and-benchmark-for-articulated-object-perception-and-dynamics"></a>

<h1 align="center"><img src="docs/figures/wordmark.svg" width="330" alt="ArtModeling"></h1>

<h3 align="center">An Instance-Matched Dataset and Benchmark for<br>Articulated-Object Perception and Dynamics</h3>

<p align="center">
  <strong><a href="https://artmodeling-iclr.github.io/artmodeling-iclr/">Project Page</a></strong> ·
  <a href="https://artmodeling-iclr.github.io/artmodeling-iclr/#digital-assets">Online object gallery</a> ·
  <a href="#benchmark">Benchmark</a> ·
  <a href="articulated_alignment/">Articulated Alignment</a> ·
  <a href="solveradapt/">SolverAdapt</a>
</p>

ArtModeling pairs **497 physical objects across 43 categories** with their articulated digital twins from a collection of **1,500 simulation-ready USD assets**. We build each reference model from independent scans and physical measurements. This lets us evaluate geometry, joint estimates and simulated motion against the same physical object.

## Start here

| Goal | First step | Result |
| --- | --- | --- |
| Run the **[Cabinet 20 example](articulated_alignment/data/cabinet20/)** | [Download cabinet20.zip](https://artmodeling-iclr.github.io/artmodeling-iclr/assets/examples/cabinet20.zip) or use the folder included in this repository. Follow the [alignment steps](#articulated-alignment). | Register the left door at two joint angles and compare the output with the supplied reference renders. |
| Edit a joint drive in **SolverAdapt** | [Download the workbench](https://artmodeling-iclr.github.io/artmodeling-iclr/solveradapt/solveradapt-local.zip) and [sample USD models](https://artmodeling-iclr.github.io/artmodeling-iclr/solveradapt/model.zip). Follow the [local setup](#solveradapt). | Inspect the oven or drawer cabinet, preview a drive change and save it to a working copy. |

The two tools run independently. The [online gallery](https://artmodeling-iclr.github.io/artmodeling-iclr/#digital-assets) shows nine objects in the browser. Cabinet 20 is a separate alignment example. The full dataset release on Hugging Face is planned.

## One object across observations and simulation

The project page shows Cabinet 16 from its [start and end states](https://artmodeling-iclr.github.io/artmodeling-iclr/#real-world-captures) to a recorded [RGB and depth interaction](https://artmodeling-iclr.github.io/artmodeling-iclr/#interaction-sequences). The USD reference describes the same cabinet, including its moving parts and joint axes.

![A cabinet and its USD counterpart, with RGB-D observations, articulation states, part geometry, and interaction data](docs/figures/overview.png)

## Benchmark

| Evaluation | Protocol | Related material |
| --- | --- | --- |
| **Real-input accuracy** | Reconstruct geometry and estimate joints from observations of two articulation states. Compare predictions with the registered USD reference. | [Cabinet 20 reference outputs](articulated_alignment/data/cabinet20/README.md#reference-outputs) |
| **Real versus rendered inputs** | Vary the input source while keeping the object, camera pose, joint state and reference fixed. | [Part pose estimates](#part-pose-estimates) |
| **Physical consistency** | Calibrate on one recorded interaction. Evaluate the simulated joint trajectory against a second repetition under the same evaluation excitation. | [Physical fidelity experiments](https://artmodeling-iclr.github.io/artmodeling-iclr/#physical-fidelity-evaluation) |

For reconstruction and articulation estimation, the first two protocols evaluate [ArtGS](https://github.com/YuLiu-LY/ArtGS), [PARIS](https://github.com/3dlg-hcvc/PARIS), [SplArt](https://github.com/ripl/splart) and [DigitalTwinArt](https://github.com/NVlabs/DigitalTwinArt).

For a separate visual comparison, inspect [ArtModeling assets alongside Astra reconstructions](https://artmodeling-iclr.github.io/artmodeling-iclr/#asset-comparison) from 30 and 240 images.

### Part pose estimates

We also evaluate [GAPartNet](https://github.com/PKU-EPIC/GAPartNet) and [CAP-Net](https://github.com/ShaneHuangHZ/CAPNet) under the paired-input protocol. Each example below shows the real observation on the left and the corresponding rendering on the right.

![Three paired real and rendered RGB-D views with 3D part boxes predicted by GAPartNet and CAP-Net](docs/figures/part-pose.png)

## Articulated Alignment

**[Browse the Cabinet 20 files](articulated_alignment/data/cabinet20/) · [Download the example ZIP](https://artmodeling-iclr.github.io/artmodeling-iclr/assets/examples/cabinet20.zip) · [Full alignment guide](articulated_alignment/)**

This example aligns a USD cabinet to real start and end meshes. The moving part is the left door. These are the supplied reference renders for camera frame `0000`.

| Start · −90° | End · −30° |
| :---: | :---: |
| ![Cabinet 20 start render](articulated_alignment/data/cabinet20/reference/start/rgba.png) | ![Cabinet 20 end render](articulated_alignment/data/cabinet20/reference/end/rgba.png) |

**1. Install the tool.** From the repository root, run the commands below. Use Blender with USD support. If Blender is outside your PATH, copy [config.example.json](articulated_alignment/config.example.json) to `articulated_alignment/config.json` and set the executable path there.

```bash
cd articulated_alignment
python -m pip install -r requirements.txt
```

**2. Check the example.** A current clone already includes `data/cabinet20/`. If you downloaded the ZIP separately, extract it into `articulated_alignment/data/` so that `cabinet20/real/` and `cabinet20/usd/` sit together. Run these commands from `articulated_alignment/`.

```bash
python run.py --check-data --model cabinet20
python run.py
```

The check should print `cabinet20: OK`. For your own object, follow the [required input layout](articulated_alignment/README.md#required-input-data).

**3. Align the left door.** Choose `cabinet20`, click **Generate / Refresh Joint Preview** and select `RevoluteJoint_cabinet05_left`. Follow the [Cabinet 20 walkthrough](articulated_alignment/data/cabinet20/README.md#run-the-example) to fit both states. Choose **Save Refined GT**, then **Render 1 + 1**. Compare the [generated files](articulated_alignment/README.md#generated-outputs) in `data/cabinet20/sim/` with the [reference outputs](articulated_alignment/data/cabinet20/README.md#reference-outputs).

[Command-line options](articulated_alignment/README.md#optional-utilities)

## SolverAdapt

[Preview the interface](https://artmodeling-iclr.github.io/artmodeling-iclr/solveradapt/index.html) · [Download the local workbench](https://artmodeling-iclr.github.io/artmodeling-iclr/solveradapt/solveradapt-local.zip) · [Download sample USD models](https://artmodeling-iclr.github.io/artmodeling-iclr/solveradapt/model.zip)

The web preview shows the controls. To load or save a USD, run the local service on **Windows 10 or later with 64-bit Python 3.11**.

1. Extract both ZIPs. Keep the model folders intact so their relative references resolve.
2. Run `setup_solveradapt.bat` once with an internet connection. Run `run_solveradapt.bat` each time you start the editor.
3. Keep the console open and visit the local URL it prints. Open a working copy of `oven4/model_oven.usd`.
4. Select a joint, inspect the axis and limits, then change one drive parameter and compare the preview. **Saving writes directly to the selected file.** Verify the saved motion in Isaac Sim or PhysX.

[SolverAdapt guide and troubleshooting](solveradapt/) · [Interactive drawer example](https://artmodeling-iclr.github.io/artmodeling-iclr/#solveradapt)
