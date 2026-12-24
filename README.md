<a name="artmodeling-an-instance-matched-dataset-and-benchmark-for-articulated-object-perception-and-dynamics"></a>

<h1 align="center"><img src="docs/figures/wordmark.svg" width="330" alt="ArtModeling"></h1>

<h3 align="center">An Instance-Matched Dataset and Benchmark for<br>Articulated-Object Perception and Dynamics</h3>

<p align="center">
  <strong><a href="https://artmodeling-iclr.github.io/artmodeling-iclr/">Project Page</a></strong> ·
  <a href="https://artmodeling-iclr.github.io/artmodeling-iclr/#digital-assets">Online object gallery</a> ·
  <a href="#benchmark">Benchmark</a> ·
  <a href="https://artmodeling-iclr.github.io/artmodeling-iclr/#asset-comparison">Asset comparison</a> ·
  <a href="#articulated-alignment">Articulated Alignment</a> ·
  <a href="#solveradapt">SolverAdapt</a>
</p>

ArtModeling pairs **497 physical objects across 43 categories** with their digital twins from a collection of **1,500 simulation-ready USD assets**. Each pair lets us evaluate reconstructed geometry, estimated joints and simulated motion against measurements of the same physical object.

<a name="one-object-across-observations-and-simulation"></a>

## Dataset overview

The figure pairs real RGB-D observations with an articulated USD model. It illustrates two joint states, the geometry of each part and the motion captured during an interaction.

![Real observations and their simulated counterparts, including RGB-D views, joint states, part geometry and motion](docs/figures/overview.png)

<a name="start-here"></a>

## Benchmark

We first evaluate reconstruction and joint estimation on real observations, then repeat the evaluation with matched renderings. A third test compares simulated motion with a recorded interaction.

### 1. Real-input accuracy

All four methods take only real observations as input. Use the same views of both joint states across methods and convert the images and camera poses to each method’s input format.

| Input at both states | Reconstruction methods |
| --- | --- |
| RGB-D | [ArtGS](https://github.com/YuLiu-LY/ArtGS) · [SplArt](https://github.com/ripl/splart) · [DigitalTwinArt](https://github.com/NVlabs/DigitalTwinArt) |
| RGB | [PARIS](https://github.com/3dlg-hcvc/PARIS) |

Use [Articulated Alignment](#articulated-alignment) to register the USD reference to the measured geometry for scoring. Evaluate the shape of the static part, moving part and whole object, along with the joint axis and the amount of rotation or translation.

### 2. Real versus rendered inputs

Keep the object, camera poses, image resolution, joint states and evaluation reference fixed. Replace the real observations with renderings of the aligned USD model.

#### Articulated Alignment

We provide an example with a textured USD model, measured meshes and camera calibration. Align the model to both states and render color and depth images from the original viewpoints. The first view of each state is shown below.

**[Browse the example files](articulated_alignment/data/cabinet20/) · [Download the example ZIP](https://artmodeling-iclr.github.io/artmodeling-iclr/assets/examples/cabinet20.zip) · [Full alignment guide](articulated_alignment/)**

| Start · −90° | End · −30° |
| :---: | :---: |
| ![Start state reference render](articulated_alignment/data/cabinet20/reference/start/rgba.png) | ![End state reference render](articulated_alignment/data/cabinet20/reference/end/rgba.png) |

<details>
<summary><strong>Run the example and render both states</strong></summary>

**1. Install the tool.** Use Blender with USD support. Run these commands from the repository root.

```bash
cd articulated_alignment
python -m pip install -r requirements.txt
```

If Blender is outside your PATH, copy [config.example.json](articulated_alignment/config.example.json) to `articulated_alignment/config.json` and set the executable path there.

**2. Check the inputs.** The repository includes the example in `articulated_alignment/data/`. If you downloaded the ZIP separately, extract it into that directory and preserve the [input layout](articulated_alignment/README.md#required-input-data). Run the data check from `articulated_alignment/` and launch the GUI once it reports `OK`.

```bash
python run.py --check-data
python run.py
```

**3. Align both states.** Select the example and its main USD file. Click **Generate / Refresh Joint Preview** and select the left door’s revolute joint. Follow the [example walkthrough](articulated_alignment/data/cabinet20/README.md#run-the-example) to fit both states, then choose **Save Refined GT**.

**4. Verify and render.** Choose **Render 1 + 1** to check the first view of each state against the [reference outputs](articulated_alignment/data/cabinet20/README.md#reference-outputs) shown above. With the default settings, choose **Render 100 + 100** to generate all views. The tool saves [RGBA images, depth maps and camera poses](articulated_alignment/README.md#generated-outputs) in `sim/`.

[Command-line options](articulated_alignment/README.md#optional-utilities)

</details>

**Repeat the reconstruction.** Use the RGB channels of the renders for PARIS and include the depth maps for ArtGS, SplArt and DigitalTwinArt. Run each method again and compare its geometry and joint errors with those from the real captures.

<a name="part-pose-estimates"></a>

#### Part pose estimation

The [GAPartNet](https://github.com/PKU-EPIC/GAPartNet) and [CAP-Net](https://github.com/ShaneHuangHZ/CAPNet) examples use the same three objects as Figure 4 of the paper. The downloaded views may differ from those in the figure. Within each pair, the real capture and rendering share the same viewpoint and joint state.

**[Browse the paired examples](paired-part-pose-comparison/) · [Download all three pairs](https://artmodeling-iclr.github.io/artmodeling-iclr/assets/examples/paired-part-pose-comparison.zip) · [Data formats](paired-part-pose-comparison/README.md#data-formats)**

![Three paired real and rendered RGB-D views with 3D part boxes predicted by GAPartNet and CAP-Net](docs/figures/part-pose.png)

*Figure 4. Predicted 3D part boxes on real captures (left) and renderings (right).*

### 3. Physical consistency

**Video-based calibration and evaluation (Section 4.4).** We use [VideoArtGS](https://github.com/YuLiu-LY/VideoArtGS) to extract joint trajectories from two repetitions of an interaction. We fit friction, stiffness and damping on the first repetition. We then apply the same independently determined force or torque sequence to each parameter configuration and compare the simulated motion with the second repetition.

**Motion capture and load tests (Section 4.5).** We check the VideoArtGS trajectories against independent measurements from a 90 Hz optical–inertial motion capture system. In the [load tests](https://artmodeling-iclr.github.io/artmodeling-iclr/#physical-fidelity-evaluation), we compare simulated and measured motion as we vary the suspended mass, added load or direction of pull. We keep one set of physical parameters per object across all trials.

## SolverAdapt

Use SolverAdapt to adjust an asset’s physical properties and joint drives for a target simulator. The web preview shows the controls. The local workbench lets you open, edit and save USD files.

[Preview the interface](https://artmodeling-iclr.github.io/artmodeling-iclr/solveradapt/index.html) · [Download the local workbench](https://artmodeling-iclr.github.io/artmodeling-iclr/solveradapt/solveradapt-local.zip) · [Download sample USD models](https://artmodeling-iclr.github.io/artmodeling-iclr/solveradapt/model.zip)

**Local setup** requires Windows 10 or later and 64-bit Python 3.11.

1. **Prepare a working copy.** Extract both ZIPs. Copy an entire sample model folder so its textures and referenced files stay together.
2. **Start the workbench.** Run `setup_solveradapt.bat` once with an internet connection. Launch `run_solveradapt.bat` and open the local URL printed in the console. Keep the console open.
3. **Tune a joint.** Open the main USD file in the working copy. Select a joint, check its axis and limits, then change one parameter such as damping. Compare the motion curves before and after the change.
4. **Save and verify.** Review your changes before clicking **Save current joint**, which writes directly to the selected file. Test the edited asset in Isaac Sim or PhysX.

[SolverAdapt guide and troubleshooting](solveradapt/) · [Interactive drawer example](https://artmodeling-iclr.github.io/artmodeling-iclr/#solveradapt)

---

The paired views let us measure reconstruction accuracy and isolate the effect of switching from real to rendered inputs. The second interaction tests how well the calibrated asset reproduces motion beyond the recording used for calibration.
