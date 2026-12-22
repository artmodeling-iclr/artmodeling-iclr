# ArtModeling: An Instance-Matched Dataset and Benchmark for Articulated-Object Perception and Dynamics

**[Project Page](https://artmodeling-iclr.github.io/artmodeling-iclr/)** · [Benchmark](#benchmark) · [Alignment code](articulated_alignment/)

ArtModeling pairs **497 physical objects across 43 categories** with their articulated USD counterparts, drawn from a collection of **1,500 simulation-ready assets**. Each pair includes calibrated RGB-D captures at multiple joint states, camera poses, part masks, and recordings of the object in motion. We build the digital assets from independent scans and physical measurements. This lets us evaluate geometry, joint estimates, and simulated motion against the same physical object.

![A cabinet and its USD counterpart, with RGB-D observations, articulation states, part geometry, and interaction data](docs/figures/overview.png)

*Figure 1. A single cabinet illustrates what each pair connects, from the drawer seen by the depth camera to its modeled geometry, joint, and physical parameters.*

## Benchmark

| Evaluation | Protocol |
| --- | --- |
| Real-input accuracy | Reconstruct geometry and estimate joints from real observations at two articulation states. Compare predictions with the registered USD reference. The four reconstruction methods are evaluated on 153 objects with valid outputs from every method. |
| Real versus rendered inputs | Run each method on paired captures and renderings with the same object, camera pose, joint state, and reference. For learned part pose estimation, GAPartNet and CAP-Net are evaluated on 385 part instances from 174 objects. |
| Physical consistency | Calibrate on one recorded interaction and evaluate the simulated joint trajectory against a second repetition under the same evaluation excitation. This benchmark covers 24 prismatic and 12 revolute objects. |

![Three paired real and rendered RGB-D views with 3D part boxes predicted by GAPartNet and CAP-Net](docs/figures/part-pose.png)

*Figure 4. Each pair shows the same view and joint state. The top row shows the inputs and the next two rows show the predicted 3D part boxes. On the part pose benchmark, GAPartNet leads on rendered inputs at the 10°/10 cm threshold, while CAP-Net leads on real inputs.*

### Run the alignment tool

The released [articulated alignment tool](articulated_alignment/) prepares the shared geometric reference used for perception evaluation. Its GUI lets you align a USD asset to real start- and end-state meshes, inspect the selected joint, and render RGBA and depth from calibrated camera poses.

Install Blender with USD import support, then install the Python dependencies:

```bash
git clone https://github.com/artmodeling-iclr/artmodeling-iclr.git
cd artmodeling-iclr/articulated_alignment
python -m pip install -r requirements.txt
```

Copy `config.example.json` to `config.json`. Set the Blender executable there if needed. Supply your object's USD bundle, six PLY meshes, and two camera calibration files as described in the [input guide](articulated_alignment/README.md#required-input-data), then validate the inputs and launch the GUI:

```bash
python run.py --check-data
python run.py
```
