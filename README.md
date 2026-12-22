# ArtModeling: An Instance-Matched Dataset and Benchmark for Articulated-Object Perception and Dynamics

**[Project Page](https://artmodeling-iclr.github.io/artmodeling-iclr/)** · [Benchmark](#benchmark) · [Alignment code](articulated_alignment/)

ArtModeling pairs **497 physical objects across 43 categories** with their articulated USD counterparts, drawn from a collection of **1,500 simulation-ready assets**. Each pair includes calibrated RGB-D captures at multiple joint states, camera poses, part masks, and recordings of the object in motion. We build the digital assets from independent scans and physical measurements. This lets us evaluate geometry, joint estimates, and simulated motion against the same physical object.

![A cabinet and its USD counterpart, with RGB-D observations, articulation states, part geometry, and interaction data](docs/figures/overview.png)

## Benchmark

| Evaluation | Protocol |
| --- | --- |
| Real-input accuracy | Reconstruct geometry and estimate joints from real observations at two articulation states. Compare predictions with the registered USD reference. The four reconstruction methods are evaluated on 153 objects with valid outputs from every method. |
| Real versus rendered inputs | Run each method on paired captures and renderings with the same object, camera pose, joint state, and reference. For learned part pose estimation, [GAPartNet](https://github.com/PKU-EPIC/GAPartNet) and [CAP-Net](https://github.com/ShaneHuangHZ/CAPNet) are evaluated on 385 part instances from 174 objects. |
| Physical consistency | Calibrate on one recorded interaction and evaluate the simulated joint trajectory against a second repetition under the same evaluation excitation. This benchmark covers 24 prismatic and 12 revolute objects. |

The [articulated alignment tool](articulated_alignment/) prepares the reference for the first protocol, **Real-input accuracy**. It aligns the USD asset to the real object's start- and end-state meshes in a shared metric coordinate frame. It renders RGBA and depth using the same camera intrinsics and extrinsics as the real captures, and exports aligned OBJ meshes together with the joint axis, pivot, and start and end joint values.

![Three paired real and rendered RGB-D views with 3D part boxes predicted by GAPartNet and CAP-Net](docs/figures/part-pose.png)
