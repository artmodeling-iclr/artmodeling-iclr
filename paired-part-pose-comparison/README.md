# Paired part pose estimation

[ArtModeling benchmark](https://github.com/artmodeling-iclr/artmodeling-iclr#part-pose-estimates) · [Download all three pairs](https://artmodeling-iclr.github.io/artmodeling-iclr/assets/examples/paired-part-pose-comparison.zip)

These examples use the same three objects as Figure 4 of the paper. The camera views may differ from the figure. Within each pair, the real capture and rendering share the same camera calibration and joint state.

Each pair is available as point clouds for GAPartNet and RGB-D images with annotations for CAP-Net.

## Paired views

| Object | Real capture | Rendering |
| --- | :---: | :---: |
| Microwave | ![Real microwave](data/CAPNet/real/test_inter/rgb/microwave_1.png) | ![Rendered microwave](data/CAPNet/synthetic/test_inter/rgb/microwave_1.png) |
| Drawer cabinet | ![Real drawer cabinet](data/CAPNet/real/test_inter/rgb/drawer_cabinet_17.png) | ![Rendered drawer cabinet](data/CAPNet/synthetic/test_inter/rgb/drawer_cabinet_17.png) |
| Storage cabinet | ![Real storage cabinet](data/CAPNet/real/test_inter/rgb/storage_cabinet_12.png) | ![Rendered storage cabinet](data/CAPNet/synthetic/test_inter/rgb/storage_cabinet_12.png) |

## Data formats

| Method | Real | Rendered | Files per view |
| --- | --- | --- | --- |
| [GAPartNet](https://github.com/PKU-EPIC/GAPartNet) | [Point clouds](data/GAPartNet/real/test_inter/) | [Point clouds](data/GAPartNet/synthetic/test_inter/) | A point cloud in `pth/` and its normalization values in `meta/` |
| [CAP-Net](https://github.com/ShaneHuangHZ/CAPNet) | [RGB-D and annotations](data/CAPNet/real/test_inter/) | [RGB-D and annotations](data/CAPNet/synthetic/test_inter/) | Color, depth, segmentation, part coordinates, 3D boxes and camera metadata |

### Compare a pair

1. Choose a method and open its `real/test_inter/` and `synthetic/test_inter/` folders. A repository checkout includes both. If you downloaded the ZIP, extract it and keep the directory structure intact.
2. Match the same filename across the two folders. Within a view, files with the same stem belong together. GAPartNet adds a category prefix to the CAP-Net stem. Keep the original filenames when using each method’s data loader.
3. Run the method on each view with the same checkpoint and settings. Compare the predicted 3D boxes for corresponding visible parts. Use each view’s own annotations because a part may be visible in only one view.

### GAPartNet

Each `.pth` contains 20,000 sampled points. The six arrays store normalized XYZ, RGB, semantic labels, instance labels, normalized part coordinates and source pixel indices in row–column order. The matching `.txt` contains a scale followed by the three coordinates of the center. Recover camera coordinates with `xyz_camera = xyz_normalized * scale + center`.

### CAP-Net

The images are 1280 × 720 pixels. The depth, segmentation and normalized part coordinate maps use the same pixel grid.

| Directory | Contents |
| --- | --- |
| `rgb/` | RGB image (`.png`) |
| `depth/` | Depth map (`.npz`, `depth_map`) |
| `segmentation/` | Semantic and instance masks (`.npz`, `semantic_segmentation` and `instance_segmentation`) |
| `npcs/` | Normalized part coordinates (`.npz`, `npcs_map`) |
| `bbox/` | Part boxes and pose parameters (`.pkl`, `bbox_pose_dict`) |
| `metafile/` | Image dimensions and camera calibration (`.json`) |

**Comparing labels across formats.** At the sampled pixels in these examples, the GAPartNet semantic label equals the CAP-Net label plus one. Nonnegative instance labels match directly. A CAP-Net instance label of `-1` maps to `-100` in GAPartNet.
