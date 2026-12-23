<a name="cabinet-20"></a>

# Articulated alignment example

[Download this example as a ZIP](https://artmodeling-iclr.github.io/artmodeling-iclr/assets/examples/cabinet20.zip) · [Install Articulated Alignment](https://github.com/artmodeling-iclr/artmodeling-iclr/tree/main/articulated_alignment#installation)

This example pairs measured meshes of a wooden cabinet with the matching articulated USD model. The left door rotates about a vertical hinge. Start with the door open and align the second state with the door closer to the cabinet.

## Run the example

A current checkout includes this directory. If you downloaded the ZIP separately, extract it into `articulated_alignment/data/`. The extracted object folder should contain `real/`, `usd/` and `reference/` side by side. Keep the USD resources and textures in their original folders.

From `articulated_alignment/`, validate the object and launch the GUI.

```bash
python run.py --check-data
python run.py
```

1. Confirm the data check reports `OK` for the example.
2. Select the example and the main file in its `usd/` folder. Click **Generate / Refresh Joint Preview** to build the joint list.
3. Select the left door’s revolute joint with moving body `body1`. Set the Start angle to −90° and the End angle to −30°.
4. Click **Fast V7 Auto Align As Initial Guess**. Check the cabinet body and the left door against the measured meshes in both states. Adjust the fit as needed.
5. Click **Save Refined GT**, then **Render 1 + 1**. Results go into `sim/` alongside the inputs.

## Included inputs

| Folder | Contents |
| --- | --- |
| [usd/](usd/) | [Main USD](usd/model_cabinet05_0.usd), referenced USD layers, material definitions and textures |
| [real/meshes/](real/meshes/) | Static, moving and whole-object PLY meshes for each state, plus the supplied axis mesh |
| [real/](real/) | [Start calibration](real/transforms_train_start.json) and [end calibration](real/transforms_train_end.json), each with 100 camera poses, plus a combined camera file |

## Reference outputs

The images show the supplied renders for frame `0000`. The camera poses are specific to each state. Compare each render with the same state and frame in your own output.

| Start · −90° | End · −30° |
| :---: | :---: |
| ![Start reference render](reference/start/rgba.png) | ![End reference render](reference/end/rgba.png) |
| [RGBA](reference/start/rgba.png) · [Depth](reference/start/depth.png) | [RGBA](reference/end/rgba.png) · [Depth](reference/end/depth.png) |

The corresponding [joint parameters](reference/trans.json) include the axis origin, direction and rotation endpoints. After rendering, look in `sim/start/train/` and `sim/end/train/` for `rgba/0000.png` and `depth/0000.png`. The reference folder is for comparison only.
