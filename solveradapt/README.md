# SolverAdapt

[ArtModeling](../) · [Online preview](https://artmodeling-iclr.github.io/artmodeling-iclr/solveradapt/index.html) · [Local workbench ZIP](https://artmodeling-iclr.github.io/artmodeling-iclr/solveradapt/solveradapt-local.zip) · [Sample models ZIP](https://artmodeling-iclr.github.io/artmodeling-iclr/solveradapt/model.zip)

SolverAdapt lets you inspect joints, edit drive and physics properties, and preview motion. The hosted page displays the interface. The local Python service reads and writes USD files on your computer.

## 1. Install the local service

The supplied launchers require **Windows 10 or later**, **64-bit Python 3.11** and an internet connection for setup.

1. Extract the workbench ZIP or use this directory in a local checkout.
2. Double-click `setup_solveradapt.bat`. This creates `.venv` and installs the dependencies in [requirements.txt](requirements.txt).
3. Double-click `run_solveradapt.bat`. Keep the console open and load the URL it prints, usually `http://127.0.0.1:8001/ui`.

For later sessions, repeat step 3.

## 2. Open a sample

Extract the sample ZIP and copy the **whole** sample folder before editing. The model depends on nearby resources. Select the main file in your copy.

| Category | File to open |
| --- | --- |
| Oven | The main USD in the oven folder |
| Cabinet | The main USD in the cabinet folder |

You can also supply your own `.usd`, `.usda` or `.usdc` file. No real meshes or camera calibration are required.

## 3. Inspect, adjust and verify

1. Select a driven joint. Check its axis, limits and current target.
2. Preview the initial response. Change one parameter, such as damping, and inspect the motion curve again.
3. Review the changes before confirming **Save current joint**. The editor writes to the selected file and reads it back to verify the saved values.
4. Test the updated asset in Isaac Sim or PhysX. The browser preview is a lightweight simulation.

## Troubleshooting

| Symptom | Check |
| --- | --- |
| The page says “Online preview” | Use the link printed by the local server. |
| The file picker is unavailable | Enter the absolute path to the main USD file. |
| Setup cannot find Python | Check that `py -3.11 --version` reports Python 3.11, then run setup again. |
| Geometry or textures are missing | Restore the extracted directory layout and open the main USD file. |

For the instructions shipped inside the ZIP, see [README.txt](README.txt).
