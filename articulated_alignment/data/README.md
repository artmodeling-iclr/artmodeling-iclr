# Data Directory

**[Alignment example](cabinet20/) · [Download the example ZIP](https://artmodeling-iclr.github.io/artmodeling-iclr/assets/examples/cabinet20.zip) · [Alignment guide](../README.md#first-run)**

This directory contains a ready-to-use alignment example. To check it, run the following command from `articulated_alignment/`.

```bash
python run.py --check-data
```

For your own object, create a sibling directory and follow the [input specification](../README.md#required-input-data). The tool reads `real/` and `usd/`, then writes results under `sim/`. The example also contains a separate `reference/` folder for comparison.
