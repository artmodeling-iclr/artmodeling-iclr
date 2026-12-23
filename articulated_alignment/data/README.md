# Data Directory

**[Cabinet 20 example](cabinet20/) · [Download cabinet20.zip](https://artmodeling-iclr.github.io/artmodeling-iclr/assets/examples/cabinet20.zip) · [Alignment guide](../README.md#first-run)**

The included `cabinet20/` folder is ready for the alignment tool. To check it, run the following command from `articulated_alignment/`.

```bash
python run.py --check-data --model cabinet20
```

For your own object, create a sibling directory and follow the [input specification](../README.md#required-input-data). The tool reads `real/` and `usd/`, then writes results under `sim/`. The example also contains a separate `reference/` folder for comparison.
