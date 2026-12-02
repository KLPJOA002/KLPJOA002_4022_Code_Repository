# Parameter sweep

Answers the question: **which camera settings give the most accurate scans?** It takes a set of single scans of two test objects (a pyramid and a wave surface), each captured with different camera settings (resolution, depth units, preset). Each scan is cropped and scored against the object's design file, and the settings are then ranked and plotted.

```
scans taken with different settings  ──►  run_analysis.py  ──►  results/all_scans.csv     one row per scan
  (+ scan_info.txt recording them)         crop → evaluate              rankings/              best settings
                                                                         plots/                 metric vs setting
```

**Where it fits:** an experiment tool, used to choose the capture settings. It reuses [Crop](../Crop/README.md) and [Evaluate](../Evaluate/README.md) without changing them.

---

## Requirements

- The shared Python environment (see the [root README](../../README.md#one-time-setup))
- The reference meshes in `Processing/Evaluate/References/`
- The sweep data: one rs_marker session per setting, in `<data>/<object>/<session>/…`

## Quick start

From `Processing/Parameter_Sweep/`, with the shared environment active:

```bash
python run_analysis.py --data /path/to/Parameter_Error
```

This evaluates every new or changed scan (about 5–8 s per scan), then writes the rankings and plots. Results are cached, so running again only re-evaluates scans that changed.

| Command | Does |
|---|---|
| `python run_analysis.py --plots-only` | Re-draw the plots from the existing results |
| `python run_analysis.py --force` | Re-evaluate everything |
| `python run_analysis.py --retry-failed` | Re-evaluate only scans that failed |
| `python run_analysis.py --sessions A,B --no-plots` | Spot-check a few sessions |

## Options

| Option | Default | Meaning |
|---|---|---|
| `--data DIR` | the project data disk | Folder holding the sweep data (only read) |
| `--out DIR` | `results/` | Output folder |
| `--objects A,B` | `Big_Pyramid,Big_Wave` | Object folders to include |
| `--metric NAME` | `acc_rmse_mm` | Value used for rankings (any column of `all_scans.csv`) |
| `--include-suspect` | off | Also plot scans that failed the alignment check |
| `-v` | off | Show Evaluate's output |

## Outputs

| Path | Contents |
|---|---|
| `results/all_scans.csv` | One row per scan: settings, all Evaluate values, alignment checks |
| `results/rankings/ranking_<object>.csv`, `ranking_overall.csv` | Settings ranked by the chosen metric, per object and across both |
| `results/plots/param_<setting>.png` | Accuracy against each setting |
| `results/plots/object_comparison.png` | Do the best settings for one object also suit the other? |
| `results/plots/heatmap_*.png`, `tradeoff_*.png`, `diagnostics.png` | Pairs of settings, completeness vs accuracy, outlier checks |
| `results/eval_runs/…` | Evaluate's output for each scan (open `overlay.ply` to check alignment) |

## How it works

1. **Read the settings** of each scan from its `scan_info.txt`.
2. **Crop** it to the area inside the AprilTags (Crop's automatic crop, 10 px margin).
3. **Place** it roughly on the reference from the known setup, then let Evaluate align it exactly and score it.
4. **Check** the alignment. Scans that fail are marked `suspect` and left out of the plots.
5. **Rank and plot.**

Details are in [TECHNICAL.md](TECHNICAL.md).

## Checking your results

- The `status` column in `all_scans.csv` should be `ok`. `suspect` rows had an alignment problem; check their `overlay.ply`.
- There is one scan per setting, so small differences between settings may be noise.

## Known issues

| Problem | Workaround |
|---|---|
| The default `--data` path points at a specific external drive. | Always pass `--data`. |
| One scan per setting: rankings carry no measure of repeatability. | Treat small differences with caution, or capture repeats. |
| The cache doesn't notice changes to the Crop or Evaluate code. | Use `--force` after changing them. |
