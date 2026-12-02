# Filter sweep

Answers the question: **which RealSense depth filter settings give the most accurate scans?** rs_marker saves raw depth (no filters). This tool replays the saved recordings of the wave test surfaces through many combinations of the camera library's own post-processing filters (spatial, temporal, hole filling, decimation and others). For each combination it rebuilds the point cloud exactly as rs_marker would, crops it, scores it against the reference, and plots the effect.

```
recordings (.db3/.bag)  ──►  rs_decode  ──►  frame cache  ──►  filter settings  ──►  best frame  ──►  crop  ──►  evaluate
                                                                                                    results.parquet ──► plot_results.py
```

**Where it fits:** an experiment tool, used to choose the depth filters. It reuses [Crop](../Crop/README.md), [Evaluate](../Evaluate/README.md) and part of [Parameter_Sweep](../Parameter_Sweep/README.md) without changing them.

---

## Requirements

- The shared Python environment (see the [root README](../../README.md#one-time-setup)), including `pyrealsense2`, `pandas`, `pyarrow` and `pyyaml`
- librealsense2 (the same library rs_marker uses) and CMake, for the frame decoder
- The reference meshes in `Processing/Evaluate/References/`
- The data: `<data_root>/<shape>/<height>mm/<session>/…`. The path is set in `sweep_config.yaml` (`data_root`).
- Time: the full sweep is about 18 000 jobs, around 8–9 hours on a 16-thread machine.

## Installation

From `Processing/Filter_Sweep/`, build the frame decoder:

```bash
cmake -S decoder -B decoder/build && cmake --build decoder/build
```

If librealsense is installed outside the usual library path, set `RS_DECODE_LIBRARY_PATH=/path/to/lib`.

**On a new machine, run the validation first** (about 2 minutes). Every line should say OK:

```bash
python validate.py --scans Big_Wave__863mm__A1,Small_Wave__863mm__B
```

It checks that, with no filters, the sweep reproduces rs_marker's own point cloud to within 0.001 mm, and that the filters give identical results however they are run.

## Quick start

From `Processing/Filter_Sweep/`, with the shared environment active. Set `data_root` in `sweep_config.yaml` first.

```bash
python run_sweep.py --smoke                 # 1 scan, 8 settings, about 1 minute
python run_sweep.py --stage 1 --dry-run     # number of jobs and time estimate only
python run_sweep.py --stage all             # stage 1, then 2, then 3
python plot_results.py                      # figures and tables -> results/plots/
```

Stopping and re-running the same command continues where it left off.

The sweep runs in three stages:

1. **Stage 1:** each filter parameter on its own, with every other filter off.
2. **Stage 2:** a grid of spatial × temporal filter settings.
3. **Stage 3:** the 5 best stage-2 combinations, combined with decimation, hole filling and HDR options.

## Options

| Option | Meaning |
|---|---|
| `--stage 1\|2\|3\|all`, `--smoke` | What to run |
| `--dry-run` | Job count and time estimate only |
| `--workers N` | Jobs at once |
| `--retry-failed` | Re-run failed jobs |
| `--shapes`, `--heights`, `--scans` | Limit to some of the data, e.g. `--heights 641mm,863mm` |
| `--configs ID,…`, `--limit-configs N` | Limit to some filter settings |
| `--keep` | Keep each job's point clouds under `results/jobs/` for inspection |
| `--out DIR` | Results folder |

## Outputs

| Path | Contents |
|---|---|
| `results/results.parquet` | One row per (scan, filter setting): settings and all Evaluate values |
| `results/plots/one_factor_*` | Stage 1: effect of each filter setting on its own |
| `results/plots/heatmaps/` | Stage 2: spatial × temporal settings |
| `results/plots/baseline_vs_best` | No filter vs the best setting, per shape and height |
| `results/plots/summary_best_per_metric.csv/.md` | The best setting for each key value |
| `results/plots/ranking_<stage>.csv` | Every setting of a stage, ranked |

## How it works

1. **Decode once.** `rs_decode` reads each recording, lines the depth up with the colour image as rs_marker does, and caches the frames.
2. **Filter.** For each setting, every frame goes through the camera library's own filters.
3. **Pick the best frame** (fewest missing depth pixels) and build the point cloud, as rs_marker does.
4. **Crop** to the tags, **place** it on the reference, and **evaluate**.

Details, including why a separate decoder is used and the changes made between versions, are in [TECHNICAL.md](TECHNICAL.md).

## Checking your results

- Run `validate.py` after any change to librealsense or to this code.
- Compare every setting to the `baseline` (no filters). Improvements of a few percent may be within the scatter between scans; the plots show mean ± standard deviation.

## Known issues

| Problem | Workaround |
|---|---|
| New files in this folder don't show up in `git status`. | The repository's `.gitignore` excludes `Processing/Filter_Sweep`. Add files with `git add -f`. |
| `data_root` in `sweep_config.yaml` points at a drive path on another machine. | Edit it before running. |
| Without the decoder built, `pyrealsense2` is used instead. It marks about 1.5 % more pixels valid, so the baseline no longer matches rs_marker. | Build the decoder (see Installation). |
