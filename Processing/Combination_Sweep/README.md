# Combination sweep

Answers the question: **which tilts and rotations are worth scanning?** It starts from full sessions (4 rotations × 11 tilts = 44 scans) of the wave test surfaces at several camera heights. Many subsets of those scans are fused, for example "rotations 0 and 90, tilts ±10", and each result is scored against the reference. The output shows accuracy against the number of scans, the angles used, the height and the run time.

```
full sessions  ──►  crop  ──►  align all 44 scans once  ──►  fuse each subset  ──►  evaluate  ──►  results.csv
                                 (Fuse --save-poses)          (Fuse --load-poses)                    analysis/ (figures, tables)
```

**Where it fits:** an experiment tool, used to decide how many viewpoints a scan needs. It reuses [Crop](../Crop/README.md), [Fuse](../Fuse/README.md), [Evaluate](../Evaluate/README.md) and part of [Parameter_Sweep](../Parameter_Sweep/README.md) without changing them.

---

## Requirements

- The shared Python environment (see the [root README](../../README.md#one-time-setup))
- Fuse built at `Processing/Fuse/build/fuse_scans`
- The reference meshes in `Processing/Evaluate/References/`
- The data: `<data_root>/<wave>/<height>/<session>/…`. The path is set in `sweep_config.yaml` (`data_root`).
- Time: a full run is about 1100 jobs and takes many hours. Check with `plan` first.

## Quick start

From `Processing/Combination_Sweep/`, with the shared environment active. Set `data_root` in `sweep_config.yaml` first.

```bash
python run_sweep.py plan                                   # what will run, disk use, time estimate
python run_sweep.py run --pilot --out ../Experiments/pilot # one wave and height, end to end
python run_sweep.py run --out ../Experiments/full          # the full grid (re-run the same command to resume)
python run_sweep.py analyze ../Experiments/full            # figures, tables and summary.md
```

For long runs, start it so it survives closing the terminal:

```bash
nohup python run_sweep.py run --out ../Experiments/full > /dev/null 2>&1 &
tail -f ../Experiments/full/batch.log
```

## Options

| Option | Meaning |
|---|---|
| `--waves Big_Wave` | Only these waves |
| `--heights 641mm,863mm` | Only these heights |
| `--combos id1,id2` | Only these combinations (ids as in `plan`) |
| `--workers N` | Jobs at once |
| `--retry-failed` | Re-run failed jobs |
| `--review` | With `--out`: check flagged sessions in the Fuse viewer, then re-fuse them |
| `--dry-run` | List every job without running anything |

The combinations themselves are defined in `sweep_config.yaml`.

## Outputs

In the run folder (`--out`):

| Path | Contents |
|---|---|
| `results.csv` | One row per job (wave, height, combination, scans used, all Evaluate values, timings) |
| `batch.log` | Progress, one line per finished job |
| `review_queue.csv` | Sessions whose alignment needs checking |
| `analysis/summary.md` | Key findings |
| `analysis/ranking_top10.csv`, `smallest_within_<X>pct.csv` | Best combinations; fewest scans within X % of using all 44 |
| `analysis/figures/` | Accuracy against height, angle, scan count and run time |
| `sessions/…`, `jobs/…` | Per-session alignment and per-job output |

## How it works

1. **Crop** every scan once (cached).
2. **Align once per session:** all 44 scans are aligned together and their positions saved, with automatic retries of poorly placed scans.
3. **Fuse each subset** from those saved positions. Every subset uses the same alignment, so differences come from the scans chosen, not from alignment luck.
4. **Evaluate** each fused result against the reference.
5. **Analyse:** rankings and figures.

Details, including the older per-combination alignment mode, are in [TECHNICAL.md](TECHNICAL.md).

## Checking your results

- Read `review_queue.csv` and check those sessions with `--review` before trusting their rows.
- `analyze` uses only rows with status `ok` unless `--include-suspect` is given.

## Known issues

| Problem | Workaround |
|---|---|
| `data_root` in `sweep_config.yaml` points at a drive path on another machine. | Edit it before running. |
| Very small voxel sizes (`voxel` sweep) need a lot of memory. | Check with `plan --from-run <dir>` first. |
