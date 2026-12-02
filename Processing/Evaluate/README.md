# Evaluate

Measures how accurate a scan is. It lines a scan up with an object of known shape (a 3D design file or an exact mathematical surface) and reports how far the scan is from it, in millimetres. It is used to test the capture and fusion settings on test objects, not on the real sediment.

```
scan (.ply)  +  reference (.stl / .ply / .toml)  ──►  evaluate_scans.py  ──►  results.csv           one row per scan
                                                                              <run>/                 error maps, aligned scan
```

**Where it fits:** a side branch. It takes single scans from [Capture](../../Capture/README.md) or fused scans from [Fuse](../Fuse/README.md). [Rugosity_Metrics](../Rugosity_Metrics/README.md) and the [sweeps](../Parameter_Sweep/README.md) reuse its code.

---

## Requirements

- The shared Python environment (see the [root README](../../README.md#one-time-setup)): `open3d`, `numpy`, `scipy`, `sympy`, `matplotlib`, and `scikit-image` for exporting implicit surfaces
- Reference meshes in `References/`. This folder is not in git and must be copied in.

## Quick start

From `Processing/Evaluate/`, with the shared environment active:

```bash
python evaluate_scans.py --reference References/EGG_1PK.stl --height-field --label fused_test /path/to/scan.ply
```

Or with an exact mathematical surface from `surfaces/`:

```bash
python evaluate_scans.py --reference surfaces/egg_carton.toml --label fused_test /path/to/scan.ply
```

Results go to `evaluation_out/` (change with `-o`).

---

## Inputs

| Input | Notes |
|---|---|
| Scans | `.ply` files or folders (searched recursively). Metres by default (`--units`). |
| Reference | A mesh (`.stl`, `.ply`, `.obj`; assumed to be in mm), or a definition file in `surfaces/*.toml`: an exact equation, a mesh with its units and settings, or a Python plugin. |

The `surfaces/` folder has ready-made definitions: egg carton (exact equation and meshes), paraboloid, sphere cap, cylinder section, torus. Writing a new one is described in [TECHNICAL.md](TECHNICAL.md#usage-in-detail).

## Outputs

| File | Contents |
|---|---|
| `results.csv` | One row per scan, added to on every run |
| `batch_summary.csv` | This run only, sorted by error |
| `<label>__<scan>/aligned_error.ply` | The scan lined up with the reference and coloured by error (blue below, red above). Opens in CloudCompare or MeshLab. |
| `<label>__<scan>/overlay.ply` | Reference (orange) and scan (blue) together, for checking the alignment |
| `<label>__<scan>/transform.txt` | The 4×4 matrix that moves the scan onto the reference (metres) |
| `<label>__<scan>/error_map.png`, `error_histogram.png` | Error plots |
| `<label>__<scan>/metrics.json`, `run.log` | All values and settings; the run's output |

---

## How it works

1. **Load and check units.** The sizes of the scan and the reference are compared, and a likely units mix-up (mm vs m) is reported. Nothing is rescaled automatically.
2. **Align.** Many starting positions are tried and each is scored, so the tool doesn't settle on a "look-alike" position, such as one ripple over on a repeating surface. If two positions score almost the same, the row is flagged as ambiguous.
3. **Measure.** For every scan point over the part, the exact distance to the true surface is measured. Points over the table or elsewhere are ignored.
4. **Report.** The values go into one row of `results.csv`.

Details are in [TECHNICAL.md](TECHNICAL.md).

## Main results

All in mm.

| Column | Meaning |
|---|---|
| `acc_rmse_mm`, `acc_mae_mm` | Typical distance from the scan to the true surface (root-mean-square and mean) |
| `signed_bias_mm` | Average offset: positive means the scan sits above the surface |
| `signed_std_mm` | Random scatter around that offset (noise) |
| `acc_rmse_trim5_mm` | RMSE with the worst 5 % of points removed |
| `z_rmse_mm`, `z_bias_mm` | Vertical error (height fields only) |
| `covered_fraction` | Share of the part the scan saw |
| `completeness@1`, `fscore@1` etc. | Share of the part captured within 1 mm, and a combined accuracy/completeness score |
| `align_ambiguous`, `units_warning` | Reasons to distrust a row |

## Common options

| Option | Meaning |
|---|---|
| `--reference FILE` | The reference object |
| `--height-field` | Treat a mesh as a surface seen from above (use this for test tiles and parts on a flat base) |
| `--label TEXT` | Name stored with the results |
| `-o DIR` | Output folder (default `evaluation_out`) |
| `--units m\|mm\|…` | Units of the scan files (default m) |
| `--init-transform FILE` | Start the alignment from an earlier `transform.txt` |
| `--thresholds 0.5,1,2,5` | Distances (mm) for the completeness and F-score columns |
| `--region-margin MM` | Grow (or, if negative, shrink) the area of the part that is scored |
| `--config FILE` | Settings file (see `eval_config.example.toml`) |

All options: `python evaluate_scans.py --help`. Options on the command line are in mm.

## Checking your results

- **Always open `overlay.ply` first.** If the alignment is right, the blue scan sits on the orange reference and hides it. Orange peaks beside blue ones mean the scan was placed one period over, or the wrong reference was used.
- Rows flagged `[AMBIGUOUS]` or `units_warning` in the console should not be trusted until checked.

## Tests

```bash
python -m pytest tests
```

## Known issues

| Problem | Workaround |
|---|---|
| `References/` is empty after cloning. | Copy the reference meshes in from the project data. |
| A part on a flat base is aligned upside down. | Add `--height-field`. |
| `results.csv` keeps growing and repeat runs duplicate rows. | Use `--label` and a separate `-o` per study. |
