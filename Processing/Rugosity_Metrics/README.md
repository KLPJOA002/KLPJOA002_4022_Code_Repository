# Rugosity_Metrics

Measures how rough a scanned surface is. It takes a point cloud (normally the fused cloud from [Fuse](../Fuse/README.md)), turns it into a height map, removes the overall slope or curve of the bed, and reports standard roughness values: height spread, rugosity, slopes, ripple wavelength and direction, and more. Every value goes into one results table, with plots for checking.

```
fused scan (.ply)  ──►  roughness_scans.py  ──►  roughness_results.csv   one row per scan and detrend method
                                                 <run>/                  plots, height maps, full details
```

**Where it fits:** the last stage, after [Fuse](../Fuse/README.md) (or the [bulk pipeline](../Bulk_Process_Pipeline/README.md)). It can also compare a scan of a known test object against that object's design file. For that it reuses code from [Evaluate](../Evaluate/README.md).

---

## Requirements

- The shared Python environment (see the [root README](../../README.md#one-time-setup)): `numpy`, `scipy`, `matplotlib`, `open3d`, `sympy`
- The `Processing/Evaluate/` folder must be present next to this one. Its code is used directly.
- For `--pick-roi` and `--adjust` only: a display, and PyQt6 (included in the shared environment) or tkinter

## Quick start

From `Processing/Rugosity_Metrics/`, with the shared environment active:

```bash
python roughness_scans.py --grid-mm 1 --edge-trim-mm 10 --detrend all -o /path/to/results /path/to/fused/
```

This processes every `.ply` under `/path/to/fused/`. For each scan it:

- uses a 1 mm grid;
- ignores the outer 10 mm, where fused scans are least reliable;
- reports results for all four detrend methods.

To draw the area to measure by hand on each scan:

```bash
python roughness_scans.py --pick-roi --grid-mm 1 --detrend all -o /path/to/results scan.ply
```

To try it without real data, make a synthetic ripple scan:

```bash
python -m roughness.synthetic ripples.ply
python roughness_scans.py --detrend all ripples.ply
```

---

## Inputs

- One or more `.ply` files, or folders (searched for `.ply` files). Coordinates in metres (`--units` changes this).
- Optional settings file (`--config`). See `roughness_config.example.toml`. Options given on the command line override it.

## Outputs

In the output folder (`-o`, default `roughness_out/`):

| File | Contents |
|---|---|
| `roughness_results.csv` | **The main result.** One row per scan per detrend method. New runs are added to the end of this table. |
| `roughness_batch_summary.csv` | The same rows, for this run only |
| `<run>/` | One folder per scan, named after the scan file |

In each `<run>/` folder:

| File | Contents |
|---|---|
| `roi_preview.png` | The whole scan from above, with the measured area outlined |
| `heightmap_<method>.png` / `.npy` | The height map after detrending (mm; NaN = no data) |
| `detrend_explained.png` | The measured surface, what each detrend removed, and what was left |
| `detrend_metrics.png` | Key values for each detrend method side by side |
| `detrend_comparison.png` | Height maps of all detrend methods on one colour scale |
| `psd.png` | Power spectrum: which wavelengths carry the roughness |
| `multiscale.png` | How roughness changes with the size of the area measured |
| `metrics.json` | Everything: settings, all values, warnings, software versions |
| `run.log` | What was printed during the run |
| `roi.toml` | With `--pick-roi`: the area you drew, to repeat the run exactly |

---

## How it works

1. **Level.** A flat plane is fitted to the whole scan and the scan is rotated so that the plane is horizontal and the camera is above it.
2. **Crop.** Only the chosen area is kept: the whole scan, minus `--edge-trim-mm` from the border, or the area from `--roi` / `--pick-roi`.
3. **Detrend.** A smooth surface is fitted and subtracted, so only the roughness is left. Examples of what this removes: an overall tilt, or a gentle bowl shape. Available methods:

   | Method | Removes |
   |---|---|
   | `planar` | A tilted flat plane |
   | `quadratic` | A simple curve (bowl or dome) |
   | `cubic`, `quartic` | Increasingly wavy large-scale shapes |

   Higher orders remove more of the large-scale shape. On a short bed, they can also start removing real bedforms. `--detrend all` reports every method so you can compare them.
4. **Grid.** The points are averaged into a regular height map (`--grid-mm` cells). Small holes are filled from their neighbours. Larger holes are left empty.
5. **Measure.** The values below are computed from the height map.

Details, formulas and validation are in [TECHNICAL.md](TECHNICAL.md).

---

## The main results

All heights and lengths are in millimetres.

| Column | Meaning in plain terms |
|---|---|
| `Sq_mm` | **Root-mean-square height:** the typical height of bumps above or below the mean surface. The most common roughness number. |
| `Sa_mm` | Mean absolute height. Similar to Sq, less affected by a few tall peaks. |
| `Sz_mm`, `Sp_mm`, `Sv_mm` | Highest peak to deepest pit; highest peak; deepest pit |
| `Ssk` | Skewness: positive = sharp peaks on a flat base; negative = flat tops with deep pits |
| `Sku` | Kurtosis: 3 for random roughness; higher = occasional extreme peaks or pits |
| `rugosity` | **Real surface area ÷ flat area.** 1.0 is perfectly flat. 1.05 means 5 % more surface than a flat bed. |
| `Sdr_pct` | The same as rugosity, given as % extra area: (rugosity − 1) × 100 |
| `Sdq`, `slope_mean_deg` | How steep the surface is: RMS slope, and mean slope angle in degrees |
| `dominant_wavelength_mm` | Spacing of the main ripples |
| `dominant_direction_deg` | Direction the ripples travel, 0–180° anticlockwise from the scan's x axis |
| `Std_deg` | Direction the ripple crests run along |
| `Sal_mm` | Distance over which the surface stops "looking like itself". Short = fine texture; long = broad features. |
| `Str` | 1 = the same in every direction; close to 0 = strongly directional (ripples) |
| `hurst`, `fractal_dimension` | How the roughness scales with size (see TECHNICAL.md) |
| `Sq_ci95_lo_mm`, `Sq_ci95_hi_mm` | 95 % confidence range for Sq |
| `valid_fraction` | Share of the area that had data |
| `grid_mm` | Grid cell size used |
| `flags` | Warning codes for this row; see below |

The full list of columns is in [TECHNICAL.md](TECHNICAL.md#output-columns).

---

## Common options

| Option | Default | Meaning |
|---|---|---|
| `-o DIR` | `roughness_out` | Output folder |
| `--label TEXT` | — | A name for this run, stored in the results table |
| `--grid-mm MM` | auto | Grid cell size. **Use the same value for every scan you compare.** 1 mm suits fused scans. |
| `--edge-trim-mm MM` | 0 | Ignore this much of the scan's outer border. 5–15 mm is usual for fused scans. |
| `--detrend METHODS` | planar | `planar`, `quadratic`, `cubic`, `quartic`, a comma list, or `all` |
| `--roi X0,Y0,X1,Y1` | whole scan | Rectangle to measure, in mm, in the levelled frame |
| `--pick-roi` | off | Draw the area by hand (rectangle, or press `p` for a polygon; Enter accepts, Esc uses the whole scan) |
| `--noise-scan PLY` | — | A scan of a flat plate taken with the same setup. Its roughness is treated as sensor noise and corrected for (`Sq_noisecorr_mm`). |
| `--config FILE` | — | Settings file |
| `--reference FILE` | — | Compare with a known object (see below) |

All options: `python roughness_scans.py --help`.

---

## Checking your results

1. **Look at `roi_preview.png`**: is the measured area the area you meant?
2. **Look at `detrend_explained.png`**: the "removed" panels should be smooth and large-scale. If a trend follows individual ripples, that detrend order is too high for this scan; use a lower one.
3. **Check `flags`** in the results table:

   | Flag | Meaning | What to do |
   |---|---|---|
   | `SPARSE` | Under 80 % of the area has data (below 50 %, rugosity and slopes are unreliable) | Use a larger `--grid-mm`, or check the scan |
   | `DETREND` | This detrend order removed a lot of the surface on a short bed | Prefer a lower order |
   | `FOOTPRINT` | The area is fewer than 5 ripple wavelengths across | Wavelength and direction are less reliable |
   | `NOPEAK` | No clear ripple wavelength | Normal for random roughness |
   | `NOISE` | The roughness is close to the noise floor | Treat the values as an upper limit |
   | `ALIGN`, `UPSIDEDOWN`, `ALIGNCOVER` | With `--reference`: the scan doesn't line up with the reference | Fix the alignment before reading the errors |

   The full text of each warning is in `run.log`.

4. **Comparing scans:** only compare rows with the same `grid_mm` and the same `detrend`. A run that mixes grid sizes prints a warning.

---

## Comparing with a known object

If the scanned object has a design file (for example a 3D-printed test surface as `.stl`), the same measurements can be made on the design and compared:

1. Line the scan up with the design using Evaluate:
   ```bash
   python ../Evaluate/evaluate_scans.py --height-field --reference ../Evaluate/References/PART.stl scan.ply
   ```
   Check its `overlay.ply`: if the alignment is wrong, every comparison is meaningless.
2. Measure both:
   ```bash
   python roughness_scans.py --reference ../Evaluate/References/PART.stl --detrend all <evaluate run>/aligned_error.ply
   ```

The table gains `ref_*` (the value for the design), `err_*` (scan − design) and `err_pct_*` columns, and `reference_comparison.png` shows both. The profile in that image is the alignment check: the scan and reference lines should lie on top of each other.

Alignment can also be adjusted here by hand with `--adjust`. See [TECHNICAL.md](TECHNICAL.md#moving-the-scan-onto-the-reference) for this and for automatic placement.

---

## Known issues

| Problem | Workaround |
|---|---|
| Automatic grid size differs between single and fused scans, so their rugosity can't be compared. | Always set `--grid-mm`. |
| On a nearly flat bed, rugosity stays very close to 1.0 for all scans. | Compare `Sdr_pct` or `Sdq` instead; they separate such scans better. |
| `roughness_results.csv` keeps growing across runs and repeat runs add duplicate rows. | Use `--label` to tell runs apart, or a new `-o` folder per study. |
| `--pick-roi` or `--adjust` says no GUI toolkit is available. | `pip install PyQt6` in the shared environment, or install tkinter (`sudo dnf install python3-tkinter` / `sudo apt install python3-tk`). |
| The reference comparison is wrong for a symmetric part (turned 90° or shifted by one ripple). | Use `--adjust`, or `--rotate-deg` / `--shift-mm`, then `--refine`. |
