# Bulk crop + fuse pipeline

Runs [Crop](../Crop/README.md) and [Fuse](../Fuse/README.md) over every session in a folder, with no interaction. Point it at a folder of raw sessions and it produces one fused point cloud per session, plus a summary table.

```
raw data folder                 bulk_process.py                 output folder
  object_A/                    ┌──────────────┐                  fused/object_A/<session>.ply
    <session>/      ─────────► │ crop  → fuse │ ──────────►      cropped/...  logs/...
    <session>/                 └──────────────┘                  summary.csv, run_config.json
  object_B/ ...
```

**Where it fits:** after [Capture](../../Capture/README.md). Its fused clouds go to [Rugosity_Metrics](../Rugosity_Metrics/README.md) or [Evaluate](../Evaluate/README.md). This is the normal way to process a day's data.

---

## Requirements

- The shared Python environment (see the [root README](../../README.md#one-time-setup))
- Fuse built at `Processing/Fuse/build/fuse_scans` (see [Fuse](../Fuse/README.md#build))

## Quick start

1. Copy the example settings file and edit it:

   ```bash
   cp Processing/Bulk_Process_Pipeline/pipeline_config.example.toml my_pipeline.toml
   ```

   In `[fuse.params]`, remove the `#` in front of `rig-config` and correct the path. The path is relative to the settings file, so if the file is at the repository root use:

   ```toml
   rig-config = "Processing/Fuse/src/rig_config.example.txt"
   ```

2. Check what would run, without doing anything:

   ```bash
   python Processing/Bulk_Process_Pipeline/bulk_process.py /path/to/raw /path/to/output --config my_pipeline.toml --dry-run
   ```

3. Run it:

   ```bash
   python Processing/Bulk_Process_Pipeline/bulk_process.py /path/to/raw /path/to/output --config my_pipeline.toml
   ```

Run these from the repository root with the shared environment active. The raw data folder is only read, never changed.

---

## Inputs

- **Source folder:** a single session folder, or any folder above several sessions. It is searched recursively. A session is any folder holding `_r<deg>` rotation folders with `.ply` files in their tilt folders (rs_marker sessions).
- **Settings file** (optional, recommended): a TOML file with a `[crop]` section and a `[fuse]` section. See [Settings file](#settings-file).

## Outputs

| Path | Contents |
|---|---|
| `fused/<group>/<session>.ply` | The fused point cloud of each session |
| `cropped/<group>/<session>/` | The cropped scans, laid out as Crop writes them. Reused on later runs. |
| `logs/<group>/<session>_fuse.log` | Everything Fuse printed for that session: alignment tables, warnings, fusion report |
| `summary.csv` | One row per session: number of scans, how each was cropped, which were left out and why, fuse result, time taken |
| `run_config.json` | The exact crop settings and Fuse arguments used |

`<group>` is the session's parent folder inside the source (for example `Small_Pyramid/863mm`), so sessions of different objects don't overwrite each other.

---

## How it works

For each session:

1. **Crop.** Every scan is cropped automatically to the area inside the AprilTags, exactly as [Crop](../Crop/README.md) does. No windows open. A scan that can't be cropped automatically is handled according to `on_fail` (by default it is left out).
2. **Cache.** The cropped session is saved with a record of the crop settings. If you run again with the same crop settings, the crop step is skipped, so you can try different fusion settings quickly.
3. **Fuse.** `fuse_scans` runs without its viewer on the cropped session, with the settings from `[fuse.params]`. A session needs at least 2 usable scans.
4. **Record.** A row is added to `summary.csv` after each session, so a run that is stopped part-way still has a summary.

---

## Settings file

```toml
[crop]
margin = 10.0          # pixels to pull the crop in from the tags
frame_window = 15      # frames either side used to fill in missing tags
# tag_order = [6, 5, 2, 4]
on_fail = "skip"       # "skip" (leave the scan out), "keep" (use it uncropped), "manual" (crop by hand)
review = false         # true: show the crop preview for every scan

[fuse]
gui = false            # true: open the Fuse viewer for each session

[fuse.params]          # each line becomes a fuse_scans option
rig-config = "Processing/Fuse/src/rig_config.example.txt"
tag-align = true
scan-voxel = 0.0005
fusion-cell = 0.0005
```

In `[fuse.params]`, every key is a `fuse_scans` option without the leading `--` (see [Fuse options](../Fuse/README.md#common-options)):

| Written as | Passed as |
|---|---|
| `fusion-cell = 0.002` | `--fusion-cell 0.002` |
| `tag-align = true` | `--tag-align` |
| `no-mls = false` | (left out) |

Paths are relative to the settings file. Options can also be given after `--` on the command line. These are added after the settings file, so they take precedence:

```bash
python Processing/Bulk_Process_Pipeline/bulk_process.py /path/to/raw /path/to/output --config my_pipeline.toml -- --fusion-cell 0.001
```

---

## Options

| Option | Meaning |
|---|---|
| `--config FILE` | Settings file |
| `--dry-run` | List the sessions and the Fuse command, then stop |
| `--sessions 'PATTERN,…'` | Only sessions whose name matches, e.g. `'20261005_16*,2026100[67]_*'` |
| `--crop-only` | Crop but don't fuse |
| `--skip-fused` | Don't fuse a session again if its fused file exists |
| `--recrop` | Crop again even when a matching crop exists |
| `--cropped-dir DIR` | Keep the cropped scans here instead of `<output>/cropped`. Lets several output folders share one set of crops. |
| `--review-crops` | Show the crop preview for every scan (Enter, M, N, Esc as in Crop) |
| `--on-crop-fail skip\|keep\|manual` | What to do when a scan can't be cropped automatically |
| `--crop-margin PX`, `--frame-window N`, `--tag-order A,B,C,D` | Same as Crop's `--margin`, `--frame-window`, `--tag-order` |
| `--fuse-gui` | Open the Fuse viewer for each session |
| `--fuse-bin PATH` | Use a different `fuse_scans` program |
| `-v` | Also print Fuse's output to the terminal |

---

## Checking your results

1. Open `summary.csv`. Check that every session has a `fused` path. `skipped` and `skipped_scans` show scans left out and why (for example "only 1 tag(s) found").
2. For each session, read the end of `logs/.../<session>_fuse.log`. Check the `surface thickness` line and any `[!]` or `[AMBIGUOUS]` warnings (see [Fuse: checking your results](../Fuse/README.md#checking-your-results)).
3. Open a few fused clouds in a viewer.

To re-check the crops of one session by eye, run it again with `--sessions <name> --recrop --review-crops`.

## Known issues

| Problem | Workaround |
|---|---|
| "… exists and wasn't written by this pipeline" after a run was interrupted during cropping. `--recrop` doesn't help. | Delete that session's folder under `cropped/` and run again. |
| With no `rig-config` in `[fuse.params]` (the example has it commented out), Fuse has no rig geometry and alignment is less reliable. | Set `rig-config` as in the quick start. |
| Adding `qc`, `save-poses` or `auto-retry` to the Fuse options makes sessions that "need review" count as failed, and their fused file is deleted. | Leave these out of bulk runs, or run Fuse on those sessions by hand. |
| Handheld (`rs_handheld`) sessions are not found. | Crop and fuse them with the separate tools. |
| Very small `scan-voxel` / `fusion-cell` values (the example uses 0.5 mm) are slow and use a lot of memory. | Try 0.001–0.002 first. |
