# Bulk pipeline: technical reference

For developers. Usage is covered in [README.md](README.md).

## Code map

`bulk_process.py` holds everything. It imports `Processing/Crop/crop_pointclouds.py` (added to `sys.path`) and runs `Processing/Fuse/build/fuse_scans` as a subprocess. Neither tool is copied or changed.

| Part | Functions |
|---|---|
| Session discovery | `is_session`, `find_sessions`, `session_scans` |
| Settings | `CropSettings`, `FuseSettings`, `load_config` |
| Crop step | `crop_one`, `crop_session` |
| Fuse step | `fuse_session` |
| Driver | `parse_args`, `main` |

## Session discovery

- A folder is a session if it has a subfolder matching `_r<deg>` (regex `_r(-?\d+)(?:_|$)`) that has a tilt subfolder containing a `.ply`.
- `find_sessions` recurses from the source and stops at the first session level, so it never looks inside a session for more sessions.
- `session_scans` takes one PLY per tilt folder: `<tilt folder>.ply` if it exists, otherwise the only `.ply`. A folder with several PLYs and none matching that name is skipped with a warning. This matches the discovery in `Fuse/src/scan_discovery.cpp`, but is a separate implementation.
- Handheld sessions (`_c<N>` folders) don't match and are not processed.

## Settings and precedence

1. Defaults in `CropSettings` and `FuseSettings`.
2. The TOML file (`--config`):
   - `[crop]` keys map onto `CropSettings` fields (a `-` in a key becomes `_`).
   - `[fuse]` takes `binary`, `gui` and `params`.
   - Unknown sections or keys stop the run with an error.
3. Command-line crop options (`--crop-margin`, `--frame-window`, `--tag-order`, `--on-crop-fail`, `--review-crops`) and fuse options (`--fuse-bin`, `--fuse-gui`).
4. Everything after `--` is appended to the Fuse arguments last.

`FuseSettings.args()` turns `params` into flags:

- `true` gives a bare flag, `false` leaves the flag out, and a list repeats the flag.
- `rig-config` is resolved relative to the TOML file's folder.
- `--no-gui` is added unless `gui` is set.

## Crop step and cache

`crop_session(session, out_dir, settings, force)`:

1. If `out_dir/crop_settings.json` exists, matches `settings.cache_key()` and is marked `complete`, the stored scan list is returned and nothing is cropped.
2. Otherwise:
   - An existing `out_dir` is deleted, but only if it contains `crop_settings.json`. If it has no marker and is not empty, a `RuntimeError` is raised, to protect hand-made crops under `--cropped-dir`.
   - The tag layout is learned once per session (`learn_tag_layout`).
   - Each scan goes through `compute_auto_crop`. On `AutoCropError` it follows `on_fail`:
     - `skip`: the scan is left out;
     - `keep`: the original cloud is saved;
     - `manual`: the manual crop window opens.
   - With `review`, the preview opens for each scan.
   - Saved scans get `write_ply_like_original`, `copy_imu_file`, `write_tag_sidecar` (from the original cloud) and `copy_scan_metadata`.
3. `crop_settings.json` is written last, with `complete: true` and the per-scan results.

The cache key holds `CROP_VERSION` (1), `margin`, `frame_window`, `tag_order`, `on_fail`, `review` and `suffix`. It doesn't include the Crop code itself. After changing `crop_pointclouds.py` in a way that changes results, bump `CROP_VERSION` or use `--recrop`.

## Fuse step

`fuse_session` runs:

```
fuse_scans -o <out>/fused/<group>/<session>.ply --sessions <cropped session> <params…> --no-gui <extra…>
```

All output (stdout and stderr) goes to `logs/<group>/<session>_fuse.log`. The command line is the first line of the log. The last 15 lines are printed on failure. Only exit code 0 with the output file present counts as success. On any other exit code an output file that was written is deleted, so that a failed result never looks valid. A session needs at least 2 scans not marked `skipped`.

## summary.csv columns

| Column | Meaning |
|---|---|
| `session` | `<group>/<session>` |
| `scans` | Scans found |
| `cropped_auto`, `cropped_manual`, `uncropped`, `skipped` | Counts by crop result |
| `fused` | Path of the fused PLY relative to the output folder, empty if not fused |
| `status` | `ok`, the Fuse error, or why the session was not cropped or fused |
| `seconds` | Time for the session |
| `skipped_scans` | `scan (reason)` for each skipped scan |

The file is rewritten after every session.

## Known limitations

| # | Limitation |
|---|---|
| 1 | A crop interrupted after its folder was created leaves a folder without `crop_settings.json`. Every later run reports "wasn't written by this pipeline", including with `--recrop`. The folder must be deleted by hand. |
| 2 | Only `AutoCropError`, `QuitAll` and `RuntimeError` are handled in the crop step. Any other error stops the whole run. |
| 3 | The cache key doesn't include the Crop code version or the input files. |
| 4 | `pipeline_config.example.toml` has `rig-config` commented out. Without it, Fuse has no rig seeds, no tilt calibration and no rotation-direction stage. Its comment "Anything not set uses fuse_scans' own default (shown here)" no longer holds for `scan-voxel` and `fusion-cell`, which are set to 0.0005. |
| 5 | 0.5 mm `scan-voxel` and `fusion-cell` are finer than a single scan's point spacing (about 1 mm). Runs are slow and memory-heavy, and height-field cells hold about one sample per scan, so the trimmed mean has little to work with. |
| 6 | Fuse exit code 3 ("written, needs review") counts as a failure, and the output is deleted. It only occurs when `--save-poses`, `--load-poses`, `--qc` or `--auto-retry` is passed. |
| 7 | Exit code 0 counts as success whatever the registration quality. Quality has to be read from the logs. |
| 8 | With `on_fail = keep`, uncropped scans are fused together with cropped ones without a warning. |
| 9 | If the tag sidecar could not be written for a scan (for example an intrinsics mismatch), Fuse tries to locate the tags in the cropped cloud, where they have been cut away. |
| 10 | No timeout on the Fuse subprocess. |

### Investigating failed sessions

Commits `713bf4b` and `1e31b72` record failed outputs and wrong crops for the "small wave, 641 mm" sessions. The data and logs are not in the repository. The likely causes, in order:

1. a stale crop folder (limitation 1);
2. no rig config (limitation 4);
3. very fine voxel and cell sizes (limitation 5);
4. at 641 mm, the wave relief reaching the 25 px band used to fit the bed plane, which tilts the crop column ([Crop limitation 4](../Crop/TECHNICAL.md#known-limitations)), or tags near the image edge.

To check, run that session with `--recrop --review-crops`. Read the per-scan notes ("extrapolated N missing corner(s)", "couldn't fit the tag surface"), compare `edge_m` in `_tags.csv` with the printed tag size, and look in the Fuse log for `[!]` and `[rotation]` lines.
