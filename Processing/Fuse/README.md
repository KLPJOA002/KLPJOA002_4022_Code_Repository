# Fuse

Combines all the scans of one session, taken from different tilt and rotation angles, into a single point cloud of the surface. Parts hidden from one angle are filled in by another, and where scans overlap their measurements are combined into one surface.

```
cropped session folder  ──►  fuse_scans  ──►  <name>.ply   one fused point cloud
  (one point cloud per                         (+ optional poses.json / qc.json
   tilt and rotation)                            for checking and re-use)
```

**Where it fits:** after [Crop](../Crop/README.md), before [Rugosity_Metrics](../Rugosity_Metrics/README.md) or [Evaluate](../Evaluate/README.md). The [bulk pipeline](../Bulk_Process_Pipeline/README.md) runs Crop and Fuse together over many sessions.

---

## Requirements

- CMake 3.10 or newer and a C++17 compiler
- PCL 1.10 or newer (with its visualisation module)
- jsoncpp
- A display for the viewer. Not needed with `--no-gui`.

**Ubuntu**

```bash
sudo apt install build-essential cmake pkg-config libpcl-dev libjsoncpp-dev
```

**Fedora**

```bash
sudo dnf install gcc-c++ cmake pkgconf pcl-devel jsoncpp-devel
```

## Build

From `Processing/Fuse/`:

```bash
mkdir -p build && cd build
cmake ..
make -j$(nproc)
```

This creates `Processing/Fuse/build/fuse_scans`. The `build/` folder belongs to one machine. On a new computer, delete it and build again.

---

## Quick start

From `Processing/Fuse/`, fusing a session that has been through Crop:

```bash
./build/fuse_scans -o /path/to/fused/20261005_143012.ply \
    --sessions /path/to/cropped/20261005_143012 \
    --scan-voxel 0.0005 \
    --fusion-cell 0.0005 \
    --no-roi \
    --tag-align
```

A viewer opens and walks you through the stages (see [Using the viewer](#using-the-viewer)). Press **space** at each review to accept and continue. The fused cloud is written when the last stage finishes.

To run without the viewer, for example over many sessions or on a remote machine, add `--no-gui`.

To check which scans will be used before fusing:

```bash
./build/fuse_scans --list-only --sessions /path/to/cropped/20261005_143012
```

---

## Inputs

**A session folder** from Capture, or Crop's output for it. One or more sessions can be given after `--sessions`.

```
20261005_143012/
├── 20261005_143012_r0/
│   ├── 20261005_143012_r0_a0/   <scan>.ply or <scan>_cropped.ply,
│   ├── 20261005_143012_r0_a5/   imu_a<tilt>.csv, scan_info.txt,
│   └── ...                      <scan>_detections.csv, <scan>_tags.csv
└── 20261005_143012_r45/ ...
```

| File | Used for |
|---|---|
| The `.ply` in each tilt folder | The scan |
| `imu_a<tilt>.csv` | The real tilt angle, from gravity |
| `<scan>_tags.csv` (from Crop), or `<scan>_detections.csv` + `scan_info.txt` | Tag positions for `--tag-align` |
| Folder names `_r<deg>` and `_a<deg>` | Starting guesses for rotation and tilt |

Handheld sessions from `rs_handheld` (folders `<session>_c1`, `_c2`, …) are also accepted. See [Handheld sessions](#handheld-sessions).

**A rig config file** describes the rig: which camera axes tilt and rotation turn about, the rotation step, and the IMU orientation. `src/rig_config.example.txt` matches the current rig. Without it, every scan has to be placed from its shape alone, which is much less reliable.

## Outputs

| File | Contents |
|---|---|
| The `-o` file | The fused point cloud: x, y, z in metres, colour, and a surface normal for each point. Coordinates are those of the first 0° tilt scan. |
| `--save-poses poses.json` (optional) | Where every scan was placed and how well it fitted. Lets you fuse again later without re-aligning. |
| `--qc qc.json` (optional) | Quality report: per-scan checks and the fusion statistics. |

The terminal (or log) shows tables of every scan's alignment error and a fusion report.

---

## How it works

1. **Load.** Each scan is thinned to an even spacing (3 mm by default) and stray points are removed.
2. **Measure the tilt.** The IMU reading saved with each scan gives the true tilt of the camera from the direction of gravity. The servo doesn't always reach the angle it was sent to, so the measured angle is used. The program also finds where the tilt hinge sits relative to the camera.
3. **Work out the rotation.** The rig is turned by hand, so the direction of each turn is not recorded. With `--tag-align`, the tags measure each turn directly. Otherwise every combination of directions is tried and the one that fits best is kept.
4. **Coarse alignment.** Each scan gets a rough position from up to three competing guesses: the rig geometry, matching shape features, and (with `--tag-align`) the AprilTags. The guess that sits best on the scans already placed wins.
5. **Fine alignment.** ICP (iterative closest point) moves each scan in small steps until its surface lies on the others.
6. **Fuse.** The surface is divided into small cells. In each cell the heights from all scans are combined with a weighted, trimmed average. Scans that aligned well, saw the surface head-on, and were closer count for more, and a single badly placed scan is outvoted. A final smoothing pass and outlier removal give the output.

Details, measurements and design choices are in [TECHNICAL.md](TECHNICAL.md).

---

## Using the viewer

Every scan is drawn in its own colour. The list on the left shows each scan's status and alignment error. The keys for the current stage are always shown in the top-right corner of the window.

| Key | Action |
|---|---|
| **space** | Accept this stage and continue |
| Click a list row, or Up / Down | Select a scan |
| `i` | Show only the selected scan (press again to show all) |
| `v` / `a` | Hide or show the selected scan / show all |
| `d` | Leave the selected scan out of the fusion (press again to put it back) |
| Enter | Re-run the current stage for the selected scan |
| `z` | Re-run the coarse alignment for the selected scan |
| `t` | Flip the rotation direction of the selected scan's rotation group |
| `n` | Nudge mode: move the scan by hand (arrow keys, PageUp/PageDown, `,` `.` to rotate) |
| `k` | Fuse now with the current positions |
| `b` | Back to the previous stage |
| `m` | Hide or show the key list |
| `q` / Esc | Stop reviewing and finish with the current results |

The first window asks for a crop box for each scan. Press **space** to accept it, or `d` to keep the whole cloud. Add `--no-roi` to skip this, which is the usual choice for scans that have been through Crop.

---

## Common options

| Option | Default | Meaning |
|---|---|---|
| `-o FILE` | — | Output file (required) |
| `--sessions DIR …` | — | Session folder(s) to fuse |
| `--rig-config FILE` | none | Rig description. Use `src/rig_config.example.txt`. |
| `--tag-align` | off | Use the AprilTags to help place scans. Recommended. |
| `--no-gui` | off | Run without the viewer |
| `--no-roi` | off | Skip the crop-box step in the viewer |
| `--scan-voxel M` | 0.003 | Spacing each scan is thinned to on load, in metres. This limits the finest detail kept. |
| `--fusion-cell M` | 0.003 | Size of the output grid cells, in metres. This sets the number of output points. Keep it at or above `--scan-voxel`. |
| `--fusion-min-scans N` | 1 | Keep only surface seen by at least N scans. 2 removes noise but trims the outer edges. |
| `--mls-radius M` | 0.010 | Smoothing radius. Keep it a few times the alignment error, and well below the size of the features you want to measure. |
| `--save-poses FILE`, `--qc FILE` | — | Write the poses and the quality report |
| `--auto-retry` | off | Automatically retry scans that look misaligned |

All options are listed in [TECHNICAL.md](TECHNICAL.md#full-option-reference) and by `./build/fuse_scans --help`.

---

## Checking your results

- **Scan table.** After each alignment stage, every scan gets an `rmse` (mm) and an overlap %. Scans marked `!` fit clearly worse than the others. Inspect them with `i`.
- **Surface thickness.** The fusion report ends with `surface thickness X mm -> Y mm`. This is how far apart the overlapping scans were in each cell, before and after combining. The second number should be well below 1 mm. A large first number means some scans are offset from each other.
- **Warnings.** Lines starting with `[!]` mean two methods disagree about a scan's position. `[AMBIGUOUS]` on a rotation step means the direction could not be decided with confidence; check that group in the viewer and use `t` if it is wrong.
- **Exit code.** With `--save-poses`, `--load-poses`, `--qc` or `--auto-retry`, exit code 3 means the output was written but something needs review.
- **Look at it.** Open the output in CloudCompare or MeshLab. A doubled surface (two thin layers a few millimetres apart) means a scan was misplaced.

---

## Handheld sessions

For `rs_handheld` sessions there is no rig geometry, so each capture is placed by its tags:

```bash
./build/fuse_scans -o handheld.ply --sessions /path/to/cropped/handheld_session --tag-only --no-roi
```

Use `--tag-only` rather than `--tag-align`. A capture the tags can't place is left out instead of being guessed.

## Fusing again without re-aligning

Alignment is the slow part. Save the poses once, then fuse any subset of scans from them:

```bash
./build/fuse_scans -o all.ply --sessions S --rig-config src/rig_config.example.txt --tag-align --no-gui \
    --save-poses poses.json --qc qc.json
./build/fuse_scans -o subset.ply --sessions S --load-poses poses.json --scans r0_a0,r0_a5,r45_a0 --no-gui
```

Scan labels are the tilt folder names without the session prefix (`r45_a-5`).

---

## Known issues

| Problem | Workaround |
|---|---|
| A misspelt option is ignored without an error. | Check the settings printed at the start of the run. |
| On very flat surfaces a rotation group can end up turned by 90° or more. | Use `--tag-align`, check `[AMBIGUOUS]` and `[!]` warnings, and flip the group with `t`. |
| Sparse scans (many depth holes) drift during fine alignment. | Press `k` at the coarse review, or use `--no-refine`. |
| "CMakeCache.txt directory is different" when building. | Delete `build/` and build again. |
| Very small `--fusion-cell` / `--scan-voxel` values (below about 1 mm) make runs slow and memory-heavy. | Start with the defaults, then reduce gradually. |
