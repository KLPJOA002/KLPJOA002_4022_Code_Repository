# Capture: technical reference

For developers and for anyone who needs to know exactly what the capture programs do. Usage is covered in [README.md](README.md).

## Contents

1. [Code map](#code-map)
2. [rs_marker in detail](#rs_marker-in-detail)
3. [AprilTag detection](#apriltag-detection)
4. [File formats](#file-formats)
5. [Coordinate frames and units](#coordinate-frames-and-units)
6. [Tilt mount serial protocol](#tilt-mount-serial-protocol)
7. [rs_handheld in detail](#rs_handheld-in-detail)
8. [depth_quality](#depth_quality)
9. [Older programs](#older-programs)
10. [Python helper scripts](#python-helper-scripts)
11. [Build system](#build-system)
12. [Known limitations](#known-limitations)

---

## Code map

```
Capture/
├── Makefile                      builds every program in PROGRAMS
├── run                           launcher: ./run <program> [args]
├── run_both.sh                   starts a lidar and rs_marker together (machine-specific paths)
├── include/d456_recorder.hpp     small recording class used by rs_record
├── src/d456_recorder.cpp         its implementation (compiled once, linked into every program)
├── src/main.cpp                  entry point of the original recorder (not built by the Makefile)
├── programs/
│   ├── rs_marker/                main rig capture program
│   │   ├── main.cpp
│   │   └── mountSerial.{h,cpp}   Arduino tilt mount driver
│   ├── rs_handheld/main.cpp      handheld capture
│   ├── rs_record/ rec_viewer/ rs_clean/ rgb_viewer/ test_res/   older programs
├── rgb_test/main.cpp             colour stream test (not in the Makefile)
├── tools/
│   ├── Depth_Quality/            depth_quality.cpp (built separately) and a prebuilt binary
│   └── *.py                      helper scripts
├── More_Tools/                   unfinished scripts (readPlyGroup.py does not run)
├── Notes/error.txt, gdb_crash.log   debugging notes from a recorder crash
├── READMEdraft.md, processing.md    earlier documentation, kept for reference
```

---

## rs_marker in detail

### Run structure

```
parse arguments; load and check the view-order file (-V), print the plan
connect to the tilt mount (unless -noTilt), wait 2 s for the Arduino reset, home it
session = <-D>/<YYYYMMDD_HHMMSS>  (copy of the view-order file saved as view_order.txt)
loop over rotations (view-order lines, or 0, 45, 90, … until q):
    create <session>/<ts>_r<rotation>/
    for each tilt of this rotation:
        move the mount to the tilt (only if it is not already there)
        repeat until the scan succeeds:
            create <ts>_r<rotation>_a<tilt>/
            wait for the camera; start it, recording to <name>.bag
            frame loop until -n frames, -d seconds or 'q'
            export the best frame to <name>.ply and imu_a<tilt>.csv
            write scan_info.txt (read back from the live device)
            stop the camera (this closes the .bag)
            on any error: stop the camera, rename the folder to _failed<N>
            (or delete it if empty), then retry; every 3rd failure asks retry/skip/quit
    home the mount
    last view-order line → finish; otherwise prompt for the next rotation
    (Enter = continue, q = finish), then wait for the camera
home the mount
(an unexpected error anywhere homes the mount before exiting)
```

### Tilt sweep order

With limit `A` (`-a`, capped at 60) and step `s` (`-s`, minimum 1), the number of scans per rotation is `2·⌊A/s⌋ + 1`. The order is:

```
0, +s, +2s, …, +⌊A/s⌋·s,  −s, −2s, …, −⌊A/s⌋·s
```

This is the default for every rotation, and for view-order lines that give only a rotation. A view-order line with tilts uses those, in the order written. Each tilt is sent to the mount just before its scan, so the mount never goes beyond the requested tilts. After the last scan the mount is homed (sent to 0°) twice. With `-noTilt` the limit is forced to 0, so each rotation has a single scan at `a0`, and a view-order file with non-zero tilts is rejected.

### Rotation

The rig is rotated by hand. Without `-V` the program only counts presses of Enter: the rotation starts at 0 and goes up by 45 on each press. With `-V` the rotations come from the view-order file, in its order, and may be negative (`_r-45`). The rotation is used in the folder name (`_r0`, `_r45`, `_r-45`, …) and written to `scan_info.txt` as `rotation_deg`, along with `view_order` and `rotation_tilts_deg`. The real direction and size of each turn is not recorded. Fuse works the direction out from the data (see [Fuse TECHNICAL.md](../Processing/Fuse/TECHNICAL.md)).

### Camera configuration

`start_pipeline()`:

1. Uses one `rs2::context` and one `rs2::pipeline` for the whole run, restarted with `start()`/`stop()` for each scan. Creating a new pipeline for each scan builds up contexts on the same device, including the HID IMU, and crashes after a few scans.
2. Applies the depth settings **before** streaming, in this order: visual preset, then depth units, then thermal compensation on. The preset goes first because loading a preset overwrites other depth controls.
3. Enables depth (Z16), colour (RGB8), accelerometer and gyroscope. Recording is `cfg.enable_record_to_file(<name>.bag)`.
4. Registers a notification callback on every sensor. In librealsense 2.57 a recorder installs its own notification lambda and only removes it on teardown if a user callback exists. Without one, the lambda outlives the recorder and a later notification crashes the program. Registering a callback avoids this.
5. Reads back the depth scale after start and re-applies the settings if it doesn't match.
6. Retries the start up to 5 times, with a back-off of 0.5·attempt seconds. Before each attempt `wait_for_camera()` blocks until a device is visible, so a camera unplugged between rotations is picked up again when it is plugged back in. The shared context tracks hot-plug, and the settings are re-applied to the new device (a replugged camera loses them). After a reconnect it waits 3 s for the IMU to enumerate and warns if the USB type is not 3.x.

### Frame loop (normal mode)

For each frameset:

1. Keep the latest accelerometer and gyroscope samples.
2. Align depth to colour (`rs2::align(RS2_STREAM_COLOR)`). Depth pixels are re-projected into the colour camera, so a pixel `(u, v)` refers to the same point in both images.
3. `DepthFilters::process()`. All filters in this function are commented out, so it returns the aligned depth unchanged.
4. Detect tags in the grey colour image (see below) and write one CSV row per detection. The `depth_m` column is the aligned depth at the tag centre pixel.
5. Count valid (non-zero) depth pixels.
6. If the frame is inside the `-b` range and has more valid pixels than the best so far, keep it as the best frame. Its colour frame and the latest IMU samples are kept with it.

At the end of the scan the best frame is converted with `rs2::pointcloud` (`map_to(colour)`, `calculate(depth)`) and written with `export_to_ply`. When no frame fell inside the `-b` range, no PLY is written and `scan_info.txt` says so.

### Modes

| Mode | Streams | Saves |
|---|---|---|
| normal | depth, colour, accel, gyro | `.bag`, `.ply`, `_detections.csv`, `imu_a*.csv`, `scan_info.txt` |
| `-test` | colour | annotated `.mp4` (path from `-o`, default `detections_test.mp4`), detections CSV for the fixed `TARGET_IDS` list |
| `-id` | colour | nothing; prints each new tag ID seen |

`-o FILE` sets the recording name directly. With `-D` (the normal case) it is overwritten for each tilt folder.

---

## AprilTag detection

All detection code is in the block marked `MARKER DETECTION` in `programs/rs_marker/main.cpp`. `rs_handheld` has a copy of the same code, so a change in one must be made in the other by hand.

### Main detector (`detect_all_markers`)

OpenCV ArUco `ArucoDetector` with dictionary `DICT_APRILTAG_36h11`. All IDs are accepted. The parameters are tuned for outdoor light, sun and shadow:

| Parameter | Value | Purpose |
|---|---|---|
| `adaptiveThreshWinSizeMin/Max/Step` | 5 / 45 / 8 | Small windows keep small or distant tags. Large windows cope with strong brightness changes across a tag. |
| `adaptiveThreshConstant` | 5 | Keeps washed-out (grey) black borders. |
| `polygonalApproxAccuracyRate` | 0.05 | Looser outline fit for blurred or slightly bent edges. |
| `perspectiveRemovePixelPerCell` | 8 | More samples per bit when decoding. |
| `perspectiveRemoveIgnoredMarginPerCell` | 0.3 | Sample only cell centres. |
| `minOtsuStdDev` | 3.0 | Still attempt low-contrast tags. |
| `maxErroneousBitsInBorderRate` | 0.5 | Tolerate border bits flipped by a shadow edge. |
| `errorCorrectionRate` | 1.0 | Full 36h11 error correction. |
| `cornerRefinementMethod` | `CORNER_REFINE_SUBPIX` | Sub-pixel corners. |
| `minMarkerDistanceRate` | 0.02 | Keeps the white-margin outline and the black-border square apart. At the default value (0.125), only one of them reaches the rejected list, usually the margin, which then fails the border check. |

The tag centre is the intersection of the diagonals, which is correct under perspective. The average of the four corners is used only when the diagonals are almost parallel.

### Undecoded candidates

A square whose bits could not be decoded (for example because a shadow crosses it) is kept as `marker_id = -1`, `decoded = 0` if it passes every check below. The constants are at the top of the detection block.

| Check | Constant | Value |
|---|---|---|
| Convex quadrilateral | — | — |
| Longest/shortest side | `CAND_MAX_SIDE_RATIO` | ≤ 2.0 |
| Side length when no tag decoded | `CAND_MIN_SIDE_PX`, `CAND_MAX_SIDE_PX` | 15–400 px |
| Side length when tags decoded | `CAND_MEDIAN_SIDE_TOL` | median decoded side ± 50 % |
| Border contrast per side | `CAND_MIN_CONTRAST`, `CAND_MAX_BORDER_RATIO` | white margin − black border > 8 grey levels, and border < 0.75 × margin |
| Sides that must pass | `CAND_MIN_SIDES_PASS` | 3 of 4 |
| Data cells | `CAND_MIN_DATA_CELLS` | at least 4 white and 4 black cells (rejects solid dark blobs and shells) |
| Not a duplicate | `CAND_DEDUP_FRAC` | centre further than 0.5 × side from every kept detection |

For the border and data checks, the quad is warped to a 10×10 cell grid (`CAND_CELL_PX` = 8 px per cell): margin cell 0, border cell 1, data cells 2–7, border cell 8, margin cell 9.

### Second pass

If fewer than `-nTags` detections are found (default 4; 0 switches this off), detection runs again on a copy with the lighting evened out:

```
flattened = 128 · grey / (GaussianBlur(grey, σ = FLATTEN_SIGMA_PX = 30) + 1)
```

The blur is computed at quarter resolution for speed. Results are merged with the first pass. An undecoded candidate that decodes in the second pass is upgraded. `FLATTEN_USE_CLAHE = true` uses CLAHE instead. It is off.

### The fixed-ID detector

`detect_markers()` is only used in `-test` mode. It uses the older `cv::aruco::detectMarkers` function and keeps only `TARGET_IDS` = {0–7, 12–16, 93–95}.

---

## File formats

### `<name>_detections.csv`

```
timestamp_ms,frame,marker_id,cx,cy,depth_m,c0x,c0y,c1x,c1y,c2x,c2y,c3x,c3y,decoded
```

| Column | Meaning |
|---|---|
| `timestamp_ms` | Milliseconds since this scan started (host clock) |
| `frame` | rs_marker's own frame counter for the scan, starting at 0. This is not the device frame number. |
| `marker_id` | Tag ID, or −1 for an undecoded candidate |
| `cx, cy` | Tag centre, colour image pixels |
| `depth_m` | Depth at the centre pixel (metres), 0 if there is no reading |
| `c0x … c3y` | Corner pixels in OpenCV order (clockwise from the tag's top-left) |
| `decoded` | 1 = decoded, 0 = undecoded candidate |

Only frames with at least one detection produce rows.

### `imu_a<tilt>.csv`

One header row and one data row:

```
frame,timestamp_ms,accel_x,accel_y,accel_z,gyro_x,gyro_y,gyro_z
```

Accelerometer in m/s², gyroscope in rad/s, in the IMU's own axes. These are the most recent samples received before the best frame.

### `scan_info.txt`

`key: value` lines in sections:

| Section | Contents |
|---|---|
| (top) | `written`, `command`, `mode`, `session`, `view_order`, `rotation_deg`, `rotation_tilts_deg`, `tilt_enabled`, `tilt_angle_deg`, `tilt_limit_deg`, `tilt_step_deg`, `scan_attempt`, limits, `frames_captured`, `scan_duration_s`, file paths, `best_range`, `best_frame`, `best_timestamp_ms`, `best_valid_pixels` |
| `# requested` | resolution, preset, depth units asked for |
| `# device` | every `rs2_camera_info` field (name, serial, firmware, USB type, …) |
| `# streams (actual)` | format, rate and size of each stream, and the intrinsics: `stream.Color.intrinsics: fx=… fy=… ppx=… ppy=… model=… coeffs=…` |
| `# sensor options (actual)` | `depth_scale_m` and every option of every sensor, read back from the device |
| `# depth post-processing` | the options of the filter objects. The `filter_chain` line is out of date: no filters are applied in rs_marker. |
| `# tag detection` | `expected_tags` and every `CAND_*` / `FLATTEN_*` constant |

Fuse reads the colour intrinsics from this file.

### `<name>.ply`

Written by librealsense `export_to_ply`. Binary PLY with float32 `x y z` (metres) and uint8 `red green blue` for each pixel of the depth image, including pixels with no reading (at the origin). Downstream tools drop the zero points.

### `<name>.bag`

ROS1 bag (librealsense recorder format). It holds depth, colour, accelerometer and gyroscope, plus the device information and stream intrinsics. Playback: `realsense-viewer`, `rs2::config::enable_device_from_file`, or `pyrealsense2`. Older recordings named `.db3` have the same content. librealsense 2.58 and newer treat the `.db3` extension as rosbag2, so those files must be renamed to `.bag` before playback.

---

## Coordinate frames and units

- The camera optical frame is x to the right, y down, z forward (into the scene). After alignment, depth is expressed in the **colour** camera's optical frame.
- `export_to_ply` writes each point as **(x, −y, −z)**. The PLY coordinates are therefore x right, y up, z towards the camera. Crop accounts for this when it projects tag pixels into the cloud.
- Lengths are in metres. Depth units are 0.1 mm per count (`-u 0.0001`).

---

## Tilt mount serial protocol

`mountSerial` (in `programs/rs_marker/`):

- **Port:** the first entry in `/dev/serial/by-id/` whose name contains `Arduino`.
- **Settings:** 115200 baud, 8N1, raw mode.

| Command | Sent as | Meaning |
|---|---|---|
| Home | `H0` | Go to 0° |
| Set angle | `S%05.1f`, e.g. `S015.0`, `S-05.0` | Go to this tilt angle (degrees) |
| Get angle | `G` | Return the current angle |

The reply (up to 10 bytes) is printed to the terminal as `Received message: …`. The program does not check the reply or wait for movement to finish beyond the read. The sign convention of the angle and the firmware are defined by the Arduino sketch, which is not in this repository.

---

## rs_handheld in detail

- One pipeline runs for the whole session and records one `.bag`.
- **Depth filtering:** disparity transform, then a temporal filter (α 0.5, δ 50, persistence mode 1), then back to depth. The point clouds are therefore temporally smoothed, unlike rs_marker's.
- **IMU:** every accelerometer and gyroscope sample is written to `imu_stream.csv` (`stream,timestamp_ms,frame_number,x,y,z`) with device timestamps.
- **frames.csv:** one row per processed frame, with the host time, colour and depth device timestamps and frame numbers, mean gyro rate since the last frame, and depth fill fraction. It shares a time base with `imu_stream.csv`.
- **Steady capture:** SPACE or `c` arms a capture. The first frame whose mean gyro rate is below `--steady` (rad/s) is saved. If none comes within `--steady-timeout` seconds, the steadiest frame seen while armed is saved, and its `scan_info.txt` records `steady_timeout: 1`.
- **Capture folder:** `<session>_c<N>/` holds the PLY, that frame's detections, `imu_c<N>.csv` (same format as `imu_a*.csv`), the colour image as PNG (before the overlay is drawn), and a short `scan_info.txt`. The lens intrinsics are in the session's `scan_info.txt` one level up.
- The program checks that a camera is connected before it creates the session folder.

---

## depth_quality

`tools/Depth_Quality/depth_quality.cpp` measures depth quality against a flat target at a known distance and tilt, in the style of Intel's Depth Quality Tool. It is a single file and isn't in the Makefile.

Build (from `Capture/tools/Depth_Quality/`):

```bash
g++ -O2 -std=c++17 depth_quality.cpp -o depth_quality -lrealsense2 $(pkg-config --cflags --libs opencv4)
```

Typical run:

```bash
./depth_quality -H 1070 -p 0 -R 0 -L shade -n 300
```

### Main flags

| Flag | Meaning |
|---|---|
| `-H MM` / `-Z MM` | Ground-truth distance: perpendicular to the plane / along the optical axis |
| `-p DEG`, `-R DEG` | Camera pitch and roll relative to the plane (+ pitch: top of image farther; + roll: right of image farther) |
| `--gt-offset MM` | Added to measured distances (front glass to depth origin) |
| `-L TEXT`, `--lux V` | Trial label and measured illuminance (logged only) |
| `-r X,Y,W,H`, `--roi-pct P`, `--select-roi` | Region of interest (default: centred 40 %) |
| `--patch-size MM` (+ `--patch-outer`, `--patch-smooth`, `--patch-hyst`) | Track a fixed-size square of the target plane instead of a fixed pixel region |
| `-D DIR` | Output root (default `./dq_runs`) |
| `-d S`, `-n N` | Trial length |
| `--res`, `--fps`, `--preset`, `--emitter`, `--laser-power`, `--exposure` | Camera settings |
| `--filters`, `--min-dist`, `--max-dist` | Analyse post-processed depth instead of raw |
| `--ext EXT`, `-noRecord`, `-noColor`, `-noIMU` | Recording and streams (default extension `.bag`) |
| `--reprocess PATH` (+ `--show`, `--flip-pitch`, `--flip-roll`, `--all-frames`) | Re-analyse earlier recordings without a camera |

Between trials a prompt accepts `key=value` changes (`h=`, `z=`, `pitch=`, `roll=`, `lux=`, `label=`, `gt=none`, `roi=`, `patch=`, `emitter=`, `laser=`, `exposure=`). Enter repeats the last settings and `q` finishes. Keys in the image windows: `q`/Esc ends the trial, `r` re-selects the ROI, `s` saves PNG snapshots.

### Metrics (per frame, inside the ROI)

| Metric | Definition |
|---|---|
| Fill rate | % of ROI pixels with a depth reading |
| Z error | Measured depth minus the depth where the same pixel's ray meets the ground-truth plane: median, median %, mean, MAE, RMSE |
| Plane-fit RMS | RMS orthogonal distance from a least-squares (PCA) plane, mm and % of distance |
| Sub-pixel RMS | Plane-fit residual converted to disparity pixels |
| Fitted plane | Distance, pitch and roll of the fitted plane, and their errors against ground truth |
| Temporal noise | Per trial: median over ROI pixels of each pixel's standard deviation over time |

### Outputs

```
<dir>/<YYYYMMDD_HHMMSS>/
├── summary.csv                              one row per trial (means and standard deviations)
└── <ts>_t<n>_h<mm>_p<pitch>_r<roll>[_label]/
    ├── <trial>.bag                          recording
    ├── <trial>_metrics.csv                  one row per frame (37 columns)
    └── trial_info.txt                       settings, intrinsics, summary
```

Reprocessing writes to `<dir>/<ts>_reprocess/` and mirrors the original layout. Settings precedence is: defaults < the original `trial_info.txt` < command line. By default only the frames analysed in the original run are re-analysed (matched by device timestamp).

`Processing/Height_Analysis/Copy_Trial_Files.sh` copies the CSV and `trial_info.txt` files out of a run tree for analysis elsewhere.

---

## Older programs

These come from the earlier recording code and are kept for testing.

| Program | Usage | What it does |
|---|---|---|
| `rs_record` | `./run rs_record [file.bag] [seconds]` | Records depth and colour with the `D456Recorder` class (defaults `d455_record.bag`, 30 s). |
| `rgb_viewer` | `./run rgb_viewer` | Live colour preview, `q` to quit. |
| `rec_viewer` | `./run rec_viewer [-o file.bag] [-d seconds]` | Records with a live depth/colour preview and IMU statistics. |
| `rs_clean` | `./run rs_clean [-o file.bag] [-d seconds]` | Simpler recorder with a live display. |
| `test_res` | `./run test_res` | Streams depth and both infrared images at 1280×720, 15 fps, for 150 frames, and reports dropped frames. |

`D456Recorder` (`include/d456_recorder.hpp`, `src/d456_recorder.cpp`) runs the acquisition in its own thread for a fixed time, with the high-density preset.

---

## Python helper scripts

These scripts were written for the earlier layout, where each recording was one folder `<YYYYMMDD_HHMMSS>/` with `<ts>.bag`, `<ts>.ply`, `<ts>_detections.csv` and `imu.csv`. They don't recognise the current `_r<rot>/_a<tilt>/` layout or the `imu_a<tilt>.csv` name without changes.

| Script | Usage | What it does |
|---|---|---|
| `summarize_markers.py` | `python tools/summarize_markers.py file_detections.csv [--top N]` | Lists the frames with the most tags visible. Works with current files. |
| `collect_plys.py` | `python tools/collect_plys.py SRC [DST] [--types bag ply detections imu] [--mode copy\|symlink\|move] [--flat] [--prefix-parent]` | Gathers files from many recordings into one folder per type. Without `DST`, writes `<SRC>_collected/{ply,detections,imu}/` and `<SRC>_raw/` (bags). |
| `marker_points.py` | `python tools/marker_points.py RAW_DIR COLLECTED_DIR [--format csv\|ply]` | Re-samples depth at each tag centre from the bag and writes 3D tag positions. It matches device frame numbers against rs_marker's own frame counter, and it uses the depth frame where the PLYs are in the colour frame, so its positions don't line up with current PLYs. |
| `plot_imu.py` | `python tools/plot_imu.py BAG_DIR [--graphs-dir D] [--csv-dir D]` | One accelerometer/gyroscope plot (PNG) and one CSV per bag. |
| `plot_gyro_outliers.py` | `python tools/plot_gyro_outliers.py CSV_DIR [--out D] [--threshold Z]` | Flags gyro outliers (modified z-score, default 3.5) across the CSVs written by `plot_imu.py`. |
| `tabulate_data.py` | `python tools/tabulate_data.py SRC [--out file.csv]` | One metadata row per recording from bag headers (needs `rosbags`). Expects `collect_plys.py` to have been run first. |
| `view_point_cloud.py` | `python tools/view_point_cloud.py file.ply` | Point cloud viewer with colour and depth-crop controls. A newer copy is in `Processing/view_point_cloud.py`. |
| `play_video.py` | `python tools/play_video.py file.mp4` | Plays a `-test` video: space pauses, arrow keys step, `q` quits. |

---

## Build system

- `make` builds `PROGRAMS` (`rs_record rgb_viewer rec_viewer rs_clean test_res rs_marker rs_handheld`). Each program is linked from every `.cpp` in `programs/<name>/` plus `src/d456_recorder.cpp`. Object files go to `build/`, and executables to `Capture/`.
- `make check-deps` (run by `make`) checks that librealsense2 can be found.
- **Adding a program:**
  1. Create `programs/<name>/main.cpp`.
  2. Add `<name>` to `PROGRAMS` in the Makefile.
  3. For extra libraries, add `<name>_EXTRA_CFLAGS := $(shell pkg-config --cflags <lib>)` and `<name>_EXTRA_LIBS := $(shell pkg-config --libs <lib>)`.
  4. Run `make <name>`, then `./run <name>`.
- **librealsense in a non-standard location:**
  ```bash
  make CXXFLAGS="-std=c++17 -O2 -Iinclude -I/opt/librealsense2/include" \
       LIBS="-L/opt/librealsense2/lib -lrealsense2 -lpthread"
  ```
- **`./run`** checks that the program has been built and runs it with the given arguments. It doesn't set `LD_PRELOAD`. On Ubuntu with snap, if a program fails at start with a missing `__libc_pthread_init` symbol, prefix the command with `LD_PRELOAD=/lib/x86_64-linux-gnu/libpthread.so.0`.

---

## Known limitations

| # | Limitation |
|---|---|
| 1 | rs_marker without `-D` writes its files to the current folder with no session folders. |
| 2 | Tilt is on by default. Without an Arduino the program stops at start-up unless `-noTilt` is given. |
| 3 | Rotation is not measured. The `_r` number is the planned rotation (Enter presses × 45, or the view-order file), whatever the real turn was. |
| 4 | The mount reply is not checked and the program doesn't confirm that movement has finished before the next scan starts. |
| 5 | The `filter_chain` line in `scan_info.txt` lists filters that are not applied. |
| 6 | rs_marker and rs_handheld each have their own copy of the detection code. |
| 7 | `export_to_ply` writes points with no depth reading (at the origin). Downstream tools remove them. |
| 8 | Repeated recording start/stop in one process has crashed in librealsense 2.57 (`gdb_crash.log`). The single-context and notification-callback changes above are the workaround. |
| 9 | The Python helper scripts in `tools/` target the earlier folder layout (see above). `More_Tools/readPlyGroup.py` has a syntax error. |
| 10 | `run_both.sh` has paths for another machine. |
| 11 | The colour stream's distortion is applied in opposite directions by `rs2::pointcloud` in librealsense 2.57 and 2.58. Point clouds from rs_marker built against 2.58 differ in x and y from those built against 2.57: about 0.1 mm near the image centre, up to 2.7 % in the corners. Crop detects either convention. See [Filter_Sweep TECHNICAL.md](../Processing/Filter_Sweep/TECHNICAL.md#deprojection). |
