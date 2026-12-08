# Capture

Records depth and colour from an Intel RealSense D456 camera. For every viewpoint it saves a point cloud, the AprilTags it found, and the camera's motion sensor (IMU) reading.

```
D456 camera (+ tilt mount)  ──►  rs_marker  ──►  session folder
                                                  ├── recording (.bag)
                                                  ├── point cloud (.ply)
                                                  ├── tag detections (.csv)
                                                  ├── IMU reading (.csv)
                                                  └── scan settings (scan_info.txt)
```

**Where it fits:** this is the first stage. The session folders it writes go to [Crop](../Processing/Crop/README.md), or straight into the [bulk pipeline](../Processing/Bulk_Process_Pipeline/README.md).

There are two capture programs:

| Program | Description |
|---|---|
| `rs_marker` | Captures depth scans when camera mounted to the aluminium frame with servo mount. The camera sits on the motorised tilt mount. It takes one scan at each tilt angle, then asks you to turn the rig by hand before the next set of tilts. |
| `rs_handheld` | Handheld scans. One continuous recording, press SPACE whenever you want to capture a point cloud from the current position. |

---

## Requirements

- Linux (Tested on Ubuntu 24.04.5 LTS and Fedora 45 workstation)
- Intel RealSense D456 on a USB 3 port
- For rig scans: the Arduino tilt mount, connected by USB
- librealsense2 2.57 or newer
- OpenCV 4.7 or newer, with the ArUco module
- g++ (C++17), make, pkg-config

**Ubuntu**

Add Intel's librealsense apt repository first, following [Intel's Linux install guide](https://github.com/IntelRealSense/librealsense/blob/master/doc/distribution_linux.md). Then:

```bash
sudo apt install build-essential pkg-config librealsense2-dev librealsense2-utils libopencv-dev libopencv-contrib-dev
```

**Fedora**

```bash
sudo dnf install gcc-c++ make pkgconf librealsense-devel opencv-devel
```

Check that the camera is visible:

```bash
rs-enumerate-devices --compact
```

## Build

Run from the `Capture/` folder:

```bash
make                 # build every program
make rs_marker       # or build just one
make clean           # remove all build output
```

The programs are written into `Capture/` itself, next to the `Makefile`.

---

## Quick start: a rig scan

From `Capture/`, with the camera and tilt mount plugged in:

```bash
./run rs_marker -D /path/to/data -n 30 -a 20 -s 5
```

This does the following:

1. Creates `/path/to/data/<date_time>/`.
2. Sends the mount to its home position (0°).
3. Takes a 30-frame scan at each tilt: 0°, +5°, +10°, +15°, +20°, then −5°, −10°, −15°, −20°.
4. Returns the mount to 0° and asks you to **turn the rig to the next rotation position and press Enter**. Type `q` then Enter instead to finish.
5. Repeats the tilt sweep for each rotation.

While it runs, two windows show the colour image with tags outlined and a colourised depth image. Press `q` in a window to end the current scan early.

> **Pass `-D`** to keep a scan session in folders. Without it, files go to the current folder (fine for `-id` / `-test`).

### Choosing rotations and tilts: view-order files

To fix which rotations are taken, in which order, and which tilts each one gets, put them in a text file and pass it with `-V` (`--view-order`):

```bash
./run rs_marker -D /path/to/data -n 30 -V view_orders/old_compare.txt
```

```
# rotation   tilts (scanned in this order)
-45          0 20 -20
45           0
135          0 20 -20
225          0
```

- One rotation per line, in the order you will turn the rig. The first number is the rotation (used in the folder name, e.g. `_r-45`), the rest are the tilts.
- A line with only a rotation gets the `-a` / `-s` sweep.
- `#` starts a comment. Tilts must be within ±60°. A rotation, or a tilt within one rotation, may only appear once.
- The prompt between rotations tells you which rotation comes next, and the run ends by itself after the last line.
- The file is checked before anything moves, and errors give the line number. A copy is saved in the session folder as `view_order.txt`.

Examples are in `view_orders/`: `old_compare.txt` (tilt sets at −45° and 135° plus flat scans at all four rotations, to compare with the old 4-rotation data) and `default_4rot.txt`.

### If the camera is unplugged

- **Between rotations** (at the "rotate the mount" prompt): plug it back in and press Enter. The program waits until the camera is back, lets it settle, re-applies all settings and continues. It warns if the camera came back on a USB 2 port.
- **During a scan**: the scan fails after about 5 s without frames. Its partial data is renamed to `<scan>_failed1` (or deleted if nothing was written), and the same tilt is scanned again once the camera is back. After 3 failures of one scan you are asked to retry, skip it (`s`) or finish (`q`).

### Quick start: a handheld scan

```bash
./run rs_handheld -D /path/to/data
```

Move the camera to a viewpoint, hold it still and press **SPACE** (or `c`). The program waits for a steady frame and then saves it. Repeat for each viewpoint, then press **q** (or Esc) to finish.

---

## Output

### rs_marker

Every run creates one **session**. Each rotation gets its own folder in the session, and each tilt angle gets its own folder in the rotation folder:

```
/path/to/data/
└── 20261005_143012/                          session    (date_time the run started)
    ├── 20261005_143012_r0/                   rotation 0°
    │   ├── 20261005_143012_r0_a0/            tilt 0°
    │   ├── 20261005_143012_r0_a5/            tilt +5°
    │   ├── 20261005_143012_r0_a-5/           tilt −5°
    │   └── ...
    ├── 20261005_143012_r45/                  rotation 45°
    └── ...
```

The rotation number is the **intended** angle: it goes up by 45 each time you press Enter, or comes from the view-order file (`-V`). Nothing measures the real angle, so turn the rig by exactly the planned amount.

Each tilt folder (for example `20261005_143012_r0_a5/`) contains:

| File | Contents |
|---|---|
| `<name>.bag` | The full recording: depth, colour, accelerometer and gyroscope. It can be replayed later. |
| `<name>.ply` | Point cloud of the best frame in the scan (the frame with the fewest missing depth pixels). Coordinates in metres, with colour. This is the file the rest of the pipeline uses. |
| `<name>_detections.csv` | One row per tag per frame: tag ID, centre and corner pixel positions, depth at the centre. |
| `imu_a<tilt>.csv` | Accelerometer (m/s²) and gyroscope (rad/s) reading taken with the best frame. Fuse uses it to measure the true tilt. |
| `scan_info.txt` | Every setting used for the scan: command line, camera serial number and firmware, lens calibration, all sensor options, tilt angle, best-frame number. |

`<name>` is the folder name, for example `20261005_143012_r0_a5`.

Recordings and point clouds are measured without any applied filters.

### rs_handheld

```
/path/to/data/20261005_150210/
├── 20261005_150210.bag                 whole recording
├── 20261005_150210_detections.csv      tags in every frame
├── imu_stream.csv                      every accelerometer/gyroscope sample
├── frames.csv                          frame number → timestamps, gyro rate, depth fill
├── scan_info.txt                       settings and a list of captures
├── 20261005_150210_c1/                 first capture (SPACE press)
│   ├── 20261005_150210_c1.ply
│   ├── 20261005_150210_c1_detections.csv
│   ├── 20261005_150210_c1_color.png
│   ├── imu_c1.csv
│   └── scan_info.txt
└── 20261005_150210_c2/ ...
```

---

## How it works

1. **Camera setup.** The program applies the camera configuration settings: the depth and RGB resolution (default 1280x720), the recording rate (default 30 fps), the visual preset (default `high_density`), depth units (default 0.1 mm), and thermal compensation.
2. **Live loop.** On each frame it:
   - Aligns depth image to RGB image.
   - searches the colour image for AprilTags (family 36h11) and writes each one to the detections file. If fewer tags than expected are found (default 4), it searches again on a copy with the lighting evened out, to cope with sun and shadow;
   - counts the depth pixels that have a valid reading.
3. **Best frame.** When the scan ends (after `-n` frames, `-d` seconds, or `q`), the frame with the most valid depth pixels becomes the point cloud. The IMU reading at the time of best frame is saved.
4. **Tilt sweep.** The tilt mount is driven over USB serial. It steps through 0°, the positive angles, then the negative angles, and returns to 0°.
5. **Settings record.** `scan_info.txt` is written from the camera's own read-back values, so it shows what was actually in effect.

More detail, including the detection tuning and the mount protocol, is in [TECHNICAL.md](TECHNICAL.md).

---

## Options

### rs_marker

| Option | Default | Meaning |
|---|---|---|
| `-D DIR` | — | Folder to create the session in. Use it for every real scan session. |
| `-n N` | no limit | Frames per scan. 25–30 is typical. |
| `-d SECONDS` | no limit | Stop each scan after this many seconds instead. |
| `-a DEG` | 0 | Largest tilt angle (maximum 60). With 0, only the 0° scan is taken. |
| `-s DEG` | 10 | Tilt step between scans. |
| `-noTilt` | off | No tilt mount: one scan per rotation, no Arduino needed. |
| `-V FILE` | — | View-order file: rotations and their tilts, in order (see above). Without it, rotations go 0, 45, 90, … until you type `q`. |
| `-nTags N` | 4 | Number of tags you expect to see. Set it to 0 to switch off the second, lighting-corrected search. |
| `-b START:END` | all frames | Only pick the best frame from frames START to END (counting from 0). Either end may be left out, e.g. `5:`. |
| `-r WxH` | 1280x720 | Resolution. |
| `--fps N` | 30 | Frame rate. |
| `-u METRES` | 0.0001 | Depth units (0.0001 = 0.1 mm). |
| `-p PRESET` | high_density | `default`, `high_density`, `high_accuracy`, `medium_density`, `hand`, `remove_ir_pattern` |
| `-debugTags` | off | Draw rejected tag candidates in red on the colour window. |
| `-id` | off | Tag check only (no depth, nothing saved): lists every tag ID it sees. Useful for checking that the tags are readable. |
| `-test` | off | Colour only: saves a video with the detected tags drawn on it. |
| `-h` | | Show the help text. |

### rs_handheld

| Option | Default | Meaning |
|---|---|---|
| `-D DIR` | current folder | Folder to create the session in. |
| `--steady RAD_S` | 0.05 | After SPACE, wait for a frame where the camera turns slower than this. 0 captures immediately. |
| `--steady-timeout S` | 1.5 | If no frame is steady enough within this time, save the steadiest frame seen. |
| `-r`, `--fps`, `-u`, `-p`, `-nTags`, `-debugTags` | | Same as rs_marker. |

---

## Checking your results

- **Tags.** In the colour window, decoded tags are outlined in green with their ID. Orange squares are tags that were found but could not be read. Before a session, `./run rs_marker -id -noTilt` shows which tags are readable in the current lighting.
- **Depth coverage.** The terminal prints `Holes:` (missing depth pixels) every 5 frames. Large numbers mean poor coverage: check the lighting, the distance, or reflections.
- **Afterwards.** Open a `.ply` in CloudCompare or MeshLab, or with `python ../Processing/view_point_cloud.py file.ply`. In `scan_info.txt`, check `best_valid_pixels` and `tilt_angle_deg`.
- **Tag summary.** `python tools/summarize_markers.py <name>_detections.csv` reports which frames saw the most tags.

---

## Other programs and scripts

These are not part of the main pipeline. They are kept for testing and for the record.

| Program / script | Purpose |
|---|---|
| `depth_quality` (`tools/Depth_Quality/`) | Measures depth accuracy and noise against a flat target. See [TECHNICAL.md](TECHNICAL.md#depth_quality). |
| `rs_record`, `rec_viewer`, `rs_clean`, `rgb_viewer`, `test_res` | Early recording and preview programs. |
| `tools/summarize_markers.py` | Summarises a detections CSV. |
| `tools/collect_plys.py`, `marker_points.py`, `plot_imu.py`, `plot_gyro_outliers.py`, `tabulate_data.py` | Batch helpers written for an earlier folder layout (one folder per recording, `imu.csv`). They don't read the current rotation/tilt layout. |
| `tools/view_point_cloud.py`, `tools/play_video.py` | Viewers for a `.ply` and for a `-test` video. |
| `run_both.sh` | Starts a lidar and the camera together. Contains paths for a different machine. |

---

## Known issues

| Problem | Workaround |
|---|---|
| rs_marker stops with a "Fatal error … /dev/serial/by-id" message when no mount is connected. | Use `-noTilt`, or plug in the mount. The mount is found automatically under `/dev/serial/by-id/` by the name "Arduino". |
| The `filter_chain` line in `scan_info.txt` lists depth filters. | No filters are applied in rs_marker. Ignore that line. rs_handheld does apply a temporal filter. |
| Recordings made before the switch to `.bag` are named `.db3`. | They are the same format. Rename them to `.bag` to replay them with librealsense 2.58 or newer. |

