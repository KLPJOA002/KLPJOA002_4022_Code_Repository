# Code repository for KLPJOA002 UCT final year project

This repository turns scans from an Intel RealSense D456 depth camera into measurements of surface roughness.

1. **captures** scans at multiple angles;
2. **crops** each scan to the bed, using AprilTag markers at its corners;
3. **fuses** all the scans into one point cloud of the surface;
4. **measures** roughness from that point cloud.

Extra tools measure the accuracy of the whole process on test objects of known shape, and were used to choose the camera and processing settings.

The physical setup (rig, markers, lighting) and the scanning procedure are covered in the separate SOP document.

## Contents

- [Folder structure](#folder-structure)
- [The pipeline](#the-pipeline)
- [One-time setup](#one-time-setup)
- [Worked example: from scan to roughness](#worked-example-from-scan-to-roughness)
- [Units and coordinates](#units-and-coordinates)
- [Glossary](#glossary)

---

## Folder structure

```
Code/
├── README.md                      this file
├── requirements.txt               Python packages for every Python tool
├── Capture/                       1. capture programs (C++): rs_marker, rs_handheld, depth_quality
├── Processing/
│   ├── Crop/                      2. crop each scan to the tagged area (Python)
│   ├── Fuse/                      3. align and fuse the scans of a session (C++)
│   ├── Bulk_Process_Pipeline/     2+3. crop and fuse many sessions in one go (Python)
│   ├── Rugosity_Metrics/          4. roughness measurements (Python)
│   ├── Evaluate/                  accuracy against a known test object (Python)
│   ├── Parameter_Sweep/           experiment: camera settings vs accuracy
│   ├── Filter_Sweep/              experiment: depth filter settings vs accuracy
│   ├── Combination_Sweep/         experiment: which tilts/rotations are worth scanning
│   ├── Height_Analysis/           script that gathers depth_quality results
│   ├── mesh_fused.py              turn a fused point cloud into a triangle mesh
│   └── view_point_cloud.py        simple point cloud viewer
└── report/                        technical audit of the code (October 2026)
```

Each tool folder has a **README.md** (how to use it) and a **TECHNICAL.md** (how it works in detail, for checking or developing the code).

---

## The pipeline

```
   ┌───────────┐     ┌──────────┐     ┌──────────┐     ┌──────────────────┐
   │  Capture  │ ──► │   Crop   │ ──► │   Fuse   │ ──► │ Rugosity_Metrics │
   │ rs_marker │     │          │     │          │     │                  │
   └───────────┘     └──────────┘     └──────────┘     └──────────────────┘
                     └─── Bulk_Process_Pipeline ───┘
                          (runs both for many sessions)

   Side branches:  Evaluate (accuracy on test objects)
                   Parameter_Sweep, Filter_Sweep, Combination_Sweep (setting choice)
```

| Stage | Tool | Input | Output |
|---|---|---|---|
| 1. Capture | [`Capture/`](Capture/README.md), `rs_marker` | N/A | A **session folder**: for every rotation and tilt, a point cloud (`.ply`), the full recording (`.bag`), tag detections (`.csv`), an IMU reading (`.csv`) and the settings (`scan_info.txt`) |
| 2. Crop | [`Processing/Crop/`](Processing/Crop/README.md) | A session folder | The same folder structure as capture, excluding the recording, and with each point cloud cropped to the area inside the tags (`_cropped.ply`), plus 3D tag positions (`_tags.csv`) |
| 3. Fuse | [`Processing/Fuse/`](Processing/Fuse/README.md) | A cropped session folder | One fused point cloud of the surface (`.ply`, metres), optionally with alignment records (`poses.json`, `qc.json`) |
| 2+3. Bulk | [`Processing/Bulk_Process_Pipeline/`](Processing/Bulk_Process_Pipeline/README.md) | A folder of session folders | One fused point cloud per session, a summary table and logs |
| 4. Roughness | [`Processing/Rugosity_Metrics/`](Processing/Rugosity_Metrics/README.md) | Fused point clouds | A results table (one row per scan and detrend method) and plots |
| Accuracy | [`Processing/Evaluate/`](Processing/Evaluate/README.md) | A scan and the test object's design file | Error in mm, error maps |
| Experiments | [`Parameter_Sweep`](Processing/Parameter_Sweep/README.md), [`Filter_Sweep`](Processing/Filter_Sweep/README.md), [`Combination_Sweep`](Processing/Combination_Sweep/README.md) | Test-object sessions | Rankings and plots of settings |

**For normal processing you need Capture, the bulk pipeline and Rugosity_Metrics.** Use Crop and Fuse on their own when you want to check or correct a session by hand.

---

## One-time setup

Install commands are given for Ubuntu (apt) and Fedora (dnf).

### 1. System packages

**Ubuntu.** Add Intel's librealsense apt repository first ([instructions](https://github.com/IntelRealSense/librealsense/blob/master/doc/distribution_linux.md)), then:

```bash
sudo apt install build-essential cmake pkg-config git python3 python3-venv \
    librealsense2-dev librealsense2-utils libopencv-dev libopencv-contrib-dev \
    libpcl-dev libjsoncpp-dev
```

**Fedora:**

```bash
sudo dnf install gcc-c++ make cmake pkgconf git python3 \
    librealsense-devel opencv-devel pcl-devel jsoncpp-devel
```

| Package | Needed by |
|---|---|
| librealsense2 (2.57 or newer) | Capture, Filter_Sweep decoder |
| OpenCV 4.7 or newer, with ArUco | Capture |
| PCL 1.10 or newer, jsoncpp | Fuse |
| CMake, a C++17 compiler | Capture, Fuse |
| Python 3.12 or newer | All Python tools |

### 2. Build the C++ programs

```bash
cd Capture && make && cd ..
cd Processing/Fuse && mkdir -p build && cd build && cmake .. && make -j$(nproc) && cd ../../..
```

### 3. Create the Python environment

All Python tools share one environment, created once at the repository root:

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

Activate it (`source .venv/bin/activate`) in every new terminal before running a Python tool. The commands in the tool READMEs assume it is active.

### 4. Check

```bash
rs-enumerate-devices --compact                   # camera is visible
./Processing/Fuse/build/fuse_scans --help        # Fuse is built
python Processing/Rugosity_Metrics/roughness_scans.py --help
```

---

## Worked example: from scan to roughness

Replace `/path/to/data` with where you keep the data. Run everything from the repository root unless stated otherwise.

**1. Capture a session** (camera and tilt mount connected):

```bash
cd Capture
./run rs_marker -D /path/to/data/raw -n 30 -a 20 -s 5
cd ..
```

After each set of tilts, turn the rig to the next rotation and press Enter. Type `q` and Enter after the last one. This creates `/path/to/data/raw/<date_time>/`.

**2. Crop and fuse** all sessions in `raw/`:

```bash
source .venv/bin/activate
cp Processing/Bulk_Process_Pipeline/pipeline_config.example.toml my_pipeline.toml
#   edit my_pipeline.toml: set  rig-config = "Processing/Fuse/src/rig_config.example.txt"
python Processing/Bulk_Process_Pipeline/bulk_process.py /path/to/data/raw /path/to/data/processed --config my_pipeline.toml
```

Check `/path/to/data/processed/summary.csv`. The fused clouds are in `/path/to/data/processed/fused/`.

**3. Measure roughness:**

```bash
cd Processing/Rugosity_Metrics
python roughness_scans.py --grid-mm 1 --edge-trim-mm 10 --detrend all \
    -o /path/to/data/roughness /path/to/data/processed/fused/
```

The results are in `/path/to/data/roughness/roughness_results.csv`, with plots for each scan in its own folder.

**The same steps by hand**, for one session, with a chance to inspect each crop and alignment:

```bash
python Processing/Crop/crop_pointclouds.py /path/to/data/raw/<session> /path/to/data/cropped/<session>
cd Processing/Fuse
./build/fuse_scans -o /path/to/data/fused/<session>.ply --sessions /path/to/data/cropped/<session> \
    --rig-config src/rig_config.example.txt --tag-align --no-roi
```

---

## Units and coordinates

- **Point clouds** (`.ply`) are in **metres** at every stage.
- **Reported measurements** (roughness, accuracy) are in **millimetres**.
- Point clouds from Capture are in the camera's frame: x to the right, y up, z pointing back towards the camera. Cropping keeps this frame. A fused cloud is in the frame of the first 0° tilt scan. Rugosity_Metrics levels each scan so that the bed is horizontal before measuring.
- Depth is recorded in steps of 0.1 mm.

---

## Glossary

| Term | Meaning |
|---|---|
| **AprilTag** | A printed black-and-white square marker with an ID that the camera can recognise. Four mark the corners of the bed. |
| **Point cloud** | A set of 3D points, each with a position (and here a colour), describing a surface. |
| **PLY** | The file format used for point clouds. Opens in CloudCompare or MeshLab. |
| **Session** | One capture run: all the scans of one bed, at every tilt and rotation. |
| **Scan** | The point cloud from one camera position (one tilt at one rotation). |
| **Tilt / rotation** | The two rig movements: the motorised tilt of the camera, and the hand-turned rotation of the rig (in 45° steps). |
| **IMU** | The camera's built-in accelerometer and gyroscope. The accelerometer shows which way is down, which gives the true tilt. |
| **Registration / alignment** | Moving scans so that they line up in one shared position. |
| **ICP** | Iterative closest point: a method that aligns two point clouds by repeatedly matching nearest points and moving one to reduce the gaps. |
| **Fusion** | Combining aligned scans into one point cloud, averaging where they overlap. |
| **Detrend** | Removing the large-scale slope or curve of the bed so that only roughness is left. |
| **Height map** | The surface as a regular grid of heights, like a raster image. |
| **Rugosity** | True surface area divided by flat (projected) area. 1 = perfectly flat. |
| **Sq** | Root-mean-square height of the surface about its mean: the standard roughness height. |
| **ISO 25178** | The international standard that defines areal surface roughness values (Sq, Sa, Sdr, …). |
| **RMSE** | Root-mean-square error: the typical size of the error. |
