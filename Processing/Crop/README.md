# Crop

Cuts each scan's point cloud down to the area inside the four corner AprilTags. The table, the tags and everything outside the bed are removed, so only the surface you want to measure is left.

```
session folder from Capture  ──►  crop_pointclouds.py  ──►  cropped session folder
  <scan>.ply                                                  <scan>_cropped.ply
  <scan>_detections.csv                                       <scan>_tags.csv
  imu_a<tilt>.csv, scan_info.txt, .bag                        + copies of the IMU, detections and scan_info files
```

**Where it fits:** after [Capture](../../Capture/README.md), before [Fuse](../Fuse/README.md). The [bulk pipeline](../Bulk_Process_Pipeline/README.md) runs this step for you on many sessions at once. Use Crop on its own when you want to check or correct crops one by one.

---

## Requirements

- The shared Python environment (see the [root README](../../README.md#one-time-setup)). Crop uses `numpy` and `open3d`.
- A display, for the preview and manual crop windows. Not needed with `--auto-accept` or `--tags-only`, unless an automatic crop fails.

## Quick start

From the repository root, with the shared environment active:

```bash
python Processing/Crop/crop_pointclouds.py /path/to/data/20261005_143012 /path/to/cropped/20261005_143012
```

For each scan, a preview window shows the proposed crop:

| Key | Action |
|---|---|
| **Enter** | Accept the crop and save |
| **M** | Reject it and crop by hand |
| **N** | Don't crop; save the original cloud |
| **Esc** | Stop the whole run |

To accept every automatic crop without looking:

```bash
python Processing/Crop/crop_pointclouds.py /path/to/session /path/to/output --auto-accept
```

Scans that cannot be cropped automatically still open the manual window.

---

## Inputs

A session folder from Capture (or any folder above several sessions). Every `.ply` under it is processed. For the automatic crop, each scan folder needs:

| File | Used for |
|---|---|
| `<scan>.ply` | The point cloud to crop |
| `<scan>_detections.csv` | Where the tags are in the image |
| `imu_a<tilt>.csv` (or `imu_c<N>.csv`) | Which frame the point cloud came from |
| `<scan>.bag`, or `scan_info.txt` | The colour camera's lens calibration. Any recording in the session will do. |

Handheld sessions from `rs_handheld` work the same way.

## Outputs

The output folder mirrors the input folder structure. Each scan folder gets:

| File | Contents |
|---|---|
| `<scan>_cropped.ply` | The cropped point cloud: same coordinates as the original, metres, with colour |
| `<scan>_tags.csv` | 3D position of each tag's four corners, measured on the **uncropped** cloud. Fuse uses it for tag-based alignment (`--tag-align`). |
| `imu_a<tilt>.csv`, `<scan>_detections.csv`, `scan_info.txt` | Copied from the input so that Fuse finds them |

`rename_ply.sh` removes the `_cropped` suffix from every file in a folder, if a later tool needs the original names:

```bash
bash Processing/Crop/rename_ply.sh /path/to/cropped
```

---

## How it works

1. **Find the tags.** It reads the frame number of the saved point cloud from the IMU file, then looks up the tags detected in that frame. Tags seen within 15 frames either side fill in any that flickered out.
2. **Work out the corners.** The crop boundary runs through the **inner corner** of each of the four tags, so the tags themselves are cut away. If one or two tags are missing, the missing corners are estimated from the others, using the tag layout learned from frames in the session where all four were seen.
3. **Find the bed surface.** It fits a flat plane to the points just inside the boundary.
4. **Cut a column.** Everything inside a column standing upright on that plane, with the tag square as its footprint, is kept. Objects standing above the bed are kept at any height.
5. **Record the tags.** Before cropping, it measures the 3D corners of every tag and writes them to `<scan>_tags.csv`.

If the automatic crop isn't possible (no tag detections, fewer than two tags, no lens calibration, or fewer than 1000 points left), the manual crop opens instead.

Details are in [TECHNICAL.md](TECHNICAL.md).

### Manual crop

**Window 1: mark the box.** Shift + left-click two points at opposite corners of the region to keep. Shift + right-click undoes the last point. Close the window (Q or Esc) when done.

**Window 2: adjust the box.** A red box is drawn over the cloud.

| Keys | Action |
|---|---|
| Left / Right, Down / Up, PageDown / PageUp | Move the box along x, y, z |
| 1 / 2, 3 / 4, 5 / 6 | Shrink / grow along x, y, z |
| 7 / 8 | Smaller / bigger step size |
| R | Reset the box |
| Enter | Crop and save |
| N | Save the original, uncropped cloud |
| Esc | Stop the whole run |

---

## Options

| Option | Default | Meaning |
|---|---|---|
| `--auto-accept` | off | Save automatic crops without showing the preview. |
| `--no-auto` | off | Always crop by hand. |
| `--margin PX` | 0 | Pull the boundary this many image pixels further in from the tags' inner corners. A negative value moves it outwards. |
| `--frame-window N` | 15 | How many frames either side of the saved frame to search for missing tags. |
| `--tag-order A,B,C,D` | learned | Clockwise order of the four corner tag IDs as seen by the camera, e.g. `6,5,2,4`. Only needed if the session never shows all four tags at once. |
| `--skip-existing` | off | Skip scans that already have a cropped output. |
| `--suffix TEXT` | `_cropped` | Text added to output file names. |
| `--tags-only` | off | Don't crop: only write the `_tags.csv` files and copy the metadata. |

---

## Checking your results

- In the preview, the kept points are in colour, the removed points are dimmed, and the boundary is green. The boundary should sit just inside the four tags.
- The terminal prints notes for each scan: which tags were used, how many corners were estimated, and the height of the tags above the bed. "extrapolated 2 missing corner(s)" means the crop is a guess and should be looked at.
- Open a few `_cropped.ply` files in a viewer to confirm the whole bed is present.

## Known issues

| Problem | Workaround |
|---|---|
| "intrinsics … don't match this cloud" | The recording found belongs to a different camera setting. Make sure the scan's own `.bag` or `scan_info.txt` is in its folder. |
| The crop is tilted or cuts into the surface when the bed is very uneven near the tags | Use `--margin` to move the boundary inwards, or press M and crop by hand. |
| A session where the four tags are never all visible in one frame | Give `--tag-order` explicitly. |
