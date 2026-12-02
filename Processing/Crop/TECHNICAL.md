# Crop: technical reference

For developers. Usage is covered in [README.md](README.md).

## Contents

1. [Code map](#code-map)
2. [Automatic crop step by step](#automatic-crop-step-by-step)
3. [Camera model and intrinsics](#camera-model-and-intrinsics)
4. [Tag sidecar](#tag-sidecar)
5. [Manual crop](#manual-crop)
6. [Constants](#constants)
7. [Output format](#output-format)
8. [Use as a library](#use-as-a-library)
9. [Known limitations](#known-limitations)

---

## Code map

Everything is in `crop_pointclouds.py`:

| Section | Main functions |
|---|---|
| File discovery and copying | `find_ply_files`, `find_imu_file`, `find_detections_file`, `copy_imu_file`, `copy_scan_metadata` |
| Intrinsics | `find_color_intrinsics`, `read_color_intrinsics` (ROS1 bag or rosbag2 SQLite), `read_scan_info_intrinsics`, `match_intrinsics_to_cloud` |
| Projection | `_ply_to_camera`, `project_to_pixels`, `pixel_rays`, `_distort`, `_undistort` |
| Detections | `load_detections`, `read_imu_frame`, `collect_tags`, `learn_tag_layout`, `TagLayout` |
| Crop geometry | `compute_crop_quad`, `complete_square`, `_slots_without_layout`, `_drop_interior`, `shrink_quad`, `fit_plane`, `intersect_rays`, `prism_crop`, `compute_auto_crop` |
| Tag sidecar | `median_tag_corners`, `_lsq_plane`, `locate_tags_3d`, `write_tag_sidecar` |
| GUI | `preview_auto_crop`, `manual_crop` (Open3D visualisers), `crop_point_cloud` |
| Output | `write_ply_like_original` |
| CLI | `main` |

---

## Automatic crop step by step

`compute_auto_crop(pcd, ply_path, input_dir, layout, args)`:

1. **Exported frame.** `read_imu_frame` reads the `frame` column of `imu_a<tilt>.csv`. That is rs_marker's frame counter for the best frame, the same counter used in the detections CSV.
2. **Tags near that frame.** `collect_tags` takes the detections from frames within `--frame-window` of the exported frame, nearest first. Each decoded ID is kept once, from its nearest frame. Undecoded squares (`marker_id = -1`) are de-duplicated by position.
3. **Layout.** `learn_tag_layout` (run once per input folder) looks at every frame in the session where exactly four tags are decoded. From those frames it gets:
   - the clockwise order of the IDs (the most common cycle, unless `--tag-order` is given);
   - the ratio of square size to tag size;
   - the side-length ratios of the inner-corner quad, used when only two corners are known.
4. **Slots.** With a known order, decoded tags go into their corner slots. Undecoded squares fill a slot only if their centre lies within `UNDECODED_MATCH_FRACTION` (0.35) × side of where that tag is expected. With no known order, slots are assigned from geometry (`_slots_without_layout`). A square inside the triangle of three others is dropped as a false detection (`_drop_interior`).
5. **Quad.** The inner corner of each tag is the tag corner nearest the centre of the square. `complete_square` fills missing corners:
   - 3 known corners: parallelogram completion;
   - 2 known corners: a square or rectangle built on the shared side or on the diagonal, using the learned aspect ratio;
   - fewer than 2: `AutoCropError`.
6. **Margin.** `--margin` moves each vertex that many pixels towards the quad centroid.
7. **Intrinsics.** `find_color_intrinsics` returns the colour intrinsics, and `match_intrinsics_to_cloud` checks that they belong to this cloud (see below).
8. **Surfaces.** The cloud is converted to camera coordinates and projected to pixels. Two RANSAC planes are fitted (`segment_plane`, inlier distance 5 mm, 3 points, 500 iterations):
   - **surface**: points in a band `PLANE_BAND_PX` (25 px) wide just inside the quad;
   - **tag plane**: points on the tags themselves (falls back to the surface plane).
   Each plane is oriented so that the camera is on its positive side.
9. **Column.** The quad's pixel rays are intersected with the tag plane, giving four 3D corners. `prism_crop` keeps every point whose projection along the surface normal falls inside those corners. The column has no height limit.
10. **Fallback.** If no surface plane can be fitted (fewer than `MIN_PLANE_POINTS` inliers), the crop is the camera's view through the quad (a frustum), and a note says so.
11. **Sanity check.** Fewer than `MIN_AUTO_CROP_POINTS` (1000) kept points raises `AutoCropError`.

Any `AutoCropError` sends the scan to the manual crop, unless the caller (for example the bulk pipeline) handles it differently.

---

## Camera model and intrinsics

### Where the intrinsics come from

In order of preference:

1. a `.bag` or `.db3` file in the scan folder;
2. any `.bag` or `.db3` elsewhere under the input folder (same camera and stream settings are assumed);
3. `scan_info.txt` in the scan folder, then in each parent folder up to the input folder (rs_handheld writes it at session level).

Two recording formats are read without librealsense:

- **ROS1 bag:** the records are parsed directly. Only uncompressed chunks are read. The first message on a topic ending in `Color_0/info/camera_info` gives the intrinsics.
- **rosbag2 SQLite:** read with `sqlite3`. The intrinsics come from the CDR-encoded string message.

### Frame convention

`export_to_ply` writes **(x, −y, −z)** of the colour optical frame. `_ply_to_camera` multiplies by (1, −1, −1) to get back to the optical frame (x right, y down, z forward). Outputs are written back in the original PLY frame.

### Distortion

`_distort` follows librealsense's `rs2_project_point_to_pixel` (Brown-Conrady, with the tangential terms applied to the radially scaled coordinates). `_undistort` inverts it by 20 fixed-point iterations.

### Checking the intrinsics match the cloud

Every point in a RealSense cloud comes from one integer pixel. `match_intrinsics_to_cloud` projects a sample of up to 50 000 points with each distortion direction (`forward`, `inverse`, `none`). It keeps the direction with the smallest RMS distance to the nearest integer pixel. A residual above `MAX_GRID_RESIDUAL_PX` (0.15 px) means the intrinsics belong to another stream setting, and the auto crop is refused.

---

## Tag sidecar

`write_tag_sidecar` runs on the **original** cloud, because the crop removes the tags. `locate_tags_3d`:

1. For each decoded ID, takes the median of its corner pixels over all frames. The camera is still during a scan, so this only removes detector jitter.
2. Selects cloud points that project inside the tag, shrunk to `TAG_INNER_SCALE` (0.7) about its centre so that edge pixels mixing tag and background are left out.
3. Fits a least-squares plane (SVD), keeps points within max(3 mm, 2.5 × RMS), and fits again.
4. Intersects each corner pixel's ray with that plane.

A tag is skipped (with a reason printed) when it has fewer than 30 depth points, when its depth is not planar, or when its plane is edge-on to the camera.

This mirrors `locateTags()` in `Fuse/src/tag_alignment.cpp`. The two must be kept in step. The C++ version reads intrinsics from `scan_info.txt` only and always uses forward distortion.

---

## Manual crop

`manual_crop` uses two Open3D windows:

1. `VisualizerWithEditing` for Shift+click point picking. The bounding box of the picked points becomes the starting box. With fewer than 2 points, the box from the automatic crop (if any) or a default centred box is used.
2. `VisualizerWithKeyCallback` with a red `LineSet` box. The box can be moved and resized along the PLY axes. The step size changes with 7/8.

The box is axis-aligned in the PLY frame (the camera frame), not to the bed.

---

## Constants

At the top of `crop_pointclouds.py`:

| Constant | Value | Meaning |
|---|---|---|
| `UNDECODED_MATCH_FRACTION` | 0.35 | Max distance (× square side) of an undecoded square from an expected tag position |
| `MIN_AUTO_CROP_POINTS` | 1000 | Fewer kept points means the auto crop failed |
| `MAX_GRID_RESIDUAL_PX` | 0.15 | Max pixel-grid residual for intrinsics to be accepted |
| `PLANE_BAND_PX` | 25 | Width of the band used to fit the bed surface |
| `PLANE_INLIER_DIST_M` | 0.005 | RANSAC inlier distance |
| `MIN_PLANE_POINTS` | 500 | Minimum points and inliers for a plane |
| `TAG_INNER_SCALE` | 0.7 | Part of each tag used for its plane |
| `TAG_MIN_PLANE_POINTS` | 30 | Minimum depth points on a tag |
| `TAG_PLANE_INLIER_M` | 0.003 | Minimum inlier distance for a tag plane |

---

## Output format

- **`<scan>_cropped.ply`:** binary PLY, float32 `x y z` and uint8 `red green blue`, written with Open3D's tensor API. Open3D's legacy writer saves float64, which PCL-based tools (Fuse) don't read correctly.
- **`<scan>_tags.csv`:**
  ```
  marker_id,corner,x,y,z,frames,plane_rms_m,edge_m
  ```
  Four rows per tag (corner 0–3, in detection order). Coordinates are in metres in the PLY frame. `frames` is the number of frames the tag was decoded in, `plane_rms_m` is the RMS of the tag plane fit, and `edge_m` is the mean edge length of the located tag (useful to check against the printed tag size).

---

## Use as a library

`Bulk_Process_Pipeline/bulk_process.py`, `Parameter_Sweep` and `Filter_Sweep` import this file by adding `Processing/Crop` to `sys.path`. They call `compute_auto_crop`, `learn_tag_layout`, `write_ply_like_original`, `copy_imu_file`, `write_tag_sidecar`, `copy_scan_metadata`, `preview_auto_crop` and `manual_crop`. Changing these signatures affects those tools.

---

## Known limitations

| # | Limitation |
|---|---|
| 1 | The camera is assumed to be still during a scan (frame window and median corners). |
| 2 | Layout learning needs at least one frame with exactly four decoded tags. Otherwise slots are guessed from geometry. |
| 3 | Aspect ratios are learned in image space and pooled over all scans of a session, although perspective changes with tilt. Corners extrapolated from two tags in a strongly tilted view can be off. |
| 4 | If the object's relief reaches the 25 px band, the bed plane can tilt and the column walls tilt with it. |
| 5 | The column has no height limit. Stray points directly above or below the bed are kept. |
| 6 | The frustum fallback gives a view-dependent boundary. With `--auto-accept` (and in the bulk pipeline) it is saved without anyone seeing the preview. |
| 7 | RANSAC is not seeded, so repeated runs can give slightly different crops. |
| 8 | `shrink_quad` moves vertices along the diagonals, so `--margin` moves the edges by about margin/√2 px. |
| 9 | The crop quad uses single-frame corners while the sidecar uses the median over all frames. |
| 10 | Only uncompressed ROS1 bag chunks are read for intrinsics. |
| 11 | `rename_ply.sh` overwrites an existing file of the target name without asking. |
| 12 | Errors other than `AutoCropError` (for example an IMU CSV without a `frame` column) stop the whole run. |
