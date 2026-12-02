# Fuse: technical reference

For developers and for anyone who needs to understand or tune the registration and fusion. Usage is covered in [README.md](README.md).

## Contents

1. [Pipeline stages](#pipeline-stages)
2. [Build notes](#build-notes)
3. [Scan discovery](#scan-discovery)
4. [Rig geometry and the rig config file](#rig-geometry-and-the-rig-config-file)
5. [Tilt: measured from the IMU](#tilt-measured-from-the-imu)
6. [Flat scenes and alignment scores](#flat-scenes-and-alignment-scores)
7. [Rotation direction](#rotation-direction)
8. [AprilTag coarse alignment](#apriltag-coarse-alignment)
9. [Handheld captures](#handheld-captures)
10. [Other input modes](#other-input-modes)
11. [Register once, fuse many](#register-once-fuse-many)
12. [Viewer](#viewer)
13. [Fusion: reconciling overlaps](#fusion-reconciling-overlaps)
14. [Output density](#output-density)
15. [Tuning notes](#tuning-notes)
16. [Full option reference](#full-option-reference)
17. [Output format](#output-format)
18. [Code map](#code-map)
19. [Known limitations](#known-limitations)

---

## Pipeline stages

The run is organised as explicit stages, not one scan-at-a-time loop:

```
load ─> tilt calibration ─> rotation direction ─> coarse-align (all) ─> review ─> refine (all) ─> review ─> fuse
                                                       ^        │              │
                                                       └────────┴──────────────┘
                                            re-run, exclude, nudge or flip, then look again
```

1. **Load** — every PLY is read, optionally cropped to a region of interest,
   voxel downsampled and outlier filtered. Raw clouds are dropped after this
   (a re-crop reloads from disk) so a large session doesn't sit in RAM.
2. **Tilt calibration** — measures where the tilt head's axis actually is
   relative to the camera (see below). Skipped when no tilt axis is
   configured.
3. **Rotation direction** — works out which way the rig was actually turned
   at each rotation step (see below). Skipped when no rotation axis is
   configured or there is only one rotation folder.
4. **Coarse alignment (batch)** — every scan gets a coarse pose, each aligned
   against the map accumulated from the scans before it. Two hypotheses
   compete: the rig-geometry seed (from the folder's tilt/rotation angles) and
   an FPFH+RANSAC feature match. Whichever actually sits better on the map
   wins — a rig seed is scored, not trusted, so a wrong axis or sign shows up
   as a low overlap score instead of silently poisoning the result. With
   `--tag-align` a third hypothesis, from the rig's AprilTags, joins them
   (see below).
5. **Review** — per-scan alignment error (rmse and overlap fraction) for the
   whole batch at once. Select problem scans, exclude them, nudge them by
   hand, or re-run just those, then move on.
6. **Fine registration (batch)** — point-to-plane ICP refines every scan
   against the accumulated map, with progress shown as it goes.
7. **Review again** — same table, now with ICP fitness. Loop back to re-run
   coarse or fine for any scan that still looks wrong.
8. **Fuse** — overlapping scans are *reconciled* into a single surface
   rather than concatenated (see below), then outlier filtered and given
   normals.

Because each new scan registers against the *accumulated* map rather than
only its predecessor, drift stays lower as more views are added.

## Build notes

The build defaults to Release. An unoptimised build ran the same 28-scan
session about 6x slower with identical output, because PCL's registration
code is compiled into this program and inherits its flags. Use
`cmake -DCMAKE_BUILD_TYPE=Debug ..` when you need a debugger. An existing
build directory configured without a type switches to Release on the next
`cmake ..`.

The `build/` folder is not in git: CMake writes absolute paths into it, so every
machine must create its own. If you copied or moved a build folder from another
computer and get errors like *"CMakeCache.txt directory is different"* or
*"source does not match the source used to generate cache"*, delete it and
configure again:

```bash
rm -rf build && mkdir build && cd build && cmake .. && make -j$(nproc)
```

## Scan discovery

Three levels: a **session folder** (named by date/time), containing one
**rotation subfolder** per rig rotation setting (`..._r<deg>`), each
containing one **tilt subfolder** per tilt angle (`..._r<deg>_a<deg>`),
holding a single PLY (the "best frame" for that rotation+tilt). Pass each
session folder on the command line — if you only ever scan in one session,
that's just one path:

```bash
./fuse_scans -o fused.ply --sessions scan_sessions/20260909_143000
```

Multiple date_time session folders (e.g. separate scanning runs of the same
object) can be passed together too — everything under every session folder
gets discovered and fused into one cloud.

The discoverer locates the PLY inside each tilt subfolder (it prefers a file
named exactly `<subfolder>.ply`, and falls back to whatever single `.ply` it
finds otherwise — it'll warn you if a subfolder has zero or more than one
candidate). Rotation angle is parsed from each rotation subfolder's name via
`_r<number>`, tilt from each tilt subfolder's name via `_a<number>` (both
handle negative angles like `_a-5`); if a name doesn't match, that scan is
still included, just without that metadata.

Scans are then reordered so a 0° tilt scan seeds the reference frame and
everything else comes in ascending `|tilt|` — this registers far more
reliably than fusing in arbitrary directory order, since each new scan is
closer in angle (and therefore overlap) to what's already merged.

Sanity-check the directory layout before running the full fusion:

```bash
./fuse_scans --list-only --sessions scan_sessions/20260909_143000
```

## Rig geometry and the rig config file

**If you know which axis your rig tilts/rotates about** (recommended — much
more robust than blind feature matching, especially on scenes without
strong geometric structure), pass them and the parsed angles become direct
ICP seeds instead of relying on FPFH+RANSAC:

```bash
./fuse_scans -o fused.ply --sessions scan_sessions/20260909_143000 --tilt-axis x --rotation-axis z
```

Flip `--tilt-sign -1` / `--rotation-sign -1` if angles come out rotated the
wrong way. The config file below sets the same values, and also covers rotation
folders whose names don't carry an angle.

Without `--rig-config`, `--tilt-axis` or `--rotation-axis`, the rig is unknown: there are
no rig seeds, and the tilt calibration and rotation-direction stages are skipped.
Every scan is then placed by FPFH+RANSAC (and tags, with `--tag-align`) alone.

If you know your rig's approximate step sizes, seed both the tilt *and*
rotation components directly instead of relying on feature matching for
either. The way to do this so it's easy to change later (without touching
code or CLI flags each time) is a small config file:

```bash
cp rig_config.example.txt my_rig.txt   # edit tilt/rotation axis, sign, step
./fuse_scans -o fused.ply --rig-config my_rig.txt --sessions scan_sessions/20260909_143000
```

```
# my_rig.txt
tilt_axis = x
tilt_sign = 1
rotation_axis = z
rotation_step_deg = 45
rotation_sign = 1
compose_tilt_first = true
```

- **Tilt** and **rotation** both still come from the actual subfolder names
  when present (`..._a<deg>`, `..._r<deg>`) — the config just says which
  axis each rotation is about.
- If a *rotation* subfolder's name doesn't carry a parseable `_r<deg>`
  token, it falls back to `rotation_index * rotation_step_deg`, numbering
  rotation folders in the order they're found *within each session*
  (resetting per session) — this is the "I know it's roughly 45 degrees per
  step" case, no folder renaming required. Tilt has no equivalent
  fallback — it's assumed each tilt subfolder is always explicitly named.
- Edit the file and rerun any time your rig calibration changes — nothing
  to recompile. Individual values can still be overridden per-run with
  `--tilt-axis`, `--tilt-sign`, `--rotation-axis`, `--rotation-step-deg`,
  `--rotation-sign` on top of whatever the config file sets, useful for
  quickly testing a different step size without editing the file.
- `compose_tilt_first` controls how the two rotations combine (tilt applied
  in the frame that then gets rotated, vs. the reverse) — the default
  matches a tilt head mounted on a turntable. If seeded fitness scores are
  consistently *worse* than running without seeding at all, flip this
  before assuming your angles are wrong.
- These are still just ICP seeds, not exact poses — rough rig geometry
  (a few degrees off) is normally fine, since ICP only needs to land within
  `icp_max_correspondence_distance` of the true alignment.

## Tilt: measured from the IMU

**Rig geometry.** The tilt stage is at the base; the rotating mount sits on
it; the camera sits on that. So the camera-to-world rotation is
`R_tilt(a) · R_rot(θ)` — the tilt is applied *outside* the rotation, and its
axis is fixed in the **world**. In the camera's own frame the tilt axis
therefore turns with each rotation step, which is exactly what the IMU shows:

| group | tilt axis in camera frame |
|---|---|
| r0 | (0.707, 0.707, 0) |
| r45 | (1.000, 0.000, 0) |
| r90 | (0.707, −0.705, 0) |
| r135 | (0.000, −1.000, 0) |

45° apart, one per rotation step. **A single `--tilt-axis` cannot describe
this** — it is correct for at most one group. (This corresponds to
`compose_tilt_first = false`; the old default of `true` models the opposite
arrangement, a tilt head mounted on a turntable.)

The mount also doesn't reach the angle it is told: commanded 15° came out as
13.6°–17.4° depending on the group, and individual steps ranged 0.6×–1.24×.

**So the tilt is measured, not assumed.** The capture writes an
`imu_a<angle>.csv` beside every scan holding that frame's accelerometer
reading. While the rig is still that is purely gravity, and tilting the
camera swings gravity across the frame *by exactly the tilt angle, about
exactly the tilt axis*. The tilt seed is the minimal rotation carrying a
scan's gravity onto its rotation group's reference gravity — no assumption
about which camera axis the hinge lies on, and none that the servo arrived
where it was sent. The minimal rotation is the physically correct choice
here, not merely the convenient one: a horizontal hinge axis is perpendicular
to gravity, which is precisely that rotation.

Gravity fixes two of the three rotation degrees of freedom. The third —
rotation *about* gravity — is the turntable, which leaves gravity unchanged
and is resolved separately.

### The IMU is not necessarily in the point cloud's frame

The accelerometer reports in the camera's **depth** frame, but a PLY need not
be written in that frame. The RealSense **Viewer** exports an OpenGL-style
frame with y and z negated. Applying a correct rotation in the wrong basis
produces an error that is invisible at small tilts and ruinous at large ones
— which looks exactly like a miscalibrated rig, and was the real cause of
high-tilt scans failing to register here.

You can see it in the data without any registration at all: the surface sits
at *negative* z in the PLY, while a stationary accelerometer reads specific
force pointing up at −z, meaning the camera's +z points down, toward the
surface. Both cannot be true in one frame.

The calibration measures the relationship from the data, trying the four
rotations a depth export realistically uses and scoring how well each makes the
tilted scans line up:

```
[tilt] testing how the IMU frame relates to the point clouds:
         identity (depth frame)    score 0.0614
         Rx180 - y,z negated       score 0.0143
         Ry180 - x,z negated       score 0.0770
         Rz180 - x,y negated       score 0.0627
[tilt] using Rx180 - y,z negated
```

Measured directly on one real session, residual against the reference scan:

| IMU → cloud frame | a−15 | a−10 | a+10 | a+15 |
|---|---|---|---|---|
| identity | 61.3 | 42.0 | 47.7 | 75.6 mm |
| **Rx180 (y,z negated)** | **14.3** | **7.4** | **12.1** | **18.0 mm** |
| Ry180 | 77.0 | 56.4 | 63.3 | 86.9 mm |
| Rz180 | 62.7 | 45.6 | 48.0 | 71.4 mm |

Only rotations are considered; a mirrored frame would flip handedness and
break far more than the tilt seed.

#### The frame is a rig constant: `imu_frame` (default `rx180`)

**Default behaviour changed (2026-10-16).** The frame is now taken from the
rig geometry, `imu_frame = rx180` (rig config key, or `--imu-frame
identity|rx180|ry180|rz180|auto`), instead of being chosen by the measurement
above on every run. The IMU is fixed to the camera, so the frame cannot differ
between sessions, and the measurement cannot reliably tell identity from
Rx180: calibration only uses the reference's rotation group, where the two
differ by a turn about the hinge axis itself (see "indistinguishable" below)
and score within a fraction of a percent of each other.

Within that one group the choice does not matter. Every other rotation group
sees the hinge along a different camera axis, so there the wrong frame gives
every tilted scan a wrong seed (20-37% overlap instead of ~90%). ICP then slides
it onto a parallel layer a few mm below the true surface, and that ghost layer
survives fusion. That is what happened at Big_Wave 763 and 933 mm, the only two
of the twelve 3D_Error sessions where the tie broke towards identity:

| Big_Wave, all 44 scans | identity (old auto pick) | Rx180 |
|---|---|---|
| 763 mm acc_rmse / z bias | 3.87 / −7.29 mm | 1.57 / −0.28 mm |
| 763 mm surface thickness (before → after) | 2.21 → 2.11 mm | 1.15 → 0.10 mm |
| 763 mm flagged scans | 25 | 0 |
| 933 mm acc_rmse / z bias | 3.53 / −5.91 mm | 2.31 / −0.53 mm |

The calibration still runs and still reports its own pick. When that pick
differs from the rig's frame it warns, and uses the rig's frame:

```
  [!] tilt calibration would pick identity (depth frame) (score 0.0022) but the rig's IMU frame
      is Rx180 - y,z negated (score 0.0022) - using the rig's; the two are effectively tied here
```

A warning with a large score gap means the rig's frame really is wrong for this
camera or export. Check it, and set `imu_frame` (or `--imu-frame auto`) to
match. `--imu-frame auto` restores the old per-run choice.

### Lever arm

If the camera sits off the tilt axis, tilting swings the optical centre
through an arc rather than spinning it in place, and a seed that rotates
about the camera origin is wrong by `|(I-R)p|`, where `p` is the offset to
the axis — an error growing with `sin(tilt)`.

The IMU gives the rotation but says nothing about `p`, so the pivot is found
by **search**: coarse-to-fine over the plane perpendicular to the hinge,
minimising the alignment score of the tilted calibration scans. Only two of
its three components are searched — sliding the pivot *along* the hinge
changes nothing, so that direction is a flat valley.

**Keep `--tilt-pivot-range` (default 0.12 m) near the physical truth.** When
the real lever arm is short the score surface is nearly flat in the pivot, so
a wide search does not merely waste time — it wanders off and returns a large,
meaningless offset. On a rig whose tilt axis sits close to the camera face the
search correctly reports a lever arm of about a centimetre; given a half-metre
range to play with, the same data produced a spurious 0.7 m. Set
`--tilt-pivot x,y,z` (or `tilt_pivot` in the rig config) to skip the search
entirely if you know the value.

The frame and the pivot are resolved **together**, not one after the other.
Each frame candidate gets its own pivot search before the candidates are
compared, because with a long lever arm the pivot error dominates the residual
and comparing frames at a zero pivot compares nothing but noise.

Where no IMU reading is available the older commanded-angle path applies
instead, estimating `p` by solving `(I-R)p = t` across the lowest-tilt scans.
**That fit is only adopted if it actually explains the motion** — one that
leaves most of the error unaccounted for is not a measurement, and adopting it
anyway replaces a mildly wrong seed with a confidently wrong one.

### Reading the calibration report

```
[tilt] resolving the IMU-to-cloud frame and the tilt pivot together
         identity (depth frame)  score 0.0650   pivot (-0.084, 0.085, -0.002)
         Rx180 - y,z negated     score 0.0038   pivot (-0.008, -0.009, 0.000)
         Ry180 - x,z negated     score 0.0663   pivot (0.118, 0.121, -0.076)
         Rz180 - x,y negated     score 0.0407   pivot (0.072, -0.076, 0.167)
[tilt] using Rx180 - y,z negated with pivot (-0.008, -0.008, 0.004) m
```

A large gap between the winner and the rest means the frame is settled. The
reported **lever arm** should match your rig: if you know the camera sits
close to the tilt axis and the report claims half a metre, the search range is
too wide, not the rig surprising you.

Two conventions are sometimes reported as **indistinguishable**: conjugating
a rotation by a flip about its own axis leaves it unchanged, so when the hinge
lines up with a camera axis those candidates describe the reference's rotation
group equally well. They do **not** describe the other rotation groups
equally well, which is why the frame now comes from the rig geometry rather
than from this measurement (see above).

## Flat scenes and alignment scores

A sand surface viewed from above is a height field, not a general 3D scene,
and that changes what "well aligned" means. The nearest point to a sheet of
points is close **no matter how you slide or spin that sheet within its own
plane**, so nearest-neighbour scoring is nearly blind to in-plane error: a
badly rotated scan still reports a small rmse and a high overlap fraction.
This is worth knowing independently of any one feature — it means a good-looking
rmse on a flat scene is not on its own evidence that a scan is placed correctly.

So the pipeline fits the scene's dominant plane once, and if the
out-of-plane spread is under `planarity_threshold` of the in-plane spread it
switches to a height-field metric: both clouds are binned into cells on the
plane and their mean heights compared cell by cell. Getting the rotation
wrong now means the relief no longer lines up, which this sees immediately.
The console says which metric is in use:

```
[scene] planarity 0.065  - flat scene: scoring alignments as a height field, since
                           nearest-neighbour distance cannot see in-plane error here
```

On a flat scene this metric is behind the rmse and overlap figures in the
coarse and refine tables, and behind the per-scan confidence fusion uses.
Whether a coarse pose is accepted at all still uses nearest-neighbour overlap,
because that is a question of coverage - how much of the scan has map surface
nearby - and the height comparison only looks where the clouds already
overlap. Moving refined scans by known amounts on a real session shows the
difference: a 5 mm in-plane slide raised the height-field score by 36%, the
nearest-neighbour score by only 16%.

## Rotation direction

The capture rig names every rotation folder with a positive angle
(`_r0`, `_r45`, `_r90`, ...) regardless of which way you physically turned
the mount, so the folder names alone can't tell a clockwise sweep from an
anticlockwise one. This used to need a manual flag you had to remember after
the fact. It is now inferred automatically.

**Why not from the IMU?** Because nothing captured can answer it:

- Rotation is about the **gravity axis**, and the accelerometer only ever
  measures gravity — which is unchanged by a rotation about itself. The
  stored `accel` is therefore invariant to exactly the thing we want to know.
  (It *does* constrain tilt, which is about a horizontal axis.)
- The gyro could answer it if integrated *through* the turn, but the
  recorder is stopped while you turn the mount by hand, so the one stored
  gyro sample is taken stationary and reads ~zero.

**What is decisive is the geometry.** Guessing the wrong direction for a
45° step puts the scan 90° away from the truth. Every combination of
per-step directions is scored as a whole and the best-fitting arrangement
kept — not each step settled greedily before looking at the next, because on
a flat scene an individual step is often close to a coin toss while the whole
sequence is not: a wrong early step makes every later one fit worse, and only
a joint search can see that.

Candidates are scored as **raw seeds**, with no ICP settling, which is
deliberate. On a near-planar scene ICP has three barely-constrained degrees
of freedom, so letting a *wrong* direction settle lets it slide into a
plausible-looking fit and beat the right one — this was observed on real
data, where settling picked the wrong direction for two of three steps.

```
[rotation] 20260101_000000_r45: -45 deg (cumulative -45)
           chosen rmse=0.98mm/100%  rejected rmse=5.11mm/67%  margin=87%
```

The **margin** is per step, and asks the question that actually matters for
that step: how much worse does the whole arrangement get if just this one is
flipped? (Comparing against the runner-up arrangement instead would make even
a well-determined early step look like a coin toss, since two arrangements
differing only in the last step share every earlier placement and score almost
identically.)

On scenes with real 3D structure the margin lands in the 85–99% range. On flat
sand it can be as low as a few percent even when the answer is right — the
evidence genuinely is thin there. Anything below `direction_ambiguous_margin`
(default 15%) is flagged `[AMBIGUOUS]`, which means *verify this visually*,
not *this is wrong*.

Direction is resolved **per rotation step**, not per session, and the angles
are cumulative: `_r90` only means 90° if every step before it went the same
way. Since you turn the mount by hand at each step, you can reverse partway
through a session, and that is handled — a session recorded as `r0, r45, r90`
where you turned forward and then back resolves to `0°, +45°, 0°`.

If the automatic result is wrong or ambiguous, select any scan from that
rotation group in the viewer and press **`t`** to flip it. Because the angles
are cumulative, flipping one step shifts that group *and every later one*,
and all of them are re-aligned.

With `--tag-align`, groups the tags can place have their angle measured from
the tags instead, and skip this search — see *Tags set the rotation* below.

Pass `--no-rotation-direction` to skip inference and trust the recorded
angles as-is. `--rotation-sign` and `--reverse-rotation` still work and set
the starting assumption, but they are no longer the way to handle this —
inference overrides them per group.

## AprilTag coarse alignment

The tags around the rig are fixed in the world, and `rs_marker` logs every
detection beside the scan as `<scan>_detections.csv`. A tag that two scans
both see is four exact point correspondences between them, which fixes the
relative pose outright — including the in-plane slide and spin that a flat
sand surface leaves the geometric methods nearly blind to.

With `--tag-align`, at load time each scan's tags are placed in 3D:

1. corner pixels are the per-tag median over every decoded frame (undecoded
   `marker_id = -1` rows are ignored);
2. the raw PLY is projected back into the colour image using the colour
   intrinsics from `scan_info.txt` (the PLY is depth-aligned-to-colour, in
   librealsense's `(x, -y, -z)` export frame), and a plane is fitted to the
   points inside each tag;
3. each corner is where its pixel's ray meets that plane.

This runs on the *uncropped* cloud, so an ROI that cuts the tags away does not
lose them. The `[tags]` line per scan reports each tag's edge length — it
should match your printed tag size, and agree across scans — and its plane
rms.

Tag poses are then solved from the tags alone, independent of the seeds:
starting from the reference scan's tags, each round places the scan sharing
the most tags (at least `--tag-min-shared`, default 1) with those already
placed, and adds its tags to the set. A scan a wrong seed has misplaced can
therefore never drag the tag poses with it.

When the scans have IMU gravity readings, the tag fit takes each scan's
*tilt* from its IMU seed and solves only the turn about vertical plus the
translation. The two tags a scan sees usually lie nearly in a line, so tilt
about that line would rest on each 80 mm tag's own plane, which depth noise
leaves uncertain by a degree or two; the IMU measures tilt far better. The turn
about vertical — which the IMU cannot see and a flat surface barely constrains
— is what the tags measure best. On the Small_Wave test session this took the
tag poses from 1–2.5° off the final ICP poses to 0.2–0.6°.

During coarse alignment the usual seed / FPFH choice runs unchanged first,
then the tag pose is scored with the same metric and kept only if it fits the
surface better. The coarse table's `coarse` column says which hypothesis won
(`seed`, `fpfh` or `tags`). A tag fit whose corners still disagree by more than
`--tag-max-rmse` (default 10 mm) is not trusted. Scans with no detections
file, or no chain of shared tags back to the reference, are aligned exactly as
without the flag.

If the tag pose and the chosen pose differ by more than 10°, a `[!]` warning
names the rotation group. That is not imprecision — one of them is wrong — and
on a near-flat scene the surface score may not be able to tell which; a group
whose scans split between `tags` and `seed` at such an angle ends up fused in
two orientations. Check it in the viewer and flip the group with `t`.

Tags only seed the coarse pose; ICP still does the fine registration.

### Tags set the rotation

With `--tag-align`, the rotation-direction stage asks the tags first. For each
rotation group whose scans could be placed by tags, the angle is *measured*:
the median, over the group's scans, of the turn between the tag pose and the
folder-angle seed. That angle replaces the folder's, and the group is left out
of the surface-based direction search. The tags are fixed in the world, so this
is an observation rather than an inference — it is not limited to ±one folder
step, and it is not fooled by a surface that looks alike after a 90° turn. On
the Small_Wave session the surface search put r90 at 0°; the tags measured
−90°, and they also caught r135, which was really a turn back to −45° (+45 in
this pipeline's sign convention).

The rotation report marks such groups `tags`, with the spread of the per-scan
measurements in the margin column. Groups no tag chain reaches still go
through the usual search, starting from the tag-measured groups around them.
Pressing `t` on a tag-measured group overrides it and falls back to the folder
step, reversed.

### Cropped scans: the tag sidecar

The crop tool (`Processing/Crop/crop_pointclouds.py`) cuts the tags out of the
cloud, so a cropped scan cannot have its tags measured here. Instead the crop
tool measures them on the original cloud, with the same method, and writes
`<scan>_tags.csv` beside each cropped PLY (plus copies of `*_detections.csv`
and `scan_info.txt`). The crop keeps the cloud's frame, so those corners are
valid for the cropped cloud. `fuse_scans` reads the sidecar whenever one is
present (logged as `[tags] ... (from sidecar)`), and otherwise measures the
tags from the cloud itself.

```
python3 crop_pointclouds.py <session> <cropped_out>        # crops + sidecars
python3 crop_pointclouds.py <session> <cropped_out> --tags-only   # backfill
./fuse_scans -o fused.ply --sessions <cropped_out> --tag-align ...
```

`--tags-only` writes only the sidecars and copies, with no cropping and no
windows — use it on folders cropped before the sidecar existed (point
`<cropped_out>` at the same output root so the files land beside the crops).

## Handheld captures

`--sessions` also reads handheld sessions recorded with `Capture/rs_handheld`:
no rig, one recording, one `<session>_c<N>` folder per SPACE press. A folder is
treated as handheld when its immediate subfolders match `<session>_c<N>`
(`capture_pattern` in a rig config) and hold a PLY. Both layouts work:

```
<session>/<session>_c<N>/<session>_c<N>.ply            raw capture
<dir>/<session>_c<N>/<session>_c<N>_cropped.ply        crop_pointclouds.py output (flat)
```

Labels are `c1`, `c2`, ... (so `--scans c1,c3` works with `--load-poses`), and
captures run in capture-number order. The capture that decoded the most tags
(`tags_decoded` in its `scan_info.txt`; ties go to the lowest number) is moved
to the front, because the first scan is the reference frame and tag chaining
starts from its tags. The accelerometer reading in `imu_c<N>.csv` is loaded
but not used for alignment yet.

A handheld capture has no rotation group, tilt or initial guess. So tilt
calibration and rotation direction are skipped (`--rotation-axis` etc. do
nothing), and each capture is placed by its tags in a full 6-DOF fit, or by
FPFH if it has none, then ICP and fusion as usual:

```bash
./fuse_scans -o hh.ply --sessions <Handheld_Cropped> --tag-only --no-roi --no-gui \
    --save-poses hh_poses.json --qc hh_qc.json
```

Prefer `--tag-only` over `--tag-align` here. Between captures the camera turns
freely about the view axis, and on a sand surface FPFH often lands 90-180 deg
off. With `--tag-align` the tags still win, but every such capture gets flagged
`tag_disagreement`. `--tag-only` uses only the tag pose and leaves a capture the
tags can't place as coarse-failed. Don't mix it with a guessed pose.

Sparse captures (e.g. the High Accuracy preset, with many holes) can overlap
too little for ICP, which then drags a good coarse pose off. Press `k` at the
coarse review to fuse from the coarse poses, or pass `--no-refine` (with
`--no-gui` this skips fine registration entirely).

## Other input modes

Flat list, no folder structure, no known poses:

```bash
./fuse_scans -o fused.ply scan_tilt0.ply scan_tilt15.ply scan_tilt-15.ply
```

Full manual control over per-scan poses via a manifest (translation + quaternion):

```
# manifest.txt
# path                    tx    ty    tz    qx    qy    qz    qw
scan_tilt0.ply
scan_tilt15.ply           0.0   0.0   0.0   0.0   0.13  0.0   0.99
scan_tilt-15.ply          0.0   0.0   0.0   0.0  -0.13  0.0   0.99
```

```bash
./fuse_scans -o fused.ply --manifest manifest.txt
```

`--sessions` and `--manifest` are mutually exclusive; the flat-list form is
always available as a fallback.

## Register once, fuse many

Registration and fusion can be run separately, so a session is registered once
and fused many times, for example for different subsets of its scans:

```bash
# Stage 1: register every scan, retry the flagged ones, save poses and QC.
fuse_scans -o all.ply --sessions S --tag-align --rotation-axis z --scan-voxel 0.0005 --fusion-cell 0.0005 \
           --auto-retry --save-poses poses.json --qc qc.json --no-gui
# Stage 2: fuse a subset at the stored poses. No tags, calibration, coarse or ICP.
fuse_scans -o sub.ply --sessions S --scan-voxel 0.0005 --fusion-cell 0.0005 \
           --load-poses poses.json --scans r0_a0,r0_a-10,r0_a10,r90_a0 --qc sub_qc.json --no-gui
# Later: review the stored poses in the viewer, and save them back.
fuse_scans --sessions S --tag-align --rotation-axis z --scan-voxel 0.0005 \
           --load-poses poses.json --save-poses poses.json --review
```

| flag | |
|---|---|
| `--save-poses <f>` | after registration (or a review), write every scan's pose, status and QC |
| `--load-poses <f>` | skip registration and apply the stored poses and statuses. Statuses still decide what is fused |
| `--scans <list>` / `--scans @file` | with `--load-poses`: fuse only these labels. A label that is not in the file, or is excluded there, is an error |
| `--qc <f>` | per-scan QC, the fusion report (spreads, cells, points) and the QC thresholds |
| `--auto-retry` | after fine registration, retry each scan that needs review, in this order: (1) coarse against the full map of all other scans, then refine; (2) the same without its tag pose; (3) if its group is ambiguous or its tags disagree, flip the group and keep the flip only if the summed score improves. It stops at the first rung that clears the scan, keeps the best-scoring pose, and logs every attempt. It never excludes a scan |
| `--auto-retry-max-scans <n>` | retry at most n scans, worst first (default 12) |
| `--review` | with `--load-poses` and `--save-poses`: open the viewer on the stored poses at the first flagged scan, and save on exit. `-o` is optional |
| `--imu-frame <f>` | override the rig's IMU-to-cloud frame (see [Tilt](#tilt-measured-from-the-imu)) |

**Exit codes.** `0` means clean. `3` means the output was written but a scan or
the fused surface needs review. Anything else is a failure. Code 3 is only
returned when one of the flags above is given, so existing callers see no change.

**Labels** are the tilt folder name with the session prefix removed, for example
`r45_a-5`. They are the same in any staging of the session.

**Stored frame.** Every transform is in the registration's common frame (the
reference scan, normally `r0_a0`), including subsets that leave the reference
out. The scene plane is stored too, so height-field fusion uses the same plane as
the full registration.

### What needs review

`computeScanQc` labels each scan. It changes no pose and excludes nothing.

- **Reasons** (any one puts the session in the review queue): `refine_failed`,
  `coarse_failed`, `not_aligned`, `no_fine_quality`, `score_ratio` (fine score
  above `flag_score_ratio` × the median; the existing `flagged` test),
  `low_coarse_overlap` (coarse overlap below `qc_min_coarse_inlier_fraction`,
  0.5), `tag_disagreement` (tag and surface poses more than
  `tag_disagreement_warn_deg` apart, stored on the scan) and `group_ambiguous`.
- **Warnings** (recorded only): `iteration_cap` and `tag_fit_rejected`.
- **Session flags**, from the fused result: `spread_after_high` (above
  `qc_max_spread_after`, 0.5 mm) and `spread_before_high` (above
  `qc_max_spread_before`, 1.8 mm).

The thresholds come from the twelve all-44 fusions of the 2026-10-08 sweep (0.5 mm
voxel and cell), where clean sessions and ghost-layer sessions separate cleanly.
They scale with the fusion cell. A review accepts whatever flags remain:
`needs_review` becomes false, and `reviewed` is set with a timestamp.

### Schema

`poses.json` (`"schema": "fuse_scans.poses/1"`):

```jsonc
{ "schema", "tool": {"name", "version": "<git describe>", "built"}, "created", "command",
  "params": { "scan_voxel", "tag_align", "tag_min_shared", "tag_max_fit_rmse", "use_imu_tilt", "icp_max_iterations",
              "flag_score_ratio", "rig": {"tilt_axis", "rotation_axis", "imu_frame", ...},
              "qc": {"min_coarse_inlier_fraction", "max_spread_before_mm", "max_spread_after_mm", ...} },
  "session": {
    "name", "reference": "r0_a0",
    "scene_plane": {"valid", "origin": [3], "basis": [[3]x3], "planarity"},
    "tilt_calibration": {"valid", "frame", "frame_measured", "frame_forced", "imu_to_cloud": [[3]x3], "pivot": [3],
                         "residual", "frame_score", "frame_runner_up"},
    "rotation_groups": [{"name": "r45", "cumulative_deg", "step_sign", "from_tags", "tag_spread_deg",
                         "resolved", "ambiguous", "margin", "scans": ["r45_a0", ...]}],
    "flags": ["spread_after_high"], "needs_review",
    "review": {"state": "clean|needs_review|reviewed", "reviewed_at"},
    "auto_retry": [{"rung": "flip_group", "group", "score_before", "score_after", "kept"}] },
  "scans": { "r45_a-5": {
    "label", "ply", "rotation_group", "status": "refined|reference|coarse|refine-failed|...",
    "transform": [[4]x4], "coarse_transform": [[4]x4], "seed_transform": [[4]x4] | null, "coarse_source",
    "coarse_quality": {"rmse_mm", "inlier_fraction", "inliers", "sampled", "score"} | null, "fine_quality": {...} | null,
    "icp": {"converged", "fitness", "hit_max_iterations"},
    "tags": {"located", "fit_valid", "fit_rms_mm", "shared", "ids", "fit_transform", "rejected_rms_mm"},
    "tag_vs_coarse": {"angle_deg", "shift_mm"} | null, "group_ambiguous", "group_margin", "roi": {...} | null,
    "flagged", "qc_reasons": [...], "warnings": [...], "needs_review",
    "retry": [{"rung": "coarse_full_map|no_tags|flip_group", "score_before", "score_after", "kept", "cleared"}],
    "excluded_by": null | "auto" | "manual", "reviewed", "reviewed_at" } } }
```

`qc.json` (`"schema": "fuse_scans.qc/1"`) has the same header and `params` (plus
`fusion_cell`), and:

- `mode`: `register`, `load_poses` or `review`;
- `thresholds`;
- `scans`: the same per-scan entries, for the scans in this run only;
- `flagged_scans`;
- `reconcile`: `mode_used`, `spread_before_mm`, `spread_after_mm`,
  `input_points`, `cells_total`, `mean_scans_per_cell` and `output_points`;
- `session_flags`, `review_state`, `needs_review` and `exit_code`.

Infinite or never-measured values are written as `null`.

## Viewer

Opens by default; pass `--no-gui` to run every stage straight through with no
review (headless batch, e.g. on a remote machine or once you trust the
settings). Pass `--no-roi` to keep the viewer but skip the per-scan crop-box
prompt.

Every scan is drawn in its own color, with a **legend panel** down the left
listing each scan by name alongside its status and alignment error. The
legend is the selection mechanism — there are no number keys, and it scales
to any number of scans (the list scrolls to keep the selection in view).

**Selecting a scan** — any of:

| Input | Action |
|---|---|
| click a legend row | select that scan |
| shift + click a point in the 3D view | select whichever scan owns that point |
| `Up` / `Down` | move through the list |

The selected scan is drawn with larger points and highlighted in the list.

**Acting on the selected scan:**

| Key | Action |
|---|---|
| `v` | show/hide it |
| `i` | isolate it (hide all others; press again to restore) |
| `a` | show all scans |
| `d` | exclude it from the fusion / put it back |
| `n` | toggle nudge mode |

**Re-running alignment:**

| Key | Action |
|---|---|
| `Enter` | re-run the current stage for the selected scan |
| `Shift`+`Enter` | re-run the current stage for every scan |
| `z` | re-run *coarse* alignment for the selected scan |
| `Z` | re-run *coarse* alignment for every scan |

`Enter` does whatever the stage you are reviewing is about, so there is one
key to learn rather than a coarse/fine pair. `z` reaches back to coarse from
the refine review, for a scan ICP cannot rescue and that needs a fresh coarse
pose instead of another refinement.

**Nudge mode** (`n`) lets you correct a pose by hand: arrow keys translate in
x/y, `PageUp`/`PageDown` in z, `,` and `.` rotate about z, and `+`/`-` change
the step size (shown in the status line). Rotation is about the scan's own
centroid, so it turns in place rather than swinging around the world origin.
A nudged pose becomes the seed for any subsequent ICP run on that scan.

**Stage control:**

| Key | Action |
|---|---|
| `space` | accept these results, continue to the next stage |
| `b` | back to the previous review stage |
| `k` | fuse now with the current poses, skipping the remaining stages (at the coarse review: skip ICP refinement) |
| `m` | show/hide the on-screen key reference |
| `q` / `Esc` | stop reviewing; the run finishes with the current results |

The current key bindings are always drawn in the top-right of the window, so
you never have to remember them; `m` hides the panel if it gets in the way.

During the ROI crop (unless `--no-roi`): drag the box handles, `space` to
confirm the crop, `d` to use the full cloud.

> **Why these keys?** PCLVisualizer reserves `p w s j c f e q g u o r l x h`,
> the digits and `+`/`-` for its own camera and rendering controls, and a
> registered keyboard callback runs *in addition* to those rather than
> replacing them. Every binding above avoids that set. Notably `e` exits the
> interactor outright, which is why exclude is `d` and not `e`.

Legend columns are `#` (index), `st` (status: `R`eference, `c`oarse,
re`F`ined, `X` excluded, `!` failed), scan name, rmse, and overlap fraction.
A trailing `!` marks a flagged scan (see `flag_score_ratio` in [Tuning notes](#tuning-notes)). The same
per-scan table is printed to the console at every review stage, so a headless
run gives you the same numbers.

## Fusion: reconciling overlaps

Concatenating registered scans does not fuse them. Residual registration
error (a few mm) is larger than the output voxel, so where scans overlap
their surfaces land in *different* voxels and survive as two or three offset
sheets. Voxel centroids cannot merge sheets that never share a cell, and
statistical outlier removal will not delete one either — a duplicate sheet is
locally dense and looks like perfectly good data. That is why a merged cloud
looks noisiest exactly where it has the most information.

Reconciliation has three parts:

**1. Weight every point by how much it deserves to be believed.**

- *Registration quality* — each scan's overlap fraction and rmse become a
  confidence in [0,1] that scales all of its points. A scan the pipeline is
  unsure about still contributes without being able to drag the result around.
- *Incidence angle* — depth error grows sharply at grazing incidence, so a
  surface seen face-on beats the same surface seen edge-on.
- *Range* — stereo depth error grows with the square of distance, so weight
  falls off the same way.

`--no-fusion-weights` turns all three off.

**2. Require corroboration.** `--fusion-min-scans n` drops surface that fewer
than *n* distinct scans saw. The default of 1 keeps everything; 2 is a strong
noise filter in the overlap regions, at the cost of trimming the outer edges
only one scan covered.

**3. Combine robustly.** Within each cell the contributing points are
combined with a **trimmed weighted mean** — `--fusion-trim` sets the fraction
discarded from each end (0 = plain mean, 0.5 = weighted median, default 0.25).
This is the part that makes fusion robust rather than merely averaged. With
one misregistered scan among four, a plain mean lands *between* the two
surfaces, belonging to neither:

| trim | error with one 8 mm-misregistered scan in four |
|---|---|
| 0 (mean) | 2.00 mm — i.e. 8 mm ÷ 4, dragged by the bad sheet |
| 0.25 (default) | 0.35 mm — bad sheet rejected |
| 0.5 (median) | 0.34 mm |

Trimming is by *weight*, not by count, so one high-confidence scan is not
outvoted by several poor ones.

### Two modes

**Height field** (`--fusion-mode heightfield`) — for a surface scanned from
above, which is what this rig does. Cells are laid out on the scene's
dominant plane and each yields a single reconciled height. Disagreement
between scans on such a scene is almost entirely *in height*, so collapsing
it per cell removes the multi-sheet problem outright. `--fusion-cell` sets the
lateral resolution.

**Volumetric** (`--fusion-mode volumetric`) — for scenes with real 3D
structure. Points are binned into voxels (`--fusion-voxel`) and reconciled
*along the local surface normal*, since that is the direction registration
error actually displaces a surface in. Lateral placement is left alone.

`--fusion-mode auto` (the default) picks height field on planar scenes and
volumetric otherwise, using the same planarity measure described above.

### Surface fit

A moving-least-squares pass (`--mls-radius`, default 10 mm; `--no-mls` to
skip) fits a local polynomial and projects points onto it. This is what
collapses any *residual* offset between sheets, because it averages along the
surface normal over a radius larger than the misregistration while keeping
lateral detail. **Set the radius to a few times your residual rmse** — too
small and it does nothing, too large and it flattens the relief you are
trying to measure.

### Reading the report

```
Fusion (height field):
  input points            163011
  cells                   7759  (16.64 scans per cell on average)
  after blending          7759
  after outlier removal   6762
  output points           6762
  surface thickness       0.31 mm  ->  0.11 mm
```

**Surface thickness** is the headline number: how far apart the overlapping
scans were within a cell, before and after. The first figure is the
multi-sheet noise you were seeing; the second is what is left of it. Measured
against a known synthetic surface, reconciliation halved the error of the old
concatenate-and-voxel approach (0.96 mm rms → 0.45 mm, 5–95% spread 3.20 mm
→ 1.47 mm).

## Output density

Two settings control it, and they do different jobs:

| Flag | Default | What it does |
|---|---|---|
| `--fusion-cell <m>` | 0.003 | Lateral cell size in height-field mode. **This sets the point count** — one output point per occupied cell, so the count scales roughly as 1/cell². |
| `--fusion-voxel <m>` | 0.002 | The same role in volumetric mode. |
| `--scan-voxel <m>` | 0.003 | Spacing each scan is thinned to *when loaded*. This is the **ceiling on real detail** — a finer fusion cell cannot recover what was discarded here. |

Measured on a 6-scan test set:

| settings | output points |
|---|---|
| default (scan 3 mm, cell 3 mm) | 10,548 |
| `--fusion-cell 0.0015` | 29,360 |
| `--scan-voxel 0.0015 --fusion-cell 0.0015` | 28,623 |
| `--fusion-cell 0.006` | 2,614 |

Note the third row: adding `--scan-voxel` barely changed the *count*, because
the count is set by the cell size alone. What it changes is whether those
points carry genuine detail or just subdivide the same thinned data. So:

- **More points, same information** — lower `--fusion-cell` only.
- **More points and more real detail** — lower both. Costs memory and time
  roughly as 1/m², so halving the voxel is about 4× of each.

The program warns if you ask for a fusion cell finer than `--scan-voxel`,
since that combination cannot add detail.

Two things also remove points after blending: `--fusion-min-scans` (drops
surface too few scans agree on) and the outlier-removal pass
(`--no-fusion-sor` to skip it).

The outlier pass judges each point by its distance from a plane fitted to its
30 nearest neighbours, dropping those more than 3 standard deviations above the
mean. It deliberately does not use statistical outlier removal (mean distance
to neighbours): that measures density, and a fused cloud's density is uneven by
design. With a fusion cell finer than a single scan's point spacing (about
1 mm here), areas seen by many scans come out denser than areas seen by a few,
and SOR deleted the sparser ones wholesale, leaving holes in genuine overlap. And if you go much denser, consider lowering
`--mls-radius` too — but keep it above your residual registration rmse, or the
surface fit will smooth across genuine relief rather than across noise.

## Tuning notes

`PipelineParams` in `src/fusion_pipeline.h` holds the compiled-in defaults.

- **`voxel_leaf_size`** — set relative to your D456's actual noise floor at your
  scan range. A few millimetres at close range is typical; too fine and you're
  registering noise, too coarse and you lose the detail you're trying to fuse in.
- **`icp_max_correspondence_distance`** — should be a few times your coarse
  alignment's expected error. Too tight and ICP can't find correspondences to
  even start converging; too loose and it can lock onto the wrong surface.
- **`flag_score_ratio`** — flags (not silently drops) a refined scan whose
  alignment score is more than this many times the batch median, or whose ICP
  run hit its iteration cap; worth inspecting those in the viewer. Relative
  rather than absolute, since a good score depends on the voxel size, sensor
  noise and relief.
- **`eval_correspondence_distance`** — the radius used to *score* an alignment
  (rmse + overlap fraction), separate from ICP's own correspondence distance
  so scores stay comparable between the coarse and fine stages. Set it near
  your expected residual error; too large and every hypothesis scores as a
  perfect 100% overlap, too small and a correct alignment looks like a miss.
- **`coarse_min_inlier_fraction`** — how much of a scan must land on the map
  for a coarse pose to be believed. A rig seed below this is rejected in
  favour of feature matching; if both fall short the scan is marked
  coarse-failed rather than handed to ICP, which cannot recover a seed that
  has essentially no overlap.
- **Textureless / planar scenes** will make the no-pose FPFH path unreliable —
  lean on `--tilt-axis` or a manifest whenever you can, since geometric
  feature matching struggles without distinctive local structure.
- If your PLY files don't carry RGB, switch `PointT` in `fusion_pipeline.h` to
  `pcl::PointXYZ` and drop the color-dependent bits (there aren't any beyond the
  typedef — geometry-only registration works the same way).
---

## Full option reference

`./fuse_scans --help` prints the same list. Lengths are in metres.

### Input

| Option | Meaning |
|---|---|
| `-o <path>` | Output fused PLY (required, except with `--list-only` or `--review`) |
| `--sessions <dir> [<dir> …]` | Session folders (rig or handheld, raw or cropped) |
| `--manifest <path>` | Manifest file: one PLY per line, optional `tx ty tz qx qy qz qw` pose |
| `scan1.ply scan2.ply …` | Flat list of PLYs (used when neither of the above is given) |
| `--list-only` | Print what `--sessions` discovers, then exit |

### Rig geometry

| Option | Meaning |
|---|---|
| `--rig-config <path>` | Load the rig geometry from a `key = value` file (see `src/rig_config.example.txt`) |
| `--tilt-axis x\|y\|z`, `--tilt-sign 1\|-1` | Tilt axis and sign (override the config) |
| `--rotation-axis x\|y\|z`, `--rotation-sign 1\|-1` | Rotation axis and sign |
| `--rotation-step-deg <n>` | Rotation step for folders whose name has no `_r<deg>` |
| `--reverse-rotation <session_name>` | Flip the rotation sign for one session (repeatable) |
| `--no-imu-tilt` | Use the commanded tilt angles instead of the IMU gravity reading |
| `--imu-frame identity\|rx180\|ry180\|rz180\|auto` | IMU-to-cloud frame (default from the rig config: `rx180`) |
| `--no-tilt-calibration` | Don't search for the tilt pivot |
| `--tilt-pivot x,y,z` | Fixed tilt-axis offset from the optical centre (skips the search) |
| `--tilt-pivot-range <m>` | Pivot search range (default 0.12) |
| `--no-rotation-direction` | Trust the folder rotation angles; don't infer the direction |

### Alignment

| Option | Meaning |
|---|---|
| `--tag-align` | Add a tag-based coarse pose hypothesis |
| `--tag-only` | Coarse poses from tags only (implies `--tag-align`) |
| `--tag-min-shared <n>` | Tags a scan must share with already-placed scans (default 1) |
| `--tag-max-rmse <m>` | Reject tag fits worse than this (default 0.010) |
| `--no-refine` | Skip ICP and fuse from the coarse poses |
| `--no-roi` | Skip the per-scan crop box in the viewer |
| `--no-gui` | No viewer: run every stage straight through |

### Density and fusion

| Option | Default | Meaning |
|---|---|---|
| `--scan-voxel <m>` | 0.003 | Spacing each scan is thinned to on load |
| `--fusion-mode auto\|heightfield\|volumetric` | auto | Fusion mode |
| `--fusion-cell <m>` | 0.003 | Height-field cell size |
| `--fusion-voxel <m>` | 0.002 | Volumetric voxel size |
| `--fusion-min-scans <n>` | 1 | Minimum number of scans that must see a cell |
| `--fusion-trim <f>` | 0.25 | Trim fraction for the weighted mean |
| `--mls-radius <m>` | 0.010 | Surface-fit radius |
| `--no-mls` | | Skip the surface fit |
| `--no-fusion-weights` | | Weight all points equally |
| `--no-fusion-sor` | | Skip outlier removal |

### Poses and QC

| Option | Meaning |
|---|---|
| `--save-poses <file>` | Write poses, statuses and QC after registration |
| `--load-poses <file>` | Skip registration and use stored poses |
| `--scans <list\|@file>` | With `--load-poses`: fuse only these labels |
| `--qc <file>` | Write the QC report |
| `--auto-retry`, `--auto-retry-max-scans <n>` | Retry flagged scans (default max 12) |
| `--review` | Review stored poses in the viewer (needs `--load-poses` and `--save-poses`) |

---

## Output format

A single binary PLY of `pcl::PointXYZRGBNormal`: x, y, z in metres, colour, and an estimated normal per point. It is in the frame of the reference scan (normally the first 0° tilt scan, `r0_a0`), which is the camera frame of that scan as written by rs_marker. It can be meshed (for example Poisson reconstruction) or passed to [Rugosity_Metrics](../Rugosity_Metrics/README.md) or [Evaluate](../Evaluate/README.md).

---

## Code map

| File | Contents |
|---|---|
| `src/main.cpp` | Argument parsing, input discovery, stage driver, exit codes |
| `src/fusion_pipeline.{h,cpp}` | `PipelineParams`, point type, loading (voxel, outlier filter, normals), FPFH+RANSAC, ICP, scoring |
| `src/fusion_session.{h,cpp}` | The stages as functions on `FusionSession`: tilt calibration, rotation direction, coarse, refine, auto-retry, fuse |
| `src/fusion_reconcile.{h,cpp}` | Weighted, trimmed height-field and volumetric fusion, MLS, outlier pass, fusion report |
| `src/scan_state.{h,cpp}` | Per-scan status and poses, so stages can re-run single scans |
| `src/scan_discovery.{h,cpp}` | Session folder walking, label and angle parsing, rig config loading |
| `src/rig_geometry.{h,cpp}` | `RigGeometry`: axes, signs, pivots, IMU frame, seed composition |
| `src/tag_alignment.{h,cpp}` | Tag localisation in 3D, sidecar reading, tag pose solving |
| `src/pose_io.{h,cpp}` | `poses.json` and `qc.json` reading and writing (jsoncpp) |
| `src/visualizer.{h,cpp}`, `src/legend_panel.{h,cpp}`, `src/scan_colors.h` | PCL viewer, scan list, colours |
| `src/rig_config.example.txt` | Example rig config |

`CMakeLists.txt` stamps `git describe` into the binary at configure time (`FUSE_VERSION`), and this goes into every poses and QC file. Re-run `cmake` after committing so the stamp is current.

---

## Known limitations

| # | Limitation |
|---|---|
| 1 | Any command-line word that isn't a known option is treated as a PLY path. With `--sessions` or `--manifest`, those words are ignored, so a misspelt option is silently dropped. Check the start of the log for the settings in effect. |
| 2 | Without a rig config (or `--tilt-axis` / `--rotation-axis`), there are no rig seeds and no tilt calibration or rotation-direction stage. |
| 3 | The rotation is not measured during capture. It comes from the tags (with `--tag-align`) or from a surface search that can be ambiguous on flat scenes. |
| 4 | On near-flat scenes the in-plane position of a scan is weakly constrained by the surface. Nearest-neighbour scores can look good for a wrongly placed scan; the height-field score and tags reduce this. |
| 5 | `src/rig_config.example.txt` keeps `compose_tilt_first = true`, while the analysis in [Tilt](#tilt-measured-from-the-imu) shows that the rig is tilt-outside-rotation (`false`). With IMU tilt (the default), the tilt seed comes from gravity, not from this composition. |
| 6 | A fusion cell finer than the scan voxel adds points but no detail (a warning is printed). |
| 7 | The tag localisation is duplicated in `Processing/Crop/crop_pointclouds.py`. The Python version selects the distortion direction from the data; this one always uses forward distortion from `scan_info.txt`. |
| 8 | The tilt-pivot search can return a large, meaningless lever arm if `--tilt-pivot-range` is much larger than the real offset. |
