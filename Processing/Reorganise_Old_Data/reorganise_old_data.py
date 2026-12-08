#!/usr/bin/env python3
"""Re-organise a flat rs_marker capture day (e.g. Old_Data/20260716) into the
session layout the current pipeline expects:

    <Session>/<Session>_r<rot>/<Session>_r<rot>_a0/<Session>_r<rot>_a0.ply
                                                  /<Session>_r<rot>_a0_detections.csv
                                                  /imu_a0.csv
                                                  /scan_info.txt

One session per row of the sampling log (site/replicate, shaded repeats are
their own session); each scan of a replicate is a 90 degree rotation, tilt 0.

Two steps, so nothing is allocated without being checked:

  plan   Groups scans by capture gaps, aligns the groups to the log, and
         fingerprints each scan's rotation from where the AprilTags sit in the
         image. Writes assignments.csv (one row per scan). Any replicate that
         is not exactly four distinct, consecutive rotations matching the log
         is marked REVIEW, with an RGB contact sheet in _review/.

  apply  Reads the (hand-checked) assignments.csv and copies files into the
         new layout. Refuses while any row is REVIEW, if a session has two
         scans with the same rotation, or if a target folder exists.
         Scans marked EXCLUDE are copied to <out>/_excluded/ (outside the
         sessions, so neither crop nor fuse ever sees them).

The source data is only ever read.

Usage:
  python reorganise_old_data.py plan  <src> <log.csv> <out>
  python reorganise_old_data.py apply <out>/assignments.csv <out> [--dry-run]
         [--skip-review] [--skip-existing]
"""

import argparse
import csv
import filecmp
import shutil
import statistics
import sys
from collections import defaultdict
from pathlib import Path

CROP_DIR = Path(__file__).resolve().parent.parent / "Crop"
sys.path.insert(0, str(CROP_DIR))
sys.dont_write_bytecode = True
import crop_pointclouds as crop_tool  # noqa: E402

GAP_S = 25            # a pause longer than this starts a new replicate
WINDOW_TOL_S = 120    # how far outside its log window a replicate may start
IMAGE_CX = 640.0      # colour image is 1280 wide

# The marker frame shows tags {0,3,5,6} at r0/r180 and {1,2,4,7} at r90/r270.
# +1: the tag is on the right of the image at r0 (set A) / r90 (set B).
SET_A = {0: +1, 6: +1, 3: -1, 5: -1}
SET_B = {7: +1, 1: +1, 2: -1, 4: -1}
ROTATIONS = [0, 90, 180, 270]

FIELDS = ["timestamp", "group", "region", "zone", "site", "replicate", "condition",
          "log_start", "log_end", "log_views", "log_remark", "fingerprint",
          "fp_score", "proposed_rotation", "status", "reason", "rgb_png"]


# ----------------------------------------------------------------------------- helpers

def secs(hhmmss: str) -> int:
    hhmmss = hhmmss.zfill(6)
    return int(hhmmss[:2]) * 3600 + int(hhmmss[2:4]) * 60 + int(hhmmss[4:6])


def scan_files(src: Path, stamp: str):
    col = src / f"{src.name}_collected"
    return {
        "ply": col / "ply" / f"{stamp}.ply",
        "detections": col / "detections" / f"{stamp}_detections.csv",
        "imu": col / "imu" / f"{stamp}_imu.csv",
    }


def fingerprint(det_csv: Path):
    """Rotation of the camera relative to the marker frame (0/90/180/270),
    from the median image x of each detected tag. Returns
    (rotation or None, score, note)."""
    xs = defaultdict(list)
    with open(det_csv, newline="") as f:
        for row in csv.DictReader(f):
            try:
                xs[int(row["marker_id"])].append(float(row["cx"]))
            except (KeyError, ValueError):
                continue
    n_a = sum(len(v) for k, v in xs.items() if k in SET_A)
    n_b = sum(len(v) for k, v in xs.items() if k in SET_B)
    if n_a == 0 and n_b == 0:
        return None, 0.0, "no tags detected"
    if n_a >= 3 and n_b >= 3:
        return None, 0.0, f"tags from both sets seen ({n_a}/{n_b} detections) - mixed/moving scan"
    signs, base = (SET_A, 0) if n_a >= n_b else (SET_B, 90)
    votes = [signs[k] * (statistics.median(v) - IMAGE_CX) / IMAGE_CX * len(v)
             for k, v in xs.items() if k in signs]
    score = sum(votes) / sum(len(v) for k, v in xs.items() if k in signs)
    if abs(score) < 0.3:
        return None, score, "tags too close to the image centre to tell orientation"
    return (base if score > 0 else base + 180), score, ""


MAX_FIT_RESIDUAL_PX = 0.03   # a right fit lands on the pixel grid to ~0.013 px


def read_bags(src: Path):
    """{stamp: Intrinsics} for every readable .bag under src."""
    bags = {}
    for bag in sorted(src.rglob("*.bag")):
        try:
            intr = crop_tool.read_color_intrinsics(bag)
        except Exception:  # truncated / unreadable recording
            intr = None
        if intr is not None:
            bags.setdefault(bag.stem, intr)
    if not bags:
        raise SystemExit(f"No .bag under {src} with colour intrinsics")
    return bags


def fit_intrinsics(ply: Path, own, candidates):
    """Colour intrinsics of this scan. The colour focal length differs from
    scan to scan, so they are checked against the cloud itself: every point
    came from an integer pixel, so the right intrinsics reproject the cloud
    onto the pixel grid (crop_pointclouds.match_intrinsics_to_cloud).
    Uses the scan's own .bag if it fits, else the best of the day's other
    values, else a search over fx (fy/fx, centre and distortion are fixed).
    Returns (Intrinsics, residual_px, source)."""
    import numpy as np
    import open3d as o3d
    pts = np.asarray(o3d.io.read_point_cloud(str(ply)).points)
    if len(pts) == 0:
        raise SystemExit(f"{ply} is empty")
    pts = pts[:: max(1, len(pts) // 50000)]

    def resid(intr):
        return crop_tool.match_intrinsics_to_cloud(intr, pts)

    if own is not None:
        m, r = resid(own)
        if r <= MAX_FIT_RESIDUAL_PX:
            return m, r, "own .bag"
    scored = sorted((resid(c)[::-1] for c in candidates), key=lambda x: x[0])
    if scored[0][0] <= MAX_FIT_RESIDUAL_PX:
        return scored[0][1], scored[0][0], "fitted (day's .bag values)"
    base = candidates[0]
    ratio = base.fy / base.fx

    def with_fx(fx):
        return crop_tool.Intrinsics(**{**base.__dict__, "fx": fx, "fy": fx * ratio})
    lo, hi, step = base.fx - 5, base.fx + 5, 0.05
    for _ in range(3):
        grid = np.arange(lo, hi + step / 2, step)
        best_fx = min(grid, key=lambda fx: resid(with_fx(fx))[1])
        lo, hi, step = best_fx - step, best_fx + step, step / 10
    m, r = resid(with_fx(float(best_fx)))
    if r > MAX_FIT_RESIDUAL_PX:
        raise SystemExit(f"{ply.name}: no colour intrinsics fit this cloud (best residual {r:.3f}px)")
    return m, r, "fitted (fx search)"


# ----------------------------------------------------------------------------- plan

def align_to_log(clusters, rows):
    """Assign time clusters to log rows in order. Returns (assigned, unassigned)
    where assigned is a list of (row_index, [stamps])."""
    assigned, unassigned = [], []
    first_start = secs(rows[0]["time_start"]) - 60
    i = -1
    for cl in clusters:
        t0 = secs(cl[0][-6:])
        if i == -1 and t0 < first_start:
            unassigned.extend(cl)
            continue
        if i >= 0 and assigned and assigned[-1][0] == i:
            end_i = secs(rows[i]["time_end"]) + WINDOW_TOL_S - 1
            nxt = secs(rows[i + 1]["time_start"]) - 60 if i + 1 < len(rows) else 10 ** 9
            if t0 <= end_i and t0 < nxt:
                assigned[-1][1].extend(cl)
                continue
        i += 1
        if i >= len(rows):
            unassigned.extend(cl)
            continue
        assigned.append((i, list(cl)))
    return assigned, unassigned


def contact_sheet(pngs, out_path: Path, labels):
    try:
        from PIL import Image, ImageDraw
    except ImportError:
        return False
    ims = []
    for p, label in zip(pngs, labels):
        im = Image.open(p).convert("RGB").resize((640, 360)) if p and Path(p).is_file() \
            else Image.new("RGB", (640, 360), "grey")
        ImageDraw.Draw(im).text((10, 10), label, fill="red")
        ims.append(im)
    sheet = Image.new("RGB", (640 * len(ims), 360), "white")
    for k, im in enumerate(ims):
        sheet.paste(im, (640 * k, 0))
    out_path.parent.mkdir(parents=True, exist_ok=True)
    sheet.save(out_path, quality=85)
    return True


def cmd_plan(args):
    src, out = Path(args.src).resolve(), Path(args.out).resolve()
    rows = list(csv.DictReader(open(args.log, newline="")))
    stamps = sorted(p.stem for p in (src / f"{src.name}_collected" / "ply").glob("*.ply"))
    if not stamps:
        raise SystemExit(f"No PLYs in {src / (src.name + '_collected') / 'ply'}")
    missing = [(s, k) for s in stamps for k, p in scan_files(src, s).items() if not p.is_file()]
    if missing:
        raise SystemExit("Missing files: " + ", ".join(f"{s}:{k}" for s, k in missing))

    clusters = [[stamps[0]]]
    for a, b in zip(stamps, stamps[1:]):
        if secs(b[-6:]) - secs(a[-6:]) <= GAP_S:
            clusters[-1].append(b)
        else:
            clusters.append([b])
    assigned, unassigned = align_to_log(clusters, rows)

    rgb_dir = src / "outputFiles" / "output_RGB"
    out_rows = []
    review_groups = []
    for i, members in assigned:
        r = rows[i]
        cond = "shaded" if "shaded" in r.get("remarks", "").lower() else "sunlit"
        group = f"L{i + 1:02d}_S{r['site']}R{r['replicate']}" + ("_shaded" if cond == "shaded" else "")
        fps = [fingerprint(scan_files(src, s)["detections"]) for s in members]
        reasons = []
        if len(members) != 4:
            reasons.append(f"{len(members)} scans, expected 4")
        if str(len(members)) != r["number_of_views"].strip():
            reasons.append(f"log says {r['number_of_views']} views")
        t0 = secs(members[0][-6:])
        if not (secs(r["time_start"]) - WINDOW_TOL_S <= t0 <= secs(r["time_end"]) + WINDOW_TOL_S):
            reasons.append(f"first scan {members[0][-6:]} outside log window "
                           f"{r['time_start']}-{r['time_end']}")
        if not 0 <= secs(r["time_end"]) - secs(r["time_start"]) <= 600:
            reasons.append(f"log window {r['time_start']}-{r['time_end']} looks wrong (typo?)")
        if any(fp[0] is None for fp in fps):
            reasons.append("unidentifiable scan(s)")
        known = [fp[0] for fp in fps if fp[0] is not None]
        if len(set(known)) != len(known):
            reasons.append("duplicate rotation(s)")
        offset = fps[0][0] if fps[0][0] is not None else 0
        expected = [(offset + 90 * k) % 360 for k in range(len(members))]
        if [fp[0] for fp in fps] != expected:
            reasons.append("capture order is not consecutive +90 steps")
        status = "REVIEW" if reasons else "OK"
        if reasons:
            review_groups.append((group, members, fps, r, reasons))
        for s, (rot, score, note) in zip(members, fps):
            png = rgb_dir / f"{s}_RGB.png"
            out_rows.append({
                "timestamp": s, "group": group, "region": r["region"], "zone": r["zone"],
                "site": r["site"], "replicate": r["replicate"], "condition": cond,
                "log_start": r["time_start"], "log_end": r["time_end"],
                "log_views": r["number_of_views"], "log_remark": r.get("remarks", ""),
                "fingerprint": "" if rot is None else f"r{rot}",
                "fp_score": f"{score:+.2f}",
                "proposed_rotation": "" if rot is None else (rot - offset) % 360,
                "status": status,
                "reason": "; ".join(reasons + ([note] if note else [])),
                "rgb_png": str(png) if png.is_file() else "",
            })
    for s in unassigned:
        rot, score, note = fingerprint(scan_files(src, s)["detections"])
        out_rows.append({k: "" for k in FIELDS} | {
            "timestamp": s, "group": "UNASSIGNED", "status": "REVIEW",
            "fingerprint": "" if rot is None else f"r{rot}", "fp_score": f"{score:+.2f}",
            "reason": "not inside any log row" + (f"; {note}" if note else ""),
            "rgb_png": str(rgb_dir / f"{s}_RGB.png")})
    if len(assigned) != len(rows):
        print(f"[!] only {len(assigned)} of {len(rows)} log rows got scans")

    out.mkdir(parents=True, exist_ok=True)
    dest = out / "assignments.csv"
    if dest.exists() and not args.force:
        raise SystemExit(f"{dest} exists (may hold your review decisions) - use --force to overwrite")
    with open(dest, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        w.writeheader()
        w.writerows(out_rows)

    for group, members, fps, r, reasons in review_groups:
        labels = [f"{s[-6:]} fp={'?' if fp[0] is None else 'r%d' % fp[0]}" for s, fp in zip(members, fps)]
        contact_sheet([rgb_dir / f"{s}_RGB.png" for s in members], out / "_review" / f"{group}.jpg", labels)
    print(f"{len(stamps)} scans, {len(assigned)} replicates, {len(unassigned)} unassigned")
    print(f"{len(review_groups)} replicates need review:")
    for group, members, fps, r, reasons in review_groups:
        print(f"  {group:22s} {' '.join(s[-6:] + ':' + ('?' if fp[0] is None else 'r%d' % fp[0]) for s, fp in zip(members, fps))}")
        print(f"  {'':22s} {'; '.join(reasons)}   [log: {r.get('remarks', '')}]")
    print(f"Wrote {dest}")


# ----------------------------------------------------------------------------- apply

def scan_info_text(session, rot, row, intr, src_files, residual, source):
    coeffs = ",".join(repr(c) for c in intr.coeffs)
    return "\n".join([
        "# reorganised from a flat rs_marker capture day by reorganise_old_data.py",
        f"session: {session}",
        f"rotation_deg: {rot}",
        "tilt_enabled: 0",
        "tilt_angle_deg: 0",
        f"original_scan: {row['timestamp']}",
        f"region: {row['region']}",
        f"zone: {row['zone']}",
        f"site: {row['site']}",
        f"replicate: {row['replicate']}",
        f"condition: {row['condition']}",
        f"log_remark: {row['log_remark']}",
        f"rotation_fingerprint: {row['fingerprint']}",
        *(f"source_{k}: {p}" for k, p in src_files.items()),
        "",
        f"# colour intrinsics: {source}; pixel-grid residual {residual:.4f}px",
        f"stream.Color: RGB8 @30fps {intr.width}x{intr.height}",
        f"stream.Color.intrinsics: fx={intr.fx!r} fy={intr.fy!r} ppx={intr.ppx!r} ppy={intr.ppy!r} "
        f"model={intr.model} coeffs={coeffs}",
        "",
    ])


def cmd_apply(args):
    out = Path(args.out).resolve()
    rows = list(csv.DictReader(open(args.assignments, newline="")))
    src = Path(args.src).resolve() if args.src else None
    review_groups = {r["group"] for r in rows if r["status"].strip().upper() == "REVIEW"}
    if review_groups and not args.skip_review:
        raise SystemExit(f"{len(review_groups)} replicates still have REVIEW rows: "
                         f"{', '.join(sorted(review_groups))} (or pass --skip-review)")
    if review_groups:
        print(f"Skipping {len(review_groups)} replicates still under review: {', '.join(sorted(review_groups))}")
        rows = [r for r in rows if r["group"] not in review_groups]
    bad = [r["timestamp"] for r in rows if r["status"].strip().upper() not in ("OK", "EXCLUDE")]
    if bad:
        raise SystemExit(f"status must be OK or EXCLUDE: {', '.join(bad)}")

    if src is None:  # <src>/outputFiles/output_RGB/<stamp>_RGB.png
        src = Path(next(r["rgb_png"] for r in rows if r["rgb_png"])).parents[2]
    bags = read_bags(src)
    candidates = list({(i.fx, i.fy): i for i in bags.values()}.values())

    groups = defaultdict(list)
    for r in rows:
        groups[r["group"]].append(r)

    plan = []  # (kind, files dict, dest dir, row, session, rot)
    sessions = []
    for group, members in groups.items():
        used = sorted((r for r in members if r["status"].upper() == "OK"), key=lambda r: r["timestamp"])
        excl = [r for r in members if r["status"].upper() == "EXCLUDE"]
        if used and group == "UNASSIGNED":
            raise SystemExit("UNASSIGNED scans can only be EXCLUDE")
        session = used[0]["timestamp"] if used else None
        rots = []
        for r in used:
            try:
                rot = int(r["proposed_rotation"])
            except ValueError:
                raise SystemExit(f"{r['timestamp']}: proposed_rotation must be 0/90/180/270")
            if rot not in ROTATIONS:
                raise SystemExit(f"{r['timestamp']}: rotation {rot} not in {ROTATIONS}")
            rots.append(rot)
            name = f"{session}_r{rot}_a0"
            plan.append(("scan", r, out / session / f"{session}_r{rot}" / name, session, rot))
        if len(set(rots)) != len(rots):
            raise SystemExit(f"{group}: two scans share a rotation {rots}")
        for r in excl:
            plan.append(("exclude", r, out / "_excluded" / (session or group) / r["timestamp"], session, None))
        if used:
            first = used[0]
            sessions.append({
                "session": session, "group": group, "region": first["region"], "zone": first["zone"],
                "site": first["site"], "replicate": first["replicate"], "condition": first["condition"],
                "n_scans": len(used),
                "scans": " ".join(f"r{rot}={r['timestamp'][-6:]}" for r, rot in zip(used, rots)),
                "excluded": " ".join(r["timestamp"][-6:] for r in excl),
                "fingerprint_offset": used[0]["fingerprint"],
                "log_remark": first["log_remark"],
            })

    if args.skip_existing:
        done = {session for k, _, d, session, _ in plan if k == "scan" and d.parents[1].exists()}
        if done:
            print(f"Skipping {len(done)} sessions already written")
        plan = [p for p in plan if p[3] not in done]
        for s_ in sessions:
            s_["_existing"] = s_["session"] in done
    clashes = sorted({str(d.parents[1]) for k, _, d, _, _ in plan if k == "scan" and d.parents[1].exists()})
    clashes += [str(d) for k, _, d, _, _ in plan if k == "exclude" and d.exists()]
    if clashes:
        raise SystemExit("Target folders already exist:\n  " + "\n  ".join(clashes))

    print(f"Matching colour intrinsics to {sum(k == 'scan' for k, *_ in plan)} clouds "
          f"({len(bags)} readable .bag files, {len(candidates)} distinct values)...")
    intrinsics = {}
    for kind, r, *_ in plan:
        if kind != "scan":
            continue
        stamp = r["timestamp"]
        intrinsics[stamp] = fit_intrinsics(scan_files(src, stamp)["ply"], bags.get(stamp), candidates)
    by_source = defaultdict(int)
    for _, res, source in intrinsics.values():
        by_source[source] += 1
    print("  " + ", ".join(f"{n} {k}" for k, n in by_source.items()) +
          f"; worst residual {max(v[1] for v in intrinsics.values()):.4f}px")
    print(f"{len(sessions)} sessions, {sum(k == 'scan' for k, *_ in plan)} scans, "
          f"{sum(k == 'exclude' for k, *_ in plan)} excluded")
    for kind, r, dest, session, rot in plan:
        sf = scan_files(src, r["timestamp"])
        if args.dry_run:
            print(f"  {kind:7s} {r['timestamp']} -> {dest.relative_to(out)}")
            continue
        dest.mkdir(parents=True)
        if kind == "scan":
            pairs = [(sf["ply"], dest / f"{dest.name}.ply"),
                     (sf["detections"], dest / f"{dest.name}_detections.csv"),
                     (sf["imu"], dest / "imu_a0.csv")]
            intr, residual, source = intrinsics[r["timestamp"]]
            (dest / "scan_info.txt").write_text(scan_info_text(session, rot, r, intr, sf, residual, source))
            back = crop_tool.read_scan_info_intrinsics(dest / "scan_info.txt")
            if back is None or crop_tool.Intrinsics(**{**back.__dict__, "direction": intr.direction}) != intr:
                raise SystemExit(f"scan_info.txt intrinsics don't round-trip: {back} vs {intr}")
        else:
            pairs = [(p, dest / p.name) for p in sf.values()]
            (dest / "EXCLUDED.txt").write_text(
                f"excluded from {session or r['group']}\nreason: {r['reason']}\nlog: {r['log_remark']}\n")
        for a, b in pairs:
            shutil.copy2(a, b)
            if not filecmp.cmp(a, b, shallow=False):
                raise SystemExit(f"copy mismatch {a} -> {b}")
    if args.dry_run:
        return
    for s_ in sessions:
        s_.pop("_existing", None)
    with open(out / "sessions_manifest.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(sessions[0]))
        w.writeheader()
        w.writerows(sorted(sessions, key=lambda s_: s_["session"]))
    print(f"Done. Wrote {out / 'sessions_manifest.csv'}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("plan")
    p.add_argument("src")
    p.add_argument("log")
    p.add_argument("out")
    p.add_argument("--force", action="store_true", help="overwrite an existing assignments.csv")
    p.set_defaults(func=cmd_plan)
    a = sub.add_parser("apply")
    a.add_argument("assignments")
    a.add_argument("out")
    a.add_argument("--src", help="source day folder (default: worked out from rgb_png paths)")
    a.add_argument("--dry-run", action="store_true")
    a.add_argument("--skip-review", action="store_true",
                   help="write the decided replicates, leave out any still marked REVIEW")
    a.add_argument("--skip-existing", action="store_true",
                   help="leave out sessions already written by an earlier apply")
    a.set_defaults(func=cmd_apply)
    args = ap.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
