"""Estimate finger motion from link tags and rank matched single-camera trials."""
from __future__ import annotations

import argparse
from collections import defaultdict
import json
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent


def json_rows(path):
    with path.open() as log:
        return [json.loads(line) for line in log if line.strip()]


def dump(path, data):
    path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")


def camera_matrix(meta):
    k = meta["intrinsics"]
    matrix = np.array([[k["fx"], 0, k["ppx"]], [0, k["fy"], k["ppy"]], [0, 0, 1.]])
    model = meta["distortion_model"].split(".")[-1]
    if model == "none":
        return matrix, np.zeros(5)
    if model in {"brown_conrady", "modified_brown_conrady"}:
        # D455 color intrinsics normally use Brown-Conrady with zero coefficients.
        if model == "brown_conrady" or not any(meta["coeffs"]):
            return matrix, np.array(meta["coeffs"])
    raise ValueError(f"unsupported RGB distortion {model}; use calibrated RGB intrinsics")


def dictionary():
    return cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)


def tag_pose(corners, depth, matrix, distortion, size, args):
    center = corners.mean(axis=0)
    # Shrink into the interior to avoid depth discontinuities at the tag edge.
    inner = center + 0.55 * (corners - center)
    x, y, w, h = cv2.boundingRect(inner.astype(np.float32))
    x0, y0 = max(x, 0), max(y, 0)
    patch = depth[y0:y + h, x0:x + w]
    mask = np.zeros(patch.shape, np.uint8)
    if not mask.size:
        return None
    cv2.fillConvexPoly(mask, np.rint(inner - [x0, y0]).astype(np.int32), 1)
    pixels = patch[mask > 0]
    valid = pixels[pixels > 0]
    fill = len(valid) / max(1, len(pixels))
    length = min(np.linalg.norm(corners - np.roll(corners, 1, axis=0), axis=1))
    result = {"fill": fill, "edge_px": float(length), "depth_error_mm": None}
    if length < args.min_edge_px:
        return result
    half = size / 2
    square = np.array([[-half, half, 0], [half, half, 0],
                       [half, -half, 0], [-half, -half, 0]])
    _, rvecs, tvecs, errors = cv2.solvePnPGeneric(
        square, corners, matrix, distortion, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if errors is None:
        return result
    depth_available = fill >= args.min_depth_fill and len(valid) >= 12
    if depth_available:
        py, px = np.nonzero((mask > 0) & (patch > 0))
        pixels = np.column_stack((px + x0, py + y0)).astype(float)
        rays = np.column_stack((cv2.undistortPoints(pixels, matrix, distortion)
                               .reshape(-1, 2), np.ones(len(px))))
    solutions = []
    for rvec, tvec, error in zip(rvecs, tvecs, errors):
        z = float(tvec[2, 0])
        error = float(error[0])
        if (not np.isfinite(rvec).all() or not np.isfinite([z, error]).all()
                or z <= 0 or error > args.max_reprojection_px):
            continue
        rotation = cv2.Rodrigues(rvec)[0]
        residual = None
        if depth_available:
            normal = rotation[:, 2]
            # Compare both IPPE planes using the shape of the depth patch.
            measured = rays * valid[:, None]
            residual = float(np.median(np.abs((measured - tvec[:, 0]) @ normal)) * 1000)
        solutions.append((error + (residual or 0) / 2, error, residual, rotation, tvec[:, 0]))
    if solutions:
        _, error, residual, rotation, translation = min(solutions, key=lambda s: s[0])
        result.update(rotation=rotation, translation=translation, reprojection_px=error,
                      depth_plane_residual_mm=residual)
        if len(valid):
            result["depth_error_mm"] = float((np.median(valid) - translation[2]) * 1000)
    return result


def clock(frame, allow_host_time):
    domain = frame["rgb_domain"].split(".")[-1]
    if domain in {"global_time", "system_time"}:
        return frame["rgb_ms"] / 1000, domain
    if allow_host_time:
        return frame["arrived"], "host_arrival"
    return None, domain


def analyze_clip(folder, setup, detector, args):
    meta = json.loads((folder / "metadata.json").read_text())
    matrix, distortion = camera_matrix(meta)
    sizes = {int(i): mm / 1000 for i, mm in setup["markers_mm"].items()}
    telemetry = {r["snapshot"]["ts"]: r["snapshot"] for r in json_rows(folder / "telemetry.jsonl")
                 if "snapshot" in r}
    times = np.array(sorted(telemetry))
    frames = json_rows(folder / "frames.jsonl")
    start, end = frames[0]["arrived"], frames[-1]["arrived"]
    rows = []
    for frame in frames:
        stem = frame["stem"]
        image = cv2.imread(str(folder / f"{stem}.jpg"), cv2.IMREAD_GRAYSCALE)
        depth = np.load(folder / f"{stem}.npy") * meta["depth_scale"]
        corners, ids, _ = detector.detectMarkers(image)
        tags = {}
        if ids is not None:
            for i, corner in zip(ids.ravel(), corners):
                if i in sizes:
                    tags[int(i)] = tag_pose(corner[0], depth, matrix, distortion, sizes[i], args)
        t, domain = clock(frame, args.allow_host_time)
        pairing = None
        if t is not None and len(times):
            idx = int(np.searchsorted(times, t))
            pick = min(times[max(0, idx - 1):idx + 1], key=lambda s: abs(s - t))
            if abs(pick - t) <= args.max_skew_ms / 1000:
                pairing = pick
        relative = {}
        paired_joints = {}
        depth_domain = frame["depth_domain"].split(".")[-1]
        rgb_domain = frame["rgb_domain"].split(".")[-1]
        rgbd_skew = (abs(frame["rgb_ms"] - frame["depth_ms"])
                     if rgb_domain == depth_domain else None)
        for joint, spec in setup["joints"].items():
            parent, child = (tags.get(spec[link]) for link in ("parent", "child"))
            if all(tag and "rotation" in tag for tag in (parent, child)):
                relative[joint] = parent["rotation"].T @ child["rotation"]
                paired_joints[joint] = (
                    (rgbd_skew is None or rgbd_skew <= args.max_rgbd_skew_ms)
                    and all(tag["fill"] >= args.min_depth_fill
                            and tag["depth_error_mm"] is not None
                            and abs(tag["depth_error_mm"]) <= args.max_depth_error_mm
                            and tag["depth_plane_residual_mm"] is not None
                            and tag["depth_plane_residual_mm"] <= args.max_depth_error_mm
                            for tag in (parent, child)))
        motors, baseline = {}, {}
        if pairing is not None:
            snap = telemetry[pairing]
            motors = {m["name"]: {k: m[k] for k in ("position", "command", "goal", "velocity",
                      "current", "current_signed", "online", "error") if k in m}
                      for m in snap["motors"] if m["unit"] == "hand"}
            baseline = snap.get("hand_joints", {}).get("fingers", {}).get(args.finger, {})
        palm = tags.get(setup["reference_marker"])
        camera = None
        if palm and "rotation" in palm:
            camera = (-palm["rotation"].T @ palm["translation"]).tolist()
        rows.append({"t": t, "elapsed": frame["arrived"] - start, "clock": domain,
                     "sync_ms": None if pairing is None else (pairing - t) * 1000,
                     "rgbd_skew_ms": rgbd_skew, "rgb_no": frame["rgb_no"],
                     "relative": relative, "rgbd": paired_joints, "motors": motors,
                     "geometry_baseline": baseline, "camera_in_palm_m": camera,
                     "tags": {i: {k: v for k, v in tag.items() if k not in
                                  {"rotation", "translation"}} for i, tag in tags.items() if tag}})
    return {"metadata": meta, "rows": rows, "duration": end - start, "source": str(folder)}


def calibrate(clip, setup):
    """Chordal mean of stationary relative orientations, projected onto SO(3)."""
    reference = {}
    for joint in setup["joints"]:
        matrices = [r["relative"][joint] for r in clip["rows"] if r["rgbd"].get(joint)]
        if len(matrices) < 10:
            raise ValueError(f"neutral clip needs at least 10 valid RGB-D frames for {joint}")
        u, _, vh = np.linalg.svd(np.mean(matrices, axis=0))
        reference[joint] = u @ np.diag([1, 1, np.linalg.det(u @ vh)]) @ vh
    return reference


def angles(clip, setup, reference, args):
    for row in clip["rows"]:
        row["q_deg"] = {}
        row["off_axis_deg"] = {}
        for joint, rotation in row.pop("relative").items():
            axis = np.asarray(setup["joints"][joint]["axis"], dtype=float)
            axis /= np.linalg.norm(axis)
            delta = rotation @ reference[joint].T
            vector = np.degrees(cv2.Rodrigues(delta)[0][:, 0])
            along = float(vector @ axis)
            off_axis = float(np.linalg.norm(vector - along * axis))
            row["off_axis_deg"][joint] = off_axis
            if row["rgbd"][joint] and off_axis <= args.max_off_axis_deg:
                row["q_deg"][joint] = along


def median(values):
    return float(np.median(values)) if len(values) else None


def clip_metrics(clip, quiet_s, joints):
    rows = clip["rows"]
    tail = [row for row in rows if row["elapsed"] >= clip["duration"] - quiet_s]
    metrics = {}
    for joint in joints:
        samples = np.array([r["q_deg"][joint] for r in tail if joint in r["q_deg"]])
        metrics[joint] = {
            "angle_coverage": sum(joint in r["q_deg"] for r in rows) / len(rows),
            "rgb_pose_coverage": sum(joint in r["rgbd"] for r in rows) / len(rows),
            "rgbd_coverage": sum(r["rgbd"].get(joint, False) for r in rows) / len(rows),
            "hold_angle_deg": median(samples) if len(samples) >= 10 else None,
            "hold_mad_deg": median(np.abs(samples - np.median(samples))) if len(samples) >= 10 else None,
        }
    truth = clip["metadata"].get("hold_reference_deg")
    if truth is not None:
        for joint, angle in zip(("pip", "dip"), truth):
            observed = metrics.get(joint, {}).get("hold_angle_deg")
            if observed is not None:
                metrics[joint]["reference_error_deg"] = observed - angle
    camera = [r["camera_in_palm_m"] for r in rows if r["camera_in_palm_m"] is not None]
    return {"full_angle_coverage": sum(all(j in r["q_deg"] for j in joints) for r in rows) / len(rows),
            "motor_sync_coverage": sum(bool(r["motors"]) for r in rows) / len(rows),
            "paired_full_angle_coverage": sum(bool(r["motors"]) and
                all(j in r["q_deg"] for j in joints) for r in rows) / len(rows),
            "camera_in_palm_m": np.median(camera, axis=0).tolist() if camera else None,
            "palm_marker_coverage": len(camera) / len(rows),
            "frame_count": len(rows), "duration_s": clip["duration"],
            "missing_rgb_frames": int(max(0, rows[-1]["rgb_no"] - rows[0]["rgb_no"] + 1 - len(rows))),
            "joints": metrics}


def rank_views(clips, joints):
    views = defaultdict(dict)
    for clip in clips:
        meta = clip["metadata"]
        key = (meta["case"], meta["repeat"])
        if meta["case"] in {"neutral", "bare"}:
            continue
        if key in views[meta["view"]]:
            raise ValueError(f"duplicate case/repeat for {meta['view']}: {key}")
        views[meta["view"]][key] = clip["metrics"]
    if len(views) < 2:
        return {"ranking": [], "reason": "capture at least two views"}
    common = set.intersection(*(set(trials) for trials in views.values()))
    if not common:
        return {"ranking": [], "reason": "views have no matching case/repeat"}
    ranking = []
    for view, trials in views.items():
        matched = [trials[k] for k in sorted(common)]
        cases = sorted({case for case, _ in common})
        by_case = {case: [trials[k]["full_angle_coverage"] for k in sorted(common) if k[0] == case]
                   for case in cases}
        jitter = [m["joints"][j]["hold_mad_deg"] for m in matched for j in joints
                  if m["joints"][j]["hold_mad_deg"] is not None]
        errors = [m["joints"][j]["reference_error_deg"] for m in matched for j in joints
                  if "reference_error_deg" in m["joints"][j]]
        ranking.append({"view": view, "worst_case_coverage": min(np.mean(v) for v in by_case.values()),
                        "balanced_coverage": float(np.mean([np.mean(v) for v in by_case.values()])),
                        "reference_mae_deg": float(np.mean(np.abs(errors))) if errors else None,
                        "reference_angle_count": len(errors),
                        "hold_mad_deg": median(jitter), "matched_trials": len(matched),
                        "excluded_trials": len(trials) - len(matched)})
    ranking.sort(key=lambda r: (-r["worst_case_coverage"], -r["balanced_coverage"],
                                float("inf") if r["hold_mad_deg"] is None else r["hold_mad_deg"]))
    return {"ranking": ranking, "matched_case_repeats": sorted(common)}


def markers(args):
    args.out.mkdir(parents=True, exist_ok=True)
    config = json.loads(args.config.read_text())
    for marker, size in config["markers_mm"].items():
        # At 600 dpi, print the entire white tile at the reported width.
        width = round(size * 600 / 25.4)
        border = round(width / 6)
        image = cv2.aruco.generateImageMarker(dictionary(), int(marker), width)
        image = cv2.copyMakeBorder(image, border, border, border, border, cv2.BORDER_CONSTANT, value=255)
        path = args.out / f"tag_{marker}_{(width + 2 * border) * 25.4 / 600:.2f}mm_tile.png"
        if not cv2.imwrite(str(path), image):
            raise OSError(f"could not write {path}")
        print(path)


def bare_depth(args):
    """Score black surface pixels selected in a stationary RGB frame."""
    meta = json.loads((args.clip / "metadata.json").read_text())
    polygons = json.loads(args.regions.read_text())
    frames = json_rows(args.clip / "frames.jsonl")
    if not frames or not polygons:
        raise ValueError("bare-depth requires recorded frames and at least one polygon")
    first = np.load(args.clip / (frames[0]["stem"] + ".npy"))
    masks = {}
    for name, points in polygons.items():
        mask = np.zeros(first.shape, np.uint8)
        cv2.fillPoly(mask, [np.asarray(points, np.int32)], 1)
        if not mask.any():
            raise ValueError(f"empty image region {name}")
        masks[name] = mask.astype(bool)
    series = defaultdict(list)
    for frame in frames:
        depth = np.load(args.clip / (frame["stem"] + ".npy"))
        for name, mask in masks.items():
            series[name].append(depth[mask])
    results = {}
    for name, depths in series.items():
        depth = np.asarray(depths, dtype=float) * meta["depth_scale"] * 1000
        valid = depth > 0
        persistent = valid.mean(axis=0) >= 0.8
        stable_depth = np.where(valid[:, persistent], depth[:, persistent], np.nan)
        deviations = np.abs(stable_depth - np.nanmedian(stable_depth, axis=0))
        results[name] = {"median_frame_fill": median(valid.mean(axis=1)),
                         "persistent_pixel_fraction": float(persistent.mean()),
                         "depth_mad_mm": median(np.nanmedian(deviations, axis=0))}
    print(json.dumps({"view": meta["view"], "regions": results}, indent=2, allow_nan=False))


def select_view(args):
    observation = json.loads(args.observation.read_text())
    palms = defaultdict(dict)
    for path in args.palm_reports:
        report = json.loads(path.read_text())
        key = (report["case"], report["repeat"], json.dumps(report["noise"], sort_keys=True))
        if key in palms[report["view"]]:
            raise ValueError(f"duplicate palm trial for {report['view']}: {key}")
        palms[report["view"]][key] = report
    views = [row for row in observation["ranking"] if row["view"] in palms]
    common = set.intersection(*(set(palms[row["view"]]) for row in views)) if views else set()
    if len(views) < 2 or not common:
        raise ValueError("need at least two ranked views with matching palm trials")
    ranking = []
    for finger in views:
        trials = [palms[finger["view"]][key] for key in common]
        recall = [trial.get("palm_pixel_recall") for trial in trials]
        false_positive = [trial.get("distractor_false_positive_rate") for trial in trials]
        if any(value is None for value in recall + false_positive):
            raise ValueError("selection requires labeled palm and distractor regions in every matched trial")
        palm_score = min(min(recall), 1 - max(false_positive),
                         min(trial["detection_fraction"] for trial in trials))
        ranking.append(finger | {"worst_palm_recall": min(recall),
                                 "worst_palm_false_positive_rate": max(false_positive),
                                 "score": min(palm_score, finger["worst_case_coverage"])})
    ranking.sort(key=lambda row: (-row["score"], -row["balanced_coverage"], row["view"]))
    print(json.dumps({"ranking": ranking,
                      "excluded_views": sorted({r["view"] for r in observation["ranking"]}
                                               - {r["view"] for r in views}),
                      "matched_palm_trials": sorted(common)}, indent=2, allow_nan=False))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    gen = sub.add_parser("markers")
    gen.add_argument("out", type=Path)
    bare = sub.add_parser("bare-depth")
    bare.add_argument("clip", type=Path)
    bare.add_argument("regions", type=Path, help="JSON object mapping link names to RGB pixel polygons")
    select = sub.add_parser("select")
    select.add_argument("observation", type=Path)
    select.add_argument("palm_reports", type=Path, nargs="+")
    run = sub.add_parser("trials")
    run.add_argument("root", type=Path, help="directory containing trial directories")
    run.add_argument("--neutral", required=True, type=Path, help="stationary calibration clip")
    run.add_argument("--out", required=True, type=Path)
    run.add_argument("--finger", default="middle")
    run.add_argument("--quiet-s", type=float, default=2)
    run.add_argument("--min-edge-px", type=float, default=14)
    run.add_argument("--min-depth-fill", type=float, default=0.5)
    run.add_argument("--max-depth-error-mm", type=float, default=30)
    run.add_argument("--max-reprojection-px", type=float, default=1)
    run.add_argument("--max-off-axis-deg", type=float, default=15)
    run.add_argument("--max-skew-ms", type=float, default=50)
    run.add_argument("--max-rgbd-skew-ms", type=float, default=20)
    run.add_argument("--allow-host-time", action="store_true")
    for cmd in (run, gen):
        cmd.add_argument("--config", type=Path, default=HERE / "markers.json")
    args = parser.parse_args()
    if args.command == "markers":
        markers(args)
        return
    if args.command == "bare-depth":
        bare_depth(args)
        return
    if args.command == "select":
        select_view(args)
        return
    setup = json.loads(args.config.read_text())
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector = cv2.aruco.ArucoDetector(dictionary(), params)
    neutral = analyze_clip(args.neutral, setup, detector, args)
    reference = calibrate(neutral, setup)
    baseline_zero = {}
    for joint in setup["joints"]:
        values = [row["geometry_baseline"][joint] for row in neutral["rows"]
                  if joint in row["geometry_baseline"]]
        if len(values) >= 10:
            baseline_zero[joint] = median(values)
    clips = []
    for path in sorted(args.root.glob("*/frames.jsonl")):
        if path.stat().st_size:
            meta = json.loads((path.parent / "metadata.json").read_text())
            if meta["case"] == "bare":
                continue
            clip = analyze_clip(path.parent, setup, detector, args)
            angles(clip, setup, reference, args)
            clip["metrics"] = clip_metrics(clip, args.quiet_s, setup["joints"])
            clips.append(clip)
    if not clips:
        parser.error("no recorded trial frames found")
    report = rank_views(clips, setup["joints"])
    report.update({"clips": clips, "joints": list(setup["joints"]),
                   "geometry_baseline_zero_deg": baseline_zero,
                   "reference": str(args.neutral), "settings": vars(args) | {
                       "root": str(args.root), "out": str(args.out), "neutral": str(args.neutral),
                       "config": str(args.config)}})
    args.out.parent.mkdir(parents=True, exist_ok=True)
    dump(args.out, report)
    print(json.dumps({k: v for k, v in report.items() if k not in {"clips", "settings"}}, indent=2))


if __name__ == "__main__":
    main()
