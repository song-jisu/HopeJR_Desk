"""Track unmarked finger links in aligned RGB-D using the experiment URDF."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import cv2
import numpy as np

from observe import camera_matrix, clock, clip_metrics, dictionary, dump, json_rows, rank_views, tag_pose
from palm import ROS_SRC, URDF, load_mesh, perturb, polygon, sample_patch

ANGLE_NAMES = ("mcp_flex", "mcp_spread", "pip", "dip")
PARTS = ("mcp_2", "pip", "dip_1", "dip_2")
FINGERS = ("thumb", "index", "middle", "ring", "pinky")
ANGLE_PROBE_DEG = 8.


def transform(rotation, translation):
    result = np.eye(4)
    result[:3, :3] = rotation
    result[:3, 3] = translation
    return result


def apply(points, pose):
    return points @ pose[:3, :3].T + pose[:3, 3]


def origin(element):
    xyz = np.fromstring(element.attrib["xyz"], sep=" ")
    roll, pitch, yaw = np.fromstring(element.attrib["rpy"], sep=" ")
    rx = cv2.Rodrigues(np.array([roll, 0., 0.]))[0]
    ry = cv2.Rodrigues(np.array([0., pitch, 0.]))[0]
    rz = cv2.Rodrigues(np.array([0., 0., yaw]))[0]
    return transform(rz @ ry @ rx, xyz)


class Finger:
    def __init__(self, name):
        prefix = f"hand_{name}_"
        root = ET.parse(URDF).getroot()
        self.chain = []
        bounds = {}
        if name == "thumb":
            self.parts = ("mcp_2", "pip_1", "pip_2", "dip")
            self.angle_names = ("cmc", "mcp", "pip", "dip")
            suffixes = ("mcp_2", *(j for link in self.parts[1:] for j in (link + "_support", link)))
        else:
            self.parts = PARTS
            self.angle_names = ANGLE_NAMES
            suffixes = ("mcp_1", *(j for link in self.parts for j in (link + "_support", link)))
        controls = dict(zip(self.parts, range(len(self.parts))))
        for suffix in suffixes:
            element = root.find(f"./joint[@name='{prefix}{suffix}']")
            key = suffix.removesuffix("_support")
            index = controls.get(key)
            axis = np.fromstring(element.find("axis").attrib["xyz"], sep=" ")
            divisor = 1 if name == "thumb" and suffix == "mcp_2" else 2
            if divisor == 1 or suffix.endswith("_support"):
                lim = element.find("limit")
                bounds[index] = [divisor * float(lim.get(label)) for label in ("lower", "upper")]
            self.chain.append((suffix, origin(element.find("origin")), index, axis, divisor))
        self.bounds = np.degrees([bounds[i] for i in range(len(self.parts))])
        self.samples = {}
        for part in self.parts:
            mesh = load_mesh(URDF, ROS_SRC, prefix + part, .001)
            full_bounds = mesh.min(axis=(0, 1)), mesh.max(axis=(0, 1))
            self.samples[part] = sample_patch(mesh, full_bounds, 950)
        self.labels = np.repeat(np.arange(len(self.parts)), [len(self.samples[p]) for p in self.parts])

    def links(self, angles):
        """Expand each physical angle into rolling-contact joint pairs."""
        pose = np.eye(4)
        out = {}
        radians = np.radians(angles)
        for suffix, base, index, axis, divisor in self.chain:
            pose = pose @ base
            if index is not None:
                rotation, _ = cv2.Rodrigues(axis * radians[index] / divisor)
                # DIP uses its own angle for both rolling joints, bypassing URDF mimic.
                pose = pose @ transform(rotation, [0, 0, 0])
            if suffix in self.samples:
                out[suffix] = pose
        return out

    def points(self, angles, camera_from_body):
        links = self.links(angles)
        return np.concatenate([apply(points, camera_from_body @ links[p])
                               for p, points in self.samples.items()])


def project(points, matrix, distortion):
    return cv2.projectPoints(points, np.zeros(3), np.zeros(3), matrix, distortion)[0][:, 0]


def front_points(points, labels, matrix, distortion, shape, bin_size=2):
    """Pick the nearest CAD surface per image bin and retain its link ID."""
    positive = points[:, 2] > 0
    points, labels = points[positive], labels[positive]
    if not len(points):
        return np.empty((0, 2), int), np.empty(0), np.empty(0, int)
    xy = np.rint(project(points, matrix, distortion)).astype(int)
    h, w = shape
    inside = (xy[:, 0] >= 0) & (xy[:, 0] < w) & (xy[:, 1] >= 0) & (xy[:, 1] < h)
    xy, z, labels = xy[inside], points[inside, 2], labels[inside]
    if not len(z):
        return xy, z, labels
    order = np.argsort(z)
    keys = xy[:, 0] // bin_size + (xy[:, 1] // bin_size) * ((w + bin_size - 1) // bin_size)
    _, first = np.unique(keys[order], return_index=True)
    ids = order[first]
    return xy[ids], z[ids], labels[ids]


class FrameFit:
    def __init__(self, model, pose, depth, mask, matrix, distortion, gate_mm, scoring_parts=None):
        self.model, self.pose, self.depth, self.mask = model, pose, depth, mask
        self.matrix, self.distortion = matrix, distortion
        self.gate = gate_mm / 1000
        self.h, self.w = depth.shape
        self.scoring_indices = tuple(model.parts.index(p) for p in (scoring_parts or model.parts))

    def measure(self, q, diagnostics=False, indices=None):
        pts = self.model.points(q, self.pose)
        xy, z, labels = front_points(pts, self.model.labels, self.matrix, self.distortion, self.depth.shape)
        x, y = xy.T
        residual = np.full(len(z), np.inf)
        for dx, dy in ((0, 0), (1, 0), (-1, 0), (0, 1), (0, -1)):
            u, v = np.clip(x + dx, 0, self.w - 1), np.clip(y + dy, 0, self.h - 1)
            measured = self.depth[v, u]
            error = np.where((measured > 0) & self.mask[v, u], np.abs(measured - z), np.inf)
            residual = np.minimum(residual, error + (abs(dx) + abs(dy)) * .0015)
        costs = np.minimum(residual / self.gate, 1.)
        per_link = [float(np.mean(costs[labels == i])) if np.any(labels == i) else 1.
                    for i in range(len(self.model.parts))]
        scoring = self.scoring_indices if indices is None else indices
        cost = float(np.mean([per_link[i] for i in scoring]))
        if not diagnostics:
            return cost
        info = {}
        for i, part in enumerate(self.model.parts):
            match = labels == i
            inliers = match & (residual < self.gate)
            info[part] = {"visible_bins": int(match.sum()), "inlier_bins": int(inliers.sum()),
                          "inlier_fraction": float(inliers.sum() / max(1, match.sum())),
                          "median_residual_mm": (float(np.median(residual[inliers]) * 1000)
                                                 if inliers.any() else None)}
        return cost, info

    def fit(self, seed, reacquire):
        lower, upper = self.model.bounds.T
        cache = {}

        def score(q):
            key = tuple(np.round(q, 4))
            if key not in cache:
                cache[key] = self.measure(q)
            return cache[key]

        seeds = [seed]
        if reacquire:
            seeds.extend(np.array([seed[0], seed[1], p, d])
                         for p in (15., 45., 85.) for d in (8., 35., 70.))
        best = min((np.clip(q, lower, upper) for q in seeds), key=score)
        for step in ((16., 8., 4., 2., 1.) if reacquire else (8., 4., 2., 1.)):
            for _ in range(3):
                alternatives = [best]
                for axis in np.eye(4):
                    alternatives.extend(np.clip(best + sign * step * axis, lower, upper)
                                        for sign in (-1, 1))
                # Correlated bends can preserve the fingertip and make single-axis search stall.
                coupled = np.array([0., 0., step, -step])
                alternatives.extend(np.clip(best + sign * coupled, lower, upper) for sign in (-1, 1))
                proposal = min(alternatives, key=score)
                if np.array_equal(proposal, best):
                    break
                best = proposal
        cost, info = self.measure(best, diagnostics=True)
        # A nearly flat local cost along one joint is insufficient evidence for that angle.
        sensitivity = {}
        for i, name in enumerate(self.model.angle_names):
            candidates = [np.clip(best + sign * 8 * np.eye(4)[i], lower, upper) for sign in (-1, 1)]
            deltas = [score(c) - cost for c in candidates if not np.array_equal(c, best)]
            sensitivity[name] = float(min(deltas)) if deltas else 0.
        return best, cost, info, sensitivity

    def joint_evidence(self, q, joints, evidence, args):
        """Test whether visible links constrain a joint after allowing the others to compensate."""
        supported = tuple(i for i, part in enumerate(self.model.parts)
                          if evidence[part]["inlier_bins"] >= args.min_bins
                          and evidence[part]["inlier_fraction"] >= args.min_fill)
        if not supported:
            return {}, {}
        lower, upper = self.model.bounds.T
        cache = {}

        def score(candidate):
            key = tuple(np.round(candidate, 4))
            if key not in cache:
                cache[key] = self.measure(candidate, indices=supported)
            return cache[key]

        def profile(candidate, fixed_index):
            best = candidate
            for step in (ANGLE_PROBE_DEG, ANGLE_PROBE_DEG / 2):
                for i in range(supported[-1] + 1):
                    if i == fixed_index:
                        continue
                    proposals = [best]
                    for direction in (-1, 1):
                        alternative = best.copy()
                        alternative[i] = np.clip(best[i] + direction * step, lower[i], upper[i])
                        proposals.append(alternative)
                    best = min(proposals, key=score)
            return score(best)

        sources, gaps = {}, {}
        base_cost = score(q)
        if base_cost > args.max_cost:
            return sources, gaps
        for joint in joints:
            i = self.model.angle_names.index(joint)
            # The pose of a proximal mesh is independent of joints farther down the chain.
            if not any(part >= i for part in supported):
                continue
            alternatives = []
            for direction in (-1, 1):
                other = q.copy()
                other[i] = np.clip(q[i] + direction * ANGLE_PROBE_DEG, lower[i], upper[i])
                if abs(other[i] - q[i]) >= ANGLE_PROBE_DEG / 2:
                    alternatives.append(profile(other, i))
            if not alternatives:
                continue
            gap = min(alternatives) - base_cost
            gaps[joint] = float(gap)
            if gap >= args.min_sensitivity:
                sources[joint] = "link_depth" if i in supported else "kinematic_inference"
        return sources, gaps


def fixed_pose(setup):
    if "body_pose_report" in setup:
        report = json.loads(Path(setup["body_pose_report"]).read_text())
        poses = [r for r in report["frames"] if r["detected"]]
        # Use the accepted registration closest to the median translation.
        if not poses:
            raise ValueError("body pose report has no accepted registrations")
        tv = np.array([r["translation_m"] for r in poses])
        idx = np.argmin(np.linalg.norm(tv - np.median(tv, axis=0), axis=1))
        setup_pose = poses[idx]
        return transform(cv2.Rodrigues(np.array(setup_pose["rvec"]))[0], tv[idx])
    return transform(cv2.Rodrigues(np.array(setup["body_rvec"], float))[0],
                     setup["body_translation_m"])


def side_tags(image, depth, matrix, distortion, detector, sizes, opts):
    corners, ids, _ = detector.detectMarkers(image)
    found = {}
    if ids is not None:
        for raw, id_ in zip(corners, ids.ravel()):
            key = str(id_)
            if key not in {"0", "1"} or key not in sizes:
                continue
            tag = tag_pose(raw[0], depth, matrix, distortion, sizes[key] / 1000, opts)
            if tag and "rotation" in tag:
                found[key] = transform(tag["rotation"], tag["translation"])
    return found


def pose_from_tags(tags, transforms, fixed):
    for key, observed in tags.items():
        if key not in transforms:
            continue
        estimate = observed @ np.linalg.inv(np.array(transforms[key], float))
        shift = np.linalg.norm(estimate[:3, 3] - fixed[:3, 3])
        angle = np.linalg.norm(cv2.Rodrigues(estimate[:3, :3] @ fixed[:3, :3].T)[0])
        if shift < .03 and angle < np.radians(20):
            return estimate, "tag_" + key
    return fixed, "fixed_body"


def opts():
    return argparse.Namespace(min_edge_px=16, min_depth_fill=.5, max_reprojection_px=1.5)


def tag_detector():
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return cv2.aruco.ArucoDetector(dictionary(), params)


def load_view(config, meta):
    setup = config["views"][meta["view"]].copy()
    if "body_pose_report" in setup:
        setup["body_pose_report"] = str(Path(config["_directory"]) / setup["body_pose_report"])
    return setup


def calibrate(args, config):
    """Estimate hand body <- side tag in stationary, independently aligned clips."""
    detector = tag_detector()
    transforms = {}
    for clip in args.clips:
        meta = json.loads((clip / "metadata.json").read_text())
        matrix, dist = camera_matrix(meta)
        body_from_camera = np.linalg.inv(fixed_pose(load_view(config, meta)))
        for row in json_rows(clip / "frames.jsonl"):
            stem = row["stem"]
            rgb = cv2.imread(str(clip / (stem + ".jpg")), cv2.IMREAD_GRAYSCALE)
            z = np.load(clip / (stem + ".npy")) * meta["depth_scale"]
            for id_, pose in side_tags(rgb, z, matrix, dist, detector, config["side_tag_sizes_mm"], opts()).items():
                transforms.setdefault(id_, []).append(body_from_camera @ pose)
    result = config.get("body_from_tag", {}).copy()
    counts = {}
    for id_, values in transforms.items():
        if len(values) < 5:
            continue
        u, _, vh = np.linalg.svd(np.mean([p[:3, :3] for p in values], axis=0))
        rotation = u @ np.diag([1, 1, np.linalg.det(u @ vh)]) @ vh
        result[id_] = transform(rotation, np.median([p[:3, 3] for p in values], axis=0)).tolist()
        counts[id_] = len(values)
    if not counts:
        raise ValueError("need at least five detections of side tag 0 or 1 in the setup clips")
    config.pop("_directory")
    config["body_from_tag"] = result
    config["tag_calibration_counts"] = counts
    dump(args.out, config)


def telemetry(clip, finger):
    snapshots = {r["snapshot"]["ts"]: r["snapshot"]
                 for r in json_rows(clip / "telemetry.jsonl") if "snapshot" in r}
    times = np.array(sorted(snapshots))
    def pair(t, limit):
        if t is None or not len(times):
            return {}, {}, None
        i = int(np.searchsorted(times, t))
        best = min(times[max(0, i-1):i+1], key=lambda x: abs(x-t))
        if abs(best-t) > limit:
            return {}, {}, None
        snap = snapshots[best]
        motors = {m["name"]: {k: m[k] for k in
                  ("position", "command", "goal", "velocity", "current", "current_signed", "online", "error")
                  if k in m} for m in snap["motors"] if m["unit"] == "hand"}
        hand = snap.get("hand_joints", {})
        baseline = hand.get("display_fingers", hand.get("fingers", {})).get(finger, {})
        return motors, baseline, (best-t)*1000
    return pair


def track(folder, model, config, args, detector, noise):
    meta = json.loads((folder / "metadata.json").read_text())
    setup = load_view(config, meta)
    matrix, distortion = camera_matrix(meta)
    fixed = fixed_pose(setup)
    defaults = [float(model.bounds[0].mean()), 0, 5, 5] if args.finger == "thumb" else [0, 0, 5, 5]
    seed = np.array(setup.get("initial_angles_deg", defaults) if args.finger == "middle" else defaults, float)
    frames = json_rows(folder / "frames.jsonl")
    rows = []
    mask = None
    pair = telemetry(folder, args.finger)
    rng = np.random.default_rng(args.seed)
    found = False
    joints = args.joints or ["pip", "dip"]
    distal_only = joints == ["pip", "dip"]
    for frame in frames:
        stem = frame["stem"]
        z = np.load(folder / (stem + ".npy")) * meta["depth_scale"]
        if mask is None:
            workspace = setup.get("finger_workspaces_px", {}).get(args.finger)
            if workspace is None and args.finger == "middle" and distal_only:
                workspace = setup["workspace_px"]
            mask = np.ones(z.shape, bool) if workspace is None else polygon(z.shape, workspace)
            tube = polygon(z.shape, setup["tube_px"]) if "tube_px" in setup else None
        tags = {}
        if config.get("side_tag_sizes_mm"):
            gray = cv2.imread(str(folder / (stem + ".jpg")), cv2.IMREAD_GRAYSCALE)
            tags = side_tags(gray, z, matrix, distortion, detector, config["side_tag_sizes_mm"], opts())
        pose, source = fixed, "fixed_body"
        if args.follow_tags:
            pose, source = pose_from_tags(tags, config.get("body_from_tag", {}), fixed)
            if source == "fixed_body":
                source = "unobserved_body"
        if noise:
            z = perturb(z, noise, rng, tube)
        t, domain = clock(frame, args.allow_host_time)
        motors, baseline, sync = pair(t, args.max_skew_ms / 1000)
        if not found and args.finger != "middle":
            for i, angle_name in enumerate(model.angle_names[:2]):
                seed[i] = baseline.get(angle_name, seed[i])
        obs = FrameFit(model, pose, z, mask, matrix, distortion, args.gate_mm)
        q, cost, evidence, sensitivity = obs.fit(seed, not found)
        sources, gaps = obs.joint_evidence(q, joints, evidence, args) if source != "unobserved_body" else ({}, {})
        angles = {j: float(q[model.angle_names.index(j)]) for j in sources}
        found = bool(angles)
        if found:
            seed = q
        rows.append({"t": t, "elapsed": frame["arrived"] - frames[0]["arrived"], "clock": domain,
                     "sync_ms": sync, "rgb_no": frame["rgb_no"], "motors": motors,
                     "geometry_baseline": baseline, "q_deg": angles, "candidate_deg": q.tolist(),
                     "mesh": evidence, "cost": cost, "sensitivity": sensitivity,
                     "joint_sources": sources, "profile_cost_increase": gaps, "body_pose_source": source,
                     "side_tags": sorted(tags), "camera_in_palm_m": (
                         (-pose[:3, :3].T @ pose[:3, 3]).tolist() if source != "unobserved_body" else None),
                     "rgbd": {j: sources.get(j) == "link_depth" for j in joints}})
    return {"metadata": meta, "rows": rows, "duration": rows[-1]["elapsed"], "source": str(folder)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    calibration = sub.add_parser("calibrate-tags")
    calibration.add_argument("clips", nargs="+", type=Path)
    run = sub.add_parser("trials")
    run.add_argument("root", type=Path)
    run.add_argument("--finger", default="middle", choices=FINGERS)
    run.add_argument("--joints", nargs="+", help="outputs to track (default: pip dip)")
    run.add_argument("--follow-tags", action="store_true", help="track calibrated side tags rather than hold fixed body")
    run.add_argument("--allow-host-time", action="store_true")
    run.add_argument("--max-skew-ms", type=float, default=50)
    run.add_argument("--quiet-s", type=float, default=2)
    run.add_argument("--gate-mm", type=float, default=9)
    run.add_argument("--min-bins", type=int, default=10)
    run.add_argument("--min-fill", type=float, default=.25)
    run.add_argument("--max-cost", type=float, default=.7)
    run.add_argument("--min-sensitivity", type=float, default=.008)
    run.add_argument("--noise", type=Path)
    run.add_argument("--seed", type=int, default=42)
    for mode in (run, calibration):
        mode.add_argument("--config", required=True, type=Path)
        mode.add_argument("--out", required=True, type=Path)
    args = parser.parse_args()
    config = json.loads(args.config.read_text())
    config["_directory"] = str(args.config.parent.resolve())
    args.out.parent.mkdir(parents=True, exist_ok=True)
    if args.command == "calibrate-tags":
        if args.out.parent.resolve() != args.config.parent.resolve():
            parser.error("save calibration next to the input config so palm report paths resolve")
        calibrate(args, config)
        return
    if args.follow_tags and not config.get("body_from_tag"):
        parser.error("--follow-tags needs a side-tag calibration")
    if args.gate_mm <= 0 or args.max_skew_ms <= 0 or args.quiet_s <= 0 or args.min_bins < 1:
        parser.error("gate, sync tolerance, stationary duration and minimum bins must be positive")
    noise = json.loads(args.noise.read_text()) if args.noise else {}
    model = Finger(args.finger)
    joints = args.joints or ["pip", "dip"]
    if len(set(joints)) != len(joints) or not set(joints) <= set(model.angle_names):
        parser.error(f"{args.finger} joint names must be unique and drawn from {', '.join(model.angle_names)}")
    detector = tag_detector()
    raw = []
    for path in sorted(args.root.glob("*/frames.jsonl")):
        meta = json.loads((path.parent / "metadata.json").read_text())
        if path.stat().st_size and meta["case"] != "bare":
            clip = track(path.parent, model, config, args, detector, noise)
            raw.append(clip)
            print(f"Processed {path.parent.name} ({len(clip['rows'])} frames)", flush=True)
    if not raw:
        parser.error("no trial frames found")
    # A stationary zero fixture is optional. Use its estimated offset for relative-angle comparison.
    zeros, baseline_zero = {}, {}
    for clip in raw:
        if clip["metadata"]["case"] != "neutral":
            continue
        view = clip["metadata"]["view"]
        if view in zeros:
            continue
        zeros[view] = {j: float(np.median(v)) for j in joints
                       if len(v := [r["q_deg"][j] for r in clip["rows"] if j in r["q_deg"]]) >= 10}
        baseline_zero[view] = {j: float(np.median(v)) for j in joints if len(v := [
            r["geometry_baseline"][j] for r in clip["rows"] if j in r["geometry_baseline"]]) >= 10}
    for clip in raw:
        zero = zeros.get(clip["metadata"]["view"], {})
        for row in clip["rows"]:
            row["q_deg"] = {j: v-zero.get(j, 0) for j, v in row["q_deg"].items()}
        clip["metrics"] = clip_metrics(clip, args.quiet_s, joints)
        clip["metrics"]["palm_marker_coverage"] = sum(bool(r["side_tags"]) for r in clip["rows"]) / len(clip["rows"])
        for joint, metrics in clip["metrics"]["joints"].items():
            metrics.pop("rgb_pose_coverage")
            metrics["kinematic_inference_coverage"] = sum(
                r["joint_sources"].get(joint) == "kinematic_inference" for r in clip["rows"]) / len(clip["rows"])
    report = rank_views(raw, joints)
    report.update({"clips": raw, "joints": joints, "settings": {"quiet_s": args.quiet_s,
                   "noise": noise, "follow_tags": args.follow_tags}, "geometry_baseline_by_view": baseline_zero,
                   "observed_neutral_deg": zeros, "mode": "mesh_no_finger_tags",
                   "observation_method": "urdf_mesh"})
    dump(args.out, report)
    print(json.dumps({k: v for k, v in report.items() if k != "clips"}, indent=2))


if __name__ == "__main__":
    main()
