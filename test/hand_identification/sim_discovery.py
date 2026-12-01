"""Test which single RGB-D views recover known tendon rules from unmarked CAD."""
from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path

import cv2
import numpy as np

from mesh_track import Finger, FrameFit, PARTS, apply, project, transform
from observe import dump
from palm import ROS_SRC, URDF, load_mesh

DT = .10
JOINTS = ("pip", "dip")
CASES = ("free", "pip_stop", "dip_stop")
CAMERAS = ((0, 0, .50), (35, 0, .50), (75, 0, .50), (35, 20, .50), (35, 0, .65))
SHAPE = (480, 848)
K = np.array([[590., 0., 424.], [0., 590., 240.], [0., 0., 1.]])
TRUTH = np.array([118., .20, .08, .61, 24., 17., .17, .24])
PARAMS = ("gain_deg", "slack_closing", "slack_opening", "pip_share",
          "pip_stop_deg", "dip_stop_deg", "pip_tau_s", "dip_tau_s")


def rules(u, closing, case, params):
    gain, slack_close, slack_open, share, pip_stop, dip_stop, tau_pip, tau_dip = params
    total = gain * np.maximum(0, u - np.where(closing, slack_close, slack_open))
    p, d = total * share, total * (1 - share)
    if case == "pip_stop":
        p = np.minimum(p, pip_stop)
        d = total - p
    elif case == "dip_stop":
        d = np.minimum(d, dip_stop)
        p = total - d
    target = np.column_stack((p, d))
    alpha = 1 - np.exp(-DT / np.array([tau_pip, tau_dip]))
    q = np.zeros_like(target)
    for index in range(1, len(q)):
        q[index] = q[index - 1] + alpha * (target[index] - q[index - 1])
    return q


def trajectories():
    trials = []
    for repeat, (peak, ramp) in enumerate(((.91, 9), (.78, 13), (.87, 11), (.95, 14)), 1):
        u = np.r_[np.zeros(4), np.linspace(0, peak, ramp)[1:],
                  np.full(5, peak), np.linspace(peak, .35, ramp)[1:],
                  np.full(5, .35), np.linspace(.35, 0, 6)[1:], np.zeros(4)]
        direction = np.sign(np.diff(u, prepend=u[0]))
        for index in range(1, len(direction)):
            if direction[index] == 0:
                direction[index] = direction[index - 1]
        for case in CASES:
            closing = direction >= 0
            trials.append({"case": case, "repeat": repeat, "u": u, "closing": closing,
                           "truth": rules(u, closing, case, TRUTH)})
    return trials


def camera_pose(azimuth, elevation, distance):
    az, el = np.radians([azimuth, elevation])
    target = np.array([.012, .004, .129])
    offset = np.array([np.sin(az)*np.cos(el), -np.cos(az)*np.cos(el), np.sin(el)])
    camera = target + offset * distance
    z = -offset
    x = np.cross([0., 0., -1.], z)
    x /= np.linalg.norm(x)
    rotation = np.stack((x, np.cross(z, x), z))
    return transform(rotation, -rotation @ camera), camera.tolist()


def surfaces(finger, rng, count):
    out = {}
    for part in PARTS:
        triangles = load_mesh(URDF, ROS_SRC, f"hand_{finger}_{part}", .001)
        out[part] = sample(triangles, rng, count)
    return out


def sample(triangles, rng, count):
    weights = np.linalg.norm(np.cross(triangles[:, 1] - triangles[:, 0],
                                      triangles[:, 2] - triangles[:, 0]), axis=1)
    selected = triangles[rng.choice(len(triangles), size=count, p=weights / weights.sum())]
    uv = rng.random((count, 2))
    uv[uv.sum(axis=1) > 1] = 1 - uv[uv.sum(axis=1) > 1]
    return selected[:, 0] + uv[:, :1] * (selected[:, 1] - selected[:, 0]) + uv[:, 1:] * (
        selected[:, 2] - selected[:, 0])


def raster(points, pose):
    pts = apply(points, pose)
    uv = np.rint(project(pts, K, None)).astype(int)
    h, w = SHAPE
    ok = (pts[:, 2] > 0) & (uv[:, 0] >= 0) & (uv[:, 0] < w) & (uv[:, 1] >= 0) & (uv[:, 1] < h)
    z = np.full(h*w, np.inf)
    np.minimum.at(z, uv[ok, 0] + w*uv[ok, 1], pts[ok, 2])
    return z.reshape(SHAPE)


def camera_trial(candidate, preview_dir):
    cv2.setNumThreads(1)
    az, el, distance = candidate
    pose, xyz = camera_pose(*candidate)
    rng = np.random.default_rng(4811)
    middle = Finger("middle")
    middle_mesh = surfaces("middle", rng, 18500)
    fixed = [sample(load_mesh(URDF, ROS_SRC, "hand_hand", .001), rng, 35000)]
    for finger in ("index", "ring", "pinky"):
        static = Finger(finger).links([4, 0, 8, 5])
        fixed.extend(apply(pts, static[k]) for k, pts in surfaces(finger, rng, 9000).items())
    background = raster(np.concatenate(fixed), pose)
    # Project a generous reachable region from CAD, independent of the true trajectory.
    samples = np.concatenate([middle.points([10, 0, p, d], pose)
                              for p in (0, 28, 60, 85) for d in (0, 25, 50, 75)])
    uv = project(samples, K, None)
    x0, y0 = np.maximum(np.floor(uv.min(axis=0) - 9).astype(int), 0)
    x1, y1 = np.minimum(np.ceil(uv.max(axis=0) + 9).astype(int), (SHAPE[1], SHAPE[0]))
    mask = np.zeros(SHAPE, bool)
    mask[y0:y1, x0:x1] = True
    results = []
    preview = []
    for trial in trajectories():
        outputs = []
        seed_q = np.array([8., 0., 0., 0.])
        prev_ok = False
        for f, q in enumerate(trial["truth"]):
            truth = np.r_[8., 0., q]
            links = middle.links(truth)
            dynamic = np.concatenate([apply(pts, links[k]) for k, pts in middle_mesh.items()])
            depth = np.minimum(background, raster(dynamic, pose))
            valid = np.isfinite(depth)
            depth[valid] = np.round((depth[valid] + rng.normal(0, .0009, valid.sum())) * 1000) / 1000
            depth[~valid] = 0
            # Dark surface holes and sporadic background-depth returns.
            window = depth[y0:y1, x0:x1]
            holes = rng.random((max(1, (len(window)+3)//4), max(1, (window.shape[1]+3)//4)))
            holes = holes.repeat(4, 0).repeat(4, 1)[:len(window), :window.shape[1]]
            window[holes < .055] = 0
            window[(holes > .981) & (window > 0)] += .024
            obs = FrameFit(middle, pose, depth, mask, K, None, 10)
            estimated, cost, evidence, sensitivity = obs.fit(seed_q, f == 0 or (not prev_ok and f % 4 == 0))
            ok = cost < .78 and all(evidence[link]["inlier_bins"] >= 8
                                   and evidence[link]["inlier_fraction"] >= .22
                                   for link in ("pip", "dip_1", "dip_2"))
            if ok:
                seed_q = estimated
            prev_ok = ok
            estimate = [float(estimated[i]) if ok and sensitivity[j] >= .006 else None
                        for i, j in enumerate(JOINTS, 2)]
            outputs.append(estimate)
            if trial["repeat"] == 4 and trial["case"] in {"free", "pip_stop"}:
                preview.append((trial["case"], f, depth.astype(np.float32), truth, estimated, estimate))
        results.append({k: v.tolist() if isinstance(v, np.ndarray) else v for k, v in trial.items()}
                       | {"estimated": outputs})
    name = f"az{az}_el{el}_{int(distance*100)}cm"
    if preview_dir:
        np.savez_compressed(preview_dir / (name + ".npz"),
                            case=[x[0] for x in preview], frame=[x[1] for x in preview],
                            depth=np.stack([x[2] for x in preview]), truth=[x[3] for x in preview],
                            estimated=[x[4] for x in preview],
                            accepted=np.array([x[5] for x in preview], float), body_pose=pose)
    return {"view": name, "azimuth_deg": az, "elevation_deg": el, "distance_m": distance,
            "camera_xyz_body_m": xyz, "trials": results}


def trial_inputs(trial):
    return np.asarray(trial["u"]), np.asarray(trial["closing"]), trial["case"]


def observed_rmse(errors):
    data = np.asarray(errors)
    return [float(np.sqrt(np.mean(column[np.isfinite(column)] ** 2)))
            if np.isfinite(column).any() else None for column in data.T]


def fit_rules(trials, pin, variant):
    lower = np.array([60., 0., 0., .30, 8., 8., .045, .045])
    upper = np.array([165., .40, .40, .80, 58., 58., .65, .65])
    steps = np.array([14., .05, .05, .08, 8., 8., .075, .075])
    start = np.array([100., .13, .13, .55, 28., 21., .22, .22])
    data = [(trial_inputs(t), np.array(t[pin], float)) for t in trials]
    active = [0, 1, 3, 6, 7] if variant == "lag" else (
              [0, 1, 2, 3, 6, 7] if variant == "history" else list(range(8)))

    def prediction(params, inputs):
        u, closing, case = inputs
        if variant == "lag":
            closing = np.ones_like(closing)
        return rules(u, closing, case if variant == "full" else "free", params)

    def cost(params):
        values = []
        for inputs, q in data:
            error = (prediction(params, inputs) - q)**2
            if np.isfinite(error).any():
                values.append(np.nanmean(error))
        return float(np.mean(values)) if values else np.inf

    best = start
    score = cost(best)
    for scale in (1, .5, .25, .125, .0625):
        for _ in range(14):
            improved = False
            for i in active:
                for sign in (1, -1):
                    candidate = best.copy()
                    candidate[i] = np.clip(candidate[i] + sign*steps[i]*scale, lower[i], upper[i])
                    new = cost(candidate)
                    if new < score - 1e-9:
                        best, score = candidate, new
                        improved = True
            if not improved:
                break
    return best, prediction


def summarize(case_trials, control=None):
    data_key = "truth" if control else "estimated"
    train = [t for t in case_trials if t["repeat"] <= 2]
    test = [t for t in case_trials if t["repeat"] > 2]
    candidates = {}
    motor, observed = [], []
    for trial in train:
        u = np.asarray(trial["u"])
        motor.extend(np.c_[np.ones(len(u)), u])
        observed.extend(trial[data_key])
    motor, observed = np.asarray(motor), np.asarray(observed, float)
    e = np.concatenate([np.array(t[data_key], float) - np.array(t["truth"]) for t in test])
    coverage = float(np.isfinite(e).all(axis=1).mean())
    tracking = {"tracking_rmse_deg": observed_rmse(e), "joint_coverage": coverage}
    if np.any(np.isfinite(observed).sum(axis=0) < 16) or not coverage:
        return tracking | {"models": {}, "status": "insufficient joint observations"}
    beta = np.column_stack([np.linalg.lstsq(motor[np.isfinite(observed[:, j])],
                            observed[np.isfinite(observed[:, j]), j], rcond=None)[0] for j in range(2)])
    candidates["motor_only"] = (None, lambda inputs: np.c_[np.ones(len(inputs[0])), inputs[0]] @ beta)
    for variant in ("lag", "history", "full"):
        params, model = fit_rules(train, data_key, variant)
        candidates[variant] = (params, lambda inputs, p=params, m=model: m(p, inputs))
    scores = {}
    for name, (params, predict) in candidates.items():
        truth_errors, observed_errors, per_case = [], [], {}
        for trial in test:
            predicted = predict(trial_inputs(trial))
            errors = predicted - np.array(trial["truth"])
            truth_errors.extend(errors)
            observed_errors.extend(predicted - np.array(trial[data_key], float))
            per_case.setdefault(trial["case"], []).extend(errors)
            trial.setdefault("predictions", {})[name] = predicted.tolist()
        scores[name] = {"holdout_truth_rmse_deg": np.sqrt(np.mean(np.square(truth_errors), axis=0)).tolist(),
                        "holdout_observed_rmse_deg": observed_rmse(observed_errors),
                        "worst_case_rmse_deg": float(max(np.sqrt(np.mean(np.square(v))) for v in per_case.values())),
                        "params": dict(zip(PARAMS, params.tolist())) if params is not None else None}
    return tracking | {"models": scores}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--workers", type=int, default=3)
    parser.add_argument("--save-depth", action="store_true")
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    cv2.setNumThreads(1)
    oracle = summarize(trajectories(), control=True)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        jobs = [pool.submit(camera_trial, pos, args.out if args.save_depth else None) for pos in CAMERAS]
        reports = []
        for job in jobs:
            report = job.result()
            report.update(summarize(report["trials"]))
            reports.append(report)
            print(report["view"], report["tracking_rmse_deg"],
                  report["models"].get("full", {}).get("holdout_truth_rmse_deg"), flush=True)
    reports.sort(key=lambda r: (r["models"].get("full", {}).get("worst_case_rmse_deg", float("inf")),
                               -r["joint_coverage"]))
    dump(args.out / "experiment.json", {"dt_s": DT, "truth_params": dict(zip(PARAMS, TRUTH.tolist())),
         "oracle": oracle, "train_repeats": [1, 2], "holdout_repeats": [3, 4], "ranked_views": reports})


if __name__ == "__main__":
    main()
