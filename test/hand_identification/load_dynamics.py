"""Learn normal load and load-dependent joint motion from saved Desk experiments."""
from __future__ import annotations

import argparse
from dataclasses import dataclass
from functools import lru_cache
import json
from pathlib import Path

import numpy as np

from fit import regress, sequence_segments
from mesh_track import Finger
from observe import dump

WINDOW_S = .60
LOAD_SCALE = 1000.
LOAD_NOISE_RAW = 30.
MIN_PREDICTED_MOTION_DEG = 2.
MIN_CONSTRAINT_WINDOWS = 6


@lru_cache(maxsize=5)
def joint_limits(finger):
    model = Finger(finger)
    return dict(zip(model.angle_names, model.bounds))


@dataclass
class Segment:
    repeat: int
    case: str
    time: np.ndarray
    features: np.ndarray
    position: np.ndarray
    goal: np.ndarray
    goal_speed: np.ndarray
    loads: np.ndarray
    lag: np.ndarray
    has_history: np.ndarray
    demand: np.ndarray
    angles: np.ndarray
    desk_pose: list[dict]


def segments_for(clips, motors, joints, dt):
    for clip in clips:
        # The 3D targets can be missing while motor telemetry remains usable.
        for rows in sequence_segments(clip, [], motors, dt, .35):
            if len(rows) < 2 or any("current_signed" not in row["motors"][m]
                                    for row in rows for m in motors):
                continue
            time = np.array([row["t"] - rows[0]["t"] for row in rows])
            pos, goal, load = (np.array([[row["motors"][m][key] for m in motors] for row in rows])
                               for key in ("position", "goal", "current_signed"))
            if not np.isfinite([pos, goal, load]).all():
                continue
            lag = np.maximum(0, np.searchsorted(time, time - WINDOW_S + .002, side="right") - 1)
            elapsed = time - time[lag]
            has_history = elapsed >= WINDOW_S - dt
            goal_delta = goal - goal[lag]
            direction = np.sign(np.where(np.abs(goal_delta) >= .25, goal_delta, 0.))
            for i in range(1, len(time)):
                direction[i] = np.where(direction[i] != 0, direction[i], direction[i-1])
            speed = (pos - pos[lag]) / np.maximum(elapsed[:, None], dt)
            features = np.column_stack((np.ones(len(time)), pos / 100, speed / 100,
                                        direction, pos / 100 * direction))
            demand = (np.max(np.abs(goal - pos), axis=1) >= 2.) | (np.max(np.abs(goal_delta), axis=1) >= 1.)
            angles = np.array([[r["q_deg"].get(j, np.nan) for j in joints] for r in rows])
            meta = clip["metadata"]
            goal_speed = goal_delta / np.maximum(elapsed[:, None], dt)
            yield Segment(meta["repeat"], meta["case"], time, features, pos, goal, goal_speed, load / LOAD_SCALE,
                          lag, has_history, demand, angles, [r.get("geometry_baseline") or {} for r in rows])


def regular_samples(segment):
    """Use approximately one sample per bus diagnostic interval for calibration."""
    times = segment.time[segment.has_history]
    if not len(times):
        return np.empty(0, dtype=int)
    return np.flatnonzero(segment.has_history)[np.unique(
        np.floor(times / WINDOW_S), return_index=True)[1]]


def residual_transform(errors):
    center = np.median(errors, axis=0)
    centered = errors - center
    scale = np.maximum(LOAD_NOISE_RAW / LOAD_SCALE,
                       1.4826 * np.median(np.abs(centered), axis=0))
    # Winsorize for a robust covariance. Shrink toward independent channel noise.
    clipped = np.clip(centered / scale, -3., 3.) * scale
    cov = clipped.T @ clipped / len(clipped)
    cov = .75 * cov + .25 * np.diag(scale**2) + np.eye(len(scale)) * (LOAD_NOISE_RAW / LOAD_SCALE)**2
    return center, np.linalg.inv(np.linalg.cholesky(cov)).T


def distance(errors, center, whitening):
    return np.linalg.norm((errors - center) @ whitening, axis=1)


def fit_reference(training):
    blocks = [(s, regular_samples(s)) for s in training]
    x = np.concatenate([s.features[i] for s, i in blocks])
    y = np.concatenate([s.loads[i] for s, i in blocks])
    coeff = regress(x, y, 1.)
    if coeff is None:
        return None
    for _ in range(2):
        residual = y - x @ coeff
        center, whitening = residual_transform(residual)
        gap = distance(residual, center, whitening)
        inliers = gap <= np.quantile(gap, .85)
        trimmed = regress(x[inliers], y[inliers], 1.)
        if trimmed is not None:
            coeff = trimmed
    residuals = [(s.loads - s.features @ coeff, s, i) for s, i in blocks]
    errors = np.concatenate([e[i] for e, _, i in residuals])
    changes = np.concatenate([e[i] - e[s.lag[i]] for e, s, i in residuals])
    model = {"coefficients": coeff, "training_samples": len(x)}
    for key, values in (("level", errors), ("change", changes)):
        center, whitening = residual_transform(values)
        scores = distance(values, center, whitening)
        model[key] = {"center": center, "whitening": whitening,
                      "threshold": max(1., float(np.quantile(scores, .90)))}
    return model


def classify(segment, reference):
    residual = segment.loads - segment.features @ reference["coefficients"]
    scores = []
    for key, values in (("level", residual), ("change", residual - residual[segment.lag])):
        model = reference[key]
        scores.append(distance(values, model["center"], model["whitening"]) / model["threshold"])
    score = np.maximum(*scores)
    high = (score > 1) & segment.has_history
    accumulated = np.r_[0, np.cumsum(high)]
    recent = accumulated[1:] > accumulated[segment.lag]
    stable = segment.has_history & ~recent
    # A recent jump excludes training frames. A return to the expected load can
    # release the movement limit immediately, even though the jump is still recent.
    candidate = (scores[0] > 1) & segment.has_history & segment.demand
    return score, stable, candidate


def model_support(position, model):
    lo, hi = model["stable_encoder_bounds_pct"]
    return np.all((position >= lo) & (position <= hi), axis=1)


def nominal_prediction(segment, model, coefficient_key):
    return np.clip(segment.features @ model[coefficient_key], *model["joint_bounds_deg"])


def motion_windows(segment, candidate, normal, joint, model):
    support = model_support(segment.position, model)
    goal_support = model_support(segment.goal, model)
    motor_count = segment.position.shape[1]
    direction = segment.features[:, 1 + 2 * motor_count:1 + 3 * motor_count]
    goal_features = np.column_stack((np.ones(len(segment.time)), segment.goal / 100,
                                     segment.goal_speed / 100, direction, segment.goal / 100 * direction))
    expected_from_goal = np.clip(goal_features @ model["coefficients"], *model["joint_bounds_deg"])
    windows = []
    active = np.flatnonzero(candidate & support)
    for interval in np.split(active, np.flatnonzero(np.diff(active) > 1) + 1):
        if not len(interval):
            continue
        bins = np.floor((segment.time[interval] - segment.time[interval[0]]) / WINDOW_S)
        for block in np.split(interval, np.flatnonzero(np.diff(bins)) + 1):
            measured = block[np.isfinite(segment.angles[block, joint])]
            if len(measured) < 3:
                continue
            j, i = measured[[0, -1]]
            if segment.time[i] - segment.time[j] < WINDOW_S / 2:
                continue
            expected = abs(normal[i] - normal[j])
            if goal_support[i] and goal_support[j]:
                expected = max(expected, abs(expected_from_goal[i] - expected_from_goal[j]))
            if expected >= MIN_PREDICTED_MOTION_DEG:
                observed = abs(segment.angles[i, joint] - segment.angles[j, joint])
                windows.append((float(expected), float(observed)))
    return windows


def limit_motion(normal, candidate, gain, bounds):
    if gain is None:
        return normal.copy()
    predicted = normal.copy()
    for i in range(1, len(normal)):
        if candidate[i]:
            predicted[i] = np.clip(predicted[i - 1] + gain * (normal[i] - normal[i - 1]), *bounds)
    return predicted


def fit_joint(training, labels, joint, bounds):
    usable = [(s, np.isfinite(s.angles[:, joint]), stable)
              for s, (_, stable, _) in zip(training, labels)]
    all_x = np.concatenate([s.features[valid] for s, valid, _ in usable])
    all_y = np.concatenate([s.angles[valid, joint] for s, valid, _ in usable])
    stable_x = np.concatenate([s.features[valid & stable] for s, valid, stable in usable])
    stable_y = np.concatenate([s.angles[valid & stable, joint] for s, valid, stable in usable])
    if len(stable_x) and np.linalg.matrix_rank(stable_x[:, :1 + training[0].position.shape[1]]) >= 2:
        coeff = regress(stable_x, stable_y[:, None], 1.)
    else:
        coeff = None
    model = {"training_observed_frames": len(all_x), "training_stable_frames": len(stable_x)}
    if coeff is None:
        return model
    stable_positions = np.concatenate([s.position[valid & stable] for s, valid, stable in usable])
    model.update(coefficients=coeff[:, 0], joint_bounds_deg=bounds,
                 stable_encoder_bounds_pct=np.vstack((stable_positions.min(axis=0), stable_positions.max(axis=0))))
    windows = [(s.repeat, motion_windows(s, candidate, nominal_prediction(s, model, "coefficients"),
                                         joint, model))
               for s, (_, _, candidate) in zip(training, labels)]
    examples = [pair for _, batch in windows for pair in batch]
    gain = None
    if len(examples) >= MIN_CONSTRAINT_WINDOWS and len({r for r, batch in windows if batch}) >= 2:
        gain = float(np.clip(np.median([obs / ref for ref, obs in examples]), 0, 1))
    blind = regress(all_x, all_y[:, None], 1.)
    model.update(encoder_baseline_coefficients=blind[:, 0], motion_gain=gain,
                 training_candidate_windows=len(examples))
    return model


def evaluate_joint(segments, labels, joint, model):
    held = {}
    windows = []
    for segment, (_, stable, candidate) in zip(segments, labels):
        observed = segment.angles[:, joint]
        support = model_support(segment.position, model)
        normal = nominal_prediction(segment, model, "coefficients")
        blind = nominal_prediction(segment, model, "encoder_baseline_coefficients")
        prediction = limit_motion(normal, candidate, model["motion_gain"], model["joint_bounds_deg"])
        metrics = held.setdefault(segment.repeat, {"stable": [], "candidate": []})
        errors = (normal, prediction, blind)
        for key, mask in (("stable", stable), ("candidate", candidate)):
            use = mask & support & np.isfinite(observed)
            metrics[key].extend(np.column_stack([(p[use] - observed[use])**2 for p in errors]).tolist())
        windows.extend(motion_windows(segment, candidate, normal, joint, model))
    scores = {}
    for repeat, subsets in held.items():
        scores[repeat] = {}
        for name, errors in subsets.items():
            if not errors:
                continue
            normal, limited, baseline = np.sqrt(np.mean(errors, axis=0))
            scores[repeat][name] = {"frames": len(errors), "stable_rule_rmse_deg": float(normal),
                                     "limited_rmse_deg": float(limited), "encoder_only_rmse_deg": float(baseline)}
    return scores, {"window_count": len(windows),
                    "observed_stationary_windows": sum(obs <= MIN_PREDICTED_MOTION_DEG for _, obs in windows),
                    "median_motion_ratio": float(np.median([obs / ref for ref, obs in windows])) if windows else None}


def export_replay(path, finger, motors, joints, dt, validation, labels, models, zero):
    clips = []
    angle_keys = ("cmc", "mcp", "pip", "dip") if finger == "thumb" else ("mcp_flex", "mcp_spread", "pip", "dip")
    for number, (s, (score, stable, candidate)) in enumerate(zip(validation, labels), 1):
        if len(s.time) < 4:
            continue
        support = [model_support(s.position, models[j]) for j in joints]
        if not np.any(support):
            continue
        normal = [nominal_prediction(s, models[j], "coefficients") for j in joints]
        predicted = [limit_motion(q, candidate, models[j]["motion_gain"], models[j]["joint_bounds_deg"])
                     for q, j in zip(normal, joints)]
        baseline = [nominal_prediction(s, models[j], "encoder_baseline_coefficients") for j in joints]
        frames = []
        for row in range(len(s.time)):
            limited_joints = []
            if candidate[row]:
                limited_joints = [j for j, valid in zip(joints, support)
                                  if valid[row] and models[j]["motion_gain"] is not None and models[j]["motion_gain"] < 1]
                status = "limited" if limited_joints else "load_change"
            else:
                status = "stable" if stable[row] else "transition"
            observed = [float(value + zero.get(j, 0.)) if np.isfinite(value) else None
                        for j, value in zip(joints, s.angles[row])]
            frames.append({"observed": observed,
                           "predicted": [float(p[row] + zero.get(j, 0.)) if valid[row] else None
                                         for j, p, valid in zip(joints, predicted, support)],
                           "ungated": [float(p[row] + zero.get(j, 0.)) if valid[row] else None
                                       for j, p, valid in zip(joints, baseline, support)],
                           "base": [s.desk_pose[row].get(key) for key in angle_keys],
                           "motor_percent": s.position[row].tolist(),
                           "load_raw": (s.loads[row] * LOAD_SCALE).tolist(),
                           "load_score": float(score[row]), "load_state": status,
                           "limited_joints": limited_joints})
        count = sum(f["load_state"] == "limited" for f in frames)
        label = f"{s.case} · repeat {s.repeat} · {number}"
        if count:
            label += f" · 제한 {count}프레임"
        clips.append({"label": label, "frames": frames})
    if clips:
        clips.sort(key=lambda clip: (
            any(f["load_state"] == "limited" for f in clip["frames"]), len(clip["frames"])), reverse=True)
        dump(path, {"format": "hopejr-desk-finger-replay-v3", "experiment": "load_dynamics",
                    "finger": finger, "motors": motors, "joints": joints, "step_s": dt, "clips": clips})
    return bool(clips)


def analyze(job, output, observations_path=None):
    protocol = json.loads((job / "protocol.json").read_text())
    observations = json.loads((observations_path or job / "observations.json").read_text())
    motors = list(protocol.get("axes", {})) or [protocol.get("motor", "middle_pip_dip")]
    joints = observations["joints"]
    view = protocol["view"]
    repeat_count = protocol["repeats"]
    holdout = list(range(max(3, repeat_count - 1), repeat_count + 1))
    dt = 1 / 30
    clips = [c for c in observations["clips"] if c["metadata"]["view"] == view
             and c["metadata"]["case"] != "neutral"]
    data = list(segments_for(clips, motors, joints, dt))
    training = [s for s in data if s.repeat not in holdout]
    validation = [s for s in data if s.repeat in holdout]
    reference = fit_reference(training) if training else None
    report = {"motors": motors, "holdout_repeats": holdout, "window_s": WINDOW_S, "joints": {},
              "load_signal": "signed Present_Load (raw)",
              "feature_order": ["1"] + [f"{n}:{field}" for field in
                  ("position/100", "speed/100", "direction", "position/100*direction") for n in motors]}
    output.mkdir(parents=True, exist_ok=True)
    replay = None
    if reference is not None and validation:
        train_states = [classify(s, reference) for s in training]
        held_states = [classify(s, reference) for s in validation]
        models = {}
        indices = []
        zero = observations.get("observed_neutral_deg", {}).get(view, {})
        report["angle_zero_deg"] = zero
        bounds = joint_limits(protocol.get("finger", "middle"))
        for index, joint in enumerate(joints):
            model = fit_joint(training, train_states, index, bounds[joint] - zero.get(joint, 0.))
            if "coefficients" in model:
                model["held_out"], model["held_out_candidate_windows"] = evaluate_joint(
                    validation, held_states, index, model)
                models[joint] = model
                indices.append(index)
            report["joints"][joint] = model
        report["load_reference"] = reference
        report["validation_frames"] = sum(len(s.time) for s in validation)
        report["validation_candidate_frames"] = sum(int(candidate.sum()) for _, _, candidate in held_states)
        if models:
            for s in validation:
                s.angles = s.angles[:, indices]
            path = output / "desk_replay_load.json"
            if export_replay(path, protocol["finger"], motors, list(models), dt, validation, held_states, models, zero):
                replay = str(path)
    report["status"] = "fitted" if replay else "insufficient_joint_evidence" if reference is not None else "insufficient_load_data"
    report["desk_replay"] = replay
    report_path = output / "load_dynamics.json"
    report_path.write_text(json.dumps(report, indent=2, allow_nan=False, default=lambda x: x.tolist()) + "\n")
    return {"job": job.name, "status": report["status"], "report": str(report_path), "desk_replay": replay}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="a recorded motor job or the parent run directory")
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    jobs = ([args.run] if (args.run / "protocol.json").is_file() else
            [path.parent for path in sorted(args.run.glob("*/protocol.json"))])
    jobs = [job for job in jobs if (job / "observations.json").is_file()]
    if not jobs:
        parser.error("no saved protocols with observations.json")
    out = args.out or args.run / "load_analysis"
    reports = []
    for job in jobs:
        result = analyze(job, out / job.name if len(jobs) > 1 else out)
        reports.append(result)
        print(f"{job.name} {result['status']}", flush=True)
    dump(out / "summary.json", reports)
    print(out.resolve(), flush=True)


if __name__ == "__main__":
    main()
