"""Compare motor-only and history-dependent joint models on held-out trials."""
from __future__ import annotations

import argparse
from collections import defaultdict
from itertools import combinations
import json
from pathlib import Path

import numpy as np

from observe import dump


def sequence_segments(clip, joints, motors, dt, jitter):
    segments = []
    segment = []
    for row in clip["rows"]:
        valid = (row["t"] is not None and all(j in row["q_deg"] for j in joints)
                 and all(row["motors"].get(m, {}).get("online")
                         and not row["motors"][m].get("error") for m in motors))
        if segment and (not valid or abs(row["t"] - segment[-1]["t"] - dt) > jitter * dt):
            segments.append(segment)
            segment = []
        if valid:
            segment.append(row)
    if segment:
        segments.append(segment)
    return segments


def collect(segments, joints, motors):
    for segment in segments:
        if len(segment) < 2:
            continue
        u = np.array([[r["motors"][m]["position"] / 100 for m in motors] for r in segment])
        q = np.array([[r["q_deg"][j] for j in joints] for r in segment])
        yield u, q


def design(u, q, dynamic):
    if dynamic:
        return np.column_stack((np.ones(len(u) - 1), u[1:], u[:-1], q[:-1]))
    return np.column_stack((np.ones(len(u) - 1), u[1:]))


def train(sequences, dynamic, ridge):
    if not sequences:
        return None
    x = np.concatenate([design(u, q, dynamic) for u, q in sequences])
    y = np.concatenate([q[1:] for _, q in sequences])
    return regress(x, y, ridge)


def regress(x, y, ridge):
    if len(x) < max(20, 4 * x.shape[1]):
        return None
    # Standardize regularization, then export coefficients in original units.
    mean = x[:, 1:].mean(axis=0)
    scale = x[:, 1:].std(axis=0)
    scale[scale < 1e-8] = 1
    x_scaled = np.column_stack((x[:, 0], (x[:, 1:] - mean) / scale))
    penalty = np.sqrt(ridge) * np.eye(x.shape[1])
    penalty[0, 0] = 0
    beta, _, _, _ = np.linalg.lstsq(np.vstack((x_scaled, penalty)),
                                   np.vstack((y, np.zeros((x.shape[1], y.shape[1])))), rcond=None)
    beta[1:] /= scale[:, None]
    beta[0] -= mean @ beta[1:]
    return beta


def fit_partial(clips, joints, args, dt):
    """Fit each available angle without requiring simultaneous finger observations."""
    fitted = {}
    coverage = {}
    for joint in joints:
        data = []
        for clip in clips:
            segments = sequence_segments(clip, [joint], args.motors, dt, args.dt_jitter)
            data.append((clip["metadata"], segments))
        train_data = [s for m, segs in data if m["repeat"] not in args.holdout for s in segs]
        training_rows = [row for segment in train_data for row in segment]
        coverage[joint] = {"training_frames": len(training_rows),
                           "training_transitions": sum(len(segment) - 1 for segment in train_data),
                           "held_out_frames": sum(len(segment) for meta, segs in data
                                                  if meta["repeat"] in args.holdout for segment in segs)}
        if not training_rows:
            continue
        inputs = np.array([[r["motors"][m]["position"] / 100 for m in args.motors] for r in training_rows])
        x = np.column_stack((np.ones(len(inputs)), inputs))
        # A constant or collinear drive does not independently identify all motor effects.
        if np.linalg.matrix_rank(x) < x.shape[1]:
            continue
        bounds = np.vstack((inputs.min(axis=0), inputs.max(axis=0)))
        dynamic = train(list(collect(train_data, [joint], args.motors)), True, args.ridge)
        if coverage[joint]["held_out_frames"] and not any(
                len(segment) > 1 for meta, segments in data if meta["repeat"] in args.holdout
                for segment in segments):
            dynamic = None
        if dynamic is not None:
            result = {"kind": "arx", "coefficients": dynamic.tolist()}
        else:
            values = np.array([[r["q_deg"][joint]] for r in training_rows])
            static = regress(x, values, args.ridge)
            if static is None:
                continue
            result = {"kind": "static", "coefficients": static.tolist()}
        result["input_bounds_pct"] = {
            m: (bounds[:, i] * 100).tolist() for i, m in enumerate(args.motors)}
        result["held_out_trials"] = []
        for meta, segments in data:
            if meta["repeat"] not in args.holdout:
                continue
            if dynamic is not None:
                validation = evaluate(list(collect(segments, [joint], args.motors)), dynamic, True, [joint])
            else:
                rows = [row for segment in segments for row in segment]
                u = np.array([[r["motors"][m]["position"] / 100 for m in args.motors] for r in rows])
                if not len(u):
                    continue
                u_x = np.column_stack((np.ones(len(u)), u))
                y = np.array([r["q_deg"][joint] for r in rows])
                validation = {"frame_count": len(y),
                              "rmse_deg": float(np.sqrt(np.mean((u_x @ static[:, 0] - y) ** 2)))}
            if validation:
                result["held_out_trials"].append({"case": meta["case"], "repeat": meta["repeat"], **validation})
        fitted[joint] = result
    return {"view": args.view, "sample_period_s": dt, "holdout_repeats": args.holdout,
            "motors": args.motors, "output_joints_deg": joints,
            "status": "partial" if fitted else "insufficient_evidence",
            "joint_coverage": coverage, "partial_joint_models": fitted}


def evaluate(sequences, beta, dynamic, joints):
    if beta is None or not sequences:
        return None
    one_step, rollout = [], []
    for u, q in sequences:
        x = design(u, q, dynamic)
        one_step.append(x @ beta - q[1:])
        if dynamic:
            predictions = np.empty_like(q[1:])
            previous = q[0]
            for k, row in enumerate(x):
                features = np.r_[row[:-len(joints)], previous]
                previous = features @ beta
                predictions[k] = previous
            rollout.append(predictions - q[1:])
    errors = np.concatenate(one_step)
    report = {"transition_count": len(errors),
              "one_step_rmse_deg": dict(zip(joints, np.sqrt(np.mean(errors ** 2, axis=0)).tolist()))}
    if rollout:
        errors = np.concatenate(rollout)
        report["segment_rollout_rmse_deg"] = dict(zip(
            joints, np.sqrt(np.mean(errors ** 2, axis=0)).tolist()))
    return report


def evaluate_geometry(segments, zero, joints):
    if not all(j in zero for j in joints):
        return None
    errors = [[row["geometry_baseline"][j] - zero[j] - row["q_deg"][j] for j in joints]
              for segment in segments for row in segment[1:]
              if all(j in row["geometry_baseline"] for j in joints)]
    if not errors:
        return None
    return {"transition_count": len(errors),
            "rmse_deg": dict(zip(joints, np.sqrt(np.mean(np.square(errors), axis=0)).tolist()))}


def compare_holds(clips, joints, motors, quiet_s, tolerance):
    by_repeat = defaultdict(dict)
    for clip in clips:
        meta = clip["metadata"]
        final = [r for r in clip["rows"] if r["elapsed"] >= clip["duration"] - quiet_s
                 and all(j in r["q_deg"] for j in joints)
                 and all(r["motors"].get(m, {}).get("online")
                         and not r["motors"][m].get("error") for m in motors)]
        if len(final) < 10:
            continue
        u = np.array([[r["motors"][m]["position"] for m in motors] for r in final])
        if np.ptp(u, axis=0).max() > tolerance:
            continue
        q = np.array([[r["q_deg"][j] for j in joints] for r in final])
        by_repeat[meta["repeat"]][meta["case"]] = (np.median(u, axis=0), np.median(q, axis=0))
    contrasts = []
    for repeat, cases in sorted(by_repeat.items()):
        for a, b in combinations(sorted(cases), 2):
            ua, qa = cases[a]
            ub, qb = cases[b]
            if np.max(np.abs(ua - ub)) <= tolerance:
                contrasts.append({"repeat": repeat, "cases_a_b": [a, b],
                                  "actual_motor_delta_b_minus_a_pct_points": dict(zip(motors, (ub - ua).tolist())),
                                  "joint_delta_b_minus_a_deg": dict(zip(joints, (qb - qa).tolist()))})
    return contrasts


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("observations", type=Path)
    parser.add_argument("--view", required=True)
    parser.add_argument("--motors", nargs="+", default=["middle_pip_dip"])
    parser.add_argument("--holdout", nargs="+", type=int, required=True)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--hz", type=float, default=30)
    parser.add_argument("--dt-jitter", type=float, default=0.35)
    parser.add_argument("--ridge", type=float, default=1)
    parser.add_argument("--hold-tolerance", type=float, default=1)
    parser.add_argument("--allow-partial", action="store_true",
                        help="try independent joint fits when complete observations are insufficient")
    args = parser.parse_args()
    if (not np.isfinite([args.hz, args.dt_jitter, args.ridge, args.hold_tolerance]).all()
            or args.hz <= 0 or not 0 < args.dt_jitter < 1
            or args.ridge < 0 or args.hold_tolerance <= 0):
        parser.error("invalid fit thresholds")
    observed = json.loads(args.observations.read_text())
    joints = observed["joints"]
    clips = [c for c in observed["clips"] if c["metadata"]["view"] == args.view
             and c["metadata"]["case"] != "neutral"]
    if not clips:
        parser.error("no motion trials for this view")
    dt = 1 / args.hz

    def save_partial():
        partial = fit_partial(clips, joints, args, dt)
        args.out.parent.mkdir(parents=True, exist_ok=True)
        dump(args.out, partial)
        names = ", ".join(partial["partial_joint_models"]) or "none"
        print(f"Wrote {args.out}; independently fitted joints: {names}")

    records = []
    geometry = {}
    baseline_zero = observed.get("geometry_baseline_by_view", {}).get(
        args.view, observed.get("geometry_baseline_zero_deg", {}))
    for clip in clips:
        meta = clip["metadata"]
        segments = sequence_segments(clip, joints, args.motors, dt, args.dt_jitter)
        records.append((meta["case"], meta["repeat"], list(collect(segments, joints, args.motors))))
        if meta["repeat"] in args.holdout:
            geometry[meta["case"], meta["repeat"]] = evaluate_geometry(
                segments, baseline_zero, joints)
    train_records = [(case, repeat, seq) for case, repeat, seq in records if repeat not in args.holdout]
    valid_records = [(case, repeat, seq) for case, repeat, seq in records if repeat in args.holdout]
    if not train_records or not valid_records:
        parser.error("need both training and held-out trials")
    all_train = [s for _, _, sequences in train_records for s in sequences]
    pooled_static = train(all_train, False, args.ridge)
    pooled_dynamic = train(all_train, True, args.ridge)
    if pooled_static is None or pooled_dynamic is None:
        if args.allow_partial:
            save_partial()
            return
        parser.error("insufficient contiguous training frames with the requested joint angles and motor telemetry")
    models = {}
    cases = sorted({case for case, _, _ in records})
    metrics = []
    for case in cases:
        case_train = [(repeat, seq) for c, repeat, seq in train_records if c == case and seq]
        local = train([s for _, sequences in case_train for s in sequences], True, args.ridge) \
            if len(case_train) >= 2 else None
        if local is not None:
            models[case] = {"coefficients": local.tolist(),
                            "state_spectral_radius": float(max(abs(np.linalg.eigvals(local[-len(joints):])))),
                            "training_repeats": sorted({repeat for repeat, _ in case_train})}
        for c, repeat, seq in valid_records:
            if c == case:
                metrics.append({"case": case, "repeat": repeat,
                                "existing_geometry": geometry[c, repeat],
                                "pooled_static": evaluate(seq, pooled_static, False, joints),
                                "pooled_arx": evaluate(seq, pooled_dynamic, True, joints),
                                "case_arx": evaluate(seq, local, True, joints)})
    if not any(row["pooled_arx"] for row in metrics):
        if args.allow_partial:
            save_partial()
            return
        parser.error("no contiguous held-out frames with the requested joint angles and motor telemetry")
    result = {
        "view": args.view, "sample_period_s": dt, "holdout_repeats": args.holdout,
        "motors": args.motors, "output_joints_deg": joints,
        "arx_features": ["1"] + [f"{m}/100 at k+1" for m in args.motors]
                        + [f"{m}/100 at k" for m in args.motors] + [f"{j} deg at k" for j in joints],
        "static_features": ["1"] + [f"{m}/100 at k+1" for m in args.motors],
        "pooled_static_coefficients": pooled_static.tolist(),
        "pooled_arx_coefficients": pooled_dynamic.tolist(),
        "pooled_arx_state_spectral_radius": float(max(abs(np.linalg.eigvals(pooled_dynamic[-len(joints):])))),
        "case_arx_models": models, "held_out_trials": metrics,
        "hold_contrasts": compare_holds(clips, joints, args.motors,
                                        observed["settings"]["quiet_s"], args.hold_tolerance),
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    dump(args.out, result)
    print(f"Wrote {args.out}; {len(metrics)} held-out trials, {len(models)} case models, "
          f"{len(result['hold_contrasts'])} matched-motor hold comparisons")


if __name__ == "__main__":
    main()
