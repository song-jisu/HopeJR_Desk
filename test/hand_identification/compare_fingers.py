"""Export finger-specific fits over common encoder ranges for Desk's 3D comparison."""
from __future__ import annotations

import argparse
from itertools import combinations
import json
from pathlib import Path

import numpy as np

from fit import regress
from observe import dump

FINGERS = ("index", "middle", "ring", "pinky")


def joint_samples(clip_data, joint, motor, holdout):
    samples = [[], []]
    for clip in clip_data["clips"]:
        held_out = clip["metadata"]["repeat"] in holdout
        for row in clip["rows"]:
            reading = row["motors"].get(motor, {})
            if joint in row["q_deg"] and reading.get("online") and not reading.get("error"):
                samples[held_out].append([reading["position"], row["q_deg"][joint]])
    return tuple(np.asarray(rows, dtype=float).reshape(-1, 2) for rows in samples)


def load_runs(run):
    records = {}
    for finger in FINGERS:
        motor = f"{finger}_pip_dip"
        analyses = [p for p in (run / motor).glob("*/dynamics.json")
                    if (p.parent / "observations.json").is_file()]
        if not analyses:
            continue
        model_path = max(analyses, key=lambda p: p.stat().st_mtime_ns)
        model = json.loads(model_path.read_text())
        if model["motors"] != [motor]:
            continue
        observed = json.loads((model_path.parent / "observations.json").read_text())
        observed["clips"] = [c for c in observed["clips"] if c["metadata"]["view"] == model["view"]
                             and c["metadata"]["case"] == "free"]
        records[finger] = (observed, motor, model["holdout_repeats"])
    return records


def fit_common_range(data, selected, low, high):
    reference = (low + high) / 2
    models = {}
    for finger in selected:
        train, held = (a[(a[:, 0] >= low) & (a[:, 0] <= high)] for a in data[finger])
        if not len(train) or not len(held) or np.ptp(train[:, 0]) == 0:
            return None
        x = np.column_stack((np.ones(len(train)), train[:, 0] - reference))
        beta = regress(x, train[:, 1:], 1.)
        if beta is None:
            return None
        intercept, slope = beta[:, 0]
        error = intercept + slope * (held[:, 0] - reference) - held[:, 1]
        models[finger] = {"intercept_deg": float(intercept), "slope_deg_per_pct_point": float(slope),
                          "held_out_rmse_deg": float(np.sqrt(np.mean(error**2))),
                          "training_frames": len(train), "held_out_frames": len(held)}
    return {"encoder_range_pct": [low, high], "reference_pct": reference, "models": models}


def comparison_for(records, joint):
    data = {finger: joint_samples(observed, joint, motor, holdout)
            for finger, (observed, motor, holdout) in records.items()}
    ranges = {finger: (max(a[:, 0].min() for a in samples), min(a[:, 0].max() for a in samples))
              for finger, samples in data.items() if all(len(a) for a in samples)}
    for size in range(len(ranges), 1, -1):
        viable = []
        for selected in combinations(ranges, size):
            low = float(max(ranges[f][0] for f in selected))
            high = float(min(ranges[f][1] for f in selected))
            if low >= high:
                continue
            result = fit_common_range(data, selected, low, high)
            if result is not None:
                viable.append((high - low, result))
        if viable:
            return max(viable, key=lambda pair: pair[0])[1]
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--out", type=Path)
    args = parser.parse_args()
    records = load_runs(args.run)
    joints = {j: model for j in ("pip", "dip") if (model := comparison_for(records, j)) is not None}
    if not joints:
        parser.error("no common encoder range with enough training and held-out observations")
    path = args.out or args.run / "hand_model_comparison.json"
    dump(path, {"format": "hopejr-hand-model-comparison-v1", "joints": joints})
    print(path.resolve())


if __name__ == "__main__":
    main()
