"""Compose saved per-finger simulations into a single Desk hand preview."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import re

import numpy as np

from load_dynamics import joint_limits
from observe import json_rows

TENDON_FINGERS = ("index", "middle", "ring", "pinky")
TENDON_JOINTS = ("mcp_flex", "mcp_spread", "pip", "dip")
THUMB_JOINTS = ("cmc", "mcp", "pip", "dip")
STEP_S = 1 / 30
CMC_COUNTS_PER_REV = 1024


def longest_clips(data):
    by_repeat = {}
    for clip in data["clips"]:
        match = re.search(r"\brepeat (\d+)\b", clip["label"])
        if not match:
            continue
        repeat = int(match[1])
        if repeat not in by_repeat or len(clip["frames"]) > len(by_repeat[repeat]["frames"]):
            by_repeat[repeat] = clip
    return by_repeat


def thumb_trace(run, repeat, calibration, reference):
    path = run / "trials" / f"free_{repeat:02d}" / "telemetry.jsonl"
    samples = []
    for row in json_rows(path):
        snap = row.get("snapshot")
        if snap is None:
            continue
        motor = next((m for m in snap["motors"] if m["name"] == "thumb_cmc" and m["online"]), None)
        thumb = snap.get("hand_joints", {}).get("fingers", {}).get("thumb", {})
        if motor is not None and all(j in thumb for j in THUMB_JOINTS):
            samples.append([snap["ts"], motor["position"], *[thumb[j] for j in THUMB_JOINTS[1:]]])
    if len(samples) < 2:
        raise ValueError(f"insufficient recorded thumb encoders in {path}")
    trace = np.asarray(samples, dtype=float)
    trace[:, 0] -= trace[0, 0]
    duration = float(trace[-1, 0])
    travel_counts = calibration["range_max"] - calibration["range_min"]
    progress = trace[:, 1] / 100.
    if calibration.get("drive_mode"):
        progress = 1. - progress
    scale = 360. / CMC_COUNTS_PER_REV
    if reference is None:
        lo, hi = joint_limits("thumb")["cmc"]
        trace[:, 1] = np.clip(lo + progress * travel_counts * scale, lo, hi)
    else:
        counts = calibration["range_min"] + progress * travel_counts
        trace[:, 1] = reference["angle_deg"] + (counts - reference["encoder_count"]) * scale
    return duration, trace


def hand_replay(run):
    root = run / "load_analysis"
    recordings = {}
    for finger in TENDON_FINGERS:
        name = f"{finger}_full_chain"
        path = run / "desk_learning" / name / "desk_replay_load.json"
        if not path.is_file():
            path = root / name / "desk_replay_load.json"
        recordings[finger] = json.loads(path.read_text())
    tracks = {finger: longest_clips(data) for finger, data in recordings.items()}
    repeats = set.intersection(*(set(clips) for clips in tracks.values()))
    thumb = run / "thumb_full_chain"
    calibration = json.loads((thumb / "protocol.json").read_text())["axes"]["thumb_cmc"]["calibration"]
    reference_path = root / "thumb_cmc_reference.json"
    reference = None
    if reference_path.is_file():
        document = json.loads(reference_path.read_text())
        reference = {key: document[key] for key in ("encoder_count", "angle_deg")}
        if not all(isinstance(value, (float, int)) and np.isfinite(value) for value in reference.values()):
            raise ValueError(f"invalid thumb CMC reference in {reference_path}")
    clips = []
    for repeat in sorted(repeats):
        duration, trace = thumb_trace(thumb, repeat, calibration, reference)
        sources = {finger: tracks[finger][repeat] for finger in TENDON_FINGERS}
        count = max(round(duration / STEP_S) + 1, *(len(clip["frames"]) for clip in sources.values()))
        progress = np.linspace(0., 1., count)
        cmc_and_flexion = np.column_stack([np.interp(progress * duration, trace[:, 0], a) for a in trace[:, 1:].T])
        frames = []
        for index, fraction in enumerate(progress):
            thumb_pose = dict(zip(THUMB_JOINTS, cmc_and_flexion[index].tolist()))
            pose = {"predicted": {"thumb": thumb_pose}, "ungated": {"thumb": thumb_pose},
                    "observed": {}, "base": {"thumb": thumb_pose}}
            limited = {}
            for finger, clip in sources.items():
                frameset = clip["frames"]
                sample = frameset[round(fraction * (len(frameset) - 1))]
                for mode, hand in pose.items():
                    joints = TENDON_JOINTS if mode == "base" else recordings[finger]["joints"]
                    angles = {j: value for j, value in zip(joints, sample[mode])
                              if value is not None}
                    if angles:
                        hand[finger] = angles
                if sample.get("limited_joints"):
                    limited[finger] = sample["limited_joints"]
            frames.append({**pose, "limited": limited})
        clips.append({"label": f"반복 {repeat} · 손가락별 기록 합성", "frames": frames})
    if not clips:
        raise ValueError("no saved repetition shared by the four fitted fingers")
    result = {"format": "hopejr-desk-hand-load-replay-v1", "step_s": STEP_S, "clips": clips,
              "thumb_model": "desk_encoder_with_cmc_urdf_datum"}
    if reference is not None:
        result.update(thumb_model="desk_encoder_with_rgb_cmc_reference", thumb_cmc_reference=reference)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    args = parser.parse_args()
    result = hand_replay(args.run)
    path = args.run / "load_analysis" / "desk_replay_whole_hand.json"
    path.write_text(json.dumps(result, separators=(",", ":"), allow_nan=False) + "\n")
    print(path.resolve())


if __name__ == "__main__":
    main()
