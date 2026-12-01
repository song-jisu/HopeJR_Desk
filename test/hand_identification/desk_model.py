"""Build a Desk live prediction profile from the saved hand experiment."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import tempfile

from hardware_trial import FINGERS, FINGER_JOINTS, THUMB_JOINTS
from load_dynamics import analyze

PROFILE_NAME = "desk_live_model.json"


def jobs_in(run):
    return [run] if (run / "protocol.json").is_file() else sorted(
        p.parent for p in run.glob("*/protocol.json") if not p.parent.is_symlink())


def pinned_motors(job, other, holdouts):
    if not other:
        return {}
    contexts = []
    for path in sorted(job.glob("trials/*/motion.jsonl")):
        repeat = path.parent.name.rsplit("_", 1)[-1]
        if repeat.isdecimal() and int(repeat) in holdouts:
            continue
        with path.open() as log:
            first = next(log, None)
        if first:
            contexts.append(json.loads(first).get("other_hand_commands", {}))
    if not contexts or not all(other.issubset(context) for context in contexts):
        return None
    return {motor: [min(c[motor] for c in contexts), max(c[motor] for c in contexts)]
            for motor in sorted(other)}


def profile(run, refit=False):
    groups, replays = [], []
    thumb_calibration = None
    for job in jobs_in(run):
        protocol = json.loads((job / "protocol.json").read_text())
        axis = protocol.get("axes", {}).get("thumb_cmc", {})
        if not thumb_calibration:
            thumb_calibration = axis.get("calibration")
        finger = protocol.get("finger", "middle")
        if finger not in FINGERS:
            continue
        if refit:
            if not (job / "observations.json").is_file():
                continue
            output = run / "desk_learning" / job.name
            result = analyze(job, output)
            print(f"{job.name} · {result['status']}", flush=True)
        else:
            output = job / "load_analysis"
        path = output / "load_dynamics.json"
        if not path.is_file():
            continue
        report = json.loads(path.read_text())
        if report.get("status") != "fitted":
            continue
        replay = output / "desk_replay_load.json"
        if replay.is_file():
            replays.append({"job": job.name, "path": replay.relative_to(run).as_posix()})
        motors = report["motors"]
        axes = protocol.get("axes", {})
        required = ({f"thumb_{key}" for key in THUMB_JOINTS} if finger == "thumb" else
                    {f"{finger}_{suffix}" for suffix in ("radial_flexor", "ulnar_flexor", "pip_dip")})
        if not motors or not set(motors) <= required or not all(m in axes for m in motors):
            continue
        context = pinned_motors(job, required - set(motors), report["holdout_repeats"])
        if context is None:
            continue
        joints = {}
        for name in THUMB_JOINTS if finger == "thumb" else FINGER_JOINTS:
            model = report["joints"].get(name, {})
            validation = [v for repeat in model.get("held_out", {}).values() for v in repeat.values()]
            count = sum(v["frames"] for v in validation)
            if count and "coefficients" in model:
                joints[name] = {key: model[key] for key in ("coefficients", "joint_bounds_deg",
                                "stable_encoder_bounds_pct", "motion_gain")}
                joints[name]["angle_zero_deg"] = report.get("angle_zero_deg", {}).get(name, 0.)
                joints[name]["held_out_rmse_deg"] = (sum(
                    v["frames"] * v["limited_rmse_deg"] ** 2 for v in validation) / count) ** .5
        if joints:
            groups.append({"job": job.name, "finger": finger, "motors": motors, "joints": joints,
                           "calibration": {m: axes[m]["calibration"] for m in motors},
                           "background": context, "load_reference": report["load_reference"],
                           "window_s": report["window_s"]})
    if not groups:
        raise ValueError("실시간으로 적용할 검증 관절 모델이 없다. 저장된 관측과 부하 표본을 확인한다.")
    groups.sort(key=lambda group: (-len(group["motors"]), group["job"]))
    whole_hand = run / "load_analysis" / "desk_replay_whole_hand.json"
    if whole_hand.is_file():
        replays.insert(0, {"job": "전체 손 · 개별 시험 합성", "path": whole_hand.relative_to(run).as_posix()})
    result = {"format": "hopejr-desk-live-hand-v1", "run": run.name,
              "groups": groups, "replays": replays}
    anchor = run / "load_analysis" / "thumb_cmc_reference.json"
    if anchor.is_file() and thumb_calibration:
        ref = json.loads(anchor.read_text())
        result["thumb_cmc_reference"] = {key: ref[key] for key in ("angle_deg", "encoder_count")}
        result["thumb_cmc_reference"]["calibration"] = thumb_calibration
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--refit", action="store_true")
    args = parser.parse_args()
    run = args.run.resolve()
    result = profile(run, args.refit)
    path = None
    try:
        with tempfile.NamedTemporaryFile("w", dir=run, delete=False) as file:
            path = Path(file.name)
            json.dump(result, file, allow_nan=False, indent=2)
        path.replace(run / PROFILE_NAME)
    finally:
        if path:
            path.unlink(missing_ok=True)
    print(f"학습 모델 · {len(result['groups'])}개 모터 조합", flush=True)


if __name__ == "__main__":
    main()
