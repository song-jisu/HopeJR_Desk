"""Run individual and coordinated hand motor sweeps through Desk."""
from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass
from itertools import groupby
import json
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
import urllib.request

import numpy as np

from capture import camera_run, write_row
from observe import dump, json_rows
from fit import sequence_segments
from load_dynamics import analyze as analyze_load_dynamics

HERE = Path(__file__).resolve().parent
FINGERS = ("thumb", "index", "middle", "ring", "pinky")
THUMB_JOINTS = ("cmc", "mcp", "pip", "dip")
FINGER_JOINTS = ("mcp_flex", "mcp_spread", "pip", "dip")
CASES = ("free", "neighbor_pose", "pip_stop", "dip_stop")
COMMAND_PERIOD = .12
MIN_PLATEAU_S = .30


class TrialError(RuntimeError):
    pass


def request(backend, path, body=None):
    data = json.dumps(body).encode() if body is not None else None
    req = urllib.request.Request(backend + path, data=data,
                                 headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=.45) as response:
        result = json.load(response)
    if body is not None and not result.get("ok"):
        raise TrialError(result.get("message", f"Desk rejected {path}"))
    return result


def sample_motors(backend, names):
    raw = request(backend, "/api/status")
    status = raw["status"]
    if (status["mode"] != "serial" or not status["servo_enabled"] or status["estop"]
            or not status["connected"] or not status["comm_ok"] or not status["hand_online"]
            or abs(time.time() - float(raw["ts"])) > .5):
        raise TrialError("Desk must report fresh serial hand telemetry and servos enabled")
    motors = {motor["name"]: motor for motor in raw["motors"]}
    for name in names:
        motor = motors.get(name)
        if not motor or not motor["online"] or motor["error"] or motor["unit"] != "hand":
            raise TrialError(f"{name} is not healthy")
        if not np.isfinite([motor[k] for k in ("position", "command", "current", "current_signed", "velocity")]).all():
            raise TrialError(f"{name} telemetry contains non-finite values")
    return motors


def read_calibration(backend):
    status = request(backend, "/api/calibration/status")
    if not status["supported"] or status["active"]:
        raise TrialError("Desk serial calibration must be available and inactive")
    return {m["name"]: m for m in status["motors"] if m["unit"] == "hand"}


def calibration_for(name, calibration):
    raw_min, raw_max = calibration.get("cur_min"), calibration.get("cur_max")
    if (not calibration.get("online") or not isinstance(raw_min, int)
            or not isinstance(raw_max, int) or not 0 <= raw_min < raw_max < 1024):
        raise TrialError(f"{name} has no valid live encoder calibration in Desk")
    return {"servo_id": calibration["servo_id"], "range_min": raw_min, "range_max": raw_max,
            "drive_mode": calibration["drive_mode"]}


def command_config(backend):
    return {m["name"]: m for m in request(backend, "/api/config")["motors"] if m["unit"] == "hand"}


def command_bounds(name, spec):
    if not spec:
        raise TrialError(f"{name} is missing from the Desk motor configuration")
    low, high = float(spec["cmd_min"]), float(spec["cmd_max"])
    if not np.isfinite([low, high]).all() or max(0., low) >= min(100., high):
        raise TrialError(f"{name} has invalid Desk command bounds")
    return max(0., low), min(100., high)


@dataclass(frozen=True)
class Axis:
    bounds: tuple[float, float]
    calibration: dict
    start: float
    stop: float


@dataclass(frozen=True)
class Stage:
    name: str
    targets: dict
    rates: dict
    dwell: float


def stages(axes, rate, repeat):
    # Alternate balanced and staggered profiles so grouped inputs can vary independently.
    speed = rate * (1., .72, .86, .64, .93, .78)[(repeat - 1) % 6]
    phases = (("start", 0., 1.), ("approach_closing", .5, 1.2), ("peak", 1., 1.),
              ("approach_opening", .5, 1.2), ("return", 0., 2.1))
    program = []
    for idx, (phase, fraction, dwell) in enumerate(phases):
        if len(axes) == 1 or repeat == 1 or idx == 0:
            rates = dict.fromkeys(axes, speed)
        else:
            rates = {name: speed * (1., .85, .70, .55)[(i + repeat + idx) % len(axes)]
                     for i, name in enumerate(axes)}
        targets = {n: a.start if fraction == 0. else a.stop if fraction == 1. else (a.start + a.stop)/2
                   for n, a in axes.items()}
        program.append(Stage(phase, targets, rates, dwell))
    return program


class Motion:
    """A single bounded trial. Each new target requires fresh motor and camera data."""

    def __init__(self, args, program, log):
        self.args, self.program, self.log = args, program, log
        self.stopped = threading.Event()
        self.worker = None
        self.error = None
        self.completed = False
        self.sent = False
        self.last_frame = 0.

    def on_frame(self):
        self.last_frame = time.monotonic()
        if self.worker is None:
            self.worker = threading.Thread(target=self.run, name=f"{self.args.job}-motion")
            self.worker.start()
        if self.error is not None:
            raise TrialError(str(self.error))
        return self.completed

    def close(self):
        self.stopped.set()
        if self.worker:
            self.worker.join()

    def check(self):
        if self.stopped.is_set() or time.monotonic() - self.last_frame > .45:
            raise TrialError("camera capture stopped or is behind")
        motors = sample_motors(self.args.backend, self.args.axes)
        if self.args.max_load is not None:
            for n in self.args.axes:
                if motors[n]["current"] >= self.args.max_load:
                    raise TrialError(f"{n} load {motors[n]['current']} reached the run limit {self.args.max_load}")
        if any(abs(motors[name]["command"] - command) > .3
               for name, command in self.other_commands.items()):
            raise TrialError("another controller changed a joint command")
        if not self.commands_owned(motors):
            raise TrialError("another controller changed the experiment motor command")
        return motors

    def commands_owned(self, motors):
        return all(any(abs(motors[n]["command"] - expected[n]) <= .3 for expected in self.expected)
                   for n in self.args.axes)

    def post(self, targets):
        if len(targets) == 1:
            name, value = next(iter(targets.items()))
            request(self.args.backend, "/api/hand/motor", {"name": name, "value": value})
        else:
            request(self.args.backend, "/api/control/joints",
                    {"commands": [{"name": n, "position": value} for n, value in targets.items()]})

    def run(self):
        try:
            axes = self.args.axes
            calibration = read_calibration(self.args.backend)
            config = command_config(self.args.backend)
            for name, axis in axes.items():
                if (axis.calibration != calibration_for(name, calibration.get(name, {}))
                        or axis.bounds != command_bounds(name, config.get(name))):
                    raise TrialError(f"Desk calibration or command bounds changed for {name}")
            motors = sample_motors(self.args.backend, axes)
            self.other_commands = {n: m["command"] for n, m in motors.items() if n not in axes}
            write_row(self.log, {"event": "setup", "motors": list(axes), "t": time.time(),
                                 "other_hand_commands": {n: cmd for n, cmd in self.other_commands.items()
                                                         if motors[n]["unit"] == "hand"}})
            sent = {n: motors[n]["command"] for n in axes}
            self.expected = (sent,)
            for stage in self.program:
                write_row(self.log, {"event": "stage", "name": stage.name, "targets": stage.targets,
                                     "rates_pct_points_s": stage.rates, "t": time.time()})
                steps = {n: rate * COMMAND_PERIOD for n, rate in stage.rates.items()}
                while sent != stage.targets:
                    cycle_started = time.monotonic()
                    motors = self.check()
                    targets = {n: float(np.clip(np.clip(target, sent[n] - steps[n], sent[n] + steps[n]),
                                                *axes[n].bounds)) for n, target in stage.targets.items()}
                    self.sent = True
                    self.expected = (sent, targets)
                    self.post(targets)
                    sent = targets
                    write_row(self.log, {"event": "command", "targets": targets,
                                         "positions": {n: motors[n]["position"] for n in axes},
                                         "signed_loads": {n: motors[n]["current_signed"] for n in axes},
                                         "t": time.time()})
                    self.stopped.wait(max(0., COMMAND_PERIOD - (time.monotonic() - cycle_started)))
                write_row(self.log, {"event": "hold", "name": stage.name, "targets": stage.targets,
                                     "t": time.time()})
                hold_until = time.monotonic() + stage.dwell
                while time.monotonic() < hold_until:
                    self.check()
                    self.stopped.wait(max(0., min(COMMAND_PERIOD, hold_until - time.monotonic())))
            self.completed = True
        except Exception as exc:
            self.error = exc
            hold = None
            # On an abort, cancel the pending target at the latest observed position.
            if self.sent:
                try:
                    motors = sample_motors(self.args.backend, self.args.axes)
                    if self.commands_owned(motors):
                        hold = {n: float(np.clip(motors[n]["position"], *axis.bounds))
                                for n, axis in self.args.axes.items()}
                        self.post(hold)
                except (OSError, RuntimeError, ValueError, KeyError):
                    hold = None
            write_row(self.log, {"event": "abort", "error": str(exc), "hold_requested_at": hold, "t": time.time()})


def latest_setup(view, output_parent):
    roots = (HERE / "runs", output_parent)
    candidates = {}
    for index, root in enumerate(roots):
        paths = root.rglob("*.json") if index == 0 else root.glob("*.json")
        for path in paths:
            try:
                if path.is_file():
                    candidates[path.resolve()] = path.stat().st_mtime_ns
            except OSError:
                continue
    for path in sorted(candidates, key=lambda p: (candidates[p], str(p)), reverse=True):
        try:
            setup = json.loads(path.read_text())["views"][view]
            camera = setup["camera_setup"]
            if ({"distance_m", "azimuth_deg", "elevation_deg", "rgb_hd"} <= camera.keys()
                    and {"body_rvec", "body_translation_m", "workspace_px"} <= setup.keys()):
                return path
        except (OSError, ValueError, KeyError, TypeError, AttributeError):
            continue
    raise TrialError(f"저장된 {view} 뷰 배치가 없다. 배치 화면에서 현재 배치 저장을 먼저 누른다.")


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path, nargs="?", help="output directory; defaults to a new folder in runs/")
    parser.add_argument("--setup", type=Path, help="override the latest saved setup for this view")
    parser.add_argument("--view", default="A")
    parser.add_argument("--finger", choices=(*FINGERS, "all"), default="middle")
    parser.add_argument("--mode", choices=("all", "single", "coupled"), default="all",
                        help="run both protocols, single motors only, or coordinated groups only")
    parser.add_argument("--start", type=float,
                        help="override the opening endpoint in normalized percent")
    parser.add_argument("--stop", type=float,
                        help="override the closing endpoint in normalized percent")
    parser.add_argument("--max-load", type=float,
                        help="optional immediate stop threshold in Present_Load units")
    parser.add_argument("--rate", type=float, default=8, help="max change in percent points per second")
    parser.add_argument("--tolerance", type=float, default=2)
    parser.add_argument("--repeats", type=int, default=4)
    parser.add_argument("--case", "--cases", choices=CASES, default="free",
                        help="label for the physical setup used during this run")
    parser.add_argument("--backend", default="http://localhost:8000")
    action = parser.add_mutually_exclusive_group()
    action.add_argument("--execute", action="store_true", help="send motor commands and collect")
    action.add_argument("--analyze-only", action="store_true", help="analyze an existing run directory without Desk")
    parser.add_argument("--allow-host-time", action="store_true")
    args = parser.parse_args()
    args.backend = args.backend.rstrip("/")
    if args.analyze_only:
        if args.out is None or not args.out.is_dir():
            parser.error("--analyze-only requires an existing run directory")
        return args
    if ((args.max_load is not None and not 0 < args.max_load <= 1000)
            or not 0 < args.rate <= 20
            or not .2 <= args.tolerance <= 5 or args.repeats < 3):
        parser.error("check finite load, rate and tolerance, and use at least three repeats")
    if args.out is None:
        prefix = args.case if args.finger == "middle" else f"{args.finger}_{args.case}"
        args.out = HERE / "runs" / f"{prefix}_{time.time_ns()}"
    if args.setup is None:
        args.setup = latest_setup(args.view, args.out.parent)
        print(f"자동 선택한 배치: {args.setup}", flush=True)
    if not args.setup.is_file():
        parser.error(f"배치 JSON 파일이 없다: {args.setup}")
    return args


def motor_response(folder, calibration, name):
    """Summarize commanded motion, measured travel and load independently of RGB-D."""
    events = json_rows(folder / "motion.jsonl")
    stages = [row for row in events if row["event"] == "stage"]
    holds = {row["name"]: row["t"] for row in events if row["event"] == "hold"}
    samples = []
    for row in json_rows(folder / "telemetry.jsonl"):
        if "snapshot" not in row:
            continue
        snapshot = row["snapshot"]
        motor = next((m for m in snapshot["motors"] if m["name"] == name and m["online"] and not m["error"]), None)
        if motor is not None:
            samples.append((snapshot["ts"], motor))
    tick_pct = 100. / (calibration["range_max"] - calibration["range_min"])
    phases = []
    for index, stage in enumerate(stages):
        end = stages[index + 1]["t"] if index + 1 < len(stages) else float("inf")
        phase = [(t, motor) for t, motor in samples if stage["t"] <= t < end]
        if not phase:
            continue
        hold_start = holds.get(stage["name"], end)
        ramp = [(t, motor) for t, motor in phase if t < hold_start]
        plateaus = []
        for _, group in groupby(ramp, key=lambda item: round(item[1]["position"] / tick_pct)):
            rows = list(group)
            t0, first = rows[0]
            t1, last = rows[-1]
            if t1 - t0 < MIN_PLATEAU_S or abs(last["command"] - first["command"]) < tick_pct:
                continue
            peak = max((motor for _, motor in rows), key=lambda motor: motor["current"])
            plateaus.append({"command_from_pct": first["command"], "command_to_pct": last["command"],
                             "encoder_pct": first["position"], "duration_s": round(t1 - t0, 3),
                             "peak_abs_load_raw": peak["current"], "signed_load_at_peak_raw": peak["current_signed"]})
        position = [motor["position"] for _, motor in phase]
        load = [motor["current_signed"] for _, motor in phase]
        held = [motor["position"] for t, motor in phase if t >= hold_start]
        phases.append({"stage": stage["name"],
                       "target_pct": stage["targets"][name] if "targets" in stage else stage["target"],
                       "encoder_range_pct": [min(position), max(position)],
                       "signed_load_range_raw": [min(load), max(load)],
                       "median_encoder_during_hold_pct": float(np.median(held)) if held else None,
                       "encoder_plateaus": plateaus})
    commands = [row["targets"][name] if "targets" in row else row["target"]
                for row in events if row["event"] in {"command", "hold"}]
    positions = [motor["position"] for _, motor in samples]
    peak_load = max((motor["current"] for _, motor in samples), default=None)
    setup = next((e for e in events if e["event"] == "setup"), {})
    return {"trial": folder.name, "other_hand_commands": setup.get("other_hand_commands", {}),
            "command_range_pct": [min(commands), max(commands)] if commands else None,
            "encoder_range_pct": [min(positions), max(positions)] if positions else None,
            "peak_abs_load_raw": peak_load, "phases": phases}


def reversal_report(observation, tolerance, motors, joints):
    result = []
    for clip in json.loads(observation.read_text())["clips"]:
        events = [row for row in json_rows(Path(clip["source"]) / "motion.jsonl")
                  if row["event"] == "stage"]
        holds = {}
        for stage, end in zip(events, events[1:]):
            if stage["name"] not in {"approach_closing", "approach_opening"}:
                continue
            rows = [row for row in clip["rows"] if row["t"] is not None
                    and end["t"] - .65 <= row["t"] < end["t"]
                    and all(m in row["motors"] for m in motors)
                    and all(j in row["q_deg"] for j in joints)]
            if len(rows) < 5:
                continue
            position = np.array([[row["motors"][m]["position"] for m in motors] for row in rows])
            if np.ptp(position, axis=0).max() > tolerance:
                continue
            q = np.array([[row["q_deg"][j] for j in joints] for row in rows])
            holds[stage["name"]] = np.median(position, axis=0), np.median(q, axis=0)
        if len(holds) == 2:
            closing, opening = (holds[k] for k in ("approach_closing", "approach_opening"))
            if np.max(np.abs(opening[0] - closing[0])) <= tolerance:
                result.append({"case": clip["metadata"]["case"], "repeat": clip["metadata"]["repeat"],
                               "closing_motor_pct": dict(zip(motors, closing[0].tolist())),
                               "opening_motor_pct": dict(zip(motors, opening[0].tolist())),
                               "closing_angles_deg": dict(zip(joints, closing[1].tolist())),
                               "opening_angles_deg": dict(zip(joints, opening[1].tolist())),
                               "opening_minus_closing_deg": dict(zip(joints, (opening[1] - closing[1]).tolist()))})
    return result


def desk_replay(observation, dynamics, finger, joint=None):
    model = json.loads(dynamics.read_text())
    observed = json.loads(observation.read_text())
    dt = model["sample_period_s"]
    motors = model["motors"]
    joints = [joint] if joint else model["output_joints_deg"]
    partial = model["partial_joint_models"][joint] if joint else None
    static = partial is not None and partial["kind"] == "static"
    min_frames = 1 if static else 2 if partial is not None else 4
    zero = observed.get("observed_neutral_deg", {}).get(model["view"], {})
    offset = np.array([zero.get(j, 0.) for j in joints])
    clips = []
    for clip in observed["clips"]:
        meta = clip["metadata"]
        if meta["view"] != model["view"] or meta["repeat"] not in model["holdout_repeats"]:
            continue
        case_model = model.get("case_arx_models", {}).get(meta["case"])
        local = partial or case_model
        beta = np.array(local["coefficients"] if local else model["pooled_arx_coefficients"])
        for index, segment in enumerate(sequence_segments(clip, joints, motors, dt, .35)):
            if len(segment) < min_frames:
                continue
            frames = []
            prediction = np.array([segment[0]["q_deg"][j] for j in joints])
            prev_u = None
            for row in segment:
                q = np.array([row["q_deg"][j] for j in joints])
                u = np.array([row["motors"][m]["position"] for m in motors]) / 100
                if static:
                    prediction = np.r_[1., u] @ beta
                elif prev_u is not None:
                    prediction = np.r_[1., u, prev_u, prediction] @ beta
                if not np.isfinite(prediction).all():
                    break
                frames.append({"observed": (q + offset).tolist(),
                               "predicted": (prediction + offset).tolist(),
                               "base": row["candidate_deg"], "motor_percent": (u * 100).tolist(),
                               "angle_sources": [row.get("joint_sources", {}).get(j, "link_depth") for j in joints]})
                prev_u = u
            if len(frames) >= min_frames:
                clips.append({"label": f"{meta['case']} · repeat {meta['repeat']} · segment {index + 1}",
                              "model": partial["kind"] if partial else "case_arx" if case_model else "pooled_arx",
                              "frames": frames})
    return {"format": "hopejr-desk-finger-replay-v3", "finger": finger, "motors": motors, "joints": joints,
            "step_s": dt, "clips": clips}


def motor_trial(options, finger, job, motors, joints, calibration, config):
    args = argparse.Namespace(**vars(options))
    args.finger = finger
    args.job = job
    args.joints = joints
    args.axes = {}
    for motor in motors:
        low, high = bounds = command_bounds(motor, config.get(motor))
        home = float(config[motor]["home"])
        start, stop = (high, low) if home > 50. else (low, high)
        start = start if options.start is None else options.start
        stop = stop if options.stop is None else options.stop
        if not (np.isfinite([start, stop]).all() and low <= min(start, stop) <= max(start, stop) <= high
                and abs(stop - start) >= 2):
            raise TrialError(f"{motor}: 시험 범위는 Desk 명령 범위 [{low:g}%, {high:g}%] 내에서 2%p 이상이어야 한다.")
        args.axes[motor] = Axis(bounds, calibration_for(motor, calibration.get(motor, {})), start, stop)
    return args


def collect_trials(args, placement, rs):
    args.out.mkdir(parents=True, exist_ok=False)
    trials = args.out / "trials"
    protocol = {k: str(v) if isinstance(v, Path) else v for k, v in vars(args).items()}
    protocol["axes"] = {name: asdict(axis) for name, axis in args.axes.items()}
    dump(args.out / "protocol.json", protocol)
    print(f"기록 폴더 {args.out}", flush=True)
    responses = {n: [] for n in args.axes}
    response_path = args.out / "motor_response.json"
    for repeat in range(1, args.repeats + 1):
        print(f"{args.job} · {args.case} {repeat}/{args.repeats}", flush=True)
        folder = trials / f"{args.case}_{repeat:02}"
        folder.mkdir(parents=True)
        program = stages(args.axes, args.rate, repeat)
        opening = program[0]
        seconds = 3. + sum(s.dwell + 2. for s in program)
        seconds += max(max(abs(a.start - b) for b in a.bounds) / opening.rates[n]
                       for n, a in args.axes.items())
        for previous, stage in zip(program, program[1:]):
            seconds += max(abs(target - previous.targets[n]) / stage.rates[n]
                           for n, target in stage.targets.items())
        capture = argparse.Namespace(view=args.view, case=args.case, repeat=repeat, seconds=seconds,
            distance=placement["distance_m"], azimuth=placement["azimuth_deg"],
            elevation=placement["elevation_deg"], rgb_hd=placement["rgb_hd"], camera_only=False,
            hold_reference=None, notes=f"Desk automated {args.job} sweep", backend=args.backend)
        try:
            with (folder / "motion.jsonl").open("w") as log:
                motion = Motion(args, program, log)
                try:
                    camera_run(capture, folder, rs, motion.on_frame)
                finally:
                    motion.close()
        finally:
            if (folder / "telemetry.jsonl").is_file():
                for name, axis in args.axes.items():
                    responses[name].append(motor_response(folder, axis.calibration, name))
                report = {"load_signal": "Present_Load", "minimum_plateau_s": MIN_PLATEAU_S}
                if len(args.axes) == 1:
                    name, = args.axes
                    report.update(motor=name, trials=responses[name])
                else:
                    report.update(motors=list(args.axes), trials_by_motor=responses)
                dump(response_path, report)
        if not motion.completed:
            raise TrialError(f"trial stopped before completing {folder}; raw files retained")
    print(f"모터 응답 분석: {response_path}", flush=True)
    return trials


def analyze_trials(args, trials):
    extra = ["--allow-host-time"] if args.allow_host_time else []
    observation = args.out / "observations.json"
    subprocess.run([sys.executable, str(HERE / "mesh_track.py"), "trials", str(trials),
                    "--finger", args.finger, "--joints", *args.joints,
                    "--config", str(args.setup), "--out", str(observation),
                    *extra], check=True)
    load_result = analyze_load_dynamics(trials.parent, args.out / "load_analysis", observation)
    print(f"{args.job}: 부하 분석 {load_result['report']}", flush=True)
    dump(args.out / "reversals.json", reversal_report(observation, min(args.tolerance, 1.), args.axes, args.joints))
    holdout = range(max(3, args.repeats - 1), args.repeats + 1)
    dynamics = args.out / "dynamics.json"
    subprocess.run([sys.executable, str(HERE / "fit.py"), str(observation), "--view", args.view,
                    "--motors", *args.axes, "--holdout", *map(str, holdout), "--allow-partial",
                    "--out", str(dynamics)], check=True)
    model = json.loads(dynamics.read_text())
    partial = model.get("partial_joint_models")
    if partial == {}:
        print(f"{args.job}: 분석 완료. 관절 모델 학습에 필요한 프레임이 부족했다. {dynamics}", flush=True)
        return
    replay_joints = partial if partial is not None else (None,)
    for joint in replay_joints:
        replay_data = desk_replay(observation, dynamics, args.finger, joint)
        if replay_data["clips"]:
            replay = args.out / (f"desk_replay_{joint}.json" if joint else "desk_replay.json")
            dump(replay, replay_data)
            print(f"Desk 3D replay: {replay}", flush=True)


def trial_groups(options):
    topology = {row["name"]: row for row in request(options.backend, "/api/hand/fingers")["fingers"]}
    fingers = FINGERS if options.finger == "all" else (options.finger,)
    for finger in fingers:
        row = topology[finger]
        motors = (*row["aux"], *row["motors"])
        if finger == "thumb":
            mapping = {f"thumb_{joint}": (joint,) for joint in THUMB_JOINTS}
            joints = THUMB_JOINTS
        else:
            mcp = (f"{finger}_radial_flexor", f"{finger}_ulnar_flexor")
            mapping = {n: FINGER_JOINTS[:2] for n in mcp}
            mapping[f"{finger}_pip_dip"] = FINGER_JOINTS[2:]
            joints = FINGER_JOINTS
        if set(motors) != mapping.keys() or len(motors) != len(mapping):
            raise TrialError(f"Unexpected Desk motor configuration for {finger}")
        if options.mode != "coupled":
            for motor in motors:
                yield finger, motor, (motor,), mapping[motor]
        if options.mode != "single":
            if finger != "thumb":
                yield finger, f"{finger}_mcp_pair", mcp, FINGER_JOINTS[:2]
            yield finger, f"{finger}_full_chain", motors, joints


def reanalyze(options):
    """Read the recorded protocol, including runs from before motors were grouped."""
    protocols = [options.out / "protocol.json"]
    if not protocols[0].is_file():
        protocols = sorted(options.out.glob("*/protocol.json"))
    if not protocols:
        raise TrialError(f"no saved trial protocol in {options.out}")
    jobs = []
    run_name = f"reanalyzed_{time.time_ns()}"
    for path in protocols:
        saved = json.loads(path.read_text())
        axes = saved["axes"] if "axes" in saved else (saved.get("motor", "middle_pip_dip"),)
        args = argparse.Namespace(out=path.parent / run_name, axes=axes,
            job=saved.get("job", path.parent.name), finger=saved.get("finger", "middle"),
            setup=options.setup or Path(saved["setup"]), view=saved["view"],
            tolerance=saved["tolerance"], repeats=saved["repeats"],
            joints=saved.get("joints", ["pip", "dip"]),
            allow_host_time=options.allow_host_time or saved.get("allow_host_time", False))
        jobs.append((args, path.parent / "trials"))
    return jobs


def analyze_captures(captures):
    failures = []
    for args, trials in captures:
        try:
            analyze_trials(args, trials)
        except (TrialError, subprocess.CalledProcessError) as exc:
            failures.append(args.job)
            print(f"{args.job}: {exc}", file=sys.stderr, flush=True)
    if failures:
        raise TrialError(f"관절 모델을 생성하지 못한 시험 {', '.join(failures)}")


def main():
    options = arguments()
    if options.analyze_only:
        analyze_captures(reanalyze(options))
        return
    calibration = read_calibration(options.backend)
    config = command_config(options.backend)
    jobs = [motor_trial(options, *spec, calibration, config) for spec in trial_groups(options)]
    for args in jobs:
        spans = ", ".join(f"{n} {a.start:g}→{a.stop:g}→{a.start:g}%"
                          for n, a in args.axes.items())
        print(f"{args.job}: {spans}", flush=True)
    if not options.execute:
        for args in jobs:
            for repeat in range(1, args.repeats + 1):
                program = stages(args.axes, args.rate, repeat)
                print(args.job, args.case, repeat, [(s.name, s.targets, s.rates) for s in program])
        return
    try:
        import pyrealsense2 as rs
    except ImportError:
        raise SystemExit("Install pyrealsense2 on the camera host before executing.")
    setup = json.loads(options.setup.read_text())
    placement = setup["views"][options.view]["camera_setup"]
    if len(jobs) > 1:
        options.out.mkdir(parents=True, exist_ok=False)
        for args in jobs:
            args.out /= args.job
    captures = [(args, collect_trials(args, placement, rs)) for args in jobs]
    print("DESK_STAGE training", flush=True)
    analyze_captures(captures)


if __name__ == "__main__":
    if hasattr(signal, "SIGBREAK"):
        signal.signal(signal.SIGBREAK, signal.default_int_handler)
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit("Stopped; any recorded trial files remain on disk.")
    except (RuntimeError, OSError, ValueError, KeyError, subprocess.CalledProcessError) as exc:
        raise SystemExit(f"Experiment stopped: {exc}")
