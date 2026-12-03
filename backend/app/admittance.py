"""Position-command admittance for the powered arm.

The controller converts the compensated servo-load residual into a push
estimate in raw encoder coordinates. The outer loop uses a fixed reference
and angular displacement in radians:

    M * x'' + D * x' = tau_external        during contact
    M * x'' + D * x' + K * x = 0           after release
    q_goal = q_ref + x

A confirmed push drives the displacement. On release the virtual spring
brings the goal back to the measured starting pose.
"""
from __future__ import annotations

import asyncio
from collections import deque
from dataclasses import dataclass, field
import math
from statistics import median
import time
from typing import Optional

from . import kinematics
from .admittance_baseline import (CAPTURE_MIN_SAMPLES, CAPTURE_SECONDS, CAPTURE_TIMEOUT, MAX_SAMPLE_GAP,
                                   PoseSample, UnloadedBaselines, make_pose)
from .models import ActionResult, AdmittanceConfig

# Control rate. Above the 20 Hz telemetry tick on purpose: the loop re-reads the
# newest snapshot each pass and integrates on wall-clock dt, so a faster loop
# costs nothing but makes the goal ramp smooth rather than stepped.
LOOP_HZ = 50.0

# Endpoints are held this far inside the configured limits. Guiding into a hard
# stop makes the servo push, which reads as a large residual — i.e. exactly the
# signature the loop treats as a hand, and it would keep driving into the stop.
EDGE_MARGIN = 5.0

# How far out of a joint's identified background pose is worth flagging, in raw
# encoder counts (4096/rev, so 400 counts ~ 35 deg).
POSE_DEV_WARN = 400.0

IDLE_QD = 0.6                     # normalized units/s
IDLE_V = 0.3
CONTACT_ON_S = 0.12
CONTACT_OFF_S = 0.30
RELEASE_RATIO = 0.55
START_TARE_S = 0.45
START_TARE_TIMEOUT_S = 8.0
START_TARE_MAX_GAP_S = 0.30
START_TARE_MAX_OFFSET = 2.0       # settling allowance in normalized units
QUIET_TARE_S = 0.75
REFERENCE_POSITION_TOL = 0.65    # normalized units
REFERENCE_TARGET_TOL = 0.08
POSITION_MAX_AGE_S = 0.5
LOAD_MAX_AGE_S = 0.75
SPRING_TIME_S = 1.3
ARM_ORDER = kinematics.ARM_MOTORS


@dataclass(frozen=True)
class TareSample:
    time: float
    position: float
    goal: float
    torque: float
    support_load: float | None


@dataclass
class JointState:
    reference: float
    rad_per_unit: float
    x: float = 0.0
    v: float = 0.0
    phase: str = "taring"
    bias_tau: float = 0.0
    bias_defl: float = 0.0
    tare_goal: float | None = None
    baseline_at_start: float | None = None
    support_load_at_start: float | None = None
    tare_samples: list[TareSample] = field(default_factory=list)
    last_load_ts: float | None = None
    last_load_position: float | None = None
    tau: float = 0.0
    moving_weight: float = 0.0
    contact_since: float | None = None
    release_since: float | None = None
    overload_since: float | None = None
    quiet_since: float | None = None
    torque_sample: dict = field(default_factory=dict)
    recent_load_samples: deque[dict] = field(default_factory=lambda: deque(maxlen=24))

    @property
    def encoder_step(self) -> float:
        return math.tau / (kinematics.COUNTS_PER_REV * abs(self.rad_per_unit))


def _fresh(timestamp: float | None, now: float, max_age: float) -> bool:
    return timestamp is not None and -.05 <= now - timestamp <= max_age


def _angular_scale(cal: dict) -> float:
    low, high = cal.get("range_min"), cal.get("range_max")
    if low is None or high is None or high <= low:
        return 0.0
    direction = -1.0 if cal.get("drive_mode") else 1.0
    return direction * (high - low) * math.tau / (200.0 * kinematics.COUNTS_PER_REV)


def _derive(friction: float) -> tuple[float, float]:
    """Per-joint damping and virtual mass from identified friction.

    Damping is set so a push of about twice the joint's friction moves it at a
    comfortable walking pace (~6 normalized units/s) — that keeps a heavy joint
    heavy and a light one light without a per-joint number to tune by hand. The
    floor stops a nearly frictionless joint (wrist_roll: 0.117 N*m) from being
    given a gain so high that sensor noise moves it.
    """
    dead = max(0.02, friction)
    damping = max(0.04, dead / 6.0)
    mass = 0.3 * damping          # M/D = 0.3 s: settles in about a third of a second
    return damping, mass


class AdmittanceRunner:
    """Owns the one guiding session that may be in flight. Held by RobotManager.

    Also the source of the per-joint external-torque estimate published in every
    telemetry snapshot, which is computed whether or not a session is running —
    it is the number a user needs in order to decide whether to start one.
    """

    def __init__(self, mgr) -> None:
        self.mgr = mgr
        self.cfg = AdmittanceConfig()
        self._task: Optional[asyncio.Task] = None
        self._abort = False
        self._abort_reason: Optional[str] = None
        self._t0 = 0.0
        self._axes: dict[str, JointState] = {}
        self._tare = True
        self.unloaded = UnloadedBaselines()
        self._baseline_busy = False
        self._baseline_status = ""
        self._baseline_cal: dict = {}
        self._baseline_scales: dict[str, float] = {}
        self._state: dict = {"active": False, "dry_run": False, "reason": None}
        self._live: dict[str, dict] = {}      # per-joint numbers for the UI

    # --- capability ----------------------------------------------------------
    def supported(self) -> bool:
        """Needs a backend that reports a SIGNED load and whose slew rate can be
        overridden — i.e. the real serial bus. On the mock backend
        `current_signed` is a flat 0, so every residual would read as pure
        gravity and the arm would 'guide' itself with nobody touching it."""
        return callable(getattr(self.mgr.backend, "set_slew_rate", None))

    def guidable(self) -> list[str]:
        """Arm joints with a gravity prediction, a friction floor and a k_tau.

        With the fitted link model in place that is ALL SEVEN. The old per-joint
        curves covered five and left shoulder_yaw and wrist_yaw rigid, which was
        never defensible for shoulder_yaw -- it carries every link distal to it,
        a 2.3 N*m span in the measured data. The physical fit determines those
        two from the same parameters as the rest.
        """
        probe = kinematics.gravity_torque({m: 0.0 for m in ARM_ORDER})
        return [j for j in ARM_ORDER
                if probe.get(j) is not None
                and kinematics.joint_friction(j) is not None
                and kinematics.torque_scale(j) is not None]

    # --- the estimate --------------------------------------------------------
    def external_torque(self, motors, gravity=None) -> dict[str, Optional[float]]:
        """Uncorrected push proxy, positive toward increasing raw encoder counts."""
        return {joint: -value if value is not None else None
                for joint, value in self._load_residual(motors, gravity).items()}

    def _load_residual(self, motors, gravity=None) -> dict[str, Optional[float]]:
        """Gravity minus signed load, in the convention used by saved baselines."""
        positions = {m.name: m.position for m in motors if m.unit == "arm"}
        if not positions:
            return {}
        tau_g = kinematics.gravity_torque(positions) if gravity is None else gravity
        out: dict[str, Optional[float]] = {}
        for m in motors:
            if m.unit != "arm":
                continue
            k = kinematics.torque_scale(m.name)
            g = tau_g.get(m.name)
            out[m.name] = None if (k is None or g is None) \
                else round(g - k * m.current_signed, 4)
        return out

    def _tune(self, joint: str, support_load: Optional[float] = None) -> dict:
        """Effective gains for one joint: derived defaults x the global scales.

        Friction scales with the unloaded support effort. The measured
        stationary baseline corrects that effort for gravity-model error.
        """
        kinetic = kinematics.joint_friction(joint, support_load) or 0.0
        err = kinematics.model_error(joint)
        tare = self._tare if self._state.get("active") else self.cfg.tare
        dead = self.cfg.model_band_k * err if tare and err else kinetic * self.cfg.static_ratio
        damping, mass = _derive(kinetic)
        dead = max(0.02, dead * self.cfg.deadband_scale)
        return {
            "kinetic": kinetic,
            "damping": damping * self.cfg.damping_scale,
            "mass": mass * self.cfg.mass_scale,
            "stiffness": damping * self.cfg.stiffness_scale / SPRING_TIME_S,
            "deadband": dead,
            "abort": dead + self.cfg.abort_margin,
        }

    def _pose_dev(self, positions: dict[str, float], joint: str) -> Optional[float]:
        """Largest distance, in raw counts, between the OTHER joints' present
        positions and the background pose this joint's PER-JOINT curve was
        fitted at.

        Only meaningful while those curves are what predicts gravity. The fitted
        link model has no background pose -- cross-joint dependence is carried by
        the kinematics rather than assumed away -- so this returns None once it
        is in use, and the UI stops warning about an extrapolation that is no
        longer happening.
        """
        if kinematics.get_link_fit().get("links"):
            return None
        bg = (kinematics.get_gravity_model().get(joint) or {}).get("background_raw")
        if not bg:
            return None
        worst = 0.0
        for other, raw_bg in bg.items():
            if other == joint:
                continue
            q = positions.get(other)
            if q is None:
                continue
            raw = kinematics.to_raw(other, q)
            if raw is None:
                continue
            worst = max(worst, abs(raw - float(raw_bg)))
        return round(worst, 1)

    # --- status --------------------------------------------------------------
    def status(self) -> dict:
        snap = self.mgr.latest
        motors = snap.motors if snap else []
        by = {m.name: m for m in motors}
        positions = {m.name: m.position for m in motors if m.unit == "arm"}
        tau_g = kinematics.gravity_torque(positions) if positions else {}
        ext = self.external_torque(motors, tau_g) if motors else {}
        guidable = set(self.guidable())
        enabled = guidable - set(self.cfg.exclude)
        calibration = self._arm_calibration() if self.supported() else {}
        poses = [p for p in self.unloaded.poses if p.calibration == calibration]
        scales = self._pose_scales(calibration)
        nearby = bool(self.unloaded.estimate(positions, calibration, scales)) if poses else False

        joints = []
        for j in ARM_ORDER:
            m = by.get(j)
            k = kinematics.torque_scale(j)
            live = self._live.get(j, {})
            sample = live.get("torque_sample") or {}
            residual = sample.get("raw_residual")
            tune = self._tune(j, sample.get("support_load", tau_g.get(j)))
            dev = self._pose_dev(positions, j) if j in guidable else None
            joints.append({
                "name": j,
                "model": j in guidable,
                "enabled": j in enabled,
                "position": None if m is None else round(m.position, 2),
                "k_tau": k,
                "tau_drive": sample.get("tau_drive", None if (m is None or k is None)
                                        else round(k * m.current_signed, 4)),
                "tau_gravity": sample.get("tau_gravity", tau_g.get(j)),
                "tau_ext": -residual if residual is not None else ext.get(j),
                "signed_load": sample.get("signed_load", None if m is None else m.current_signed),
                "load_sample_ts": sample.get("load_timestamp", None if m is None else m.load_sample_ts),
                "measured_velocity": None if m is None else m.velocity,
                "deadband": round(tune["deadband"], 4),
                "damping": round(tune["damping"], 4),
                "mass": round(tune["mass"], 4),
                "abort_at": round(tune["abort"], 3),
                "pose_dev": dev,
                "pose_warn": dev is not None and dev > POSE_DEV_WARN,
                "velocity": round(live.get("v", 0.0), 3),
                "deflection": live.get("deflection"),
                "tau_pos": 0.0 if live else None,  # position error never contributes input torque
                "tau_tared": live.get("tau_tared"),
                "drive_w": live.get("drive_w"),
                "bias_tau": live.get("bias_tau"),
                "bias_defl": live.get("bias_defl"),
                "goal": live.get("target"),
                "lead": live.get("lead"),
                "leashed": live.get("leashed", False),
                **{key: live.get(key) for key in (
                    "phase", "reference", "reference_error", "displacement_rad", "velocity_rad_s",
                    "spring_torque", "stiffness_N_m_rad", "tau_input", "dt_s", "friction_model_weight",
                    "speed_limited", "range_limited", "contact_threshold", "release_threshold",
                    "tare_wait",
                    "pose_baseline_weight", "unloaded_residual_center",
                    "torque_sample",
                )},
                "temperature": None if m is None else m.temperature,
            })

        st = dict(self._state)
        st.update({
            "supported": self.supported(),
            "guidable": sorted(guidable),
            "pose_dev_warn_counts": POSE_DEV_WARN,
            "config": self.cfg.model_dump(),
            "joints": joints,
            "unloaded_baseline": {"count": len(poses), "busy": self._baseline_busy,
                                  "status": self._baseline_status, "total": len(self.unloaded.poses),
                                  "nearby": nearby},
            "elapsed": round(time.time() - self._t0, 1) if st.get("active") else 0.0,
        })
        return st

    def _enabled_set(self) -> set[str]:
        """Joints a session would actually drive: the model-covered ones, minus
        anything the user has switched off."""
        return set(self.guidable()) - set(self.cfg.exclude)

    def configure(self, cfg: AdmittanceConfig) -> ActionResult:
        """Gains may be retuned live — that is how they get tuned at all, by
        pushing the arm and adjusting until it feels right. The joint SET is
        frozen for the duration of a session, because adding a joint mid-run
        would start integrating from a velocity and goal that were never seeded.
        """
        if self._task and not self._task.done():
            if (set(cfg.exclude) != set(self.cfg.exclude) or cfg.tare != self.cfg.tare
                    or cfg.pose_baseline != self.cfg.pose_baseline):
                return ActionResult(ok=False, message="stop guiding before changing joints or baseline settings")
        self.cfg = cfg
        return ActionResult(ok=True, message="admittance gains updated")

    # --- start / stop --------------------------------------------------------
    def start(self, dry_run: bool = True, record: bool = False) -> ActionResult:
        """Validated synchronously so a refusal lands in the HTTP response
        instead of vanishing into a background task."""
        if not self.supported():
            return ActionResult(ok=False, message="admittance guiding needs the serial backend")
        if self._task and not self._task.done():
            return ActionResult(ok=False, message="already guiding")
        if self._baseline_busy:
            return ActionResult(ok=False, message="unloaded pose capture is still running")

        joints = sorted(self._enabled_set())
        if not joints:
            return ActionResult(ok=False, message="no joint has a measured gravity model to guide with")

        be = self.mgr.backend
        st = be.status()
        if st.estop:
            return ActionResult(ok=False, message="estop engaged")
        if not self._arm_powered(st):
            # Not a technicality: the whole scheme reads the servo's own drive
            # effort, and a limp servo has none. With torque off this measures
            # nothing and commands nothing.
            return ActionResult(ok=False, message="enable the servos first — "
                                                  "admittance guiding is torque ON")
        if getattr(be, "drive_arm", True) is False:
            return ActionResult(ok=False, message="arm driving is disabled (HOPEJR_DRIVE_ARM=0)")
        if self.mgr._teaching:
            return ActionResult(ok=False, message="stop teaching first")
        if self.mgr._replay_task and not self.mgr._replay_task.done():
            return ActionResult(ok=False, message="a replay is running")
        if self.mgr.ident.status().get("active"):
            return ActionResult(ok=False, message="an identification sweep is running")
        if getattr(be, "_calib_active", False):
            return ActionResult(ok=False, message="calibration is active")
        snap = self.mgr.latest
        if snap is None:
            return ActionResult(ok=False, message="no telemetry yet")
        by = {m.name: m for m in snap.motors}
        if reason := self._feedback_fault(joints, snap, by, time.time()):
            return ActionResult(ok=False, message=reason)
        calibration = self.mgr._calibration_snapshot()
        for joint in joints:
            if not _angular_scale(calibration.get(joint, {})):
                return ActionResult(ok=False, message=f"{joint}: live encoder calibration unavailable")
            spec = self.mgr.spec(joint)
            if not dry_run and not spec.cmd_min <= by[joint].position <= spec.cmd_max:
                return ActionResult(ok=False, message=f"{joint}: start pose outside command limits")

        self._abort = False
        self._abort_reason = None
        self._task = asyncio.create_task(self._run(joints, by, calibration, dry_run, record))
        return ActionResult(ok=True, message=("monitoring (no motion): " if dry_run
                                              else "guiding: ") + ", ".join(joints))

    def stop(self) -> ActionResult:
        if not (self._task and not self._task.done()):
            return ActionResult(ok=False, message="not guiding")
        self._abort = True
        return ActionResult(ok=True, message="stopping")

    async def shutdown(self) -> None:
        if self._task and not self._task.done():
            self._task.cancel()
            await asyncio.gather(self._task, return_exceptions=True)

    def _arm_calibration(self) -> dict:
        calibration = self.mgr._calibration_snapshot()
        return {j: calibration[j] for j in ARM_ORDER if j in calibration}

    @staticmethod
    def _load_frame(by, fallback_gravity, require_pair: bool):
        arm = [by.get(j) for j in ARM_ORDER]
        if all(m is not None and m.arm_load_pose is not None and m.load_sample_ts is not None for m in arm):
            stamps = {m.load_sample_ts for m in arm}
            pose_times = {m.arm_load_pose.timestamp for m in arm}
            if len(stamps) == len(pose_times) == 1 and 0 <= next(iter(stamps)) - next(iter(pose_times)) <= 0.06:
                sampled = {m.name: m.model_copy(update={
                    "position": m.arm_load_pose.position, "velocity": m.arm_load_pose.velocity,
                    "goal": m.arm_load_pose.goal, "position_sample_ts": m.arm_load_pose.timestamp,
                }) for m in arm}
                gravity = kinematics.gravity_torque({j: m.position for j, m in sampled.items()})
                return {**by, **sampled}, gravity
        if require_pair:
            return None
        return by, fallback_gravity

    @staticmethod
    def _pose_scales(calibration: dict) -> dict[str, float]:
        scales = {j: _angular_scale(calibration.get(j, {})) for j in ARM_ORDER}
        return scales if all(scales.values()) else {}

    async def capture_unloaded_pose(self) -> ActionResult:
        if not self.supported():
            return ActionResult(ok=False, message="unloaded pose capture needs the serial backend")
        if self._task and not self._task.done():
            return ActionResult(ok=False, message="stop the guiding or Monitor session before recording")
        if self._baseline_busy:
            return ActionResult(ok=False, message="already recording an unloaded pose")
        calibration = self._arm_calibration()
        scales = self._pose_scales(calibration)
        if not scales:
            return ActionResult(ok=False, message="live arm encoder calibration is incomplete")
        # Empty sweeps in this project show load increments of 4–8 register
        # counts. Keep an eight-count floor rather than trusting a flat sample.
        resolution = {j: max(0.02, 8 * abs(kinematics.torque_scale(j))) for j in self.guidable()}
        if not resolution:
            return ActionResult(ok=False, message="no arm joint has a gravity and load model")
        self._baseline_busy = True
        try:
            result = await self._collect_unloaded_pose(calibration, scales, resolution)
            self._baseline_status = result.message
            return result
        finally:
            self._baseline_busy = False

    async def _collect_unloaded_pose(self, calibration, scales, resolution) -> ActionResult:
        mgr, be = self.mgr, self.mgr.backend
        last = {m.name: m.load_sample_ts for m in mgr.latest.motors} if mgr.latest else {}
        previous = max((ts for j, ts in last.items() if j in scales and ts is not None), default=0.)
        samples = []
        deadline = time.monotonic() + CAPTURE_TIMEOUT
        self._baseline_status = "Waiting for a steady hands-off pose"
        while time.monotonic() < deadline:
            await asyncio.sleep(1.0 / LOOP_HZ)
            status = be.status()
            snap = mgr.latest
            if status.estop or not self._arm_powered(status) or not status.comm_ok:
                return ActionResult(ok=False, message="arm power or communication interrupted")
            replay = mgr._replay_task and not mgr._replay_task.done()
            if mgr._teaching or replay or mgr.ident.status().get("active") or getattr(be, "_calib_active", False):
                return ActionResult(ok=False, message="arm is running another operation")
            if self._arm_calibration() != calibration:
                return ActionResult(ok=False, message="arm calibration changed during recording")
            if snap is None:
                continue
            by = {m.name: m for m in snap.motors}
            if reason := self._feedback_fault(scales, snap, by, time.time()):
                return ActionResult(ok=False, message=reason)
            stamps = [by[j].load_sample_ts for j in scales]
            stamp = min(stamps)
            if stamp <= previous or max(stamps) - stamp > 0.08:
                continue
            if stamp - previous > MAX_SAMPLE_GAP:
                samples.clear()
            previous = stamp
            frame = self._load_frame(by, snap.gravity, getattr(be, "mode", "") == "serial")
            if frame is None:
                return ActionResult(ok=False, message="arm load has no matching encoder pose")
            sampled, gravity = frame
            residuals = self._load_residual(sampled.values(), gravity)
            if any(residuals.get(j) is None or not math.isfinite(residuals[j]) for j in resolution):
                return ActionResult(ok=False, message="gravity estimate unavailable")
            samples.append(PoseSample(stamp, {j: sampled[j].position for j in scales},
                                      {j: sampled[j].goal for j in scales}, residuals))
            cutoff = stamp - CAPTURE_SECONDS
            while len(samples) > CAPTURE_MIN_SAMPLES and samples[1].stamp <= cutoff:
                samples.pop(0)
            pose, self._baseline_status = make_pose(samples, calibration, scales, resolution)
            if pose is not None:
                try:
                    self.unloaded.append(pose)
                except OSError as error:
                    mgr.log("error", f"admittance baseline save: {error}")
                    return ActionResult(ok=False, message="could not save unloaded pose")
                count = sum(item.calibration == calibration for item in self.unloaded.poses)
                self._baseline_status = f"Saved pose {count} from {pose.samples} samples"
                return ActionResult(ok=True, message=self._baseline_status)
        return ActionResult(ok=False, message=f"no steady unloaded pose recorded: {self._baseline_status}")

    # --- the loop ------------------------------------------------------------
    def _arm_powered(self, status) -> bool:
        check = getattr(self.mgr.backend, "arm_torque_enabled", None)
        return check() if check else status.servo_enabled

    def _feedback_fault(self, joints, snap, by, now: float) -> str | None:
        if not snap.status.connected or not snap.status.comm_ok or not _fresh(snap.ts, now, POSITION_MAX_AGE_S):
            return "arm telemetry unavailable"
        for j in joints:
            m = by.get(j)
            if m is None or not m.online or m.error or not _fresh(m.position_sample_ts, now, POSITION_MAX_AGE_S):
                return f"{j}: stale or invalid position feedback"
            if not _fresh(m.load_sample_ts, now, LOAD_MAX_AGE_S):
                return f"{j}: stale or invalid load feedback"
            if not all(math.isfinite(v) for v in (m.position, m.goal, m.velocity, m.current_signed)):
                return f"{j}: non-finite motor feedback"
        return None

    async def _run(self, joints, start_motors, calibration, dry_run: bool, record: bool) -> None:
        mgr, be = self.mgr, self.mgr.backend
        self._t0 = time.time()
        started = time.monotonic()
        self._tare = self.cfg.tare
        self._baseline_cal = {j: calibration[j] for j in ARM_ORDER if j in calibration}
        has_records = self.cfg.pose_baseline and any(p.calibration == self._baseline_cal for p in self.unloaded.poses)
        self._baseline_scales = self._pose_scales(self._baseline_cal) if has_records else {}
        self._axes = {j: JointState(
            start_motors[j].position, _angular_scale(calibration[j]),
            phase="taring" if self._tare else "holding", last_load_ts=start_motors[j].load_sample_ts,
        ) for j in joints}
        self._live = {}
        self._state = {"active": True, "dry_run": dry_run, "recording": record,
                       "joints": joints, "reason": None, "error": None}
        prev_rate = be.get_slew_rate("arm")
        active_rate = prev_rate
        mgr._current_task = "admittance monitor" if dry_run else "admittance guiding"
        mgr.log("info", f"admittance started: {', '.join(joints)}")
        if record:
            mgr.start_recording()

        try:
            if self._abort or not self._arm_powered(be.status()):
                return
            if not dry_run:
                active_rate = min(prev_rate, self.cfg.max_speed) if prev_rate > 0 else self.cfg.max_speed
                be.set_slew_rate("arm", active_rate)
                self._hold_position(joints, start_motors)
            t_prev = started
            while not self._abort:
                await asyncio.sleep(1.0 / LOOP_HZ)
                if self._abort:
                    break
                now = time.monotonic()
                dt = min(max(now - t_prev, 1e-3), 0.2)
                t_prev = now
                snap = mgr.latest
                st = be.status()
                if st.estop or not self._arm_powered(st):
                    self._stop_with("estop engaged" if st.estop else "arm servos disabled")
                    break
                if getattr(be, "_calib_active", False):
                    self._stop_with("calibration started")
                    break

                by = {m.name: m for m in snap.motors} if snap else {}
                sample_time = time.time()
                reason = self._feedback_fault(joints, snap, by, sample_time) if snap else "arm telemetry unavailable"
                if not reason and (not st.connected or not st.comm_ok):
                    reason = "arm telemetry unavailable"
                if not reason:
                    live_cal = mgr._calibration_snapshot()
                    if any(live_cal.get(j) != calibration[j] for j in self._baseline_scales.keys() | set(joints)):
                        reason = "arm calibration changed"
                if not reason and self._baseline_scales:
                    for j in self._baseline_scales:
                        m = by.get(j)
                        if (m is None or not m.online or m.error or not math.isfinite(m.position)
                                or not _fresh(m.position_sample_ts, sample_time, POSITION_MAX_AGE_S)):
                            reason = f"{j}: position feedback required for the unloaded pose baseline"
                            break
                if not reason:
                    hot = [m.name for m in by.values() if m.unit == "arm" and m.temperature >= self.cfg.temp_limit]
                    if hot:
                        reason = f"servo over {self.cfg.temp_limit:.0f}C: {', '.join(hot)}"
                if not reason:
                    if not dry_run:
                        rate = min(prev_rate, self.cfg.max_speed) if prev_rate > 0 else self.cfg.max_speed
                        if active_rate != rate:
                            be.set_slew_rate("arm", rate)
                            active_rate = rate
                    frame = self._load_frame(by, snap.gravity, getattr(be, "mode", "") == "serial")
                    if frame is None:
                        reason = "arm load has no matching encoder pose"
                    else:
                        sampled, gravity = frame
                        residuals = self._load_residual(sampled.values(), gravity)
                        reason = self._step(joints, by, residuals, dt, dry_run, gravity, sampled=sampled)
                if not reason and now - started > START_TARE_TIMEOUT_S and any(
                    axis.phase == "taring" for axis in self._axes.values()
                ):
                    waiting = ", ".join(f"{j} ({live['tare_wait']})" for j, live in self._live.items()
                                        if live.get("tare_wait"))
                    reason = f"could not measure a steady unloaded starting pose: {waiting}"
                if reason:
                    self._stop_with(reason)
                    break
        except asyncio.CancelledError:
            self._abort_reason = self._abort_reason or "cancelled"
            raise
        except Exception as exc:
            self._abort_reason = f"{type(exc).__name__}: {exc}"
            self._state["error"] = self._abort_reason
            mgr.log("error", f"admittance: {exc}")
        finally:
            if not dry_run:
                try:
                    st = be.status()
                    if (not st.estop and self._abort_reason != "cancelled" and self._arm_powered(st)
                            and not getattr(be, "_calib_active", False)):
                        freeze = getattr(be, "freeze_arm_goals", None)
                        if freeze:
                            freeze(joints)
                        last = mgr.latest
                        if (last and st.connected and st.comm_ok and self._abort_reason != "arm calibration changed"
                                and _fresh(last.ts, time.time(), POSITION_MAX_AGE_S)):
                            by = {m.name: m for m in last.motors}
                            now = time.time()
                            if all(j in by and by[j].online and not by[j].error
                                   and _fresh(by[j].position_sample_ts, now, POSITION_MAX_AGE_S) for j in joints):
                                self._hold_position(joints, by)
                except Exception as exc:
                    mgr.log("error", f"admittance cleanup: {exc}")
                finally:
                    be.set_slew_rate("arm", prev_rate)
            if record:
                mgr.stop_recording()
            mgr._current_task = None
            self._state.update(active=False, recording=False, reason=self._abort_reason)
            self._live = {}
            mgr.log("info", "admittance stopped")

    def _hold_position(self, joints, by) -> None:
        for j in joints:
            spec = self.mgr.spec(j)
            position = by[j].position
            if spec.cmd_min <= position <= spec.cmd_max:
                self.mgr.command_joint(j, position)

    def _tare_window_status(self, axis: JointState, deadband: float) -> str | None:
        samples = axis.tare_samples
        if len(samples) < 3 or samples[-1].time - samples[0].time < START_TARE_S:
            return "collecting fresh load samples"

        positions = [s.position for s in samples]
        goals = [s.goal for s in samples]
        torque = [s.torque for s in samples]
        # Work in encoder resolution. Differentiation can produce a large
        # velocity spike from one count of jitter on a narrow calibration span.
        count_step = axis.encoder_step
        if max(goals) - min(goals) > max(0.2, 2 * count_step):
            return "servo target changing"
        midpoint = len(positions) // 2
        shift = abs(median(positions[:midpoint]) - median(positions[midpoint:]))
        if max(positions) - min(positions) > max(0.3, 4.1 * count_step) or shift > max(0.12, 2.1 * count_step):
            return "joint still moving"
        allowance = min(START_TARE_MAX_OFFSET, self.cfg.max_lead)
        if max(abs(position - axis.reference) for position in positions) > allowance:
            return "displaced from start pose"
        if (abs(median(torque[:midpoint]) - median(torque[midpoint:])) > deadband
                or abs(torque[-1] - median(torque)) > 2 * deadband):
            return "servo load changing"
        return None

    def _step(self, joints, by, residuals, dt: float, dry_run: bool, gravity, sampled=None) -> str | None:
        """Process fresh load observations and issue one set of bounded goals."""
        if any(residuals.get(j) is None or not math.isfinite(residuals[j]) for j in joints):
            return "external torque estimate unavailable"
        acquiring = any(axis.phase == "taring" for axis in self._axes.values())
        all_holding = all(axis.phase == "holding" for axis in self._axes.values()) and all(
            abs(by[j].position - self._axes[j].reference) <= REFERENCE_POSITION_TOL
            and abs(self._axes[j].x / self._axes[j].rad_per_unit) <= REFERENCE_TARGET_TOL
            and abs(by[j].velocity) < IDLE_QD for j in joints
        )
        goals = {}
        fresh_samples = {}
        tare_waiting = {}
        sampled = by if sampled is None else sampled
        resting = self.unloaded.estimate({j: m.position for j, m in sampled.items()},
                                         self._baseline_cal, self._baseline_scales) if self.cfg.pose_baseline else {}
        for j in joints:
            axis, m = self._axes[j], by[j]
            observation = sampled[j]
            residual = residuals[j]
            gravity_torque = gravity.get(j)
            estimate = resting.get(j)
            bias, weight = self._stationary_baseline(axis, estimate)
            # The baseline is gravity minus unloaded drive. Removing it gives
            # the load the servo actually supports, even at a poor model pose.
            support_load = gravity_torque - bias if gravity_torque is not None else None
            stationary_anchor = bias
            if gravity_torque is not None and axis.support_load_at_start is not None:
                reference_residual = gravity_torque - axis.support_load_at_start
                stationary_anchor += (1 - weight) * (reference_residual - bias)
            tune = self._tune(j, support_load)
            if weight:
                measured_width = max(0.02, self.cfg.deadband_scale * estimate.width)
                tune["stationary_band"] = (1 - weight) * tune["deadband"] + weight * measured_width
            defl = observation.position - observation.goal
            ts = observation.load_sample_ts
            if ts is not None and (axis.last_load_ts is None or ts > axis.last_load_ts):
                sample_dt = 0.0 if axis.last_load_ts is None else ts - axis.last_load_ts
                axis.last_load_ts = ts
                previous_position = axis.last_load_position
                axis.last_load_position = observation.position
                axis.torque_sample = {
                    "load_timestamp": ts, "position_timestamp": observation.position_sample_ts,
                    "position": observation.position, "velocity": observation.velocity,
                    "servo_goal": observation.goal, "signed_load": observation.current_signed,
                    "current_readback": observation.current,
                    "tau_gravity": gravity_torque,
                    "support_load": support_load,
                    "kinetic_friction": tune["kinetic"],
                    "tau_drive": None if gravity_torque is None else round(gravity_torque - residual, 4),
                    "raw_residual": residual,
                }
                if acquiring:
                    if sample_dt > START_TARE_MAX_GAP_S:
                        axis.tare_samples.clear()
                    drive = gravity_torque - residual if gravity_torque is not None else None
                    axis.tare_samples.append(TareSample(ts, observation.position, observation.goal, residual, drive))
                    cutoff = ts - START_TARE_S
                    while len(axis.tare_samples) > 3 and axis.tare_samples[1].time <= cutoff:
                        axis.tare_samples.pop(0)
                else:
                    reason = self._observe_contact(j, axis, observation, residual, defl, tune, ts,
                                                   previous_position, bias, stationary_anchor)
                    if reason:
                        return reason
                    fresh_samples[j] = ts, sample_dt, residual, defl, tune["deadband"]
            if acquiring:
                tare_waiting[j] = self._tare_window_status(axis, tune["deadband"])
                goal = axis.reference
                leashed = speed_limited = range_limited = False
            else:
                goal, leashed, speed_limited, range_limited = self._integrate(axis, m, tune, dt, self.mgr.spec(j))
                if goal is None:
                    return f"{j}: measured position outside command leash"
            spring = self._return_stiffness(axis, tune)
            self._live[j] = {
                "phase": axis.phase, "reference": round(axis.reference, 3),
                "tare_wait": tare_waiting.get(j),
                "reference_error": round(m.position - axis.reference, 3),
                "displacement_rad": round(axis.x, 5), "velocity_rad_s": round(axis.v, 5),
                "spring_torque": round(-spring * axis.x, 4), "stiffness_N_m_rad": round(spring, 4),
                "dt_s": round(dt, 4), "v": axis.v / axis.rad_per_unit,
                "target": round(goal, 3), "lead": round(goal - m.position, 3),
                "leashed": leashed, "speed_limited": speed_limited, "range_limited": range_limited,
                "deflection": round(defl - (axis.bias_defl if self._tare else 0), 3),
                "tau_tared": round(axis.tau, 4) if not acquiring and (self._tare or weight > 0) else None,
                "tau_input": round(self._input_torque(axis, tune), 4),
                "drive_w": 1.0, "friction_model_weight": round(axis.moving_weight, 3),
                "contact_threshold": round(self._contact_band(axis, tune), 4),
                "release_threshold": round(RELEASE_RATIO * self._contact_band(axis, tune), 4),
                "bias_tau": round(axis.bias_tau, 4), "bias_defl": round(axis.bias_defl, 3),
                "pose_baseline_weight": round(weight, 3), "unloaded_residual_center": round(bias, 4),
                "torque_sample": axis.torque_sample,
            }
            goals[j] = goal

        if acquiring:
            if any(tare_waiting.values()):
                return None
            for j, axis in self._axes.items():
                axis.bias_tau = median(sample.torque for sample in axis.tare_samples)
                support_loads = [s.support_load for s in axis.tare_samples if s.support_load is not None]
                axis.support_load_at_start = median(support_loads) if support_loads else None
                axis.bias_defl = median(sample.position - sample.goal for sample in axis.tare_samples)
                axis.tare_goal = median(sample.goal for sample in axis.tare_samples)
                sample = resting.get(j)
                if sample and sample.weight >= 0.5 and abs(axis.bias_tau - sample.center) <= max(
                        2 * sample.width, self._tune(j, gravity.get(j))["deadband"]):
                    axis.baseline_at_start = sample.center
                axis.tare_samples.clear()
                axis.phase = "holding"
        elif self._tare:
            all_quiet = all_holding and all(axis.phase == "holding" and axis.contact_since is None
                                             for axis in self._axes.values())
            for j, axis in self._axes.items():
                if not all_quiet:
                    axis.quiet_since = None
                elif j in fresh_samples:
                    self._adapt_tare(axis, *fresh_samples[j])
        if not dry_run:
            for j, goal in goals.items():
                self.mgr.command_joint(j, goal)
        return None

    def _stationary_baseline(self, axis, estimate) -> tuple[float, float]:
        bias = axis.bias_tau if self._tare else 0.0
        if estimate and (not self._tare or axis.baseline_at_start is not None):
            anchor = axis.baseline_at_start if self._tare else 0.0
            return bias + estimate.weight * (estimate.center - anchor), estimate.weight
        return bias, 0.0

    def _observe_contact(self, name, axis, motor, residual, defl, tune, ts,
                         previous_position, bias, stationary_anchor):
        # Empty sweeps show that signed load falls during increasing raw encoder travel.
        # A positive push increases signed load by reducing the drive required to move
        # in that direction. Convert gravity-minus-load residuals to push coordinates.
        quiet_goal = abs(axis.v / axis.rad_per_unit) < IDLE_V
        velocity = motor.velocity
        rest_goal = axis.tare_goal if axis.tare_goal is not None else axis.reference
        if (quiet_goal and axis.phase == "holding" and previous_position is not None
                and abs(motor.goal - rest_goal) <= max(0.2, 2 * axis.encoder_step)
                and abs(motor.position - previous_position) <= 1.1 * axis.encoder_step):
            velocity = 0.0
        axis.moving_weight = min(1.0, abs(velocity) / IDLE_QD)
        velocity_raw = velocity * axis.rad_per_unit
        friction = math.copysign(tune["kinetic"], velocity_raw) if velocity_raw else 0.0
        # A stationary tare can include a gravity-model offset. Attribute only
        # the friction-sized part to stiction when switching to moving friction.
        stiction = math.copysign(min(abs(bias), tune["kinetic"]), bias)
        moving_center = bias - stiction + friction
        stationary_residual = bias - residual
        blended_center = bias + axis.moving_weight * (moving_center - bias)
        # A push must agree in direction across the plausible unloaded models.
        # Model corrections can explain a residual, but cannot generate a push.
        lower = min(bias, blended_center, stationary_anchor) - residual
        upper = max(bias, blended_center, stationary_anchor) - residual
        axis.tau = max(0.0, lower) + min(0.0, upper)
        band = self._contact_band(axis, tune)
        axis.torque_sample.update({
            "phase": axis.phase,
            "unloaded_residual_center": round(bias, 4),
            "moving_residual_center": round(moving_center, 4),
            "reference_residual_center": round(stationary_anchor, 4),
            "stationary_residual": round(stationary_residual, 4),
            "motion_correction": round(stationary_residual - axis.tau, 4),
            "corrected_residual": round(axis.tau, 4),
            "contact_threshold": round(band, 4),
            "abort_threshold": round(tune["abort"], 4),
        })
        axis.recent_load_samples.append(axis.torque_sample)
        magnitude = abs(axis.tau)
        corrected_defl = (defl - (axis.bias_defl if self._tare else 0)) * axis.rad_per_unit
        evidence = (axis.phase == "holding" and quiet_goal and self.cfg.position_gain > 0
                    and abs(corrected_defl) * self.cfg.position_gain > self.cfg.deflect_deadband * abs(axis.rad_per_unit)
                    and corrected_defl * axis.tau > 0)
        contact_signal = magnitude > band or (evidence and magnitude > 0.75 * band)

        if magnitude > tune["abort"]:
            if axis.overload_since is None:
                axis.overload_since = ts
            if ts - axis.overload_since >= self.cfg.abort_hold_s:
                self._state["last_overload"] = {
                    "joint": name,
                    "since": axis.overload_since,
                    "samples": list(axis.recent_load_samples),
                }
                return f"{name}: estimated external torque {axis.tau:+.2f} N*m over {tune['abort']:.2f}"
        else:
            axis.overload_since = None

        if axis.phase == "contact":
            if magnitude <= RELEASE_RATIO * band:
                if axis.release_since is None:
                    axis.release_since = ts
                if ts - axis.release_since >= CONTACT_OFF_S:
                    axis.phase = "returning"
                    axis.release_since = None
            else:
                axis.release_since = None
        elif contact_signal:
            if axis.contact_since is None:
                axis.contact_since = ts
            if ts - axis.contact_since >= CONTACT_ON_S:
                axis.phase = "contact"
                axis.contact_since = None
        else:
            axis.contact_since = None

        return None

    def _adapt_tare(self, axis, ts, sample_dt, tau, defl, band):
        # Adapt only near the held reference, after quiet samples across the arm.
        if (abs(axis.v / axis.rad_per_unit) < IDLE_V and abs(axis.tau) < 0.25 * band
                and abs(defl - axis.bias_defl) < self.cfg.deflect_deadband):
            if axis.quiet_since is None:
                axis.quiet_since = ts
            if ts - axis.quiet_since >= QUIET_TARE_S:
                w = -math.expm1(-sample_dt / self.cfg.tare_tau_s)
                axis.bias_tau += w * (tau - axis.bias_tau)
                axis.bias_defl += w * (defl - axis.bias_defl)
                gravity = axis.torque_sample.get("tau_gravity")
                if gravity is not None:
                    axis.support_load_at_start = gravity - axis.bias_tau
        else:
            axis.quiet_since = None

    def _input_torque(self, axis, tune) -> float:
        if axis.phase != "contact":
            return 0.0
        return math.copysign(
            max(0.0, abs(axis.tau) - self._contact_band(axis, tune)), axis.tau)

    def _return_stiffness(self, axis, tune) -> float:
        if axis.phase == "returning" and axis.contact_since is None:
            return tune["stiffness"] / abs(axis.rad_per_unit)
        return 0.0

    def _contact_band(self, axis, tune) -> float:
        # Keep torque sensing active while moving and allow for errors in the
        # kinetic-friction estimate. Empty shoulder/elbow sweeps bound this term.
        stationary = tune.get("stationary_band", tune["deadband"])
        moving = tune["deadband"] + tune["kinetic"]
        return (1 - axis.moving_weight) * stationary + axis.moving_weight * moving

    def _integrate(self, axis, motor, tune, dt, spec):
        # Keep the exact accepted start pose reachable, including at a margin.
        margin = min(EDGE_MARGIN, (spec.cmd_max - spec.cmd_min) / 2)
        lo = max(spec.cmd_min, min(spec.cmd_min + margin, axis.reference))
        hi = min(spec.cmd_max, max(spec.cmd_max - margin, axis.reference))
        lead_lo = max(lo, motor.position - self.cfg.max_lead)
        lead_hi = min(hi, motor.position + self.cfg.max_lead)
        if lead_lo > lead_hi or not spec.cmd_min <= axis.reference <= spec.cmd_max:
            return None, False, False, False
        scale = abs(axis.rad_per_unit)
        mass = max(1e-6, tune["mass"] / scale)
        damping = tune["damping"] / scale
        stiffness = self._return_stiffness(axis, tune)
        push = self._input_torque(axis, tune)
        cap = self.cfg.max_speed * scale
        if axis.phase == "returning" and axis.contact_since is not None:
            # No extra motion toward the operator while confirming a renewed push.
            v = 0.0
        else:
            # Backward Euler for the damped spring, stable across control jitter.
            initial_v = 0.0 if axis.phase == "contact" and axis.v * push <= 0 else axis.v
            v = (mass * initial_v + dt * (push - stiffness * axis.x)) / (
                mass + dt * damping + dt * dt * stiffness)
        speed_limited = abs(v) > cap
        v = max(-cap, min(cap, v))
        target = axis.reference + (axis.x + v * dt) / axis.rad_per_unit
        if (axis.phase == "returning" and axis.contact_since is None
                and abs(axis.x / axis.rad_per_unit) <= min(REFERENCE_TARGET_TOL, self.cfg.max_speed * dt)
                and abs(v / axis.rad_per_unit) < IDLE_V):
            target = axis.reference
            v = 0.0
        goal = max(lead_lo, min(lead_hi, target))
        range_limited = not lo <= target <= hi
        leashed = abs(target - motor.position) > self.cfg.max_lead
        if goal != target and (target - goal) * (v / axis.rad_per_unit) > 0:
            v = 0.0
        axis.x = (goal - axis.reference) * axis.rad_per_unit
        axis.v = v
        if (axis.phase == "returning" and goal == axis.reference and v == 0.0
                and abs(motor.position - axis.reference) <= REFERENCE_POSITION_TOL
                and abs(motor.velocity) < IDLE_QD):
            axis.phase = "holding"
        return goal, leashed, speed_limited, range_limited

    def _stop_with(self, reason: str) -> None:
        self._abort_reason = reason
        self.mgr.log("warn", f"admittance: {reason}")
