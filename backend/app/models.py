"""Pydantic API models shared by routers and backends."""
from __future__ import annotations

from typing import Literal, Optional

from pydantic import BaseModel, Field


class MotorState(BaseModel):
    name: str
    servo_id: int
    unit: Literal["arm", "hand"]
    position: float            # present position (normalized)
    command: float             # last commanded position (normalized)
    velocity: float            # normalized units / s
    current: float             # magnitude, raw counts (scale varies by model)
    # SIGNED torque proxy, from a different register than `current` on the arm
    # (see serial_bus ARM_CURRENT_REG / ARM_LOAD_REG). Friction flips sign with
    # the direction of travel and gravity does not, so identification needs the
    # sign; the UI and contact detection use the magnitude above. Not the same
    # physical quantity as `current` — do not expect |current_signed| == current.
    current_signed: float = 0.0
    # Serial bus read times. A cached value can appear in multiple snapshots.
    load_sample_ts: Optional[float] = None
    position_sample_ts: Optional[float] = None
    # The goal actually being sent to the servo right now. `command` is where the
    # UI wants the joint and jumps the instant a target is set; this is how far
    # the slew limiter has let it travel. They differ for the whole of a ramp,
    # so telling "still ramping" from "stalled against something" needs this one.
    goal: float = 0.0
    temperature: float         # deg C
    voltage: float             # V
    error: bool = False
    online: bool = True


class RobotStatus(BaseModel):
    connected: bool
    servo_enabled: bool
    estop: bool
    mode: str                                  # backend mode: "mock" | "ros"
    current_task: Optional[str] = None
    comm_ok: bool = True
    comm_delay_ms: float = 0.0
    packet_loss: float = 0.0                    # 0..1
    arm_online: int = 0
    hand_online: int = 0


class FingerState(BaseModel):
    index: int
    name: str
    state: Literal["idle", "closing", "contact", "holding", "release"]
    aperture: float            # 0 (open) .. 100 (closed), aggregate
    contact: bool = False
    max_current: float = 0.0   # mA, peak across finger motors


class Telemetry(BaseModel):
    """One snapshot streamed over the websocket / returned by /api/status."""
    ts: float
    status: RobotStatus
    motors: list[MotorState]
    fingers: list[FingerState]
    # Per-arm-joint gravity load torque (N*m). None means NOT KNOWN -- the joint
    # has no measured model and the URDF's placeholder masses are not a usable
    # substitute. Consumers must render/skip None rather than treat it as zero.
    gravity: dict[str, Optional[float]] = {}
    # Per-arm-joint estimate of the torque a HAND is applying (N*m), positive
    # toward increasing normalized position: gravity_predicted - drive_measured.
    # None means not knowable (no measured gravity curve or no k_tau for that
    # servo model) -- again NOT zero. See admittance.py for the derivation.
    external_torque: dict[str, Optional[float]] = {}
    # tendon model output: {"fingers": {finger: {joint: deg}}, "theta": {...},
    # "offsets": {...}} — see hand_kinematics.py
    hand_joints: dict = {}


# --- Command payloads ---------------------------------------------------------
class JointCommand(BaseModel):
    name: str
    position: float = Field(..., description="normalized target position")


class JointCommandBatch(BaseModel):
    commands: list[JointCommand]


class FingerCommand(BaseModel):
    index: int = Field(..., ge=1, le=5)
    aperture: float = Field(..., ge=0, le=100, description="0 open .. 100 closed")


class GripCommand(BaseModel):
    fingers: str = Field(..., description='digits of fingers to grip, e.g. "15" = thumb+pinky')
    aperture: float = Field(100.0, ge=0, le=100)


class ContactThreshold(BaseModel):
    current_ma: float = Field(..., ge=0, description="current threshold for contact detection")


class SweepRequest(BaseModel):
    """One identification sweep: one arm joint, one payload condition.

    Leave start/end unset to sweep the joint's configured range inset by a
    safety margin — driving into a hard end-stop mid-sweep spikes the current
    for reasons that have nothing to do with gravity, which corrupts the run.
    """
    joint: str
    payload: str = Field("none", description='what is mounted, e.g. "none" or "500g@wrist"')
    start: Optional[float] = None
    end: Optional[float] = None
    rate: float = Field(8.0, gt=0, le=20,
                        description="sweep speed, normalized units/s; slow enough "
                                    "that inertia stays negligible beside gravity")
    cycles: int = Field(3, ge=1, le=20)
    settle: float = Field(1.0, ge=0, le=10, description="pause at each end, s")
    name: Optional[str] = Field(None, description="output basename; auto if unset")


class AdmittanceConfig(BaseModel):
    """Gains for admittance hand-guiding (admittance.py).

    The three `*_scale` fields multiply per-joint values DERIVED from that
    joint's own identified friction, rather than setting an absolute gain. A
    single absolute number cannot serve both shoulder_pitch (1.28 N*m of
    friction) and wrist_roll (0.12): it is either violent on one or dead on the
    other. Scales keep the measured ratio between joints and let the operator
    move the whole feel lighter or heavier.
    """
    damping_scale: float = Field(1.0, gt=0, le=10,
                                 description="higher = the arm resists more, moves slower")
    mass_scale: float = Field(1.0, gt=0, le=10,
                              description="higher = more virtual inertia; softer start/stop")
    deadband_scale: float = Field(1.0, ge=0, le=3,
                                  description="x the joint's identified Coulomb friction; "
                                              "below 1 the arm starts to drift on its own")
    tare: bool = Field(True, description="learn each channel's resting value while the joint "
                                         "is idle and subtract it. Without this the band has to "
                                         "cover the WHOLE of tau_g (the friction holding gravity) "
                                         "and the servo's gravity sag; with it, only the change a "
                                         "hand makes")
    tare_tau_s: float = Field(1.5, ge=0.2, le=10,
                              description="time constant of that baseline, seconds. It is frozen "
                                          "whenever the joint is moving, or a sustained push would "
                                          "be absorbed into it and the guiding would stall")
    model_band_k: float = Field(2.5, ge=0.5, le=10,
                                description="deadband as a multiple of the joint's OUT-OF-SAMPLE "
                                            "gravity-model error, used when tare is on. That "
                                            "error is what survives the tare over a motion, so it "
                                            "is what the band has to cover — not the friction, "
                                            "which the tare already removed")
    static_ratio: float = Field(1.0, ge=1.0, le=5.0,
                                description="breakaway friction as a multiple of the SWEPT "
                                            "(kinetic) friction. The sweeps measure a moving "
                                            "joint; a stationary one is held by a larger "
                                            "static friction, and tau_ext at rest is that "
                                            "friction, not a hand")
    abort_margin: float = Field(3.0, ge=0.5, le=15,
                                description="abort when |tau_ext| exceeds the deadband by this "
                                            "many N*m — an absolute ceiling ('no hand pushes "
                                            "this hard'), so it cannot balloon with the load")
    abort_hold_s: float = Field(0.4, ge=0.05, le=5,
                                description="...for this long; a brief knock is not a runaway")
    position_gain: float = Field(1.0, ge=0, le=10,
                                 description="weight of the DEFLECTION channel (0 disables). "
                                             "A joint pushed off its goal has been moved by "
                                             "something, and with the servo barely pushing back "
                                             "that something is a hand — a far stronger signal "
                                             "than the drive register at a light pose")
    deflect_deadband: float = Field(0.5, ge=0.1, le=10,
                                    description="deflection below this is the servo's own "
                                                "standing error, not a hand, in normalized units")
    max_speed: float = Field(10.0, gt=0, le=40, description="cap on |v|, normalized units/s")
    max_lead: float = Field(5.0, gt=0, le=30,
                            description="the goal may never lead the MEASURED position by "
                                        "more than this — the leash that bounds a sign error")
    temp_limit: float = Field(55.0, ge=30, le=80, description="stop if any arm servo reaches this, degC")
    direction: int = Field(1, description="+1, or -1 to invert the sensed push direction "
                                          "globally if the load register polarity is opposite")
    exclude: list[str] = Field(default_factory=list,
                               description="model-covered joints to leave rigid")


class AdmittanceStart(BaseModel):
    dry_run: bool = Field(True, description="compute and publish, command nothing — "
                                            "check the signs against a real hand first")
    record: bool = Field(False, description="record the guided motion into the teaching "
                                            "buffer, so it can be saved/replayed")


class ConfigUpdate(BaseModel):
    """Per-motor configurable limits (Robot Configuration, PLAN.md §8)."""
    name: str
    cmd_min: Optional[float] = None
    cmd_max: Optional[float] = None
    home: Optional[float] = None


class ActionResult(BaseModel):
    ok: bool
    message: str = ""
