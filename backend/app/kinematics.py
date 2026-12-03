"""Forward kinematics + per-joint gravity torque for the HopeJR arm.

This is the Python port of the gravity-torque math that used to live only in the
3D viewer (frontend/src/RobotViewer.jsx). Moving it here makes gravity
compensation independent of the browser: the telemetry loop computes, for each
arm joint, the gravity load torque

    tau_g(joint) = sum over downstream links of  (r x m*g) . axis

where r = (link CoM in world) - (joint origin in world), evaluated at the live
pose. Later this feeds admittance-based (gravity-compensated) hand-guiding.

Geometry (joint origins/axes/limits, parent/child tree) is parsed once from the
URDF. Link masses + CoM come from links.get_links() so live UI edits apply.

NOTE: the URDF world is Z-up, so gravity is (0, 0, -9.81) in the root frame.
(The frontend used Y-up because urdf-loader rotates the scene; do not copy its
Y-up gravity vector here.)
"""
from __future__ import annotations

import json
import math
import os
import xml.etree.ElementTree as ET

import numpy as np

from . import links as linklib
from .hardware import MOTOR_BY_NAME

_URDF = os.path.normpath(os.path.join(
    os.path.dirname(__file__), "..", "..", "ros2_ws", "src",
    "hopejr_right_arm_description", "urdf", "hopejr_right_arm.urdf"))

# Arm motors (telemetry names) in kinematic order. "wrist_pitch" maps to the
# URDF joint "hand_wrist_pitch" (see _joint_for).
ARM_MOTORS = ["shoulder_pitch", "shoulder_yaw", "shoulder_roll", "elbow_flex",
              "wrist_roll", "wrist_yaw", "wrist_pitch"]

# Mounting correction: URDF joint zero/axis vs the physical robot. MUST match the
# frontend viewer (RobotViewer.jsx BASE_OFFSET_DEG / BASE_INVERT) so the pose the
# backend reconstructs equals the real arm's pose. Keep the two in sync.
BASE_OFFSET_DEG = {"shoulder_pitch": 0.0}
# elbow_flex is here because the URDF turns it the wrong way round. Measured
# against the encoder reference the joint was set up to (raw 2047 = 90 deg
# between upper arm and forearm, 4096 counts/rev), the real elbow runs at
# +0.659 deg per normalized unit -- folding as the value rises -- while the
# unpatched URDF gave -0.502, straightening. Normalized -88 is a nearly
# straight arm (13 deg), not the folded one the URDF reported.
#
# This only fixes the DIRECTION. The magnitudes still differ, because the URDF
# joint range (136.7 deg) and the servo's calibrated span (131.8 deg) are not
# the same number; that residual is small and has not been corrected here.
BASE_INVERT = {"shoulder_pitch", "shoulder_yaw", "shoulder_roll", "elbow_flex"}

G = np.array([0.0, 0.0, -9.81])   # world gravity, Z-up root frame

# Arm servo encoder resolution. The normalized -100..100 span maps onto the
# servo's calibrated [Min,Max]_Position_Limit window, so the ANGLE that span
# covers is (max-min)/COUNTS_PER_REV of a turn -- a number the URDF does not
# know. Measured, the two disagree: the elbow's calibrated window is 131.8 deg
# while its URDF limits span 136.7, and other joints are further off. Feeding
# the URDF span into motor_to_angle stretches every pose.
COUNTS_PER_REV = 4096


def _rpy_to_R(rpy) -> np.ndarray:
    """URDF fixed-axis roll-pitch-yaw -> R = Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    r, p, y = rpy
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def _axis_R(axis: np.ndarray, q: float) -> np.ndarray:
    """Rodrigues rotation of angle q about a unit axis."""
    n = np.linalg.norm(axis)
    if n < 1e-12:
        return np.eye(3)
    x, y, z = axis / n
    c, s, C = math.cos(q), math.sin(q), 1 - math.cos(q)
    return np.array([
        [c + x * x * C,     x * y * C - z * s, x * z * C + y * s],
        [y * x * C + z * s, c + y * y * C,     y * z * C - x * s],
        [z * x * C - y * s, z * y * C + x * s, c + z * z * C],
    ])


def _T(R: np.ndarray, t: np.ndarray) -> np.ndarray:
    M = np.eye(4)
    M[:3, :3] = R
    M[:3, 3] = t
    return M


class _Joint:
    __slots__ = ("name", "parent", "child", "origin", "axis", "type", "lower", "upper")

    def __init__(self, el: ET.Element):
        self.name = el.get("name")
        self.type = el.get("type")
        self.parent = el.find("parent").get("link")
        self.child = el.find("child").get("link")
        o = el.find("origin")
        xyz = [float(v) for v in (o.get("xyz", "0 0 0").split())] if o is not None else [0, 0, 0]
        rpy = [float(v) for v in (o.get("rpy", "0 0 0").split())] if o is not None else [0, 0, 0]
        self.origin = _T(_rpy_to_R(rpy), np.array(xyz))
        a = el.find("axis")
        self.axis = np.array([float(v) for v in a.get("xyz").split()]) if a is not None else np.array([1.0, 0, 0])
        lim = el.find("limit")
        self.lower = float(lim.get("lower")) if lim is not None and lim.get("lower") else None
        self.upper = float(lim.get("upper")) if lim is not None and lim.get("upper") else None


class ArmKinematics:
    def __init__(self) -> None:
        root = ET.parse(_URDF).getroot()
        self.joints: dict[str, _Joint] = {}
        self.children: dict[str, list[_Joint]] = {}   # parent link -> joints
        child_links = set()
        for el in root.findall("joint"):
            j = _Joint(el)
            self.joints[j.name] = j
            self.children.setdefault(j.parent, []).append(j)
            child_links.add(j.child)
        # root link = the one that is never a child
        all_links = {el.get("name") for el in root.findall("link")}
        roots = list(all_links - child_links)
        self.root = roots[0] if roots else "base_footprint"
        # precompute the set of descendant links for each arm joint's subtree
        self._subtree: dict[str, list[str]] = {}
        for m in ARM_MOTORS:
            jn = self._joint_for(m)
            self._subtree[m] = self._descendant_links(self.joints[jn].child) if jn else []

    def _joint_for(self, motor: str) -> str | None:
        if motor in self.joints:
            return motor
        alt = "hand_" + motor
        return alt if alt in self.joints else None

    def _descendant_links(self, link: str) -> list[str]:
        out, stack = [], [link]
        while stack:
            lk = stack.pop()
            out.append(lk)
            for j in self.children.get(lk, []):
                stack.append(j.child)
        return out

    def set_calibration(self, cal: dict) -> None:
        """Adopt the servos' own encoder windows as the angular scale.

        `cal` is {motor: {range_min, range_max, ...}} as the backend reports it.
        Without this the normalized span is stretched onto the URDF's joint
        limits, which are not the same angle -- see COUNTS_PER_REV. Joints not
        present, or with a degenerate window, keep the URDF behaviour.
        """
        spans: dict[str, float] = {}
        for m in ARM_MOTORS:
            c = cal.get(m) or {}
            lo, hi = c.get("range_min"), c.get("range_max")
            if lo is None or hi is None or hi <= lo:
                continue
            direction = -1.0 if c.get("drive_mode") else 1.0
            spans[m] = direction * (hi - lo) / COUNTS_PER_REV * 2.0 * math.pi
        self._span_rad = spans

    def motor_to_angle(self, motor: str, pos_norm: float) -> float | None:
        """Normalized motor position (-100..100) -> URDF joint angle (rad),
        mirroring the frontend mapping (invert, scaled, +base offset).

        The scale comes from the servo's encoder window when set_calibration has
        supplied one, and from the URDF joint limits otherwise. The URDF limits
        still fix WHERE the span sits; only its width is corrected.
        """
        jn = self._joint_for(motor)
        if jn is None:
            return None
        j = self.joints[jn]
        if j.lower is None or j.upper is None or j.upper <= j.lower:
            return None
        p = -pos_norm if motor in BASE_INVERT else pos_norm
        p = max(-100.0, min(100.0, p))
        span = getattr(self, "_span_rad", {}).get(motor)
        if span is None:
            a = j.lower + ((p + 100.0) / 200.0) * (j.upper - j.lower)
        else:
            a = 0.5 * (j.lower + j.upper) + (p / 100.0) * (span / 2.0)
        return a + math.radians(BASE_OFFSET_DEG.get(motor, 0.0))

    def _fk(self, angles: dict[str, float]):
        """Return (link_world[4x4], joint_world) for the current pose.
        joint_world[name] = (origin_xyz(3), axis_unit(3)) in the root frame."""
        world = {self.root: np.eye(4)}
        joint_world: dict[str, tuple] = {}
        stack = [self.root]
        while stack:
            parent = stack.pop()
            Tp = world[parent]
            for j in self.children.get(parent, []):
                Tj = Tp @ j.origin                      # joint frame (before its rotation)
                q = angles.get(j.name, 0.0) if j.type in ("revolute", "continuous") else 0.0
                world[j.child] = Tj @ _T(_axis_R(j.axis, q), np.zeros(3))
                origin = Tj[:3, 3]
                axis_w = Tj[:3, :3] @ j.axis
                nrm = np.linalg.norm(axis_w)
                joint_world[j.name] = (origin, axis_w / nrm if nrm > 1e-12 else axis_w)
                stack.append(j.child)
        return world, joint_world

    def gravity_torque(self, positions: dict[str, float], links: dict) -> dict[str, float]:
        """Per-arm-motor gravity load torque (N*m) at the pose given by the
        normalized motor `positions`. `links` = {link: {mass, com}}."""
        angles = {}
        for m in ARM_MOTORS:
            if m in positions and positions[m] is not None:
                jn = self._joint_for(m)
                a = self.motor_to_angle(m, positions[m])
                if jn is not None and a is not None:
                    angles[jn] = a
        world, joint_world = self._fk(angles)

        out: dict[str, float] = {}
        for m in ARM_MOTORS:
            jw = joint_world.get(self._joint_for(m) or "")
            if jw is None:
                continue
            origin, axis = jw
            tau = 0.0
            for lk in self._subtree.get(m, []):
                meta = links.get(lk)
                if not meta:
                    continue
                mass = float(meta.get("mass", 0.0) or 0.0)
                if mass <= 0.0 or lk not in world:
                    continue
                com_local = np.array((meta.get("com") or [0, 0, 0])[:3] + [0, 0, 0])[:3]
                com_world = (world[lk] @ np.array([*com_local, 1.0]))[:3]
                r = com_world - origin
                tau += float(np.dot(np.cross(r, mass * G), axis))
            out[m] = round(tau, 4)
        return out


_KIN: ArmKinematics | None = None


# --- measured gravity model ---------------------------------------------------
# Identified from bidirectional sweeps (backend/identification/). Preferred over
# the URDF path below because the URDF's inertial block is placeholders: four of
# its links carry a flat 3.0 kg and their CoM directions are wrong too, which is
# why fitting real masses to them returns negative values. What the measurement
# gives instead is, per joint, the gravity torque as a function of that joint's
# own position -- exactly the quantity gravity compensation needs.
#
# LIMIT: each curve was measured with the other joints parked. shoulder_pitch
# also carries an elbow-dependence term, validated against a held-out elbow pose
# (3.0% against a 2.9% self-fit floor). No other cross-joint dependence has been
# measured, so a joint that moves far from its recorded background pose is
# extrapolation. The recorded background is kept alongside each entry.
_MODEL_FILE = os.environ.get(
    "HOPEJR_GRAVITY_MODEL",
    os.path.join(os.path.dirname(os.path.dirname(__file__)),
                 "identification", "gravity_model.json"))
_MODEL: dict | None = None


_MODEL_META: dict | None = None


def _load_model() -> None:
    global _MODEL, _MODEL_META
    try:
        with open(_MODEL_FILE) as f:
            doc = json.load(f)
        _MODEL = doc.get("joints", {}) or {}
        _MODEL_META = {k: v for k, v in doc.items() if k.startswith("_")}
    except Exception:
        _MODEL, _MODEL_META = {}, {}


def get_gravity_model() -> dict:
    """{joint: coefficients} from the identification run, or {} if absent."""
    if _MODEL is None:
        _load_model()
    return _MODEL


def get_gravity_meta() -> dict:
    """The model's own constants (_ref_raw, _counts_per_rev, k_tau, ...)."""
    if _MODEL_META is None:
        _load_model()
    return _MODEL_META or {}


_GRAVITY_CAL: dict[str, dict] = {}


def set_gravity_calibration(cal: dict) -> None:
    """Live servo ranges, so a normalized position can be put back into raw
    encoder counts -- the coordinate the model is anchored in."""
    global _GRAVITY_CAL
    _GRAVITY_CAL = cal or {}


def _to_raw(motor: str, q: float) -> float | None:
    """Normalized -100..100 -> raw encoder count, under the LIVE calibration.

    This is what makes the model survive a re-calibration. The coefficients are
    stored against raw counts, and raw is a physical fact about where the joint
    is; normalized is a percentage of a window whose ends the user can move. Go
    through raw and a re-calibrated window maps the same pose to the same angle
    and so the same torque, with nothing to re-identify.
    """
    c = _GRAVITY_CAL.get(motor) or {}
    if not c:
        # No live calibration (mock backend, offline analysis). Fall back to the
        # window the coefficients were fitted under, which the model carries --
        # exact for anything running the same nominal ranges, and better than
        # reporting nothing at all.
        c = (get_gravity_meta().get("_fitted_calibration") or {}).get(motor) or {}
    lo, hi = c.get("range_min"), c.get("range_max")
    if lo is None or hi is None or hi <= lo:
        return None
    direction = -1.0 if c.get("drive_mode") else 1.0
    return lo + (max(-100.0, min(100.0, direction * q)) + 100.0) / 200.0 * (hi - lo)


def to_raw(motor: str, q: float) -> float | None:
    """Public form of the normalized -> raw conversion the model is anchored in.

    Anything that wants to compare a live pose against the model's recorded
    background pose needs the same coordinate the coefficients were fitted in,
    and that is raw encoder counts, not the normalized percentage.
    """
    return _to_raw(motor, q)


def torque_scale(motor: str) -> float | None:
    """counts -> N*m for one motor's SIGNED load reading (`MotorState.current_signed`).

    This is the k_tau the identification run measured from a known-mass
    differential, so it is per servo MODEL, not per joint. None when no scale was
    measured for that model -- in which case the load register is a bare duty
    number and must not be presented as a torque.
    """
    meta = get_gravity_meta()
    table = meta.get("_k_tau_N_m_per_count") or {}
    model = (meta.get("_motor_model") or {}).get(motor)
    if model is None:
        spec = MOTOR_BY_NAME.get(motor)
        model = spec.model if spec is not None else None
    v = table.get(model)
    return float(v) if v else None


def measured_gravity_torque(positions: dict[str, float]) -> dict[str, float]:
    """Per-joint gravity torque (N*m) from the measured model. Only joints the
    model covers AND whose raw position is resolvable appear; the caller falls
    back for the rest."""
    model = get_gravity_model()
    if not model:
        return {}
    ref = float(get_gravity_meta().get("_ref_raw", 2047.0))
    cpr = float(get_gravity_meta().get("_counts_per_rev", 4096.0))
    out: dict[str, float] = {}
    for motor, e in model.items():
        q = positions.get(motor)
        if q is None:
            continue
        raw = _to_raw(motor, q)
        if raw is None:
            continue
        a, b = e["A"], e["B"]
        dep = e.get("elbow_dependence")
        if dep is not None:
            raw_e = _to_raw("elbow_flex", positions.get("elbow_flex", 0.0)) \
                if "elbow_flex" in positions else None
            if raw_e is not None:
                a = dep["A0"] + dep["dA_draw"] * (raw_e - ref)
                b = dep["B0"] + dep["dB_draw"] * (raw_e - ref)
        th = (raw - ref) * 2.0 * math.pi / cpr
        out[motor] = round(a * math.cos(th) + b * math.sin(th), 4)
    return out


# --- physical link model ------------------------------------------------------
# Fitted by identification/fit_links.py over every sweep run at once. Preferred
# over the per-joint curves above, because gravity torque is LINEAR in the link
# parameters and one parameter vector therefore explains every joint at every
# pose:
#
#     tau_j = SUM_i  M_i (t_i - o_j).(g x a_j)  +  H_i . R_i^T (g x a_j)
#
# The per-joint curves cannot do that. Each was fitted with the rest of the arm
# parked at one background pose and is a function of its own joint's angle only,
# so it has nowhere to put the fact that turning wrist_roll reorients
# wrist_pitch's axis relative to gravity. Leave-one-run-out over the recorded
# sweeps: 0.21 N*m rms for this model against 0.38 for the curves, and 0.18 vs
# 0.44 on shoulder_pitch, the joint carrying the largest torques.
#
# It also covers shoulder_yaw and wrist_yaw, which have no curve at all -- an
# absurd gap for shoulder_yaw, which carries every link distal to it (a 2.3 N*m
# span in the data).
#
# NOTE the masses in the file are NOT measurements. Gravity sees only 14 of the
# 28 parameters, two per joint, and the deficiency is structural rather than a
# shortage of data: the other 14 directions produce no torque at any pose. So
# tau_g is fully determined everywhere while the individual masses are not
# determined at all, and the stored ones are one arbitrary point in that null
# space. Predictions do not depend on which point.
_FIT_FILE = os.environ.get(
    "HOPEJR_LINK_FIT",
    os.path.join(os.path.dirname(os.path.dirname(__file__)),
                 "identification", "link_fit.json"))
_FIT: dict | None = None


def get_link_fit() -> dict:
    """The fitted link parameters, or {} if the file is absent."""
    global _FIT
    if _FIT is None:
        try:
            with open(_FIT_FILE) as f:
                _FIT = json.load(f)
        except Exception:
            _FIT = {}
    return _FIT


def joint_friction(motor: str, tau_g: float | None = None) -> float | None:
    """Coulomb friction at one joint, N*m -- the floor below which a torque
    reading cannot be told from the joint's own stiction.

    It is NOT a constant. Friction in a geared servo rides on the normal forces
    in the gear train, and those scale with the torque being transmitted, so the
    same joint measures 0.48 N*m swept near its gravity zero crossing and 1.26
    across its full arc. Pass the gravity torque at the pose in question and get
    `a + b |tau_g|` for the joints whose sweeps had the leverage to fit it;
    without it (or for the others) this falls back to the constant median, which
    is too big at a light pose and too small at a heavy one.
    """
    fit = get_link_fit()
    if tau_g is not None:
        e = (fit.get("friction_model") or {}).get(motor)
        if e and e.get("used"):
            return max(0.0, float(e["a"]) + float(e["b"]) * abs(float(tau_g)))
    v = (fit.get("friction_N_m") or {}).get(motor)
    if v is None:
        v = (get_gravity_model().get(motor) or {}).get("friction_N_m")
    return float(v) if v else None


def model_error(motor: str) -> float | None:
    """Leave-one-run-out rms of this joint's gravity prediction, N*m.

    The honest size of "how wrong tau_g can be here". It is what an admittance
    deadband should be built from once the resting value is tared away: the tare
    removes the friction that was holding gravity, the baseline is frozen while
    the joint moves, and what accumulates into the residual over a motion is the
    model's own error. Sizing the band from friction instead inverted the
    ordering -- elbow_flex has the best model of the seven and was given the
    widest band, which is why it was the joint that could not be guided.
    """
    v = (get_link_fit().get("model_error_N_m") or {}).get(motor)
    return float(v) if v else None


def _bodies(kin: ArmKinematics):
    """(root link per rigid body, body indices each arm joint carries).

    One body per arm joint, not per URDF link: the 50-link hand never articulates
    during an arm sweep, so its links are rigidly fixed to one another and their
    parameters are exactly degenerate. Lumping is exact -- summing m t + R h over
    links at fixed relative pose gives M t_r + R_r H in the body root frame, the
    same form as a single link.
    """
    cached = getattr(kin, "_body_cache", None)
    if cached is not None:
        return cached
    roots = []
    for m in ARM_MOTORS:
        jn = kin._joint_for(m)
        roots.append(kin.joints[jn].child if jn else None)
    carried = [[i for i, r in enumerate(roots)
                if r is not None and r in kin._subtree.get(m, [])]
               for m in ARM_MOTORS]
    kin._body_cache = (roots, carried)
    return roots, carried


def physical_gravity_torque(positions: dict[str, float]) -> dict[str, float]:
    """Per-joint gravity torque (N*m) from the fitted link parameters, for every
    arm joint the URDF can place. {} when no fit file is present."""
    fit = get_link_fit()
    links = fit.get("links") or {}
    kin = get_kinematics()
    if not links or kin is None:
        return {}
    roots, carried = _bodies(kin)
    try:
        phi = np.concatenate([
            [links[r]["mass"], *links[r]["first_moment"]] if r in links else [0.0] * 4
            for r in roots])
    except (KeyError, TypeError, ValueError):
        return {}

    angles = {}
    for m in ARM_MOTORS:
        q = positions.get(m)
        jn = kin._joint_for(m)
        if q is None or jn is None:
            continue
        a = kin.motor_to_angle(m, q)
        if a is not None:
            angles[jn] = a
    world, jw = kin._fk(angles)

    out: dict[str, float] = {}
    for idx, m in enumerate(ARM_MOTORS):
        jn = kin._joint_for(m)
        if jn is None or jn not in jw:
            continue
        origin, axis = jw[jn]
        gxa = np.cross(G, axis)          # the only place gravity enters
        tau = 0.0
        for i in carried[idx]:
            T = world.get(roots[i])
            if T is None:
                continue
            tau += float(np.dot(T[:3, 3] - origin, gxa)) * phi[4 * i]
            tau += float(np.dot(T[:3, :3].T @ gxa, phi[4 * i + 1:4 * i + 4]))
        out[m] = round(tau, 4)
    return out


def get_kinematics() -> ArmKinematics | None:
    global _KIN
    if _KIN is None:
        try:
            _KIN = ArmKinematics()
        except Exception:
            return None
    return _KIN


def gravity_torque(positions: dict[str, float]) -> dict[str, float | None]:
    """Per-joint gravity torque in N*m, or None where it is not known.

    Once a measured model exists, a joint the model does NOT cover reports None
    rather than the URDF's answer. The URDF's inertial block is placeholders --
    four links at a flat 3.0 kg with CoM directions that fitting rejects as
    negative mass -- so its number for an unmeasured joint was not a rough
    estimate, it was wrong by an order of magnitude: shoulder_yaw read 17 N*m at
    rest, larger than the entire measured span of the joint that carries the
    whole arm. A caller cannot tell a bad number from a good one, but it can
    handle None.

    With no model file at all (a fresh checkout), the URDF path is still used
    for everything, so nothing that relied on it silently goes blank.
    """
    physical = physical_gravity_torque(positions)
    if physical:
        # One fit, every joint, cross-coupling carried by the kinematics. Nothing
        # is left None: a joint the per-joint curves never covered still gets a
        # real number here, because the same link parameters determine it.
        return dict(physical)

    measured = measured_gravity_torque(positions)
    kin = get_kinematics()
    urdf = kin.gravity_torque(positions, linklib.get_links()) if kin else {}
    if not measured:
        return dict(urdf)
    out: dict[str, float | None] = {m: None for m in ARM_MOTORS}
    out.update({k: v for k, v in urdf.items() if k not in out})
    out.update(measured)
    return out
