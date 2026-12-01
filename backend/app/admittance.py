"""Admittance hand-guiding — push the arm, it moves; let go, it holds.

WHAT MAKES THIS POSSIBLE WITHOUT A FORCE SENSOR
-----------------------------------------------
These servos take position goals only, and there is no F/T sensor anywhere on
the arm. The one force-ish quantity available is Present_Load: the SIGNED drive
duty the servo is currently applying. On its own that number is useless for
guiding, because at any pose most of it is the arm holding itself up.

The identification runs (identify.py, backend/identification/) measured exactly
that self-holding part, per joint, as a function of the joint's own position:

    tau_g(q) = A cos(th) + B sin(th)     th = (raw - 2047) * 2pi/4096

So subtract it. What is left of the drive is the servo answering something that
is NOT gravity — and while a position servo sits at a goal, the only thing that
routinely produces that is a hand pushing the link:

    tau_drive  = k_tau * Present_Load          (N*m, measured)
    tau_g      = the identified curve at q     (N*m, predicted)
    tau_ext    = tau_g - tau_drive             (N*m, the HAND's torque)

The sign flip in the last line is the whole physical argument: a position servo
answers a push by driving AGAINST it, so the residual drive points opposite the
hand. `tau_ext` as defined above is positive when the hand pushes the joint
toward increasing raw counts, which is also the direction of increasing
normalized position (drive_mode is 0 on every arm servo). One frame throughout.

FROM TORQUE TO MOTION
---------------------
Second-order admittance per joint, integrated in normalized units:

    M v' + D v = tau_ext          (deadbanded)
    goal += v dt

D sets how fast a given push moves the joint; M sets how abruptly it starts and
stops. Both default to per-joint values derived from that joint's own identified
friction, because the joints differ by an order of magnitude — shoulder_pitch
carries 9 N*m of gravity span against wrist_roll's 0.13, and one global gain
that suits either is violent or dead on the other.

WHY THE DEADBAND IS THE FRICTION TERM
-------------------------------------
The same sweeps that gave tau_g gave the Coulomb friction at each joint, and
that is precisely the size of the lie in tau_drive: below it, a residual is
indistinguishable from the joint's own stiction. Feeding that through the
integrator is what makes an arm drift on its own. So the deadband is not a tuned
number, it is the measured noise floor, and it is applied smoothly
(|tau| - dead, not a hard gate) so the response has no step at the edge.

FOUR THINGS KEEP IT FROM RUNNING AWAY
-------------------------------------
The failure mode of a position-lead scheme is positive feedback: if the sign
were inverted, every push would drive the joint further and pull harder.

  1. LEASH      the goal may never lead the MEASURED position by more than
                `max_lead`. A sign error then costs a bounded excursion instead
                of a full-speed traverse, and v is bled to zero while clamped so
                the integrator cannot wind up behind the leash.
  2. SPEED CAP  |v| <= max_speed, so the arm cannot be commanded faster than a
                person can react.
  3. ABORT      |tau_ext| beyond a multiple of the joint's friction for longer
                than a moment stops the session and holds. Real guiding does not
                need that much force; a runaway produces it immediately.
  4. MONITOR    dry_run computes and publishes everything and commands nothing,
                so the signs can be checked against a real hand on the real arm
                before any motion is enabled. Start here.

WHAT IS NOT MODELLED
--------------------
Only the five joints the identification covers can be guided
(shoulder_pitch, shoulder_roll, elbow_flex, wrist_roll, wrist_pitch);
shoulder_yaw and wrist_yaw have no measured curve, and the URDF's placeholder
masses are not a substitute, so they stay powered and rigid.

Each curve was fitted with the OTHER joints parked at a recorded background
pose (`background_raw`), and only shoulder_pitch carries a cross-joint term (its
elbow dependence). Guiding far from a joint's background pose is therefore
extrapolation: the reported `pose_dev` says how far out the arm currently is,
and a joint past `POSE_DEV_WARN` counts is flagged rather than silently trusted.
"""
from __future__ import annotations

import asyncio
import math
import time
from typing import Optional

from . import kinematics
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

# Deflection that counts as "one deadband worth" of push, in normalized units.
# Only sets the scale between the two channels; `position_gain` tunes the rest.
# 2.0 because the measured hand pushes deflected joints 1.3-4.4 units while the
# servo's own standing error never exceeded 0.49.
DEFLECT_REF = 2.0

# Below these the joint counts as idle, and the auto-tare baselines may adapt.
IDLE_QD = 0.6      # measured joint speed, normalized units/s
IDLE_V = 0.3       # speed this loop is itself commanding

# Over this much speed beyond IDLE_QD the drive channel is faded out entirely
# and the deflection channel has the joint to itself.
TORQUE_FADE = 1.0

ARM_ORDER = kinematics.ARM_MOTORS


def _derive(friction: float) -> tuple[float, float, float]:
    """Per-joint (damping, virtual mass, deadband) from that joint's own
    identified numbers.

    Damping is set so a push of about twice the joint's friction moves it at a
    comfortable walking pace (~6 normalized units/s) — that keeps a heavy joint
    heavy and a light one light without a per-joint number to tune by hand. The
    floor stops a nearly frictionless joint (wrist_roll: 0.117 N*m) from being
    given a gain so high that sensor noise moves it.
    """
    dead = max(0.02, friction)
    damping = max(0.04, dead / 6.0)
    mass = 0.3 * damping          # M/D = 0.3 s: settles in about a third of a second
    return damping, mass, dead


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
        self._v: dict[str, float] = {}
        self._target: dict[str, float] = {}
        self._hot: dict[str, float] = {}      # how long |tau_ext| has been extreme
        self._tau_g: dict[str, float] = {}    # gravity at the live pose (sets the deadband)
        # Per-channel resting baselines, learned while the joint is idle.
        self._bias_tau: dict[str, float] = {}
        self._bias_defl: dict[str, float] = {}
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
    def external_torque(self, motors) -> dict[str, Optional[float]]:
        """Per-arm-joint hand torque (N*m), or None where it is not knowable.

        None is not zero: a joint with no measured gravity curve has no way to
        tell a hand from its own weight, and reporting 0.0 there would invite a
        caller to guide it.
        """
        positions = {m.name: m.position for m in motors if m.unit == "arm"}
        if not positions:
            return {}
        tau_g = kinematics.gravity_torque(positions)
        # Kept for the control loop: the deadband is load dependent, so the tick
        # that turns a residual into motion needs the same tau_g this used.
        self._tau_g = {k: v for k, v in tau_g.items() if v is not None}
        out: dict[str, Optional[float]] = {}
        for m in motors:
            if m.unit != "arm":
                continue
            k = kinematics.torque_scale(m.name)
            g = tau_g.get(m.name)
            out[m.name] = None if (k is None or g is None) \
                else round(g - k * m.current_signed, 4)
        return out

    def _tune(self, joint: str, tau_g: Optional[float] = None) -> dict:
        """Effective gains for one joint: derived defaults x the global scales.

        `tau_g` is the gravity torque at the CURRENT pose. It belongs here
        because the deadband is the joint's friction and friction scales with
        the load the gear train is carrying -- so the band has to breathe with
        the pose. A fixed band was too wide where gravity is light (a real push
        went unanswered) and too narrow where it is heavy (the joint crept on
        its own); both showed up on the arm.
        """
        kinetic = kinematics.joint_friction(joint, tau_g) or 0.0
        # BREAKAWAY, not the swept value. What the sweeps measure is a MOVING
        # joint's friction; a stationary one is held by a larger static friction,
        # and the arm demonstrates it -- pushed by hand into a pose where the
        # model says 2.7 N*m of gravity, it stays there with the servo's drive
        # register reading a flat zero. Nothing is holding it but stiction.
        #
        # That matters because tau_ext is not the hand torque. At equilibrium
        #     tau_drive + tau_grav + tau_hand + tau_fric = 0,   |tau_fric| <= mu
        # so     tau_ext = tau_g - tau_drive = tau_hand + tau_fric
        # and the band that separates a hand from nothing is mu -- the static mu
        # while the joint is parked. Using the swept value there reads the arm's
        # own stiction as a 2 N*m hand, which is exactly what tripped the runaway
        # guard on the first real attempt.
        # With the tare on, the band is the MODEL ERROR, not the friction: the
        # tare has already removed the friction that was holding gravity, and
        # what accumulates over a motion (baseline frozen) is how wrong tau_g is.
        # Measured idle noise after taring is 0.001-0.185 N*m, against
        # friction-sized bands of 0.10-2.16 -- 25x to 1600x oversized, and the
        # ordering was backwards: elbow_flex has the best model of the seven
        # (0.053 N*m held out) and carried the widest band of the seven.
        err = kinematics.model_error(joint)
        if self.cfg.tare and err:
            dead = max(0.02, err * self.cfg.model_band_k)
        else:
            dead = kinetic * self.cfg.static_ratio
        d, m, _ = _derive(kinetic)
        return {
            "damping": d * self.cfg.damping_scale,
            "mass": m * self.cfg.mass_scale,
            "deadband": dead * self.cfg.deadband_scale,
            # An ABSOLUTE margin over the band, not a multiple of it. A multiple
            # ballooned to 11 N*m at a heavy shoulder pose -- toothless exactly
            # where the arm has the most authority. This says "no hand pushes
            # this much harder than the floor", which is what it should say.
            "abort": dead * self.cfg.deadband_scale + self.cfg.abort_margin,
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
        ext = self.external_torque(motors) if motors else {}
        guidable = set(self.guidable())

        joints = []
        for j in ARM_ORDER:
            m = by.get(j)
            k = kinematics.torque_scale(j)
            tune = self._tune(j, tau_g.get(j))
            live = self._live.get(j, {})
            dev = self._pose_dev(positions, j) if j in guidable else None
            joints.append({
                "name": j,
                "model": j in guidable,
                "enabled": j in self._enabled_set(),
                "position": None if m is None else round(m.position, 2),
                "k_tau": k,
                "tau_drive": None if (m is None or k is None)
                             else round(k * m.current_signed, 4),
                "tau_gravity": tau_g.get(j),
                "tau_ext": ext.get(j),
                "deadband": round(tune["deadband"], 4),
                "damping": round(tune["damping"], 4),
                "mass": round(tune["mass"], 4),
                "abort_at": round(tune["abort"], 3),
                "pose_dev": dev,
                "pose_warn": dev is not None and dev > POSE_DEV_WARN,
                "velocity": round(live.get("v", 0.0), 3),
                "deflection": live.get("deflection"),
                "tau_pos": live.get("tau_pos"),
                "tau_tared": live.get("tau_tared"),
                "drive_w": live.get("drive_w"),
                "bias_tau": live.get("bias_tau"),
                "bias_defl": live.get("bias_defl"),
                "goal": live.get("target"),
                "lead": live.get("lead"),
                "leashed": live.get("leashed", False),
                "temperature": None if m is None else m.temperature,
            })

        st = dict(self._state)
        st.update({
            "supported": self.supported(),
            "guidable": sorted(guidable),
            "pose_dev_warn_counts": POSE_DEV_WARN,
            "config": self.cfg.model_dump(),
            "joints": joints,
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
        if self._state.get("active") and set(cfg.exclude) != set(self.cfg.exclude):
            return ActionResult(ok=False, message="stop guiding before changing which joints move")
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

        joints = sorted(self._enabled_set())
        if not joints:
            return ActionResult(ok=False, message="no joint has a measured gravity model to guide with")

        be = self.mgr.backend
        st = be.status()
        if st.estop:
            return ActionResult(ok=False, message="estop engaged")
        if not st.servo_enabled:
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
        if self.mgr.latest is None:
            return ActionResult(ok=False, message="no telemetry yet")

        self._abort = False
        self._abort_reason = None
        self._task = asyncio.create_task(self._run(joints, bool(dry_run), bool(record)))
        return ActionResult(ok=True, message=("monitoring (no motion): " if dry_run
                                              else "guiding: ") + ", ".join(joints))

    def stop(self) -> ActionResult:
        if not (self._task and not self._task.done()):
            return ActionResult(ok=False, message="not guiding")
        self._abort = True
        return ActionResult(ok=True, message="stopping")

    # --- the loop ------------------------------------------------------------
    async def _run(self, joints: list[str], dry_run: bool, record: bool) -> None:
        mgr, be = self.mgr, self.mgr.backend
        self._t0 = time.time()
        self._v = {j: 0.0 for j in joints}
        self._hot = {j: 0.0 for j in joints}
        self._bias_tau, self._bias_defl = {}, {}   # seeded on the first tick
        self._live = {}
        snap = mgr.latest
        by = {m.name: m for m in snap.motors}
        # Seed the goal from where the arm IS, not from the last command: the two
        # differ after any move, and starting from a stale command would snap the
        # joint there the moment guiding begins.
        self._target = {j: by[j].position for j in joints if j in by}

        self._state = {"active": True, "dry_run": dry_run, "recording": record,
                       "joints": joints, "reason": None, "error": None}
        prev_rate = be.get_slew_rate("arm")
        mgr._current_task = "admittance monitor" if dry_run else "admittance guiding"
        mgr.log("info", f"admittance {'monitor' if dry_run else 'guiding'} started: "
                        f"{', '.join(joints)}"
                        + (" (recording)" if record else ""))
        if record:
            mgr.start_recording()

        try:
            if not dry_run:
                # The loop already emits a rate-limited goal, so the software
                # limiter only has to be loose enough not to fight it — but it
                # stays on, as the backstop for a goal this loop gets wrong.
                be.set_slew_rate("arm", max(2.0, self.cfg.max_speed * 2.0))

            period = 1.0 / LOOP_HZ
            t_prev = time.monotonic()
            while not self._abort:
                await asyncio.sleep(period)
                now = time.monotonic()
                dt = min(max(now - t_prev, 1e-3), 0.2)
                t_prev = now

                snap = mgr.latest
                if snap is None:
                    continue
                if snap.status.estop:
                    self._stop_with("estop engaged")
                    break
                if not snap.status.servo_enabled:
                    self._stop_with("servos disabled")
                    break

                by = {m.name: m for m in snap.motors}
                hot = [m.name for m in snap.motors
                       if m.unit == "arm" and m.temperature >= self.cfg.temp_limit]
                if hot:
                    self._stop_with(f"servo over {self.cfg.temp_limit:.0f}C: {', '.join(hot)}")
                    break

                ext = self.external_torque(snap.motors)
                stop_reason = self._step(joints, by, ext, dt, dry_run)
                if stop_reason:
                    self._stop_with(stop_reason)
                    break
        except asyncio.CancelledError:
            self._abort_reason = self._abort_reason or "cancelled"
            raise
        except Exception as e:
            self._abort_reason = f"{type(e).__name__}: {e}"
            self._state["error"] = self._abort_reason
            mgr.log("error", f"admittance: {e}")
        finally:
            be.set_slew_rate("arm", None)
            if not dry_run:
                # Hold where the arm ended up. Leaving the last integrated goal
                # in place would let the residual lead pull the joint a little
                # further after the session is over.
                last = mgr.latest
                if last is not None:
                    for m in last.motors:
                        if m.name in joints:
                            mgr.command_joint(m.name, m.position)
            if record:
                mgr.stop_recording()
            mgr._current_task = None
            self._state.update(active=False, reason=self._abort_reason)
            self._live = {}
            self._v = {j: 0.0 for j in joints}
            mgr.log("info", f"admittance stopped"
                            + (f" — {self._abort_reason}" if self._abort_reason else ""))

    def _step(self, joints, by, ext, dt: float, dry_run: bool) -> Optional[str]:
        """One control tick. Returns a reason string to abort the session, or None."""
        for j in joints:
            m = by.get(j)
            tau = ext.get(j)
            if m is None or tau is None:
                # A joint that has dropped off the bus reports nothing; freeze it
                # rather than integrate the last value forward.
                self._v[j] = 0.0
                continue
            tune = self._tune(j, self._tau_g.get(j))
            defl = m.position - m.goal

            # AUTO-TARE. Both channels have a large, pose-dependent resting
            # value that is not a hand:
            #
            #   drive       at rest the servo spends nothing, so tau_ext = tau_g
            #               exactly -- the friction holding gravity, measured at
            #               -2.72 N*m with tau_drive reading a flat 0.000. A
            #               perfect gravity model does not shrink this by one
            #               newton-metre; it only makes it the right number.
            #   deflection  the servo sags under load. shoulder_yaw carries every
            #               distal link, sags past the deadband, and the channel
            #               read that as a push and walked the arm down.
            #
            # So learn each resting value and subtract it. The band then only has
            # to cover the CHANGE a hand makes, which is what lets it be narrow.
            #
            # Frozen while the joint moves: a baseline that kept adapting would
            # absorb a sustained push within a couple of time constants and the
            # guiding would die under the operator's hand.
            if j not in self._bias_tau:
                self._bias_tau[j], self._bias_defl[j] = tau, defl   # seed, do not ramp
            idle = abs(m.velocity) < IDLE_QD and abs(self._v[j]) < IDLE_V
            if self.cfg.tare and idle:
                w = min(1.0, dt / max(0.05, self.cfg.tare_tau_s))
                self._bias_tau[j] += (tau - self._bias_tau[j]) * w
                self._bias_defl[j] += (defl - self._bias_defl[j]) * w
            if self.cfg.tare:
                tau = tau - self._bias_tau[j]
                defl = defl - self._bias_defl[j]

            # How much the drive channel is still trusted. See CHANNEL 1 below:
            # its baseline goes stale the instant the pose starts changing, so it
            # fades out as the joint picks up speed. The abort guard is scaled by
            # the same weight -- a residual the loop is no longer acting on must
            # not be able to stop the session either.
            speed = max(abs(m.velocity), abs(self._v[j]))
            drive_w = 1.0 - min(1.0, max(0.0, (speed - IDLE_QD) / max(1e-6, TORQUE_FADE)))

            # Runaway guard. A brief spike is a knock, not a runaway, so it has
            # to persist — but the threshold is well above anything guiding
            # produces, so persisting means something is wrong.
            if abs(tau) * drive_w > tune["abort"]:
                self._hot[j] += dt
                if self._hot[j] > self.cfg.abort_hold_s:
                    return (f"{j} external torque {tau:+.2f} N*m over "
                            f"{tune['abort']:.2f} for {self.cfg.abort_hold_s:.1f}s")
            else:
                self._hot[j] = 0.0

            # CHANNEL 1 -- drive, and ONLY while the joint is essentially still.
            #
            # Its tare baseline is frozen during motion (it has to be, or a
            # sustained push would be absorbed into it), and a frozen baseline
            # goes stale the moment the pose changes:
            #
            #   tau_tared = [tau_g(now) - tau_g(at tare)] - tau_drive
            #
            # The bracket is a pose difference, worth whole newton-metres on a
            # joint like shoulder_yaw. It grows as the joint travels, and it
            # drives the joint further -- positive feedback with no bound but the
            # leash. On the arm it walked shoulder_yaw down and cooked it to the
            # 50 C cutout.
            #
            # The deflection channel has no such path: the target chases the
            # deflection, so following shrinks the very signal that caused it,
            # and a stale sag baseline is wrong by at most the sag itself (half a
            # unit, measured). So hand over to it as soon as anything moves.
            eff = math.copysign(max(0.0, abs(tau) - tune["deadband"]), tau) * drive_w

            # CHANNEL 2 -- deflection. The drive channel has a blind spot, and it
            # is the common case: at rest the friction is already spending itself
            # holding gravity, so the joint comes loose as soon as the hand adds
            # |tau_g| - mu in the direction gravity pulls -- 0.24 N*m on
            # shoulder_yaw -- and once it is moving the friction flips sign and
            # tau_ext lands back INSIDE the band. Pushing then makes the reading
            # smaller, not bigger, and the joint moves 2.4 units with nothing
            # detected. Measured, not hypothesised.
            #
            # Where the drive says nothing, position says plenty: the servo holds
            # a goal, so a joint displaced from it was displaced by something, and
            # the servo's own restoring drive is too weak to be that something
            # (4.4 units of deflection bought 0.37 N*m). Standing error at rest
            # never passed 0.49 units against hand pushes of 1.3-4.4, so the two
            # separate cleanly.
            #
            # Scaled per joint so one DEFLECT_REF of deflection is worth one
            # deadband of torque -- a heavy joint needs a heavier push either way.
            # Self-limiting: the target chases the deflection, so it shrinks as the
            # target catches up, and stops when the hand does.
            defl_db = math.copysign(max(0.0, abs(defl) - self.cfg.deflect_deadband), defl)
            tau_pos = defl_db * (tune["deadband"] / DEFLECT_REF) * self.cfg.position_gain
            eff += tau_pos
            v = self._v[j] + dt * (eff * self.cfg.direction - tune["damping"] * self._v[j]) / max(1e-4, tune["mass"])
            v = max(-self.cfg.max_speed, min(self.cfg.max_speed, v))

            spec = self.mgr.spec(j)
            lo = spec.cmd_min + EDGE_MARGIN
            hi = spec.cmd_max - EDGE_MARGIN
            target = self._target.get(j, m.position) + v * dt

            # LEASH: the goal may not run away from where the arm actually is.
            leashed = False
            lead_lo, lead_hi = m.position - self.cfg.max_lead, m.position + self.cfg.max_lead
            if target < lead_lo or target > lead_hi:
                target = max(lead_lo, min(lead_hi, target))
                leashed = True
            if target < lo or target > hi:
                target = max(lo, min(hi, target))
                leashed = True
            if leashed:
                # Bleed the integrator while it is held back, or it winds up and
                # the joint lurches the moment the clamp releases.
                v *= 0.5

            self._v[j] = v
            self._target[j] = target
            self._live[j] = {"v": v, "target": round(target, 2),
                             "lead": round(target - m.position, 2), "leashed": leashed,
                             "deflection": round(defl, 2), "tau_pos": round(tau_pos, 3),
                             "tau_tared": round(tau, 3), "drive_w": round(drive_w, 2),
                             "bias_tau": round(self._bias_tau.get(j, 0.0), 3),
                             "bias_defl": round(self._bias_defl.get(j, 0.0), 2),
                             "tau_drive_eff": round(eff - tau_pos, 3)}
            if not dry_run:
                self.mgr.command_joint(j, target)
        return None

    def _stop_with(self, reason: str) -> None:
        self._abort_reason = reason
        self.mgr.log("warn", f"admittance: {reason}")
