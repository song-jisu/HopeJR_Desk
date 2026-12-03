"""Exercise contact, release and bounded return without powering servos."""
import asyncio
from types import SimpleNamespace
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import time
import unittest
from unittest.mock import patch

from backend.app.admittance import ARM_ORDER, AdmittanceRunner, JointState, _angular_scale
from backend.app.admittance_baseline import PoseSample, UnloadedBaselines, make_pose
from backend.app.backends.serial_bus import SerialBackend
from backend.app.models import AdmittanceConfig, ArmLoadPose, MotorState

JOINT = "elbow_flex"
GAINS = {"kinetic": 0.15, "mass": 0.06, "damping": 0.2, "stiffness": 0.15,
         "deadband": 0.10, "abort": 3.0}


class Trial:
    def __init__(self, reference=12., drive_mode=0):
        self.commands = []
        self.spec = SimpleNamespace(cmd_min=-70., cmd_max=70.)
        mgr = SimpleNamespace(spec=lambda _: self.spec,
                              command_joint=lambda _, target: self.commands.append(target))
        self.runner = AdmittanceRunner(mgr)
        self.runner._tune = lambda *_: GAINS
        scale = _angular_scale({"range_min": 1000, "range_max": 3000, "drive_mode": drive_mode})
        self.axis = self.runner._axes[JOINT] = JointState(reference, scale)
        self.position = self.goal = reference
        self.velocity = self.time = 0.
        self.raw_load_time = 0.
        self.offset = 0.4
        self.static_friction = .15
        self.gravity = .8
        self.load_scale = .01

    def motor(self):
        return MotorState(name=JOINT, servo_id=4, unit="arm", position=self.position,
                          command=self.goal, velocity=self.velocity, current=0., temperature=28.,
                          voltage=12., goal=self.goal, position_sample_ts=self.time,
                          load_sample_ts=self.raw_load_time)

    def sample(self, force=0., dt=.04, new=True, command=True):
        self.time += dt
        if new:
            self.raw_load_time = self.time
        raw_speed = self.velocity * self.axis.rad_per_unit
        friction = math.copysign(GAINS["kinetic"], raw_speed) if raw_speed else 0.
        moving = min(1., abs(self.velocity) / .6)
        moving_center = self.offset - self.static_friction
        baseline = (1. - moving) * self.offset + moving * (moving_center + friction)
        # A push toward larger raw counts reduces the required positive drive,
        # raising the reading from the inverted servo-load register.
        unloaded_drive = self.gravity - baseline
        motor = self.motor()
        motor.current_signed = (unloaded_drive + force) / self.load_scale
        gravity = {JOINT: self.gravity}
        with patch("backend.app.kinematics.torque_scale", return_value=self.load_scale):
            residuals = self.runner._load_residual([motor], gravity)
        reason = self.runner._step([JOINT], {JOINT: motor}, residuals, dt, not command, gravity)
        if self.commands and reason is None:
            self.goal = self.commands[-1]
        previous = self.position
        self.position += (self.goal - self.position) * (1. - math.exp(-dt / .15))
        self.velocity = (self.position - previous) / dt
        return reason

    def run(self, count, force=0., command=True):
        for i in range(count):
            reason = self.sample(force, dt=(.017, .06, .035)[i % 3], command=command)
            if reason:
                raise AssertionError(reason)

    def tare_sample(self, position, velocity=0., torque=None, goal=None, fresh=True, gravity=1.):
        self.time += .06
        if fresh:
            self.raw_load_time = self.time
        motor = self.motor()
        motor.position = position
        motor.velocity = velocity
        if goal is not None:
            motor.goal = goal
        torque = self.offset if torque is None else torque
        return self.runner._step([JOINT], {JOINT: motor}, {JOINT: torque}, .06, True, {JOINT: gravity})


class AdmittanceTest(unittest.TestCase):
    def test_serial_feedback_keeps_paired_pose_after_next_position_read(self):
        backend = SerialBackend()
        backend._arm = SimpleNamespace(read_all=lambda *_args, **_kwargs: {j: -8 for j in ARM_ORDER})
        backend._update_positions(dict.fromkeys(ARM_ORDER, 12.), 1.)
        with patch("backend.app.backends.serial_bus.time.time", return_value=1.01):
            backend._read_arm_load(1.)
        backend._update_positions(dict.fromkeys(ARM_ORDER, 14.), 1.05)
        motor = next(m for m in backend.read_motors() if m.name == JOINT)
        self.assertEqual(motor.position, 14.)
        self.assertEqual(motor.arm_load_pose.position, 12.)
        self.assertEqual(motor.arm_load_pose.timestamp, 1.)
        self.assertEqual(motor.load_sample_ts, 1.01)
        self.assertEqual(motor.current_signed, -8.)

    def test_gravity_uses_encoder_pose_captured_with_load(self):
        trial = Trial()
        current = {
            name: trial.motor().model_copy(update={
                "name": name, "position": 25., "position_sample_ts": 1.10,
                "load_sample_ts": 1.01,
                "arm_load_pose": ArmLoadPose(timestamp=1.0, position=12., velocity=0., goal=12.),
            })
            for name in ARM_ORDER
        }
        with patch("backend.app.admittance.kinematics.gravity_torque") as gravity:
            gravity.side_effect = lambda q: {name: value / 10 for name, value in q.items()}
            observed, torques = trial.runner._load_frame(current, {}, True)
            self.assertEqual(current[JOINT].position, 25.)
            self.assertEqual(observed[JOINT].position, 12.)
            self.assertEqual(torques[JOINT], 1.2)
            self.assertEqual(observed[JOINT].position_sample_ts, 1.0)
            current[JOINT].load_sample_ts = 0.9
            self.assertIsNone(trial.runner._load_frame(current, {}, True))

    def test_motion_correction_is_reported_separately_on_the_same_load_sample(self):
        trial = Trial()
        torque = .7
        for _ in range(12):
            trial.tare_sample(12., torque=torque)
        trial.tare_sample(11.25, velocity=-1., torque=.5)
        sample = trial.runner._live[JOINT]["torque_sample"]
        self.assertAlmostEqual(sample["stationary_residual"], .2)
        self.assertAlmostEqual(sample["moving_residual_center"], .4)
        self.assertAlmostEqual(sample["motion_correction"], .2)
        self.assertAlmostEqual(sample["corrected_residual"], 0.)
        self.assertEqual(sample["position"], 11.25)
        self.assertEqual(sample["load_timestamp"], trial.raw_load_time)

    def test_saved_pose_baseline_subtracts_gravity_residual_without_hiding_a_push(self):
        trial = Trial()
        runner = trial.runner
        runner._tune = lambda *_: dict(GAINS)
        scales = {JOINT: trial.axis.rad_per_unit}
        cal = {JOINT: {"range_min": 1000, "range_max": 3000, "drive_mode": 0}}
        with TemporaryDirectory() as directory:
            path = Path(directory) / "baseline.json"
            measurements = UnloadedBaselines(path)
            for position, center in ((12., .4), (32., 1.1)):
                samples = [PoseSample(i * .1, {JOINT: position}, {JOINT: position}, {JOINT: center})
                           for i in range(17)]
                pose, reason = make_pose(samples, cal, scales, {JOINT: .06})
                self.assertEqual(reason, "")
                measurements.append(pose)
            runner.unloaded = UnloadedBaselines(path)
            runner._baseline_cal, runner._baseline_scales = cal, scales
            self.assertEqual(len(runner.unloaded.poses), 2)
            self.assertEqual(runner.unloaded.estimate({JOINT: 60.}, cal, scales), {})
            self.assertEqual(runner.unloaded.estimate({JOINT: 12.}, {}, scales), {})
            self.assertEqual(runner.unloaded.estimate({JOINT: 32.}, cal, scales)[JOINT].center, 1.1)
            for _ in range(12):
                trial.tare_sample(12.)
            self.assertAlmostEqual(trial.axis.baseline_at_start, .4)
            for _ in range(12):
                trial.tare_sample(32., goal=32., torque=1.1)
            self.assertEqual(trial.axis.phase, "holding")
            self.assertAlmostEqual(runner._live[JOINT]["contact_threshold"], .06)
            self.assertAlmostEqual(runner._live[JOINT]["tau_tared"], 0.)
            for _ in range(6):
                trial.tare_sample(32., goal=32., torque=1.18)
            self.assertEqual(trial.axis.phase, "contact")
            self.assertEqual(trial.commands, [])

    def test_unloaded_pose_rejects_motion_and_load_drift(self):
        trial = Trial()
        scales = {JOINT: trial.axis.rad_per_unit}
        for dv, slope, reason in ((.06, 0., "joint still moving"), (0., .04, "servo load still settling")):
            samples = [PoseSample(i * .1, {JOINT: 12 + i * dv}, {JOINT: 12.}, {JOINT: .4 + i * slope})
                       for i in range(17)]
            pose, error = make_pose(samples, {}, scales, {JOINT: .06})
            self.assertIsNone(pose)
            self.assertIn(reason, error)

    def test_drive_load_dropping_to_zero_detects_an_opposing_push(self):
        trial = Trial()
        gravity = -.8
        for _ in range(12):
            # At this pose the estimated drive normally matches gravity.
            trial.tare_sample(12., torque=gravity - (-.8))
        self.assertEqual(trial.axis.phase, "holding")
        for _ in range(6):
            trial.tare_sample(12., torque=gravity - 0.)
        self.assertEqual(trial.axis.phase, "contact")
        self.assertGreater(trial.runner._live[JOINT]["tau_input"], 0)

        trial = Trial()
        for _ in range(18):
            # With this distinct unloaded baseline, zero signed drive is normal.
            trial.tare_sample(12., torque=gravity - 0.)
        self.assertEqual(trial.axis.phase, "holding")
        self.assertEqual(trial.runner._live[JOINT]["tau_input"], 0.)

    def test_tare_accepts_encoder_jitter_and_bounded_settling(self):
        trial = Trial()
        trial.offset = .85
        for i in range(24):
            trial.tare_sample(10.9 + (i % 2) * .10, velocity=(-1)**i * 2.48)
        self.assertEqual(trial.axis.phase, "holding")
        self.assertEqual(trial.axis.reference, 12.)
        self.assertAlmostEqual(trial.axis.bias_tau, trial.offset)
        self.assertAlmostEqual(trial.axis.bias_defl, -1.05, delta=.06)

    def test_tare_waits_for_repeated_samples_and_real_motion_to_clear(self):
        trial = Trial()
        trial.tare_sample(12.)
        for _ in range(12):
            trial.tare_sample(12., fresh=False)
        self.assertEqual(trial.runner._live[JOINT]["tare_wait"], "collecting fresh load samples")
        for i in range(12):
            trial.tare_sample(12. - .1 * i)
        self.assertEqual(trial.axis.phase, "taring")
        self.assertEqual(trial.runner._live[JOINT]["tare_wait"], "joint still moving")
        for _ in range(10):
            trial.tare_sample(10.9)
        self.assertEqual(trial.axis.phase, "holding")

    def test_tare_reports_changing_goal_or_load_and_large_displacement(self):
        for name, updated in (
            ("servo target changing", lambda i: {"position": 12., "goal": 12. + .1 * i}),
            ("servo load changing", lambda i: {"position": 12., "torque": .4 + .04 * i}),
            ("displaced from start pose", lambda i: {"position": 9.5}),
        ):
            with self.subTest(name=name):
                trial = Trial()
                for i in range(12):
                    trial.tare_sample(**updated(i))
                self.assertEqual(trial.axis.phase, "taring")
                self.assertEqual(trial.runner._live[JOINT]["tare_wait"], name)

    def test_sustained_contact_and_release_to_initial_pose_both_directions(self):
        for mode, push in ((0, .50), (0, -.50), (1, .50), (1, -.50)):
            with self.subTest(mode=mode, push=push):
                trial = Trial(drive_mode=mode)
                trial.run(20)
                self.assertEqual(trial.axis.phase, "holding")
                self.assertAlmostEqual(trial.axis.bias_tau, trial.offset)
                trial.run(140, push)
                state = trial.axis
                self.assertEqual(state.phase, "contact")
                self.assertAlmostEqual(state.bias_tau, trial.offset)
                sign = -1 if mode else 1
                first_move = next(goal for goal in trial.commands if goal != state.reference)
                self.assertGreater((first_move - state.reference) * push * sign, 0)
                self.assertGreater((trial.position - state.reference) * push * sign, .4)
                trial.run(12)
                self.assertEqual(state.phase, "returning")
                self.assertAlmostEqual(state.bias_tau, trial.offset)
                trial.run(220)
                self.assertEqual(state.phase, "holding")
                self.assertEqual(trial.commands[-1], state.reference)
                self.assertAlmostEqual(trial.position, state.reference, delta=.08)

    def test_spring_engages_only_after_release_and_pauses_on_new_contact(self):
        trial = Trial()
        trial.run(20)
        trial.run(80, .55)
        self.assertEqual(trial.axis.phase, "contact")
        previous_goal = trial.goal
        trial.sample(.20)
        self.assertEqual(trial.runner._live[JOINT]["spring_torque"], 0.)
        self.assertGreaterEqual(trial.goal, previous_goal)
        trial.sample()
        self.assertEqual(trial.axis.phase, "contact")
        self.assertEqual(trial.runner._live[JOINT]["spring_torque"], 0.)
        trial.run(18)
        self.assertEqual(trial.axis.phase, "returning")
        self.assertLess(trial.runner._live[JOINT]["spring_torque"], 0.)
        previous_goal = trial.goal
        trial.sample(.55)
        self.assertEqual(trial.goal, previous_goal)
        self.assertEqual(trial.runner._live[JOINT]["spring_torque"], 0.)

    def test_contact_goal_changes_direction_with_reversed_push(self):
        trial = Trial()
        trial.run(20)
        trial.run(40, .55)
        self.assertGreater(trial.axis.v, 0.)
        previous_goal = trial.goal
        trial.sample(-.55)
        self.assertEqual(trial.axis.phase, "contact")
        self.assertLess(trial.goal, previous_goal)

    def test_return_is_interrupted_by_new_push(self):
        trial = Trial()
        trial.run(20)
        trial.run(110, .65)
        trial.run(28)
        self.assertEqual(trial.axis.phase, "returning")
        before = trial.goal
        trial.sample(.8)
        self.assertEqual(trial.goal, before)
        trial.run(22, .8)
        self.assertEqual(trial.axis.phase, "contact")
        self.assertGreater(trial.position, before)
        trial.run(240)
        self.assertEqual(trial.goal, trial.axis.reference)

    def test_repeated_packet_and_tracking_lag_do_not_trigger_contact(self):
        trial = Trial()
        trial.run(20, command=False)
        trial.sample(.6, command=False)
        for _ in range(20):
            trial.sample(.6, new=False, command=False)
        self.assertEqual(trial.axis.phase, "holding")
        self.assertEqual(trial.commands, [])
        trial.runner.cfg = AdmittanceConfig(position_gain=5.)
        trial.goal = trial.position - 3.
        trial.run(30, command=False)
        self.assertEqual(trial.axis.phase, "holding")

    def test_integration_is_bounded_under_large_dt_or_blocked_servo(self):
        trial = Trial(reference=62.)
        axis = trial.axis
        axis.phase, axis.tau = "contact", 5.
        trial.runner.cfg = AdmittanceConfig(max_speed=3., max_lead=2.)
        motor = trial.motor()
        for _ in range(200):
            q, _, _, _ = trial.runner._integrate(axis, motor, GAINS, .19, trial.spec)
            self.assertLessEqual(abs(q - motor.position), 2.)
            self.assertLessEqual(abs(axis.v / axis.rad_per_unit), 3.)
        self.assertEqual(q, 64.)
        self.assertEqual(axis.v, 0.)
        axis.phase = "returning"
        axis.tau = 0.
        for _ in range(200):
            q, _, _, _ = trial.runner._integrate(axis, motor, GAINS, .19, trial.spec)
        self.assertEqual(q, trial.axis.reference)
        self.assertEqual(axis.x, 0.)

    def test_fresh_load_is_required_and_overload_is_detected_when_moving(self):
        trial = Trial()
        trial.run(20)
        motor = trial.motor()
        motor.load_sample_ts = motor.position_sample_ts - 5.
        snap = SimpleNamespace(ts=trial.time, status=SimpleNamespace(connected=True, comm_ok=True))
        self.assertIn("stale", trial.runner._feedback_fault([JOINT], snap, {JOINT: motor}, trial.time))
        trial.run(20, .5)
        self.assertGreater(abs(trial.velocity), .6)
        result = None
        for _ in range(30):
            result = trial.sample(4.)
            if result:
                break
        self.assertIn("external torque", result)
        overload = trial.runner._state["last_overload"]
        self.assertEqual(overload["joint"], JOINT)
        samples = overload["samples"]
        self.assertLessEqual(len(samples), 24)
        self.assertGreaterEqual(samples[-1]["load_timestamp"] - overload["since"], trial.runner.cfg.abort_hold_s)
        self.assertAlmostEqual(samples[-1]["corrected_residual"], 4.)
        self.assertEqual(samples[-1]["load_timestamp"], trial.raw_load_time)
        self.assertIn("servo_goal", samples[-1])

    def test_model_offset_survives_motion_without_hiding_a_push(self):
        trial = Trial()
        trial.offset = -1.36
        trial.static_friction = -.15
        trial.run(20)
        # This free movement uses the same model error as the stationary tare
        # and the fitted kinetic friction in the direction it is moving.
        motion_residual = trial.offset - trial.static_friction + .15
        trial.tare_sample(12.75, velocity=1., torque=motion_residual)
        self.assertAlmostEqual(trial.runner._live[JOINT]["tau_tared"], 0.)
        trial.tare_sample(13.0, velocity=1., torque=motion_residual - .65)
        self.assertAlmostEqual(trial.runner._live[JOINT]["tau_tared"], .35)
        self.assertGreater(.35, trial.runner._live[JOINT]["contact_threshold"])

    def test_friction_uses_tared_support_when_the_gravity_model_overestimates_load(self):
        joint = "shoulder_pitch"
        mgr = SimpleNamespace(spec=lambda _: SimpleNamespace(cmd_min=-100., cmd_max=100.))
        runner = AdmittanceRunner(mgr)
        axis = runner._axes[joint] = JointState(30., .017, phase="returning", bias_tau=-6.1611)
        gravity = {joint: -6.5761}
        initial = time.time()
        with patch("backend.app.kinematics.torque_scale", return_value=.02398), \
                patch("backend.app.kinematics.model_error", return_value=.1804), \
                patch("backend.app.kinematics.joint_friction",
                      side_effect=lambda _, load: .3389 + .3152 * abs(load)):
            for index in range(10):
                stamp = initial + index * .06
                position = 27. + index * .18
                motor = MotorState(name=joint, servo_id=1, unit="arm", position=position,
                                   command=position + 1., goal=position + 1., velocity=3.,
                                   current_signed=-56., current=0., temperature=29., voltage=12.,
                                   position_sample_ts=stamp, load_sample_ts=stamp)
                residuals = runner._load_residual([motor], gravity)
                self.assertIsNone(runner._step([joint], {joint: motor}, residuals, .06, True, gravity))
        sample = axis.torque_sample
        self.assertAlmostEqual(sample["support_load"], -.415)
        self.assertAlmostEqual(sample["kinetic_friction"], .469708)
        self.assertAlmostEqual(sample["corrected_residual"], 0.)
        self.assertIsNone(axis.contact_since)
        self.assertNotIn("last_overload", runner._state)

    def test_starting_load_bounds_gravity_drift_without_hiding_a_measured_push(self):
        trial = Trial()
        trial.tare_sample(12., torque=-.78, gravity=-2.)
        self.assertIsNone(trial.runner._live[JOINT]["tau_tared"])
        for _ in range(11):
            trial.tare_sample(12., torque=-.78, gravity=-2.)
        self.assertAlmostEqual(trial.axis.support_load_at_start, -1.22)
        for _ in range(10):
            trial.tare_sample(30., torque=-2.08, gravity=-3.3)
        self.assertEqual(trial.axis.phase, "holding")
        self.assertAlmostEqual(trial.runner._live[JOINT]["tau_tared"], 0.)
        for _ in range(5):
            trial.tare_sample(30., torque=-4.08, gravity=-3.3)
        self.assertEqual(trial.axis.phase, "contact")
        self.assertAlmostEqual(trial.runner._live[JOINT]["tau_tared"], 2.)


class AdmittanceSessionTest(unittest.IsolatedAsyncioTestCase):
    async def test_unloaded_capture_reads_telemetry_and_persists_full_pose(self):
        status = SimpleNamespace(servo_enabled=True, connected=True, comm_ok=True, estop=False)
        calibration = {j: {"range_min": 1000, "range_max": 3000, "drive_mode": 0} for j in ARM_ORDER}

        class Source:
            backend = SimpleNamespace(status=lambda: status, set_slew_rate=lambda *_: self.fail("servo write"))
            _teaching, _replay_task = False, None
            ident = SimpleNamespace(status=lambda: {})
            _calibration_snapshot = lambda _: calibration

            @property
            def latest(self):
                stamp = time.time()
                motors = [MotorState(name=j, servo_id=i + 1, unit="arm", position=12., command=12.,
                                     velocity=0., current=0., temperature=28., voltage=12., goal=12.,
                                     position_sample_ts=stamp, load_sample_ts=stamp) for i, j in enumerate(ARM_ORDER)]
                return SimpleNamespace(motors=motors, ts=stamp, status=status, gravity={j: .4 for j in ARM_ORDER})

        with TemporaryDirectory() as directory:
            runner = AdmittanceRunner(Source())
            runner.guidable = lambda: [JOINT]
            path = Path(directory) / "baseline.json"
            runner.unloaded = UnloadedBaselines(path)
            result = await asyncio.wait_for(runner.capture_unloaded_pose(), 4.)
            self.assertTrue(result.ok, result.message)
            poses = UnloadedBaselines(path).poses
            self.assertEqual(len(poses), 1)
            self.assertEqual(set(poses[0].angles_rad), set(ARM_ORDER))
            self.assertAlmostEqual(poses[0].joints[JOINT].center, .4)

    async def test_stop_holds_measured_position_and_estop_sends_no_commands(self):
        for emergency in (False, True):
            with self.subTest(emergency=emergency):
                trial = Trial()
                status = SimpleNamespace(servo_enabled=True, connected=True, comm_ok=True, estop=False)
                changes, frozen = [], []
                backend = SimpleNamespace(
                    status=lambda: status, get_slew_rate=lambda _: 20.,
                    set_slew_rate=lambda _, rate: changes.append(rate),
                    freeze_arm_goals=lambda names: frozen.extend(names),
                )
                cal = {JOINT: {"range_min": 1000, "range_max": 3000, "drive_mode": 0}}
                runner = trial.runner
                mgr = runner.mgr
                mgr.backend = backend
                mgr.log = lambda *_: None
                mgr._calibration_snapshot = lambda: cal
                mgr.latest = SimpleNamespace(motors=[trial.motor()], ts=time.time(), status=status,
                                             gravity={JOINT: 1.})
                task = runner._task = asyncio.create_task(
                    runner._run([JOINT], {JOINT: mgr.latest.motors[0]}, cal, False, False))
                await asyncio.sleep(0)
                trial.position = 16.
                trial.time = trial.raw_load_time = time.time()
                mgr.latest.ts = trial.time
                mgr.latest.motors = [trial.motor()]
                if emergency:
                    status.estop = True
                else:
                    self.assertTrue(runner.stop().ok)
                await asyncio.wait_for(task, 1.)
                self.assertEqual(changes[-1], 20.)
                self.assertEqual(trial.commands, [12.] if emergency else [12., 16.])
                self.assertEqual(frozen, [] if emergency else [JOINT])


if __name__ == "__main__":
    unittest.main()
