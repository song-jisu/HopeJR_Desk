import assert from 'node:assert/strict'
import { test } from 'node:test'
import { createHandPredictor } from '../../frontend/src/handExperimentModel.js'

const name = 'middle_pip_dip'
const calibration = { [name]: { servo_id: 10, range_min: 100, range_max: 900, drive_mode: 0 } }
const group = {
  job: name, finger: 'middle', motors: [name], background: {}, calibration, window_s: .6,
  load_reference: {
    coefficients: [[0], [0], [0], [0], [0]],
    level: { center: [0], whitening: [[10]], threshold: 1 },
  },
  joints: { pip: {
    coefficients: [0, 100, 0, 0, 0],
    joint_bounds_deg: [0, 90], stable_encoder_bounds_pct: [[10], [90]],
    motion_gain: 0, angle_zero_deg: 2, held_out_rmse_deg: 3,
  } },
}

const sample = (ts, position, load = 0, positionTs = ts) => ({
  ts, status: { mode: 'serial', connected: true, comm_ok: true, estop: false },
  motors: [{ name, unit: 'hand', servo_id: 10, online: true, position, goal: position + 3,
    current_signed: load, load_sample_ts: ts, position_sample_ts: positionTs }],
})

test('trained load response limits a joint, then releases it when load returns', () => {
  const predict = createHandPredictor({ groups: [group] })
  for (let i = 0; i <= 6; i++) predict(sample(i / 10, 20), calibration)
  const held = predict(sample(.7, 25, 500), calibration)
  assert.equal(held.angles.middle.pip, 22)
  assert.equal(held.details.middle.pip.limited, true)
  assert.equal(predict(sample(.8, 27), calibration).angles.middle.pip, 29)
})

test('stale and incompatible inputs do not emit a joint prediction', () => {
  const predict = createHandPredictor({ groups: [group] })
  assert.deepEqual(predict(sample(1, 9), calibration).angles, {})
  assert.deepEqual(predict(sample(2, 25, 0, 1), calibration).angles, {})
  const changed = { [name]: { ...calibration[name], range_max: 950 } }
  assert.deepEqual(predict(sample(3, 25), changed).angles, {})
})

test('a settled home command uses the Desk pose and prediction resumes away from home', () => {
  const predict = createHandPredictor({ groups: [group] })
  const neutral = sample(0, 24)
  Object.assign(neutral.motors[0], { goal: 20, velocity: 0 })
  neutral.hand_joints = { fingers: { middle: { pip: 12 } } }
  const home = { [name]: 20 }
  const rest = predict(neutral, calibration, home)
  assert.equal(rest.atHome.middle, true)
  assert.deepEqual(rest.angles, {})
  const moved = predict(sample(.1, 29), calibration, home)
  assert.equal(moved.atHome.middle, false)
  assert.ok(Math.abs(moved.angles.middle.pip - 31) < 1e-9)
})

