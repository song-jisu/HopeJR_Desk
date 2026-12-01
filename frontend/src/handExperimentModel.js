const dot = (a, b) => a.reduce((sum, value, i) => sum + value * b[i], 0)
const multiply = (row, matrix) => matrix[0].map((_, i) =>
  row.reduce((sum, value, j) => sum + value * matrix[j][i], 0))
const clip = (value, [lo, hi]) => Math.max(lo, Math.min(hi, value))
const LOAD_SCALE = 1000

function fresh(timestamp, now, age) {
  return Number.isFinite(timestamp) && timestamp <= now + .05 && now - timestamp <= age
}

function matchingCalibration(motor, saved, live) {
  return saved && live && motor.servo_id === saved.servo_id
    && ['range_min', 'range_max', 'drive_mode'].every(key => saved[key] === live[key])
}

function atHome(group, motors, home, now) {
  return [...group.motors, ...Object.keys(group.background)].every(name => {
    const motor = motors[name], target = home[name]
    // A resting servo can retain a few percent of position error from tendon preload.
    return motor?.online && !motor.error && fresh(motor.position_sample_ts, now, .5)
      && Number.isFinite(target) && Math.abs(motor.goal - target) <= .1
      && Math.abs(motor.position - target) <= 5 && Math.abs(motor.velocity) <= 2
  })
}

function distance(vector, reference) {
  const centered = vector.map((value, i) => value - reference.center[i])
  return Math.hypot(...multiply(centered, reference.whitening)) / reference.threshold
}

export function createHandPredictor(profile) {
  const states = profile.groups.map(group => ({ group, history: [], direction: [], angles: {} }))
  function predictGroup(state, motors, now, calibration, homePose) {
    const { group } = state
    const usable = motor => motor?.online && !motor.error && fresh(motor.position_sample_ts, now, .5)
      && Number.isFinite(motor.position) && Number.isFinite(motor.goal)
    const readings = group.motors.map(name => motors[name])
    const hasAxes = readings.every((m, i) => usable(m)
      && matchingCalibration(m, group.calibration[group.motors[i]], calibration[group.motors[i]]))
    const hasBackground = Object.entries(group.background).every(([name, [lo, hi]]) => {
      const m = motors[name]
      return usable(m) && m.position >= lo - 2 && m.position <= hi + 2
        && m.goal >= lo - 2 && m.goal <= hi + 2 && Math.abs(m.goal - m.position) < 2
    })
    if (!hasAxes || !hasBackground) {
      state.history = []
      state.angles = {}
      state.direction = []
      return {}
    }
    const sample = { time: now, position: readings.map(m => m.position),
      goal: readings.map(m => m.goal), loads: readings.every(m =>
        fresh(m.load_sample_ts, now, 1.5) && Number.isFinite(m.current_signed))
        ? readings.map(m => m.current_signed / LOAD_SCALE) : null }
    const prior = state.history.at(-1)
    if (prior && now <= prior.time) return {}
    if (prior && now - prior.time > .25) {
      state.history = []
      state.angles = {}
      state.direction = []
    }
    const lag = state.history.findLast(s => s.time <= now - group.window_s + .002)
    const base = lag ?? state.history[0] ?? sample
    const elapsed = Math.max(now - base.time, 1 / 30)
    const delta = sample.goal.map((g, i) => g - base.goal[i])
    state.direction = delta.map((d, i) => Math.abs(d) >= .25 ? Math.sign(d) : state.direction[i] ?? 0)
    const features = [1, ...sample.position.map(p => p / 100),
      ...sample.position.map((p, i) => (p - base.position[i]) / elapsed / 100),
      ...state.direction, ...sample.position.map((p, i) => p / 100 * state.direction[i])]
    const reference = group.load_reference
    const expected = multiply(features, reference.coefficients)
    sample.residual = sample.loads?.map((load, i) => load - expected[i])
    const candidate = !!lag && !!sample.residual && distance(sample.residual, reference.level) > 1
      && (sample.position.some((p, i) => Math.abs(p - sample.goal[i]) >= 2) || delta.some(d => Math.abs(d) >= 1))
    state.history.push(sample)
    while (state.history.length > 1 && state.history[1].time <= now - group.window_s - .1) state.history.shift()
    const result = {}
    for (const [name, model] of Object.entries(group.joints)) {
      const [lo, hi] = model.stable_encoder_bounds_pct
      if (sample.position.some((p, i) => p < lo[i] || p > hi[i])) {
        delete state.angles[name]
        continue
      }
      const normal = clip(dot(features, model.coefficients), model.joint_bounds_deg)
      if (homePose) {
        const angle = homePose[name]
        if (Number.isFinite(angle)) state.angles[name] = { angle: angle - model.angle_zero_deg, normal }
        else delete state.angles[name]
        continue
      }
      const previous = state.angles[name]
      const limited = candidate && model.motion_gain != null && model.motion_gain < 1 && !!previous
      const angle = limited ? clip(previous.angle + model.motion_gain * (normal - previous.normal),
        model.joint_bounds_deg) : normal
      state.angles[name] = { angle, normal }
      result[name] = { angle: angle + model.angle_zero_deg, limited, job: group.job,
        rmse: model.held_out_rmse_deg, loadReady: !!lag && !!sample.residual }
    }
    return result
  }

  return (snapshot, calibration, home = {}) => {
    const angles = {}, details = {}, resting = {}
    const { ts, status } = snapshot
    const physical = status.mode === 'serial' && status.connected && status.comm_ok && !status.estop
    const motors = physical ? Object.fromEntries(snapshot.motors.filter(m => m.unit === 'hand').map(m => [m.name, m])) : {}
    for (const state of states) {
      const { finger } = state.group
      const isHome = resting[finger] ??= atHome(state.group, motors, home, ts)
      const baseline = snapshot.hand_joints?.display_fingers ?? snapshot.hand_joints?.fingers
      const homePose = isHome ? baseline?.[finger] ?? {} : null
      for (const [joint, estimate] of Object.entries(predictGroup(state, motors, ts, calibration, homePose))) {
        const joints = details[finger] ??= {}
        if (joints[joint]) continue
        joints[joint] = estimate
        const pose = angles[finger] ??= {}
        pose[joint] = estimate.angle
      }
    }
    return { angles, details, atHome: resting }
  }
}
