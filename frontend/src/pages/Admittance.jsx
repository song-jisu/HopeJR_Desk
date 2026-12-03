import React, { useEffect, useRef, useState } from 'react'
import { Card } from '../components.jsx'
import { api } from '../api.js'

const phaseLabels = { taring: 'Taring', holding: 'At reference', contact: 'External push', returning: 'Returning' }

function residualDetails(sample) {
  if (sample?.motion_correction == null) return undefined
  return [
    `Load sample position ${sample.position.toFixed(2)}`,
    `Stationary residual ${sample.stationary_residual.toFixed(3)} N·m`,
    `Moving baseline ${sample.moving_residual_center?.toFixed(3) ?? '—'} N·m`,
    `Estimated friction ${sample.kinetic_friction?.toFixed(3) ?? '—'} N·m`,
    `Applied baseline correction ${sample.motion_correction.toFixed(3)} N·m`,
  ].join('\n')
}

// Torque bar, centred on zero: left = pushing toward -, right = toward +.
// The deadband is drawn as a band, because "is my push bigger than the friction
// floor" is the single question this readout has to answer.
function TorqueBar({ tau, dead, full }) {
  if (tau == null) return <span className="help">—</span>
  const span = Math.max(full || 0, Math.abs(tau) * 1.15, dead * 2.2, 0.05)
  const pct = (v) => 50 + (v / span) * 50
  const over = Math.abs(tau) > dead
  const edge = Math.sign(tau) * dead
  return (
    <div style={{ position: 'relative', height: 16, background: 'var(--panel-2)', borderRadius: 4 }}>
      <span style={{
        position: 'absolute', left: `${pct(-dead)}%`, width: `${(2 * dead / span) * 50}%`,
        top: 0, bottom: 0, background: 'var(--border)', borderRadius: 2,
      }} />
      {over && <span style={{
        position: 'absolute', top: 3, bottom: 3, borderRadius: 2,
        left: `${Math.min(pct(edge), pct(tau))}%`,
        width: `${(Math.abs(tau) - dead) / span * 50}%`,
        background: 'var(--accent-2)',
      }} />}
      <span style={{ position: 'absolute', left: '50%', top: 0, bottom: 0, width: 1, background: 'var(--text)', opacity: 0.35 }} />
    </div>
  )
}

function Scale({ label, value, min, max, step, onChange, hint }) {
  return (
    <div className="slider-row" title={hint}>
      <label>{label}</label>
      <input type="range" min={min} max={max} step={step} value={value}
             onChange={e => onChange(parseFloat(e.target.value))} />
      <span className="val">{value}</span>
    </div>
  )
}

export default function Admittance({ snap }) {
  const [st, setSt] = useState(null)
  const [cfg, setCfg] = useState(null)
  const [msg, setMsg] = useState('')
  const [capturing, setCapturing] = useState(false)
  const timer = useRef()

  const poll = () => api.admStatus().then(s => {
    setSt(s)
    // Adopt the server's config once; after that the sliders own it, or every
    // poll would yank a slider back mid-drag.
    setCfg(c => c || s.config)
  }).catch(() => {})
  useEffect(() => { poll(); timer.current = setInterval(poll, 300); return () => clearInterval(timer.current) }, [])

  const note = (m) => { setMsg(m); setTimeout(() => setMsg(''), 4000) }
  const push = async (next) => {
    setCfg(next)
    try {
      const response = await api.admConfig(next)
      if (!response.ok) throw new Error(response.message)
    } catch (error) {
      setErr(error.message)
      const status = await api.admStatus().catch(() => null)
      if (status) setCfg(status.config)
    }
  }
  const set = (k) => (v) => push({ ...cfg, [k]: v })
  const toggleJoint = (name, on) => {
    const ex = new Set(cfg.exclude)
    on ? ex.delete(name) : ex.add(name)
    push({ ...cfg, exclude: [...ex] })
  }

  // Every one of these can fail at the HTTP level, and an unhandled rejection
  // shows the operator nothing at all — the button just appears dead. Say what
  // broke instead.
  const [err, setErr] = useState('')
  const attempt = async (fn) => {
    setErr('')
    try {
      const r = await fn()
      if (r.ok === false) throw new Error(r.message)
      note(r.message || 'ok')
    }
    catch (e) { setErr(String(e.message || e)) }
    poll()
  }
  const start = (dry_run, record = false) => attempt(() => api.admStart(dry_run, record))
  const stop = () => attempt(() => api.admStop())
  const capture = async () => {
    setCapturing(true)
    try { await attempt(() => api.admCaptureUnloaded()) }
    finally { setCapturing(false) }
  }
  // Enabling here stiffens the arm at wherever it is now — the serial backend
  // holds the present pose rather than the last goal, so it does not jump.
  const enableServos = () => attempt(async () => {
    const result = await api.enable()
    return result.ok ? { ...result, message: 'Servos on — the arm now holds this pose.' } : result
  })

  if (!st || !cfg) return <p className="page-sub">Loading…</p>
  if (!st.supported) return <Card title="Admittance Hand-Guiding">
    <div className="help">
      Needs the <b>serial</b> backend. The estimate is built from each servo's own
      signed drive effort, and the mock backend reports a flat 0 for that — every
      joint would read as pure gravity and the arm would “guide” itself with nobody
      touching it.
    </div>
  </Card>

  const active = st.active
  const pushReadoutReady = active && snap?.status?.servo_enabled
  const guiding = active && !st.dry_run
  const overloadSample = st.last_overload?.samples?.at(-1)
  const noModel = st.joints.filter(j => !j.model).map(j => j.name)
  const warned = st.joints.filter(j => j.pose_warn && j.enabled).map(j => j.name)
  const baseline = st.unloaded_baseline
  const baselineBusy = capturing || baseline?.busy
  const baselineInUse = st.joints.some(j => j.pose_baseline_weight > 0)

  // Why a session cannot be started, in the operator's terms. Monitor is gated
  // on servo power exactly like guiding is, and that surprises people: it looks
  // like a read-only view. It is not — a limp servo spends no drive effort, so
  // Present_Load reads a flat 0 and the gravity term dominates the residual. Pushing
  // the arm would move the needle not at all, which is the one thing Monitor
  // exists to show. So say so, and put the fix next to the message.
  const blocked =
    !snap ? 'Waiting for telemetry…'
    : snap.status?.estop ? 'E-Stop is engaged — recover on the Robot Control page first.'
    : !snap.status?.servo_enabled
      ? 'Servos are OFF. Even Monitor needs them on: this mode reads the servo’s own '
        + 'drive effort, and a limp servo spends none — every joint would read as pure '
        + 'gravity and pushing the arm would change nothing.'
    : null
  const stEnabled = !blocked && !baselineBusy

  return (
    <>
      <Card title="Admittance Hand-Guiding" style={{ marginBottom: 14 }}>
        <div className="help" style={{ marginBottom: 10 }}>
          The arm follows a detected push and returns to the measured pose saved at the start
          of guiding once you release it. <b>Stop</b> ends guiding and holds the current pose.
        </div>
        <div className="help" style={{ marginBottom: 10 }}>
          Use <b>Monitor</b> to check the torque estimate and contact state without sending commands.
          Keep the arm still and unloaded while the joints show <b>Taring</b>. Push and release
          are detected from the corrected servo-load residual over successive measurements.
        </div>

        {blocked && !active && (
          <div className="btn-row" style={{ marginBottom: 10, alignItems: 'center' }}>
            <span className="help" style={{ color: 'var(--warn)', flex: 1, minWidth: 260 }}>⚠ {blocked}</span>
            {snap?.status && !snap.status.estop && !snap.status.servo_enabled &&
              <button className="btn green" onClick={enableServos}>Enable Servos</button>}
          </div>
        )}

        <div className="btn-row">
          {!active && <>
            <button className="btn" onClick={() => start(true)} disabled={!stEnabled} title={blocked || ''}>Monitor (no motion)</button>
            <button className="btn green" onClick={() => start(false)} disabled={!stEnabled} title={blocked || ''}>Enable Guiding</button>
            <button className="btn" onClick={() => start(false, true)} disabled={!stEnabled} title={blocked || ''}>Guide &amp; Record</button>
          </>}
          {active && <button className="btn danger" onClick={stop}>Stop</button>}
          <span style={{ flex: 1 }} />
          {active && <span className="pill">
            <span className={`dot ${guiding ? 'warn' : 'on'}`} />
            {guiding ? (st.recording ? 'GUIDING · REC' : 'GUIDING') : 'MONITOR'} · {st.elapsed}s
          </span>}
        </div>
        {st.reason && !active && <div className="help" style={{ marginTop: 8, color: 'var(--warn)' }}>
          Last session stopped: {st.reason}
        </div>}
        {overloadSample && !active && (
          <details className="help" style={{ marginTop: 8 }}>
            <summary>Load at stop</summary>
            <div>
              Signed load {overloadSample.signed_load} counts · gravity {overloadSample.tau_gravity?.toFixed(2)} N·m
              {' · '}stationary baseline {overloadSample.unloaded_residual_center.toFixed(2)} N·m
              {' · '}moving baseline {overloadSample.moving_residual_center.toFixed(2)} N·m
            </div>
            {overloadSample.support_load != null && (
              <div>
                Unloaded support {overloadSample.support_load.toFixed(2)} N·m
                {' · '}estimated friction {overloadSample.kinetic_friction.toFixed(2)} N·m
              </div>
            )}
            <div>
              Position {overloadSample.position.toFixed(2)} · servo goal {overloadSample.servo_goal.toFixed(2)}
              {' · '}{phaseLabels[overloadSample.phase]}
            </div>
          </details>
        )}
        {msg && <div className="help" style={{ marginTop: 8, color: 'var(--ok)' }}>{msg}</div>}
        {err && <div className="help" style={{ marginTop: 8, color: 'var(--danger)' }}>Request failed: {err}</div>}
        {guiding && <div className="help" style={{ marginTop: 8, color: 'var(--warn)' }}>
          ⚠ Guiding is active. The arm can move on release as it returns to the starting pose.
        </div>}
        {st.recording && <div className="help" style={{ marginTop: 6 }}>
          Recording into the teaching buffer — Stop here, then Save on the <b>Teaching</b> page.
        </div>}
      </Card>

      {baseline && <Card title="무외력 자세 기록" style={{ marginBottom: 14 }}>
        <p className="help">
          Servo ON 상태에서 <b>Robot Control</b>로 자세를 잡는다. 팔에서 손을 떼고 버튼을 누른다.
          같은 하중 조건에서 어깨와 팔꿈치 각도를 조금씩 바꿔 반복한다.
        </p>
        <div className="btn-row">
          <button className="btn primary" onClick={capture} disabled={active || blocked !== null || baselineBusy}>
            {baselineBusy ? '기록 중…' : '현재 자세 기록'}
          </button>
          <label>
            <input type="checkbox" checked={cfg.pose_baseline ?? true} disabled={active || baselineBusy}
              onChange={e => set('pose_baseline')(e.target.checked)} />
            {' '}자세별 기준 사용
          </label>
          <span className="pill">현재 교정의 기록 {baseline.count}개</span>
        </div>
        {baseline.status && <p className="help" role="status">{baseline.status}</p>}
        {baseline.count > 0 && <p className="help">
          {active ? (baselineInUse ? '기록한 자세의 무외력 기준 적용 중'
            : cfg.tare ? '세션 시작 자세의 기준 사용 중' : '현재 자세에 적용할 무외력 기준이 없다.')
            : baseline.nearby ? '현재 자세 근처에 기록이 있다. 여기서 Monitor를 시작한다.'
              : '현재 자세는 기록 범위 밖이다.'}
        </p>}
      </Card>}

      <Card title="Live Torques" style={{ marginBottom: 14 }}>
        <table>
          <thead>
            <tr>
              <th>Joint</th><th>Guide</th><th>State</th>
              <th className="num">Position</th><th className="num">Reference</th><th className="num">Error</th>
              <th className="num" title="Modeled gravity torque at the current pose (N·m)">τ gravity</th>
              <th className="num" title="Estimated external torque during a session (N·m)">τ external</th>
              <th style={{ width: '15%' }}>Push</th><th className="num" title="Virtual spring torque (N·m)">τ spring</th>
              <th className="num">Lead</th><th className="num">°C</th>
            </tr>
          </thead>
          <tbody>
            {st.joints.map(j => (
              <tr key={j.name} style={{ opacity: j.model ? 1 : 0.5 }}>
                <td>
                  {j.name}
                  {j.pose_warn && <span title={`${j.pose_dev} counts from the pose this curve was fitted at — the model is being extrapolated`}
                                        style={{ color: 'var(--warn)' }}> ⚠</span>}
                </td>
                <td>
                  {j.model
                    ? <input type="checkbox" checked={j.enabled} disabled={active}
                             onChange={e => toggleJoint(j.name, e.target.checked)} />
                    : <span className="help" title="no measured gravity curve — stays rigid">n/a</span>}
                </td>
                <td>
                  {phaseLabels[j.phase] ?? '—'}
                  {j.phase === 'taring' && j.tare_wait &&
                    <div className="help">{j.tare_wait}</div>}
                </td>
                <td className="num">{j.position ?? '—'}</td>
                <td className="num">{j.reference ?? '—'}</td>
                <td className="num">{j.reference_error ?? '—'}</td>
                <td className="num">{j.tau_gravity?.toFixed(2) ?? '—'}</td>
                <td className="num" title={residualDetails(j.torque_sample)}>
                  {(pushReadoutReady ? j.tau_tared : null)?.toFixed(2) ?? '—'}
                </td>
                <td title={j.pose_baseline_weight > 0
                  ? `자세별 기준 · 외력 문턱 ±${j.contact_threshold.toFixed(2)} N·m` : undefined}>
                  {j.model ? <TorqueBar tau={pushReadoutReady ? j.tau_tared : null}
                    dead={j.contact_threshold ?? j.deadband} full={j.abort_at} /> : null}
                </td>
                <td className="num">{j.spring_torque?.toFixed(2) ?? '—'}</td>
                <td className="num" style={{ color: j.leashed ? 'var(--warn)' : undefined }}>
                  {j.enabled && guiding ? j.lead : '—'}
                </td>
                <td className="num" style={{ color: j.temperature >= cfg.temp_limit - 5 ? 'var(--warn)' : undefined }}>
                  {j.temperature ?? '—'}
                </td>
              </tr>
            ))}
          </tbody>
        </table>
        <div className="help" style={{ marginTop: 10 }}>
          Push shows the part of the external-torque estimate outside the gray contact band.
          The readout is available in Monitor or Guiding after the starting baseline is ready.
          Positive torque points toward increasing raw encoder counts.
          {noModel.length > 0 && <> <b>{noModel.join(', ')}</b> have no measured curve and stay rigid.</>}
        </div>
        {warned.length > 0 && <div className="help" style={{ marginTop: 6, color: 'var(--warn)' }}>
          ⚠ {warned.join(', ')}: the rest of the arm is more than {st.pose_dev_warn_counts} encoder counts
          from the pose that joint's curve was fitted at, so τ gravity there is an extrapolation.
        </div>}
      </Card>

      <Card title="Feel">
        <div className="help" style={{ marginBottom: 10 }}>
          Gains are multipliers on per-joint values derived from each joint's own identified
          friction — one absolute number cannot suit both shoulder_pitch (1.28 N·m of friction)
          and wrist_roll (0.12). Safe to change while guiding.
        </div>
        <Scale label="Damping ×" value={cfg.damping_scale} min={0.2} max={5} step={0.1}
               onChange={set('damping_scale')} hint="Higher: stiffer, slower. Lower: lighter, faster." />
        <Scale label="Virtual mass ×" value={cfg.mass_scale} min={0.2} max={5} step={0.1}
               onChange={set('mass_scale')} hint="Higher: softer starts and stops, more coasting." />
        <Scale label="Return stiffness ×" value={cfg.stiffness_scale ?? 1} min={0.2} max={5} step={0.1}
               onChange={set('stiffness_scale')} hint="Strength of the virtual spring toward the starting pose." />
        <Scale label="Deadband ×" value={cfg.deadband_scale} min={0} max={2} step={0.05}
               onChange={set('deadband_scale')} hint="× the measured friction. Below 1 the arm starts to drift on its own." />
        <Scale label="Deflection gain" value={cfg.position_gain} min={0} max={5} step={0.1}
               onChange={set('position_gain')} hint="Optional corroboration near a static goal. Zero uses the torque residual alone." />
        <Scale label="Deflection deadband" value={cfg.deflect_deadband} min={0.2} max={5} step={0.1}
               onChange={set('deflect_deadband')} hint="Deflection below this is the servo's own standing error, not a hand. Measured at rest: never above 0.49 units." />
        <Scale label="Max speed" value={cfg.max_speed} min={1} max={30} step={1}
               onChange={set('max_speed')} hint="Cap on commanded speed, normalized units/s." />
        <Scale label="Leash (max lead)" value={cfg.max_lead} min={1} max={20} step={0.5}
               onChange={set('max_lead')} hint="How far the goal may ever get ahead of where the arm actually is. This is what bounds a sign error." />
        <div className="slider-row" title="Learn each channel's resting value while the joint is idle and subtract it. Off, the band must cover the whole of τ gravity and the servo's sag; on, only the change a hand makes.">
          <label>Auto-tare</label>
          <div className="btn-row">
            <button className={`btn ${cfg.tare ? 'primary' : ''}`} disabled={active} onClick={() => set('tare')(true)}>on</button>
            <button className={`btn ${!cfg.tare ? 'primary' : ''}`} disabled={active} onClick={() => set('tare')(false)}>off</button>
          </div>
          <span className="val" />
        </div>
        <Scale label="Tare time const (s)" value={cfg.tare_tau_s} min={0.2} max={5} step={0.1}
               onChange={set('tare_tau_s')} hint="Adaptation rate once the arm is settled at its reference without contact." />
        <Scale label="Band × model error" value={cfg.model_band_k} min={0.5} max={8} step={0.1}
               onChange={set('model_band_k')} hint="With auto-tare on, the deadband is this multiple of the joint's out-of-sample gravity-model error — that error is what survives the tare over a motion. Friction is not in it: the tare already removed it." />
        <Scale label="Breakaway × (tare off only)" value={cfg.static_ratio} min={1} max={5} step={0.1}
               onChange={set('static_ratio')} hint="Static friction as a multiple of the swept (kinetic) value. The sweeps measure a MOVING joint; a parked one is held by more, and τ ext at rest is that friction rather than a hand. Too low and the arm's own stiction reads as a push." />
        <Scale label="Abort margin (N·m)" value={cfg.abort_margin} min={0.5} max={10} step={0.5}
               onChange={set('abort_margin')} hint="Stop the session when a joint's τ ext exceeds its deadband by this much. Absolute, so the ceiling cannot balloon at a heavy pose." />
      </Card>
    </>
  )
}
