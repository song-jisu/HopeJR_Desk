import React, { useEffect, useRef, useState } from 'react'
import { Card } from '../components.jsx'
import { api } from '../api.js'

// Admittance hand-guiding: the servos stay POWERED and the arm follows a push.
// The push is not measured by a sensor — it is what the identified gravity model
// (backend/identification/gravity_model.json) says is left over in the servo's
// own drive effort. See backend/app/admittance.py for the derivation.
//
// The page is deliberately monitor-first: tau_ext is live with no session at
// all, so the sign convention can be checked against a real hand before any
// motion is enabled.

// Torque bar, centred on zero: left = pushing toward -, right = toward +.
// The deadband is drawn as a band, because "is my push bigger than the friction
// floor" is the single question this readout has to answer.
function TorqueBar({ tau, dead, full }) {
  if (tau == null) return <span className="help">—</span>
  const span = Math.max(full || 0, Math.abs(tau) * 1.15, dead * 2.2, 0.05)
  const pct = (v) => 50 + (v / span) * 50
  const over = Math.abs(tau) > dead
  return (
    <div style={{ position: 'relative', height: 16, background: 'var(--panel-2)', borderRadius: 4 }}>
      <span style={{
        position: 'absolute', left: `${pct(-dead)}%`, width: `${(2 * dead / span) * 50}%`,
        top: 0, bottom: 0, background: 'var(--border)', borderRadius: 2,
      }} />
      <span style={{
        position: 'absolute', top: 3, bottom: 3, borderRadius: 2,
        left: `${Math.min(pct(0), pct(tau))}%`,
        width: `${Math.abs(tau / span) * 50}%`,
        background: over ? 'var(--accent-2)' : 'var(--muted)',
      }} />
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
    try { await api.admConfig(next) } catch { /* the poll will show the truth */ }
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
    try { const r = await fn(); note(r.message || 'ok'); }
    catch (e) { setErr(String(e.message || e)) }
    poll()
  }
  const start = (dry_run, record = false) => attempt(() => api.admStart(dry_run, record))
  const stop = () => attempt(() => api.admStop())
  // Enabling here stiffens the arm at wherever it is now — the serial backend
  // holds the present pose rather than the last goal, so it does not jump.
  const enableServos = () => attempt(async () => {
    await api.enable()
    return { message: 'Servos on — the arm now holds this pose.' }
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
  const guiding = active && !st.dry_run
  const noModel = st.joints.filter(j => !j.model).map(j => j.name)
  const warned = st.joints.filter(j => j.pose_warn && j.enabled).map(j => j.name)

  // Why a session cannot be started, in the operator's terms. Monitor is gated
  // on servo power exactly like guiding is, and that surprises people: it looks
  // like a read-only view. It is not — a limp servo spends no drive effort, so
  // Present_Load reads a flat 0 and tau_ext collapses onto tau_gravity. Pushing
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
  const stEnabled = !blocked

  return (
    <>
      <Card title="Admittance Hand-Guiding" style={{ marginBottom: 14 }}>
        <div className="help" style={{ marginBottom: 10 }}>
          Servos stay <b>powered</b>. The arm holds itself up, and moves when you push it —
          no force sensor: the identified gravity model predicts how much drive effort
          holding this pose should take, and whatever the servo is spending <i>beyond</i> that
          is you. (Torque-off backdriving is the <b>Teaching</b> page instead.)
        </div>
        <div className="help" style={{ marginBottom: 10 }}>
          <b>Start in Monitor.</b> It computes and publishes everything and commands nothing.
          Two channels detect a push: <b>τ ext</b> (the servo's drive, minus what gravity explains)
          and <b>defl</b> (how far the joint has been shoved off its goal). Both carry a large
          resting value that is <i>not</i> a hand — at rest the servo spends nothing, so τ ext is
          the whole of τ gravity, and a loaded joint sags off its goal. <b>Auto-tare</b> learns
          those while the joint is idle and subtracts them, which is the only thing that lets the
          band be narrow: a better gravity model makes the resting phantom <i>correct</i>, not
          <i>smaller</i>. <b>τ tared</b> is what the band actually judges. Both should go
          <b>positive when you push toward a higher position value</b>; if they read backwards,
          flip Direction below.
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
        {msg && <div className="help" style={{ marginTop: 8, color: 'var(--ok)' }}>{msg}</div>}
        {err && <div className="help" style={{ marginTop: 8, color: 'var(--danger)' }}>Request failed: {err}</div>}
        {guiding && <div className="help" style={{ marginTop: 8, color: 'var(--warn)' }}>
          ⚠ The arm is following your hand. Keep a hand near E-Stop.
        </div>}
        {st.recording && <div className="help" style={{ marginTop: 6 }}>
          Recording into the teaching buffer — Stop here, then Save on the <b>Teaching</b> page.
        </div>}
      </Card>

      <Card title="Live Torques" style={{ marginBottom: 14 }}>
        <table>
          <thead>
            <tr>
              <th>Joint</th><th>Guide</th><th className="num">pos</th>
              <th className="num">τ drive</th><th className="num">τ gravity</th>
              <th className="num">τ ext</th><th style={{ width: '18%' }}>push</th>
              <th className="num">defl</th><th className="num">τ pos</th>
              <th className="num" title="τ ext with the resting baseline removed — this is what the deadband is compared against">τ tared</th>
              <th className="num">v</th><th className="num">lead</th><th className="num">°C</th>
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
                <td className="num">{j.position ?? '—'}</td>
                <td className="num">{j.tau_drive?.toFixed(2) ?? '—'}</td>
                <td className="num">{j.tau_gravity?.toFixed(2) ?? '—'}</td>
                <td className="num" style={{ fontWeight: 600 }}>
                  {j.tau_ext == null ? '—' : j.tau_ext.toFixed(2)}
                </td>
                <td>{j.model ? <TorqueBar tau={j.tau_ext} dead={j.deadband} full={j.abort_at} /> : null}</td>
                <td className="num" style={{ color: Math.abs(j.deflection ?? 0) > cfg.deflect_deadband ? 'var(--accent-2)' : undefined }}>
                  {j.deflection ?? '—'}
                </td>
                <td className="num">{j.tau_pos ?? '—'}</td>
                <td className="num" style={{ fontWeight: 600 }}>{j.tau_tared ?? '—'}</td>
                <td className="num">{j.enabled && active ? j.velocity.toFixed(1) : '—'}</td>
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
          τ ext = τ gravity − τ drive, in N·m, positive toward increasing position. It is
          <b>not</b> the hand alone: at equilibrium τ ext = τ hand + τ friction, so a parked joint
          reads its own stiction. That is what the grey band on each bar is — the joint's
          <b>breakaway friction</b>, below which a reading cannot be told from the arm holding
          itself. Nothing moves inside it, and nothing should.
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
        <Scale label="Deadband ×" value={cfg.deadband_scale} min={0} max={2} step={0.05}
               onChange={set('deadband_scale')} hint="× the measured friction. Below 1 the arm starts to drift on its own." />
        <Scale label="Deflection gain" value={cfg.position_gain} min={0} max={5} step={0.1}
               onChange={set('position_gain')} hint="Weight of the second channel: how far the joint has been pushed off its goal. 0 turns it off and leaves only the drive channel, which is blind whenever friction is already holding gravity." />
        <Scale label="Deflection deadband" value={cfg.deflect_deadband} min={0.2} max={5} step={0.1}
               onChange={set('deflect_deadband')} hint="Deflection below this is the servo's own standing error, not a hand. Measured at rest: never above 0.49 units." />
        <Scale label="Max speed" value={cfg.max_speed} min={1} max={30} step={1}
               onChange={set('max_speed')} hint="Cap on commanded speed, normalized units/s." />
        <Scale label="Leash (max lead)" value={cfg.max_lead} min={1} max={20} step={0.5}
               onChange={set('max_lead')} hint="How far the goal may ever get ahead of where the arm actually is. This is what bounds a sign error." />
        <div className="slider-row" title="Learn each channel's resting value while the joint is idle and subtract it. Off, the band must cover the whole of τ gravity and the servo's sag; on, only the change a hand makes.">
          <label>Auto-tare</label>
          <div className="btn-row">
            <button className={`btn ${cfg.tare ? 'primary' : ''}`} onClick={() => set('tare')(true)}>on</button>
            <button className={`btn ${!cfg.tare ? 'primary' : ''}`} onClick={() => set('tare')(false)}>off</button>
          </div>
          <span className="val" />
        </div>
        <Scale label="Tare time const (s)" value={cfg.tare_tau_s} min={0.2} max={5} step={0.1}
               onChange={set('tare_tau_s')} hint="How fast the resting baseline adapts. Frozen while the joint moves, so a sustained push is never absorbed into it." />
        <Scale label="Band × model error" value={cfg.model_band_k} min={0.5} max={8} step={0.1}
               onChange={set('model_band_k')} hint="With auto-tare on, the deadband is this multiple of the joint's out-of-sample gravity-model error — that error is what survives the tare over a motion. Friction is not in it: the tare already removed it." />
        <Scale label="Breakaway × (tare off only)" value={cfg.static_ratio} min={1} max={5} step={0.1}
               onChange={set('static_ratio')} hint="Static friction as a multiple of the swept (kinetic) value. The sweeps measure a MOVING joint; a parked one is held by more, and τ ext at rest is that friction rather than a hand. Too low and the arm's own stiction reads as a push." />
        <Scale label="Abort margin (N·m)" value={cfg.abort_margin} min={0.5} max={10} step={0.5}
               onChange={set('abort_margin')} hint="Stop the session when a joint's τ ext exceeds its deadband by this much. Absolute, so the ceiling cannot balloon at a heavy pose." />
        <div className="slider-row">
          <label>Direction</label>
          <div className="btn-row">
            <button className={`btn ${cfg.direction === 1 ? 'primary' : ''}`} onClick={() => set('direction')(1)}>normal</button>
            <button className={`btn ${cfg.direction === -1 ? 'primary' : ''}`} onClick={() => set('direction')(-1)}>inverted</button>
          </div>
          <span className="val" />
        </div>
        <div className="help" style={{ marginTop: 8 }}>
          Direction only flips how a sensed push is turned into motion; the τ ext column is
          unaffected, so Monitor still shows the raw sign convention.
        </div>
      </Card>
    </>
  )
}
