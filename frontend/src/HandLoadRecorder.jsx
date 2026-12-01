import React, { useEffect, useRef, useState } from 'react'
import { Card } from './components.jsx'

const PHASES = [
  ['empty', '빈손'],
  ['grasp', '캔 쥐기'],
  ['hold', '들어 올려 유지'],
  ['release', '놓기'],
]
const MAX_SAMPLE_AGE_S = 1.5
const SNAPSHOT_SKEW_S = 0.05
const CSV_FIELDS = [
  'elapsed_s', 'load_sample_ts_s', 'position_sample_ts_s', 'snapshot_ts_s',
  'phase', 'motor', 'servo_id', 'signed_load_raw', 'abs_load_raw',
  'position_pct', 'command_pct', 'goal_pct', 'velocity_pct_s', 'estop',
]

function fresh(timestamp, snapshotTime) {
  // Desk timestamps the start of the snapshot, just before reading the cache.
  return Number.isFinite(timestamp) && timestamp <= snapshotTime + SNAPSHOT_SKEW_S
    && snapshotTime - timestamp <= MAX_SAMPLE_AGE_S
}

function physicalHand(snapshot) {
  if (snapshot?.status?.mode !== 'serial' || !snapshot.status.connected) return []
  return snapshot.motors.filter(motor => motor.unit === 'hand' && motor.online && !motor.error)
}

function recordLoads(session, snapshot) {
  for (const motor of physicalHand(snapshot)) {
    const { name, load_sample_ts: loadTs, position_sample_ts: positionTs, current_signed: load } = motor
    if (!fresh(loadTs, snapshot.ts) || !Number.isFinite(load) || loadTs < session.startedAt) continue
    let series = session.series.get(name)
    if (!series) {
      series = { rows: [], peak: 0, lastTs: -Infinity }
      session.series.set(name, series)
    }
    if (loadTs <= series.lastTs) continue
    const hasPosition = fresh(positionTs, snapshot.ts)
    const row = {
      elapsed_s: Number((loadTs - session.startedAt).toFixed(6)),
      load_sample_ts_s: loadTs,
      position_sample_ts_s: hasPosition ? positionTs : '',
      snapshot_ts_s: snapshot.ts,
      phase: session.phase,
      motor: name,
      servo_id: motor.servo_id,
      signed_load_raw: load,
      abs_load_raw: Math.abs(load),
      position_pct: hasPosition ? motor.position : '',
      command_pct: motor.command,
      goal_pct: motor.goal,
      velocity_pct_s: hasPosition ? motor.velocity : '',
      estop: snapshot.status.estop,
    }
    series.lastTs = loadTs
    series.peak = Math.max(series.peak, row.abs_load_raw)
    series.rows.push(row)
    session.rows.push(row)
  }
}

function downloadCsv(session) {
  const csv = [CSV_FIELDS.join(','), ...session.rows.map(row =>
    CSV_FIELDS.map(field => row[field]).join(','))].join('\r\n')
  const url = URL.createObjectURL(new Blob([csv], { type: 'text/csv;charset=utf-8' }))
  const link = document.createElement('a')
  link.href = url
  link.download = `hand_load_${new Date(session.startedAt * 1000).toISOString().replace(/[:.]/g, '-')}.csv`
  link.click()
  setTimeout(() => URL.revokeObjectURL(url), 1000)
}

function LoadPlot({ series, count }) {
  const canvas = useRef(null)
  useEffect(() => {
    const ctx = canvas.current.getContext('2d')
    if (!ctx) return
    const { width, height } = canvas.current
    const center = height / 2
    ctx.clearRect(0, 0, width, height)
    ctx.lineWidth = 1
    ctx.strokeStyle = '#637083'
    ctx.fillStyle = '#8894a7'
    ctx.font = '11px sans-serif'
    ctx.beginPath()
    ctx.moveTo(42, center)
    ctx.lineTo(width - 4, center)
    ctx.stroke()
    ctx.fillText('0', 4, center + 4)
    if (!series?.length) return
    const end = series.at(-1).elapsed_s
    const start = Math.max(0, end - 10)
    const recent = series.slice(-500).filter(row => row.elapsed_s >= start)
    const limit = Math.max(50, ...recent.map(row => row.abs_load_raw))
    ctx.fillText(String(limit), 4, 12)
    ctx.fillText(String(-limit), 4, height - 5)
    ctx.strokeStyle = '#3498db'
    ctx.lineWidth = 2
    ctx.beginPath()
    recent.forEach((row, index) => {
      const x = 42 + ((row.elapsed_s - start) / 10) * (width - 48)
      const y = center - row.signed_load_raw / limit * (center - 8)
      if (!index || row.elapsed_s - recent[index - 1].elapsed_s > MAX_SAMPLE_AGE_S) {
        ctx.moveTo(x - 1, y)
        ctx.lineTo(x, y)
      }
      else ctx.lineTo(x, y)
    })
    ctx.stroke()
  }, [series, count])
  return <canvas ref={canvas} width={520} height={92} style={{ width: '100%', maxWidth: 520 }}
    aria-label="선택 모터의 최근 10초 부호 있는 부하 그래프" />
}

export default function HandLoadRecorder({ snap, connection, sampleRef }) {
  const sessionRef = useRef(null)
  const [running, setRunning] = useState(false)
  const [phase, setPhase] = useState('empty')
  const [count, setCount] = useState(0)
  const [selected, setSelected] = useState('')
  const [downloaded, setDownloaded] = useState(false)

  useEffect(() => {
    sampleRef.current = snapshot => {
      const session = sessionRef.current
      if (!session?.running) return
      recordLoads(session, snapshot)
      setCount(session.rows.length)
    }
    return () => { sampleRef.current = null }
  }, [sampleRef])

  const motors = physicalHand(snap)
  const liveLoads = new Map(connection === 'connected' ? motors
    .filter(m => fresh(m.load_sample_ts, snap.ts) && Number.isFinite(m.current_signed))
    .map(m => [m.name, m.current_signed]) : [])
  const motorName = motors.some(m => m.name === selected) ? selected : (motors[0]?.name ?? selected)
  const session = sessionRef.current
  const series = session?.series.get(motorName)

  function start() {
    sessionRef.current = {
      running: true, startedAt: snap.ts, phase: 'empty',
      rows: [], series: new Map(),
    }
    setCount(0)
    setPhase('empty')
    setDownloaded(false)
    setRunning(true)
  }

  function save() {
    if (session.rows.length) {
      downloadCsv(session)
      setDownloaded(true)
    }
  }

  function stop() {
    session.running = false
    setRunning(false)
    save()
  }

  return <Card title="파지 부하 기록" style={{ marginBottom: 14 }}>
    <div className="help">Present_Load · 부호 있는 서보 구동 부하 (raw) · N·m 환산에는 별도 교정 필요</div>
    <div className="btn-row" style={{ marginTop: 8 }}>
      {running ? <button className="btn primary" onClick={stop}>기록 종료 · CSV 저장</button>
        : <button className="btn primary" disabled={!liveLoads.size} onClick={start}>기록 시작</button>}
      {!running && count > 0 && <button className="btn" onClick={save}>CSV 다시 저장</button>}
      <span className="help" role="status">
        {running ? '기록 중 · ' : ''}{count} 샘플 · 수신 모터 {liveLoads.size}/16
        {downloaded && ' · CSV 다운로드 요청 완료'}
      </span>
    </div>
    {running && <div className="btn-row" style={{ marginTop: 8 }}>
      {PHASES.map(([id, text]) => <button key={id} className={`btn ${phase === id ? 'primary' : ''}`}
        aria-pressed={phase === id} onClick={() => { session.phase = id; setPhase(id) }}>{text}</button>)}
    </div>}
    {!liveLoads.size && <div className="help">
      {motors.length && motors.every(motor => !Object.hasOwn(motor, 'load_sample_ts'))
        ? '부하 표본 시각을 받으려면 새 Desk 백엔드를 실행한다.'
        : 'Serial 모드에서 손 모터의 부하 표본을 기다리는 중이다.'}
    </div>}
    {!!motors.length && <div style={{ marginTop: 8 }}>
      <label>표시 모터 <select value={motorName} onChange={event => setSelected(event.target.value)}>
        {motors.map(motor => <option key={motor.name} value={motor.name}>{motor.name}</option>)}
      </select></label>
      <span className="help"> · 부하 {liveLoads.get(motorName) ?? '—'} · 이번 기록 최대 절댓값 {series?.peak ?? '—'}</span>
    </div>}
    {series && <div><LoadPlot series={series.rows} count={count} /></div>}
    {!!motors.length && <details>
      <summary>모터별 부하</summary>
      <table>
        <thead><tr><th>모터</th><th>현재 부하 (raw)</th><th>기록 최대 절댓값</th><th>샘플 수</th></tr></thead>
        <tbody>{motors.map(({ name }) => {
          const recorded = session?.series.get(name)
          return <tr key={name}><td>{name}</td><td>{liveLoads.get(name) ?? '—'}</td>
            <td>{recorded?.peak ?? '—'}</td><td>{recorded?.rows.length ?? 0}</td></tr>
        })}</tbody>
      </table>
    </details>}
  </Card>
}
