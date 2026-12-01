import React, { useEffect, useRef, useState } from 'react'
import { Card } from './components.jsx'

const ROOT = '/api/hand-experiment'
const FINGERS = { all: '전체 손', thumb: '엄지', index: '검지', middle: '중지', ring: '약지', pinky: '소지' }
const PHASE = { placement: '카메라 배치', trial: '모터 시험', learn: '모델 학습' }
const STATE = { running: '진행 중', stopping: '중지 중', stopped: '중지됨', failed: '실패', done: '완료' }
const EMPTY = { setups: [], runs: [], job: null }

async function request(path, body) {
  const resp = await fetch(ROOT + path, body == null ? { cache: 'no-store' } : {
    method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body),
  })
  const data = await resp.json().catch(() => null)
  if (!resp.ok) throw new Error(typeof data?.detail === 'string' ? data.detail : `요청 실패 (${resp.status})`)
  return data
}

export default function HandExperimentWorkbench({ physicalReady, profile, modelEnabled, prediction, onModel, onCalibration, onReplay }) {
  const [status, setStatus] = useState(EMPTY)
  const [setupId, setSetupId] = useState('')
  const [runId, setRunId] = useState('')
  const [finger, setFinger] = useState('all')
  const [mode, setMode] = useState('all')
  const [repeats, setRepeats] = useState(4)
  const [limit, setLimit] = useState('')
  const [error, setError] = useState('')
  const [pending, setPending] = useState(false)
  const seen = useRef(null)
  const loaded = useRef(false)
  const started = useRef(null)
  const { job, setups, runs } = status
  const setup = setups.find(s => s.id === setupId) ?? setups[0]
  const run = runs.find(s => s.id === runId) ?? runs[0]
  const active = job && ['running', 'stopping'].includes(job.status)
  const busy = pending || active

  useEffect(() => {
    let closed = false
    let timer
    async function poll() {
      try {
        const data = await request('/status')
        if (closed) return
        setStatus(data)
        onCalibration(data.calibration, data.home)
        const current = data.job
        const finished = current?.status === 'done' && seen.current !== current.id
        if (finished && current.action === 'placement') setSetupId(data.setups[0]?.id ?? '')
        const apply = finished && current.id === started.current
        const model = apply && current.run && data.runs.find(r => r.model && r.id === current.run)
          || (!loaded.current && data.runs.find(r => r.model))
        if (model) {
          const result = await request('/model/' + encodeURIComponent(model.id))
          if (closed) return
          loaded.current = true
          setRunId(model.id)
          if (apply) onReplay(null)
          onModel(result, apply)
        }
        if (finished) seen.current = current.id
      } catch (err) {
        if (!closed) setError(err.message)
      } finally {
        if (!closed) timer = setTimeout(poll, 1400)
      }
    }
    poll()
    return () => { closed = true; clearTimeout(timer) }
  }, [onCalibration, onModel, onReplay])

  async function act(path, body) {
    setPending(true)
    setError('')
    try {
      const result = await request(path, body)
      if (path === '/start') started.current = result.id
      setStatus(await request('/status'))
    } catch (err) {
      setError(err.message)
    } finally {
      setPending(false)
    }
  }

  async function activate() {
    if (!run?.model) return
    setPending(true)
    setError('')
    try {
      loaded.current = true
      onReplay(null)
      onModel(await request('/model/' + encodeURIComponent(run.id)), true)
    } catch (err) {
      setError(err.message)
    } finally {
      setPending(false)
    }
  }

  return <div className="grid">
    <Card title="카메라 배치">
      <div className="btn-row">
        <button className="btn primary" disabled={busy} onClick={() => act('/start', { action: 'placement' })}>카메라 열기</button>
        <label>저장 배치 <select value={setup?.id ?? ''} onChange={e => setSetupId(e.target.value)} disabled={busy}>
          {!setup && <option value="">저장 배치 없음</option>}
          {setups.map(item => <option key={item.id}>{item.id}</option>)}
        </select></label>
      </div>
      {setup && <p className="help">
        거리 {(setup.distance_m * 100).toFixed(1)} cm · {setup.rmse_mm == null ? '윤곽 기준' : `깊이 오차 ${setup.rmse_mm.toFixed(1)} mm`}
      </p>}
      {job?.camera && <iframe title="손바닥 RGB-D 카메라 배치" className="experiment-camera"
        src={`${ROOT}/camera/?job=${job.id}`} />}
    </Card>
    <Card title="실물 시험 및 학습">
      <div className="btn-row experiment-options">
        <label>손가락 <select value={finger} disabled={busy} onChange={e => setFinger(e.target.value)}>
          {Object.entries(FINGERS).map(([id, name]) => <option key={id} value={id}>{name}</option>)}
        </select></label>
        <label>구동 <select value={mode} disabled={busy} onChange={e => setMode(e.target.value)}>
          <option value="all">단독 및 동시</option><option value="coupled">동시</option><option value="single">단독</option>
        </select></label>
        <label>반복 <input type="number" min="3" step="1" value={repeats} disabled={busy}
          onChange={e => setRepeats(e.target.valueAsNumber || '')} /></label>
        <label>부하 상한 (raw) <input type="number" min="1" max="1000" placeholder="선택" value={limit}
          disabled={busy} onChange={e => setLimit(e.target.value)} /></label>
      </div>
      <div className="btn-row">
        <button className="btn primary" disabled={busy || !setup || !physicalReady || repeats < 3
          || !Number.isInteger(repeats) || (limit !== '' && (+limit <= 0 || +limit > 1000))}
          onClick={() => act('/start', { action: 'trial', setup: setup.id, finger, mode, repeats,
            max_load: limit === '' ? null : +limit })}>실물 시험 시작</button>
        {active && <button className="btn warn" disabled={pending || job.status === 'stopping'}
          onClick={() => act('/stop', {})}>실험 중지</button>}
      </div>
      {!physicalReady && <p className="help">실물 시험은 Serial Desk에서 손 전원 연결과 Servo Enable이 필요하다.</p>}
      {job && <details className="experiment-log" open={job.status === 'failed' || undefined}>
        <summary>{PHASE[job.phase]} · {STATE[job.status]}</summary>
        <pre role="log">{job.logs.join('\n') || '준비 중'}</pre>
      </details>}
      {error && <p role="alert">{error}</p>}
    </Card>
    <Card title="저장 기록 및 관절 예측">
      <div className="btn-row">
        <label>기록 <select value={run?.id ?? ''} onChange={e => setRunId(e.target.value)} disabled={busy}>
          {!run && <option value="">저장 기록 없음</option>}
          {runs.map(item => <option key={item.id}>{item.id}</option>)}
        </select></label>
        <button className="btn" disabled={busy || !run?.observations}
          onClick={() => act('/start', { action: 'learn', run: run.id })}>저장 관측값으로 학습</button>
        <button className="btn" disabled={busy || !run?.model} onClick={activate}>저장 모델 적용</button>
      </div>
      {profile && <>
        <p className="help">{modelEnabled ? '실시간 예측 모델' : '저장 모델'} {profile.run} · {profile.groups.length}개 모터 조합</p>
        <div className="btn-row">
          <button className="btn" onClick={() => { onReplay(null); onModel(profile, true) }}>실시간 관절 예측</button>
          {profile.replays.length > 0 && <select aria-label="검증 기록 재생" value="" onChange={e => {
            if (e.target.value !== '') onReplay(`${ROOT}/replay/${encodeURIComponent(profile.run)}/${e.target.value}`)
          }}>
            <option value="">검증 기록 선택</option>
            {profile.replays.map((item, index) => <option key={index} value={index}>{item.job}</option>)}
          </select>}
          <button className="btn" onClick={() => { onReplay(null); onModel(profile, false) }}>Desk 기준 자세</button>
        </div>
        <table>
          <thead><tr><th>손가락</th><th>관절</th><th>실시간 각도</th><th>검증 RMSE</th></tr></thead>
          <tbody>{Object.entries(Object.fromEntries(profile.groups.flatMap(group =>
            Object.keys(group.joints).map(joint => [`${group.finger}.${joint}`, [group.finger, joint]]))))
            .map(([key, [f, joint]]) => {
              const estimate = prediction?.details?.[f]?.[joint]
              const fit = profile.groups.find(group => group.finger === f && group.joints[joint]).joints[joint]
              return <tr key={key}><td>{FINGERS[f]}</td><td>{joint}</td>
                <td>{estimate ? `${estimate.angle.toFixed(1)}°${estimate.limited ? ' · 운동 제한' : ''}`
                  : prediction?.atHome?.[f] ? '홈 기준 자세' : '—'}</td>
                <td>{(estimate?.rmse ?? fit.held_out_rmse_deg).toFixed(1)}°</td></tr>
            })}
          </tbody>
        </table>
        <p className="help">실측 엔코더가 학습 범위와 교정 조건을 충족하는 관절만 예측한다.</p>
      </>}
    </Card>
  </div>
}
