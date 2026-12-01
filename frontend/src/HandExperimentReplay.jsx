import React, { useEffect, useMemo, useState } from 'react'

const vector = (value, length) => Array.isArray(value) && value.length === length && value.every(Number.isFinite)
const observableVector = (value, length) => Array.isArray(value) && value.length === length
  && value.every(x => x === null || Number.isFinite(x))
const formatAngles = (values, sources, missing = '미관측') => values.map((angle, i) => angle === null ? missing
  : `${angle.toFixed(1)}°${sources?.[i] === 'kinematic_inference' ? ' (연결 구조 추정)' : ''}`).join(' / ')
const loadLabels = { stable: '부하 안정', transition: '전이 구간', load_change: '막힘 후보', limited: '운동 제한 적용' }
const fingers = ['thumb', 'index', 'middle', 'ring', 'pinky']
const fingerLabels = { thumb: '엄지', index: '검지', middle: '중지', ring: '약지', pinky: '소지' }
const angleKeys = finger => finger === 'thumb' ? ['cmc', 'mcp', 'pip', 'dip'] : ['mcp_flex', 'mcp_spread', 'pip', 'dip']

function validComparison(data) {
  const entries = Object.entries(data.joints ?? {})
  return entries.length > 0 && entries.every(([joint, group]) => {
    const models = Object.entries(group.models ?? {})
    return ['pip', 'dip'].includes(joint) && vector(group.encoder_range_pct, 2)
      && group.encoder_range_pct[0] >= 0 && group.encoder_range_pct[0] < group.encoder_range_pct[1]
      && group.encoder_range_pct[1] <= 100 && Number.isFinite(group.reference_pct)
      && models.length >= 2 && models.every(([finger, fit]) =>
        fingers.includes(finger) && [
          fit.intercept_deg, fit.slope_deg_per_pct_point, fit.held_out_rmse_deg,
        ].every(Number.isFinite))
  })
}

function validHandReplay(data) {
  const validPose = pose => pose && Object.entries(pose).every(([finger, angles]) =>
    fingers.includes(finger) && angles && Object.entries(angles).every(([joint, value]) =>
      angleKeys(finger).includes(joint) && Number.isFinite(value)))
  const validFrame = f => validPose(f.predicted) && validPose(f.ungated) && validPose(f.observed)
    && (f.base == null || validPose(f.base))
    && f.limited && Object.entries(f.limited).every(([finger, joints]) =>
      fingers.includes(finger) && Array.isArray(joints) && joints.every(j => angleKeys(finger).includes(j)))
  const reference = data.thumb_cmc_reference
  return (reference == null || (Number.isFinite(reference.encoder_count) && Number.isFinite(reference.angle_deg)))
    && Number.isFinite(data.step_s) && data.step_s > 0 && Array.isArray(data.clips)
    && data.clips.length > 0 && data.clips.every(c => typeof c.label === 'string'
      && Array.isArray(c.frames) && c.frames.length > 0 && c.frames.every(validFrame))
}

export default function HandExperimentReplay({ poseRef, source = null, resetToken = 0, liveModel = false }) {
  const [recording, setRecording] = useState(null)
  const [comparison, setComparison] = useState(null)
  const [joint, setJoint] = useState('pip')
  const [encoder, setEncoder] = useState(50)
  const [clipIndex, setClipIndex] = useState(0)
  const [frameIndex, setFrameIndex] = useState(0)
  const [display, setDisplay] = useState('observed')
  const [playing, setPlaying] = useState(false)
  const [error, setError] = useState('')
  const clip = recording?.clips[clipIndex]
  const frame = clip?.frames[frameIndex]
  const wholeHand = recording?.format === 'hopejr-desk-hand-load-replay-v1'
  const loadExperiment = wholeHand || recording?.experiment === 'load_dynamics'
  const hasBaseline = useMemo(() => clip?.frames.some(f => wholeHand
    ? f.base && Object.keys(f.base).length : f.base?.some(Number.isFinite)), [clip, wholeHand])
  const live = ['live', liveModel ? '실시간 예측' : '실시간 Desk']
  const baseline = hasBaseline ? [['base', '기록 기준 자세']] : []
  const playbackModes = loadExperiment
    ? [...baseline, ['observed', 'RGB-D 관측'], ['predicted', '부하 반영'], ['ungated', '부하 미사용'], live]
    : [...baseline, ['observed', 'RGB-D 관측'], ['predicted', '식별 모델'], live]
  const group = comparison?.joints[joint]
  const fittedAngles = useMemo(() => group && Object.fromEntries(Object.entries(group.models).map(([finger, fit]) => [
    finger, fit.intercept_deg + fit.slope_deg_per_pct_point * (encoder - group.reference_pct),
  ])), [encoder, group])

  useEffect(() => {
    let base = null, pose = null
    if (fittedAngles) {
      pose = Object.fromEntries(Object.entries(fittedAngles).map(([finger, angle]) => [
        finger, { [joint]: angle },
      ]))
    } else if (frame && display !== 'live' && wholeHand) {
      base = frame.base
      pose = frame[display] ?? {}
    } else if (frame && display !== 'live') {
      const finger = recording.finger
      base = { [finger]: Object.fromEntries(angleKeys(finger).map((key, i) => [key, frame.base[i]])) }
      pose = display === 'base' ? base : {
        [finger]: Object.fromEntries(recording.joints.map((key, i) => [key, frame[display][i]])),
      }
    }
    poseRef.current = pose && { pose, base, thumbCmcReference: wholeHand ? recording.thumb_cmc_reference : null }
    return () => { poseRef.current = null }
  }, [display, fittedAngles, frame, joint, poseRef, recording, wholeHand])

  useEffect(() => {
    if (!playing || display === 'live' || !clip) return
    const timer = setInterval(() => {
      setFrameIndex(index => (index + 1) % clip.frames.length)
    }, recording.step_s * 1000)
    return () => clearInterval(timer)
  }, [clip, display, playing, recording])

  useEffect(() => {
    if (!playing || !group) return
    const [low, high] = group.encoder_range_pct
    const distance = high - low
    const start = performance.now()
    const timer = setInterval(() => {
      const phase = ((performance.now() - start) * .008) % (2 * distance)
      setEncoder(low + Math.min(phase, 2 * distance - phase))
    }, 1000 / 30)
    return () => clearInterval(timer)
  }, [group, playing])

  function loadRecording(data) {
    try {
      if (data.format === 'hopejr-hand-model-comparison-v1') {
        if (!validComparison(data)) throw new Error('비교할 손가락 모델 또는 공통 입력 범위가 없다.')
        const selected = Object.keys(data.joints)[0]
        setRecording(null)
        setComparison(data)
        setJoint(selected)
        setEncoder(data.joints[selected].reference_pct)
        setPlaying(false)
        setError('')
        return
      }
      if (['hopejr-desk-middle-replay-v1', 'hopejr-desk-finger-replay-v2'].includes(data.format)) {
        data = {
          ...data, format: 'hopejr-desk-finger-replay-v3', finger: data.finger ?? 'middle',
          motors: [data.motor ?? 'middle_pip_dip'], joints: ['pip', 'dip'],
          clips: data.clips.map(c => ({
            ...c, frames: c.frames.map(f => ({
              ...f, base: [...f.mcp, ...f.observed], motor_percent: [f.motor],
            })),
          })),
        }
      }
      const wholeHandPlayback = data.format === 'hopejr-desk-hand-load-replay-v1'
      const loadPlayback = wholeHandPlayback || data.experiment === 'load_dynamics'
      const valid = wholeHandPlayback ? validHandReplay(data)
        : data.format === 'hopejr-desk-finger-replay-v3' && fingers.includes(data.finger)
        && Array.isArray(data.motors) && data.motors.length > 0 && data.motors.every(m => typeof m === 'string')
        && Array.isArray(data.joints) && data.joints.length > 0
        && new Set(data.joints).size === data.joints.length
        && data.joints.every(j => angleKeys(data.finger).includes(j))
        && Number.isFinite(data.step_s) && data.step_s > 0 && Array.isArray(data.clips)
        && data.clips.length > 0 && data.clips.every(c => typeof c.label === 'string'
          && Array.isArray(c.frames) && c.frames.length > 0
          && c.frames.every(f => vector(f.motor_percent, data.motors.length)
            && (loadPlayback ? observableVector(f.observed, data.joints.length) && observableVector(f.base, 4)
              && observableVector(f.predicted, data.joints.length) && observableVector(f.ungated, data.joints.length)
              && vector(f.load_raw, data.motors.length)
              && Number.isFinite(f.load_score) && Object.hasOwn(loadLabels, f.load_state)
              : vector(f.observed, data.joints.length) && vector(f.predicted, data.joints.length) && vector(f.base, 4))))
      if (!valid) throw new Error('재생할 손가락 관측·예측 구간이 파일에 없다.')
      setComparison(null)
      setRecording(data)
      setClipIndex(0)
      setFrameIndex(0)
      const first = data.clips[0].frames[0]
      setDisplay(wholeHandPlayback ? (first.base ? 'base' : 'live')
        : first.base.some(Number.isFinite) ? 'base' : 'live')
      setPlaying(false)
      setError('')
    } catch (err) {
      setError(err.message)
    }
  }

  useEffect(() => {
    setPlaying(false)
    setRecording(null)
    setComparison(null)
    setError('')
    if (!source) return
    const abort = new AbortController()
    fetch(source, { signal: abort.signal, cache: 'no-store' }).then(response => {
      if (!response.ok) throw new Error('검증 재생 파일을 불러올 수 없다.')
      return response.json()
    }).then(data => {
      if (!abort.signal.aborted) loadRecording(data)
    }).catch(err => {
      if (!abort.signal.aborted) setError(err.message)
    })
    return () => abort.abort()
  }, [source, resetToken])

  async function open(event) {
    const file = event.target.files?.[0]
    if (!file) return
    try {
      loadRecording(JSON.parse(await file.text()))
    } catch (err) {
      setError(err.message)
    } finally {
      event.target.value = ''
    }
  }

  return <div style={{ padding: 8 }}>
    <label>손가락 실험 재생 · 모델 비교 <input type="file" accept=".json" onChange={open} /></label>
    {error && <div role="alert">{error}</div>}
    {group && <>
      <div className="btn-row">
        <select aria-label="비교 관절" value={joint} onChange={event => {
          const selected = event.target.value
          setJoint(selected)
          setEncoder(comparison.joints[selected].reference_pct)
          setPlaying(false)
        }}>
          {Object.keys(comparison.joints).map(key => <option key={key} value={key}>{key.toUpperCase()}</option>)}
        </select>
        <button className="btn" onClick={() => setPlaying(value => !value)}>
          {playing ? '멈춤' : '동일 입력 왕복'}
        </button>
      </div>
      <label>공통 엔코더 입력 {encoder.toFixed(1)}%
        <input type="range" min={group.encoder_range_pct[0]} max={group.encoder_range_pct[1]}
          step=".01" value={encoder} onChange={event => { setPlaying(false); setEncoder(Number(event.target.value)) }} />
      </label>
      <table>
        <thead><tr><th>손가락</th><th>예측 °</th><th>기준각 °</th><th>기울기 °/%p</th><th>검증 RMSE °</th></tr></thead>
        <tbody>{Object.entries(group.models).map(([finger, fit]) => <tr key={finger}>
          <td>{fingerLabels[finger]}</td><td>{fittedAngles[finger].toFixed(1)}</td>
          <td>{fit.intercept_deg.toFixed(1)}</td>
          <td>{fit.slope_deg_per_pct_point.toFixed(2)}</td><td>{fit.held_out_rmse_deg.toFixed(1)}</td>
        </tr>)}</tbody>
      </table>
      <div className="help">선형 비교 모델 · 기준 {group.reference_pct.toFixed(1)}% · 공통 기록 범위 {group.encoder_range_pct.map(x => x.toFixed(1)).join('–')}%</div>
    </>}
    {clip && <>
      <select aria-label="검증 구간" value={clipIndex} onChange={event => {
        setClipIndex(Number(event.target.value))
        setFrameIndex(0)
        setPlaying(false)
      }}>
        {recording.clips.map((c, index) => <option key={index} value={index}>{c.label}</option>)}
      </select>
      <div className="btn-row">
        {playbackModes.map(([id, name]) =>
          <button key={id} className={'btn ' + (display === id ? 'primary' : '')}
            onClick={() => setDisplay(id)}>{name}</button>)}
        <button className="btn" disabled={display === 'live'}
          onClick={() => setPlaying(value => !value)}>{playing ? '멈춤' : '재생'}</button>
      </div>
      <input type="range" aria-label="재생 위치" min={0} max={clip.frames.length - 1}
        value={frameIndex} onChange={event => { setPlaying(false); setFrameIndex(Number(event.target.value)) }} />
      {wholeHand ? <div className="help">
        <div>손가락별 별도 시험을 합성한 재생 · 엄지는 엔코더 기반 자세</div>
        {recording.thumb_cmc_reference && <div>엄지 CMC 기준각 {recording.thumb_cmc_reference.angle_deg}° · 시작 구간 RGB 윤곽 적합</div>}
        <div>{display === 'live' ? 'Desk 현재 자세' : Object.keys(frame[display] ?? {})
          .map(finger => fingerLabels[finger]).join(' · ') || '관측된 관절 없음'}</div>
        {Number.isFinite(frame[display]?.thumb?.cmc) && <div>엄지 CMC {frame[display].thumb.cmc.toFixed(1)}°</div>}
        {display === 'predicted' && Object.keys(frame.limited).length > 0 && <div>운동 제한 {Object.entries(frame.limited)
          .map(([finger, joints]) => `${fingerLabels[finger]} ${joints.join(' / ')}`).join(' · ')}</div>}
      </div> : <div className="help">
        {fingerLabels[recording.finger]} · {recording.motors.map((m, i) => `${m} ${frame.motor_percent[i].toFixed(1)}%`).join(' · ')}
        <div>{recording.joints.join(' / ')} · 관측 {formatAngles(frame.observed, frame.angle_sources)} ·
          예측 {formatAngles(display === 'ungated' ? frame.ungated : frame.predicted, undefined, '적합 범위 밖')}</div>
        {loadExperiment && <div>{loadLabels[frame.load_state === 'limited' && display !== 'predicted'
          ? 'load_change' : frame.load_state]} · 부하 이탈 {frame.load_score.toFixed(2)}
          {display === 'predicted' && frame.limited_joints?.length > 0 && ` · ${frame.limited_joints.join(' / ')} 제한`}
          {' · Present_Load '}{frame.load_raw.join(' / ')}</div>}
      </div>}
    </>}
  </div>
}
