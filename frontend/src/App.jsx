import React, { useEffect, useRef, useState, useCallback } from 'react'
import { connectTelemetry } from './api.js'
import { Pill } from './components.jsx'
import RobotViewer from './RobotViewer.jsx'
import HandExperimentReplay from './HandExperimentReplay.jsx'
import HandExperimentWorkbench from './HandExperimentWorkbench.jsx'
import { createHandPredictor } from './handExperimentModel.js'
import HandLoadRecorder from './HandLoadRecorder.jsx'
import Dashboard from './pages/Dashboard.jsx'
import Control from './pages/Control.jsx'
import Hand from './pages/Hand.jsx'
import Config from './pages/Config.jsx'
import Calibration from './pages/Calibration.jsx'
import Teaching from './pages/Teaching.jsx'
import Admittance from './pages/Admittance.jsx'
import Logs from './pages/Logs.jsx'

const NAV = [
  { id: 'dashboard', icon: '▤', label: 'Dashboard' },
  { id: 'control', icon: '⛭', label: 'Robot Control' },
  { id: 'hand', icon: '✋', label: 'Hand Control' },
  { id: 'teaching', icon: '🖐', label: 'Teaching' },
  { id: 'admittance', icon: '🤝', label: 'Admittance' },
  { id: 'calibration', icon: '📏', label: 'Calibration' },
  { id: 'config', icon: '⚙', label: 'Configuration' },
  { id: 'logs', icon: '☰', label: 'Logs' },
]

const SUBTITLE = {
  dashboard: 'Real-time robot state monitoring',
  control: 'Servo, homing, jog & emergency stop',
  hand: 'Finger control, grip patterns & contact detection',
  teaching: 'Hand-guiding: move the arm by hand, record & replay',
  admittance: 'Gravity-compensated guiding: servos powered, the arm follows your push',
  calibration: 'Range-finder: backdrive joints to record min/max',
  config: 'Per-servo limits and home offsets',
  logs: 'Event & error history',
  experiment: 'RGB-D 배치, 모터 시험, 모델 학습 및 관절 예측',
}

export default function App() {
  const showHandReplay = new URLSearchParams(window.location.search).get('hand-experiment') === '1'
  const [page, setPage] = useState(showHandReplay ? 'experiment' : 'dashboard')
  const [snap, setSnap] = useState(null)
  const [link, setLink] = useState('connecting')
  const snapRef = useRef(null)   // latest snapshot for the 3D viewer (no re-render)

  const handReplayRef = useRef(null)
  const handLoadSampleRef = useRef(null)
  const handPredictionRef = useRef(null)
  const predictor = useRef(null)
  const runtime = useRef({ calibration: {}, home: {} })
  const [profile, setProfile] = useState(null)
  const [modelEnabled, setModelEnabled] = useState(false)
  const [replaySource, setReplaySource] = useState(null)
  const [replayReset, setReplayReset] = useState(0)
  const selectReplay = useCallback(url => {
    setReplaySource(url)
    setReplayReset(count => count + 1)
  }, [])
  const saveCalibration = useCallback((calibration, home) => {
    runtime.current = { calibration, home }
  }, [])
  const configureModel = useCallback((profile, enabled) => {
    setProfile(profile)
    setModelEnabled(enabled)
  }, [])
  const nav = showHandReplay ? [...NAV, { id: 'experiment', icon: '◫', label: '손 실험' }] : NAV

  useEffect(() => {
    predictor.current = modelEnabled && profile ? createHandPredictor(profile) : null
    handPredictionRef.current = null
  }, [profile, modelEnabled])

  useEffect(() => connectTelemetry((s) => {
    snapRef.current = s
    const { calibration, home } = runtime.current
    handPredictionRef.current = predictor.current?.(s, calibration, home) ?? null
    handLoadSampleRef.current?.(s)
    setSnap(s)
  }, state => {
    if (state !== 'connected') handPredictionRef.current = null
    setLink(state)
  }), [])

  const st = snap?.status
  return (
    <div className="app">
      <div className="topbar">
        <div className="brand">Hope<span>JR</span> Desk</div>
        <div className="spacer" />
        <Pill on={link === 'connected'}>{link === 'connected' ? 'Backend live' : 'Reconnecting'}</Pill>
        <Pill on={st?.connected}>{st?.connected ? 'Robot' : 'No robot'}</Pill>
        <Pill on={st?.servo_enabled}>Servo {st?.servo_enabled ? 'ON' : 'OFF'}</Pill>
        <Pill on={st?.estop ? 'warn' : true}>{st?.estop ? 'E-STOP' : 'Ready'}</Pill>
        <span className="pill">{st?.mode || '—'}</span>
      </div>

      <div className="sidebar">
        {nav.map(n => (
          <button key={n.id} className={`nav-item ${page === n.id ? 'active' : ''}`} onClick={() => setPage(n.id)}>
            <span className="nav-icon">{n.icon}</span>{n.label}
          </button>
        ))}
      </div>

      <div className="content">
        <h1 className="page-title">{nav.find(n => n.id === page).label}</h1>
        <p className="page-sub">{SUBTITLE[page]}</p>
        {page === 'dashboard' && <Dashboard snap={snap} />}
        {page === 'control' && <Control snap={snap} />}
        {showHandReplay && <div hidden={page !== 'hand'}>
          <HandLoadRecorder snap={snap} connection={link} sampleRef={handLoadSampleRef} />
        </div>}
        {showHandReplay && <div hidden={page !== 'experiment'}>
          <HandExperimentWorkbench physicalReady={Boolean(link === 'connected' && st?.mode === 'serial'
            && st.servo_enabled && st.connected && st.comm_ok && st.hand_online && !st.estop)}
          profile={profile} modelEnabled={modelEnabled} prediction={handPredictionRef.current} onModel={configureModel}
          onCalibration={saveCalibration} onReplay={selectReplay} />
        </div>}
        {page === 'hand' && <Hand snap={snap} />}
        {page === 'teaching' && <Teaching />}
        {page === 'admittance' && <Admittance snap={snap} />}
        {page === 'calibration' && <Calibration snap={snap} />}
        {page === 'config' && <Config />}
        {page === 'logs' && <Logs />}
      </div>

      <div className="rightpanel">
        <div className="rp-title">3D · {st?.mode || '—'} · {{
          reference: '저장 기준 자세', mock: '모의 자세', partial: '실측 + 기준 자세',
          telemetry: '실시간',
        }[snap?.hand_joints?.display_source] ?? '연결 대기'}</div>
        <div className="rp-viewer"><RobotViewer snapRef={snapRef} handReplayRef={handReplayRef}
          handPredictionRef={handPredictionRef} /></div>
        {showHandReplay && <HandExperimentReplay poseRef={handReplayRef} source={replaySource}
          resetToken={replayReset} liveModel={modelEnabled} />}
        <div className="rp-foot help">
          Arm joints follow telemetry (normalized → URDF limits). Drag to orbit · scroll to zoom.
          {' · '}<a href={`${import.meta.env.BASE_URL}THIRD_PARTY_NOTICES.txt`}>Third-party licenses</a>
        </div>
      </div>
    </div>
  )
}
