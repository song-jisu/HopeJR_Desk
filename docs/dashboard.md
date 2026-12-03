# Dashboard · 상태 모니터링

[문서 목록](README.md)

Dashboard는 읽기 전용이다. 상태 카드와 손가락 막대는 최신 텔레메트리에 따라 갱신된다. 서보 조작은 [Robot Control](robot-control.md), 손 조작은 [Hand Control](hand-control.md)에서 실행한다.

| 표시 | 의미 |
| --- | --- |
| Robot, Servo, E-Stop, Current Task | 연결 상태, 서보 활성 상태, 비상 정지 상태, 백엔드의 현재 작업명이다. |
| Arm servos online, Hand servos online | 백엔드가 보고한 팔 7개와 손 16개 서보의 연결 수이다. |
| Max temperature, Max current | 최신 스냅샷에 포함된 모터 온도와 전류 채널의 최댓값이다. |
| Arm 표 | 이름, 버스 ID, 정규화 위치와 속도, 전류 채널 및 온도를 표시한다. |
| Hand Finger State | 손가락별 동작 상태, 평균 모터 위치 막대와 최댓값 전류 채널을 표시한다. 접촉으로 분류되면 막대가 강조된다. |
| Comm delay, packet loss, backend | 백엔드가 제공한 통신 지표와 연결 모드이다. |

## 기술과 계산

React가 `/ws/telemetry`의 최신 스냅샷을 표시한다. 손가락 $f$의 막대 값은 소속 모터 위치 $p_i$의 평균 $\bar p_f=\sum_{i\in f}p_i/n_f$이다. 전류 채널은 $I_{f,\max}=\max_{i\in f}I_i$로 집계한다. 화면의 `mA` 표기는 UI 단위다. 실물 Serial 손의 `current`는 SCS 서보 부하의 절댓값을 담으므로 정량 전류나 접촉력 데이터에는 원시 채널의 의미를 함께 기록한다.

## 연구에서의 활용 범위

실험 전후 연결과 온도를 확인하고 중단 당시 작업을 확인하는 관측 도구이다. 연구에 필요한 타임스탬프와 장기 표본은 [파지 부하 CSV](hand-control.md#파지-부하-기록), [Teaching](teaching.md) 또는 [손 실험](hand-experiment.md)의 기록 기능을 사용한다.

[Dashboard 화면](../frontend/src/pages/Dashboard.jsx) · [텔레메트리 모델](../backend/app/models.py) · [상태 API](../backend/app/routers/dashboard.py)
