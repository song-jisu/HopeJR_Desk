# Calibration · 엔코더 범위와 손 모델 교정

[문서 목록](README.md)

## Range-Finder Calibration

이 화면은 Serial 백엔드에서 열린다. 토크 해제 상태에서는 팔을 지지한다. 팔 관절은 필요한 물리 범위에서 손으로 천천히 움직여 최소·최대 표본을 만든다.

| 버튼·입력 | 역할 |
| --- | --- |
| `Start Calibration (torque off)` | 팔과 손의 구동 토크를 해제하고 새 원시 범위 기록을 시작한다. `Rec min/max`는 현재 기록의 극값이다. |
| `Stop` | 범위 수집을 끝낸다. |
| `Reset ranges` | 현재 세션의 기록 범위를 비운다. 엔코더 랩 또는 일시적 읽기 오류로 `Span`이 비정상적으로 커졌을 때 다시 수집한다. |
| `Save to file` | 현재 Serial 구현에서는 유효하게 기록된 **팔** 최소·최대값을 서보의 위치 제한 레지스터에 저장한다. 다시 읽은 값을 LeRobot 팔 교정 JSON에도 기록한다. 기존 JSON의 최초 백업은 `.bak`이다. 손 서보의 사전 설정 범위는 유지된다. |
| `arm` / `hand` | 표에 표시하는 모터 그룹을 바꾼다. `hand`에서 아래 손 모델 패널을 연다. |
| `Center pose first (half-turn homing)` | 팔의 원시 범위가 엔코더 경계에 걸리는 경우, 다음 시작 시 팔의 중립 위치를 엔코더 중앙으로 정렬한다. `Homing_Offset`을 쓰는 선택 항목이다. |
| `Flip dir` | 팔에서 슬라이더와 엔코더의 방향 매핑 `drive_mode`를 전환한다. 손은 실제 서보의 고정 범위 및 홈 방향으로 처리한다. |

## 손 모델 패널

| 카드와 조작 | 역할 |
| --- | --- |
| Tendon Slack의 MCP·PIP·DIP 입력 | 엄지 모터가 텐던의 유격을 감는 비율을 입력한다. 입력 필드에서 벗어날 때 저장한다. |
| Home Pose 슬라이더 | 실제 홈에서 보이는 손가락 각도를 입력해 기준각 오프셋을 저장한다. 고정된 모터 홈 좌표에 맞춰 계산한다. |
| `Clear offsets (back to model zero)` | 손 관절의 저장 오프셋을 초기화한다. |
| `Show/Hide moment-arm tuning` | 모터별 모멘트 암(mm), 텐던 슬랙(rad), 네 손가락의 radial·ulnar 계수와 spread 계수 입력을 여닫는다. |
| `Capture thumb+index/middle/ring/pinky` | 엄지와 지정 손가락이 맞닿도록 조작한 상태의 모터 위치를 핀치 프리셋으로 저장한다. 인접한 `✕`로 해당 프리셋을 지운다. |
| Contact Samples의 `thumb+…` | 관찰자가 지정한 손가락 접촉을 현재 모터 자세와 함께 표본으로 추가한다. |
| `Download JSON` / `Clear all` | 접촉 표본을 JSON으로 내려받거나 저장 표본을 모두 삭제한다. |

## 기술과 수식

원시 엔코더 값을 $n$으로 두면, 범위 탐색(range finding)은 $n_{\min}=\min_k n_k$와 $n_{\max}=\max_k n_k$를 저장한다. 범위 내 비율은 $p=(n-n_{\min})/(n_{\max}-n_{\min})$이다. 기본 정규화 좌표는 팔에서 $u=200p-100$, 손에서 $u=100p$이다. 팔의 반전 설정은 $u\mapsto-u$로 적용된다. 12비트 팔 엔코더에서 위치 차이 $\Delta n$은 모터 회전각 $2\pi\Delta n/4096$에 대응한다. 교정된 모터 홈과 화면상의 물리 관절 기준각은 별도로 저장한다.

손 모델의 기준 오프셋은 $\theta_{\mathrm{off}}=\theta_{\mathrm{model}}(q_{\mathrm{home}})-\theta_{\mathrm{measured}}(n_{\mathrm{home}})$이다. 지정한 홈 관절각을 모터 좌표로 역변환해 측정한 홈 모터각과의 차이를 적용한다. 텐던 유격과 MCP 식은 [Hand Control](hand-control.md#텐던-기구와-수식)을 참고한다.

## 연구에서의 활용 범위

동일한 백분율 입력을 실험 간 비교하려면 원시 교정 범위와 방향을 같이 저장해야 한다. 접촉 샘플은 지정한 두 손가락이 닿은 조합의 관찰 라벨로 활용할 수 있다. 슬랙, 홈 기준 및 구동 게인으로 모델의 시작 자세와 운동 근사를 조정하고, RGB-D 관측으로 별도 검증한다.

[Calibration 화면](../frontend/src/pages/Calibration.jsx) · [손 모델 패널](../frontend/src/pages/HandSetup.jsx) · [Serial 교정 저장](../backend/app/backends/serial_bus.py) · [엔코더 매핑](../backend/app/hardware.py)
