# Robot Control · 실물 로봇 조작

[문서 목록](README.md)

| 버튼·입력 | 역할 |
| --- | --- |
| `Servo Enable` | 서보를 활성화한다. Serial에서는 현재 원시 엔코더 위치를 먼저 목표로 기록하고 토크를 켜 현재 자세를 잡는다. |
| `Servo Disable` | 서보 토크를 끈다. 팔은 중력으로 처질 수 있으므로 자세를 지지한 상태에서 실행한다. |
| `Home Position` | 팔은 현재 교정 범위에서 원시 엔코더 중앙값 약 2048을 대응시킨 목표로, 손은 모터별 홈으로 보낸다. 목표는 설정된 명령 범위로 제한된다. |
| `Joint Reset` | 현재 구현에서 `Home Position`과 같은 홈 동작이다. |
| `■ EMERGENCY STOP` | 비상 정지 상태로 전환한다. Serial에서는 서보 토크 해제가 수반된다. |
| `Recover` | 비상 정지 상태를 해제한다. 이어서 서보 상태를 확인한 후 구동한다. |
| `Arm Joint Jog` 슬라이더 | 어깨 피치·요·롤, 팔꿈치 굽힘, 손목 롤·요·피치에 각각 정규화 위치 목표 `−100…100`을 보낸다. 화면 숫자는 명령값이다. |

## 기술과 수식

명령은 `/api/control` 아래 REST API를 거쳐 RobotManager에 전달된다. 사용자 명령 $u$는 설정값으로 $u_c=\operatorname{clip}(u,u_{\min},u_{\max})$로 제한한다. Serial 백엔드는 slew rate 제한과 서보 내장 가속도·속도 프로파일을 사용한다. 내부 목표 $o$의 증분은 $o_{k+1}=o_k+\operatorname{clip}(u_c-o_k,-r\Delta t,r\Delta t)$ 형태이다. 여기서 $r$은 모터 명령이 변하는 최대 속도이다. 정규화 위치와 원시 엔코더의 변환은 [Calibration](calibration.md)을 참고한다.

## 연구에서의 활용 범위

초기 자세를 바꾸고 관절별 입력을 직접 반복할 수 있어 구동 범위와 동작 방향을 확인하는 데 사용한다. 명령 이력과 실제 이동은 각각 `command`, `goal`, `position`을 구분해 분석한다. 관절 응답을 체계적으로 측정하는 자동 왕복 시험은 [손 실험](hand-experiment.md) 또는 [팔 중력 식별](admittance.md#중력-모델과-검증)에서 다룬다.

[Robot Control 화면](../frontend/src/pages/Control.jsx) · [제어 API](../backend/app/routers/control.py) · [Serial 백엔드](../backend/app/backends/serial_bus.py)
