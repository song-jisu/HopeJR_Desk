# 시스템 구조와 공통 3D 패널

[문서 목록](README.md)

## 기술 구성

```mermaid
flowchart LR
    U["React / Vite UI"] -->|"REST 명령"| M["FastAPI / RobotManager"]
    M -->|"WebSocket 텔레메트리"| U
    M <-->|"정규화 명령 / 피드백"| B["Mock · Serial · ROS2"]
    B <-->|"선택한 실물 연결"| R["7축 팔 · 16모터 텐던 손"]
    C["단일 RGB-D 카메라"] --> E["배치 · 촬영 · 메시 정합 · 학습"]
    M -->|"작업 시작과 상태"| E
    E -->|"모델과 검증 기록"| U
    U --> V["Three.js / URDF 3D 뷰"]
```

| 계층 | 구현과 역할 |
| --- | --- |
| 화면 | React와 Vite가 탭, 제어 입력, 상태 표시를 제공한다. Three.js와 URDF Loader가 로봇을 그린다. |
| 서버 | FastAPI, Uvicorn, Pydantic으로 명령과 상태 API를 제공한다. RobotManager가 피드백, 운영 상태, 기록을 관리한다. |
| 통신 | `serial`은 LeRobot과 Feetech 서보 버스를 사용한다. `ros`는 ROS2 브리지 경로를 사용한다. `mock`은 화면·API 개발용 모의 백엔드이다. |
| 영상과 분석 | 브라우저의 MediaPipe는 사람 손을 추적한다. 로봇 손의 RGB-D 실험은 별도 Python 경로에서 RealSense, OpenCV, NumPy와 URDF 메시를 사용한다. |

일반 명령은 REST, 주기적 모터 상태는 WebSocket `/ws/telemetry`를 거친다. 텔레메트리 기본 설정은 20 Hz이며 서보 버스 읽기·갱신 주기와 구분한다. 모드별 연결은 [백엔드 안내](../backend/README.md)를 따른다.

## 3D 패널 조작

| 조작 | 역할 |
| --- | --- |
| 드래그 / 스크롤 | 관찰 카메라를 회전 / 확대·축소한다. |
| `sim` | 7개 팔 슬라이더로 모터 좌표를 입력하고 3D 관절각을 확인한다. `all → 0`은 모의 입력을 초기화한다. |
| `guide` | 교시의 자유 구동 방식과 관절별 중력 추정값을 표시한다. 제어 세션은 왼쪽 Teaching 또는 Admittance 탭에서 시작한다. |
| `mass` | 중력 추정값과 모터 피드백을 표시한다. 각 링크의 질량 슬라이더와 숫자 입력은 서버의 링크 파라미터에 저장된다. 두 값의 단위와 의미를 [Configuration](configuration.md)에서 확인한다. |
| `tune` | 3D 관절별 `offset°`, `inv`, 현재 각도를 확인한다. `reset defaults`는 뷰의 초기 매핑을 복원한다. 실물 엔코더 교정과 명령 방향은 Calibration에서 설정한다. |
| `Third-party licenses` | 배포 화면의 [제3자 고지](../frontend/public/THIRD_PARTY_NOTICES.txt)를 연다. |
| 손가락 실험 재생 · 모델 비교 | 실험 주소에서 표시된다. [재생 조작](hand-experiment.md#검증-재생과-모델-비교)을 따른다. |

3D 뷰는 팔의 실측 좌표 $u\in[-100,100]$을 교정 범위에서 원시 위치 $n=n_{\min}+(u+100)(n_{\max}-n_{\min})/200$으로 환산한다. 뷰의 각도는 $\theta=s\,2\pi(n-2047)/4096+\theta_{\mathrm{off}}$로 계산한다. $s\in\{-1,1\}$에는 축 방향과 `inv`가 반영된다. 교정 자료가 없으면 URDF 관절 범위에 선형 매핑한다. 링크 자세는 URDF 트리의 순기구학(forward kinematics)으로 계산한다. 백엔드의 중력 추정은 별도의 관절 기준과 좌표 변환을 사용한다.

손 표시는 저장 기준 자세, 일부 실측과 기준 자세의 조합, 실시간 센서 기반 추정, 시험 모델 또는 재생 데이터에 따라 달라진다. 실험 모델은 조건을 만족하는 관절의 **표시 각도**를 갱신한다.

## 연구에서의 활용 범위

실물 모터 명령부터 엔코더, 관절각 추정, 3D 재생까지의 경로를 같은 시스템에서 비교할 수 있다. 뷰의 `sim`은 좌표 변환과 기구 자세를 확인하는 기능이다. 단일 카메라 배치와 텐던 규칙 검증에 사용한 합성 실험은 별도 스크립트에 있다.

[앱과 탭 구성](../frontend/src/App.jsx) · [3D 뷰](../frontend/src/RobotViewer.jsx) · [RobotManager](../backend/app/manager.py) · [텔레메트리 경로](../backend/app/routers/ws.py)
