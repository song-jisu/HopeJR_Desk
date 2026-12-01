# RGB-D 기반 텐던 구동 로봇 손의 동작 모델 식별 및 파지 실험 소프트웨어

소프트웨어 등록 제출본이다.

[`submission-files.txt`](submission-files.txt)는 저장소 루트 기준의 제출 파일 목록이다. Desk의 **손 실험** 화면은 RGB-D 카메라 배치, 실물 모터 시험, 관절 추정, 모델 학습, 실시간 관절 예측 및 검증 재생을 이어서 실행한다. 이 화면과 명령줄 도구가 같은 실험 코드를 사용한다.

| 구성 | 제출 범위 |
|---|---|
| Desk | `frontend/src/`, npm 설치·빌드 설정, MediaPipe 모델·WASM과 [제3자 고지](../frontend/public/THIRD_PARTY_NOTICES.txt), FastAPI 소스와 실행 스크립트 |
| 기본 모델 | `backend/hand_reference.json`, `backend/link_params.json`, `backend/identification/`의 분석 코드, 계수 및 팔 적합 입력 CSV·JSON |
| 손 실험 | `test/hand_identification/`의 배치·촬영·관절 추정·적합·검증·재생 생성 코드와 요구 패키지, 설정 예시 |
| 구조도 | [제목 포함 벡터 PDF](../figures/tendon-hand-experiment-architecture.pdf), [편집본 PNG](../figures/tendon-hand-experiment-architecture_edited.png) |
| 별도 설치·입력 | `.venv`, `node_modules`, HopeJR URDF·메시, ROS2 작업공간 및 `teleop_server.py`, 카메라 배치 결과와 `runs/`의 실측 RGB-D·로그 |

저장소 루트에서 목록 그대로 소스 압축본을 만든다.

```bash
tar -czf tendon_hand_experiment_submission.tar.gz -T registration/submission-files.txt
```

신청 기관 명의는 소속 기관의 저작권 귀속 절차를 확인해 기재한다. HopeJR 모델, `hopejr_real_bridge` 또는 기존 `teleop_server.py`를 제출본에 추가하거나 다른 사용자에게 제공할 때는 해당 파일에 적용되는 이용·재배포 조건을 먼저 확인한다. 허용 범위와 출처는 사용하는 파일 버전과 함께 기록한다.

## 설치 및 실행

아래 명령은 Ubuntu·WSL과 Python 3.12 기준이며, 소스 압축을 풀고 프로젝트 루트에서 실행한다. Mock Desk만 실행할 경우 첫 번째 pip 명령의 요구 파일을 `backend/requirements.txt`로 지정할 수 있다.

```bash
python3.12 -m venv .venv
.venv/bin/python -m pip install -r test/hand_identification/requirements.txt
npm --prefix frontend ci
npm --prefix frontend run build
```

프런트엔드 빌드의 `frontend/dist/THIRD_PARTY_NOTICES.txt`는 브라우저에서 내려받을 수 있으며 Desk 하단에서도 열 수 있다. 실물 Serial 모드는 카메라가 연결된 Linux 환경에서 `.venv/bin/python -m pip install 'lerobot[feetech]==0.6.1'`로 서보 의존성을 추가한다. [장치 경로와 Serial 설정](../README.md#real-robot--serial-mode-simplest-no-ros2)

Desk를 로컬에서 확인하려면 다음 두 명령을 각각 다른 터미널에서 실행한다. 실물 Serial 시험은 첫 명령의 `HOPEJR_BACKEND=mock`을 `HOPEJR_BACKEND=serial`로 바꾼다.

```bash
HOPEJR_BACKEND=mock .venv/bin/python -m uvicorn app.main:app --app-dir backend --host 127.0.0.1 --port 8000
```

```bash
npm --prefix frontend run dev -- --host 127.0.0.1
```

`http://localhost:5173/?hand-experiment=1`에서 Desk를 연다. ROS2 모드를 사용하는 경우 기존 ROS2 환경에서 대응하는 서보 드라이버와 상태 발행기를 별도로 실행한다. Desk의 ROS 통신 코드와 제어 토픽은 [백엔드 안내](../backend/README.md)에 있다.

## 로컬 로봇 모델

3D 뷰어와 RGB-D 메시 정합은 다음 위치에서 모델을 찾는다. 이용 권한을 확보한 호환 패키지를 설치한다. 통합 URDF의 `package://` 참조, DAE와 같은 파일명의 시각화 OBJ, 충돌 STL을 함께 유지한다. Desk의 서버는 `/assets`에서 이 폴더를 브라우저에 제공한다.

```text
ros2_ws/src/
├── hopejr_right_arm_description/urdf/hopejr_right_arm.urdf
├── hopejr_arm_description/meshes/{visual,collision}/
└── hopejr_hand_description/meshes/{visual,collision}/
```

모델이 준비되면 다음 명령으로 RealSense 연결 없이 손바닥 배치 윤곽을 PNG로 확인할 수 있다.

```bash
.venv/bin/python test/hand_identification/placement.py --preview /tmp/hopejr-placement.png
```

## 실험부터 재생까지

1. `http://localhost:5173/?hand-experiment=1`의 **손 실험**에서 **카메라 열기**를 누른다. 실제 손바닥에 노란 윤곽을 맞추고 화면에서 저장한다. 기존에 저장한 배치도 선택할 수 있다.
2. 실물 Serial Desk에서 Servo Enable을 누른 뒤 손 실험의 **실물 시험 시작**을 누른다. 선택한 모터 시험을 끝내면 RGB-D 관절 추정, 모델 학습 및 검증을 실행하고 생성된 모델을 실시간 관절 예측에 적용한다.
3. **저장 관측값으로 학습**은 RGB-D에서 관절 추정까지 완료된 이전 기록을 사용한다. **검증 기록 선택**은 저장된 결과를 재생한다. 화면을 다시 열면 Desk 기준 자세부터 표시하고, 이전 학습값은 **저장 모델 적용**으로 켤 수 있다. 실시간 표에는 학습 범위 안이고 모터 교정이 일치하는 관절의 예측값과 홀드아웃 RMSE를 표시한다. 홈에 정지한 손가락과 예측이 없는 관절은 Desk 기준 모델의 자세를 사용한다.

### 명령줄 실행

1. `.venv/bin/python test/hand_identification/placement.py`를 실행하고, 화면에 표시되는 로컬 주소에서 손바닥 배치를 저장한다. 이 JSON이 촬영 영상과 로봇 모델을 맞추는 기준이다.
2. Serial Desk를 실행한 상태에서 `.venv/bin/python test/hand_identification/hardware_trial.py --finger all`로 시험 구간을 확인한다. 실물 기록을 시작할 때 `--execute`를 추가한다. 각 시험은 RGB-D와 모터 기록을 남기고, `mesh_track.py`로 관절을 추정한 후 `fit.py`와 `load_dynamics.py`로 모델을 적합·검증한다.
3. Desk의 실험 화면에서 **Choose File**로 생성된 `desk_replay*.json`을 연다. 전체 손을 보려면 `load_dynamics.py RUN_DIR`로 실행 폴더 전체의 부하 모델을 모으고, `hand_load_replay.py RUN_DIR`으로 전체 손 재생 파일을 생성한다. 각 스크립트는 같은 Python 환경을 사용한다.

기존 실험을 옮겨 재분석할 때는 배치 JSON, 시험별 `protocol.json`, `trials/`의 RGB-D·모터 기록을 함께 옮긴다. `hardware_trial.py RUN_DIR --analyze-only --setup SETUP_JSON`에서 옮긴 경로를 지정한다. 엄지 CMC 기준각을 별도로 보정한 실행이라면 `load_analysis/thumb_cmc_reference.json`도 함께 옮겨야 전체 손 재생 파일에 같은 기준각이 적용된다. 이미 생성된 재생 JSON은 Desk에서 바로 열 수 있다. [실험 도구 상세 안내](../test/hand_identification/README.md)
