# HopeJR Desk 등록 제출본

[`submission-files.txt`](submission-files.txt)는 저장소 루트 기준으로 고른 소스 제출 목록이다. 제출명은 기존에 정한 **RGB-D 기반 텐던 구동 로봇 손의 동작 모델 식별 및 파지 실험 소프트웨어**를 기준으로 작성한다. 주요 기능은 **손 실험**의 RGB-D 배치·모터 시험·관절 추정·학습·예측·검증 재생과 **Hand Control**의 파지 부하 기록이다. 팔의 자세 설정·교시·어드미턴스와 각 화면의 문서를 함께 포함한다. [사용자·연구 문서](../docs/README.md)

| 구성 | 제출 범위 |
|---|---|
| Desk 실행 소스 | `frontend/src/`, npm 설치·빌드 설정, `backend/app/`, Python 요구 파일 및 실행 스크립트. 어드미턴스 제어·무외력 기준·Push 표시·REST API를 포함한다. |
| 기본 모델과 재현 입력 | `backend/hand_reference.json`, `backend/link_params.json`, `backend/identification/`의 분석 코드, 실행 계수와 기존 팔 적합·검증용 CSV·JSON. |
| 손 실험과 검증 코드 | `test/hand_identification/`의 배치·촬영·메시 정합·학습·검증·재생 생성 코드, 요구 파일과 설정 예시. `test/estimate_arm_gravity.py`와 `test/test_admittance.py`도 포함한다. |
| 사용자·연구 문서 | `README.md`, `backend/README.md`, `docs/`의 Markdown 11개, `registration/`의 설치 안내와 파일 목록. |
| 동봉 제3자 자료 | MediaPipe Hand Landmarker 모델과 JS·WASM 실행 자원 및 [제3자 고지](../frontend/public/THIRD_PARTY_NOTICES.txt). 등록 명세의 자체 개발 내용과 구분해 표시한다. |

## 별도로 준비할 파일

- 실행 환경과 빌드 결과는 설치할 때 생성한다. `.venv/`, `node_modules/`, `frontend/dist/`, 캐시와 백업은 소스 목록에서 제외한다.
- HopeJR URDF·메시, `hopejr_real_bridge`, `hopejr_state_publisher`, 기존 `teleop_server.py`는 별도 설치 자료이다. Desk의 Serial 모드는 ROS2 브리지 없이 서보 버스에 연결한다.
- 실측 손 RGB-D, 카메라 배치와 생성 모델, 특정 로봇에서 잡은 어드미턴스 기준 `admittance_unloaded.json`, 최근 `admittance_trials/` 원본은 실험 기록으로 보관한다. 최신 7관절 결과를 재현하는 데 필요한 세 파일은 [아래에 명시했다](#팔-중력-및-어드미턴스-검증).
- 논문·결과보고서의 도식 PDF와 PNG는 별도 설명 자료로 관리한다. 압축본의 구조도는 [구조 문서](../docs/architecture.md)에 포함된 Mermaid 도식으로 확인한다.

## 소스 압축과 등록 명세

저장소 루트에서 명시된 파일만 압축한다.

```bash
tar -czf HopeJR_Desk_submission.tar.gz -T registration/submission-files.txt
```

기관 명의로 신청하는 경우 소속 기관이 확인한 저작자·권리자와 등록 범위를 등록 명세에 사용한다. HopeJR 모델과 기존 브리지의 이용·재배포 조건은 해당 저장소의 버전과 파일별 권리 정보를 기준으로 확인한다. [한국저작권위원회 프로그램등록 서식](https://www.copyright.or.kr/customer-center/download-service/customer-support-form/index.do) · [저작권법 시행규칙 제6조](https://www.law.go.kr/lsLinkCommonInfo.do?lsJoLnkSeq=1021643543)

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

검토 환경의 기준 리비전은 아래와 같다. 해당 리비전의 파일을 이용할 수 있는 경우 표시된 폴더에 설치한다. 저장소 주소와 커밋은 사용한 버전을 찾기 위한 정보이다.

| 패키지 | 기준 리비전 |
|---|---|
| [hopejr_arm_description](https://github.com/song-jisu/hopejr_arm_description) | `1d2ed4107491a5ae6eaa94805ddf66b14335e489` |
| [hopejr_hand_description](https://github.com/song-jisu/hopejr_hand_description) | `06b0585e530e7893b60bfd97fac6bb001b174cd4` |
| [hopejr_right_arm_description](https://github.com/song-jisu/hopejr_right_arm_description) | `10afb2b363dfbe3e93246cacbef3eacbb880e4cd`에 아래 두 모델 범위 조정을 적용한 로컬 사본 |

실험에 사용한 통합 URDF는 `shoulder_yaw`의 모델 한계를 0°–100°, `shoulder_roll`의 모델 한계를 −75°–75°로 두었다. 원격 저장소의 기준 리비전에는 이 로컬 조정이 없으므로 같은 모델 기준으로 재현하려면 확보한 사본의 URDF 관절 한계를 확인한다. 실물 서보의 엔코더 제한은 Desk의 [Calibration](../docs/calibration.md)에서 별도로 관리한다.

ROS2 경로를 사용할 경우 `hopejr_real_bridge`의 검토 리비전은 `7bb25e624d39c2e2f4d53cb43b1659d4673a3d1c`, `hopejr_state_publisher`는 `ec06789cd46b64bcbfe4eb76e00d38cc06b1d364`이다. 기존 `ros2_ws/teleop_server.py`는 Desk 원본 저장소의 `db06abf5a2831854b6130e7100500e6807545755`에서 식별할 수 있다. [브리지 저장소](https://github.com/song-jisu/hopejr_real_bridge) · [상태 발행기 저장소](https://github.com/song-jisu/hopejr_state_publisher) · [기존 teleop 소스](https://github.com/song-jisu/HopeJR_Desk/blob/db06abf5a2831854b6130e7100500e6807545755/ros2_ws/teleop_server.py)

## 팔 중력 및 어드미턴스 검증

- Desk가 기본으로 읽는 `backend/identification/link_fit.json`과 `gravity_model.json`을 포함한다. 기존 운영 모델은 허용된 URDF를 설치한 후 `.venv/bin/python backend/identification/fit_links.py --out /tmp/hopejr-link-fit.json`으로 별도 출력해 검증할 수 있다.
- 최신 제약 기반 7관절 모델의 재적합에는 `protocol.json`, `holds.csv`, `motion.csv`가 같은 시험 폴더에 있어야 한다. 해당 기록은 로컬 `backend/identification/admittance_trials/all-seven-20261202-214426/`에 있다. 해당 시험 자료를 준비하고 `.venv/bin/python -m pip install scipy`로 분석 의존성을 설치한 뒤 `.venv/bin/python test/estimate_arm_gravity.py TRIAL_DIR`를 실행한다. 출력은 시험 폴더의 `constrained_gravity_estimate.json`과 `gravity_estimate_predictions.csv`이다. 이 계수의 운영 적용 범위는 [Admittance 문서](../docs/admittance.md#중력-모델과-검증)에 정리했다.
- 소스의 동작 테스트는 로봇 없이 다음과 같이 실행한다.

```bash
.venv/bin/python -m unittest discover -s test -p test_admittance.py
.venv/bin/python -m unittest discover -s test/hand_identification -p 'test_*.py'
node --test test/hand_identification/hand_experiment_model.test.mjs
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
