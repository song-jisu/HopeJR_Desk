# HopeJR Desk 사용자·연구 문서

HopeJR Desk는 7축 우측 팔과 16모터 텐던 구동 손을 조작하고, 서보 및 RGB-D 관측으로 운동을 기록·분석하는 실험 소프트웨어이다. 이 문서는 화면 조작과 해당 기능의 기술적 근거를 연결한다. 설치와 실행은 [프로젝트 README](../README.md#setup)를 따른다.

| 화면 | 문서 | 다루는 내용 |
| --- | --- | --- |
| Dashboard | [상태 모니터링](dashboard.md) | 연결, 서보, 관절·손가락 피드백 |
| Robot Control | [실물 로봇 조작](robot-control.md) | 서보, 홈, 관절 조그, 비상 정지 |
| Hand Control | [손 조작·카메라 추종·파지 부하](hand-control.md) | 모터별 슬라이더, MediaPipe, 파지 CSV |
| Teaching | [궤적 기록과 재생](teaching.md) | 힘을 뺀 팔의 수동 교시, 교정값 기반 재매핑 |
| Admittance | [외력 추정과 시작 자세 복귀](admittance.md) | Monitor, 무외력 기준, Push, 가상 질량·댐퍼·스프링 |
| Calibration | [엔코더와 손 모델 교정](calibration.md) | 최소·최대, 모터 방향, 홈 자세, 텐던 및 핀치 파라미터 |
| Configuration | [명령 범위와 링크 파라미터](configuration.md) | 모터 명령 한계, 홈, 질량과 무게중심 |
| Logs | [이벤트·오류 이력](logs.md) | 최근 백엔드 메시지와 기록 범위 |
| 손 실험 | [RGB-D 배치·실물 시험·학습·검증](hand-experiment.md) | 주소 뒤에 `?hand-experiment=1`을 붙여 표시 |
| 공통 3D 패널 | [시스템 구조와 3D 뷰](architecture.md) | 구현 계층, 데이터 흐름, sim·guide·mass·tune |

## 자료를 해석하는 기준

- 팔과 손의 엔코더, 명령, 부하, 전류는 각각 별도 값이다. 위치 명령의 백분율은 교정 구간 안의 좌표이며, 물리 관절각은 기구 모델과 기준 자세를 통해 얻는다.
- `Present_Load`는 서보의 부호 있는 구동 부하 값이다. 팔은 기존 환산 계수를 적용해 N·m 단위의 토크 대리값을 구한다. 손 실험은 원시 부하 단위를 사용한다.
- 홀드아웃(holdout) 오차는 지정된 반복 또는 자세를 학습에서 빼고 얻은 오차다. 실물 손의 검증 기준은 RGB-D 추정각이며, 시뮬레이션의 기준은 생성할 때 정한 참값이다.
- 각 문서의 연구적 기여는 이 저장소에서 구현하거나 검증한 범위를 기준으로 서술한다. 원본 라이선스와 제출 범위는 [소프트웨어 등록 안내](../registration/README.md)를 참고한다.
