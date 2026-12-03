# Hand Control · 손 조작과 파지 부하 기록

[문서 목록](README.md)

| 버튼·입력 | 역할 |
| --- | --- |
| `Sliders — drive each servo directly` | 모터별 수동 모드로 전환한다. 엄지 4축, 검지·중지·약지·소지 각각 3축의 위치 목표를 0–100%로 입력한다. 숫자와 막대는 실제 모터 위치를 표시한다. |
| `Camera — copy a real hand (MediaPipe)` | 브라우저 카메라 추적으로 전환한다. 수동 모터 슬라이더의 입력은 비활성화된다. |
| `Contact Detection Threshold` 슬라이더, `Apply` | 백엔드의 손가락 접촉 판정 문턱을 바꾼다. 이 문턱은 구동 부하·전류 채널에 적용한다. |

손가락 동작 상태는 RobotManager의 그룹 명령과 피드백으로 계산한다. 그룹이 더 굽혀지는 중이고 정지에 가깝고, 해당 손가락 모터의 가장 큰 채널 값이 문턱을 넘으면 현재 위치를 목표로 잡아 굽힘을 멈춘다. 모터별 슬라이더는 개별 명령이며, 이 접촉 규칙의 굽힘 목표는 손가락 그룹 명령에서 설정된다. 현재 탭은 16개 모터별 입력과 카메라 입력을 제공하며, 다손가락 그룹 파지 명령은 `/api/hand/grip`에서 사용할 수 있다.

## 카메라 조작

이 공통 패널은 Hand Control의 카메라 모드와 [Teaching](teaching.md)에서 열린다. 사람 손을 보는 RGB 영상의 MediaPipe 경로이며, [손 실험](hand-experiment.md)에서는 RealSense로 로봇 손의 깊이를 관측한다.

| 버튼·입력 | 역할 |
| --- | --- |
| Camera 선택, `Allow camera`, `Diagnose` | 카메라 장치를 고르고 사용 권한을 요청하거나 브라우저의 초기화 상태를 확인한다. RGB 스트림을 사용한다. |
| `Record video` | 다음 추적 세션의 영상을 브라우저에서 함께 저장한다. |
| `Start tracking` / `Start tracking + recording` | 영상 추적을 시작한다. 손 구동 조건을 충족하면 추정 자세를 백엔드에 보낸다. |
| `Stop` / `Stop & save recording` | 추적을 종료하고, 영상 기록이 있는 경우 다운로드 가능한 클립을 만든다. `Recordings`의 클립 이름을 눌러 내려받는다. |
| `Placement (tip + arc peak)` | 네 손가락의 끝점과 굽힘 호의 정점을 목표로 역기구학(retargeting)을 계산한다. |
| `Copy joint angles` | 랜드마크에서 산출한 굽힘·벌림 각도를 대응시킨다. |
| `arc-peak weight`, `Smoothing` | 정점 목표의 가중치와 프레임 간 지수 평활 계수를 조절한다. |
| `Mirror preview`, `Invert spread` | 미리보기를 반전하거나 각도 복사 모드에서 벌림 방향을 바꾼다. |

MediaPipe Tasks Vision의 사람 손 랜드마크를 사용한다. 두 벡터 $a,b$의 각도는 $\arccos[\operatorname{clip}(a\cdot b/(\|a\|\|b\|),-1,1)]$로 정의한다. 평활은 $\tilde q_t=\tilde q_{t-1}+\lambda(q_t-\tilde q_{t-1})$이다. 배치 방식은 URDF 순기구학 $F$를 이용해 $\|F_{\mathrm{tip}}(q)-p_{\mathrm{tip}}\|^2+w^2\|F_{\mathrm{arc}}(q)-p_{\mathrm{arc}}\|^2$를 제한된 범위에서 최소화한다. 엄지는 고유 기구에 맞춘 각도 매핑을 사용한다.

## 텐던 기구와 수식

스풀 각도 $\theta$, 스풀 반지름 $R_s$, 텐던 모멘트 암 $r$ 및 유격 각도 $\theta_s$가 있을 때 기본 굽힘 근사는 $q=R_s\max(0,\theta-\theta_s)/r$이다. 네 손가락의 두 MCP 텐던은 당김 방향을 정렬한 뒤 합과 차를 사용한다.

$$
a_r=\frac{p_r}{r_r},\qquad a_u=\frac{p_u}{r_u},\qquad
\alpha=\frac{a_r+a_u}{2},\qquad \beta=k_\beta\frac{a_r-a_u}{2}.
$$

$\alpha$는 굽힘, $\beta$는 벌림이다. $p_r,p_u$는 홈에서 당긴 스풀 회전을 방향에 맞게 바꾼 값이며, $r_r,r_u$는 MCP의 텐던별 유효 스케일이다. 네 손가락의 PIP와 DIP는 모터를 공유하므로 기본 모델의 링크별 배분에는 자유 운동 가정이 들어간다. 접촉에 따른 다중 상태의 추정은 별도 RGB-D 모델의 대상이다.

## 파지 부하 기록

주소에 `?hand-experiment=1`을 붙이면 Hand Control에 추가된다. 실제 Serial 손의 유효한 부하 표본을 사용한다.

| 버튼·입력 | 역할 |
| --- | --- |
| `기록 시작` | 빈손 구간부터 모든 손 모터의 부호 있는 부하와 위치 피드백 기록을 시작한다. |
| `빈손`, `캔 쥐기`, `들어 올려 유지`, `놓기` | 클릭 후 표본에 해당 동작 단계 라벨을 붙인다. 서보 조작은 기존 슬라이더로 한다. |
| `기록 종료 · CSV 저장`, `CSV 다시 저장` | 세션 종료와 CSV 다운로드, 또는 마지막 결과의 재다운로드를 수행한다. |
| `표시 모터`, `모터별 부하` | 그래프에 나타낼 모터를 고르고 모터별 부하 요약을 펼친다. CSV는 모든 수신 모터를 포함한다. |

CSV는 서보 부하 타임스탬프를 기준으로 중복을 걸러낸다. 엔코더·부하·스냅샷 시각을 별도 열에 보존한다. `signed_load_raw`는 부호 있는 부하 원시값이며 접촉력(N)이나 토크(N·m) 환산은 개별 구동기의 교정이 필요하다.

## 연구에서의 활용 범위

동일한 손에서 직접 구동, 랜드마크 각도 복사, 끝점·호 정점 기반 자세 전송을 비교할 수 있다. 단계 라벨이 있는 파지 CSV로 빈손과 물체를 쥔 상태의 모터 부하 패턴을 비교할 수 있다. 파지 성공 여부 및 물체별 일반화는 관측 및 반복 시험으로 별도 평가한다.

[Hand 화면](../frontend/src/pages/Hand.jsx) · [카메라 패널](../frontend/src/CameraHand.jsx) · [손 순·역변환](../backend/app/hand_kinematics.py) · [리타게팅](../backend/app/hand_retarget.py) · [부하 기록](../frontend/src/HandLoadRecorder.jsx)
