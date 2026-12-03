# Teaching · 궤적 기록과 재생

[문서 목록](README.md)

| 버튼·입력 | 역할 |
| --- | --- |
| `Start Hand-Guiding` | Serial 팔의 토크를 해제하고 기록을 새로 시작한다. 손은 전원이 유지돼 카메라나 손 슬라이더로 움직일 수 있다. 팔을 지지한 후 교시한다. |
| `Stop & Keep Recording` | 기록을 끝내고 궤적을 저장 대기 버퍼에 보관한다. Serial 팔의 토크가 해제된 상태로 교시가 끝난다. |
| 모션 이름, `Save` | 기록된 시간·모터 위치와 엔코더 교정 정보를 이름을 붙여 JSON으로 저장한다. |
| `▶ Replay` | 저장한 시각에 맞춰 실물 서보를 켜고 모터 목표를 순서대로 보낸다. |
| `Delete` | 선택한 저장 모션 파일을 삭제한다. |
| Hand — camera control | [카메라 조작](hand-control.md#카메라-조작)과 같다. 이 탭에서는 교시 기록 중에 손을 구동한다. 미리보기로 카메라 구도를 잡을 수 있다. |

토크를 유지한 채 교시하려면 [Admittance](admittance.md)에서 `Guide & Record`로 기록하고 Teaching에서 저장한다. 이 두 경로는 같은 궤적 버퍼를 사용한다.

## 기술과 수식

RobotManager의 텔레메트리 루프가 상대 시각 $t_k=t_\mathrm{sample}-t_\mathrm{start}$와 모터 위치 $u_k$를 기록한다. 모션 JSON의 핵심은 `points`와 `calibration`이다. 기본 저장 폴더는 `backend/motions/`이며 환경 설정으로 지정할 수 있다. 재생할 때 교정이 달라졌으면 원시 엔코더를 경유한다.

$$
u_k^{\mathrm{new}}=\operatorname{normalize}_{\mathrm{new}}
\left(\operatorname{raw}_{\mathrm{old}}(u_k^{\mathrm{old}})\right).
$$

`Calibration` 열의 `match`는 현재와 동일한 교정, `remapped`는 재매핑 대상 모터 수, `unstamped`는 교정 메타데이터가 없는 기록을 뜻한다. 오래된 모션은 저장된 정규화 좌표로 재생된다.

## 연구에서의 활용 범위

시연 기반 학습(learning from demonstration)에 사용할 위치 시계열을 수집하고, 교정 변경 전후의 재생 조건을 추적할 수 있다. 모션 JSON은 위치와 시각 중심의 자료이다. 외력, RGB-D, 손의 원시 부하를 분석하려면 해당 실험의 별도 기록을 사용한다.

[Teaching 화면](../frontend/src/pages/Teaching.jsx) · [Teaching API](../backend/app/routers/teaching.py) · [기록과 재매핑](../backend/app/manager.py)
