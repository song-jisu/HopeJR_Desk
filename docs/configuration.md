# Configuration · 명령 범위와 링크 파라미터

[문서 목록](README.md)

| 카드와 조작 | 역할 |
| --- | --- |
| Per-Servo Limits & Home의 `cmd_min`, `cmd_max` | 조작 명령을 제한할 정규화 범위를 편집한다. |
| Per-Servo Limits & Home의 `home` | 모터 설정의 홈 기본값을 편집한다. Serial 팔은 가능한 경우 원시 중앙값에서 얻은 목표를 우선한다. |
| 같은 카드의 `Save` | 해당 모터 행의 값을 현재 백엔드 세션의 설정에 반영한다. |
| Link Parameters의 `Mass (kg)` 및 `Save` | 링크 질량을 편집하고 `backend/link_params.json`에 저장한다. 표의 CoM 열은 링크 좌표계에서의 무게중심을 조회한다. |
| `Reset to URDF` | 링크 오버라이드 파일을 지우고 URDF의 물성으로 복원한다. |

## 기술과 수식

모터 설정은 `/api/config`, 링크 질량과 무게중심(center of mass, CoM)은 `/api/links`에서 관리한다. 링크 $i$의 질량 $m_i$, 세계 좌표계 무게중심 $c_i^w$, 관절축 $a_j$와 원점 $o_j$가 주어지면 해당 관절의 정적 중력 토크는 다음과 같다.

$$
\tau_{g,j}=\sum_{i\in D(j)} a_j^{\mathsf T}\left[(c_i^w-o_j)\times(m_i g)\right].
$$

$D(j)$는 관절에 매달린 하위 링크의 집합이다. 기본 런타임 중력 추정은 적합된 `link_fit.json`이 있으면 그 계수를 우선한다. 설정 화면의 질량을 변경하면 URDF 기반 계산 경로의 입력에 반영된다. 적합 모델을 갱신하려면 별도로 재식별해야 한다.

## 연구에서의 활용 범위

기계적 이동 범위와 실험에서 적용한 명령 제한을 구분해 기록할 수 있다. 링크 질량 편집은 초기 가정과 민감도 분석을 위한 도구이다. 화면의 질량이나 적합값을 계량한 질량으로 해석하려면 별도 측정이 필요하다. [팔 중력 식별과 모델 한계](admittance.md#중력-모델과-검증)를 참고한다.

[Configuration 화면](../frontend/src/pages/Config.jsx) · [설정 API](../backend/app/routers/config.py) · [URDF 물성 병합](../backend/app/links.py) · [중력 선택 경로](../backend/app/kinematics.py)
