# Logs · 이벤트와 오류 이력

[문서 목록](README.md)

Logs 탭은 읽기 전용이다. 최신 이벤트를 위쪽에 표시하고, 길어진 목록은 카드 내에서 스크롤한다. 각 줄은 발생 시각, `INFO`·`WARN`·`ERROR` 수준과 메시지를 포함한다.

## 기술과 데이터

React가 `GET /api/logs?limit=200`을 약 1.5초마다 조회한다. RobotManager는 최근 500개 이벤트를 메모리의 순환 버퍼에 저장한다. 표시 시각은 이벤트의 Unix 초 타임스탬프를 브라우저의 현지 시각으로 변환한 값이다. 서보 활성·비상 정지, 교정, 교시 저장·재생, Admittance 시작·종료와 오류를 확인할 수 있다.

## 연구에서의 활용 범위

실패 시간과 직전 시스템 상태를 실험 노트에 연계할 수 있다. 장기 실험이나 재현 분석에는 해당 실험의 저장 자료를 함께 사용한다. Admittance의 마지막 과부하 표본은 해당 탭의 `Load at stop`에 표시된다. RGB-D 작업 로그는 손 실험의 진행 카드에서 확인한다.

[Logs 화면](../frontend/src/pages/Logs.jsx) · [로그 API](../backend/app/routers/config.py) · [이벤트 기록 코드](../backend/app/manager.py)
