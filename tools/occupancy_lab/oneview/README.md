# C920·LKZC 좌석 가림 시험

2026-12-15 OneView 시험 자료. 이 폴더 안에서만 실행한다. 5174 운영 판정, ROS, DB와 관제 앱은 변경하지 않는다. 원본에서 scripts와 presets를 이 폴더에 모으고 시험용 replay에 상태 기록 옵션을 추가했다.

## 좌석 이동 보정 업데이트

[Relocated 인수인계](Relocated.md)와 보정 자료를 추가했다. 이동한 좌석을 테이블 중심 기준으로 찾고 천장 영상이 가려지면 측면 근거와 대조한다. 이전 OneView 측정 기록은 비교용으로 보존한다.

- 제공된 applied02~04.jsonl에서 천장 영상에 로봇을 합성한 27장면의 대상 좌석 27건이 모두 일치했다. 측면은 가리지 않았고 같은 배치를 반복했다. 실물 주행이나 다른 배치에 대한 결과는 아니다.
- applied.json의 50회 처리 시간은 중앙값 12.26 ms, p95 26.25 ms다. 재사용 39회, 정적 장면 11회로 전체 재계산은 없었다. 기존 steady.json과 측정 조건이 달라 속도 개선율을 산출하지 않았다.
- 별도 측면 겹침 기록(final48.json)은 48건 중 32건 일치, 16건 보류다. 원본 동시 촬영 사진은 포함되지 않아 새 배치의 실영상 시험은 재실행하지 않았다.

## 재현

Python 3.12.3, NumPy 1.26.4, OpenCV 4.6.0, pytest 환경에서 확인했다.

```bash
cd tools/occupancy_lab/oneview/scripts
python3 -m pytest -q
python3 score_overlap.py ../results/legacy
python3 synthetic_audit.py
```

- Relocated 반영 후 단독 테스트 201개 통과. results/tests.txt의 177개는 제공된 이전 환경 기록이다.
- 기존 T3-2 근접 84시점은 직접 일치 64, 보류 20이다. 완전 가림의 frames.npz 10번과 22번은 같은 픽셀이다.
- [영상 합성 120건](results/synthetic_views.csv). 고정된 T3-2 기준 영상에 난수 시드 20261215로 색 20개를 뽑아 점유 물체를 합성하고 짝을 이루는 공석을 생성했다. 측면·천장·양쪽 가림과 픽셀 잡음(±4)을 적용했다. 정렬은 고정하고 매 장면을 모의 시각 0~13초에 반복해 마지막 판정을 채점했다. side 가림 40/40, top 가림 37/40 일치. top 가림의 점유 3건(시드 11, 15, 23)은 보류했다. 양쪽 가림은 40/40 보류했다. CSV의 색은 BGR이며 공석에는 물체를 그리지 않는다.
- [가림 중 상태 전환 180시점](results/synthetic_switch.csv). 최초 공석·점유 각각에 대해 10초 중 1~9초에 한 번씩 반전하는 18개 가상 상황을 만들었다. 기존 추정을 10초간 그대로 표시하면 90시점이 틀린다. 이 값은 상태 변화가 반드시 일어나는 가정에서 계산한 값이다. 실제 발생률로 해석하지 않는다.
- [속도 기록](results/steady.json). 50회 중 full 1, static 9, recheck 40. HTTP와 디코딩을 포함한 중앙값 17.71 ms, p95 36.25 ms. 실시간 FPS와 별개다.

## 연결 조건

5185는 5174에서 /preview/C920 및 /preview/LKZC로 각각 640×360 JPEG를 받아야 한다. 기준 브랜치에서 이 경로와 Hardware.tsx를 찾지 못했다. frontend 예시와 Hardware.patch는 참고용이다. 실제 연결 전 카메라 인터페이스와 화면 위치를 맞춰야 한다. [인수인계](FryBot_40_OneView.md) 참고.
