# C920·LKZC 좌석 가림 시험

2026-12-15 OneView 시험 자료. 이 폴더 안에서만 실행한다. 5174 운영 판정, ROS, DB와 관제 앱은 변경하지 않는다. 원본에서 scripts와 presets를 이 폴더에 모으고 시험용 replay에 상태 기록 옵션을 추가했다.

## 재현

Python 3.12.3, NumPy 1.26.4, OpenCV 4.6.0, pytest 환경에서 확인했다.

```bash
cd tools/occupancy_lab/oneview/scripts
python3 -m pytest -q
python3 score_overlap.py ../results/legacy
python3 synthetic_audit.py
```

- 단독 테스트 120개 통과. results/tests.txt의 177개는 제공된 이전 환경 기록이다.
- 기존 T3-2 근접 84시점은 직접 일치 64, 보류 20이다. 완전 가림의 frames.npz 10번과 22번은 같은 픽셀이다.
- [영상 합성 120건](results/synthetic_views.csv). 고정된 T3-2 기준 영상에 난수 시드 20261215로 색 20개를 뽑아 점유 물체를 합성하고 짝을 이루는 공석을 생성했다. 측면·천장·양쪽 가림과 픽셀 잡음(±4)을 적용했다. 정렬은 고정하고 매 장면을 모의 시각 0~13초에 반복해 마지막 판정을 채점했다. side 가림 40/40, top 가림 37/40 일치. top 가림의 점유 3건(시드 11, 15, 23)은 보류했다. 양쪽 가림은 40/40 보류했다. CSV의 색은 BGR이며 공석에는 물체를 그리지 않는다.
- [가림 중 상태 전환 180시점](results/synthetic_switch.csv). 최초 공석·점유 각각에 대해 10초 중 1~9초에 한 번씩 반전하는 18개 가상 상황을 만들었다. 기존 추정을 10초간 그대로 표시하면 90시점이 틀린다. 이 값은 상태 변화가 반드시 일어나는 가정에서 계산한 값이다. 실제 발생률로 해석하지 않는다.
- [속도 기록](results/steady.json). 50회 중 full 1, static 9, recheck 40. HTTP와 디코딩을 포함한 중앙값 17.71 ms, p95 36.25 ms. 실시간 FPS와 별개다.

## 연결 조건

5185는 5174에서 /preview/C920 및 /preview/LKZC로 각각 640×360 JPEG를 받아야 한다. 기준 브랜치에서 이 경로와 Hardware.tsx를 찾지 못했다. frontend 예시와 Hardware.patch는 참고용이다. 실제 연결 전 카메라 인터페이스와 화면 위치를 맞춰야 한다. [인수인계](FryBot_40_OneView.md) 참고.
