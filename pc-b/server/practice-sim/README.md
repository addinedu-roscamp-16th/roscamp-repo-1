# FryBot 좌석 시뮬레이션 초안

expected.csv는 렌더링 전 시나리오 정답이다. 검출 결과나 실제 영상 라벨로 사용하지 않는다.
clips.csv는 30장면 × 16좌석 계획이며 rois.json은 C920 1920×1080 프리셋의 픽셀 좌표다.
좌석마다 20초 × 10Hz를 생성한다. 사람 착석(seated, lean)만 OCCUPIED로 정의했다.
가방, 통행, 국소 조명 변화, 의자 이동은 AVAILABLE이다. 실제 배정 가능 여부와는 별개다.
전환은 지정 프레임에 즉시 발생한다. 신체 움직임, 센서 지연, 가림에 의한 관측 불가능 상태는 모델링하지 않았다.
seed는 장면 식별용이며 현재 스크립트는 외형 무작위화를 적용하지 않는다.

## Isaac Sim 5.1 연결 초안 (미실행)

별도 USD 장면이 필요하다. /World/C920 카메라를 실측 시점에 맞추고 /World/Seats/T3_2 등
각 좌석 prim에 pose variant set을 작성한다. empty, seated, lean, bag, passer, lighting, shifted
각 variant는 해당 좌석 전체 배치를 나타낸다. lighting은 국소 조명, passer는 통행인 자세다.
기본 스크립트는 정적 자세를 교체한다. 같은 자세가 유지되는 프레임은 독립 표본이 아니다.
실제 평가 전에는 외형, 동작, 배경을 다양화하고 분할별 인물과 환경을 분리한다.

Isaac Sim 설치 폴더의 python.sh로 render_isaac.py scene.usd SIM_001 을 실행한다.
먼저 한 장면만 렌더링하여 C920 ROI 일치 여부와 자세를 육안 확인한다.
rendered/SIM_001/paired.csv는 이미지 저장과 variant 선택 확인 후 기록한다.
이는 좌석 배치에 따른 정답이며 픽셀 가시성 검증은 별도다.
운영 DB 및 ROS에 전송하지 않는다.
