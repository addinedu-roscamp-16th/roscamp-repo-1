# FryBot 음성 안내와 LCD 표정

ROS 2 Jazzy 환경에서 `colcon build --packages-select frybot_voice`로 빌드하고 작업 공간의 `install/setup.bash`를 불러옵니다.

```bash
ros2 launch frybot_voice voice.launch.py
ros2 topic pub --once /voice_event std_msgs/msg/String "{data: 'serve_arrive'}"
ros2 topic pub --once /voice_event std_msgs/msg/String "{data: 'serve_take'}"
```

음성은 실행 장치에서 재생됩니다. `pw-play` 또는 `paplay`와 오디오 출력 장치가 필요합니다. 패키지에 포함된 안내는 MP3를 재생합니다. 일반 문장 입력은 기존 TTS 경로를 사용합니다.

LCD 표정을 쓰려면 실행 환경에 `pinky_interfaces`가 있어야 합니다. `voice_player`는 `set_emotion`(네임스페이스 없이 띄우면 `/set_emotion`)을 부릅니다. 관제와 함께 쓸 때는 로봇의 `robot_expression`이 `/<로봇>/set_emotion`·`/<로봇>/set_led`를 부릅니다(`robot.launch.py expression:=true`, 2026-12-15, 실기기 확인 필요).

`idle`은 표정만 기본으로 되돌립니다. `welcome`, `guide_follow`, `guide_arrive`, `order_received`, `serve_arrive`, `serve_take`, `error_stop`은 음성과 표정을 함께 요청합니다.

테이블 UI의 수령 확인 버튼과 FastAPI 주문의 음성 연동은 별도로 필요합니다. 예제 좌표 감시를 실행하려면 `monitor_demo_waypoints:=true`를 지정하세요.

관제의 단계별 안내는 `real.launch.py`·`sim.launch.py`에서 기본으로 켜지고 `voice:=false`로 끕니다(2026-12-15, 예전 `voice_robot_id`는 삭제). 이때 `voice.launch.py`를 따로 띄우면 소리가 두 번 납니다. 이때 `/voice_event`는 `{"event": "guide_arrive", "robot_id": "pinky1", "speak": true}` 형식이고, 안내 이름이나 문장만 보내는 위 형식도 계속 받습니다. 표정과 LED 색은 `frybot_voice/expressions.py`의 표에서 바꿉니다.
