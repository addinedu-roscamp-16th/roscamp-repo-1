# FryBot 음성 안내와 LCD 표정

ROS 2 Jazzy 환경에서 `colcon build --packages-select frybot_voice`로 빌드하고 작업 공간의 `install/setup.bash`를 불러옵니다.

```bash
ros2 launch frybot_voice voice.launch.py
ros2 topic pub --once /voice_event std_msgs/msg/String "{data: 'serve_arrive'}"
ros2 topic pub --once /voice_event std_msgs/msg/String "{data: 'serve_take'}"
```

음성은 실행 장치에서 재생됩니다. `pw-play` 또는 `paplay`와 오디오 출력 장치가 필요합니다. 패키지에 포함된 안내는 MP3를 재생합니다. 일반 문장 입력은 기존 TTS 경로를 사용합니다.

LCD 표정을 쓰려면 실행 환경에 `pinky_interfaces`가 있어야 합니다. Pinky에서 `ros2 run pinky_emotion emotion_server`로 `/set_emotion` 서비스를 실행합니다.

`idle`은 표정만 기본으로 되돌립니다. `welcome`, `guide_follow`, `guide_arrive`, `order_received`, `serve_arrive`, `serve_take`, `error_stop`은 음성과 표정을 함께 요청합니다.

테이블 UI의 수령 확인 버튼과 FastAPI 주문의 음성 연동은 별도로 필요합니다. 예제 좌표 감시를 실행하려면 `monitor_demo_waypoints:=true`를 지정하세요.

관제의 ROS 주문 접수 및 안내·서빙 이벤트에서 재생하려면 `real.launch.py`에 `voice_robot_id:=pinky1`처럼 실제 Pinky ID를 지정합니다. 비어 있으면 자동 발행을 끕니다. 음성·LCD 출력을 한 대에 연결하는 설정입니다.
