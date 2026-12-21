# FryBot 음성 안내와 LCD 표정

ROS 2 Jazzy 환경에서 `colcon build --packages-select frybot_voice`로 빌드하고 작업 공간의 `install/setup.bash`를 불러옵니다.

```bash
ros2 launch frybot_voice voice.launch.py
ros2 topic pub --once /voice_event std_msgs/msg/String "{data: 'serve_arrive'}"
ros2 topic pub --once /voice_event std_msgs/msg/String "{data: 'serve_take'}"
```

음성은 실행 장치에서 재생됩니다. `pw-play` 또는 `paplay`와 오디오 출력 장치가 필요합니다. 패키지에 포함된 안내는 MP3를 재생합니다. 일반 문장 입력은 기존 TTS 경로를 사용합니다. 음성을 만드는 동안에도 새 안내를 받고, 대기열(최대 10건, 넘치면 오래된 것부터 빠짐)에 남은 안내를 온 순서대로 냅니다. 20초(`voice_player`의 파라미터 `synth_timeout`)가 지나도 합성 중이면 그 안내만 건너뜁니다(2026-12-17 작업 지시 68).

## 로봇의 LCD·LED (2026-12-16 작업 지시 63, 실기기 확인 2026-12-16)

로봇에서 `robot.launch.py expression:=true`로 뜨는 `robot_expression`이 LCD 를 직접 그리고 `/<로봇>/set_led`(`pinky_led`)를 부릅니다. 로봇 이름이 든 관제 안내만 받습니다.

| 안내 | LCD |
| --- | --- |
| `guide_follow`(안내 시작) | happy 1회(약 3.4초) → "저를 따라와주세요!" 고정. 관제가 필요한 경우 손님 쪽으로 돌린 뒤(v08) 4.5초 세워 둠(`guide_start_hold`). 시뮬 3건에서 문구가 뜨고 1.27~1.36초 뒤 출발(2026-12-21 변경, PC·시뮬 확인, 실기기 확인 필요) |
| `guide_resume`(손님을 만난 뒤 자리 도착 전에 보류된 안내 임무의 재개, 소리 없음) | 문구만 |
| `guide_arrive`(자리 도착) | "좋은 시간 보내세요!" 2초 → 스스로 꺼짐. 관제가 로봇을 2초 세워 둠(`guide_arrive_hold`) |
| `serve_arrive`(서빙 완료) | happy 1회 → 꺼짐. 세워 두지 않음 |
| 표(`expressions.py`)의 나머지(`go_home`, `idle`, `error_stop` 등) | 꺼짐 |

- 손님을 기다리며 잠깐 섰다 다시 가는 것(`PAUSED_GUEST`)은 새 안내가 없어 문구가 그대로 남습니다.
- 재생(도착 문구 2초 포함) 중에 온 안내는 끝난 뒤 마지막 것만 적용합니다. 취소의 `idle`도 끝날 때까지 기다립니다. `error_stop`만 바로 끕니다.
- 도착 문구를 보이는 시간은 `expressions.py`의 `TIMED_STILLS`, 로봇이 서 있는 시간은 관제 파라미터입니다. 서로 확인하지 않고 따로 세므로 하나를 바꾸면 다른 쪽도 맞춥니다. 로봇은 안내를 받은 때(앞 재생이 남았으면 그 뒤)부터 셉니다(2026-12-16 작업 지시 66).
- LCD 는 `pinky_emotion.pinky_lcd.LCD`로 씁니다. 한 프로그램만 써야 하므로 `emotion_server`와 함께 띄우지 않습니다. 모듈이 없거나 열지 못하면 경고 한 번만 남기고 LED 는 계속 동작합니다. 켠 뒤 전송이 실패하면 LCD 를 더 쓰지 않고 백라이트 끄기를 한 번 시도합니다.
- 관제 생존 신호(`/fms/heartbeat`)를 받은 뒤 3초(파라미터 `fms_timeout`, 0 이하면 감시 안 함) 넘게 끊기면 LCD 를 끕니다(자기 로봇의 안내를 받아도 3초를 다시 셉니다). 옛 문구는 되살리지 않고 다음 안내부터 다시 보입니다. 생존 신호를 받은 적이 없으면 끄지 않습니다. LED 색은 그대로 남습니다(2026-12-17 작업 지시 68, T-130, 실기기 확인 필요).
- `voice_player`의 `set_emotion` 호출은 남아 있지만, 로봇 이름 없는 안내에서 `emotion_server`를 손으로 띄운 때만 동작합니다.

### LCD 그림 만들기

`lcd/happy.gif`, `lcd/guide_follow.png`, `lcd/guide_arrive.png`는 PC 에서 미리 만든 320×240 그림입니다. 로봇에는 한글 글꼴이 없어도 됩니다.

```bash
# 필요: src/pinky_pro, fonts-noto-cjk(Noto Sans CJK Bold), python3-pil
python3 src/frybot/frybot_voice/lcd/make_images.py
```

- `happy.gif`: `pinky_pro`(pinklab-art, Apache-2.0)의 `pinky_emotion/emotion/happy.gif`(1000×750, 68장)를 2장마다 1장, 320×240 으로 줄인 것. 34장, 10 Hz. 이어진 같은 장은 GIF 안에서 하나로 합쳐지고(23장) 읽을 때 시간만큼 되살립니다.
- `guide_follow.png`, `guide_arrive.png`: 검은 바탕에 흰 글자 두 줄. 글자 크기는 화면 너비에 맞춰 정합니다.

테이블 UI의 수령 확인 버튼과 FastAPI 주문의 음성 연동은 별도로 필요합니다. 예제 좌표 감시를 실행하려면 `monitor_demo_waypoints:=true`를 지정하세요.

관제의 단계별 안내는 `real.launch.py`·`sim.launch.py`에서 기본으로 켜지고 `voice:=false`로 끕니다(2026-12-15, 예전 `voice_robot_id`는 삭제). 이때 `voice.launch.py`를 따로 띄우면 소리가 두 번 납니다. 이때 `/voice_event`는 `{"event": "guide_arrive", "robot_id": "pinky1", "speak": true}` 형식이고, 안내 이름이나 문장만 보내는 위 형식도 계속 받습니다. LCD 화면과 LED 색은 `frybot_voice/expressions.py`의 표에서 바꿉니다.

재출발 안내 `restart_move`("다시 움직입니다.", 2026-12-17 T-139)는 대기열 맨 앞에 넣고, 재생을 시작하면 `/voice_started`에 안내 이름을 냅니다. 관제가 이것을 보고 로봇을 출발시킵니다(토픽은 I/F 승인 전).
