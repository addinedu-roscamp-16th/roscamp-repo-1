# 실장비 상태 수신

ROS 2 Jazzy 도메인 73에서 실행하는 조회 전용 서비스입니다. 8181/status의 devices에는 최근 3초간 수신한 장비만 포함합니다. ros.publishers는 발견한 발행자 수, ros.received는 시작 이후 메시지 건수입니다. 장비 ID가 같으면 한 항목으로 표시됩니다.

관제 PC의 frybot-ros 이미지에는 frybot_interfaces 및 frybot_ai가 필요합니다. 기존 observer 서비스에서 이 폴더의 observer.py를 /app/hardware.py에, udp.xml을 /app/udp.xml에 읽기 전용으로 연결합니다. host 네트워크와 아래 환경을 사용합니다.

```yaml
ROS_DOMAIN_ID: "73"
ROS_AUTOMATIC_DISCOVERY_RANGE: SUBNET
RMW_IMPLEMENTATION: rmw_fastrtps_cpp
FASTRTPS_DEFAULT_PROFILES_FILE: /app/udp.xml
```

ROS 환경과 워크스페이스를 로드한 뒤 이 폴더에서 다음 명령으로 발행자별 GID와 장비 ID를 대조합니다. 수신 기능만 실행하며 제어 서버를 시작하지 않습니다.

```bash
python3 -m unittest test_observer73
cmake -S status73 -B /tmp/frybot-status73
cmake --build /tmp/frybot-status73
ROS_DOMAIN_ID=73 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/udp.xml" /tmp/frybot-status73/status73
```
