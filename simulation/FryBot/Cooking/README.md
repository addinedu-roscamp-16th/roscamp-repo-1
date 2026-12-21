# FryBot · RViz2 조리 시연

Ubuntu 24.04와 ROS 2 Jazzy 환경에서 이 폴더를 통째로 풀고 터미널에서 실행한다. Unity 설치나 로봇 연결은 필요 없다.

```bash
bash run.sh
```

RViz가 열리면 주방을 중심으로 약 84초간 반복 재생한다. 4구 받침 앞쪽의 접시를 1구 받침으로 옮긴다. 웍과 뒤집개를 움직이고 빈 접시를 미끄럼틀에 놓는다. 세 번째 팔이 정차한 Pinky 1의 트레이에 접시를 올리며 끝난다. 밥알 효과, 안내, 주행, 배달은 표시하지 않는다.

![웍과 뒤집개](preview.png)

## 재생 제어

RViz에서 마우스로 시점을 조절한다. 아래 단축키는 **실행한 터미널**을 클릭한 뒤 누른다.

| 키 | 동작 |
|---|---|
| Space | 일시정지 또는 재생 |
| R | 처음으로 이동 |
| A / D | 5초 뒤로 / 앞으로 |
| 1 / 2 / 3 | 빈 접시 준비 / 뒤집개 집기 / 웍 조리 |
| 4 / 5 | 미끄럼틀 이송 / 세 번째 팔의 적재 |
| Q | 종료 |

```bash
bash run.sh --once
bash run.sh --start 33 --paused
bash run.sh --speed 0.5
python3 verify.py
```

--once는 마지막 장면에서 멈춘다. 시간은 Unity 조리 시연 시작부터 센다. 기본 속도는 Unity의 조리 1.6배, 접시 전달 1.3배를 반영한 값이다. --speed는 여기에 곱하는 배율이다. 실제 표시 속도는 그래픽 환경에 따라 달라진다.

## 실행 환경과 원리

/opt/ros/jazzy/setup.bash, rviz2, rclpy, visualization_msgs, tf2_ros 및 시스템 Python 3의 NumPy를 사용한다. 로컬 검색과 ROS 도메인 74를 쓴다. 같은 PC에서 두 시연을 동시에 띄울 때는 두 번째 터미널에서 `FRYBOT_DOMAIN=75 bash run.sh`로 실행한다.

RViz의 Fixed Frame은 world다. /frybot_demo/kitchen은 고정 모델, /frybot_demo/cooking은 움직이는 모델의 MarkerArray 토픽이다. --no-gui로 실행하면 같은 도메인에서 cook.rviz 설정을 사용하는 구독자가 연결될 때 시작한다. 이 프로그램은 실물 로봇의 제어 명령을 발행하지 않는다.

Unity의 CookingExport.cs가 실제 시연의 PlayMotion과 소품 동작을 30Hz로 기록한다. parts.tsv의 순서로 각 프레임의 위치 XYZ(m), 회전 XYZW, 마지막에 두 그리퍼의 너비(m)를 poses.bin에 little-endian float32로 저장한다. 재생기가 손가락 벌어짐을 복원한다. 각 프레임에서 물체의 자세를 재생하므로 별도의 충돌 계산은 없다. verify.py는 현재 시연의 접시 위치와 동작을 검사한다. 맵과 동작을 변경하면 검증 기준도 확인한다.
