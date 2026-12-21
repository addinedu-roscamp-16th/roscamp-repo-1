# FryBot 가상환경과 Unity·RViz 시연 (R7)
2026년 12월 21일 · 인수인계

**[R7 전체 ZIP 다운로드](https://github.com/addinedu-roscamp-16th/roscamp-repo-1/releases/download/frybot-r7-20261221/FryBot_Release_20261221_R7.zip)**

저장소에서 `simulation/FryBot` 폴더를 열면 RViz2와 Gazebo를 바로 실행할 수 있다. Unity는 아래 절차에 따라 에디터에서 실행하거나 빌드한다. Linux 실행본, 녹화 영상, GripTest 사진과 시연 로그는 전체 ZIP에 들어 있다. ZIP 사용자는 압축을 풀고 `FryBot` 폴더에서 명령을 실행한다.

**발표 영상**은 [FryBot_Unity_Demo.mp4](https://github.com/addinedu-roscamp-16th/roscamp-repo-1/releases/download/frybot-r7-20261221/FryBot_Unity_Demo.mp4)다. 별도 설치 없이 일반 동영상 플레이어에서 재생한다. 손님 안내, 볶음밥 조리, 미끄럼틀 이송, Pinky 적재, 4번 테이블 배달 순서로 진행된다. 12월 16일자 두 영상은 이전 버전 참고용이다.

## RViz2 조리 시연

[RViz 조리 영상 열기](https://github.com/addinedu-roscamp-16th/roscamp-repo-1/releases/download/frybot-r7-20261221/FryBot_RViz_Cooking.mp4) · 약 1분 27초, 1360×880, 30fps, 무음. ROS 설치 없이 접시 집기부터 Pinky 적재까지 확인할 수 있다. 터미널에서는 `bash start.sh rviz-video`로 연다.

`bash start.sh rviz`로 세 로봇팔의 조리 동작을 반복 재생한다. 터미널에서 Space로 일시정지, 1~5로 장면 이동, Q로 종료한다. [조작 방법과 데이터 구성](Cooking/README.md)을 참조한다. 접시를 받는 Pinky 1만 픽업 위치에 미리 정차시켰다. 밥알 효과와 서빙 주행은 제외했다.

![RViz 조리 시연](Cooking/preview.png)

## 같은 맵을 세 환경에서 열기

이 문서가 있는 폴더에서 터미널을 연다. 아래 명령 중 하나를 실행한다. 여러 창을 함께 보려면 각각 새 터미널에서 연다.

| 할 일 | 명령 | 필요한 환경 |
|---|---|---|
| Unity에서 맵 둘러보기 | `bash start.sh unity` | Linux x86_64 그래픽 환경 |
| Unity 시연 실행 | `bash start.sh demo` | 위와 동일. Unity 에디터 설치 없이 실행 가능 |
| RViz 조리 재생 | `bash start.sh rviz` | ROS 2 Jazzy, RViz2, rclpy, tf2_ros, visualization_msgs, NumPy |
| RViz에서 초기 배치 확인 | `bash start.sh rviz-map` | ROS 2 Jazzy, rviz2, robot_state_publisher, Python 3 |
| Gazebo에서 배치 확인 | `bash start.sh gazebo` | ROS 2 Jazzy, Gazebo Sim 8, OGRE |
| 완성 영상 열기 | `bash start.sh video` | 기본 MP4 플레이어, xdg-open |

Unity 맵에서 왼쪽 드래그로 회전하고 오른쪽 드래그로 이동한다. 휠은 확대·축소, R은 처음 시점, Esc는 맵 종료다. 시연 모드는 마지막 자막까지 재생한 후 창을 닫으면 된다.

| RViz | Gazebo | Unity |
|---|---|---|
| ![RViz](Preview/rviz.png) | ![Gazebo](Preview/gazebo.png) | ![Unity](Preview/unity.png) |

**공통 범위**는 주방, 테이블이 있는 매장, JetCobot 3대, Pinky 3대와 소품의 시작 배치다. RViz의 rviz-map 모드와 Gazebo는 이 배치를 정적으로 표시한다. Unity의 실험실 바닥, 조명, 자막은 내보내지 않는다. 재질과 조명 차이로 색상이 다르게 보일 수 있다. 정적 RViz 맵의 링크는 색상별로 묶여 있고 Gazebo 모델은 시각화 전용이다. 관절 제어, 충돌 시뮬레이션, 실물 로봇 연결은 포함하지 않는다.

## 맵이 바뀌었을 때

1. 아래 개발 절차에 따라 Unity 시연을 먼저 확인한다. Unity 소스나 데이터를 수정했다면 Linux 빌드까지 갱신한다.
2. `bash tools/export_map.sh`로 새 폴더에 맵을 생성한다. 출력된 두 명령으로 확인한다. 기존 Map 폴더는 그대로 남는다.
3. 채택할 경우 이전 Map을 백업한 뒤 새 폴더 이름을 Map으로 바꾼다. 배포 전 Preview의 화면 예시와 발표 영상도 갱신한다.

FryBotMap.cs가 Unity 시작 시점에 보이는 모델을 월드 좌표에서 미터 단위 STL로 저장한다. Unity (x,y,z)를 ROS (z,−x,y)로 바꾸고 삼각형 순서를 반전한다. Map/generate.py가 같은 STL에서 map.urdf와 map.sdf를 만든다. 정적 RViz 실행기는 임시 URDF에 현재 PC의 파일 경로를 넣는다. 다른 PC에서 폴더 구조를 유지하면 된다.

실행 환경은 Ubuntu에서 /opt/ros/jazzy/setup.bash를 사용한다. 정적 RViz 맵에서 화면이 비어 있으면 Fixed Frame이 world인지, /robot_description이 수신되는지 확인한다. 실행기가 ROS 도메인 73과 로컬 검색을 사용한다. Gazebo는 GZ_PARTITION=frybot_map_73을 사용한다. 기본 렌더러에서 화면 초기화 오류가 발생해 이 패키지는 OGRE로 실행한다.

조리 재생 데이터는 별도로 갱신한다. Unity에서 Linux 실행 파일을 다시 빌드한 후 `bash tools/export_cooking.sh`를 실행한다. 새 Cooking_new 폴더에서 run.sh로 확인하고 기존 Cooking을 백업한 뒤 교체한다. 정적 맵과 조리 재생 데이터의 갱신은 독립적이다.

## Unity 프로젝트를 수정하는 경우

1. Unity Hub에서 **6000.7.0f1**로 `FryBotDemo` 폴더를 연다. 처음 열면 패키지 다운로드와 임포트에 시간이 걸릴 수 있다. 시연 데이터가 포함되어 있어 Python이나 ROS, 실물 로봇 없이 재생할 수 있다.
2. `Assets/Scenes/FryBotDemo.unity`를 열고 ▶ Play를 누른다. 편집 화면에서는 카메라와 감독 오브젝트만 보여도 정상이다. Play 시 장면을 생성한다.
3. 아래 순서로 확인한다. 에디터는 정상 종료와 이송 오류 모두 자동으로 재생을 멈출 수 있으므로 마지막 자막과 Console을 함께 확인한다.

| 순서 | 화면에서 확인할 내용 | 문제가 생기면 |
|---|---|---|
| 안내 | Pinky 2가 손님 안내를 시작한다 | Director의 GuideRoute와 지도 노드 확인 |
| 조리 | aa85가 빈 접시와 뒤집개를 집고 aab4가 웍을 움직인다 | Console의 Grip 로그와 손끝 위치 확인 |
| 이송 | 접시가 미끄럼틀 끝에 도착하고 Pinky 1이 D1_STOP에 대기한다 | Plate at slide end 로그와 도착 시간 확인 |
| 적재 | aa1f가 접시를 후면 거치대에 올린다 | Plate on Pinky 로그와 OnPinky 판정 확인 |
| 배달 | A4에서 ‘배달 완료’가 뜨고 접시는 트레이에 남는다 | Drive 경로와 자막 확인 |

**다음 담당자의 첫 작업**은 발표용 PC에서 위 흐름을 끝까지 재생하고 집는 순간에 손가락과 소품이 겹치거나 떠 보이는지 확인하는 것이다. 수정한 경우 새 영상을 녹화한다. 이 프로젝트는 기록된 동작을 시각화한다. 소품 부착, 밥 채우기, 미끄럼틀 이동과 밥알의 낙하 경로는 코드로 연출하며 실물의 충돌이나 파지력을 검증하지 않는다.

## 수정할 파일

`FryBotDemo/Assets/Scripts/`에서 시작한다.

- **FryBotDirector.cs**의 Show는 순서와 자막, PlayMotion은 관절과 그리퍼 이벤트, Drive는 주행을 맡는다. 씬의 FryBot Demo 오브젝트에서 조리 1.6배, 접시 이송 1.3배, 주행 0.20 m/s를 조정한다. 속도를 바꾸면 D1_STOP 도착 시점도 다시 확인한다.
- **FryBotProps.cs**에서 손끝, 소품 초기 위치, 집기와 놓기, 미끄럼틀, 트레이를 맞춘다. 현재 배치는 조리 원본 시간 약 6초(접시), 27초(뒤집개), 87.5초(미끄럼틀), 이송 동작 6.5초와 17초에 맞췄다. 동작 교체 시 이 지점부터 확인한다.
- **FryBotWorld.cs**는 모델과 관절을 구성한다. **MiniJson.cs**는 JSON을 읽는다. 씬 복구용 메뉴 ‘FryBot → 시연 장면 다시 만들기’는 씬을 덮어쓰므로 수동 편집분을 먼저 백업한다.
- 지도는 tools/roadmap_v07.json, 핑키 모델은 tools/pinky.urdf와 pinky_stl에 있다. single_holder_reconstructed는 1구 받침 복원 참고 자료다.

## 동작 또는 모델 교체 시에만

inputs에는 팀 주방 장면 kitchen_aha3d_v1과 motion_share의 볶음밥22.json, 접시옮기기1215.json 사본이 있다. 팀 저장소 변경은 자동 반영되지 않는다. 파일명을 바꾸면 tools/build_package.py의 MOTION_SET도 변경한다. 동작 관절값은 라디안이며 자세 angles는 도 단위다.

압축을 푼 FryBot 폴더에서 실행한다. 생성기는 기존 StreamingAssets/FryBot/meshes의 bin 파일을 지우고 다시 쓰므로 먼저 사본을 보관한다. 아래 버전으로 확인했다.

```bash
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install numpy==1.26.4 scipy==1.11.4
python3 tools/build_package.py
python3 tools/check_package.py
```

기준 출력은 주방 61개, 매장 1개, Pinky 18개 노드와 메시 208개다. ROS 좌표 (x,y,z)는 Unity (-y,z,x)로 변환한다. 조리 동작과 소품을 맞추기 위해 robot1·robot2 받침의 회전각을 Unity 데이터에서만 0으로 보정했다. 원본 URDF는 유지했다.

검사 도구는 MOUNT_RPY 보정을 반영한 초기 자세의 7개 지점을 비교한다. 기준 위치 차이는 표시 정밀도에서 0.000 mm다. 원본과 비교하려면 `python3 tools/check_package.py --raw`를 쓴다. 이 경우 보정 때문에 최대 약 289.84 mm 차이가 난다. 이 검사는 전체 동작이나 화면 품질을 보장하지 않는다.

## Linux 빌드와 녹화

전체 ZIP의 Build 폴더에 Linux x86_64 실행본이 포함되어 있다. 바로 실행하려면 아래 두 명령을 사용한다. 소스를 수정한 경우 Unity Hub에서 Linux 빌드 모듈을 준비하고 ‘FryBot → 리눅스 실행 파일 빌드’를 선택한다. 실행 파일을 옮길 때는 Build 폴더 전체를 유지한다. 다음 명령은 FryBot 폴더 기준이다.

```bash
chmod +x FryBotDemo/Build/FryBotDemo.x86_64
./FryBotDemo/Build/FryBotDemo.x86_64
```

녹화는 그래픽 환경과 FFmpeg(libx264)가 필요하다. `bash tools/record.sh`를 실행하면 Recordings/take.* 아래에 1920×1080, 30fps 무음 FryBot.mp4와 로그, JPG 프레임이 남는다. 디스크 여유를 확인하고 영상 검수 뒤 해당 회차의 JPG를 정리한다. 이전 녹화본은 유지된다.

접시 이송만 진단하려면 아래 명령으로 근접 사진과 로그를 만든다. Transfer test True를 확인한다. 이 모드는 매장 배달까지 검사하지 않는다.

```bash
./FryBotDemo/Build/FryBotDemo.x86_64 -frybotGripTest "$PWD/grip" -logFile "$PWD/grip.log"
```

## 12월 20일 확인 결과

- 전달용 사본에서 Linux 빌드 성공. 수정된 실행본으로 집기 진단을 실행해 접시, 뒤집개, 미끄럼틀, aa1f 이송, Pinky 적재까지 확인했다. 최종 로그는 **Transfer test True**다. GripTest에 근접 사진 86장과 result.txt가 있다. aa1f로 시작하는 사진이 마지막 이송 구간이다.
- 전달용 도구는 포함된 inputs에서 원본을 읽는다. 메시 이름 계산에 쓰던 절대 경로를 상대 경로로 바꿨다. 재생성한 메시의 파일명 대신 내용으로 대조해 기존 씬과 일치함을 확인했다. 초기 자세 검사 결과는 FK.txt에 있다.
- 최종본에서 RViz, Gazebo, Unity 맵을 실행했다. Unity 맵 내보내기 결과와 공통 맵의 색상별 삼각형 구성이 같다.
- Unity 녹화 모드에서 4번 테이블 도착까지 확인했다. Preview/demo.log에 주요 이벤트가 기록되어 있다. 발표 영상은 1920×1080, 30fps, H.264 무음이며 약 1분 49초 분량이다.

## 시연 수정 5차

- aa1f 옆 라즈베리파이 상자는 받침과 함께 이동한다. 상자 밑면과 받침 상단의 높이를 맞췄다.
- aab4 고정 본체는 뒤집개 로봇과 평행하게 놓았다. 기존 −15° 보정은 첫 회전 관절에 적용해 웍의 이동 경로를 유지한다.
- 충전소 뒤 벽을 40 mm 바깥으로 옮겨 Pinky 1의 트레이와 31 mm 간격을 뒀다. 매장 상판과 바닥, 벽, 가구를 주방 방향으로 115 mm 옮겼다. 주방과 맞닿는 앞다리는 그대로 두었다. 픽업 위치를 유지하면서 벽을 일자로 연결했다. 정차 시 트레이 끝은 벽 안쪽으로 10.9 mm 떨어져 있다.
- 4구 받침은 54 mm 간격이다. 앞쪽부터 받침 로컬 Z +81, +27, −27, −81 mm 순서다. +81 mm 홈을 원래 손끝 위치에 맞췄다. 4개를 채운 상태로 시작하고 조리 동작 6초에 plate_slot1을 집는다. 원본 동작은 변경하지 않았다.
- 이 변경은 시연용 맵에만 적용된다. 실측 지도 원본과 로봇 동작 파일은 유지했다. 픽업 정차 위치는 tools/build_package.py에서 지정하므로 장면 생성 후 Unity를 다시 빌드한다.
- `python3 tools/check_layout.py`로 내보낸 맵 치수를 확인한다. Preview/layout.txt가 기준값이다. 이 검사는 색상별 STL을 기준으로 하므로 재질을 바꾸면 검사할 색 번호도 바꾼다.

- 1구 받침 중심은 로컬 좌표 (0, 16, 0) mm다. 접시가 손에서 떨어질 때 가장 가까운 90° 단위 방향으로 돌려 홈과 평행하게 놓는다. GripTest/t022.0_front.jpg에서 위에서 내려다본 상태를 확인할 수 있다.
- FryBotRice.cs가 밥알과 당근, 파, 달걀 1,035개를 하나의 메시로 그린다. 젓기 전에는 밥알이 웍과 함께 움직이고 웍 안에서의 위치는 변하지 않는다. 뒤집개가 밥을 밀 때마다 일부가 가장자리를 넘어 접시로 떨어진다. 접시에 쌓인 뒤에는 접시와 함께 움직인다. GripTest/t067.5_side.jpg에서 확인할 수 있다.
- 녹화 옵션 `-frybotFromFrame N`은 N번째 프레임부터 저장하고 `-frybotUntilFrame M`은 M 직전에 저장을 종료한다. 두 값 모두 0부터 센다. 동작은 매번 처음부터 재생한다.

### 볶음밥 이송 확인

[담는 장면만 재생](https://github.com/addinedu-roscamp-16th/roscamp-repo-1/releases/download/frybot-r7-20261221/FryBot_Pour.mp4) 또는 전체 영상의 약 40~59초를 확인한다. 원본 동작에서 뒤집개와 밥이 맞닿는 세 구간에 맞춰 44.65초, 49.55초, 54.55초부터 알갱이를 밀기 시작한다. 마지막 동작은 밥 위로 지나가므로 추가로 흘리지 않는다. 낙하가 화면에서 보이도록 각 알의 비행 시간을 연장했다. 물리 엔진의 입자 충돌 계산 없이 포물선과 작은 반동으로 연출한다. 동작 파일을 교체하면 FryBotRice.cs의 starts, lengths와 카메라 컷을 재점검한다.
