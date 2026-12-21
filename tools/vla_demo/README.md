# FryBot 테이블 시뮬레이터

합성 이미지와 한국어 지시를 받아 이동 전후를 보여 주는 규칙 기반 VLA 개념 예제입니다. 학습된 정책, 음성 인식, 실물 제어, 카메라 안전 판정은 포함하지 않습니다. ROS와 외부 API에 연결하지 않습니다.

Colab에서 FryBot.ipynb를 열고 CPU 런타임에서 모두 실행하세요. 마지막 셀의 지시나 장애물 설정을 바꿔 다시 실행할 수 있습니다. 노트북 안에 예제 코드가 들어 있어 저장소를 복제할 필요가 없습니다.

로컬에서는 Python 3 및 Pillow가 필요합니다.

```bash
python3 demo.py
python3 -m unittest -v
```

01은 왼쪽, 02는 가운데, 03은 오른쪽입니다. 빨간 블록과 파란 블록을 지원합니다. 장면이 정의된 픽셀과 다르거나 대상이 모호하거나 경로가 막혔으면 HOLD로 화면을 유지합니다. PICK_PLACE는 미리보기용 표기입니다.

## 녹화 영상과 음성으로 대상 찾기

기존 합성 이미지 예제와 별도로 recorded.py가 영상의 일부 프레임에서 YOLO로 사람과 물체를 검출합니다. 명령은 텍스트 또는 Whisper 음성 전사 중 하나를 사용합니다. 학습된 로봇 행동 정책은 사용하지 않습니다. 허용 대상은 컵, 그릇, 숟가락, 포크, 휴대폰입니다. 원하는 대상이 매 표본에 하나씩 있고 사람 검출이 없을 때만 SHOW_TARGET을 제안합니다. 나머지는 HOLD입니다. 표본 사이의 변화, 누락된 사람, 손, 다른 장애물 및 물체의 동일성은 판정할 수 없습니다. 로봇 안전 판정에 사용하지 마세요.

### PC A에서 파일로 검증

Python 3.12, FFmpeg, 신뢰하는 로컬 가중치가 필요합니다. 검증 버전은 torch 2.15.0+cu132, ultralytics 8.4.203, openai-whisper 20250625, OpenCV 5.0.0입니다. CPU 추론으로 실행했습니다. 영상·음성 파일과 모델은 저장소에 넣지 않습니다.

```bash
python3 recorded.py --video recording.mp4 --yolo yolo11n.pt --text '휴대폰을 찾아 주세요' --offline > result.json
python3 recorded.py --video recording.mp4 --yolo yolo11n.pt --audio command.wav --whisper small.pt --language ko --offline > voice.json
python3 -B -m unittest -v
```

--start는 첫 프레임 번호, --end는 마지막 다음 번호입니다. --samples 기본값은 5입니다. --previews 디렉터리를 지정하면 주석을 붙인 원본 프레임을 로컬에 저장하므로 개인정보에 유의하세요. 처리 오류는 HOLD와 종료 코드 1을 반환합니다.

### Colab CPU와 GCP용 작업 이미지

기본 실행은 Colab CPU 세션을 할당하며 컴퓨팅 단위가 소모될 수 있습니다. --offline은 로컬 전용입니다. 기본값 또는 --colab을 사용하면 로그인된 colab CLI로 decide.py를 CPU 세션에서 실행하고 결과를 로컬 판단과 대조합니다. 입력은 허용된 대상 이름과 표본별 검출 이름 목록입니다. 영상·음성·전사문은 보내지 않습니다. 세션은 CLI가 실행 후 종료합니다. 통신 실패 시 작업을 진행하지 마세요. colab --public-api status로 남은 세션을 확인하세요.

```bash
docker build -t frybot-vla:colab-1221 .
# google-colab-cli 0.8.1이 설치된 로그인 환경에서 수행합니다.
GOOGLE_CLOUD_QUOTA_PROJECT=oneteam-colab python3 docker_check.py < result.json
```

docker_check.py는 로컬에서 직접 빌드한 이미지에 단기 사용자 인증을 표준 입력으로 전달합니다. 신뢰할 수 있는 로컬 Docker에서만 사용하세요. 이미지·Git에 자격 증명을 넣지 않습니다. Cloud Run Job용 진입점은 cloud_entry.py입니다. 배포하려면 프로젝트 설정, 작업 실행 권한, 만료 전 교체할 단기 인증 파일(FRYBOT_ACCESS_FILE), GOOGLE_CLOUD_QUOTA_PROJECT와 FRYBOT_OBSERVATION이 필요합니다. FRYBOT_OBSERVATION은 result.json의 observation 객체만 JSON 문자열로 지정합니다. Cloud Run 배포와 인증 갱신 자동화는 검증하지 않았습니다.

### PC B에서 SIM 미리보기 수신 확인

```bash
source ~/FryBot/ros-docker/host-env.bash 74
python3 -B sim_preview.py < result.json
```

동일한 실행 ID를 ROS와 로컬 SIM API에서 확인하고 /frybot_demo/vla/preview에 결과만 한 번 발행합니다. 자체 확인용 구독자가 수신하면 SIM_RECEIVED를 출력합니다. FMS 명령, 실제 로봇 동작, 관리자 화면 표시 기능은 없습니다. ROS 도메인 73은 실행 전에 거부합니다.

## JetCobot aa85 연결 준비

목표는 FryBot의 jetcobot3 / jetcobot_aa85 / cook_arm_a입니다. recorded.py는 기본적으로 Colab에서 규칙 기반 판단을 받고 로컬에서 같은 결과인지 확인합니다. Codex API 호출이 없습니다. 대상 표시 요청은 접시 집기 지시로 변환되지 않습니다. 아직 SmolVLA 모델 학습·추론은 포함하지 않습니다.

PC B에서 검증된 ROS 환경을 불러온 뒤 실행합니다.

```bash
cd ~/FryBot/integration-1221/tools/vla_demo
source ~/FryBot/ros-docker/host-env.bash 74
source ~/FryBot/releases/verify-c37a6cb/install/local_setup.bash
python3 -B arm_check.py
python3 -B arm_check.py --observe 74
```

첫 명령은 네트워크 없이 실제 ArmJob Goal/Feedback/Result 직렬화와 접시 집기 5단계, 놓기 6단계를 검사합니다. 두 번째는 SIM의 마스터와 팔 상태를 6초간 읽습니다. --observe 73은 실물 점검 시간에 해당 도메인 설정으로만 사용하세요. 어느 경로에도 명령 전송 기능은 없습니다. 관찰 결과는 구동 허가가 아닙니다.

- 관제 인터페이스는 /frybot_arm/arm_job, cook_cell입니다. PICK_PLATE와 PLACE_PLATE는 기존 조리 공정 일부로, 독립 실행의 시작·종료 자세를 확인해야 합니다.
- /cook_arm_a/joint_states 6축은 라디안입니다. 대기 자세 설정은 도 단위입니다. off_base는 설정한 기준 자세와 다르다는 뜻입니다. 그리퍼 위치와 실제 파지 여부는 이 6개 값만으로 알 수 없습니다.
- SmolVLA 데이터 수집 전 aa85 카메라의 실제 보정 상태와 그리퍼 피드백을 확인하세요. 같은 시각 기준으로 카메라 영상·관절 관측·별도 그리퍼 실측·제어 목표·지시·성공 여부를 기록해야 합니다. 현재 녹화 영상의 휴대폰 검출 결과는 로봇 시연 데이터로 쓰지 않습니다.

## JetCobot 연구용 SmolVLA 단독 검증

PC A의 인증된 Colab CLI에서 이 디렉터리의 `bash run_smolvla_l4.sh`를 직접 실행할 때만 L4를 요청합니다. 컴퓨팅 단위가 소모됩니다. 사용자가 지정한 모델 검증 장비는 NVIDIA L4입니다. 할당 실패 시 다른 GPU로 전환하지 않습니다. CLI가 실행을 마치면 `colab --public-api status`와 `colab usage`로 잔여 세션을 확인하세요.

smolvla_l4.py는 임시 Colab 환경에서 LeRobot 0.7.1을 설치한 뒤 공개 smolvla_base 가중치로 합성 영상 3개, 6차원 가상 상태, 영어 지시를 처리합니다. 실제 카메라나 관절을 읽지 않습니다. 출력 크기와 유한성만 검사하며 수치 자체를 저장하거나 전송하지 않습니다. 새 세션에서는 다시 설치합니다.

기존 recorded.py의 물체 표시·보류 판단은 별도 CPU 작업입니다. 새 모델은 FMS, ROS, Docker Compose 및 JetCobot 제어 루프에 연결되어 있지 않습니다. 6차원 출력이 aa85의 관절 6개와 같다고 가정하지 마세요. 카메라 배치, 관절 순서·단위·정규화, 그리퍼 실측과 행동 정의를 검증한 뒤 JetCobot 시연 데이터로 별도 평가해야 합니다.
