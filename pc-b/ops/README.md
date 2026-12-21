# PC B 운영 확인 · 2026-12-21

- PC B에서 `python3 pc-b/ops/status.py`를 실행한다. 종료값 0은 SIM 및 실장비 수신 조건 통과, 1은 SIM 또는 조회 실패, 2는 SIM 정상이나 실장비 조건 미충족이다. 실물 주행이나 정지 기능은 시험하지 않는다.
- SIM은 도메인 74와 포트 8080, 실물 관측기는 도메인 73과 포트 8181을 쓴다. 실물 제어 상태는 8180에서 확인한다. FMS가 이미 있으면 두 번째 제어기를 실행하지 않는다. 안내 서버 8095는 중지하고 SIM 이미지의 FRYBOT_AI_GUIDES_URL을 none으로 두었다.
- 관리자 화면은 PC B의 127.0.0.1:5173/admin에서 제공한다. 사용자 systemd 서비스 frybot-frontend가 기존 프런트엔드 작업 폴더를 사용한다. Git 동기화는 ~/FryBot/roscamp-repo-1-sync에서 main만 fast-forward 한다. C920 작업 폴더와 운영 소스는 따로 유지한다.
- 루트 backend/api는 기본 v3와 PC B의 FRYBOT_SCHEMA=final 및 FRYBOT_DATA_SOURCE=SIM 조합을 지원한다. final은 v4 및 8080 주소가 필요하다. 컨테이너 시작 시 스키마 검사를 수행하며 실패 시 배포를 멈춘다. check-api.sh는 로컬 mysql:8.4 이미지와 후보 API 이미지를 사용해 격리 시험한다.
- build-sim.sh는 PC B에 있는 ROS Jazzy 런타임 원본과 선택한 커밋의 frybot 디렉터리를 사용한다. check-sim.sh로 네트워크 없는 환경에서 먼저 검사한다. activate-sim.sh는 기존 jazzy-local 및 backend-api에서 처음 교체할 때 사용한 스크립트다. 재실행용이 아니다. 이미지 교체 전 유휴 상태와 DB 작업을 점검한다. 실패 시 백업한 Compose 설정을 복원한다.
- 소스 보존본 operations는 이전 작업을 비교하기 위한 파일이다. API를 다시 빌드할 때는 루트 backend/api를 사용한다. DB 접근 정보는 배포 호스트에서 주입하며 이전 커밋의 비밀번호는 별도로 교체한다.

## 실물 관제 화면 8180

PC B의 http://127.0.0.1:5173/admin/hardware 에서 실물 관제 열기를 선택한다. http://127.0.0.1:8180/admin 으로 직접 열 수도 있다. PC B의 사용자 서비스 frybot-real-view가 로컬 주소에서만 동작한다. real73의 view.py와 index.html은 ~/FryBot/real73, 서비스 파일은 ~/.config/systemd/user에 설치한다. ~/FryBot/ros-docker/host-env.bash와 기존 ROS Jazzy 환경이 필요하다.

기존 중앙 제어기와 FMS가 발행하는 /frybot/state 및 /fms/state를 도메인 73에서 구독한다. 실제 실행 ID는 변경하지 않는다. 고유 발행자, central_control의 scenario=real, use_sim_time=false를 확인한다. 시뮬레이션 월드가 감지되거나 상태 수신이 3초 이상 끊기면 /api/state는 503을 반환한다.

8181/status의 monitoring은 관제 데이터 연결을 뜻한다. control은 명령을 지원하는 기존 제어 서비스 전용이며 조회 전용일 때 false로 유지한다. 실물 AMR 온라인 여부와 관제 연결은 별도다. 이 서비스는 실물 제어 명령을 보내지 않으며 기존 FMS, 8080 시뮬레이션, 8081 서비스를 그대로 둔다.
