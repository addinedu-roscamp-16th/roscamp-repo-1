# PC B 소스 보존본 · 2026-12-21

PC B에서 따로 개발한 서버, 관제, 카메라 코드를 보존한다. 저장소 루트의 로봇 제어 및 배포 구성은 변경하지 않았다. 이 폴더는 변경분을 비교하기 위한 자료이며 독립 실행용 배포본은 아니다.

| 경로 | 출처와 범위 |
| --- | --- |
| operations/ | PC B의 local/frybot-20261216 커밋 077a3d9에서 변경한 파일에 현재 작업 내용을 반영했다. 기준은 f87cf27이며 원격 ffdac72와 트리가 같다. API, OpenAPI, DB 전환, ROS 73 수신기, 관제 화면, 좌석 인식과 합성 실험을 포함한다. |
| c920/ | 72d4697 이후 feature/seat-synthetic-1218의 e30ba63, afe9b9c 변경분 9개다. 좌석 가중치, 평가와 학습, 송신기 실험이 포함된다. |
| server/ | PC B의 ~/FryBot 아래 ROS 작업공간, 빌드와 배포 스크립트, 카메라, 모니터링, 음성, 점검 도구다. releases 하위 파일은 과거 배포 준비 자료다. |
| runtime/ | 실행 중인 ROS 이미지에 설치된 버전과 대조한 mobile_controller.py 및 httpd.py다. 빌드 입력과 달라 따로 보존했다. |
| db/schema-v4.sql | MySQL 8.4 운영 DB의 구조만 담았다. 원래 DEFINER와 AUTO_INCREMENT 시작값은 제거했다. 빈 테스트 DB에서 테이블 20개, 뷰 3개, 트리거 13개 생성을 확인했다. |

## 비교할 때 주의할 점

- operations/frontend/src/admin의 AdminApp.tsx, Hardware.tsx, Monitoring.tsx, Equipment73.tsx는 PC B에서 커밋하기 전의 작업본이다. 운영 UI에 모두 배포됐다는 뜻은 아니다.
- operations와 c920의 compare_mode.py는 서로 다른 시점의 코드다. 동일 경로 파일을 덮어쓰기 전에 기준 커밋과 양쪽 변경을 비교한다. 프리셋 9개는 루트 기준 커밋 6c848d3에 동일 내용이 있어 중복 저장하지 않았다.
- PC B의 실제 ROS 빌드는 server/ros_ws/src의 control, sim, web 패키지를 우선한다. server/ros-docker/observer.py와 operations/backend/ros_observer/observer.py도 별도 버전이다.
- 운영 API는 FRYBOT_SCHEMA=final, FRYBOT_DATA_SOURCE=SIM으로 동작했다. 운영 DB는 order_item.quantity를 사용한다. 루트의 v3 API는 qty를 참조하므로 직접 교체하면 주문 쿼리가 실패한다.
- db/schema-v4.sql은 빈 DB에서 구조를 검토하기 위한 파일이다. 운영 데이터, 스키마 버전 행, 계정, 접근 권한 및 초기 데이터가 없다. operations/backend/db/guide/schema.sql은 개발 당시의 초기화 예시다.
- 모니터의 장치 주소는 PC_A_IP, PC_B_IP 환경변수로 대체했다. 로컬 경로와 장치 이름, 과거 배포 스크립트의 대상 DB와 서비스 이름은 사용 전 확인한다. 일부 스크립트는 원래 환경에서 실행하면 DB 또는 서비스를 변경한다.
- 인증 파일, 운영 데이터 덤프, 로그, ROS 빌드 산출물과 Docker 바이너리는 제외했다. 음성 리소스는 저장소 루트의 frybot/frybot_voice/audio를 참고한다.
- COLCON_IGNORE와 conftest.py는 루트에서 ROS 패키지와 테스트가 중복 탐색되는 것을 방지한다. SHA256SUMS는 이 폴더에서 sha256sum -c SHA256SUMS로 검사한다.

## 추가 보존한 서버 도구

- server/practice-sim에는 좌석 시나리오 생성기와 검증기가 있다. 저장소 루트의 tools/occupancy_lab 프리셋을 읽도록 경로를 조정했다. 해당 폴더에서 python3 simulate.py 실행 후 python3 verify.py로 30장면 × 16좌석 × 200프레임을 검사한다. CSV는 재생성하므로 저장하지 않는다. 실제 영상 인식 성능 시험과는 별개다.
- server/monitor/frybot-id-watch.service는 실장비 도메인 73의 중복 ID 확인용이다. server/terminal의 b-session과 b-monitor는 PC B의 ~/.local/bin에서 쓰던 tmux 실행 도구다.
- server/runtime은 관제 화면 비교용 Playwright 스크립트다. test-admin.mjs는 화면에서 버튼을 누르므로 테스트 환경에서만 사용한다.
- server/releases/72d4697의 new-ros.yaml, new-api.override.yml 및 image는 당시 배포 후보의 구성이다. 현재 운영 이미지나 배포 승인 상태를 나타내지 않는다.
