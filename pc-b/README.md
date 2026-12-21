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
