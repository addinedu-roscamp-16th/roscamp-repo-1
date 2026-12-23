# 관제 전체 비상 정지와 재개

관리자 화면 상단에서 대상이 실물인지 시뮬레이션인지 먼저 확인한다. 전체 정지가 확인된 경우에만 전체 재개가 보인다. 전체 재개 후에도 개별 정지와 보류는 유지되며 조리는 별도 확인 후 재시도한다. 이 화면은 FMS 명령과 상태를 표시한다. 각 장치의 물리적 정지 여부는 별도로 확인한다.

## 연결

- FastAPI의 GET /api/admin/fleet-stop은 FMS의 현재 실행 ID, 출처, 시각, 전체 정지 상태와 유지 목록을 읽는다. 3초 이상 갱신되지 않은 상태나 출처 불일치, 읽기 전용 세션은 거절한다.
- POST는 command(ESTOP 또는 RESUME), run_id, source, observed_at을 받는다. 서버가 현재 실행 정보를 대조하고 기존 FMS /api/admin/operations에 대상 ALL로 보낸다. 재개 시 5초를 넘긴 확인 정보는 거절한다. 응답이 불명확하면 자동으로 명령을 반복하지 않는다.
- FRYBOT_DATA_SOURCE와 FRYBOT_ROS_WEB_URL은 같은 대상이어야 한다. SIM은 8080, REAL은 8180이다. FMS가 토큰을 요구하면 브라우저에서 한 번 입력해 전달하며 저장하지 않는다.
- FMS가 로컬 관리자만 허용하고 일반 API가 다른 네트워크에 있다면 관제 PC에서 backend/api 디렉터리의 전용 앱을 실행한다. FMS와 동일한 대상 환경을 설정한 뒤 uvicorn fleet_stop:app --host 127.0.0.1 --port 18182 로 실행한다. Vite 시작 시 FLEET_STOP_LOCAL=1을 설정하면 이 경로만 로컬 앱으로 보낸다. 외부 프록시로 로컬 관리 경로를 공개하지 않는다.

## 검증

- backend/api에서 python -m unittest test_fleet_stop test_ros_recovery
- frontend에서 npm test 및 npm run build
- 브라우저 시험은 다른 장비에 연결되지 않은 독립 SIM 전용이다. 127.0.0.1:15177에서 Vite를 실행하고 전용 SIM 백엔드로 연결한다. Chrome과 playwright-core를 사용할 수 있는 환경에서 frontend의 node scripts/check-fleet-stop.cjs를 실행한다. 실제 명령을 전송하므로 운영 서버를 사용하지 않는다.
