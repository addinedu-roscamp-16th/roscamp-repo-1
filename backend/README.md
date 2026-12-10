# FryBot 백엔드와 DB

기존 로컬 FastAPI·MySQL 개발 소스입니다. React 웹 연동은 팀 I/F 목록과 저장소의 [OpenAPI 명세](../api/openapi.yaml)를 기준으로 보완합니다.

```bash
cp .env.example .env
# .env에 개발용 비밀번호를 설정한 뒤 실행
docker compose up -d --build
curl -f http://localhost:8000/health
```

FastAPI 문서는 `http://localhost:8000/docs`에서 봅니다. Adminer 기본 주소는 `http://localhost:8081`이고 `ADMINER_PORT`로 지정할 수 있습니다. ROS 자체 웹의 기본 포트는 8080입니다.

MySQL 초기화 SQL과 개발용 시드는 `db/init/`에 있습니다. 기존 볼륨에 스키마 변경을 적용할 때는 해당 변경의 마이그레이션 절차를 따릅니다. [개념 모델](docs/01_개념모델.md) · [논리 모델](docs/02_논리모델.md)

## ROS 주문 연동

ROS 2의 관제와 웹 서비스를 같은 인터페이스 정의로 다시 빌드합니다. FastAPI에 `FRYBOT_ROS_WEB_URL`을 ROS 웹 서비스 주소로 설정하고, API에서만 접근 가능한 네트워크를 사용합니다. 설정을 생략하면 기존 MySQL 단독 경로를 사용합니다.

방문 접수(`POST /api/visits`)는 관제 접수(`/api/visits`, CheckIn)를 먼저 불러 관제가 정한 테이블로 웹 방문을 만들고, 관제 방문 번호와 세션을 그 접수 요청 기록에 남깁니다. 주문은 이 연결을 쓰고, 이용 종료(`POST /api/visits/{id}/end`)는 관제 `/api/end_use`로 전달합니다. 방문 상태·테이블 목록·관리자 현황 조회 때 관제 `/api/state`로 방문·테이블 상태와 안내 단계를 맞춥니다(2026-12-10). 웹 DB 의 `dining_table` 에는 관제 지도의 테이블 번호가 모두 있어야 합니다. 관제가 재시작하면(세션 변경) 진행 중인 웹 방문은 다시 연결되지 않습니다. 관제 접수 없이 만든 방문은 예전처럼 `FRYBOT_ROS_VISIT_BINDINGS`(`{"42":{"visit_id":17,"session":"<관제 세션 UUID>"}}`, 세션은 `GET /api/order-state`)로 연결할 수 있습니다.

주문 접수는 관제의 승인 후 웹 주문과 관제 주문 번호를 저장합니다. 방문 상태와 관리자 현황 조회에서 관제 상태를 읽고, 완료·취소 상태를 DB에도 저장합니다. 시드 메뉴 치킨은 `FRIED`, 볶음밥은 `FRIED_RICE`에 대응합니다.
