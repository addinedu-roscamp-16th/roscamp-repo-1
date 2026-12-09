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

`GET /api/order-state` 응답에서 현재 관제 `session`을 확인합니다. 웹 방문과 ROS 방문을 같은 테이블에서 각각 접수·착석한 뒤 `FRYBOT_ROS_VISIT_BINDINGS`에 웹 방문 번호를 키로, 관제 방문 번호와 세션을 값으로 설정합니다. 예시는 `{"42":{"visit_id":17,"session":"<관제 세션 UUID>"}}`입니다. 방문 자동 등록·매핑은 별도 작업입니다. 관제가 재시작하면 새 방문과 세션을 확인한 뒤 매핑을 갱신합니다.

주문 접수는 관제의 승인 후 웹 주문과 관제 주문 번호를 저장합니다. 방문 상태와 관리자 현황 조회에서 관제 상태를 읽고, 완료·취소 상태를 DB에도 저장합니다. 시드 메뉴 치킨은 `FRIED`, 볶음밥은 `FRIED_RICE`에 대응합니다.
