# FryBot DB 선택적 암·복호화 기술 검증 보고서

- **작성일:** 2026-12-02
- **검증 기간:** 2026-12-01 ~ 2026-12-02
- **검증 상태:** AES-256-CBC 및 AES-256-GCM 로컬 Docker MySQL 연동 검증 완료
- **운영 적용 상태:** 미적용 (가상 데이터 기반 POC)
- **근거:** 사용자 제공 MySQL/Python 실제 실행 출력 및 테스트 소스 코드

## 1. 검증 목적

FryBot DB의 모든 데이터를 암호화하지 않고, 기밀정보가 포함되는 컬럼 또는 JSON 내부 항목만 암호화하여 저장한다. 일반적인 주문·로봇 제어·상태 조회 데이터는 기존 구조를 유지하며, 기밀정보는 권한이 검증된 요청에 한해 복호화할 수 있도록 하는 것이 최종 목표이다.

이번 검증은 실제 운영 데이터를 변경하기 전 암호화, DB 저장, 조회, 복호화 및 데이터 변조 차단이 가능한지 확인하기 위한 기술 검증(POC)이다. 권한 기반 복호화 및 영구 키 관리는 별도 구현 대상이다.

## 2. 검증 환경

| 항목 | 내용 |
|---|---|
| OS 및 실행 환경 | Ubuntu / 로컬 Docker / Python 가상환경(.venv) |
| Docker 컨테이너 | `frybot-mysql` |
| DBMS | MySQL 8.4.13 |
| 데이터베이스 | `frybot_db` |
| 기존 DB 구성 | 테이블 18개, VIEW 3개 (프로젝트 기준) |
| CBC 구현 | MySQL `AES_ENCRYPT()`, `AES_DECRYPT()` |
| GCM 구현 | Python `cryptography`의 `AESGCM` |
| DB 연동 | `mysql-connector-python`, TCP 127.0.0.1:3306 |
| GCM 테스트 계정 | `frybot_gcm_test` (테스트 전용) |
| 테스트 키 | 실행마다 생성되는 임시 256비트 키; 출력·영구 저장하지 않음 |
| CBC IV / GCM Nonce | 각각 16바이트 / 12바이트 |
| GCM 인증 태그 | 16바이트 |

### 2.1 기존 암호문 저장용 컬럼

사용자가 확인한 실제 스키마에는 다음 네 개의 암호문 저장용 컬럼이 존재한다.

| 테이블 | 컬럼 | 자료형 | NULL 허용 |
|---|---|---|---|
| `event_log` | `message_encrypted` | BLOB | YES |
| `event_log` | `detail_encrypted` | BLOB | YES |
| `vision_result` | `detail_encrypted` | BLOB | YES |
| `incident` | `error_message_encrypted` | BLOB | YES |

암호문 저장용 컬럼은 존재하지만, 이번 GCM POC는 임시 테이블의 JSON `payload`를 사용했다. 해당 BLOB 컬럼에 대한 실제 앱 저장·조회 연동은 검증하지 않았다. CBC POC 역시 기존 BLOB 컬럼이 아닌 임시 테이블을 사용하였다.

## 3. 암·복호화 대상

| 테이블 | 컬럼 | 실제 자료형 | 테스트 데이터 | 선정 이유 |
|---|---|---|---|---|
| `event_log` | `message` | VARCHAR(500) | 테스트: Pinky AMR 1번 장애 발생 | 내부 로그의 기밀정보 보호 가능성 |
| `incident` | `error_message` | VARCHAR(500) | 테스트: 모터 통신 연결 실패 | 장애 상세 정보 보호 가능성 |
| `vision_result` | `detail` | JSON | `person_ref: TEST-PERSON-001` | JSON 내부의 개인 식별정보 보호 가능성 |

`vision_result.detail`의 `person_ref`는 검증을 위한 가상 필드이며 실제 인터페이스의 확정된 항목이 아니다. 로봇 제어용 일반 항목으로 가정한 `distance` 및 `person_detected`는 평문을 유지하였다.

`event_log.detail`, `task_receipt.response_result`는 기밀정보가 실제 포함되는 경우에만 추가 검토한다. `task_receipt.input_hash`는 해시 저장 용도이며 복호화 대상이 아니다. 검토 당시 데이터가 비어 있었으므로 실제 기밀정보 포함 여부와 보호 정책은 아직 확정되지 않았다.

## 4. 검증 방법 및 처리 흐름

### 4.1 AES-256-CBC (2026-12-01)

MySQL 세션의 암호화 모드를 `aes-256-cbc`로 설정한다. 랜덤 키와 IV를 생성하여 두 문자열을 각각 두 번 암호화한다. 임시 테이블에 저장한 암호문을 복호화한 후 원본과 바이트 단위로 비교한다. 테스트 종료 후 임시 테이블을 삭제하고 암호화 모드를 복원한다. 별도 `frybot_vision_encryption_test.sql`에서는 `vision_result.detail`의 가상 JSON 중 `person_ref`만 암호화하고 일반 필드 유지 및 랜덤 IV를 검증한다.

```sql
SET SESSION block_encryption_mode = 'aes-256-cbc';
SET @test_key = RANDOM_BYTES(32);
SET @test_iv = RANDOM_BYTES(16);
SET @original = '테스트: Pinky AMR 1번 장애 발생';
SET @encrypted = AES_ENCRYPT(@original, @test_key, @test_iv);
SELECT HEX(@encrypted);
SELECT CONVERT(AES_DECRYPT(@encrypted, @test_key, @test_iv) USING utf8mb4);
```

위 코드는 원리 설명용 발췌이며 실제 실행에는 세션 설정 복원 및 정리가 포함된 테스트 SQL을 사용한다.

### 4.2 AES-256-GCM (2026-12-02)

```text
Python에서 가상 데이터 생성
  → AES-256-GCM 암호화 (랜덤 키, 12바이트 Nonce, AAD)
  → 암호문 + Nonce + 인증 태그를 JSON으로 구성
  → Docker MySQL 임시 테이블에 저장
  → SELECT로 암호문 조회
  → Python에서 인증 검증 및 복호화
  → 원본 일치 및 변조/잘못된 키 차단 검사
```

MySQL 8.4의 내장 AES 함수 대신 Python에서 GCM을 처리한다. DB는 암호문을 보관하고 암·복호화에 필요한 키는 Python 프로세스에만 존재한다. 테스트 AAD는 `frybot-poc:v1:{target}:{test_id}`로 구성되어 대상 컬럼과 테스트 행을 연결한다.

```python
from cryptography.hazmat.primitives.ciphers.aead import AESGCM
import os

key = AESGCM.generate_key(bit_length=256)
aes = AESGCM(key)
nonce = os.urandom(12)
aad = b'frybot-poc:v1:event_log.message:1'
original = '테스트: Pinky AMR 1번 장애 발생'.encode('utf-8')
combined = aes.encrypt(nonce, original, aad)
ciphertext, tag = combined[:-16], combined[-16:]
restored = aes.decrypt(nonce, ciphertext + tag, aad)
assert restored == original
```

위 코드는 원리 설명용이다. 전체 DB 연동 및 변조 검증은 `frybot_gcm_test.py`에서 실행한다.

## 5. 실제 검증 결과 요약

| 검증 단계 | 대상 | 결과 | DB 저장·조회 |
|---|---|---|---|
| CBC 단일 컬럼 초기 검증 | event_log.message | 2/2 PASS | MySQL 임시 테이블 |
| CBC 두 컬럼 검증 (첫 실행) | event_log, incident | 4/4 PASS | MySQL 임시 테이블 |
| CBC 두 컬럼 재실행 | event_log, incident | 4/4 PASS | MySQL 임시 테이블 |
| CBC JSON 선택적 암호화 | vision_result.detail | 2/2 PASS | MySQL 임시 테이블 |
| GCM Python 자체 검증 | 3개 대상 | 6/6 PASS | 미실시 |
| GCM Docker MySQL 연동 검증 | 3개 대상 | **6/6 PASS** | **PASS** |

CBC 두 컬럼 검증은 누적 8/8 PASS, GCM은 자체 검증과 DB 연동을 각각 6/6 PASS하였다. 이는 동일한 가상 원문을 반복 검증한 횟수이며 운영 데이터 건수가 아니다. 초기 CBC 단일 컬럼 검증의 경고 1건은 원인 미확인이고, 이후 두 컬럼 테스트 삽입 결과는 Warnings: 0이었다. CBC JSON 선택적 암호화 테스트는 2건 모두 원본 복원, 일반 필드 유지 및 서로 다른 IV 생성 검증을 통과하였다. 해당 결과는 사용자가 추가로 확인해 준 실행 결과 요약을 반영한 것으로, 원본 출력 전체 및 암호문·IV 실측값은 이 수정본에 별도로 첨부하지 않았다. 두 컬럼 반복 검증 8건과 JSON 검증 2건은 별도 집계한다.

## 6. AES-256-GCM 실제 실행 결과 (Docker MySQL)

### 6.1 DB 연결 및 스키마 확인

```text
algorithm: AES-256-GCM; ephemeral 256-bit test key (not printed)
mode: MySQL temporary-table storage roundtrip
mysql_version, database_name: ('8.4.13', 'frybot_db')
schema: {('event_log', 'message'): 'varchar(500)', ('incident', 'error_message'): 'varchar(500)', ('vision_result', 'detail'): 'json'}
schema_check: PASS
mysql_storage_check: PASS
row_count_check: PASS
```

원본 테이블의 컬럼 자료형이 예상과 일치하며, 임시 테이블에 저장하고 조회한 결과가 6건임을 확인하였다.

### 6.2 실제 암호문·Nonce·인증 태그

사용자가 제공한 성공한 Docker 연동 실행 결과를 그대로 옮겼다. 암호문, Nonce 및 인증 태그는 16진수로 표현되어 있으며 키는 포함하지 않는다.

| 대상 | ID | Ciphertext (HEX) | Nonce (HEX) | Tag (HEX) |
|---|---:|---|---|---|
| event_log.message | 1 | `ebe3f40cd6832b24168f5a9e6719025fcff5ab3d59cc063704cbff627cd5af6dee1cdcda62ef5e` | `d21acc5d6c9e1a141cc67dd4` | `0f6d53b37ff32fe07ce064e529165706` |
| event_log.message | 2 | `0b752dcf2f7e07bf5246b7a59e2055a936107d976072473bf10275713508c82df0091f815c1805` | `195c84490757d715dfb2ba8d` | `c17c666fe82bc2198fe42934de9eca75` |
| incident.error_message | 1 | `f7a04859b45acb3c5b4f86f1f7a88a078bc0b5260edad25117ce7a19485a15ff5a74708204cf` | `c73e23d76bce701710393bec` | `e3002c7ec0a47e974bbee8393c1a4eec` |
| incident.error_message | 2 | `1ae183403fb4874bc72d68f802b3f73babd31af33f16723bd8eb608db9c97fac86cec167709f` | `18d6102a9a6a5c8c881ff83b` | `e787d073292d3fc47338cc4593f4d753` |
| vision_result.detail | 1 | `fa0f0cc1854fb76fcde0cd0f40cf13` | `4e02c08c18fed171bee340de` | `402433c0dee384283fa6cf18daa722ed` |
| vision_result.detail | 2 | `14aa774deafb3af3a796b0976e7757` | `e66c5cee50c496bf3ed5b816` | `e3a5e67af3373ffc2ede8e325e65cb5e` |

### 6.3 원본 및 복호화 결과

| 대상 | ID | 원본 | 복호화 결과 | 판정 |
|---|---:|---|---|---|
| event_log.message | 1 | 테스트: Pinky AMR 1번 장애 발생 | 테스트: Pinky AMR 1번 장애 발생 | PASS |
| event_log.message | 2 | 테스트: Pinky AMR 1번 장애 발생 | 테스트: Pinky AMR 1번 장애 발생 | PASS |
| incident.error_message | 1 | 테스트: 모터 통신 연결 실패 | 테스트: 모터 통신 연결 실패 | PASS |
| incident.error_message | 2 | 테스트: 모터 통신 연결 실패 | 테스트: 모터 통신 연결 실패 | PASS |
| vision_result.detail | 1 | TEST-PERSON-001 | TEST-PERSON-001 | PASS |
| vision_result.detail | 2 | TEST-PERSON-001 | TEST-PERSON-001 | PASS |

### 6.4 JSON 내부 선택적 암호화 결과

**원본 (가상 데이터)**

```json
{"distance": 0.85, "person_detected": true, "person_ref": "TEST-PERSON-001"}
```

**DB에서 조회한 실제 암호화 JSON (test 1)**

```json
{
  "distance": 0.85,
  "person_detected": true,
  "person_ref": {
    "algorithm": "AES-256-GCM",
    "ciphertext": "fa0f0cc1854fb76fcde0cd0f40cf13",
    "nonce": "4e02c08c18fed171bee340de",
    "tag": "402433c0dee384283fa6cf18daa722ed"
  }
}
```

`person_ref`만 복호화했으며 `distance`와 `person_detected`는 변경되지 않았다. `public_fields_result`가 두 건 모두 PASS였다. 일반 필드가 GCM 인증 태그로 보호되는지까지 검증한 것은 아니다.

### 6.5 무결성 및 변조 차단 결과

| 검증 항목 | event_log | incident | vision_result |
|---|---|---|---|
| 원본 복원 | 2/2 PASS | 2/2 PASS | 2/2 PASS |
| Nonce 길이·중복 및 Tag 길이 확인 | 2/2 PASS | 2/2 PASS | 2/2 PASS |
| 암호문 변조 시 복호화 거부 | 2/2 PASS | 2/2 PASS | 2/2 PASS |
| 인증 태그 변조 시 복호화 거부 | 2/2 PASS | 2/2 PASS | 2/2 PASS |
| AAD 변조 시 복호화 거부 | 2/2 PASS | 2/2 PASS | 2/2 PASS |
| 잘못된 키 사용 시 복호화 거부 | 2/2 PASS | 2/2 PASS | 2/2 PASS |
| 동일 원문에 다른 암호문 생성 | PASS | PASS | PASS |
| 일반 JSON 필드 유지 | 해당 없음 | 해당 없음 | 2/2 PASS |

변조 테스트의 PASS는 변조된 원문을 복원했다는 뜻이 아니라 `InvalidTag` 예외로 복호화가 거부되었다는 뜻이다. 네 가지 거부 검사 각각 6/6 PASS이며, 합계 24회 거부 검증에 성공하였다.

**최종 실제 출력**

```text
event_log.message random_nonce_result: PASS
incident.error_message random_nonce_result: PASS
vision_result.detail random_nonce_result: PASS

SUMMARY: 6/6 roundtrip PASS; tamper/wrong-key rejection PASS
DB integration: PASS
```

## 7. MySQL 연동 중 발생한 문제 및 해결

초기 실행에서는 기본 계정 root의 TCP 접속 인증이 실패하였다.

```text
FAIL: 1045 (28000): Access denied for user 'root'@'172.17.0.1' (using password: YES)
```

Python 자체 실행(`--local-only`)으로 암호화 기술이 정상임을 먼저 확인하였다. 이후 기존 root와 팀원 계정의 권한을 변경하는 대신 `frybot_gcm_test` 테스트 전용 계정을 사용하여 연동에 성공하였다. 테스트용 권한은 대상 세 컬럼의 SELECT 및 `CREATE TEMPORARY TABLES`를 부여하는 방식으로 안내하였다. 실제 전체 권한 목록은 별도 확인이 필요하다. 비밀번호와 테스트 키는 기록하지 않는다.

## 8. 기존 DB 영향 및 검증 한계

- 테스트 코드가 원본 테이블에서 수행하는 작업은 메타데이터 조회이다. 원본 테이블의 행을 직접 암호화하거나 변경하지 않는다.
- CBC/GCM 모두 임시 테이블을 생성·사용·삭제하며 GCM에서는 `frybot_gcm_poc_temp`의 JSON payload 컬럼에 6건의 암호문을 저장한다.
- 기존 18개 테이블, 3개 VIEW, PK·FK 및 운영 데이터는 테스트 코드에 의해 변경되지 않는다. 전체 DB의 실행 전후 비교는 별도로 수행하지 않았다.
- GCM 전용 DB 계정 생성은 계정 및 권한 설정에 대한 변경이다. 기존 계정의 권한 변경과는 구분한다. 테스트 종료 후 계정 삭제 여부는 미확인이다.
- 실제 스키마의 `event_log.message_encrypted`, `event_log.detail_encrypted`, `vision_result.detail_encrypted`, `incident.error_message_encrypted`는 모두 BLOB NULL이다. 이번 POC에서는 해당 컬럼에 직접 암호문을 저장하거나 조회하지 않았다.
- 실제 앱에서 기존 BLOB 컬럼을 활용하는 저장 형식, 원본 평문 컬럼 처리 정책 및 API 호환성은 미검증이다. JSON 암호문을 원본 VARCHAR(500) 컬럼에 직접 저장한 것이 아니다.
- 테스트 키는 실행마다 생성된다. 종료 후 과거 암호문을 영구 키로 복호화하는 재시작 검증 및 운영 권한 제어는 미실시이다.
- 실제 기밀 데이터의 범위, 성능 부하, 키 교체, 백업 복구, 운영 환경 보안성은 추가 검증이 필요하다.

## 9. 기술 비교 및 운영 적용 제안

| 항목 | AES-256-CBC | AES-256-GCM |
|---|---|---|
| 키 길이 | 256비트 | 256비트 |
| IV / Nonce | 16바이트 | 12바이트 (이번 검증) |
| 자체 인증 태그 | 없음 | 있음 (16바이트) |
| 자체 변조 검증 | 미지원 (별도 MAC 필요) | 지원 |
| 처리 위치 | MySQL 내장 함수 | Python 중앙 서버 역할 |
| Docker MySQL 검증 | 8/8 PASS (두 컬럼 반복), 2/2 PASS (JSON 선택적 암호화) | 6/6 PASS (세 대상) |
| 운영 적용 방향 | 비교 및 기술 검증용 | **권장 기술 후보** |

운영에서는 FryBot Main Server에서 AES-256-GCM 암호화 후 저장하고, 권한 검증을 거친 요청에 한하여 복호화하는 방식을 제안한다. 키는 DB와 소스 코드에서 분리하여 관리하고, 키 버전과 키별 Nonce 중복 방지 정책을 설계해야 한다. 인증 태그 검증에 실패하면 원문을 반환하지 않는다. 기밀정보가 아닌 일반 로그는 평문 유지 또는 민감정보 제거를 우선 고려한다.

## 10. 테스트 재현 방법

### CBC

```bash
cd "/home/ane/Desktop/databases sql/"
sudo docker cp frybot_selective_encryption_test.sql frybot-mysql:/tmp/frybot_selective_encryption_test.sql
sudo docker cp frybot_vision_encryption_test.sql frybot-mysql:/tmp/frybot_vision_encryption_test.sql
sudo docker exec -it frybot-mysql mysql --default-character-set=utf8mb4 -u root -p
```

```sql
SOURCE /tmp/frybot_selective_encryption_test.sql;
SOURCE /tmp/frybot_vision_encryption_test.sql;
```

### GCM

테스트 전용 계정과 필요 권한이 준비된 상태에서 실행한다. 계정 비밀번호는 실행 시 입력한다.

```bash
cd "/home/ane/Desktop/databases sql/"
source .venv/bin/activate
python -m pip install cryptography mysql-connector-python
python3 frybot_gcm_test.py --local-only
python3 frybot_gcm_test.py --user frybot_gcm_test
```

가상환경이 아직 없다면 `python3 -m venv .venv`로 생성한다. 최종 판정은 `SUMMARY: 6/6 roundtrip PASS; tamper/wrong-key rejection PASS` 및 `DB integration: PASS` 두 줄을 확인한다.

## 11. 결론 및 향후 작업

- [x] 기밀정보 보호 후보 테이블 및 컬럼 선정
- [x] AES-256-CBC MySQL 암·복호화 및 반복 실행 검증
- [x] AES-256-GCM Python 자체 검증
- [x] AES-256-GCM Docker MySQL 연동 검증
- [x] CBC/GCM JSON 내부 선택적 암·복호화 및 일반 항목 유지 검증
- [x] 암호문, 인증 태그, AAD 변조 및 잘못된 키 차단 검증
- [ ] 실제 기밀정보 범위 및 JSON 스키마 확정
- [x] 기존 BLOB 암호문 저장용 컬럼 4개 확인 (사용자 확인 기준)
- [ ] 기존 BLOB 컬럼의 실제 앱 저장·조회 연동 및 API/VIEW 호환성 검토
- [ ] 운영 키 관리 및 권한 기반 복호화 기능 구현
- [ ] 재시작·키 교체·백업 복구 및 운영 연동 검증
- [ ] 실제 운영 DB 적용

**최종 결론:** FryBot 로컬 Docker MySQL 8.4.13 환경에서 세 가지 대상의 AES-256-GCM 암호화, 임시 저장, 조회, 복호화 및 변조 차단 검증이 모두 성공하였다. 필요한 기밀정보만 선택적으로 보호하는 기술의 적용 가능성을 확인하였으며, CBC JSON 선택적 암호화 검증도 2/2 PASS하였다. 기존 암호문 저장용 BLOB 컬럼 4개는 확인되었으나 해당 컬럼을 사용하는 실제 앱 저장·조회 연동 및 운영용 암·복호화 기능은 아직 검증·적용 완료된 상태가 아니다.

## 부록 A. AES-256-CBC 실제 실행 기록 (2026-12-01)

사용자가 제공한 2026-12-01 MySQL 실행 출력을 기준으로 기록하였다. 아래 A.1~A.4는 첫 번째 두 컬럼 검증 결과이며, A.5는 동일 SQL 재실행 결과이다.

### A.1 환경 및 스키마 검증

```text
mysql_version : 8.4.13
database_name : frybot_db
schema_check  : PASS
encryption_mode : aes-256-cbc
```

### A.2 암호화 결과

아래는 실제 출력된 암호문 및 IV이다. 가상 데이터이며 테스트 키는 기록하지 않는다.

| 대상 컬럼 | test_id | encrypted_hex | iv_hex |
|---|---:|---|---|
| event_log.message | 1 | `FCD86AA25EA2152A3E7998E8F43F2A9A2BD33CD1DA9A56B9B1E33ECBA54C148405B711C8054416BB2F2E55233B4206E8` | `37E66DDF033699D332F4064E94C10FA2` |
| event_log.message | 2 | `6471F48CFC1371F9DFA41ABF298132A9851369A4A49726ABECEEFDFD83E65D9C8A348EAF7EE86BA4DFDA92A31CE71764` | `A8E3BA65C3DFCBABBF42BC311E4B5669` |
| incident.error_message | 1 | `8949F61F41C325ABDB6D6F6B3DF86C06CBE67B007756596F775548EA5FE28254EEF2A988D6FAFDF4239AE5FC3A56FFAA` | `601F7FC3AE7584DEEE3F6E50D7FA533E` |
| incident.error_message | 2 | `F7D84CA917A4E4D25CCB7468BE80C20CA13C8CE29796218CACCE880CEF1569D2EDB9A59F28F7F25BCD3694F55251D1E4` | `EE015F8F27231E24AE0B6D520C0AC903` |

동일 원문이라도 랜덤 IV가 다르므로 서로 다른 암호문이 생성된다. 테스트 재실행 시 랜덤 키와 IV를 새로 생성하므로 암호문이 달라지는 것은 정상이다.

### A.3 복호화 결과

| 대상 컬럼 | test_id | 원본 | 복호화 결과 | 판정 |
|---|---:|---|---|---|
| event_log.message | 1 | 테스트: Pinky AMR 1번 장애 발생 | 테스트: Pinky AMR 1번 장애 발생 | PASS |
| event_log.message | 2 | 테스트: Pinky AMR 1번 장애 발생 | 테스트: Pinky AMR 1번 장애 발생 | PASS |
| incident.error_message | 1 | 테스트: 모터 통신 연결 실패 | 테스트: 모터 통신 연결 실패 | PASS |
| incident.error_message | 2 | 테스트: 모터 통신 연결 실패 | 테스트: 모터 통신 연결 실패 | PASS |

### A.4 최종 집계

| 대상 컬럼 | 테스트 건수 | 성공 건수 | 랜덤 IV 검증 |
|---|---:|---:|---|
| event_log.message | 2 | 2 | PASS |
| incident.error_message | 2 | 2 | PASS |
| **합계** | **4** | **4** | **PASS** |

- 원본 및 복호화 결과 일치율: **100% (4/4)**
- 첫 번째 두 컬럼 테스트 출력에서 오류 및 경고는 보고되지 않았다.
- 앞서 진행한 단일 컬럼 테스트도 2/2 PASS였으나 경고 1건의 원인은 미확인이다. 위 집계에는 단일 컬럼 테스트를 중복 포함하지 않았다.

### A.5 재실행 검증 결과 (2026-12-01)

동일 SQL 파일을 다시 실행하여 랜덤 키 및 IV가 새로 생성되는 경우에도 복호화 결과가 원본과 일치하는지 확인하였다. 다음은 사용자가 제공한 재실행 출력의 주요 결과이다.

**실행 명령**

```sql
SOURCE /tmp/frybot_selective_encryption_test.sql;
```

**환경 및 실제 컬럼 구조**

```text
+---------------+---------------+
| mysql_version | database_name |
+---------------+---------------+
| 8.4.13        | frybot_db     |
+---------------+---------------+

+------------+---------------+--------------+-------------+
| TABLE_NAME | COLUMN_NAME   | COLUMN_TYPE  | IS_NULLABLE |
+------------+---------------+--------------+-------------+
| event_log  | message       | varchar(500) | YES         |
| incident   | error_message | varchar(500) | YES         |
+------------+---------------+--------------+-------------+

+--------------+
| schema_check |
+--------------+
| PASS         |
+--------------+

+-----------------+
| encryption_mode |
+-----------------+
| aes-256-cbc     |
+-----------------+

Query OK, 4 rows affected (0.00 sec)
Records: 4  Duplicates: 0  Warnings: 0
```

**암호화 결과 (재실행 시 실제 출력값)**

| 대상 컬럼 | test_id | encrypted_hex | iv_hex |
|---|---:|---|---|
| event_log.message | 1 | `692BAFEC7EEBA06789188629956AE691D8C6E1A536B4FBAE296D1EBA34E8958912702A2B544520C637DDF31C735241E0` | `D2F683F6DBAC41C51DACE8FEA8343085` |
| event_log.message | 2 | `BAC04DFAD68EBF296A2A215F83586B38AC107A0FF38255B6F4F12DC0B6FF92DE580CAABDAF7619EB174256122F780782` | `3CF8C29E21DEF8177939BA05B7AE74FE` |
| incident.error_message | 1 | `2AEDBD906C99E5C697C0591A4BAB8D8BE4B3A61BDCE428E878F0D65208CAD8D84796F23CFCD18FC6A8FCDA59F1A50635` | `AD8B96B079F79462FCB506A4271C9AB8` |
| incident.error_message | 2 | `6A51087D1642C847BDAE1A1E1E861943737411DD99440BBE464EC0BAEF5C589C3EC5EA8E905D6419199620565302B37C` | `B9BB5B5CF49FD4DF42CC87BE38DEC0A2` |

**복호화 결과**

| 대상 컬럼 | test_id | original_message | decrypted_message | roundtrip_result |
|---|---:|---|---|---|
| event_log.message | 1 | 테스트: Pinky AMR 1번 장애 발생 | 테스트: Pinky AMR 1번 장애 발생 | PASS |
| event_log.message | 2 | 테스트: Pinky AMR 1번 장애 발생 | 테스트: Pinky AMR 1번 장애 발생 | PASS |
| incident.error_message | 1 | 테스트: 모터 통신 연결 실패 | 테스트: 모터 통신 연결 실패 | PASS |
| incident.error_message | 2 | 테스트: 모터 통신 연결 실패 | 테스트: 모터 통신 연결 실패 | PASS |

**최종 집계 출력**

```text
+------------------------+------------+--------------+------------------+
| target_column          | test_count | passed_count | random_iv_result |
+------------------------+------------+--------------+------------------+
| event_log.message      |          2 |            2 | PASS             |
| incident.error_message |          2 |            2 | PASS             |
+------------------------+------------+--------------+------------------+
2 rows in set (0.00 sec)
```

재실행에서도 두 컬럼 모두 2/2 PASS이며, 동일 원문에 대한 서로 다른 IV 및 암호문 생성 검증에 성공하였다. 첫 번째 실행과 재실행의 암호문 및 IV가 모두 달라졌으며, 이는 매 실행에서 테스트 키와 IV를 새로 생성하는 설계와 일치한다. 제공된 재실행 출력에서 오류 및 경고는 보고되지 않았다.

### A.6 두 차례 검증 종합

| 검증 대상 | 첫 번째 실행 | 재실행 | 누적 성공/시도 |
|---|---:|---:|---:|
| `event_log.message` | 2/2 PASS | 2/2 PASS | 4/4 |
| `incident.error_message` | 2/2 PASS | 2/2 PASS | 4/4 |
| **합계** | **4/4 PASS** | **4/4 PASS** | **8/8 (100%)** |

두 차례 모두 스키마 확인, AES-256-CBC 모드 확인, 원본과 복호화 데이터의 일치 및 컬럼별 랜덤 IV 검증에 성공하였다. 누적 8건은 두 종류의 가상 원문을 반복 검증한 횟수이며, 서로 다른 8개의 운영 데이터를 검증한 것은 아니다. 테스트 키를 저장하지 않았으므로 과거 암호문을 별도로 복호화하는 재현 테스트는 수행하지 않았다.

