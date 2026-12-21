# 출처 (2026-12-01 복사)

팀 저장소 `roscamp-repo-1` main, 커밋 1e99ced (2026-12-01),
`tools/jetcobot_motion_player/` 에서 값만 복사했습니다. 내용은 고치지 않았습니다.

| 이 폴더의 파일 | 원본 |
| --- | --- |
| `wok_2_crank_toss.json` | `motions/2_로봇2_크랭크_웍질_1.2초x5.json` (확정, 11.0초) |
| `../../meshes/wok_round_d32_ringfix.stl` 외 3개 | `scenes/kitchen_table_wok_v2/meshes/` 의 같은 이름 |

- [수정 2026-12-01] 작업 지시 24 arm A-2: 동작 1·3 사본(`wok_1_to_burner.json`,
  `wok_3_return.json`)은 지움. 코드는 화구로 가기·복귀를 `wok_toss.interpolate_motion`
  으로 만들어 이 파일들을 읽지 않았음. 원본은 팀 저장소 `motions/1_…`, `motions/3_…`
- [수정 2026-12-09] 작업 지시 38: 표 가운데 끼어 표를 끊던 위 항목을 표 아래로 옮김
- [수정 2026-12-11] 작업 지시 48 E(T-115): 위 표의 `wok_2_crank_toss.json` 과
  `meshes/` STL 4개는 웍질 생성(wok_toss)·IK·장면 표시(cell_scene)와 함께 지움.
  원본은 팀 저장소 위 경로

- 형식: trajectory_msgs/JointTrajectory 구조(라디안, 0.05초 간격). 관절 이름은
  frybot_description 의 JetCobot URDF 와 같습니다.
- 동작 2 의 점 구성(파일에서 확인): 0~40 시작 자세 정지, 41~60 크랭크 시작점으로,
  61~180 1.2초(24점) × 5 주기, 181~200 시작 자세로, 201~220 정지.
- 팀은 이 값을 자기 URDF(`robot/mycobot280_gripper.urdf`, J2 높이 0.13156 m)로
  만들었고, frybot 은 frybot_description URDF(J2 높이 0.13956 m)로 재생합니다.
  같은 관절값에서 웍이 약 8 mm 높게 놓입니다(확인 필요).

# [수정 2026-12-04] 팀 조리 동작 JSON 3개 (작업 지시: 팀 조리 동작 JSON 적용)

사용자가 받은 파일(`~/Downloads`, 2026-12-04 22:10)을 ASCII 이름으로 그대로
복사했습니다(md5 가 원본과 같음, 내용은 고치지 않음). 9번은 팀 저장소
`roscamp-repo-1` 브랜치 `Pjt_1_20261204` 커밋 4028434
`tools/jetcobot_tool/motions/9_…json` 과 같은 파일입니다(md5 대조). 8번과
치킨담기2 는 그 브랜치에 없어 받은 파일만 출처입니다.

| 이 폴더의 파일 | 원본 이름 | meta.created | 쓰임 |
| --- | --- | --- | --- |
| `fried_rice_9_wok_stir.json` | `9_볶음밥_조합_웍질·젓기_자연스럽게.json` | 2026-12-04 18:26 | 적용(웍질·젓기, `cook_arm_poses.yaml` motions.fried_rice_9) |
| `fried_rice_8_old.json` | `8_볶음밥_조합 .json`(이름 안 공백 포함) | 2026-12-04 17:11 | 비교용 사본(시험 `test_team_motion.py` 만 읽음) |
| `chicken_plate_2.json` | `치킨담기2.json` | 2026-12-04 17:50 | 웍 팔 PLATE/SEASONED(양념치킨 담기) |

- 공통: meta.author 192.168.0.16, status "시험", scene `kitchen_table_wok_v4`,
  play_hint speed 50·lead 0.12 s·hz 30. 주 로봇 `jetcobot_aab4`(= cook_arm_b,
  웍 팔, 팀 mount robot2), 짝 로봇 `jetcobot_aa85`(= cook_arm_a, 오른팔,
  robot1, 9·8번만). 치킨담기2 는 웍 팔 하나뿐입니다.
- 파일의 notes: "충돌 검사 없음 — 3D 미리보기로 먼저 확인"(치킨담기2). 두 팔
  간섭은 팀도 frybot 도 계산하지 않았습니다(실기기 확인 필요).
- [수정 2026-12-09] 작업 지시 38: 위 표의 키 이름(motions.fried_rice_9)과
  8번 사본을 읽는 곳(시험) 정정.
- [수정 2026-12-11] 작업 지시 48 E(T-115): 9번(`fried_rice_9_wok_stir.json`,
  예전 5단계 볶음밥의 웍질·젓기)과 8번 사본(`fried_rice_8_old.json`)은 지움.
  남은 것은 치킨담기2 뿐. 원본은 팀 저장소 위 브랜치·사용자가 받은 파일
- 구간 나누기·관절 한계·속도 표는
  `archive/sim_runs_2026-12-04/20261204_cook_motion_json_REPORT.md`.

## [수정 2026-12-02] 볶음밥 셀 작업 동작

| 이 폴더의 파일 | 원본 |
| --- | --- |
| `fried_rice_back_cook.json` | `tools/jetcobot_tool/motions/5_로봇1_뒤쪽배치_웍질2-젓기1-웍질2_L주걱.json` (시험, 54.2초) |

- 한 파일에 두 팔 궤적이 함께 있습니다: `points` = robot1(주걱, jetcobot_aa85),
  `partner.points` = robot2(웍, jetcobot_aab4). `config/cell_motions.yaml` 의
  `COOK_FRIED_RICE` 가 이 파일을 썼습니다. [수정 2026-12-10] 지금은 볶음밥 22
  (`fried_rice_22.json`, 아래)로 바뀌어 이 파일은 쓰지 않습니다(점 30Hz 시험
  `test/test_tool_motion.py` 용으로 남김).
- 2026-12-02 실물 두 대로 1배속 협동 재생 확인(55.2초, 30Hz, 젯코봇 도구).
  배치는 `kitchen_table_wok_v3` 장면(tools/jetcobot_tool/scenes) 기준입니다.

## [수정 2026-12-10] 후라이드 치킨 튀기기 (자세 단위, 한 팔)

| 이 폴더의 파일 | 원본 |
| --- | --- |
| `fried_chicken.json` | 노트북 `~/addinedu/motion_share/motions/후라이드_튀기기.json` (2026-12-09, 29.5초, 로봇1 aa85) |

- 튀김기 접시에 넣기(자세 15개: 자세 11 + 그리퍼 4).
- `config/cell_motions.yaml` 의 `COOK_FRIED_CHICKEN` 이 이 파일을 자세 단위로 재생합니다(팔 A만).

## [수정 2026-12-10] 볶음밥 22 (자세 단위)

| 이 폴더의 파일 | 원본 |
| --- | --- |
| `fried_rice_22.json` | 노트북 `~/addinedu/motion_share/motions/볶음밥22.json` (2026-12-09, 100.5초, 두 팔) |

- 볶음밥 20에서 마지막 '튀김기 접시에 넣기'를 뺀 것입니다(자세 50개: 자세 37 + 그리퍼 13).
- `config/cell_motions.yaml` 의 `COOK_FRIED_RICE` 가 지금 이 파일을 자세 단위로 재생합니다.
  같은 파일에서 그룹(접시 잡기 등)만 꺼낸 조각 작업 10개도 같은 설정에 있습니다.
- 자세 단위 재생: 자세마다 그 팔에 send_angles 1번 → 닿으면 다음 자세
  (`frybot_arm/tool_motion.py`). 볶음밥 20(자세 65개, 2026-12-09)에서 바꿈.

## 2026-12-16 팀 도구 저장본 동기화

팀 도구의 동작 파일 다운로드 기능에서 받은 JSON을 그대로 사용한다. 한글 파일명은
아래 표와 같다. 저장되지 않은 편집 목록은 별도 데이터이며 일치 여부는 미확인이다.

| 원본 | 생성 시각 (파일 기록) | 패키지 파일 | 대상 |
|---|---|---|---|
| 볶음밥22.json | 2026-12-09 17:46 | fried_rice_22.json | aa85와 aab4, 기존과 바이트 일치 |
| 치킨튀기기1215_02.json | 2026-12-16 10:21 | fried_chicken_1215_02.json | aa85, COOK_FRIED_CHICKEN |
| 접시옮기기1215.json | 2026-12-16 10:54 | transfer_plate_1215.json | AMR 위 독립 팔 aa1f, 직접 Action 요청 |

fried_chicken.json은 15단계 경계 차단 회귀 시험용으로 유지한다.
접시옮기기1215는 볶음밥의 MOVE_FOOD_PLATE나 왼팔의 chicken_plate_2와 다른 작업이다.
