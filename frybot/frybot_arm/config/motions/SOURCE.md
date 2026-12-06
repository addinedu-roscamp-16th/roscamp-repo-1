# 출처 (2026-12-01 복사)

팀 저장소 `roscamp-repo-1` main, 커밋 1e99ced (2026-12-01),
`tools/jetcobot_motion_player/` 에서 값만 복사했습니다. 내용은 고치지 않았습니다.

| 이 폴더의 파일 | 원본 |
| --- | --- |
| `wok_2_crank_toss.json` | `motions/2_로봇2_크랭크_웍질_1.2초x5.json` (확정, 11.0초) |

- [수정 2026-12-01] 작업 지시 24 arm A-2: 동작 1·3 사본(`wok_1_to_burner.json`,
  `wok_3_return.json`)은 지움. 코드는 화구로 가기·복귀를 `wok_toss.interpolate_motion`
  으로 만들어 이 파일들을 읽지 않았음. 원본은 팀 저장소 `motions/1_…`, `motions/3_…`
| `../../meshes/wok_round_d32_ringfix.stl` 외 3개 | `scenes/kitchen_table_wok_v2/meshes/` 의 같은 이름 |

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
| `fried_rice_9_wok_stir.json` | `9_볶음밥_조합_웍질·젓기_자연스럽게.json` | 2026-12-04 18:26 | 적용(웍질·젓기, `cook_arm_poses.yaml` motions.fried_rice) |
| `fried_rice_8_old.json` | `8_볶음밥_조합 .json`(이름 안 공백 포함) | 2026-12-04 17:11 | 비교용 사본만(읽는 코드 없음) |
| `chicken_plate_2.json` | `치킨담기2.json` | 2026-12-04 17:50 | 웍 팔 PLATE/SEASONED(양념치킨 담기) |

- 공통: meta.author 192.168.0.16, status "시험", scene `kitchen_table_wok_v4`,
  play_hint speed 50·lead 0.12 s·hz 30. 주 로봇 `jetcobot_aab4`(= cook_arm_b,
  웍 팔, 팀 mount robot2), 짝 로봇 `jetcobot_aa85`(= cook_arm_a, 오른팔,
  robot1, 9·8번만). 치킨담기2 는 웍 팔 하나뿐입니다.
- 파일의 notes: "충돌 검사 없음 — 3D 미리보기로 먼저 확인"(치킨담기2). 두 팔
  간섭은 팀도 frybot 도 계산하지 않았습니다(실기기 확인 필요).
- 구간 나누기·관절 한계·속도 표는
  `archive/sim_runs_2026-12-04/20261204_cook_motion_json_REPORT.md`.
