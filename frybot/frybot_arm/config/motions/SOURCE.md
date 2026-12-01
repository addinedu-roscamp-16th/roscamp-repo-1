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
