# [수정 2026-11-17] 신규 (UR-03): 안내 중인 손님의 동행 상태.
# Central Control -> AMR, /frybot/guest_track. AI 서버가 AMR 카메라 영상에서
# 얻은 결과(HTTP /ai/result 의 kind = GUEST_TRACK)를 Central Control 이 옮겨 싣는다.
# [수정 2026-11-24] 실제 AI 서버(frybot_ai guest_tracker, YOLO)는 visit_id 를
# 보내지 않는다. Central Control 이 그 로봇이 맡은 안내 방문(ASSIGNED·GUIDING)
# 으로 채우고, 그런 방문이 없으면 이 메시지를 내지 않는다.
# [수정 2026-12-17] 작업 지시 76(T-137): central_control 의 person_stop 이
# 켜져 있으면(기본 꺼짐) 그런 방문이 없을 때도 visit_id 0 으로 낸다. 0 은
# "안내 중이 아님"이고, AMR 은 이 값을 동행 확인에 쓰지 않고 사람 감속·정지에만
# 쓴다(visible 만 봄, 거리는 앞 라이다로 잼).
# AMR 은 robot_id 가 자기 것이고 visit_id 가 안내 중인 손님인 것만 쓴다.
# 안내 구간에서 visible = false 이거나 distance 가 follow_pause_dist 보다 크면
# 멈춰서 기다리고(PAUSED_GUEST), guest_timeout 을 넘으면 GUEST_LOST 로 끝낸다.
# [수정 2026-12-23] 작업 지시 97(T-156): 45도 이상 제자리에서 도는 안내 구간은
# 다음 노드에 닿을 때까지 이 값을 보지 않고, 마지막 노드였으면 손님이 다시
# 보일 때까지 선다. guest_track_stale(기본 3.0초)보다 오래된 값은 놓침.
# AI 서버는 고정 중 추적 번호가 아니라 처음 10장의 기준 색으로 손님을 고른다
# (visible 의 뜻은 같음, 필드는 그대로).
builtin_interfaces/Time stamp
# stamp: Central Control 이 AI 결과를 받아 다시 보낸 시각(ROS 시계)
# robot_id: 손님을 안내 중인 로봇(AI 결과의 robot_id)
string robot_id
# visit_id: 안내 중인 손님 그룹의 방문 번호(CheckIn 의 visit_id)
# [수정 2026-11-24] AI 결과에 없으면 Central Control 이 채움(위 설명)
# [수정 2026-12-17] 작업 지시 76: 0 = 안내 중 아님(person_stop 일 때만 나옴)
int64 visit_id
# visible: AI 결과에 값이 없으면 Central Control 이 true 로 채움
bool visible          # 손님이 카메라에 보이는지
# distance: AI 결과에 값이 없으면 0.0 으로 채움
float32 distance      # 로봇에서 손님까지의 거리 (m). visible = false 면 쓰지 않음
