#!/bin/bash
# [수정 2026-12-01] 작업 지시 24 F6: 이 사용자의 FryBot 런치와 그 자손만 끔.
# 전에는 명령줄 문자열(lib/frybot, robot_state_publisher, controller_server 등)
# 만으로 꺼서, 다른 세션의 벤치·배포·RViz·다른 프로젝트 Nav2 까지 껐고, INT 3초
# 뒤 -9 가 robot_remote 의 로봇 쪽 정지(INT -> 4 s -> KILL)보다 빨라 로봇 스택이
# 남을 수 있었음.
#
# 쓰는 법(단독 명령으로):
#   ./scripts/stop_all.sh              같은 ROS_DOMAIN_ID 의 frybot_bringup 런치 전부
#   ./scripts/stop_all.sh <run_id>     명령줄에 run_id:=<run_id> 가 든 런치만
#   ./scripts/stop_all.sh --dry-run    끌 대상만 보여 줌
# 순서: 대상 런치의 자손 목록을 먼저 뜸 -> 런치에 SIGINT(런치가 자기 노드와
# robot_remote 의 로봇 쪽 정지를 처리) -> 최대 20 s -> 남은 자손에 SIGINT
# -> 5 s -> SIGTERM -> 3 s -> SIGKILL. 런치가 띄우지 않은 것(cam_record,
# screen_record, guest_tracker, 다른 터미널의 노드)은 끄지 않음.
DRY=0; RUN=""
for a in "$@"; do
  if [ "$a" = "--dry-run" ]; then DRY=1; else RUN="$a"; fi
done
DOM="${ROS_DOMAIN_ID:-0}"

# 같은 도메인(환경 변수 ROS_DOMAIN_ID 가 같은) frybot_bringup 런치
launches=()
for pid in $(pgrep -u "$(id -u)" -f "ros2 launch frybot_bringup"); do
  cmd=$(tr '\0' ' ' < /proc/$pid/cmdline 2>/dev/null) || continue
  case "$cmd" in *"ros2 launch frybot_bringup"*) ;; *) continue ;; esac
  if [ -n "$RUN" ]; then
    case "$cmd" in *"run_id:=$RUN"*) ;; *) continue ;; esac
  fi
  d=$(tr '\0' '\n' < /proc/$pid/environ 2>/dev/null \
      | sed -n 's/^ROS_DOMAIN_ID=//p')
  [ "${d:-0}" = "$DOM" ] || continue
  launches+=("$pid")
done
if [ ${#launches[@]} -eq 0 ]; then
  echo "끌 FryBot 런치 없음(ROS_DOMAIN_ID=$DOM${RUN:+, run_id=$RUN})"
  exit 0
fi

# 자손 목록(런치 -> 노드, robot_remote 등)
descendants() {
  local kids
  kids=$(pgrep -P "$1")
  for k in $kids; do echo "$k"; descendants "$k"; done
}
procs=()
for l in "${launches[@]}"; do
  procs+=("$l")
  while read -r k; do [ -n "$k" ] && procs+=("$k"); done < <(descendants "$l")
done
echo "대상 런치: ${launches[*]} (자손 포함 ${#procs[@]}개)"
for p in "${procs[@]}"; do
  echo "  $p $(tr '\0' ' ' < /proc/$p/cmdline 2>/dev/null | cut -c1-120)"
done
[ $DRY -eq 1 ] && exit 0

alive() { local n=0; for p in "${procs[@]}"; do kill -0 "$p" 2>/dev/null && n=$((n+1)); done; echo $n; }
wait_gone() {   # $1 초까지 0.5 s 간격으로 기다림
  local t=0
  while [ "$(alive)" -gt 0 ] && [ $t -lt $(( $1 * 2 )) ]; do sleep 0.5; t=$((t+1)); done
}
kill -INT "${launches[@]}" 2>/dev/null
wait_gone 20
if [ "$(alive)" -gt 0 ]; then
  for p in "${procs[@]}"; do kill -INT "$p" 2>/dev/null; done
  wait_gone 5
fi
if [ "$(alive)" -gt 0 ]; then
  for p in "${procs[@]}"; do kill -TERM "$p" 2>/dev/null; done
  wait_gone 3
fi
if [ "$(alive)" -gt 0 ]; then
  for p in "${procs[@]}"; do kill -KILL "$p" 2>/dev/null; done
fi
echo "stopped (남은 프로세스 $(alive)개)"
