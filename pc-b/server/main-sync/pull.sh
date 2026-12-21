#!/bin/bash
set -euo pipefail
umask 077
export PATH=/usr/bin:/bin TZ=Asia/Seoul GIT_TERMINAL_PROMPT=0
state="$HOME/FryBot/main-sync"
cd "$state"
exec 9>lock
flock -n 9 || exit 0
day=$(date +%F)
if [[ "${1:-}" == catchup && -f last-success && $(cut -d' ' -f1 last-success) == "$day" ]]; then exit 0; fi
exec >>"$state/pull.log" 2>&1
trap 'rc=$?; if ((rc)); then echo "$(date -Is) FAILED code=$rc"; fi' EXIT
echo "$(date -Is) START ${1:-manual}"
cd "$HOME/FryBot/roscamp-repo-1-sync"
[[ $(git branch --show-current) == main ]] || { echo "Expected main"; exit 2; }
[[ $(git remote get-url origin) == https://github.com/addinedu-roscamp-16th/roscamp-repo-1.git ]] || { echo "Unexpected origin"; exit 3; }
[[ -z $(git status --porcelain) ]] || { echo "Local changes, update paused"; exit 4; }
old=$(git rev-parse HEAD)
timeout 600 git -c fetch.recurseSubmodules=false pull --ff-only --no-rebase --no-autostash --no-tags origin main
new=$(git rev-parse HEAD)
[[ "$new" == "$(git rev-parse origin/main)" && "$new" == "$(git rev-parse FETCH_HEAD)" ]] || { echo "main mismatch"; exit 5; }
printf '%s %s %s\n' "$day" "$(date +%T)" "$new" > "$state/success.tmp"
mv "$state/success.tmp" "$state/last-success"
echo "$(date -Is) OK $old -> $new"
