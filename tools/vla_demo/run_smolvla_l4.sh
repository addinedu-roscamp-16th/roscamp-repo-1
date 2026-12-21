#!/bin/bash
# Only an explicit invocation may create a paid Colab runtime.
set -euo pipefail
if [ "$#" -ne 0 ]; then
  echo 'No overrides accepted. This check requires NVIDIA L4.' >&2
  exit 2
fi
cd "$(dirname "$(realpath "$0")")"
log=$(mktemp)
trap 'rm -f "$log"' EXIT
colab --public-api run --gpu L4 --timeout 480 "$PWD/smolvla_l4.py" | tee "$log"
grep -q 'Allocated: NVIDIA L4' "$log"
grep -q 'SMOLVLA_OK .*"device": "NVIDIA L4"' "$log"
