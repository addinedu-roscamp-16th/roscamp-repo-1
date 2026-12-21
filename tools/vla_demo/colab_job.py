"""Run only our fixed worker in a disposable CPU session. No media or free text."""
import json
import os
import sys
from pathlib import Path
import subprocess
from decide import decide


def run(data):
    expected = decide(data)
    if expected.get("reason") in {"invalid_input", "unsupported_instruction",
                                 "invalid_frame", "insufficient_frames"}:
        return expected
    cli = ([sys.executable, str(Path(__file__).with_name("quota_cli.py").resolve())]
           if os.environ.get("FRYBOT_QUOTA_ADAPTER") == "1" else ["colab"])
    args = cli + ["--public-api", "run", "--timeout", "120",
            str(Path(__file__).with_name("decide.py").resolve()),
            json.dumps(data, separators=(",", ":"))]
    result = subprocess.run(args, capture_output=True, text=True)
    records = [s.partition("FRYBOT_RESULT=")[2] for s in result.stdout.splitlines()
               if "FRYBOT_RESULT=" in s]
    if result.returncode or len(records) != 1:
        raise RuntimeError("Colab result unavailable")
    response = json.loads(records[0])
    if response != expected:
        raise RuntimeError("Colab result unavailable or inconsistent")
    return response
