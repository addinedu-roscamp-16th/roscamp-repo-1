"""Run the CPU job locally with current Colab login. No credential files or CLI secrets."""
import json
import os
import subprocess
import sys
from colab_cli.auth import get_credentials
from google.auth.transport.requests import Request
from decide import decide

if __name__ == "__main__":
    data = json.load(sys.stdin)["observation"]
    result = decide(data)
    if result.get("reason") not in (None, "person_detected", "missing_or_ambiguous"):
        raise SystemExit("Invalid test packet")
    creds = get_credentials().credentials
    if not creds.valid:
        creds.refresh(Request())
    project = os.environ["GOOGLE_CLOUD_QUOTA_PROJECT"]
    cmd = ["docker", "run", "--rm", "-i", "--cap-drop=ALL", "--security-opt=no-new-privileges",
           "-e", "FRYBOT_ACCESS_FILE=/dev/stdin", "-e", "GOOGLE_CLOUD_QUOTA_PROJECT=" + project,
           "-e", "FRYBOT_OBSERVATION=" + json.dumps(data), "frybot-vla:colab-1221"]
    response = subprocess.run(cmd, input=creds.token, text=True, stdout=subprocess.PIPE, check=True)
    if json.loads(response.stdout) != result:
        raise SystemExit("Job returned an unexpected decision")
    print(response.stdout.strip())
