"""Cloud Run Job entry point. Read only a bounded label packet, never execute user code."""
import json
import os
from colab_job import run


def main():
    raw = os.environ.get("FRYBOT_OBSERVATION", "")
    if not raw or len(raw) > 8192:
        raise ValueError("missing or oversized observation")
    print(json.dumps(run(json.loads(raw)), separators=(",", ":")))


if __name__ == "__main__":
    main()
