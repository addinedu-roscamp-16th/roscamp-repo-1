"""Fleet-wide stop only. Run on loopback beside FMS for local-only installations."""
import json
import math
import os
import threading
import time
from typing import Literal
from urllib.error import HTTPError
from urllib.parse import urlsplit
from urllib.request import Request, urlopen

from fastapi import FastAPI, HTTPException, Request as Client
from pydantic import BaseModel, ConfigDict
import provenance

app = FastAPI(docs_url=None, redoc_url=None, openapi_url=None)
_lock = threading.Lock()


class Command(BaseModel):
    model_config = ConfigDict(extra="forbid")
    command: Literal["ESTOP", "RESUME"]
    run_id: str
    source: Literal["REAL", "SIM"]
    observed_at: float


def exchange(path, body=None, token=None):
    headers = {"Content-Type": "application/json"}
    if token:
        headers["X-Admin-Token"] = token
    req = Request(os.environ["FRYBOT_ROS_WEB_URL"].rstrip("/") + path,
                  data=json.dumps(body).encode() if body else None, headers=headers)
    try:
        with urlopen(req, timeout=5 if body else 2) as response:
            return json.load(response)
    except HTTPError as error:
        if error.code == 403:
            denied = json.load(error)
            raise HTTPException(403, {"need_token": denied.get("need_token") is True,
                                       "message": denied.get("message")}) from error
        raise HTTPException(503, "FMS 응답을 확인하지 못했습니다.") from error
    except (OSError, ValueError) as error:
        raise HTTPException(503, "FMS 연결을 확인하세요.") from error


@app.get("/api/admin/fleet-stop")
def snapshot():
    try:
        source = provenance.configured_source(os.environ)
    except (RuntimeError, ValueError) as error:
        raise HTTPException(503, "FMS 연결 설정을 확인하세요.") from error
    data = exchange("/api/state")
    fms = data.get("fms") or {}
    now = fms.get("now")
    if (not provenance.matches(data, source) or data.get("read_only")
            or type(now) not in (int, float) or not math.isfinite(now)
            or abs(time.time() - now) > 3 or type(fms.get("all_stopped")) is not bool):
        raise HTTPException(503, "FMS 실행 정보 또는 수신 시간을 확인하세요.")
    return dict(source=source, run_id=data["rest"]["run_id"], observed_at=now,
                stopped=fms["all_stopped"], kept=fms.get("all_stop_kept") or [])


@app.post("/api/admin/fleet-stop")
def operate(cmd: Command, request: Client):
    origin = request.headers.get("origin")
    if (request.headers.get("content-type", "").split(";")[0].strip() != "application/json"
            or (origin and urlsplit(origin).netloc != request.headers.get("host"))):
        raise HTTPException(403, "같은 관제 화면에서만 요청할 수 있습니다.")
    with _lock:
        current = snapshot()
        if (cmd.run_id, cmd.source) != (current["run_id"], current["source"]):
            raise HTTPException(409, "FMS 실행이 바뀌었습니다. 다시 확인하세요.")
        if cmd.command == "RESUME" and (not current["stopped"]
                or not 0 <= current["observed_at"] - cmd.observed_at <= 5):
            raise HTTPException(409, "전체 정지 상태를 다시 확인하세요.")
        result = exchange("/api/admin/operations", {
            "command": cmd.command, "target": "ALL",
            "arg": "admin" if cmd.command == "ESTOP" else "",
        }, request.headers.get("X-Admin-Token"))
        if result.get("ok") is not True:
            raise HTTPException(409, result.get("message") or "FMS 명령 거절")
        return {"ok": True, "message": result.get("message", "")}
