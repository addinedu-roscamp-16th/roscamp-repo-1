"""occupancy_lab 판정을 central_control 의 TABLE_OCCUPANCY 로 보낸다.

[수정 2026-12-10] 작업 지시 43 신규: 자리 점유 카메라를 tools/occupancy_lab
(팀 PR #23, 독립 프로그램, 포트 5174)으로 바꾸고, 그 판정을 관제로 옮기는
송신기. ROS 없이 표준 라이브러리만 씀.

동작(1초마다):
  GET <lab>/api/monitor?nonce=<값> 의 cameras[].seats[] 를 읽어 의자 이름
  '좌석 N-M' 의 N 을 테이블 번호로 묶고, 테이블마다
  {"kind": "TABLE_OCCUPANCY", "table_id": N, "seats": 의자 수,
   "occupied_seats": OCCUPIED 의자 수} 를 POST <central>/ai/result 로 보냄.
  - 테이블의 의자 중 하나라도 현재 판정이 없으면(status 가 AVAILABLE·
    OCCUPIED 가 아니거나 judged_age_s 가 null) 그 테이블은 보내지 않음
    (관제는 '모름'으로 둠. 0명으로 보내지 않음).
  - 응답의 generated_at 이 stale_sec(2초) 넘게 오래됐거나, nonce 가 맞지
    않거나, 5174 가 응답하지 않으면 아무것도 보내지 않음(5초마다 경고).
  - 같은 의자의 한 카메라가 최근 점유를 확인하면 다른 시점이 보류여도
    한 자리로 센다. 공석은 모든 시점의 최근 판정이 필요하다.
  - 이름에서 테이블 번호를 못 읽거나 1~6 밖이면 그 이름마다 경고 한 번,
    그 의자는 무시.
  같은 값도 매 초 다시 보냄(관제의 occupancy_valid_sec 유효 시간 유지).

[수정 2026-12-15] 작업 지시 55: 입력을 고르는 --source 추가(기본 lab = 위
동작 그대로). --source oneview 면 tools/occupancy_lab/oneview 의 융합 판정
(C920 + 천장 카메라 LKZC, 포트 5185)을 읽음:
  GET <oneview>/poses 의 objects({"N-M": 상태})를 테이블별로 묶어 같은
  모양의 프레임으로 보냄. 둘 중 하나만 읽음(함께 보내지 않음).
  - 테이블의 의자(TABLE_SEATS) 중 하나라도 AVAILABLE·OCCUPIED 가 아니거나
    빠져 있으면 그 테이블은 보내지 않음.
  - 응답 없음·503, objects 가 null, ts 가 stale_sec 넘게 오래됨이면
    아무것도 보내지 않음(5초마다 경고).
  - 과거 상태로 추정한 estimates·last_known 은 쓰지 않음.

사용:
  ros2 run frybot_ai occupancy_lab_sender            # 런치가 띄움
  ros2 run frybot_ai occupancy_lab_sender --once --dry-run   # 한 번 읽고 출력
  ros2 run frybot_ai occupancy_lab_sender --source oneview --once --dry-run
"""
import argparse
from collections.abc import Callable
import http.client
import json
import re
import time
import urllib.parse
import urllib.request
import uuid

CAMERA_ID = 'occupancy_lab'
MODEL_VERSION = 'occupancy_lab_v1'
JUDGED = ('AVAILABLE', 'OCCUPIED')
TABLE_IDS = range(1, 7)
_SEAT_NAME = re.compile(r'^\s*좌석\s*(\d+)\s*-\s*(\d+)\s*$')
# [수정 2026-12-15] 작업 지시 55: 융합 판정(OneView, 포트 5185) 입력
ONEVIEW_CAMERA_ID = 'occupancy_oneview'
ONEVIEW_MODEL_VERSION = 'oneview_v1'
# 테이블 번호 -> 의자 수(OneView 의 의자 16개, 이름은 "N-1"부터)
TABLE_SEATS = {1: 2, 2: 2, 3: 4, 4: 4, 5: 2, 6: 2}
_ONEVIEW_KEY = re.compile(r'^(\d+)-(\d+)$')


def table_of(name: str) -> int | None:
    """의자 이름 '좌석 N-M' 에서 테이블 번호 N 을 읽는다.

    Args:
        name: occupancy_lab 의 의자 이름.

    Returns:
        테이블 번호(1~6). 못 읽거나 범위 밖이면 None.
    """
    m = _SEAT_NAME.match(str(name))
    if not m:
        return None
    n = int(m.group(1))
    return n if n in TABLE_IDS else None


def frames_from_monitor(report: dict, now: float, stale_sec: float = 2.0,
                        nonce: str | None = None,
                        warn: Callable[[str], None] | None = None
                        ) -> tuple[list[dict], str]:
    """/api/monitor 응답을 보낼 TABLE_OCCUPANCY 프레임 목록으로 바꾼다.

    Args:
        report: /api/monitor 의 JSON(dict).
        now: 지금 벽시계 시각(에포크 초).
        stale_sec: generated_at 이 이보다 오래되면 아무것도 보내지 않음.
        nonce: 보낸 nonce. 주면 응답의 request_nonce 와 같아야 함.
        warn: 이름을 못 읽은 의자 경고를 받을 함수(이름마다 한 번은
            부르는 쪽이 거름). None 이면 경고하지 않음.

    Returns:
        (프레임 목록, 상태 문자열). 상태는 'OK', 'STALE', 'NONCE',
        'BAD_REPORT' 중 하나.
    """
    if not isinstance(report, dict):
        return [], 'BAD_REPORT'
    if nonce is not None and report.get('request_nonce') != nonce:
        return [], 'NONCE'
    gen = report.get('generated_at')
    if isinstance(gen, bool) or not isinstance(gen, (int, float)):
        return [], 'BAD_REPORT'
    if now - gen > stale_sec:
        return [], 'STALE'
    # 테이블 → 의자 이름 → 그 의자의 카메라별 상태 목록
    seats: dict[int, dict[int, list[str | None]]] = {}
    for cam in report.get('cameras') or []:
        for seat in (cam or {}).get('seats') or []:
            name = str((seat or {}).get('name', ''))
            tid = table_of(name)
            if tid is None:
                if warn is not None:
                    warn(name)
                continue
            key = int(_SEAT_NAME.match(name).group(2))
            age = seat.get('judged_age_s')
            current = (cam.get('live', True) is True and type(age) in (int, float)
                       and 0 <= age <= stale_sec - max(0, now - gen))
            state = seat.get('status') if current else None
            seats.setdefault(tid, {}).setdefault(key, []).append(state)
    frames = []
    for tid in sorted(seats):
        judged, occupied = True, 0
        for views in seats[tid].values():
            if 'OCCUPIED' in views:
                occupied += 1
            elif not all(state == 'AVAILABLE' for state in views):
                judged = False
                break
        if judged:
            frames.append(dict(kind='TABLE_OCCUPANCY', table_id=tid,
                               seats=len(seats[tid]),
                               occupied_seats=occupied, camera=CAMERA_ID,
                               model_version=MODEL_VERSION))
    return frames, 'OK'


# [수정 2026-12-15] 작업 지시 55: 신규. OneView /poses -> TABLE_OCCUPANCY
def frames_from_poses(report: dict, now: float, stale_sec: float = 2.0,
                      warn: Callable[[str], None] | None = None
                      ) -> tuple[list[dict], str]:
    """OneView 의 /poses 응답을 보낼 TABLE_OCCUPANCY 프레임 목록으로 바꾼다.

    objects(직접 확인한 판정)만 쓰고 estimates·last_known(추정)은 쓰지
    않는다.

    Args:
        report: /poses 의 JSON(dict).
        now: 지금 벽시계 시각(에포크 초).
        stale_sec: ts(에포크 밀리초)가 이보다 오래되면 보내지 않음(초).
        warn: 테이블 번호를 못 읽은 의자 키를 받을 함수(키마다 한 번은
            부르는 쪽이 거름). None 이면 경고하지 않음.

    Returns:
        (프레임 목록, 상태 문자열). 상태는 'OK', 'STALE', 'NO_OBJECTS'
        (분석 실패), 'BAD_REPORT' 중 하나.
    """
    if not isinstance(report, dict):
        return [], 'BAD_REPORT'
    ts = report.get('ts')
    if isinstance(ts, bool) or not isinstance(ts, (int, float)):
        return [], 'BAD_REPORT'
    # not <= 로 비교해 NaN 도 오래된 것으로 봄
    if not now - ts / 1000.0 <= stale_sec:
        return [], 'STALE'
    objects = report.get('objects')
    if not isinstance(objects, dict):
        return [], 'NO_OBJECTS'
    tables: dict[int, dict[str, str]] = {}
    for key, status in objects.items():
        m = _ONEVIEW_KEY.match(key)
        if m is None or int(m.group(1)) not in TABLE_SEATS:
            if warn is not None:
                warn(key)
            continue
        tables.setdefault(int(m.group(1)), {})[key] = status
    frames = []
    for tid in sorted(tables):
        states = tables[tid]
        # 의자가 빠졌거나 모르는 의자가 섞이면 인원을 믿을 수 없음
        expected = {f'{tid}-{i + 1}' for i in range(TABLE_SEATS[tid])}
        if set(states) != expected or any(s not in JUDGED
                                          for s in states.values()):
            continue
        occupied = sum(s == 'OCCUPIED' for s in states.values())
        frames.append(dict(kind='TABLE_OCCUPANCY', table_id=tid,
                           seats=len(states), occupied_seats=occupied,
                           camera=ONEVIEW_CAMERA_ID,
                           model_version=ONEVIEW_MODEL_VERSION))
    return frames, 'OK'


def _log(msg: str) -> None:
    """시각을 붙여 한 줄 출력한다."""
    print(f'[occupancy_lab_sender {time.strftime("%H:%M:%S")}] {msg}',
          flush=True)


def fetch_monitor(lab_url: str, nonce: str, timeout: float = 0.8) -> dict:
    """occupancy_lab 의 /api/monitor 를 읽는다.

    Args:
        lab_url: occupancy_lab 주소(예: http://127.0.0.1:5174).
        nonce: 응답에 그대로 돌아올 값.
        timeout: 응답 제한 시간(초).

    Returns:
        JSON 응답(dict).

    Raises:
        OSError: 연결 실패·시간 초과(urllib.error.URLError 포함).
        http.client.HTTPException: HTTP 응답 오류.
        ValueError: JSON 이 아님.
    """
    url = (lab_url.rstrip('/') + '/api/monitor?'
           + urllib.parse.urlencode({'nonce': nonce}))
    with urllib.request.urlopen(url, timeout=timeout) as r:
        return json.loads(r.read().decode('utf-8'))


# [수정 2026-12-15] 작업 지시 55: 신규
def fetch_poses(oneview_url: str, timeout: float = 0.8) -> dict:
    """OneView 의 /poses 를 읽는다.

    Args:
        oneview_url: OneView 주소(예: http://127.0.0.1:5185).
        timeout: 응답 제한 시간(초).

    Returns:
        JSON 응답(dict).

    Raises:
        OSError: 연결 실패·시간 초과·HTTP 오류(503 등, urllib.error 포함).
        http.client.HTTPException: HTTP 응답 오류.
        ValueError: JSON 이 아님.
    """
    url = oneview_url.rstrip('/') + '/poses'
    with urllib.request.urlopen(url, timeout=timeout) as r:
        return json.loads(r.read().decode('utf-8'))


def post_frame(central_url: str, frame: dict, timeout: float = 0.5) -> bool:
    """프레임 하나를 central_control 에 보낸다.

    Args:
        central_url: 받는 주소(예: http://127.0.0.1:8100/ai/result).
        frame: TABLE_OCCUPANCY 프레임.
        timeout: 응답 제한 시간(초).

    Returns:
        보냈으면 True(관제가 안 떴거나 거절하면 False).
    """
    req = urllib.request.Request(central_url, json.dumps(frame).encode(),
                                 {'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            r.read()
        return True
    except (OSError, http.client.HTTPException):
        return False


def run(args: argparse.Namespace) -> int:
    """1초마다 읽고 보낸다(Ctrl+C 로 멈춤).

    Args:
        args: 명령행 인자.

    Returns:
        종료 코드(0).
    """
    warned: set[str] = set()

    def warn_name(name: str) -> None:
        if name not in warned:
            warned.add(name)
            _log(f'의자 이름에서 테이블 번호(1~6)를 못 읽음, 무시: {name!r}')

    # [수정 2026-12-15] 작업 지시 55: 입력(lab·oneview)에 따라 읽을 곳과 안내
    oneview = args.source == 'oneview'
    if oneview:
        source_url = args.oneview_url
        hint = 'oneview/scripts/table_pose_server.py 가 떠 있는지'
        _log(f'시작: {source_url}/poses(C920 + 천장 카메라 융합 판정) -> '
             f'{args.central_url} ({args.period:g}s 마다). OneView 는 따로 '
             '띄움: tools/occupancy_lab/oneview/scripts/table_pose_server.py')
    else:
        source_url = args.lab_url
        hint = 'run_lab.sh 2 가 떠 있는지'
        _log(f'시작: {args.lab_url}/api/monitor -> {args.central_url} '
             f'({args.period:g}s 마다). occupancy_lab 은 따로 띄움: '
             'tools/occupancy_lab/run_lab.sh 2')
    last_warn, last_state, sent, fail = 0.0, None, 0, 0
    try:
        while True:
            t0 = time.monotonic()
            nonce = uuid.uuid4().hex[:16]
            try:
                # [수정 2026-12-15] 작업 지시 55: 입력 하나만 읽음
                if oneview:
                    frames, state = frames_from_poses(
                        fetch_poses(source_url), time.time(),
                        args.stale_sec, warn_name)
                else:
                    report = fetch_monitor(source_url, nonce)
                    frames, state = frames_from_monitor(
                        report, time.time(), args.stale_sec, nonce,
                        warn_name)
            except (OSError, http.client.HTTPException, ValueError) as e:
                frames = []
                state = (f"{'NO_ONEVIEW' if oneview else 'NO_LAB'} "
                         f'({type(e).__name__})')
            if state != 'OK' and t0 - last_warn >= 5.0:
                last_warn = t0
                _log(f'보내지 않음: {state} ({source_url} 가 응답하는지, '
                     f'{hint} 확인)')
            summary = ' '.join(f"T{f['table_id']}={f['occupied_seats']}/"
                               f"{f['seats']}" for f in frames)
            if state == 'OK' and summary != last_state:
                _log(f'판정 바뀜: {summary or "(현재 판정 있는 테이블 없음)"}')
                last_state = summary
            for f in frames:
                if args.dry_run:
                    print(json.dumps(f, ensure_ascii=False), flush=True)
                elif post_frame(args.central_url, f):
                    sent += 1
                else:
                    fail += 1
            if args.once:
                break
            time.sleep(max(0.0, args.period - (time.monotonic() - t0)))
    except KeyboardInterrupt:
        pass
    _log(f'끝: 보냄 {sent}, 실패 {fail}')
    return 0


def main() -> int:
    """명령행 인자를 읽고 송신을 돌린다.

    Returns:
        종료 코드.
    """
    ap = argparse.ArgumentParser(prog='occupancy_lab_sender',
                                 description=__doc__.splitlines()[0])
    ap.add_argument('--lab-url', default='http://127.0.0.1:5174')
    # [수정 2026-12-15] 작업 지시 55: 입력 선택(기본 lab = 예전 동작)
    ap.add_argument('--source', choices=('lab', 'oneview'), default='lab',
                    help='lab: occupancy_lab(C920) / oneview: 융합 판정'
                         '(C920 + 천장 카메라)')
    ap.add_argument('--oneview-url', default='http://127.0.0.1:5185')
    ap.add_argument('--central-url',
                    default='http://127.0.0.1:8100/ai/result')
    ap.add_argument('--period', type=float, default=1.0)
    ap.add_argument('--stale-sec', type=float, default=2.0,
                    help='판정 시각이 이보다 오래되면 보내지 않음(초)')
    ap.add_argument('--once', action='store_true', help='한 번만 읽음')
    ap.add_argument('--dry-run', action='store_true',
                    help='보내지 않고 프레임을 출력')
    args, _ = ap.parse_known_args()   # ROS 런치가 붙이는 --ros-args 무시
    return run(args)


if __name__ == '__main__':
    raise SystemExit(main())
