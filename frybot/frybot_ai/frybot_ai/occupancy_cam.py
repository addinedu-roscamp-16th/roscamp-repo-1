"""자리 점유 카메라: 테이블별 사람 있음/없음 판정과 TABLE_OCCUPANCY 송신.

[수정 2026-12-05] 작업 지시 33 신규. 관제 PC 에 꽂은 자리 점유 카메라(USB,
Logitech C920)를 by-id 경로로 열고, 의자마다 잡은 화면 구역(설정 파일)에서
빈 매장 기준 화면과 달라진 화소 수로 사람(손님 인형) 있음/없음을 정한 뒤
1초마다 테이블별 TABLE_OCCUPANCY 를 central_control 의 AI 결과 수신
(POST :8100/ai/result)으로 보낸다. 메시지 형식은 시뮬 대역 ai_server 와 같음.

  ros2 run frybot_ai occupancy_cam ref          # 빈 매장 기준 화면 저장
  ros2 run frybot_ai occupancy_cam draw         # 구역을 기준 화면에 그려 확인
  ros2 run frybot_ai occupancy_cam check --image <사진>   # 사진 한 장 판정
  ros2 run frybot_ai occupancy_cam run          # 판정·송신(런치가 띄움)

판정:
  1. 기준 화면과 프레임의 밝기를 채널별 중앙값 비로 맞춘 뒤(조명 전체가
     바뀌는 것), 5x5 가우시안 → 채널 최대 차이 > diff_thr → 5x5 열림.
  2. 의자 구역(테이블 상판 plate_area 는 뺌: 접시가 놓이거나 치워져도
     있음이 되지 않게) 안의 바뀐 화소 수가 max(min_px, min_frac x 구역
     넓이) 이상이면 그 의자에 사람 있음. 테이블의 사람 수 = 있음 의자 수.
  3. 히스테리시스: 있음은 on_sec, 없음은 off_sec 이어져야 바뀜. 처음에는
     값이 정해질 때까지 보내지 않음.
  4. 바뀌지 않은 화소만 기준 화면을 천천히(ref_alpha) 따라가게 갱신.
보내지 않는 경우(가짜 '없음'을 보내지 않음): 기준 화면·구역 파일 없음,
장치 이름이 맞지 않음(내장 웹캠 등), 카메라를 못 엶·프레임 끊김(stale_sec),
구역 밖 화면이 크게 바뀜(카메라가 움직였거나 사람 손이 들어옴), 구역 파일에서
judge: false 인 테이블.
ROS 를 쓰지 않는 프로그램(런치의 --ros-args 는 무시).
"""
from __future__ import annotations

import argparse
import dataclasses
import http.client
import json
import os
import shutil
import threading
import time
import urllib.request

import cv2
import numpy as np
import yaml

# 자리 점유 카메라(관제 PC 의 USB 카메라). /dev/videoN 번호는 꽂는 순서에
# 따라 바뀌어(2026-12-05 는 video4) by-id 경로를 씀
DEFAULT_DEVICE = ('/dev/v4l/by-id/'
                  'usb-046d_HD_Pro_Webcam_C920-video-index0')
# 장치 이름(/sys/class/video4linux/<videoN>/name)에 이 글자가 있어야 엶.
# 이 PC 의 내장 웹캠(SunplusIT, 이름 'HD Webcam: HD Webcam')을 잘못 열지 않게
EXPECT_NAME = 'C920'
STORE_DIR = '~/.frybot/occupancy'
FRAME_SIZE = (1920, 1080)
CAMERA_ID = 'occupancy_cam'
MODEL_VERSION = 'occupancy_diff_v1'


@dataclasses.dataclass
class Params:
    """판정 값(기본값과 근거는 COMMANDS·작업 지시 33 보고서).

    Attributes:
        diff_thr: 채널 최대 차이 문턱(0~255).
        min_px: 의자 구역 '있음'의 최소 바뀐 화소 수.
        min_frac: 의자 구역 '있음'의 최소 바뀐 화소 비율.
        on_sec: 없음 → 있음에 필요한 연속 시간(s).
        off_sec: 있음 → 없음에 필요한 연속 시간(s).
        ref_alpha: 바뀌지 않은 화소의 기준 화면 갱신 비율(처리 한 번당).
        scene_frac: 구역 밖 화면이 이 비율 넘게 바뀌면 판정하지 않음.
        stale_sec: 마지막 프레임이 이보다 오래되면 보내지 않음(s).
    """

    diff_thr: float = 35.0
    min_px: int = 150
    min_frac: float = 0.04
    on_sec: float = 1.0
    off_sec: float = 2.0
    ref_alpha: float = 0.02
    scene_frac: float = 0.15
    stale_sec: float = 1.0


@dataclasses.dataclass
class Table:
    """구역 파일의 테이블 하나.

    Attributes:
        table_id: 테이블 번호(지도 store.tables 와 같음).
        seats: 좌석 수.
        chairs: 의자 이름 → 화면 다각형(화소).
        plate_area: 상판(접시를 놓는 곳) 다각형들. 의자 구역에서 뺌.
        judge: False 면 이 테이블은 보내지 않음(판정할 수 없는 자리).
    """

    table_id: int
    seats: int
    chairs: dict
    plate_area: list
    judge: bool = True


def load_zones(path: str) -> tuple[tuple[int, int], list[Table]]:
    """구역 파일(yaml)을 읽는다.

    Args:
        path: 구역 파일 경로.

    Returns:
        ((화면 가로, 세로), 테이블 목록).

    Raises:
        OSError: 파일을 읽을 수 없을 때.
        ValueError: 형식이 틀렸을 때.
    """
    with open(os.path.expanduser(path), encoding='utf-8') as stream:
        d = yaml.safe_load(stream) or {}
    if not isinstance(d.get('tables'), dict):
        raise ValueError(f'{path}: tables 가 없음')
    size = tuple(int(v) for v in d.get('image_size', FRAME_SIZE))
    tables = []
    for tid, t in sorted(d['tables'].items(), key=lambda kv: int(kv[0])):
        plates = t.get('plate_area') or []
        if plates and isinstance(plates[0][0], (int, float)):
            plates = [plates]                  # 다각형 하나만 적은 경우
        tables.append(Table(int(tid), int(t['seats']),
                            {str(k): v for k, v in
                             (t.get('chairs') or {}).items()},
                            plates, bool(t.get('judge', True))))
    return size, tables


def _poly(shape: tuple, pts) -> np.ndarray:
    m = np.zeros(shape[:2], np.uint8)
    cv2.fillPoly(m, [np.asarray(pts, np.int32).reshape(-1, 2)], 255)
    return m


def chair_masks(shape: tuple, tables: list[Table],
                size: tuple[int, int]) -> dict:
    """의자 구역 마스크(상판 plate_area 를 뺌).

    Args:
        shape: 프레임 모양 (세로, 가로, ...).
        tables: load_zones 의 테이블 목록.
        size: 구역 좌표의 화면 크기(가로, 세로). 프레임과 다르면 비례로 옮김.

    Returns:
        {(테이블 번호, 의자 이름): bool 마스크}.
    """
    sx, sy = shape[1] / size[0], shape[0] / size[1]

    def scaled(p):
        return [(x * sx, y * sy) for x, y in p]

    out = {}
    for t in tables:
        plate = np.zeros(shape[:2], np.uint8)
        for p in t.plate_area:
            plate |= _poly(shape, scaled(p))
        for name, p in t.chairs.items():
            out[(t.table_id, name)] = (_poly(shape, scaled(p)) > 0) & \
                (plate == 0)
    return out


def changed_mask(ref: np.ndarray, frame: np.ndarray,
                 diff_thr: float) -> np.ndarray:
    """기준 화면과 달라진 화소(bool).

    조명 전체의 밝기 변화를 채널별 중앙값 비로 맞춘 뒤 비교한다.

    Args:
        ref: 기준 화면(BGR, uint8 또는 float32).
        frame: 지금 프레임(BGR uint8, 같은 크기).
        diff_thr: 채널 최대 차이 문턱.

    Returns:
        bool 마스크.
    """
    r = cv2.GaussianBlur(ref.astype(np.float32), (5, 5), 0)
    f = cv2.GaussianBlur(frame, (5, 5), 0).astype(np.float32)
    # 중앙값은 4칸마다 뽑은 화소로(전체와 거의 같고 빠름)
    mr = np.median(r[::4, ::4].reshape(-1, 3), axis=0)
    mf = np.median(f[::4, ::4].reshape(-1, 3), axis=0)
    gain = np.where(mf > 1.0, mr / np.maximum(mf, 1.0), 1.0)
    f *= gain.astype(np.float32)
    d = cv2.absdiff(r, f)
    m = (np.maximum(np.maximum(d[..., 0], d[..., 1]), d[..., 2]) >
         diff_thr).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    return m > 0


def measure(changed: np.ndarray, masks: dict) -> dict:
    """의자 구역마다 바뀐 화소 수.

    Args:
        changed: changed_mask 결과.
        masks: chair_masks 결과.

    Returns:
        {(테이블, 의자): 바뀐 화소 수}.
    """
    return {k: int(np.count_nonzero(changed & m)) for k, m in masks.items()}


def judge(counts: dict, masks: dict, tables: list[Table],
          p: Params) -> dict:
    """한 프레임의 테이블별 사람 수(의자 수 기준, 히스테리시스 전).

    Args:
        counts: measure 결과.
        masks: chair_masks 결과(구역 넓이).
        tables: 테이블 목록.
        p: 판정 값.

    Returns:
        {테이블 번호: 있음 의자 수}. judge: false 인 테이블은 뺌.
    """
    out = {}
    for t in tables:
        if not t.judge:
            continue
        n = 0
        for name in t.chairs:
            area = int(np.count_nonzero(masks[(t.table_id, name)]))
            need = max(p.min_px, p.min_frac * area)
            if counts[(t.table_id, name)] >= need:
                n += 1
        out[t.table_id] = min(n, t.seats)
    return out


def scene_change(changed: np.ndarray, masks: dict) -> float:
    """구역 밖 화면에서 바뀐 화소 비율(카메라 이동·손 들어옴 판단)."""
    inside = np.zeros(changed.shape, bool)
    for m in masks.values():
        inside |= m
    out = ~inside
    return float(np.count_nonzero(changed & out)) / max(1, int(out.sum()))


def update_reference(ref: np.ndarray, frame: np.ndarray,
                     changed: np.ndarray, alpha: float) -> np.ndarray:
    """바뀌지 않은 화소만 기준 화면을 새 프레임 쪽으로 alpha 만큼 옮긴다.

    사람(인형)처럼 바뀐 화소는 기준에 섞지 않고, 조명이 천천히 바뀌는
    것만 따라간다.

    Args:
        ref: 기준 화면(float32 면 그 자리에서 갱신).
        frame: 지금 프레임.
        changed: 갱신하지 않을 화소(bool, 보통 바뀐 화소).
        alpha: 0~1.

    Returns:
        새 기준 화면(float32).
    """
    out = ref if ref.dtype == np.float32 else ref.astype(np.float32)
    if alpha > 0:
        cv2.accumulateWeighted(frame, out, alpha,
                               mask=(~changed).astype(np.uint8))
    return out


class Hysteresis:
    """테이블 하나의 사람 수를 시간으로 거른다.

    있음(1명 이상)은 on_sec, 없음(0)은 off_sec 이어져야 바뀐다. 있음
    안에서 사람 수는 같은 값이 on_sec 이어질 때 바꾼다. 처음에는 값이
    정해질 때까지 None.
    """

    def __init__(self, on_sec: float, off_sec: float) -> None:
        """시간 값을 받는다.

        Args:
            on_sec: 없음 → 있음에 필요한 연속 시간(s).
            off_sec: 있음 → 없음에 필요한 연속 시간(s).
        """
        self.on_sec, self.off_sec = on_sec, off_sec
        self.value = None          # 확정된 사람 수(None = 아직 모름)
        self.raw = None            # 마지막 한 프레임 값
        self.since = 0.0           # raw 가 이 값으로 바뀐 시각
        self.flips = 0             # 있음/없음이 바뀐 횟수(처음 확정 제외)

    def update(self, raw: int, now: float) -> int | None:
        """한 프레임 값을 넣고 확정값을 돌려준다.

        Args:
            raw: 이 프레임의 사람 수.
            now: 시각(s).

        Returns:
            확정된 사람 수. 아직 모르면 None.
        """
        if raw != self.raw:            # 값이 바뀐 순간부터 다시 잼
            self.since, self.raw = now, raw
        need = self.on_sec if raw > 0 else self.off_sec
        if now - self.since >= need and raw != self.value:
            if self.value is not None and (raw > 0) != (self.value > 0):
                self.flips += 1
            self.value = raw
        return self.value

    def reset(self) -> None:
        """판정을 멈췄을 때(카메라 끊김 등) 처음 상태로 돌린다."""
        self.value, self.raw, self.since = None, None, 0.0


def device_name(device: str) -> str:
    """V4L2 장치 이름(sysfs). 알 수 없으면 ''.

    Args:
        device: /dev/videoN 또는 by-id 링크.

    Returns:
        장치 이름(예: 'HD Pro Webcam C920').
    """
    node = os.path.basename(os.path.realpath(device))
    try:
        with open(f'/sys/class/video4linux/{node}/name',
                  encoding='utf-8') as stream:
            return stream.read().strip()
    except OSError:
        return ''


def check_device(device: str, expect: str) -> str:
    """장치를 열어도 되는지 본다.

    Args:
        device: 장치 경로.
        expect: 장치 이름에 있어야 할 글자('' 이면 검사하지 않음).

    Returns:
        '' 이면 열어도 됨, 아니면 이유.
    """
    if not os.path.exists(device):
        return f'{device} 없음(카메라가 꽂혀 있는지 확인)'
    name = device_name(device)
    if expect and expect not in name:
        return (f'{device} 의 장치 이름 {name!r} 에 {expect!r} 가 없음'
                '(내장 웹캠 등 다른 카메라)')
    return ''


def open_camera(device: str) -> cv2.VideoCapture | None:
    """카메라를 1920x1080 MJPG 로 연다. 못 열면 None."""
    cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
    if not cap.isOpened():
        cap.release()
        return None
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, FRAME_SIZE[0])
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, FRAME_SIZE[1])
    return cap


def grab_median(device: str, n: int = 15) -> np.ndarray:
    """카메라 프레임 n 장의 중앙값(기준 화면용, 노출 안정 뒤).

    Raises:
        RuntimeError: 열지 못하거나 읽지 못할 때.
    """
    cap = open_camera(device)
    if cap is None:
        raise RuntimeError(f'{device} 를 열 수 없음')
    frames = []
    try:
        for _ in range(30):            # 처음 1초는 버림(자동 노출 안정)
            cap.grab()
        for _ in range(n):
            ok, f = cap.read()
            if ok:
                frames.append(f)
    finally:
        cap.release()
    if not frames:
        raise RuntimeError(f'{device} 에서 프레임을 읽지 못함')
    return np.median(np.stack(frames), axis=0).astype(np.uint8)


def draw(img: np.ndarray, tables: list[Table], size: tuple[int, int],
         result: dict | None = None, counts: dict | None = None,
         changed: np.ndarray | None = None) -> np.ndarray:
    """구역(의자 초록, 상판 빨강)과 판정을 사진 위에 그린다.

    Args:
        img: 바탕 사진.
        tables: 테이블 목록.
        size: 구역 좌표의 화면 크기.
        result: {테이블: 사람 수}(있으면 번호 옆에 씀).
        counts: {(테이블, 의자): 바뀐 화소 수}(있으면 의자마다 씀).
        changed: 바뀐 화소 마스크(있으면 자홍색으로 칠함).

    Returns:
        그린 사진.
    """
    out = img.copy()
    if changed is not None:
        out[changed] = (0.5 * out[changed] + (127, 0, 127)).astype(np.uint8)
    sx, sy = img.shape[1] / size[0], img.shape[0] / size[1]

    def pts(p):
        return np.asarray([(x * sx, y * sy) for x, y in p],
                          np.int32).reshape(-1, 1, 2)

    for t in tables:
        for p in t.plate_area:
            cv2.polylines(out, [pts(p)], True, (0, 0, 255), 2)
        for name, p in t.chairs.items():
            col = (0, 200, 0) if t.judge else (128, 128, 128)
            cv2.polylines(out, [pts(p)], True, col, 2)
            x, y = pts(p).reshape(-1, 2).min(axis=0)
            label = f'{t.table_id}{name}'
            if counts is not None:
                label += f':{counts[(t.table_id, name)]}'
            cv2.putText(out, label, (int(x), int(y) - 4), 0, 0.5,
                        (0, 0, 0), 3)
            cv2.putText(out, label, (int(x), int(y) - 4), 0, 0.5, col, 1)
        allp = np.concatenate([pts(p) for p in t.chairs.values()])
        x, y = allp.reshape(-1, 2).max(axis=0)
        text = f'T{t.table_id}'
        if not t.judge:
            text += ' ?'
        elif result is not None:
            text += f' {result.get(t.table_id, "-")}'
        cv2.putText(out, text, (int(x) + 4, int(y)), 0, 1.0, (0, 0, 0), 5)
        cv2.putText(out, text, (int(x) + 4, int(y)), 0, 1.0,
                    (0, 255, 255), 2)
    return out


# [수정 2026-12-05] 작업 지시 33 추가(사용자 지시 14:30): 화면 표시
STATE_COLORS = {'empty': (0, 200, 0), 'occupied': (0, 0, 255),
                'unknown': (150, 150, 150)}


def draw_status(frame: np.ndarray, tables: list[Table],
                size: tuple[int, int], state: dict, raw: dict,
                note: str = '') -> np.ndarray:
    """카메라 영상 위에 테이블별 구역·번호·있음/없음·판정 값·시각을 그린다.

    색: 없음 초록, 있음 빨강, 모름(아직 확정 전·판정 못 함·judge false) 회색.

    Args:
        frame: 카메라 영상(BGR).
        tables: 테이블 목록.
        size: 구역 좌표의 화면 크기.
        state: {테이블: 확정 사람 수 또는 None}(보내는 값).
        raw: {테이블: 이 프레임의 사람 수}.
        note: 왼쪽 위에 덧붙일 글(판정 못 한 이유 등, 영문 권장).

    Returns:
        그린 영상(같은 크기).
    """
    out = frame.copy()
    sx, sy = out.shape[1] / size[0], out.shape[0] / size[1]

    def pts(p):
        return np.asarray([(x * sx, y * sy) for x, y in p],
                          np.int32).reshape(-1, 1, 2)

    for t in tables:
        v = state.get(t.table_id) if t.judge else None
        kind = 'unknown' if v is None else ('empty' if v == 0
                                             else 'occupied')
        col = STATE_COLORS[kind]
        for p in t.chairs.values():
            cv2.polylines(out, [pts(p)], True, col, 3)
        allp = np.concatenate([pts(p) for p in t.chairs.values()])
        x, y = allp.reshape(-1, 2).max(axis=0)
        word = {'empty': 'EMPTY', 'occupied': f'OCC {v}',
                'unknown': '?'}[kind]
        text = f'T{t.table_id} {word} raw={raw.get(t.table_id, "-")}'
        # 글자가 화면 밖으로 나가면 구역 왼쪽으로 옮김(1번 테이블)
        tw = cv2.getTextSize(text, 0, 0.9, 2)[0][0]
        tx = int(x) + 4
        if tx + tw > out.shape[1]:
            tx = max(0, int(allp.reshape(-1, 2)[:, 0].min()) - tw - 4)
        cv2.putText(out, text, (tx, int(y)), 0, 0.9, (0, 0, 0), 6)
        cv2.putText(out, text, (tx, int(y)), 0, 0.9, col, 2)
    head = time.strftime('%H:%M:%S') + ' occupancy_cam'
    if note:
        head += '  ' + note
    cv2.putText(out, head, (12, 40), 0, 1.1, (0, 0, 0), 6)
    cv2.putText(out, head, (12, 40), 0, 1.1, (255, 255, 255), 2)
    return out


def parse_geometry(text: str) -> tuple[int, int, int, int]:
    """'WxH+X+Y' 를 (W, H, X, Y) 로. 위치를 빼면 0, 0.

    Raises:
        ValueError: 형식이 틀렸을 때.
    """
    size, _, pos = text.partition('+')
    w, h = (int(v) for v in size.lower().split('x'))
    x, y = (int(v) for v in pos.split('+')) if pos else (0, 0)
    return w, h, x, y


class Display(threading.Thread):
    """판정과 따로 도는 표시 창(판정·송신 주기를 밀지 않게).

    판정 루프는 show() 로 최신 그림 재료만 넘기고, 그리기·imshow 는 이
    스레드가 한다. 화면이 없으면(DISPLAY·WAYLAND_DISPLAY 없음, 창 생성
    실패) 표시만 그만두고 판정·송신은 그대로.
    """

    def __init__(self, geometry: str, title: str, tables: list[Table],
                 size: tuple[int, int], rate: float = 5.0) -> None:
        """창 크기·위치('WxH+X+Y'), 제목, 구역을 받는다."""
        super().__init__(daemon=True)
        self.w, self.h, self.x, self.y = parse_geometry(geometry)
        self.title, self.tables, self.size = title, tables, size
        self.period = 1.0 / max(0.5, rate)
        self.lock = threading.Lock()
        self.item = None
        self.stop = False
        self.ok = True

    def show(self, frame, state: dict, raw: dict, note: str) -> None:
        """그릴 재료를 넘긴다(바로 돌아옴)."""
        with self.lock:
            self.item = (frame, dict(state), dict(raw), note)

    def run(self) -> None:
        """창을 만들고 최신 재료를 period 마다 그린다."""
        if not (os.environ.get('DISPLAY') or
                os.environ.get('WAYLAND_DISPLAY')):
            log('화면 없음(DISPLAY 없음): 표시만 건너뜀, 송신은 계속')
            self.ok = False
            return
        try:
            # 도구 막대 없이(녹화에 영상만 나오게)
            cv2.namedWindow(self.title,
                            cv2.WINDOW_NORMAL | cv2.WINDOW_GUI_NORMAL)
            cv2.resizeWindow(self.title, self.w, self.h)
            cv2.moveWindow(self.title, self.x, self.y)
        except cv2.error as e:
            log(f'창을 만들 수 없음({e}): 표시만 건너뜀, 송신은 계속')
            self.ok = False
            return
        while not self.stop:
            t = time.monotonic()
            with self.lock:
                item, self.item = self.item, None
            if item is not None:
                frame, state, raw, note = item
                img = draw_status(frame, self.tables, self.size, state, raw,
                                  note)
                cv2.imshow(self.title, cv2.resize(img, (self.w, self.h)))
            cv2.waitKey(1)
            time.sleep(max(0.0, self.period - (time.monotonic() - t)))
        cv2.destroyAllWindows()


class Sender:
    """판정 결과를 central_control 에 HTTP 로 보낸다."""

    def __init__(self, url: str) -> None:
        """보낼 주소를 받는다(예: http://127.0.0.1:8100/ai/result)."""
        self.url = url
        self.fail = 0

    def post(self, table: Table, occupied: int) -> bool:
        """TABLE_OCCUPANCY 하나를 보낸다. 보냈으면 True."""
        body = dict(kind='TABLE_OCCUPANCY', table_id=table.table_id,
                    seats=table.seats, occupied_seats=int(occupied),
                    camera=CAMERA_ID, model_version=MODEL_VERSION)
        req = urllib.request.Request(self.url, json.dumps(body).encode(),
                                     {'Content-Type': 'application/json'})
        try:
            urllib.request.urlopen(req, timeout=0.5).read()
            return True
        except (OSError, http.client.HTTPException):
            self.fail += 1                  # 관제가 아직 안 떴을 때 등
            return False


class Grabber(threading.Thread):
    """카메라 프레임을 계속 읽어 최신 한 장만 들고 있는다."""

    def __init__(self, device: str) -> None:
        """장치 경로를 받는다."""
        super().__init__(daemon=True)
        self.device = device
        self.lock = threading.Lock()
        self.frame, self.stamp = None, 0.0
        self.stop = False
        self.cap = None

    def run(self) -> None:
        """끊기면 2초 뒤 다시 연다."""
        while not self.stop:
            if self.cap is None:
                self.cap = open_camera(self.device)
                if self.cap is None:
                    time.sleep(2.0)
                    continue
            ok, f = self.cap.read()
            if not ok:
                self.cap.release()
                self.cap = None
                time.sleep(2.0)
                continue
            with self.lock:
                self.frame, self.stamp = f, time.monotonic()
        if self.cap is not None:
            self.cap.release()

    def latest(self) -> tuple[np.ndarray | None, float]:
        """(최신 프레임, 받은 시각 monotonic)."""
        with self.lock:
            return self.frame, self.stamp


def log(msg: str) -> None:
    """한 줄 로그(시각 포함)."""
    print(f'[occupancy_cam {time.strftime("%H:%M:%S")}] {msg}', flush=True)


class Judge:
    """기준 화면·구역·히스테리시스를 묶은 판정기(카메라 없이 시험 가능)."""

    def __init__(self, ref: np.ndarray, tables: list[Table],
                 size: tuple[int, int], p: Params) -> None:
        """판정에 필요한 것을 받는다."""
        self.ref = ref.astype(np.float32)        # 천천히 갱신되는 기준
        self.tables, self.size, self.p = tables, size, p
        self.masks = chair_masks(ref.shape, tables, size)
        self.hyst = {t.table_id: Hysteresis(p.on_sec, p.off_sec)
                     for t in tables if t.judge}
        self.last_counts, self.last_raw = {}, {}
        self.last_scene = 0.0

    def step(self, frame: np.ndarray, now: float) -> dict | None:
        """프레임 하나를 판정한다.

        Args:
            frame: BGR 프레임(기준 화면과 같은 크기).
            now: 시각(s).

        Returns:
            {테이블: 확정 사람 수 또는 None}. 화면이 크게 바뀌어 판정하지
            않았으면 None(히스테리시스도 처음으로).
        """
        if frame.shape != self.ref.shape:
            raise ValueError(f'frame {frame.shape} != reference '
                             f'{self.ref.shape}')
        ch = changed_mask(self.ref, frame, self.p.diff_thr)
        self.last_scene = scene_change(ch, self.masks)
        if self.last_scene > self.p.scene_frac:
            for h in self.hyst.values():
                h.reset()
            return None
        counts = measure(ch, self.masks)
        raw = judge(counts, self.masks, self.tables, self.p)
        self.last_counts, self.last_raw = counts, raw
        res = {tid: self.hyst[tid].update(n, now) for tid, n in raw.items()}
        # 기준 갱신은 '없음'으로 확정된 테이블의 구역과 구역 밖에서만,
        # 바뀐 화소(둘레 7 화소 포함)는 빼고. 사람 있는·모르는 테이블의
        # 구역은 두지 않음(앉은 인형이 기준에 녹아 '없음'이 되지 않게.
        # 2026-12-05 실물에서 모든 구역을 갱신했더니 5번 인형이 14초 만에
        # 691 -> 165 화소로 깎여 없음이 됨)
        hold = cv2.dilate(ch.astype(np.uint8), np.ones((15, 15), np.uint8))
        hold = hold > 0
        for (tid, _), m in self.masks.items():
            if res.get(tid) != 0:
                hold |= m
        self.ref = update_reference(self.ref, frame, hold, self.p.ref_alpha)
        return res


def _paths(args) -> tuple[str, str]:
    d = os.path.expanduser(args.store_dir)
    ref = os.path.expanduser(args.ref) if args.ref else \
        os.path.join(d, 'reference.png')
    zones = os.path.expanduser(args.zones) if args.zones else \
        os.path.join(d, 'zones.yaml')
    return ref, zones


def packaged_zones() -> str:
    """패키지에 든 구역 초안(2026-12-05 카메라 위치) 경로. 없으면 ''."""
    try:
        from ament_index_python.packages import get_package_share_directory
        share = get_package_share_directory('frybot_ai')
    except (ImportError, LookupError):
        share = os.path.join(os.path.dirname(__file__), '..')
    p = os.path.join(share, 'config', 'occupancy_zones_c920.yaml')
    return p if os.path.isfile(p) else ''


def cmd_ref(args) -> int:
    """빈 매장 기준 화면을 저장한다(--from-image 면 그 사진을 씀)."""
    ref, zones = _paths(args)
    if args.from_image:
        img = cv2.imread(os.path.expanduser(args.from_image))
        if img is None:
            log(f'{args.from_image} 를 읽을 수 없음')
            return 1
    else:
        why = check_device(args.device, args.expect_name)
        if why:
            log(why)
            return 1
        img = grab_median(args.device)
    if os.path.exists(ref) and not args.force:
        log(f'{ref} 가 이미 있음(바꾸려면 --force)')
        return 1
    os.makedirs(os.path.dirname(ref), exist_ok=True)
    cv2.imwrite(ref, img)
    log(f'기준 화면 저장 {ref} {img.shape[1]}x{img.shape[0]}')
    if not os.path.exists(zones):
        src = packaged_zones()
        if src:
            shutil.copyfile(src, zones)
            log(f'구역 초안 복사 {src} -> {zones}')
    return cmd_draw(args)


def cmd_draw(args) -> int:
    """구역을 기준 화면(또는 --image)에 그려 저장한다."""
    ref, zones = _paths(args)
    img = cv2.imread(os.path.expanduser(args.image or ref))
    if img is None:
        log(f'{args.image or ref} 를 읽을 수 없음')
        return 1
    size, tables = load_zones(zones)
    out = args.out or os.path.join(os.path.dirname(ref), 'zones_check.png')
    cv2.imwrite(out, draw(img, tables, size))
    log(f'구역 그림 {out}')
    return 0


def cmd_check(args) -> int:
    """사진 한 장을 판정해 의자별 화소 수와 테이블별 사람 수를 낸다."""
    ref, zones = _paths(args)
    r, f = cv2.imread(ref), cv2.imread(os.path.expanduser(args.image))
    if r is None or f is None:
        log('기준 화면이나 사진을 읽을 수 없음')
        return 1
    size, tables = load_zones(zones)
    p = params_from(args)
    masks = chair_masks(r.shape, tables, size)
    ch = changed_mask(r, f, p.diff_thr)
    counts = measure(ch, masks)
    res = judge(counts, masks, tables, p)
    print(json.dumps({'tables': res, 'scene': round(scene_change(ch, masks),
                                                    4),
                      'chairs': {f'{t}{c}': n for (t, c), n in
                                 counts.items()}}, ensure_ascii=False))
    if args.out:
        cv2.imwrite(args.out, draw(f, tables, size, res, counts, ch))
    return 0


def cmd_run(args) -> int:
    """카메라를 읽어 판정하고 1초마다 보낸다(끝없이, --duration 이면 그만큼)."""
    ref_path, zones_path = _paths(args)
    p = params_from(args)
    ref = cv2.imread(ref_path) if os.path.isfile(ref_path) else None
    if ref is None or not os.path.isfile(zones_path):
        log(f'기준 화면({ref_path}) 또는 구역 파일({zones_path}) 없음: '
            '보내지 않음. ros2 run frybot_ai occupancy_cam ref 로 준비')
        return wait_forever(args)
    size, tables = load_zones(zones_path)
    why = check_device(args.device, args.expect_name)
    if why:
        log(f'{why}: 보내지 않음')
        return wait_forever(args)
    judge_ = Judge(ref, tables, size, p)
    sender = Sender(args.central_url)
    grab = Grabber(args.device)
    grab.start()
    csv = open(args.log_csv, 'w', encoding='utf-8') if args.log_csv \
        else None
    if csv:
        csv.write('t,scene,' + ','.join(
            f'raw{t.table_id},state{t.table_id}' for t in tables
            if t.judge) + ',' + ','.join(
            f'px{t}{c}' for t, c in judge_.masks) + '\n')
    disp = None
    if args.show:
        disp = Display(args.show_geometry, args.show_title, tables, size)
        disp.start()
    log(f'시작: {args.device} ({device_name(args.device)}) -> '
        f'{args.central_url}, 판정 {[t.table_id for t in tables if t.judge]}'
        f', 보내지 않는 테이블 {[t.table_id for t in tables if not t.judge]}')
    t0 = time.monotonic()
    next_send, state, warned = t0, {}, ''
    period = 1.0 / max(0.5, args.rate)
    try:
        now = t0
        while args.duration <= 0 or time.monotonic() - t0 < args.duration:
            time.sleep(max(0.0, period - (time.monotonic() - now)))
            now = time.monotonic()
            frame, stamp = grab.latest()
            res, why = frame_state(judge_, frame, stamp, now)
            if res is None:
                if why != warned:
                    log(f'{why}: 보내지 않음')
                    warned = why
                state = {}
            else:
                if warned:
                    log('판정 다시 시작')
                warned = ''
                for tid, v in res.items():
                    if state.get(tid) != v and v is not None:
                        log(f'T{tid} {state.get(tid)} -> {v}')
                state = res
            if disp is not None and disp.ok and frame is not None:
                disp.show(frame, state, judge_.last_raw,
                          'NOT SENDING: ' + ascii_reason(why) if why
                          else '')
            if csv:
                write_row(csv, now - t0, judge_, state, tables)
            if now >= next_send:
                next_send = now + 1.0
                for t, v in to_send(tables, state):
                    if not args.dry_run:
                        sender.post(t, v)
    except KeyboardInterrupt:
        pass
    finally:
        grab.stop = True
        grab.join(timeout=3.0)      # 읽는 중인 카메라를 닫은 뒤 끝냄
        if disp is not None:
            disp.stop = True
            disp.join(timeout=2.0)
        if csv:
            csv.close()
        flips = {tid: h.flips for tid, h in judge_.hyst.items()}
        log(f'끝: 바뀐 횟수 {flips}, 보내기 실패 {sender.fail}')
    return 0


def frame_state(judge_: Judge, frame: np.ndarray | None, stamp: float,
                now: float) -> tuple[dict | None, str]:
    """최신 프레임 하나로 판정하고, 판정하지 못하면 이유를 돌려준다.

    Args:
        judge_: 판정기.
        frame: 최신 프레임(없으면 None).
        stamp: 그 프레임을 받은 시각(monotonic).
        now: 지금 시각(monotonic).

    Returns:
        (테이블별 확정 사람 수 또는 None, 판정하지 못한 이유 또는 '').
        못 했으면 히스테리시스를 처음으로 돌린다(다시 확정될 때까지 안 보냄).
    """
    why = ''
    if frame is None or now - stamp > judge_.p.stale_sec:
        why = '프레임 없음·끊김'
    elif frame.shape != judge_.ref.shape:
        why = (f'프레임 크기 {frame.shape} 가 기준 화면 {judge_.ref.shape} '
               '와 다름(기준 화면을 다시 찍음)')
    if why:
        for h in judge_.hyst.values():
            h.reset()
        return None, why
    res = judge_.step(frame, now)
    if res is None:
        return None, (f'구역 밖 화면이 {judge_.last_scene:.0%} 바뀜'
                      '(카메라 이동·손 들어옴?)')
    return res, ''


def ascii_reason(why: str) -> str:
    """표시 창용 영문 이유(OpenCV 글꼴은 한글을 못 그림)."""
    if '끊김' in why:
        return 'no frame'
    if '크기' in why:
        return 'frame size != reference'
    if '구역 밖' in why:
        return 'scene changed outside zones'
    return 'unknown'


def to_send(tables: list[Table], state: dict) -> list[tuple[Table, int]]:
    """보낼 (테이블, 사람 수) 목록. judge: false·아직 모르는 테이블은 뺌."""
    return [(t, state[t.table_id]) for t in tables
            if t.judge and state.get(t.table_id) is not None]


def write_row(csv, t: float, judge_: Judge, state: dict,
              tables: list[Table]) -> None:
    """--log-csv 에 한 줄을 쓴다.

    열: 시각, 구역 밖 변화, 테이블별 한 프레임 값·확정 값, 의자별 바뀐 화소 수.
    """
    cells = [f'{t:.2f}', f'{judge_.last_scene:.4f}']
    for tb in tables:
        if tb.judge:
            v = state.get(tb.table_id)
            cells += [str(judge_.last_raw.get(tb.table_id, '')),
                      '' if v is None else str(v)]
    cells += [str(judge_.last_counts.get(k, '')) for k in judge_.masks]
    csv.write(','.join(cells) + '\n')


def wait_forever(args) -> int:
    """보낼 수 없는 상태로 런치에서 떴을 때 끝나지 않고 기다린다.

    런치가 노드 종료를 오류로 보지 않게, --duration 이 없으면 Ctrl+C 까지
    잔다(값은 보내지 않음).
    """
    if args.duration > 0:
        return 1
    try:
        while True:
            time.sleep(3600)
    except KeyboardInterrupt:
        return 1


def params_from(args) -> Params:
    """명령줄 인자에서 판정 값을 만든다."""
    return Params(diff_thr=args.diff_thr, min_px=args.min_px,
                  min_frac=args.min_frac, on_sec=args.on_sec,
                  off_sec=args.off_sec, ref_alpha=args.ref_alpha,
                  scene_frac=args.scene_frac, stale_sec=args.stale_sec)


def main(argv: list[str] | None = None) -> int:
    """명령줄 진입점(ref | draw | check | run)."""
    d = Params()
    ap = argparse.ArgumentParser(prog='occupancy_cam')
    sub = ap.add_subparsers(dest='cmd', required=True)
    for name, fn in (('ref', cmd_ref), ('draw', cmd_draw),
                     ('check', cmd_check), ('run', cmd_run)):
        s = sub.add_parser(name)
        s.set_defaults(fn=fn)
        s.add_argument('--device', default=DEFAULT_DEVICE)
        s.add_argument('--expect-name', default=EXPECT_NAME)
        s.add_argument('--store-dir', default=STORE_DIR)
        s.add_argument('--ref', default='', help='기준 화면(기본 '
                       '<store-dir>/reference.png)')
        s.add_argument('--zones', default='', help='구역 파일(기본 '
                       '<store-dir>/zones.yaml)')
        s.add_argument('--image', default='')
        s.add_argument('--out', default='')
        s.add_argument('--from-image', default='')
        s.add_argument('--force', action='store_true')
        s.add_argument('--central-url',
                       default='http://127.0.0.1:8100/ai/result')
        s.add_argument('--rate', type=float, default=5.0,
                       help='판정 횟수(Hz)')
        s.add_argument('--duration', type=float, default=0.0)
        s.add_argument('--log-csv', default='')
        s.add_argument('--dry-run', action='store_true',
                       help='판정만 하고 보내지 않음')
        # [수정 2026-12-05] 작업 지시 33 추가: OpenCV 표시 창(기본 끔)
        s.add_argument('--show', action='store_true',
                       help='판정 화면을 창으로 띄움(화면 없으면 건너뜀)')
        s.add_argument('--show-geometry', default='960x540+0+0',
                       help="창 크기·위치 'WxH+X+Y'")
        s.add_argument('--show-title', default='occupancy_cam')
        for k in ('diff_thr', 'min_px', 'min_frac', 'on_sec', 'off_sec',
                  'ref_alpha', 'scene_frac', 'stale_sec'):
            v = getattr(d, k)
            s.add_argument('--' + k.replace('_', '-'), type=type(v),
                           default=v)
    a, _ = ap.parse_known_args(argv)       # 런치의 --ros-args 는 무시
    return a.fn(a)


if __name__ == '__main__':
    raise SystemExit(main())
