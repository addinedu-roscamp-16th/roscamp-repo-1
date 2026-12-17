#!/usr/bin/env python3
"""마커 도킹 - 조리대 + 충전대 (Pinky 에서 실행). 원래 aruco_dock.py 는 고치지 않고 불러다 쓴다.

  ROBOT_ID=pinky2 python3 ~/pinky_reverse/aruco_dock_counter.py

[수정 2026-12-16] 작업 지시 64: ROBOT_ID 를 주면 scan·odom·cmd_vel·
us_sensor/range·dock 토픽이 모두 그 로봇 것으로 이어진다(직접 준 -r 이 우선).
주지 않으면 전역 토픽이라 다른 로봇의 명령에도 움직인다(경고를 냄).

같은 폴더(~/pinky_reverse)에 원래 aruco_dock.py 가 있어야 한다. 명령·상태는 원래와 같다.
  /<로봇>/dock/cmd  "dock 29" (조리대), "dock 1" (충전대), "undock", "stop"      /<로봇>/dock/state  DONE ... / FAIL ...

마커: AprilTag 36h11, 25 mm.  조리대 마커 번호 29 (바꾸려면 COUNTER_ID=번호 python3 ...)

번호가 조리대 번호이면 (조리대 모드)
  1) 마커 인식·정렬·들어가기는 원래와 같다. 앞면이 벽에서 COUNTER_STOP_CM(14 cm) 되는 곳에서 선다.
  0) 시작 조건: LiDAR 로 잰 앞면-벽 거리를 본다 (벽을 대략 정면으로 보고 있어야 함).
     COUNTER_MIN_START_CM(16.5) 보다 가까우면 FAIL, COUNTER_MAX_START_CM(25.5) 이내면 바로 시작,
     25.5 ~ COUNTER_FAR_CM(40) 이면 회전 없이 곧게 앞으로 COUNTER_ENTRY_CM(22)까지 들어간 뒤 시작, 40 보다 멀면 FAIL.
     시작했는데 마커가 안 보이면 (벽에서 바퀴 중심 30 cm 이내라서 안전하므로) 제자리로 좌우 COUNTER_SWEEP_DEG(60)도 훑는다.
     그래도 없으면 FAIL. COUNTER_ENTRY=0 이면 들어가기·훑기 없이 범위(16.5~25.5) 밖은 FAIL (거리만 읽고 싶으면 COUNTER_ENTRY=0 COUNTER_MAX_START_CM=1).
     앞 벽 거리는 LiDAR 로만 잰다 (초음파 값은 쓰지 않음). 좁은 물체를 벽으로 착각하지 않도록 넓은 범위로 맞춘 벽 거리와 3 cm 넘게 다르면 FAIL.
     회전까지 끝난 도킹 자리에서 dock 이 또 오면 움직이지 않고 FAIL (먼저 undock).
     번호 없이 'dock' 이면 보이는 마커 번호로 모드를 정한다 (조리대 번호 -> 조리대 모드, 다른 번호 -> 충전대 원래 동작,
     안 보임 -> 1초 기다린 뒤 FAIL, 훑지 않음).
  2) 선 뒤 벽 각도 보정(SETTLE)이 끝나면 제자리에서 180도 돈다 (FLIP). 트레이가 벽을 향한다. 후진은 없다.
     돌기 전에 앞면-벽이 COUNTER_MIN_FLIP_GAP_CM(12 cm)보다 가까우면 돌지 않고 FAIL (앞 모서리가 벽에 닿는다).
  3) 출차(undock)는 후진이 아니라 앞으로 COUNTER_EXIT_CM(10 cm) 간다. (너무 나가면 다음 회전 때 트레이가 정면 테이블에 닿는다: 바퀴 중심이 벽에서 30 cm 이내여야 함) (돈 뒤에는 트레이가 벽 쪽이라 후진하면 박힌다)
     회전까지 끝난 도킹 뒤에만 출차한다. 회전이 끝나지 않았거나 이미 출차했으면 FAIL 하고 움직이지 않는다 (손으로 옮길 것).
그 밖의 번호(충전대)는 원래 값 그대로다 (앞면 3 cm 정지, 회전 없음, 후진 출차).

공통: LiDAR 로 '앞 벽'을 찾을 때 로봇 바로 앞(좌우 5.5 cm) 점만 쓴다 (aruco_dock_wall.py 와 같은 방식).
회전 안전장치: 회전 중 몸이 3 cm 넘게 밀리면, 시간이 초과되면, /odom 이 끊기면 멈추고 FAIL.
카메라: CAMERA_HUB=1 이면 따로 띄운 camera_hub.py 의 화면을 공유 메모리로
  받는다(2026-12-16, 손님 추적과 함께 쓸 때 권장. shared_frames.py 필요).
  허브가 없거나 화면이 1초 넘게 오래되면 움직이기 전에 FAIL, 마커를 보며
  가던 중이면 바로 멈추고 FAIL.
  CAMERA_STREAM=1 (예전 방식) 이면 이 프로세스가 카메라를 항상 쥐고 같은 영상을 8554 포트로 손님 추적에 송출한다 (camera_hub.py, 팀 camera_streamer 는 띄우지 말 것).
  기본 0 = 예전 동작. 자세한 환경변수는 camera_hub.py 머리말.
시험용: COUNTER_FLIP=0 python3 ... 이면 회전 없이 앞면 14 cm 정지까지만 하고 출차는 원래대로(후진).
검증: 도킹·회전·출차 기본 동작은 실물 시험을 했다. 시작 범위·번호 없는 dock·돌기 전 거리 확인·출차 거부는 가짜 로봇 모형 시험만 했고 실물은 아직.
"""
import math
import os
import re
import sys
import time
import types

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import aruco_dock   # noqa: E402  (원래 파일)

CORRIDOR = 0.055
MAX_WALL_DEG = 30.0
COUNTER_ID = int(os.environ.get('COUNTER_ID', '29'))
COUNTER_STOP = float(os.environ.get('COUNTER_STOP_CM', '14')) / 100.0   # 앞면-벽 [m]
COUNTER_EXIT = float(os.environ.get('COUNTER_EXIT_CM', '10')) / 100.0   # 출차 때 앞으로 갈 거리 [m]
COUNTER_FLIP = os.environ.get('COUNTER_FLIP', '1') != '0'   # 0 이면 회전 없이 정지만 (시험용)
# 조리대 시작 조건: 마커가 이보다 멀면 도킹을 시작하지 않는다 (통로 안에서 돌면 트레이가 테이블에 닿는다).
# 근거: 벽~테이블 48 cm - 회전 반경 14.6 cm - 여유 = 바퀴 중심 약 30 cm. 마커 거리 27 cm 이면 여유 약 2.9 cm (계산, 실물 미확인)
# 시작 조건은 LiDAR 로 잰 '앞면-벽' 거리다 (마커 직선 거리가 아님: 마커가 옆에 있으면 직선 거리가 커진다)
COUNTER_MAX_START = float(os.environ.get('COUNTER_MAX_START_CM', '25.5')) / 100.0   # 이 안이면 바로 시작 (바퀴 중심 벽에서 약 30 cm 이내)
COUNTER_MIN_START = float(os.environ.get('COUNTER_MIN_START_CM', '16.5')) / 100.0  # 너무 가까우면 앞 모서리가 위험
COUNTER_ENTRY = os.environ.get('COUNTER_ENTRY', '1') != '0'                    # 0 이면 들어가기·훑기 없이 예전처럼 범위 밖은 거절
COUNTER_ENTRY_GAP = float(os.environ.get('COUNTER_ENTRY_CM', '22')) / 100.0     # 들어가서 멈출 앞면-벽 [m]
COUNTER_FAR = float(os.environ.get('COUNTER_FAR_CM', '40')) / 100.0             # 이보다 멀면 조리대 앞이 아니라고 보고 거절
IDLE_SAVE = os.environ.get('IDLE_SAVE', '1') != '0'                                # 0 이면 대기 중에도 마커 인식 (예전 동작)
COUNTER_CREEP_V = 0.05                                                         # 들어가는 속도 [m/s]
COUNTER_SWEEP_DEG = float(os.environ.get('COUNTER_SWEEP_DEG', '60'))            # 마커를 찾으려고 좌우로 도는 각도
# [수정 2026-12-17] 작업 지시 72: 0.5 m 였음. 대기 줄이 생기면 로봇이
# 도킹 자리에서 35 cm 인 A1, 28 cm 인 N1 만 갔다가 다시 와서 거절됐음
COUNTER_REDOCK = float(os.environ.get('COUNTER_REDOCK_CM', '20')) / 100.0
COUNTER_MIN_FLIP_GAP = float(os.environ.get('COUNTER_MIN_FLIP_GAP_CM', '12')) / 100.0   # 돌기 전 앞면-벽 최소 [m]
NOMARKER_GRACE = 1.0    # 시작 직후 마커가 아직 안 잡혔을 때 기다리는 시간 [s]
FLIP_DEG = 180.0
FLIP_W_MAX = 0.4        # [rad/s] (회전 시험 때와 같은 값)
FLIP_W_MIN = 0.15
FLIP_TOL_DEG = 1.0
FLIP_LAG = 0.15         # 정지 명령이 늦게 먹는 시간 [s] (회전 시험 때와 같은 값)
FLIP_MAX_DRIFT = 0.03   # 회전 중 허용 밀림 [m]
FLIP_TIMEOUT = 25.0
HOME_STOP = float(os.environ.get('HOME_STOP_CM', '4.5')) / 100.0   # 충전대(H1~H3) 주차 정지 거리 [m]
COUNTER_SET = dict(stop_dist=COUNTER_STOP)
CAMERA_STREAM = os.environ.get('CAMERA_STREAM', '0') == '1'   # 1 이면 카메라 허브(항상 켬 + 8554 송출). 0 이면 예전 동작
HUB = {'hub': None}                                           # main() 이 허브를 만들면 여기에 둔다
# [수정 2026-12-16] 작업 지시 64: 따로 띄운 camera_hub.py 의 화면을 받음
CAMERA_HUB = os.environ.get('CAMERA_HUB', '0') == '1'
FRAME_MAX_AGE = 0.5    # 이보다 오래된 화면으로는 마커를 찾지 않음 [s]
CAMERA_LOST_SEC = 1.0  # 이보다 오래되면 카메라가 죽은 것으로 봄 [s]
RESTING = ('IDLE', 'DONE', 'UNDOCKED', 'FAIL')
# 마커를 보며 가는 상태. FINAL 부터는 원래도 LiDAR 만으로 이어 갈 수 있음
NEED_CAMERA = ('SEARCH', 'MEASURE', 'TURN', 'SHIFT', 'APPROACH')
# 로봇별로 나누는 토픽(aruco_dock.py 가 쓰는 전역 이름)
TOPICS = ('/scan', '/odom', '/cmd_vel', '/dock/cmd', '/dock/state',
          '/us_sensor/range')


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# [수정 2026-12-17] 작업 지시 72: 신규(두 곳의 같은 계산을 모음)
def left_dock(odom: tuple | None, dock: tuple | None) -> bool:
    """회전까지 끝낸 자리에서 COUNTER_REDOCK 넘게 벗어났는지.

    Args:
        odom: 지금 자세 (x, y, yaw). 없으면 None.
        dock: 회전을 끝낸 자리 (x, y, ...). 없으면 None.
    """
    return bool(odom and dock) and math.hypot(
        odom[0] - dock[0], odom[1] - dock[1]) > COUNTER_REDOCK


def make_flip(node, orig_finish, now_fn):
    """조리대 FLIP 상태. 반환: (start(detail), tick()). ROS 와 무관한 논리라 모형으로 시험할 수 있다."""
    f = {'on': False}

    def start(detail):
        x, y, yaw = node.odom
        f.update(on=True, detail=detail, acc=0.0, last=yaw, xy=(x, y), t0=now_fn(),
                 phase='turn', settle_until=0.0)
        node.set_state('FLIP', 'FLIP 180도 회전')

    def fail(why):
        f['on'] = False
        node.drive(0.0, 0.0)
        orig_finish('FAIL', why)

    def tick():
        if not f['on']:
            return
        if node.state != 'FLIP':           # 사용자 정지 등으로 다른 상태가 됨
            f['on'] = False
            return
        if node.odom is None:
            return fail('회전 중 /odom 끊김')
        now = now_fn()
        x, y, yaw = node.odom
        f['acc'] += wrap(yaw - f['last'])
        f['last'] = yaw
        if f['phase'] == 'turn':
            if now - f['t0'] > FLIP_TIMEOUT:
                return fail(f'회전 시간 초과 (돈 양 {math.degrees(f["acc"]):.0f}도)')
            if math.hypot(x - f['xy'][0], y - f['xy'][1]) > FLIP_MAX_DRIFT:
                return fail('회전 중 몸이 밀림 (제자리 회전이 아님)')
            remaining = math.radians(FLIP_DEG) - f['acc']
            if remaining <= math.radians(FLIP_TOL_DEG) + abs(node.cmd_w) * FLIP_LAG:
                node.drive(0.0, 0.0)
                f.update(phase='settle', settle_until=now + 1.0)
                return
            w = min(max(1.2 * remaining, FLIP_W_MIN), FLIP_W_MAX)
            return node.drive(0.0, w, in_place=True)
        node.drive(0.0, 0.0)                # 1초 멈춘 뒤 끝
        if now >= f['settle_until']:
            f['on'] = False
            orig_finish('DONE', f'{f["detail"]} flip={math.degrees(f["acc"]):.1f}')

    return start, tick


def install(mod):
    """aruco_dock 모듈의 build_node 를 조리대 기능이 더해진 것으로 바꾼다. (시험용으로 분리)"""
    orig_fit, orig_build = mod.fit_wall, mod.build_node

    def fit_wall_ahead(points, center, half_width=0.35, max_range=1.2):
        if points is None:
            return None
        pts = points[(points[:, 0] > 0) & (np.abs(points[:, 1]) < CORRIDOR)]
        w = orig_fit(pts, center, half_width, max_range)
        if w is not None and abs(np.degrees(w[0])) > MAX_WALL_DEG:
            return None
        return w

    def build_node():
        import time
        node = orig_build()
        if abs(node.stop_dist - 0.03) < 1e-9:      # 원본 기본값 그대로일 때만(-p 로 직접 준 값은 존중)
            node.stop_dist = HOME_STOP                 # 충전대 주차 정지 거리 (12-16 실물 시험: 3 cm 는 벽에 닿음)
        normal = {k: getattr(node, k) for k in COUNTER_SET}
        mode = {'counter': False, 'flipped': False, 'undocking': False}

        def sync():
            """지금 번호(node.target)로 조리대 모드를 바로 정한다 (타이머에 맡기지 않는다)."""
            counter = node.target == COUNTER_ID
            if counter != mode['counter']:
                mode['counter'] = counter
                for k, v in (COUNTER_SET if counter else normal).items():
                    setattr(node, k, v)
                node.get_logger().info(
                    f'{node.target}번: 조리대 모드 (앞면 {COUNTER_STOP * 100:.0f} cm 정지 후 180도 회전)' if counter
                    else '충전대 주차 설정 (원래 값)')

        orig_finish, orig_undock, orig_search = node.finish, node.do_undock, node.do_search

        def flip_finish(state, detail=''):
            if state == 'DONE':
                mode['flipped'] = True          # 회전까지 끝난 도킹
                mode['flip_pose'] = tuple(node.odom[:2]) if node.odom else None
            return orig_finish(state, detail)

        flip_start, flip_tick = make_flip(node, flip_finish, time.monotonic)

        def front_gap_now():
            # LiDAR 로만 잰다 (초음파 값은 비스듬한 벽에서도 나올 수 있어 시작 판단에는 쓰지 않는다)
            w = node.wall(0.0)
            if w is None:
                return None
            return w[1] - node.front_offset

        def wall_is_wide(narrow_gap):
            """좁은 물체를 벽으로 착각했는지: 넓은 범위 벽이 없거나 3 cm 넘게 다르면 False."""
            if node.points is None:
                return False
            wide = orig_fit(node.points, 0.0)
            if wide is None:                    # 넓은 범위로는 벽이 안 맞음 = 좁은 물체일 수 있어 시작하지 않는다
                return False
            return abs((wide[1] - node.front_offset) - narrow_gap) <= 0.03

        def finish(state, detail=''):
            sync()
            mode['undocking'] = False           # 출차 중 stop 등으로 끝나면 이어서 다시 나가지 않는다
            # 조리대: 벽 각도 보정이 끝난 DONE 이면 바로 끝내지 않고 180도 돈 뒤 끝낸다
            if mode['counter'] and COUNTER_FLIP and state == 'DONE' and node.state == 'SETTLE':
                node.drive(0.0, 0.0)
                gap = front_gap_now()
                if gap is None:
                    return orig_finish('FAIL', '돌기 전 앞면-벽 거리를 알 수 없어 돌지 않음')
                if gap < COUNTER_MIN_FLIP_GAP:
                    return orig_finish('FAIL', f'앞면-벽 {gap * 100:.1f} cm < {COUNTER_MIN_FLIP_GAP * 100:.0f} cm: '
                                               '돌면 뒤쪽 트레이 모서리가 벽에 닿아 돌지 않음')
                return flip_start(detail)
            return orig_finish(state, detail)

        def do_undock(moved):
            sync()
            if not (mode['counter'] and COUNTER_FLIP):   # 회전을 안 했으면 원래대로 후진 출차
                return orig_undock(moved)
            if not (mode['flipped'] or mode['undocking']):
                node.drive(0.0, 0.0)
                return orig_finish('FAIL', '조리대 도킹(회전)이 끝난 상태가 아니라 출차하지 않음: 손으로 옮기세요')
            # 돈 뒤에는 트레이가 벽 쪽이므로 후진하지 않고 앞으로 나온다
            mode['undocking'] = True            # 출차를 시작하면 허용 표시를 바로 지운다 (중간에 멈추면 재출차 거부)
            mode['flipped'] = False
            if moved >= COUNTER_EXIT:
                node.travelled = None
                mode['undocking'] = False
                return orig_finish('UNDOCKED', f'(조리대: 앞으로 {moved * 100:.0f} cm)')
            if node.front_blocked():
                node.travelled = None
                mode['undocking'] = False
                return orig_finish('UNDOCKED', '(앞에 물체가 있어 중간에 멈춤)')
            node.drive(node.v_approach, 1.5 * wrap(node.start_pose[2] - node.odom[2]))

        st = {'t': None, 'phase': 'measure', 'yaw0': 0.0, 'until': 0.0, 'swept': False}

        def fail(why):
            node.drive(0.0, 0.0)
            return orig_finish('FAIL', why)

        def do_search():
            now = time.monotonic()
            waited = now - node.t_start
            if node.t_start != st['t']:         # 새 dock 명령이 옴
                st.update(t=node.t_start, phase='measure', until=0.0, swept=False)
                fp = mode.get('flip_pose')
                # 도킹 자리에서 COUNTER_REDOCK 넘게 옮겨졌으면(팀 출차·
                # 사람이 옮김) 새 도킹 허용
                if mode['flipped'] and left_dock(node.odom, fp):
                    mode['flipped'] = False
                if mode['flipped']:
                    # 회전까지 끝난 도킹 자리에서 또 dock: 앞이 벽이 아니라 테이블일 수 있어 움직이지 않는다.
                    # 마지막 번호는 조리대로 되돌려, 이어서 오는 undock 이 후진 출차로 가지 않게 한다.
                    node.target = COUNTER_ID
                    sync()
                    return fail('이미 조리대에 도킹함(회전까지 끝남): 먼저 undock')
                mode['undocking'] = False
            if node.target is None:
                # 번호 없는 dock: 보이는 마커 번호로 모드를 정한다. 안 보이면 훑지 않고 실패.
                node.sweep = []
                m = node.get_marker(0.3)
                if m is None:
                    node.drive(0.0, 0.0)
                    if waited < NOMARKER_GRACE:
                        return
                    return orig_finish('FAIL', '번호 없는 dock: 마커가 안 보임 (제자리로 훑지 않음)')
                node.target = m[4]
            sync()
            if not mode['counter']:
                return orig_search()
            if not COUNTER_ENTRY:
                node.sweep = []
            if st['phase'] == 'measure':
                gap = front_gap_now()
                if gap is None:
                    node.drive(0.0, 0.0)
                    if waited < NOMARKER_GRACE:
                        return
                    return orig_finish('FAIL', '앞 벽을 못 찾음 (벽을 정면으로 보고 있어야 함)')
                lim = f'허용 {COUNTER_MIN_START * 100:.1f}~{COUNTER_MAX_START * 100:.1f} cm'
                if gap < COUNTER_MIN_START:
                    return fail(f'벽이 가깝다: 앞면-벽 {gap * 100:.1f} cm ({lim}). 조금 물러난 뒤 시작')
                if gap > COUNTER_FAR or (gap > COUNTER_MAX_START and not COUNTER_ENTRY):
                    return fail(f'벽이 멀다: 앞면-벽 {gap * 100:.1f} cm ({lim}). 조리대 앞으로 더 들어온 뒤 시작')
                if not wall_is_wide(gap):
                    return fail(f'앞 {gap * 100:.1f} cm 에 좁은 물체가 있는 듯함(벽이 아님): 시작하지 않음')
                if gap > COUNTER_MAX_START:
                    st.update(phase='creep', yaw0=node.odom[2])
                    node.get_logger().info(f'앞면-벽 {gap * 100:.1f} cm: 앞으로 {COUNTER_ENTRY_GAP * 100:.0f} cm 까지 들어감')
                else:
                    st.update(phase='search', until=now + 0.8)   # 마커 인식이 켜질 때까지 잠깐 기다림
            if st['phase'] == 'creep':
                w = node.wall(0.0)
                if w is None:
                    return fail('들어가는 중 앞 벽을 놓침')
                main = w[1] - node.front_offset - max(node.cmd_v, 0.0) * node.lidar_lag
                if node.front_blocked():
                    return fail('들어가는 중 앞에 물체가 있음')
                if main <= COUNTER_ENTRY_GAP:
                    node.drive(0.0, 0.0)
                    st.update(phase='search', until=now + 0.8)   # 완전히 멈출 때까지 + 마커 인식 확인
                    return
                return node.drive(COUNTER_CREEP_V, 1.5 * wrap(st['yaw0'] - node.odom[2]))
            if now < st['until']:
                return node.drive(0.0, 0.0)
            # 마커 찾기: 안 보이면 (벽에서 30 cm 이내) 제자리로 좌우를 훑는다
            if COUNTER_ENTRY and not st['swept']:      # 명령 때 정해진 ±35도 훑기는 쓰지 않고, 들어간 뒤 자리에서 다시 정한다
                y = node.odom[2]
                d = math.radians(COUNTER_SWEEP_DEG)
                node.sweep = [wrap(y + d), wrap(y - d), wrap(y)]
                st['swept'] = True
            return orig_search()

        # 대기 중 CPU 절약: 도킹·출차 중이 아닐 때는 마커 인식을 하지 않는다 (팀 프로그램과 같이 돌 때 로봇이 느려지던 문제).
        class IdleDetector:
            def __init__(self, det):
                self.det = det

            def detectMarkers(self, gray):
                if node.state in ('IDLE', 'DONE', 'UNDOCKED', 'FAIL'):
                    time.sleep(0.25)
                    return [], None, []
                return self.det.detectMarkers(gray)

            def __getattr__(self, name):
                return getattr(self.det, name)

        if IDLE_SAVE and getattr(node, 'detector', None) is not None:
            node.detector = IdleDetector(node.detector)

        node.finish = finish
        node.do_search = do_search
        node.do_undock = do_undock
        node.create_timer(0.05, flip_tick)

        def flip_watch():
            # 도킹 자리에서 COUNTER_REDOCK(20 cm) 넘게 벗어난 적이 있으면
            # 다음 dock 을 허용한다. dock 명령 때 한 번만 재면 13 cm 앞인
            # D1_IN 에 다시 온 로봇이 거절된다.
            fp = mode.get('flip_pose')
            if mode['flipped'] and left_dock(node.odom, fp):
                mode['flipped'] = False
                node.get_logger().info(
                    f'도킹 자리에서 {COUNTER_REDOCK * 100:.0f} cm 넘게 '
                    '벗어남: 새 도킹 허용')
        node.create_timer(0.2, flip_watch)

        def hub_watch():
            # 카메라 허브를 쓰는 중이면: 카메라가 죽으면 cam_ok 를 내려 dock 이 움직이기 전에 FAIL 하게 하고,
            # 도킹·출차 중에는 송출 fps 를 낮춘다 (CAMERA_STREAM_FPS_DOCKING, 기본은 같은 값)
            hub = HUB['hub']
            if hub is None:
                return
            node.cam_ok = hub.frame_age() < 1.0
            hub.set_docking(node.state not in ('IDLE', 'DONE', 'UNDOCKED', 'FAIL'))
        # [수정 2026-12-16] 작업 지시 64: 따로 띄운 허브를 쓰는 중
        if isinstance(HUB['hub'], SharedCamera):
            watch_shared_camera(node, HUB['hub'])
        elif HUB['hub'] is not None:
            node.create_timer(0.5, hub_watch)
        warn_global_topics(node)
        return node

    mod.fit_wall = fit_wall_ahead
    mod.build_node = build_node


# [수정 2026-12-16] 작업 지시 64: 아래 넷은 신규
class SharedCamera:
    """따로 띄운 camera_hub.py 의 화면. 허브가 없어도 만들 수 있다."""

    def __init__(self):
        """공유 메모리를 읽을 준비만 한다."""
        import shared_frames
        # 화면은 카메라 스레드가, 나이·도킹 표시는 ROS 스레드가 씀.
        # 허브가 다시 떠 바꿔 연결할 때 서로 섞이지 않게 따로 둠
        self.reader = shared_frames.FrameReader()
        self.status = shared_frames.FrameReader()
        self.active = lambda: False  # 지금 화면이 필요한지

    def frame_age(self) -> float:
        """최신 화면이 몇 초 전 것인지(없으면 무한대)."""
        return self.status.age()

    def stop(self) -> None:
        """허브에 도킹이 끝났음을 알린다(카메라는 허브 것)."""
        self.status.set_docking(False)

    def proxy_class(self) -> type:
        """aruco_dock.camera_loop 이 pinkylib.Camera 대신 쓸 클래스."""
        shared = self

        class ProxyCamera:
            """pinkylib.Camera 와 같은 start·get_frame·close."""

            def start(self, width=None, height=None):
                """허브가 이미 열어 둠. 여기서 실패하면 다시 이어지지 않음."""

            def get_frame(self):
                """새 화면. 쉬는 중이거나 1초 안에 안 오면 RuntimeError."""
                if not shared.active():
                    time.sleep(0.1)
                    raise RuntimeError('대기 중: 화면을 읽지 않음')
                end = time.monotonic() + CAMERA_LOST_SEC
                while time.monotonic() < end:
                    frame = shared.reader.read(FRAME_MAX_AGE)
                    if frame is not None:
                        return frame
                    time.sleep(0.01)
                raise RuntimeError('카메라 허브의 새 화면이 없음')

            def close(self):
                """카메라는 허브가 닫는다."""

        return ProxyCamera


def watch_shared_camera(node, shared: SharedCamera) -> None:
    """허브 화면이 끊기면 도킹을 시작하지 않거나 멈추게 한다.

    Args:
        node: aruco_dock 노드(조리대 기능을 더한 것).
        shared: 허브 화면.
    """
    # cam_ok 를 물을 때마다 재서, dock 명령이 옛 판단으로 시작하지 않게 함.
    # 원본이 cam_ok = True 로 쓰는 것은 무시
    type(node).cam_ok = property(
        lambda _: shared.frame_age() < CAMERA_LOST_SEC, lambda _, value: None)
    shared.active = lambda: not IDLE_SAVE or node.state not in RESTING

    def watch():
        if node.state in NEED_CAMERA and not node.cam_ok:
            node.finish('FAIL', '카메라 허브 화면이 끊김')
        shared.status.set_docking(node.state not in RESTING)
    node.create_timer(0.1, watch)


def robot_remaps(robot_id: str) -> list[str]:
    """로봇 이름으로 토픽을 잇는 ROS 인자. 이름이 없으면 빈 목록.

    Args:
        robot_id: 예: pinky2.

    Raises:
        ValueError: 토픽 이름에 쓸 수 없는 로봇 이름.
    """
    if not robot_id:
        return []
    if not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*', robot_id):
        raise ValueError(f'ROBOT_ID 가 잘못됨: {robot_id!r} (예: pinky2)')
    args = ['--ros-args']
    for topic in TOPICS:
        args += ['-r', f'{topic}:=/{robot_id}{topic}']
    return args


def warn_global_topics(node) -> None:
    """로봇 이름 없는 전역 토픽을 쓰면 눈에 띄게 알린다."""
    names = [t for t in TOPICS if node.resolve_topic_name(t) == t]
    if names:
        node.get_logger().error(
            '!!! 전역 토픽을 씀: ' + ', '.join(names) + ' !!! 다른 로봇의 '
            '명령·센서가 섞일 수 있고, 관제의 도킹 명령(/<로봇>/dock/cmd)은 '
            '받지 못합니다. ROBOT_ID=pinky2 처럼 로봇 이름을 주세요')


def start_shared_camera() -> SharedCamera:
    """CAMERA_HUB=1: pinkylib 자리에 허브 화면을 읽는 대역을 넣는다."""
    shared = SharedCamera()
    # 카메라 라이브러리를 이 프로세스에 올리지 않게 모듈째 대신함
    # (aruco_dock 은 pinkylib 에서 Camera 만 씀)
    module = types.ModuleType('pinkylib')
    module.Camera = shared.proxy_class()
    sys.modules['pinkylib'] = module
    HUB['hub'] = shared
    return shared


def start_camera_hub():
    """CAMERA_STREAM=1 이면 허브를 켜고 pinkylib.Camera 를 대역으로 바꾼다 (aruco_dock.camera_loop 가 함수 안에서 불러 쓰므로 원본은 그대로)."""
    import camera_hub
    import pinkylib
    hub = camera_hub.CameraHub(camera_hub.real_camera_factory(), width=640, height=480)   # 원래 크기는 aruco_dock.py:188
    hub.start()
    pinkylib.Camera = hub.proxy_class()
    HUB['hub'] = hub
    return hub


def main():
    install(aruco_dock)
    # [수정 2026-12-16] 작업 지시 64: 로봇 이름 하나로 토픽을 이음. 이름
    # 바꾸기는 먼저 나온 것이 이기므로, 직접 준 -r 이 우선하게 맨 뒤에 붙임
    try:
        sys.argv += robot_remaps(os.environ.get('ROBOT_ID', '').strip())
    except ValueError as e:
        sys.exit(str(e))
    if CAMERA_HUB:
        start_shared_camera()
        note = ' (CAMERA_STREAM=1 은 무시)' if CAMERA_STREAM else ''
        print(f'[카메라] camera_hub.py 의 화면을 받아 씀{note}', flush=True)
    elif CAMERA_STREAM:
        start_camera_hub()
        print('[카메라] 허브 사용: 카메라를 항상 켜 두고 손님 추적으로 송출 (끄려면 CAMERA_STREAM=0)', flush=True)
    # 실물 마커 기본값 (뒤에 직접 준 --ros-args 값이 있으면 그 값이 우선)
    sys.argv[1:1] = ['--ros-args', '-p', 'dictionary:=APRILTAG_36h11', '-p', 'marker_size:=0.025', '--']
    print(f'[마커] AprilTag 36h11, 25 mm. 조리대 마커: {COUNTER_ID}번 (시작 앞면-벽 {COUNTER_MIN_START * 100:.1f}~{COUNTER_MAX_START * 100:.1f} cm, 멀면 {COUNTER_ENTRY_GAP * 100:.0f} cm 까지 들어가 마커를 찾음) '
          f'(앞면 {COUNTER_STOP * 100:.0f} cm 정지 -> 180도 회전, 출차는 앞으로 {COUNTER_EXIT * 100:.0f} cm). '
          '그 밖의 번호는 충전대(원래 동작).', flush=True)
    try:
        aruco_dock.main()
    finally:
        if HUB['hub'] is not None:
            HUB['hub'].stop()      # 예전 방식이면 카메라를 닫는다


if __name__ == '__main__':
    main()
