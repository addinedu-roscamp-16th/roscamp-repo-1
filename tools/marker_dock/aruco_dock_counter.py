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
[수정 2026-12-23] 작업 지시 98(T-157): 조리대 정밀도
  - 좌우 허용 COUNTER_ALIGN_CM(0.7 cm, 원본 2.5). 옆 이동 3번 뒤에도
    COUNTER_ALIGN_FAIL_CM(1.2) 넘게 벗어나 있으면 'FAIL 좌우를 맞추지 못함'.
  - 회전 마무리 COUNTER_TRIM(1): 남은 각 5도 안쪽은 멈춤 확인 -> 짧게
    돌기(TurnPI)로 0.3도(COUNTER_TRIM_TOL_DEG) 안에 붙이고, 뒤 벽을 4번 재서
    0.5도(COUNTER_REAR_TOL_DEG) 넘으면 최대 2번 더 돈다.
  - DONE 뒤에 flip=.. rear_gap=..(중심-뒤 벽 cm) rear_angle=..(도)
    drift=..(회전 중 밀린 cm). 뒤 벽이 안 잡히면 '?'.
  - 보충 1: 뒤 벽 각도가 COUNTER_REAR_MAX_DEG(4.0)를 넘거나 회전 전 앞 벽
    거리와 3 cm 넘게 다르면 돌지 않고 rear_skip=angle / rear_skip=gap 을
    붙여 DONE. 보정 합계도 180도 +- COUNTER_REAR_MAX_DEG 안.
  - 되돌리기: COUNTER_ALIGN_CM=2.5 COUNTER_ALIGN_FAIL_CM=0 COUNTER_TRIM=0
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
# [수정 2026-12-23] 작업 지시 98(T-157): 조리대만 좌우 허용 2.5 -> 0.7 cm.
# 원본 align_tol 2.5 cm 이하는 옆으로 옮기지 않고, 조리대는 들어가는 거리가
# 짧아 줄지 않았음(12-16 실물 offset -0.2 ~ -2.8 cm). 되돌리기: 2.5
COUNTER_ALIGN = float(os.environ.get('COUNTER_ALIGN_CM', '0.7')) / 100.0
# 옆 이동 3번(원본 한도) 뒤에도 이보다 벗어났으면 들어가지 않고 FAIL.
# 실제 기준은 max(이 값, align_tol). 0 이하면 확인하지 않음(예전 동작)
COUNTER_ALIGN_FAIL = float(
    os.environ.get('COUNTER_ALIGN_FAIL_CM', '1.2')) / 100.0
COUNTER_SET = dict(stop_dist=COUNTER_STOP, align_tol=COUNTER_ALIGN)
# [수정 2026-12-23] 작업 지시 98(T-157): 180도 회전 마무리. 0 이면 예전 회전
# (남은 각 1도 + 지연분에서 멈추고 끝, 회전 뒤 재측정 없음)
COUNTER_TRIM = os.environ.get('COUNTER_TRIM', '1') != '0'
TRIM_START_DEG = 5.0    # 남은 각이 이 안이면 마무리(짧게 돌기)로 넘어감
TRIM_KP = float(os.environ.get('COUNTER_TRIM_KP', '2.0'))   # [rad/s / rad]
TRIM_KI = float(os.environ.get('COUNTER_TRIM_KI', '1.5'))   # [rad/s / rad·s]
TRIM_TOL_DEG = float(os.environ.get('COUNTER_TRIM_TOL_DEG', '0.3'))
TRIM_HOLD = 0.3         # 오차 안에서 이만큼 머물면 마무리 끝 [s]
TRIM_TIMEOUT = 4.0      # 마무리 한 번의 최대 시간. 넘으면 다음 단계 [s]
TRIM_I_MAX = 0.20       # 적분 몫 상한 [rad/s]
TRIM_W_MAX = 0.30       # 짧게 돌기의 최대 세기 [rad/s]
TRIM_FLOOR0 = 0.08      # 처음 쓰는 최소 세기 [rad/s] (안 돌면 올림)
TRIM_FLOOR_STEP = 0.03  # 짧게 돌았는데 몸이 안 돌면 최소 세기를 이만큼 올림
TRIM_STILL_DEG = 0.02   # 한 주기(0.05초) yaw 변화가 이 이하면 멈춘 것으로 봄
TRIM_MOVED_DEG = 0.05   # 짧게 돌기 앞뒤 yaw 차이가 이 이하면 '안 돌았음'
FLIP_DT = 0.05          # flip_tick 주기 [s] (create_timer 와 같은 값)
REAR_TOL_DEG = float(os.environ.get('COUNTER_REAR_TOL_DEG', '0.5'))
REAR_SAMPLES = 4        # 뒤 벽 각도를 잴 새 스캔 수(중앙값)
REAR_SETTLE = 0.3       # 멈춘 뒤 재기 전에 기다림(LiDAR 지연 0.2초) [s]
REAR_MEASURE = 1.5      # 뒤 벽 재기 최대 시간(기다림 포함) [s]
REAR_FIXES = 2          # 뒤 벽 각도 보정 최대 횟수
# [수정 2026-12-23] 작업 지시 98 보충 1(T-157): 뒤 벽 보정의 안전 한도.
# 회전 직후 틀어짐은 odom 오차 정도(1도 안팎)라, 이보다 크면 벽이 아닌
# 것(물건·거치대·팔)을 맞춘 것으로 보고 돌지 않음. 보정 합계도 이 안
REAR_MAX_DEG = float(os.environ.get('COUNTER_REAR_MAX_DEG', '4.0'))
REAR_GAP_TOL = 0.03     # 회전 전 앞 벽과 회전 뒤 뒤 벽 거리 차 한도 [m]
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


# [수정 2026-12-23] 작업 지시 98(T-157): 신규. 회전 마무리 제어기
class TurnPI:
    """작은 각도 오차를 '멈춤 확인 -> 짧게 돌기' 로 줄이는 PI.

    바퀴는 약한 명령에 돌지 않고(불감대) 명령이 늦게 먹으므로(지연), 계속
    도는 PI 는 0.3도 안에 붙지 못한다(T-157 모의 계산). 그래서 멈춘 것을
    확인할 때마다 한 번 계산해 그 세기로 오차만큼만 짧게 돈다.
    P 는 오차에 비례한 세기, I 는 남은 오차의 적분(부호가 바뀌면 비우고
    상한을 둔다), 최소 세기(floor)는 짧게 돌았는데 몸이 안 돌았을 때만
    올린다(불감대를 찾음).
    """

    def __init__(self, kp: float = 2.0, ki: float = 1.5,
                 i_max: float = TRIM_I_MAX, w_max: float = TRIM_W_MAX,
                 floor: float = TRIM_FLOOR0,
                 floor_step: float = TRIM_FLOOR_STEP) -> None:
        """제어기 값을 정한다.

        Args:
            kp: 비례 이득 [rad/s / rad].
            ki: 적분 이득 [rad/s / (rad·s)].
            i_max: 적분 몫의 상한 [rad/s].
            w_max: 세기 상한 [rad/s].
            floor: 처음 최소 세기 [rad/s].
            floor_step: 안 돌았을 때 최소 세기를 올리는 양 [rad/s].
        """
        self.kp, self.ki, self.i_max, self.w_max = kp, ki, i_max, w_max
        self.floor, self.floor_step = floor, floor_step
        self.integ = 0.0
        self.prev = 0.0
        self.last_w = 0.0

    def step(self, err: float, dt: float, moved: bool = True) -> float:
        """이번 짧게 돌기의 세기.

        Args:
            err: 목표 - 지금 [rad].
            dt: 지난 계산부터 흐른 시간 [s].
            moved: 지난 짧게 돌기에 몸이 돌았는지.

        Returns:
            부호 있는 세기 [rad/s]. 오차가 0 이면 0.
        """
        if err * self.prev < 0:         # 목표를 지나침: 적분 비움
            self.integ = 0.0
        elif not moved and self.last_w:  # 돌려 했는데 안 돎: 최소 세기 올림
            self.floor = min(max(self.floor, abs(self.last_w))
                             + self.floor_step, self.w_max)
        self.prev = err
        self.integ += err * dt
        lim = self.i_max / self.ki if self.ki > 0 else 0.0
        self.integ = max(-lim, min(lim, self.integ))
        w = self.kp * err + self.ki * self.integ
        if err == 0.0:
            self.last_w = 0.0
            return 0.0
        mag = min(max(abs(w), self.floor), self.w_max)
        self.last_w = math.copysign(mag, err)
        return self.last_w


def pulse_turn(w: float, ticks: int, dw: float, floor: float,
               dt: float = FLIP_DT) -> float:
    """가속 한도를 지키며 ticks 주기 동안 w 를 낼 때 예상 회전량 [rad].

    올리고 내리는 주기 중 floor 보다 약한 명령은 돌지 않는다고 본다.

    Args:
        w: 세기 크기 [rad/s].
        ticks: w 를 내는 주기 수(올리는 주기 포함).
        dw: 한 주기 세기 변화 한도 [rad/s].
        floor: 이보다 약하면 안 돈다고 보는 세기 [rad/s].
        dt: 주기 [s].
    """
    seq, c = [], 0.0
    for _ in range(ticks):
        c = min(c + dw, w)
        seq.append(c)
    while c > 1e-9:
        c = max(c - dw, 0.0)
        seq.append(c)
    return sum(x for x in seq if x >= floor - 1e-9) * dt


def pulse_ticks(err: float, w: float, dw: float, floor: float) -> int:
    """예상 회전량이 |err| 에 가장 가까운 주기 수(w 에 닿는 데까지는 꼭 냄).

    Args:
        err: 남은 각 [rad].
        w: 세기 크기 [rad/s].
        dw: 한 주기 세기 변화 한도 [rad/s].
        floor: 이보다 약하면 안 돈다고 보는 세기 [rad/s].
    """
    rise = max(1, math.ceil(w / dw - 1e-9))
    return min(range(rise, rise + 40),
               key=lambda n: abs(pulse_turn(w, n, dw, floor) - abs(err)))


def make_flip(node, orig_finish, now_fn, rear_wall=None):
    """조리대 FLIP 상태. 반환: (start(detail, front_dist), tick()).

    ROS 와 무관한 논리라 모형으로 시험할 수 있다.

    [수정 2026-12-23] 작업 지시 98(T-157): COUNTER_TRIM 이면 남은 각 5도
    안쪽은 TurnPI 로 0.3도 안에 붙이고, 뒤 벽 각도를 재서 0.5도 넘으면
    최대 2번 더 돈다. rear_wall() 은 (벽 각도, 중심-벽 거리) 또는 None.
    [수정 2026-12-23] 보충 1: 뒤 벽 각도가 REAR_MAX_DEG 를 넘거나, 회전 전
    중심-앞 벽 거리(front_dist)와 3 cm 넘게 다르면 돌지 않음(rear_skip).
    """
    f = {'on': False}

    def start(detail, front_dist=None):
        x, y, yaw = node.odom
        f.update(on=True, detail=detail, acc=0.0, last=yaw, xy=(x, y), t0=now_fn(),
                 phase='turn', settle_until=0.0)
        # [수정 2026-12-23] 작업 지시 98(T-157): 마무리 상태는 회전마다 새로
        f.update(pi=None, fixes=0, t_finish=None)
        # [수정 2026-12-23] 보충 1: 회전 전 중심-앞 벽 거리 [m] (모르면 None)
        f['front_dist'] = front_dist
        node.set_state('FLIP', 'FLIP 180도 회전')

    def fail(why):
        f['on'] = False
        node.drive(0.0, 0.0)
        orig_finish('FAIL', why)

    def log(msg):
        logger = getattr(node, 'get_logger', None)
        if logger is not None:
            logger().info(msg)

    def start_trim(now, target):
        # 짧게 돌기 단계. 최소 세기는 앞 단계에서 찾은 값을 이어 씀
        pi = f.get('pi') or TurnPI(TRIM_KP, TRIM_KI)
        pi.integ, pi.prev, pi.last_w = 0.0, 0.0, 0.0
        f.update(phase='trim', target=target, pi=pi, t_trim=now,
                 t_eval=now, acc_eval=None, pulse=0, w=0.0, zero=0.0,
                 still=0.0, held=0.0, prev_acc=f['acc'])
        if f['t_finish'] is None:
            f['t_finish'] = now

    def start_rear(now):
        f.update(phase='rear', t_rear=now, samples=[],
                 scan=getattr(node, 'scan_t', None))

    def done(rear, skip=None):
        f['on'] = False
        node.drive(0.0, 0.0)
        x, y, _ = node.odom
        drift = math.hypot(x - f['xy'][0], y - f['xy'][1])
        if rear is None:
            g = a = '?'
        else:
            a, g = f'{math.degrees(rear[0]):.1f}', f'{rear[1] * 100:.1f}'
        s = f' rear_skip={skip}' if skip else ''
        orig_finish('DONE', f'{f["detail"]} flip={math.degrees(f["acc"]):.1f}'
                    f' rear_gap={g} rear_angle={a}{s} drift={drift * 100:.1f}')

    def tick_trim(now):
        err = f['target'] - f['acc']
        moving = abs(f['acc'] - f['prev_acc']) > math.radians(TRIM_STILL_DEG)
        f['prev_acc'] = f['acc']
        f['still'] = 0.0 if moving else f['still'] + FLIP_DT
        if f['pulse'] > 0:  # 짧게 도는 중
            f['pulse'] -= 1
            return node.drive(0.0, f['w'])
        # in_place 없이 냄(원본 drive 의 최소 0.15 rad/s 강제를 피함)
        node.drive(0.0, 0.0)
        f['zero'] = f['zero'] + FLIP_DT if abs(node.cmd_w) < 1e-6 else 0.0
        if now - f['t_trim'] > TRIM_TIMEOUT:
            log(f'회전 마무리 시간 초과: 남은 오차 {math.degrees(err):+.2f}도')
            return start_rear(now)
        # 명령이 늦게 먹으므로 지연 + 0.1초 동안 0 을 내고 몸이 멈춘 뒤에만 판단
        if f['zero'] < FLIP_LAG + 0.1 - 1e-9 or f['still'] < 0.1 - 1e-9:
            return
        if abs(err) < math.radians(TRIM_TOL_DEG):
            f['held'] += FLIP_DT
            if f['held'] >= TRIM_HOLD - 1e-9:
                log(f'회전 마무리 끝: 남은 오차 {math.degrees(err):+.2f}도')
                start_rear(now)
            return
        f['held'] = 0.0
        moved = f['acc_eval'] is None or \
            abs(f['acc'] - f['acc_eval']) > math.radians(TRIM_MOVED_DEG)
        pi = f['pi']
        w = pi.step(err, now - f['t_eval'], moved)
        f.update(t_eval=now, acc_eval=f['acc'], w=w, zero=0.0)
        dw = getattr(node, 'accel_ang', 2.0) * FLIP_DT
        f['pulse'] = pulse_ticks(err, abs(w), dw, pi.floor) - 1
        node.drive(0.0, w)

    def tick_rear(now):
        node.drive(0.0, 0.0)
        if now - f['t_rear'] >= REAR_SETTLE - 1e-9:
            scan = getattr(node, 'scan_t', None)
            if scan != f['scan']:       # 새 스캔만
                f['scan'] = scan
                w = rear_wall() if rear_wall is not None else None
                if w is not None:
                    f['samples'].append(w)
        n = len(f['samples'])
        if n < REAR_SAMPLES and now - f['t_rear'] < REAR_MEASURE:
            return
        if not n:
            log('뒤 벽이 안 잡힘: 각도 보정 없이 끝')
            return done(None)
        rear = (float(np.median([s[0] for s in f['samples']])),
                float(np.median([s[1] for s in f['samples']])))
        # [수정 2026-12-23] 보충 1: 벽으로 못 믿으면 돌지 않고 끝(실패 아님)
        front = f['front_dist']
        if abs(rear[0]) > math.radians(REAR_MAX_DEG):
            log(f'뒤 벽 {math.degrees(rear[0]):+.1f}도 > {REAR_MAX_DEG:.1f}도: '
                '벽이 아닌 것으로 보고 보정 안 함')
            return done(rear, 'angle')
        if front is not None and abs(rear[1] - front) > REAR_GAP_TOL:
            log(f'뒤 벽 {rear[1] * 100:.1f} cm, 회전 전 앞 벽 '
                f'{front * 100:.1f} cm: 벽이 아닌 것으로 보고 보정 안 함')
            return done(rear, 'gap')
        if abs(rear[0]) > math.radians(REAR_TOL_DEG) and \
                f['fixes'] < REAR_FIXES:
            f['fixes'] += 1
            log(f'뒤 벽 {math.degrees(rear[0]):+.2f}도: 보정 {f["fixes"]}번째')
            # 뒤 벽을 앞 벽처럼 맞춘 각도라 원본 SETTLE 과 같은 부호.
            # 보충 1: 180도에서 벗어나는 합계를 REAR_MAX_DEG 안으로 묶음
            lim = math.radians(REAR_MAX_DEG)
            base = math.radians(FLIP_DEG)
            target = min(max(f['acc'] + rear[0], base - lim), base + lim)
            return start_trim(now, target)
        done(rear)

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
        if f['phase'] in ('trim', 'rear'):
            # 마무리 단계도 같은 안전장치(밀림·시간). 시간은 마무리 시작부터
            if now - f['t_finish'] > FLIP_TIMEOUT:
                return fail('회전 마무리 시간 초과')
            if math.hypot(x - f['xy'][0], y - f['xy'][1]) > FLIP_MAX_DRIFT:
                return fail('회전 중 몸이 밀림 (제자리 회전이 아님)')
            if f['phase'] == 'trim':
                return tick_trim(now)
            return tick_rear(now)
        if f['phase'] == 'turn':
            if now - f['t0'] > FLIP_TIMEOUT:
                return fail(f'회전 시간 초과 (돈 양 {math.degrees(f["acc"]):.0f}도)')
            if math.hypot(x - f['xy'][0], y - f['xy'][1]) > FLIP_MAX_DRIFT:
                return fail('회전 중 몸이 밀림 (제자리 회전이 아님)')
            remaining = math.radians(FLIP_DEG) - f['acc']
            if COUNTER_TRIM and remaining <= math.radians(TRIM_START_DEG):
                node.drive(0.0, 0.0)
                return start_trim(now, math.radians(FLIP_DEG))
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

    tick.flip = f   # 시험에서 단계(phase)를 보려고 둠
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

        # [수정 2026-12-23] 작업 지시 98(T-157): 회전 뒤 뒤쪽 벽 각도
        def rear_wall():
            if node.points is None or time.monotonic() - node.scan_t > 0.5:
                return None
            pts = node.points
            back = pts[(pts[:, 0] < 0) & (np.abs(pts[:, 1]) < CORRIDOR)]
            w = orig_fit(-back, 0.0)    # 180도 돌려 '앞 벽'으로 맞춤
            if w is not None and abs(np.degrees(w[0])) > MAX_WALL_DEG:
                return None
            return w

        flip_start, flip_tick = make_flip(node, flip_finish, time.monotonic,
                                          rear_wall)

        # [수정 2026-12-23] 작업 지시 98(T-157): 원본 do_measure 는 옆 이동
        # 3번 뒤에는 좌우가 얼마든 APPROACH 로 넘어감. 조리대는 그 순간
        # 좌우를 보고 많이 벗어났으면 들어가지 않는다
        orig_set_state = node.set_state

        def set_state(state, text=None):
            lim = max(COUNTER_ALIGN_FAIL, node.align_tol)
            if (state == 'APPROACH' and mode['counter']
                    and COUNTER_ALIGN_FAIL > 0 and node.shifts >= 3
                    and node.offset is not None and abs(node.offset) > lim):
                node.drive(0.0, 0.0)
                off, tol = node.offset * 100, lim * 100
                return orig_finish(
                    'FAIL', f'좌우를 맞추지 못함: 옆 이동 {node.shifts}번 뒤 '
                    f'좌우 {off:+.1f} cm (허용 {tol:.1f} cm)')
            return orig_set_state(state, text)
        node.set_state = set_state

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
                # [수정 2026-12-23] 보충 1: 회전 뒤 뒤 벽 거리와 맞춰 볼 값
                return flip_start(detail, gap + node.front_offset)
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
