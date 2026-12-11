#!/usr/bin/env python3
"""ArUco 마커 주차 (Pinky에서 실행).

  python3 ~/pinky_reverse/aruco_dock.py

역할
  카메라  : 벽에 붙은 ArUco 마커가 어느 방향에 있는지 (좌우 정렬)
  LiDAR   : 앞 벽이 얼마나 비틀어져 있는지, 벽까지 거리 (정면 맞추기, 멈출 거리)
  초음파  : 기록용. LiDAR 에 벽이 안 보일 때만 멈출 거리로 사용
            (실측 결과 가까운 거리에서 초음파가 부정확해서 LiDAR 를 기준으로 바꿈)

명령  /dock/cmd  (std_msgs/String)
  "dock"      가장 가운데 보이는 마커로 주차
  "dock 3"    3번 마커로 주차
  "undock"    들어간 만큼 똑바로 후진해서 나오기
  "stop"      즉시 정지
상태  /dock/state (std_msgs/String)
  IDLE / SEARCH / MEASURE / TURN / SHIFT / APPROACH / FINAL / SETTLE / UNDOCK
  DONE gap=5.1 angle=0.8 offset=0.3   (cm, 도, cm)
  UNDOCKED / FAIL <이유>

명령이 없을 때(IDLE)는 로봇을 움직이지 않고, 보이는 값만 1초마다 출력한다.

기록  주차/출차를 할 때마다 ~/pinky_reverse/logs/dock_날짜_시각.csv 파일이 하나씩 생긴다.
      (1초에 20줄. 끄려면 -p log:=false)
"""
import csv
import math
import os
import signal
import threading
import time
from collections import deque

import numpy as np

CAM_X = 0.035          # base -> 카메라 [m] (URDF)
LIDAR_X = -0.017       # base -> LiDAR [m] (URDF, LiDAR 는 180도 돌아가 있음)


# ---------------------------------------------------------------- 계산 함수
def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def fit_wall(points, center, half_width=0.35, max_range=1.2):
    """로봇 기준 점들(Nx2) 중 center 방향 부채꼴의 점으로 직선(벽)을 맞춘다.

    반환: (phi, dist) = (벽 안쪽 방향의 각도[rad], 로봇 중심에서 벽까지 수직 거리[m])
          벽을 못 찾으면 None
    """
    if points is None or len(points) < 6:
        return None
    ang = np.arctan2(points[:, 1], points[:, 0])
    rng = np.hypot(points[:, 0], points[:, 1])
    diff = np.arctan2(np.sin(ang - center), np.cos(ang - center))
    near = rng[(np.abs(diff) < half_width) & (rng < max_range)]
    if len(near) >= 3:
        # 벽에 가까우면 같은 각도 범위에 들어오는 벽이 좁아져 각도가 흔들린다.
        # 벽 폭 약 24cm 가 들어오도록 범위를 넓힌다 (최대 좌우 57도).
        half_width = min(max(half_width, math.atan2(0.12, float(np.median(near)))), 1.0)
    pts = points[(np.abs(diff) < half_width) & (rng < max_range)]
    for _ in range(3):
        if len(pts) < 6:
            return None
        c = pts.mean(axis=0)
        _, _, vt = np.linalg.svd(pts - c)
        normal = vt[1]
        if normal @ c < 0:
            normal = -normal
        resid = (pts - c) @ normal
        keep = np.abs(resid) < 0.015
        if keep.all():
            break
        pts = pts[keep]
    if len(pts) < 6 or float(np.sqrt(np.mean(resid ** 2))) > 0.012:
        return None
    phi = math.atan2(normal[1], normal[0])
    if abs(phi) > math.radians(60):
        return None
    return phi, float(normal @ c)


def marker_offset(phi, dist, bearing):
    """마커 정면선이 로봇의 왼쪽(+)/오른쪽(-)으로 얼마나 떨어져 있는지 [m]."""
    denom = math.cos(bearing - phi)
    if abs(denom) < 0.2:
        return None
    s = (dist - CAM_X * math.cos(phi)) / denom
    mx = CAM_X + s * math.cos(bearing)
    my = s * math.sin(bearing)
    return -mx * math.sin(phi) + my * math.cos(phi)


def steer(phi, offset, lookahead, max_side):
    """목표 회전량[rad]: 벽에 수직(phi) + 정면선 쪽으로 붙기(offset)."""
    side = 0.0
    if offset is not None:
        side = clamp(math.atan2(offset, lookahead), -max_side, max_side)
    return phi + side


# ---------------------------------------------------------------- 노드
def build_node():
    import cv2
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan, Range
    from std_msgs.msg import String

    class ArucoDock(Node):
        def __init__(self):
            super().__init__('aruco_dock')
            p = self.declare_parameter
            p('marker_size', 0.03)        # 마커 한 변 [m]
            p('dictionary', '5X5_250')
            p('hfov_deg', 62.0)           # 보정 파일이 없을 때 쓰는 카메라 가로 화각
            p('calib_file', os.path.expanduser(
                '~/pinky_reverse/camera_calibration.npz'))
            p('stop_dist', 0.03)          # 벽과 이 거리에서 정지 [m]
            p('final_dist', 0.20)         # 이 거리부터 아주 천천히 [m]
            p('v_approach', 0.10)
            p('v_final', 0.05)
            p('w_max', 0.5)
            p('w_min', 0.15)              # 제자리 회전 최소 속도
            p('lookahead', 0.15)
            p('front_offset', 0.044)      # 로봇 중심 -> 앞면 [m] (자로 잰 간격 2회와 LiDAR 값의 평균)
            p('stop_sensor', 'lidar')     # 멈출 거리를 재는 센서: lidar / ultrasonic
            p('lidar_lag', 0.2)           # LiDAR 값이 늦게 따라오는 시간 [s]
            p('final_deadband', 0.01)     # 진입 중 이보다 작은 좌우 오차는 무시 [m]
            p('lidar_safety', 0.02)       # LiDAR 로 본 앞 간격이 이보다 작으면 무조건 정지
            p('max_travel', 0.8)          # 주차 중 최대 이동 거리 [m]
            p('timeout', 70.0)
            p('align_tol', 0.025)         # 이보다 많이 벗어났을 때만 옆으로 옮긴다 [m]
                                          # (그 이하는 들어가면서 맞춘다)
            p('us_lag', 0.5)              # 초음파 값이 늦게 따라오는 시간 [s]
            p('accel_lin', 0.2)           # 직진 속도를 올리고 내리는 빠르기 [m/s^2]
            p('accel_ang', 2.0)           # 회전 속도를 올리고 내리는 빠르기 [rad/s^2]
            p('center_offset', 0.0)       # 목표 선을 왼쪽(+)/오른쪽(-)으로 옮기기 [m]
            p('log', True)                # 주차할 때마다 센서 값을 CSV 로 기록
            p('log_dir', os.path.expanduser('~/pinky_reverse/logs'))
            p('undock_dist', 0.25)        # 들어간 거리를 모를 때 후진 거리
            g = lambda n: self.get_parameter(n).value
            self.marker_size = g('marker_size')
            self.stop_dist = g('stop_dist')
            self.final_dist = g('final_dist')
            self.v_approach = g('v_approach')
            self.v_final = g('v_final')
            self.w_max = g('w_max')
            self.w_min = g('w_min')
            self.lookahead = g('lookahead')
            self.front_offset = g('front_offset')
            self.stop_sensor = g('stop_sensor')
            self.lidar_lag = g('lidar_lag')
            self.final_deadband = g('final_deadband')
            self.settle_phase = 'wait'
            self.settle_target = 0.0
            self.settle_angles = []
            self.settle_scan = 0.0
            self.settle_fixes = 0
            self.lidar_safety = g('lidar_safety')
            self.max_travel = g('max_travel')
            self.timeout = g('timeout')
            self.undock_dist = g('undock_dist')
            self.align_tol = g('align_tol')
            self.us_lag = g('us_lag')
            self.accel_lin = g('accel_lin')
            self.accel_ang = g('accel_ang')
            self.prev_yaw = None
            self.center_offset = g('center_offset')
            self.log_on = g('log')
            self.log_dir = g('log_dir')
            self.log_file = None
            self.log_writer = None
            self.log_path = ''
            self.cmd_v = 0.0
            self.cmd_w = 0.0

            # 카메라
            self.cv2 = cv2
            self.width, self.height = 640, 480
            calib = g('calib_file')
            if os.path.exists(calib):
                with np.load(calib) as d:
                    self.K = d['camera_matrix']
                    self.dist = d['distortion_coefficients']
                self.get_logger().info(f'카메라 보정 파일 사용: {calib}')
            else:
                f = (self.width / 2) / math.tan(math.radians(g('hfov_deg')) / 2)
                self.K = np.array([[f, 0, self.width / 2],
                                   [0, f, self.height / 2],
                                   [0, 0, 1]], dtype=float)
                self.dist = np.zeros(5)
                self.get_logger().warn(
                    f'보정 파일 없음 -> 대략값 사용 (화각 {g("hfov_deg")}도)')
            adict = cv2.aruco.getPredefinedDictionary(
                getattr(cv2.aruco, 'DICT_' + g('dictionary')))
            self.detector = cv2.aruco.ArucoDetector(
                adict, cv2.aruco.DetectorParameters())
            h = self.marker_size / 2
            self.obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]],
                                dtype=np.float32)
            self.lock = threading.Lock()
            self.markers = {}      # id -> (시각, 방향[rad], 거리[m], 마커로 본 벽 각도[rad])
            self.cam_ok = False
            self.running = True
            threading.Thread(target=self.camera_loop, daemon=True).start()

            # 센서
            self.points = None
            self.scan_t = 0.0
            self.us = deque(maxlen=5)
            self.us_t = 0.0
            self.odom = None
            self.create_subscription(LaserScan, '/scan', self.scan_cb,
                                     qos_profile_sensor_data)
            self.create_subscription(Range, '/us_sensor/range', self.us_cb, 10)
            self.create_subscription(Odometry, '/odom', self.odom_cb, 10)
            self.create_subscription(String, '/dock/cmd', self.cmd_cb, 10)
            self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
            self.state_pub = self.create_publisher(String, '/dock/state', 10)

            self.Twist = Twist
            self.String = String
            self.state = 'IDLE'
            self.state_text = 'IDLE'
            self.target = None
            self.t_start = 0.0
            self.start_pose = None
            self.travelled = None
            self.lost_t = 0.0
            self.phi = None
            self.offset = None
            self.zero_until = 0.0
            self.sweep = []
            self.settle_t = 0.0
            self.samples = []
            self.sample_stamp = 0.0
            self.measure_t = 0.0
            self.measure_start = 0.0
            self.shifts = 0
            self.squared = False
            self.centered = 0
            self.turn_target = 0.0
            self.after_turn = None
            self.shift_dist = 0.0
            self.shift_pose = None
            self.shift_yaw = 0.0
            self.approach_pose = None
            self.last_log = 0.0
            self.create_timer(0.05, self.tick)
            self.create_timer(0.5, self.publish_state)

        # ------------------------------------------------ 카메라
        def camera_loop(self):
            from pinkylib import Camera
            try:
                cam = Camera()
                cam.start(self.width, self.height)
            except Exception as e:
                self.get_logger().error(f'카메라를 열 수 없습니다: {e}')
                return
            self.cam_ok = True
            cv2 = self.cv2
            while self.running:
                try:
                    frame = cam.get_frame()
                except Exception:
                    time.sleep(0.1)
                    continue
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                corners, ids, _ = self.detector.detectMarkers(gray)
                now = time.monotonic()
                found = {}
                if ids is not None:
                    for c, i in zip(corners, ids.flatten()):
                        ok, rvec, tvec = cv2.solvePnP(
                            self.obj, c.reshape(4, 2), self.K, self.dist,
                            flags=cv2.SOLVEPNP_IPPE_SQUARE)
                        if not ok:
                            continue
                        x, _, z = tvec.flatten()
                        R, _ = cv2.Rodrigues(rvec)
                        n = R[:, 2]
                        found[int(i)] = (now, math.atan2(-x, z), math.hypot(x, z),
                                         math.atan2(n[0], -n[2]))
                with self.lock:
                    self.markers.update(found)
            try:
                cam.close()
            except Exception:
                pass

        def get_marker(self, max_age):
            """추적 중인 마커(없으면 가장 가운데 마커)의 최신 값."""
            now = time.monotonic()
            with self.lock:
                fresh = {i: m for i, m in self.markers.items()
                         if now - m[0] < max_age}
            if self.target is not None:
                return fresh.get(self.target)
            if not fresh:
                return None
            i = min(fresh, key=lambda k: abs(fresh[k][1]))
            return fresh[i] + (i,)

        # ------------------------------------------------ 센서 콜백
        def scan_cb(self, msg):
            r = np.asarray(msg.ranges, dtype=float)
            a = msg.angle_min + np.arange(len(r)) * msg.angle_increment
            ok = np.isfinite(r) & (r > max(msg.range_min, 0.03)) & (r < 3.0)
            r, a = r[ok], a[ok]
            # LiDAR 는 로봇과 180도 반대로 달려 있다
            self.points = np.column_stack((LIDAR_X - r * np.cos(a), -r * np.sin(a)))
            self.scan_t = time.monotonic()

        def us_cb(self, msg):
            self.us.append(msg.range)
            self.us_t = time.monotonic()

        def odom_cb(self, msg):
            q = msg.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                             1 - 2 * (q.y * q.y + q.z * q.z))
            self.odom = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

        def us_gap(self):
            if len(self.us) < 3 or time.monotonic() - self.us_t > 0.5:
                return None
            v = float(np.median(self.us))
            return None if v > 0.9 else max(v, 0.0)

        def wall(self, center=0.0):
            if self.points is None or time.monotonic() - self.scan_t > 0.5:
                return None
            return fit_wall(self.points, center)

        def front_blocked(self):
            if self.points is None or time.monotonic() - self.scan_t > 0.5:
                return False
            x, y = self.points[:, 0], self.points[:, 1]
            f = self.front_offset
            return int(np.sum((x > f) & (x < f + 0.04) & (np.abs(y) < 0.07))) >= 3

        def rear_blocked(self):
            if self.points is None or time.monotonic() - self.scan_t > 0.5:
                return False
            x, y = self.points[:, 0], self.points[:, 1]
            back = -self.front_offset
            return int(np.sum((x < back) & (x > back - 0.05) & (np.abs(y) < 0.07))) >= 3

        # ------------------------------------------------ 기록 (CSV)
        LOG_COLUMNS = ['time_s', 'state', 'marker_id', 'marker_bearing_deg',
                       'marker_dist_cm', 'wall_angle_deg', 'wall_dist_cm',
                       'ultrasonic_cm', 'ultrasonic_raw_cm', 'offset_cm',
                       'cmd_linear_m_s', 'cmd_angular_rad_s',
                       'odom_x_m', 'odom_y_m', 'odom_yaw_deg']

        def log_open(self, job):
            self.log_close()
            if not self.log_on:
                return
            try:
                os.makedirs(self.log_dir, exist_ok=True)
                name = time.strftime(f'{job}_%Y%m%d_%H%M%S.csv')
                self.log_path = os.path.join(self.log_dir, name)
                self.log_file = open(self.log_path, 'w', newline='')
                self.log_writer = csv.writer(self.log_file)
                self.log_writer.writerow(self.LOG_COLUMNS)
            except OSError as e:
                self.get_logger().warn(f'기록 파일을 만들 수 없습니다: {e}')
                self.log_file = self.log_writer = None

        def log_row(self, state=None):
            if self.log_writer is None:
                return
            f = lambda v, k=1.0, n=2: '' if v is None else round(v * k, n)
            deg = 180.0 / math.pi
            m = self.get_marker(0.3)
            wall = self.wall(m[1] if m else 0.0)
            mid = '' if m is None else (self.target if self.target is not None else m[4])
            us_raw = self.us[-1] if self.us and \
                time.monotonic() - self.us_t < 0.5 else None
            o = self.odom or (None, None, None)
            self.log_writer.writerow([
                round(time.monotonic() - self.t_start, 2), state or self.state, mid,
                f(m[1] if m else None, deg, 1), f(m[2] if m else None, 100, 1),
                f(wall[0] if wall else None, deg, 1), f(wall[1] if wall else None, 100, 1),
                f(self.us_gap(), 100, 1), f(us_raw, 100, 1), f(self.offset, 100, 1),
                round(self.cmd_v, 3), round(self.cmd_w, 3),
                f(o[0], 1, 3), f(o[1], 1, 3), f(o[2], deg, 1)])

        def log_close(self):
            if self.log_file is not None:
                self.log_file.close()
                self.get_logger().info(f'기록 저장: {self.log_path}')
            self.log_file = self.log_writer = None

        # ------------------------------------------------ 명령
        def cmd_cb(self, msg):
            words = msg.data.strip().lower().split()
            if not words:
                return
            if words[0] == 'stop':
                if self.state not in ('IDLE', 'DONE', 'UNDOCKED', 'FAIL'):
                    self.finish('FAIL', '사용자가 정지시킴')
                else:
                    self.zero_until = time.monotonic() + 0.5
                return
            if self.state not in ('IDLE', 'DONE', 'UNDOCKED', 'FAIL'):
                self.get_logger().warn(f'지금 {self.state} 중이라 명령을 무시합니다')
                return
            if self.odom is None:
                self.finish('FAIL', '/odom 이 없습니다 (bringup 확인)')
                return
            if words[0] == 'dock':
                if not self.cam_ok:
                    self.finish('FAIL', '카메라가 준비되지 않았습니다')
                    return
                self.target = int(words[1]) if len(words) > 1 else None
                self.t_start = time.monotonic()
                self.start_pose = self.odom
                self.phi = self.offset = None
                yaw = self.odom[2]
                self.sweep = [wrap(yaw + math.radians(d)) for d in (35, -35, 0)]
                self.lost_t = time.monotonic()
                self.shifts = 0
                self.squared = False
                self.centered = 0
                self.approach_pose = None
                self.log_open('dock')
                self.set_state('SEARCH')
            elif words[0] == 'undock':
                self.t_start = time.monotonic()
                self.start_pose = self.odom
                self.log_open('undock')
                self.set_state('UNDOCK')

        def set_state(self, state, text=None):
            self.state = state
            self.state_text = text or state
            self.get_logger().info(self.state_text)
            self.publish_state()

        def publish_state(self):
            self.state_pub.publish(self.String(data=self.state_text))

        def finish(self, state, detail=''):
            self.zero_until = time.monotonic() + 0.7
            if state == 'FAIL':                 # 실패/정지 명령은 즉시 멈춘다
                self.cmd_v = self.cmd_w = 0.0
            self.set_state(state, f'{state} {detail}'.strip())
            self.log_row(self.state_text)      # 마지막 줄에 결과를 남긴다
            self.log_close()

        def drive(self, v, w, in_place=False):
            if in_place and abs(w) > 1e-3:
                w = math.copysign(max(abs(w), self.w_min), w)
            # 속도를 한 번에 바꾸지 않고 조금씩 올리고 내린다 (덜컹거림 방지)
            w = clamp(w, -self.w_max, self.w_max)
            dv, dw = self.accel_lin * 0.05, self.accel_ang * 0.05
            t = self.Twist()
            t.linear.x = float(clamp(v, self.cmd_v - 2 * dv, self.cmd_v + dv))
            t.angular.z = float(clamp(w, self.cmd_w - dw, self.cmd_w + dw))
            self.cmd_v, self.cmd_w = t.linear.x, t.angular.z
            self.pub.publish(t)

        # ------------------------------------------------ 제어
        def tick(self):
            now = time.monotonic()
            if self.state in ('IDLE', 'DONE', 'UNDOCKED', 'FAIL'):
                if now < self.zero_until:
                    self.drive(0.0, 0.0)
                elif self.state == 'IDLE':
                    self.idle_log(now)
                return

            if self.odom is None:
                return self.finish('FAIL', '/odom 끊김')
            moved = math.hypot(self.odom[0] - self.start_pose[0],
                               self.odom[1] - self.start_pose[1])
            if now - self.t_start > self.timeout:
                return self.finish('FAIL', '시간 초과')
            if moved > self.max_travel:
                return self.finish('FAIL', '너무 멀리 이동함')

            if self.state == 'SEARCH':
                self.do_search()
            elif self.state == 'MEASURE':
                self.do_measure(now)
            elif self.state == 'TURN':
                self.do_turn()
            elif self.state == 'SHIFT':
                self.do_shift()
            elif self.state in ('APPROACH', 'FINAL'):
                if self.approach_pose is None:
                    self.approach_pose = self.odom
                moved = math.hypot(self.odom[0] - self.approach_pose[0],
                                   self.odom[1] - self.approach_pose[1])
                self.do_approach(now, moved)
            elif self.state == 'SETTLE':
                self.do_settle(now, moved)
            elif self.state == 'UNDOCK':
                self.do_undock(moved)
            if self.state not in ('IDLE', 'DONE', 'UNDOCKED', 'FAIL'):
                self.log_row()

        def do_search(self):
            m = self.get_marker(0.3)
            if m is not None:
                if self.target is None:
                    self.target = m[4]
                self.lost_t = time.monotonic()
                self.get_logger().info(f'{self.target}번 마커 발견')
                return self.start_measure()
            if not self.sweep:
                return self.finish('FAIL', '마커를 찾지 못함')
            err = wrap(self.sweep[0] - self.odom[2])
            if abs(err) < math.radians(4):
                self.sweep.pop(0)
                return self.drive(0.0, 0.0)
            self.drive(0.0, math.copysign(0.3, err))

        # ---- 들어가기 전에: 벽에 수직으로 서고, 마커 정면 선 위로 옮긴다
        def observe(self, max_age):
            """(마커 시각, 벽 각도, 좌우 오차). 마커가 안 보이면 None."""
            m = self.get_marker(max_age)
            if m is None:
                return None
            wall = self.wall(m[1])
            if wall is None:
                phi = m[3]
                wall_d = CAM_X + m[2] * math.cos(m[1] - phi)
            else:
                phi, wall_d = wall
            off = marker_offset(phi, wall_d, m[1])
            if off is None:
                return None
            return m[0], phi, off + self.center_offset, m[1]

        def start_measure(self):
            self.samples = []
            self.sample_stamp = 0.0
            self.measure_t = self.measure_start = time.monotonic()
            self.prev_yaw = None
            self.drive(0.0, 0.0)
            self.set_state('MEASURE')

        def start_turn(self, target, after):
            self.turn_target = target
            self.after_turn = after
            self.set_state('TURN')

        def do_measure(self, now):
            self.drive(0.0, 0.0)
            # 로봇이 완전히 멈춘 뒤에 잰다 (돌던 관성이 남아 있으면 값이 틀어진다)
            yaw = self.odom[2]
            still = self.prev_yaw is not None and \
                abs(wrap(yaw - self.prev_yaw)) < math.radians(0.1)
            self.prev_yaw = yaw
            if not still and now - self.measure_start < 3.0:
                self.measure_t = now
                self.samples = []
                return
            if now - self.measure_t < 0.4:
                return
            ob = self.observe(0.3)
            if ob is not None and ob[0] != self.sample_stamp:
                self.sample_stamp = ob[0]
                self.samples.append(ob[1:])
            if len(self.samples) >= 6:
                phi = float(np.median([v[0] for v in self.samples]))
                off = float(np.median([v[1] for v in self.samples]))
                bearing = float(np.median([v[2] for v in self.samples]))
                self.phi, self.offset = phi, off
            elif now - self.measure_t > 2.0:
                # 수직으로 선 뒤 마커가 화면 밖이면, 돌기 전에 잰 값을 그대로 쓴다
                if not self.squared or self.offset is None:
                    return self.finish('FAIL', '마커를 놓침')
                # 방금 벽에 수직으로 돌았으므로 각도는 0 으로 본다.
                # (마커 없이 정면만 보고 잰 벽 각도는 옆의 다른 물체에 흔들릴 수 있다)
                phi, off, bearing = 0.0, self.offset, 0.0
            else:
                return

            # 1) 마커를 화면 가운데에 두고 잰다.
            #    (보정하지 않은 카메라는 화면 가장자리로 갈수록 방향이 부정확하다.
            #     가운데에 두면 좌우 오차가 LiDAR 의 벽 각도와 거리만으로 정해진다)
            if abs(bearing) > math.radians(4) and self.centered < 2:
                self.centered += 1
                return self.start_turn(wrap(self.odom[2] + bearing), self.start_measure)
            self.centered = 0

            # 2) 많이 벗어났으면 옆으로 옮긴다 (끝나면 벽을 정면으로 보게 된다)
            if abs(off) > self.align_tol and self.shifts < 3:
                self.shifts += 1
                self.squared = True
                self.shift_dist = abs(off)
                self.shift_yaw = wrap(self.odom[2] + phi)       # 벽을 정면으로 보는 방향
                side = wrap(self.shift_yaw + math.copysign(math.pi / 2, off))
                self.get_logger().info(
                    f'좌우 {off * 100:+.1f}cm 벗어남 -> 옆으로 이동 ({self.shifts}번째)')
                return self.start_turn(side, self.start_shift)

            # 3) 들어가기 전에 벽을 정면으로 본다
            if abs(phi) > math.radians(3) and not (self.squared and len(self.samples) < 6):
                self.squared = True
                self.centered = 2       # 수직으로 선 뒤에는 다시 마커 쪽으로 돌지 않는다
                return self.start_turn(wrap(self.odom[2] + phi), self.start_measure)
            self.get_logger().info(f'정렬 완료: 좌우 오차 {off * 100:+.1f}cm')
            self.lost_t = now
            self.set_state('APPROACH', f'APPROACH marker={self.target}')

        def do_turn(self):
            err = wrap(self.turn_target - self.odom[2])
            if abs(err) < math.radians(1.5):
                self.drive(0.0, 0.0)
                return self.after_turn()
            self.drive(0.0, 2.0 * err, in_place=True)

        def start_shift(self):
            self.shift_pose = self.odom
            self.set_state('SHIFT')

        def do_shift(self):
            gone = math.hypot(self.odom[0] - self.shift_pose[0],
                              self.odom[1] - self.shift_pose[1])
            if gone >= self.shift_dist or self.front_blocked():
                self.drive(0.0, 0.0)
                return self.start_turn(self.shift_yaw, self.start_measure)
            self.drive(0.04, 1.5 * wrap(self.turn_target - self.odom[2]))

        def front_gap(self, wall):
            """(멈춤 판단용 앞 간격, LiDAR 로 본 앞 간격)"""
            lidar = wall[1] - self.front_offset if wall else None
            v = max(self.cmd_v, 0.0)
            # 센서 값은 늦게 따라오므로, 그동안 더 간 거리만큼 미리 뺀다
            us = self.us_gap()
            if us is not None:
                us = max(us - v * self.us_lag, 0.0)
            lid = None if lidar is None else lidar - v * self.lidar_lag
            if self.stop_sensor == 'ultrasonic':
                main = us if us is not None else lid
            else:
                main = lid if lid is not None else us
            return main, lidar

        def do_approach(self, now, moved):
            m = self.get_marker(0.5)
            wall = self.wall(m[1] if m else 0.0)
            gap, lidar_gap = self.front_gap(wall)

            if m is not None:
                self.lost_t = now
                if wall is None:        # 벽이 LiDAR 에 안 보이면 마커만으로
                    phi = m[3]
                    wall_d = CAM_X + m[2] * math.cos(m[1] - phi)
                    if gap is None:
                        gap = wall_d - self.front_offset
                else:
                    phi, wall_d = wall
                off = marker_offset(phi, wall_d, m[1])
                if off is not None:
                    off += self.center_offset
                    self.offset = off if self.offset is None else \
                        0.5 * self.offset + 0.5 * off
                self.phi = phi if self.phi is None else 0.5 * self.phi + 0.5 * phi
                offset = self.offset
            else:
                lost = now - self.lost_t
                near = gap is not None and gap < self.final_dist + 0.10
                if not near:
                    if lost > 1.5:
                        return self.finish('FAIL', '접근 중 마커를 놓침')
                    return self.drive(0.0, 0.0)
                if wall is None:
                    # 가까운데 벽도 마커도 안 보임: 그대로 직진
                    self.phi = 0.0
                else:
                    self.phi = wall[0]
                offset = None           # 마커가 안 보이면 벽에 수직만 맞춤

            if gap is None:
                return self.finish('FAIL', '벽까지 거리를 알 수 없음 (초음파/LiDAR)')

            if gap <= self.stop_dist or \
                    (lidar_gap is not None and lidar_gap <= self.lidar_safety):
                self.settle_t = now
                self.settle_phase = 'wait'
                self.settle_angles = []
                self.settle_fixes = 0
                self.travelled = moved
                self.drive(0.0, 0.0)
                return self.set_state('SETTLE')

            final = gap <= self.final_dist
            if final and self.state != 'FINAL':
                self.set_state('FINAL')
            if final and offset is not None and abs(offset) < self.final_deadband:
                offset = 0.0    # 1cm 안쪽 오차를 쫓느라 몸을 틀지 않고 똑바로 들어간다
            turn = steer(self.phi, offset, self.lookahead,
                         math.radians(8 if final else 15))
            if abs(turn) > math.radians(12 if final else 20):
                return self.drive(0.0, 1.5 * turn, in_place=True)
            v = self.v_final if final else self.v_approach
            self.drive(v, 1.5 * turn)

        def do_settle(self, now, moved):
            # 멈춘 뒤: 벽 각도를 재고 -> 그만큼 바퀴 회전량 기준으로 돌고 -> 다시 재서 확인
            if self.settle_phase == 'turn':
                err = wrap(self.settle_target - self.odom[2])
                if abs(err) > math.radians(0.7):
                    return self.drive(0.0, 2.0 * err, in_place=True)
                self.settle_phase = 'wait'
                self.settle_t = now
                self.settle_angles = []
            self.drive(0.0, 0.0)
            if now - self.settle_t < 0.5:       # 완전히 멈출 때까지
                return
            wall = self.wall(0.0)
            if wall is not None and self.scan_t != self.settle_scan:
                self.settle_scan = self.scan_t
                self.settle_angles.append(wall[0])
            if len(self.settle_angles) < 4 and now - self.settle_t < 1.5:
                return
            ang = float(np.median(self.settle_angles)) if self.settle_angles else None
            if ang is not None and abs(ang) > math.radians(1.0) and self.settle_fixes < 2:
                self.settle_fixes += 1
                self.settle_target = wrap(self.odom[2] + ang)
                self.settle_phase = 'turn'
                return
            self.travelled = moved
            gap = wall[1] - self.front_offset if wall else self.us_gap()
            g = f'{gap * 100:.1f}' if gap is not None else '?'
            a = f'{math.degrees(ang):.1f}' if ang is not None else '?'
            o = f'{self.offset * 100:.1f}' if self.offset is not None else '?'
            self.finish('DONE', f'gap={g} angle={a} offset={o}')

        def do_undock(self, moved):
            dist = self.travelled if self.travelled else self.undock_dist
            if moved >= dist:
                self.travelled = None
                return self.finish('UNDOCKED')
            if self.rear_blocked():
                self.travelled = None
                return self.finish('UNDOCKED', '(뒤에 물체가 있어 중간에 멈춤)')
            self.drive(-self.v_approach, 1.5 * wrap(self.start_pose[2] - self.odom[2]))

        def idle_log(self, now):
            if now - self.last_log < 1.0:
                return
            self.last_log = now
            with self.lock:
                ms = {i: m for i, m in self.markers.items() if now - m[0] < 0.5}
            mk = ', '.join(f'{i}번: {m[2] * 100:.0f}cm {math.degrees(m[1]):+.0f}도'
                           for i, m in sorted(ms.items())) or '안 보임'
            wall = self.wall(0.0)
            wl = f'{wall[1] * 100:.0f}cm 각도 {math.degrees(wall[0]):+.1f}도' \
                if wall else '안 보임'
            us = self.us_gap()
            ul = f'{us * 100:.1f}cm' if us is not None else '없음'
            cam = '' if self.cam_ok else '  [카메라 준비 안 됨]'
            print(f'마커 [{mk}] | 앞 벽(LiDAR) {wl} | 초음파 {ul}{cam}', flush=True)

    return ArucoDock()


def _raise_interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.signals import SignalHandlerOptions

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, _raise_interrupt)
    node = build_node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        moving = node.state not in ('IDLE', 'DONE', 'UNDOCKED', 'FAIL')
        node.running = False
        node.log_close()
        if moving:      # Pinky 는 마지막 명령을 유지하므로 정지 명령을 확실히 보낸다
            for _ in range(20):
                node.pub.publish(Twist())
                time.sleep(0.05)
        time.sleep(0.2)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
