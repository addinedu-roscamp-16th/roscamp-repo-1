"""양팔 조리 셀 RViz 장면: 조리대, 화구, 웍, 접시, 그리퍼 상태, 음식.

두 팔의 관절값(/<arm>/joint_states)과 Master Controller 의 장면 상태
(/frybot_arm/cell_state)를 받아 /frybot_arm/cell_markers(MarkerArray,
프레임 cook_cell = 두 팔 밑동의 가운데)를 냅니다([수정 2026-12-01] 작업 지시 24
C: 주석 정정). 웍·접시·화구·공구는 팀 저장소의
STL(meshes/, 출처 config/motions/SOURCE.md)로 그립니다. 주걱은 실물이 없어
그리지 않고, 오른팔 그리퍼의 닫힘(주황)·열림(회색)과 글자로 나타냅니다.
"""
# [수정 2026-12-01] 새 파일: 양팔 조리 셀 1단계(시뮬)의 RViz 장면

import json
import math

from geometry_msgs.msg import Pose
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from visualization_msgs.msg import Marker
from visualization_msgs.msg import MarkerArray

from frybot_arm.arm_motion import JOINTS
from frybot_arm.choreography import SCENE0
from frybot_arm.cook_cell import CookCell
from frybot_arm.cook_cell import load_config

FRAME = 'cook_cell'
_MESH = 'package://frybot_arm/meshes/'


def _pose(tf: np.ndarray) -> Pose:
    """4x4 변환을 Pose 로."""
    p = Pose()
    p.position.x, p.position.y, p.position.z = (float(v) for v in tf[:3, 3])
    m = tf[:3, :3]
    w = math.sqrt(max(0.0, 1.0 + m[0, 0] + m[1, 1] + m[2, 2])) / 2
    if w > 1e-6:
        x = (m[2, 1] - m[1, 2]) / (4 * w)
        y = (m[0, 2] - m[2, 0]) / (4 * w)
        z = (m[1, 0] - m[0, 1]) / (4 * w)
    else:
        # 180도 회전: 가장 큰 대각 성분으로
        i = int(np.argmax(np.diag(m)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = math.sqrt(max(0.0, 1.0 + m[i, i] - m[j, j] - m[k, k])) * 2
        q = [0.0, 0.0, 0.0]
        q[i] = s / 4
        q[j] = (m[j, i] + m[i, j]) / s
        q[k] = (m[k, i] + m[i, k]) / s
        w = (m[k, j] - m[j, k]) / s
        x, y, z = q
    p.orientation.x, p.orientation.y = float(x), float(y)
    p.orientation.z, p.orientation.w = float(z), float(w)
    return p


def _at(x: float, y: float, z: float) -> np.ndarray:
    """위치만 있는 4x4 변환."""
    tf = np.eye(4)
    tf[:3, 3] = [x, y, z]
    return tf


class CellScene(Node):
    """양팔 조리 셀의 RViz 마커를 내는 노드."""

    def __init__(self) -> None:
        super().__init__('cell_scene')
        path = self.declare_parameter('cell_config', '').value
        self.cell = CookCell(load_config(path or None))
        self.q = {self.cell.left: list(self.cell.motions['approach'][0]),
                  self.cell.right: [0.0] * 6}
        # [수정 2026-12-01] 작업 지시 24 arm B-9: choreography.SCENE0
        self.state = dict(SCENE0)
        for arm in self.q:
            self.create_subscription(
                JointState, f'/{arm}/joint_states',
                lambda m, a=arm: self._js(a, m), 10)
        qos = QoSProfile(depth=1,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/frybot_arm/cell_state',
                                 self._state, qos)
        self.pub = self.create_publisher(MarkerArray,
                                         '/frybot_arm/cell_markers', 10)
        self.places = self.cell.places()
        self.create_timer(0.05, self._tick)

    def _js(self, arm: str, msg: JointState) -> None:
        """관절값(rad)을 JOINTS 순서의 도로 저장."""
        pos = dict(zip(msg.name, msg.position, strict=False))
        if all(j in pos for j in JOINTS):
            self.q[arm] = [math.degrees(pos[j]) for j in JOINTS]

    def _state(self, msg: String) -> None:
        """Master Controller 의 장면 상태."""
        try:
            self.state.update(json.loads(msg.data))
        except json.JSONDecodeError:
            self.get_logger().warning('bad cell_state json')

    def _marker(self, mid: int, kind: int, tf: np.ndarray, scale,
                rgba, mesh: str = '', text: str = '') -> Marker:
        """마커 하나."""
        m = Marker()
        m.header.frame_id = FRAME
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = 'cook_cell', mid, kind, Marker.ADD
        m.pose = _pose(tf)
        m.scale.x, m.scale.y, m.scale.z = (float(v) for v in scale)
        m.color.r, m.color.g, m.color.b, m.color.a = (float(v)
                                                      for v in rgba)
        if mesh:
            m.mesh_resource = _MESH + mesh
        if text:
            m.text = text
        return m

    def _tick(self) -> None:
        """마커를 모두 다시 낸다(20 Hz)."""
        c, s, pl = self.cell, self.state, self.places
        ql, qr = self.q[c.left], self.q[c.right]
        mm = (0.001, 0.001, 0.001)
        tz = c.cfg['table_z_m']
        out = []
        # 조리대(두 밑동과 화구를 덮는 판, 표시용)
        xs = [0.0, c.right_base[0], pl['burner'][0], pl['handoff'][0],
              pl['plate_stack'][0]]
        ys = [0.0, c.right_base[1], pl['burner'][1], pl['handoff'][1],
              pl['plate_stack'][1]]
        cx, cy = (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2
        out.append(self._marker(
            0, Marker.CUBE, _at(cx, cy, tz - 0.005),
            (max(xs) - min(xs) + 0.30, max(ys) - min(ys) + 0.30, 0.01),
            (0.8, 0.78, 0.74, 1.0)))
        b = pl['burner']
        out.append(self._marker(1, Marker.MESH_RESOURCE,
                                _at(b[0], b[1], tz), mm,
                                (0.25, 0.25, 0.27, 1.0),
                                'burner_wok_ring_id88.stl'))
        wok = c.wok_frame(ql)
        out.append(self._marker(2, Marker.MESH_RESOURCE, wok, mm,
                                (0.3, 0.45, 0.65, 1.0),
                                'wok_round_d32_ringfix.stl'))
        out.append(self._marker(3, Marker.MESH_RESOURCE,
                                c.flange_cell(c.left, ql), mm,
                                (1.0, 0.6, 0.1, 1.0),
                                'robot2_wrist_plug_tool_use.stl'))
        # 오른팔 그리퍼(닫힘 주황, 열림 회색)
        fl = c.flange_cell(c.right, qr)
        g = c.cfg['gripper']
        grip = fl @ _at(0.0, 0.0, g['tip_m'] / 2)
        closed = s.get('gripper') == 'closed'
        out.append(self._marker(
            4, Marker.CYLINDER, grip,
            (0.05 if closed else 0.08, 0.04, g['tip_m']),
            (1.0, 0.55, 0.1, 0.9) if closed else (0.6, 0.6, 0.6, 0.6)))
        # RViz 글꼴이 한글을 못 그릴 수 있어 영어로 씀
        label = ('gripper CLOSED (spatula)' if s.get('spatula') == 'hand'
                 else 'gripper CLOSED (plate)' if closed
                 else 'gripper open')
        out.append(self._marker(5, Marker.TEXT_VIEW_FACING,
                                fl @ _at(0.0, 0.0, -0.05),
                                (0.02, 0.02, 0.02), (1, 1, 1, 1),
                                text=label))
        # 주걱 거치대(그리퍼를 닫고 여는 곳)
        st = pl['stand']
        out.append(self._marker(6, Marker.CYLINDER,
                                _at(st[0], st[1], (st[2] + tz) / 2),
                                (0.03, 0.03, st[2] - tz),
                                (0.45, 0.35, 0.25, 1.0)))
        # 접시: 빈 접시 자리, 손, 내놓는 곳
        plate = 'chicken_plate.stl'
        white = (0.97, 0.97, 0.95, 1.0)
        ps, ho = pl['plate_stack'], pl['handoff']
        out.append(self._marker(7, Marker.MESH_RESOURCE, _at(*ps), mm,
                                white, plate))
        where = s.get('plate')
        hand_c, _ = c.plate_in_hand(qr)
        if where == 'hand':
            ptf = _at(*hand_c)
        elif where == 'handoff':
            ptf = _at(*ho)
        else:
            ptf = None
        if ptf is not None:
            out.append(self._marker(8, Marker.MESH_RESOURCE, ptf, mm,
                                    white, plate))
        else:
            out.append(self._delete(8))
        # 내놓는 곳 표시
        out.append(self._marker(9, Marker.CYLINDER,
                                _at(ho[0], ho[1], tz + 0.001),
                                (0.16, 0.16, 0.002),
                                (0.55, 0.85, 0.55, 0.5)))
        # 음식(노란 공): 웍 안 또는 접시 위
        food = s.get('food')
        if food == 'wok':
            ftf = wok @ _at(0.0, 0.0, 0.012)
        elif food == 'plate' and ptf is not None:
            ftf = ptf @ _at(0.0, 0.0, 0.025)
        else:
            ftf = None
        if ftf is not None:
            out.append(self._marker(10, Marker.SPHERE, ftf,
                                    (0.05, 0.05, 0.02),
                                    (0.95, 0.8, 0.2, 1.0)))
        else:
            out.append(self._delete(10))
        self.pub.publish(MarkerArray(markers=out))

    def _delete(self, mid: int) -> Marker:
        """마커 하나 지우기."""
        m = Marker()
        m.header.frame_id = FRAME
        m.ns, m.id, m.action = 'cook_cell', mid, Marker.DELETE
        return m


def main() -> None:
    """장면 노드를 돌린다."""
    rclpy.init()
    node = CellScene()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
