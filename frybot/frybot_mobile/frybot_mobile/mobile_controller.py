"""FrybotMobile Controller: the software of one AMR (Pinky Pro + serving arm). Components from the SW architecture:
FrybotMobile Controller (NavigateRoute action, status), FrybotNavigator client (one Nav2 goal per granted segment),
FrybotMobile Arm Controller (ArmJob action), Camera Streamer (UDP).
  drive:=kinematic  moves the pose directly (lightweight simulation)
  drive:=nav2       every granted roadmap segment is a Nav2 NavigateToPose goal (global + local costmap, lidar)
  [수정 2026-12-11] 작업 지시 48 F(T-118): drive:=cmd_vel(코스트맵 없는 cmd_vel
  직선 주행, 비교용) 삭제. 다른 값을 주면 기동 때 ValueError.
  pose_source:=gz   pose from the simulator's true model pose; this node publishes map -> odom (simulation)
  pose_source:=tf   pose from TF map -> base_frame, i.e. from AMCL (real robot); sends AMCL the initial pose
                    on proto only (measured maps: initial_pose / auto_localize)
[수정 2026-11-17] B3: 기본값은 실기기 값(drive=nav2, pose_source=tf). 시뮬 런치가 kinematic / gz 를 명시함.
[수정 2026-11-18] P1: base_frame 기본도 실기기 값(base_footprint).
로봇에서 런치 없이 단독 실행할 때는 /tf 리맵(/tf -> tf,
/tf_static -> tf_static)과 FRYBOT_MAP_ID 가 필요(robot.launch.py 참고).
Precise docking: when a route ends on a dock (charger, pick-up spot, dish return, table stop: layout.docks()), the
last segment is not a Nav2 goal. From the node before the dock the robot turns to the dock heading, the Nav2 docking
server drives it onto the dock pose (on the ArUco wall marker where there is one), and the heading is trimmed.
The camera is still a stand-in (JSON "frames").
[수정 2026-12-01] 팔 작업(/<robot>/arm_job)은 늘 /<robot>/serving_arm/arm_job
으로 넘김(Pinky Pro 처럼 위층은 하나, 받는 쪽을 런치가 고름). 받는 쪽은
serving_arm:='' 이면 대역 노드 serving_arm_sim(시간만 지나면 성공), real 이면
서빙 팔 실물 구동부 serving_arm_driver. 이 노드의 serving_arm 파라미터는
이제 실물 팔 자세 연동(주행 전 접기, 충전소에서 펴기)을 켜는 뜻만 남음.
한국어 요약: AMR 한 대에서 도는 제어기. 관제(task_manager)가 보낸
NavigateRoute 경로를 허가(TrafficGrant)받은 구간까지만 주행하고, 팔 작업
(ArmJob)을 수행하거나 실물 구동부로 넘기며, /fleet/robot_status 로
상태를 10 Hz 로 보고한다.
"""
from collections.abc import Callable
import math
import os
import threading
import time

# [수정 2026-11-20] 서빙 팔 전달: 팔 쪽 결과 상태 확인에 씀
from action_msgs.msg import GoalStatus
# [수정 2026-12-17] 작업 지시 81(T-137): 몸체 크기를 설정 파일에서 읽음
from ament_index_python.packages import get_package_share_directory
import rclpy
# [수정 2026-11-18] P3: TransformStamped·TFMessage·json 은 sim_backend 로 옮김
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from nav2_msgs.action import DockRobot, NavigateToPose
from nav2_msgs.msg import SpeedLimit
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.action import ActionClient
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock
from rclpy.clock import ClockType
# [수정 2026-11-19] T-41: 기본 QoS 이벤트 처리기를 끄는 데 씀
from rclpy.event_handler import PublisherEventCallbacks
from rclpy.event_handler import SubscriptionEventCallbacks
# [수정 2026-12-05] 작업 지시 29 11.1(T-89): 종료 처리
# (pinky_driver T-59·T-62 방식)
from rclpy.executors import ExternalShutdownException
from rclpy.executors import MultiThreadedExecutor
from rclpy.impl.implementation_singleton import rclpy_implementation as _rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_msgs.msg import Bool, Float32, Int32, String
from tf2_ros import Buffer, TransformException
from tf2_ros import TransformListener

from frybot_control.layout import Graph, docks
# [수정 2026-11-18] P1(D1): 지도 이름 없이 뜨지 않음
from frybot_control.map_catalog import require_map_id
# [수정 2026-11-26] 2단계 보완: 지도 단위 후진 도킹 설정(roadmap.json)
from frybot_control.map_catalog import dock_backwards as map_dock_backwards
from frybot_control.map_catalog import profile
from frybot_interfaces.action import ArmJob, NavigateRoute
from frybot_interfaces.msg import ArmStatus, FleetHeartbeat, GuestTrack
from frybot_interfaces.msg import RobotStatus, TrafficGrant, Waypoint

from .arm_common import JOINTS, REST, CameraStreamer, arm_pose
# [수정 2026-11-20] T-49: 기동 때 자동 위치 추정과 마지막 자세 저장
from .auto_localize import AutoLocalizer
from .collision import CollisionGuard  # [수정 2026-12-17] 작업 지시 82(T-140)
# [수정 2026-12-17] 작업 지시 81(T-137): 앞의 것이 로봇·벽인지 가림
from .known_front import footprint, KnownFront
from .sim_backend import SimBackend  # [수정 2026-11-18] P3(D6)

# 이벤트용 QoS(README 의 EVENT): reliable, volatile, 깊이 100. 허가 구독에 씀
QOS = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST)

# [수정 2026-11-19] T-41: QoS·타입 불일치 경고(rclpy 기본 이벤트 처리기)를
# 남겨 둘 토픽. 나머지 발행·구독에서는 끔. 처리기가 발행·구독마다 2개씩
# 붙어 실행기가 돌 때마다 확인하느라 Pinky 의 CPU 를 코어 절반 넘게 썼음
EVENT_TOPICS = ('/fms/heartbeat', '/fms/traffic_grant')
# [수정 2026-12-11] 작업 지시 48 F(T-118): 받는 drive 값(cmd_vel 삭제)
DRIVES = ('kinematic', 'nav2')

# [수정 2026-11-20] 서빙 팔 전달: 팔 쪽 액션을 확인하는 주기(초)와 취소를
# 보낸 뒤 팔이 멈췄다고 답하기를 기다리는 시간(초)
ARM_POLL_SEC = 0.05
ARM_CANCEL_WAIT_SEC = 5.0
# [수정 2026-11-26] 서빙 팔 자세 연동: 접기(rest)·펴기(0도 home) 작업 이름.
# serving_arm_driver 의 REST_JOB·HOME_JOB 과 같은 값(작업 이름 통일: HOME 은
# 0도 home 자세, REST 는 주행용 접은 자세. 11-20 의 HOME=rest 와 뜻이 다름)
ARM_REST_JOB, ARM_HOME_JOB = 'REST', 'HOME'
# [수정 2026-12-11] 작업 지시 47 D(T-110): 팔 구동부 상태
# (/<robot>/serving_arm/status)가 이 시간(초) 넘게 끊기면 팔 OFFLINE
# (연결 두절)
ARM_STATUS_TIMEOUT_SEC = 3.0
# [수정 2026-12-24] virtual 추가(사용자 지시, 임시): 팔이 없어도 있는 것으로
# 보고 OFFLINE 대신 IDLE 을 보고(pinky3 안내용)
SERVING_ARM_MODES = ('', 'real', 'virtual')  # serving_arm 파라미터 허용값
# [수정 2026-12-17] 작업 지시 69(C-01): 도킹 프로그램이 서 있는 상태 이름과
# 끊긴 동안 stop 을 다시 보내는 간격(초)
MD_REST = ('IDLE', 'DONE', 'UNDOCKED', 'FAIL')
MD_STOP_EVERY = 0.5
# [수정 2026-12-17] 작업 지시 84: 충전소에서 나오다 관제·위치가 끊겼을 때
# 서서 기다리는 시간의 합(초). 넘으면 BACK_OUT_FAILED(T-143)
MD_OUT_HOLD = 30.0
# 충전소 앞에 서서 각도만 맞추는 중(SETTLE) 위치만 끊기면 이만큼(초)은 stop
# 을 보내지 않고 봄. 마지막 odom 이 MD_SETTLE_ODOM 초 안일 때만(T-145)
MD_SETTLE_WAIT, MD_SETTLE_ODOM = 2.0, 0.3
# [수정 2026-12-17] 작업 지시 71(T-134): 주행 허용 신호(drive_ok).
# 주행 반복문이 이 시간(초) 넘게 돌지 않으면 굳은 것으로 봄(반복문 안의 정상
# 대기는 최대 1초)
DRIVE_LOOP_STALL = 2.0
# [수정 2026-12-21] 작업 지시 93: 입구에서 손님 쪽으로 도는 제한 시간(초, 관제의
# 12초보다 짧게)과, 입구 노드에 이미 선 것으로 보는 거리(m)
GREET_TURN_SEC = 8.0
GREET_NEAR = 0.10
# 굳었다 풀리면 이 시간(초) 동안 멈춰 Nav2·도킹에 남은 명령을 먼저 끊음
DRIVE_HOLD = 1.0
# drive_ok 를 true 로 바꾼 뒤 주행을 이어 갈 때까지(초). 드라이버의 문이 먼저
# 열려야 첫 명령이 옛 명령으로 버려지지 않음
DRIVE_LEAD = 0.3
# [수정 2026-12-17] 작업 지시 76(T-137): 구간 방향과 이 각도(rad)
# 안으로 맞아야 사람 정지를 새로 시작함(Nav2 rotate_to_heading_min_angle 과
# 같은 값. 더 틀어져 있으면 제자리 회전 중)
PERSON_ALIGN = 0.4
# [수정 2026-12-23] 작업 지시 97(T-156): 안내 중 다음 노드로 가려고 제자리에서
# 이 각도(rad) 이상 돌아야 하면, 그 회전과 다음 노드 도착까지 손님 확인을
# 미룸(회전하면 손님이 카메라 밖으로 나감)
GUEST_TURN_SKIP = math.radians(45.0)


def wrap(a):
    """각도를 [-pi, pi) 범위로 접는다.

    Args:
        a: 각도(rad).

    Returns:
        같은 방향의 [-pi, pi) 각도(rad).
    """
    return (a + math.pi) % (2 * math.pi) - math.pi


# [수정 2026-11-18] P2(D2): 클래스·노드 이름을 실행 파일과 같게(예전 Amr, amr)
class MobileController(Node):
    """AMR 한 대의 제어기(NavigateRoute·ArmJob 액션, 상태 보고)."""

    # [수정 2026-12-17] 작업 지시 76(T-137): 기본 꺼짐(값은 __init__)
    person_stop = False

    # [수정 2026-12-17] 작업 지시 71(T-134): drive_ok 상태(모두 monotonic 초)
    ok_gap = 0.7         # 이 노드가 이만큼 멈췄으면 드라이버가 막았다고 봄
    ok_t = None          # drive_ok 를 마지막으로 낸 시각
    ok_now = True        # 마지막으로 낸 값
    ok_ready = 0.0       # 이 시각부터 주행을 이어 감
    loop_t = None        # 주행 반복문이 마지막으로 돈 시각(None = 주행 안 함)
    hold_until = 0.0     # 굳었다 풀린 뒤 멈춰 있을 끝 시각
    held = False         # 위의 멈춤 로그를 냈는지
    dock_told = False    # 기동 뒤 도킹 프로그램에 stop 을 보냈는지

    # [수정 2026-12-17] 작업 지시 84: 위치 끊김 진단(모두 monotonic 초)
    odom_t = None        # 마지막 odom 을 받은 시각
    settle_t = None      # SETTLE 중 위치가 끊긴 것을 처음 본 시각
    loc_bad_t = None     # 위치 오류가 켜진 시각(None = 정상)
    # [수정 2026-12-17] T-146 후속: 20 Hz 타이머가 겹쳐 돌 때 위 값을 지킴
    loc_note_lock = threading.Lock()
    # [수정 2026-12-17] 작업 지시 85(T-149): 충돌 판정에 쓰는 값
    odom_turn = 0.0      # 바퀴로 잰 회전 속도(rad/s)
    walls = None         # 지도 벽(KnownFront). 못 읽으면 None

    # [수정 2026-11-19] T-41: 발행·구독을 만드는 두 메서드를 감싸 기본 QoS
    # 이벤트 처리기를 끔. TF 수신(TransformListener)과 sim_backend 가 이
    # 노드에 만드는 것에도 같이 적용됨. 송수신 동작은 바뀌지 않음
    def create_publisher(self, msg_type, topic: str, qos_profile, **kwargs):
        """발행자를 만든다. EVENT_TOPICS 가 아니면 기본 이벤트 처리기를 끈다.

        Args:
            msg_type: 메시지 타입.
            topic: 토픽 이름.
            qos_profile: QoS 프로파일 또는 깊이.
            **kwargs: Node.create_publisher 의 나머지 인자.

        Returns:
            만들어진 발행자.
        """
        if topic not in EVENT_TOPICS:
            kwargs.setdefault('event_callbacks', PublisherEventCallbacks(
                use_default_callbacks=False))
        return super().create_publisher(msg_type, topic, qos_profile,
                                        **kwargs)

    def create_subscription(self, msg_type, topic: str, callback,
                            qos_profile, **kwargs):
        """구독을 만든다. EVENT_TOPICS 가 아니면 기본 이벤트 처리기를 끈다.

        Args:
            msg_type: 메시지 타입.
            topic: 토픽 이름.
            callback: 메시지를 받는 콜백.
            qos_profile: QoS 프로파일 또는 깊이.
            **kwargs: Node.create_subscription 의 나머지 인자.

        Returns:
            만들어진 구독.
        """
        if topic not in EVENT_TOPICS:
            kwargs.setdefault('event_callbacks', SubscriptionEventCallbacks(
                use_default_callbacks=False))
        return super().create_subscription(msg_type, topic, callback,
                                           qos_profile, **kwargs)

    def __init__(self):
        super().__init__('mobile_controller')
        require_map_id('mobile_controller')  # [수정 2026-11-18] P1(D1)
        p = self.declare_parameter  # 파라미터 선언(이름, 기본값)
        self.rid = p('robot_id', 'pinky1').value  # 로봇 이름(네임스페이스)
        # speed: 일반 주행 속도(m/s), guide_speed: 손님 안내 속도(m/s)
        self.speed, self.guide_speed = p('speed', 0.08).value, p('guide_speed', 0.05).value
        self.turn_rate = p('turn_rate', 2.5).value  # rad/s, kinematic
        # [수정 2026-11-17] B3: 기본값을 시뮬 값(kinematic, gz)에서 실기기 값
        # 으로 바꿈. 파라미터 없이 로봇에서 실행하면 움직이지 않고 경로를
        # "성공"으로 끝내던 것을 막음
        self.drive = p('drive', 'nav2').value  # kinematic / nav2
        # [수정 2026-12-11] 작업 지시 48 F(T-118): drive:=cmd_vel 삭제. 모르는
        # 값이면 움직이지 않고 기동에서 멈춤
        if self.drive not in DRIVES:
            raise ValueError(f'drive:={self.drive!r} 는 지원하지 않음 '
                             f'(사용 가능: {", ".join(DRIVES)})')
        self.pose_source = p('pose_source', 'tf').value  # tf(AMCL) / gz
        # [수정 2026-11-17] D4: 위치 추정(TF map -> base) 신선도 감시.
        # tf_stale_sec 보다 오래된 변환은 쓰지 않고, 새 변환이 이 시간 넘게
        # 없으면 주행을 세우고 SENSOR_ERROR 를 보고(0 이하면 감시 안 함)
        self.tf_stale = p('tf_stale_sec', 1.0).value
        self.tf_ok = False           # 가장 최근 조회에서 새 변환을 받았는지
        # [수정 2026-11-18] P1: 기본을 실기기 프레임 이름으로. 시뮬 런치가
        # '<로봇>/base_footprint' 를 명시함
        self.base_frame = p('base_frame', 'base_footprint').value  # TF 대상
        battery_topic = p('battery_topic', '').value          # real Pinky: battery/percent (std_msgs/Float32)
        # [수정 2026-11-18] P2: 실기기 쪽 이름의 real_ 접두어를 뺌
        # (real_battery -> battery_from_topic)
        self.battery_from_topic = bool(battery_topic)
        # follow_pause_dist: 손님이 이보다(m) 멀면 안내를 멈춤,
        # follow_resume_dist: 이보다(m) 가까워지면 다시 출발(_guest_away)
        # [수정 2026-12-24] T-163: 0.30/0.22 -> 0.60/0.50. 손님이 보통 서는
        # 거리보다 짧아 안내가 계속 섰음(실기기 확인 필요)
        self.follow_dist = p('follow_pause_dist', 0.60).value
        self.resume_dist = p('follow_resume_dist', 0.50).value
        # [수정 2026-12-24] T-163: 가는 중 이 시간(초)까지는 손님이 안 보여도
        # 서지 않음
        self.guest_grace = p('guest_grace', 1.0).value
        self.guest_seen = None  # 마지막으로 보인 (visit_id, 시각)
        # 손님을 놓친 채 이 시간(초)이 지나면 GUEST_LOST 로 경로를 돌려줌
        self.guest_timeout = p('guest_timeout', 20.0).value
        # [수정 2026-11-17] UR-03: 손님 동행 확인을 /frybot/guest_track
        # (AI 서버의 추적 결과)으로 받음. 예전에는 시뮬 전용
        # /sim/world_state 의 손님 좌표를 직접 읽어 실기기에서는 확인이 없었음.
        # guest_track_required: 추적 값이 한 번도 오지 않아도 이탈로 볼지
        # guest_track_stale: 이 시간(초)보다 오래된 값은 "놓침"으로 봄
        # [수정 2026-12-23] 작업 지시 97(T-156): 1.5 -> 3.0(사장 결정). 영상
        # 끊김이 최대 2.2초라 잠깐 서는 것을 막음. 정말 놓치면 최대 3초 늦게 섬
        self.track_required = p('guest_track_required', False).value
        self.track_stale = p('guest_track_stale', 3.0).value
        # [수정 2026-12-16] 작업 지시 67: false 면 안내 중 동행 확인을 하지
        # 않음(추적 값이 어떻게 오든 계속 감)
        self.follow_check = p('guest_follow_check', True).value
        self.track = None            # (visit_id, visible, distance, 수신 시각)
        self.guide_goal = None       # 진행 중인 안내 경로의 목표 핸들
        # [수정 2026-12-23] T-159: 첫 구간 확인 미룸을 이미 쓴 방문(visit_id)
        self.guide_first_visit = None
        # [수정 2026-12-17] 작업 지시 76(T-137): 안내가 아닌 임무의 전진
        # 구간에서 카메라에 사람이 보이고(visit_id 0 인 추적 값) 앞이 가까우면
        # 감속·정지. 거리는 앞 라이다로 재고 앞끝 기준(m). 기본 꺼짐
        # person_slow_dist·person_stop_dist: 이 안이면 감속·정지,
        # person_go_dist·person_clear_dist: 이보다 트이면 정지·감속을 풂,
        # person_lost_sec: 이만큼 안 보여야 사람이 없다고 봄,
        # person_stop_limit: 이만큼 서 있으면 NAV2_FAILED 로 경로를 돌려줌,
        # front_overhang: 라이다에서 앞끝까지(1.7 + 6.2 cm)
        self.person_stop = p('person_stop', False).value
        self.person_slow_d = p('person_slow_dist', 0.30).value
        self.person_stop_d = p('person_stop_dist', 0.10).value
        self.person_go_d = p('person_go_dist', 0.13).value
        self.person_clear_d = p('person_clear_dist', 0.35).value
        self.person_speed = p('person_speed', 0.04).value
        self.person_lost = p('person_lost_sec', 1.0).value
        self.person_limit = p('person_stop_limit', 30.0).value
        self.front_overhang = p('front_overhang', 0.079).value
        # [수정 2026-12-17] 작업 지시 81(T-137): 앞의 점이 모두 다른 로봇
        # 몸체나 지도 벽과 known_tol(m) 안에서 맞으면 서지 않고 감속만.
        # known_max_age(초)보다 오래된 로봇 위치는 쓰지 않음(사람으로 봄)
        self.known_tol = p('known_tol', 0.03).value
        self.known_age = p('known_max_age', 1.0).value
        self.known, self.known_since = None, None
        # 아래 시각은 모두 단조 시계. person_t: 추적 값을 받은 때, person_seen:
        # 사람이 보인 때, person_at: 마지막 판정, person_since: 상태 시작
        self.person_t = self.person_seen = None
        self.person_mode = ''        # '' | SLOW | STOP
        self.person_at = self.person_since = 0.0
        self.person_warned = False   # 추적 끊김 로그를 한 번만 냄
        self.track_warned = False  # 추적 없음 경고를 한 번만 냄
        # [수정 2026-11-17] UR-03: 실측 지도에서도 안내 구간(입구 -> 테이블)을
        # Nav2 로 후진 주행. 실측 지도의 FollowPath 는 전진 전용이라 후진용
        # 제어기 FollowPathReverse 를 구간마다 고름(_nav2_segment).
        # false 면 실측 지도의 안내 구간을 전진으로 주행
        self.guide_reverse = p('guide_reverse', True).value
        self._controller = ''        # 마지막으로 고른 Nav2 제어기
        # [수정 2026-11-17] UR-21: 실기기의 충전 여부 판정
        # (_charging_from_battery, 2026-11-18 P2 에서 _real_charging 을 고침)
        self.charge_rise = p('charge_rise_pct', 1.0).value  # 상승폭(%)
        self.charge_window = p('charge_window_sec', 300.0).value  # 창(초)
        self.idle_since, self.batt_hist = None, []  # 정지 시작, (시각, %)
        # [수정 2026-11-18] T-39: 충전대(지도의 home_nodes) 근처에 서 있을 때만
        # 충전 여부를 판정. 충전대가 없는 실측 지도에서 배터리 값의 흔들림을
        # 충전으로 잘못 보아 CHARGING 을 보고했고, 관제가 이동 명령을 거절했음
        self.charger_radius = p('charger_radius', 0.10).value
        self.arm_task = ''  # 팔 작업의 task_id
        # [수정 2026-12-01] 작업 지시 24 C: 11-20·12-01 두 겹을 하나로.
        # serving_arm: 팔 작업은 값과 상관없이 늘 /<robot>/serving_arm/arm_job
        # 으로 넘김(받는 쪽은 런치가 고름). 'real' 은 실물 팔 자세
        # 연동(arm_link)을 켜고, '' 는 연동하지 않음
        # serving_arm_wait_sec: 구동부를 찾거나 끊김을 판정하는 시간(초)
        self.serving_arm = p('serving_arm', '').value
        if self.serving_arm not in SERVING_ARM_MODES:
            raise ValueError(f'serving_arm:={self.serving_arm!r} 는 '
                             f'{SERVING_ARM_MODES} 중 하나여야 합니다')
        self.arm_wait = p('serving_arm_wait_sec', 2.0).value
        # Central control liveness / emergency stop (/fms/heartbeat). 0 = drive without checking the heartbeat.
        # [수정 2026-11-24] 기본 2.0 → 1.0 s: 정량 목표(1초 넘는 끊김 0건)와
        # Nav2 명령 끊김 정지 기준(1.0 s)에 맞춤. 실기기 확인 필요
        self.fms_timeout = p('fms_timeout', 1.0).value
        # hb_t: 마지막 생존 신호 수신 시각, hb_session: 관제 세션 ID,
        # estop: 이 로봇의 비상 정지 여부, void: 관제 재시작으로 버릴 경로 핸들
        # [수정 2026-12-17] 작업 지시 69(R09-15): hb_t 는 time.monotonic().
        # 벽시계면 Pi 시계가 뒤로 보정된 만큼 끊김을 늦게 알았음
        # [수정 2026-12-17] 작업 지시 79(R09-15): 이 파일에서 지난 시간을 재는
        # 값(*_t, *_since, *_wanted, track, det, 도킹 k, n2)은 모두 monotonic.
        # 벽시계(time.time)는 _imu 의 충돌 번호 하나만 씀
        self.hb_t, self.hb_session, self.estop, self.void = None, '', False, None
        self.hb_lost = False  # 끊김 로그를 남긴 상태인지
        self.nav2_retries = p('nav2_retries', 2).value       # measured map: extra tries of a segment Nav2 failed
        # Stepping aside (mode YIELD) on the real robot: back up along the granted edge with cmd_vel. The lidar looks
        # behind the robot first: scan angle of the robot's rear = pi - lidar_yaw (Pinky: lidar mounted turned by pi).
        self.yield_reverse = p('yield_reverse', True).value
        self.lidar_yaw = p('lidar_yaw', math.pi).value
        # [수정 2026-12-17] 작업 지시 82(T-140): 외부 충돌 감지. listed 는
        # 관제의 정지 목록에 있는지이고, estop 은 그것 또는 충돌 잠금.
        # collision_mode: off 안 봄, log 기록만(기본), stop 세우고 사고 등록
        # impact_accel(m/s^2)·impact_near(m)·impact_window(s)는 추정값이라
        # 실기기 확인 필요
        self.listed, self.hit_lock = False, threading.Lock()
        self.hit_where = ''  # 충격 때의 주행 상태와 노드(로그용)
        self.guard = self._make_guard(
            p('collision_mode', 'log').value, p('impact_accel', 5.0).value,
            p('impact_near', 0.05).value, p('impact_window', 0.5).value,
            # [수정 2026-12-17] 작업 지시 85(T-149): 강함(m/s^2), 회전(rad/s),
            # 넘어짐(도, 초). 서 있는 pinky1 을 손으로 친 두 번의 값으로 정한
            # 추정이라 주행 중 값 확인 필요
            strong=p('impact_strong', 11.0).value,
            spin=p('impact_spin', 0.5).value,
            tip=p('tip_angle', 45.0).value, tip_sec=p('tip_sec', 0.5).value)
        # m from the lidar. [수정 2026-12-17] T-132: 몸체 17.5 cm 라 뒤끝이
        # 라이다에서 4.5 -> 9.6 cm
        # [수정 2026-12-22] 작업 지시 96(T-155): 몸체 17.0 cm 라 뒤끝은
        # 라이다에서 9.1 cm(정지 여유 2.4 -> 2.9 cm, 거리 값은 그대로)
        # [수정 2026-12-17] 작업 지시 77(T-138): 0.10 -> 0.12(뒤끝 여유
        # 0.4 -> 2.4 cm, 사용자 결정). rear_slow_dist: 충전소에서 뒤로 나올 때
        # 뒤가 이 거리(m, 라이다 기준) 안이면 속도를 절반으로(0 이하면 끔)
        self.rear_stop = p('rear_stop_dist', 0.12).value
        self.rear_slow = p('rear_slow_dist', 0.16).value
        # [수정 2026-12-05] 작업 지시 28 10.2 5번(B-2): 도킹 중 라이다 정지·스캔
        # 끊김으로 섰을 때 도크 자세까지 남은 거리가 이 값(m) 이하면 도착,
        # 넘으면 경로를 DOCK_BLOCKED 로 돌려줌(전에는 거리와 관계없이 도착).
        # 0.04: v06b·v07 D1_STOP 설계상 약 2 mm, 11-27 H2 후진 도킹 로그 +25~
        # +34 mm(실제는 추정보다 벽 쪽, 5 cm 지도)를 도착으로 남기는 값
        self.dock_arrive_tol = float(p('dock_arrive_tol', 0.04).value)
        self.dock_fail = ''   # 도킹 구간 실패 사유(경로 실행 루프가 읽고 비움)
        # nearest return behind the robot, monotonic time of the scan
        self.rear, self.rear_t = None, 0.0
        # [수정 2026-11-26] 후진 도킹: 뒤 라이다 평가를 켠 시각(_rear_clear)
        self.rear_since = 0.0
        # scans are evaluated until this monotonic time
        self.rear_wanted = 0.0
        # [수정 2026-11-20] T-46: 앞쪽 라이다 정지. 도킹 접근(docking 단계와
        # 도크 노드로 가는 creep)과 막다른 노드에서 cmd_vel 로 전진할 때만
        # 검사. 거리는 라이다 기준 앞 방향 성분(m). 라이다는 로봇 중심보다
        # 1.7 cm 뒤(URDF rplidar_mount x = -0.017), footprint 앞끝은 중심에서
        # 6.2 cm -> 라이다에서 앞끝까지 7.9 cm. 0.10 이면 앞끝 2.1 cm 앞에서
        # 정지(10 Hz 스캔 지연 0.1 s x 도킹 최고 0.05 m/s = 5 mm 를 더 감)
        # v05 D1_STOP(벽에서 11.5 cm)의 정상 정지 때 라이다-벽은 약 13 cm
        # 라 오검출 없음. v04(벽 7.5 cm)는 9 cm 라 항상 먼저 정지함
        self.front_stop = p('front_stop_dist', 0.10).value   # 0 = 검사 끔
        # 앞쪽 구역의 옆 폭(라이다 중심선에서 좌우 m): 로봇 반폭 5.7 cm
        # + 0.8 cm. 통로·막다른 곳 옆벽(로봇 옆면에서 10 cm 이상, 통로 폭
        # 32 cm)은 들어오지 않음. 구역 각도는 앞 방향 +-60 도까지만 봄
        self.front_half_w = p('front_half_width', 0.065).value
        self.front, self.front_t = None, 0.0     # 앞 최소 거리, 스캔 시각
        # [수정 2026-11-27] T-63: Nav2 가 장애물 앞에서 구간을 포기하면
        # 돌려주기 전에 진행 반대쪽으로 조금 물러남(관제의 다음 경로가 그
        # 자리에서 제자리 회전할 때 모서리가 장애물에 닿지 않게). 모서리 반경은
        # 앞 8.4 cm, 뒤 12.7 cm(2026-12-17 몸체 17.5 cm, 거리 값은 그대로).
        # [수정 2026-12-22] 작업 지시 96(T-155): 몸체 17.0 cm 라 뒤 12.2 cm
        # blocked_backoff_dist: 물러날 거리(m, 오도메트리, 0 이하면 끔),
        # blocked_backoff_trigger: 진행 방향 띠의 최소 거리가 이보다
        # (m, 몸 중심 기준) 가까울 때만, blocked_backoff_timeout: 시간
        # 제한(s)
        self.backoff_dist = p('blocked_backoff_dist', 0.05).value
        self.backoff_trigger = p('blocked_backoff_trigger', 0.20).value
        self.backoff_timeout = p('blocked_backoff_timeout', 4.0).value
        self.last_scan, self.last_scan_t = None, 0.0  # 마지막 스캔, 받은 시각
        # [수정 2026-12-17] 작업 지시 80: _scan 이 스캔을 넘겨 주므로 스캔
        # 구독을 만들기 전에 초기화(실제 값은 아래 T-49 에서 정함)
        self.locz = None
        self.front_wanted, self.front_since = 0.0, 0.0  # 평가 마감, 켠 시각
        # node_id: 마지막으로 도착한 노드, drive_error: 주행 실패
        # (NAV2_FAILED·NO_PROGRESS) 표시. 다음 도착 때 지움
        self.node_id, self.drive_error = '', False
        g = Graph()  # 활성 지도의 로드맵
        self.measured_map = bool(g.map_id)  # 실측 지도인지(proto 면 False)
        self.home = g.nodes[g.home_of(self.rid)]  # 이 로봇의 홈 노드 좌표(m)
        # [수정 2026-11-26] 서빙 팔 자세 연동: 홈(충전소) 노드 이름. 경로가
        # 여기서 끝나면 실물 팔을 0도 home 자세로 폄(_arm_home_later)
        self.home_node = g.home_of(self.rid)
        # [수정 2026-11-18] T-39: 충전 판정에 쓰는 충전대 좌표(실측 지도는 없음)
        self.charger_xy = [g.nodes[n] for n in sorted(g.home_nodes)]
        # [수정 2026-11-20] 막다른 노드(이웃 1개: 도크, 대기 위치). 여기 서
        # 있다가 뒤쪽 노드로 나갈 때는 제자리 회전 대신 후진(_navigate)
        self.dead_ends = {n for n in g.nodes if len(g.adj[n]) == 1}
        # [수정 2026-11-20] T-42(2차): 막다른 노드에서 출발할 때 이 거리(m)
        # 안이면 그 노드는 이미 도착한 것으로 봄(도킹 뒤 남는 1~2 cm 오차로
        # 0번 구간이 Nav2 로 가서 벽 앞 제자리 회전을 했음, serve_v04_real_s3)
        self.dead_end_settle = p('dead_end_settle_dist', 0.05).value
        # [수정 2026-11-20] T-44: 막다른 노드에서 더 벗어나 있어도 '막다른
        # 노드 - 출구 노드' 선분 옆 이 거리(m) 안이면 출구로 바로 감
        self.dead_end_lane = p('dead_end_lane_dist', 0.05).value
        # [수정 2026-11-20] T-44: 무진행 감시. 주행 중 이 시간(초) 동안 위치
        # no_progress_dist(m)·방향 no_progress_yaw(rad) 넘게 바뀌지 않으면
        # NO_PROGRESS 로 경로를 돌려줌(0 이하면 감시 안 함). 허가·관제·위치
        # 추정·손님 대기 중에는 재지 않음
        self.no_progress_sec = p('no_progress_sec', 20.0).value
        self.no_progress_dist = p('no_progress_dist', 0.03).value
        self.no_progress_yaw = p('no_progress_yaw', 0.2).value
        # 현재 자세(지도 좌표 m, rad). 위치를 받기 전에는 홈 좌표로 시작
        self.x, self.y, self.yaw = self.home[0], self.home[1], 0.0
        self.spawn = (self.x, self.y)  # 출발 위치(초기 자세·추측 항법 기준)
        # battery: 잔량(%, 시뮬 초깃값), charging: 충전 중으로 보고할지
        self.battery, self.charging = p('battery', 100.0).value, False
        # cur: 지금 실행할 경로 목표 핸들, grants: plan_version -> 허가 인덱스
        self.cur, self.grants = None, {}
        # pv: 경로 번호, reached: 도착한 경로 인덱스(-1 = route[0] 전),
        # task_id: 임무 ID, nav_state: 보고할 주행 상태
        self.pv, self.reached, self.task_id, self.nav_state = 0, -1, '', 'IDLE'
        # arm_state: 팔 작업 이름 또는 IDLE, arm_q: 팔 관절값(RViz용),
        # wheel: kinematic 주행이 누적한 바퀴 각(rad, sim_backend 가 표시)
        self.arm_state, self.arm_q, self.wheel = 'IDLE', list(REST), 0.0
        self.lock = threading.Lock()  # cur 교체 보호
        cb = ReentrantCallbackGroup()  # 콜백 동시 실행 허용
        # 상태 보고(RobotStatus) -> task_manager, 10 Hz(_publish)
        self.pub_status = self.create_publisher(RobotStatus, '/fleet/robot_status', 50)
        # 서빙 팔 관절값 -> RViz 모델(/<robot>/arm/joint_states)
        self.pub_arm_js = self.create_publisher(JointState, f'/{self.rid}/arm/joint_states', 10)
        # 속도 명령 -> pinky_driver(직접 주행·회전·정지)
        self.pub_cmd = self.create_publisher(Twist, f'/{self.rid}/cmd_vel', 10)
        # [수정 2026-12-17] 작업 지시 71(T-134): 주행 허용 신호 -> pinky_driver.
        # 깊이 1(밀린 옛 값을 남기지 않음). 드라이버의 끊김 시간보다 조금 짧게
        # 자기 멈춤을 봄
        self.pub_ok = self.create_publisher(Bool, f'/{self.rid}/drive_ok', 1)
        self.ok_gap = p('drive_ok_timeout', 0.8).value - 0.1
        # 통행 허가(EVENT QoS) 구독
        self.create_subscription(TrafficGrant, '/fms/traffic_grant', self._grant, QOS, callback_group=cb)
        # 관제 생존 신호·비상 정지 목록 구독
        self.create_subscription(FleetHeartbeat, '/fms/heartbeat', self._heartbeat, 10, callback_group=cb)
        # 라이다: 앞뒤 정지 검사용(경량 시뮬은 구독 안 함)
        if self.drive != 'kinematic':
            self.create_subscription(LaserScan, f'/{self.rid}/scan', self._scan, qos_profile_sensor_data, callback_group=cb)
        # [수정 2026-12-17] 작업 지시 81(T-137): 다른 로봇의 위치는 관제의
        # 화면용 상태에서 읽음(로봇끼리는 토픽을 듣지 못함, T-38). 켰을 때만
        # 구독하고, 놓친 값은 다시 받지 않음(0.25초마다 새로 옴)
        if self.person_stop:
            self._load_known(g)
            self.create_subscription(
                String, '/fms/state', self._fleet_state,
                QoSProfile(depth=1,
                           reliability=ReliabilityPolicy.BEST_EFFORT,
                           history=HistoryPolicy.KEEP_LAST),
                callback_group=cb)
        # [수정 2026-12-17] 작업 지시 82(T-140): 충격 감지용 IMU(pinky_imu)
        if self.guard is not None:
            if self.measured_map:
                self._load_walls(g)
            self.create_subscription(Imu, f'/{self.rid}/imu_raw', self._imu,
                                     10, callback_group=cb)
        # 안내 중인 손님의 동행 추적 결과(central_control)
        self.create_subscription(GuestTrack, '/frybot/guest_track',
                                 self._guest_track, 10, callback_group=cb)
        # [수정 2026-11-17] UR-17, 19: 서빙 팔의 상태·오류 보고
        self.pub_arm_status = self.create_publisher(
            ArmStatus, '/fleet/arm_status', 20)
        # [수정 2026-12-11] 작업 지시 47 D(T-110): 팔 구동부(실물·대역)가
        # 내는 상태. arm_link_msg: 마지막 보고, arm_link_t: 받은 시각(monotonic,
        # None = 받은 적 없음)
        self.arm_link_msg, self.arm_link_t = None, None
        self.create_subscription(
            ArmStatus, f'/{self.rid}/serving_arm/status', self._arm_link_in,
            10, callback_group=cb)
        # n2: 진행 중인 Nav2 구간. key=(pv, 구간), state=ACTIVE/SUCCEEDED/
        # FAILED, handle=목표 핸들, t_fail=실패 시각, fails·fail_key=같은
        # 노드 연속 실패, turning=회전 중 key, direct=직접 주행 노드,
        # try_*=15초 무진행 감시, goal_fk=보낸 목표 노드
        self.n2 = dict(key=None, state='', handle=None, t_fail=0.0, fails=0, fail_key=None, turning=None, direct=None, try_fk=None,
                       try_t0=0.0, try_pos=(0.0, 0.0), goal_fk=None)
        # docks by node position; dk = state of the docking approach in progress
        self.docks = {(round(d['x'], 3), round(d['y'], 3)): d for d in docks().values()}
        # [프로토A+ 2026-12-10] 조리대 마커 도킹 연결(기본 켜짐, 환경변수
        # MARKER_DOCK=0 으로 끔). 경로가 [.., A1|B1, D1_IN, D1_STOP]
        # 로 끝나고 A1|B1 에 도착하면, 나머지 구간(D1_IN, D1_STOP, 후진 도킹) 대신 사용자의 마커 도킹 프로그램
        # (aruco_dock_counter.py, /<로봇>/dock/cmd 에 'dock 29', /<로봇>/dock/state 로 결과)을 실행한다. 아니면 원래 동작.
        # [수정 2026-12-15] 팀 저장소 반영(Hyunwoo0908, PR #27):
        #   마커 도킹 기본 켜짐(MARKER_DOCK 기본 0 → 1)
        # 기본 켜짐. MARKER_DOCK=0 으로 끈다
        self.md_on = os.environ.get('MARKER_DOCK', '1') == '1'
        self.md_id = int(os.environ.get('MARKER_DOCK_ID', '29'))
        self.md_last = os.environ.get('MARKER_DOCK_NODE', 'D1_STOP')
        self.md_from = set(os.environ.get('MARKER_DOCK_FROM', 'A1,B1').split(','))
        # [수정 2026-12-17] 작업 지시 72: 조리대 대기 줄이 있는 지도(v08)는
        # A1·B1 이 아니라 도킹 시작 노드(D1_IN)에 온 뒤에만 도킹을 시작하고,
        # 실패하면 원래 이동으로 넘기지 않음. 대기 자리(N1·N2)에 닿으면 그
        # 노드를 보고 기다림. 줄이 없는 지도는 전과 같음
        queue = g.queue or {}
        self.md_in = queue.get('approach', '')
        self.queue_spots = {
            n: math.atan2(g.nodes[self.md_in][1] - g.nodes[n][1],
                          g.nodes[self.md_in][0] - g.nodes[n][0])
            for n in queue.get('spots', ())}
        self.faced_gh = None  # 대기 자리에서 이미 돌아 본 경로
        # [수정 2026-12-21] 작업 지시 93: 입구에서 손님을 볼 방향(rad, 지도의
        # stations.greet_yaw_deg). None 이면 입구에서 돌지 않음
        self.greet_yaw = g.greet_yaw
        self.greet_node = g.resolve('ENTRANCE')
        self.road = g  # [수정 2026-12-21] 작업 지시 94: 옆 홈 판단에 씀
        self.md_timeout = float(os.environ.get('MARKER_DOCK_TIMEOUT', '120'))
        self.md_state, self.md_skip_gh, self.md_out_gh = '', None, None   # md_out_gh: 충전대 후진 출차를 이미 한 경로
        # [수정 2026-12-17] 작업 지시 69(C-01): 이번 도킹이 마지막으로 하던
        # 단계, 벽 앞에서 끊겨 이어 가지 못한 도킹인지
        self.md_phase, self.md_cut = '', False
        self.md_moved_m = float(os.environ.get('MARKER_DOCK_MOVED_CM', '15')) / 100.0   # 이보다 움직였으면 '움직인 뒤 실패'
        self.md_moved_rad = math.radians(float(os.environ.get('MARKER_DOCK_MOVED_DEG', '15')))
        # 충전대(대기 자리) 마커 전진 주차: 경로가 [.., A5, H3] / [.., C3, H2] / [.., B5, H1] 로 끝나고 앞 노드에 도착하면
        # 벽 쪽(맵 방향 MARKER_DOCK_CHARGER_YAW_DEG, 기본 0)으로 돌린 뒤
        # dock <마커> 로 정면 전진 주차.
        # [수정 2026-12-17] 충전소 후진 도킹 삭제(사용자 결정, T-133): 실측
        # 지도의 충전소(홈이면서 도크인 노드)에는 마커 주차로만 들어감.
        # MARKER_DOCK=0 이나 MARKER_DOCK_CHARGERS='' 면 앞 노드에서 서서
        # 경로를 돌려줌(전에는 후진으로 들어갔음)
        self.chargers = (
            {d['name'] for d in docks().values()}
            & set(profile(g.map_id)['homes']) if self.measured_map else set())
        self.md_chg = {}
        for it in os.environ.get('MARKER_DOCK_CHARGERS', 'H3:A5:5,H2:C3:6,H1:B5:10').split(','):
            if it.strip():
                h, pre, mid = it.strip().split(':')
                self.md_chg[h] = (pre, int(mid))
        self.md_chg_yaw = math.radians(float(os.environ.get('MARKER_DOCK_CHARGER_YAW_DEG', '0')))
        self.md_turn_timeout = float(os.environ.get('MARKER_DOCK_TURN_TIMEOUT', '20'))
        if self.md_on:
            # [수정 2026-12-16] 작업 지시 64, T-127: 전역 /dock/cmd·state 를
            # 로봇별로 나눔(전에는 명령 하나에 여러 로봇이 함께 움직였음)
            self.md_pub = self.create_publisher(
                String, f'/{self.rid}/dock/cmd', 10)
            self.create_subscription(
                String, f'/{self.rid}/dock/state', self._md_cb, 10,
                callback_group=cb)
            self.get_logger().info(f'{self.rid}: marker dock hook ON (marker {self.md_id}, from {sorted(self.md_from)} '
                                   f'-> {self.md_last}, timeout {self.md_timeout:.0f} s)')
        # [수정 2026-11-26] 후진 도킹(사용자 결정 방안 다: 모든 도크 후진).
        # 실측 지도는 기본 True(도크에 뒤로 들어감, 도킹 서버 dock_backwards 도
        # navigator.py 가 실측 지도에서 true), 가상 매장(proto)의 마커 도크는
        # 앞 카메라로 마커를 보므로 False(예전대로 전진). 도크의 yaw_deg 는
        # 두 경우 모두 도킹한 로봇이 향하는 방향
        # [수정 2026-11-26] 2단계 보완: 기본값을 지도의 roadmap.json
        # "dock_backwards"(없으면 실측 지도 true)에서 읽음. v04·v05 는 false
        self.dock_backwards = p(
            'dock_backwards',
            map_dock_backwards(g.map_id) if self.measured_map
            else False).value
        self.use_docking = p('docking', True).value          # false: Nav2 segment + heading trim only
        self.yaw_tol = p('dock_yaw_tolerance', 0.012).value  # rad, heading error left after the trim
        self.trim_w = p('dock_trim_speed', 0.15).value       # rad/s, slowest turn of the trim (above the motor deadband)
        # [수정 2026-11-20] 마무리 회전(trim) 시간 제한(초, 0 = 제한 없음).
        # 마커 없는 도크는 AMCL 방향으로 판정해, 흔들림이 허용 오차를 넘나들면
        # 회전이 끝나지 않고 다음 작업(LOAD)도 시작되지 않았음
        self.trim_timeout = p('dock_trim_timeout', 6.0).value
        # dk: 도킹 상태. stage=start/align/turn/docking/drive/settle/trim,
        # state=도킹 서버 결과, handle=목표 핸들, marker=찾을 마커 ID(-1 없음)
        self.dk = dict(key=None, stage='', state='', handle=None, marker=-1)
        # (dock yaw in odom frame, monotonic time, map x, map y)
        self.det = None
        # Nav2 구동일 때만: 도킹·구간 주행 액션, 속도 제한, 코스트맵 비우기
        if self.drive == 'nav2':
            # 도킹 서버 액션(Nav2 docking_server)
            self.dock_cli = ActionClient(self, DockRobot, f'/{self.rid}/dock_robot', callback_group=cb)
            # 찾을 마커 ID -> aruco_dock_detector(0.5초마다 재발행)
            self.pub_dock_target = self.create_publisher(Int32, f'/{self.rid}/dock_target', 5)
            # 검출된 도크 자세(오도메트리 프레임, _detected)
            self.create_subscription(PoseStamped, f'/{self.rid}/detected_dock_pose', self._detected, 5, callback_group=cb)
            self.create_timer(0.5, lambda: self.pub_dock_target.publish(Int32(data=self.dk['marker'])), callback_group=cb)
            # 구간 주행 액션(NavigateToPose)
            self.nav2 = ActionClient(self, NavigateToPose, f'/{self.rid}/navigate_to_pose', callback_group=cb)
            # 안내 속도 제한(_set_speed_limit)
            self.pub_limit = self.create_publisher(SpeedLimit, f'/{self.rid}/speed_limit', 10)
            # [수정 2026-11-17] UR-03: 구간에 쓸 Nav2 제어기 선택
            # (bt_navigator 의 ControllerSelector 가 받음, 마지막 값 유지)
            self.pub_controller = self.create_publisher(
                String, f'/{self.rid}/controller_selector',
                QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self._limit = None  # 마지막 속도 제한(None = 없음)
            # 지역 코스트맵 비우기 서비스
            self.clear_local = self.create_client(ClearEntireCostmap, f'/{self.rid}/local_costmap/clear_entirely_local_costmap',
                                                  callback_group=cb)
        # odom: 오도메트리 자세(x, y, yaw), have_truth: 위치를 받은 적 있음
        self.odom, self.have_truth = (0.0, 0.0, 0.0), False
        # [수정 2026-11-17] T-25: 실측 지도를 경량 시뮬(drive=kinematic)로
        # 돌리면 위치 추정원이 없어 상태 보고가 나가지 않았음. 자세를 직접
        # 움직이므로 그 값을 참값으로 봄. 실기기(drive=nav2)는 해당 없음
        if self.drive == 'kinematic' and self.measured_map:
            self.have_truth = True
        # 실기기: TF(map -> base_frame)를 20 Hz 로 조회해 위치를 받음
        if self.pose_source == 'tf':
            self.tf_buf = Buffer()
            self.tf_listener = TransformListener(self.tf_buf, self)
            # AMCL 초기 자세(_initial_pose, auto_localize 가 씀)
            self.pub_init = self.create_publisher(PoseWithCovarianceStamped, f'/{self.rid}/initialpose', 1)
            self.create_timer(0.05, self._tf_pose, callback_group=cb)
            if not self.measured_map:  # proto 만 2초마다
                self.create_timer(2.0, self._initial_pose, callback_group=cb)
        if self.battery_from_topic:  # 실기기 배터리 토픽
            # [수정 2026-11-17] UR-21: 충전 판정을 위해 값을 기록하며 받음
            self.create_subscription(Float32, battery_topic, self._battery, 5,
                                     callback_group=cb)
        # 오도메트리: 무진행 감시·도킹 방향 계산에 씀
        # [수정 2026-12-11] 작업 지시 48 F(T-118): cmd_vel 주행 삭제
        if self.drive == 'nav2':
            self.create_subscription(Odometry, f'/{self.rid}/odom', self._odom, 20, callback_group=cb)
        # 경로 실행 액션 서버(관제 -> 로봇). 새 목표는 _accepted 에서 선점
        ActionServer(self, NavigateRoute, f'/{self.rid}/navigate_route',
                     execute_callback=self._run_route,
                     goal_callback=lambda g_: GoalResponse.ACCEPT, cancel_callback=lambda g_: CancelResponse.ACCEPT,
                     handle_accepted_callback=self._accepted, callback_group=cb)
        # 팔 작업 액션 서버. 늘 /<robot>/serving_arm/arm_job 으로 전달(받는
        # 쪽은 대역 serving_arm_sim 또는 실물 구동부)
        # [수정 2026-12-01] 작업 지시 24 mobile A-5: _arm_job 래퍼를 지우고
        # _arm_forward 를 직접 씀
        ActionServer(self, ArmJob, f'/{self.rid}/arm_job',
                     execute_callback=self._arm_forward,
                     cancel_callback=lambda g_: CancelResponse.ACCEPT,
                     callback_group=cb)
        # [수정 2026-12-01] 팔 구동부로 넘기는 액션 클라이언트. 늘 만듦(대역
        # serving_arm_sim 도 같은 액션을 받음, 11-20 에는 실물일 때만).
        # 자세 연동은 arm_link(serving_arm:=real)일 때만
        self.arm_cli = ActionClient(
            self, ArmJob, f'/{self.rid}/serving_arm/arm_job',
            callback_group=cb)
        self.arm_link = self.serving_arm == 'real'
        # [수정 2026-11-26] 서빙 팔 자세 연동(serving_arm:=real 일 때만 씀).
        # arm_posture: 실물 팔 자세를 작업 결과로 추적(HOME / REST / UNKNOWN).
        # 기동 때는 충전소 대기 조건대로 HOME(구동부는 기동 때 팔을 움직이지
        # 않음). arm_lock: 팔 구동부에 한 번에 한 목표만(접기·펴기·관제 작업),
        # arm_preempt: 펴기(HOME)를 다른 작업이 끊어야 할 때 True.
        # arm_home_delay: 홈에서 경로가 끝난 뒤 펴기까지 기다리는 시간(초)
        # [수정 2026-12-01] 작업 지시 24 mobile B-9: 필드 이름 arm_pose ->
        # arm_posture(관절값 함수 arm_common.arm_pose 와 이름이 겹쳤음)
        self.arm_posture = 'HOME'
        self.arm_lock = threading.Lock()
        self.arm_preempt = False
        self.arm_home_delay = p('arm_home_delay', 1.0).value
        # 지역 코스트맵 1초 주기 비우기(가상 매장만, _refresh_costmap)
        if self.drive == 'nav2':
            self.create_timer(1.0, self._refresh_costmap, callback_group=cb)
        # Camera Streamer 대역: AI 서버로 UDP JSON 프레임
        self.cam = CameraStreamer(f'{self.rid}_front', host=p('ai_host', '127.0.0.1').value,
                                  port=p('ai_udp_port', 9100).value)
        # 상태 보고 10 Hz, AI 서버로 위치 1 Hz, 팔 상태 2 Hz
        self.create_timer(0.1, self._publish, callback_group=cb)
        # [수정 2026-12-17] 작업 지시 71(T-134): drive_ok 10 Hz. 드라이버가
        # 단조 시계로 재므로 시뮬 시간이 아닌 단조 시계 타이머
        self.create_timer(0.1, self._drive_ok, callback_group=cb,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.create_timer(1.0, lambda: self.cam.send('amr', robot_id=self.rid, x=self.x, y=self.y), callback_group=cb)
        self.create_timer(0.5, self._publish_arm, callback_group=cb)
        # [수정 2026-11-18] P3(D6): 시뮬 전용 입력·출력(/gz/model_poses,
        # /sim/world_state, map -> base TF, 가짜 배터리·바퀴 관절값)은
        # 시뮬 값일 때만 붙는 sim_backend 가 맡음. 실기기(nav2/tf)는 없음
        self.sim = (SimBackend(self, cb, [g.nodes[n] for n in g.home_nodes])
                    if self.drive == 'kinematic' or self.pose_source != 'tf'
                    else None)
        # [수정 2026-11-20] T-49: 실기기 라이다 구동(nav2 + AMCL, 실측 지도)
        # 에서만 붙음. 초기 자세(initial_pose)를 받았거나 auto_localize 가
        # 꺼져 있으면 찾지 않고 마지막 자세 저장만 함
        # [수정 2026-12-17] 작업 지시 80: None 초기화는 last_scan 옆으로 옮김
        if (self.drive == 'nav2' and self.pose_source == 'tf'
                and self.measured_map):
            search = (p('auto_localize', True).value
                      and not p('initial_pose', '').value.strip())
            self.locz = AutoLocalizer(self, cb, g.map_id, search, dict(
                # 맞는 자세의 점수 상한(m). 가짜 스캔(잡음 1~2 cm, 가림
                # 포함) 맞는 자세 0.004~0.019, 틀린 자세 0.012 이상이 나옴.
                # 실측 지도의 벽 오차를 감안해 넉넉히 0.04(실기기 확인 필요)
                max_score=p('localize_max_score', 0.04).value,
                # 모호 판정의 점수 차(m). 가짜 스캔에서 지도가 180 도
                # 대칭인 W3 은 차이 0.002~0.003, 다른 자리는 0.008 이상
                margin=p('localize_margin', 0.006).value,
                # 탐색 시간 상한(s). PC 0.3 s, Pi 4 는 약 10 배로 추정
                budget=p('localize_budget_sec', 30.0).value,
                store_dir=p('pose_store_dir', '~/.frybot/last_pose').value,
                # [수정 2026-11-20] T-50: 저장 자세가 없을 때 모호하면 자기 홈
                # 노드 30 cm 안 후보를 고름(실기기 08 첫 기동 두 대 모두 홈에서
                # 대칭 후보와 4.4·5.5 mm 차이로 AMBIGUOUS)
                home_prior=p('localize_home_prior', True).value,
                # [수정 2026-11-23] T-55: 모호하면 관제 PC 의 천장 카메라
                # (/frybot/spot_check)에 먼저 물음. 없으면 아래 규칙 그대로.
                # 문턱 근거는 scan_match.pick_by_camera(17 A·B 측정)
                camera=p('localize_camera', True).value,
                camera_timeout=p('localize_camera_timeout_sec', 3.0).value,
                # [수정 2026-11-23] T-57: 서비스 발견+응답을 기다리는 상한.
                # 노드(클라이언트) 생성 시각부터 잼. 세 대 동시 기동에서
                # 기동 중 생긴 참가자는 발견에 20~28 s 걸렸음(19-B 진단)
                camera_wait=p('localize_camera_wait_sec', 35.0).value,
                camera_hi=p('localize_camera_hi', 0.15).value,
                camera_lo=p('localize_camera_lo', 0.05).value,
                camera_sep=p('localize_camera_sep', 0.30).value,
                # [수정 2026-11-20] T-50: 서 있을 때 위치 추정 감시·보정
                monitor=p('pose_monitor', True).value,
                # 점검 주기(s). 서 있을 때만, 점수 계산은 1 ms 수준(Pi CPU)
                check_period=p('pose_check_period_sec', 8.0).value,
                # 이 점수(m) 이하면 맞다고 봄. 가짜 스캔에서 맞는 자세 0.005~
                # 0.020(잡음 2 cm·다른 로봇 가림 포함), 25 도·6 cm 틀린 자세
                # 0.049~0.062. 그 사이에서 낮게 잡고, 실제 보정 여부는 아래
                # improve·뚜렷함 조건이 정함
                check_score=p('pose_check_score', 0.012).value,
                # 새 자세가 이만큼(m) 넘게, 그리고 0.6 배 이하로 좋아야 보정
                improve=p('pose_fix_improve', 0.005).value,
                # 보정 뒤 다음 보정까지 최소 간격(s)
                fix_interval=p('pose_fix_interval_sec', 20.0).value,
                # 보정 방향 폭이 이보다 크면 오류 로그로 경고(도)
                warn_yaw_deg=p('pose_fix_warn_deg', 30.0).value))
        self.get_logger().info(f'{self.rid} ready at ({self.x:.2f}, {self.y:.2f}) drive={self.drive}')

    # ------------------------------------------------------------ inputs
    def _grant(self, m):
        # Permissions are kept per plan version and only for the current route or a newer one: versions never repeat
        # (the Task Manager numbers them from a time-based start), so anything older is stale.
        if m.robot_id == self.rid and m.plan_version >= self.pv:
            self.grants[m.plan_version] = max(self.grants.get(m.plan_version, 0), m.granted_index)

    def _heartbeat(self, m):
        """관제 생존 신호를 받는다(관제 재시작 감지, 비상 정지 목록)."""
        if self.hb_session and m.session != self.hb_session:      # the Task Manager restarted: it knows nothing of
            self.grants = {}                                       # our route and holds no locks for it
            self.void = self.cur
            self.get_logger().warn(f'{self.rid}: Task Manager restarted, dropping the current route and permissions')
        # [수정 2026-12-17] 작업 지시 69(R09-15): 다시 이어짐 로그 한 번
        now = time.monotonic()
        if self.hb_lost:
            self.hb_lost = False
            self.get_logger().info(
                f'{self.rid}: 관제 생존 신호 다시 이어짐'
                f'(끊긴 시간 {now - self.hb_t:.1f}초)')
        self.hb_session, self.hb_t = m.session, now
        # [수정 2026-12-17] 작업 지시 82(T-140): 충돌로 스스로 잠근 로봇은
        # 관제가 사고로 등록했다가 풀 때까지 정지(전: 정지 목록만 봄)
        with self.hit_lock:
            self.listed = self.rid in m.estop  # 정지 목록에 이 로봇이 있는지
            estop = self.listed
            if self.guard is not None:
                self.guard.on_beat(m.session, self.listed, now)
                estop = estop or self.guard.locked
            changed, self.estop = estop != self.estop, estop
        if changed:
            self.get_logger().warn(f'{self.rid}: emergency stop {"ON" if estop else "released"}')
            if estop and self.drive != 'kinematic':
                self.pub_cmd.publish(Twist())
        # [수정 2026-12-17] 작업 지시 71(T-134): 정지·해제를 바로 알림
        if changed:
            self._drive_ok()

    # [수정 2026-12-17] 작업 지시 82(T-140): 아래 셋은 신규
    def _make_guard(self, mode: str, impact: float, near: float,
                    window: float, **levels) -> CollisionGuard | None:
        """충돌 감지를 만든다. 끔이면 None.

        Args:
            mode: collision_mode.
            impact: 기록할 크기(m/s^2).
            near: 부딪힌 물체로 볼 거리(m).
            window: 앞뒤로 볼 시간(초).
            **levels: 세기와 넘어짐 기준(CollisionGuard 의 같은 이름).

        Raises:
            ValueError: 모르는 collision_mode.
            OSError: 몸체 크기(nav2_store.yaml)를 못 읽을 때.
        """
        if mode == 'off':
            return None
        shape = footprint(os.path.join(
            get_package_share_directory('frybot_mobile'), 'config',
            'nav2_store.yaml'))
        return CollisionGuard(mode, shape, self.lidar_yaw, impact, near,
                              window, **levels)

    # [수정 2026-12-17] 작업 지시 85(T-149): 아래 둘은 신규
    def _load_walls(self, g: Graph) -> None:
        """충돌 확인에 쓸 지도 벽을 읽는다. 못 읽으면 벽도 물체로 본다."""
        try:
            self.walls = KnownFront(self.rid, profile(g.map_id)['yaml'],
                                    self.guard.shape, self.known_tol)
        except (OSError, KeyError, ValueError) as e:
            self.get_logger().warning(
                f'{self.rid}: 지도 벽을 읽지 못해 충돌 확인에서 벽도 물체로 '
                f'봄: {e}')

    def _wall_test(self) -> Callable[[float, float], bool] | None:
        """로봇 기준 점이 지도 벽인지 보는 함수. 위치를 모르면 None."""
        if self.walls is None or self._loc_lost():
            return None
        pose = (self.x, self.y, self.yaw)
        return lambda u, v: self.walls.wall_at(u, v, pose)

    def _imu(self, m: Imu) -> None:
        """가속도로 충격을 본다. stop 모드면 관제를 기다리지 않고 선다."""
        # 시작 자리에 놓는 동안(위치를 잡기 전)의 충격은 보지 않음
        if self.measured_map and not self.have_truth:
            return
        a, w = m.linear_acceleration, m.angular_velocity
        with self.hit_lock:
            # [수정 2026-12-17] 작업 지시 85(T-149): 회전도 넘김
            hit = self.guard.on_imu(
                (a.x, a.y, a.z), time.monotonic(),
                time.time(), held=self.estop,
                spin=math.hypot(w.x, w.y, w.z), turn=self.odom_turn)
            if hit is None:
                return
            # 서면 주행 상태가 바뀌므로 충격 때의 상태를 남김
            self.hit_where = f'상태 {self.nav_state}, 노드 {self.node_id}'
            if hit.lock:
                self.estop = True
        if hit.lock:
            if self.drive != 'kinematic':
                self.pub_cmd.publish(Twist())
            self._drive_ok()
        self._hit_step()

    def _hit_step(self) -> None:
        """판정이 끝난 충격을 기록한다(0.1초마다와 충격 직후)."""
        with self.hit_lock:
            hit = self.guard.step(time.monotonic(), self._wall_test())
        if hit is None:
            return
        act = ('세움' if hit.lock else '기록만(관제가 세운 중)'
               if self.estop else '기록만')
        self.get_logger().error(
            f'{self.rid}: 충돌 판정 {hit.text()} {hit.note()} {act}, '
            f'{self.hit_where}')

    # [수정 2026-12-17] 작업 지시 71(T-134): 신규
    def _drive_ok(self) -> None:
        """움직여도 되는지를 drive_ok 로 낸다(10 Hz, 정지가 바뀐 때도).

        관제 신호가 살아 있고 비상 정지가 아니며 주행 반복문이 돌 때만
        True. 이 프로세스나 주행 반복문이 굳었다 풀린 것을 알면 잠시 False 로
        두어, 주행 쪽이 남은 Nav2 목표와 도킹을 끊고 다시 시작하게 한다.
        위치를 잃은 경우(WAIT_LOC)는 넣지 않는다(손으로 옮기는 절차).
        """
        now, loop_t = time.monotonic(), self.loop_t
        why = ''
        if self.ok_t is not None and now - self.ok_t > self.ok_gap:
            why = f'제어기가 {now - self.ok_t:.1f}초 멈춰 있었음'
        elif loop_t is not None and now - loop_t > DRIVE_LOOP_STALL:
            why = f'주행 반복문이 {now - loop_t:.1f}초째 돌지 않음'
        self.ok_t = now
        if why:
            self.hold_until = now + DRIVE_HOLD
            if not self.held:
                self.held = True
                self.get_logger().error(f'{self.rid}: {why}: 바퀴를 막음')
        elif self.held and now >= self.hold_until:
            self.held = False
            self.get_logger().info(f'{self.rid}: 다시 돌아 바퀴 막음을 풂')
        ok = (self._fms_fresh() and not self.estop
              and now >= self.hold_until)
        if ok and not self.ok_now:
            self.ok_ready = now + DRIVE_LEAD
        self.ok_now = ok
        self.pub_ok.publish(Bool(data=ok))
        # 앞서 죽은 제어기가 시킨 도킹이 남아 있으면 이어 가지 않게 한 번 세움
        if (self.md_on and not self.dock_told
                and self.md_pub.get_subscription_count()):
            self.dock_told = True
            if self.cur is None:
                self.md_pub.publish(String(data='stop'))

    def _fms_alive(self) -> bool:
        """움직여도 되는지: 관제 신호가 살아 있고 바퀴 막음이 풀린 뒤."""
        # [수정 2026-12-17] 작업 지시 71(T-134): drive_ok 를 먼저 켠 다음 움직임
        return (self._fms_fresh() and (self.ok_now or self.estop)
                and time.monotonic() >= max(self.ok_ready, self.hold_until))

    def _fms_fresh(self) -> bool:
        """관제 생존 신호가 fms_timeout 안에 왔는지(0 이하면 항상 True)."""
        # [수정 2026-12-17] 작업 지시 69(R09-15): 벽시계 -> 단조 시계
        return self.fms_timeout <= 0 or (
            self.hb_t is not None
            and time.monotonic() - self.hb_t <= self.fms_timeout)

    # [수정 2026-12-17] 작업 지시 69(R09-15): 신규. 주행 중이 아니어도 봄
    def _fms_log_lost(self) -> None:
        """생존 신호가 끊기면 로그를 한 번 남긴다(_publish 가 10 Hz 로 부름)."""
        # [수정 2026-12-17] 작업 지시 71(T-134): 바퀴 막음은 빼고 신호만 봄
        if self.hb_t is None or self.hb_lost or self._fms_fresh():
            return
        self.hb_lost = True
        self.get_logger().warn(
            f'{self.rid}: 관제 생존 신호가 {self.fms_timeout:g}초 넘게 끊김')

    def _scan(self, m):
        """Nearest lidar return in the 50 deg sector behind the robot (for backing out of the way). Only evaluated
        while the robot is about to reverse or reversing: the scan arrives at 10 Hz and the Pinky's CPU is busy.
        앞쪽 구역(T-46, 도킹·막다른 곳 출구)도 필요할 때 같은 스캔에서
        평가함."""
        # [수정 2026-12-17] 작업 지시 80: 위치 찾기·감시에도 같은 스캔을 넘김
        # (예전에는 auto_localize 가 /scan 을 한 번 더 구독함)
        if self.locz is not None:
            self.locz.scan = m
        # [수정 2026-11-20] T-46: 앞쪽 구역도 같은 스캔에서(필요할 때만)
        now = time.monotonic()
        # [수정 2026-11-27] T-63: 막힘 뒤 물러나기(_band_min)용으로 보관
        self.last_scan, self.last_scan_t = m, now
        # [수정 2026-12-17] 작업 지시 82(T-140): 충돌 확인용으로 1초 모음
        if self.guard is not None:
            with self.hit_lock:
                self.guard.on_scan(m, time.monotonic())
        if now <= self.front_wanted:
            self.front, self.front_t = self._front_min(m), now
        if now > self.rear_wanted:
            return
        rear = math.pi - self.lidar_yaw  # 로봇 뒤쪽의 스캔 각도
        best = float('inf')
        for i, r in enumerate(m.ranges):
            # 0.06 m 미만(자기 몸·무효)은 빼고 뒤쪽 +-0.44 rad(약 25도)
            if 0.06 <= r < best and abs(wrap(m.angle_min + i * m.angle_increment - rear)) <= 0.44:
                best = r
        self.rear, self.rear_t = best, time.monotonic()

    # [수정 2026-11-20] T-46: 신규
    def _front_min(self, m: LaserScan) -> float:
        """로봇 앞 직사각형 구역에서 가장 가까운 점의 앞 방향 거리.

        Args:
            m: 라이다 스캔.

        Returns:
            라이다 기준 앞 방향 거리(m). 구역에 점이 없으면 inf.
        """
        best = float('inf')
        for i, r in enumerate(m.ranges):
            if not 0.06 <= r < 1.0:              # 자기 몸·무효값·먼 점 제외
                continue
            # 로봇 기준 각도(라이다가 lidar_yaw 만큼 돌아 붙음)
            a = wrap(m.angle_min + i * m.angle_increment + self.lidar_yaw)
            if abs(a) > math.pi / 3:  # 앞 +-60도 밖
                continue
            ahead, side = r * math.cos(a), r * math.sin(a)
            if abs(side) <= self.front_half_w and ahead < best:
                best = ahead
        return best

    # [수정 2026-11-20] T-46: 신규
    def _front_clear(self) -> bool | None:
        """앞쪽 라이다 검사 결과를 돌려준다(부를 때마다 스캔 평가를 켬).

        Returns:
            True: 트임(또는 검사 끔). False: front_stop_dist 안에 무엇이
            있음. None: 아직 새 스캔이 없음(검사를 막 켰거나 끊김).
        """
        if self.front_stop <= 0:
            return True
        # [수정 2026-12-17] 작업 지시 76(T-137): 거리 계산을 _front_dist 로
        front = self._front_dist()
        return None if front is None else front >= self.front_stop

    # [수정 2026-12-17] 작업 지시 76(T-137): 신규(_front_clear 에서 나눔)
    def _front_dist(self) -> float | None:
        """앞쪽 띠의 최소 거리를 돌려준다(부를 때마다 스캔 평가를 켬).

        Returns:
            라이다 기준 앞 방향 거리(m, 없으면 inf). None: 새 스캔이 없음.
        """
        now = time.monotonic()
        if now > self.front_wanted:              # 꺼져 있다 다시 켬
            self.front_since = now
        self.front_wanted = now + 2.0
        if self.front is None or self.front_t < self.front_since \
                or now - self.front_t > 1.0:
            return None
        return self.front

    # [수정 2026-12-17] 작업 지시 81(T-137): 아래 셋은 신규
    def _load_known(self, g: Graph) -> None:
        """지도 벽과 몸체 크기를 읽는다. 못 읽으면 모두 사람으로 본다."""
        try:
            self.known = KnownFront(
                self.rid, profile(g.map_id)['yaml'],
                footprint(os.path.join(
                    get_package_share_directory('frybot_mobile'), 'config',
                    'nav2_store.yaml')),
                self.known_tol, self.known_age)
        except (OSError, KeyError, ValueError, SyntaxError) as e:
            self.get_logger().error(
                f'{self.rid}: 지도나 몸체 크기를 읽지 못해 로봇·벽 앞에서도 '
                f'사람 정지를 함: {e}')

    def _fleet_state(self, m: String) -> None:
        """관제 상태(다른 로봇의 위치)를 받아 둔다."""
        if self.known is not None:
            self.known.on_state(m.data, time.monotonic())

    def _unknown_gap(self, gap: float | None) -> float | None:
        """앞끝에서 로봇도 벽도 아닌 것까지의 거리.

        Args:
            gap: 앞끝에서 가장 가까운 것까지(m). None 은 스캔이 없음.

        Returns:
            person_go_dist 보다 멀면 gap 그대로, 모두 로봇이나 벽이면 inf.
            내 위치나 지도를 모르면 gap(사람으로 봄).
        """
        if gap is None or gap > self.person_go_d or self.known is None \
                or self._loc_lost():
            return gap
        return self.known.unknown(
            self.last_scan, (self.x, self.y, self.yaw), self.lidar_yaw,
            self.front_half_w, self.front_overhang + self.person_go_d,
            time.monotonic()) - self.front_overhang

    # [수정 2026-12-17] 작업 지시 76(T-137): 신규
    def _person_seen_now(self, now: float) -> bool:
        """앞 카메라에 사람이 보이는지(person_lost_sec 안의 깜빡임은 무시).

        추적 값이 끊기면 False 이고 로그를 한 번 남긴다. 안내 중이라 값이
        오지 않는 것은 끊김이 아니다.

        Args:
            now: 단조 시계(초).
        """
        if self.person_t is None or now - self.person_t > self.track_stale:
            guiding = (self.track is not None
                       and time.monotonic() - self.track[3] <= self.track_stale)
            if not guiding and not self.person_warned:
                self.person_warned = True
                self.get_logger().warn(
                    f'{self.rid}: 사람 추적 값(/frybot/guest_track)이 오지 '
                    '않아 사람 감속·정지를 쉼(Nav2 장애물 정지는 그대로)')
            return False
        self.person_warned = False
        return (self.person_seen is not None
                and now - self.person_seen <= self.person_lost)

    # [수정 2026-12-17] 작업 지시 76(T-137): 신규
    def _person_step(self, aligned: bool) -> str:
        """사람 감속·정지 상태를 한 주기 갱신한다.

        Args:
            aligned: 로봇이 구간 방향을 보는지. 제자리 회전 중에는 앞에 벽이
                스쳐도 새로 서지 않는다(서면 회전을 끝내지 못함).

        Returns:
            '' (평소), 'SLOW'(감속), 'STOP'(정지).
        """
        now = time.monotonic()
        # 경로가 바뀌어도 바로 이어지면 유지(정지 시간을 다시 세지 않게)
        mode = self.person_mode if now - self.person_at <= 1.0 else ''
        since, old = self.person_since, mode
        self.person_at = now
        seen = self._person_seen_now(now)
        gap = None                   # 스캔이 없으면 None: 지금 상태를 유지
        if seen or mode:
            front = self._front_dist()
            gap = None if front is None else front - self.front_overhang
        # [수정 2026-12-17] 작업 지시 81(T-137): 정지는 로봇도 벽도 아닌 것
        # (near)만 봄. 감속은 전처럼 무엇이든(gap). 서 있다가 앞의 것이
        # 로봇·벽으로 밝혀지면 person_lost_sec 동안 이어질 때만 풂(위치가
        # 잠깐 맞아떨어진 것으로 출발하지 않게)
        near = self._unknown_gap(gap) if seen else gap
        if mode == 'STOP':
            opened = near is not None and near > self.person_go_d
            if not opened or gap > self.person_go_d:
                self.known_since = None
            elif self.known_since is None:
                self.known_since = now
            if not seen or opened and (
                    self.known_since is None
                    or now - self.known_since >= self.person_lost):
                mode, self.known_since = 'SLOW', None
        elif seen and aligned and near is not None \
                and near <= self.person_stop_d:
            mode, self.known_since = 'STOP', None
        elif mode == 'SLOW':
            if (gap is not None and gap > self.person_clear_d
                    or not seen and now - since >= self.person_lost):
                mode = ''
        elif seen and gap is not None and gap <= self.person_slow_d:
            mode = 'SLOW'
        if mode != old:
            self.person_since = now
            if 'STOP' in (mode, old):
                self.get_logger().info(
                    f'{self.rid}: 사람 정지 '
                    + ('시작' if mode == 'STOP' else '풀림')
                    + f'({old or "평소"} -> {mode or "평소"}), 앞끝에서 '
                    + ('스캔 없음' if gap is None else f'{gap * 100:.1f} cm'))
        self.person_mode = mode
        return mode

    # [수정 2026-11-18] P3: _world(/sim/world_state)는 sim_backend 로 옮김

    # [수정 2026-11-17] 신규 (UR-03): 손님 추적
    def _guest_track(self, m: GuestTrack) -> None:
        """AI 서버가 본 손님의 동행 상태를 받는다 (이 로봇 것만)."""
        if m.robot_id != self.rid:
            return
        # [수정 2026-12-17] 작업 지시 76(T-137): visit_id 0 은 안내 중이
        # 아닐 때의 값. 동행 확인(self.track)에는 섞지 않고 따로 둠
        if m.visit_id == 0:
            if self.person_stop:
                self.person_t = time.monotonic()
                if m.visible:
                    self.person_seen = self.person_t
            return
        self.person_t = self.person_seen = None
        self.track = (m.visit_id, m.visible, m.distance, time.monotonic())
        if m.visible:  # [수정 2026-12-24] T-163
            self.guest_seen = (m.visit_id, time.monotonic())

    # [수정 2026-11-18] P3: _guide_frame(안내 카메라 프레임 대역)은 sim_backend 로
    # 옮김. 실기기 카메라 영상 송신은 아직 없음

    # [수정 2026-12-23] 작업 지시 97(T-156): 신규
    def _guide_turn(self, tx: float, ty: float) -> float:
        """안내 구간을 시작할 때 제자리에서 돌 각도를 구한다.

        안내는 손님을 앞에 두고 후진하므로(5 cm 안의 맞춤 구간은 제외)
        로봇 뒤가 다음 노드를 보게 돈다.

        Args:
            tx: 다음 노드 x(m).
            ty: 다음 노드 y(m).

        Returns:
            돌 각도(rad, 0~pi). 5 cm 안이면 0.
        """
        if math.hypot(tx - self.x, ty - self.y) < 0.05:
            return 0.0
        err = abs(wrap(math.atan2(ty - self.y, tx - self.x) - self.yaw))
        return math.pi - err

    def _guest_away(self, visit_id: int, limit: float,
                    moving: bool = False) -> bool:
        """안내 중인 손님이 따라오지 못하고 있는지 판단한다.

        Args:
            visit_id: 안내 중인 손님 그룹.
            limit: 이 거리(m)보다 멀면 뒤처진 것으로 봄.
            moving: 가는 중이면 True(guest_grace 초까지 놓쳐도 봐줌).

        Returns:
            멈춰서 기다려야 하면 True. 추적 값을 받은 적이 없으면
            guest_track_required 값(기본 False: 확인 없이 진행).
        """
        track = self.track
        if track is None or track[0] != visit_id:
            if not self.track_warned:
                self.track_warned = True
                self.get_logger().warn(
                    f'{self.rid}: no guest tracking for visit {visit_id} '
                    '(/frybot/guest_track): guiding without the follow check'
                    if not self.track_required else
                    f'{self.rid}: no guest tracking for visit {visit_id}: '
                    'waiting')
            return self.track_required
        _, visible, distance, stamp = track
        if time.monotonic() - stamp > self.track_stale:
            return True                    # 추적이 끊김: 손님을 놓친 것으로 봄
        # [수정 2026-12-24] T-163: 가는 중 잠깐 놓친 것은 봐줌(이미 섰거나
        # 마지막 노드에서 확인할 때는 보여야 함)
        if not visible:
            seen = self.guest_seen
            return not (moving and seen and seen[0] == visit_id
                        and time.monotonic() - seen[1] < self.guest_grace)
        return distance > limit

    # [수정 2026-11-17] 신규 (UR-21): 실기기 충전 여부
    def _battery(self, m: Float32) -> None:
        """배터리 잔량(%)을 받고, 서 있는 동안의 값을 기록한다."""
        self.battery = float(m.data)
        now = time.monotonic()
        # 30초 넘게 서 있을 때만 기록(정지 직후 전압 회복 구간 제외)
        if self.idle_since is not None and now - self.idle_since >= 30.0:
            self.batt_hist.append((now, self.battery))
            self.batt_hist = [s for s in self.batt_hist
                              if now - s[0] <= self.charge_window]

    # [수정 2026-11-18] P2: 이름에서 real_ 접두어를 뺌
    def _charging_from_battery(self) -> bool:
        """실기기가 충전 중인지 배터리 잔량의 변화로 추정한다.

        Pinky 는 충전 신호를 따로 내지 않는다. 30초 넘게 서 있는 동안
        잔량이 charge_window_sec 안에 charge_rise_pct 이상 올랐으면 충전 중으로
        본다 (정지 직후 전압이 회복되는 구간은 제외). 임계값은 실기기 확인 필요.
        """
        # [수정 2026-11-18] T-39: 충전대 근처가 아니면 충전 중이 아님
        on_charger = any(math.hypot(self.x - cx, self.y - cy)
                         < self.charger_radius for cx, cy in self.charger_xy)
        if (self.nav_state != 'IDLE' or self.arm_state != 'IDLE'
                or not on_charger):
            self.idle_since, self.batt_hist = None, []
            return False
        if self.idle_since is None:
            self.idle_since = time.monotonic()
        if len(self.batt_hist) < 2:
            return False
        low = min(pct for _, pct in self.batt_hist)
        return self.batt_hist[-1][1] - low >= self.charge_rise

    # [수정 2026-12-11] 작업 지시 47 D(T-110): 신규
    def _arm_link_in(self, m: ArmStatus) -> None:
        """팔 구동부의 상태 보고를 받아 둔다(/<robot>/serving_arm/status)."""
        self.arm_link_msg, self.arm_link_t = m, time.monotonic()

    # [수정 2026-12-11] 작업 지시 47 D(T-110): 신규
    def _arm_link(self) -> tuple[str, str, str, str]:
        """팔 구동부 기준 서빙 팔 상태 (state, job, task_id, error).

        보고를 한 번도 받지 못했으면 ('OFFLINE', '', '', '')(연결 안 됨),
        ARM_STATUS_TIMEOUT_SEC 넘게 끊겼으면 ('OFFLINE', '', '',
        'COMMUNICATION_ERROR')(연결 두절), 아니면 구동부가 보낸 값.
        """
        m, t = self.arm_link_msg, self.arm_link_t
        # [수정 2026-12-24] serving_arm:=virtual 은 끊겨도 대기(IDLE)로 봄
        if self.serving_arm == 'virtual' and (
                m is None or t is None or m.state == 'OFFLINE'
                or time.monotonic() - t > ARM_STATUS_TIMEOUT_SEC):
            return 'IDLE', '', '', ''
        if m is None or t is None:
            return 'OFFLINE', '', '', ''
        if time.monotonic() - t > ARM_STATUS_TIMEOUT_SEC:
            return 'OFFLINE', '', '', 'COMMUNICATION_ERROR'
        return m.state, m.job, m.task_id, m.error

    def _arm_offline(self) -> bool:
        """서빙 팔을 쓸 수 없는지(연결 안 됨·두절·구동부가 OFFLINE 보고)."""
        return self._arm_link()[0] == 'OFFLINE'

    # [수정 2026-11-17] 신규 (UR-17, 19): 서빙 팔 상태 보고
    # [수정 2026-12-11] 작업 지시 47 D(T-110): 추정(관제가 시킨 작업)
    # 대신 팔 구동부가 보낸 상태를 넘김. 못 받으면 OFFLINE
    def _publish_arm(self) -> None:
        """서빙 팔의 상태를 /fleet/arm_status 로 보낸다(팔 구동부 기준)."""
        if self.measured_map and not self.have_truth:  # 위치 모르면 안 냄
            return
        state, job, task_id, error = self._arm_link()
        self.pub_arm_status.publish(ArmStatus(
            stamp=self.get_clock().now().to_msg(), arm_id=self.rid,
            state=state, job=job, task_id=task_id, error=error))

    def _odom(self, m):
        """오도메트리를 받는다. 위치 원천이 없으면 출발점 기준 추측 항법."""
        self.odom_t = time.monotonic()  # [수정 2026-12-17] 작업 지시 84
        self.odom_turn = m.twist.twist.angular.z  # 작업 지시 85(T-149)
        p, q = m.pose.pose.position, m.pose.pose.orientation
        # 쿼터니언 -> yaw
        self.odom = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        if not self.have_truth and self.pose_source != 'tf':   # no localisation source: dead reckoning from the start
            self.x, self.y, self.yaw = self.spawn[0] + p.x, self.spawn[1] + p.y, self.odom[2]

    def _tf_pose(self):
        """Localisation on the real robot: map -> base_frame from TF (AMCL publishes map -> odom)."""
        # [수정 2026-11-17] D4: 변환의 시각을 확인. AMCL 이나 오도메트리가
        # 죽으면 최신 변환이 오래된 채 남는데, 전에는 그 굳은 위치를 계속
        # 쓰고 보고했음. except 도 TransformException 으로 좁힘
        try:
            tfm = self.tf_buf.lookup_transform('map', self.base_frame, Time())
        except TransformException as err:          # not localised yet
            self.tf_ok = False
            self._note_loc(type(err).__name__)  # [수정 2026-12-17] T-146
            return
        now = self.get_clock().now()  # 노드 시계
        stamp = Time.from_msg(tfm.header.stamp, clock_type=now.clock_type)
        if self.tf_stale > 0 and \
                (now - stamp).nanoseconds / 1e9 > self.tf_stale:
            self.tf_ok = False
            self._note_loc('오래된 변환')  # [수정 2026-12-17] T-146
            return
        t = tfm.transform
        q = t.rotation
        self.x, self.y = t.translation.x, t.translation.y
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.have_truth = self.tf_ok = True  # 새 위치를 받음
        self._note_loc('')  # [수정 2026-12-17] T-146

    # [수정 2026-12-17] 작업 지시 84(T-146): 아래 둘은 신규. 어느 변환이
    # 끊겼는지 남지 않아 실기기의 짧은 위치 오류 원인을 가를 수 없었음
    def _note_loc(self, why: str) -> None:
        """위치 오류가 켜지고 꺼질 때만 한 줄을 남긴다.

        Args:
            why: 위치를 못 쓰는 이유(예외 이름 등). 받았으면 ''.
        """
        # [수정 2026-12-17] T-146 후속: 값을 잠그고 한 번만 읽음. 두 타이머가
        # 겹치면 둘째가 None 을 빼다 TypeError 로 제어기가 끝날 수 있었음
        with self.loc_note_lock:
            since = self.loc_bad_t
            if self.tf_stale <= 0 or bool(why) == (since is not None):
                return
            now = time.monotonic()
            self.loc_bad_t = now if why else None
        odom = ('받은 적 없음' if self.odom_t is None
                else f'{now - self.odom_t:.2f}초 전')
        ages = (f'map->odom {self._tf_age("map", "odom")}, odom->base '
                f'{self._tf_age("odom", self.base_frame)}, '
                f'마지막 odom 수신 {odom}')
        if why:
            self.get_logger().warn(f'{self.rid}: 위치 오류 켜짐({why}): {ages}')
            return
        self.get_logger().info(
            f'{self.rid}: 위치 오류 꺼짐({now - since:.2f}초 만에): {ages}')

    def _tf_age(self, parent: str, child: str) -> str:
        """변환의 나이를 로그용 글로 준다.

        Args:
            parent: 기준 프레임.
            child: 대상 프레임.

        Returns:
            '0.12초' 꼴. 없으면 예외 이름. AMCL 은 시각을 앞당겨 내므로
            map->odom 은 음수일 수 있음.
        """
        try:
            tfm = self.tf_buf.lookup_transform(parent, child, Time())
        except TransformException as err:
            return type(err).__name__
        now = self.get_clock().now()
        stamp = Time.from_msg(tfm.header.stamp, clock_type=now.clock_type)
        return f'{(now - stamp).nanoseconds / 1e9:.2f}초'

    # [수정 2026-11-17] 신규 (D4): 위치 추정을 믿을 수 있는지
    def _loc_lost(self) -> bool:
        """TF 로 위치를 받는 로봇이 지금 위치를 모르는지 판단한다.

        Returns:
            pose_source 가 tf 이고, 위치를 아직 못 받았거나 최신 변환이
            tf_stale_sec 보다 오래됐으면 True. 그 밖(시뮬)에는 항상 False.
        """
        if self.pose_source != 'tf' or self.tf_stale <= 0:
            return False
        return not (self.have_truth and self.tf_ok)

    def _initial_pose(self):
        """Until AMCL answers, tell it where the robot was put down: on its home spot, facing +x (into the store)."""
        if self.have_truth:
            return
        m = PoseWithCovarianceStamped()
        m.header.frame_id, m.header.stamp = 'map', self.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = self.spawn
        m.pose.pose.orientation.w = 1.0
        m.pose.covariance[0] = m.pose.covariance[7] = 0.02 ** 2  # x, y 2 cm
        m.pose.covariance[35] = 0.1 ** 2  # yaw 분산(0.1 rad)
        self.pub_init.publish(m)

    # [수정 2026-11-18] P3: _gz_pose(Gazebo 참값 자세, map -> odom 보정)는
    # sim_backend 로 옮김

    # ------------------------------------------------------------ NavigateRoute (GuideGuest when mode == GUIDE)
    def _accepted(self, gh):
        """새 경로 목표를 cur 로 바꿔(선점) 바로 실행한다."""
        with self.lock:
            self.cur = gh                 # a newer plan pre-empts the running one
        gh.execute()

    # [수정 2026-12-17] 작업 지시 71(T-134): 신규
    def _run_route(self, gh) -> NavigateRoute.Result:
        """경로를 실행하고, 끝나면 주행 반복문 감시를 끈다."""
        try:
            return self._navigate(gh)
        finally:
            self.loop_t = None
            # [수정 2026-12-17] 작업 지시 76(T-137): 어떻게 끝나도 감속을
            # 풂. 바로 이어진 새 경로가 감속 중이면 다음 주기에 다시 검
            if self.person_stop and self.drive == 'nav2' \
                    and self._limit == self.person_speed:
                self._set_speed_limit(None)

    def _navigate(self, gh):
        """NavigateRoute 실행: 허가받은 구간까지만 경로를 따라간다.

        매 주기(dt 0.05초) 비상 정지·선점·위치 추정·관제 생존·허가·손님
        동행·무진행을 확인한 뒤, 구간마다 정밀 도킹 / cmd_vel 직접 주행 /
        Nav2 / 직선 주행 중 하나로 움직인다. 결과 reason: OK, E_STOP,
        FMS_RESTART, CANCELED, PREEMPTED, GUEST_LOST, NO_PROGRESS,
        NAV2_FAILED, MARKER_DOCK_OFF·MARKER_DOCK_FAILED·MARKER_DOCK_TIMEOUT
        (마커 도킹, T-133), DOCK_BLOCKED(도킹 중 라이다로 섰는데 도크까지
        dock_arrive_tol 넘게 남음), DOCK_NO_ENTRY(도크 한 노드 경로, 작업
        지시 30), ARM_BUSY, ARM_*(서빙 팔 접기 실패).
        """
        goal = gh.request
        # route: Waypoint 목록, pv: 경로 번호, guide: 손님 안내(후진·저속)
        route, pv, guide = goal.route, goal.plan_version, goal.mode == 'GUIDE'
        yielding = goal.mode == 'YIELD'  # 비켜 서는 경로
        rev, back_streak, yield_rev = {}, True, None   # segment index -> drive in reverse
        self.pv, self.task_id = pv, goal.task_id
        self.grants = {k: v for k, v in self.grants.items() if k >= pv}      # drop permissions of older routes
        res = NavigateRoute.Result(plan_version=pv)
        # route[0] 에서 1.2 cm 안이면 0번 노드에 이미 도착, 아니면 -1
        reached = 0 if route and math.hypot(route[0].x - self.x, route[0].y - self.y) < 0.012 else -1
        # [수정 2026-11-20] T-42(2차): 막다른 노드에서 나가는 경로는 그 노드에
        # 다시 자리 잡지 않음(다음 구간이 실제 자세에서 바로 출발)
        if (reached < 0 and len(route) > 1
                and route[0].node_id in self.dead_ends
                and (math.hypot(route[0].x - self.x, route[0].y - self.y)
                     < self.dead_end_settle
                     or self._on_lane(route[0], route[1])
                     # 충전대에 마커로 전진 주차해 노드보다 벽 쪽(6 cm 넘게)에 서 있어도 노드로 돌아가지 않고 바로 후진 출차
                     or (self.md_on and self.md_chg and self.drive != 'kinematic' and not guide and not yielding
                         and route[0].node_id in self.md_chg and route[1].node_id == self.md_chg[route[0].node_id][0]
                         and math.hypot(route[0].x - self.x, route[0].y - self.y) < 0.25
                         and abs(wrap(self.yaw - self.md_chg_yaw)) < math.radians(60)))):
            # [수정 2026-11-20] T-44: 선분 옆이면(_on_lane) 막다른 노드로
            # 돌아가 회전하지 않고 출구로 바로 감
            reached = 0
        # [수정 2026-12-21] 작업 지시 93: 입구 한 노드짜리 GUIDE 경로는 제자리
        # 에서 손님 쪽으로 돌라는 뜻. 노드 근처면 다시 맞추러 가지 않음
        greet = (guide and len(route) == 1 and self.greet_yaw is not None
                 and route[0].node_id == self.greet_node)
        if greet and reached < 0 and math.hypot(
                route[0].x - self.x, route[0].y - self.y) <= GREET_NEAR:
            reached = 0
        # [수정 2026-12-21] 작업 지시 94(T-153): 옆 홈을 본 채 후진할 경로는
        # 첫 노드에 다시 맞추러 가며 돌지 않음
        if (yielding and reached < 0 and len(route) > 1 and math.hypot(
                route[0].x - self.x, route[0].y - self.y) <= GREET_NEAR
                and self.road.home_behind(route[0].x, route[0].y,
                                          route[1].x, route[1].y)):
            reached = 0
        keep_back = set()  # 돌면 안 되는 후진 구간
        self.reached = reached  # 상태 보고용
        if reached == 0:
            self.node_id = route[0].node_id
        self._fb(gh, pv, reached, 'ACCEPTED')  # 수락 피드백
        # [수정 2026-12-05] 작업 지시 30 R05-01: 도크로 끝나는 한 노드 경로는
        # 도킹 분기(tgt > 0)를 타지 못해 일반 구간으로 도크에 들어갔음(라이다
        # 정지·DOCK_BLOCKED 판정·도크 방향 맞춤 없음). 도크에서
        # dock_arrive_tol 넘게 떨어져 있으면 움직이지 않고 돌려줌(관제가 도크
        # 앞 노드부터 다시 계획). 이미 도크에 선 경우(같은 노드 재정렬)는 그대로
        # 충전대에 마커로 전진 주차한 로봇은 노드보다 벽 쪽(6 cm 넘게)에 서 있다. 그 노드 한 개짜리 경로(홈 복귀 등)는
        # 이미 도착한 것으로 처리(아래 DOCK_NO_ENTRY 로 돌려보내면 임무가 보류되고 로봇이 배정 불가가 됨)
        if (len(route) == 1 and reached < 0 and self.md_on and self.md_chg and self.drive != 'kinematic'
                and not guide and not yielding and route[0].node_id in self.md_chg
                and abs(wrap(self.yaw - self.md_chg_yaw)) < math.radians(60)
                # 벽 쪽으로 -4 ~ +12 cm, 옆으로 5 cm 안(통로 쪽 노드 앞은 포함하지 않음)
                and -0.04 <= ((self.x - route[0].x) * math.cos(self.md_chg_yaw)
                              + (self.y - route[0].y) * math.sin(self.md_chg_yaw)) <= 0.12
                and abs(-(self.x - route[0].x) * math.sin(self.md_chg_yaw)
                        + (self.y - route[0].y) * math.cos(self.md_chg_yaw)) <= 0.05):
            self.get_logger().info(f'{self.rid}: already parked at {route[0].node_id} (facing the wall, '
                                   f'{math.hypot(route[0].x - self.x, route[0].y - self.y) * 1000:.0f} mm from the node): '
                                   'treating the route as arrived')
            reached = self.reached = 0
            self.node_id, self.drive_error = route[0].node_id, False
        # [수정 2026-12-16] 작업 지시 67 보충 6: 조리대도 같은 예외. 마커로
        # 도킹한 자리가 D1_STOP 에서 9 cm 라 같은 자리의 다음 임무가
        # DOCK_NO_ENTRY 로 보류됐음(실기기 20261216_05)
        if (len(route) == 1 and reached < 0 and self.md_on
                and self.drive != 'kinematic' and not guide and not yielding
                and self._md_counter_parked(route[0])):
            off = math.hypot(route[0].x - self.x, route[0].y - self.y)
            self.get_logger().info(
                f'{self.rid}: already parked at {route[0].node_id} (back to '
                f'the wall, {off * 1000:.0f} mm from the node): treating the '
                'route as arrived')
            reached = self.reached = 0
            self.node_id, self.drive_error = route[0].node_id, False
        if len(route) == 1 and reached < 0:
            off = math.hypot(route[0].x - self.x, route[0].y - self.y)
            if (self.docks.get((round(route[0].x, 3), round(route[0].y, 3)))
                    is not None and off > self.dock_arrive_tol):
                self._stop()
                self.get_logger().error(
                    f'{self.rid}: route is only the dock {route[0].node_id}, '
                    f'{off * 1000:.0f} mm away (> '
                    f'{self.dock_arrive_tol * 1000:.0f} mm): not driving into '
                    'it as an ordinary segment, giving the route back '
                    '(DOCK_NO_ENTRY)')
                self.nav_state = 'IDLE'
                res.reached_index, res.reason = reached, 'DOCK_NO_ENTRY'
                gh.abort()
                return res
        # [수정 2026-11-26] 서빙 팔 자세 연동: 실물 팔이 작업 중이면 경로를
        # 시작하지 않음(관제도 순서를 지키지만 로봇 쪽에서도 막음)
        # [수정 2026-12-01] 실물 팔 자세 연동일 때만(arm_link)
        if self.arm_link and self.arm_state != 'IDLE':
            self.get_logger().error(
                f'{self.rid}: arm job {self.arm_state} running, route refused')
            res.reached_index, res.reason = reached, 'ARM_BUSY'
            gh.abort()
            return res
        # [수정 2026-11-17] UR-03: 안내 경로의 목표 핸들을 둠(동행 확인용)
        # 이 자리는 guide_goal 만 둠. 카메라 프레임은 시뮬에서만 sim_backend
        # 가 보냄
        if guide:
            self.guide_goal, self.track_warned = gh, False
        dt, lost_since = 0.05, None  # 주기(s), 손님 놓친 시각
        tries, rear_since = {}, None     # failed Nav2 attempts per segment / since when the way back is blocked
        pockets = set()                  # segments into a side spot that the route leaves again the way it came
        # [수정 2026-11-20] 막다른 노드에서 뒤쪽으로 나가는 첫 구간(후진)
        dead_exit = set()
        # [수정 2026-12-23] 작업 지시 97(T-156): 안내 중 크게 도는 구간(손님
        # 확인을 미룸), 방향을 본 구간, 미룬 뒤 다음 노드에서 다시 확인한 구간
        big_turn, turn_seen, rechecked = set(), set(), set()
        # [수정 2026-12-23] T-159(사용자 지시): 안내의 첫 구간(입구 ->
        # 첫 노드)은 손님 확인을 미룸. 입구에서 손님을 고정했어도 30 cm
        # 조건에 걸려 출발하지 못하고 GUEST_LOST 로 끝났음. 방문마다 한
        # 번만(첫 노드에 닿은 뒤 다시 받은 경로의 첫 구간은 예전대로 확인).
        # getattr: __init__ 없이 만든 시험용 객체에는 이 값이 없음
        first_free = (guide and len(route) > 1 and goal.visit_id
                      != getattr(self, 'guide_first_visit', None))
        # [수정 2026-11-20] T-44: 무진행 감시
        # [odom x, y, yaw, 시작, 마지막 확인, 구간]
        watch = None
        while rclpy.ok():  # 경로 실행 루프
            self.loop_t = time.monotonic()  # [수정 2026-12-17] T-134
            if gh is self.cur and not gh.is_cancel_requested and (self.estop or gh is self.void):
                # emergency-stop channel, or the Task Manager restarted: stop here and give the route back
                self._stop()
                if self.drive != 'kinematic':
                    self.pub_cmd.publish(Twist())
                res.reached_index, res.reason = reached, 'E_STOP' if self.estop else 'FMS_RESTART'
                self.nav_state = 'IDLE'
                gh.abort()
                return res
            # 관제가 취소했거나 새 경로가 선점함
            if gh is not self.cur or gh.is_cancel_requested:
                self._stop()
                res.reached_index, res.reason = reached, 'CANCELED' if gh.is_cancel_requested else 'PREEMPTED'
                if gh.is_cancel_requested:
                    gh.canceled()
                    self.nav_state = 'IDLE'
                else:
                    gh.abort()
                return res
            # [수정 2026-11-17] D4: 위치를 모르면 움직이지 않음(Nav2 목표와
            # 직접 주행 모두 정지). 도착 판정보다 먼저 봄
            if self._loc_lost():
                self._stop()
                self.nav_state = 'WAIT_LOC'
                time.sleep(dt)
                continue
            # 마지막 노드에 도착: 루프를 나가 성공으로 끝냄
            if reached >= len(route) - 1:
                # [수정 2026-12-23] 작업 지시 97(T-156, 가안 1): 확인을 미룬
                # 구간으로 끝났으면 손님이 다시 보일 때까지(재출발 조건) 섬
                last = len(route) - 1
                if last in big_turn and last not in rechecked:
                    if self._guest_away(goal.visit_id, self.resume_dist):
                        self._stop()
                        if self.nav_state != 'PAUSED_GUEST':
                            self.nav_state = 'PAUSED_GUEST'
                            lost_since = time.monotonic()
                            # [수정 2026-12-24] T-163: 확인 전이므로 앞 노드
                            # 까지만 보고(도착 처리는 성공 결과로)
                            self._fb(gh, pv, reached - 1, 'PAUSED_GUEST')
                        if time.monotonic() - lost_since > self.guest_timeout:
                            res.reached_index, res.reason = (reached - 1,
                                                             'GUEST_LOST')
                            self.nav_state = 'IDLE'
                            gh.abort()
                            return res
                        time.sleep(dt)
                        continue
                    rechecked.add(last)
                # [수정 2026-12-21] 작업 지시 93: 손님 쪽으로 돌고 끝냄. 정지·
                # 취소는 반복 처음의 확인이, 관제 끊김은 _md_turn 이 다룸
                if greet:
                    why = self._md_turn(gh, self.greet_yaw, dt,
                                        GREET_TURN_SEC)
                    if why == 'STOPPED':
                        continue
                    if why:
                        self.get_logger().warn(
                            f'{self.rid}: 입구에서 손님 쪽으로 다 돌지 못함'
                            f'({why}): 그대로 인사함')
                    break
                # [수정 2026-12-17] 작업 지시 72: 대기 자리에서는 차례가 되면
                # 바로 들어가도록 도킹 시작 노드를 보고 나서 도착으로 끝냄
                if (route[-1].node_id in self.queue_spots
                        and self.faced_gh is not gh and self._fms_alive()):
                    why = self._md_turn(
                        gh, self.queue_spots[route[-1].node_id], dt)
                    if why != 'STOPPED':
                        self.faced_gh = gh
                    if why and why != 'STOPPED':
                        self.get_logger().warn(
                            f'{self.rid}: {route[-1].node_id} 에서 '
                            f'{self.md_in} 쪽으로 돌지 못함({why}): 그대로 '
                            '기다림')
                    continue
                break
            tgt = reached + 1  # 다음 목표 인덱스
            if not self._fms_alive():                             # central control silent: do not move on our own
                self._stop()
                if self.drive != 'kinematic':
                    self.pub_cmd.publish(Twist())
                self.nav_state = 'WAIT_FMS'
                time.sleep(dt)
                continue
            # [수정 2026-11-26] 서빙 팔 자세 연동: 실물 팔이 rest 가 아니면
            # 움직이기 전에 접음(REST). 비상 정지·취소·선점이면 접기를 끊고
            # 위의 확인으로 돌아감. 접기에 실패하면(ARM_OFFLINE·ARM_TIMEOUT
            # 등) 출발하지 않고 그 사유로 경로를 돌려줌(관제가 임무를 보류)
            # [수정 2026-12-01] arm_cli 는 늘 있으므로 arm_link 로 가림
            if self.arm_link and self.arm_posture != 'REST':
                self._stop()
                self.nav_state = 'ARM_FOLD'
                self.loop_t = None  # [수정 2026-12-17] T-134: 서서 기다림
                why = self._arm_call(
                    ARM_REST_JOB, lambda: (self.estop or gh is not self.cur
                                           or gh.is_cancel_requested))
                if why in ('OK', 'STOPPED'):
                    continue
                self.get_logger().error(
                    f'{self.rid}: could not fold the arm before driving '
                    f'({why}), giving the route back')
                self.nav_state = 'IDLE'
                res.reached_index, res.reason = reached, why
                gh.abort()
                return res
            if tgt > 0 and tgt > self.grants.get(pv, 0):          # wait for the traffic permission
                self._stop()
                self.nav_state = 'WAIT_GRANT'
                time.sleep(dt)
                continue
            # [프로토A+ 2026-12-10] 조리대 마커 도킹: A1|B1 에 도착했고 남은 경로가 [D1_IN, D1_STOP] 이면
            # 우리 도킹 프로그램으로 대신한다 (벽 정면 자세로 도착해 있어야 함)
            # 충전대(H1~H3)에서 출발: 벽을 보고 서 있으면(전진 주차 자세) 제자리 회전 없이 앞 노드(A5·C3·B5)까지 곧게 후진
            # [수정 2026-12-17] T-133: 충전소를 중간에 들렀다 나오는 경로(다른
            # 로봇을 먼저 보냄)도 마커로 들어가 벽을 보므로 같이 후진해 나옴
            leave = route[tgt - 1] if tgt >= 1 else None
            if (leave is not None and self.md_on and self.md_chg
                    and self.drive != 'kinematic'
                    and (tgt > 1 or not guide and not yielding)
                    and self.md_out_gh != (gh, tgt)
                    and leave.node_id in self.md_chg
                    and route[tgt].node_id == self.md_chg[leave.node_id][0]
                    and math.hypot(leave.x - self.x, leave.y - self.y) < 0.25
                    and abs(wrap(self.yaw - self.md_chg_yaw)) < math.radians(60)):
                # 이 구간에서는 한 번만(앞 노드가 H 에서 25 cm 안이라 다시
                # 걸리지 않게)
                self.md_out_gh = (gh, tgt)
                why = self._md_back_out(gh, route[tgt], dt)
                if why == 'STOPPED':
                    continue
                if why:
                    self._stop()
                    self.nav_state, self.drive_error = 'IDLE', True
                    res.reached_index, res.reason = reached, why
                    gh.abort()
                    return res
                reached = self.reached = tgt                      # 앞 노드 도착으로 처리(노드에 옆 오차가 조금 있어도 그 노드로 다시 맞추지 않음)
                self.node_id, self.drive_error = route[tgt].node_id, False
                self._fb(gh, pv, reached, 'MOVING')
                continue
            # [수정 2026-12-17] 작업 지시 84(T-144): 나오다 선 로봇의 새 경로는
            # 앞 노드(route[0])부터라 위에 걸리지 않고, Nav2 로 가며 돌아서
            # 매장 쪽을 봤음. 벽을 본 채 그 사이에 있으면 마저 후진
            if (tgt == 0 and self._md_out_left(route[0])
                    and self.md_out_gh != (gh, tgt)):
                self.md_out_gh = (gh, tgt)
                why = self._md_back_out(gh, route[0], dt)
                if why == 'STOPPED':
                    continue
                if why:
                    self._stop()
                    self.nav_state, self.drive_error = 'IDLE', True
                    res.reached_index, res.reason = reached, why
                    gh.abort()
                    return res
                reached = self.reached = 0
                self.node_id, self.drive_error = route[0].node_id, False
                self._fb(gh, pv, reached, 'MOVING')
                continue
            # [수정 2026-12-17] T-133: 충전소 진입은 주행 방식(NORMAL·YIELD·
            # GUIDE)이나 경로 안의 자리와 관계없이 마커 전진 주차뿐.
            # 할 수 없으면 앞 노드에서 서서 경로를 돌려줌(재시도 없음)
            if tgt >= 1 and route[tgt].node_id in self.chargers:
                why = self._charger_dock(gh, route[tgt - 1], route[tgt], dt)
                if why == 'STOPPED':
                    continue
                if why:
                    self._stop()
                    self.nav_state, self.drive_error = 'IDLE', True
                    res.reached_index, res.reason = reached, why
                    gh.abort()
                    return res
                reached = self.reached = tgt
                self.node_id, self.drive_error = route[tgt].node_id, False
                self._fb(gh, pv, reached, 'MOVING')
                continue
            # [수정 2026-12-17] 작업 지시 72: 대기 줄이 있는 지도의 조리대는
            # D1_IN 에서만, 마커로만 들어감(어느 쪽에서 왔든 같음). 할 수
            # 없으면 D1_IN 에서 서서 경로를 돌려줌(관제가 보류하고 알람)
            if (self.md_in and tgt == len(route) - 1 and tgt >= 1
                    and route[tgt].node_id == self.md_last
                    and route[tgt - 1].node_id == self.md_in):
                why = self._counter_dock(gh, route[tgt - 1], route[tgt], dt)
                if why == 'STOPPED':
                    continue
                if why:
                    self._stop()
                    self.nav_state, self.drive_error = 'IDLE', True
                    res.reached_index, res.reason = reached, why
                    gh.abort()
                    return res
                reached = self.reached = tgt
                self.node_id, self.drive_error = route[tgt].node_id, False
                self._fb(gh, pv, reached, 'MOVING')
                continue
            md_id, md_face = None, None
            if (self.md_on and not self.md_in
                    and not guide and not yielding and tgt >= 1):
                if (tgt == len(route) - 2 and route[-1].node_id == self.md_last
                        and route[tgt - 1].node_id in self.md_from):
                    md_id = self.md_id
                    # [수정 2026-12-16] 작업 지시 67 보충 5: 조리대도 먼저 벽
                    # 쪽으로 맞춤(전에는 도착한 방향 그대로 시작. 실기기
                    # 20261216_01 에서 12도 틀어져 시작해 앞 벽을 놓침,
                    # 각도가 원인인지는 확인 필요)
                    md_face = self._md_counter_yaw(route[-1])
                # [수정 2026-12-17] T-133: 충전소는 위의 _charger_dock 이
                # 맡음(실패하면 원래 이동으로 넘기지 않으므로 나눔)
            if md_id is not None and self._md_ready(gh):
                if md_face is not None:                           # 먼저 벽 쪽으로 돌림
                    why = self._md_turn(gh, md_face, dt)
                    if why == 'STOPPED':
                        continue
                    if why:                                       # 돌리지 못함: 팀 원래 도킹으로
                        self.md_skip_gh = gh
                        self.get_logger().warn(f'{self.rid}: could not turn to the wall ({why}): '
                                               f'continuing with the normal docking at {route[-1].node_id}')
                        continue
                p0 = (self.x, self.y, self.yaw)                   # 도킹 전 자세(실패 때 움직였는지 판단)
                why = self._marker_dock(gh, dt, md_id, md_face)
                if why == 'OK':
                    reached = self.reached = len(route) - 1
                    self.node_id, self.drive_error = route[-1].node_id, False
                    self._fb(gh, pv, reached, 'MOVING')
                    continue                                      # 다음 반복에서 마지막 노드 도착으로 끝남
                if why == 'STOPPED':
                    continue                                      # 비상정지·취소·선점은 반복 처음의 확인이 처리
                # [수정 2026-12-15] 팀 저장소 반영(Hyunwoo0908,
                #   PR #27): 거의 안 움직였으면 원래 이동,
                #   움직였으면 멈춤(전에는 항상 멈춤)
                # 마커 도킹이 실패·시간 초과: 로봇이 거의
                # 움직이지 않았으면(제자리) 팀 원래 이동으로 이어감.
                # 이미 움직였으면(들어가는 중·회전 중 실패) 자세가
                # 어긋나 있어 넘기지 않고 멈춤(오류 보고)
                # [수정 2026-12-17] 작업 지시 69(C-01): 벽 앞에서 끊긴 도킹은
                # 조금 움직였어도 원래 이동(회전)으로 넘기지 않음
                moved = (self.md_cut
                         or math.hypot(self.x - p0[0], self.y - p0[1])
                         > self.md_moved_m
                         or abs(wrap(self.yaw - p0[2]))
                         > self.md_moved_rad)
                if not moved:
                    # 이 임무에서는 다시 시도하지 않음
                    self.md_skip_gh = gh
                    self.nav_state = 'MOVING'
                    self.get_logger().warn(f'{self.rid}: marker dock did not work ({why}) before moving: '
                                           f'continuing with the normal route to {route[-1].node_id}')
                else:
                    self._stop()
                    self.nav_state, self.drive_error = 'IDLE', True
                    res.reached_index, res.reason = reached, why
                    gh.abort()
                    return res
            # [수정 2026-11-17] UR-03: 동행 확인을 추적 토픽 기준으로 바꿈
            # (_guest_away). 멈춤·재출발 거리와 시간 초과는 그대로
            # [수정 2026-12-16] 작업 지시 67: follow_check 가 꺼지면 건너뜀
            # [수정 2026-12-23] 작업 지시 97(T-156): 크게 도는 구간은 확인을
            # 미룸(서지 않고 시간 초과도 세지 않음). 미룬 구간 다음 노드에서는
            # 한 번 확인이 통과한 뒤에 다음 구간을 봄
            # [수정 2026-12-23] T-159: 첫 노드에 닿으면 이 방문의 첫 구간
            # 미룸을 다 쓴 것으로 적음
            if first_free and reached >= 1:
                self.guide_first_visit, first_free = goal.visit_id, False
            if (guide and tgt > 0 and self.follow_check
                    and tgt not in turn_seen
                    and (tgt - 1 not in big_turn or tgt - 1 in rechecked)):
                turn_seen.add(tgt)
                turn = self._guide_turn(route[tgt].x, route[tgt].y)
                # [수정 2026-12-23] T-159: 첫 구간도 같은 방식으로 미룸
                first = first_free and tgt == 1
                if turn >= GUEST_TURN_SKIP or first:
                    big_turn.add(tgt)
                    why = ('안내 첫 구간' if first
                           else f'{math.degrees(turn):.0f}도 돎')
                    self.get_logger().info(
                        f'{self.rid}: {route[tgt].node_id} 까지 {why}: '
                        '도착할 때까지 손님 확인을 미룸')
            if (guide and tgt > 0 and self.follow_check
                    and tgt not in big_turn):
                limit = self.resume_dist if self.nav_state == 'PAUSED_GUEST' else self.follow_dist
                # SR-007: 손님이 뒤처지면 서서 기다림
                if self._guest_away(goal.visit_id, limit,
                                    self.nav_state != 'PAUSED_GUEST'):
                    self._stop()
                    if self.nav_state != 'PAUSED_GUEST':
                        self.nav_state = 'PAUSED_GUEST'
                        lost_since = time.monotonic()
                        self._fb(gh, pv, reached, 'PAUSED_GUEST')
                    # SR-008
                    if time.monotonic() - lost_since > self.guest_timeout:
                        res.reached_index, res.reason = reached, 'GUEST_LOST'
                        self.nav_state = 'IDLE'
                        gh.abort()
                        return res
                    time.sleep(dt)
                    continue
                # [수정 2026-12-23] 작업 지시 97(T-156): 미룬 구간 다음 노드의
                # 확인이 통과함. 한 주기 쉬고 다음 구간의 회전을 봄
                if tgt - 1 in big_turn and tgt - 1 not in rechecked:
                    rechecked.add(tgt - 1)
                    time.sleep(dt)
                    continue
            # [수정 2026-11-20] T-44: 무진행 감시. 위의 대기(허가·관제·위치·
            # 손님)에서 돌아오면 1초 넘게 비므로 처음부터 다시 잼
            watch, stuck = self._progress_watch(watch, tgt)
            if stuck:
                self._stop()
                self.get_logger().error(
                    f'{self.rid}: no progress toward {route[tgt].node_id} for '
                    f'{self.no_progress_sec:.0f} s (state {self.nav_state}), '
                    'giving the route back (NO_PROGRESS)')
                self.nav_state, self.drive_error = 'IDLE', True
                res.reached_index, res.reason = reached, 'NO_PROGRESS'
                gh.abort()
                return res
            if tgt not in rev:  # 구간 방향을 한 번 정함
                # GUIDE: back up the whole guided leg, facing the guests.  YIELD: back out of the way into the side
                # spot.  NORMAL: when a new plan starts by going back the way we came (paths crossed), back up those
                # first segments instead of turning round in the one-robot-wide aisle.
                err = abs(wrap(math.atan2(route[tgt].y - self.y, route[tgt].x - self.x) - self.yaw))
                # [수정 2026-11-20] 막다른 노드(D1_STOP 등)에 서 있다가 뒤쪽
                # 노드로 나가는 첫 구간은 후진. 실측 지도 Nav2 는 전진 전용이라
                # 벽 앞에서 제자리 회전하다 실패했음(실기기 serve_v04_real_s2)
                # [수정 2026-11-20] T-42(2차): 출구가 뒤쪽이 아니어도(옆·앞)
                # 첫 구간은 cmd_vel 로. 뒤쪽(오차 > 90도)이면 후진
                # [수정 2026-12-21] 작업 지시 94(T-153): 비켜 서기 경로가 옆
                # 홈을 등지는 쪽이면 늘 홈을 본 채 후진. 로봇은 홈이 찼는지
                # 모르므로 비어 있어도 같음
                if yielding and self.road.home_behind(
                        self.x, self.y, route[tgt].x, route[tgt].y):
                    keep_back.add(tgt)
                    rev[tgt] = yield_rev = True
                elif (tgt == 1 and not guide and not yielding
                        and route[0].node_id in self.dead_ends):
                    dead_exit.add(tgt)
                    rev[tgt] = err > math.pi / 2
                # [수정 2026-12-17] T-133: 마커로 들른 충전소에서 나가는 중간
                # 구간은 벽 앞에서 돌지 않고 후진(실기기는 _md_back_out)
                elif tgt > 1 and route[tgt - 1].node_id in self.chargers:
                    rev[tgt] = err > math.pi / 2
                elif math.hypot(route[tgt].x - self.x,
                                route[tgt].y - self.y) < 0.05:
                    rev[tgt] = err > math.pi / 2          # settling onto a node a few cm away: never turn round for it
                elif guide and tgt > 0:
                    rev[tgt] = True
                elif yielding:
                    if yield_rev is None:                 # the first real segment decides: back out if the spot is behind
                        yield_rev = err > math.pi / 2
                    rev[tgt] = yield_rev
                    # [수정 2026-11-26] 후진 도킹: 비켜 서는 곳이 도크이면
                    # 마지막 구간은 후진으로 들어감
                    # [수정 2026-12-17] T-133: 충전소는 위에서 마커로 들어가
                    # 여기에 오지 않음(조리대만 해당)
                    if (self.dock_backwards and tgt == len(route) - 1
                            and (round(route[tgt].x, 3), round(route[tgt].y, 3))
                            in self.docks):
                        rev[tgt] = True
                else:
                    # A side spot the route leaves again the way it came (the planner lets another robot pass
                    # there): back into it, so the robot drives out forwards without turning round twice.
                    if 0 < tgt < len(route) - 1 and route[tgt + 1].node_id == route[tgt - 1].node_id:
                        pockets.add(tgt)
                    # [수정 2026-12-21] 작업 지시 94: 실측 지도의 Nav2 는
                    # 전진만 하므로(아래 nav2_rev) 경량 시뮬도 똑같이 돎
                    rev[tgt] = tgt in pockets or (
                        back_streak and tgt <= 2 and err > 2.1
                        and not self.measured_map)
                    back_streak = rev[tgt]
                # [수정 2026-12-21] 작업 지시 94: 반 바퀴쯤 돌 때 옆 홈을
                # 등지는 쪽으로 돌지 않게 홈 쪽을 먼저 봄(C3 의 ±90도 등)
                # 홈 앞 자리로 들어갈 때 뒤로 가면 등이 홈 로봇에 닿으므로
                # 앞을 보고 들어감(안내는 손님을 앞에 두고 후진하므로 뺌)
                if (rev[tgt] and not guide and tgt not in keep_back
                        and tgt not in dead_exit
                        and self.road.home_behind(
                            route[tgt].x, route[tgt].y, self.x, self.y)):
                    rev[tgt] = False
                    pockets.discard(tgt)
                via = (None if rev[tgt] or tgt in dead_exit or math.hypot(
                    route[tgt].x - self.x, route[tgt].y - self.y) < 0.05
                    else self.road.turn_via(self.x, self.y, self.yaw,
                                            route[tgt].x, route[tgt].y))
                if via is not None:
                    why = self._md_turn(gh, via, dt, GREET_TURN_SEC)
                    if why:
                        rev.pop(tgt)
                    if why and why != 'STOPPED':
                        self.get_logger().error(
                            f'{self.rid}: 옆 홈 앞에서 돌지 못함({why}), '
                            '경로를 돌려줌(NAV2_FAILED)')
                        self.nav_state, self.drive_error = 'IDLE', True
                        res.reached_index, res.reason = reached, 'NAV2_FAILED'
                        gh.abort()
                        return res
                    continue
            # [수정 2026-12-17] 작업 지시 76(T-137): 안내·도킹·비켜 서기·
            # 막다른 곳 출구·후진이 아닌 구간에서만 사람 감속·정지를 봄.
            # 실측 지도의 Nav2 는 대피 자리(pockets) 말고는 전진만 함
            person = ''
            if (self.person_stop and not guide and not yielding
                    and tgt not in dead_exit
                    and not (rev[tgt] and (self.drive == 'kinematic'
                                           or not self.measured_map
                                           or tgt in pockets))
                    and (tgt != len(route) - 1 or tgt == 0
                         or (round(route[tgt].x, 3), round(route[tgt].y, 3))
                         not in self.docks)):
                err = abs(wrap(math.atan2(route[tgt].y - self.y,
                                          route[tgt].x - self.x) - self.yaw))
                person = self._person_step(err < PERSON_ALIGN)
            if person == 'STOP':
                self._stop()
                # Nav2 구간의 15초 무진행과 no_progress 를 처음부터 다시 잼
                self.n2.update(try_fk=None)
                watch = None
                self.nav_state = 'FRONT_BLOCKED'
                if time.monotonic() - self.person_since <= self.person_limit:
                    time.sleep(dt)
                    continue
                # 오래 막음: Nav2 가 막혔을 때와 같은 길로 돌려줌(관제가
                # 기다림 -> 같은 길 -> 우회 순서로 다시 보냄)
                if self.drive == 'nav2':
                    self._blocked_backoff(False, gh)
                self.person_mode = ''
                self.get_logger().error(
                    f'{self.rid}: 사람 때문에 {self.person_limit:g}초 넘게 '
                    f'{route[tgt].node_id} 로 가지 못함, 경로를 돌려줌'
                    '(NAV2_FAILED)')
                self.nav_state, self.drive_error = 'IDLE', True
                res.reached_index, res.reason = reached, 'NAV2_FAILED'
                gh.abort()
                return res
            self.nav_state = 'MOVING'  # 기본 상태
            dock = None  # 도크로 끝나는 구간이면 도크 정보
            # [수정 2026-11-27] T-63: 일반 Nav2 구간이면 그 진행 방향
            # (True = 후진). 도크·직접 주행 구간은 None(물러나기 안 함)
            nav2_rev = None
            if tgt > 0 and tgt == len(route) - 1 and not guide and not yielding:     # the route ends on a dock
                dock = self.docks.get((round(route[tgt].x, 3), round(route[tgt].y, 3)))
            if dock is not None:  # 정밀 도킹 구간
                if self.drive == 'nav2':
                    self._set_speed_limit(None)
                # [수정 2026-11-26] 후진 도킹이면 마지막 구간(대체 주행
                # 포함)도 후진
                done = self._dock_segment(
                    (pv, tgt), dock,
                    True if self.dock_backwards else rev[tgt], dt,
                    route[tgt - 1])
                # [수정 2026-12-05] 작업 지시 28 10.2 5번: 도크 앞에서 막혀
                # 섰으면 도착이 아니라 실패로 돌려줌(관제가 재시도 뒤 보류)
                if self.dock_fail:
                    why, self.dock_fail = self.dock_fail, ''
                    self._stop()
                    self.nav_state = 'IDLE'
                    res.reached_index, res.reason = reached, why
                    gh.abort()
                    return res
            # [수정 2026-11-20] 막다른 노드에서 나가는 후진(dead_exit)도 같은
            # 방식(cmd_vel 직접, 뒤 라이다 검사)으로
            # [수정 2026-11-20] T-42(2차): 막다른 곳 첫 구간은 전진이어도 이
            # 분기(Nav2 제자리 회전 없음). 뒤 라이다 검사는 후진일 때만
            elif (self.drive == 'nav2' and self.measured_map
                  # [수정 2026-12-21] 작업 지시 94: keep_back 은 설정과
                  # 상관없이 후진
                  and (tgt in keep_back or self.yield_reverse
                       and (tgt in dead_exit
                            or rev[tgt] and (yielding or tgt in pockets)))):
                # Real robot stepping aside: back up along the granted edge (the Nav2 controller of the measured map
                # does not reverse). The lidar must show the way back clear; if it stays blocked, turn round instead.
                # [수정 2026-11-20] T-46: 막다른 곳에서 전진으로 나갈 때 앞
                # 라이다 검사. 막혔거나 새 스캔이 아직 없으면 서서 기다림
                # (오래 막히면 무진행 감시가 NO_PROGRESS 로 돌려줌)
                front = (None if rev[tgt] or tgt not in dead_exit
                         else self._front_clear())
                if (not rev[tgt] and tgt in dead_exit
                        and front is not True):
                    self.pub_cmd.publish(Twist())
                    if front is False:
                        self.nav_state = 'FRONT_BLOCKED'
                    done = False
                # [수정 2026-12-21] 작업 지시 94: 홈을 보도록 맞추는 동안은
                # 뒤가 아직 갈 쪽이 아니므로 다 맞춘 뒤부터 뒤를 봄
                elif rev[tgt] and not (
                        tgt in keep_back and abs(wrap(math.atan2(
                            self.y - route[tgt].y, self.x - route[tgt].x)
                            - self.yaw)) > 0.2) and self._rear_blocked():
                    self.pub_cmd.publish(Twist())
                    self.nav_state = 'YIELD_BLOCKED'
                    rear_since = rear_since or time.monotonic()
                    # [수정 2026-12-21] 작업 지시 94(T-153): 돌면 주차한 로봇에
                    # 닿으므로 "돌아서 가기"를 하지 않고 서 있음. 오래 막히면
                    # 돌지 않은 채 경로를 돌려줌(관제가 기다렸다 다시 보냄)
                    if tgt in keep_back:
                        watch = None
                        if time.monotonic() - rear_since > self.person_limit:
                            self.get_logger().error(
                                f'{self.rid}: {route[tgt].node_id} 로 후진할 '
                                '뒤가 막힘, 돌지 않고 경로를 돌려줌'
                                '(NAV2_FAILED)')
                            self.nav_state, self.drive_error = 'IDLE', True
                            res.reached_index = reached
                            res.reason = 'NAV2_FAILED'
                            gh.abort()
                            return res
                    elif time.monotonic() - rear_since > 6.0:
                        self.get_logger().warn(f'{self.rid}: way back to {route[tgt].node_id} is blocked, turning round')
                        rev[tgt], yield_rev, rear_since = False, False, None
                        pockets.discard(tgt)
                        dead_exit.discard(tgt)  # [수정 2026-11-20]
                    done = False
                else:
                    # [수정 2026-11-20] 막다른 곳에서 나가는 후진은 MOVING
                    rear_since = None
                    self.nav_state = 'MOVING' if tgt in dead_exit else 'YIELD'
                    # [수정 2026-11-20] T-42(2차): 방향은 rev 를 따름
                    # (전에는 항상 후진)
                    done = self._step_toward(route[tgt].x, route[tgt].y,
                                             rev[tgt], dt,
                                             min(self.speed, self.guide_speed))
                    if done:
                        self.pub_cmd.publish(Twist())
            elif self.drive == 'nav2':  # 일반 Nav2 구간
                # [수정 2026-12-17] 작업 지시 76(T-137): 사람 감속 추가
                self._set_speed_limit(
                    self.guide_speed if guide and tgt > 0
                    else self.person_speed if person else None)
                # [수정 2026-11-17] UR-03: 실측 지도에서도 안내 구간은 Nav2 로
                # 후진(후진용 제어기). 그 밖의 후진은 전처럼 실측 지도에서 전진
                # [수정 2026-11-27] T-63: 진행 방향을 남김(막힘 뒤 물러나기)
                nav2_rev = rev[tgt] and (not self.measured_map or (
                    guide and tgt > 0 and self.guide_reverse))
                done = self._nav2_segment(
                    (pv, tgt), route[tgt].x, route[tgt].y, nav2_rev)
            else:  # kinematic: 자세 직접 이동(작업 지시 48 F: cmd_vel 삭제)
                # [수정 2026-12-17] 작업 지시 76(T-137): 사람 감속 추가
                v = self.guide_speed if guide and tgt > 0 else self.speed
                done = self._step_toward(
                    route[tgt].x, route[tgt].y, rev[tgt], dt,
                    min(v, self.person_speed) if person else v)
            # [수정 2026-11-20] T-44: Nav2 실패 처리를 일반 구간 밖으로 옮김.
            # 도크 구간(_dock_segment 의 drive 단계)의 Nav2 실패도 재시도 뒤
            # NAV2_FAILED 로 끝냄. 전에는 결과 없이 무한 대기(serve_v04_real_s4)
            if self.drive == 'nav2' and self.measured_map \
                    and self.n2['state'] == 'FAILED':
                # Nav2 could not drive this segment (15 s without progress, or the goal failed). The FAILED mark
                # must not outlive the attempt: it used to stay set, and every later route failed at once.
                self._stop()
                self.n2.update(key=None, state='', handle=None, try_fk=None, fails=0, fail_key=None)
                # [수정 2026-11-20] T-50: 재시도 전에 위치 추정부터 확인.
                # 틀어져 있으면(실기기 08: 방향 25 도) 다시 맞춰 넣음
                # [수정 2026-11-23] T-56(R16-50): 위치 점검은 보조 진단이라
                # 그 안의 계산 오류(None 값·스캔 배열 모양·numpy 의 ValueError
                # 계열)가 아래 재시도·NAV2_FAILED 반환을 건너뛰게 두지 않음.
                # 전에는 예외가 경로 액션을 결과 없이 끝내 관제가 임무를
                # IN_PROGRESS 로 계속 잡았음(runs/20261123_03)
                fixed = False
                self.loop_t = None  # [수정 2026-12-17] T-134: 서서 계산함
                if self.locz is not None:
                    try:
                        fixed = self.locz.check_now(
                            f'Nav2 failed the segment to '
                            f'{route[tgt].node_id}')
                    except (AttributeError, TypeError, ValueError,
                            IndexError) as err:
                        self.get_logger().error(
                            f'{self.rid}: pose check failed ({err!r}), '
                            'going on with the Nav2 retry')
                if fixed:
                    time.sleep(1.0)            # AMCL 이 새 자세를 내도록
                tries[tgt] = tries.get(tgt, 0) + 1
                if tries[tgt] <= self.nav2_retries:
                    self.get_logger().warn(f'{self.rid}: Nav2 failed the segment to {route[tgt].node_id}, '
                                           f'retry {tries[tgt]}/{self.nav2_retries}')
                    if self.clear_local.service_is_ready():
                        self.clear_local.call_async(ClearEntireCostmap.Request())
                    self.nav_state = 'NAV2_RETRY'
                    time.sleep(1.0)
                    continue
                # [수정 2026-11-27] T-63: 장애물에 막혀 실패했으면 돌려주기
                # 전에 조금 물러남(사유·관제 처리는 그대로 NAV2_FAILED)
                if nav2_rev is not None:
                    self._blocked_backoff(nav2_rev, gh)
                self.get_logger().error(
                    f'{self.rid}: Nav2 failed the segment to '
                    f'{route[tgt].node_id} {tries[tgt]} times, giving the '
                    'route back (NAV2_FAILED)')
                self.nav_state, self.drive_error = 'IDLE', True
                res.reached_index, res.reason = reached, 'NAV2_FAILED'
                gh.abort()
                return res
            if done:  # 구간 도착
                reached = self.reached = tgt
                self.node_id, self.drive_error = route[tgt].node_id, False
                # [수정 2026-12-24] T-163: 손님 확인을 미룬 구간으로 끝나면
                # 확인 뒤 성공 결과로 도착을 알림. 전에는 여기서 알려 관제가
                # 안내를 끝내고 다음 경로로 로봇을 돌려보냈음
                if tgt != len(route) - 1 or tgt not in big_turn:
                    self._fb(gh, pv, reached, 'MOVING')
            time.sleep(dt)
        # [수정 2026-12-05] 작업 지시 29 11.1(T-89): 종료로 루프를 나왔으면
        # 성공으로 보고하지 않고 멈추기만 함(전에는 닫힌 컨텍스트에 succeed
        # 를 시도)
        if not rclpy.ok():
            self._stop()
            return res
        # 경로 끝: 정지, 속도 제한 해제, 성공 결과
        self._stop()
        if self.drive == 'nav2':
            self._set_speed_limit(None)
        self.nav_state = 'IDLE'
        res.success, res.reached_index, res.reason = True, reached, 'OK'
        gh.succeed()
        # [수정 2026-11-26] 서빙 팔 자세 연동: 자기 홈(충전소)에서 끝나면
        # arm_home_delay 뒤 실물 팔을 0도 home 자세로 폄(그동안 새 경로가 오면
        # 안 폄)
        # [수정 2026-12-01] arm_cli 는 늘 있으므로 arm_link 로 가림
        if (self.arm_link and route
                and route[-1].node_id == self.home_node):
            threading.Thread(target=self._arm_home_later, args=(gh,),
                             daemon=True).start()
        return res

    # [수정 2026-11-20] T-44: 출구 선분 판정
    def _on_lane(self, a, b) -> bool:
        """로봇이 노드 a -> b 선분 옆(dead_end_lane_dist 안)에 있는지.

        Args:
            a: 막다른 노드(Waypoint).
            b: 출구 노드(Waypoint).

        Returns:
            선분 위(양 끝 포함, a 뒤로 dead_end_settle 까지)이고 옆 거리가
            dead_end_lane_dist 안이면 True.
        """
        dx, dy = b.x - a.x, b.y - a.y
        seg = math.hypot(dx, dy)
        if seg < 1e-6:
            return False
        ux, uy = dx / seg, dy / seg
        px, py = self.x - a.x, self.y - a.y
        along = px * ux + py * uy
        side = abs(-px * uy + py * ux)
        return (-self.dead_end_settle <= along <= seg
                and side <= self.dead_end_lane)

    # [수정 2026-11-20] T-44: 무진행 감시
    def _progress_watch(self, watch, tgt):
        """주행 중 진행이 없는 시간을 잰다.

        Args:
            watch: 이전 상태([x, y, yaw, 시작, 마지막 확인, 구간]) 또는 None.
            tgt: 지금 구간의 목표 인덱스.

        Returns:
            (새 상태, 멈춤 여부). no_progress_sec 이하면 항상 멈춤 아님.
        """
        if self.no_progress_sec <= 0:
            return None, False
        now = time.monotonic()
        # 실기기는 오도메트리(위치 추정 흔들림 없음), 경량 시뮬은 자세
        x, y, yaw = self.odom if self.drive != 'kinematic' \
            else (self.x, self.y, self.yaw)
        if (watch is None or watch[5] != tgt or now - watch[4] > 1.0
                or math.hypot(x - watch[0], y - watch[1])
                > self.no_progress_dist
                or abs(wrap(yaw - watch[2])) > self.no_progress_yaw):
            return [x, y, yaw, now, now, tgt], False
        watch[4] = now
        return watch, now - watch[3] > self.no_progress_sec

    def _fb(self, gh, pv, reached, state):
        """경로 진행 피드백(plan_version, 도착 인덱스, 상태)을 보낸다."""
        gh.publish_feedback(NavigateRoute.Feedback(plan_version=pv, reached_index=reached, state=state))

    def _step_toward(self, tx, ty, reverse, dt, v=None):
        """Navigator: turn in place, then drive straight. reverse=True drives backwards (rear toward the target)."""
        dx, dy = tx - self.x, ty - self.y
        d = math.hypot(dx, dy)
        v = self.speed if v is None else v
        tol = 0.004 if self.drive == 'kinematic' else 0.015  # 도착 허용 오차(m)
        if d <= max(tol, v * dt if self.drive == 'kinematic' else 0):
            if self.drive == 'kinematic':
                self.x, self.y = tx, ty
            return True
        # 향할 방향(후진이면 반대)
        want = wrap(math.atan2(dy, dx) + (math.pi if reverse else 0.0))
        err = wrap(want - self.yaw)
        if self.drive == 'kinematic':  # 자세를 직접 움직임
            if abs(err) > 0.05:
                self.yaw = wrap(self.yaw + max(-self.turn_rate * dt, min(self.turn_rate * dt, err)))
            else:
                self.yaw = want
                self.x += dx / d * v * dt
                self.y += dy / d * v * dt
                # 바퀴 각 표시용(반지름 0.028 m. pinky_driver 기본은 0.027)
                self.wheel += (-1 if reverse else 1) * v * dt / 0.028
                # 경량 시뮬 배터리 소모(0.02 %/s)
                self.battery = max(0.0, self.battery - 0.02 * dt)
        else:  # cmd_vel 발행
            cmd = Twist()
            if abs(err) > 0.2:  # 먼저 제자리 회전
                cmd.angular.z = max(-1.5, min(1.5, 2.5 * err))
            else:  # 직진 + 방향 보정, 2.1 cm 안 감속
                cmd.linear.x = (-v if reverse else v) * min(1.0, d / 0.03 + 0.3)
                cmd.angular.z = 2.0 * err
            self.pub_cmd.publish(cmd)
        return False

    def _rear_blocked(self):
        """True when the lidar shows something close behind the robot, or gives no fresh scan to judge by."""
        if self.rear_stop <= 0:
            return False
        self.rear_wanted = time.monotonic() + 2.0
        return (self.rear is None or time.monotonic() - self.rear_t > 1.0
                or self.rear < self.rear_stop)

    # [수정 2026-11-26] 신규: 후진 도킹의 뒤 라이다 검사
    # (_front_clear 와 같은 꼴)
    def _rear_clear(self) -> bool | None:
        """뒤쪽 라이다 검사 결과를 돌려준다(부를 때마다 스캔 평가를 켬).

        Returns:
            True: 트임(또는 검사 끔). False: rear_stop_dist 안에 무엇이
            있음. None: 아직 새 스캔이 없음(검사를 막 켰거나 끊김).
        """
        if self.rear_stop <= 0:
            return True
        now = time.monotonic()
        if now > self.rear_wanted:               # 꺼져 있다 다시 켬
            self.rear_since = now
        self.rear_wanted = now + 2.0
        if self.rear is None or self.rear_t < self.rear_since \
                or now - self.rear_t > 1.0:
            return None
        return self.rear >= self.rear_stop

    # [수정 2026-11-27] T-63: 신규. 진행 방향(앞 또는 뒤) 띠의 최소 거리
    def _band_min(self, back: bool) -> float | None:
        """앞 또는 뒤 띠(폭 front_half_width) 안 가장 가까운 점의 거리.

        Args:
            back: True 면 로봇 뒤쪽 띠, False 면 앞쪽 띠.

        Returns:
            라이다 기준 그 방향 거리(m, 점이 없으면 inf). 1 초 안의 새
            스캔이 없으면 None.
        """
        m = self.last_scan
        if m is None or time.monotonic() - self.last_scan_t > 1.0:
            return None
        turn = self.lidar_yaw + (math.pi if back else 0.0)
        best = float('inf')
        for i, r in enumerate(m.ranges):
            if not 0.06 <= r < 1.0:              # 자기 몸·무효값·먼 점 제외
                continue
            a = wrap(m.angle_min + i * m.angle_increment + turn)
            if abs(a) > math.pi / 3:  # 그 방향 +-60도 밖
                continue
            along, side = r * math.cos(a), r * math.sin(a)
            if abs(side) <= self.front_half_w and along < best:
                best = along
        return best

    # [수정 2026-11-27] T-63: 신규. Nav2 가 막혀 구간을 포기했을 때 물러남
    def _blocked_backoff(self, reverse: bool, gh) -> str:
        """진행 방향이 막혔으면 반대쪽으로 blocked_backoff_dist 만큼 물러난다.

        Nav2 구간이 재시도까지 실패해 NAV2_FAILED 를 돌려주기 직전에 부른다.
        진행 방향 띠의 최소 거리(몸 중심 기준)가 blocked_backoff_trigger
        미만일 때만 cmd_vel 로 직접 물러나고, 거리는 오도메트리로 잰다.
        물러나는 쪽 라이다가 정지 거리(뒤 rear_stop_dist, 앞
        front_stop_dist, 라이다 기준) 안이면 거기서 선다.

        Args:
            reverse: 실패한 구간이 후진이었으면 True(그때는 앞으로 물러남).
            gh: 지금 경로 목표 핸들(취소·선점 확인용).

        Returns:
            결과 이름: off, no_scan, clear, done, blocked, timeout, estop,
            canceled, fms, loc, no_scan_moving.
        """
        if self.backoff_dist <= 0:
            return 'off'
        lidar_x = -0.017   # 라이다는 몸 중심보다 1.7 cm 뒤(URDF rplidar_mount)
        ahead = self._band_min(back=reverse)
        if ahead is None:
            self.get_logger().warn(f'{self.rid}: blocked backoff skipped: '
                                   'no fresh scan')
            return 'no_scan'
        # 몸 중심 기준: 앞쪽은 라이다 거리 + lidar_x, 뒤쪽은 - lidar_x
        before = ahead + (-lidar_x if reverse else lidar_x)
        if before >= self.backoff_trigger:
            return 'clear'
        go_back = not reverse               # 물러나는 쪽이 로봇 뒤인지
        stop_d = self.rear_stop if go_back else self.front_stop
        v = min(self.speed, self.guide_speed)
        x0, y0, _ = self.odom
        t0, why, moved = time.monotonic(), 'done', 0.0
        self.nav_state = 'BACKOFF'
        while True:
            self.loop_t = time.monotonic()  # [수정 2026-12-17] T-134
            moved = math.hypot(self.odom[0] - x0, self.odom[1] - y0)
            if self.estop:
                why = 'estop'
            elif gh.is_cancel_requested or gh is not self.cur:
                why = 'canceled'
            elif not self._fms_alive():
                why = 'fms'
            elif self._loc_lost():
                why = 'loc'
            elif moved >= self.backoff_dist:
                why = 'done'
            elif time.monotonic() - t0 > self.backoff_timeout:
                why = 'timeout'
            else:
                way = self._band_min(back=go_back)
                if way is None:
                    why = 'no_scan_moving'
                elif stop_d > 0 and way < stop_d:
                    why = 'blocked'
                else:
                    cmd = Twist()
                    cmd.linear.x = -v if go_back else v
                    self.pub_cmd.publish(cmd)
                    time.sleep(0.05)
                    continue
            break
        self.pub_cmd.publish(Twist())
        after = self._band_min(back=reverse)
        after_c = (after + (-lidar_x if reverse else lidar_x)
                   if after is not None else float('nan'))
        self.get_logger().warn(
            f'{self.rid}: blocked backoff ({why}): moved {moved * 100:.1f} cm '
            f'{"forwards" if not go_back else "backwards"}, nearest '
            f'{"behind" if reverse else "ahead"} {before * 100:.1f} -> '
            f'{after_c * 100:.1f} cm (body centre)')
        return why

    def _stop(self):
        """주행을 멈춘다: 0 속도, 도킹 취소, Nav2 목표 취소."""
        # [수정 2026-11-17] R1-1/T-22: 직접 주행(양보 후진, 도킹 creep) 중
        # 취소·선점되면 마지막 cmd_vel이 남아 계속 움직였음.
        # 정지할 때 항상 0 속도를 한 번 보냄
        # [수정 2026-12-05] 작업 지시 29 11.1(T-89): 종료 중(rclpy.ok() 거짓)
        # 닫힌 컨텍스트에 발행·취소하다 난 RCLError 만 받음(traceback 이
        # 남았음).
        # 컨텍스트가 살아 있을 때의 RCLError 는 그대로 올림
        try:
            if self.drive != 'kinematic':
                self.pub_cmd.publish(Twist())
            self._dock_cancel()
            # [수정 2026-12-11] 작업 지시 48 F(T-118): cmd_vel 주행의 0 속도
            # 한 번 더(위 발행과 중복) 삭제
            if self.drive == 'nav2':
                self._nav2_cancel()
        except _rclpy.RCLError:
            if rclpy.ok():
                raise

    # ------------------------------------------------------------ precise docking
    def _detected(self, m):
        """검출된 도크 자세를 det(odom yaw, 시각, 지도 x, y)로 둔다."""
        q = m.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        # the same pose in the map frame (through the robot's pose in both frames), to compare it with the layout
        ox, oy, oyaw = self.odom
        dx, dy = m.pose.position.x - ox, m.pose.position.y - oy
        bx, by = math.cos(oyaw) * dx + math.sin(oyaw) * dy, -math.sin(oyaw) * dx + math.cos(oyaw) * dy
        self.det = (yaw, time.monotonic(),
                    self.x + math.cos(self.yaw) * bx - math.sin(self.yaw) * by,
                    self.y + math.sin(self.yaw) * bx + math.cos(self.yaw) * by)

    # [프로토A+ 2026-12-10] 조리대 마커 도킹 연결
    def _md_cb(self, m):
        # [수정 2026-12-17] 작업 지시 69(C-01): 멈추기 직전 단계를 기억
        if m.data and not m.data.startswith(MD_REST):
            self.md_phase = m.data.split()[0]
        self.md_state = m.data

    # [수정 2026-12-15] 팀 저장소 반영(Hyunwoo0908, PR #27):
    #   신규. /<로봇>/dock/cmd 를 듣는 도킹 프로그램이 있는지 확인
    def _md_ready(self, gh) -> bool:
        """도킹 프로그램(/<로봇>/dock/cmd 를 듣는 쪽)이 켜져 있는가.

        조리대용. 없으면 도킹을 건너뛰고 원래 이동으로 간다. 충전소는
        _charger_dock 이 따로 본다(원래 이동으로 넘기지 않음).
        """
        # 이 임무에서는 이미 건너뛰기로 정함(없음 또는 도킹 실패)
        if self.md_skip_gh is gh:
            return False
        if self.md_pub.get_subscription_count() > 0:
            return True
        if self.md_skip_gh is not gh:       # 이 임무에서 경고는 한 번만
            self.md_skip_gh = gh
            self.get_logger().warn(
                f'{self.rid}: marker dock program is not running '
                f'(no /{self.rid}/dock/cmd listener): skipping marker dock, '
                f'using the normal route to {self.md_last}')
        return False

    # [수정 2026-12-17] 충전소 후진 도킹 삭제(사용자 결정, T-133): 신규
    def _charger_dock(self, gh, pre: Waypoint, home: Waypoint,
                      dt: float) -> str:
        """앞 노드에서 충전소로 마커를 보고 전진 주차한다.

        할 수 없거나 실패하면 다른 방법으로 들어가지 않는다. 몸체가 뒤로
        길어 후진하면 벽과의 여유가 약 0.5 cm 라서다.

        Args:
            gh: 실행 중인 경로의 목표 핸들.
            pre: 경로에서 충전소 바로 앞의 노드(로봇이 도착해 있음).
            home: 충전소 노드.
            dt: 확인 주기(초).

        Returns:
            '' = 주차함, 'STOPPED' = 비상 정지·취소·선점,
            'MARKER_DOCK_OFF' = 도킹 프로그램이 없거나 마커 도킹을 끔,
            'MARKER_DOCK_FAILED', 'MARKER_DOCK_TIMEOUT'.
        """
        front, mid = self.md_chg.get(home.node_id, ('', 0))
        if (not self.md_on or not front
                or self.md_pub.get_subscription_count() == 0):
            self.get_logger().error(
                f'{self.rid}: 마커 도킹이 꺼져 있음(/{self.rid}/dock/cmd 를 '
                f'듣는 프로그램 없음 또는 설정으로 끔): {home.node_id} 로 '
                f'들어가지 않고 {pre.node_id} 에서 멈춤(MARKER_DOCK_OFF)')
            return 'MARKER_DOCK_OFF'
        off = math.hypot(pre.x - self.x, pre.y - self.y)
        if pre.node_id != front or off >= 0.15:
            self.get_logger().error(
                f'{self.rid}: {home.node_id} 마커 주차는 {front} 에서만 '
                f'시작함(지금 {pre.node_id}, {off * 100:.0f} cm 벗어남)')
            return 'MARKER_DOCK_FAILED'
        why = self._md_turn(gh, self.md_chg_yaw, dt)
        if not why:
            why = self._marker_dock(gh, dt, mid, self.md_chg_yaw)
        if why in ('OK', 'STOPPED'):
            return '' if why == 'OK' else why
        self.get_logger().error(
            f'{self.rid}: {home.node_id} 마커 주차 실패({why}): 후진으로 '
            '들어가지 않고 멈춤')
        return 'MARKER_DOCK_FAILED' if why == 'TURN_TIMEOUT' else why

    # [수정 2026-12-17] 작업 지시 72: 신규
    def _counter_dock(self, gh, pre: Waypoint, dock: Waypoint,
                      dt: float) -> str:
        """도킹 시작 노드에서 벽 쪽으로 돌고 마커를 보며 조리대에 들어간다.

        도크까지 13 cm 라 움직인 거리로는 들어가다 실패했는지 가를 수 없다.
        그래서 실패하면 얼마나 움직였든 원래 이동으로 넘기지 않는다.

        Args:
            gh: 실행 중인 경로의 목표 핸들.
            pre: 도킹 시작 노드(로봇이 도착해 있음).
            dock: 조리대 도크.
            dt: 확인 주기(초).

        Returns:
            '' = 도킹함, 'STOPPED' = 비상 정지·취소·선점,
            'MARKER_DOCK_OFF' = 도킹 프로그램이 없거나 마커 도킹을 끔,
            'MARKER_DOCK_FAILED', 'MARKER_DOCK_TIMEOUT'.
        """
        if not self.md_on or self.md_pub.get_subscription_count() == 0:
            self.get_logger().error(
                f'{self.rid}: 마커 도킹이 꺼져 있음(/{self.rid}/dock/cmd 를 '
                f'듣는 프로그램 없음 또는 설정으로 끔): {dock.node_id} 로 '
                f'들어가지 않고 {pre.node_id} 에서 멈춤(MARKER_DOCK_OFF)')
            return 'MARKER_DOCK_OFF'
        face = self._md_counter_yaw(dock)
        why = '' if face is None else self._md_turn(gh, face, dt)
        if not why:
            why = self._marker_dock(gh, dt, self.md_id, face)
        if why in ('OK', 'STOPPED'):
            return '' if why == 'OK' else why
        self.get_logger().error(
            f'{self.rid}: {dock.node_id} 마커 도킹 실패({why}): 원래 이동으로 '
            '넘기지 않고 멈춤')
        return 'MARKER_DOCK_FAILED' if why == 'TURN_TIMEOUT' else why

    # [수정 2026-12-17] 작업 지시 84(T-144): 신규
    def _md_out_left(self, node: Waypoint) -> bool:
        """충전소에서 node 로 나오다 만 자리에 벽을 보고 서 있는지 본다.

        Args:
            node: 경로의 첫 노드.

        Returns:
            node 가 충전소 앞 노드이고, 로봇이 둘을 잇는 선(충전소 너머
            주차 자리 12 cm 포함)에서 옆으로 5 cm 안이며, 벽 쪽 방향에서
            15도 안이면 True. 노드에 이미 닿았으면(1 cm) False.
        """
        if not self.md_on or self.drive == 'kinematic':
            return False
        if abs(wrap(self.yaw - self.md_chg_yaw)) > math.radians(15):
            return False
        for dock in self.docks.values():
            home = dock['name']
            if (home not in self.chargers
                    or self.md_chg.get(home, ('', 0))[0] != node.node_id):
                continue
            dx, dy = dock['x'] - node.x, dock['y'] - node.y
            seg = math.hypot(dx, dy)
            px, py = self.x - node.x, self.y - node.y
            along = (px * dx + py * dy) / seg
            side = abs(px * dy - py * dx) / seg
            if 0.01 < along <= seg + 0.12 and side <= 0.05:
                return True
        return False

    def _md_back_out(self, gh, node, dt) -> str:
        """충전대에서 앞 노드까지 처음 방향을 지키며 곧게 후진한다.

        관제 신호나 위치가 끊기면 서서 기다렸다 이어 간다(T-143).

        Args:
            gh: 실행 중인 경로의 목표 핸들.
            node: 앞 노드.
            dt: 확인 주기(초).

        Returns:
            '' = 도착, 'STOPPED' = 비상정지·취소·선점, 'REAR_BLOCKED',
            'BACK_OUT_FAILED'(선에서 벗어남, 30초 넘게 걸림, 끊겨서 기다린
            시간의 합이 MD_OUT_HOLD 를 넘음).
        """
        yaw0 = self.yaw
        ux, uy = -math.cos(yaw0), -math.sin(yaw0)                # 후진 방향(처음 방향의 반대)

        def remain():                                           # 후진 방향으로 앞 노드까지 남은 거리(옆 오차는 무시)
            return (node.x - self.x) * ux + (node.y - self.y) * uy

        def side():                                             # 후진 선에서 옆으로 벗어난 거리
            return abs((node.x - self.x) * -uy + (node.y - self.y) * ux)

        r0 = remain()
        t0, blocked_since = time.monotonic(), None
        waited = 0.0  # [수정 2026-12-17] T-143: 끊겨서 기다린 시간의 합
        self.nav_state = 'MOVING'
        self.get_logger().info(f'{self.rid}: backing straight out to {node.node_id} ({r0 * 100:.0f} cm, '
                               f'yaw {math.degrees(yaw0):.1f} deg, side {side() * 100:.1f} cm)')
        try:
            while rclpy.ok():
                self.loop_t = time.monotonic()  # [수정 2026-12-17] T-134
                if self.estop or gh is not self.cur or gh.is_cancel_requested or gh is self.void:
                    return 'STOPPED'
                # [수정 2026-12-17] 작업 지시 84(T-143): 끊기면 바로 포기하지
                # 않고 서서 기다림(전에는 1.8초 끊김에 임무가 보류됨). 기다린
                # 시간은 30초 제한에서 빼고, 굳은 위치로 도착을 판정하지 않게
                # 먼저 봄
                if self._md_lost():
                    self.get_logger().warn(
                        f'{self.rid}: {node.node_id} 로 나오다 '
                        f'{self._md_lost() or "끊김"}: 서서 기다림')
                    held = time.monotonic()
                    back = self._md_hold(gh, dt, dock=False,
                                         limit=MD_OUT_HOLD - waited)
                    held = time.monotonic() - held
                    t0, waited = t0 + held, waited + held
                    if not back:
                        if (self.estop or gh is not self.cur
                                or gh.is_cancel_requested or gh is self.void
                                or not rclpy.ok()):
                            return 'STOPPED'
                        self.get_logger().error(
                            f'{self.rid}: {waited:.0f}초 기다려도 돌아오지 '
                            '않음: 후진을 그만둠')
                        return 'BACK_OUT_FAILED'
                    # 기다리는 동안 손으로 돌려졌으면 이어 가지 않음
                    if abs(wrap(yaw0 - self.yaw)) > math.radians(15):
                        return 'BACK_OUT_FAILED'
                    # 서 있는 동안의 옛 스캔을 버림: 새 스캔으로 뒤를 본 뒤
                    # 움직임(없으면 _rear_blocked 가 막음)
                    self.rear, blocked_since = None, None
                    self.nav_state = 'MOVING'
                    continue
                r = remain()
                # [수정 2026-12-17] T-143 후속: 도착보다 먼저 봄. 끊긴 동안
                # 손으로 옆이나 노드 너머로 옮긴 로봇을 도착으로 처리하면
                # 관제가 홈 락을 풂(remain 은 옆 오차를 무시함)
                if side() > 0.08 or r < -0.05:
                    self.pub_cmd.publish(Twist())
                    self.get_logger().error(
                        f'{self.rid}: {node.node_id} 로 나오는 선에서 벗어남'
                        f'(옆 {side() * 100:.0f} cm, 남은 거리 '
                        f'{r * 100:.0f} cm): 후진을 그만둠')
                    return 'BACK_OUT_FAILED'
                if r <= 0.01:                                   # 앞 노드에 도착(1 cm 안쪽까지 가면 멈춤)
                    self._stop()
                    self.pub_cmd.publish(Twist())               # 먼저 정지 명령을 내고 나서 기다림
                    time.sleep(0.3)
                    return ''
                # 반대로 가거나 너무 오래 걸림
                if r > r0 + 0.10 or time.monotonic() - t0 > 30.0:
                    return 'BACK_OUT_FAILED'
                if self._rear_blocked():                        # 뒤가 막혔거나 뒤 스캔이 없음: 서서 기다리다 포기
                    self.pub_cmd.publish(Twist())
                    blocked_since = blocked_since or time.monotonic()
                    if time.monotonic() - blocked_since > 6.0:
                        self.get_logger().warn(f'{self.rid}: way back to {node.node_id} is blocked')
                        return 'REAR_BLOCKED'
                    time.sleep(dt)
                    continue
                blocked_since = None
                cmd = Twist()
                # [수정 2026-12-17] 작업 지시 77(T-138): 뒤가 가까우면
                # 절반 속도. 도착 앞 감속과 겹치면 더 느린 쪽
                v = 0.08 * min(1.0, r / 0.04 + 0.3)
                if self.rear is not None and self.rear < self.rear_slow:
                    v = min(v, 0.04)
                cmd.linear.x = -v
                cmd.angular.z = 1.5 * wrap(yaw0 - self.yaw)
                self.pub_cmd.publish(cmd)
                time.sleep(dt)
            return 'STOPPED'
        finally:
            self._stop()                                        # 어떤 이유로 끝나도(예외 포함) 반드시 정지

    # [수정 2026-12-16] 작업 지시 67 보충 5: 신규. 조리대 도킹 시작 방향
    def _md_counter_yaw(self, node: Waypoint) -> float | None:
        """조리대 도크에서 벽 쪽을 보는 맵 방향을 지도에서 구한다.

        Args:
            node: 경로의 마지막 노드(조리대 도크).

        Returns:
            방향(rad). 벽에 등을 대는 도크(dock_backwards)는 도크 yaw 의
            반대. 지도에 도크 자세가 없으면 None(돌리지 않음).
        """
        dock = self.docks.get((round(node.x, 3), round(node.y, 3)))
        if dock is None:
            return None
        return wrap(dock['yaw'] + (math.pi if self.dock_backwards else 0.0))

    # [수정 2026-12-16] 작업 지시 67 보충 6: 신규. 다시 켠 뒤에도 되도록
    # 도킹했다는 기억 없이 지금 자세만 봄
    def _md_counter_parked(self, node: Waypoint) -> bool:
        """조리대 도크에 벽을 등지고 이미 서 있는 자세인지 본다.

        Args:
            node: 경로의 노드.

        Returns:
            node 가 조리대 도크이고, 벽을 등진 방향에서 30도 안, 노드에서
            벽 쪽으로 -4 ~ +12 cm, 옆으로 9 cm 안이면 True. D1_IN 은 벽
            쪽 -11 cm 라 들지 않음.
        """
        if node.node_id != self.md_last:
            return False
        wall = self._md_counter_yaw(node)
        if wall is None:
            return False
        dx, dy = self.x - node.x, self.y - node.y
        toward = dx * math.cos(wall) + dy * math.sin(wall)
        side = -dx * math.sin(wall) + dy * math.cos(wall)
        return (abs(wrap(self.yaw - wall - math.pi)) <= math.radians(30)
                and -0.04 <= toward <= 0.12 and abs(side) <= 0.09)

    # [수정 2026-12-17] 작업 지시 69(C-01): 아래 셋은 신규. 마커 도킹 중에도
    # 관제 신호나 위치를 잃으면 서서 기다림(전에는 끝까지 움직였음)
    def _md_lost(self) -> str:
        """서서 기다려야 하면 그 상태 이름, 아니면 ''."""
        if self._loc_lost():
            return 'WAIT_LOC'
        return '' if self._fms_alive() else 'WAIT_FMS'

    # [수정 2026-12-17] 작업 지시 84(T-143): limit 추가
    def _md_hold(self, gh, dt: float, dock: bool,
                 limit: float = math.inf) -> bool:
        """관제 신호와 위치가 돌아올 때까지 서서 기다린다.

        Args:
            gh: 실행 중인 경로의 목표 핸들.
            dt: 확인 주기(초).
            dock: True 면 도킹 프로그램에 stop 을 되풀이해 보낸다(하나가
                유실돼도 서게).
            limit: 기다릴 최대 시간(초).

        Returns:
            True 면 돌아옴, False 면 비상 정지·취소·선점·관제 재시작이거나
            limit 를 넘김.
        """
        resend, end = 0.0, time.monotonic() + limit
        while rclpy.ok():
            self.loop_t = time.monotonic()  # [수정 2026-12-17] T-134
            if (self.estop or gh is not self.cur or gh.is_cancel_requested
                    or gh is self.void):
                return False
            why = self._md_lost()
            if not why:
                self.nav_state = 'DOCKING'
                return True
            if time.monotonic() > end:
                return False
            self.nav_state = why
            if time.monotonic() >= resend:
                if dock:
                    self.md_pub.publish(String(data='stop'))
                self._stop()
                resend = time.monotonic() + MD_STOP_EVERY
            time.sleep(dt)
        return False

    # [수정 2026-12-17] 작업 지시 84(T-145): 신규
    def _settle_watch(self, mid: int) -> bool:
        """위치만 끊긴 충전소 도킹의 마지막 단계를 더 지켜볼지 정한다.

        SETTLE 은 벽 앞에 선 뒤 바퀴 회전량(odom)으로 각도만 맞추므로 맵
        위치를 쓰지 않는다. stop 을 보내면 이어 갈 수 없어 실패로 끝난다.

        Args:
            mid: 마커 번호.

        Returns:
            충전소 마커이고 SETTLE 이며 관제 신호와 odom 이 살아 있고, 끊긴
            지 MD_SETTLE_WAIT 초 안이면 True(stop 을 보내지 않음).
        """
        now = time.monotonic()
        if (mid == self.md_id or not self.md_state.startswith('SETTLE')
                or not self._fms_alive() or self.odom_t is None
                or now - self.odom_t > MD_SETTLE_ODOM):
            return False
        if self.settle_t is None:
            self.settle_t = now
            self.get_logger().warn(
                f'{self.rid}: 충전소 앞 각도 맞춤 중 위치 끊김: '
                f'{MD_SETTLE_WAIT:g}초까지 지켜봄')
        return now - self.settle_t <= MD_SETTLE_WAIT

    def _md_resume(self, gh, dt: float, mid: int, face: float | None) -> str:
        """끊겨서 세운 마커 도킹을, 돌아오면 다시 시작할 수 있게 준비한다.

        다시 보낸 dock 은 벽을 보고 있다고 여기고 처음부터 찾으므로, 옆으로
        옮기던 중이었어도 먼저 벽 쪽으로 돌린다. 벽에 붙는 중이거나 180도
        도는 중이었으면 이어 가지 않는다(제자리로 훑다 벽에 닿거나, 벽이
        아닌 쪽을 벽으로 볼 수 있음).

        Args:
            gh: 실행 중인 경로의 목표 핸들.
            dt: 확인 주기(초).
            mid: 마커 번호.
            face: 벽 쪽 맵 방향(rad). 모르면 None.

        Returns:
            '' = dock 을 보내도 됨, 'OK' = 서기 직전에 도킹이 끝나 있었음,
            'STOPPED', 'MARKER_DOCK_FAILED'.
        """
        self.get_logger().warn(
            f'{self.rid}: 마커 도킹 중 {self._md_lost()}: 서서 기다림'
            f'(단계 {self.md_phase or "시작 전"})')
        if not self._md_hold(gh, dt, dock=True):
            return 'STOPPED'
        # 마지막 stop 뒤 도킹 프로그램이 내는 0 속도(0.7초)와 옛 상태
        # (0.5초마다 재발행)가 지나간 다음의 상태로 정말 섰는지 확인
        self.md_pub.publish(String(data='stop'))
        self.md_state = ''
        time.sleep(1.0)
        if self.md_state.startswith('DONE') and self.md_phase:
            return 'OK'
        near = ('SETTLE', 'FLIP') if mid == self.md_id else (
            'SETTLE', 'FLIP', 'FINAL')
        if (face is None or self.md_phase in near
                or not self.md_state.startswith(MD_REST)):
            self.md_cut = True
            self.get_logger().error(
                f'{self.rid}: 마커 도킹을 이어 가지 않음(단계 '
                f'{self.md_phase}, 상태 {self.md_state!r})')
            return 'MARKER_DOCK_FAILED'
        why = self._md_turn(gh, face, dt)
        if why and why != 'STOPPED':
            self.get_logger().error(
                f'{self.rid}: 이어 가기 전에 벽 쪽으로 돌지 못함({why})')
            return 'MARKER_DOCK_FAILED'
        return why

    # [수정 2026-12-21] 작업 지시 93: limit 추가(없으면 전과 같음)
    def _md_turn(self, gh, face, dt, limit: float | None = None) -> str:
        """제자리에서 맵 방향 face(rad)로 돌린다. '' = 완료, 'STOPPED' = 비상정지·취소, 그 밖은 실패 사유."""
        limit = self.md_turn_timeout if limit is None else limit
        t0 = time.monotonic()
        self.nav_state = 'DOCKING'
        while rclpy.ok():
            self.loop_t = time.monotonic()  # [수정 2026-12-17] T-134
            if self.estop or gh is not self.cur or gh.is_cancel_requested or gh is self.void:
                self._stop()
                return 'STOPPED'
            # [수정 2026-12-17] 작업 지시 69(C-01): 끊기면 서서 기다렸다
            # 이어서 돎. 기다린 시간은 제한 시간에 넣지 않음
            if self._md_lost():
                held = time.monotonic()
                if not self._md_hold(gh, dt, dock=False):
                    self._stop()
                    return 'STOPPED'
                t0 += time.monotonic() - held
            if not self._rotate(wrap(face - self.yaw), math.radians(3.0), dt, 0.3):
                self._stop()
                time.sleep(0.5)                                   # 완전히 멈추고 마커 도킹 시작
                return ''
            if time.monotonic() - t0 > limit:
                self._stop()
                return 'TURN_TIMEOUT'
            time.sleep(dt)
        return 'STOPPED'

    # [수정 2026-12-17] 작업 지시 69(C-01): face(벽 쪽 맵 방향) 추가
    def _marker_dock(self, gh, dt, mid=None, face=None) -> str:
        """사용자 마커 도킹 프로그램에 dock 을 시키고 끝날 때까지 기다린다.

        관제 신호나 위치를 잃으면 stop 을 보내고 서서 기다린다. 돌아오면
        face 쪽으로 돌린 뒤 dock 을 다시 보낸다(_md_resume).

        Returns:
            'OK'(DONE), 'STOPPED'(비상정지·취소·선점으로 멈춤), 'MARKER_DOCK_FAILED'(FAIL), 'MARKER_DOCK_TIMEOUT'.
        """
        self._stop()
        self.nav_state = 'DOCKING'
        self.md_state = ''
        time.sleep(0.7)                    # 예전 상태 메시지(0.5초 주기 재발행)가 지나가게 한 뒤 비움
        self.md_state = self.md_phase = ''
        self.md_cut, self.settle_t = False, None
        mid = self.md_id if mid is None else mid
        self.md_pub.publish(String(data=f'dock {mid}'))
        t0, seen_search = time.monotonic(), False
        sent, old = time.monotonic(), None  # dock 을 보낸 때, 그때의 옛 상태
        self.get_logger().info(f'{self.rid}: marker dock started (dock {mid})')
        while rclpy.ok():
            self.loop_t = time.monotonic()  # [수정 2026-12-17] T-134
            if self.estop or gh is not self.cur or gh.is_cancel_requested or gh is self.void:
                self.md_pub.publish(String(data='stop'))
                self.get_logger().warn(f'{self.rid}: marker dock stopped (estop/cancel/preempt)')
                time.sleep(0.5)
                return 'STOPPED'
            st = self.md_state
            if st.startswith('SEARCH'):
                seen_search = True
            if st.startswith('FAIL') and (
                    seen_search
                    or (st != old and time.monotonic() - sent > 2.0)):
                self.get_logger().error(f'{self.rid}: marker dock failed: {st}')
                return 'MARKER_DOCK_FAILED'
            if st.startswith('DONE') and seen_search:
                self.get_logger().info(f'{self.rid}: marker dock done: {st}')
                return 'OK'
            # [수정 2026-12-17] 작업 지시 69(C-01): 끊기면 세우고 기다렸다
            # dock 을 다시 보냄. 멈춰 있던 시간은 제한 시간에 넣지 않음
            # [수정 2026-12-17] 작업 지시 84(T-145): 충전소 SETTLE 중 위치만
            # 잠깐 끊긴 것은 stop 을 보내지 않고 지켜봄
            lost = self._md_lost()
            if not lost:
                self.settle_t = None
            elif not (lost == 'WAIT_LOC' and self._settle_watch(mid)):
                held = time.monotonic()
                why = self._md_resume(gh, dt, mid, face)
                if why == 'STOPPED':
                    continue  # 반복 처음의 확인이 stop 을 보내고 끝냄
                if why:
                    return why
                # 옛 FAIL(사용자가 정지시킴)을 새 도킹의 결과로 읽지 않음
                old, seen_search, self.md_phase = self.md_state, False, ''
                self.md_pub.publish(String(data=f'dock {mid}'))
                sent = time.monotonic()
                t0 += sent - held
                self.get_logger().info(
                    f'{self.rid}: 마커 도킹 이어 감(dock {mid}, '
                    f'{sent - held:.1f}초 멈춤)')
                continue
            if time.monotonic() - t0 > self.md_timeout:
                self.md_pub.publish(String(data='stop'))
                self.get_logger().error(f'{self.rid}: marker dock timeout ({self.md_timeout:.0f} s)')
                time.sleep(0.5)
                return 'MARKER_DOCK_TIMEOUT'
            time.sleep(dt)
        return 'STOPPED'

    def _dock_segment(self, key, d, reverse, dt, prev):
        """Last segment of a route that ends on dock `d`. Returns True once the robot stands on the dock pose.
        start -> turn (to the dock heading) -> docking (Nav2 docking server) -> trim (heading), or, when the dock is
        not straight ahead of the node the robot comes from or docking fails, drive (ordinary segment) -> trim.
        align(출발 전 방향 맞춤, T-44)·settle(creep) 단계도 있음. 앞 라이다로
        멈추면(T-46) 도크 자세 앞이어도 True(그 자리를 도착으로 침).
        [수정 2026-12-05] 작업 지시 28: 단, 남은 거리가 dock_arrive_tol 을
        넘으면 False 를 돌려주고 self.dock_fail = 'DOCK_BLOCKED'."""
        k = self.dk
        fk = (round(d['x'], 3), round(d['y'], 3))  # 도크 키(지도 좌표)
        if k['key'] != fk:
            k.update(key=fk, stage='start', state='', handle=None, marker=d.get('marker_id', -1), lat0=None, creep_t=None, still_t=None,
                     trim_t=None,  # [수정 2026-11-20] trim 시작 시각
                     aligned=False,  # [수정 2026-11-20] T-44: 정렬 재판정 1회
                     front_stop=False)  # [수정 2026-11-20] T-46: 앞 정지
            self.det = None
            if self.drive == 'nav2':
                self.pub_dock_target.publish(Int32(data=k['marker']))
        # [수정 2026-11-26] 후진 도킹: 다가가는 방향은 로봇이 향하는 방향(yaw)의
        # 반대. along·lat 는 다가가는 방향 기준(전진 도킹은 예전과 같음)
        back = self.dock_backwards
        a_yaw = d['yaw'] + (math.pi if back else 0.0)
        c, s_ = math.cos(a_yaw), math.sin(a_yaw)  # 다가가는 방향 단위벡터
        along = (d['x'] - self.x) * c + (d['y'] - self.y) * s_          # distance still to go along the dock heading
        lat = -(d['x'] - self.x) * s_ + (d['y'] - self.y) * c  # 옆 어긋남(m)
        if k['stage'] == 'start':  # 앞 노드에 맞추고 방법 결정
            # Nav2 ends a segment up to 1.5 cm before the node; for a dock entered from the side that is a sideways
            # offset the short approach cannot remove. Creep onto the node before the dock first.
            if self._creep(prev.x, prev.y, k):
                return False
            # 도킹 서버 조건: 도크까지 3~30 cm, 옆 3 cm 안, 서버 준비됨
            ok = (self.drive == 'nav2' and self.use_docking and 0.03 <= along <= 0.30 and abs(lat) <= 0.03
                  and self.dock_cli.server_is_ready())
            # [수정 2026-11-20] T-44: 조건 미달이면 한 번만 도크 방향으로
            # 제자리 정렬(앞 노드는 통로 쪽이라 회전 여유 있음) 뒤 다시 판정
            if (not ok and self.drive == 'nav2' and self.measured_map
                    and self.use_docking and not k.get('aligned')
                    and abs(wrap(d['yaw'] - self.yaw)) > 0.08):
                k['stage'] = 'align'
            else:
                k['stage'] = 'turn' if ok else 'drive'
        if k['stage'] == 'align':  # 제자리 정렬(T-44)
            self.nav_state = 'TURN'
            if self._rotate(wrap(d['yaw'] - self.yaw), 0.08, dt, 0.4):
                k['still_t'] = None
                return False
            if k.get('still_t') is None:          # 멈춘 뒤 위치 추정이 따라오게
                k['still_t'] = time.monotonic()
            if time.monotonic() - k['still_t'] < 0.5:
                return False
            k.update(stage='start', aligned=True, still_t=None, creep_t=None)
            return False
        if k['stage'] == 'turn':  # 회전 뒤 도킹 목표 전송
            self.nav_state = 'TURN'
            # [수정 2026-11-20] T-46: 도킹 전에 앞쪽 스캔 평가를 미리 켬
            # [수정 2026-11-26] 후진 도킹이면 뒤쪽 스캔 평가를 켬
            if back:
                self._rear_clear()
            else:
                self._front_clear()
            if self._rotate(wrap(d['yaw'] - self.yaw), 0.08, dt, 0.4):
                return False
            if not self.measured_map and self.clear_local.service_is_ready():
                self.clear_local.call_async(ClearEntireCostmap.Request())
            g = DockRobot.Goal()  # 지도 좌표 도크 자세로
            g.use_dock_id, g.navigate_to_staging_pose = False, False
            g.dock_type = 'marker_dock' if d['kind'] == 'marker' else 'pose_dock'
            g.dock_pose.header.frame_id, g.dock_pose.header.stamp = 'map', self.get_clock().now().to_msg()
            g.dock_pose.pose.position.x, g.dock_pose.pose.position.y = float(d['x']), float(d['y'])
            # [수정 2026-11-27] T-64: 후진 도킹이면 도킹 서버에 넘기는 도크
            # 자세 방향을 180도 돌림. opennav_docking 1.3.13 approachDock 은
            # 목표를 도크 자세 방향으로 0.25 m 밀고(backward_projection)
            # 후진이면 그 방향을 다시 180도 돌림 -> 서버는 도크 자세 방향이
            # 진행 방향(도킹한 로봇이 보는 방향의 반대)이라고 봄. roadmap 의
            # yaw_deg(도킹한 로봇이 보는 방향)를 그대로 넘기면 목표가 도크
            # 앞 0.25 m 가 되어 D1_STOP 은 돌아서 도크 반대로 후진, H2 는 목표
            # 근처에서 제자리 회전 뒤 시간 초과(실기기 11-27).
            # 전진 도킹은 그대로
            g_yaw = d['yaw'] + (math.pi if self.dock_backwards else 0.0)
            g.dock_pose.pose.orientation.z = math.sin(g_yaw / 2)
            g.dock_pose.pose.orientation.w = math.cos(g_yaw / 2)
            k.update(stage='docking', state='ACTIVE', handle=None, lat0=lat)
            self.dock_cli.send_goal_async(g).add_done_callback(lambda f, fk=fk: self._dock_accepted(f, fk))
            return False
        if k['stage'] == 'docking':  # 도킹 서버 주행 감시
            self.nav_state = 'DOCKING'
            # [수정 2026-11-20] T-46: 앞 라이다로 벽이 front_stop_dist 안이면
            # (또는 1초 넘게 새 스캔이 없으면) 도킹을 취소하고 그 자리를 도착
            # 으로 침. 음식 받는 곳이라 벽에 닿지 않는 것이 우선이고, 실패로
            # 돌려주어도 로봇은 같은 자리에 서 있으므로 얻는 것이 없음.
            # 제자리 회전(trim)도 하지 않음(모서리가 벽 쪽으로 나감)
            # [수정 2026-11-26] 후진 도킹: 뒤 라이다(rear_stop_dist)로 같은 판정
            if back:
                front = self._rear_clear()
                since, side = self.rear_since, 'rear'
                dist, stop_d = self.rear, self.rear_stop
            else:
                front = self._front_clear()
                since, side = self.front_since, 'front'
                dist, stop_d = self.front, self.front_stop
            if k['state'] == 'ACTIVE' and (
                    front is False or front is None
                    and time.monotonic() - since > 1.0):
                if k['handle'] is not None:
                    k['handle'].cancel_goal_async()
                self.pub_cmd.publish(Twist())
                self.get_logger().warn(
                    f'{self.rid}: docking at {d["name"]} stopped by the '
                    f'{side} lidar (' + (
                        f'{dist * 1000:.0f} mm < '
                        f'{stop_d * 1000:.0f} mm' if front is False
                        else 'no fresh scan for 1 s') + '), '
                    f'{along * 1000:+.0f} mm short of the dock pose'
                    # [수정 2026-12-05] 작업 지시 30 R05-02: 정상 도착도 남은
                    # 거리 분포를 모을 수 있게 허용 거리를 함께 남김
                    f' (tol {self.dock_arrive_tol * 1000:.0f} mm)')
                # [수정 2026-12-05] 작업 지시 28 10.2 5번: 남은 거리가
                # dock_arrive_tol 을 넘으면 도착으로 치지 않고 실패
                if along > self.dock_arrive_tol:
                    # [수정 2026-12-05] 작업 지시 30 R05-02: 남은 거리·라이다
                    # 거리·허용 거리를 한 줄에(실기기 분포 수집용)
                    self.get_logger().error(
                        f'{self.rid}: docking at {d["name"]} blocked '
                        f'{along * 1000:+.0f} mm short (> tol '
                        f'{self.dock_arrive_tol * 1000:.0f} mm, {side} lidar '
                        + (f'{dist * 1000:.0f} mm' if front is False
                           else 'no fresh scan for 1 s')
                        + '), giving the route back (DOCK_BLOCKED)')
                    k.update(key=None, stage='', state='', handle=None,
                             marker=-1, lat0=None, trim_t=None)
                    if self.drive == 'nav2':
                        self.pub_dock_target.publish(Int32(data=-1))
                    self.dock_fail = 'DOCK_BLOCKED'
                    return False
                k.update(stage='trim', state='', handle=None,
                         front_stop=True)
            elif k['state'] == 'SUCCEEDED':
                k['stage'] = 'trim'
            elif k['state'] == 'ACTIVE' and k['handle'] is not None and along <= 0.006 and abs(lat) < 0.03:
                # Level with the dock pose. The server only stops within docking_threshold of the pose itself, which
                # a robot a few mm to the side never reaches: it would drive on into the wall.
                k['handle'].cancel_goal_async()
                self.pub_cmd.publish(Twist())
                k.update(stage='trim', state='', handle=None)
            elif k['state'] == 'FAILED' or along < -0.02:               # failed, or drove past the dock pose
                self.get_logger().warn(f'{self.rid}: docking at {d["name"]} did not finish '
                                       f'({k["state"] or "overshoot"}), finishing the segment with Nav2')
                if k['handle'] is not None and k['state'] == 'ACTIVE':
                    k['handle'].cancel_goal_async()
                self.pub_cmd.publish(Twist())
                k.update(stage='drive', state='', handle=None)
            return False
        if k['stage'] == 'drive':  # 일반 구간으로 도크까지
            if self.drive == 'nav2':
                done = self._nav2_segment(key, d['x'], d['y'], reverse)
            else:
                done = self._step_toward(d['x'], d['y'], reverse, dt)
            if not done:
                return False
            k.update(stage='settle', creep_t=None)
        if k['stage'] == 'settle':                                      # same creep, onto the dock node itself
            if self._creep(d['x'], d['y'], k):
                return False
            k['stage'] = 'trim'
        # trim: turn in place to the dock heading. With a marker in view the error comes from the marker (dock heading
        # and robot heading both in the odometry frame), otherwise from the localisation.
        self.nav_state = 'DOCKING'
        err = wrap(d['yaw'] - self.yaw)
        if (d['kind'] == 'marker' and self.det is not None
                and time.monotonic() - self.det[1] < 1.0):
            err = wrap(self.det[0] - self.odom[2])
        # [수정 2026-11-20] trim 시간 제한: 넘으면 세우고 남은 오차를 남긴 뒤
        # 도킹 완료로 처리(허용 오차는 그대로)
        if k.get('trim_t') is None:
            k['trim_t'] = time.monotonic()
        # [수정 2026-11-20] T-46: 앞 라이다로 멈춘 도킹은 회전하지 않음
        if k.get('front_stop'):
            self.pub_cmd.publish(Twist())
        elif self.trim_timeout > 0 and \
                time.monotonic() - k['trim_t'] > self.trim_timeout:
            self.pub_cmd.publish(Twist())
            self.get_logger().warn(
                f'{self.rid}: heading trim at {d["name"]} did not get within '
                f'{math.degrees(self.yaw_tol):.1f} deg in '
                f'{self.trim_timeout:.1f} s, stopping with '
                f'{math.degrees(err):+.1f} deg left')
        else:
            if self._rotate(err, self.yaw_tol, dt, self.trim_w):
                k['still_t'] = None
                return False
            # stand still for a moment and check again (coasting, a fresh
            # marker reading taken at rest)
            if k.get('still_t') is None:
                k['still_t'] = time.monotonic()
            if time.monotonic() - k['still_t'] < 0.5:
                return False
        note = ''  # 도착 로그 덧붙임
        if d['kind'] == 'marker':
            note = (', marker not seen' if self.det is None else
                    f', marker puts the dock {(self.det[2] - d["x"]) * 1000:+.0f} / {(self.det[3] - d["y"]) * 1000:+.0f} mm '
                    f'(x / y) from its map position')
        # [수정 2026-11-20] T-46: 앞 라이다 거리도 남김(front_stop_dist 조정용)
        if self.front is not None and time.monotonic() - self.front_t < 1.0:
            note += f', front lidar {self.front * 1000:.0f} mm'
        # [수정 2026-11-26] 후진 도킹: 뒤 라이다 거리(rear_stop_dist 조정용)
        if (back and self.rear is not None
                and time.monotonic() - self.rear_t < 1.0):
            note += f', rear lidar {self.rear * 1000:.0f} mm, backwards'
        self.get_logger().info(f'{self.rid}: docked at {d["name"]} ({self.x:.3f}, {self.y:.3f}, '
                               f'{math.degrees(self.yaw):.1f} deg): {along * 1000:+.0f} mm short, {lat * 1000:+.0f} mm '
                               f'sideways, heading error {math.degrees(wrap(d["yaw"] - self.yaw)):.1f} deg' + note +
                               (f', approach started {k["lat0"] * 1000:+.0f} mm sideways' if k.get('lat0') is not None else ''))
        k.update(key=None, stage='', state='', handle=None, marker=-1, lat0=None,
                 trim_t=None)  # [수정 2026-11-20] trim 시간 제한
        if self.drive == 'nav2':
            self.pub_dock_target.publish(Int32(data=-1))
        return True

    def _creep(self, tx, ty, k):
        """Drive straight (no turning) until the point (tx, ty) is level with the robot; only for the last 3 cm that
        the Nav2 goal tolerance leaves. Returns True while moving."""
        if self.drive == 'kinematic':
            return False
        # 목표점까지 로봇 진행 방향 성분(m, 음수면 지나침)
        f = (tx - self.x) * math.cos(self.yaw) + (ty - self.y) * math.sin(self.yaw)
        if k.get('creep_t') is None:
            k['creep_t'] = time.monotonic()
        # [수정 2026-11-20] T-46: 앞으로 기어갈 때 앞이 막혔거나 새 스캔이
        # 없으면 더 가지 않음(도크 노드 바로 앞은 벽이 가까움)
        if f > 0 and self.drive == 'nav2' and \
                self._front_clear() is not True:
            f = 0.0
        # [수정 2026-11-26] 후진 도킹: 뒤로 기어갈 때는 뒤 라이다로 같은 확인
        if f < 0 and self.drive == 'nav2' and self.dock_backwards and \
                self._rear_clear() is not True:
            f = 0.0
        # 3 mm~3 cm 남았고 4초 안이면 0.02 m/s 로 앞뒤 이동
        if 0.003 < abs(f) <= 0.03 and time.monotonic() - k['creep_t'] < 4.0:
            self.nav_state = 'DOCKING'
            cmd = Twist()
            cmd.linear.x = math.copysign(0.02, f)
            self.pub_cmd.publish(cmd)
            return True
        self.pub_cmd.publish(Twist())
        k['creep_t'] = None
        return False

    def _rotate(self, err, tol, dt, w_min):
        """Turn in place by `err`. Returns True while still turning, False (and stops) once within `tol`."""
        if abs(err) <= tol:
            if self.drive != 'kinematic':
                self.pub_cmd.publish(Twist())
            return False
        if self.drive == 'kinematic':
            self.yaw = wrap(self.yaw + max(-self.turn_rate * dt, min(self.turn_rate * dt, err)))
        else:
            cmd = Twist()
            cmd.angular.z = max(-1.5, min(1.5, 2.5 * err))
            if abs(cmd.angular.z) < w_min:  # 모터 불감대 위로
                cmd.angular.z = math.copysign(w_min, err)
            self.pub_cmd.publish(cmd)
        return True

    def _dock_accepted(self, fut, fk):
        """도킹 목표 수락 결과: 다른 단계면 취소, 거절이면 FAILED."""
        gh, k = fut.result(), self.dk
        if k['key'] != fk or k['stage'] != 'docking':
            if gh.accepted:
                gh.cancel_goal_async()
            return
        if not gh.accepted:
            k['state'] = 'FAILED'
            return
        k['handle'] = gh
        gh.get_result_async().add_done_callback(lambda f, fk=fk: self._dock_result(f, fk))

    def _dock_result(self, fut, fk):
        """도킹 결과를 dk['state'] 에 적는다(상태 4 = SUCCEEDED)."""
        k = self.dk
        if k['key'] == fk and k['stage'] == 'docking':
            r = fut.result()
            k['state'] = 'SUCCEEDED' if r.status == 4 and r.result.success else 'FAILED'

    def _dock_cancel(self):
        """진행 중인 도킹을 취소하고 도킹 상태를 비운다."""
        k = self.dk
        if k['key'] is None:
            return
        if k['stage'] == 'docking' and k['handle'] is not None:
            k['handle'].cancel_goal_async()
        if k['stage'] in ('turn', 'docking', 'trim') and self.drive != 'kinematic':
            self.pub_cmd.publish(Twist())
        k.update(key=None, stage='', state='', handle=None, marker=-1)

    # ------------------------------------------------------------ Nav2 segment driving
    def _set_speed_limit(self, v):
        """Guiding is slower than normal driving: cap the Nav2 controller through its speed-limit topic."""
        if v != self._limit:
            self._limit = v
            m = SpeedLimit()
            m.header.stamp = self.get_clock().now().to_msg()
            m.percentage, m.speed_limit = False, float(v or 0.0)      # 0 = no limit
            self.pub_limit.publish(m)

    def _nav2_segment(self, key, tx, ty, reverse=False):
        """Drive to one granted roadmap node with Nav2. Returns True once the node is reached.
        reverse=True: turn the rear toward the node, then let the controller (allow_reversing) back up to it."""
        n = self.n2
        # Progress watch per target node (not per plan version: the Task Manager may re-send the same segment under
        # a new version every few seconds, which used to reset the failure count so the fallback never triggered).
        fk, now = (round(tx, 3), round(ty, 3)), time.monotonic()
        if n.get('try_fk') != fk or math.hypot(self.x - n['try_pos'][0], self.y - n['try_pos'][1]) > 0.02:
            if n.get('try_fk') != fk and n.get('direct') != fk:
                n['direct'] = None
            n.update(try_fk=fk, try_t0=now, try_pos=(self.x, self.y))
        # 15초 동안 2 cm 못 나감: 실측 지도는 FAILED, 가상 매장은 직접 주행
        elif now - n['try_t0'] > 15.0 and n.get('direct') != fk:
            if self.measured_map:
                self._nav2_cancel()
                n['state'] = 'FAILED'
                return False
            self.get_logger().warn(f'{self.rid}: no progress toward {fk} for 15 s under Nav2, driving it directly')
            self._nav2_cancel()
            n.update(direct=fk, fails=0)
        if n.get('direct') == fk:                                   # Nav2 gave up on this segment: drive it directly
            v = self.guide_speed if self._limit else self.speed
            if self._step_toward(tx, ty, reverse, 0.05, v):
                self.pub_cmd.publish(Twist())
                n.update(key=None, state='', fails=0, direct=None, try_fk=None)
                return True
            return False
        if self.measured_map and n['state'] == 'FAILED':  # _navigate 가 처리
            return False
        if n['key'] != key:  # 새 구간: 회전 후 목표
            # Turn toward the node before handing the segment to Nav2. Turning in place inside the controller makes
            # the footprint corners sweep cells marked by the lidar (aisle walls, a robot on the neighbouring node),
            # so RPP reports "collision ahead" and never finishes a U-turn after a replan sends the robot back.
            d = math.hypot(tx - self.x, ty - self.y)
            err = wrap(math.atan2(ty - self.y, tx - self.x) + (math.pi if reverse else 0.0) - self.yaw)
            # [수정 2026-11-17] UR-03: 실측 지도의 후진 구간도 여기서 뒤를
            # 목표로 돌림 (후진용 제어기에는 제자리 회전이 없음)
            if (not self.measured_map or reverse) and d > 0.05 \
                    and abs(err) > (0.15 if n.get('turning') == key else 0.5):
                n['turning'] = key
                self.nav_state = 'TURN'
                cmd = Twist()
                cmd.angular.z = max(-1.5, min(1.5, 2.5 * err))
                if abs(cmd.angular.z) < 0.4:
                    cmd.angular.z = math.copysign(0.4, err)
                self.pub_cmd.publish(cmd)
                return False
            if n.get('turning') == key:
                n['turning'] = None
                self.pub_cmd.publish(Twist())
            if not self.measured_map and n['fails'] >= 3 and n.get('fail_key') == fk:
                self.get_logger().warn(f'{self.rid}: Nav2 failed segment to {fk} {n["fails"]} times, driving it directly')
                n.update(direct=fk, state='', fails=0)
                return False
            if not self.nav2.server_is_ready():  # Nav2 미기동
                self.nav_state = 'WAIT_NAV2'
                return False
            # 실패 직후 1초는 다시 보내지 않음
            if n['state'] == 'FAILED' and time.monotonic() - n['t_fail'] < 1.0:
                return False
            # [수정 2026-11-17] UR-03: 이 구간에 쓸 제어기를 먼저 알림. 바뀌었을
            # 때는 한 주기 뒤에 목표를 보내 선택이 먼저 도착하게 함
            want = 'FollowPathReverse' if reverse else 'FollowPath'
            if want != self._controller:
                self._controller = want
                self.pub_controller.publish(String(data=want))
                return False
            # The simulated lidar sometimes returns only invalid ranges; marks from earlier scans would then never
            # be ray-traced away. Start every segment from an empty local costmap that the next scans refill.
            if self.clear_local.service_is_ready():
                self.clear_local.call_async(ClearEntireCostmap.Request())
            g = NavigateToPose.Goal()  # 목표: 노드 좌표
            g.pose.header.frame_id = 'map'
            g.pose.header.stamp = self.get_clock().now().to_msg()
            g.pose.pose.position.x, g.pose.pose.position.y = float(tx), float(ty)
            yaw = math.atan2(ty - self.y, tx - self.x) + (math.pi if reverse else 0.0)
            g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            n.update(key=key, state='ACTIVE', handle=None, goal_fk=fk)
            self.nav2.send_goal_async(g).add_done_callback(lambda f, key=key: self._nav2_accepted(f, key))
            return False
        if n['state'] == 'SUCCEEDED':
            n.update(key=None, state='', fails=0, fail_key=None, try_fk=None)
            return True
        if n['state'] == 'FAILED':  # 가까우면 도착, 아니면 재시도
            if math.hypot(tx - self.x, ty - self.y) < 0.03:       # close enough: count the node as reached
                n.update(key=None, state='', fails=0, fail_key=None, try_fk=None)
                return True
            n['fail_key'] = fk
            n['key'] = None                                         # blocked (obstacle in the costmap): try again
            self.nav_state = 'NAV2_RETRY'
        return False

    def _refresh_costmap(self):
        """주행 중 1초마다 지역 costmap 을 최신 스캔으로 다시 채운다.

        가상 매장 Nav2 에서만 하고 실측 지도에서는 하지 않음
        (_nav2_segment 참고).
        """
        if not self.measured_map and self.n2['key'] is not None and self.clear_local.service_is_ready():
            self.clear_local.call_async(ClearEntireCostmap.Request())

    def _nav2_accepted(self, fut, key):
        """Nav2 목표 수락 결과: 옛 구간이면 취소, 거절이면 FAILED."""
        gh, n = fut.result(), self.n2
        if n['key'] != key:
            if gh.accepted:
                gh.cancel_goal_async()
            return
        if not gh.accepted:
            n.update(state='FAILED', t_fail=time.monotonic())
            return
        n['handle'] = gh
        gh.get_result_async().add_done_callback(lambda f, key=key: self._nav2_result(f, key))

    def _nav2_result(self, fut, key):
        """Nav2 결과를 n2 에 적는다. 같은 노드의 연속 실패를 센다."""
        n = self.n2
        if n['key'] != key:
            return
        if fut.result().status == 4:                                # GoalStatus.STATUS_SUCCEEDED
            n['state'] = 'SUCCEEDED'
        else:
            fails = n['fails'] + 1 if n.get('fail_key') in (None, n.get('goal_fk')) else 1
            n.update(state='FAILED', t_fail=time.monotonic(), fails=fails)

    def _nav2_cancel(self):
        """회전·직접 주행을 세우고 진행 중인 Nav2 목표를 취소한다."""
        n = self.n2
        if n.get('turning') is not None or n.get('direct') is not None:
            self.pub_cmd.publish(Twist())
            n['turning'] = None            # 'direct' stays: it belongs to the target node, not to this plan version
        if n['key'] is not None:
            if n['handle'] is not None:
                n['handle'].cancel_goal_async()
            n.update(key=None, state='', handle=None)

    # ------------------------------------------------------------ Arm Controller (serving arm on the AMR)
    # [수정 2026-11-20] 신규: 팔 작업을 /<robot>/serving_arm/arm_job 으로
    # 넘김(frybot_arm/master_controller 와 같은 방식). 받는 쪽은 실물 구동부
    # 또는 대역 serving_arm_sim
    def _arm_forward(self, gh) -> ArmJob.Result:
        """팔 작업을 /<robot>/serving_arm/arm_job 으로 넘기고 결과를 돌려준다.

        피드백과 팔의 결과(사유 포함)는 그대로 전달한다. 상태 보고
        (arm_state, /fleet/arm_status)는 전달하는 동안에도 작업 중으로 나간다.

        Args:
            gh: 관제가 보낸 목표의 핸들.

        Returns:
            팔의 결과. 구동부가 없거나 끊기면 ARM_OFFLINE, 목표를 받지
            않으면 REJECTED, 관제가 취소하면 CANCELED, 비상 정지면 E_STOP.
        """
        self.arm_state, self.arm_task = gh.request.job, gh.request.task_id
        # [수정 2026-11-26] 서빙 팔 자세 연동: 펴기(HOME)가 돌고 있으면 끊고,
        # 팔 구동부를 혼자 씀. 작업 결과로 arm_posture 를 갱신(성공: HOME 작업은
        # HOME, 그 밖은 REST. 실패·취소: UNKNOWN 이라 다음 주행 전에 접음)
        self.arm_preempt = True
        with self.arm_lock:
            self.arm_preempt = False
            self.arm_posture = 'UNKNOWN'
            result = self._arm_relay(gh)
            if result.success:
                self.arm_posture = ('HOME' if gh.request.job == ARM_HOME_JOB
                                 else 'REST')
        self.arm_q, self.arm_state = list(REST), 'IDLE'
        if gh.is_cancel_requested:
            gh.canceled()
        elif result.success:
            gh.succeed()
        else:
            gh.abort()
        if not result.success:
            self.get_logger().warn(
                f'{self.rid}: arm job {gh.request.job} '
                f'({gh.request.task_id}): {result.reason}')
        return result

    def _arm_relay(self, gh) -> ArmJob.Result:
        """_arm_forward 의 본체: 팔 쪽 목표를 보내고 끝날 때까지 지켜본다.

        Args:
            gh: 관제가 보낸 목표의 핸들.

        Returns:
            돌려줄 결과(성공 여부와 사유).
        """
        def fail(reason: str) -> ArmJob.Result:
            """실패 결과를 만든다."""
            return ArmJob.Result(success=False, reason=reason)

        def feedback(fb) -> None:
            """팔 쪽 피드백을 관제 목표로 그대로 넘긴다."""
            # [수정 2026-12-01] RViz 팔 모델(arm_q)을 진행률로 그림(예전에는
            # 내부 대역만 그렸고, 실물로 넘기는 동안은 REST 고정이었음)
            self.arm_q = arm_pose(gh.request.job, fb.feedback.progress)
            if gh.is_active:
                gh.publish_feedback(fb.feedback)

        # [수정 2026-12-11] 작업 지시 47 D(T-110): 팔 상태 보고가 없으면
        # (연결 안 됨·두절) 기다리지 않고 바로 ARM_OFFLINE
        if self._arm_offline():
            return fail('ARM_OFFLINE')
        # 구동부가 arm_wait 안에 보이지 않으면 ARM_OFFLINE
        if not self.arm_cli.wait_for_server(timeout_sec=self.arm_wait):
            return fail('ARM_OFFLINE')
        sent = self.arm_cli.send_goal_async(gh.request,
                                            feedback_callback=feedback)
        t0 = time.monotonic()
        while not sent.done():
            if time.monotonic() - t0 > self.arm_wait:
                return fail('ARM_OFFLINE')     # 보낸 목표에 답이 없음
            time.sleep(ARM_POLL_SEC)
        child = sent.result()
        if not child.accepted:
            return fail('REJECTED')
        done = child.get_result_async()
        stop, t_stop, lost = '', 0.0, None  # 정지 사유, 취소 시각, 끊김
        while not done.done():
            # 관제의 취소나 비상 정지(생존 신호의 정지 목록): 팔도 세움
            if not stop and (gh.is_cancel_requested or self.estop):
                stop = 'CANCELED' if gh.is_cancel_requested else 'E_STOP'
                child.cancel_goal_async()
                t_stop = time.monotonic()
                self.get_logger().warn(
                    f'{self.rid}: arm job {gh.request.job}: {stop}, '
                    'canceling the arm goal')
            # 구동부가 보이지 않은 시간을 잼
            if self.arm_cli.server_is_ready():
                lost = None
            elif lost is None:
                lost = time.monotonic()
            if lost is not None and time.monotonic() - lost > self.arm_wait:
                return fail(stop or 'ARM_OFFLINE')   # 작업 중 구동부가 사라짐
            if stop and time.monotonic() - t_stop > ARM_CANCEL_WAIT_SEC:
                self.get_logger().error(
                    f'{self.rid}: the arm did not confirm the cancel in '
                    f'{ARM_CANCEL_WAIT_SEC:.0f} s')
                return fail(stop)
            time.sleep(ARM_POLL_SEC)
        if stop:
            return fail(stop)
        wrapped = done.result()
        result = wrapped.result
        # 팔이 사유 없이 실패하면 결과 상태로 사유를 채움
        if not result.success and not result.reason:
            result.reason = ('CANCELED'
                             if wrapped.status == GoalStatus.STATUS_CANCELED
                             else 'ARM_FAIL')
        return result

    # [수정 2026-11-26] 신규: 서빙 팔 자세 연동. 관제 목표 없이 로봇 제어기가
    # 실물 팔 구동부에 접기(REST)·펴기(HOME)를 보냄
    def _arm_call(self, job: str, stop_if) -> str:
        """실물 팔 구동부에 작업 하나를 보내고 끝날 때까지 기다린다.

        arm_lock 을 잡고 보냄(다른 팔 목표가 끝날 때까지 기다림). 결과로
        arm_posture 를 갱신한다.

        Args:
            job: ARM_REST_JOB 또는 ARM_HOME_JOB.
            stop_if: 인자 없는 함수. True 가 되면 팔 목표를 취소하고 끝냄.

        Returns:
            'OK', 'STOPPED'(stop_if 로 끊음), 'ARM_OFFLINE'(구동부 없음·응답
            없음·작업 중 끊김), 'REJECTED', 또는 구동부의 실패 사유
            (ARM_TIMEOUT 등).
        """
        while not self.arm_lock.acquire(timeout=ARM_POLL_SEC):
            if stop_if():
                return 'STOPPED'
        try:
            if stop_if():
                return 'STOPPED'
            # [수정 2026-12-11] 작업 지시 47 D(T-110): 접기·펴기도 같음
            if self._arm_offline():
                return 'ARM_OFFLINE'
            if not self.arm_cli.wait_for_server(timeout_sec=self.arm_wait):
                return 'ARM_OFFLINE'
            goal = ArmJob.Goal(task_id=f'{self.rid}_{job.lower()}',
                               arm_id=self.rid, job=job, duration=0.0,
                               params_json='{}')
            # 보낸 뒤로는 팔이 움직일 수 있음
            self.arm_posture = 'UNKNOWN'
            sent = self.arm_cli.send_goal_async(goal)
            t0 = time.monotonic()
            while not sent.done():
                if time.monotonic() - t0 > self.arm_wait:
                    return 'ARM_OFFLINE'
                time.sleep(ARM_POLL_SEC)
            child = sent.result()
            if not child.accepted:
                return 'REJECTED'
            done = child.get_result_async()
            t_stop, lost = None, None        # 취소 시각, 구동부 끊긴 시각
            while not done.done():
                if t_stop is None and stop_if():
                    child.cancel_goal_async()
                    t_stop = time.monotonic()
                if (t_stop is not None
                        and time.monotonic() - t_stop > ARM_CANCEL_WAIT_SEC):
                    return 'STOPPED'
                if self.arm_cli.server_is_ready():
                    lost = None
                elif lost is None:
                    lost = time.monotonic()
                if lost is not None and time.monotonic() - lost > self.arm_wait:
                    return 'ARM_OFFLINE'
                time.sleep(ARM_POLL_SEC)
            if t_stop is not None:
                return 'STOPPED'
            r = done.result().result
            if r.success:
                self.arm_posture = 'HOME' if job == ARM_HOME_JOB else 'REST'
                return 'OK'
            return r.reason or 'ARM_FAIL'
        finally:
            self.arm_lock.release()

    def _arm_home_later(self, gh) -> None:
        """홈에서 끝난 경로 gh 뒤 arm_home_delay 만큼 서 있으면 팔을 0도로 편다.

        그 사이에 새 경로(cur 이 바뀜)·비상 정지·관제 팔 작업이 오면 펴지
        않거나 펴던 것을 끊는다(다음 주행 전에 _navigate 가 다시 접음).

        Args:
            gh: 홈에서 성공으로 끝난 경로 목표 핸들.
        """
        def stop_if() -> bool:
            return (self.estop or self.cur is not gh or self.arm_preempt
                    or self.arm_state != 'IDLE')

        time.sleep(self.arm_home_delay)
        if stop_if() or self.arm_posture == 'HOME':
            return
        why = self._arm_call(ARM_HOME_JOB, stop_if)
        if why not in ('OK', 'STOPPED'):
            self.get_logger().warn(
                f'{self.rid}: could not unfold the arm at {self.home_node} '
                f'({why})')

    # ------------------------------------------------------------ status / TF
    def _publish(self):
        """로봇 상태를 /fleet/robot_status 로 보낸다(10 Hz).

        실측 지도에서 위치를 모르면 자동 위치 추정 상태만 보낸다. 상태는
        충전 > 팔 작업 > 주행 상태 순, 오류는 비상 정지 > 통신 > 센서 > 주행.
        """
        self._fms_log_lost()  # [수정 2026-12-17] 작업 지시 69(R09-15)
        # [수정 2026-12-17] 작업 지시 82(T-140)
        if self.guard is not None:
            self._hit_step()
        if self.measured_map and not self.have_truth:
            # [수정 2026-11-20] T-49: 자동 위치 추정 중·실패도 보고(위치 없이)
            st = self.locz.tick_state() if self.locz is not None else ''
            if st:
                self.pub_status.publish(RobotStatus(
                    stamp=self.get_clock().now().to_msg(), robot_id=self.rid,
                    state=st, battery=float(self.battery),
                    reached_index=-1, arm_state=self.arm_state,
                    error='SELF_CHECK_ERROR' if st == 'NOT_LOCALIZED'
                    else ''))
            return
        now = self.get_clock().now().to_msg()
        if self.battery_from_topic:
            # [수정 2026-11-17] UR-21: 실기기는 충전대 좌표가 아니라 측정한
            # 잔량의 변화로 충전 여부를 판단 (예전에는 홈 노드에 서 있기만
            # 해도 충전 중으로 보고)
            self.charging = self._charging_from_battery()
        # [수정 2026-11-18] P3: 가짜 배터리·충전대 좌표 판정은 sim_backend
        elif self.sim is not None:
            self.sim.update_battery()
        # 보고 상태: 충전 중 > 팔 작업 > 주행 상태
        state = 'CHARGING' if self.charging else (self.arm_state if self.arm_state != 'IDLE' else self.nav_state)
        error = ''
        if self.estop:
            state, error = 'E_STOP', 'EMERGENCY_STOP'
            # [수정 2026-12-17] 작업 지시 82(T-140): 충돌로 스스로 섰으면
            # 풀릴 때까지 충돌 값을 계속 알림(관제가 늦게 이어져도 등록됨)
            guard = self.guard
            if guard is not None and guard.locked and guard.hit.done:
                state = guard.hit.text()
        elif self.nav_state == 'WAIT_FMS':
            error = 'COMMUNICATION_ERROR'
        # [수정 2026-11-17] D4: 위치 추정이 끊김(굳은 위치를 보고 중)
        elif self._loc_lost():
            error = 'SENSOR_ERROR'
        elif self.drive_error:
            error = 'DRIVE_ERROR'
        # [수정 2026-12-11] 작업 지시 47 D(T-110): 팔이 OFFLINE 이면 OFFLINE
        arm_state = 'OFFLINE' if self._arm_offline() else self.arm_state
        self.pub_status.publish(RobotStatus(stamp=now, robot_id=self.rid, state=state, x=self.x, y=self.y, yaw=self.yaw,
                                            battery=float(self.battery), charging=self.charging, task_id=self.task_id,
                                            plan_version=self.pv, reached_index=self.reached, node_id=self.node_id,
                                            arm_state=arm_state, error=error))
        # [수정 2026-11-18] P3(R1-4): map -> base TF(Nav2 없는 주행)와 가짜 바퀴
        # 관절값은 시뮬만 냄. 실기기의 바퀴 관절값은 pinky_driver 의 것만 남음.
        # With Nav2 the pose comes from map -> odom -> base: AMCL on the robot
        if self.sim is not None:
            self.sim.publish(now)
        # [수정 2026-12-18] 작업 지시 87: 받는 곳이 없으면 만들지도 내지도
        # 않음(Pi CPU 절약). 실기기에 받는 곳 없음(12-18 조사), 시뮬은
        # RViz 팔 모델용 robot_state_publisher 가 받으므로 지금처럼 10 Hz.
        if self.pub_arm_js.get_subscription_count() == 0:
            return
        # 팔 관절값 발행(RViz 모델)
        aj = JointState()
        aj.header.stamp, aj.name, aj.position = now, JOINTS, [float(v) for v in self.arm_q]
        self.pub_arm_js.publish(aj)


# [수정 2026-12-05] 작업 지시 29 11.1(T-89): 종료 정리를 한곳에 모음
def _on_exit(n: 'MobileController') -> None:
    """종료 때 0 속도를 한 번 내고 마지막 자세·감시 요약을 남긴다.

    컨텍스트가 살아 있고 cmd_vel 로 주행하는 구성(kinematic 이 아님)일 때만
    0 속도를 낸다. 신호로 컨텍스트가 이미 내려갔으면 낼 수 없고, 그때의
    정지는 pinky_driver 의 cmd_vel_timeout 이 맡는다. 자세 저장은 0 속도
    발행이 실패해도 한다.

    Args:
        n: 끝나는 제어기 노드.

    Raises:
        RCLError: 컨텍스트가 살아 있는데 0 속도 발행이 실패했을 때.
    """
    try:
        if n.drive != 'kinematic' and rclpy.ok():
            try:
                n.pub_cmd.publish(Twist())
            except _rclpy.RCLError:
                if rclpy.ok():
                    raise
    finally:
        # [수정 2026-11-20] T-49: 끝날 때 마지막 자세 저장
        if n.locz is not None:
            n.locz.save(force=True)
            # [수정 2026-11-20] T-52: 감시 요약 한 줄
            if n.locz.p['monitor']:
                n.locz.summary()


def main():
    """노드를 띄우고 6 스레드 실행기로 돈다. 끝날 때 정지·자세 저장."""
    rclpy.init()
    n = MobileController()
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(n)
    # [수정 2026-12-05] 작업 지시 29 11.1(T-89): 신호로 컨텍스트가 내려간 길
    # (ExternalShutdownException)도 받고, 종료 중 난 RCLError 만 정상 종료로
    # 봄. 어느 길로 끝나도 0 속도(가능하면)·자세 저장·요약을 함
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except _rclpy.RCLError:
        if rclpy.ok():
            raise
    finally:
        _on_exit(n)
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
