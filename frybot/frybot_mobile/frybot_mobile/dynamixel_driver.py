"""Pinky Pro 바퀴용 다이나믹셀 모터 두 개를 다루는 얇은 래퍼.

dynamixel_sdk(프로토콜 2.0)로 포트를 열고, 모터를 속도 제어 모드로
설정하고, 두 바퀴의 목표 RPM 을 한 패킷(SyncWrite)으로 보내고, 현재
속도·위치를 한 번에(BulkRead) 읽는다. pinky_driver 가 쓴다.
"""
# [수정 2026-11-17] pinky_pro 의존 제거: pinky_pro(pinklab-art, Apache-2.0,
# 커밋 014a09f)의 pinky_bringup/dynamixel_driver.py 를 복사해 옴
# 복사 뒤 바꾼 곳이 있음(아래
# 표기: import 명시 11-20, 토크 끄기·통신 정리 T-59 11-25, 재부팅 예외 12-05)
from collections.abc import Callable
import time

# [수정 2026-11-20] import * 금지 규칙: 쓰는 이름만 명시해서 가져옴(동작 같음)
from dynamixel_sdk import COMM_SUCCESS
from dynamixel_sdk import DXL_HIBYTE
from dynamixel_sdk import DXL_HIWORD
from dynamixel_sdk import DXL_LOBYTE
from dynamixel_sdk import DXL_LOWORD
from dynamixel_sdk import GroupBulkRead
from dynamixel_sdk import GroupSyncWrite
from dynamixel_sdk import PacketHandler
from dynamixel_sdk import PortHandler

# [수정 2026-12-17] 작업 지시 84(T-147): 모터 초기화 재시도
INIT_TRIES = 3         # 단계마다 시도할 횟수
PING_WAIT = 2.0        # 재부팅 뒤 응답을 기다릴 최대 시간(초)
ERR_MASK = 0x7F        # 상태 패킷 오류 번호(0x80 은 하드웨어 경고 표시)
GOAL_NOT_ZERO = -9001  # 이 파일의 코드: 목표 속도가 0 이 되지 않음
PORT_ERROR = -9002     # 이 파일의 코드: 직렬 포트 예외


class DynamixelDriver:
    """좌우 바퀴 다이나믹셀의 속도 명령과 피드백 읽기.

    Args:
        port: 직렬 장치 경로(예: /dev/ttyAMA5).
        baudrate: 통신 속도(bps).
        dxl_ids: [왼쪽 바퀴 ID, 오른쪽 바퀴 ID]. 순서가 RPM 인자 순서와 같다.
    """

    def __init__(self, port, baudrate, dxl_ids):
        # 컨트롤 테이블 주소(다이나믹셀 X 시리즈 기준, 정확한 모델은 확인 필요)
        self.ADDR_OPERATING_MODE    = 11
        self.ADDR_TORQUE_ENABLE     = 64
        self.ADDR_LED_RED           = 65
        self.ADDR_GOAL_VELOCITY     = 104
        self.ADDR_PROFILE_ACCEL     = 108
        self.ADDR_PRESENT_VELOCITY  = 128
        self.ADDR_PRESENT_POSITION  = 132

        # 위 항목의 바이트 길이
        self.LEN_GOAL_VELOCITY      = 4
        self.LEN_PRESENT_VELOCITY   = 4
        self.LEN_PRESENT_POSITION   = 4

        self.PROTOCOL_VERSION       = 2.0
        self.DXL_IDS                = dxl_ids
        self.BAUDRATE               = baudrate
        self.DEVICENAME             = port

        # 속도 값 1 = 0.229 rpm. RPM x 이 계수 = Goal Velocity 값
        self.RPM_TO_VALUE_SCALE = 1 / 0.229

        # 포트·패킷 처리기, 두 모터 목표 속도 동시 쓰기, 속도·위치 묶음 읽기
        self.portHandler = PortHandler(self.DEVICENAME)
        self.packetHandler = PacketHandler(self.PROTOCOL_VERSION)

        self.groupSyncWrite = GroupSyncWrite(self.portHandler, self.packetHandler, self.ADDR_GOAL_VELOCITY, self.LEN_GOAL_VELOCITY)
        self.groupBulkRead = GroupBulkRead(self.portHandler, self.packetHandler)

    def begin(self):
        """직렬 포트를 열고 통신 속도를 맞춘다.

        Returns:
            둘 다 성공하면 True.
        """
        if not self.portHandler.openPort(): return False
        if not self.portHandler.setBaudRate(self.BAUDRATE): return False
        return True

    # [수정 2026-11-25] T-59: 끊긴 통신의 '사용 중' 표시를 지우고, 토크 끄기
    # 결과를 검사해 실패하면 다시 씀(전에는 결과를 버려 실패해도 몰랐음)
    def terminate(self, retries: int = 3) -> bool:
        """0 RPM 을 보내고 토크·LED 를 끈 뒤 포트를 닫는다.

        Args:
            retries: 모터마다 토크 끄기 쓰기를 시도할 최대 횟수.

        Returns:
            모든 모터의 토크 끄기 쓰기가 성공(COMM_SUCCESS, 오류 0)하면 True.
        """
        # 통신 도중 예외로 끊긴 거래가 is_using 을 True 로 남기면 아래 쓰기가
        # 모두 COMM_PORT_BUSY 로 패킷을 보내지 않음. spin 이 끝난 뒤라 이
        # 포트를 쓰는 다른 곳은 없음
        self.portHandler.is_using = False
        self.set_double_rpm(0, 0)
        time.sleep(0.1)
        ok = True
        for dxl_id in self.DXL_IDS:
            ok = self._torque_off(dxl_id, retries) and ok
            self.packetHandler.write1ByteTxRx(
                self.portHandler, dxl_id, self.ADDR_LED_RED, 0)  # LED OFF
        time.sleep(0.1)
        self.portHandler.closePort()
        return ok

    # [수정 2026-11-25] 신규 (T-59): 토크 끄기 한 모터(결과 검사·재시도)
    def _torque_off(self, dxl_id: int, retries: int) -> bool:
        """모터 하나의 Torque Enable 에 0 을 쓴다.

        Args:
            dxl_id: 모터 ID.
            retries: 최대 시도 횟수.

        Returns:
            쓰기가 COMM_SUCCESS 이고 모터 오류가 0 이면 True.
        """
        for _ in range(retries):
            res, err = self.packetHandler.write1ByteTxRx(
                self.portHandler, dxl_id, self.ADDR_TORQUE_ENABLE, 0)
            if res == COMM_SUCCESS and err == 0:
                return True
            self.portHandler.is_using = False
            time.sleep(0.02)
        return False

    # [수정 2026-12-17] 작업 지시 84(T-147): 재부팅 뒤 응답 확인, 단계마다
    # 재시도, 실패 로그, 토크 켜기 전 목표 속도 확인. 전에는 쓰기 한 번만
    # 실패해도 이유 없이 끝나 로봇이 odom 없이 남았음
    def initialize_motors(
            self, profile_accel: int = 200,
            log: Callable[[str], None] = print) -> bool:
        """모터마다 재부팅 후 속도 제어 모드, 가속 프로파일, 토크·LED 를 켠다.

        재부팅 실패는 알리기만 하고 넘어간다(토크를 먼저 꺼서 이어 감).

        Args:
            profile_accel: Profile Acceleration 값(단위는 모델 문서 확인 필요).
            log: 실패한 모터 ID·단계·결과 코드를 남길 함수.

        Returns:
            모든 단계가 성공하면 True. 한 단계라도 INIT_TRIES 번 실패하면
            False(부른 쪽이 terminate 로 토크를 끔).
        """
        pkt, port = self.packetHandler, self.portHandler
        # [수정 2026-12-17] T-147 후속: 지난 실행이 남긴 속도로 돌고 있을 수
        # 있어 재부팅을 기다리기 전에 두 바퀴를 세움. 실패해도 이어 감
        try:
            sent = self.set_double_rpm(0, 0)
        except OSError as e:
            log(f'처음 속도 0 포트 오류: {e}')
        else:
            if not sent:
                log('처음 속도 0 을 보내지 못함')
        port.is_using = False
        for i in self.DXL_IDS:
            self._init_step(i, '재부팅', lambda i=i: pkt.reboot(port, i),
                            log, tries=1)
            time.sleep(0.5)
            if not self._wait_ping(i, log):
                return False
            # 1 = 속도 제어. 운영 모드는 토크가 꺼져 있어야 써짐
            for step, call in (
                    ('토크 끄기', lambda i=i: pkt.write1ByteTxRx(
                        port, i, self.ADDR_TORQUE_ENABLE, 0)),
                    ('운영 모드', lambda i=i: pkt.write1ByteTxRx(
                        port, i, self.ADDR_OPERATING_MODE, 1)),
                    ('가속 프로파일', lambda i=i: pkt.write4ByteTxRx(
                        port, i, self.ADDR_PROFILE_ACCEL, profile_accel)),
                    ('목표 속도 0 확인', lambda i=i: self._zero_goal(i)),
                    ('토크 켜기', lambda i=i: pkt.write1ByteTxRx(
                        port, i, self.ADDR_TORQUE_ENABLE, 1)),
                    ('LED', lambda i=i: pkt.write1ByteTxRx(
                        port, i, self.ADDR_LED_RED, 1))):
                if not self._init_step(i, step, call, log):
                    return False
        return True

    # [수정 2026-12-17] 작업 지시 84(T-147): 아래 셋은 신규
    def _init_step(self, dxl_id: int, step: str,
                   call: Callable[[], tuple[int, int]],
                   log: Callable[[str], None],
                   tries: int = INIT_TRIES) -> bool:
        """초기화 한 단계를 성공할 때까지 tries 번 시도한다.

        Args:
            dxl_id: 모터 ID.
            step: 단계 이름(로그용).
            call: (통신 결과, 모터 오류)를 주는 함수.
            log: 실패를 남길 함수.
            tries: 시도 횟수.

        Returns:
            통신이 COMM_SUCCESS 이고 모터 오류 번호가 0 이면 True.
        """
        for n in range(1, tries + 1):
            try:
                res, err = call()
            except OSError as e:  # pyserial SerialException 의 상위
                res, err, why = PORT_ERROR, 0, str(e)
            else:
                why = ('목표 속도가 0 이 아님' if res == GOAL_NOT_ZERO
                       else self.packetHandler.getTxRxResult(res))
            if res == COMM_SUCCESS and not err & ERR_MASK:
                if err:
                    log(f'모터 {dxl_id} {step}: 하드웨어 경고(오류 {err})')
                return True
            log(f'모터 {dxl_id} {step} 실패 {n}/{tries}: 결과 {res}, '
                f'오류 {err} {why}')
            # 끊긴 통신이 남긴 '사용 중' 표시를 지움(T-59 와 같음)
            self.portHandler.is_using = False
            time.sleep(0.02)
        return False

    def _wait_ping(self, dxl_id: int, log: Callable[[str], None]) -> bool:
        """재부팅한 모터가 응답할 때까지 PING_WAIT 초 기다린다.

        Args:
            dxl_id: 모터 ID.
            log: 실패를 남길 함수.

        Returns:
            응답하면 True.
        """
        res, end = PORT_ERROR, time.monotonic() + PING_WAIT
        while True:
            try:
                _, res, _ = self.packetHandler.ping(self.portHandler, dxl_id)
            except OSError as e:
                log(f'모터 {dxl_id} ping 포트 오류: {e}')
            if res == COMM_SUCCESS:
                return True
            self.portHandler.is_using = False
            if time.monotonic() >= end:
                log(f'모터 {dxl_id} ping 실패: {PING_WAIT:g}초 동안 응답 '
                    f'없음(결과 {res})')
                return False
            time.sleep(0.05)

    def _zero_goal(self, dxl_id: int) -> tuple[int, int]:
        """목표 속도를 읽어 0 이 아니면 0 을 쓰고 다시 읽는다.

        토크를 켜는 순간 옛 목표 속도로 바퀴가 돌지 않게 한다.

        Args:
            dxl_id: 모터 ID.

        Returns:
            (통신 결과, 모터 오류). 끝내 0 이 아니면 GOAL_NOT_ZERO.
        """
        def read() -> tuple[int, int, int]:
            return self.packetHandler.read4ByteTxRx(
                self.portHandler, dxl_id, self.ADDR_GOAL_VELOCITY)

        goal, res, err = read()
        if res != COMM_SUCCESS or err & ERR_MASK or goal == 0:
            return res, err
        res, err = self.packetHandler.write4ByteTxRx(
            self.portHandler, dxl_id, self.ADDR_GOAL_VELOCITY, 0)
        if res != COMM_SUCCESS or err & ERR_MASK:
            return res, err
        goal, res, err = read()
        if res == COMM_SUCCESS and goal != 0:
            return GOAL_NOT_ZERO, err
        return res, err

    def set_double_rpm(self, rpm_l, rpm_r):
        """두 바퀴의 목표 속도를 한 SyncWrite 패킷으로 보낸다.

        Args:
            rpm_l: 왼쪽 모터 RPM(부호 = 모터 기준 회전 방향).
            rpm_r: 오른쪽 모터 RPM.

        Returns:
            패킷 전송이 성공하면 True. 모터가 실제로 따랐는지는 모른다.
        """
        velocities = [rpm_l, rpm_r]
        self.groupSyncWrite.clearParam()

        for i, dxl_id in enumerate(self.DXL_IDS):
            dxl_vel = int(velocities[i] * self.RPM_TO_VALUE_SCALE)
            # 32비트 값을 리틀 엔디언 4바이트로 나눔
            param = [DXL_LOBYTE(DXL_LOWORD(dxl_vel)), DXL_HIBYTE(DXL_LOWORD(dxl_vel)),
                     DXL_LOBYTE(DXL_HIWORD(dxl_vel)), DXL_HIBYTE(DXL_HIWORD(dxl_vel))]
            if not self.groupSyncWrite.addParam(dxl_id, param): return False

        return self.groupSyncWrite.txPacket() == COMM_SUCCESS

    def get_feedback(self):
        """두 모터의 현재 속도(RPM)와 위치(펄스)를 한 번에 읽는다.

        Present Velocity(128)와 Present Position(132)이 붙어 있어 128 부터
        8바이트를 읽는다. 위치는 누적 펄스(한 바퀴 4096, pinky_driver 기준).

        Returns:
            (rpm_l, rpm_r, pos_l, pos_r). 통신 실패면 (None, None, None, None).
        """
        self.groupBulkRead.clearParam()
        read_len = self.LEN_PRESENT_VELOCITY + self.LEN_PRESENT_POSITION
        
        for dxl_id in self.DXL_IDS:
            self.groupBulkRead.addParam(dxl_id, self.ADDR_PRESENT_VELOCITY, read_len)

        if self.groupBulkRead.txRxPacket() != COMM_SUCCESS:
            return None, None, None, None
        
        id_l, id_r = self.DXL_IDS[0], self.DXL_IDS[1]
        if not self.groupBulkRead.isAvailable(id_l, self.ADDR_PRESENT_VELOCITY, read_len) or \
           not self.groupBulkRead.isAvailable(id_r, self.ADDR_PRESENT_VELOCITY, read_len):
            return None, None, None, None

        vel_raw_l = self.groupBulkRead.getData(id_l, self.ADDR_PRESENT_VELOCITY, self.LEN_PRESENT_VELOCITY)
        pos_raw_l = self.groupBulkRead.getData(id_l, self.ADDR_PRESENT_POSITION, self.LEN_PRESENT_POSITION)
        
        vel_raw_r = self.groupBulkRead.getData(id_r, self.ADDR_PRESENT_VELOCITY, self.LEN_PRESENT_VELOCITY)
        pos_raw_r = self.groupBulkRead.getData(id_r, self.ADDR_PRESENT_POSITION, self.LEN_PRESENT_POSITION)
        
        # 부호 없는 32비트 -> 부호 있는 값(2의 보수)
        if vel_raw_l > 2**31: vel_raw_l -= 2**32
        if pos_raw_l > 2**31: pos_raw_l -= 2**32
        rpm_l = vel_raw_l / self.RPM_TO_VALUE_SCALE

        if vel_raw_r > 2**31: vel_raw_r -= 2**32
        if pos_raw_r > 2**31: pos_raw_r -= 2**32
        rpm_r = vel_raw_r / self.RPM_TO_VALUE_SCALE

        return rpm_l, rpm_r, pos_raw_l, pos_raw_r