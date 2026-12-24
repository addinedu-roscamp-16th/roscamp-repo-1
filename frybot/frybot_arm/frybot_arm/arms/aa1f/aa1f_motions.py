"""접시 이송 팔 aa1f(jetcobot_aa1f)의 동작.

transfer_plate(MOTION_TRANSFER_PLATE): 거치대의 접시를 카메라로 찾아 잡고, 서빙 로봇
(AMR) 쟁반의 파란 홈을 카메라로 찾아 올린 뒤 초기 자세 POSE_TRAY_OBS 로 돌아와 그리퍼를
엶. [수정 2026-12-18] 젯코봇 도구로 가르친 '접시옮기기1215'(고정 관절값 13단계, 교시 기록
config/motions/transfer_plate_1215.json)를 대체: 순서는 같고 자세 23 잡기·자세 16 놓기를
카메라로 바꿈. 거치대로 갈 때는 접시를 들고 오는 길(POSE_11·POSE_24)을 거꾸로 지나감
(원본의 자세 15 → 1 → 2 는 J1 을 0도까지 돌렸다 되돌리는 돌아가는 길이라 합침).
Task Manager → Master Controller → /jetcobot_aa1f/arm_job 으로 받음.
[수정 2026-12-23] transfer_plate2(MOTION_TRANSFER_PLATE2): 같은 동작, 오른쪽 홈(LOAD tray_slot 2).
tray_obs(MOTION_TRAY_OBS): 초기 자세로 가서 그리퍼 열기. 접시를 들고 있으면 움직이지도 열지도 않음.
rest(MOTION_REST): [수정 2026-12-21] 0 자세에서 대기(주문 시작과 끝).
fold(MOTION_FOLD): [추가 2026-12-24] AMR 주행용 접은 자세(팀 serving_arm.yaml 의 rest).
stand(MOTION_STAND): [추가 2026-12-24] AMR 충전소 도착 뒤 펴기, 0도(팀 serving_arm.yaml 의 home).
"""

# 접시옮기기1215 · 원본 자세 번호 · J1~J6 (도). [수정 2026-12-18] 거치대와 쟁반 사이 경유
# 자세 둘만 씀. 자세 23(잡기)·16(놓기)은 카메라 동작으로, 자세 15·1·2 는 경유를 합쳐서 뺌
# (값은 교시 기록 JSON 에 있음)
POSE_11 = [28.38, 6.94, -37.0, -42.09, 5.88, -22.23]   # 거치대 쪽 경유(높이 약 30 cm)
POSE_24 = [103.97, -11.07, -50.36, -26.19, 1.23, -30.0]  # 쟁반 쪽 경유(높이 약 24 cm)
# [수정 2026-12-18] POSE_24 J6 -116.89 → -30: 앞뒤 자세(홈 관측 -37, POSE_11 -22, 놓기 -34)와 맞춰
# 손목이 90° 돌았다 되돌아오는 왕복(갈 때·접시 들고 올 때)을 없앰. 팔 위치는 그대로.

# [수정 2026-12-18] transfer_plate 용 고정 자세. 명령값(처짐
# 보정 BIAS [-0.49, 1.21, 0.55, 1.05, 0, -0.31] 포함, 위 POSE_* 와 같은 형식)
# [수정 2026-12-22] 사용자: 쟁반의 두 홈이 한 화면에 다 들어오게 바꿈(예전 [94.95, 67.74, -124.95, 18.71, 1.31, -121.33])
POSE_TRAY_OBS = [105.1, 67.2, -126.4, 16.4, 0.4, -121.9]  # 초기(대기)=관측 자세: AMR 과 쟁반 전체를 내려다봄
# [수정 2026-12-19 16:30] 사용자: 손으로 맞춘 새 관측 자세로 바꿈(읽은 값 [95.44, 66.53, -125.5, 17.66, 1.31, -121.02]
# + BIAS). 예전 값 [94.69, -18.03, -10.43, -21.45, 3.25, -127.22] 에서는 J4 가 손목 무게를 못 버텨 수 분 만에
# 72°C 까지 오르고 처졌음. 새 자세는 5분 동안 J4 49°C 그대로.
# [수정 2026-12-19] 사용자: 12-17 손으로 맞춘 원래 관측 자세로 되돌림(J6 -37 → -127.22). 12-18 에 손목 90° 회전을
# 줄이려고 J6 를 -37 로 바꾼 뒤로는 카메라가 쟁반 밖을 봐 AMR 도착·홈을 못 봤음. 여기서 홈 2초 정지를 기다림.
# 이 자세의 카메라 화면은 쓰지 않음(MOTION_TRAY_OBS 는 카메라 안 씀). 팔 위치는 그대로.
TRAY_OBS_GRIP = 100                                              # 초기 자세에서 그리퍼 열기(도착한 뒤)
POSE_OBS = [29.28, -54.33, -66.99, 37.99, 1.05, -15.4]          # 거치대 자세 2: 원래 옮기던 자리의 접시를 봄
# [수정 2026-12-23] 사용자: 접시 두 개가 다 보이는 거치대 자세 1(위 POSE_OBS 가 거치대 자세 2). POSE_OBS 에서 수직 30 mm 위,
# 화면 위쪽(뒤 접시 쪽)으로 35 mm. 13:08 실물에서 이 명령으로 [22.41, -48.69, -64.16, 24.69, 2.1, -22.67] 에 섬
POSE_OBS1 = [21.37, -46.21, -63.03, 25.73, 1.57, -23.3]

# [수정 2026-12-18] transfer_plate 속도(2026-12-17 실물에서 정함)
SPEED = 20          # 기본 이동 SDK 속도(부드러운 재생의 최고 속도)
SPEED_SLOW = 10     # 접시 위로 내려가기·트레이에 내려놓기
# [수정 2026-12-22] 사용자: 이동을 지금의 1.7배로. 접시로 다가가 닫고 들기 시작(LIFT), 내려놓고 올라오기 시작(UP)은 예전 속도 그대로
FAST = 1.7          # 빈손 이동 배수
CARRY = 1.5         # 접시를 들고 옮길 때 배수(사용자 2026-12-17: 1.5배). 아래 두 값의 기준
CARRY_FAST = 2.5    # 접시를 들고 옮길 때: 1.5 x 1.7 = 2.55 이지만 재생 속도 한도(SDK 50 = 20 x 2.5)까지만
LIFT = 0.9          # 들기 첫 30 mm. 뒤 구간이 빨라져 출발이 당겨지는 만큼 1.5 에서 낮춰 걸리는 시간이 예전과 같음
UP = 1.0            # 놓고 올라오는 첫 40 mm. 예전 속도 그대로
PAUSE = 0.6         # 멈춰 기다리는 시간 배수(사용자 2026-12-17: 0.6배)
ENTRY_TOL = 8.0     # MOTION_TRANSFER_PLATE 시작 자세가 POSE_TRAY_OBS 에서 이만큼(도) 안이어야 함

# [수정 2026-12-21] 사용자: aa1f 는 관측 자세에서 계속 서 있지 말고 0 자세에서 대기(J4 과열). MOTION_REST
# [수정 2026-12-23] 사용자: 쟁반 관측 자세에서 허리만 펴고 곧바로 선 자세를 새 0 자세로(J1·J5·J6 은 POSE_TRAY_OBS 그대로).
# 예전 [0, 0, 0, 0, 0, 0] 은 엔드이펙터를 돌려 끼워 손목이 돌아간 모습이고, 거기까지 몸통·손목을 돌리는 데 약 7초 더 걸림
POSE_REST = [105.1, 0.0, 0.0, 0.0, 0.4, -121.9]   # 대기(쉬는) 자세 = 0 자세
# [추가 2026-12-24] 사용자: AMR 이 달릴 때는 팀의 접은 자세. 12-21 에 서빙 명령을 이 구동부로 옮기며 빠졌던 것을 되살림.
# 값과 길(똑바로 선 0도 ↔ 접은 자세)은 팀이 11-20 실물로 정한 frybot_mobile/config/serving_arm.yaml 의 home·rest 그대로
POSE_STAND = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
POSE_FOLD = [0.0, 122.0, -148.0, 143.0, 0.0, 60.0]
# [추가 2026-12-24] 회수·반납 자리 표시 동작(serving_arm.yaml jobs, 그릇을 집지 않음)
POSE_COLLECT = [0.0, 30.0, 0.0, 0.0, 0.0, 0.0]
POSE_RETURN = [0.0, 0.0, 60.0, 0.0, 0.0, 0.0]
FOLD_GRIP = 0          # 접기 전 그리퍼(serving_arm.yaml rest_gripper)
REST_TOL = 5.0      # 지금 자세가 POSE_REST 에서 이만큼(도) 안이면 움직이지 않음(12-21 도착 차이 최대 1.93)


# 고정 관절값 작업 없음: 접시옮기기1215 는 아래 transfer_plate 가 대체함
JOBS = {}


# [수정 2026-12-18] 접시옮기기1215 를 대체한 카메라 동작. robot 은 aa1f_transfer.Transfer:
# moveJ·gripper_open 은 원본과 같은 뜻(부드러운 재생), 나머지는 카메라를 쓰는 단계
def transfer_plate(robot, side='left'):
    """접시 한 개 옮기기: 관측 자세에서 시작 → 거치대의 접시를 쟁반의 정해진 홈에 올림 → 0 자세.

    [수정 2026-12-23] 결정 12: 한 번에 한 개(거치대에 두 개면 뒤쪽부터). 홈은 관제가 정함: transfer_plate = 왼쪽,
    transfer_plate2 = 오른쪽. 그 홈이 차 있으면 놓지 않음.
    결정 1: 빈손이면 한 번 더 → 안 되면 0 자세(aa1f_transfer.Transfer.stopped). 접시를 들었으면 놓는 것으로 이어 가고
    (deliver), 못 놓으면 놓을 자리 2 cm 위에서 든 채 대기.

    Args:
        robot: aa1f_transfer.Transfer.
        side: 놓을 홈('left'·'right', 관측 사진 기준).
    """
    if robot.holding():  # 전에 접시를 든 채 멈춤: 그리퍼를 열지 않고 홈만 다시 봄
        robot.find_groove_held(side)
    else:
        # 00 관측 자세: 빈손으로 쟁반의 파란 홈 찾기(놓을 자리 계산)
        robot.again(lambda: robot.find_groove(side), back=robot.goto_tray_obs)
        robot.moveJ(POSE_24)  # 쟁반 쪽 경유(01~03 자세 1·2 대신, 들고 오는 길을 거꾸로)
        robot.moveJ(POSE_11)  # 거치대 쪽 경유
        robot.gripper_open()  # 02 그리퍼 열기
        # 04~07 거치대 자세 2 → 거치대 자세 1(개수) → 접시 잡고 들기
        robot.again(robot.grasp_first, back=robot.back_from_holder)
    robot.deliver()  # 08~13 자세 11 → 24 → 파란 홈에 맞춰 놓고 그리퍼 열기
    robot.home()  # 14~15 관측 자세 POSE_TRAY_OBS + 그리퍼 열기, 관측 사진으로 놓기 확인
    robot.rest()  # [수정 2026-12-22] 사용자: 관측 자세는 관절이 뜨거워지므로 바로 0 자세로


def tray_obs(runner, canceled, feedback, speed=None):
    """초기(대기) 자세: POSE_TRAY_OBS 로 부드럽게 이동한 뒤 그리퍼를 엶(TRAY_OBS_GRIP)."""
    from frybot_arm.arms.aa1f import aa1f_transfer
    return aa1f_transfer.play_tray_obs(runner, canceled, feedback, speed)


def rest(runner, canceled, feedback, speed=None):
    """[수정 2026-12-21] 대기 자세: 지금 자세에서 안전한 길로 0 자세(POSE_REST)에 가서 그리퍼를 엶(접시를 들고 있으면 거절)."""
    from frybot_arm.arms.aa1f import aa1f_transfer
    return aa1f_transfer.play_rest(runner, canceled, feedback, speed)


def fold(runner, canceled, feedback, speed=None):
    """[추가 2026-12-24] 주행용 접은 자세(POSE_FOLD): 팔을 세운 뒤 그리퍼를 닫고 접음."""
    from frybot_arm.arms.aa1f import aa1f_transfer
    return aa1f_transfer.play_fold(runner, canceled, feedback, speed)


def stand(runner, canceled, feedback, speed=None):
    """[추가 2026-12-24] 충전소 대기 자세(POSE_STAND, 0도): 접혀 있으면 펴고, 아니면 세운 뒤 돌림. 그리퍼는 그대로."""
    from frybot_arm.arms.aa1f import aa1f_transfer
    return aa1f_transfer.play_fold(runner, canceled, feedback, speed, fold=False)


def _dishes_track(pose):
    """[추가 2026-12-24] 회수·반납 자리 표시 동작: 0도 → pose → 0도 → 접은 자세(예전 serving_arm_driver)."""
    def track(runner, canceled, feedback, speed=None):
        from frybot_arm.arms.aa1f import aa1f_transfer
        return aa1f_transfer.play_fold(runner, canceled, feedback, speed, via=pose)
    return track


def _camera_track(side):
    """구동부 연결: 접시 옮기기를 카메라 단계로 실행하는 함수(놓을 홈 side 를 정해 둠)."""
    def track(runner, canceled, feedback, speed=None):
        from frybot_arm.arms.aa1f import aa1f_transfer
        return aa1f_transfer.run(runner, canceled, feedback, lambda robot: transfer_plate(robot, side))
    return track


# 궤적 재생 동작(joint_motion.tracks_for): 구동부가 MOTION_<이름> 으로 받아
# (runner, canceled, feedback, speed) 로 부름
# [수정 2026-12-23] transfer_plate2: 관제 tray_slot 2(LOAD/slot2) = 오른쪽 홈
TRACKS = {'transfer_plate': _camera_track('left'), 'transfer_plate2': _camera_track('right'),
          'tray_obs': tray_obs, 'rest': rest, 'fold': fold, 'stand': stand,
          'collect_dishes': _dishes_track(POSE_COLLECT), 'return_dishes': _dishes_track(POSE_RETURN)}


# [추가 2026-12-23] 대기 자세 복귀(joint_motion.recover)
def rest_poses():
    """쉬는 자세 목록."""
    return [POSE_REST, POSE_FOLD, POSE_STAND]   # [수정 2026-12-24] 접은 자세·0도도 쉬는 자세


def recover_plan(state):
    """복귀 계획(움직이지 않음). 접시를 들었으면 0 자세로 가면 쏟아지므로 사람이 받음.

    Args:
        state: 들고 있는 것의 기록 + angles(지금 관절값, 못 읽으면 없음).

    Returns:
        dict: parts('base' = 빈손으로 0 자세), auto, need_person.
    """
    if state['holding']:
        return {'need_person': '접시를 들고 있음: 접시를 받은 뒤 MOTION_REST 또는 새 LOAD'}
    q = state.get('angles')
    done = q is not None and any(max(abs(a - b) for a, b in zip(q, p)) <= REST_TOL for p in rest_poses())
    return {'parts': [] if done else ['base'], 'auto': True}


def recover(robot, part):
    """복귀 한 부분을 실행. 'OK' 또는 사유."""
    if part != 'base':
        return f'BAD_PART {part!r}'
    return robot.track(rest)


if __name__ == '__main__':
    if __package__:
        from frybot_arm.core.joint_motion import run
    else:   # [수정 2026-12-19] 파일로 직접 실행: 패키지 루트를 경로에 넣고 패키지 모듈을 씀
        import sys
        from pathlib import Path
        sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
        from frybot_arm.core.joint_motion import run
    run('aa1f', TRACKS)
