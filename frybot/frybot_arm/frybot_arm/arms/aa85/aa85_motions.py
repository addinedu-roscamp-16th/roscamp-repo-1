"""오른팔 aa85. J1~J6 단위는 도. 그리퍼 정지는 실제 파지 성공을 보장하지 않는다.

[수정 2026-12-14] 실행 규칙(joint_motion.execute): 동작의 첫 moveJ 는 속도 20
이하로 감(젯코봇 도구와 같음). 시작 자세 3° 검사는 없앰. 관절 한계·J6 경계·
오류 코드(충돌 보호) 검사는 움직이기 전에 함. 속도는 params_json 의 speed
(없으면 구동부 speed). 예:
  ros2 action send_goal /cook_arm_a/arm_job frybot_interfaces/action/ArmJob \\
    "{arm_id: cook_arm_a, job: MOTION_HOME, params_json: '{\\"speed\\": 20}'}" --feedback
PC 에서 짧게: python3 -m frybot_arm.arms.aa85.aa85_motions home --speed 20

[수정 2026-12-18] 실행기를 aa85_live(부드러운 이동)로 바꿈(TRACKS). 위 검사는 같고, 이동은 한 자세씩
멈추는 대신 최소저크 궤적을 흘려보냄. moveJ 옵션: via=True(멈추지 않고 지나감), speed=배수(1.0 기본,
요청 speed 40 = 최고 20 도/초), near=True(0.5 배).
[수정 2026-12-22] 사용자: 접시·주걱을 잡거나 놓는 순간(slow=True)만 빼고 모든 이동 1.7배(aa85_live.MOVE_X). robot.hold(초). 자세한 것은 aa85_live.py 머리말.
"""
POSE_1 = [0.43, 0.17, -0.26, -0.43, -0.26, -0.08]  # 원래 POSE_5
POSE_2 = [16.61, 30.23, -65.65, -48.86, -3.16, 19.24]  # 원래 POSE_8
# [수정 2026-12-17] 로봇·접시 홈을 함께 옮긴 뒤 다시 맞춘 놓기 자세(place_plate 전용).
# POSE_3: 접시를 든 채 화면 기준으로 위치를 맞추고 그리퍼를 눈으로 직각으로 세운 자세.
# POSE_4: 파란 테이프 기준으로 맞춘 뒤 손 축을 따라 25 mm 내려 실제로 놓아 본 자세.
POSE_3 = [84.81, -0.96, -116.45, 30.49, -0.08, 89.73]  # 원래 POSE_9_D17
POSE_4 = [84.59, -10.66, -124.25, 47.89, 0.26, 89.33]  # 원래 POSE_25_D17
POSE_5 = [167.34, 45.17, -64.86, -59.15, -24.16, 79.71]  # 원래 POSE_35. [수정 2026-12-18] 주걱 잡으러 가는 자세(사용자 실물 맞춤: 화면 왼쪽 10 cm·오른쪽 2 cm·아래 2 cm 뒤 손으로 옮김). 원래 [88.85, 21.44, -53.08, -35.5, 3.42, 7.11]
POSE_6 = [131.83, 25.83, -92.19, -15.29, -5.62, 45.43]  # 원래 POSE_36. [수정 2026-12-18] 주걱 잡기 직전(사용자 실물 맞춤, 태그 23 기준 위치에서). 실행 때는 POSE_5 에서 본 태그 23 이 옮겨진 만큼 옮겨서 감. 원래 [131.22, 40.16, -112.14, -1.93, -10.63, 43.59]
POSE_7 = [129.02, 27.15, -113.02, 4.3, -5.44, 43.06]  # 원래 POSE_38. [수정 2026-12-18·19] 주걱 잡기(아래 자리, 사용자 실물 맞춤: POSE_6 에서 바닥 쪽 2.9 cm·화면 위 0.5 cm·0.1 cm 낮춤, 12-19 화면 오른쪽 0.3 cm, 닫으면 11). 실행 때는 태그 23 이동량만큼 옮겨서 감. 원래 [131.22, 29.88, -112.14, -0.52, -6.85, 50.88]
POSE_8 = [131.83, 6.76, -35.85, -52.82, -5.53, 44.56]  # 원래 POSE_39. [수정 2026-12-19] 주걱 빼기(사용자 실물 맞춤: POSE_7 에서 잡고 위로 9 cm 직선, 화면 아래쪽 약 1.1 cm, J6 오른쪽 2 도, 화면 오른쪽 0.6 cm). 원래 [132.09, 22.32, -56.16, -42.71, -6.76, 51.06]
POSE_9 = [59.41, 67.06, -88.59, -18.01, 2.81, 29.61]  # 원래 POSE_34. [수정 2026-12-19] 쓸기 시작(주걱 든 채, 사용자 손 맞춤). 원래 [28.3, 89.38, -84.99, -36.47, 10.45, 13.27]
POSE_10 = [28.47, -4.74, -68.73, 1.58, 38.4, 13.53]  # 원래 POSE_16
POSE_11 = [31.37, 8.78, -91.14, -3.25, 37.96, 5.88]  # 원래 POSE_17. [수정 2026-12-19] 쓸기(사용자 실물 맞춤: 원래 자세에서 카메라 방향 1.5 cm 전진·화면 아래 1.8 cm). 원래 [28.65, -3.69, -69.43, -15.73, 37.61, 2.9]
POSE_12 = [28.74, 8.7, -68.37, -5.09, 24.08, 24.96]  # 원래 POSE_18
POSE_13 = [41.22, 10.37, -85.78, -3.33, 30.84, 34.8]  # 원래 POSE_64. [수정 2026-12-19] 쓸기 끝(주걱 든 채, 사용자 손 맞춤). 원래 [28.56, 0.43, -85.34, -4.57, 42.97, 30.67]
POSE_14 = [131.83, 45.7, -55.45, -56.33, -12.91, 51.15]  # 원래 POSE_44
# [수정 2026-12-21] POSE_15 는 place_turner 에서 더 쓰지 않음(꽂는 높이 34.5 mm 의 출처로만 남김: calib turner.place.release_mm)
POSE_15 = [140.62, 38.49, -101.86, -14.58, -10.63, 52.73]  # 원래 POSE_66. [수정 2026-12-19] 주걱 꽂으러 내려가는 자세(사용자 실물 맞춤: POSE_7->POSE_8 의 30% 지점에서 카메라 5 도 낮춤·화면 아래 약 0.8 cm, 잡기 자리보다 약 3.4 cm 위). 원래 [131.92, 22.85, -69.25, -35.41, -5.0, 48.86]
POSE_16 = [91.14, 9.84, -40.6, -41.83, 2.98, 9.66]  # 원래 POSE_51
POSE_17 = [0.35, -0.52, 0.87, 0.61, -0.7, 0.52]  # 원래 POSE_31 (cell_return 초기자세). [수정 2026-12-19] 옛 POSE_17(원래 29, 중간 경유)은 사용자 결정으로 뺌

# 치킨튀기기 · 자세 번호 = cook_fried_chicken 순서(12-18 사용자), 줄 끝 주석 = 원래 이름 · J1~J6 (도)
FRY_1 = [0.0, 0.79, 0.35, 0.52, 0.08, -0.61]  # 원래 FRY_18
# [수정 2026-12-18] FRY_2 = 바구니 관측 자세(사용자 확인): 태그 24 + 바구니 전체 + 튀김기 칸 테두리가 한 화면,
# 태그 수평(J6 맞춤). 받침대를 앞으로 옮긴 뒤 다시 정함. 원래 값 [-12.0, -35.06, 3.25, -9.75, 11.25, -1.0]
FRY_2 = [-14.41, 3.25, -38.32, 2.98, 12.83, -7.2]  # 원래 FRY_1
# [수정 2026-12-18] FRY_3·FRY_4 = 기준 바구니 위치(튀김기 오른쪽)에서 사용자가 맞춘 잡기 전·잡기 자세.
# 실행 때는 관측 자세에서 태그 24 를 보고 바구니가 옮겨진 만큼 옮겨서 감(aa85_basket.py).
# 원래 값 FRY_3 [-12.39, -73.0, -60.0, 138.6, 13.88, 7.2], FRY_4 [-8.17, -94.0, 2.98, 90.26, 6.76, 2.0]
FRY_3 = [-7.73, -65.03, -75.32, 142.55, 8.7, 2.19]  # 원래 FRY_21
# [작업 중 2026-12-17] J6 화면 수평 보정 값. 받침대를 옮긴 뒤에는 손잡이와 부딪혀서 다시 맞춰야 함.
# FRY_3 = [-12.39, -73.3, -59.76, 138.33, 14.15, 0.43]
FRY_4 = [-6.94, -73.21, -56.95, 131.57, 7.82, 2.1]  # 원래 FRY_3. FRY_3 에서 수평 20 mm 앞(잡기)
FRY_5 = [-11.68, -86.3, 59.0, 17.75, 13.27, -6.76]  # 원래 FRY_4
FRY_6 = [-11.16, -100.0, 57.0, 34.71, 10.89, -3.25]  # 원래 FRY_5
FRY_7 = [-10.19, -101.0, 56.16, 40.6, 9.14, -1.31]  # 원래 FRY_7
FRY_8 = [-3.42, -31.72, -42.62, 64.59, -2.9, 4.74]  # 원래 FRY_17
FRY_9 = [-40.07, 2.46, -91.49, 77.43, 11.25, 13.53]  # 원래 FRY_19
FRY_10 = [-78.83, -56.68, 56.42, -63.19, 28.47, 14.41]  # 원래 FRY_9
FRY_11 = [-105.73, -79.1, 72.68, -66.44, 45.17, 64.68]  # 원래 FRY_20
FRY_12 = [-98.78, -52.82, 72.59, -31.72, 74.17, 26.98]  # 원래 FRY_12
FRY_13 = [-31.64, -72.77, -1.4, 77.6, 31.37, 0.96]  # 원래 FRY_13
FRY_14 = [-26.89, -77.51, 4.57, 61.78, 20.56, -6.85]  # 원래 FRY_22
FRY_15 = [56.38, -5.98, -17.48, -66.28, 0.61, 58.05]  # 원래 FRY_25. [수정 2026-12-18] 접시 든 채 그리퍼 수직(접시 수평), TCP 높이 = FRY_16 과 같음, 사용자 실물 맞춤. 원래 [46.49, -9.66, -20.12, -50.27, 6.41, 47.19]
FRY_16 = [40.12, -21.41, -22.75, -33.1, -9.9, 44.0]  # 원래 FRY_26. [수정 2026-12-18] 사용자 실물 맞춤(화면 오른쪽 약 3.4 mm). 원래 [41.3, -23.2, -19.77, -34.98, -10.45, 44.64]
FRY_17 = [40.76, -15.03, -22.58, -44.13, -2.0, 47.16]  # 원래 FRY_27. [수정 2026-12-18] 사용자 실물 맞춤(화면 왼쪽 2 mm). 원래 [40.25, -14.32, -23.64, -43.76, -1.93, 46.66]
FRY_18 = [41.29, -20.67, -31.23, -19.15, -20.7, 44.46]  # 원래 FRY_28. [수정 2026-12-18] FRY_17 과 같이 화면 왼쪽 2 mm(FRY_17 -> FRY_18 직선 밀기). 원래 [40.86, -19.86, -32.6, -18.45, -20.56, 44.03]

# [수정 2026-12-18] 들어 올리고 터는 자세: 원래 잡기 자세(FRY_4 의 원래 값)에서 움직인 양만큼 '실제로 잡은 자리'에서
# 움직임(그리퍼를 닫은 뒤 moveJ 가 이 자세면 aa85_basket 이 계산). FRY_5 = 74 mm 위, FRY_6 = 37 mm 위(털기), FRY_7 = 45 mm 위,
# FRY_8 = 100 mm 위(튀김기 밖). FRY_9 부터는 고정값
FROM_GRASP = (FRY_5, FRY_6, FRY_7, FRY_8)


# ros2 action send_goal /cook_arm_a/arm_job frybot_interfaces/action/ArmJob "{arm_id: cook_arm_a, job: MOTION_OPEN_START}" --feedback
def open_start(robot):
    """초기자세 · 원본 01~01번"""
    robot.gripper_open()  # 01 그리퍼 열기 2
    # [추가 2026-12-23] 사람이 물건을 받고 여는 동작: 들고 있던 것의 기록을 지움. 놓아 둔 볶음밥 접시 기록은
    # 남겨 RECOVER 가 치우게 함(지우면 다음 접시를 그 위에 놓음). 이미 빈손일 때 보내면 모두 지움
    if robot.held.get()['holding'] is None:
        robot.held.clear()
    else:
        _fry_done(robot)


# [수정 2026-12-14] 어느 자세에서든 홈(POSE_1)으로. 전에는 홈 3° 근처에서만 됐음.
# 1) J1·J6 은 그대로 두고 J2~J5 만 홈 값으로(팔을 먼저 세움) 2) 전체를 홈으로.
# J6 가 180° 넘게 돌아야 하면 움직이지 않고 거부함. 두 팔·작업대 간섭은 현장 확인 필요
# ros2 action send_goal /cook_arm_a/arm_job frybot_interfaces/action/ArmJob "{arm_id: cook_arm_a, job: MOTION_HOME}" --feedback
def home(robot):
    """초기자세 · 원본 03~03번"""
    robot.moveJ(POSE_1, only=(2, 3, 4, 5))  # 팔 세우기(J1·J6 유지)
    robot.moveJ(POSE_1)  # 03


# ros2 action send_goal /cook_arm_a/arm_job frybot_interfaces/action/ArmJob "{arm_id: cook_arm_a, job: MOTION_PICK_PLATE}" --feedback
def pick_plate(robot):
    """접시 잡기 · 원본 04~08번"""
    # [수정 2026-12-18] 하드코딩 04~08(교시 자세 6 -> 11 -> 닫기·열기·닫기)을 카메라 접시 잡기로
    # (관측 -> 접시 있는 홈 숫자 순서 -> 테두리 맞춰 잡고 30 mm 들기).
    # [추가 2026-12-23] 새 볶음밥 접시: 앞 주문의 기록을 비우고 시작(결정 3)
    robot.held.set(placed=None, poured=False, fry_poured=False, wok_may_pour=False)
    robot.pick_plate_camera(home=POSE_1)


# ros2 action send_goal /cook_arm_a/arm_job frybot_interfaces/action/ArmJob "{arm_id: cook_arm_a, job: MOTION_PLACE_PLATE}" --feedback
def place_plate(robot):
    """접시 놓기 · 원본 09~14번"""
    # [수정 2026-12-17] 10·11 을 다시 맞춘 자세로. 13·14(닫기·열기)는 빼고 놓은 뒤 POSE_3 로 올라옴.
    # [수정 2026-12-18] PC 실물 확인(12-17): POSE_2 은 멈추지 않고 지나감, POSE_3 위에서 0.5 초 멈췄다가 내려놓기
    # [추가 2026-12-23] robot.held: 명령 전에 단계를 적음. 멈추면 recover 가 접시를 온 길로 되돌림(결정 3)
    robot.held.set(holding='plate', stage='plate_carry')
    robot.moveJ(POSE_2, via=True)  # 09 접시 운반(경유점)
    robot.moveJ(POSE_3)  # 10 배치 위치 접근
    robot.hold(0.5)  # 홈 위에서 잠깐 멈춤
    robot.held.set(stage='plate_lower')
    robot.moveJ(POSE_4, slow=True)  # 11 접시 놓기 직전
    robot.held.set(stage='plate_release')
    robot.gripper_open()  # 12 접시 해제
    robot.held.set(holding=None, stage='plate_placed', back=[], hand=None,
                   placed=robot.held.get()['data'].get('hand'))
    robot.moveJ(POSE_3, slow=True)  # 놓은 뒤 위로


# ros2 action send_goal /cook_arm_a/arm_job frybot_interfaces/action/ArmJob "{arm_id: cook_arm_a, job: MOTION_PICK_TURNER}" --feedback
def pick_turner(robot):
    """뒤집개 잡기 · 원본 15~19번"""
    robot.held.set(holding=None, stage='turner_look', back=[], blocked=False)   # [추가 2026-12-23]
    robot.moveJ(POSE_5)  # 15 뒤집개 쪽으로 전환(태그 23 전체가 보이는 자세)
    # [수정 2026-12-18] 사용자: 주걱 받침의 태그 23 을 보고, 받침이 옮겨진 만큼 잡기 직전·잡기 자세를 옮겨서 감(바구니와 같은 방식)
    robot.see_turner()
    robot.moveJ(POSE_6)  # 16 잡기 직전
    robot.moveJ(POSE_7, slow=True)  # 17 잡기
    robot.gripper_close()  # 18 뒤집개 잡기
    robot.moveJ(POSE_8, slow=True)  # 19 도구 이탈
    robot.held.set(stage='turner_carry', wok_may_pour=True)   # [추가 2026-12-23] 이 뒤로 웍이 부을 수 있음


# ros2 action send_goal /cook_arm_a/arm_job frybot_interfaces/action/ArmJob "{arm_id: cook_arm_a, job: MOTION_SERVE_RICE}" --feedback
def serve_rice(robot):
    """볶음밥 담아주기 · 원본 23~27번"""
    # [수정 2026-12-23] 속도는 구간마다 다름: segment_speeds(calib.json speed.serve_rice)
    robot.held.set(poured=True)   # 접시에 밥이 있음: 이 뒤로 접시는 사람이 치움(결정 4)
    robot.moveJ(POSE_9)  # 23
    robot.moveJ(POSE_10)  # 24
    robot.moveJ(POSE_11)  # 25
    robot.moveJ(POSE_12)  # 26
    robot.moveJ(POSE_13)  # 27


# ros2 action send_goal /cook_arm_a/arm_job frybot_interfaces/action/ArmJob "{arm_id: cook_arm_a, job: MOTION_PLACE_TURNER}" --feedback
def place_turner(robot):
    """뒤집개 놓기 · 원본 32~35번"""
    robot.check_turner_grasp()  # [추가 2026-12-21] 이 주걱을 잡은 기록 확인(없으면 움직이지 않고 멈춤)
    robot.moveJ(POSE_14)  # 32
    # [수정 2026-12-21] 사용자: 꽂으러 갈 때 거치대 위까지는 오지만 일직선으로 못 내려가 앞으로 튀어나옴.
    # 33·34(POSE_8 -> POSE_15 관절 보간)를 '이 주걱을 잡은 손끝 자세'의 수직선 위로 바꿈(aa85_basket.insert_turner,
    # 높이·속도는 calib.json turner.place). 원래: moveJ(POSE_8) -> moveJ(POSE_15) -> gripper_open()
    robot.insert_turner()  # 33 홈 바로 위 -> 34 수직 직선으로 내려감 -> 35 열어서 떨어뜨림 -> 위로 빠짐


# ros2 action send_goal /cook_arm_a/arm_job frybot_interfaces/action/ArmJob "{arm_id: cook_arm_a, job: MOTION_MOVE_FOOD_PLATE}" --feedback
def move_food_plate(robot):
    """음식담긴 접시 잡고 놓기 · 원본 38~47번"""
    robot.held.set(holding=None, stage='food_reach', back=[], poured=True)   # [추가 2026-12-23]
    robot.moveJ(POSE_16)  # 38
    # [수정 2026-12-19] 사용자: 39·40(원래 자세 9·45, 12-17 옮기기 전 값)을 접시 놓기에서 다시 맞춘 자세로(같은 접시 자리)
    robot.moveJ(POSE_3)  # 39 접시 위
    robot.held.set(back=[POSE_3])
    robot.moveJ(POSE_4, slow=True)  # 40 접시 잡기 높이
    robot.held.set(holding='plate', stage='food_carry')   # 음식이 담긴 접시: 멈추면 사람이 받음
    robot.gripper_close()  # 41 음식이 담긴 접시 잡기
    robot.moveJ(POSE_3, slow=True)  # [수정 2026-12-19] 잡은 뒤 홈에서 똑바로 위로(사용자 승인, 옆으로 끌림 방지)
    # [수정 2026-12-19] 사용자: 42~47(원래 자세 46·47·52·50)을 튀김 접시 놓기(cook_fried_chicken 26~31)와 같은 자세로(같은 자리에 놓음)
    robot.moveJ(FRY_15)  # 42 접시 수평(그리퍼 수직)
    robot.moveJ(FRY_16, line=True, slow=True)  # 43 직선으로
    robot.gripper_open()  # 44 접시 해제
    robot.held.set(holding=None, stage='handoff', back=[FRY_17])   # [추가 2026-12-23]
    robot.moveJ(FRY_17, slow=True)  # 45
    robot.held.set(back=[])
    robot.gripper_close()  # 46 그리퍼 닫기 6
    robot.moveJ(FRY_18, line=True, slow=True)  # 47 직선으로 밀기
    robot.held.clear()   # [추가 2026-12-23] 이 주문의 접시를 내놓음


# ros2 action send_goal /cook_arm_a/arm_job frybot_interfaces/action/ArmJob "{arm_id: cook_arm_a, job: MOTION_CELL_RETURN}" --feedback
def cell_return(robot):
    """제자리로 돌아가기 · 원본 48~50번"""
    robot.moveJ(POSE_17)  # 49 [수정 2026-12-19] 접시 민 자리에서 바로 초기자세(48 중간 경유는 뺌, 사용자 실물 확인)
    robot.gripper_open()  # 50 그리퍼 열기 6
    robot.held.set(holding=None)   # [추가 2026-12-23] 놓아 둔 볶음밥 접시 기록은 남김(끼운 튀김 뒤에도 옴)


def _fry_done(robot):
    """[추가 2026-12-23] 튀김을 내놓은 뒤의 기록: 놓아 둔 볶음밥 접시가 있으면 그것만 남기고, 없으면 지움."""
    if robot.held.get()['data'].get('placed'):
        robot.held.set(holding=None, stage='between', back=[], hand=None, fry_poured=False)
    else:
        robot.held.clear()


def _hand_off_fry_plate(robot):
    """[추가 2026-12-23] 튀김 20~31번: 부은 접시 잡기 → 인계 자리 밀기(cook_fried_chicken·fried_plate_handoff 공용)."""
    # [수정 2026-12-18] 20~25(고정값 접시 잡기)를 카메라 접시 잡기로 바꿈(사용자 요청, PC 실물 확인).
    # 원래(고정값): 교시 자세 23 -> 24 -> 닫기·열기·닫기 -> 23
    # [수정 2026-12-23] 부은 칸(calib plate.fry_slot)의 접시만 집음. 전에는 남은 것 중 작은 번호를 집어 엉뚱한 접시였음
    robot.pick_fry_plate(home=POSE_1)  # 20~25 관측 자세 -> 맞추며 내려가 잡기 -> 30 mm 들기
    robot.held.set(stage='food_carry')   # [추가 2026-12-23] 튀김이 담긴 접시
    robot.moveJ(FRY_15)  # 26 접시 수평(그리퍼 수직)
    # [수정 2026-12-24] 1번 칸에서는 손이 7.8도 기운 채 잡아 교시 자세 그대로 놓으면 접시가 옆으로 8.4도 기움(볶음밥 2.4도).
    # like=POSE_4: 볶음밥처럼 POSE_4 로 잡고 이 자세로 간 접시와 같은 기울기가 되게 손 자세를 고쳐 감.
    # FRY_15 는 그대로(완전히 고치면 팔이 닿지 않아 3.7 mm 낮아짐): FRY_16 까지 직선으로 가며 고르게 폄
    robot.moveJ(FRY_16, line=True, slow=True, like=POSE_4)  # 27 직선으로
    robot.plate_arrived()
    robot.gripper_open()  # 28 그리퍼 열기 4
    robot.fry_plate_released(FRY_17, like=POSE_4)
    robot.moveJ(FRY_17, slow=True, like=POSE_4)  # 29 손 기울기를 바꾸지 않고 접시에서 빠짐
    robot.moveJ(FRY_17, slow=True)  # 접시에서 빠진 뒤 교시 자세로
    robot.held.set(back=[])
    robot.gripper_close()  # 30 그리퍼 닫기 4
    robot.moveJ(FRY_18, line=True, slow=True)  # 31 직선으로 밀기
    _fry_done(robot)


# ros2 action send_goal /cook_arm_a/arm_job frybot_interfaces/action/ArmJob "{arm_id: cook_arm_a, job: MOTION_READY_FRY_PLATE}" --feedback
def ready_fry_plate(robot):
    """[신규 2026-12-23] 튀김을 붓는 칸(calib plate.fry_slot)에 빈 접시 준비. 튀김이 익는 동안 함.

    카메라로 그 칸을 보고, 비었으면 옆 칸 접시를 옮긴 뒤 다시 봄. 끝나면 빈손으로 초기 자세.
    """
    robot.held.set(holding=None, stage='plate_look', back=[], hand=None, fry_poured=False)
    robot.ready_fry_plate(home=POSE_1)


def cook_fried_chicken(robot):
    """치킨튀기기1215_02 · jetcobot_aa85 · 원본 31단계(+ 19 뒤 빠지기). robot = aa85_basket.Basket(카메라 단계 포함)."""
    # [추가 2026-12-23] robot.held: 명령 전에 단계를 적음. 놓아 둔 볶음밥 접시 기록(placed)은 그대로 둠
    robot.held.set(holding=None, stage='basket_look', back=[], hand=None, fry_poured=False)
    # [추가 2026-12-23] 붓는 칸의 접시 준비(MOTION_READY_FRY_PLATE)가 이 주문에서 끝났는지 확인. 안 했으면 여기서 함
    robot.ensure_fry_plate(home=POSE_1)
    robot.check_same_plate((FRY_16, FRY_17), like=POSE_4)   # [추가 2026-12-24] 인계 자세가 풀리는지 바구니를 잡기 전에 봄
    robot.held.set(stage='basket_look')
    robot.moveJ(FRY_1)  # 홈
    robot.gripper_open()
    robot.moveJ(FRY_2)  # 관측 자세
    # [수정 2026-12-18] 태그 24 로 바구니 위치를 보고 따라감: see_basket 뒤 그리퍼를 닫을 때까지의
    # moveJ 는 바구니가 옮겨진 만큼 옮겨서 감. FRY_3 은 위 -> 수직으로 내려감(|) -> 수평 전진(_)
    robot.wait_cooked(home=FRY_1)  # [수정 2026-12-18] 바구니 안에 생(연어색) 조각이 있으면 익을 때까지 기다림
    robot.see_basket(q_cmd=FRY_2, home=FRY_1)  # 관측 자세에서 바구니가 옮겨진 만큼 재기. [수정 2026-12-21] 지령값 기준
    robot.moveJ(FRY_3, back=30, up=50)  # FRY_3 의 30 mm 뒤, 50 mm 위
    # [수정 2026-12-24] 1.7배(x1.5 전 속도). 2.55배로 가면 J4 가 목표 143 도를 지나 146.25 도까지 감(2번 모두, 한계 145)
    robot.moveJ(FRY_3, back=30, speed=1.7 / 2.55)  # 수직으로 50 mm 내려감
    robot.moveJ(FRY_3, near=True)  # 잡기 전 - 수평으로 30 mm 전진
    robot.moveJ(FRY_4, near=True)  # 06 잡기(수평으로 20 mm 더 전진)
    robot.gripper_close()  # 07 그리퍼 닫기 - 이 뒤 FROM_GRASP 자세(FRY_5·FRY_6·FRY_7·FRY_8)는 잡은 자리 기준
    robot.moveJ(FRY_5)  # 08 들어 올리기
    robot.moveJ(FRY_6, speed=2.0)  # 09 털기(두 배 빠르게, 12-18 사용자 확인)
    robot.moveJ(FRY_5, speed=2.0)  # 10 털기
    robot.moveJ(FRY_7)  # 11 털기 끝(손 수평)
    # [수정 2026-12-23] 바구니를 든 공중 경유(FRY_9·12)는 서지 않고 지나감. 튀김기에서
    # 빠지는 FRY_8, 붓는 FRY_10·11, 내려놓기 앞 FRY_13 은 그대로 섬
    robot.moveJ(FRY_8)  # 12 튀김기 밖으로
    robot.moveJ(FRY_9, via=True)  # 13
    robot.moveJ(FRY_10)  # 14
    robot.held.set(fry_poured=True)   # [추가 2026-12-23] 이 뒤로 튀김 접시는 사람이 치움(결정 4)
    robot.fry_plate_used()   # 이 칸의 접시는 이제 빈 접시가 아님
    robot.moveJ(FRY_11, final='fry_pour')  # 15 [수정 2026-12-23] 최종 0.7 배(전에는 0.7 x 1.7 = 1.19, 결정 8). [수정 2026-12-24] 0.56 배(사용자: 그때 속도의 0.8배)
    robot.moveJ(FRY_12, via=True)  # 16
    robot.moveJ(FRY_13)  # 17
    # [수정 2026-12-24] 내려가며 앞으로 33 mm·손끝 숙이기 13 도를 0.8초에 함께 해 튀김기를 침. 튀김기 밖 높이(FRY_8)에서
    # FRY_14 와 같은 방향을 먼저 만들고, 방향을 바꾸지 않고 천천히 직선으로 내림
    robot.basket_in(FRY_14, out=FRY_8)  # 18 오른쪽 튀김기 칸
    robot.gripper_open()  # 19 그리퍼 열기(바구니 놓기)
    robot.basket_released(FRY_14, back=40, up=30)   # [추가 2026-12-23] 아래 두 줄과 같은 빠지는 길을 적음
    # [수정 2026-12-18] 손잡이에서 빠지기(12-18 실물 확인): 손 방향 그대로 수평 40 mm 뒤 -> 30 mm 위
    robot.moveJ(FRY_14, back=40, near=True)  # 손잡이에서 수평으로 빠짐
    robot.moveJ(FRY_14, back=40, up=30)  # 위로
    _hand_off_fry_plate(robot)  # 20~31


# ros2 action send_goal /cook_arm_a/arm_job frybot_interfaces/action/ArmJob "{arm_id: cook_arm_a, job: MOTION_FRIED_PLATE_HANDOFF}" --feedback
def fried_plate_handoff(robot):
    """튀김 접시 인계 · cook_fried_chicken 20~31번만(접시 잡기 → 인계 자리 밀기)

    [추가 2026-12-21] 사용자 요청: 튀김이 바구니를 놓은 뒤 멈췄을 때 뒷부분만 이어 감
    (12-18 PC 시험 experiments/aa85_fry/chicken_plate.py 와 같은 순서·자세).
    시작: 초기자세나 접시 관측 자세 근처(공중, 빈손). 바구니 손잡이 옆에서는 보내지 말 것
    (손잡이에서 빠지기 2줄은 FRY_14 기준이라 넣지 않음).
    """
    robot.held.set(fry_poured=True)   # [추가 2026-12-23] 이미 부은 뒤의 접시
    _hand_off_fry_plate(robot)


# 동작 이름 → 실행 함수. ros2 의 job 이름은 MOTION_ + 대문자(예: MOTION_PICK_PLATE)
# [수정 2026-12-18] place_plate·cook_fried_chicken 은 아래 TRACKS(aa85_live: 부드러운 이동)로 실행
# [수정 2026-12-14] '허용하는 시작 자세' 칸 삭제(3° 시작 검사 폐지). 순서 참고:
# open_start·home → pick_plate → place_plate → pick_turner → serve_rice →
# place_turner → move_food_plate → cell_return → home
# [수정 2026-12-19] 사용자: serve_rice_2(원래 POSE_57~60, 볶음밥 담아주기2) 폐기, 쓸기는 serve_rice 만
JOBS = {
    'open_start': open_start,
    'home': home,
    'serve_rice': serve_rice,
}   # [수정 2026-12-21] place_turner 는 TRACKS 로(잡은 자리 기준 꽂기). [수정 2026-12-24] cell_return 도 TRACKS 로


# [수정 2026-12-18] 실행(joint_motion.tracks_for): 구동부가 MOTION_<이름> 으로 받아 (runner, canceled,
# feedback, speed) 로 부름. 모든 동작이 aa85_live.Live(부드러운 이동·경유점·속도 배수)로 한 줄씩 실행되고,
# cook_fried_chicken 은 aa85_basket.Basket(카메라로 바구니 보기·따라가기·잡은 자리 기준 들기)으로 실행됨
def _live(fn):
    def track(runner, canceled, feedback, speed=None):
        from frybot_arm.arms.aa85 import aa85_live
        return aa85_live.run(runner, canceled, feedback, speed, fn, name=fn.__name__)
    return track


def _cook_fried_chicken_track(runner, canceled, feedback, speed=None):
    from frybot_arm.arms.aa85 import aa85_basket
    return aa85_basket.run(runner, canceled, feedback, speed, cook_fried_chicken, FROM_GRASP)


# [수정 2026-12-18] 부드러운 실행기는 카메라를 쓰거나 PC 에서 실물 확인한 동작만 씀: 카메라 접시 잡기, 태그 주걱 잡기, 접시 놓기,
# 치킨. 나머지는 joint_motion.execute(한 자세씩 보내고 멈춤 확인) 그대로(팀 구동부 시험 기준)
def _pick_plate_track(runner, canceled, feedback, speed=None):
    from frybot_arm.arms.aa85 import aa85_basket
    return aa85_basket.run(runner, canceled, feedback, speed, pick_plate, name='pick_plate')


def _pick_turner_track(runner, canceled, feedback, speed=None):
    from frybot_arm.arms.aa85 import aa85_basket
    return aa85_basket.run(runner, canceled, feedback, speed, pick_turner, name='pick_turner')


# [추가 2026-12-21] 주걱 놓기: 잡을 때 저장한 손끝 자세 기준으로 수직 꽂기(Basket.insert_turner)
def _place_turner_track(runner, canceled, feedback, speed=None):
    from frybot_arm.arms.aa85 import aa85_basket
    return aa85_basket.turner_place_error(runner.held) or aa85_basket.run(
        runner, canceled, feedback, speed, place_turner, name='place_turner')


# [추가 2026-12-23] 튀김을 붓는 칸에 접시 준비
def _ready_fry_plate_track(runner, canceled, feedback, speed=None):
    from frybot_arm.arms.aa85 import aa85_basket
    return aa85_basket.run(runner, canceled, feedback, speed, ready_fry_plate, name='ready_fry_plate')


# [추가 2026-12-21] 튀김 접시 인계(카메라 접시 잡기를 쓰므로 Basket 실행기)
def _fried_plate_handoff_track(runner, canceled, feedback, speed=None):
    from frybot_arm.arms.aa85 import aa85_basket
    return aa85_basket.run(runner, canceled, feedback, speed, fried_plate_handoff, name='fried_plate_handoff')


# [수정 2026-12-19] move_food_plate: 직선 이동(FRY_16·FRY_18 line=True)을 쓰므로 aa85_live 로
TRACKS = {'pick_plate': _pick_plate_track, 'pick_turner': _pick_turner_track, 'place_plate': _live(place_plate),
          'move_food_plate': _live(move_food_plate), 'cook_fried_chicken': _cook_fried_chicken_track,
          'fried_plate_handoff': _fried_plate_handoff_track,   # [추가 2026-12-21]
          'ready_fry_plate': _ready_fry_plate_track,   # [추가 2026-12-23]
          'place_turner': _place_turner_track,   # [추가 2026-12-21]
          # [수정 2026-12-24] SDK 이동 한 번(속도 51, 실측 65~69 도/초)이라 너무 빨랐음 -> 부드러운 궤적(첫 이동 상한, 최고 25.5 도/초)
          'cell_return': _live(cell_return)}


# [추가 2026-12-23] 결정 8: moveJ 마다의 최종 배율(1.0 = SDK 40). joint_motion.speeds_for 가 부름
def segment_speeds(name):
    """이름 동작(JOBS)의 구간별 최종 배율. calib.json speed 에 없으면 None(팔 기본 배수)."""
    from frybot_arm.vision import arm_vision
    value = arm_vision.calib('cook_arm_a')['speed'].get(name)
    return value if isinstance(value, list) else None


# ---- [추가 2026-12-23] 시작할 때 들고 있어도 되는 것 ----
# 여기 없는 작업(자세 파일 작업·TOOL_STEP·MOVE_XY 등 포함)은 빈손(None)일 때만. 되돌아가기(recover)는 이 검사를 안 지남
START_HOLD = {
    'open_start': (None, 'plate', 'food', 'turner', 'basket', 'unknown'),   # 사람이 물건을 받고 여는 동작
    'place_plate': ('plate',),
    'serve_rice': ('turner',),
    'place_turner': ('turner',),
}


def guard(runner, name, start):
    """들고 있는 것의 기록과 맞지 않는 동작이면 거절 사유(움직이지 않음). ''면 해도 됨.

    Args:
        runner: JobRunner.
        name: 이름 동작의 짧은 이름 또는 작업 이름.
        start: 지금 관절값(여기서는 안 씀).
    """
    s = runner.held.get()
    hold = s['holding']
    if hold == 'plate' and (s['stage'] == 'food_carry' or s['data'].get('fry_poured')):
        hold = 'food'       # 음식이 담긴 접시
    allowed = START_HOLD.get(name, (None,))
    if hold in allowed:
        return ''
    names = {None: '빈손', 'plate': '빈 접시', 'food': '음식이 담긴 접시', 'turner': '주걱', 'basket': '튀김 바구니',
             'unknown': '무엇을 들었는지 모름'}
    want = '·'.join(names[v] for v in allowed)
    return f'HOLDING_MISMATCH {name}: 기록은 {names[hold]}, 이 동작은 {want}일 때만. RECOVER 부터'


# ---- [추가 2026-12-23] 멈춘 뒤 되돌아가기(결정 3·4·5). 내용은 aa85_recover.py ----
def rest_poses():
    """대기 자세로 볼 자세(구동부 base 외)."""
    return [POSE_1, POSE_17, FRY_1]


# 사람이 할 일(NEED_PERSON 사유 끝에 붙음. 기록을 믿을 수 없을 때는 joint_motion.recover_plan 이 붙임).
# 그리퍼 값만으로는 빈손인지 확실하지 않아(aa85_basket.GRIP_CHECK 설명) 사람이 열어 줘야 기록이 풀림
UNKNOWN_HELP = ': 물건을 받치고 MOTION_OPEN_START 로 그리퍼를 연 뒤 빼내고 RECOVER'


def recover_plan(state):
    """움직이지 않고 되돌아갈 순서를 정한다(aa85_recover.plan)."""
    from frybot_arm.arms.aa85 import aa85_recover
    return aa85_recover.plan(state)


def recover(robot, part):
    """되돌리기 한 부분(turner, plate, base)을 실행한다(aa85_recover.run)."""
    from frybot_arm.arms.aa85 import aa85_recover
    return aa85_recover.run(robot, part)


def wok_stir(times, angles, elapsed, offset=0.):
    """9번 시각에 맞춘 동작 이름과 관절 목표. 양팔 모두 팀 도구의 0.12초 선행값 사용."""
    from frybot_arm.team_motion import angle_at
    t = elapsed - offset
    label = 'wok_stir' if 21.8 <= t < 24.4 else 'turner'
    return (label if 0 <= t <= 30.8 else 'sim_join',
            angle_at(times, angles, elapsed + .12))


if __name__ == '__main__':
    if __package__:
        from frybot_arm.core.joint_motion import run
    else:   # [수정 2026-12-19] 파일로 직접 실행: 패키지 루트를 경로에 넣고 패키지 모듈을 씀
        import sys
        from pathlib import Path
        sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
        from frybot_arm.core.joint_motion import run
    run('aa85', {**JOBS, **TRACKS})
