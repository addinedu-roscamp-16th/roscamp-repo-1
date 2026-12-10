"""Frybot Cooking Package: 조리 팔 A(치킨) / B(웍)의 소프트웨어.

SW 아키텍처 v016 대응:
  FrybotArm Master Controller -> master_controller.py
  FrybotArm Controller        -> cook_arm_driver.py(실물),
                                 arm_controller.py(대역)
  Camera Streamer             -> camera_streamer.py
그 밖의 모듈:
  cell_motion·team_motion   셀 작업 시간표 실행, 팀 동작 JSON 구간
  cook_cell·choreography·kinematics·wok_toss  양팔 셀 IK·웍질 궤적
  cell_check·cell_demo·cell_scene  1단계 시뮬 도구
  arm_motion(대역 자세), cooking(조리 단계), fms_watch(관제 생존 신호)
"""

# 조리 팔 ID. frybot_control/layout.py 의 COOK_ARMS 키와 같아야 함.
ARM_IDS = ('cook_arm_a', 'cook_arm_b')

# Task Manager 가 조리 팔 작업을 보내는 액션 (Master Controller 가 받음).
MASTER_ACTION = '/frybot_arm/arm_job'
