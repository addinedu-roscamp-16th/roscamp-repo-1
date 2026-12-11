"""Frybot Cooking Package: 조리 팔 A(치킨) / B(웍)의 소프트웨어.

SW 아키텍처 v016 대응:
  FrybotArm Master Controller -> master_controller.py
  FrybotArm Controller        -> cook_arm_driver.py(실물),
                                 arm_controller.py(대역)
  Camera Streamer             -> camera_streamer.py
그 밖의 모듈:
  tool_motion               젯코봇 도구 동작(셀 작업, config/cell_motions.yaml)
  cell_motion·team_motion   한 팔 궤적 작업 키프레임, 팀 동작 JSON 구간
  cell_types                구간·하위 작업·키프레임 자료형
  job_params                params_json 읽기
  arm_motion(대역 자세), cooking(조리 단계), fms_watch(관제 생존 신호)
[수정 2026-12-11] 작업 지시 48 E(T-115): 양팔 셀 IK·웍질 궤적(cook_cell·
choreography·kinematics·wok_toss)과 1단계 시뮬 도구(cell_check·cell_demo·
cell_scene) 삭제, 셀 작업 시간표 실행(cell_motion.TimelineRun) 삭제
"""

# 조리 팔 ID. frybot_control/layout.py 의 COOK_ARMS 키와 같아야 함.
ARM_IDS = ('cook_arm_a', 'cook_arm_b')

# Task Manager 가 조리 팔 작업을 보내는 액션 (Master Controller 가 받음).
MASTER_ACTION = '/frybot_arm/arm_job'
