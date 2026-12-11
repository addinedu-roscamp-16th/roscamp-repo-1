"""frybot_ai 패키지 설치 설정(ament_python).

[수정 2026-11-24] 새 파일: AI 서버(guest_tracker)와 런치를 설치한다.
"""

from glob import glob

from setuptools import setup

package_name = 'frybot_ai'
setup(
    name=package_name, version='0.1.0', packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        # [수정 2026-12-10] 작업 지시 43: occupancy_cam 의 구역 초안
        # (config/occupancy_zones_c920.yaml) 설치를 지움. 자리 점유는
        # tools/occupancy_lab 이 판정하고 occupancy_lab_sender 가 보냄
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='OneTeam', maintainer_email='oneteam@example.com',
    # [수정 2026-12-10] 작업 지시 43: occupancy_cam 대신 occupancy_lab 송신기
    description='FryBot AI server (YOLO guest tracking, table occupancy '
                'sender occupancy_lab_sender)',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        # 손님 추적(YOLO). 보통은 런치가 가상 환경 Python 으로 띄움
        'guest_tracker = frybot_ai.guest_tracker:main',
        # [수정 2026-12-10] 작업 지시 43: occupancy_cam(C920 기준 화면 차이
        # 판정)을 지움(사용자 지시: 자리 점유는 tools/occupancy_lab 사용).
        # occupancy_lab 판정을 TABLE_OCCUPANCY 로 central_control 에 보냄
        'occupancy_lab_sender = frybot_ai.occupancy_lab_sender:main',
    ]},
)
