"""pytest 를 켜면 ROS 통신을 실기기와 나눈다(src/frybot 아래 시험 전체).

[수정 2026-12-17] 신규(T-148). 터미널의 ROS_DOMAIN_ID(실기기와 같은 73)로
시험을 돌렸다가, 시험이 낸 빈 생존 신호가 켜져 있던 로봇의 전체 정지를 풀었다.
시험 파일이 rclpy 를 부르기 전에 바꿔야 해서 불러오는 순간 바꾼다. 하위
프로세스는 이 환경을 물려받는다. 어느 폴더에서 켜도 이 파일을 찾도록 옆에
pytest.ini 를 둔다(없으면 패키지의 setup.py 에서 찾기를 멈춤).
"""
import os

TEST_DOMAIN = '99'
# 다른 PC·로봇을 찾게 하는 설정은 지움
_DROP = ('ROS_STATIC_PEERS', 'ROS_DISCOVERY_SERVER', 'ROS_LOCALHOST_ONLY')


def _isolate() -> None:
    """시험용 도메인, 이 PC 안에서만 통신으로 바꾼다."""
    os.environ['ROS_DOMAIN_ID'] = TEST_DOMAIN
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    for name in _DROP:
        os.environ.pop(name, None)


_isolate()


def pytest_report_header() -> str:
    """시험 머리글에 쓰는 도메인을 보여 준다."""
    return f'ROS 시험 격리: 도메인 {TEST_DOMAIN}, LOCALHOST'
