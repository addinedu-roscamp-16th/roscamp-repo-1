"""frybot_arm: Frybot Cooking Package (SW 아키텍처 v016)."""
from glob import glob

from setuptools import setup

package_name = 'frybot_arm'
setup(
    name=package_name,
    version='0.1.0',
    # [수정 2026-12-19] 패키지 정리: 역할별 하위 폴더도 설치
    packages=[package_name] + [f'{package_name}.{sub}' for sub in (
        'core', 'arms', 'arms.aa85', 'arms.aab4', 'arms.aa1f',
        'vision', 'kinematics')],
    # [수정 2026-12-21] 가상 시험(sim/, sim_env.bash)은 git·설치에서 뺌(사용자 지시)
    # [수정 2026-12-18] aa1f 탭: arm_data/<팔 이름>/(카메라 보정값·배경 기준 사진, 팔마다 따로)
    # [수정 2026-12-19] flange_chain.urdf 는 kinematics/ 로 옮김
    package_data={package_name: ["arm_data/*/*"],
                  f'{package_name}.kinematics': ["flange_chain.urdf"]},
    # 설치할 파일: ament 패키지 표시, package.xml, launch/*.py
    # [수정 2026-12-01] 양팔 조리 셀: config(배치·웍 동작), rviz, meshes
    # [수정 2026-12-11] 작업 지시 48 E(T-115): meshes(cell_scene 장면용
    # STL)는 cell_scene 과 함께 삭제
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml') +
         ['config/fast_loopback.xml']),
        ('share/' + package_name + '/config/motions',
         glob('config/motions/*')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
        # [수정 2026-12-14] 팔 Pi 의 구동부 사용자 서비스(systemd --user)
        ('share/' + package_name + '/systemd', glob('systemd/*.service')),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='OneTeam',
    maintainer_email='oneteam@example.com',
    description='Frybot Cooking Package: cooking arms A (chicken) / B (wok)',
    license='Apache-2.0',
    # ros2 run frybot_arm <이름> 으로 띄우는 실행 파일
    entry_points={'console_scripts': [
        'master_controller = frybot_arm.master_controller:main',
        'arm_controller = frybot_arm.arm_controller:main',
        # [수정 2026-12-11] 작업 지시 48 E(T-115): 양팔 조리 셀 1단계 시뮬
        # 도구(cell_check, cell_demo, cell_scene) 삭제
        # [수정 2026-12-01] 2단계: 조리 팔 실물 구동부
        'arm_check = frybot_arm.core.arm_check:main',
        'cook_arm_driver = frybot_arm.cook_arm_driver:main',
    ]},
)
