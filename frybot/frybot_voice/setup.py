from glob import glob
from setuptools import setup

package_name = 'frybot_voice'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/audio', glob('audio/*.mp3') + ['audio/phrases.tsv']),
        # [수정 2026-12-16] 작업 지시 63: LCD 그림(lcd/make_images.py 로 만듦)
        ('share/' + package_name + '/lcd',
         glob('lcd/*.gif') + glob('lcd/*.png')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={'console_scripts': [
        'arrival_monitor = frybot_voice.arrival_monitor:main',
        'voice_player = frybot_voice.voice_player:main',
        'say = frybot_voice.tts:main',
        # [수정 2026-12-15] 작업 지시 59: 로봇의 표정·LED
        'robot_expression = frybot_voice.robot_expression:main',
        'server_bridge = frybot_voice.server_bridge:main',
    ]},
)
