"""[추가 2026-12-23] 시험이 이 PC 의 팔 상태 폴더(~/.local/state/frybot)와 실물 카메라를 건드리지 않게 한다."""
import os
import tempfile

_ROOT = tempfile.mkdtemp(prefix='frybot_test_state_')
for _arm in ('AA85', 'AAB4', 'AA1F'):
    os.environ.setdefault(f'FRYBOT_{_arm}_STATE', os.path.join(_ROOT, _arm.lower()))
# 카메라 주소의 기본값(calib.json)은 실물 팔이라, 시험이 실물에 접속하지 않게 이 PC 의 닫힌 포트로 바꾼다.
for _arm in ('COOK_ARM_A', 'COOK_ARM_B', 'JETCOBOT_AA1F'):
    os.environ.setdefault(f'FRYBOT_CAMERA_{_arm}', '127.0.0.1:9')
