"""Compare source payload with the active install without starting ROS nodes."""
import argparse
from hashlib import sha256
from pathlib import Path
import sys

from ament_index_python.packages import get_package_prefix

SRC = Path(__file__).resolve().parents[1]


def compare():
    import frybot_arm
    prefix = Path(get_package_prefix('frybot_arm'))
    lib = Path(frybot_arm.__file__).resolve().parent
    share = prefix/'share/frybot_arm'
    files = {}
    # [수정 2026-12-19] 패키지 정리: 하위 폴더(core/, arms/<팔>/, vision/, kinematics/, sim/)와
    # 보정 자료(arm_data/<팔>/*)도 상대 경로 그대로 비교
    for pattern in ('frybot_arm/**/*.py', 'frybot_arm/**/*.urdf', 'frybot_arm/arm_data/*/*',
                    'launch/*.py', 'config/*.yaml',
                    'config/motions/*', 'config/*.bash', 'config/*.xml', 'systemd/*.service', 'rviz/*.rviz', 'package.xml'):
        for src in SRC.glob(pattern):
            rel = src.relative_to(SRC)
            if '__pycache__' in rel.parts or not src.is_file():
                continue
            installed = (lib/Path(*rel.parts[1:]) if rel.parts[0] == 'frybot_arm'
                         else share/rel)
            files[str(rel)] = (src, installed)
    if not lib.is_relative_to(prefix.resolve()):
        raise SystemExit(f'설치본 이외의 Python 모듈 감지: {lib}. 소스 폴더 밖에서 실행하세요.')
    for name in ('arm_check', 'cook_arm_driver', 'master_controller', 'arm_controller'):
        if not (prefix/'lib/frybot_arm'/name).is_file():
            raise SystemExit(f'실행 파일 누락: {name}')
    for rel, (src, installed) in sorted(files.items()):
        if not installed.is_file() or installed.read_bytes() != src.read_bytes():
            raise SystemExit(f'설치 불일치: {rel}')
        print(sha256(src.read_bytes()).hexdigest(), '  ', rel, sep='')
    print(f'일치 {len(files)}개, 실행 파일 4개 확인', file=sys.stderr)


if __name__ == '__main__':
    argparse.ArgumentParser(description=__doc__).parse_args()
    compare()
