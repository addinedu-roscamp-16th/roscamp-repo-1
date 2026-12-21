"""[신규 2026-12-21] 구동부 PYTHONPATH 순서: 가상 환경 site-packages 가 시스템 dist-packages 보다 앞.

aa85 튀김 C0001 COOK_CHECK_FAILED no_tag: 시스템 cv2 4.6 이 가상 환경 cv2 5.0 을 가렸음.
"""
import importlib.util
import os
from pathlib import Path

LAUNCH = Path(__file__).resolve().parents[1] / 'launch' / 'cook_arm.launch.py'


def _mod():
    spec = importlib.util.spec_from_file_location('cook_arm_launch', LAUNCH)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def _venv(tmp_path, link=True):
    (tmp_path / 'v' / 'bin').mkdir(parents=True)
    site = tmp_path / 'v' / 'lib' / 'python3.12' / 'site-packages'
    site.mkdir(parents=True)
    py = tmp_path / 'v' / 'bin' / 'python'
    if link:
        os.symlink('/usr/bin/python3', py)   # 실제 가상 환경처럼 시스템 python 링크
    else:
        py.write_text('')
    return str(py), str(site)


def test_venv_site_before_dist(tmp_path):
    m = _mod()
    py, site = _venv(tmp_path)
    parts = m.driver_pythonpath('/opt/ros/jazzy/lib/python3.12/site-packages', py).split(':')
    assert parts == ['/opt/ros/jazzy/lib/python3.12/site-packages', site, m.DIST]


def test_empty_pythonpath(tmp_path):
    m = _mod()
    py, site = _venv(tmp_path, link=False)
    assert m.driver_pythonpath('', py) == f'{site}:{m.DIST}'


def test_no_venv_keeps_old_order(tmp_path):
    m = _mod()
    assert m.driver_pythonpath('/a', str(tmp_path / 'nope' / 'bin' / 'python')) == f'/a:{m.DIST}'
