"""analyze_run 의 통행 허가 대기 집계(T-70).

[수정 2026-12-01] T-70: 신규. 버려진 요청(요청 뒤 목적지가 바뀜)을 나중의
무관한 허가와 짝짓지 않는지 본다. 행은
archive/sim_runs_2026-12-01/20261201_12_v06b_home_return_demo3 의 pinky3 순서를
줄인 것(시각은 실행 시작 기준 초).
"""
import csv
import os
import tempfile

from frybot_control import analyze

_FIELDS = ['run_id', 'timestamp', 'event', 'visit_id', 'order_id', 'task_id',
           'robot_id', 'zone_id', 'plan_version', 'result', 'reason']

# (시각, 이벤트, 임무, 로봇, 노드, 경로 번호)
_DEMO3 = [
    (195.8, 'ZONE_REQUEST', '', 'pinky3', 'A2', '175'),
    (198.8, 'REPLAN', 'RETURN', 'pinky3', 'H3', '176'),
    (214.8, 'TASK_ASSIGN', 'C0014', 'pinky3', '', ''),
    (214.8, 'PLAN', 'C0014', 'pinky3', 'B2', '177'),
    (218.9, 'ZONE_REQUEST', '', 'pinky3', 'D1_IN', '177'),
    (221.9, 'REPLAN', 'C0014', 'pinky3', 'B2', '178'),
    (234.9, 'ZONE_GRANT', 'C0014', 'pinky3', 'D1_IN', '178'),
    (270.0, 'PLAN', 'RETURN', 'pinky3', 'H3', '180'),
    (275.2, 'ZONE_GRANT', 'RETURN', 'pinky3', 'A2', '180'),
]


def _summary(rows) -> str:
    """행 목록을 events.csv 로 써서 analyze.summarize 결과를 돌려준다."""
    fd, path = tempfile.mkstemp(suffix='.csv')
    os.close(fd)
    try:
        with open(path, 'w', newline='') as fh:
            w = csv.DictWriter(fh, fieldnames=_FIELDS)
            w.writeheader()
            for t, ev, task, rid, zone, pv in rows:
                w.writerow({'run_id': 'demo3', 'timestamp': t, 'event': ev,
                            'task_id': task, 'robot_id': rid,
                            'zone_id': zone, 'plan_version': pv,
                            'result': '', 'reason': ''})
        return analyze.summarize(path)
    finally:
        os.remove(path)


def _wait_line(text: str) -> str:
    """요약의 '통행 허가 대기' 줄."""
    return next(ln for ln in text.splitlines()
                if ln.startswith('통행 허가 대기'))


def test_abandoned_request_not_paired_with_later_grant():
    """demo3: A2 요청(버려짐)이 80 s 뒤의 A2 허가와 짝지어지지 않음."""
    line = _wait_line(_summary(_DEMO3))
    assert 'max=79.4' not in line
    assert 'n=1 median=16.0 min=16.0 max=16.0' in line
    assert '버려진 요청 1건' in line and '19.0' in line


def test_plain_request_grant_unchanged():
    """버려진 요청이 없으면 예전 형식 그대로(덧붙임 없음)."""
    rows = [(1.0, 'ZONE_REQUEST', '', 'pinky1', 'B2', '1'),
            (4.5, 'ZONE_GRANT', 'S1', 'pinky1', 'B2', '1')]
    line = _wait_line(_summary(rows))
    assert line.endswith('n=1 median=3.5 min=3.5 max=3.5')
