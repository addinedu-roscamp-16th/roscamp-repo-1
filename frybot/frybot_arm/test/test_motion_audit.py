"""로컬 팀 교시 파일과 명령 순서, J6 시작/종료 연결을 검사한다."""
from hashlib import sha256
from itertools import product
import json
from pathlib import Path

import pytest

from frybot_arm import ARM_IDS, tool_motion
from frybot_arm.core import joint_motion as jm

ROOT = Path(__file__).resolve().parents[1]
CFG = ROOT / 'config'
TEAM = ROOT.parents[1] / 'tools/jetcobot_tool/motions'
A, B = ARM_IDS


def sequence(arm, names):
    rows = []
    for name in names:
        for kind, value in jm.record(jm.jobs_for(arm)[name]):
            if kind == 'moveJ':
                q, axes = value
                jm.check_angles(q)
                if len(axes) == 6:
                    rows.append(('pose', q))
            else:
                rows.append((kind, value))
    return rows


@pytest.mark.parametrize('local,original', [
    ('fried_chicken', '후라이드_튀기기'), ('fried_rice_22', '볶음밥22'),
    ('chicken_plate_2', '치킨담기2')])
def test_local_team_copy(local, original):
    if not TEAM.is_dir():
        pytest.skip('독립 로봇 패키지에 팀 도구가 없음')
    assert sha256((CFG/'motions'/f'{local}.json').read_bytes()).digest() == sha256(
        (TEAM/f'{original}.json').read_bytes()).digest()


def test_named_vs_cell_teaching():
    motions = tool_motion.load_config(str(CFG/'cell_motions.yaml'))
    rice = motions['COOK_FRIED_RICE']['steps']
    # HOME의 첫 단계는 J1·J6 유지. 별도 준비 단계이므로 원본 비교에서는 제외한다.
    assert sequence(A, list(jm.jobs_for(A))[:-1]) == [(k, v) for a, k, v in rice if a == A]
    assert sequence(B, ['wok_standby', 'wok_to_plate', 'wok_return']) == [
        (k, v) for a, k, v in rice if a == B]
    assert sequence(A, ['cook_fried_chicken']) == [
        (k, v) for a, k, v in motions['FRIED_CHICKEN_1215_02_STEPS']['steps']]
    # [수정 2026-12-19] aab4 plate_chicken 삭제로 치킨담기2 대조 제거
    assert 'plate_chicken' not in jm.jobs_for(B)


def audit():
    report = {}
    motions = tool_motion.load_config(str(CFG/'cell_motions.yaml'))
    for arm in ARM_IDS:
        paths = {name: [q[5] for k, q in sequence(arm, [name]) if k == 'pose']
                 for name in jm.jobs_for(arm)}
        for name, job in motions.items():
            paths[name] = [q[5] for a, k, q in job['steps'] if a == arm and k == 'pose']
        paths = {k: v for k, v in paths.items() if v}
        inside = {k: err for k, path in paths.items()
                  if (err := jm.j6_path_error(enumerate(path, 1)))}
        blocked = []
        for src, dst in product(paths, repeat=2):
            start, end = paths[src][-1], paths[dst][0]
            problem = jm.j6_problem(start, end)
            assert bool(problem) == (abs(end-start) > 180)
            if problem:
                blocked.append([src, dst, start, end])
        report[arm] = dict(paths=paths, internal=inside, pairs=len(paths)**2,
                           blocked_entries=blocked)
    return report


def test_teaching_boundaries():
    result = audit()
    assert not result[A]['internal']
    assert not result[B]['internal']
    assert not result[B]['blocked_entries']
    # [수정 2026-12-18] serve_rice_2 -> pick_plate 의 J6 막힘은 고정 관절 pick_plate 의 것. 이제 pick_plate 는
    # 카메라 잡기(TRACKS, 홈 자세를 거쳐 관측)라 교시 경로 검사 대상이 아님
    assert 'pick_plate' not in result[A]['paths']


# [수정 2026-12-18] aa1f 접시옮기기1215 줄 뺌: 고정값 13단계를 카메라 동작 transfer_plate 가
# 대체함(교시 JSON 은 기록으로 남고, 로봇 이름 검사는 test_aa1f_is_not_a_cooking_arm)
@pytest.mark.parametrize('file,robot,arm,job,n,peak', [
    ('fried_chicken_1215_02', 'jetcobot_aa85', A, 'cook_fried_chicken', 31, 112.75),
])
def test_download_matches_named_job(file, robot, arm, job, n, peak):
    path = CFG/'motions'/f'{file}.json'
    steps = json.loads(path.read_text())['pose_steps']
    assert len(steps) == n and all(step['robot'] == robot for step in steps)
    expected = [('pose', s['angles']) if 'angles' in s else ('gripper', s['gripper'])
                for s in steps]
    assert sequence(arm, [job]) == expected
    assert [(kind, val) for _, kind, val in tool_motion.load_motion(
        path, expected_robot=robot)['steps']] == expected
    poses = [q for k,q in expected if k == 'pose']
    assert max(abs(a[5]-b[5]) for a,b in zip(poses, poses[1:])) == pytest.approx(peak)
    jm.plan(jm.record(jm.jobs_for(arm)[job]), [0.]*6, True)


def test_aa1f_is_not_a_cooking_arm():
    assert 'jetcobot_aa1f' not in ARM_IDS
    assert all('transfer_plate' not in jm.jobs_for(a) for a in ARM_IDS)
    # [수정 2026-12-18] aa1f 의 작업은 카메라 동작(TRACKS)만: transfer_plate, tray_obs
    assert jm.jobs_for('jetcobot_aa1f') == {}
    assert set(jm.tracks_for('jetcobot_aa1f')) == {'transfer_plate', 'transfer_plate2', 'tray_obs', 'rest',
                                                       'fold', 'stand', 'collect_dishes', 'return_dishes'}
    assert all('transfer_plate' not in jm.tracks_for(a) for a in ARM_IDS)
    with pytest.raises(ValueError, match='expected robot'):
        tool_motion.load_motion(CFG/'motions/transfer_plate_1215.json',
                                expected_robot='jetcobot_aa85')
    assert jm.DEVICE_IDS['aa1f'] == 'jetcobot_aa1f'
    assert 'aa1f' not in jm.ARM_IDS
    with pytest.raises(RuntimeError, match='fake backend only'):
        jm.verify_device('unknown', 'unused')


if __name__ == '__main__':
    print(json.dumps(audit(), ensure_ascii=False, indent=2))
