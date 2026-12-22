"""두 팔 협동 동작 파일(젯코봇 도구에서 만든 궤적)을 셀 작업으로 재생한다.

젯코봇 도구(tools/jetcobot_tool)의 협동 동작 파일은 한 파일에 두 팔의
궤적이 같은 시간축으로 들어 있습니다(points = 이 파일의 팔, partner.points =
짝 팔, 라디안, 0.05초 간격). 실물 두 대로 시험해 확인한 동작을 그대로
쓰려고, 셀 작업 하나를 이 파일 하나에 대응시킵니다
(config/cell_motions.yaml).

Master Controller 는 셀 작업을 두 구간으로 나눠 보냅니다.
  approach  두 팔이 각자 궤적의 첫 자세로 천천히 감. 둘 다 닿아야 다음 구간
  play      두 팔에 같은 순간 궤적 전체를 키프레임으로 보냄
구간 경계에서 Master 가 두 팔을 맞추므로 두 팔은 서로 통신하지 않습니다.
하위 작업의 params_json 에는 play = "trajectory" 가 실려, 실물 구동부
(cook_arm_driver)도 키프레임을 그대로 재생합니다. 대역(arm_controller)은
원래대로 키프레임을 보간해 재생합니다.

numpy·ROS 없이 동작합니다(팔 Pi 의 구동부도 씀).

[수정 2026-12-09] 자세 단위 재생(mode: steps, 동작 파일에 pose_steps 가
있으면 기본): 0.05초 점 대신 젯코봇 도구에서 만든 자세 목록(볶음밥 20 =
1904점 → 65자세)을 하나씩 보냅니다. 자세 하나가 구간 하나이고 그 자세의
팔만 움직입니다. Master 는 구간이 끝나야 다음 구간을 보내므로 두 팔의
차례(aa85 → aab4 → aa85 …)가 그대로 지켜집니다. 하위 작업 params_json 의
play = "steps" 이고, 실물 구동부는 키프레임 하나를 send_angles 1번으로
보내 닿을 때까지 기다립니다. 키프레임 label 이 'gripper:<값>' 이면 그리퍼
단계, 'pose:first' 이면 그 팔의 첫 자세(느린 속도). 젯코봇 도구의
「▶ 로봇으로 실행」(자세 하나씩)과 같은 방식입니다.

[수정 2026-12-19] 이름 동작 순서(mode named, 설정에 phases): 동작 파일 없이
구간마다 팔별 이름 동작 목록과 {wait: 초}를 적습니다(load_named). 마스터가 팔별
목록을 동시에 실행하고 구간 끝에서 합류합니다. 자세·speed 는 보내지 않습니다.

[수정 2026-12-18] 이름 동작 단계: pose_steps 의 한 단계에 "motion" 이 있으면
(예: {"motion": "MOTION_WOK_TOSS_SOLO_TWICE", "robot": "jetcobot_aab4"}) 그
단계는 각도 대신 팔 구동부의 이름 동작(동작 모듈의 MOTION_*)을 부릅니다.
하위 작업 이름이 그 동작 이름이고, 실물 구동부는 이름 동작으로 실행합니다
(예: aab4_motions 의 웍질 궤적 재생). 부를 수 있는 동작은 STEP_MOTIONS 의
팔·이름만입니다.
"""
# [수정 2026-12-02] 새 파일: 볶음밥 셀 작업 = 젯코봇 도구 동작 5(협동)

import json
import math
import os

import yaml

# 하위 작업 params_json 의 play 값: 키프레임을 실물에서도 그대로 재생
PLAY_TRAJECTORY = 'trajectory'
# [수정 2026-12-09] 자세 단위 재생(키프레임 하나 = 자세 하나 또는 그리퍼)
PLAY_STEPS = 'steps'
# 자세 단위 구간의 계획 시간(초): 대역 재생 시간과 진행률에만 씀. 실물은
# 닿을 때까지 기다림
STEP_SEC = 2.0
GRIP_SEC = 1.0
# 키프레임 label: 그리퍼 단계 / 그 팔의 첫 자세
GRIP_LABEL = 'gripper:'
FIRST_LABEL = 'pose:first'
# approach 구간의 계획 시간(초). 대역은 이 시간에 첫 자세로 가고, 실물은
# 느린 속도로 가서 닿을 때까지 기다림
APPROACH_SEC = 3.0
# 동작 파일의 자리 이름(젯코봇 도구: robot1 = 로봇1, robot2 = 로봇2)
MOUNTS = ('robot1', 'robot2')
# [수정 2026-12-18] 동작 파일에서 부를 수 있는 이름 동작: 팔 id → {이름: 계획 시간(초)}.
# 계획 시간은 대역 재생과 진행률에만 씀(실물은 끝날 때까지 기다림).
# aab4 웍질(aab4_motions.TRACKS): 1회(2배속) 약 2.5초, 연속(3배속 6번) 약 9.9초
STEP_MOTIONS = {'cook_arm_b': {'MOTION_WOK_TOSS_SOLO': 2.5,
                               'MOTION_WOK_TOSS_SOLO_TWICE': 9.9}}
MOTION_LABEL = 'motion:'
# [수정 2026-12-19] 이름 동작 순서(설정의 phases): 구간마다 팔별 할 일 목록.
# 마스터가 팔별 목록을 동시에 실행하고 구간 끝에서 합류한다. 자세·속도는 다루지 않음
PLAY_NAMED = 'named'
MOTION_PREFIX = 'MOTION_'


def _sec(t) -> float:
    """JointTrajectory 의 time_from_start({sec, nanosec} 또는 초) → 초."""
    if isinstance(t, dict):
        return float(t.get('sec', 0)) + float(t.get('nanosec', 0)) * 1e-9
    return float(t)


def _points(raw) -> list:
    """JointTrajectory 점 목록 → [(초, 관절값 도 6개)]."""
    out = []
    for p in raw:
        q = [math.degrees(float(r)) for r in p['positions']]
        if len(q) != 6:
            raise ValueError(f'관절값 6개가 필요합니다: {p["positions"]}')
        out.append((_sec(p['time_from_start']), q))
    if len(out) < 2:
        raise ValueError('점이 2개보다 적습니다')
    t0 = out[0][0]
    return [(t - t0, q) for t, q in out]


def _steps(m: dict, path: str) -> list:
    """동작 파일의 pose_steps → [(자리, 'pose'|'gripper'|'motion', 값)].

    [수정 2026-12-09] 신규. 자세의 robot(젯코봇 이름)을 동작 파일의
    robot·mount, partner.robot·partner.mount 로 자리에 맞춘다. 자세 값은
    도(젯코봇 도구 자세 목록과 같음).

    Raises:
        ValueError: 자리를 모르는 로봇이나 잘못된 자세가 있을 때.
    """
    pa = m.get('partner') or {}
    where = {r: mt for r, mt in ((m.get('robot'), m.get('mount')),
                                 (pa.get('robot'), pa.get('mount')))
             if r and mt in MOUNTS}
    out = []
    for i, s in enumerate(m.get('pose_steps') or []):
        mt = where.get(s.get('robot'))
        if mt is None:
            raise ValueError(f'{path}: 자세 {i + 1}({s.get("name")})의 로봇 '
                             f'{s.get("robot")} 자리를 모릅니다')
        if 'gripper' in s:
            out.append((mt, 'gripper', int(s['gripper'])))
        elif 'motion' in s:              # [수정 2026-12-18] 이름 동작 단계
            name = s['motion']
            if not isinstance(name, str) or not name:
                raise ValueError(f'{path}: 자세 {i + 1} motion 이름이 잘못됐습니다')
            out.append((mt, 'motion', name))
        else:
            q = [float(v) for v in s['angles']]
            if len(q) != 6:
                raise ValueError(f'{path}: 자세 {i + 1} 관절값이 6개가 아닙니다')
            out.append((mt, 'pose', q))
    return out


def load_motion(path: str, *, expected_robot=None) -> dict:
    """동작 파일을 읽는다.

    Args:
        path: 젯코봇 도구 형식의 동작 파일(json).

    Returns:
        {'name', 'speed', 'tracks': {자리: [(초, 도 6개)]},
         'steps': [(자리, 'pose'|'gripper', 값)]}.
        tracks 는 협동 동작(두 팔 궤적)일 때만, steps 는 pose_steps 가
        있을 때만 채워짐([수정 2026-12-09] steps 추가, 한 팔 동작도 steps
        가 있으면 읽음).

    Raises:
        OSError: 파일을 읽지 못할 때.
        ValueError: 두 팔 궤적도 자세 목록도 없을 때.
    """
    with open(path, encoding='utf-8') as f:
        m = json.load(f)
    # aa85와 aa1f 모두 팀 도구에서 robot1이다. 단일 팔 파일은 장비 이름까지 대조한다.
    if expected_robot and (m.get('robot') != expected_robot or m.get('partner')
                           or any(s.get('robot') != expected_robot
                                  for s in m.get('pose_steps') or [])):
        raise ValueError(f'{path}: expected robot {expected_robot}')
    pa = m.get('partner') or {}
    mount, pmount = m.get('mount'), pa.get('mount')
    steps = _steps(m, path)
    coop = {mount, pmount} == set(MOUNTS)
    if not coop and not steps:
        raise ValueError(f'{path}: 두 팔(robot1, robot2) 궤적이 함께 든 '
                         f'협동 동작이 아닙니다 ({mount}, {pmount})')
    hint = m.get('play_hint') or {}
    return {'name': str(m.get('name', os.path.basename(path))),
            'speed': int(hint.get('speed', 50)),
            'tracks': ({mount: _points(m['points']),
                        pmount: _points(pa['points'])} if coop else {}),
            'steps': steps,
            # [수정 2026-12-10] 자세마다 그룹(젯코봇 도구 자세 목록의 그룹, 없으면 '')
            'groups': [str(x.get('group') or '')
                       for x in m.get('pose_steps') or []]}


def _pick_groups(job: str, m: dict, want) -> list:
    """동작 파일 자세 중 want 그룹(이름 하나 또는 목록)의 자세만 고른다.

    [수정 2026-12-10] 신규. 파일 순서 그대로 (볶음밥 안의 '접시 잡기' 같은 조각).

    Raises:
        ValueError: 동작 파일에 없는 그룹이 있을 때.
    """
    want = [want] if isinstance(want, str) else list(want)
    have = set(m['groups'])
    miss = [g for g in want if g not in have]
    if miss:
        raise ValueError(f'{job}: 동작 파일에 없는 그룹 {miss} '
                         f'(있는 그룹: {sorted(g for g in have if g)})')
    return [st for st, g in zip(m['steps'], m['groups']) if g in want]


def _linked_item(item: dict, motion_sec: dict, where: str) -> tuple:
    """[수정 2026-12-22] 다른 팔의 동작에 맞추는 할 일(after·repeat) 하나를 읽는다.

    Args:
        item: {'after': 동작, 'wait': 초} 또는 {'repeat': 동작, 'until': 동작, 'wait': 초}.
        motion_sec: 동작 이름 → 예상 시간(초).
        where: 오류 문구에 쓸 위치.

    Returns:
        ('after', 동작, 초) 또는 ('repeat', 동작, 끝 동작, 쉬는 초, 한 번 예상 초).

    Raises:
        ValueError: 키·동작 이름·초가 잘못됐을 때.
    """
    keys = {'after', 'wait'} if 'after' in item else {'repeat', 'until', 'wait'}
    sec = item.get('wait')
    if (set(item) != keys or isinstance(sec, bool) or not isinstance(sec, (int, float))
            or not math.isfinite(sec) or sec <= 0):
        raise ValueError(f'{where} {"·".join(sorted(keys))} 형식이 잘못됐습니다: {item}')
    for key in sorted(keys - {'wait'}):
        if not isinstance(item[key], str) or item[key] not in motion_sec:
            raise ValueError(f'{where} motion_sec 에 {item[key]!r} 이 없습니다')
    if 'after' in item:
        return ('after', item['after'], float(sec))
    return ('repeat', item['repeat'], item['until'], float(sec),
            float(motion_sec[item['repeat']]))


def _check_links(lanes: dict, where: str) -> None:
    """[수정 2026-12-22] after·until 이 가리키는 동작이 다른 팔 목록에만 한 번 있는지 본다.

    그 목록에도 after·repeat 가 있으면 서로 기다리다 멈출 수 있어 받지 않는다.

    Raises:
        ValueError: 가리키는 동작이 없거나 여럿이거나 서로 기다릴 때.
    """
    for arm, lane in lanes.items():
        for item in lane:
            if item[0] not in ('after', 'repeat'):
                continue
            ref = item[1] if item[0] == 'after' else item[2]
            hits = [other for other, items in lanes.items() if other != arm
                    for i in items if i[0] == 'motion' and i[1] == ref]
            if len(hits) != 1 or any(i[0] == 'motion' and i[1] == ref for i in lane):
                raise ValueError(f'{where}: {ref} 는 다른 팔 목록에 한 번 있어야 합니다')
            if any(i[0] in ('after', 'repeat') for i in lanes[hits[0]]):
                raise ValueError(f'{where}: {arm} 와 {hits[0]} 가 서로 기다립니다')


def load_named(job: str, spec: dict, motion_sec: dict) -> dict:
    """[수정 2026-12-19] 이름 동작 순서(phases) 하나를 읽고 검사한다.

    Args:
        job: 셀 작업 이름.
        spec: 설정의 작업 항목({'phases': [{'name', 팔 id: [할 일, ...]}, ...]}).
            할 일은 이름 동작(MOTION_ + 대문자) 또는 {'wait': 초}.
            [수정 2026-12-22] {'after': 동작, 'wait': 초}, {'repeat': 동작,
            'until': 끝 동작, 'wait': 쉬는 초} 추가.
            [수정 2026-12-21] {'wait': 초, 'param': 이름} 이면 셀 작업 params_json
            의 그 값(양수 초)을 쓰고, 없거나 잘못되면 '초'를 씀(예: fry_time).
        motion_sec: 동작 이름 → 예상 시간(초). 진행률·대역 재생 시간에만 씀.

    Returns:
        {'name', 'mode': PLAY_NAMED, 'speed': None, 'arms': {}, 'steps': [],
         'phases': [(구간 이름, {팔 id: [('motion', 이름, 초) | ('wait', 초)
         | ('wait', params 이름, 기본 초)]})]}. 마지막 값은 늘 예상 시간(초).
         [수정 2026-12-22] ('after', 동작, 초): 같은 구간 다른 팔의 그 동작이 출발하고
         '초' 뒤에 다음 할 일로. ('repeat', 동작, 끝 동작, 쉬는 초, 초): 같은 구간 다른
         팔의 끝 동작이 끝날 때까지 되풀이(하던 것은 마침).

    Raises:
        ValueError: 구간·팔·동작 이름·대기 시간·예상 시간이 잘못됐을 때.
    """
    raw = spec.get('phases')
    if not isinstance(raw, list) or not raw:
        raise ValueError(f'{job}: phases 는 구간 목록이어야 합니다')
    phases, names = [], set()
    for i, ph in enumerate(raw, 1):
        if not isinstance(ph, dict):
            raise ValueError(f'{job}: 구간 {i} 형식이 잘못됐습니다')
        name = ph.get('name')
        if not isinstance(name, str) or not name or name in names:
            raise ValueError(f'{job}: 구간 {i} 이름이 없거나 겹칩니다: {name!r}')
        names.add(name)
        lanes = {}
        for arm, items in ph.items():
            if arm == 'name':
                continue
            if not isinstance(items, list) or not items:
                raise ValueError(f'{job}/{name}: {arm} 할 일 목록이 비었습니다')
            lane = []
            for item in items:
                if isinstance(item, dict) and ('after' in item or 'repeat' in item):
                    lane.append(_linked_item(item, motion_sec, f'{job}/{name}: {arm}'))
                    continue
                if isinstance(item, dict):
                    sec = item.get('wait')
                    # [수정 2026-12-21] param(셀 작업 params 의 값 이름) 허용
                    param = item.get('param')
                    if (set(item) - {'param'} != {'wait'} or isinstance(sec, bool)
                            or not isinstance(sec, (int, float))
                            or not math.isfinite(sec) or sec <= 0
                            or ('param' in item
                                and (not isinstance(param, str) or not param))):
                        raise ValueError(f'{job}/{name}: {arm} 대기는 {{wait: 양수 초}}: {item}')
                    lane.append(('wait', param, float(sec)) if param
                                else ('wait', float(sec)))
                    continue
                if (not isinstance(item, str) or not item.startswith(MOTION_PREFIX)
                        or item != item.upper() or len(item) <= len(MOTION_PREFIX)):
                    raise ValueError(f'{job}/{name}: {arm} 동작 이름이 잘못됐습니다: {item!r}')
                sec = motion_sec.get(item)
                if (isinstance(sec, bool) or not isinstance(sec, (int, float))
                        or not math.isfinite(sec) or sec <= 0):
                    raise ValueError(f'{job}/{name}: motion_sec 에 {item} 예상 시간이 없습니다')
                lane.append(('motion', item, float(sec)))
            if lane[-1][0] in ('wait', 'after') or not any(
                    k in ('motion', 'repeat') for k, *_ in lane):
                raise ValueError(f'{job}/{name}: {arm} 목록은 동작으로 끝나야 합니다')
            lanes[arm] = lane
        if not lanes:
            raise ValueError(f'{job}/{name}: 팔이 없습니다')
        _check_links(lanes, f'{job}/{name}')
        phases.append((name, lanes))
    return {'file': '', 'name': job, 'speed': None, 'mode': PLAY_NAMED,
            'arms': {}, 'steps': [], 'phases': phases}


def named_arms(motion: dict) -> list:
    """[수정 2026-12-19] 이름 동작 순서가 쓰는 팔(정렬)."""
    return sorted({arm for _, lanes in motion.get('phases') or () for arm in lanes})


def lane_sec(lane: list) -> float:
    """[수정 2026-12-19] 팔 하나의 할 일 목록 예상 시간(동작 + 대기, 초)."""
    return sum(item[-1] for item in lane)


def load_config(path: str) -> dict:
    """셀 동작 설정을 읽고 동작 파일까지 읽어 둔다.

    Args:
        path: config/cell_motions.yaml 형식 파일. 동작 파일 경로는 이
            파일이 있는 폴더 기준.

    Returns:
        [수정 2026-12-10] group: 동작 파일 자세 중 그 그룹(이름 하나 또는
        목록)만 → 큰 동작 안의 조각을 셀 작업 하나로.
        셀 작업 이름 → {'file', 'name', 'speed', 'mode',
        'arms': {팔 id: 궤적}, 'steps': [(팔 id, 'pose'|'gripper', 값)]}.
        [수정 2026-12-09] mode: 'steps'(자세 단위) 또는 'trajectory'(점
        30Hz). 설정에 없으면 동작 파일에 자세 목록이 있을 때 'steps'.

    Raises:
        OSError, ValueError: 설정이나 동작 파일이 잘못됐을 때.
    """
    with open(path, encoding='utf-8') as f:
        data = yaml.safe_load(f) or {}
    base = os.path.dirname(os.path.abspath(path))
    out = {}
    motion_sec = data.get('motion_sec') or {}
    for job, spec in (data.get('jobs') or {}).items():
        # [수정 2026-12-19] 이름 동작 순서(phases): 동작 파일 없이 팔별 이름 동작 목록
        if 'phases' in spec:
            if set(spec) != {'phases'}:
                raise ValueError(f'{job}: phases 는 다른 키(file, arms, speed 등)와 함께 쓰지 않습니다')
            out[job] = load_named(job, spec, motion_sec)
            continue
        file = os.path.join(base, spec['file'])
        m = load_motion(file, expected_robot=spec.get('robot'))
        arms = spec.get('arms') or {}
        if spec.get('group'):                       # [수정 2026-12-10] 조각: 그 그룹 자세만, 자세 단위로
            if spec.get('mode', PLAY_STEPS) != PLAY_STEPS:
                raise ValueError(f'{job}: group 은 mode steps 에서만 씁니다')
            m = dict(m, steps=_pick_groups(job, m, spec['group']))
        mode = spec.get('mode') or (PLAY_STEPS if m['steps']
                                    else PLAY_TRAJECTORY)
        if mode != PLAY_STEPS and any(k == 'motion' for _, k, _ in m['steps']):
            raise ValueError(f'{job}: 이름 동작 단계는 mode steps 에서만 씁니다')
        if mode == PLAY_STEPS:
            if not m['steps']:
                raise ValueError(f'{job}: mode steps 인데 동작 파일에 '
                                 f'자세 목록(pose_steps)이 없습니다')
            need = {mt for mt, _, _ in m['steps']}
            if not need <= set(arms):
                raise ValueError(f'{job}: arms 에 {sorted(need)} 가 '
                                 f'필요합니다: {arms}')
            for mt, kind, val in m['steps']:     # [수정 2026-12-18] 허용된 이름 동작만
                if kind == 'motion' and val not in STEP_MOTIONS.get(arms[mt], {}):
                    raise ValueError(f'{job}: {arms[mt]} 에서 부를 수 없는 동작 {val}')
        elif mode == PLAY_TRAJECTORY:
            if set(arms) != set(MOUNTS) or not m['tracks']:
                raise ValueError(f'{job}: arms 에 robot1, robot2 가 모두 '
                                 f'필요하고 협동 동작이어야 합니다: {arms}')
        else:
            raise ValueError(f'{job}: mode 는 steps 또는 trajectory: {mode}')
        speed = spec.get('speed', data.get('speed', m['speed']))
        if type(speed) is not int or not 1 <= speed <= 100:
            raise ValueError(f'{job}: speed 범위 1~100')
        out[job] = {'file': file, 'name': m['name'],
                    # [수정 2026-12-10] 작업에 speed 가 없으면 설정 맨 위 speed, 그것도 없으면 동작 파일 값
                    'speed': speed,
                    'mode': mode,
                    'arms': ({arms[k]: m['tracks'][k] for k in MOUNTS}
                             if mode == PLAY_TRAJECTORY else {}),
                    'steps': [(arms[mt], kind, val)
                              for mt, kind, val in m['steps']
                              if mt in arms]}
    return out


def plan(job: str, motion: dict) -> list:
    """셀 작업 → [approach 구간, play 구간].

    Args:
        job: 셀 작업 이름(하위 작업 이름으로도 씀).
        motion: load_config() 의 한 항목.

    Returns:
        Phase 두 개.
    """
    # 팔 Pi 의 구동부는 sample() 만 쓰므로 여기서만 import
    # [수정 2026-12-11] 작업 지시 48 E(T-115): choreography 삭제로 cell_types
    from frybot_arm.cell_types import Keyframe
    from frybot_arm.cell_types import Phase
    from frybot_arm.cell_types import SubJob
    approach, play = {}, {}
    for arm, track in motion['arms'].items():
        q0 = tuple(track[0][1])
        approach[arm] = SubJob(arm, job, q0, None,
                               [Keyframe(APPROACH_SEC, q0, 'start')])
        play[arm] = SubJob(arm, job, q0, None,
                           [Keyframe(t, tuple(q), f'p{i}')
                            for i, (t, q) in enumerate(track)])
    return [Phase('approach', approach), Phase('play', play)]


def plan_steps(job: str, motion: dict) -> list:
    """[수정 2026-12-09] 자세 단위 셀 작업 → 자세마다 구간 하나.

    구간에는 그 자세의 팔 하나만 있고 키프레임도 하나다. 그리퍼 단계는
    그 팔의 지금 자세를 그대로 두는 키프레임(label 'gripper:<값>')이다.
    [수정 2026-12-18] 이름 동작 단계는 하위 작업 이름이 그 동작 이름이고,
    키프레임은 지금 자세 그대로(label 'motion:<이름>', 시간은 STEP_MOTIONS).
    팔마다 첫 자세의 label 은 'pose:first'(실물은 느린 속도로 감).

    Args:
        job: 셀 작업 이름(하위 작업 이름으로도 씀).
        motion: load_config() 의 한 항목(mode steps).

    Returns:
        Phase 목록(자세 수만큼).

    Raises:
        ValueError: 자세가 하나도 없는 팔에 그리퍼 단계만 있을 때.
    """
    # [수정 2026-12-11] 작업 지시 48 E(T-115): choreography 삭제로 cell_types
    from frybot_arm.cell_types import Keyframe
    from frybot_arm.cell_types import Phase
    from frybot_arm.cell_types import SubJob

    steps = motion['steps']
    last = {}
    for arm, kind, val in steps:          # 그리퍼가 먼저 오면 그 팔의 첫 자세에 둠
        if kind == 'pose' and arm not in last:
            last[arm] = tuple(val)
    phases, moved = [], set()
    for i, (arm, kind, val) in enumerate(steps):
        if arm not in last:
            raise ValueError(f'{job}: {arm} 은 자세 없이 그리퍼만 있습니다')
        q0 = last[arm]
        if kind == 'motion':             # [수정 2026-12-18] 이름 동작(끝나면 같은 자세로 돌아옴)
            sec = STEP_MOTIONS.get(arm, {}).get(val)
            if sec is None:
                raise ValueError(f'{job}: {arm} 에서 부를 수 없는 동작 {val}')
            phases.append(Phase(f's{i + 1}', {arm: SubJob(
                arm, val, q0, None, [Keyframe(sec, q0, f'{MOTION_LABEL}{val}')])}))
            continue
        if kind == 'gripper':
            kf = Keyframe(GRIP_SEC, q0, f'{GRIP_LABEL}{int(val)}')
        else:
            q = tuple(val)
            kf = Keyframe(STEP_SEC, q,
                          FIRST_LABEL if arm not in moved else 'pose')
            moved.add(arm)
            last[arm] = q
        phases.append(Phase(f's{i + 1}',
                            {arm: SubJob(arm, job, q0, None, [kf])}))
    return phases


def sample(points: list, t: float) -> list:
    """시각 t 의 관절값(도). 점 사이는 직선 보간, 범위 밖은 끝 값.

    Args:
        points: [(초, 도 6개)] 시각 오름차순.
        t: 시각(초).
    """
    if t <= points[0][0]:
        return list(points[0][1])
    if t >= points[-1][0]:
        return list(points[-1][1])
    lo, hi = 0, len(points) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if points[mid][0] <= t:
            lo = mid
        else:
            hi = mid
    (ta, qa), (tb, qb) = points[lo], points[hi]
    a = (t - ta) / max(tb - ta, 1e-9)
    return [x + (y - x) * a for x, y in zip(qa, qb, strict=True)]
