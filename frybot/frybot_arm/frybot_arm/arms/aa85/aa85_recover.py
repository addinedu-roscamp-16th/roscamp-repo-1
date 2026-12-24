"""aa85 가 멈춘 뒤 대기 자세로 되돌아가기: 주걱 꽂기(turner), 접시 되돌리기(plate), 빈손 복귀(base).

[신규 2026-12-23] 사용자 결정 3·4·5. 어디까지 했는지는 동작이 진행되며 적은 기록(robot.held, core/held_state)을
봄. 자세는 aa85_motions 의 기존 자세와 기록된 관절값만 씀(새 좌표 없음).

기록(HeldState)에서 쓰는 이름:
  holding  None | 'plate' | 'turner' | 'basket'(닫기 직전에 적고, 열기가 끝난 뒤 None)
  stage    *_look    보거나 확인하는 중(빈손)            *_reach   잡으러 다가가는 중(빈손)
           plate_grip·plate_lift·plate_carry·plate_lower·plate_release  접시를 든 단계, plate_placed 내려놓음
           turner_grip·turner_lift·turner_carry·turner_insert·turner_blocked·turner_release·turner_stuck, turner_up 놓음
           food_carry 음식 담긴 접시를 듦, handoff 인계 자리에 놓은 뒤, basket_off 바구니를 놓은 뒤
           slot_carry·slot_lower·slot_release 튀김을 부을 칸으로 빈 접시를 옮기는 중(to 칸)
           between 튀김을 끝내고 볶음밥으로 돌아가는 사이, plate_back 접시를 칸에 되돌린 뒤
  hand     지금 든 접시 {slot, q(잡은 자리 관절값)}      placed    볶음밥 자리에 내려놓은 접시(같은 꼴)
  to       옮겨 놓을 칸 {slot, q}
  back     빈손으로 빠져나올 자세들(차례대로)            up        주걱 홈 바로 위 자세
  grasp    주걱을 잡는 자리(turner_grasp.json 과 같은 내용)
  poured·fry_poured  접시에 밥·튀김을 붓기 시작함       wok_may_pour  웍이 부었을 수 있음(aa85 는 모름)
"""
import numpy as np

from frybot_arm.arms.aa85 import aa85_basket as ab
from frybot_arm.arms.aa85 import aa85_motions as M
from frybot_arm.arms.aa85.aa85_live import Stop, _Dry
from frybot_arm.core.joint_motion import NEED_PERSON

LOOK = ('plate_look', 'turner_look', 'basket_look')   # 결정 4: 사람 신호 없이 스스로 되돌아가도 되는 단계
TAKE = M.UNKNOWN_HELP        # [추가 2026-12-23] 사람이 할 일
AT_BASE_DEG = 3.0   # pick_plate_camera 가 '이미 초기 자세'로 보는 값과 같음


def _at_base(state) -> bool:
    q = state.get('angles')
    return q is not None and any(np.abs(np.array(q) - p).max() <= AT_BASE_DEG for p in M.rest_poses())


def plan(state: dict) -> dict:
    """되돌아갈 순서(움직이지 않음).

    Args:
        state: HeldState.get() 결과. angles(지금 관절값)가 있으면 이미 대기 자세인지 봄.

    Returns:
        holding, stage, auto, parts, need_person 과
        skip(웍이 부었을 수 있어 aa85 가 정하지 못하는 부분), notice(사람이 치울 것).
    """
    hold, stage, d = state['holding'], state['stage'], state['data']
    food = bool(d.get('poured') or d.get('fry_poured'))
    out = dict(holding=hold, stage=stage, auto=False, parts=[], need_person='', skip=[], notice='')
    if hold == 'basket':
        out['need_person'] = '튀김 바구니를 들고 있음'
    elif hold == 'plate' and (stage == 'food_carry' or d.get('fry_poured')):
        out['need_person'] = '음식이 담긴 접시를 들고 있음'
    elif hold == 'plate' and not _known(d.get('hand')):
        out['need_person'] = '든 접시의 칸 기록이 없음'
    elif hold == 'turner' and stage == 'turner_stuck':
        out['need_person'] = '주걱이 걸려 꽂지 못하고 들고 있음'
    elif hold not in (None, 'plate', 'turner'):
        out['need_person'] = f'{hold} 을(를) 들고 있음'
    if out['need_person']:
        out['need_person'] += TAKE
        return out
    if hold == 'turner' or stage == 'turner_up' and d.get('back'):
        out['parts'].append('turner')
    if hold == 'plate' or _known(d.get('placed')) and not d.get('poured'):
        out['parts'].append('plate')
        if d.get('wok_may_pour'):
            out['skip'] = ['plate']
    if out['parts'] or stage or not _at_base(state):
        out['parts'].append('base')
    if food:
        out['notice'] = '음식이 담긴 접시는 사람이 치워야 함'
    out['auto'] = not food and hold is None and (stage in LOOK or not out['parts'])
    return out


def _known(plate) -> bool:
    return bool(plate and plate.get('slot') and plate.get('q'))


def run(robot, part: str) -> str:
    """되돌리기 한 부분을 실행한다.

    Args:
        robot: joint_motion.RecoverRobot.
        part: 'turner', 'plate', 'base'.

    Returns:
        'OK' 또는 멈춘 이유(사람이 필요하면 'NEED_PERSON <이유>').
    """
    step = {'turner': _turner, 'plate': _plate, 'base': _base}.get(part)
    if step is None:
        return f'BAD_PART {part!r}'

    def steps(b):
        b.move_x = 1.0               # [추가 2026-12-23] 되돌아가기는 1.7배를 곱하지 않음(첫 이동은 SDK 20 이하)
        if isinstance(b, _Dry):      # 갈 길은 기록에 따라 달라 미리 못 읽음. 이동마다 _go 가 한계·J6 를 검사함
            b.calls += 1
            return
        step(b)
    return robot.track(lambda r, canceled, fb, speed: ab.run(
        r, canceled, fb, speed, steps, name=f'recover_{part}'))


def _go_back(b) -> None:
    """빈손으로 다가가던 길을 거꾸로 빠져나온다(기록된 back)."""
    for q in b.held.get()['data'].get('back') or []:
        b._go([q], 1.0, 'back', slow=True)
    b.held.set(back=[])     # 다 빠져나옴: 다시 멈춰도 되짚어 들어가지 않음


# ---- 주걱(결정 5) ----
def _turner(b) -> None:
    """주걱을 꽂는다: 빼는 중이면 끝까지 뺌, 내려가던 중이면 곧게 올라가 다시, 놓은 뒤면 올라가기만."""
    s = b.held.get()
    stage, d = s['stage'], s['data']
    up_speed = float(b.cal['turner']['place']['up_speed'])
    if s['holding'] != 'turner':
        if stage == 'turner_up' and d.get('back'):
            b._line(d['back'][0], up_speed, 'turner_up', slow=True)
            b.held.set(back=[])
        return
    if stage == 'turner_release':        # 여는 중에 멈춤: 그 높이에서 마저 열고 올라감
        b.gripper_open()
        b.held.set(holding=None, stage='turner_up', back=[d['up']])
        b._line(d['up'], up_speed, 'turner_up', slow=True)
        b.held.set(back=[])
        return
    if stage == 'turner_grip':           # 닫는 중에 멈춤: 그 자리에서 마저 닫음
        b._grip(ab.joint_motion.GRIP_CLOSED)
    if stage in ('turner_grip', 'turner_lift'):
        if not (ab.STATE / ab.TURNER_GRASP).exists():
            b._save_turner_grasp(d['grasp'])
        b.held.set(stage='turner_lift')
        b.moveJ(M.POSE_8, slow=True)
        b.held.set(stage='turner_carry')
    elif stage == 'turner_insert':
        b._line(d['up'], up_speed, 'turner_back', slow=True)
        b.held.set(stage='turner_carry')
    while True:
        try:
            M.place_turner(b)
            return
        except Stop as e:
            why = str(e)
            if why.startswith('TURNER_PLACE_NO_REF'):
                b.held.set(stage='turner_stuck')
                raise Stop(f'{NEED_PERSON} 주걱을 잡은 기록이 없어 꽂지 못함: {why}{TAKE}') from None
            if not why.startswith('TURNER_INSERT_BLOCKED'):
                raise
            # 걸림: 모두 합쳐 한 번만 더(전에 걸린 적이 있으면 이번이 두 번째)
            if d.get('blocked') or b.held.get()['stage'] != 'turner_blocked':
                b.held.set(stage='turner_stuck')
                raise Stop(f'{NEED_PERSON} 주걱이 걸려 꽂지 못하고 들고 있음: {why}{TAKE}') from None
            d['blocked'] = True


# ---- 접시(결정 3) ----
def _plate(b) -> None:
    """붓기 전의 접시를 되돌린다: 든 접시는 잡았던 칸에, 내려놓은 볶음밥 접시도 잡았던 칸에."""
    s = b.held.get()
    stage, d = s['stage'], s['data']
    if s['holding'] == 'plate':
        plate = d['hand']
        if stage == 'slot_release':          # 옮긴 칸에서 여는 중에 멈춤: 그 칸에 마저 놓음
            b.put_in_slot(**d['to'], stages=('slot_lower', 'slot_release'), down=False)
        else:
            if stage == 'slot_lower':        # 옮긴 칸에 다 못 내려감: 올라가서 원래 칸(방금 집어 확실히 빔)으로
                b._go([b._shift(d['to']['q'], [0, 0, b.cal['plate']['lift_mm']])], 1.0, 'plate_up', slow=True)
                b.held.set(stage='slot_carry')
            elif stage == 'plate_lower':
                b.moveJ(M.POSE_3, slow=True)
            elif stage == 'plate_release':   # 여는 중에 멈춤: 그 자리에서 다시 닫음
                b.gripper_close()
                b.moveJ(M.POSE_3, slow=True)
            _put_back(b, plate, stage)
        if not d.get('placed') or d.get('poured'):
            return
        stage = b.held.get()['stage']
    plate = b.held.get()['data']['placed']
    _to_placed(b, stage)
    b.gripper_open()
    b.held.set(stage='food_reach', back=[M.POSE_3])   # 빈손으로 내려가는 중
    b.moveJ(M.POSE_4, slow=True)
    b.held.set(holding='plate', stage='plate_release', hand=plate, placed=None)
    b.gripper_close()
    b.moveJ(M.POSE_3, slow=True)
    _put_back(b, plate, 'plate_release')


def _put_back(b, plate, stage) -> None:
    """든 접시를 잡았던 칸 위로 가져가 내려놓는다. 볶음밥 자리에서 오면 온 길(POSE_2)로."""
    q = [float(v) for v in plate['q']]
    if stage in ('plate_carry', 'plate_lower', 'plate_release'):
        b.held.set(stage='plate_carry')
        b.moveJ(M.POSE_2)
    if stage not in ('plate_grip', 'plate_lift'):
        b._over_slot(q)
    b.put_in_slot(plate['slot'], q, ('plate_lift', 'plate_grip'), down=stage != 'plate_grip')


def _to_placed(b, stage) -> None:
    """빈손으로 지금 자리에서 내려놓은 접시 위(POSE_3)로. 지나는 순서는 기존 동작에 있는 것만 씀."""
    _go_back(b)
    if stage == 'turner_up':                       # 주걱 거치대 위 -> POSE_16 -> POSE_3 (move_food_plate 와 같음)
        b.moveJ(M.POSE_16)
    elif stage not in ('plate_placed', 'turner_look', 'turner_reach', 'food_reach'):
        _raise_home(b)                             # 초기 자세 -> POSE_5(pick_turner) -> POSE_3
        b.moveJ(M.POSE_5)
    b.moveJ(M.POSE_3)


# ---- 빈손(대기 자세) ----
def _raise_home(b) -> None:
    """어느 자세에서든 초기 자세로: 팔을 먼저 세우고(J1·J6 유지) 전체를 옮김(home 동작과 같음)."""
    M.home(b)


def _base(b) -> None:
    """빈손으로 빠져나와 대기 자세로 간 뒤 그리퍼를 열고 기록을 지운다."""
    s = b.held.get()
    if s['holding'] is not None:
        raise Stop(f"{NEED_PERSON} {s['holding']} 을(를) 들고 있음{TAKE}")
    _go_back(b)
    if s['stage'] == 'handoff':
        b.moveJ(M.POSE_17)          # 접시를 민 자리에서는 바로 초기 자세로(cell_return 과 같음)
    base = b.r.cfg['base']
    if np.abs(np.array(b._read()) - base).max() > AT_BASE_DEG:
        _raise_home(b)
    b.moveJ(base)
    b.gripper_open()
    b.held.clear()
