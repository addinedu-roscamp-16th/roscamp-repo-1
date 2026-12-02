"""양팔 조리 셀 배치 검사 (ROS 없이): 도달·관절 한계·두 팔 간격.

  ros2 run frybot_arm cell_check                   # 설정 파일의 배치 하나
  ros2 run frybot_arm cell_check --layout 0.30 0.22 0.03 0 0
  ros2 run frybot_arm cell_check --sweep --jobs 10 # 배치 표(기획 3.4절)
  ros2 run frybot_arm cell_check --sweep --csv out.csv

좌표계 cook_cell(휴머노이드형): 원점은 두 밑동의 가운데, +x 정면, +y
왼쪽(웍 팔). 배치 = (밑동 간격, 화구 x, 화구 y, 안쪽 회전, 손잡이 방향
덧셈각). 웍질은 배치마다 팀 크랭크 공식으로 다시 만듦(wok_toss.py).
접시·거치대·내놓는 곳은 오른팔 밑동을 따라 움직임(config places).

검사(완료 기준 2, 기획 6장):
  - IK 로 구한 모든 자세의 위치 오차 5 mm 이하(축 오차 3도 이하).
    toss = 웍질 생성, stir = 그리퍼 끝이 웍 안(젓기), pour = 접시를 웍
    옆에 대고 붓기, hand = 내놓는 곳에 놓기
  - 모든 키프레임이 관절 한계(팀 값) 안. 한계 여유(도)를 표에 냄.
    셀 작업 키프레임 사이 관절 속도 max_joint_speed_dps 이하, 웍질 0.05초
    한 칸 관절 변화 max_toss_step_deg 이하(표의 dps 칸은 셀 작업)
  - 두 팔·웍·그리퍼·접시 최소 간격 3 cm 이상. 한 구간 안에서 두 팔의
    시각이 어긋나도 되도록 구간마다 한 팔의 모든 표본 × 다른 팔의 모든
    표본을 봄. 웍질(STIR_FRY, 웍 팔 혼자)과 0도 ↔ 화구 이동은 오른팔 대기
    자세와 봄. 일부러 닿는 쌍(젓기의 그리퍼-웍, 담기의 접시·그리퍼-웍)은
    그 구간에서 뺌
  - 팔 링크·그리퍼와 조리대 면, 오른팔(링크·그리퍼·든 접시)과 화구
    1 cm 이상. 든 접시는 놓고 집을 때 조리대에 닿는 것이 정상이라 조리대
    면은 보지 않고, 젓기·붓기 구간의 그리퍼·접시는 웍 벽 너머라 화구를
    보지 않음
--sweep 은 1차로 간격을 coarse_factor 배 넓혀 훑고, 통과한(없으면 가장
좋은) 상위 배치 둘레를 원래 간격으로 다시 훑어, 통과한 배치 중 두 팔 최소
간격, 다음으로 관절 한계 여유가 큰 순서로 1등을 알려 줌.
통과하면 종료 코드 0, 아니면 1.
"""
# [수정 2026-12-01] 새 파일: 양팔 조리 셀 1단계(시뮬)의 배치 검사 도구

import argparse
import csv
import itertools
import math
import multiprocessing
import sys

import numpy as np

from frybot_arm.choreography import CELL_JOBS
from frybot_arm.choreography import Choreographer
from frybot_arm.choreography import samples
from frybot_arm.cook_cell import CookCell
from frybot_arm.cook_cell import load_config
from frybot_arm.kinematics import ArmModel

# 완료 기준 2 의 IK 위치 오차 상한(m)
POS_TOL = 0.005
# 동작별 IK 자세 묶음(표의 stir / pour / hand 칸)
GROUPS = {'toss': ('toss',), 'stir': ('a_hover', 'a_stir'),
          'pour': ('a_pour', 'b_pour'),
          'hand': ('a_hand',), 'stand': ('a_stand', 'a_wait'),
          'plate': ('a_plate',)}


# [수정 2026-12-01] 작업 지시 24 arm A-16 삭제: _pymycobot_ok 와 pymycobot_out
# 집계(참고 출력 한 줄, 같은 한계는 cook_arm_driver 가 검사함)


def check_layout(cfg: dict, model: ArmModel, layout=None,
                 toss_sec: float = 2.4) -> dict:
    """배치 하나를 검사한다.

    Args:
        cfg: 셀 설정.
        model: 기구학 모델.
        layout: (간격, 화구 x, 화구 y, 안쪽 회전, 손잡이 덧셈각). None 이면
            설정값.
        toss_sec: 검사할 웍질 길이(초, 주기 반복이라 길이는 무관).

    Returns:
        dict: layout, groups(묶음 → 성공 여부), ik_fail, ik_max_mm,
        limit_margin(도), speed_max_dps, toss_speed_max_dps, arm_gap(m),
        arm_gap_at, counter_gap(m), counter_at, exempt_min, duration, ok,
        notes.
    """
    lay = None if layout is None else dict(
        spacing_m=layout[0], burner_m=[layout[1], layout[2]],
        inward_deg=layout[3], handle_offset_deg=layout[4])
    cell = CookCell(cfg, model, lay)
    chor = Choreographer(cell)
    gate = cfg['collision']
    fail = chor.failed() + ([] if cell.toss.ok else ['toss'])
    out = dict(layout=_layout_of(cell), ik_fail=fail,
               groups={k: not any(f.startswith(v) for f in fail
                                  for v in vs)
                       for k, vs in GROUPS.items()},
               ik_max_mm=max(max(r.pos_err for _, r in chor.ik.values())
                             * 1e3, cell.toss.max_err_mm),
               ik_axis_max=max(max(r.axis_err_deg
                                   for _, r in chor.ik.values()),
                               cell.toss.max_axis_deg),
               limit_margin=math.inf, speed_max_dps=0.0,
               toss_speed_max_dps=0.0, arm_gap=math.nan, arm_gap_at='',
               counter_gap=math.nan, counter_at='', exempt_min=math.nan,
               duration={}, notes=[])
    if fail:
        out['ok'] = False
        out['notes'].append('IK 실패: ' + ', '.join(fail))
        return out
    burner = cell.burner_points()
    gap, gap_at = math.inf, ''
    ctr, ctr_at = math.inf, ''
    ex_min = math.inf
    # 구간 목록: 셀 작업 + 웍 팔 혼자(웍질, 화구로·복귀 동작)
    phases = []
    for job in CELL_JOBS:
        plan = chor.plan(job)
        out['duration'][job] = round(plan.duration, 1)
        phases += [(job, ph) for ph in plan.phases]
    toss = chor.wok_toss(toss_sec)
    out['duration']['STIR_FRY(1.2s x n)'] = round(toss.duration, 1)
    for key in ('approach', 'return'):
        for q in cell.motions[key]:
            out['limit_margin'] = min(out['limit_margin'],
                                      model.limit_margin(q))
    for _, ph in phases:
        for sub in ph.subjobs.values():
            prev_t, prev_q = 0.0, sub.start_q
            for k in sub.keyframes:
                out['limit_margin'] = min(out['limit_margin'],
                                          model.limit_margin(k.q))
                dt = k.t - prev_t
                if dt > 1e-6 and prev_q is not None:
                    v = max(abs(a - b) for a, b in zip(
                        k.q, prev_q, strict=True)) / dt
                    out['speed_max_dps'] = max(out['speed_max_dps'], v)
                prev_t, prev_q = k.t, k.q
    for i in range(1, len(toss.keyframes)):
        a, b = toss.keyframes[i - 1], toss.keyframes[i]
        v = max(abs(x - y) for x, y in zip(a.q, b.q, strict=True)) / (
            b.t - a.t)
        out['toss_speed_max_dps'] = max(out['toss_speed_max_dps'], v)
        out['limit_margin'] = min(out['limit_margin'],
                                  model.limit_margin(b.q))
    # 간격: 셀 작업 구간 + 웍 팔 혼자 움직이는 동작(오른팔은 대기)
    checks = [(f'{job}/{ph.name}', samples(ph.subjobs[cell.right]),
               samples(ph.subjobs[cell.left]), ph.exempt)
              for job, ph in phases]
    wait = [(chor.poses['a_wait'], None)]
    solo = {tuple(np.round(k.q, 2)): k.q for k in toss.keyframes}
    for key in ('approach', 'return'):
        solo.update({tuple(np.round(q, 2)): q
                     for q in cell.motions[key][::2]})
    checks.append(('STIR_FRY+wok_1/3', wait,
                   [(q, None) for q in solo.values()], ()))
    for where, sr, sl, exempt in checks:
        for qr, held in sr:
            for ql, _ in sl:
                c = cell.clearance(qr, ql, held, exempt, burner)
                if c['arm_gap'] < gap:
                    worst = min((d, k) for k, d in c['pairs'].items()
                                if tuple(k.split('-')) not in exempt)
                    gap, gap_at = c['arm_gap'], f'{where} {worst[1]}'
                if c['counter_gap'] < ctr:
                    ctr, ctr_at = c['counter_gap'], where
                for e in exempt:
                    ex_min = min(ex_min, c['pairs']['-'.join(e)])
    out.update(arm_gap=gap, arm_gap_at=gap_at, counter_gap=ctr,
               counter_at=ctr_at, exempt_min=ex_min)
    max_speed = cfg['timing']['max_joint_speed_dps']
    toss_step = out['toss_speed_max_dps'] * 0.05
    if toss_step > cfg['timing']['max_toss_step_deg']:
        out['notes'].append(f'웍질 한 칸 {toss_step:.1f}도')
    out['ok'] = (toss_step <= cfg['timing']['max_toss_step_deg']
                 and out['ik_max_mm'] <= POS_TOL * 1000.0
                 and out['limit_margin'] >= 0.0
                 and out['speed_max_dps'] <= max_speed + 1e-6
                 and gap >= gate['min_arm_gap_m']
                 and ctr >= gate['min_counter_gap_m'])
    return out


def _layout_of(cell: CookCell) -> tuple:
    """셀의 배치 값 (간격, 화구 x, 화구 y, 안쪽 회전, 손잡이 덧셈각)."""
    lay = cell.layout
    return (lay['spacing'], lay['burner'][0], lay['burner'][1],
            lay['inward'], lay['handle_offset'])


def _grid(spec, factor: int = 1) -> list[float]:
    """[시작, 끝, 간격] → 값 목록(간격 × factor, 끝 포함)."""
    a, b, step = spec
    step *= factor
    n = int(math.floor((b - a) / step + 1e-9))
    vals = [round(a + i * step, 4) for i in range(n + 1)]
    if abs(vals[-1] - b) > 1e-9:
        vals.append(round(b, 4))
    return vals


def sweep_layouts(cfg: dict, factor: int = 1) -> list[tuple]:
    """기획 3.4절 범위의 배치 목록."""
    sw = cfg['sweep']
    return list(itertools.product(
        _grid(sw['spacing_m'], factor), _grid(sw['burner_x_m'], factor),
        _grid(sw['burner_y_m'], factor), sw['inward_deg'],
        sw['handle_offset_deg']))


def _around(best: tuple, cfg: dict) -> list[tuple]:
    """한 배치 둘레(원래 간격 ±1칸)의 배치 목록."""
    sw = cfg['sweep']
    out = []
    s, x, y, w, h = best
    ds, dx, dy = (sw['spacing_m'][2], sw['burner_x_m'][2],
                  sw['burner_y_m'][2])
    for a, b, c in itertools.product((-1, 0, 1), repeat=3):
        cand = (round(s + a * ds, 4), round(x + b * dx, 4),
                round(y + c * dy, 4), w, h)
        if (sw['spacing_m'][0] - 1e-9 <= cand[0] <= sw['spacing_m'][1]
                + 1e-9 and sw['burner_x_m'][0] - 1e-9 <= cand[1]
                <= sw['burner_x_m'][1] + 1e-9
                and sw['burner_y_m'][0] - 1e-9 <= cand[2]
                <= sw['burner_y_m'][1] + 1e-9):
            out.append(cand)
    return out


_WORKER = {}


def _work(args) -> dict:
    """병렬 실행 단위(프로세스마다 모델·설정을 한 번 만듦)."""
    path, layout = args
    if 'cfg' not in _WORKER:
        _WORKER['cfg'] = load_config(path)
        _WORKER['model'] = ArmModel()
    return check_layout(_WORKER['cfg'], _WORKER['model'], layout)


def _run_many(path, layouts: list[tuple], jobs: int) -> list[dict]:
    """배치 여러 개를 (병렬로) 검사."""
    items = [(path, lay) for lay in layouts]
    if jobs <= 1:
        return [_work(i) for i in items]
    with multiprocessing.Pool(jobs) as pool:
        return pool.map(_work, items, chunksize=1)


def _rank_key(r: dict) -> tuple:
    """통과 우선, 두 팔 최소 간격, 관절 한계 여유 순(큰 것이 앞)."""
    gap = -1.0 if math.isnan(r['arm_gap']) else r['arm_gap']
    ok_parts = sum(r['groups'].values())
    return (r['ok'], ok_parts, round(gap, 3), r['limit_margin'])


HEADER = ['D', 'bx', 'by', 'in', 'hd', 'B-burner', 'A-burner', 'pass',
          'toss', 'stir', 'pour', 'hand', 'IK(mm)', 'gap(cm)',
          'counter(cm)', 'margin(deg)', 'dps', 'toss_step',
          'worst / reason']


def _row(r: dict) -> list[str]:
    """표 한 줄."""
    def cm(v):
        return '-' if math.isnan(v) else f'{v * 100:.1f}'
    s, x, y, w, h = r['layout']
    g = r['groups']
    return [f'{s:.2f}', f'{x:.2f}', f'{y:.2f}', f'{w:.0f}', f'{h:.0f}',
            f'{math.hypot(x, y - s / 2):.3f}',
            f'{math.hypot(x, y + s / 2):.3f}',
            'OK' if r['ok'] else 'NG',
            *('o' if g[k] else 'x' for k in ('toss', 'stir', 'pour',
                                             'hand')),
            f'{r["ik_max_mm"]:.2f}' if not r['ik_fail'] else '-',
            cm(r['arm_gap']), cm(r['counter_gap']),
            '-' if math.isinf(r['limit_margin'])
            else f'{r["limit_margin"]:.0f}',
            f'{r["speed_max_dps"]:.0f}',
            f'{r["toss_speed_max_dps"] * 0.05:.1f}',
            r['arm_gap_at'] if not r['ik_fail']
            else 'IK 실패 ' + ','.join(r['ik_fail'][:4])
            + (' …' if len(r['ik_fail']) > 4 else '')]


def _print(rows: list[list[str]]) -> None:
    """칸을 맞춰 표를 찍는다."""
    n = len(rows[0]) - 1
    widths = [max(len(row[i]) for row in rows) for i in range(n)]
    for row in rows:
        print('  '.join(row[i].ljust(widths[i]) for i in range(n))
              + '  ' + row[n])


def main(argv: list[str] | None = None) -> int:
    """명령줄 진입점.

    Args:
        argv: 인자 목록(None 이면 sys.argv).

    Returns:
        종료 코드(검사한 배치가 통과하면 0, sweep 은 하나라도 통과하면 0).
    """
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--config', help='cook_cell.yaml 경로')
    ap.add_argument('--layout', type=float, nargs=5,
                    metavar=('D', 'BX', 'BY', 'IN', 'HD'),
                    help='밑동 간격, 화구 x·y(m), 안쪽 회전, 손잡이 덧셈각(도)')
    ap.add_argument('--sweep', action='store_true',
                    help='배치 표(기획 3.4절, 1차 성긴 격자 + 2차 둘레)')
    ap.add_argument('--jobs', type=int, default=1, help='병렬 프로세스 수')
    ap.add_argument('--top', type=int, default=30,
                    help='--sweep 표를 순위 상위 N 줄만(0 이면 전부)')
    ap.add_argument('--csv', help='결과 표를 csv 로 저장(전부)')
    args = ap.parse_args(argv)
    cfg = load_config(args.config)
    if args.sweep:
        coarse = sweep_layouts(cfg, int(cfg['sweep']['coarse_factor']))
        rows = _run_many(cfg['_path'], coarse, args.jobs)
        rows.sort(key=_rank_key, reverse=True)
        seen = {r['layout'] for r in rows}
        fine = []
        for r in rows[:5]:
            fine += [lay for lay in _around(r['layout'], cfg)
                     if lay not in seen and lay not in fine]
        print(f'1차 {len(coarse)}곳, 2차(상위 5곳 둘레) {len(fine)}곳')
        rows += _run_many(cfg['_path'], fine, args.jobs)
        rows.sort(key=_rank_key, reverse=True)
        shown = rows[:args.top] if args.top else rows
    else:
        rows = shown = [check_layout(cfg, ArmModel(),
                                     tuple(args.layout) if args.layout
                                     else None)]
    _print([HEADER] + [_row(r) for r in shown])
    passed = [r for r in rows if r['ok']]
    if args.sweep:
        print(f'검사 {len(rows)}곳, 통과 {len(passed)}곳')
        if passed:
            s, x, y, w, h = passed[0]['layout']
            print(f'1등: 간격 {s:.2f} 화구 ({x:.2f}, {y:.2f}) 안쪽 {w:.0f}'
                  f' 손잡이 {h:+.0f} (두 팔 최소 간격 '
                  f'{passed[0]["arm_gap"] * 100:.1f} cm, 관절 한계 여유 '
                  f'{passed[0]["limit_margin"]:.0f}도)')
    else:
        r = rows[0]
        print(f'IK 위치 오차 최대 {r["ik_max_mm"]:.2f} mm, 축 오차 최대 '
              f'{r["ik_axis_max"]:.2f}도')
        print(f'관절 한계(팀 값) 여유 최소 {r["limit_margin"]:.1f}도')
        print(f'셀 작업 관절 속도 최대 {r["speed_max_dps"]:.0f} dps, '
              f'웍질 {r["toss_speed_max_dps"]:.0f} dps')
        print(f'두 팔 최소 간격 위치: {r["arm_gap_at"]}')
        print(f'조리대·화구 최소 위치: {r["counter_at"]}')
        if not math.isnan(r['exempt_min']):
            print(f'일부러 닿는 쌍(젓기 그리퍼-웍, 담기 접시-웍) 최소 '
                  f'{r["exempt_min"] * 100:.1f} cm (검사에서 뺌)')
        print('작업 길이(초): ' + ', '.join(
            f'{k} {v}' for k, v in r['duration'].items()))
        for n in r['notes']:
            print('  ' + n)
    if args.csv:
        with open(args.csv, 'w', newline='', encoding='utf-8') as f:
            w = csv.writer(f)
            w.writerow(HEADER)
            w.writerows(_row(r) for r in rows)
    return 0 if passed else 1


if __name__ == '__main__':
    sys.exit(main())
