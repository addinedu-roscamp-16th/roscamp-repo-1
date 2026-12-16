#!/usr/bin/env python3
# [수정 2026-12-16] 작업 지시 67: 신규
"""fleet_run.py 실행 폴더의 기록을 표(report.md)와 그래프로 정리한다.

python3 scripts/fleet_report.py <실행 폴더>     # 다시 만들기
"""
from __future__ import annotations

import collections
import csv
import json
import pathlib
import sys

import fleet_scenario as fs

# 로봇마다 정해진 색(dataviz 기본 팔레트 앞 세 칸). 순위로 바꾸지 않음
COLORS = ('#257de0', '#f47230', '#00b894')
SHORT = {'GUIDE': '안', 'SERVE': '서', 'COLLECT': '회'}
# 로봇 로그에서 세는 도킹 줄
DOCK_LINES = {'건너뜀(프로그램 없음)': 'skipping marker dock',
              '실패 뒤 원래 이동': 'marker dock did not work',
              '시간 초과': 'marker dock timeout',
              '벽 쪽 회전 실패': 'could not turn to the wall'}


def number(text: str) -> float | None:
    """빈 칸이면 None."""
    return float(text) if text not in ('', 'None') else None


def stats(values: list[float]) -> str:
    """'평균 / 최고' 글."""
    if not values:
        return '-'
    return f'{sum(values) / len(values):.1f} / {max(values):.1f}'


def spread(values: list[float]) -> str:
    """'평균 / 95 % / 최대' 글."""
    if not values:
        return '-'
    v = sorted(values)
    high = v[min(len(v) - 1, int(len(v) * 0.95))]
    return f'{sum(v) / len(v):.0f} / {high:.0f} / {v[-1]:.0f}'


def load(folder: pathlib.Path) -> tuple:
    """(결과, 1초 기록, CPU 기록, 왕복 시간 기록)."""
    result = json.loads((folder / 'result.json').read_text())
    with open(folder / 'timeline.csv') as stream:
        rows = list(csv.DictReader(stream))
    with open(folder / 'probe.jsonl') as stream:
        probes = [json.loads(line) for line in stream]
    with open(folder / 'latency.csv') as stream:
        latency = list(csv.DictReader(stream))
    return result, rows, probes, latency


def cpu_tables(probes: list[dict]) -> list[str]:
    """로봇별·상태별 CPU 와 프로그램별 값."""
    out = ['## CPU·온도', '', '전체 CPU 는 모든 코어를 합쳐 100 %.', '',
           '| 기기 | 상태 | 기록 수 | CPU %(평균 / 최고) | 온도 ℃(평균 / 최고) '
           '| 메모리 %(평균 / 최고) |', '|---|---|---|---|---|---|']
    names = sorted({p['name'] for p in probes})
    for name in names:
        mine = [p for p in probes if p['name'] == name]
        kinds = [k for k in ('서 있음', '주행', '도킹')
                 if any(p['activity'] == k for p in mine)]
        for kind in [*kinds, '전체']:
            part = [p for p in mine if kind in ('전체', p['activity'])]
            temp = [p['temp'] for p in part if p['temp'] is not None]
            out.append(f"| {name} | {kind} | {len(part)} | "
                       f"{stats([p['cpu'] for p in part])} | {stats(temp)} | "
                       f"{stats([p['mem'] for p in part])} |")
    out += ['', '프로그램별(코어 하나가 100 %, 평균 / 최고). 측정 도구는 '
            'robot_probe.py 자신.', '', '| 프로그램 | '
            + ' | '.join(names) + ' |', '|---' * (len(names) + 1) + '|']
    use: dict = collections.defaultdict(lambda: collections.defaultdict(list))
    for p in probes:
        for key, value in p['procs'].items():
            use[key][p['name']].append(value)
        use['측정 도구'][p['name']].append(p['self'])
    total = {p: sum(p_['name'] == p for p_ in probes) for p in names}

    def cell(values, name):
        # 목록에 없던 때는 0.5 % 미만이라 0 으로 봄
        if not values:
            return '-'
        return f'{sum(values) / total[name]:.1f} / {max(values):.1f}'

    order = sorted(use, key=lambda k: -max(
        sum(v) / total[n] for n, v in use[k].items()))
    out += [f'| {k} | ' + ' | '.join(cell(use[k].get(n), n) for n in names)
            + ' |' for k in order[:14]
            + (['측정 도구'] if '측정 도구' not in order[:14] else [])]
    bits = {p['name']: {} for p in probes}
    for p in probes:
        if p['throttled']:
            bits[p['name']].setdefault(hex(p['throttled']), p['t'])
    out += ['', '속도 제한(get_throttled 가 0 이 아닌 값과 처음 본 때): '
            + (', '.join(f'{n} {v}' for n, v in bits.items() if v)
               or '없음')]
    return out


def comm_tables(result: dict, rows: list[dict],
                latency: list[dict]) -> list[str]:
    """핑·와이파이·상태 보고·명령 왕복 시간."""
    out = ['', '## 통신', '',
           '| 로봇 | 핑 평균 / 95 % / 최대(ms) | 손실 % | '
           '신호 dBm(평균 / 최저) | 연결 바뀜 | 상태 보고 Hz | '
           '최대 끊김(초) | 관제가 끊김으로 봄 |',
           '|---|---|---|---|---|---|---|---|']
    for rid, c in result['comm'].items():
        mine = [r for r in rows if r['robot'] == rid]
        wifi = [v for v in (number(r['wifi']) for r in mine) if v is not None]
        seen = [v for v in (number(r['wifi_changes']) for r in mine)
                if v is not None]
        ping = (f"{c['ping_avg']} / {c['ping_p95']} / {c['ping_max']}"
                if c['ping_avg'] is not None else '재지 않음')
        signal = (f'{sum(wifi) / len(wifi):.0f} / {min(wifi):.0f}'
                  if wifi else '-')
        changed = f'{seen[-1] - seen[0]:.0f}' if seen else '-'
        out.append(f"| {rid} | {ping} | {c['ping_loss'] or 0} | {signal} | "
                   f"{changed} | {c['status_hz']} | {c['status_max_gap']} | "
                   f"{c['offline']} |")
    out += ['', '명령 왕복 시간(관제 PC 시계만 씀, 평균 / 95 % / 최대 ms). '
            '관제가 낸 때부터 로봇이 따랐다는 상태 보고가 올 때까지라, '
            '보고 주기 100 ms 와 제어 주기 50 ms 가 들어 있다.', '',
            '| 로봇 | 허가 | 경로 |',
            '|---|---|---|']
    for rid in result['comm']:
        part = {k: [float(r['ms']) for r in latency
                    if r['robot'] == rid and r['kind'] == k]
                for k in ('허가', '경로')}
        cells = [f'{spread(v)} ({len(v)}회)' for v in part.values()]
        out.append(f"| {rid} | {' | '.join(cells)} |")
    return out


def worst(rows: list[dict]) -> list[str]:
    """값이 가장 나빴던 때와 그때 하던 일."""
    out = ['', '## 가장 나빴던 때', '',
           '| 항목 | 값 | 시각(초) | 로봇 | 하던 일 |', '|---|---|---|---|---|']
    for key, name in (('cpu', 'CPU %'), ('temp', '온도 ℃'),
                      ('ping', '핑 ms'), ('status_gap', '상태 보고 끊김(초)')):
        have = [r for r in rows if number(r[key]) is not None]
        for r in sorted(have, key=lambda r: -number(r[key]))[:3]:
            doing = f"{r['type']} T{r['table']} " if r['type'] else '대기 '
            out.append(f"| {name} | {r[key]} | {r['t']} | {r['robot']} | "
                       f"{doing}{r['activity']} {r['node']} |")
    return out


def dock_table(folder: pathlib.Path, result: dict) -> list[str]:
    """도킹 성공·실패·건너뜀."""
    log = folder / 'launch.log'
    text = log.read_text(errors='replace') if log.exists() else ''
    out = ['', '## 마커 도킹', '',
           '| 로봇 | 성공 | 실패 | 걸린 시간(평균 / 최고 초) |',
           '|---|---|---|---|']
    for rid in result['comm']:
        mine = [d for d in result['docks'] if d['robot'] == rid]
        good = [d['sec'] for d in mine if d['result'].startswith('DONE')]
        out.append(f'| {rid} | {len(good)} | {len(mine) - len(good)} | '
                   f'{stats(good)} |')
    out += ['', '로봇 로그에서 센 것: ' + ', '.join(
        f'{name} {text.count(key)}번' for name, key in DOCK_LINES.items())]
    bad = [d for d in result['docks'] if not d['result'].startswith('DONE')]
    out += [f"- {d['t']}초 {d['robot']}: {d['result']}" for d in bad]
    return out


def chart(folder: pathlib.Path, result: dict, rows: list[dict]) -> None:
    """임무 띠와 CPU·온도·핑·끊김을 같은 시간 축에 그린다."""
    import matplotlib
    matplotlib.use('Agg')
    import chart_style
    import matplotlib.pyplot as plt
    chart_style.setup()
    robots = list(result['comm'])
    color = dict(zip(sorted(robots), COLORS, strict=False))
    panels = [p for p in (('cpu', '전체 CPU (%)', None),
                          ('temp', '온도 (℃)', 85.0),
                          ('ping', '핑 (ms)', None),
                          ('status_gap', '상태 보고 간격 (초)', 2.0))
              if any(number(r[p[0]]) is not None for r in rows)]
    fig, axes = plt.subplots(
        len(panels) + 1, 1, sharex=True, figsize=(18, 3 + 2.2 * len(panels)),
        gridspec_kw={'height_ratios': [1.5] + [1.2] * len(panels)})
    start = result['start']
    top = axes[0]
    for k in result['tasks']:
        if k['start'] is None or not k['robot']:
            continue
        y = len(robots) - 1 - sorted(robots).index(k['robot'])
        end = k['end'] or max(float(r['t']) for r in rows) - start
        top.barh(y, (end - k['start']) / 60 - 0.03, left=k['start'] / 60,
                 height=0.62, color=color[k['robot']], alpha=0.35)
        if end - k['start'] > 12:
            top.text((k['start'] + end) / 120, y,
                     f"{SHORT.get(k['type'], k['type'])}{k['table']}",
                     ha='center', va='center', fontsize=9)
    for d in result['docks']:
        y = len(robots) - 1 - sorted(robots).index(d['robot'])
        left = (d['t'] - d['sec'] - start) / 60
        top.barh(y - 0.42, max(d['sec'], 2) / 60, left=left, height=0.12,
                 color='#191919')
    top.set_yticks(range(len(robots)), sorted(robots, reverse=True))
    top.set_title('로봇별 임무 (안=안내, 서=서빙, 회=회수, 숫자=테이블, '
                  '검은 줄=마커 도킹)', loc='left')
    for ax, (key, title, limit) in zip(axes[1:], panels, strict=True):
        for rid in sorted(robots):
            part = [(float(r['t']) - start, number(r[key])) for r in rows
                    if r['robot'] == rid and number(r[key]) is not None]
            ax.plot([t / 60 for t, _ in part], [v for _, v in part], lw=1.6,
                    color=color[rid], label=rid)
        if limit:
            ax.axhline(limit, color='#24364B', lw=1, ls='--')
            ax.annotate(f'자동 정지 {limit:g}', (1, limit), ha='right',
                        va='bottom', xycoords=('axes fraction', 'data'),
                        fontsize=9)
        ax.set_title(title, loc='left')
        ax.set_ylim(bottom=None if key == 'temp' else 0)
    axes[1].legend(loc='upper right', ncol=3)
    axes[-1].set_xlabel('시나리오를 시작한 뒤 (분)')
    chart_style.polish(fig)
    fig.tight_layout()
    fig.savefig(folder / 'timeline.png', dpi=130)
    plt.close(fig)


def write(folder: pathlib.Path) -> None:
    """report.md 와 timeline.png 를 만든다."""
    result, rows, probes, latency = load(folder)
    lines = ['# 세 대 시나리오 실행 결과', '', fs.markdown(result),
             '## 알림', '', *([f'- {a}' for a in result['alerts']] or ['없음']),
             '']
    if probes:
        lines += cpu_tables(probes)
    lines += comm_tables(result, rows, latency)
    if result['docks']:
        lines += dock_table(folder, result)
    if rows:
        lines += worst(rows) + ['', '![시간 그래프](timeline.png)']
        chart(folder, result, rows)
    (folder / 'report.md').write_text('\n'.join(lines) + '\n')


if __name__ == '__main__':
    write(pathlib.Path(sys.argv[1]))
