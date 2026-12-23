"""Summarise one run folder (events.csv) into the plan's metrics: service times, traffic waits, failures."""
import csv
import os
import re
import statistics as st
import sys


# event 행들의 reason 칸에서 'key=숫자' 값을 모음(예: checkin_to_seat=12.3)
def _vals(rows, event, key):
    out = []
    for r in rows:
        if r['event'] == event:
            m = re.search(key + r'=([0-9.]+)', r['reason'])
            if m:
                out.append(float(m.group(1)))
    return out


# [수정 2026-12-01] T-70: 요청을 닫는 이벤트. 그 로봇에 새 임무·새 목적지의
# 계획·비켜 서기·경로 실패·정지가 오면 관제는 요청을 더 기다리지 않음.
# REPLAN(같은 목적지 재계획)은 같은 노드를 계속 기다릴 수 있어 닫지 않음
_DROP_EVENTS = ('TASK_ASSIGN', 'PLAN', 'RETREAT', 'ROUTE_FAIL', 'ESTOP',
                'PAUSE')


# [수정 2026-12-01] T-70: 신규
def _grant_waits(rows: list) -> tuple[list, list]:
    """통행 허가 대기(요청 -> 같은 노드 허가)와 버려진 요청의 대기를 모은다.

    로봇마다 열린 요청 하나를 둔다. 같은 노드를 다시 요청하면 처음 요청
    시각을 유지하고(REPLAN 사이에도 계속 기다린 것), 같은 노드의 허가가
    오면 대기로 센다. 다른 노드를 요청·허가받거나 _DROP_EVENTS 가 오거나
    파일이 끝나면 버려진 요청으로 센다(요청 -> 그 시각).

    Args:
        rows: events.csv 의 행(시각 순서).

    Returns:
        (허가 대기 목록, 버려진 요청의 대기 목록), 초.
    """
    waits, dropped, open_ = [], [], {}
    last = 0.0
    for r in rows:
        t, rid, zone, ev = (float(r['timestamp']), r['robot_id'],
                            r['zone_id'], r['event'])
        last = t
        cur = open_.get(rid)
        if ev == 'ZONE_REQUEST':
            if cur and cur[0] != zone:
                dropped.append(t - open_.pop(rid)[1])
            open_.setdefault(rid, (zone, t))
        elif ev == 'ZONE_GRANT' and cur:
            del open_[rid]
            (waits if cur[0] == zone else dropped).append(t - cur[1])
        elif ev in _DROP_EVENTS and cur:
            dropped.append(t - open_.pop(rid)[1])
    dropped += [last - t0 for _, t0 in open_.values()]
    return waits, dropped


def summarize(path):
    """events.csv 하나를 읽어 지표 요약 문자열을 만든다.

    Args:
        path: events.csv 경로.

    Returns:
        여러 줄의 요약(서비스 시간, 통행 허가 대기, 임무·양보 건수 등).
    """
    rows = list(csv.DictReader(open(path)))
    # f: 값 목록의 개수·중앙값·최소·최대, c: 이벤트 건수
    # [수정 2026-12-05] 작업 지시 29 Q-6: E731 lambda 대입 → def
    def f(a):
        if not a:
            return 'n=0'
        return (f'n={len(a)} median={st.median(a):.1f} '
                f'min={min(a):.1f} max={max(a):.1f}')

    def c(e):
        return sum(1 for r in rows if r['event'] == e)
    # [수정 2026-12-01] T-70: 요청을 같은 (로봇, 노드)의 다음 허가와 짝지으면
    # 목적지가 바뀌어 버려진 요청이 나중의 무관한 허가와 짝지어졌음(demo3
    # 79.4 s). 로봇마다 열린 요청 하나를 두고 버려진 요청은 따로 셈
    allw, dropped = _grant_waits(rows)
    lines = [
        f'run: {rows[0]["run_id"] if rows else "?"}   events: {len(rows)}',
        f'접수 -> 착석 (s)            : {f(_vals(rows, "SEATED", "checkin_to_seat"))}',
        f'주문 -> 전달 (s)            : {f(_vals(rows, "DELIVERED", "order_to_delivery"))}',
        f'조리 완료 -> 전달 (s)       : {f(_vals(rows, "DELIVERED", "ready_to_delivery"))}',
        f'이용 종료 -> 테이블 가용 (s): {f(_vals(rows, "TABLE_AVAILABLE", "turnaround"))}',
        f'통행 허가 대기 (s)          : {f(allw)}'
        # [수정 2026-12-01] T-70: 버려진 요청은 집계에서 빼고 건수만 덧붙임
        + (f' / 버려진 요청 {len(dropped)}건(최장 {max(dropped):.1f})'
           if dropped else ''),
        f'임무 완료 {c("TASK_DONE")} / 중단 {c("TASK_SUSPEND")} / 재계획 {c("REPLAN")} / 비켜서기 {c("RETREAT")} / '
        f'계획 실패 {c("PLAN_FAIL")} / 접수 거절 {c("CHECKIN_REJECT")}',
        # [수정 2026-11-17] T-23: 양보 관련 판단 건수
        f'양보: 대기 {c("YIELD_WAIT")} / 계획 대기 {c("PLAN_WAIT")} / '
        f'양보 안 함(우회) {c("YIELD_SKIP")}',
        # [수정 2026-11-20] T-54: 변경이 없으면 '-'. 예전에는 + 가 or 보다
        # 먼저 계산돼 '-' 가 나오지 않았음(f 접두어도 자리표시자 없이
        # 붙어 있었음)
        '알고리즘 변경: ' + (', '.join(
            f'{r["event"]}={r["result"]}' for r in rows
            if r['event'].startswith('SET_')) or '-'),
    ]
    # [수정 2026-12-23] 작업 지시 99: 서빙 묶기 기록이 있을 때만 한 줄.
    # 출발 사유(BUNDLE_GO 의 result)별 건수와 조리대에서 기다린 시간
    gos = [r for r in rows if r['event'] == 'BUNDLE_GO']
    stuck = sum(1 for r in rows if r['event'] == 'ALERT'
                and r['reason'].startswith('BUNDLE_STUCK'))
    if gos or c('BUNDLE_WAIT') or c('BUNDLE_JOIN'):
        why = {}
        for r in gos:
            why[r['result']] = why.get(r['result'], 0) + 1
        waited = [float(r['reason'].split('waited=')[1]) for r in gos
                  if 'waited=' in r['reason']]
        lines.append(
            f'서빙 묶기: 붙임 {c("BUNDLE_JOIN")} / 대기 시작 '
            f'{c("BUNDLE_WAIT")} / 출발 '
            + (', '.join(f'{k} {v}' for k, v in sorted(why.items()))
               or '-')
            + f' / 가져옴 {c("BUNDLE_TAKE")} / 뺌 {c("BUNDLE_DROP")}'
            f' / 기다림 (s) {f(waited)}'
            # [수정 2026-12-23] 작업 지시 99 보충 2: 막힘 알람 건수
            + f' / 막힘 알람 {stuck}')
    return '\n'.join(lines)


# [수정 2026-12-11] 작업 지시 47 B(R10-06, T-108): 신규
def summarize_battery(path: str) -> str:
    """battery.csv(로봇별 1초 배터리 기록)를 로봇마다 한 줄로 요약한다.

    Args:
        path: battery.csv 경로.

    Returns:
        로봇별 표본 수, 원값·판단값 처음·마지막·최솟값, 낮음 켜짐 횟수.
    """
    with open(path, encoding='utf-8') as fh:
        rows = list(csv.DictReader(fh))
    lines = []
    for rid in sorted({r['robot_id'] for r in rows}):
        rr = [r for r in rows if r['robot_id'] == rid]
        raw = [float(r['raw']) for r in rr]
        jud = [float(r['judged']) for r in rr]
        low = [r['low'] == '1' for r in rr]
        on = sum(1 for a, b in zip(low, low[1:], strict=False)
                 if b and not a) + low[0]
        lines.append(
            f'배터리 {rid}: n={len(rr)} 원값 {raw[0]:.1f}->{raw[-1]:.1f} '
            f'(최소 {min(raw):.1f}) 판단값 {jud[0]:.1f}->{jud[-1]:.1f} '
            f'(최소 {min(jud):.1f}) 낮음 켜짐 {on}회 '
            f'충전 표본 {sum(r["charging"] == "1" for r in rr)}')
    return '\n'.join(lines)


def main():
    """analyze_run 명령의 진입점.

    인자로 실행 폴더나 events.csv 를 받는다. 없으면 ~/frybot_ws/runs 안에서
    이름순으로 마지막 폴더를 쓴다.
    """
    base = os.path.expanduser('~/frybot_ws/runs')
    if len(sys.argv) > 1:
        path = sys.argv[1]
    else:
        runs = sorted(d for d in os.listdir(base) if os.path.isdir(os.path.join(base, d)))
        path = os.path.join(base, runs[-1])
    if os.path.isdir(path):
        path = os.path.join(path, 'events.csv')
    print(summarize(path))
    # [수정 2026-12-11] 작업 지시 47 B(R10-06, T-108): battery.csv 가 있으면
    batt = os.path.join(os.path.dirname(path), 'battery.csv')
    if os.path.exists(batt):
        print(summarize_battery(batt))


if __name__ == '__main__':
    main()
