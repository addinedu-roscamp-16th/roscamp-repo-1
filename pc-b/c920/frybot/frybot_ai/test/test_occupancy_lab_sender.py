"""occupancy_lab_sender 단위 시험(가짜 /api/monitor JSON -> 보낼 프레임).

[수정 2026-12-10] 작업 지시 43 신규.
[수정 2026-12-15] 작업 지시 55: OneView 융합 판정(/poses) 시험 추가.
"""
import pytest

from frybot_ai import occupancy_lab_sender as ols

NOW = 1000.0


def _seat(name, status, age=0.0):
    """가짜 의자 판정 하나."""
    return dict(name=name, status=status, judged_age_s=age)


def _report(*seats, gen=NOW, nonce=None, cams=None):
    """가짜 /api/monitor 응답."""
    rep = dict(observed_at='x', generated_at=gen,
               cameras=cams or [dict(id=0, slot='A', live=True,
                                     seats=list(seats))])
    if nonce is not None:
        rep['request_nonce'] = nonce
    return rep


def _pairs(frames):
    """(테이블, 의자 수, 사람 있는 의자 수) 목록."""
    return [(f['table_id'], f['seats'], f['occupied_seats']) for f in frames]


def test_table_of():
    """의자 이름에서 테이블 번호를 읽는다."""
    assert ols.table_of('좌석 3-2') == 3
    assert ols.table_of(' 좌석 1 - 1 ') == 1
    assert ols.table_of('좌석 7-1') is None
    assert ols.table_of('창가') is None


def test_frames_group_by_table_and_count_occupied():
    """테이블별로 묶고 OCCUPIED 의자만 센다."""
    frames, state = ols.frames_from_monitor(_report(
        _seat('좌석 1-1', 'AVAILABLE'), _seat('좌석 1-2', 'OCCUPIED'),
        _seat('좌석 3-1', 'AVAILABLE'), _seat('좌석 3-2', 'AVAILABLE')), NOW)
    assert state == 'OK'
    assert _pairs(frames) == [(1, 2, 1), (3, 2, 0)]
    assert frames[0]['kind'] == 'TABLE_OCCUPANCY'
    assert all(type(f[k]) is int for f in frames
               for k in ('table_id', 'seats', 'occupied_seats'))


def test_table_with_unjudged_seat_is_not_sent():
    """현재 판정이 없는 의자가 있는 테이블은 보내지 않는다(0명 금지)."""
    for bad in (_seat('좌석 2-2', 'PENDING_OCCUPIED'),
                _seat('좌석 2-2', 'UNKNOWN', None),
                _seat('좌석 2-2', 'UNCALIBRATED', None),
                _seat('좌석 2-2', 'AVAILABLE', None)):
        frames, state = ols.frames_from_monitor(_report(
            _seat('좌석 2-1', 'AVAILABLE'), bad,
            _seat('좌석 4-1', 'OCCUPIED')), NOW)
        assert state == 'OK'
        assert _pairs(frames) == [(4, 1, 1)]


def test_stale_or_bad_report_sends_nothing():
    """오래된 응답·nonce 불일치·형식 오류면 아무것도 보내지 않는다."""
    seat = _seat('좌석 1-1', 'OCCUPIED')
    assert ols.frames_from_monitor(_report(seat, gen=NOW - 2.5),
                                   NOW) == ([], 'STALE')
    assert ols.frames_from_monitor(_report(seat, nonce='a'), NOW,
                                   nonce='b') == ([], 'NONCE')
    assert ols.frames_from_monitor(_report(seat), NOW,
                                   nonce='b')[1] == 'NONCE'
    assert ols.frames_from_monitor(_report(seat, nonce='b'), NOW,
                                   nonce='b')[1] == 'OK'
    assert ols.frames_from_monitor(dict(cameras=[]), NOW)[1] == 'BAD_REPORT'
    assert ols.frames_from_monitor([], NOW)[1] == 'BAD_REPORT'


def test_unknown_name_warns_and_is_ignored():
    """테이블 번호를 못 읽는 의자는 경고하고 무시한다."""
    warned = []
    frames, _ = ols.frames_from_monitor(_report(
        _seat('창가', 'OCCUPIED'), _seat('좌석 9-1', 'OCCUPIED'),
        _seat('좌석 5-1', 'AVAILABLE')), NOW, warn=warned.append)
    assert _pairs(frames) == [(5, 1, 0)]
    assert warned == ['창가', '좌석 9-1']


def test_same_seat_on_two_cameras():
    """두 카메라의 같은 의자: 모두 판정이 있어야 하고 하나라도 있으면 사람."""
    def cams(a, b):
        return [dict(id=0, slot='A', live=True, seats=[a]),
                dict(id=1, slot='B', live=True, seats=[b])]
    frames, _ = ols.frames_from_monitor(_report(cams=cams(
        _seat('좌석 6-1', 'AVAILABLE'), _seat('좌석 6-1', 'OCCUPIED'))), NOW)
    assert _pairs(frames) == [(6, 1, 1)]
    frames, _ = ols.frames_from_monitor(_report(cams=cams(
        _seat('좌석 6-1', 'AVAILABLE'), _seat('좌석 6-1', 'UNKNOWN', None))),
        NOW)
    assert frames == []


# [수정 2026-12-15] 작업 지시 55: 아래는 OneView 융합 판정(/poses) 시험.
# 팀 실측 결과 tools/occupancy_lab/oneview/results/applied.json 의
# final.objects 를 옮김(T2·T3·T4 각 1명, 나머지 0명)
APPLIED_OCCUPIED = ('2-2', '3-1', '4-2')


def _poses(ts=NOW * 1000, **changes):
    """가짜 /poses 응답(changes 의 열쇠 's3_2' 는 의자 '3-2' 의 상태)."""
    objects = {f'{t}-{i + 1}': 'AVAILABLE'
               for t, n in ols.TABLE_SEATS.items() for i in range(n)}
    objects.update(dict.fromkeys(APPLIED_OCCUPIED, 'OCCUPIED'))
    objects.update({k[1:].replace('_', '-'): v for k, v in changes.items()})
    return dict(ts=ts, mode='static', objects=objects, estimates={},
                last_known={})


def test_poses_team_result():
    """팀 결과: 2·3·4번 1명, 1·5·6번 0명. 프레임 모양은 lab 과 같다."""
    frames, state = ols.frames_from_poses(_poses(), NOW)
    assert state == 'OK'
    assert _pairs(frames) == [(1, 2, 0), (2, 2, 1), (3, 4, 1), (4, 4, 1),
                              (5, 2, 0), (6, 2, 0)]
    lab, _ = ols.frames_from_monitor(_report(
        _seat('좌석 1-1', 'AVAILABLE')), NOW)
    assert frames[0].keys() == lab[0].keys()
    assert frames[0]['kind'] == 'TABLE_OCCUPANCY'
    assert frames[0]['camera'] == 'occupancy_oneview'
    assert frames[0]['model_version'] == 'oneview_v1'
    assert all(type(f[k]) is int for f in frames
               for k in ('table_id', 'seats', 'occupied_seats'))


@pytest.mark.parametrize('status', ['PENDING', 'UNKNOWN', None, ['OCCUPIED']])
def test_poses_unjudged_seat_skips_only_that_table(status):
    """의자 하나라도 판정이 없으면 그 테이블만 보내지 않는다."""
    frames, state = ols.frames_from_poses(_poses(s3_4=status), NOW)
    assert state == 'OK'
    assert [f['table_id'] for f in frames] == [1, 2, 4, 5, 6]


def test_poses_missing_or_extra_seat_skips_only_that_table():
    """의자가 빠졌거나 배치에 없는 의자가 있으면 그 테이블만 뺀다."""
    rep = _poses(s6_3='AVAILABLE')
    del rep['objects']['5-2']
    frames, _ = ols.frames_from_poses(rep, NOW)
    assert [f['table_id'] for f in frames] == [1, 2, 3, 4]


def test_poses_estimates_are_not_used():
    """가려진 의자에 추정값이 있어도 그 테이블은 보내지 않는다."""
    rep = _poses(s2_2='UNKNOWN')
    rep['estimates'] = {'2-2': dict(state='OCCUPIED', age_s=1.0)}
    rep['last_known'] = {'2-2': 'OCCUPIED'}
    frames, _ = ols.frames_from_poses(rep, NOW)
    assert 2 not in [f['table_id'] for f in frames]


@pytest.mark.parametrize('objects', [None, [], 'AVAILABLE'])
def test_poses_without_objects_sends_nothing(objects):
    """분석 실패(objects null)나 dict 가 아니면 보내지 않는다."""
    rep = dict(ts=NOW * 1000, objects=objects)
    assert ols.frames_from_poses(rep, NOW) == ([], 'NO_OBJECTS')


def test_poses_stale_or_bad_report_sends_nothing():
    """오래된 ts·ts 없음·형식 오류면 보내지 않는다."""
    old = _poses(ts=(NOW - 2.5) * 1000)
    assert ols.frames_from_poses(old, NOW) == ([], 'STALE')
    assert ols.frames_from_poses(_poses(ts=(NOW - 1.5) * 1000),
                                 NOW)[1] == 'OK'
    assert ols.frames_from_poses(_poses(ts=float('nan')),
                                 NOW) == ([], 'STALE')
    for ts in (None, True, '1000'):
        assert ols.frames_from_poses(_poses(ts=ts),
                                     NOW) == ([], 'BAD_REPORT')
    assert ols.frames_from_poses([], NOW) == ([], 'BAD_REPORT')


def test_poses_unknown_key_warns_and_is_ignored():
    """테이블 번호(1~6)를 못 읽는 키는 경고하고 무시한다."""
    rep = _poses()
    rep['objects'].update({'창가': 'OCCUPIED', '7-1': 'OCCUPIED'})
    warned = []
    frames, state = ols.frames_from_poses(rep, NOW, warn=warned.append)
    assert state == 'OK' and len(frames) == 6
    assert warned == ['창가', '7-1']


@pytest.mark.parametrize('source, expected', [
    ([], 'lab'), (['--source', 'oneview'], 'oneview')])
def test_source_option_reads_only_one_input(monkeypatch, capsys, source,
                                            expected):
    """--source 로 고른 쪽만 읽고, 주지 않으면 예전처럼 lab 을 읽는다."""
    read = []

    def lab(url, nonce):
        read.append(('lab', url))
        return dict(generated_at=ols.time.time(), request_nonce=nonce,
                    cameras=[])

    def oneview(url):
        read.append(('oneview', url))
        return _poses(ts=ols.time.time() * 1000)

    monkeypatch.setattr(ols, 'fetch_monitor', lab)
    monkeypatch.setattr(ols, 'fetch_poses', oneview)
    monkeypatch.setattr('sys.argv', ['occupancy_lab_sender', '--once',
                                     '--dry-run', *source])
    assert ols.main() == 0
    port = {'lab': 5174, 'oneview': 5185}[expected]
    assert read == [(expected, f'http://127.0.0.1:{port}')]
    out = capsys.readouterr().out
    assert out.count('TABLE_OCCUPANCY') == (6 if expected == 'oneview' else 0)


def test_fresh_occupied_view_can_resolve_another_view():
    a = _seat('좌석 1-1', 'OCCUPIED')
    b = _seat('좌석 1 - 1', 'UNKNOWN', None)
    cams = [dict(live=True, seats=[a]), dict(live=True, seats=[b])]
    report = _report(cams=cams)
    assert _pairs(ols.frames_from_monitor(report, NOW)[0]) == [(1, 1, 1)]
    cams[0]['live'] = False
    assert not ols.frames_from_monitor(report, NOW)[0]
    cams[0]['live'] = True
    for age in (None, -1, True, 2.1, float('nan')):
        a['judged_age_s'] = age
        assert not ols.frames_from_monitor(report, NOW)[0]
