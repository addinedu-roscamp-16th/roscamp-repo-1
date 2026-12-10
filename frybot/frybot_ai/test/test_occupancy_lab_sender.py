"""occupancy_lab_sender 단위 시험(가짜 /api/monitor JSON -> 보낼 프레임).

[수정 2026-12-10] 작업 지시 43 신규.
"""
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
