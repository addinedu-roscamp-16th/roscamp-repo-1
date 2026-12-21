"""DB 저장(upsert)이 다른 유니크 인덱스 위반 때 기존 행을 지우지 않는지.

[수정 2026-12-05] 신규 (작업 지시 29 11.2 C-7, T-94, R16-14): 모든 저장이
INSERT OR REPLACE 라, 한 테이블에 진행 중 방문이 둘 생기는 경우(부분 유니크
인덱스 uk_visit_active_table 위반) 실패 대신 기존 방문 행이 조용히 지워졌다.
"""
import sqlite3
import types

import pytest

from frybot_control import central_control_node
from frybot_control.db import Store


def _visit(vid, table, status='ASSIGNED'):
    return dict(visit_id=vid, party_size=2, table_id=table, status=status,
                created_at=1.0, seated_at=None, ended_at=None)


def _rows(s, sql):
    return s.c.execute(sql).fetchall()


def test_same_key_updates_row():
    """같은 기본 키는 지금처럼 갱신한다(행 하나, 새 값)."""
    s = Store()
    s.upsert('visit', _visit(1, 3))
    s.upsert('visit', _visit(1, 3, 'SEATED'))
    assert _rows(s, 'SELECT visit_id, status FROM visit') == [(1, 'SEATED')]


def test_partial_columns_keep_other_columns():
    """일부 열만 준 갱신은 나머지 열을 지우지 않는다."""
    s = Store()
    s.upsert('visit', _visit(1, 3))
    s.upsert('visit', dict(visit_id=1, status='SEATED'))
    assert _rows(s, 'SELECT party_size, table_id, status FROM visit') == [
        (2, 3, 'SEATED')]


def test_unique_violation_raises_and_keeps_existing_row():
    """한 테이블의 두 번째 진행 중 방문: 오류를 내고 기존 행은 남는다."""
    s = Store()
    s.upsert('visit', _visit(1, 3))
    with pytest.raises(sqlite3.IntegrityError):
        s.upsert('visit', _visit(2, 3))
    assert _rows(s, 'SELECT visit_id, table_id, status FROM visit') == [
        (1, 3, 'ASSIGNED')]
    # 실패 뒤에도 연결은 계속 쓸 수 있음
    s.upsert('visit', _visit(1, 3, 'LEFT'))
    s.upsert('visit', _visit(2, 3))
    assert len(_rows(s, 'SELECT * FROM visit')) == 2


def test_autoincrement_table_inserts_new_rows():
    """기본 키를 주지 않는 incident 는 매번 새 행."""
    s = Store()
    for _ in range(2):
        s.upsert('incident', dict(source='DEVICE_ERROR', robot_id='pinky1'))
    assert len(_rows(s, 'SELECT * FROM incident')) == 2


def test_central_persist_logs_db_reject_instead_of_raising():
    """호출부(central_control.persist): 예외 대신 오류 로그와 DB_REJECT 기록."""
    errors, events = [], []
    node = types.SimpleNamespace(
        store=Store(),
        get_logger=lambda: types.SimpleNamespace(error=errors.append),
        log=lambda event, **f: events.append((event, f)))
    persist = central_control_node.CentralControl.persist
    persist(node, 'visit', _visit(1, 3))
    persist(node, 'visit', _visit(2, 3))
    assert _rows(node.store, 'SELECT visit_id FROM visit') == [(1,)]
    assert len(errors) == 1 and 'visit' in errors[0]
    assert events[0][0] == 'DB_REJECT'
    assert events[0][1]['visit_id'] == 2
    assert events[0][1]['result'] == 'visit'
