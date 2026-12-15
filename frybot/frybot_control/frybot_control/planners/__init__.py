"""Planner registry. Add a new algorithm: subclass PathPlanner and register it here.

경로 계획기(플래너) 등록부. PLANNERS 의 키가 런치 인자 planner:=,
관리자 화면 선택 상자, fleet_bench 의 --planners 에 쓰는 이름이다.
"""
from .base import PathPlanner, PlanRequest, ReservationTable, Step, INF
from .sipp import SippPlanner
# [수정 2026-12-11] 작업 지시 48 F(T-117): cooperative_astar(0.5초 격자 협조
# A*, 비교용) 삭제. rush --check 에서 늘 "의도된 대기 20초" 로 실패하던 조합
# [수정 2026-12-15] 작업 지시 56: independent_astar(다른 로봇을 보지 않는
# 최단 경로 기준선) 삭제. 협조 계획의 효과는 확인을 마쳤고 매장에서 쓸
# 후보가 아님. 이후 비교 기준선은 sipp
# [수정 2026-12-09] ccbs(CBS + SIPP, 고친 판)와 cbs(순수 CBS)를 나눠 등록
from .cbs import CbsPlanner
from .ccbs import CcbsPlanner
# [수정 2026-12-15] 작업 지시 56: od_id(OD+ID), mstar(M*) 비교용 플래너 추가
from .mstar import MstarPlanner
from .od_id import OdIdPlanner

# 이름 -> 플래너 클래스. 기본 제공 5종(sipp, ccbs, cbs, od_id,
# mstar).
# 새 플래너는 이 튜플에 클래스를 더해 등록함
# [수정 2026-12-09] cbs(순수 CBS) 추가, ccbs 는 CcbsPlanner(ccbs.py)
# [수정 2026-12-15] 작업 지시 56: 기준선 A* 를 빼고 od_id·mstar 를 넣음
PLANNERS = {c.name: c for c in (SippPlanner, CcbsPlanner, CbsPlanner,
                                OdIdPlanner, MstarPlanner)}
# Open-RMF 비교용 플래너(rmf, rmf_nego)는 도우미 실행 파일이 있을 때만 등록
from . import rmf as _rmf
if _rmf.available():          # Open-RMF back end: only when its helper has been built (see planners/rmf.py)
    PLANNERS[_rmf.RmfPlanner.name] = _rmf.RmfPlanner
    PLANNERS[_rmf.RmfNegotiationPlanner.name] = _rmf.RmfNegotiationPlanner
# [수정 2026-12-09] 기본 플래너 sipp -> ccbs. T-103: CCBS 수정 뒤 가상 매장
# 6조건·v07 30회 모두 --check 통과, 혼잡할 때 sipp 보다 빠름
DEFAULT_PLANNER = 'ccbs'  # 관제(FleetCore)가 쓰는 기본 플래너 이름


def make_planner(name):
    """이름으로 플래너 객체를 새로 만든다.

    Args:
        name: PLANNERS 에 등록된 플래너 이름(예: 'sipp').

    Returns:
        PathPlanner 하위 클래스의 새 인스턴스.

    Raises:
        KeyError: 등록되지 않은 이름일 때.
    """
    if name not in PLANNERS:
        raise KeyError(f'unknown planner {name!r}; available: {sorted(PLANNERS)}')
    return PLANNERS[name]()
