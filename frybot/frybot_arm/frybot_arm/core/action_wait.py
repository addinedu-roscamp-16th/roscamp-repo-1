"""ArmJob 한 묶음의 수락·결과 감시. 재전송하지 않는다."""
from threading import Event
import time

from action_msgs.msg import GoalStatus

POLL = 0.02
OFFLINE_SEC = 1.0


def _terminal(future):
    if future is None or not future.done():
        return False
    try:
        return future.result().status in (
            GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED)
    except Exception:
        # 결과 Future가 예외로 끝난 것은 실제 팔의 정지 확인이 아니다.
        return False


def _cancel(future, logger):
    """이미 수락됐거나 뒤늦게 수락된 목표만 한 번 취소한다."""
    try:
        handle = future.result()
        if handle.accepted:
            handle.cancel_goal_async()
    except Exception as exc:
        logger.warning(f'하위 목표 취소 확인 불가: {exc}')


def dispatch(clients, requests, stop, logger, *, server_wait, accept_sec,
             result_sec, cancel_sec=2.0, uncertain=None, pulse=None, on_fail=None):
    """requests = {arm: (goal, feedback_callback)}. 반환값은 (실패 사유, 결과 표).

    [수정 2026-12-22] on_fail: 실패가 정해지면 취소를 정리하기(최대 cancel_sec) 전에 부름.
    """
    sent, results, replies, gone = {}, {}, {}, {}
    changed = Event()

    def notify(_):
        changed.set()

    failure = 'ARM_OFFLINE'

    def fail(why):
        if on_fail is not None:
            on_fail(why)
        return why, {}

    try:
        deadline = time.monotonic() + server_wait
        for arm in requests:
            while True:
                reason = stop()
                if reason:
                    return fail(reason)
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    logger.warning(f'{arm} 서버 탐색 시간 초과')
                    return fail(failure)
                if clients[arm].wait_for_server(timeout_sec=min(.25, remaining)):
                    break
                time.sleep(POLL)
        deadline = time.monotonic() + accept_sec
        for arm, (goal, feedback) in requests.items():
            reason = stop()
            if reason:
                return fail(reason)
            try:
                sent[arm] = clients[arm].send_goal_async(goal, feedback_callback=feedback)
                sent[arm].add_done_callback(notify)
            except Exception:
                if uncertain:
                    uncertain(arm)
                raise
        result_deadline = None
        while True:
            # 지우고 나서 모든 Future를 확인해야 검사 중 발생한 알림을 잃지 않는다.
            changed.clear()
            reason = stop()
            if reason:
                return fail(reason)
            now = time.monotonic()
            if result_deadline is None and now >= deadline:
                logger.warning(f'하위 목표 수락 시간 초과: {sent.keys() - results.keys()}')
                return fail(failure)
            if result_deadline is not None and now >= result_deadline:
                logger.warning(f'하위 목표 결과 시간 초과: {sent.keys() - replies.keys()}')
                return fail('ARM_TIMEOUT')
            for arm, future in sent.items():
                if arm in replies:
                    continue
                if arm not in results and future.done():
                    handle = future.result()
                    if not handle.accepted:
                        return fail('REJECTED')
                    results[arm] = handle.get_result_async()
                    results[arm].add_done_callback(notify)
                if arm in results and results[arm].done():
                    reply = results[arm].result()
                    result = reply.result
                    if (reply.status != GoalStatus.STATUS_SUCCEEDED or not result.success
                            or not (result.reason == 'OK' or result.reason.startswith('OK '))):
                        why = result.reason or 'ARM_FAIL'
                        if reply.status == GoalStatus.STATUS_UNKNOWN:
                            why = failure
                        elif result.success or why.strip().startswith('OK'):
                            why = 'ARM_FAIL'
                        logger.warning(f'{arm} {requests[arm][0].job} 실패: {why}')
                        return fail(why)
                    replies[arm] = result
                elif clients[arm].server_is_ready():
                    gone.pop(arm, None)
                elif now - gone.setdefault(arm, now) >= OFFLINE_SEC:
                    logger.warning(f'{arm} 하위 서버 연결 소실')
                    return fail(failure)
            if len(replies) == len(sent):
                return stop(), replies
            if result_deadline is None and len(results) == len(sent):
                result_deadline = now + result_sec
            if pulse is not None and result_deadline is not None:
                issue = pulse()
                if issue:
                    return fail(issue)
            # 수락·결과는 즉시 처리하고, 알림이 없어도 취소와 연결 소실을 확인한다.
            end = deadline if result_deadline is None else result_deadline
            changed.wait(min(.005 if pulse else POLL, max(0., end - time.monotonic())))
    except Exception as exc:
        logger.warning(f'ArmJob 통신 실패: {type(exc).__name__}: {exc}')
        return fail(failure)
    finally:
        # 이미 수락됐지만 응답을 못 받은 경우에도 지연 수락을 처리한다.
        pending = {}
        for arm, future in sent.items():
            if _terminal(results.get(arm)):
                continue
            if not future.done():
                future.add_done_callback(lambda f: _cancel(f, logger))
                pending[arm] = None
                continue
            try:
                handle = future.result()
                if not handle.accepted:
                    continue
                # 취소가 수락 응답보다 먼저 처리된 경우에도 정지 결과를 기다린다.
                _cancel(future, logger)
                pending[arm] = results[arm] if arm in results else handle.get_result_async()
            except Exception as exc:
                logger.warning(f'{arm} 하위 응답 확인 실패: {exc}')
                pending[arm] = None
        end = time.monotonic() + cancel_sec
        while time.monotonic() < end and any(
                f is not None and not f.done() for f in pending.values()):
            time.sleep(POLL)
        for arm, f in {**results, **pending}.items():
            if _terminal(f):
                # 상위 취소 결과와 별개로 정지 대기 중 도착한 장치 실패도 보존한다.
                reply = f.result()
                if arm in pending and reply.status == GoalStatus.STATUS_ABORTED:
                    logger.warning(f'{arm} {requests[arm][0].job} 취소 중 하위 실패: '
                                   f'{reply.result.reason or "ARM_FAIL"}')
                continue
            logger.warning(f'{arm} 하위 목표 종료 미확인. 재전송 없이 상태 확인 필요')
            if uncertain:
                uncertain(arm)
