"""설치된 rclpy 버전 차이를 흡수하는 작은 도우미.

[수정 2026-12-17] 신규. aa85 실기기의 rclpy 는
MultiThreadedExecutor.shutdown(wait_for_threads=...) 인자를 받지 않아
cook_arm_driver 종료 때 TypeError 가 났음(닫기 시험용 임시 사본에서만 인자를
빼고 끝냄). 근거: ai_notes/results/2026-12-17/confluence-arm-if.md 13번
(Jazzy rclpy 7.1.12 에서 인자 추가, rclpy PR #1670. 7.1.11 이하는 내부
스레드 풀을 정리하지 않으므로 기다리지도 않음). 장비별 설치 버전은 확인 못 함.
"""
import inspect


def shutdown_executor(executor) -> bool:
    """실행기를 기다리지 않고 끝낸다(인자를 지원할 때만 넘김).

    TypeError 를 잡아 다시 부르는 방식은 shutdown 안의 다른 오류까지 숨기므로
    쓰지 않고, 함수 서명으로 고른다.

    Args:
        executor: rclpy 실행기(MultiThreadedExecutor 등).

    Returns:
        executor.shutdown 의 반환값(남은 콜백이 시간 안에 끝났으면 True).
    """
    params = inspect.signature(executor.shutdown).parameters
    if 'wait_for_threads' in params:
        return executor.shutdown(timeout_sec=0, wait_for_threads=False)
    return executor.shutdown(timeout_sec=0)
