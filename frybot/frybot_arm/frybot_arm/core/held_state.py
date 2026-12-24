"""팔 하나가 지금 무엇을 들고 어디까지 했는지 파일에 남기는 기록.

[추가 2026-12-23] 멈춘 뒤 '대기 자세로'(RECOVER)가 물건을 떨어뜨리지 않게, 동작 모듈이
잡기·놓기 앞뒤에 적고 구동부가 복귀 방법을 고를 때 읽는다. 구동부가 꺼졌다 켜져도 남는다.

파일: 팔별 상태 폴더(기본 ~/.local/state/frybot/<팔>, 환경변수 FRYBOT_<팔>_STATE 가 먼저.
aa85 의 plate_queue.json 등이 있는 그 폴더)의 held.json.
"""
import copy
import json
import os
import threading
from pathlib import Path

FILE = 'held.json'
UNKNOWN = 'unknown'   # 기록을 믿을 수 없음. 자동 복귀 금지
HOLDING = (None, 'plate', 'turner', 'basket', UNKNOWN)
_KEEP = object()


def state_path(device: str) -> Path:
    """팔의 기록 파일 경로.

    Args:
        device: 팔 짧은 이름(aa85, aab4, aa1f).

    Returns:
        held.json 경로(폴더가 없을 수 있음).
    """
    base = os.environ.get(f'FRYBOT_{device.upper()}_STATE')
    return Path(base or Path.home() / '.local/state/frybot' / device) / FILE


def _empty(holding=None) -> dict:
    return {'holding': holding, 'stage': '', 'task_id': '', 'data': {}}


class HeldState:
    """들고 있는 물건과 단계의 기록."""

    def __init__(self, path=None) -> None:
        """기록을 읽는다.

        Args:
            path: 기록 파일. None 이면 파일 없이 메모리에만 둔다(시험용).
        """
        self.path = Path(path) if path is not None else None
        self._lock = threading.Lock()
        self._state = self._load()

    def _load(self) -> dict:
        if self.path is None:
            return _empty()
        try:
            state = json.loads(self.path.read_text(encoding='utf-8'))
        except FileNotFoundError:
            return _empty()
        except (OSError, ValueError):
            return _empty(UNKNOWN)
        if (not isinstance(state, dict) or set(state) != set(_empty())
                or state['holding'] not in HOLDING or not isinstance(state['stage'], str)
                or not isinstance(state['task_id'], str) or not isinstance(state['data'], dict)):
            return _empty(UNKNOWN)
        return state

    def get(self) -> dict:
        """지금 기록의 사본 {'holding', 'stage', 'task_id', 'data'}."""
        with self._lock:
            return copy.deepcopy(self._state)

    def set(self, holding=_KEEP, stage=_KEEP, *, task_id=_KEEP, **data) -> None:
        """준 것만 바꿔 저장한다. data 는 이름별로 합친다.

        Args:
            holding: None, 'plate', 'turner', 'basket', 'unknown'.
            stage: 어디까지 했는지(동작 모듈이 정한 이름).
            task_id: 주문 번호. 구동부만 적는다.
            **data: 되돌릴 때 쓸 값(JSON 으로 적을 수 있는 것만).

        Raises:
            ValueError: holding 이 정한 이름이 아닐 때.
            TypeError: data 를 JSON 으로 적을 수 없을 때.
            OSError: 저장하지 못했을 때(이 프로세스의 기록은 'unknown' 이 됨).
        """
        if holding is not _KEEP and holding not in HOLDING:
            raise ValueError(f'holding 은 {HOLDING} 중 하나: {holding!r}')
        with self._lock:
            new = copy.deepcopy(self._state)
            for key, value in (('holding', holding), ('stage', stage), ('task_id', task_id)):
                if value is not _KEEP:
                    new[key] = value if key == 'holding' else str(value)
            new['data'].update(data)
            self._save(new)

    def clear(self) -> None:
        """손이 비었고 되돌릴 것도 없음(작업 정상 완료·복귀 완료)."""
        with self._lock:
            self._save(_empty())

    def _save(self, new: dict) -> None:
        """임시 파일에 다 쓴 뒤 바꿔치기한다(전원이 꺼져도 옛것 또는 새것)."""
        text = json.dumps(new, ensure_ascii=False, allow_nan=False)
        new = json.loads(text)   # 파일에서 다시 읽은 것과 같은 값(튜플 → 목록)
        if new == self._state and (self.path is None or self.path.exists()):
            return
        if self.path is not None:
            tmp = self.path.with_name(self.path.name + '.tmp')
            try:
                self.path.parent.mkdir(parents=True, exist_ok=True)
                with open(tmp, 'w', encoding='utf-8') as f:
                    f.write(text)
                    f.flush()
                    os.fsync(f.fileno())
                os.replace(tmp, self.path)
                fd = os.open(self.path.parent, os.O_RDONLY)
                try:
                    os.fsync(fd)
                finally:
                    os.close(fd)
            except OSError:
                self._state = {**new, 'holding': UNKNOWN}
                raise
        self._state = new
