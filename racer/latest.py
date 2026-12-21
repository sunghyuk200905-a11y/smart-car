"""'최신값 1개만' 유지하는 메일박스 (maxlen=1 큐).

일반 Queue 는 소비자가 늦으면 프레임이 쌓여 지연이 누적된다. 여기서는 put 이
이전 값을 덮어쓰므로 소비자는 언제나 가장 최근 데이터만 본다. 소비자는 자신이
마지막으로 본 seq 를 들고 있고, 그보다 새 값이 오면 깨어난다(여러 소비자 가능).
"""
from __future__ import annotations

import threading
import time


class LatestSlot:
    __slots__ = ("_cond", "_item", "_seq", "closed")

    def __init__(self):
        self._cond = threading.Condition(threading.Lock())
        self._item = None
        self._seq = 0
        self.closed = False

    def put(self, item) -> int:
        with self._cond:
            self._item = item
            self._seq += 1
            self._cond.notify_all()
            return self._seq

    def get(self, last_seq: int, timeout: float | None = None):
        """last_seq 보다 새 항목이 올 때까지 대기. (seq, item) 반환, 타임아웃이면 (last_seq, None)."""
        with self._cond:
            if self._seq == last_seq and not self.closed:
                end = None if timeout is None else time.monotonic() + timeout
                while self._seq == last_seq and not self.closed:
                    rem = None if end is None else end - time.monotonic()
                    if rem is not None and rem <= 0:
                        break
                    self._cond.wait(rem)
            if self._seq == last_seq:
                return last_seq, None
            return self._seq, self._item

    def peek(self):
        with self._cond:
            return self._seq, self._item

    def close(self):
        with self._cond:
            self.closed = True
            self._cond.notify_all()
