"""3D 그림의 오류 · 끊김 기록. 그림이 잘못돼도 RCS(작업)는 계속 돈다 — 원래 그림으로 돌아간다."""

from __future__ import annotations

import logging
import os
import time
from functools import wraps
from logging.handlers import RotatingFileHandler
from pathlib import Path

log = logging.getLogger("smr_rcs_3d")

#: 화면이 이만큼 멈추면 작업자가 끊김을 느낀다 [s].
STALL_S = 0.3


def log_to_file() -> None:
    """~/.ros/log/smr_rcs_3d.log — 「현장 값 백업 + 운영 기록(USB)」 이 smr_*.log 를 담아 간다."""
    path = Path.home() / ".ros" / "log" / "smr_rcs_3d.log"
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        handler = RotatingFileHandler(path, maxBytes=1_000_000, backupCount=2, encoding="utf-8")
    except OSError:
        return
    handler.setFormatter(logging.Formatter("%(asctime)s %(message)s"))
    log.addHandler(handler)
    log.setLevel(logging.INFO)


def guarded(method):
    """Qt 가 부르는 그리기 함수용. PyQt6 는 여기서 새는 예외로 프로그램을 끝내므로, 잡아 적고 `failed` 를 알린다."""
    @wraps(method)
    def call(self, *args):
        if self.broken:
            return None
        try:
            return method(self, *args)
        except Exception as error:               # noqa: BLE001 — 그림 때문에 작업이 멈추면 안 된다
            self.broken = True
            log.exception("3D 그리기 오류 (%s)", method.__name__)
            self.failed.emit(f"그리기 오류 ({type(error).__name__})")
            return None
    return call


class Pace:
    """화면이 제때 도는지 — 1분에 한 줄. tick() 은 정해진 간격으로, frame() 은 한 장 그릴 때마다 부른다."""

    EVERY_S = 60.0

    def __init__(self, interval_s: float) -> None:
        self.interval = interval_s
        self.note = ""                           # 그래픽 이름 · 화면 크기
        self._last: float | None = None
        self._start_over(time.monotonic())

    def _start_over(self, now: float) -> None:
        self._from, self._cpu = now, time.process_time()
        self.frames = self.busiest = self.stalls = 0
        self.longest = 0.0
        self._second, self._in_second = 0, 0

    def frame(self) -> None:
        second = int(time.monotonic())
        if second != self._second:
            self._second, self._in_second = second, 0
        self._in_second += 1
        self.frames += 1
        self.busiest = max(self.busiest, self._in_second)

    def tick(self) -> None:
        now = time.monotonic()
        if self._last is not None:
            late = now - self._last - self.interval
            self.longest = max(self.longest, late)
            self.stalls += late >= STALL_S
        self._last = now
        passed = now - self._from
        if passed >= self.EVERY_S:
            log.info("그림 %d장 (많을 때 1초 %d장) · 화면 멈춤 %.1f초 이상 %d번, 가장 길게 %.2f초 · RCS CPU %.0f%% (코어 %s개) · %s",
                     self.frames, self.busiest, STALL_S, self.stalls, self.longest,
                     100.0 * (time.process_time() - self._cpu) / passed, os.cpu_count(), self.note)
            self._start_over(now)
