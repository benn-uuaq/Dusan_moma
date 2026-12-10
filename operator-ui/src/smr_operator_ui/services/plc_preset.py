"""차량 PLC 에 거리 유지(DM110) · 주행 속도(DM106)를 미리 써 둔다 (2026-12-10).

차량이 혼자(AGV 쪽에서) 곡판 ALIGN 을 하려면 PLC 에 GUIDE_OFFSET_DIST(DM110, 850 mm) 와
TARGET SPEED(DM106, mm/s)가 이미 들어 있어야 한다. AGV 제어 노드(AGV 담당 소유)는 이 값을 주행
작업(SetJob + RUN) · RCS 가 시킨 ALIGN 중에만 쓰고, 멈추면 DM106 을 0 으로 쓴다 — 값만 미리 쓰는
명령이 없다. 그래서 RCS 가 로봇 레지스터처럼 **연결되면 저장된 값을 PLC 에 직접 쓴다**(Keyence 상위
링크 `WR DMnnn v`, 노드와 같은 포트 8501 의 두 번째 연결). 주행 명령은 지금처럼 SetJob 에 실린 값을 쓴다.

DM103(COMMAND)은 건드리지 않는다 — 정지(0) 상태에서 목표값만 바꾸므로 차량은 움직이지 않는다.
"""

from __future__ import annotations

import socket
import threading
from typing import Callable

#: 미리 쓰는 칸 — (DM 주소, 이름).
STANDOFF_DM = 110
SPEED_DM = 106
TIMEOUT_S = 1.0


def preset_words(standoff_mm: float, speed_mm_s: float) -> dict[int, int]:
    """쓸 워드 — DM110 은 UINT mm, DM106 은 INT mm/s(16 비트 2 의 보수, 속도는 늘 +)."""
    standoff = int(round(float(standoff_mm)))
    speed = int(round(float(speed_mm_s)))
    if not 0 <= standoff <= 65535:
        raise ValueError(f"거리 유지 {standoff} mm 가 PLC 범위(0~65535) 밖입니다")
    if not 0 <= speed <= 32767:
        raise ValueError(f"주행 속도 {speed} mm/s 가 PLC 범위(0~32767) 밖입니다")
    return {STANDOFF_DM: standoff, SPEED_DM: speed}


def write_words(host: str, port: int, words: dict[int, int], timeout: float = TIMEOUT_S) -> None:
    """상위 링크로 DM 을 하나씩 쓰고 OK 를 확인한다. 실패하면 OSError / ValueError."""
    with socket.create_connection((host, int(port)), timeout=timeout) as sock:
        sock.settimeout(timeout)
        for address, value in words.items():
            sock.sendall(f"WR DM{address} {value}\r".encode("ascii"))
            reply = bytearray()
            while b"\r\n" not in reply:
                chunk = sock.recv(64)
                if not chunk:
                    raise ConnectionError("PLC 가 연결을 끊었습니다")
                reply.extend(chunk)
                if len(reply) > 256:
                    raise ValueError("PLC 응답이 너무 깁니다")
            answer = bytes(reply).split(b"\r\n", 1)[0].decode("ascii", "replace").strip()
            if answer != "OK":
                raise ValueError(f"PLC 가 DM{address} 쓰기를 거절했습니다({answer})")


class PlcPreset:
    """백그라운드에서 한 번 쓰고 결과를 `done(성공, 글)` 로 알린다(UI 를 막지 않는다)."""

    def __init__(self, done: Callable[[bool, str], None] | None = None,
                 writer: Callable[..., None] = write_words) -> None:
        self.done = done
        self.writer = writer
        self.last: dict[int, int] | None = None
        self._busy = threading.Lock()

    def send(self, host: str, port: int, standoff_mm: float, speed_mm_s: float, wait: bool = False) -> bool:
        try:
            words = preset_words(standoff_mm, speed_mm_s)
        except ValueError as exc:
            self._report(False, str(exc))
            return False
        if not self._busy.acquire(blocking=False):
            return False                      # 앞의 쓰기가 아직 — 다음 계기에 다시 쓴다

        def run() -> None:
            try:
                self.writer(host, port, words)
                self.last = dict(words)
                self._report(True, f"거리 유지 {words[STANDOFF_DM]} mm(DM110) · 주행 속도 "
                                   f"{words[SPEED_DM]} mm/s(DM106)")
            except (OSError, ValueError) as exc:
                self._report(False, f"PLC {host}:{port} — {exc}")
            finally:
                self._busy.release()

        if wait:
            run()
        else:
            threading.Thread(target=run, name="plc-preset", daemon=True).start()
        return True

    def _report(self, ok: bool, text: str) -> None:
        if self.done is not None:
            self.done(ok, text)
