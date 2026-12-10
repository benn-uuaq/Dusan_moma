"""차량 PLC 에 거리 유지(DM110 GUIDE_OFFSET_DIST)를 미리 써 두고 지킨다 (2026-12-10).

차량이 혼자(AGV 쪽에서) 곡판 ALIGN 을 하려면 PLC 에 GUIDE_OFFSET_DIST(DM110, 850 mm)가 이미 들어 있어야
한다. AGV 제어 노드(AGV 담당 소유)는 이 값을 주행 작업(SetJob + RUN) · RCS 가 시킨 ALIGN 중에만 쓰고,
값만 미리 쓰는 명령이 없다. 그래서 RCS 가 로봇 레지스터처럼 **저장된 값을 PLC 에 직접 쓴다**(Keyence 상위
링크, 노드와 같은 포트 8501 의 두 번째 연결). 주행 명령은 지금처럼 SetJob 에 실린 값을 쓴다.

**TARGET SPEED(DM106)는 쓰지 않는다**(2026-12-10 사용자, 한때 100 을 썼다가 되돌림) — 0 이 아닌 값은 「그 속도로
굴러라」로 읽힐 수 있어, RCS 첫 시작을 포함해 주행 명령 밖에서는 건드리지 않는다(AGV 노드가 PLC 에 붙을 때 ·
멈출 때 0 을 쓴다). DM103(COMMAND)도 건드리지 않는다.

한 번에: PLC 값을 읽고(RD) → 다르면 쓰고(WR) → 다시 읽어 확인한다. RCS 는 이걸 주기적으로 돌려 PLC 에
실제로 든 값을 화면에 보인다. AGV 조작 패널 「PLC 전체 DM」의 PC > PLC 송신 칸은 그 노드가 쓴 값만 보여
(노드는 DM100 이후를 되읽지 않는다) RCS 가 쓴 DM110 은 거기 「—」로 남는다 — PLC 안의 값은 그대로다.
"""

from __future__ import annotations

import socket
import threading
from typing import Callable

STANDOFF_DM = 110
TIMEOUT_S = 1.0


def preset_words(standoff_mm: float) -> dict[int, int]:
    """쓸 워드 — DM110 UINT mm 하나. 주행 속도(DM106)는 주행 명령 밖에서 건드리지 않는다."""
    standoff = int(round(float(standoff_mm)))
    if not 0 <= standoff <= 65535:
        raise ValueError(f"거리 유지 {standoff} mm 가 PLC 범위(0~65535) 밖입니다")
    return {STANDOFF_DM: standoff}


def _ask(sock: socket.socket, request: str) -> str:
    sock.sendall((request + "\r").encode("ascii"))
    reply = bytearray()
    while b"\r\n" not in reply:
        chunk = sock.recv(64)
        if not chunk:
            raise ConnectionError("PLC 가 연결을 끊었습니다")
        reply.extend(chunk)
        if len(reply) > 256:
            raise ValueError("PLC 응답이 너무 깁니다")
    return bytes(reply).split(b"\r\n", 1)[0].decode("ascii", "replace").strip()


def _read(sock: socket.socket, address: int) -> int:
    answer = _ask(sock, f"RD DM{address}.U")
    if not answer.isdigit():
        raise ValueError(f"PLC 가 DM{address} 읽기를 거절했습니다({answer})")
    return int(answer)


def sync_words(host: str, port: int, words: dict[int, int],
               timeout: float = TIMEOUT_S) -> tuple[dict[int, int], bool, dict[int, int]]:
    """읽고 → 다르면 쓰고 → 다시 읽는다. (쓰기 전 값, 썼는지, 확인한 값). 실패하면 OSError / ValueError."""
    with socket.create_connection((host, int(port)), timeout=timeout) as sock:
        sock.settimeout(timeout)
        before = {address: _read(sock, address) for address in words}
        wrote = False
        for address, value in words.items():
            if before[address] != value:
                answer = _ask(sock, f"WR DM{address} {value}")
                if answer != "OK":
                    raise ValueError(f"PLC 가 DM{address} 쓰기를 거절했습니다({answer})")
                wrote = True
        after = {address: _read(sock, address) for address in words} if wrote else dict(before)
    return before, wrote, after


def write_words(host: str, port: int, words: dict[int, int], timeout: float = TIMEOUT_S) -> None:
    """예전 이름 — 읽고 맞춘다."""
    sync_words(host, port, words, timeout)


class PlcPreset:
    """백그라운드에서 한 번 맞추고 결과를 `done(성공, 글, 썼는지)` 로 알린다(UI 를 막지 않는다)."""

    def __init__(self, done: Callable[[bool, str, bool], None] | None = None,
                 syncer: Callable[..., tuple[dict[int, int], bool, dict[int, int]]] = sync_words) -> None:
        self.done = done
        self.syncer = syncer
        #: 마지막으로 PLC 에서 확인한 값 {DM: 값} — 못 읽었으면 None.
        self.last: dict[int, int] | None = None
        self._busy = threading.Lock()

    def send(self, host: str, port: int, standoff_mm: float, wait: bool = False) -> bool:
        try:
            words = preset_words(standoff_mm)
        except ValueError as exc:
            self._report(False, str(exc), False)
            return False
        if not self._busy.acquire(blocking=False):
            return False                      # 앞의 것이 아직 — 다음 계기에 다시 한다

        def run() -> None:
            try:
                _before, wrote, after = self.syncer(host, port, words)
                self.last = dict(after)
                if after != words:
                    self._report(False, f"PLC {host}:{port} — 써도 값이 다릅니다: {describe(after)}", wrote)
                else:
                    self._report(True, describe(after), wrote)
            except (OSError, ValueError) as exc:
                self.last = None
                self._report(False, f"PLC {host}:{port} — {exc}", False)
            finally:
                self._busy.release()

        if wait:
            run()
        else:
            threading.Thread(target=run, name="plc-preset", daemon=True).start()
        return True

    def _report(self, ok: bool, text: str, wrote: bool) -> None:
        if self.done is not None:
            self.done(ok, text, wrote)


def describe(values: dict[int, int]) -> str:
    return f"거리 유지 {values.get(STANDOFF_DM, '?')} mm(DM110)"
