"""모의기 안의 PLC 포트 — 127.0.0.1:8501 에서 실제 PLC(Keyence 상위 링크)처럼 **읽기에만** 답한다(2026-12-30).

RCS 연결 설정의 「PLC 포트 확인」을 실제 PLC 없이 해 보는 데 쓴다(「차량 모의기로 임시 연결」). 값은 모의 차량의 지금
상태다. 쓰기는 E4(쓰기 금지)로 거절한다 — 모의기는 AGV 노드까지 대신하므로 명령은 /vehicle/* 로만 받는다. AGV 제어
노드를 붙여 PLC 명령까지 시험하려면 가상 PLC(ros2 run steer_agv_test_plc test_plc_ui)를 쓴다.
"""

from __future__ import annotations

import re
import socketserver
import threading
from typing import Callable

HOST, PORT, WORDS = "127.0.0.1", 8501, 131
_READ = re.compile(rb"(RD|RDS) DM(\d{1,3})(?:\.U)?(?: (\d{1,3}))?")


def answer(request: bytes, words: list[int]) -> bytes:
    if request.startswith((b"WR ", b"WRS ")):
        return b"E4"
    match = _READ.fullmatch(request.strip())
    if not match or (match[1] == b"RDS") != (match[3] is not None):
        return b"E0"
    start, count = int(match[2]), int(match[3] or 1)
    if count < 1 or start + count > len(words):
        return b"E1"
    return b" ".join(b"%05d" % (w & 0xFFFF) for w in words[start:start + count])


class PlcPort:
    """켜고 끌 수 있는 PLC 포트. `words` 는 지금 DM 값을 돌려주는 함수다."""

    def __init__(self, port: int, words: Callable[[], list[int]]) -> None:
        self.port, self.words = int(port), words
        self.error = ""
        self._server: socketserver.ThreadingTCPServer | None = None
        self._open: set = set()

    @property
    def listening(self) -> bool:
        return self._server is not None

    def start(self) -> bool:
        if self._server is not None:
            return True
        port = self

        class Handler(socketserver.StreamRequestHandler):
            def handle(self) -> None:
                port._open.add(self.connection)
                buffer = b""
                try:
                    while chunk := self.connection.recv(512):
                        buffer += chunk
                        while b"\r" in buffer:
                            line, buffer = buffer.split(b"\r", 1)
                            self.connection.sendall(answer(line.strip(b"\n"), port.words()) + b"\r\n")
                        if len(buffer) > 2048:
                            return
                except OSError:
                    pass
                finally:
                    port._open.discard(self.connection)

        class Server(socketserver.ThreadingTCPServer):
            allow_reuse_address = True
            daemon_threads = True
            block_on_close = False

        try:
            self._server = Server((HOST, self.port), Handler)
        except OSError as exc:
            self.error = str(exc)
            return False
        self.port, self.error = self._server.server_address[1], ""
        threading.Thread(target=self._server.serve_forever, kwargs={"poll_interval": 0.1},
                         name="sim-plc-port", daemon=True).start()
        return True

    def stop(self) -> None:
        """포트를 닫고 붙어 있던 연결도 끊는다 — PLC 전원이 꺼진 것처럼."""
        server, self._server = self._server, None
        if server is None:
            return
        server.shutdown()
        server.server_close()
        for conn in list(self._open):
            try:
                conn.shutdown(2)
            except OSError:
                pass
