"""차량 PLC 미리 쓰기 — 거리 유지 DM110 · 주행 속도 DM106 (2026-12-10)."""

import socket
import threading

import pytest

from smr_operator_ui.services import plc_preset


@pytest.fixture
def fake_plc():
    """상위 링크 대역 — 받은 요청을 모으고 OK(또는 정한 답)를 돌려준다."""
    server = socket.socket()
    server.bind(("127.0.0.1", 0))
    server.listen(2)
    got: list[str] = []
    answer = {"text": b"OK\r\n"}

    def serve():
        try:
            conn, _ = server.accept()
        except OSError:
            return
        with conn:
            buf = b""
            while True:
                data = conn.recv(256)
                if not data:
                    return
                buf += data
                while b"\r" in buf:
                    line, buf = buf.split(b"\r", 1)
                    got.append(line.decode())
                    conn.sendall(answer["text"])

    thread = threading.Thread(target=serve, daemon=True)
    thread.start()
    yield server.getsockname()[1], got, answer
    server.close()


def test_words_are_standoff_mm_and_speed_mm_s():
    assert plc_preset.preset_words(850, 100.4) == {110: 850, 106: 100}
    with pytest.raises(ValueError):
        plc_preset.preset_words(850, 40000)
    with pytest.raises(ValueError):
        plc_preset.preset_words(-1, 100)


def test_writes_dm110_and_dm106_only(fake_plc):
    port, got, _answer = fake_plc
    results = []
    preset = plc_preset.PlcPreset(done=lambda ok, text: results.append((ok, text)))
    assert preset.send("127.0.0.1", port, 850, 100, wait=True)
    assert got == ["WR DM110 850", "WR DM106 100"], "DM103(COMMAND) 은 건드리지 않는다"
    assert results[0][0] and "850" in results[0][1] and preset.last == {110: 850, 106: 100}


def test_plc_refusal_is_reported(fake_plc):
    port, _got, answer = fake_plc
    answer["text"] = b"E1\r\n"
    results = []
    preset = plc_preset.PlcPreset(done=lambda ok, text: results.append((ok, text)))
    preset.send("127.0.0.1", port, 850, 100, wait=True)
    assert results == [(False, f"PLC 127.0.0.1:{port} — PLC 가 DM110 쓰기를 거절했습니다(E1)")]


def test_unreachable_plc_is_reported():
    sock = socket.socket()
    sock.bind(("127.0.0.1", 0))
    port = sock.getsockname()[1]
    sock.close()                                  # 아무도 안 듣는 포트
    results = []
    plc_preset.PlcPreset(done=lambda ok, text: results.append(ok)).send("127.0.0.1", port, 850, 100, wait=True)
    assert results == [False]
