"""차량 PLC 미리 쓰기 — 거리 유지 DM110 (2026-12-10).

읽고 → 다르면 쓰고 → 다시 읽어 확인한다. TARGET SPEED(DM106)는 쓰지 않는다 — 주행 명령 밖에서는 0 이어야
한다(0 이 아니면 「그 속도로 굴러라」).
"""

import re
import socket
import threading

import pytest

from smr_operator_ui.services import plc_preset


@pytest.fixture
def fake_plc():
    """상위 링크 대역 — RD/WR 를 받아 DM 값을 들고 있는다. `refuse` 를 주면 WR 에 그 답을 한다."""
    server = socket.socket()
    server.bind(("127.0.0.1", 0))
    server.listen(4)
    dm: dict[int, int] = {}
    got: list[str] = []
    opts = {"refuse": None, "ignore_writes": False}

    def handle(conn):
        with conn:
            buf = b""
            while True:
                try:
                    data = conn.recv(256)
                except OSError:
                    return
                if not data:
                    return
                buf += data
                while b"\r" in buf:
                    line, buf = buf.split(b"\r", 1)
                    text = line.decode()
                    got.append(text)
                    if m := re.fullmatch(r"RD DM(\d+)\.U", text):
                        conn.sendall(b"%05d\r\n" % dm.get(int(m[1]), 0))
                    elif m := re.fullmatch(r"WR DM(\d+) (\d+)", text):
                        if opts["refuse"]:
                            conn.sendall(opts["refuse"] + b"\r\n")
                        else:
                            if not opts["ignore_writes"]:
                                dm[int(m[1])] = int(m[2])
                            conn.sendall(b"OK\r\n")
                    else:
                        conn.sendall(b"E0\r\n")

    def serve():
        while True:
            try:
                conn, _ = server.accept()
            except OSError:
                return
            threading.Thread(target=handle, args=(conn,), daemon=True).start()

    threading.Thread(target=serve, daemon=True).start()
    yield server.getsockname()[1], dm, got, opts
    server.close()


def _run(port, standoff=850):
    results = []
    preset = plc_preset.PlcPreset(done=lambda ok, text, wrote: results.append((ok, text, wrote)))
    preset.send("127.0.0.1", port, standoff, wait=True)
    return preset, results


def test_only_the_standoff_is_preset_never_the_target_speed():
    assert plc_preset.preset_words(850.4) == {110: 850}
    with pytest.raises(ValueError):
        plc_preset.preset_words(-1)


def test_reads_writes_what_differs_and_reads_back(fake_plc):
    port, dm, got, _opts = fake_plc
    preset, results = _run(port)
    assert got == ["RD DM110.U", "WR DM110 850", "RD DM110.U"]
    assert results == [(True, "거리 유지 850 mm(DM110)", True)]
    assert preset.last == {110: 850}
    assert not any(line.startswith(("WR DM103", "WR DM106")) for line in got), \
        "COMMAND · TARGET SPEED 는 건드리지 않는다 — 주행 명령 밖에서 속도는 0 이어야 한다"


def test_target_speed_in_the_plc_is_left_alone(fake_plc):
    port, dm, got, _opts = fake_plc
    dm.update({106: 0, 110: 0})
    _run(port)
    assert dm[106] == 0 and dm[110] == 850 and not any("DM106" in line for line in got)


def test_values_already_in_the_plc_are_not_written_again(fake_plc):
    port, dm, got, _opts = fake_plc
    dm.update({110: 850})
    _preset, results = _run(port)
    assert got == ["RD DM110.U"]
    assert results[0][0] and results[0][2] is False


def test_plc_refusal_is_reported(fake_plc):
    port, _dm, _got, opts = fake_plc
    opts["refuse"] = b"E1"
    preset, results = _run(port)
    assert results == [(False, f"PLC 127.0.0.1:{port} — PLC 가 DM110 쓰기를 거절했습니다(E1)", False)]
    assert preset.last is None


def test_write_that_does_not_stick_is_reported(fake_plc):
    port, _dm, _got, opts = fake_plc
    opts["ignore_writes"] = True
    _preset, results = _run(port)
    assert results[0][0] is False and "써도 값이 다릅니다" in results[0][1]


def test_unreachable_plc_is_reported():
    sock = socket.socket()
    sock.bind(("127.0.0.1", 0))
    port = sock.getsockname()[1]
    sock.close()                                  # 아무도 안 듣는 포트
    _preset, results = _run(port)
    assert [r[0] for r in results] == [False]
