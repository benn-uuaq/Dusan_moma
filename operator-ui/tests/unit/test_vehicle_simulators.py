"""차량 모의기(vehicle_sim)의 PLC 포트 · ROS 환경, 가상 PLC(steer_agv_test_plc)의 동작 모델 (2026-12-30)."""

import json
import os
import socket
import sys
import time
from pathlib import Path

import pytest

WS = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(WS / "src/vehicle_sim"))
sys.path.insert(0, str(WS / "src/agv_controller/steer_agv/steer_agv_test_plc/scripts"))

from smr_operator_ui.services.link_probe import probe_tcp  # noqa: E402
from vehicle_sim import rcs_env  # noqa: E402
from vehicle_sim.plc_port import PlcPort, answer  # noqa: E402
from virtual_plc import AUTO, COBOT_MANUAL, DRIVE_MANUAL, PlcServer, Registers  # noqa: E402


# ---- vehicle_sim ------------------------------------------------------------------------------
def test_environment_matches_the_rcs(monkeypatch, tmp_path) -> None:
    """설정 파일 없이 뜨면 WSL 에서 RCS 가 모의기를 못 본다 — 도메인이 같아도 토픽이 하나도 안 보였다."""
    settings = tmp_path / "settings.json"
    settings.write_text(json.dumps({"connection": {"ROS 도메인 ID": "85"}}), encoding="utf-8")
    monkeypatch.setenv("SMR_SETTINGS_FILE", str(settings))
    for name in (rcs_env.PROFILE_ENV, "ROS_DOMAIN_ID", "RMW_IMPLEMENTATION"):
        monkeypatch.delenv(name, raising=False)
    assert rcs_env.apply_rcs_environment() == []
    assert Path(os.environ[rcs_env.PROFILE_ENV]).is_file() and os.environ["ROS_DOMAIN_ID"] == "85"

    monkeypatch.setenv("ROS_DOMAIN_ID", "86")            # 셸 값은 바꾸지 않고 다르다고만 알린다
    notes = rcs_env.apply_rcs_environment()
    assert os.environ["ROS_DOMAIN_ID"] == "86" and "RCS 85" in notes[0]


def test_plc_port_answers_reads_and_refuses_writes() -> None:
    words = list(range(131))
    assert answer(b"RDS DM000.U 3", words) == b"00000 00001 00002"
    assert answer(b"RD DM031", words) == b"00031"
    assert answer(b"RDS DM129.U 3", words) == b"E1"
    assert answer(b"WR DM103.U 1", words) == b"E4" and answer(b"hello", words) == b"E0"

    port = PlcPort(0, lambda: words)
    assert port.start() and port.listening
    assert probe_tcp("127.0.0.1", port.port).ok, "RCS 「PLC 포트 확인」이 열림으로 본다"
    with socket.create_connection(("127.0.0.1", port.port), timeout=2) as conn:
        conn.sendall(b"RD DM001.U\rRD DM0")              # 두 번에 나뉜 요청
        assert conn.recv(64) == b"00001\r\n"
        conn.sendall(b"02.U\r")
        assert conn.recv(64) == b"00002\r\n"
        other = PlcPort(port.port, lambda: words)
        assert not other.start() and other.error, "이미 쓰는 포트면 까닭을 남긴다"
        port.stop()
        assert conn.recv(64) == b"", "PLC 가 끊기면 붙어 있던 연결도 끊긴다"
    assert not probe_tcp("127.0.0.1", port.port).ok


# ---- 가상 PLC ------------------------------------------------------------------------------------
@pytest.fixture
def plc(monkeypatch):
    import virtual_plc

    clock = [1_000_000_000]
    monkeypatch.setattr(virtual_plc, "monotonic_ns", lambda: clock[0])
    bank = Registers()

    def after(seconds: float, step: float = 0.01) -> None:
        for _ in range(round(seconds / step)):
            clock[0] += round(step * 1e9)
            bank.tick()

    bank.after = after
    return bank


def _write(plc, address, value) -> None:
    assert plc.reply(b"WR DM%03d.U %d" % (address, value & 0xFFFF)) == b"OK"


def test_virtual_plc_starts_ready_for_automatic_work(plc) -> None:
    """예전에는 DM031 이 0 으로 떠서 RCS 가 「운전 준비 안 됨」으로 자동 명령을 모두 거절했다."""
    assert plc.words[1] == AUTO and plc.words[31] == 1 and plc.words[60] == 900
    assert "시스템 모드 자동 · 운전 준비 됨" in plc.summary()


def test_virtual_plc_lift_follows_the_target_only_when_held(plc) -> None:
    _write(plc, 112, 100)
    _write(plc, 108, 500)
    plc.after(1)
    assert plc.lift_mm == 0, "HOLD 가 아니면 안 움직인다"
    _write(plc, 103, 2)
    assert plc.words[2] == 0 or plc.words[2] == 2
    plc.after(0.1)
    assert plc.words[2] == 2 and plc.words[25] == 1
    _write(plc, 108, 500)
    plc.after(2)
    assert plc.words[33] == 1 and 190 <= plc.lift_mm <= 210
    _write(plc, 108, round(plc.lift_mm))                 # 정지 = 지금 높이를 목표로
    plc.after(1)
    assert plc.words[33] == 0 and plc.lift_mm <= 210
    _write(plc, 108, 500)
    plc.after(3.5)
    assert plc.words[26] == 500 and plc.words[27] == 0 and plc.words[33] == 0, "높이는 DINT mm"


def test_virtual_plc_manual_commands(plc) -> None:
    plc.set_mode(COBOT_MANUAL)
    _write(plc, 126, 1)
    assert plc.words[25] == 1 and plc.words[126] == 0
    _write(plc, 108, 100)
    plc.after(0.5)
    assert plc.lift_mm == 0, "수동 리프트는 DM124 로 기동한다"
    _write(plc, 124, 1)
    plc.after(1)
    assert plc.lift_mm > 0 and plc.words[124] == 1
    _write(plc, 127, 1)
    assert plc.words[25] == 1, "리프트가 올라가 있으면 아웃트리거를 풀지 않는다"
    plc.after(1.5)
    assert plc.words[26] == 100 and plc.words[124] == 0
    _write(plc, 108, 0)
    _write(plc, 124, 1)
    plc.after(3)
    _write(plc, 127, 1)
    assert plc.words[25] == 0

    plc.set_mode(DRIVE_MANUAL)
    _write(plc, 120, 1)
    plc.after(1)
    assert 95 <= plc.words[5] <= 105
    _write(plc, 120, 0)
    _write(plc, 122, 1)
    plc.after(0.1)
    assert plc.words[21] == 9000 and plc.words[23] == (-9000 & 0xFFFF)


def test_virtual_plc_answers_from_its_own_thread() -> None:
    """화면과 상관없이 답한다 — 한 스레드로 돌 때는 창이 늦으면 0.2 초를 넘겨 AGV 노드가 701 을 냈다(2026-12-30)."""
    bank = Registers()
    server = PlcServer(bank, 0)
    try:
        with socket.create_connection(("127.0.0.1", server.port), timeout=1) as conn:
            conn.sendall(b"WR DM103.U 1\rRDS DM001.U 1\r")
            got = b""
            while got.count(b"\r\n") < 2:
                got += conn.recv(64)
            assert got == b"OK\r\n00002\r\n" and len(server.connections) == 1
        deadline = time.monotonic() + 2
        while bank.words[103] and time.monotonic() < deadline:
            time.sleep(0.01)
        assert bank.words[103] == 0, "연결이 끊기면 주행 지령을 지운다"
    finally:
        server.close()
    assert not probe_tcp("127.0.0.1", server.port).ok


def test_virtual_plc_guide_align_initialize_and_stops(plc) -> None:
    _write(plc, 130, 1)
    assert plc.words[130] == plc.words[35] == 0
    plc.after(2)
    assert plc.words[35] == 1, "도착 정렬이 저절로 끝난다(DM035)"
    plc.auto_guide = False
    _write(plc, 130, 1)
    plc.after(3)
    assert plc.words[35] == 0

    _write(plc, 105, 1)
    assert plc.words[2] == 16
    plc.after(2.5)
    assert plc.words[2] == 0

    _write(plc, 106, 100)
    _write(plc, 103, 1)
    plc.after(0.5)
    assert plc.words[2] == 1
    plc.set_auto_ready(False)
    plc.after(0.1)
    assert plc.words[2] == 0 and plc.words[32] == 0, "스톱이면 선다"
    plc.set_auto_ready(True)
    plc.set_error(101)
    assert plc.words[2] == 8
    plc.after(0.5)
    assert plc.words[32] == 0
    plc.set_error(0)
    assert plc.words[2] == 0
