import socket
import struct
from dataclasses import replace
from math import degrees
from time import monotonic, sleep
from unittest.mock import MagicMock, Mock

import pytest

from steer_agv_controller_py.cpu_temperature import UNAVAILABLE, read_cpu_temperature_word

from steer_agv_controller_py.plc_client import OutriggerRequest, PlcClient, PlcCodec, PlcSnapshot, stopped_words


def test_fast_feedback_uses_low_word_first_and_signed_steering():
    words = [0] * 40
    words[5:7] = struct.unpack("<HH", struct.pack("<i", 1250))
    words[13:15] = struct.unpack("<HH", struct.pack("<i", -250))
    words[21:25] = [65526, 250, 0, 65535]
    words[29] = 65536 - 1234
    words[32] = 65536 - 50
    sample = PlcCodec.decode_fast_data(tuple(words))
    wheel = sample.wheels[0]
    assert wheel.distance_m == 1.25
    assert wheel.speed_mps == -0.25
    assert [degrees(w.angle_rad) for w in sample.wheels] == pytest.approx([-0.10, 2.50, 0, -0.01])
    assert degrees(sample.guide_error_rad) == pytest.approx(-12.34)
    assert sample.feedback_speed_mmps == -50
    assert not sample.auto_ready


@pytest.mark.parametrize("response", [b"E0", b"1", b"1 65536", b"000000 1"])
def test_invalid_word_response_is_rejected(response):
    with pytest.raises(ValueError):
        PlcCodec.parse_words(response, 2)


def test_command_finish_and_state_only_error():
    assert PlcCodec.build_write_request(103, 32) == b"WR DM103 32\r"
    with pytest.raises(ValueError):
        PlcCodec.build_write_request(103, 8)


def test_cpu_temperature_sensor_selection_and_missing_data(tmp_path):
    for i, (name, label, value) in enumerate([
            ("nvme", "Composite", "90000"), ("k10temp", "Tctl", "48125"),
            ("coretemp", "Package id 0", "52750")]):
        device = tmp_path / "hwmon" / f"hwmon{i}"
        device.mkdir(parents=True)
        (device / "name").write_text(name)
        (device / "temp1_label").write_text(label)
        (device / "temp1_input").write_text(value)
    assert read_cpu_temperature_word(tmp_path) == 528
    (tmp_path / "hwmon/hwmon2/temp1_input").unlink()
    assert read_cpu_temperature_word(tmp_path) == 481
    (tmp_path / "hwmon/hwmon1/temp1_input").write_text("bad")
    assert read_cpu_temperature_word(tmp_path) == UNAVAILABLE
    zone = tmp_path / "thermal/thermal_zone0"
    zone.mkdir(parents=True)
    (zone / "type").write_text("cpu-thermal")
    (zone / "temp").write_text("53000")
    assert read_cpu_temperature_word(tmp_path) == 530


def test_heartbeat_wrap_and_stale_temperature_share_one_ack():
    client = PlcClient("mock", 8501, 0.2, 1.0, writes_enabled=True)
    client._life = 65535
    client._cpu_sample = (10.0, 523)
    connection = Mock()
    connection.recv.side_effect = [b"OK\r\n", b"E1\r\n"]
    client._write_life(connection, 11.0)
    connection.sendall.assert_called_with(b"WRS DM100.U 2 0 523\r")
    assert client.register_feedback()[1] == {100: (0, "OK"), 101: (523, "OK")}
    with pytest.raises(ValueError, match="PLC rejected write"):
        client._write_life(connection, 13.1)
    connection.sendall.assert_called_with(b"WRS DM100.U 2 1 65535\r")
    assert client.register_feedback()[1] == {100: (1, "E1"), 101: (UNAVAILABLE, "E1")}


def test_running_speed_is_written_only_on_change(monkeypatch):
    # 같은 속도를 여러 주기 제출해도 정속·감속·정지 값은 각각 한 번만 쓴다.
    now = 0.0
    client = PlcClient("mock", 8501, 0.2, 1.0, fast_period=0.003, writes_enabled=True)
    writes = []
    run = {**stopped_words(), 103: 1, 106: 200, 109: 5}
    publish = client._publish

    def read(connection, address, count):
        words = [0] * count
        if address == 0:
            words[1] = 2
            words[2] = int(0.005 < now < 0.054)
            words[31] = 1
        return tuple(words)

    def publish_and_submit(sample):
        publish(sample)
        words = {**run, 106: 150} if now >= 0.030 else run
        client.submit(client.take_latest_snapshot(), words if now < 0.050 else stopped_words())

    def wait(delay):
        nonlocal now
        assert delay > 0
        now += delay
        if now >= 0.080:
            client._stop.set()

    monkeypatch.setattr("steer_agv_controller_py.plc_client.monotonic", lambda: now)
    monkeypatch.setattr(client, "_read_words", read)
    monkeypatch.setattr(client, "_publish", publish_and_submit)
    monkeypatch.setattr(client, "_write", lambda conn, addr, word: writes.append((now, addr, word)))
    monkeypatch.setattr(client._stop, "wait", wait)
    client._poll(None, 1)

    speeds = [(t, w) for t, a, w in writes if a == 106]
    assert [w for t, w in speeds] == [200, 150, 0]
    stop_at, = [t for t, w in speeds if w == 0]
    assert .050 <= stop_at < .056
    assert [a for t, a, w in writes if t == stop_at][:2] == [103, 106]
    assert [w for t, a, w in writes if a == 109] == [5, 0]


def test_dm031_stop_discards_queued_run_and_ready_does_not_restart(monkeypatch):
    client = PlcClient("mock", 8501, 0.2, 1.0, writes_enabled=True)
    feedback = [0] * 40
    feedback[1], feedback[31] = 2, 1
    fast = PlcCodec.decode_fast_data(tuple(feedback))
    slow = PlcCodec.decode_slow_data(tuple([0] * 50))
    client._publish(PlcSnapshot(connected=True, fast=fast, slow=slow))
    ready = client.take_latest_snapshot()
    run = {**stopped_words(), 103: 1, 106: 100}
    client.submit(ready, run)
    cache = dict(run)  # PLC에 이미 RUN이 쓰인 상황
    writes = []
    monkeypatch.setattr(client, "_write", lambda connection, address, word: writes.append((address, word)))

    client._publish(replace(ready, fast=replace(fast, auto_ready=False)))
    stopped = client.take_latest_snapshot()
    assert stopped.interlock_epoch > ready.interlock_epoch
    client.submit(stopped, run)  # 늦은 제어 스캔도 중립 출력으로 강제한다.
    client._flush_one(None, cache, float("inf"))
    assert writes[:2] == [(103, 0), (106, 0)]
    assert client._desired[2][103] == client._desired[2][106] == 0

    client._publish(replace(stopped, fast=fast))
    client._flush_one(None, cache, float("inf"))
    assert not any(value == 1 for address, value in writes if address == 103)


@pytest.mark.parametrize("hold_from", [1, 0])  # 0 = 가이드 정렬을 마친 STOP
def test_arrival_hold_survives_outrig_before_plc_hold(monkeypatch, hold_from):
    client = PlcClient("mock", 8501, 0.2, 1.0, writes_enabled=True)
    fast = replace(PlcCodec.decode_fast_data((0,) * 40), mode=2, state=hold_from, auto_ready=True)
    sample = PlcSnapshot(1, True, fast, PlcCodec.decode_slow_data((0,) * 50))
    client._publish(sample)
    running = client.take_latest_snapshot()
    cache = {**stopped_words(), 103: hold_from}
    hold = {**stopped_words(), 103: 2}
    write = Mock()
    monkeypatch.setattr(client, "_write", write)
    client.submit(running, hold)
    client._flush_one(None, cache, float("inf"))

    # PLC 통신 스레드가 ROS 제어 스캔보다 먼저 DM025=1을 읽는 순서를 재현한다.
    for state in (hold_from, hold_from, 2):
        client._publish(replace(sample, fast=replace(fast, state=state, outrig=True)))
        client._flush_one(None, cache, float("inf"))
        assert cache == hold
    clamped = client.take_latest_snapshot()
    assert clamped.interlock_epoch == running.interlock_epoch + 1
    client.submit(clamped, hold)
    client._flush_one(None, cache, float("inf"))
    write.assert_called_once_with(None, 103, 2)


@pytest.mark.parametrize("case", [
    "startup", "run", "unacknowledged", "timeout", "stop", "external_stop", "estop",
    "plc_error", "measurement_fault", "obstacle", "mode_change", "interlock_recovery",
])
@pytest.mark.parametrize("hold_from", [1, 0])
def test_outrig_before_hold_does_not_override_stop(monkeypatch, case, hold_from):
    now = 0.0
    monkeypatch.setattr("steer_agv_controller_py.plc_client.monotonic", lambda: now)
    client = PlcClient("mock", 8501, 0.2, 1.0, writes_enabled=True, command_timeout=0.25)
    fast = replace(PlcCodec.decode_fast_data((0,) * 40), mode=2, state=hold_from, auto_ready=True)
    slow = PlcCodec.decode_slow_data((0,) * 50)
    sample = PlcSnapshot(1, True, fast, slow)
    client._publish(sample)
    cache = {**stopped_words(), 103: 2}
    if case in ("run", "unacknowledged"):
        cache.update({103: 1, 106: 100})
    if case != "startup":
        command = {"run": 1, "stop": 0}.get(case, 2)
        client.submit(client.take_latest_snapshot(), {**stopped_words(), 103: command})
    if case == "interlock_recovery":
        client._publish(replace(sample, fast=replace(fast, auto_ready=False)))
    if case == "timeout":
        now = 0.25
    changes = {
        "external_stop": {"auto_ready": False}, "estop": {"estop": True},
        "plc_error": {"error_code": 103}, "measurement_fault": {"lift_height_m": float("nan")},
        "mode_change": {"mode": 0},
    }
    fast = replace(fast, outrig=True, **changes.get(case, {}))
    slow = replace(slow, front_obstacle=int(case == "obstacle"))
    client._publish(replace(sample, fast=fast, slow=slow))
    write = Mock()
    monkeypatch.setattr(client, "_write", write)
    client._flush_one(None, cache, float("inf"))
    assert write.call_args_list[0].args == (None, 103, 0)
    assert cache == stopped_words()


def test_drive_manual_survives_ready_edges_and_stops_on_estop(monkeypatch):
    client = PlcClient("mock", 8501, 0.2, 1.0, writes_enabled=True)
    feedback = [0] * 40
    feedback[1] = 1
    fast = PlcCodec.decode_fast_data(tuple(feedback))
    slow = PlcCodec.decode_slow_data(tuple([0] * 50))
    sample = PlcSnapshot(connected=True, fast=fast, slow=slow)
    client._publish(sample)
    client.submit(client.take_latest_snapshot(), {**stopped_words(), 120: 1}, manual_command=True)
    cache = stopped_words()
    writes = []
    monkeypatch.setattr(client, "_write", lambda conn, addr, value: writes.append((addr, value)))
    for ready in (False, True, False):
        client._publish(replace(sample, fast=replace(fast, auto_ready=ready)))
        client._flush_one(None, cache, float("inf"))
        assert cache[120] == 1
    client._publish(replace(sample, fast=replace(fast, estop=True)))
    client._flush_one(None, cache, float("inf"))
    assert writes == [(120, 1), (120, 0)]


@pytest.mark.parametrize("height_mm, busy, parked", [(0, 0, True), (-1, 0, True), (-12, 0, True), (1, 0, False), (-12, 1, False)])
def test_release_is_allowed_at_or_below_zero(height_mm, busy, parked):
    words = [0] * 40
    words[26], words[27], words[33] = height_mm & 0xFFFF, 0xFFFF if height_mm < 0 else 0, busy
    assert PlcCodec.decode_fast_data(tuple(words)).lift_parked is parked


@pytest.mark.parametrize("change", [{"lift_height_m": 0.001}, {"lift_busy": True}])
def test_release_is_revoked_until_new_request_after_lift_motion(monkeypatch, change):
    client = PlcClient("mock", 8501, 0.2, 1.0, writes_enabled=True)
    fast = PlcCodec.decode_fast_data((0,) * 40)
    slow = PlcCodec.decode_slow_data((0,) * 50)
    client._publish(PlcSnapshot(connected=True, fast=fast, slow=slow))
    parked = client.take_latest_snapshot()
    release = OutriggerRequest(127, parked.lift_departures)
    cache = stopped_words()
    writes = []
    monkeypatch.setattr(client, "_write", lambda conn, addr, word: writes.append((addr, word)))
    client.submit(parked, stopped_words(), manual_command=True, outrigger_request=release)
    client._flush_one(None, cache, float("inf"))

    assert writes == [(127, 1)]
    release = OutriggerRequest(127, parked.lift_departures)
    client.submit(parked, stopped_words(), manual_command=True, outrigger_request=release)
    client._publish(replace(parked, fast=replace(fast, **change)))
    client._flush_one(None, cache, float("inf"))
    client._publish(parked)
    client.submit(parked, stopped_words(), manual_command=True, outrigger_request=release)  # 과거 원점 피드백으로 만든 출력
    client._flush_one(None, cache, float("inf"))
    assert writes == [(127, 1)]

    current = client.take_latest_snapshot()
    fresh = OutriggerRequest(127, current.lift_departures)
    client.submit(current, stopped_words(), manual_command=True, outrigger_request=fresh)
    client._flush_one(None, cache, float("inf"))
    client._flush_one(None, cache, float("inf"))
    assert writes == [(127, 1), (127, 1)]


@pytest.mark.parametrize("address", [126, 127])
def test_outrigger_is_plc_cleared_only(address):
    assert address not in stopped_words()
    with pytest.raises(ValueError):
        PlcCodec.build_write_request(address, 0)
    assert PlcCodec.build_write_request(address, 1) == f"WR DM{address} 1\r".encode()


def test_lift_writes_follow_requests_and_discard_superseded_targets(monkeypatch):
    client = PlcClient("mock", 8501, 0.2, 1., writes_enabled=True)
    feedback = [0] * 40
    feedback[1] = 2  # 자동 모드는 DM124 수동 리프트 기동을 사용하지 않는다.
    feedback[31] = 1
    client._publish(PlcSnapshot(connected=True, fast=PlcCodec.decode_fast_data(tuple(feedback))))
    sample = client.take_latest_snapshot()
    cache = {**stopped_words(), 108: 100}
    words = dict(cache)
    writes = []
    monkeypatch.setattr(client, "_write", lambda connection, address, word: writes.append((address, word)))

    for request in (1, 1, 2, 2):
        client.submit(sample, words, lift_request=request)
    for _ in range(3):
        client._flush_one(None, cache, float("inf"))
    assert writes == [(108, 100), (108, 100)]

    client.submit(sample, words, lift_request=3)
    client.submit(sample, {**words, 108: 200}, lift_request=4)
    client._flush_one(None, cache, float("inf"))
    client.submit(sample, words, lift_request=5)
    client.submit(sample, stopped_words())
    client._flush_one(None, cache, float("inf"))
    assert writes == [(108, 100), (108, 100), (108, 200)]


@pytest.mark.parametrize("cancel_after_height", [False, True])
def test_manual_lift_start_after_height_ack_across_scans(monkeypatch, cancel_after_height):
    client = PlcClient("mock", 8501, 0.2, 1., writes_enabled=True)
    feedback = [0] * 40
    feedback[25] = 1
    feedback[31] = 1
    client._publish(PlcSnapshot(connected=True, fast=PlcCodec.decode_fast_data(tuple(feedback))))
    sample = client.take_latest_snapshot()
    cache = dict(stopped_words())
    writes = []
    now = 1.0

    def write(connection, addr, word):
        nonlocal now
        writes.append((addr, word))
        now += 0.015  # 쓰기 한 번으로 현재 스캔의 10 ms 예산을 소진한다.

    monkeypatch.setattr("steer_agv_controller_py.plc_client.monotonic", lambda: now)
    monkeypatch.setattr(client, "_write", write)
    client.submit(sample, {**cache, 108: 100}, lift_request=1)
    client._flush_one(None, cache, float("inf"))
    assert writes == [(108, 100)]
    if cancel_after_height:
        client.submit(sample, stopped_words())
    client._flush_one(None, cache, float("inf"))
    client._flush_one(None, cache, float("inf"))
    assert writes == ([(108, 100)] if cancel_after_height else [(108, 100), (124, 1)])


def test_worker_reconnects_after_timeout_and_accepts_fragmented_response(monkeypatch):
    first = MagicMock()
    first.__enter__.return_value = first
    first.recv.side_effect = socket.timeout("PLC timed out")
    second = MagicMock()
    second.__enter__.return_value = second
    fast = b" ".join([b"0"] * 40)
    slow = b" ".join([b"2", b"0"] + [b"0"] * 48)
    second.recv.side_effect = [fast + b"\r", b"\n", slow + b"\r\n"]
    connect = Mock(side_effect=[first, second])
    monkeypatch.setattr(socket, "create_connection", connect)

    client = PlcClient("mock", 8501, 0.05, 0.005, fast_period=10.0, slow_period=10.0)
    client.start()
    try:
        deadline = monotonic() + 1.0
        while monotonic() < deadline:
            sample = client.take_latest_snapshot()
            if sample.slow is not None:
                break
            sleep(0.005)
        else:
            pytest.fail(f"no feedback received: {sample}")
        assert sample.generation == 2
        assert sample.connected
        assert sample.slow.obstacle_slow
        assert not sample.slow.obstacle_stop
        assert [call.args[0] for call in second.sendall.call_args_list] == [
            b"RDS DM0.U 40\r", b"RDS DM50.U 50\r",
        ]
    finally:
        client.close()
