"""로봇이 RUNNING 이 되면 DO4 를 켜 PLC 가 안전정지를 걸게 하고, 걸리면 끈다(2026-12-22)."""

import pytest

from smr_operator_ui import robot_boot
from smr_operator_ui.app import OperatorWindow
from smr_operator_ui.robot_boot import SafeguardHandover


class Clock:
    now = 100.0

    def monotonic(self) -> float:
        return self.now


@pytest.fixture
def rig(qtbot, monkeypatch):
    clock = Clock()
    monkeypatch.setattr(robot_boot, "time", clock)
    sent, warned = [], []
    handover = SafeguardHandover(lambda index, on: sent.append((index, on)))
    handover._timer.stop()                            # 시간은 시험이 돌린다
    handover.not_engaged.connect(lambda: warned.append(1))

    def later(seconds: float) -> None:
        clock.now += seconds
        handover._step()
    handover.on_connected(True)
    handover.on_digital_out(0)
    return handover, sent, warned, later


def _running(handover) -> None:
    handover.on_mode(7)
    handover.on_primary_mode(7)


def test_do4_goes_on_after_running_and_off_when_the_plc_stops_the_robot(rig) -> None:
    handover, sent, warned, later = rig
    handover.on_safety_mode(1)
    handover.on_mode(5)
    handover.on_primary_mode(5)
    later(5)
    assert sent == [], "브레이크 해제 전(IDLE)에는 켜지 않는다"
    _running(handover)
    assert sent == [], "RUNNING 이 잠깐 이어지는지 본다"
    later(1.1)
    assert sent == [(4, True)]
    handover.on_digital_out(1 << 4)
    later(2)
    assert sent == [(4, True)], "켜진 것을 확인했으면 다시 보내지 않는다"
    handover.on_safety_mode(12)
    assert sent == [(4, True), (4, False)]
    handover.on_digital_out(0)
    assert handover.state == "done" and warned == []
    handover.on_safety_mode(1)                        # 아웃트리거 고정 — 풀림
    later(10)
    assert len(sent) == 2, "넘겨주기는 RCS 를 켠 뒤 한 번만 한다"


def test_writes_are_repeated_until_the_output_reads_back(rig) -> None:
    handover, sent, _warned, later = rig
    handover.on_safety_mode(1)
    _running(handover)
    later(1.1)
    later(1)
    assert sent == [(4, True)]
    later(3)
    assert sent == [(4, True)] * 2
    handover.on_digital_out(1 << 4)
    handover.on_safety_mode(12)
    later(3.1)
    assert sent[2:] == [(4, False)] * 2 and handover.state == "turn_off"


def test_do4_is_not_held_until_the_stop(rig) -> None:
    """안 걸려도 3 초 뒤에는 끈다(2026-12-22 사용자) — 알리고, 다음에 풀릴 때 다시 한다."""
    handover, sent, warned, later = rig
    up = {"on": True}
    handover._handover_ready = lambda: up["on"]
    handover.on_safety_mode(1)
    _running(handover)
    later(1.1)
    handover.on_digital_out(1 << 4)
    later(2.5)
    assert sent == [(4, True)] and warned == []
    later(0.6)
    assert sent == [(4, True), (4, False)] and warned == [1]
    handover.on_digital_out(0)
    later(60)
    assert len(sent) == 2 and warned == [1], "풀려 있는 동안 되풀이해 켜지 않는다"
    up["on"] = False
    later(1)
    up["on"] = True
    later(1)
    later(1.1)
    assert sent[2:] == [(4, True)]


def test_gives_up_when_do4_never_reads_back(rig) -> None:
    handover, sent, warned, later = rig
    handover.on_safety_mode(1)
    _running(handover)
    later(1.1)
    for _ in range(4):
        later(3)
    assert sent[-1] == (4, False) and warned == [1]


def test_estop_and_collision_do_not_count_as_the_plc_answer(rig) -> None:
    handover, sent, _warned, later = rig
    handover.on_safety_mode(1)
    _running(handover)
    later(1.1)
    handover.on_digital_out(1 << 4)
    for mode in (7, 3):
        handover.on_safety_mode(mode)
        later(1)
    assert sent == [(4, True)]


def test_not_turned_on_while_the_robot_is_in_another_stop(rig) -> None:
    handover, sent, _warned, later = rig
    handover.on_safety_mode(3)
    _running(handover)
    later(5)
    assert sent == []
    handover.on_safety_mode(1)
    assert sent == [(4, True)]


@pytest.mark.parametrize("left_on", [False, True])
def test_rcs_restart_with_the_safeguard_already_on(rig, left_on) -> None:
    """RCS 만 다시 켰다 — PLC 가 이미 걸고 있으면 켜지 않는다. 켜진 채 남은 DO4 는 끈다."""
    handover, sent, _warned, later = rig
    handover.on_digital_out(1 << 4 if left_on else 0)
    handover.on_safety_mode(12)
    _running(handover)
    later(1.1)
    assert sent == ([(4, False)] if left_on else [])
    handover.on_digital_out(0)
    later(0.5)
    assert handover.state == "done" and len(sent) == left_on


def test_a_short_disconnect_does_not_lose_the_last_values(rig) -> None:
    handover, sent, _warned, later = rig
    handover.on_safety_mode(1)
    _running(handover)
    later(1.1)
    handover.on_digital_out(1 << 4)
    handover.on_connected(False)
    later(20)
    assert sent == [(4, True)], "끊긴 동안에는 보내지 않는다"
    handover.on_connected(True)                       # 같은 값은 다시 알려 오지 않는다
    assert sent == [(4, True), (4, False)], "켜 둘 시간이 지났다 — 붙자마자 끈다"
    handover.on_digital_out(0)
    handover.on_safety_mode(12)
    later(0.1)
    later(1.1)
    assert len(sent) == 2 and handover.state == "done", "PLC 가 걸었으면 넘겨주기는 끝이다"


def test_window_sends_do4_through_the_robot_node(qtbot) -> None:
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    sent, said = [], []
    window.ros_status.send_digital_out = lambda index, on: sent.append((index, on)) or True
    window.main_screen.activity_shown.connect(said.append)
    window._start_safeguard_handover()
    window.safeguard_handover.SETTLE_S = 0.0
    window.amr.select("vehicle")
    window.vehicle._online, window.vehicle._last = True, {"state": "STOP", "hold": "RELEASE", "error_code": 0}
    status = window.ros_status
    status.connected_changed.emit(True)
    status.digital_out_changed.emit(0)
    status.safety_mode_changed.emit(1)
    status.robot_mode_changed.emit(7, "RUNNING")
    status.primary_robot_mode_changed.emit(7)
    qtbot.waitUntil(lambda: sent == [(4, True)], timeout=2000)
    status.digital_out_changed.emit(1 << 4)
    assert window.screens["io"].value_items["DO4"].text() == "ON"
    window._on_safeguard_not_engaged()
    assert any("PLC 안전정지가 걸리지 않습니다" in text for text in said)
    status.safety_mode_changed.emit(12)
    assert sent == [(4, True), (4, False)]
    window.close()


# ---- 아웃트리거가 고정될 때마다 재설정을 요청한다 --------------------------------------------------
def _reset_rig(rig, fixed: dict):
    """넘겨주기가 끝나고 세이프가드가 걸린 채인 상태."""
    handover, sent, warned, later = rig
    handover._reset_ready = lambda: fixed["on"]
    handover.on_safety_mode(1)
    _running(handover)
    later(1.1)
    handover.on_digital_out(1 << 4)
    handover.on_safety_mode(12)
    handover.on_digital_out(0)
    sent.clear()
    return handover, sent, later


def test_every_fixing_asks_for_a_reset_and_clears_when_normal(rig) -> None:
    fixed = {"on": False}
    handover, sent, later = _reset_rig(rig, fixed)
    for _ in range(3):
        later(5)
        assert sent == [], "아웃트리거가 풀려 있는 동안에는 켜지 않는다"
        fixed["on"] = True
        handover.check()
        assert sent == [(4, True)]
        handover.on_digital_out(1 << 4)
        later(30)
        assert sent == [(4, True)], "정상이 될 때까지 켜 둔다"
        handover.on_safety_mode(1)
        assert sent == [(4, True), (4, False)]
        handover.on_digital_out(0)
        later(5)
        assert len(sent) == 2 and handover.state == "done"
        sent.clear()
        fixed["on"] = False
        handover.on_safety_mode(12)


def test_a_stop_that_comes_right_after_the_fixing_is_reset_too(rig) -> None:
    fixed = {"on": False}
    handover, sent, _later = _reset_rig(rig, fixed)
    handover.on_safety_mode(1)
    fixed["on"] = True
    handover.check()
    assert sent == [], "정상이면 켤 까닭이 없다"
    handover.on_safety_mode(12)
    assert sent == [(4, True)]


def test_a_release_before_the_reset_turns_do4_off_first(rig) -> None:
    fixed = {"on": True}
    handover, sent, later = _reset_rig(rig, fixed)
    later(1)
    handover.on_digital_out(1 << 4)
    fixed["on"] = False
    handover.check()
    assert sent == [(4, True), (4, False)]
    fixed["on"] = True
    handover.check()
    assert len(sent) == 2, "꺼진 것을 읽기 전에는 다시 켜지 않는다"
    handover.on_digital_out(0)
    later(1)
    assert sent[2:] == [(4, True)]


def test_other_stops_are_not_reset_through_do4(rig) -> None:
    fixed = {"on": True}
    handover, sent, later = _reset_rig(rig, fixed)
    sent.clear()
    handover.on_safety_mode(1)
    handover.on_digital_out(0)
    sent.clear()
    for mode in (3, 6, 7):
        handover.on_safety_mode(mode)
        later(5)
    assert sent == []


def test_rcs_started_with_the_robot_already_stopped_and_fixed(rig) -> None:
    """RCS 만 다시 켰고 팔 브레이크도 잠겨 있다 — RUNNING 을 기다리지 않고 재설정부터 요청한다."""
    handover, sent, _warned, later = rig
    handover._reset_ready = lambda: True
    handover.on_mode(5)
    handover.on_primary_mode(5)
    handover.on_safety_mode(12)
    assert sent == [(4, True)]
    handover.on_digital_out(1 << 4)
    handover.on_safety_mode(1)
    handover.on_digital_out(0)
    _running(handover)
    later(5)
    assert sent == [(4, True), (4, False)]


@pytest.mark.real_plc_mode
@pytest.mark.parametrize("mode, hold, estop, asks", [
    (2, "SET", False, True), (0, "SET", False, True),
    (1, "SET", False, False), (-1, "SET", False, False),
    (2, "RELEASE", False, False), (0, "RELEASE", False, False), (2, "SET", True, False)])
def test_window_asks_only_when_fixed_in_auto_or_cobot_mode(qtbot, mode, hold, estop, asks) -> None:
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    for motion in (window.amr, window.lift, window.outrigger):
        motion.select("vehicle")
    sent = []
    window.ros_status.call_command = lambda *a, **k: True
    window.ros_status.send_digital_out = lambda index, on: sent.append((index, on)) or True
    window._start_safeguard_handover()
    window.safeguard_handover.state = "done"
    window.vehicle._online, window.vehicle._plc_mode = True, mode
    window.vehicle._last = {"state": "STOP", "hold": hold, "error_code": 0, "lift_h": 0.0}
    status = window.ros_status
    status.connected_changed.emit(True)
    status.digital_out_changed.emit(0)
    status.estop_changed.emit(estop)
    status.safety_mode_changed.emit(12)
    window.vehicle.status_changed.emit(dict(window.vehicle._last))
    assert sent == ([(4, True)] if asks else [])
    if asks:
        status.digital_out_changed.emit(1 << 4)
        status.safety_mode_changed.emit(1)
        assert sent == [(4, True), (4, False)]
    window.close()


# ---- 기다릴 답이 없으면 DO4 는 꺼져 있다(2026-12-22 현장 — 내려간 채 켜면 계속 켜져 있었다) ------------------
def _boot_rig(rig, vehicle: dict):
    handover, sent, _warned, later = rig
    handover._handover_ready = lambda: not vehicle["fixed"]
    handover._reset_ready = lambda: vehicle["fixed"]
    handover.on_safety_mode(1)
    _running(handover)
    return handover, sent, later


def test_do4_stays_off_when_started_with_the_outriggers_down(rig) -> None:
    vehicle = {"fixed": True}
    handover, sent, later = _boot_rig(rig, vehicle)
    later(30)
    assert sent == [], "정상 · 고정 — 켤 까닭이 없다"
    vehicle["fixed"] = False                          # 처음으로 풀렸다 — 그때 넘겨준다
    handover.check()
    later(1.1)
    assert sent == [(4, True)]
    handover.on_digital_out(1 << 4)
    handover.on_safety_mode(12)
    handover.on_digital_out(0)
    assert sent == [(4, True), (4, False)] and handover.state == "done"


def test_do4_goes_off_when_the_outriggers_are_fixed_before_the_stop(rig) -> None:
    vehicle = {"fixed": False}
    handover, sent, later = _boot_rig(rig, vehicle)
    later(1.1)
    handover.on_digital_out(1 << 4)
    vehicle["fixed"] = True
    handover.check()
    assert sent == [(4, True), (4, False)]
    handover.on_digital_out(0)
    later(30)
    assert len(sent) == 2 and handover.state == "wait_running", "다음에 풀릴 때 다시 한다"


def test_do4_left_on_by_the_previous_rcs_is_turned_off(rig) -> None:
    handover, sent, later = _boot_rig(rig, {"fixed": True})
    handover.on_digital_out(1 << 4)
    assert sent == [(4, False)]
    later(3.1)
    assert sent == [(4, False)] * 2, "꺼진 것을 읽을 때까지 다시 보낸다"
    handover.on_digital_out(0)
    later(10)
    assert len(sent) == 2


def test_do4_is_turned_off_even_if_the_robot_recovers_before_it_reads_back(rig) -> None:
    """켜진 것을 읽기 전에 정상이 됐다 — 꺼져 보여도 끄라고 보내고, 늦게 켜진 것이 보이면 또 보낸다."""
    vehicle = {"fixed": True}
    handover, sent, later = _boot_rig(rig, vehicle)
    handover.on_safety_mode(12)
    assert sent == [(4, True)]
    handover.on_safety_mode(1)                        # 출력 되읽기보다 먼저 왔다
    assert sent == [(4, True), (4, False)] and handover.state == "turn_off"
    handover.on_digital_out(1 << 4)
    later(3.1)
    assert sent == [(4, True), (4, False), (4, False)]
    handover.on_digital_out(0)
    assert handover.state == "done"
    handover.on_safety_mode(12)                       # 켜진 것을 끝내 못 읽은 경우
    handover.on_safety_mode(1)
    later(1.1)
    assert handover.state == "done" and handover._output is False


@pytest.mark.real_plc_mode
@pytest.mark.parametrize("mode, hold, online, on", [
    (2, "RELEASE", True, True), (0, "RELEASE", True, True), (2, "SET", True, False), (0, "SET", True, False),
    (1, "RELEASE", True, False), (-1, "RELEASE", True, False), (2, "RELEASE", False, False)])
def test_window_hands_over_only_while_the_outriggers_are_up(qtbot, mode, hold, online, on) -> None:
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.amr.select("vehicle")
    window.vehicle._online, window.vehicle._plc_mode = online, mode
    window.vehicle._last = {"state": "STOP", "hold": hold, "error_code": 0}
    assert window._safeguard_handover_ready() is on
    window.close()
