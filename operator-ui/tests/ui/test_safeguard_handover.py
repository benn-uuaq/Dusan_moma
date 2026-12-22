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
    later(5)
    assert sent == [(4, True)], "켜진 것을 확인했으면 다시 보내지 않는다"
    handover.on_safety_mode(12)
    assert sent == [(4, True), (4, False)]
    handover.on_digital_out(0)
    assert handover.state == "done" and warned == []
    handover.on_safety_mode(1)                        # 아웃트리거 고정 — 풀림
    later(10)
    assert len(sent) == 2, "RCS 를 켠 뒤 한 번만 한다"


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


def test_stays_on_and_warns_once_when_the_plc_does_not_answer(rig) -> None:
    handover, sent, warned, later = rig
    handover.on_safety_mode(1)
    _running(handover)
    later(1.1)
    handover.on_digital_out(1 << 4)
    later(9)
    assert warned == []
    later(2)
    later(60)
    assert warned == [1] and sent == [(4, True)], "끄면 PLC 가 신호를 놓친다 — 켠 채 기다린다"
    handover.on_safety_mode(12)
    assert sent[-1] == (4, False)


def test_estop_and_collision_do_not_count_as_the_plc_answer(rig) -> None:
    handover, sent, _warned, later = rig
    handover.on_safety_mode(1)
    _running(handover)
    later(1.1)
    handover.on_digital_out(1 << 4)
    for mode in (7, 3):
        handover.on_safety_mode(mode)
        later(4)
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
    assert handover.state == "done"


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
    later(5)
    assert sent == [(4, True)]
    handover.on_safety_mode(12)
    handover.on_digital_out(0)
    assert sent[-1] == (4, False) and handover.state == "done"


def test_window_sends_do4_through_the_robot_node(qtbot) -> None:
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    sent, said = [], []
    window.ros_status.send_digital_out = lambda index, on: sent.append((index, on)) or True
    window.main_screen.activity_shown.connect(said.append)
    window._start_safeguard_handover()
    window.safeguard_handover.SETTLE_S = 0.0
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
