"""AGV 노드 형상값(SetParms, 2026-12-11) — 한 번 보내고 결과만 돌려준다(저절로 다시 보내지 않는다)."""

from __future__ import annotations

from PyQt6.QtCore import QObject, pyqtSignal

from smr_operator_ui.services.vehicle_client import PARMS_RESULT
from smr_operator_ui.services.vehicle_parms import VehicleParmsSender, describe


class FakeVehicle(QObject):
    command_result = pyqtSignal(str, bool, str)

    def __init__(self) -> None:
        super().__init__()
        self.ok = True
        self.calls: list[tuple] = []

    def set_parms(self, *values) -> bool:
        self.calls.append(values)
        return self.ok


def _sender(qtbot):
    vehicle = FakeVehicle()
    sender = VehicleParmsSender(vehicle)
    results: list[tuple[bool, str]] = []
    return vehicle, sender, results, lambda ok, message: results.append((ok, message))


def test_describe_is_in_mm() -> None:
    text = describe((0.6, 0.85, 1.25))
    assert "가이드 센서 거리 600 mm" in text and "모재 목표 거리 850 mm" in text and "모재 반지름 1,250 mm" in text


def test_sends_once_and_reports_the_result(qtbot) -> None:
    vehicle, sender, results, done = _sender(qtbot)
    sender.send((0.6, 0.85, 1.25), done)
    assert vehicle.calls == [(0.6, 0.85, 1.25)] and sender.busy
    vehicle.command_result.emit("set_job", True, "other")
    assert results == [], "다른 명령 결과는 보지 않는다"
    vehicle.command_result.emit(PARMS_RESULT, True, "parameters accepted")
    assert results == [(True, "parameters accepted")] and sender.sent == (0.6, 0.85, 1.25) and not sender.busy
    vehicle.command_result.emit(PARMS_RESULT, True, "late")
    assert len(results) == 1, "보낸 것이 없으면 결과를 보지 않는다"


def test_a_rejection_is_not_sent_again(qtbot) -> None:
    vehicle, sender, results, done = _sender(qtbot)
    sender.send((0.6, 0.85, 1.25), done)
    vehicle.command_result.emit(PARMS_RESULT, False, "parameters require a stationary vehicle without an active job")
    assert results == [(False, "parameters require a stationary vehicle without an active job")]
    qtbot.wait(50)
    assert len(vehicle.calls) == 1 and sender.sent is None, "거절되면 다시 보내지 않는다"


def test_send_failure_and_lost_reply_are_failures(qtbot) -> None:
    vehicle, sender, results, done = _sender(qtbot)
    vehicle.ok = False
    sender.send((0.6, 0.85, 1.25), done)
    assert results and results[-1][0] is False and "보내지 못했습니다" in results[-1][1]
    vehicle.ok = True
    sender.REPLY_TIMEOUT_MS = 20
    sender.send((0.6, 0.85, 1.25), done)
    qtbot.waitUntil(lambda: len(results) == 2, timeout=1000)
    assert results[-1][0] is False and "답하지 않았습니다" in results[-1][1]
    assert len(vehicle.calls) == 2


def test_a_new_send_replaces_the_one_waiting(qtbot) -> None:
    vehicle, sender, results, done = _sender(qtbot)
    first: list = []
    sender.send((0.6, 0.85, 1.25), lambda ok, message: first.append(ok))
    sender.send((0.65, 0.85, 1.25), done)
    vehicle.command_result.emit(PARMS_RESULT, True, "accepted")
    assert first == [] and results == [(True, "accepted")]
    assert sender.sent == (0.65, 0.85, 1.25)
