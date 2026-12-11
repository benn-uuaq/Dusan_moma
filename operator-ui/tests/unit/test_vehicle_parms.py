"""AGV 노드 형상값(SetParms, 2026-12-11) — 언제 보내고, 바쁘거나 거절되면 어떻게 기다리는지."""

from __future__ import annotations

from PyQt6.QtCore import QObject, pyqtSignal

from smr_operator_ui.services import vehicle_parms
from smr_operator_ui.services.vehicle_client import PARMS_RESULT
from smr_operator_ui.services.vehicle_parms import VehicleParmsSync


class FakeVehicle(QObject):
    command_result = pyqtSignal(str, bool, str)
    online_changed = pyqtSignal(bool)
    status_changed = pyqtSignal(dict)
    auto_ready_changed = pyqtSignal(int)

    def __init__(self) -> None:
        super().__init__()
        self.online = True
        self.service = True
        self.calls: list[tuple] = []

    def supports(self, name: str) -> bool:
        return self.service and name == "parameters"

    def set_parms(self, *values) -> bool:
        self.calls.append(values)
        return True


def _sync(qtbot, values=(0.6, 0.85, 1.25)):
    vehicle = FakeVehicle()
    state = {"values": values, "busy": ""}
    notes: list[str] = []
    sync = VehicleParmsSync(vehicle, lambda: state["values"], lambda: state["busy"], notes.append)
    return vehicle, sync, state, notes


def test_sends_once_and_skips_unchanged_values(qtbot) -> None:
    vehicle, sync, _state, notes = _sync(qtbot)
    sync.request("시험")
    assert vehicle.calls == [(0.6, 0.85, 1.25)]
    vehicle.command_result.emit(PARMS_RESULT, True, "parameters accepted")
    assert sync.sent == (0.6, 0.85, 1.25) and not sync.pending
    assert "가이드 센서 거리 600 mm" in notes[-1] and "모재 목표 거리 850 mm" in notes[-1]
    assert "모재 반지름 1,250 mm" in notes[-1] and "(시험)" in notes[-1]
    sync.request("같은 값")
    assert len(vehicle.calls) == 1, "노드가 이미 가진 값이면 보내지 않는다"
    sync.request("ERUT 모재 크기", force=True)
    assert len(vehicle.calls) == 2, "ERUT 가 크기를 알려 오면 같은 값이어도 보낸다"


def test_waits_while_the_vehicle_is_busy(qtbot) -> None:
    vehicle, sync, state, _notes = _sync(qtbot)
    state["busy"] = "차량 상태 RUNNING"
    sync.request("모재 지름 바뀜")
    assert vehicle.calls == [] and sync.pending
    vehicle.status_changed.emit({"state": "RUNNING"})
    assert vehicle.calls == []
    state["busy"] = ""
    vehicle.status_changed.emit({"state": "HOLD"})
    assert vehicle.calls == [(0.6, 0.85, 1.25)], "차량이 멈추면 상태 수신으로 보낸다"


def test_rejection_is_reported_once_and_retried(qtbot, monkeypatch) -> None:
    vehicle, sync, _state, notes = _sync(qtbot)
    now = [100.0]
    monkeypatch.setattr(vehicle_parms.time, "monotonic", lambda: now[0])
    sync.request("시험")
    vehicle.command_result.emit(PARMS_RESULT, False, "external STOP active (DM031=0)")
    assert sync.pending and "받지 않았습니다" in notes[-1] and "DM031" in notes[-1]
    vehicle.status_changed.emit({})
    assert len(vehicle.calls) == 1, "RETRY_S 안에는 다시 보내지 않는다"
    now[0] += VehicleParmsSync.RETRY_S
    vehicle.auto_ready_changed.emit(1)
    assert len(vehicle.calls) == 2
    vehicle.command_result.emit(PARMS_RESULT, False, "external STOP active (DM031=0)")
    assert len(notes) == 1, "같은 거절은 한 번만 알린다"
    now[0] += VehicleParmsSync.RETRY_S
    vehicle.status_changed.emit({})
    vehicle.command_result.emit(PARMS_RESULT, True, "accepted")
    assert not sync.pending and "넣었습니다" in notes[-1]


def test_sends_again_when_the_node_comes_back(qtbot) -> None:
    vehicle, sync, _state, _notes = _sync(qtbot)
    vehicle.online = False
    sync.request("시험")
    assert vehicle.calls == [], "노드가 없으면 기다린다"
    vehicle.online = True
    vehicle.online_changed.emit(True)
    assert vehicle.calls == [(0.6, 0.85, 1.25)]
    vehicle.command_result.emit(PARMS_RESULT, True, "accepted")
    vehicle.online_changed.emit(False)               # 노드가 꺼졌다 — 다시 켜지면 노드 기본값으로 뜬다
    assert sync.sent is None
    vehicle.online_changed.emit(True)
    assert len(vehicle.calls) == 2


def test_other_results_and_unknown_radius_are_ignored(qtbot) -> None:
    vehicle, sync, state, notes = _sync(qtbot, values=None)
    sync.request("시험")
    assert vehicle.calls == [] and not sync.pending, "모재 지름을 모르면(반지름 0) 노드가 받지 않으니 보내지 않는다"
    state["values"] = (0.6, 0.85, 1.0)
    sync.request("시험")
    vehicle.command_result.emit("set_job", False, "busy")
    assert sync.pending and notes == [], "다른 명령 결과는 보지 않는다"


def test_a_lost_reply_is_sent_again(qtbot, monkeypatch) -> None:
    vehicle, sync, _state, _notes = _sync(qtbot)
    now = [10.0]
    monkeypatch.setattr(vehicle_parms.time, "monotonic", lambda: now[0])
    sync.request("시험")
    vehicle.status_changed.emit({})
    assert len(vehicle.calls) == 1
    now[0] += VehicleParmsSync.REPLY_TIMEOUT_S
    vehicle.status_changed.emit({})
    assert len(vehicle.calls) == 2, "응답을 잃었으면 다시 보낸다"
