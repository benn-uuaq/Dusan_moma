"""자동 모드 · 아웃트리거가 이미 내려간 차량에서 「검사 시작」(2026-12-15 현장).

현장: 자동 모드 · 스타트를 누른 채 「검사 시작」을 누르자 RCS 가 아웃트리거를 풀었다가(FINISH) 거리 0 작업으로 다시
내렸는데 차량이 HOLD 까지 가지 않아 차량 고정 확인(309)이 안 나가 로봇이 출발하지 못했다. RCS 가 자동 모드에서
HOLD 만 「고정」으로 봤고, AGV 노드에는 HOLD 를 직접 거는 명령이 없어(HOLD 는 거리 0 작업이 도착해야 생기고, 그
출발은 아웃트리거가 올라가 있어야 받는다) 늘 풀었다 내리는 우회를 했기 때문이다. 이제
  · 아웃트리거가 내려가 차량이 서 있으면(STOP · HOLD) 그대로 고정이다 — 풀지 않고 309 를 주고 로봇을 출발시킨다.
  · 자동 리프트만 HOLD 가 필요하다(AGV set_lift 가 DM002 = 2 를 본다) — 리프트를 옮겨야 할 때만 우회한다.
"""

import threading
import time

import pytest

from smr_operator_ui.app import OperatorWindow
from smr_operator_ui.services.vehicle_adapters import VehicleLiftAdapter, VehicleOutriggerAdapter


# ---- 어댑터 (가짜 차량) -----------------------------------------------------------------------------
class _FakeClient:
    """VehicleClient 흉내 — 보낸 명령만 적는다."""

    def __init__(self, status: dict, mode: int = 2) -> None:
        from PyQt6.QtCore import QObject, pyqtSignal

        class _Sig(QObject):
            status_changed = pyqtSignal(dict)
            command_result = pyqtSignal(str, bool, str)
        self._sig = _Sig()
        self.status_changed = self._sig.status_changed
        self.command_result = self._sig.command_result
        self.last_status = dict(status)
        self.plc_mode = mode
        self.sent: list[tuple] = []
        self._n = 0

    def finish_job(self) -> bool:
        self.sent.append(("FINISH",))
        return True

    def set_job(self, job_id, dist, speed, standoff=0.0, radius=0.0) -> bool:
        self.sent.append(("set_job", dist))
        return True

    def control(self, state="", reset=0, job_cancel=0) -> bool:
        self.sent.append(("control", state))
        return True

    def lift(self, job_id, height_m, speed) -> bool:
        self.sent.append(("lift", round(height_m, 3)))
        return True

    def new_job_id(self) -> str:
        self._n += 1
        return f"T{self._n}"


STOP_SET = {"state": "STOP", "hold": "SET", "error_code": 0, "lift_h": 0.0}


def test_outriggers_down_on_stop_count_as_fixed_without_release(qtbot) -> None:
    client = _FakeClient(STOP_SET)
    outrigger = VehicleOutriggerAdapter(client)
    outrigger.job_values = lambda: (0.1, 0.85, 1.0)
    with qtbot.waitSignal(outrigger.arrived, timeout=2000):
        outrigger.move_to(1, " 고정", label="검사 시작 고정")
    assert client.sent == [], "아웃트리거가 내려가 서 있으면 풀지(FINISH) 않는다"


def test_lift_still_makes_a_hold_first(qtbot) -> None:
    """자동 리프트는 HOLD 에서만 — 리프트를 옮겨야 하면 그때만 풀었다 거리 0 작업으로 HOLD 를 만든다."""
    client = _FakeClient(STOP_SET)
    outrigger = VehicleOutriggerAdapter(client)
    outrigger.job_values = lambda: (0.1, 0.85, 1.0)
    lift = VehicleLiftAdapter(client)
    lift.holder = outrigger
    lift.move_to(500.0, " mm", label="구역 높이")
    assert client.sent == [("FINISH",)]
    assert not any(cmd[0] == "lift" for cmd in client.sent), "HOLD 전에는 리프트를 보내지 않는다"


def test_lift_already_at_height_needs_no_hold(qtbot) -> None:
    client = _FakeClient(STOP_SET)
    outrigger = VehicleOutriggerAdapter(client)
    lift = VehicleLiftAdapter(client)
    lift.holder = outrigger
    with qtbot.waitSignal(lift.arrived, timeout=2000):
        lift.move_to(0.0, " mm")
    assert client.sent == []


# ---- 차량 모의기로 현장 순서 --------------------------------------------------------------------------
def test_inspection_start_with_outriggers_down_starts_the_robot(qtbot, monkeypatch) -> None:
    pytest.importorskip("rclpy")
    vehicle_sim_node = pytest.importorskip("vehicle_sim.vehicle_sim_node")
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter
    ns = f"io{int(time.time() * 1000) % 100000}"
    monkeypatch.setenv("SMR_VEHICLE_NS", ns)
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.ros_status.start()
    sim = vehicle_sim_node.VehicleSim(parameter_overrides=[
        Parameter("namespace", value=ns), Parameter("outrigger_s", value=0.3),
        Parameter("lift_speed", value=0.5), Parameter("drive_speed", value=0.5)])
    executor = SingleThreadedExecutor()
    executor.add_node(sim)
    threading.Thread(target=executor.spin, daemon=True).start()
    calls: list[str] = []
    window.ros_status.call_command = lambda name, *a, **k: calls.append(name) or True
    window.ros_status.send_value = lambda *a: True
    window.ros_status.send_pose = lambda *a: True
    window._robot_at_home = True
    window._on_robot_task_state(3)
    try:
        qtbot.waitUntil(lambda: window.vehicle.online, timeout=5000)
        sim.hold = "SET"          # 코봇 수동에서 아웃트리거를 내리고 자동으로 바꾼 상태(STOP + SET)
        sim.state = "STOP"
        qtbot.waitUntil(lambda: window.vehicle.last_status.get("hold") == "SET", timeout=3000)
        assert window._vehicle_secured(), "아웃트리거가 내려가 서 있으면 로봇에 차량 고정 확인(309)을 준다"
        holds: list[str] = []
        window.vehicle.status_changed.connect(lambda status: holds.append(status.get("hold")))
        window._start_inspection()
        qtbot.waitUntil(lambda: "start_scan_task" in calls, timeout=10000)
        assert "RELEASE" not in holds, "아웃트리거를 풀었다 다시 내리지 않는다"
        assert sim.state == "STOP" and sim.hold == "SET"
    finally:
        executor.shutdown()
        sim.destroy_node()
        window.ros_status.stop()
        window.close()
