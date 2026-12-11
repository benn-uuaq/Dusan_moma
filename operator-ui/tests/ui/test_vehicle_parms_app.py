"""RCS 가 AGV 노드 형상값(SetParms, 2026-12-11)을 넣는 때 — RCS 시작(노드 연결) · 차량 설정 「저장」 둘뿐.

ERUT 모재 정보 · 캘리브레이션 정렬(ALIGN) · 구간 검사 · 모재 지름 바꿈에는 보내지 않는다(2026-12-11 사용자 결정 —
정렬 · 주행과 겹쳐 노드가 거절했다).
"""

from __future__ import annotations

import threading
import time

import pytest

from smr_operator_ui.app import OperatorWindow
from smr_operator_ui.services.vehicle_client import PARMS_RESULT


def _window(qtbot, state="STOP"):
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.erut.publish_event = lambda *a, **k: True
    window.erut.publish_res = lambda *a, **k: True
    window.ros_status.call_command = lambda name: True
    window.ros_status.send_value = lambda *a: True
    window.ros_status.send_pose = lambda *a: True
    calls: list[tuple] = []
    vehicle = window.vehicle
    vehicle.supports = lambda name: True
    vehicle.set_parms = lambda *values: calls.append(values) or True
    vehicle._last = {"state": state, "speed": 0.0, "lift_state": ""}
    return window, calls


def _link(window) -> None:
    """차량 노드와 이어졌다(RCS 시작)."""
    window.vehicle._online = True
    window.vehicle.online_changed.emit(True)


def _accept(window) -> None:
    window.vehicle.command_result.emit(PARMS_RESULT, True, "parameters accepted; PLC target write queued")


def _save(window) -> None:
    vehicle = window.screens["vehicle"]
    vehicle.save_requested.emit("vehicle", vehicle.values())


def test_parms_go_only_on_start_and_save(qtbot) -> None:
    window, calls = _window(qtbot)
    window.main_screen.orbit_view.set_target_dimensions(2.5, 6.0)
    _link(window)                                     # RCS 시작 — 노드와 이어졌다
    assert calls == [(0.6, 0.85, 1.25)], "가이드 센서 600 · 모재 목표 거리 850 · 반지름 = 바깥 지름 ÷ 2"
    _accept(window)
    assert "형상값을 AGV 노드에 넣었습니다" in window.main_screen.activity_label.text()
    window.vehicle.status_changed.emit(window.vehicle.last_status)
    assert len(calls) == 1, "이어진 뒤 상태가 와도 다시 보내지 않는다"

    # 모재 지름 · ERUT 모재 정보 · 캘리브레이션에는 보내지 않는다.
    window.main_screen.orbit_view.set_target_dimensions(2.0, 6.0)
    window.main_screen.target_dimensions_changed.emit(2.0, 6.0)
    window._keep_erut_target({"shape": "cylinder", "diameter": 1600, "height": 6000})
    window._run_calibration({"shape": "cylinder", "diameter": 1600, "height": 6000})
    assert len(calls) == 1, "모재 지름 · ERUT 모재 정보 · 캘리브레이션에는 보내지 않는다"
    window._calibration_lap = None

    vehicle = window.screens["vehicle"]
    vehicle.field(vehicle.BODY_OFFSET_FIELD).setValue(650)
    vehicle.field(vehicle.STANDOFF_FIELD).setValue(900)
    _save(window)
    assert calls[-1] == (0.65, 0.9, 0.8), "「저장」을 누르면 지금 검사 대상 지름(ERUT 가 준 1600)으로 넣는다"
    _accept(window)
    _save(window)
    assert len(calls) == 3, "값이 그대로여도 「저장」을 누르면 보낸다"
    window.close()


def test_parms_are_not_sent_while_the_vehicle_works(qtbot) -> None:
    window, calls = _window(qtbot, state="RUNNING")
    window.main_screen.orbit_view.set_target_dimensions(2.5, 6.0)
    _link(window)
    assert calls == [], "달리는 동안에는 보내지 않는다(노드가 거절한다)"
    assert "넣지 않았습니다" in window.main_screen.activity_label.text()
    window.vehicle._last = {"state": "HOLD", "speed": 0.0, "lift_state": "FINISH"}
    window.vehicle.status_changed.emit(window.vehicle.last_status)
    assert calls == [], "차량이 멈춰도 저절로 보내지 않는다 — 「저장」을 다시 누른다"
    window.vehicle._last = {"state": "HOLD", "speed": 0.0, "lift_state": "RUNNING"}
    _save(window)
    assert calls == [] and "리프트 동작 중" in window.main_screen.activity_label.text()
    window.vehicle._last = {"state": "HOLD", "speed": 0.0, "lift_state": "FINISH"}
    _save(window)
    assert calls == [(0.6, 0.85, 1.25)]
    window.close()


def test_a_rejection_is_reported_once_and_not_resent(qtbot) -> None:
    window, calls = _window(qtbot)
    window.main_screen.orbit_view.set_target_dimensions(2.5, 6.0)
    _link(window)
    window.vehicle.command_result.emit(PARMS_RESULT, False, "parameters blocked by E-STOP, obstacle or initialization")
    text = window.main_screen.activity_label.text()
    assert "받지 않았습니다" in text and "비상정지 · 장애물 감지" in text, "노드 문구는 작업자 안내로 바꿔 보인다"
    assert "거절:" not in text, "형상값 결과는 한 번만 — 일반 「차량 … 거절」 줄은 내지 않는다"
    window.vehicle.status_changed.emit(window.vehicle.last_status)
    window.vehicle.auto_ready_changed.emit(1)
    qtbot.wait(50)
    assert len(calls) == 1, "거절되면 다시 보내지 않는다"
    window.close()


def test_parms_go_again_when_the_node_comes_back(qtbot) -> None:
    window, calls = _window(qtbot)
    window.main_screen.orbit_view.set_target_dimensions(2.5, 6.0)
    _link(window)
    _accept(window)
    window.vehicle._online = False
    window.vehicle.online_changed.emit(False)        # 노드가 꺼졌다 — 다시 켜지면 노드 기본값으로 뜬다
    _link(window)
    assert len(calls) == 2
    window.close()


def test_parms_wait_for_the_service_and_need_a_diameter(qtbot) -> None:
    window, calls = _window(qtbot)
    ready = {"parameters": False}
    window.vehicle.supports = lambda name: ready.get(name, True)
    window.main_screen.orbit_view.set_target_dimensions(2.5, 6.0)
    _link(window)
    assert calls == [], "상태는 왔지만 parameters 서비스가 아직 안 보인다"
    ready["parameters"] = True
    window.vehicle.status_changed.emit(window.vehicle.last_status)
    assert calls == [(0.6, 0.85, 1.25)], "서비스가 보이면 그때 한 번 넣는다"

    window2, calls2 = _window(qtbot)
    window2.main_screen.orbit_view.set_target_dimensions(0.0, 6.0)
    _link(window2)
    assert calls2 == [] and "지름이 없어" in window2.main_screen.activity_label.text()
    window2.main_screen.orbit_view.set_target_dimensions(1.3, 6.0)
    window2.main_screen.target_dimensions_changed.emit(1.3, 6.0)
    assert calls2 == [], "지름이 들어와도 저절로 보내지 않는다"
    _save(window2)
    assert calls2 == [(0.6, 0.85, 0.65)]
    window.close()
    window2.close()


# ---- 모의기와 끝까지 -------------------------------------------------------------------
def test_parms_reach_the_simulator(qtbot, tmp_path, monkeypatch) -> None:
    pytest.importorskip("rclpy")
    vehicle_sim_node = pytest.importorskip("vehicle_sim.vehicle_sim_node")
    if vehicle_sim_node.SetParms is None:
        pytest.skip("vehicle_interfaces 에 SetParms 가 없다(옛 빌드)")
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter
    ns = f"vp{int(time.time() * 1000) % 100000}"
    monkeypatch.setenv("SMR_DATA_DIR", str(tmp_path / "data"))
    monkeypatch.setenv("SMR_VEHICLE_NS", ns)
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.main_screen.orbit_view.set_target_dimensions(2.5, 6.0)
    window.ros_status.start()
    sim = vehicle_sim_node.VehicleSim(parameter_overrides=[Parameter("namespace", value=ns)])
    executor = SingleThreadedExecutor()
    executor.add_node(sim)
    threading.Thread(target=executor.spin, daemon=True).start()
    try:
        qtbot.waitUntil(lambda: window.vehicle.online, timeout=5000)
        qtbot.waitUntil(lambda: sim.parms == {"body_offset": 0.6, "standoff": 0.85, "radius": 1.25}, timeout=5000)
        qtbot.waitUntil(lambda: window.vehicle.auto_ready == 1, timeout=5000)     # start_request Bool
        vehicle = window.screens["vehicle"]
        sim.set_parameters([Parameter("auto_ready", value=False)])                # 차량 「스톱」 — 외부 정지
        qtbot.waitUntil(lambda: window.vehicle.auto_ready == 0, timeout=5000)
        vehicle.field(vehicle.BODY_OFFSET_FIELD).setValue(700)
        vehicle.save_requested.emit("vehicle", vehicle.values())
        qtbot.waitUntil(lambda: sim.parms["body_offset"] == pytest.approx(0.7), timeout=5000)  # 외부 정지여도 받는다

        said: list[str] = []
        window.main_screen.show_activity = said.append
        sim.set_parameters([Parameter("estop", value=True)])                      # 비상정지 중에는 노드가 받지 않는다
        qtbot.waitUntil(lambda: window.vehicle.last_status.get("estop") is True, timeout=5000)
        vehicle.field(vehicle.BODY_OFFSET_FIELD).setValue(750)
        vehicle.save_requested.emit("vehicle", vehicle.values())
        qtbot.waitUntil(lambda: any("형상값을 AGV 노드가 받지 않았습니다" in t for t in said), timeout=5000)
        assert any("비상정지" in t for t in said if "형상값" in t)
        assert sim.parms["body_offset"] == pytest.approx(0.7)
        sim.set_parameters([Parameter("estop", value=False)])
        qtbot.waitUntil(lambda: window.vehicle.last_status.get("estop") is False, timeout=5000)
        qtbot.wait(500)
        assert sim.parms["body_offset"] == pytest.approx(0.7), "저절로 다시 보내지 않는다"
        vehicle.save_requested.emit("vehicle", vehicle.values())
        qtbot.waitUntil(lambda: sim.parms["body_offset"] == pytest.approx(0.75), timeout=5000)
    finally:
        executor.shutdown()
        sim.destroy_node()
        window.ros_status.stop()
        window.close()
