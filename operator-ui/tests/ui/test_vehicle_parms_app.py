"""RCS 가 AGV 노드 형상값(SetParms, 2026-12-11)을 넣는 때 — 노드 연결 · 차량 설정 저장 · 모재 지름 · ERUT 모재 크기."""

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


def _accept(window) -> None:
    window.vehicle.command_result.emit(PARMS_RESULT, True, "parameters accepted; PLC target write queued")


def test_parms_follow_the_node_link_settings_and_target(qtbot) -> None:
    window, calls = _window(qtbot)
    window.main_screen.orbit_view.set_target_dimensions(2.5, 6.0)
    vehicle = window.screens["vehicle"]
    window.vehicle._online = True
    window.vehicle.online_changed.emit(True)          # RCS 시작 — 노드와 이어졌다
    assert calls == [(0.6, 0.85, 1.25)], "가이드 센서 600 · 모재 목표 거리 850 · 반지름 = 바깥 지름 ÷ 2"
    _accept(window)
    assert "형상값을 AGV 노드에 넣었습니다" in window.main_screen.activity_label.text()

    vehicle.field(vehicle.BODY_OFFSET_FIELD).setValue(650)
    vehicle.field(vehicle.STANDOFF_FIELD).setValue(900)
    vehicle.save_requested.emit("vehicle", vehicle.values())
    assert calls[-1] == (0.65, 0.9, 1.25)
    _accept(window)
    vehicle.save_requested.emit("vehicle", vehicle.values())
    assert len(calls) == 2, "값이 그대로면 저장해도 다시 보내지 않는다"

    window.main_screen.orbit_view.set_target_dimensions(2.0, 6.0)
    window.main_screen.target_dimensions_changed.emit(2.0, 6.0)   # 메인 화면 「검사 대상」 입력
    assert calls[-1] == (0.65, 0.9, 1.0)
    _accept(window)

    window._keep_erut_target({"shape": "cylinder", "diameter": 2000, "height": 6000})
    assert len(calls) == 4 and calls[-1] == (0.65, 0.9, 1.0), "ERUT 모재 크기를 받으면 같은 값이어도 넣는다"
    _accept(window)
    window._keep_erut_target({"shape": "cylinder", "diameter": 1600, "height": 6000})
    assert calls[-1] == (0.65, 0.9, 0.8)
    window.close()


def test_parms_wait_until_the_vehicle_stands_still(qtbot) -> None:
    window, calls = _window(qtbot, state="RUNNING")
    window.main_screen.orbit_view.set_target_dimensions(2.5, 6.0)
    window.vehicle._online = True
    window.vehicle.online_changed.emit(True)
    assert calls == [], "달리는 동안에는 보내지 않는다(노드가 거절한다)"
    window.vehicle._last = {"state": "HOLD", "speed": 0.0, "lift_state": "RUNNING"}
    window.vehicle.status_changed.emit(window.vehicle.last_status)
    assert calls == [], "리프트가 움직이는 동안에도 기다린다"
    window.vehicle._last = {"state": "HOLD", "speed": 0.0, "lift_state": "FINISH"}
    window.vehicle.status_changed.emit(window.vehicle.last_status)
    assert calls == [(0.6, 0.85, 1.25)]
    window.vehicle.command_result.emit(PARMS_RESULT, False,
                                       "parameters require a stationary vehicle without an active job")
    text = window.main_screen.activity_label.text()
    assert "받지 않았습니다" in text and "거절:" not in text, "형상값 결과는 한 번만 — 일반 「차량 … 거절」 줄은 내지 않는다"
    window.close()


def test_parms_are_not_sent_without_a_target_diameter(qtbot) -> None:
    window, calls = _window(qtbot)
    window.main_screen.orbit_view.set_target_dimensions(0.0, 6.0)
    window.vehicle._online = True
    window.vehicle.online_changed.emit(True)
    assert calls == [], "반지름 0 은 노드가 받지 않는다 — 지름이 들어오면 그때 보낸다"
    window.main_screen.orbit_view.set_target_dimensions(1.3, 6.0)
    window.main_screen.target_dimensions_changed.emit(1.3, 6.0)
    assert calls == [(0.6, 0.85, 0.65)]
    window.close()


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
        sim.set_parameters([Parameter("auto_ready", value=False)])                # 차량 「스톱」 — 외부 정지
        qtbot.waitUntil(lambda: window.vehicle.auto_ready == 0, timeout=5000)
        window.screens["vehicle"].field(window.screens["vehicle"].BODY_OFFSET_FIELD).setValue(700)
        window.screens["vehicle"].save_requested.emit("vehicle", window.screens["vehicle"].values())
        qtbot.waitUntil(lambda: "형상값을 AGV 노드가 받지 않았습니다" in window.main_screen.activity_label.text(),
                        timeout=5000)
        assert "DM031" in window.main_screen.activity_label.text()
        assert sim.parms["body_offset"] == pytest.approx(0.6), "외부 정지 중에는 노드가 받지 않는다"
        assert window.vehicle_parms.pending
        sim.set_parameters([Parameter("auto_ready", value=True)])                 # 차량 「스타트」
        qtbot.waitUntil(lambda: sim.parms["body_offset"] == pytest.approx(0.7), timeout=10000)
    finally:
        executor.shutdown()
        sim.destroy_node()
        window.ros_status.stop()
        window.close()
