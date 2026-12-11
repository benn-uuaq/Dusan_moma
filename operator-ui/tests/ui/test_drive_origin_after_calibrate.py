"""ERUT 작업의 차량 주행 거리 — calibrate 면 원점(QR)에서, prepare · start 면 앞 작업 위치에서(2026-12-11).

현장: 다음 구역으로 가다 차량 오류(가이드 센서 이탈)로 섰고, 작업자가 차량을 QR 로 가져다 둔 뒤 calibrate →
start 가 왔는데 RCS 가 2번째 줄 위치에서 한 칸만큼만 보냈다. AGV 는 이동을 마칠 때마다 간 거리를 0 으로
되돌린다(AGV 기준 — 바꾸지 않는다). 영점 기준 위치는 RCS 가 들고 있다가 「구역 가운데 − 지금 위치」를 보낸다.

  · calibrate 가 끝나면 위치 0 — 차량 · 더미 모두(고른 쪽만 0 이면 차량이 다시 붙을 때 옛 위치가 살아난다).
  · 출발한 뒤 접힌 주행은 위치를 잃었다 — 원점 무효(E1003), calibrate 없이 온 start 는 E6104 로 거절.
"""

import threading
import time

import pytest

from smr_operator_ui.app import OperatorWindow

GEOM = {"shape": "cylinder", "diameter": 2000, "height": 3000}


def _tap(window):
    events: list[tuple] = []
    responses: list[tuple] = []
    errors: list[dict] = []
    window.erut.publish_event = lambda name, req, action, status_code=200, error=None, **kw: (
        events.append((name, req, action, status_code, error)) or True)
    window.erut.publish_res = lambda req, action, status_code=200, error=None, **kw: (
        responses.append((req, action, status_code, error)) or True)
    window.erut.publish_response = lambda *a, **k: True
    window.erut.publish_error = lambda error, job_id="": errors.append(dict(error)) or True
    window.ros_status.call_command = lambda name: True
    window.ros_status.send_value = lambda *a: True
    window.ros_status.send_pose = lambda *a: True
    window._start_robot_scan = lambda: None
    window._robot_at_home = True
    window._on_robot_task_state(3)
    return events, responses, errors


def _section(x0: float, x1: float, req: str) -> dict:
    return {"req_id": req, "job_id": f"jb-{req}", "surface": "outer", "geometry": dict(GEOM),
            "area": {"start": {"x": x0, "y": 0}, "end": {"x": x1, "y": 300}},
            "scan": {"pitch_left": 50, "pitch_right": 50, "overlap": 0, "speed_pct": 50}}


def _calibrate(qtbot, window, events, req: str) -> None:
    window.erut_session.handle_request("calibrate", {"req_id": req, "geometry": dict(GEOM)})
    qtbot.waitUntil(lambda: any(e[0] == "complete" and e[1] == req for e in events), timeout=15000)
    assert [e for e in events if e[1] == req][-1][3] == 200


def test_calibrate_after_a_lost_drive_starts_from_the_origin(qtbot, tmp_path, monkeypatch) -> None:
    """시뮬레이터로 현장 순서를 그대로 — 2번째 줄 → 3번째 줄로 가다 오류 → reset → calibrate → 3번째 줄."""
    pytest.importorskip("rclpy")
    pytest.importorskip("vehicle_interfaces")
    vehicle_sim_node = pytest.importorskip("vehicle_sim.vehicle_sim_node")
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter
    ns = f"vo{int(time.time() * 1000) % 100000}"
    monkeypatch.setenv("SMR_DATA_DIR", str(tmp_path / "data"))
    monkeypatch.setenv("SMR_VEHICLE_NS", ns)
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.ros_status.start()
    sim = vehicle_sim_node.VehicleSim(parameter_overrides=[
        Parameter("namespace", value=ns), Parameter("outrigger_s", value=0.2),
        Parameter("lift_speed", value=0.5), Parameter("drive_speed", value=0.5),
        Parameter("align_s", value=0.3)])
    executor = SingleThreadedExecutor()
    executor.add_node(sim)
    threading.Thread(target=executor.spin, daemon=True).start()
    try:
        qtbot.waitUntil(lambda: window.vehicle.online, timeout=5000)
        qtbot.waitUntil(lambda: window.vehicle.supports("measure_lap"), timeout=5000)
        vehicle = window.screens["vehicle"]
        vehicle.field(vehicle.SPEED_FIELD).setValue(500)
        vehicle.field(vehicle.LIFT_SPEED_FIELD).setValue(200)
        window._apply_vehicle_settings()
        events, responses, errors = _tap(window)
        sent: list[float] = []                     # 차량에 보낸 SetJob 거리 [mm](거리 0 고정 작업은 뺀다)
        original = window.vehicle.set_job

        def spy(job_id, set_dist, *a, **k):
            if set_dist:
                sent.append(round(float(set_dist) * 1000.0, 1))
            return original(job_id, set_dist, *a, **k)
        window.vehicle.set_job = spy

        _calibrate(qtbot, window, events, "cal-1")
        assert window.amr.position == 0.0
        x2, x3 = window._vehicle_x(1050), window._vehicle_x(1750)

        # 2번째 줄(700~1400) — 영점에서 가운데까지. 도착하면 ERUT 가 작업을 접는다(여기서는 abort).
        window.erut_session.handle_request("start", _section(700, 1400, "s2"))
        qtbot.waitUntil(lambda: window.amr.position == pytest.approx(x2) and sim.state == "HOLD", timeout=15000)
        assert sent == [pytest.approx(x2, abs=0.1)]
        window.erut_session.handle_request("abort", {"req_id": "ab2"})
        qtbot.waitUntil(lambda: window.erut_session.activity_state() in ("idle", "ready"), timeout=15000)

        # 3번째 줄(1400~2100) — calibrate 없는 start 는 앞 작업 위치(2번째 줄)에서 한 칸만큼.
        window.erut_session.handle_request("start", _section(1400, 2100, "s3"))
        qtbot.waitUntil(lambda: len(sent) == 2, timeout=15000)
        assert sent[-1] == pytest.approx(x3 - x2, abs=0.1)
        # 가다 차량 오류(가이드 센서 이탈 흉내) — 위치를 잃었다: 원점 무효(E1003).
        qtbot.waitUntil(lambda: sim.state == "RUNNING" and sim.mv_dist > 0.3, timeout=15000)
        sim.set_parameters([Parameter("fault_code", value=305)])
        qtbot.waitUntil(lambda: "E2001" in window.erut_session._errors, timeout=5000)
        assert window.erut_session._calibrated is False
        assert [e["code"] for e in errors if not e.get("cleared")][-2:] == ["E2001", "E1003"]
        sim.set_parameters([Parameter("fault_code", value=0)])
        window.erut_session.handle_request("reset", {"req_id": "rs"})
        qtbot.waitUntil(lambda: sim.state != "ERROR", timeout=10000)
        qtbot.waitUntil(lambda: window.erut_session.activity_state() in ("idle", "ready"), timeout=15000)

        # calibrate 가 빠진 start — 옛 위치에서 한 칸만큼 가지 않고 E6104 로 거절한다.
        window.erut_session.handle_request("start", _section(1400, 2100, "s3-no-cal"))
        refused = [r for r in responses if r[0] == "s3-no-cal"][-1]
        assert refused[2] == 409 and refused[3]["code"] == "E6104"
        assert len(sent) == 2

        # 작업자가 차량을 QR 로 가져다 둔다 → calibrate → 3번째 줄은 영점(0)에서 끝까지.
        _calibrate(qtbot, window, events, "cal-2")
        assert window.amr.position == 0.0
        window.erut_session.handle_request("start", _section(1400, 2100, "s3b"))
        qtbot.waitUntil(lambda: len(sent) == 3, timeout=15000)
        assert sent[-1] == pytest.approx(x3, abs=0.1)
    finally:
        executor.shutdown()
        sim.destroy_node()
        window.ros_status.stop()
        window.close()


def test_calibration_zeroes_the_vehicle_even_when_the_dummy_was_selected(qtbot) -> None:
    """차량 노드가 잠깐 끊겨 자동이 더미로 넘어가 있을 때 calibrate — 차량 쪽 옛 위치도 0 이어야 한다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    events, _responses, _errors = _tap(window)
    assert window.amr.active == "dummy"
    window._vehicle_amr.reset(2483.5)              # 차량이 2번째 줄에 있던 때의 위치
    window.amr.reset(2483.5)
    _calibrate(qtbot, window, events, "cal-d")
    assert window.amr.position == 0.0
    assert window._vehicle_amr.position == 0.0, "차량으로 다시 붙어도 옛 위치가 살아나지 않는다"
    window.close()


def test_drive_refused_before_moving_keeps_the_origin(qtbot) -> None:
    """출발 전에 접힌 주행(SetJob 거절 등)은 차량이 서 있었다 — 원점을 그대로 둔다. 출발한 뒤면 무효."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    _tap(window)
    session = window.erut_session
    session._calibrated = True
    session._calibrated_geometry = dict(GEOM)
    amr = window._vehicle_amr
    amr.reset(1000.0)
    amr._base, amr._running_seen = 1000.0, False
    amr.problem.emit("AMR 2구역: 명령이 거절됐습니다 — requires automatic mode")
    assert session._calibrated is True
    amr._running_seen = True
    amr.problem.emit("AMR 2구역: 차량 오류 305")
    assert session._calibrated is False
    assert "E1003" in session._errors
    window.close()
