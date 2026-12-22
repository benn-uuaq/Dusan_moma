"""RCS_AGV_인터페이스(2026-11-17)에 더한 칸 — 차량이 문서대로 채우면 RCS 가 바로 쓴다.

  RobotStatus: battery_pct · charging · estop · obstacle_stop · level_state · standoff_meas ·
               lap_state · lap_path_m · lap_origin_ok · lap_error (PLC 는 차량 노드가 맡아 칸이 없다)
  MeasureLap.srv(캘리브레이션 한 바퀴) · <ns>/start_request(차량 「작업 시작」 버튼)
"""

import threading
import time

import pytest

from smr_operator_ui.app import OperatorWindow
from smr_operator_ui.services.job_sequencer import SequencerState


def _window(qtbot):
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.erut.publish_event = lambda *a, **k: True
    window.erut.publish_res = lambda *a, **k: True
    window.ros_status.call_command = lambda name: True
    window.ros_status.send_value = lambda *a: True
    window.ros_status.send_pose = lambda *a: True
    return window


# ---- 칸 옮기기 ----------------------------------------------------------------------
def test_status_dict_keeps_known_values_and_drops_unknown_defaults() -> None:
    msg_mod = pytest.importorskip("vehicle_interfaces.msg")
    from smr_operator_ui.services.vehicle_client import status_to_dict
    blank = status_to_dict(msg_mod.RobotStatus())
    # 기본값은 「모름」 — 칸을 싣지 않는다(RCS 는 없는 칸을 조건에서 뺀다).
    for key in ("battery_pct", "charging", "level_ok", "standoff_meas"):
        assert key not in blank
    assert blank["estop"] is False and blank["lap_state"] == "IDLE"
    msg = msg_mod.RobotStatus(battery_pct=72, charging=True, level_state=0,
                              standoff_meas=1.5, estop=True, lap_state="DONE", lap_path_m=4.2,
                              lap_origin_ok=True)
    d = status_to_dict(msg)
    assert (d["battery_pct"], d["charging"], d["level_ok"]) == (72, True, False)
    assert "plc_connected" not in d and "plc_state" not in d, "PLC 전용 필드는 없다(AGV 판) — 701 로 본다"
    assert d["standoff_meas"] == 1.5 and d["estop"] is True
    assert (d["lap_state"], d["lap_path_m"], d["lap_origin_ok"]) == ("DONE", 4.2, True)


# ---- 안전 · 상태 반응 ------------------------------------------------------------------
def _vehicle_mode(window, status):
    window.amr.use_backend = getattr(window.amr, "use_backend", None)
    window.vehicle._online = True
    window.vehicle._last = dict(status)
    window.vehicle.status_changed.emit(dict(status))


def test_estop_stops_everything_and_raises_e1002(qtbot) -> None:
    window = _window(qtbot)
    raised: list[dict] = []
    original = window.erut_session.raise_error
    window.erut_session.raise_error = lambda fields: raised.append(fields) or original(fields)
    stops: list[int] = []
    window._stop_robot_scan = lambda: stops.append(1)
    _vehicle_mode(window, {"state": "STOP", "estop": True})
    assert raised[-1]["code"] == "E1002" and raised[-1]["level"] == "estop"
    assert stops == [1]
    _vehicle_mode(window, {"state": "STOP", "estop": False})
    assert "E1002" not in window.erut_session.error_codes()
    window.close()


def test_obstacle_stop_pauses_the_running_job(qtbot) -> None:
    window = _window(qtbot)
    window._start_robot_scan = lambda: None
    window._start_inspection()
    assert window.sequencer.state not in (SequencerState.IDLE, SequencerState.PAUSED)
    _vehicle_mode(window, {"state": "STOP", "obstacle_stop": True})
    assert window.sequencer.state is SequencerState.PAUSED
    assert "접근 감지" in window.main_screen.activity_label.text()
    window.close()


def test_level_and_estop_block_the_robot_ready_signal(qtbot) -> None:
    """로봇 팔을 뻗게 하는 차량 고정 확인(309)에 수평 · 비상정지를 더했다 — 모르면 뺀다."""
    window = _window(qtbot)
    for motion in (window.amr, window.lift, window.outrigger):
        motion.select("vehicle")
    window.outrigger.backend._position = 1.0
    base = {"state": "HOLD", "hold": "SET", "error_code": 0}

    def secured(status):
        window.vehicle._online = True
        window.vehicle._last = dict(status)
        return window._vehicle_secured()

    assert secured(base)                                       # 새 칸을 모르면 예전처럼
    assert secured({**base, "level_ok": True})
    assert not secured({**base, "level_ok": False})
    assert not secured({**base, "estop": True})
    window.close()


def test_battery_follows_the_vehicle_and_the_plc_lamp_is_not_a_placeholder(qtbot) -> None:
    """PLC 는 차량(AMR) 노드가 맡는다 — 상단 PLC 는 차량 상태로 본다(2026-11-20).

    11-17 에 뺀 PLC 표시는 늘 「연결됨」인 자리표시자였다. 다시 넣은 것은 차량 상태가 안 오면 「모름」,
    오면 「연결됨」, 차량 노드가 701(PLC_COMM_LOST)을 내면 「연결 실패」다.
    """
    window = _window(qtbot)
    infos: list[dict] = []
    window.erut_session.client.publish_info = lambda content: infos.append(content) or True
    assert "모름" in window.top_bar.badges["PLC"].state_label.text()
    _vehicle_mode(window, {"state": "STOP", "battery_pct": 64, "charging": False})
    assert "연결됨" in window.top_bar.badges["PLC"].state_label.text(), "차량 상태가 오고 701 이 없다"
    assert window.top_bar.battery_label.text() == "배터리  64%"
    # ERUT 에도 싣는다 — 상태 · 기능 목록.
    assert window.erut_session.battery_state() == {"battery": 64, "charging": False}
    assert "battery" in infos[-1]["capabilities"] and "charging" in infos[-1]["capabilities"]
    _vehicle_mode(window, {"state": "STOP"})
    assert window.top_bar.battery_label.text() == "배터리  -"
    assert window.erut_session.battery_state() == {}
    window.close()


def test_vehicle_start_button_only_announces_auto_ready(qtbot) -> None:
    """차량 「스타트」는 자동 운전 준비일 뿐 — RCS 는 계측을 돌리지 않는다(2026-12-10 현장: 팔이 받침대로 가고
    차량이 혼자 QR 정렬로 움직였다)."""
    window = _window(qtbot)
    window.main_screen.orbit_view.set_target_dimensions(1.3, 0.8)
    sent = []
    for name in ("set_job", "control", "measure_lap", "finish_job", "lift"):
        setattr(window.vehicle, name, lambda *a, _n=name, **k: sent.append(_n) or True)
    window.ros_status.call_command = lambda name: sent.append(name) or True
    window.vehicle.start_requested.emit()
    assert not window.erut_session.local_calibrating and not window._calibration_in_progress()
    assert sent == [], "차량 · 로봇에 아무것도 보내지 않는다"
    assert "자동 운전 준비" in window.main_screen.activity_label.text()
    window.close()


# ---- 모의기와 끝까지: measure_lap -----------------------------------------------------
def _sim_window(qtbot, tmp_path, monkeypatch, prefix, **params):
    pytest.importorskip("rclpy")
    vehicle_sim_node = pytest.importorskip("vehicle_sim.vehicle_sim_node")
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter
    ns = f"{prefix}{int(time.time() * 1000) % 100000}"
    monkeypatch.setenv("SMR_DATA_DIR", str(tmp_path / "data"))
    monkeypatch.setenv("SMR_VEHICLE_NS", ns)
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    events: list[tuple] = []
    window.erut.publish_event = lambda name, req, action, status_code=200, error=None, **kw: (
        events.append((name, action, status_code, {**kw, **({"error": error} if error else {})})) or True)
    window.erut.publish_res = lambda *a, **k: True
    window._start_robot_scan = lambda: None
    window.ros_status.start()
    sim = vehicle_sim_node.VehicleSim(parameter_overrides=[
        Parameter("namespace", value=ns), Parameter("outrigger_s", value=0.2),
        Parameter("align_s", value=0.3), *[Parameter(k, value=v) for k, v in params.items()]])
    executor = SingleThreadedExecutor()
    executor.add_node(sim)
    threading.Thread(target=executor.spin, daemon=True).start()

    def close():
        executor.shutdown()
        sim.destroy_node()
        window.ros_status.stop()
        window.close()
    return window, sim, events, close


def test_calibration_aligns_at_the_qr_with_the_simulator(qtbot, tmp_path, monkeypatch) -> None:
    """calibrate = measure_lap ALIGN(한 바퀴 없음) → 결과 (2026-11-24). 정렬 뒤 HOLD 는 하지 않는다(2026-12-01 —
    다음 start 에서 차량이 구역 가운데로 옮겨 가 그 자리에서 고정한다)."""
    window, sim, events, close = _sim_window(qtbot, tmp_path, monkeypatch, "vl")
    try:
        qtbot.waitUntil(lambda: window.vehicle.online, timeout=5000)
        qtbot.waitUntil(lambda: window.vehicle.supports("measure_lap"), timeout=5000)
        assert window.amr.active == "vehicle"
        modes: list[str] = []
        original = window.vehicle.measure_lap

        def record(*args, **kwargs):
            modes.append(kwargs.get("mode", ""))
            return original(*args, **kwargs)
        window.vehicle.measure_lap = record
        window._robot_at_home = True
        window._on_robot_task_state(3)
        window.erut_session.handle_request("calibrate", {"req_id": "cal-ml", "geometry": {"shape": "cylinder", "diameter": 300,
                                                         "height": 500}})
        qtbot.waitUntil(lambda: any(e[0] == "complete" and e[1] == "calibrate" for e in events),
                        timeout=15000)
        name, action, code, payload = [e for e in events if e[1] == "calibrate"][-1]
        assert code == 200, payload
        assert modes == ["ALIGN"], "LAP 은 쓰지 않는다 — 한 바퀴는 작업자가 돈다"
        # 잰 둘레가 없으니 싣지 않는다(계산값은 ERUT 대조를 무력하게 한다 — if-0.14 Q-57).
        assert "total_length_mm" not in payload
        assert sim.lap_origin_ok is True and sim.odometer == pytest.approx(0.0)
        qtbot.wait(1000)
        assert sim.hold != "SET" and window.outrigger.position == 0, "정렬 뒤 아웃트리거를 고정하지 않는다"
        assert window.amr.position == pytest.approx(0.0), "QR 자리가 원점"
    finally:
        close()


def test_calibration_fails_when_the_vehicle_refuses_alignment(qtbot, tmp_path, monkeypatch) -> None:
    """차량이 measure_lap(ALIGN)을 거절하면 캘리브레이션은 실패다 — 예전처럼 SetJob 한 바퀴로 대신하지 않는다
    (AGV 제어 노드는 QR 피드백이 정해질 때까지 measure_lap 을 거절한다, 2026-11-23)."""
    window, sim, events, close = _sim_window(qtbot, tmp_path, monkeypatch, "vk", lap_supported=False)
    try:
        qtbot.waitUntil(lambda: window.vehicle.online, timeout=5000)
        qtbot.waitUntil(lambda: window.vehicle.supports("measure_lap"), timeout=5000)
        window._robot_at_home = True
        window._on_robot_task_state(3)
        window.erut_session.handle_request("calibrate", {"req_id": "cal-fb", "geometry": {
            "shape": "cylinder", "diameter": 300, "height": 500}})
        qtbot.waitUntil(lambda: any(e[0] == "complete" and e[1] == "calibrate" for e in events),
                        timeout=15000)
        name, action, code, payload = [e for e in events if e[1] == "calibrate"][-1]
        assert code == 500
        assert "QR 정렬" in payload["error"]["detail"]
        assert sim.odometer == pytest.approx(0.0) and sim.hold == "RELEASE", "달리지도 고정하지도 않는다"
        assert window.erut_session._calibrated is False
    finally:
        close()


# ---- 비상정지 — 차량(PLC) · 로봇 컨트롤러 어느 쪽이든 (2026-11-18) -----------------------------
def test_robot_controller_estop_stops_all_and_reports_once(qtbot) -> None:
    """로봇 컨트롤러 비상정지 → 로봇 · 작업을 세우고 E1002. 차량과 같이 서는 것은 안전 회로가 맡는다 —
    RCS 는 <ns>/robot_estop 에 내지 않는다(AGV 노드가 PLC 비상정지를 내는 토픽, 2026-11-23)."""
    window = _window(qtbot)
    raised: list[dict] = []
    original = window.erut_session.raise_error
    window.erut_session.raise_error = lambda fields: raised.append(fields) or original(fields)
    assert not hasattr(window.vehicle, "send_robot_estop")
    stops: list[int] = []
    window._stop_robot_scan = lambda: stops.append(1)
    window.ros_status.estop_changed.emit(True)
    assert raised[-1]["code"] == "E1002" and "로봇 컨트롤러" in raised[-1]["detail"]
    assert stops == [1]
    assert "비상정지" in window.top_bar.badges["Cobot"].state_label.text()
    # 차량도 비상정지로 알려 와도 E1002 는 하나뿐이다.
    _vehicle_mode(window, {"state": "STOP", "estop": True})
    assert [f["code"] for f in raised].count("E1002") == 1
    # 로봇 쪽만 풀면 아직 비상정지다 — 둘 다 풀려야 푼다.
    window.ros_status.estop_changed.emit(False)
    assert "E1002" in window.erut_session.error_codes()
    _vehicle_mode(window, {"state": "STOP", "estop": False})
    assert "E1002" not in window.erut_session.error_codes()
    window.close()


def test_vehicle_plc_estop_from_the_simulator(qtbot, tmp_path, monkeypatch) -> None:
    """차량(PLC) 비상정지 — 모의기(= AGV 노드)가 robot_status.estop 과 <ns>/robot_estop 으로 낸다. RCS 는 E1002 를
    하나 내고, 그 토픽에 발행하지 않는다. 비상정지 동안 차량은 움직이는 명령을 거절한다."""
    pytest.importorskip("rclpy")
    vehicle_sim_node = pytest.importorskip("vehicle_sim.vehicle_sim_node")
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter
    ns = f"ve{int(time.time() * 1000) % 100000}"
    monkeypatch.setenv("SMR_DATA_DIR", str(tmp_path / "data"))
    monkeypatch.setenv("SMR_VEHICLE_NS", ns)
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.erut.publish_event = lambda *a, **k: True
    window.erut.publish_res = lambda *a, **k: True
    window.ros_status.call_command = lambda name: True
    window.ros_status.send_value = lambda *a: True
    window._stop_robot_scan = lambda: None
    window.ros_status.start()
    sim = vehicle_sim_node.VehicleSim(parameter_overrides=[Parameter("namespace", value=ns)])
    executor = SingleThreadedExecutor()
    executor.add_node(sim)
    threading.Thread(target=executor.spin, daemon=True).start()
    try:
        qtbot.waitUntil(lambda: window.vehicle.online, timeout=5000)
        assert sim.count_publishers(f"{ns}/robot_estop") == 1, "robot_estop 은 차량만 낸다"
        sim.set_parameters([Parameter("estop", value=True)])
        qtbot.waitUntil(lambda: window.vehicle.last_status.get("estop") is True, timeout=5000)
        qtbot.waitUntil(lambda: "E1002" in window.erut_session.error_codes(), timeout=3000)
        from vehicle_interfaces.srv import SetJob
        res = sim.on_set_job(SetJob.Request(job_id="J-1", set_dist=1.0, set_speed=0.1, radius=1.0),
                             SetJob.Response())
        assert res.success is False and "E-STOP" in res.message      # 비상정지 동안 움직이는 명령을 거절한다
        sim.set_parameters([Parameter("estop", value=False)])
        qtbot.waitUntil(lambda: "E1002" not in window.erut_session.error_codes(), timeout=5000)
    finally:
        executor.shutdown()
        sim.destroy_node()
        window.ros_status.stop()
        window.close()


# ---- 차량 오류 번호(error_code) — 서 있을 때 생긴 오류 · 리셋 (2026-11-19) ---------------------------
def _alarm_texts(window) -> list[str]:
    lst = window.cobot_manual_screen.alarm_list
    return [lst.item(i).text() for i in range(lst.count())]


def test_vehicle_error_while_idle_only_alarms(qtbot) -> None:
    window = _window(qtbot)
    _vehicle_mode(window, {"state": "STOP", "error_code": 0})
    _vehicle_mode(window, {"state": "ERROR", "error_code": 301, "error_msg": "OUTRIGGER_SET_FAILED"})
    assert "[E2001] 차량: 차량 오류 301 OUTRIGGER_SET_FAILED" in _alarm_texts(window)[0]
    assert "E2001" not in window.erut_session.error_codes(), "쉬는 중이면 ERUT 장애로 올리지 않는다"
    window.close()


def test_vehicle_error_during_a_job_stops_it_with_e2001(qtbot) -> None:
    window = _window(qtbot)
    window._start_robot_scan = lambda: None
    window._start_inspection()
    assert window._job_running()
    _vehicle_mode(window, {"state": "ERROR", "error_code": 304, "error_msg": "OUTRIGGER_LOST"})
    assert "E2001" in window.erut_session.error_codes()
    assert window.sequencer.state in (SequencerState.STOPPED, SequencerState.IDLE)
    window.close()


def test_alarm_reset_also_resets_the_vehicle(qtbot) -> None:
    window = _window(qtbot)
    sent: list[dict] = []
    window.vehicle.control = lambda state="", reset=False, job_cancel=False: sent.append(
        {"state": state, "reset": reset}) or True
    _vehicle_mode(window, {"state": "ERROR", "error_code": 201, "error_msg": "LIFT_MOTOR_FAULT"})
    window._reset_alarms()
    assert {"state": "", "reset": True} in sent
    window.close()


def test_saved_speed_and_standoff_go_out_with_the_next_drive_job(qtbot, tmp_path, monkeypatch) -> None:
    """차량 설정 「저장」은 차량에 바로 쏘지 않는다 — AGV 노드에 값만 바꾸는 명령이 없어 다음 주행 작업
    (SetJob.set_speed · standoff)에 실려 간다. 달리는 중인 작업은 처음 받은 값 그대로 끝까지 간다(2026-11-24 검토)."""
    window, sim, events, close = _sim_window(qtbot, tmp_path, monkeypatch, "vs")
    try:
        qtbot.waitUntil(lambda: window.vehicle.online, timeout=5000)
        assert window.amr.active == "vehicle"
        vehicle = window.screens["vehicle"]

        def save(speed, _standoff=None):
            # 모재 거리는 850 mm 고정(2026-12-08) — 속도만 바꾼다.
            vehicle.field(vehicle.SPEED_FIELD).setValue(speed)
            vehicle.save_requested.emit("vehicle", vehicle.values())

        said: list[str] = []
        window.main_screen.show_activity = said.append
        save(300, 400)
        assert sim.job is None or sim.job.set_speed != pytest.approx(0.3), "저장만으로는 차량에 아무것도 안 간다"
        assert any("다음 주행부터" in t and "300 mm/s" in t and "850 mm" in t for t in said)
        window.amr.move_to(window.amr.position + 600, " mm")
        qtbot.waitUntil(lambda: sim.job is not None and sim.state == "RUNNING", timeout=5000)
        assert (sim.job.set_speed, sim.job.standoff) == (pytest.approx(0.3), pytest.approx(0.85))

        save(500, 600)                                         # 달리는 중에 저장
        assert any("처음 받은 값 그대로" in t for t in said[-2:])
        assert "차량 형상값을 넣지 않았습니다" in said[-1], "달리는 중에는 형상값(SetParms)도 보내지 않는다"
        assert (sim.job.set_speed, sim.job.standoff) == (pytest.approx(0.3), pytest.approx(0.85)), \
            "달리는 작업은 바뀌지 않는다"
        qtbot.waitUntil(lambda: not window.amr.moving, timeout=10000)

        # 다음 주행(작업 끝 → 새 작업)부터 새 값이다.
        finished = []
        window._vehicle_finish.arrived.connect(lambda: finished.append(1))
        window._vehicle_finish.move_to(0)
        qtbot.waitUntil(lambda: bool(finished), timeout=5000)
        window.amr.move_to(window.amr.position + 100, " mm")
        qtbot.waitUntil(lambda: sim.job is not None and sim.job.set_speed == pytest.approx(0.5), timeout=5000)
        assert sim.job.standoff == pytest.approx(0.85)
        qtbot.waitUntil(lambda: not window.amr.moving, timeout=10000)
    finally:
        close()


def test_calibration_alignment_uses_saved_not_typed_values(qtbot) -> None:
    """QR 정렬(measure_lap)도 주행과 같이 저장한 값 — 입력칸에 쳐 두기만 한 값은 쓰지 않는다."""
    window = _window(qtbot)
    vehicle = window.screens["vehicle"]
    vehicle.field(vehicle.SPEED_FIELD).setValue(250)
    vehicle.save_requested.emit("vehicle", vehicle.values())
    vehicle.field(vehicle.SPEED_FIELD).setValue(900)           # 저장 안 함
    sent: list[tuple] = []
    window.vehicle.measure_lap = lambda job_id, speed, standoff, dist, mode="": sent.append((speed, standoff, mode)) or True
    window._start_measured_lap({"limit_s": 0})
    assert sent == [(pytest.approx(0.25), pytest.approx(0.85), "ALIGN")]     # 모재 거리 850 고정
    window._lap_timer().stop()
    window.close()


@pytest.mark.parametrize("how", ["rcs_stop", "erut_abort"])
def test_stop_and_abort_cancel_the_vehicle_job(qtbot, tmp_path, monkeypatch, how) -> None:
    """RCS 「정지」 · ERUT 정지(abort) → 차량에 STOP + job_cancel — 남은 작업이 없어 다음 주행이 받아들여진다
    (2026-11-24 검토)."""
    window, sim, _events, close = _sim_window(qtbot, tmp_path, monkeypatch, "vc")
    try:
        qtbot.waitUntil(lambda: window.vehicle.online, timeout=5000)
        assert window.amr.active == "vehicle"
        sent: list[tuple] = []
        original = window.vehicle.control
        window.vehicle.control = lambda state="", reset=False, job_cancel=False: (
            sent.append((state, job_cancel)), original(state, reset=reset, job_cancel=job_cancel))[1]
        vehicle = window.screens["vehicle"]
        vehicle.field(vehicle.SPEED_FIELD).setValue(100)
        vehicle.save_requested.emit("vehicle", vehicle.values())
        window.amr.move_to(window.amr.position + 2000, " mm")       # 0.1 m/s 로 20 s — 도중에 끊는다
        qtbot.waitUntil(lambda: sim.state == "RUNNING", timeout=5000)
        if how == "rcs_stop":
            window._stop_inspection()
        else:
            window.erut_session.handle_request("abort", {"req_id": "ab-1"})
        assert ("STOP", True) in sent
        qtbot.waitUntil(lambda: sim.state == "STOP" and sim.job is None, timeout=3000)
        accepted: list[bool] = []
        window.vehicle.command_result.connect(lambda name, ok, _m: accepted.append(ok) if name == "set_job" else None)
        window.amr.move_to(window.amr.position + 100, " mm")
        qtbot.waitUntil(lambda: bool(accepted), timeout=3000)
        assert accepted[-1] is True, "남은 작업이 없어 새 작업을 받는다"
        window.amr.cancel()
    finally:
        close()


def test_lift_finish_off_target_fails_quickly_with_the_simulator(qtbot, tmp_path, monkeypatch) -> None:
    """PLC 가 목표 옆에 세우고 FINISH 를 내면 180 s 를 기다리지 않고 바로 알린다(2026-11-24 현장 780 mm)."""
    window, sim, _events, close = _sim_window(qtbot, tmp_path, monkeypatch, "vf", lift_stop_error=0.012)
    try:
        qtbot.waitUntil(lambda: window.vehicle.online, timeout=5000)
        problems: list[str] = []
        window._vehicle_lift.problem.connect(problems.append)
        window._vehicle_lift.speed_mps = 0.2
        sim.hold, sim.state = "SET", "HOLD"
        qtbot.waitUntil(lambda: window.vehicle.last_status.get("state") == "HOLD", timeout=3000)
        window._vehicle_lift.move_to(780.0, " mm")
        qtbot.waitUntil(lambda: bool(problems), timeout=10000)
        assert "도착했다고 했지만" in problems[0] and "목표 780 mm" in problems[0]
        assert sim.lift_state == "FINISH"
    finally:
        close()


def test_charging_text_refits_the_top_bar_instead_of_being_cut(qtbot) -> None:
    """「충전 중」은 둘째 줄 — 한 줄에 붙이면 상단 바 끝의 배터리가 잘렸다(2026-12-03)."""
    window = _window(qtbot)
    bar = window.top_bar
    bar.resize(4000, bar.height())
    bar._rescale_to_fit()
    bar.resize(bar.layout().sizeHint().width() + 4, bar.height())
    bar._rescale_to_fit()
    _vehicle_mode(window, {"state": "STOP", "battery_pct": 64, "charging": False})
    assert bar.battery_label.text() == "배터리  64%"
    _vehicle_mode(window, {"state": "STOP", "battery_pct": 64, "charging": True})
    assert bar.battery_label.text() == "배터리  64%\n충전 중"
    assert bar.layout().sizeHint().width() <= bar.width(), "충전 중까지 상단 바 안에 들어간다"
    window.close()


def test_rcs_start_is_refused_below_the_battery_limit(qtbot) -> None:
    """RCS 「검사 시작」 · 「정렬 시작」도 차량 설정 「배터리 최소」 아래면 시작하지 않는다(2026-12-03)."""
    window = _window(qtbot)
    window._vehicle_mode = lambda: "vehicle"
    window.vehicle._node = object()
    window.screens["vehicle"].field("배터리 최소").setValue(30)
    _vehicle_mode(window, {"state": "STOP", "battery_pct": 25, "charging": False})

    window._start_inspection()
    assert window.sequencer.state is SequencerState.IDLE
    assert "배터리 25%" in window.main_screen.activity_label.text()
    assert window.erut_session.low_battery() == (25, 30), "ERUT 요청도 같은 기준으로 거절한다"
    _vehicle_mode(window, {"state": "STOP", "battery_pct": 30, "charging": False})
    assert window._vehicle_start_blocker() == ""
    window.vehicle._node = None
    window.close()


def _diagnostics(mode=None, name="steer_agv: PLC feedback", state=None, auto_ready=None):
    """AGV 노드 /diagnostics 한 건 대역 — PLC 피드백이 살아 있으면 mode(DM001) · state(DM002) 칸이 있다.

    auto_ready(DM031)는 노드처럼 str(bool) — "True" / "False" 로 싣는다.
    """
    from types import SimpleNamespace as NS
    values = [NS(key="connection_generation", value="1")]
    if mode is not None:
        values.append(NS(key="mode", value=str(mode)))
    if state is not None:
        values.append(NS(key="state", value=str(state)))
    if auto_ready is not None:
        values.append(NS(key="auto_ready", value=str(bool(auto_ready))))
    return NS(status=[NS(name="other node", values=[NS(key="mode", value="9")]), NS(name=name, values=values)])


def test_plc_mode_is_read_from_the_agv_diagnostics() -> None:
    from smr_operator_ui.services.vehicle_client import plc_mode_from_diagnostics

    assert plc_mode_from_diagnostics(_diagnostics(2)) == 2
    assert plc_mode_from_diagnostics(_diagnostics(0)) == 0
    assert plc_mode_from_diagnostics(_diagnostics(None)) == -1, "PLC 피드백이 끊기면 모드 칸이 없다"
    assert plc_mode_from_diagnostics(_diagnostics(2, name="someone else")) is None


def test_system_mode_and_clock_sit_on_the_bottom_line(qtbot) -> None:
    """맨 아래 한 줄 — 시스템 모드(자동 · 코봇 · 차량)와 날짜 · 시간, 상단에는 시계가 없다(2026-12-03)."""
    window = _window(qtbot)
    bottom = window.bottom_bar
    assert not hasattr(window.top_bar, "clock")
    assert "날짜" in bottom.clock.text() and "시간" in bottom.clock.text() and "\n" not in bottom.clock.text()
    assert bottom.mode_label.text() == "● 모름"

    window.vehicle._on_diagnostics(_diagnostics(2))
    assert (bottom.mode_label.text(), bottom.mode_label.property("mode")) == ("● 자동", "auto")
    window.vehicle._on_diagnostics(_diagnostics(0))
    assert (bottom.mode_label.text(), bottom.mode_label.property("mode")) == ("● 코봇", "manual")
    window.vehicle._on_diagnostics(_diagnostics(1))
    assert bottom.mode_label.text() == "● 차량"
    window.vehicle._on_diagnostics(_diagnostics(None))
    assert bottom.mode_label.text() == "● 모름"

    # 진단이 끊기면(2 s) 마지막 모드를 남겨 두지 않는다.
    window.vehicle._on_diagnostics(_diagnostics(2))
    window.vehicle._plc_mode_time -= window.vehicle.STALE_S + 0.1
    window.vehicle._check_online()
    assert bottom.mode_label.text() == "● 모름"
    window.close()


def test_badges_lean_toward_the_logo_and_the_battery_keeps_its_room(qtbot) -> None:
    """남는 폭은 로고 쪽 2 : 배터리 쪽 1 — 배지를 로고 쪽으로 당기고 배터리 칸은 「배터리  100%」 폭을 늘 둔다."""
    window = _window(qtbot)
    bar = window.top_bar
    bar.resize(2000, bar.height())
    bar._rescale_to_fit()
    bar.layout().activate()
    amr, erut, battery = bar.badges["AMR"], bar.badges["ERUT"], bar.battery_label
    brand_end = bar.layout().itemAt(0).widget().geometry().right()
    gap_logo = amr.geometry().left() - brand_end
    gap_battery = battery.geometry().left() - erut.geometry().right()
    assert gap_logo > gap_battery > 14, "배지가 로고 쪽으로 붙되 배터리 앞에도 여유가 있다"
    need = battery.fontMetrics().horizontalAdvance("배터리  100%")
    assert battery.minimumWidth() >= need
    bar.set_battery(100, True)
    assert battery.width() >= need
    window.close()


@pytest.mark.real_plc_mode
def test_rcs_refuses_erut_and_local_starts_unless_the_plc_is_automatic(qtbot) -> None:
    """PLC 시스템 모드가 자동이 아니면 — 모를 때도 — ERUT(query · 세우는 명령 빼고) · 「검사 시작」을
    거절한다(2026-12-03 · 12-22)."""
    window = _window(qtbot)
    res: list[dict] = []
    window.erut.publish_res = lambda req_id, action, status, error=None, **extra: res.append(
        {"action": action, "status": status, "error": error or {}}) or True
    session = window.erut_session

    # 진단이 안 온다(차량 제어 「자동 (차량이 있으면 차량)」) — 모르니 거절.
    assert "알 수 없습니다" in window._system_mode_blocker()
    session.handle_request("home", {"req_id": "h1"})
    assert (res[-1]["status"], res[-1]["error"].get("code")) == (409, "E6101")
    for action in ("pause", "abort"):
        session.handle_request(action, {"req_id": action})
        assert res[-1]["status"] == 200, "모드를 몰라도 세울 수는 있어야 한다"
    session.handle_request("query", {"req_id": "q1"})
    assert res[-1]["status"] == 200
    window._start_inspection()
    assert window.sequencer.state is SequencerState.IDLE
    assert "알 수 없습니다" in window.main_screen.activity_label.text()

    window.vehicle._on_diagnostics(_diagnostics(0))
    assert "「코봇」(수동)" in window._system_mode_blocker()
    session.handle_request("reset", {"req_id": "r1"})
    assert res[-1]["error"].get("code") == "E6101" and "코봇" in res[-1]["error"].get("detail", "")

    window.vehicle._on_diagnostics(_diagnostics(2))
    assert window._system_mode_blocker() == ""
    session.handle_request("reset", {"req_id": "r2"})
    assert res[-1]["status"] == 200, "자동이면 받는다"

    # 「더미 (차량 없이)」 시험은 PLC 가 없어 보지 않는다.
    window.vehicle._on_diagnostics(_diagnostics(None))
    combo = window.screens["connection"].field("차량 제어")
    combo.setCurrentIndex(combo.findText("더미 (차량 없이)"))
    assert window._system_mode_blocker() == ""
    window.close()


def test_set_job_refusal_shows_the_plc_mode_and_state_now(qtbot) -> None:
    """현장(2026-12-10) — 자동 모드인데 「자동 모드(2)가 아니다」로 읽혔다. AGV 노드는 모드 · 상태(DM002) ·
    진행 중 RUN · 리프트 중 하나라도 걸리면 같은 한 줄로 거절하므로 RCS 가 지금 PLC 값을 붙인다."""
    window = _window(qtbot)
    window.vehicle._on_diagnostics(_diagnostics(2, state=4))
    assert window.vehicle.plc_state == 4
    window.vehicle._last = {"state": "PAUSED", "lift_state": "STOP"}
    window._show_vehicle_command_result("set_job", False, "set_job requires idle automatic mode")
    text = window.main_screen.activity_label.text()
    assert "자동 모드에서 차량이 서 있고" in text and "진행 중인 주행 · 리프트" in text
    assert "지금 PLC 모드 2(자동) · 상태 4(일시정지 PAUSE) · 차량 PAUSED · 리프트 STOP" in text
    window.vehicle._on_diagnostics(_diagnostics(None))
    assert window.vehicle.plc_state == -1, "PLC 피드백이 끊기면 상태도 모른다"


def test_other_refusals_do_not_get_the_plc_values(qtbot) -> None:
    window = _window(qtbot)
    window.vehicle._on_diagnostics(_diagnostics(2, state=0))
    window._show_vehicle_command_result("set_job", False, "busy, missing or duplicate job_id")
    assert "지금 PLC" not in window.main_screen.activity_label.text()


def test_inspection_is_not_started_during_calibration(qtbot) -> None:
    """차량 「스타트」를 누르면 RCS 가 계측을 시작한다 — 그동안 검사 시작은 차량에 주행 작업을 보내지 않는다."""
    window = _window(qtbot)
    sent = []
    window.vehicle.set_job = lambda *a, **k: sent.append(a) or True
    window._local_calibration = True
    window._start_inspection()
    assert "정렬(캘리브레이션) 중" in window.main_screen.activity_label.text()
    assert window.sequencer.state is SequencerState.IDLE and sent == []


# ---- 자동 운전 준비(DM031) — 차량 「스톱」도 알린다 (2026-12-10) -----------------------------------------
def test_auto_ready_is_read_from_the_agv_diagnostics(qtbot) -> None:
    """노드는 BOOL 을 "True" / "False" 로 싣는다. 바뀔 때만 알리고, 진단이 끊기면 모름(-1)."""
    from smr_operator_ui.services.vehicle_client import VehicleClient, plc_flag_from_diagnostics

    assert plc_flag_from_diagnostics(_diagnostics(2, auto_ready=True), "auto_ready") == 1
    assert plc_flag_from_diagnostics(_diagnostics(2, auto_ready=False), "auto_ready") == 0
    assert plc_flag_from_diagnostics(_diagnostics(None), "auto_ready") == -1, "PLC 피드백이 끊기면 칸이 없다"
    assert plc_flag_from_diagnostics(_diagnostics(2, name="other"), "auto_ready") is None

    client = VehicleClient()
    seen = []
    client.auto_ready_changed.connect(seen.append)
    client._on_diagnostics(_diagnostics(2, auto_ready=True))
    client._on_diagnostics(_diagnostics(2, auto_ready=True))
    client._on_diagnostics(_diagnostics(2, auto_ready=False))
    assert seen == [1, 0] and client.auto_ready == 0
    client._plc_mode_time -= client.STALE_S + 1
    client._auto_ready_time -= client.STALE_S + 1
    client._check_online()
    assert seen == [1, 0, -1], "진단이 끊기면 마지막 값을 그대로 두지 않는다"


def test_start_request_bool_is_the_auto_ready_flag(qtbot) -> None:
    """2026-12-11 AGV 판 — <ns>/start_request 는 std_msgs/Bool: true 자동 운전 대기 · false 외부 정지(DM031).
    상태 주기로 늘 오므로 바뀔 때만 알리고, 0 → 1 에서만 차량 「스타트」(start_requested)를 낸다."""
    from types import SimpleNamespace as NS

    from smr_operator_ui.services.vehicle_client import VehicleClient

    client = VehicleClient()
    seen, starts = [], []
    client.auto_ready_changed.connect(seen.append)
    client.start_requested.connect(lambda: starts.append(1))
    client._on_start_request(NS(data=True))           # 모름 → 1 (노드에 처음 붙음) — 스타트로 알리지 않는다
    client._on_start_request(NS(data=True))
    assert seen == [1] and starts == []
    client._on_start_request(NS(data=False))          # 외부 정지
    client._on_start_request(NS(data=True))           # 차량 「스타트」
    assert seen == [1, 0, 1] and starts == [1]
    client._on_diagnostics(_diagnostics(2))           # 진단에 auto_ready 칸이 없어도 start_request 가 살아 있으면 둔다
    assert client.auto_ready == 1
    client._auto_ready_time -= client.STALE_S + 1
    client._check_online()
    assert client.auto_ready == -1, "start_request 와 진단이 다 끊기면 모름"


def test_vehicle_stop_shows_a_notice_and_the_bottom_bar_follows(qtbot, monkeypatch) -> None:
    """차량 「스톱」을 눌러도 RCS 알림이 「스타트 — 준비됐습니다」에 머물렀다(2026-12-10 현장)."""
    from smr_operator_ui.services.vehicle_client import VehicleClient
    monkeypatch.setattr(VehicleClient, "plc_mode", property(lambda self: self._plc_mode))   # conftest 는 2 로 묶는다
    window = _window(qtbot)
    sent = []
    for name in ("set_job", "control", "measure_lap", "finish_job", "lift"):
        setattr(window.vehicle, name, lambda *a, _n=name, **k: sent.append(_n) or True)
    bar = window.bottom_bar
    assert bar.ready_label.text() == "모름"
    window.vehicle._on_diagnostics(_diagnostics(2, auto_ready=False))
    assert "아님" in bar.ready_label.text()
    assert "스톱" not in window.main_screen.activity_label.text(), "처음 받은 0 은 알리지 않는다"
    window.vehicle._on_diagnostics(_diagnostics(2, auto_ready=True))     # 0 → 1 이면 start_requested 도 낸다
    assert "준비됨" in bar.ready_label.text() and bar.ready_label.property("mode") == "auto"
    assert "스타트" in window.main_screen.activity_label.text()
    window.vehicle._on_diagnostics(_diagnostics(2, auto_ready=False))
    text = window.main_screen.activity_label.text()
    assert "「스톱」" in text and "자동 운전이 멈췄습니다" in text and "수동" not in text
    assert "아님" in bar.ready_label.text() and bar.ready_label.property("mode") == "unknown"
    assert sent == [], "알리기만 한다 — 차량에 아무것도 보내지 않는다"

    window.vehicle._on_diagnostics(_diagnostics(2, auto_ready=True))
    window.vehicle._on_diagnostics(_diagnostics(0, auto_ready=False))
    assert "「코봇」 모드" in window.main_screen.activity_label.text(), "자동 모드가 풀려 준비가 내려간 것도 알린다"

    window.vehicle._on_diagnostics(_diagnostics(2, auto_ready=True))
    assert "스타트" in window.main_screen.activity_label.text(), "0 → 1 은 진단으로 와도 차량 「스타트」로 알린다"
    window.main_screen.show_activity("다른 알림")
    window.vehicle._plc_mode_time -= window.vehicle.STALE_S + 1
    window.vehicle._auto_ready_time -= window.vehicle.STALE_S + 1
    window.vehicle._check_online()                   # 진단 · start_request 끊김 → 모름
    window.vehicle._on_diagnostics(_diagnostics(2, auto_ready=False))
    assert window.main_screen.activity_label.text() == "다른 알림", "모름을 거친 변화(노드 재접속)는 알리지 않는다"
    window.close()
