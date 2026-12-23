"""차량 제어 — 실제 ROS 위에서 모의기(vehicle_sim)와 끝까지 돌려 본다.

워크스페이스를 소싱해야(vehicle_interfaces·vehicle_sim) 돈다. 아니면 건너뛴다:
    source /opt/ros/humble/setup.bash && source install/setup.bash
"""

import threading
import time

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("vehicle_interfaces")
vehicle_sim_node = pytest.importorskip("vehicle_sim.vehicle_sim_node")

from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402

from smr_operator_ui.app import OperatorWindow  # noqa: E402


def _start(qtbot, tmp_path, monkeypatch, prefix: str, **params):
    ns = f"{prefix}{int(time.time() * 1000) % 100000}"      # 다른 시험·모의기와 섞이지 않게
    monkeypatch.setenv("SMR_DATA_DIR", str(tmp_path / "data"))
    monkeypatch.setenv("SMR_VEHICLE_NS", ns)
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.ros_status.start()
    values = {"outrigger_s": 0.3, "lift_speed": 0.5, "drive_speed": 0.5, **params}
    sim = vehicle_sim_node.VehicleSim(parameter_overrides=[
        Parameter("namespace", value=ns), *(Parameter(k, value=v) for k, v in values.items())])
    executor = SingleThreadedExecutor()
    executor.add_node(sim)
    threading.Thread(target=executor.spin, daemon=True).start()
    qtbot.waitUntil(lambda: window.vehicle.online, timeout=5000)
    # 차량 제어 기본값은 '자동' — 상태가 들어오면 스스로 차량으로 붙는다.
    assert window.amr.active == "vehicle"
    vehicle = window.screens["vehicle"]
    vehicle.field(vehicle.SPEED_FIELD).setValue(500)        # 앞 시험이 저장한 값과 상관없게
    vehicle.field(vehicle.LIFT_SPEED_FIELD).setValue(200)   # 자동 리프트 0.2 m/s(AGV 노드 상한)
    window._apply_vehicle_settings()
    return window, sim, executor


def _stop(window, sim, executor) -> None:
    executor.shutdown()
    sim.destroy_node()
    window.ros_status.stop()
    window.close()


@pytest.mark.real_plc_mode          # 모의기가 /diagnostics 로 내는 PLC 모드를 그대로 본다(2026-12-09)
def test_vehicle_moves_through_the_real_interfaces(qtbot, tmp_path, monkeypatch) -> None:
    window, sim, executor = _start(qtbot, tmp_path, monkeypatch, "vt")
    try:
        with qtbot.waitSignal(window.amr.arrived, timeout=8000):
            window.amr.move_to(300.0, " mm")
        assert window.amr.position == 300.0
        # 도착하면 차량이 스스로 HOLD(아웃트리거 고정)한다 — AGV 노드와 같다.
        assert sim.state == "HOLD" and sim.hold == "SET"
        # SetJob.radius = 검사 대상 바깥 지름 / 2 [m], job_id 는 RCS-<켠 시각>-0001
        assert sim.radius == pytest.approx(window._outer_radius_mm() / 1000.0) and sim.radius > 0
        assert sim.job.job_id.startswith("RCS-") and sim.job.job_id.endswith("-0001")
        with qtbot.waitSignal(window.outrigger.arrived, timeout=2000):
            window.outrigger.move_to(1, " 고정")          # 이미 고정 — 바로 끝
        assert window._vehicle_lift.speed_mps == pytest.approx(0.2)
        with qtbot.waitSignal(window.lift.arrived, timeout=8000):
            window.lift.move_to(400.0, " mm")          # 자동 — lift_control
        # 도착은 5 mm 안에서 낸다(AGV 노드 허용 오차) — 표시는 리프트가 마저 선 뒤의 값을 기다려 본다.
        qtbot.waitUntil(lambda: window.vehicle.last_status["lift_h"] == pytest.approx(0.4), timeout=3000)
        qtbot.waitUntil(lambda: window.screens["manual"].lift_value.text() == "400 mm", timeout=3000)
        # 수동 화면 리프트 — 자동 모드(2)에서는 ManualCommand 가 거절되므로 자동 리프트(lift_control)로 보낸다
        # (2026-12-09). 모의기는 AGV 노드처럼 /diagnostics 로 PLC 모드를 알린다.
        said: list[str] = []
        window.main_screen.show_activity = said.append
        qtbot.waitUntil(lambda: window.vehicle.plc_mode == 2, timeout=3000)
        with qtbot.waitSignal(window.lift.arrived, timeout=8000):
            window._manual_lift(0.6)
        assert any("자동 모드" in text for text in said)
        sim.set_parameters([Parameter("mode", value=0)])          # 코봇 수동 — ManualCommand(cmd_mv_lift)
        qtbot.waitUntil(lambda: window.vehicle.plc_mode == 0, timeout=3000)
        window._manual_lift(0.5)
        qtbot.waitUntil(lambda: abs(window.vehicle.last_status["lift_h"] - 0.5) < 1e-6, timeout=5000)
        assert any("리프트(수동)" in text for text in said)
        # 위치 다시 맞추기 — ResetOdometry(x · y · yaw)
        window._reset_vehicle_odometry(1.5, -0.25, 0.3)
        qtbot.waitUntil(lambda: window.vehicle.last_status.get("y") == pytest.approx(-0.25), timeout=3000)
        status = window.vehicle.last_status
        assert status["x"] == pytest.approx(1.5) and status["yaw"] == pytest.approx(0.3)
        qtbot.waitUntil(lambda: any("위치를 x 1.500 m" in text for text in said), timeout=3000)
        # 수동 제어는 차량 상태가 들어오면 열린다. 로봇 태스크가 도는 중이면
        # 안전 인터락이 잠그므로(다른 노드가 500=1 을 내보낼 수 있다) 쉬는 것으로 둔다.
        window._on_robot_task_state(3)
        qtbot.waitUntil(lambda: window.screens["manual"].jog_buttons["cmd_mv_fwd"].isEnabled(),
                        timeout=3000)
    finally:
        _stop(window, sim, executor)


def test_next_drive_sends_finish_after_lowering_the_lift(qtbot, tmp_path, monkeypatch) -> None:
    """작업 끝(RobotControl state FINISH) — 차량은 도착하면 HOLD 하고, FINISH 를 받아야 아웃트리거를 올린다.

    다음 주행 전 순서: 리프트 0 → FINISH(홀딩 해제 · 아웃트리거 올림) → SetJob → (STOP 이 되면) RUNNING → HOLD.
    """
    window, sim, executor = _start(qtbot, tmp_path, monkeypatch, "vf")
    said: list[str] = []
    try:
        with qtbot.waitSignal(window.amr.arrived, timeout=8000):
            window.amr.move_to(300.0, " mm")
        first_job = sim.job.job_id
        with qtbot.waitSignal(window.lift.arrived, timeout=8000):
            window.lift.move_to(400.0, " mm")

        window.main_screen.show_activity = said.append
        with qtbot.waitSignal(window.amr.arrived, timeout=15000):
            window._prepare_to_drive(lambda: window.amr.move_to(600.0, " mm", label="다음 구역"))
        assert window.amr.position == 600.0
        lowered = next(i for i, t in enumerate(said) if "리프트를 내립니다" in t)
        finished = next(i for i, t in enumerate(said) if "작업 끝(finish)" in t)
        assert lowered < finished, "리프트를 내린 뒤에 FINISH 를 보낸다"
        assert sim.lift_h == pytest.approx(0.0)
        assert sim.state == "HOLD" and sim.hold == "SET", "새 도착 — 다시 HOLD"
        assert sim.job.job_id != first_job and sim.job.job_id.endswith("-0002")
        alarms = window.cobot_manual_screen.alarm_list
        texts = [alarms.item(i).text() for i in range(alarms.count())]
        assert not any("E2001" in text for text in texts), texts   # 거절 · 알람 없이 갔다
    finally:
        _stop(window, sim, executor)


def test_pause_resumes_the_same_job_and_stop_cancels_it(qtbot, tmp_path, monkeypatch) -> None:
    """일시정지 = PAUSE(차량에 작업이 남는다) → 재개 = RUNNING(같은 job_id 로 잇는다). 정지 = STOP + job_cancel."""
    window, sim, executor = _start(qtbot, tmp_path, monkeypatch, "vp", drive_speed=0.2)
    try:
        window.amr.move_to(800.0, " mm")
        qtbot.waitUntil(lambda: sim.state == "RUNNING" and sim.mv_dist > 0.1, timeout=5000)
        job = sim.job.job_id
        window.amr.pause()
        qtbot.waitUntil(lambda: sim.state == "PAUSE", timeout=3000)
        stopped_at = sim.mv_dist
        with qtbot.waitSignal(window.amr.arrived, timeout=10000):
            window.amr.move_to(800.0, " mm", label="재개")
        assert sim.job.job_id == job and sim.mv_dist == pytest.approx(0.8) and stopped_at < 0.8

        # 다음 이동을 시작해 놓고 정지 — 차량은 작업을 버린다(다음 set_job 을 받을 수 있게).
        window._prepare_to_drive(lambda: window.amr.move_to(1600.0, " mm"))
        qtbot.waitUntil(lambda: sim.state == "RUNNING", timeout=8000)
        window.amr.cancel()
        qtbot.waitUntil(lambda: sim.job is None and sim.state == "STOP", timeout=3000)
    finally:
        _stop(window, sim, executor)


def test_simulator_follows_the_agv_node_rules(qtbot) -> None:
    """모의기 규칙 = AGV 노드 규칙: 도착 HOLD, HOLD 에선 출발 못 함, FINISH → 새 작업, PAUSE 유지, 모드 · 이름."""
    from vehicle_interfaces.srv import ManualCommand, RobotControl, SetJob, SetMvLift
    context = rclpy.context.Context()
    rclpy.init(context=context)
    sim = vehicle_sim_node.VehicleSim(context=context, parameter_overrides=[
        Parameter("namespace", value=f"vr{int(time.time() * 1000) % 100000}"),
        Parameter("outrigger_s", value=0.1), Parameter("guide_s", value=0.2)])

    def job(job_id, dist=0.01):
        return sim.on_set_job(SetJob.Request(job_id=job_id, set_dist=dist, set_speed=0.5, radius=1.25),
                              SetJob.Response())

    def control(**kw):
        return sim.on_control(RobotControl.Request(**kw), RobotControl.Response())

    def ticks(n=10):
        for _ in range(n):
            sim.tick()

    try:
        assert job("J1").success
        assert control(state="RUNNING").success
        ticks(2)
        # AGV 판 2026-12-23 — 도착하면 거리 센서 정렬이 먼저고, 끝나야 아웃트리거를 내린다.
        assert sim.guide_left > 0 and sim.state == "STOP" and sim.hold == "RELEASE" and sim.outrigger_goal is None
        assert not control(state="RUNNING").success and not control(state="FINISH").success
        assert control(state="PAUSE").success and sim.state == "PAUSE" and not sim.job_done
        assert control(state="RUNNING").success
        ticks(2)
        assert sim.guide_left > 0, "이어 가면 정렬부터 다시 한다"
        ticks(15)
        assert sim.state == "HOLD" and sim.hold == "SET" and sim.job_done, "정렬이 끝나면 스스로 HOLD"
        assert not job("J1").success, "같은 job_id 는 다시 받지 않는다"
        assert job("J2").success, "끝난 작업 뒤 HOLD 에서는 등록은 받는다"
        res = control(state="RUNNING")
        assert not res.success and "release outriggers" in res.message
        res = sim.on_lift(SetMvLift.Request(job_id="L1", set_height=0.3, set_speed=0.5), SetMvLift.Response())
        assert not res.success and res.message == "automatic lift speed out of range"
        assert control(state="FINISH").success
        ticks(3)
        assert sim.state == "FINISH" and sim.hold == "RELEASE"
        res = control(state="STOP")
        assert not res.success and res.message == "FINISH waits for a new job or job_cancel"
        assert not control(state="PAUSED").success, "PAUSED 가 아니라 PAUSE"
        assert job("J3", dist=0.5).success
        assert not control(state="RUNNING").success, "FINISH 에서 등록하면 다음 주기에 STOP 이 된다"
        ticks(1)
        assert sim.state == "STOP" and control(state="RUNNING").success
        ticks(1)
        assert control(state="PAUSE").success and sim.state == "PAUSE"
        assert not job("J4").success, "PAUSE 중에는 새 작업을 받지 않는다"
        assert control(state="RUNNING").success
        ticks(1)
        assert control(state="STOP", job_cancel=1).success and sim.job is None and sim.state == "STOP"
        res = sim.on_manual(ManualCommand.Request(cmd_outrg_set=2), ManualCommand.Response())
        # AGV 판 2026-12-15 — 자동 모드의 manual_command 는 초기화만 받는다.
        assert not res.success and res.message == "AUTO only accepts cmd_init=1 through manual_command"
        # AGV 판 2026-12-14 — 아웃트리거 · 수동 리프트는 COBOT 수동(0)에서만, 해제는 리프트 0 mm 에서만.
        sim.set_parameters([Parameter("mode", value=1)])
        res = sim.on_manual(ManualCommand.Request(cmd_outrg_set=2), ManualCommand.Response())
        assert not res.success and res.message == "outrigger and manual lift require COBOT Manual mode"
        assert not job("J5").success, "수동 모드에서는 자동 작업을 받지 않는다"
        sim.set_parameters([Parameter("mode", value=0)])
        assert sim.on_manual(ManualCommand.Request(cmd_outrg_set=2), ManualCommand.Response()).success
        sim.lift_h = 0.2
        res = sim.on_manual(ManualCommand.Request(cmd_outrg_set=1), ManualCommand.Response())
        assert not res.success and res.message.startswith("outrigger release requires lift height 0 mm")
        sim.lift_h = -0.012          # 0 아래로 처져 있어도 받는다(AGV 판 2026-12-23)
        sim.set_parameters([Parameter("auto_ready", value=False)])
        assert sim.on_manual(ManualCommand.Request(cmd_outrg_set=1), ManualCommand.Response()).success, \
            "수동 명령은 외부 정지(DM031 0)와 상관없다"
        res = sim.on_manual(ManualCommand.Request(cmd_init=1, cmd_outrg_set=2), ManualCommand.Response())
        assert not res.success and res.message == "initialization requires a separate request and idle lift"
        assert sim.on_manual(ManualCommand.Request(cmd_init=1), ManualCommand.Response()).success
    finally:
        sim.destroy_node()
        rclpy.shutdown(context=context)


def test_simulator_takes_lift_initialization_in_auto_mode(qtbot) -> None:
    """AGV 판 2026-12-15 — 자동 모드의 manual_command 는 cmd_init 하나만, STOP · HOLD 에서 서 있을 때. 받으면
    INITIALIZE(DM002 = 16) 로 들어갔다 STOP 으로 나오고, 걸린 HOLD 작업은 버린다. 아웃트리거는 그대로."""
    from vehicle_interfaces.srv import ManualCommand, RobotControl, SetJob
    context = rclpy.context.Context()
    rclpy.init(context=context)
    sim = vehicle_sim_node.VehicleSim(context=context, parameter_overrides=[
        Parameter("namespace", value=f"vi{int(time.time() * 1000) % 100000}"),
        Parameter("outrigger_s", value=0.1), Parameter("init_s", value=0.3)])

    def ticks(n=10):
        for _ in range(n):
            sim.tick()

    try:
        assert sim.on_set_job(SetJob.Request(job_id="H1", set_dist=0.0, set_speed=0.5, radius=1.25),
                              SetJob.Response()).success
        assert sim.on_control(RobotControl.Request(state="RUNNING"), RobotControl.Response()).success
        ticks(3)
        assert sim.state == "HOLD" and sim.hold == "SET"
        res = sim.on_manual(ManualCommand.Request(cmd_outrg_set=1), ManualCommand.Response())
        assert not res.success and res.message == "AUTO only accepts cmd_init=1 through manual_command"
        assert sim.on_manual(ManualCommand.Request(cmd_init=1), ManualCommand.Response()).success
        assert sim.state == "INITIALIZE" and sim.job is None, "들어가면서 HOLD 작업을 버린다"
        res = sim.on_manual(ManualCommand.Request(cmd_init=1), ManualCommand.Response())
        assert not res.success and res.message == "AUTO initialization requires stationary STOP or HOLD and idle lift"
        ticks(5)
        assert sim.state == "STOP" and sim.hold == "SET", "끝나면 STOP — 아웃트리거는 내려간 그대로"
        assert sim.on_control(RobotControl.Request(state="FINISH"), RobotControl.Response()).success
        ticks(3)
        assert sim.state == "FINISH" and sim.hold == "RELEASE", "그 뒤 작업 끝(FINISH)으로 아웃트리거를 올린다"
    finally:
        sim.destroy_node()
        rclpy.shutdown(context=context)


# ---- 자동 모드 차량 순서(2026-12-09 현장: 정지 → 홈 → 리프트 0 이 HOLD 아님으로 거절) ----------------------------
def test_stop_during_a_lift_keeps_hold_so_the_lift_can_come_down(qtbot, tmp_path, monkeypatch) -> None:
    """리프트가 오르는 중 정지 — 예전에는 STOP 을 보내 차량이 HOLD 를 벗어났고, 홈 뒤의 「리프트 0」이
    「lift requires PLC HOLD」로 거절됐다. 이제 리프트만 그 자리에 세우고 HOLD 를 지킨다."""
    window, sim, executor = _start(qtbot, tmp_path, monkeypatch, "vs")
    try:
        with qtbot.waitSignal(window.amr.arrived, timeout=8000):
            window.amr.move_to(300.0, " mm")
        window.lift.move_to(1500.0, " mm")
        qtbot.waitUntil(lambda: sim.lift_h > 0.2, timeout=5000)
        window.lift.cancel()                                   # 정지 · ERUT abort 가 하는 것
        qtbot.waitUntil(lambda: sim.lift_target is None or abs(sim.lift_h - sim.lift_target) < 1e-3,
                        timeout=3000)
        stopped = sim.lift_h
        qtbot.wait(300)
        assert sim.lift_h == pytest.approx(stopped, abs=0.002), "리프트가 그 자리에 섰다"
        assert stopped < 1.4
        assert sim.state == "HOLD" and sim.hold == "SET", "정지가 HOLD 를 풀지 않는다"
        with qtbot.waitSignal(window.lift.arrived, timeout=10000):
            window.lift.move_to(0.0, " mm", label="정지 뒤 0 mm")
        assert sim.lift_h == pytest.approx(0.0)
    finally:
        _stop(window, sim, executor)


def test_lift_secures_the_vehicle_itself_when_it_is_not_on_hold(qtbot, tmp_path, monkeypatch) -> None:
    """차량이 FINISH(아웃트리거 해제)에 서 있는데 리프트를 움직인다 — 외부 고정을 기다리지 않고 RCS 가
    거리 0 작업으로 HOLD 를 만든 뒤 리프트를 보낸다."""
    window, sim, executor = _start(qtbot, tmp_path, monkeypatch, "vh")
    try:
        with qtbot.waitSignal(window.amr.arrived, timeout=8000):
            window.amr.move_to(300.0, " mm")
        with qtbot.waitSignal(window._vehicle_finish.arrived, timeout=8000):
            window._vehicle_finish.move_to(0)
        assert sim.state == "FINISH" and sim.hold == "RELEASE"
        rejected: list[str] = []
        window.vehicle.command_result.connect(lambda name, ok, msg: None if ok else rejected.append(f"{name}: {msg}"))
        with qtbot.waitSignal(window.lift.arrived, timeout=15000):
            window.lift.move_to(500.0, " mm")
        assert sim.state == "HOLD" and sim.hold == "SET"
        assert sim.lift_h == pytest.approx(0.5, abs=0.006)
        assert window.amr.position == 300.0, "거리 0 작업 — 차는 그대로"
        assert rejected == []
    finally:
        _stop(window, sim, executor)


def test_outriggers_down_without_hold_are_reset_into_hold(qtbot, tmp_path, monkeypatch) -> None:
    """HOLD 에서 STOP 을 받으면 아웃트리거만 내려간 STOP 이 된다. 로봇에는 고정이다(309 — 2026-12-15) — 고정을
    다시 해도 풀지 않는다. 자동 리프트는 HOLD 에서만 움직여, 리프트 앞(hold_required)만 RCS 가 FINISH 로 풀고
    거리 0 작업으로 다시 HOLD 를 만든다(리프트가 내려가 있을 때)."""
    window, sim, executor = _start(qtbot, tmp_path, monkeypatch, "vk")
    try:
        with qtbot.waitSignal(window.amr.arrived, timeout=8000):
            window.amr.move_to(300.0, " mm")
        window.vehicle.control("STOP")
        qtbot.waitUntil(lambda: window.vehicle.last_status.get("state") == "STOP", timeout=3000)
        assert sim.hold == "SET"
        assert window._vehicle_secured(), "아웃트리거가 내려가 서 있으면 309 를 준다"
        with qtbot.waitSignal(window.outrigger.arrived, timeout=3000):
            window.outrigger.move_to(1, " 고정")
        assert sim.state == "STOP" and sim.hold == "SET", "풀었다 다시 내리지 않는다"
        with qtbot.waitSignal(window.outrigger.arrived, timeout=15000):
            window.outrigger.backend.move_to(1, " 고정", hold_required=True)
        assert sim.state == "HOLD" and sim.hold == "SET"
        qtbot.waitUntil(lambda: window.vehicle.last_status.get("state") == "HOLD", timeout=3000)
        assert window._vehicle_secured()
    finally:
        _stop(window, sim, executor)


# ---- 작업 끝 정리(ERUT initialize, 2026-12-16) --------------------------------------------------------------
@pytest.mark.real_plc_mode
def test_erut_initialize_wraps_up_through_the_simulator(qtbot, tmp_path, monkeypatch) -> None:
    """작업이 끝난 모습(차량 HOLD · 리프트 1200 mm · 로봇 홈)에서 ERUT initialize — 리프트 0 → 리프트 초기화
    (자동 모드 cmd_init → AGV_BUSY 1 → 0) → 파킹 → 아웃트리거 올림(FINISH) → 원점 비움 → evt/complete 200."""
    from PyQt6.QtCore import QTimer
    window, sim, executor = _start(qtbot, tmp_path, monkeypatch, "vw", init_s=0.5)
    try:
        with qtbot.waitSignal(window.amr.arrived, timeout=8000):
            window.amr.move_to(300.0, " mm")
        with qtbot.waitSignal(window.lift.arrived, timeout=15000):
            window.lift.move_to(1200.0, " mm")
        assert sim.state == "HOLD" and sim.lift_h == pytest.approx(1.2, abs=0.005)
        commands: list = []

        def call(name, *args, **kwargs):
            commands.append(name)
            if name == "rest":          # 로봇 대역 — 받침대 태스크가 끝나 받침대 위(360 = 2)
                QTimer.singleShot(150, lambda: (window._on_robot_at_home(False), window._on_arm_park(2)))
            return True
        window.ros_status.call_command = call
        window.ros_status.send_value = lambda name, value: True
        window._on_robot_task_state(3)
        window._on_robot_at_home(True)
        events: list = []
        window.erut_session.client.publish_event = (
            lambda name, req_id, action, status_code=200, error=None, **extra:
            events.append((name, req_id, action, status_code, error)) or True)
        window.erut_session.client.publish_res = lambda *args, **kwargs: True
        busy: list = []
        rest_during_init: list = []
        window.vehicle.busy_changed.connect(
            lambda value: (busy.append(value), rest_during_init.append(list(commands))))
        settled_in_init: list = []
        window.vehicle.status_changed.connect(
            lambda status: status.get("state") == "INITIALIZE" and settled_in_init.append(window._pause_settled()))
        window.erut_session._calibrated = True

        window.erut_session.handle_request("initialize", {"req_id": "i1"})
        assert window.erut_session.initializing and window.erut_session._calibrated
        qtbot.waitUntil(lambda: not window.erut_session.initializing, timeout=30000)

        assert events[-1] == ("complete", "i1", "initialize", 200, None), events
        assert busy[-2:] == [1, 0] and rest_during_init[-2:] == [[], []], "초기화가 끝난 뒤에 파킹한다"
        assert settled_in_init and not any(settled_in_init), "초기화 중에는 장비가 선 것이 아니다(pause · abort)"
        assert not window.erut_session._calibrated, "다 거둔 뒤 원점을 비운다"
        assert commands == ["rest"], "이미 홈이라 홈은 보내지 않고 파킹만"
        assert sim.lift_h == pytest.approx(0.0, abs=0.005)
        assert sim.state == "FINISH" and sim.hold == "RELEASE", "아웃트리거를 올렸다"
    finally:
        _stop(window, sim, executor)


@pytest.mark.real_plc_mode
def test_erut_initialize_lowers_raised_outriggers_first(qtbot, tmp_path, monkeypatch) -> None:
    """아웃트리거가 올라가 있고 리프트가 −12 mm 다 — 내려 고정한 뒤에 로봇 홈 → 리프트 0 → 초기화로 간다(2026-12-23)."""
    window, sim, executor = _start(qtbot, tmp_path, monkeypatch, "vx", init_s=0.5)
    try:
        sim.lift_h = -0.012
        qtbot.waitUntil(lambda: window.lift.position < -5.0, timeout=3000)
        assert sim.hold == "RELEASE"
        sent: list = []

        def call(name, *args, **kwargs):
            if name in ("home", "rest"):
                sent.append((name, sim.hold, round(sim.lift_h, 3)))
            return True
        window.ros_status.call_command = call
        window.ros_status.send_value = lambda name, value: True
        monkeypatch.setattr(window, "_when_robot_normal", lambda *args: False)
        window._on_robot_task_state(3)
        window._on_robot_at_home(True)
        window._on_robot_at_home(False)
        steps: list = []
        window.wrapup.step_changed.connect(lambda key, _text: steps.append(key))
        assert window.wrapup.start()
        qtbot.waitUntil(lambda: bool(sent), timeout=8000)
        assert sent == [("home", "SET", -0.012)], "고정된 뒤에야 로봇을 보내고, 리프트는 아직 그대로다"
        window._on_robot_at_home(True)
        qtbot.waitUntil(lambda: len(sent) == 2, timeout=15000)
        assert sent[1][0] == "rest" and sent[1][2] == pytest.approx(0.0, abs=0.005)
        assert steps == ["secure", "home", "lift_zero", "lift_init", "park"]
        window.wrapup.cancel()
    finally:
        _stop(window, sim, executor)
