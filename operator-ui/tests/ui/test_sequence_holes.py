"""ERUT · RCS · 차량 · 로봇이 이어지는 사이의 구멍 — 재현해 찾은 것들이 다시 생기지 않는지 본다(2026-12-22)."""

import time

import pytest

from smr_operator_ui.app import OperatorWindow
from smr_operator_ui.services import SequencerState
from smr_operator_ui.services.job_sequencer import GridPlan

STOP = {"code": "E2001", "name": "DRIVE_ERROR", "level": "stop", "detail": "시험"}


def _plan(top: float = 1200.0) -> GridPlan:
    return GridPlan(column_count=1, row_count=1, cell_width=400.0, cell_height=600.0, origin_y=top - 600.0)


@pytest.fixture
def w(qtbot):
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    qtbot.waitUntil(lambda: not window._initial_scopes, timeout=5000)
    window.cmds, window.events, window.res, window.errors = [], [], [], []
    window.ros_status.call_command = lambda name, *a, **k: window.cmds.append(name) or True
    window.ros_status.send_value = lambda name, value: True
    client = window.erut_session.client
    client.publish_event = lambda name, req, action, code=200, error=None, **k: window.events.append(
        (name, req, code, (error or {}).get("code"), k)) or True
    client.publish_res = lambda req, action, status, error=None, **k: window.res.append((action, status)) or True
    client.publish_error = lambda error, job="": window.errors.append((error.get("code"), error.get("cleared"))) or True
    yield window
    window.close()


def _job(w, state=SequencerState.SCANNING, robot: int = 1) -> None:
    session = w.erut_session
    session._start_req_id, session._job_id, session._plan = "s1", "jb1", _plan()
    w._robot_work_area = [400, 600, 30, 0]
    w.sequencer._plan, w.sequencer._state = _plan(), state
    w._robot_link_up = True
    w._on_robot_at_home(True)
    w._on_robot_task_state(robot)


def _marking(w, step="amr", marked=()) -> None:
    session = w.erut_session
    session._mark_req_id, session._mark_ids = "m1", ["1", "2", "3"]
    runner = w.mark_runner
    runner._points = [{"id": i, "x": 0, "y": 0} for i in "123"]
    runner._index, runner._step, runner._marked = len(marked), step, list(marked)


def _completes(w) -> list:
    return [e for e in w.events if e[0] == "complete"]


# ---- 1 · 2 로봇이 스스로 출발하지 않는다 --------------------------------------------------------
def test_the_robot_does_not_start_when_the_safeguard_clears_after_a_fault(w, qtbot) -> None:
    _job(w, SequencerState.LEVELING, robot=3)
    w.ros_status.safety_stop_changed.emit(True)
    w.sequencer.lift_arrived()
    assert w._play_after_safety, "세이프가드 재설정을 기다리는 출발"
    w.erut_session.raise_error(dict(STOP))
    w.cmds.clear()
    w.ros_status.safety_stop_changed.emit(False)
    qtbot.wait(1500)
    assert "start_scan_task" not in w.cmds


def test_a_fault_right_before_the_start_cancels_it(w, qtbot) -> None:
    _job(w, SequencerState.LEVELING, robot=3)
    w.sequencer.lift_arrived()
    assert w._play_timer.isActive()
    w.erut_session.raise_error(dict(STOP))
    w.cmds.clear()
    qtbot.wait(1500)
    assert "start_scan_task" not in w.cmds


def test_a_scan_waiting_for_the_outriggers_is_dropped_by_a_fault(w) -> None:
    _job(w, robot=3)
    calls = []
    w._after_secured(lambda: calls.append("scan"))
    w.erut_session.raise_error(dict(STOP))
    w.outrigger.arrived.emit()
    assert calls == []


def test_a_pause_while_waiting_for_the_safeguard_holds_the_start_until_resume(w, qtbot) -> None:
    _job(w, SequencerState.LEVELING, robot=3)
    w.ros_status.safety_stop_changed.emit(True)
    w.sequencer.lift_arrived()
    w.erut_session.handle_request("pause", {"req_id": "p"})
    w.cmds.clear()
    w.ros_status.safety_stop_changed.emit(False)
    qtbot.wait(1500)
    assert w.cmds == [], "일시정지 중에는 출발하지 않는다"
    assert w.erut_session.activity_state() == "paused"
    w.erut_session.handle_request("resume", {"req_id": "r"})
    assert w.res[-1] == ("resume", 202)
    qtbot.waitUntil(lambda: "start_scan_task" in w.cmds, timeout=4000)


def test_a_mark_start_waiting_for_the_safeguard_is_held_by_a_pause(w, qtbot) -> None:
    _marking(w, step="robot")
    w.ros_status.safety_stop_changed.emit(True)
    w._start_mark_task()
    assert w._play_after_safety
    w.erut_session.handle_request("pause", {"req_id": "p"})
    w.cmds.clear()
    w.ros_status.safety_stop_changed.emit(False)
    qtbot.wait(1500)
    assert w.cmds == []
    w.erut_session.handle_request("resume", {"req_id": "r"})
    assert w.res[-1] == ("resume", 202)
    qtbot.waitUntil(lambda: "start_mark_task" in w.cmds, timeout=4000)


def test_waiting_for_the_safeguard_is_not_a_start_failure_until_a_minute(w, monkeypatch) -> None:
    _job(w, robot=3)
    w.ros_status.safety_stop_changed.emit(True)
    w._start_robot_scan()
    w._check_robot_started(w._start_watch_id)
    assert w.errors == [] and w.sequencer.state is SequencerState.SCANNING
    w._scan_start_at -= 61
    w._check_robot_started(w._start_watch_id)
    assert w.errors[-1][0] == "E9203" and not w._play_after_safety


# ---- 3 훑지 않은 구역을 완료로 알리지 않는다 ------------------------------------------------------
def test_a_failed_zone_does_not_complete_the_next_one(w, qtbot) -> None:
    w.main_screen.orbit_view.set_target_dimensions(1.69, 6.0)
    _job(w, SequencerState.DONE, robot=3)
    w.erut_session._plan = _plan(6000)                   # 마지막 높이 구간
    w.lift.reset(1200.0)
    w._on_zone_complete()
    assert w.lift.moving
    w._on_vehicle_problem("리프트 실패")
    assert _completes(w)[-1][2] == 500
    w.erut_session.clear_errors()
    w.events.clear()
    w.lift.reset(0.0)
    w.erut_session._start_req_id, w.erut_session._job_id = "s1", "jb2"      # 같은 req_id 로 다시 와도
    w.sequencer._state = SequencerState.LEVELING
    w.lift.arrived.emit()
    assert _completes(w) == []


# ---- 4 ERUT 통신이 끊기면 일시정지 ---------------------------------------------------------------
def test_a_long_broker_outage_pauses_the_erut_job(w, qtbot) -> None:
    _job(w)
    w.erut_session.BROKER_LOST_PAUSE_MS = 150
    w.erut_session._on_broker_connected(False)
    assert w.sequencer.state is SequencerState.SCANNING, "잠깐 끊긴 것은 넘긴다"
    qtbot.waitUntil(lambda: w.sequencer.state is SequencerState.PAUSED, timeout=2000)


def test_a_short_outage_or_an_rcs_job_is_left_alone(w, qtbot) -> None:
    _job(w)
    w.erut_session.BROKER_LOST_PAUSE_MS = 150
    w.erut_session._on_broker_connected(False)
    w.erut_session._on_broker_connected(True)
    qtbot.wait(300)
    assert w.sequencer.state is SequencerState.SCANNING
    w.erut_session._start_req_id = ""                    # RCS 가 시작한 작업
    w.erut_session._on_broker_connected(False)
    qtbot.wait(300)
    assert w.sequencer.state is SequencerState.SCANNING


# ---- 5 차량이 자동이 아니어도 세울 수는 있다 -------------------------------------------------------
def test_an_abort_outside_automatic_mode_only_stops(w, qtbot) -> None:
    _job(w)
    w.lift.reset(800.0)
    w._on_robot_at_home(False)
    w._system_mode_blocker = lambda: "차량이 수동 모드입니다"
    w.erut_session.system_mode_blocker = w._system_mode_blocker
    w.erut_session.handle_request("abort", {"req_id": "a"})
    assert w.res[-1] == ("abort", 200) and "stop" in w.cmds
    qtbot.wait(1500)
    assert "home" not in w.cmds and not w.lift.moving and w._pending_motions == []


# ---- 6 연결이 끊긴 채면 ERUT 에도 알린다 ---------------------------------------------------------
@pytest.mark.parametrize("which, code", [("robot", "E9205"), ("vehicle", "E9311")])
def test_a_lost_link_ends_the_job_with_a_fault(w, qtbot, which, code) -> None:
    _job(w)
    w.LINK_LOST_FAULT_MS = 150
    w._watch_job_link(which, False)
    qtbot.waitUntil(lambda: (code, False) in w.errors, timeout=2000)
    assert _completes(w)[-1][2:4] == (500, code)
    assert w.sequencer.state is SequencerState.STOPPED


def test_a_link_that_comes_back_in_time_is_not_a_fault(w, qtbot) -> None:
    _job(w)
    w.LINK_LOST_FAULT_MS = 200
    w.ros_status.connected_changed.emit(True)
    w.ros_status.connected_changed.emit(False)
    w.ros_status.connected_changed.emit(True)
    qtbot.wait(400)
    assert w.errors == [] and w.sequencer.state is SequencerState.SCANNING


def test_a_stop_sent_while_the_robot_was_unreachable_is_sent_again(w, qtbot) -> None:
    _job(w)
    w.ros_status.connected_changed.emit(True)
    w.ros_status.connected_changed.emit(False)
    w._stop_robot_scan()
    w.cmds.clear()
    w.ros_status.connected_changed.emit(True)
    qtbot.waitUntil(lambda: "stop" in w.cmds, timeout=2000)


# ---- 7 느린 속도 ------------------------------------------------------------------------------
@pytest.mark.parametrize("percent", [100, 50, 10])
def test_the_home_wait_follows_the_speed(w, percent) -> None:
    w._speed_scale_percent = percent
    assert w._robot_wait_ms() >= max(30_000, w._home_within_ms())


# ---- 8 마킹 중 수동 전환 ------------------------------------------------------------------------
def test_marking_paused_by_the_plc_mode_can_be_resumed_from_both_sides(w) -> None:
    _marking(w)
    for motion in (w.amr, w.lift, w.outrigger):
        motion.select("vehicle")
    for resume in (lambda: w.erut_session.handle_request("resume", {"req_id": "r"}), w._toggle_pause):
        w._on_plc_mode_changed(0)
        assert w.mark_runner.paused and w.erut_session.activity_state() == "paused"
        assert w.erut_session._resumable()
        assert w.main_screen.pause_button.text() == "재개" and w.main_screen.pause_button.isEnabled()
        resume()
        assert not w.mark_runner.paused and w.erut_session.activity_state() == "marking"
        assert w.main_screen.pause_button.text() == "일시정지"


def test_an_obstacle_stop_pauses_marking_too(w) -> None:
    _marking(w)
    w._on_vehicle_safety({"obstacle_stop": True})
    assert w.mark_runner.paused and w.erut_session.activity_state() == "paused"


# ---- 9 장애는 차량 · 리프트도 세운다 ---------------------------------------------------------------
def test_a_fault_stops_a_moving_vehicle_and_lift(w) -> None:
    _job(w, SequencerState.MOVING_AMR, robot=3)
    w.amr.move_to(500.0)
    w.lift.move_to(500.0)
    w._pending_motions.append(("리프트", lambda: None, "lift"))
    w.erut_session.raise_error({"code": "E3002", "name": "X", "level": "stop"})
    assert not w.amr.moving and not w.lift.moving and w._pending_motions == []


def test_a_warning_leaves_the_motion_alone(w) -> None:
    w.lift.move_to(500.0)
    w.erut_session.raise_error({"code": "E5001", "name": "X", "level": "warning"})
    assert w.lift.moving


# ---- 10 찍은 점은 찍었다고 알린다 -----------------------------------------------------------------
def test_stopping_marking_from_the_rcs_reports_the_marked_points(w) -> None:
    _marking(w, marked=("1", "2"))
    w._stop_inspection()
    name, req, code, error, fields = _completes(w)[-1]
    assert (req, code, error) == ("m1", 500, "E9401")
    assert (fields["marked"], fields["failed"]) == (["1", "2"], ["3"])


# ---- 11 RCS 생존 신호 --------------------------------------------------------------------------
def test_the_rcs_sends_an_alive_signal_every_second(w, qtbot) -> None:
    from smr_operator_ui.services.ros_status_client import RosStatusClient

    assert w._rcs_alive_timer.isActive() and w._rcs_alive_timer.interval() == 1000
    sent = []

    class Publisher:
        def publish(self, msg):
            sent.append(msg.data)

    status = w.ros_status
    status._publishers["rcs_alive"] = Publisher()
    status.writable = lambda name: True
    status._rcs_alive = 29999
    for _ in range(3):
        assert RosStatusClient.send_rcs_alive(status)
    assert sent == [30000, 1, 2]
    status.writable = lambda name: False                 # 옛 제어 노드
    assert not RosStatusClient.send_rcs_alive(status)


def test_a_robot_that_stopped_by_itself_is_reported(w) -> None:
    _job(w)
    w._handle_probe_error([9] + [0] * 8 + [10])
    assert w.errors[-1] == ("E9110", False)


# ---- 모드버스 쓰기 알림 --------------------------------------------------------------------------
def test_starting_the_rcs_before_the_robot_is_not_a_red_alarm(w) -> None:
    sent = []
    w.ros_status.send_pose = lambda name, values: sent.append(name) or True
    w._robot_link_up = False
    w.main_screen.clear_errors()
    w._push_work_area_to_robot(400, 600, 30, 0, 845, 75, 167.5)
    assert "M2002" not in w.main_screen.notice_error_codes()
    assert "자동으로 보냅니다" in w.main_screen.activity_label.text()
    w.ros_status.connected_changed.emit(True)
    assert "work_area" in sent


def test_the_red_line_goes_away_once_the_area_is_sent(w) -> None:
    w.ros_status.send_pose = lambda name, values: True
    _job(w)
    w._robot_link_up = False
    w._push_work_area_to_robot(400, 600, 30, 0, 845, 75, 167.5)
    assert "M2002" in w.main_screen.notice_error_codes(), "작업 중이면 알린다"
    w._robot_link_up = True
    w._on_robot_task_state(3)
    assert "M2002" not in w.main_screen.notice_error_codes()


def test_a_real_write_failure_is_still_red(w) -> None:
    w.ros_status.write_fault.emit("[work_area] 레지스터 256 쓰기 실패")
    assert "E9210" in w.main_screen.notice_error_codes()


# ---- 작업 중 배터리가 떨어지면 하던 구역까지 하고 ERUT 에 알린다(2026-12-22 사용자) -------------------------
def _battery(w, percent: int, charging: bool = False) -> None:
    w.screens["vehicle"].field("배터리 최소").setValue(15)
    w.vehicle._online = True
    w.vehicle._last_time = time.monotonic() + 60        # 시험 동안 끊기지 않게
    w.vehicle._last = {"state": "HOLD", "hold": "SET", "battery_pct": percent, "charging": charging}
    w.vehicle.status_changed.emit(dict(w.vehicle._last))


def _start(w, req: str) -> dict:
    sent = []
    w.erut_session.client.publish_res = lambda r, action, status, error=None, **k: sent.append(
        (action, status, (error or {}).get("code"), k)) or True
    w.erut_session.handle_request("start", {
        "req_id": req, "job_id": "jb9",
        "surface": "outer", "geometry": {"shape": "cylinder", "diameter": 1690, "height": 6000},
        "area": {"start": {"x": 0, "y": 600}, "end": {"x": 400, "y": 1200}},
        "scan": {"pitch_left": 200, "pitch_right": 200, "speed_mm_s": 100, "speed_pct": 100, "overlap": 20}})
    return sent[-1]


def test_a_low_battery_finishes_the_zone_and_tells_erut(w, qtbot) -> None:
    _job(w)
    _battery(w, 15)
    assert w.errors == [], "기준과 같으면 아직 아니다"
    _battery(w, 14)
    _battery(w, 13)
    assert w.errors == [("E5001", False)], "한 번만 알린다"
    assert w.erut_session._errors["E5001"]["level"] == "warning"
    assert w.sequencer.state is SequencerState.SCANNING and "stop" not in w.cmds and _completes(w) == []
    assert w.erut_session.activity_state() == "running"
    w.sequencer._state = SequencerState.DONE
    w._on_robot_task_state(3)
    w._on_zone_complete()
    qtbot.waitUntil(lambda: bool(_completes(w)), timeout=2000)
    done = _completes(w)[-1]
    assert (done[1], done[2], done[4]["battery"]) == ("s1", 200, 13)
    assert "13%라 여기서 멈춥니다" in w.main_screen.activity_label.text()
    assert w.erut_session.activity_state() == "idle"
    action, status, code, fields = _start(w, "s2")
    assert (action, status, code, fields["battery"], fields["required"]) == ("start", 409, "E5001", 13, 15)


def test_the_battery_warning_clears_after_charging(w) -> None:
    _job(w)
    _battery(w, 14)
    _battery(w, 15)
    assert w.errors == [("E5001", False)], "기준 근처에서 오르내리는 동안은 그대로 둔다"
    _battery(w, 17)
    assert w.errors == [("E5001", False), ("E5001", True)]


def test_a_low_battery_without_work_is_not_an_alarm(w) -> None:
    _battery(w, 5)
    assert w.errors == []


# ---- 9 홈 복귀가 오래 걸리는 상단면 (2026-12-30) ---------------------------------------------------
def test_a_zone_is_not_failed_while_the_arm_is_still_folding(w, qtbot) -> None:
    """한도를 넘겨도 팔이 홈으로 가는 중이면 E2002 로 끊지 않고, 홈에 닿으면 완료를 낸다."""
    _job(w)
    w.ROBOT_TASK_WAIT_MS, w.ARM_RECHECK_MS = 100, 50
    w._on_robot_at_home(False)
    w._home_flag_seen = True
    w._show_tcp_pose([0.0, 0, 0, 0, 0, 0])
    w._on_zone_complete()
    for step in range(8):
        qtbot.wait(60)
        w._show_tcp_pose([10.0 * (step + 1), 0, 0, 0, 0, 0])
        w.ARM_WAIT_LIMIT_TIMES = 100
    assert w._pending_motions and w.errors == [] and _completes(w) == []
    w._on_robot_at_home(True)
    w._on_robot_task_state(3)
    qtbot.waitUntil(lambda: bool(_completes(w)), timeout=2000)
    assert _completes(w)[0][2] == 200


def test_an_arm_that_stopped_on_the_way_still_fails(w, qtbot) -> None:
    _job(w)
    w.ROBOT_TASK_WAIT_MS, w.ARM_RECHECK_MS, w.ARM_MOVING_WITHIN_S = 100, 50, 0.2
    w._on_robot_at_home(False)
    w._home_flag_seen = True
    w._show_tcp_pose([0.0, 0, 0, 0, 0, 0])
    w._on_zone_complete()
    qtbot.waitUntil(lambda: ("E2002", False) in w.errors or any(e[0] == "E2002" for e in w.errors), timeout=3000)


def test_an_arm_that_never_arrives_is_not_waited_for_forever(w, qtbot) -> None:
    _job(w)
    w.ROBOT_TASK_WAIT_MS, w.ARM_RECHECK_MS = 100, 50
    w._on_robot_at_home(False)
    w._home_flag_seen = True
    w._on_zone_complete()
    x = 0.0
    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline and not w.errors:
        x += 10.0
        w._show_tcp_pose([x, 0, 0, 0, 0, 0])
        qtbot.wait(20)
    assert w.errors and w.errors[0][0] == "E2002"


def test_the_top_face_waits_longer_and_says_so(w) -> None:
    side = w._robot_wait_ms(), w._home_within_ms()
    w._top_face = lambda: True
    assert w._robot_wait_ms() == side[0] * 1.5 and w._home_within_ms() == 45_000 > side[1]


def test_a_stop_in_progress_is_not_repeated_on_every_status(w) -> None:
    """정지를 보낸 직후 아직 「실행 중」이 오는 동안 정지 · 알림을 되풀이하지 않는다(0.1 초마다 여섯 번 나갔다)."""
    said: list[str] = []
    w.main_screen.activity_shown.connect(said.append)
    _job(w)
    w._stop_robot_scan()
    w.cmds.clear()
    for _ in range(6):
        w._on_robot_task_state(1)
    assert "stop" not in w.cmds and not any("다시 세웁니다" in text for text in said)
    w._robot_stop_sent_at -= 3.0                      # 그 뒤에도 돌고 있으면 다시 세운다
    for _ in range(3):
        w._on_robot_task_state(1)
    assert w.cmds.count("stop") == 1
