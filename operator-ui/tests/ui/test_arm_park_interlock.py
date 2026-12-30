"""팔 받침대(레지스터 360) 인터락 · 홈 명령 (2026-11-26).

받침대 위(360 = 2)면 차량 주행 · 아웃트리거 해제 · QR 정렬은 된다. 리프트 · 로봇 작업은 홈에서만 —
받침대 위에서 필요하면 먼저 홈으로 보낸다(노드가 받침대 되돌리기 태스크를 돌린다). 스캔 태스크는 스캔을
틀 때 노드(start_scan_task)가 불러온다 — 작업 시작 · 되돌리기 뒤에 미리 불러 두지 않는다(2026-12-04).
"""

import pytest

from smr_operator_ui.app import OperatorWindow

PARKED, UNPARKING, READY = 2, 3, 4


@pytest.fixture
def window(qtbot):
    w = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(w)
    w.commands = []
    w.ros_status.send_value = lambda name, value: True
    w.ros_status.call_command = lambda name: w.commands.append(name) or True
    # 리프트 목표 = 구역 아래 끝인 v6 으로 본다(v7 은 스캔 시작 높이로 셈한다 — test_scan_start_height).
    qtbot.waitUntil(lambda: not w._initial_scopes, timeout=5000)
    w._task_version = "dusan_v6"
    yield w
    w.close()


def _parked(w) -> None:
    """홈 플래그를 한 번 본 뒤(인터락이 걸린 상태) 팔을 받침대에 내려놓았다."""
    w._on_robot_task_state(3)
    w._on_robot_at_home(True)
    w._on_robot_at_home(False)
    w._on_arm_park(PARKED)


def _fixed(w) -> None:
    """더미 차량 아웃트리거를 고정해 둔다 — 되돌리기 태스크는 차량 고정 확인(309)을 기다린다(2026-12-14)."""
    w.outrigger.reset(1.0)


def _back_home(w) -> None:
    """노드가 되돌리기 태스크를 돌려 홈에 닿았다(276 = 1, 360 = 4, 태스크 멈춤)."""
    w._on_robot_task_state(1)
    w._on_arm_park(UNPARKING)
    w._on_robot_at_home(True)
    w._on_arm_park(READY)
    w._on_robot_task_state(3)


def test_on_the_rest_only_driving_is_allowed(window) -> None:
    _parked(window)
    assert window._robot_motion_block_reason("drive") == ""
    assert "받침대 위" in window._robot_motion_block_reason("lift")
    assert "받침대 위" in window._robot_motion_block_reason("robot")


def test_column_move_runs_at_once_on_the_rest(window) -> None:
    _parked(window)
    window.sequencer.amr_move_requested.emit(2)
    assert not window._pending_motions and window.amr.moving
    assert "home" not in window.commands, "받침대 위에서 주행하려고 팔을 되돌리지 않는다"


def test_lift_on_the_rest_first_brings_the_arm_home_then_moves(window) -> None:
    _parked(window)
    _fixed(window)
    window.sequencer.lift_target_requested.emit(2480.0)

    assert window.lift.target != 2480.0, "받침대 위에서는 리프트를 움직이지 않는다"
    assert window.commands.count("home") == 1 and window._unpark_sent
    assert window._robot_wait_ms() > window.ROBOT_TASK_WAIT_MS, "되돌리기는 더 오래 기다린다"

    window.commands.clear()
    _back_home(window)
    assert window.lift.target == 2480.0
    assert "load_scan_task" not in window.commands, "스캔 태스크는 스캔을 틀 때 노드가 불러온다"
    assert not window._unpark_sent


def test_scan_start_on_the_rest_unparks_first(window) -> None:
    _parked(window)
    _fixed(window)
    window._work_area_ready_for_scan = lambda: True
    window._start_robot_scan()
    assert window.commands == ["home"], "받침대 위에서 스캔 태스크를 틀지 않는다 — 먼저 되돌린다"
    assert window._pending_motions

    window.commands.clear()
    _back_home(window)
    assert not window._pending_motions
    assert window.commands[:2] == ["remote_control_on", "stop"]
    assert "load_scan_task" not in window.commands
    assert window._play_timer.isActive(), "홈에서 스캔을 튼다"


def test_manual_screen_refuses_only_the_lift_on_the_rest(window, monkeypatch) -> None:
    """받침대 위(파킹)면 주행(주행 수동 모드) · 아웃트리거 해제는 되고 리프트만 거절한다. 버튼은 잠그지 않는다
    — 누르면 팝업으로 안내한다(2026-12-09)."""
    from smr_operator_ui.services import vehicle_client
    monkeypatch.setattr(vehicle_client.VehicleClient, "plc_mode", property(lambda self: 1))
    _parked(window)
    manual = window.screens["manual"]
    manual._enabled = True
    window._sync_manual_interlock()
    manual._refresh_enabled()
    assert all(button.isEnabled() for button in manual.jog_buttons.values())
    assert manual.outrigger_release_button.isEnabled() and manual.lift_button.isEnabled(), "잠그지 않는다"
    assert window._manual_blocker("drive") == "" and window._manual_blocker("outrigger_release") == ""
    assert "받침대" in window._manual_blocker("lift")
    assert "리프트 이동을 거절" in manual.notice.text()
    lifts: list[float] = []
    manual.lift_requested.connect(lifts.append)
    popups: list[tuple] = []
    window._popup_refusal = lambda title, text: popups.append((title, text))
    manual.lift_button.click()
    assert lifts == [] and popups and "받침대" in popups[0][1]


def test_erut_home_request_on_the_rest_stays_parked(window) -> None:
    """ERUT home = 이동 안전 자세 — 받침대 위(파킹)가 그 자세라 되돌리지 않고 끝낸다(2026-12-01).
    홈은 스캔 전에만 간다."""
    _parked(window)
    assert window._erut_at_home() is True
    finished: list = []
    window.erut_session.finish_home = lambda ok, reason="": finished.append(ok)
    window._send_home_for_erut()
    assert window.commands == [] and finished == [True]


def test_operator_home_on_the_rest_unparks(window) -> None:
    _parked(window)
    _fixed(window)
    window._request_home()
    assert window.commands == ["home"] and window._unpark_sent
    assert "받침대에서" in window.main_screen.activity_label.text()


def test_abort_on_the_rest_stays_parked(window, qtbot) -> None:
    """정지(abort) 뒤에도 받침대 위면 그대로 — 이동 안전 자세는 파킹이다(2026-12-01)."""
    _parked(window)
    said: list[str] = []
    window.main_screen.activity_shown.connect(said.append)
    window._abort_job()
    assert any("받침대 위(파킹)에 그대로" in text for text in said), said
    qtbot.wait(800)
    assert "home" not in window.commands


def test_drive_never_unparks_an_arm_found_on_the_park_path(window) -> None:
    """360 이 지워졌어도(0) 관절값이 받침대 길이면, 주행을 위해 홈으로 되돌리지 않는다(2026-12-01 —
    되돌리기가 차량 고정을 기다려 캘리브레이션이 E2002 로 멈췄다)."""
    window._on_robot_task_state(3)
    window._on_robot_at_home(True)
    window._on_robot_at_home(False)
    window._on_arm_park(0)
    window._arm_on_park_path = lambda: True
    window._defer_until_robot_idle("캘리브레이션 QR 정렬", lambda: None, kind="drive")
    assert "home" not in window.commands and "rest" not in window.commands


def test_arm_leaving_the_rest_while_driving_stops_the_vehicle(window) -> None:
    _parked(window)
    window.sequencer.amr_move_requested.emit(2)
    assert window.amr.moving
    alarms = []
    window._add_alarm = lambda code, text: alarms.append(code)
    window._on_arm_park(UNPARKING)
    assert not window.amr.moving and alarms == ["E2003"]


def test_node_reply_marks_an_unpark_found_by_joints(window) -> None:
    """레지스터가 0(전원을 껐다 켬)이어도 노드는 관절값으로 받침대를 알아본다 — 응답으로 안다."""
    window._on_robot_task_state(3)
    window._on_robot_at_home(False)
    _fixed(window)
    window._send_home()
    assert not window._unpark_sent
    window._note_unpark_reply("home", True, "[move_home] 받침대 되돌리기 — 팔을 받침대에서 들어 홈으로")
    assert window._unpark_sent


def test_without_park_state_the_old_interlock_is_unchanged(window) -> None:
    window._on_robot_task_state(3)
    window._on_robot_at_home(True)
    window._on_robot_at_home(False)
    assert window._robot_motion_block_reason("drive") == "로봇이 홈 위치에 있지 않습니다"
    assert window._robot_motion_block_reason("lift") == "로봇이 홈 위치에 있지 않습니다"
    window._on_robot_at_home(True)
    assert window._robot_motion_block_reason("drive") == "" == window._robot_motion_block_reason("lift")


# ---- 주행 전 자동 거치 · 「로봇 거치」 (2026-11-26) -------------------------------------
PARKING, UNTAUGHT = 1, 9


def _ready(w) -> None:
    """실제 로봇이 붙어 홈에서 쉬고 있다(인터락이 걸린 상태, 리프트 0 mm)."""
    w._robot_link_up = True
    w._on_robot_task_state(3)
    w._on_robot_at_home(True)
    w._on_arm_park(READY)


def _park_done(w) -> None:
    """노드가 받침대 태스크를 돌려 팔을 받침대 위에 내려놓았다."""
    w._on_robot_task_state(1)
    w._on_robot_at_home(False)
    w._on_arm_park(PARKING)
    w._on_arm_park(PARKED)
    w._on_robot_task_state(3)


def test_drive_parks_the_arm_first_then_drives(window) -> None:
    _ready(window)
    drove = []
    window._prepare_to_drive(lambda: drove.append(1))
    assert window.commands == ["rest"] and drove == [], "받침대에 올리기 전에는 달리지 않는다"
    assert window._robot_wait_ms() > window.ROBOT_TASK_WAIT_MS

    _park_done(window)
    assert drove == [1]
    assert window._erut_at_home() is True


def test_drive_from_the_wall_goes_home_then_parks(window) -> None:
    _ready(window)
    window._on_robot_at_home(False)                 # 팔이 벽 앞(태스크는 멈춤)
    drove = []
    window._prepare_to_drive(lambda: drove.append(1))
    assert window.commands == ["home"]
    window._on_robot_task_state(1)
    window._on_robot_at_home(True)
    window._on_robot_task_state(3)
    assert window.commands == ["home", "rest"] and drove == []
    _park_done(window)
    assert drove == [1]


def test_untaught_rest_never_drives(window) -> None:
    """무조건 거치 — 받침대 자세가 없어 못 올리면 차량을 움직이지 않고 E2002 로 멈춘다(2026-11-26)."""
    _ready(window)
    alarms = []
    window._add_alarm = lambda code, text: alarms.append(code)
    drove = []
    window._prepare_to_drive(lambda: drove.append(1))
    window._on_robot_task_state(1)
    window._on_arm_park(UNTAUGHT)                   # 펜던트에 받침대 자세가 없다
    window._on_robot_task_state(3)
    assert drove == [] and alarms[:2] == ["E9206", "E2002"]
    assert not window._pending_motions


def test_refused_rest_command_never_drives(window) -> None:
    _ready(window)
    drove = []
    window._prepare_to_drive(lambda: drove.append(1))
    window._on_rest_command_result("rest", False, "[move_rest] 받침대 태스크 task -p 실패")
    assert drove == [] and "E2002" in window.erut_session.error_codes()


def test_rest_only_at_lift_zero(window) -> None:
    """거치는 리프트 0 mm 에서만 — 다른 높이면 올리지도 달리지도 않는다."""
    _ready(window)
    window.lift.backend.reset(1200.0)
    assert window._robot_motion_block_reason("rest").startswith("리프트가 0 mm 가 아니라")
    window._request_rest()
    assert "rest" not in window.commands
    assert "리프트 0 mm 에서만" in window.main_screen.activity_label.text()


def test_no_robot_drives_as_before(window) -> None:
    drove = []
    window._prepare_to_drive(lambda: drove.append(1))
    assert drove == [1] and window.commands == []


def test_rest_button(window) -> None:
    _ready(window)
    window.main_screen.rest_button.click()
    assert window.commands == ["rest"]
    window.commands.clear()
    window._on_robot_at_home(False)                 # 벽 앞 — 받침대로 곧장 가지 않고 홈부터 간다
    window._forget_rest()
    window.main_screen.rest_button.click()
    assert window.commands == ["home"]


def test_no_home_command_while_the_rest_task_starts(window) -> None:
    """거치를 보내면 노드가 태스크를 틀기 전에 홈 플래그부터 내린다 — 그 틈에 홈을 보내거나 출발하면 안 된다
    (2026-11-27 현장: 거치 직후 홈을 보내고 차량이 출발했다)."""
    _ready(window)
    drove = []
    window._prepare_to_drive(lambda: drove.append(1))
    assert window.commands == ["rest"]
    window._on_robot_at_home(False)                 # 노드가 홈 플래그를 내렸다 — 태스크는 아직 안 돈다
    window._on_robot_task_state(3)
    assert window.commands == ["rest"] and drove == [], "홈을 보내지도 출발하지도 않는다"
    _park_done(window)
    assert drove == [1] and "home" not in window.commands


def test_job_start_parks_without_loading_the_scan_task_over_it(window) -> None:
    """작업 시작에 스캔 태스크를 불러오지 않는다 — 주행 전 파킹(rest)만 나간다(2026-12-04 현장).

    예전에는 시작에 remoteControl · stop · load_scan_task 를 보내고 같은 순간 rest 를 보냈다. 노드(rclpy)는
    한꺼번에 온 서비스 요청을 서비스를 만든 순서로 처리해 move_rest 가 먼저 돌고, 뒤이은 load_scan_task 가
    막 튼 받침대 태스크를 dusan_v6 로 덮어 파킹이 실패했다.
    """
    from smr_operator_ui.services import GridPlan

    _ready(window)
    window._start_erut_job(GridPlan(column_count=1, row_count=1, origin_x=3000.0,
                                    cell_width=721.0, cell_height=500.0))

    assert "rest" in window.commands, window.commands
    assert "load_scan_task" not in window.commands and "stop" not in window.commands, window.commands


def test_scan_start_after_parking_reloads_the_scan_task(window) -> None:
    """거치하면 펜던트에 park 태스크가 올라간다 — 그대로 play 하면 park 태스크가 돌고 멈춘다(E9202,
    2026-11-27 현장). 스캔은 노드의 start_scan_task 로 튼다 — 노드가 매번 스캔 태스크를 불러와(task -p)
    불려 있는지 · 실제로 도는지까지 본다(2026-12-03)."""
    _ready(window)
    window._prepare_to_drive(lambda: None)
    _park_done(window)
    window._on_robot_at_home(True)                  # (팔이 홈이라 되돌리기 없이) 바로 스캔을 튼다
    window._on_arm_park(READY)
    window._work_area_ready_for_scan = lambda: True
    window.commands.clear()
    window._start_robot_scan()
    assert window.commands[:2] == ["remote_control_on", "stop"]
    window._play_timer.timeout.emit()               # 1.2 s 뒤의 출발
    assert window.commands[-1] == "start_scan_task" and "play" not in window.commands


def test_calibration_from_the_rest_starts_there(window) -> None:
    """캘리브레이션을 받침대 위(파킹)에서 시작하면 홈에 갔다 다시 파킹하지 않는다(2026-12-01)."""
    _parked(window)
    ran: list[str] = []
    window._rest_before_drive(lambda: ran.append("drive"))
    assert ran == ["drive"] and window.commands == []


def test_calibration_waits_for_the_node_to_restore_the_parked_state(window) -> None:
    """컨트롤러를 껐다 켜 360 이 0 — 홈으로 되돌리지 않고 노드가 2 로 맞추기를 기다렸다가 그 자리에서 간다."""
    window._on_robot_task_state(3)
    window._on_robot_at_home(True)
    window._on_robot_at_home(False)
    window._on_arm_park(0)
    window._arm_on_park_path = lambda: True
    ran: list[str] = []
    window._rest_before_drive(lambda: ran.append("drive"))
    assert ran == [] and "home" not in window.commands and "rest" not in window.commands
    window._on_arm_park(PARKED)                  # 노드 _settle_arm_rest
    assert ran == ["drive"] and "home" not in window.commands and "rest" not in window.commands


# ---- 파킹을 보냈다는 표시가 남아 다음 구역부터 파킹이 안 나가던 문제 (2026-12-02) -----------------
def _at_home(w) -> None:
    w._on_robot_task_state(3)
    w._on_arm_park(READY)
    w._on_robot_at_home(True)


def test_park_task_that_stops_off_the_rest_is_reported_and_parking_is_sent_again(window, qtbot) -> None:
    """받침대 태스크가 펜던트 팝업 등으로 360 = 2 전에 멈췄다 — E9206 으로 알리고 표시를 푼다. 다음 주행 때
    파킹을 다시 보낸다(예전에는 「팔을 받침대에 올린 뒤 주행합니다」만 뜨고 아무것도 안 나갔다)."""
    window.REST_END_GRACE_MS = 50
    _at_home(window)
    window._rest_before_drive(lambda: None)
    assert window.commands.count("rest") == 1 and window._rest_sent
    window._on_robot_task_state(1)              # 받침대 태스크가 돈다
    window._on_robot_at_home(False)
    window._on_arm_park(1)
    window._on_robot_task_state(3)              # 자세 사이에서 멈춤 — 360 은 1
    qtbot.waitUntil(lambda: not window._rest_sent, timeout=2000)
    assert "E9206" in window.main_screen.activity_label.text() or window._pending_motions == []

    _at_home(window)                            # 작업자가 홈으로 되돌렸다
    window._rest_before_drive(lambda: None)
    assert window.commands.count("rest") == 2, "다음 주행 때 파킹을 다시 보낸다"


def test_park_without_a_node_reply_times_out(window, qtbot) -> None:
    """노드가 끝내 답하지 않으면(태스크도 안 돎) E9206 으로 풀고 다음 주행 때 다시 보낸다."""
    window.REST_REPLY_TIMEOUT_MS = 100
    _at_home(window)
    window._rest_before_drive(lambda: None)
    assert window._rest_sent
    qtbot.waitUntil(lambda: not window._rest_sent, timeout=2000)
    window._rest_before_drive(lambda: None)
    assert window.commands.count("rest") == 2


def test_slow_node_reply_is_not_a_failure(window, qtbot) -> None:
    """노드는 task -p · play 를 다 보낸 뒤에 답한다 — 늦게 답해도(앞 명령 처리 중) 실패로 끊지 않는다(2026-12-02)."""
    window.REST_START_TIMEOUT_MS = 100            # 예전 감시(보낸 때부터 20 초)라면 여기서 끊겼다
    _at_home(window)
    window._rest_before_drive(lambda: None)
    qtbot.wait(300)
    assert window._rest_sent, "답을 받기 전에는 태스크 시작 감시를 걸지 않는다"
    said: list[str] = []
    window.main_screen.activity_shown.connect(said.append)
    window.ros_status.command_result.emit("rest", True, "[move_rest] 받침대 파킹 — 팔을 올립니다")
    assert any("로봇:" in t and "응답" in t for t in said), said
    window._on_robot_task_state(1)
    window._on_robot_at_home(False)
    window._on_arm_park(1)
    window._on_arm_park(PARKED)
    window._on_robot_task_state(3)
    assert not window._rest_sent, "받침대 위(2)가 되면 끝난다"


def test_replied_park_that_never_runs_is_reported(window, qtbot) -> None:
    """노드는 틀었다고 답했는데 태스크가 끝내 돌지 않았다 — E9206 으로 푼다."""
    window.REST_START_TIMEOUT_MS = 100
    _at_home(window)
    window._rest_before_drive(lambda: None)
    window.ros_status.command_result.emit("rest", True, "[move_rest] 받침대 파킹 — 팔을 올립니다")
    qtbot.waitUntil(lambda: not window._rest_sent, timeout=2000)


def test_stop_forgets_a_pending_park(window) -> None:
    _at_home(window)
    window._rest_before_drive(lambda: None)
    assert window._rest_sent
    window._stop_job_locally()
    assert not window._rest_sent and not window._auto_rest_sent


def test_normal_home_reply_clears_the_unpark_flag(window) -> None:
    window._unpark_sent = True
    window._note_unpark_reply("home", True, "[move_home] 홈으로 갑니다")
    assert not window._unpark_sent


def test_unpark_that_stops_away_from_home_clears_the_flag(window, qtbot) -> None:
    window.REST_END_GRACE_MS = 50
    _parked(window)
    window._unpark_sent = True
    window._on_robot_task_state(1)
    window._on_robot_task_state(3)              # 차량 미고정으로 멈춤 — 홈이 아니다
    qtbot.waitUntil(lambda: not window._unpark_sent, timeout=2000)


def test_wait_is_extended_when_parking_is_sent_late(window) -> None:
    """차량을 먼저 고정하느라 파킹이 늦게 나가도, 나간 때부터 받침대 동작만큼 기다린다.

    고정을 거는 순간의 30 초만 기다려, 파킹이 도는 중에 E2002 로 이동을 멈췄다(2026-12-30).
    """
    _at_home(window)
    late: list = []

    def gate(_label, retry, _refuse) -> bool:
        if late:
            return False
        late.append(retry)
        return True

    window._robot_task_vehicle_gate = gate
    window._rest_before_drive(lambda: None)
    assert late and not window._rest_sent, "차량 고정을 기다리는 중 — 아직 안 보냈다"
    assert window._motion_wait_timer.interval() == window.ROBOT_TASK_WAIT_MS
    late[0]()
    assert window._rest_sent and window._motion_wait_timer.isActive()
    assert window._motion_wait_timer.interval() == window.ROBOT_TASK_WAIT_MS + window.UNPARK_WITHIN_MS_AT_FULL_SPEED
