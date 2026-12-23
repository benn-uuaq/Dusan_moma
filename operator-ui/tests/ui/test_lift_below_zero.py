"""리프트가 0 아래로 처진 채 시작 · 검사(2026-12-23) — 오류를 내지 않고, 아웃트리거 고정 → 리프트 0 → 로봇 정상 → 홈
→ 구역 높이 순서로 간다. 자동 모드 수동 버튼 잠금 · 작업자 운전 모드 저장 잠금 · 검사 대상 지름 입력도 여기서 본다."""

import pytest
from PyQt6.QtCore import Qt, QTimer
from PyQt6.QtWidgets import QApplication, QDialogButtonBox, QPushButton

from smr_operator_ui.app import OperatorWindow
from smr_operator_ui.keypad import NumericKeypadDialog, TouchDoubleSpinBox
from smr_operator_ui.services import SequencerState, vehicle_client
from smr_operator_ui.services.job_sequencer import GridPlan


@pytest.fixture
def w(qtbot):
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    qtbot.waitUntil(lambda: not window._initial_scopes, timeout=5000)
    for motion in (window.amr, window.lift, window.outrigger):
        motion.select("vehicle")
    window.log = []
    window.ros_status.call_command = lambda name, *a, **k: window.log.append(name) or True
    window.ros_status.send_value = lambda name, value: True
    window.vehicle.set_job = lambda *a, **k: window.log.append("fix") or True
    window.vehicle.lift = lambda job, h, speed: window.log.append(("lift", round(h * 1000))) or True
    window.vehicle.control = lambda *a, **k: window.log.append("control") or True
    window._on_robot_at_home(True)               # 홈 플래그를 쓰는 로봇
    window._on_robot_at_home(False)
    window._on_arm_park(window.ARM_PARKED)       # 팔은 받침대 위
    window._robot_work_area = [400, 600, 30, 0]
    window.errors = []
    window.erut_session.client.publish_error = lambda e, job="": window.errors.append(e.get("code")) or True
    window.log.clear()
    yield window
    window.close()


def _status(w, **values) -> None:
    base = {"state": "HOLD", "hold": "SET", "error_code": 0, "lift_h": -0.03, "lift_state": "STOP"}
    base.update(values)
    w.vehicle._online, w.vehicle._last = True, base
    w.vehicle.status_changed.emit(dict(base))


def _start(w) -> None:
    w.sequencer.start(GridPlan(column_count=1, row_count=1, cell_width=400.0, cell_height=600.0), 150.0)


def _alarms(w) -> list:
    return [] if w.cobot_manual_screen._alarm_empty else [
        w.cobot_manual_screen.alarm_list.item(i).text() for i in range(w.cobot_manual_screen.alarm_list.count())]


def test_a_lift_below_zero_is_not_an_error(w) -> None:
    for height in (-0.002, -0.03, -0.2):
        _status(w, lift_h=height, state="STOP", hold="RELEASE")
    assert w.errors == [] and _alarms(w) == [] and w.log == []


def test_the_outriggers_come_first_then_the_lift_to_zero_then_the_robot_home(w, qtbot) -> None:
    _status(w, state="STOP", hold="RELEASE")
    _start(w)
    assert w.log == ["fix"], "아웃트리거 먼저 — 리프트 · 로봇은 아직"
    _status(w)
    qtbot.waitUntil(lambda: ("lift", 0) in w.log, timeout=2000)
    assert w.log == ["fix", ("lift", 0)] and w.sequencer.state is SequencerState.SECURING
    _status(w, lift_h=-0.02, lift_state="RUNNING")
    assert "home" not in w.log
    _status(w, lift_h=0.0, lift_state="FINISH")
    assert w.log[-1] == "home" and w.sequencer.state is SequencerState.LEVELING
    assert w.errors == [] and _alarms(w) == []


def test_a_lift_at_zero_goes_straight_home(w, qtbot) -> None:
    _status(w, lift_h=0.0)
    _start(w)
    qtbot.waitUntil(lambda: "home" in w.log, timeout=2000)
    assert not any(isinstance(entry, tuple) for entry in w.log)


def test_a_safeguard_stop_is_waited_for_before_home(w, qtbot) -> None:
    _status(w, lift_h=0.0)
    w._on_robot_safety_mode(12)
    _start(w)
    qtbot.wait(100)
    assert "home" not in w.log and w.sequencer.state is SequencerState.SECURING
    w._on_robot_safety_mode(1)
    assert "home" in w.log


def test_locked_brakes_are_released_by_rcs_and_the_job_goes_on(w, qtbot) -> None:
    status = w.ros_status
    status.connected_changed.emit(True)
    status.control_method_changed.emit(2, "Remote")
    status.safety_mode_changed.emit(1)
    status.robot_mode_changed.emit(5, "IDLE")
    status.primary_robot_mode_changed.emit(5)
    w.robot_recovery.SETTLE_S = 0.0
    _status(w, lift_h=0.0)
    _start(w)
    qtbot.waitUntil(lambda: "brake_release" in w.log, timeout=3000)
    assert "home" not in w.log and w.sequencer.state is SequencerState.SECURING, "충돌 정지로 보지 않는다"
    status.robot_mode_changed.emit(7, "RUNNING")
    status.primary_robot_mode_changed.emit(7)
    qtbot.waitUntil(lambda: "home" in w.log, timeout=4000)


def test_brakes_locked_after_a_collision_are_not_released_by_themselves(w, qtbot) -> None:
    status = w.ros_status
    status.connected_changed.emit(True)
    status.safety_mode_changed.emit(3)
    status.safety_mode_changed.emit(1)
    status.robot_mode_changed.emit(5, "IDLE")
    status.primary_robot_mode_changed.emit(5)
    _status(w, lift_h=0.0)
    _start(w)
    qtbot.wait(300)
    assert "brake_release" not in w.log and "home" not in w.log


def test_a_robot_that_never_gets_normal_ends_the_job(w, qtbot) -> None:
    w.ROBOT_NORMAL_WAIT_MS = 200
    _status(w, lift_h=0.0)
    w._on_robot_safety_mode(12)
    _start(w)
    qtbot.waitUntil(lambda: w.sequencer.state is SequencerState.STOPPED, timeout=3000)
    assert "E9203" in w.errors


def test_stop_while_the_lift_goes_to_zero_drops_the_rest(w, qtbot) -> None:
    _status(w)
    _start(w)
    qtbot.waitUntil(lambda: ("lift", 0) in w.log, timeout=2000)
    w._stop_job_locally()
    assert all(entry[1] >= 0 for entry in w.log if isinstance(entry, tuple)), "음수 높이를 보내지 않는다"
    w.log.clear()
    _status(w, lift_h=0.0, lift_state="FINISH")
    w.lift.arrived.emit()
    qtbot.wait(100)
    assert "home" not in w.log


def test_pause_while_the_lift_goes_to_zero_resumes_the_same_order(w, qtbot) -> None:
    _status(w)
    _start(w)
    qtbot.waitUntil(lambda: ("lift", 0) in w.log, timeout=2000)
    w.sequencer.pause()
    w.log.clear()
    w.sequencer.resume()
    assert ("lift", 0) in w.log and "home" not in w.log
    _status(w, lift_h=0.0, lift_state="FINISH")
    assert "home" in w.log


def test_parking_before_a_drive_sets_the_lift_to_zero_first(w) -> None:
    w._on_arm_park(w.ARM_READY)
    w._on_robot_at_home(True)
    _status(w)
    w.log.clear()
    w._prepare_to_drive(lambda: None)
    assert w.log == [("lift", 0)], "처진 채로 받침대에 올리지 않는다"
    _status(w, lift_h=0.0, lift_state="FINISH")
    assert w.log[-1] == "rest"


@pytest.mark.parametrize("height, refused", [(-0.03, False), (0.0, False), (0.0009, False), (0.001, True), (0.05, True)])
def test_release_is_refused_only_from_1_mm(w, height, refused) -> None:
    _status(w, lift_h=height)
    assert bool(w._manual_release_lift_blocker(w.vehicle.last_status)) is refused
    assert bool(w._manual_blocker("outrigger_release")) is refused      # 자동 모드


# ---- 자동 모드 — 수동 버튼 잠금 ------------------------------------------------------------------
def _free(w, monkeypatch, mode: int) -> None:
    monkeypatch.setattr(type(w.vehicle), "plc_mode", property(lambda self: mode))
    w.vehicle.plc_mode_changed.emit(mode)


def test_auto_mode_locks_the_manual_buttons_and_keeps_the_four(w, monkeypatch) -> None:
    main, manual, cobot = w.main_screen, w.screens["manual"], w.cobot_manual_screen
    manual.set_available(True)
    w._sync_auto_lock()
    moving = (main.home_button, main.rest_button, *manual.jog_buttons.values(), manual.lift_button,
              manual.outrigger_set_button, manual.outrigger_release_button, manual.init_button, manual.pose_button,
              manual.reset_button, *cobot.power_buttons.values(),
              cobot.program_buttons["play"], cobot.program_buttons["pause"])
    assert not any(b.isEnabled() for b in moving)
    kept = (main.start_button, main.measure_button, main.stop_button, main.settings_button, main.notice_clear_button,
            manual.stop_button, cobot.program_buttons["stop"])
    assert all(b.isEnabled() for b in kept)
    cobot.set_robot_mode(5, "IDLE")
    assert not cobot.power_buttons["brake_release"].isEnabled(), "IDLE 이 돼도 잠긴 채"
    main.set_pause_override(False)
    assert main.pause_button.isEnabled()
    _free(w, monkeypatch, 0)
    assert all(b.isEnabled() for b in moving)


def test_a_dummy_vehicle_does_not_lock_the_buttons(qtbot) -> None:
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window._sync_auto_lock()
    assert window.main_screen.home_button.isEnabled()
    window.close()


# ---- 작업자 — 운전 모드 저장 ------------------------------------------------------------------------
def test_an_operator_cannot_open_the_mode_slots(w) -> None:
    w.navigate("settings")
    w.navigate("modes")
    assert w._current_screen_key == "settings" and "관리자" in w._last_popup[1]
    w.set_access_mode("admin")
    w.navigate("modes")
    assert w._current_screen_key == "modes"
    w.set_access_mode("operator")
    assert w._current_screen_key == "settings"


# ---- 검사 대상 지름 입력 ------------------------------------------------------------------------------
def _type_diameter(qtbot, w, keys: str) -> None:
    """화면을 누르는 대로 — 검사 대상 창의 지름 칸 → 키패드 숫자 → 확인 → 창 확인."""
    def press_keys() -> None:
        pad = QApplication.activeModalWidget()
        assert isinstance(pad, NumericKeypadDialog)
        buttons = {b.text(): b for b in pad.findChildren(QPushButton)}
        for key in keys:
            qtbot.mouseClick(buttons[key], Qt.MouseButton.LeftButton)
        qtbot.mouseClick(buttons["확인"], Qt.MouseButton.LeftButton)

    def open_field() -> None:
        dialog = QApplication.activeModalWidget()
        field = next(f for f in dialog.findChildren(TouchDoubleSpinBox) if "지름" in f.dialog_title)
        QTimer.singleShot(50, press_keys)
        qtbot.mouseClick(field.lineEdit(), Qt.MouseButton.LeftButton)
        dialog.findChild(QDialogButtonBox).button(QDialogButtonBox.StandardButton.Ok).click()

    QTimer.singleShot(50, open_field)
    w.main_screen._edit_target_dimensions()


@pytest.mark.parametrize("mode", ["admin", "operator"])
@pytest.mark.parametrize("keys, metres", [("2.5", 2.5), ("3", 3.0), ("1.669", 1.669), ("0", 0.0), (".8", 0.8)])
def test_typing_a_diameter_replaces_the_old_value(w, qtbot, keys, metres, mode) -> None:
    w.show()
    w.set_access_mode(mode)                      # 작업자도 지름은 넣는다
    w._set_target_geometry({"shape": "cylinder", "diameter": 1669, "height": 6000})
    _type_diameter(qtbot, w, keys)
    assert w.main_screen.orbit_view.target_dimensions()[0] == pytest.approx(metres)


def test_the_keypad_keeps_the_sign_and_limits_decimals(qtbot) -> None:
    pad = NumericKeypadDialog(1.669, -10, 10, 3)
    qtbot.addWidget(pad)
    pad._toggle_sign()
    pad._append("5")
    assert pad.display.text() == "-5"
    pad = NumericKeypadDialog(1.669, 0, 10, 3)
    qtbot.addWidget(pad)
    pad._backspace()
    pad._append("8")
    pad._append("8")
    assert pad.display.text() == "1.668" and "소수 3자리" in pad.error.text(), "지우기부터 누르면 지금 값을 고친다"


def test_marking_follows_the_same_order(w) -> None:
    """마킹도 차량이 새 점에 선 뒤 아웃트리거 → 리프트 0 → 로봇 홈 → 점 높이다."""
    _status(w)
    w.mark_runner.start([{"id": "1", "x": 0, "y": 0}], 400, 600)
    runner = w.mark_runner
    w.amr.cancel()                               # 차량은 점에 섰다
    runner._step = "secure"
    w.log.clear()
    runner._advance("secure")
    assert w.log == [("lift", 0)] and runner.step == "secure"
    _status(w, lift_h=0.0, lift_state="FINISH")
    assert runner.step == "lift" and w.log[-1] == "home"


# ---- 지름은 ERUT 값이 먼저 -------------------------------------------------------------------------
GEOMETRY = {"shape": "cylinder", "diameter": 1669, "height": 6000}


def _diameter(w) -> float:
    return w._target_geometry()["diameter"]


def _calibrated(w) -> None:
    session = w.erut_session
    session._calibrated, session._calibrated_geometry, session._erut_geometry = True, dict(GEOMETRY), dict(GEOMETRY)
    w._set_target_geometry(GEOMETRY)


@pytest.mark.parametrize("action", ["prepare", "start", "mark"])
def test_an_erut_command_puts_its_diameter_back(w, action) -> None:
    """geometry 없이 온 명령이어도 — 작업자가 다른 작업에 쓰려고 넣은 지름이 ERUT 작업에 남지 않는다."""
    _calibrated(w)
    w._set_target_dimensions(2.5, 6.0)
    assert _diameter(w) == pytest.approx(2500)
    w.erut_session.handle_request("query", {"req_id": "q"})
    assert _diameter(w) == pytest.approx(2500), "묻기만 하면 그대로"
    w.erut_session.handle_request(action, {"req_id": "r1", "job_id": "j1"})
    assert _diameter(w) == pytest.approx(1669)


def test_an_erut_command_does_not_touch_a_running_rcs_job(w) -> None:
    _calibrated(w)
    w._set_target_dimensions(2.5, 6.0)
    w.sequencer._state = SequencerState.SCANNING
    w.erut_session.handle_request("start", {"req_id": "r1", "job_id": "j1"})
    assert _diameter(w) == pytest.approx(2500)
    w.sequencer._state = SequencerState.IDLE


def test_the_diameter_is_locked_while_erut_works(w, monkeypatch) -> None:
    from PyQt6.QtWidgets import QDialog

    seen = []

    def run(dialog):
        field = next(f for f in dialog.findChildren(TouchDoubleSpinBox) if "지름" in f.dialog_title)
        seen.append(field.isEnabled())
        field.setValue(2.5)
        return QDialog.DialogCode.Accepted

    monkeypatch.setattr(QDialog, "exec", run)
    _calibrated(w)
    w.erut_session._start_req_id = "s1"
    w.main_screen._edit_target_dimensions()
    assert seen == [False] and _diameter(w) == pytest.approx(1669)
    w.erut_session._start_req_id = ""


def test_an_erut_value_that_arrives_while_the_window_is_open_wins(w, monkeypatch) -> None:
    from PyQt6.QtWidgets import QDialog

    def run(dialog):
        next(f for f in dialog.findChildren(TouchDoubleSpinBox) if "지름" in f.dialog_title).setValue(2.5)
        w._set_target_geometry({"shape": "cylinder", "diameter": 1800, "height": 6000})
        return QDialog.DialogCode.Accepted

    monkeypatch.setattr(QDialog, "exec", run)
    _calibrated(w)
    w.main_screen._edit_target_dimensions()
    assert _diameter(w) == pytest.approx(1800)


# ---- 수동 해제 — 리프트를 0 mm 로 먼저 ---------------------------------------------------------------
@pytest.fixture
def manual(w, monkeypatch):
    """코봇 수동 — 보낸 ManualCommand 를 적는다. report() 로 차량 상태를 넣는다."""
    monkeypatch.setattr(vehicle_client.VehicleClient, "plc_mode", property(lambda self: 0))
    for motion in (w.amr, w.lift, w.outrigger):
        motion.select("vehicle")
    w.sent = []
    w.vehicle.manual = lambda **fields: w.sent.append(fields) or True

    def report(lift_h, lift_state="STOP", hold="SET", **more):
        status = {"state": "STOP", "hold": hold, "error_code": 0, "lift_h": lift_h, "lift_state": lift_state, **more}
        w.vehicle._online, w.vehicle._last = True, status
        w.vehicle.status_changed.emit(dict(status))

    w.report = report
    return w


LIFT_ZERO, RELEASE = {"cmd_mv_lift": 1, "lift_height": 0.0}, {"cmd_outrg_set": 1}


def test_manual_release_lifts_to_zero_first(manual) -> None:
    manual.report(-0.012)
    manual._manual_command(dict(RELEASE))
    assert manual.sent == [LIFT_ZERO]
    manual.report(-0.012)                        # 아직 출발 전
    manual.report(-0.004, "RUNNING")
    assert manual.sent == [LIFT_ZERO]
    manual.report(0.0, "FINISH")
    assert manual.sent == [LIFT_ZERO, RELEASE]
    manual.report(0.0, "FINISH")
    assert manual.sent == [LIFT_ZERO, RELEASE], "한 번만"


@pytest.mark.parametrize("how", ["stop", "refused", "mode", "error", "halted", "fault"])
def test_manual_release_is_dropped(manual, monkeypatch, how) -> None:
    manual.vehicle.control = lambda *_a, **_k: True
    manual.report(-0.012)
    manual._manual_command(dict(RELEASE))
    manual.report(-0.008, "RUNNING")
    if how == "stop":
        manual._manual_vehicle_stop()
    elif how == "refused":
        manual.vehicle.command_result.emit("manual_command", False, "lift requires secured outriggers (DM025)")
    elif how == "mode":
        monkeypatch.setattr(vehicle_client.VehicleClient, "plc_mode", property(lambda self: 1))
        manual.report(-0.004, "RUNNING")
    elif how == "error":
        manual.report(-0.004, "STOP", error_code=203)
    elif how == "halted":
        manual.report(-0.006, "STOP")
    else:
        manual._drop_robot_starts()
    manual.report(0.0, "FINISH")
    assert manual.sent == [LIFT_ZERO]


def test_manual_release_at_zero_or_above(manual) -> None:
    manual.report(0.0)
    manual._manual_command(dict(RELEASE))
    assert manual.sent == [RELEASE], "0 이면 바로"
    manual.report(0.005)
    assert "0 mm" in manual._manual_blocker("outrigger_release"), "양수면 거절"
    manual.sent.clear()
    manual.report(-0.012, hold="RELEASE")
    assert manual._manual_blocker("outrigger_release") == ""
    manual._manual_command(dict(RELEASE))
    assert manual.sent == [RELEASE], "고정이 풀려 있으면 리프트를 못 움직인다 — 바로 보낸다"


@pytest.mark.parametrize("height", [-0.002, -0.012])
def test_a_low_lift_that_does_not_start_still_releases(manual, monkeypatch, height) -> None:
    """AGV 노드는 3 mm 안 차이면 리프트를 돌리지 않는다 — 음수인 채로도 해제한다(2026-12-23 AGV 판)."""
    monkeypatch.setattr(manual, "RELEASE_ZERO_GRACE_MS", 0)
    manual.report(height)
    manual._manual_command(dict(RELEASE))
    manual.report(height)
    assert manual.sent == [LIFT_ZERO, RELEASE]


@pytest.mark.parametrize("parked", [True, False])
def test_a_low_lift_goes_to_zero_with_the_arm_home_or_parked(manual, monkeypatch, parked) -> None:
    monkeypatch.setattr(manual, "_robot_motion_block_reason",
                        lambda kind="lift": "받침대 위" if parked and kind == "lift" else "")
    target = manual.screens["manual"].lift_target
    manual.report(-0.012)
    target.setValue(0)
    assert manual._manual_blocker("lift") == ""
    target.setValue(300)
    assert bool(manual._manual_blocker("lift")) is parked, "양수로는 홈에서만"
    manual.report(0.1)
    target.setValue(0)
    assert bool(manual._manual_blocker("lift")) is parked


def test_a_spread_arm_still_blocks_the_low_lift(manual, monkeypatch) -> None:
    monkeypatch.setattr(manual, "_robot_motion_block_reason", lambda kind="lift": "로봇이 홈 위치에 있지 않습니다")
    manual.report(-0.012)
    manual.screens["manual"].lift_target.setValue(0)
    assert manual._manual_blocker("lift")


@pytest.mark.parametrize("held", [True, False])
def test_auto_drive_zeroes_the_lift_before_release_with_the_arm_parked(manual, monkeypatch, held) -> None:
    order = []
    monkeypatch.setattr(vehicle_client.VehicleClient, "plc_mode", property(lambda self: 2))
    monkeypatch.setattr(manual, "_arm_on_rest", lambda: True)
    monkeypatch.setattr(manual, "_rest_before_drive", lambda then: then())
    monkeypatch.setattr(manual.lift, "move_to", lambda target, *_a, **_k: (
        order.append(("lift", target)), manual.lift.arrived.emit()))
    monkeypatch.setattr(manual._vehicle_finish, "move_to", lambda *_a: (
        order.append("finish"), manual._vehicle_finish.arrived.emit()))
    manual.report(-0.012, state="HOLD" if held else "STOP", hold="SET" if held else "RELEASE")
    manual._prepare_to_drive(lambda: order.append("drive"))
    assert order == ([("lift", 0.0)] if held else []) + ["finish", "drive"]


def test_the_notice_changes_when_the_outriggers_come_down(manual, monkeypatch) -> None:
    """자동 이동이 끝나 아웃트리거를 내리는 동안 메인 화면 알림이 바뀐다(2026-12-23)."""
    monkeypatch.setattr(manual._vehicle_amr, "ARRIVED_SETTLE_S", 0.0)
    manual.vehicle.set_job = lambda *_a, **_k: True
    manual.vehicle.control = lambda *_a, **_k: True
    manual.report(0.0, hold="RELEASE")
    manual.amr.move_to(manual.amr.position + 700.0, label="2구역")
    manual.vehicle.command_result.emit("set_job", True, "")
    job = manual._vehicle_amr._job_id
    manual.report(0.0, hold="RELEASE", state="RUNNING", job_id=job, mv_dist=0.3, speed=0.1)
    assert "2구역" in manual.main_screen.activity_label.text()
    manual.report(0.0, hold="RELEASE", state="RUNNING", job_id=job, mv_dist=0.7, speed=0.0)
    assert "아웃트리거 고정 중" in manual.main_screen.activity_label.text()
