"""자동 모드 차량 고정을 RCS 가 스스로 한다(2026-12-09).

현장: 자동 모드에서 「로봇 홈」을 누르자 RCS 가 리프트 명령을 보냈고, 차량이 HOLD 가 아니라 거절됐다. 로봇은
받침대 되돌리기 · 스캔 시작에서 차량 고정 확인(309)을 기다리는데, RCS 는 고정을 하지 않고 기다리기만 했다.
이제 HOLD 가 아니면 RCS 가 거리 0 작업으로 먼저 고정하고 이어 간다. (UI 시험은 conftest 가 PLC 를 자동 모드로 둔다.)
"""

import pytest

from smr_operator_ui.app import OperatorWindow


@pytest.fixture
def window(qtbot):
    w = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(w)
    qtbot.waitUntil(lambda: not w._initial_scopes, timeout=5000)      # 저장 설정을 다 읽은 뒤에 차량으로 붙인다
    for motion in (w.amr, w.lift, w.outrigger):
        motion.select("vehicle")
    w.jobs = []
    w.vehicle.set_job = lambda job_id, dist, speed, standoff=0.0, radius=0.0: w.jobs.append(dist) or True
    w.commands = []
    w.ros_status.call_command = lambda name, *args, **kwargs: w.commands.append(name) or True
    yield w
    w.close()


def _status(w, **values) -> None:
    assert w.amr.active == "vehicle"
    base = {"state": "STOP", "hold": "RELEASE", "error_code": 0, "lift_h": 0.0}
    base.update(values)
    w.vehicle._online = True
    w.vehicle._last = base


def test_unpark_secures_the_vehicle_before_the_robot_waits_for_309(window) -> None:
    window._arm_on_park_path = lambda: True
    _status(window, state="FINISH", hold="RELEASE")
    window._send_home()
    assert window.jobs == [0.0], "거리 0 작업으로 먼저 고정"
    assert "home" not in window.commands, "고정 전에는 되돌리기를 보내지 않는다"
    assert "받침대 되돌리기 전 고정" in window.main_screen.activity_label.text()
    _status(window, state="HOLD", hold="SET")
    window.outrigger.backend._finish(True)          # 어댑터가 고정 도착을 낸다(움직임 끝 → arrived)
    assert window.commands.count("home") == 1


def test_unpark_on_hold_goes_straight(window) -> None:
    window._arm_on_park_path = lambda: True
    _status(window, state="HOLD", hold="SET")
    window._send_home()
    assert window.jobs == [] and window.commands == ["home"]


def test_home_off_the_park_path_fixes_the_vehicle_first_in_auto(window) -> None:
    """받침대 길이 아니어도 — 로봇은 아웃트리거가 고정돼야 PLC 가 세이프가드를 재설정해 움직인다(2026-12-14).
    예전에는 309 를 안 기다린다고 고정 없이 홈을 보냈고, 세이프가드 중이라 태스크가 거절됐다."""
    window._arm_on_park_path = lambda: False
    _status(window, state="FINISH", hold="RELEASE")
    window._send_home()
    assert window.jobs == [0.0] and "home" not in window.commands
    _status(window, state="HOLD", hold="SET")
    window.outrigger.backend._finish(True)
    assert window.commands == ["home"]


def test_stop_drops_the_home_waiting_for_the_hold(window) -> None:
    window._arm_on_park_path = lambda: True
    _status(window, state="FINISH", hold="RELEASE")
    window._send_home()
    window._stop_job_locally()
    _status(window, state="HOLD", hold="SET")
    window.outrigger.arrived.emit()
    assert "home" not in window.commands, "정지 뒤에 늦게 온 고정 도착으로 되돌리기를 보내지 않는다"


def test_failed_hold_does_not_send_home_later(window) -> None:
    window._arm_on_park_path = lambda: True
    _status(window, state="FINISH", hold="RELEASE")
    window._send_home()
    window.outrigger.problem.emit("아웃트리거 고정: 거절")
    window.outrigger.arrived.emit()                       # 다른 일로 난 나중 도착
    assert "home" not in window.commands


def test_robot_scan_start_secures_first(window) -> None:
    starts: list[int] = []
    window._work_area_ready_for_scan = lambda: True
    window._uses_start_z = lambda: False
    window._arm_on_park_path = lambda: False
    window.ros_status.send_value = lambda name, value: starts.append((name, value)) or True
    _status(window, state="STOP", hold="RELEASE")
    window._start_robot_scan()
    assert window.jobs == [0.0] and starts == [], "고정 전에는 태스크를 틀지 않는다"
    _status(window, state="HOLD", hold="SET")
    window.outrigger.arrived.emit()
    assert ("scan_go", 0) in starts, "고정되면 스캔 시작을 잇는다"


def test_robot_ready_signal_in_auto_mode_takes_outriggers_down(window, monkeypatch) -> None:
    """자동 모드도 아웃트리거가 내려가 서 있으면(STOP · HOLD) 고정이다(2026-12-15 — 예전에는 HOLD 만 봤다)."""
    from smr_operator_ui.services import vehicle_client
    window.outrigger.backend._position = 1.0
    _status(window, state="STOP", hold="SET")
    assert window._vehicle_secured(), "자동 모드 — 아웃트리거가 내려간 STOP 도 고정이다"
    _status(window, state="HOLD", hold="SET")
    assert window._vehicle_secured()
    _status(window, state="STOP", hold="RELEASE")
    assert not window._vehicle_secured()
    _status(window, state="FINISH", hold="SET")
    assert not window._vehicle_secured()
    monkeypatch.setattr(vehicle_client.VehicleClient, "plc_mode", property(lambda self: 0))
    _status(window, state="STOP", hold="SET")
    assert window._vehicle_secured(), "수동 모드는 조작반에서 내린 아웃트리거(STOP)도 고정이다"


def test_manual_stop_keeps_hold_in_auto_mode(window) -> None:
    lifts: list[tuple] = []
    controls: list[str] = []
    window.vehicle.lift = lambda job_id, height, speed: lifts.append((round(height, 3), speed)) or True
    window.vehicle.control = lambda state="", reset=False, job_cancel=False: controls.append(state) or True
    _status(window, state="HOLD", hold="SET", lift_h=0.75)
    window.screens["manual"].stop_requested.emit()
    assert controls == [], "HOLD 에서 STOP 을 보내지 않는다"
    assert lifts and lifts[-1][0] == 0.75, "리프트를 지금 높이에 세운다"
    _status(window, state="RUNNING", hold="RELEASE")
    window.screens["manual"].stop_requested.emit()
    assert controls == ["STOP"], "달리는 중이면 예전처럼 STOP"


# ---- PLC 모드(DM001) — 0 코봇 수동 · 1 주행 수동 · 2 자동 (2026-12-09) -------------------------------------
def _running_window(qtbot):
    from smr_operator_ui.services.job_sequencer import SequencerState
    w = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(w)
    qtbot.waitUntil(lambda: not w._initial_scopes, timeout=5000)
    w.erut.publish_event = lambda *a, **k: True
    w.erut.publish_res = lambda *a, **k: True
    w.ros_status.call_command = lambda *a, **k: True
    w.ros_status.send_value = lambda *a, **k: True
    w._start_robot_scan = lambda: None
    w._start_inspection()
    assert w.sequencer.state not in (SequencerState.IDLE, SequencerState.PAUSED)
    assert w.amr.select("vehicle")                       # 차량으로 붙은 작업처럼
    return w


@pytest.mark.parametrize("mode, name", [(0, "코봇"), (1, "차량")])
def test_switching_to_a_manual_mode_pauses_the_job(qtbot, mode, name) -> None:
    """수동 모드에서는 조작반으로 리프트 · 아웃트리거(· 주행)를 움직일 수 있다 — 로봇이 그대로 스캔하면 위험하다."""
    from smr_operator_ui.services.job_sequencer import SequencerState
    w = _running_window(qtbot)
    w.vehicle.plc_mode_changed.emit(mode)
    assert w.sequencer.state is SequencerState.PAUSED
    assert f"「{name}」(수동)" in w.main_screen.activity_label.text()
    w.close()


def test_auto_or_unknown_mode_does_not_pause(qtbot) -> None:
    from smr_operator_ui.services.job_sequencer import SequencerState
    w = _running_window(qtbot)
    w.vehicle.plc_mode_changed.emit(2)
    w.vehicle.plc_mode_changed.emit(-1)                  # 진단 끊김은 차량 오류(701)가 따로 세운다
    assert w.sequencer.state is not SequencerState.PAUSED
    w.close()


def test_rcs_resume_is_refused_while_the_plc_is_manual(qtbot, monkeypatch) -> None:
    from smr_operator_ui.services import vehicle_client
    from smr_operator_ui.services.job_sequencer import SequencerState
    w = _running_window(qtbot)
    w._vehicle_mode = lambda: "vehicle"
    w.vehicle.plc_mode_changed.emit(0)
    monkeypatch.setattr(vehicle_client.VehicleClient, "plc_mode", property(lambda self: 0))
    w._toggle_pause()
    assert w.sequencer.state is SequencerState.PAUSED
    assert "재개 거절" in w.main_screen.activity_label.text() and "코봇" in w.main_screen.activity_label.text()
    monkeypatch.setattr(vehicle_client.VehicleClient, "plc_mode", property(lambda self: 2))
    w._toggle_pause()
    assert w.sequencer.state is not SequencerState.PAUSED, "자동으로 돌리면 잇는다"
    w.close()


# ---- 외부 정지(DM031 0, 2026-12-11 AGV 판) — 수동 모드 전환처럼 일시정지 · 재개 거절 ------------------------------
def test_external_stop_pauses_the_job_and_blocks_resume(qtbot, monkeypatch) -> None:
    """차량 「스톱」이면 노드가 차량을 세우고(작업 · 간 거리는 둔다) 출발 · 리프트를 거절한다 — 남은 거리는 RCS 가
    따로 RUNNING 을 보내야 잇는다. RCS 는 작업을 일시정지하고, 「스타트」 전에는 재개 · 새 일을 받지 않는다."""
    from smr_operator_ui.services.job_sequencer import SequencerState
    w = _running_window(qtbot)
    w._vehicle_mode = lambda: "vehicle"
    w.vehicle._set_auto_ready(1)
    w.vehicle._set_auto_ready(0)
    assert w.sequencer.state is SequencerState.PAUSED
    text = w.main_screen.activity_label.text()
    assert "「스톱」" in text and "일시정지했습니다" in text and "「스타트」" in text
    assert "스톱" in w._system_mode_blocker(), "ERUT 새 일 · RCS 검사 시작도 같은 까닭으로 막는다"
    w._toggle_pause()
    assert w.sequencer.state is SequencerState.PAUSED
    assert "재개 거절" in w.main_screen.activity_label.text() and "스톱" in w.main_screen.activity_label.text()
    w.vehicle._set_auto_ready(1)                          # 차량 「스타트」 — 스스로 잇지 않는다
    assert w.sequencer.state is SequencerState.PAUSED
    assert w._system_mode_blocker() == ""
    w._toggle_pause()
    assert w.sequencer.state is not SequencerState.PAUSED, "「재개」로 잇는다"
    w.close()


def test_unknown_auto_ready_does_not_block(qtbot) -> None:
    w = _running_window(qtbot)
    w._vehicle_mode = lambda: "vehicle"
    assert w.vehicle.auto_ready == -1 and w._system_mode_blocker() == ""
    w.close()


# ---- 모드별 거절(2026-12-09): 주행은 주행 수동(1) + 파킹, 로봇은 주행 수동에서 거절, 아웃트리거 · 리프트는 늘 연다 ----
@pytest.fixture
def plc(monkeypatch):
    from smr_operator_ui.services import vehicle_client

    def set_mode(mode: int) -> None:
        monkeypatch.setattr(vehicle_client.VehicleClient, "plc_mode", property(lambda self: mode))
    return set_mode


def _popups(w) -> list:
    got: list[tuple] = []
    w._popup_refusal = lambda title, text: got.append((title, text))
    return got


@pytest.mark.parametrize("mode, name", [(0, "코봇"), (2, "자동")])
def test_manual_drive_only_in_drive_manual_mode(window, plc, mode, name) -> None:
    plc(mode)
    popups = _popups(window)
    manual = window.screens["manual"]
    manual.set_available(True)
    sent: list[dict] = []
    manual.manual_requested.connect(sent.append)
    manual.jog_buttons["cmd_mv_fwd"].pressed.emit()
    manual.jog_buttons["cmd_mv_fwd"].released.emit()
    assert sent == [], "보내지 않는다(떼는 「명령 없음」도)"
    assert popups and "주행 수동" in popups[0][1] and f"「{name}」" in popups[0][1]


def test_manual_drive_needs_the_arm_parked(window, plc) -> None:
    plc(1)
    popups = _popups(window)
    manual = window.screens["manual"]
    manual.set_available(True)
    window._home_interlock_active = lambda: True          # 로봇이 있는 장비
    window._robot_at_home = True
    sent: list[dict] = []
    manual.manual_requested.connect(sent.append)
    manual.jog_buttons["cmd_mv_fwd"].pressed.emit()
    assert sent == [] and "받침대 위(파킹)" in popups[-1][1], "홈이어도 파킹이 아니면 주행하지 않는다"
    window._arm_on_rest = lambda: True
    manual.jog_buttons["cmd_mv_fwd"].pressed.emit()
    manual.jog_buttons["cmd_mv_fwd"].released.emit()
    assert sent[0] == {"cmd_mv_fwd": True} and sent[-1] == {}


def test_outriggers_and_lift_are_open_in_cobot_manual_and_auto(window, plc) -> None:
    """AGV 판 2026-12-14 — 아웃트리거 · 수동 리프트는 코봇 수동(0)에서만(자동 2 는 RCS 가 자동 명령으로 바꾼다).
    수동 리프트는 아웃트리거가 고정(DM025)된 뒤에만."""
    popups = _popups(window)
    plc(0)
    _status(window, state="STOP", hold="RELEASE")
    assert window._manual_blocker("outrigger_set") == ""
    assert window._manual_blocker("outrigger_release") == ""
    assert "아웃트리거를 고정한 뒤에" in window._manual_blocker("lift")
    _status(window, state="STOP", hold="SET")
    assert window._manual_blocker("lift") == ""
    plc(2)
    _status(window, state="HOLD", hold="SET")
    assert window._manual_blocker("outrigger_set") == ""
    assert window._manual_blocker("outrigger_release") == ""
    assert window._manual_blocker("lift") == ""
    assert popups == []


def test_drive_manual_refuses_outriggers_and_lift(window, plc) -> None:
    plc(1)
    _status(window, state="STOP", hold="SET")
    for kind in ("outrigger_set", "outrigger_release", "lift"):
        assert "「코봇 수동」 모드에서만" in window._manual_blocker(kind), kind
    assert "아웃트리거가 고정돼 있어 주행하지 않습니다" in window._manual_blocker("drive") or \
        "받침대 위(파킹)" in window._manual_blocker("drive")


def test_cobot_manual_release_needs_the_lift_at_zero(window, plc) -> None:
    """코봇 수동의 아웃트리거 고정(Set)은 늘 되고, 해제(Reset)는 리프트가 1 mm 이상 올라가 있으면 거절한다(2026-12-23)."""
    plc(0)
    _status(window, state="STOP", hold="SET", lift_h=0.3)
    assert window._manual_blocker("outrigger_set") == ""
    assert "리프트가 300 mm 에 있습니다" in window._manual_blocker("outrigger_release")
    _status(window, state="STOP", hold="SET", lift_h=0.001)
    assert "리프트가 1 mm 에 있습니다" in window._manual_blocker("outrigger_release")
    for height in (0.0005, -0.03):
        _status(window, state="STOP", hold="SET", lift_h=height)
        assert window._manual_blocker("outrigger_release") == ""
    _status(window, state="STOP", hold="SET", lift_h=0.0, lift_state="RUNNING")
    assert "리프트가 움직이는 중" in window._manual_blocker("outrigger_release")
    _status(window, state="STOP", hold="SET", lift_h=0.0, lift_state="FINISH")
    assert window._manual_blocker("outrigger_release") == ""


def test_auto_mode_outrigger_buttons_use_automatic_commands(window, plc) -> None:
    """자동 모드에서는 ManualCommand 가 거절된다 — 고정 = 거리 0 작업(HOLD), 해제 = 작업 끝(FINISH)."""
    plc(2)
    finishes: list[int] = []
    manual_calls: list[dict] = []
    window.vehicle.finish_job = lambda: finishes.append(1) or True
    window.vehicle.manual = lambda **fields: manual_calls.append(fields) or True
    _status(window, state="FINISH", hold="RELEASE")
    window.screens["manual"].set_available(True)
    window.screens["manual"].outrigger_set_button.click()
    assert window.jobs == [0.0] and manual_calls == []
    window.outrigger.cancel()
    _status(window, state="HOLD", hold="SET")
    window.screens["manual"].outrigger_release_button.click()
    assert finishes == [1] and manual_calls == []


def test_auto_mode_outrigger_release_waits_for_the_lift_down(window, plc) -> None:
    plc(2)
    window.lift.reset(800.0)
    assert "800 mm" in window._manual_blocker("outrigger_release")


def test_cobot_manual_sends_outriggers_as_manual_commands(window, plc) -> None:
    plc(0)
    manual_calls: list[dict] = []
    window.vehicle.manual = lambda **fields: manual_calls.append(fields) or True
    window.screens["manual"].set_available(True)
    window.screens["manual"].outrigger_set_button.click()
    assert manual_calls == [{"cmd_outrg_set": 2}] and window.jobs == []


def test_drive_manual_does_not_send_outriggers(window, plc) -> None:
    plc(1)
    popups = _popups(window)
    manual_calls: list[dict] = []
    window.vehicle.manual = lambda **fields: manual_calls.append(fields) or True
    window.screens["manual"].set_available(True)
    window.screens["manual"].outrigger_set_button.click()
    assert manual_calls == [] and popups and "「코봇 수동」 모드에서만" in popups[-1][1]


def test_drive_manual_mode_refuses_robot_motion_with_a_popup(window, plc) -> None:
    plc(1)
    window._vehicle_mode = lambda: "vehicle"
    popups = _popups(window)
    window._robot_busy = lambda: False
    window._request_home()
    window._request_rest()
    window._handle_cobot_command("play")
    assert "home" not in window.commands and "rest" not in window.commands and "play" not in window.commands
    assert [title for title, _ in popups] == ["로봇 홈 거절", "로봇 거치 거절", "로봇 동작 거절"]
    assert all("주행 수동" in text for _t, text in popups)
    window._handle_cobot_command("stop")
    window._handle_cobot_command("pause")
    assert window.commands[-2:] == ["stop", "pause"], "정지 · 일시정지는 늘 받는다"


@pytest.mark.parametrize("mode", [0, 2])
def test_cobot_and_auto_modes_allow_robot_motion(window, plc, mode) -> None:
    plc(mode)
    window._vehicle_mode = lambda: "vehicle"
    window._robot_busy = lambda: False
    window._arm_on_park_path = lambda: False
    _status(window, state="HOLD", hold="SET")     # 로봇은 아웃트리거가 고정돼야 움직인다(2026-12-14)
    window._request_home()
    assert window.commands == ["home"]


def test_drive_manual_mode_withholds_the_robot_ready_signal(window, plc) -> None:
    window.outrigger.backend._position = 1.0
    plc(1)
    _status(window, state="STOP", hold="SET")
    assert not window._vehicle_secured(), "주행 수동 — 로봇이 팔을 뻗지 않게 309 를 주지 않는다"
    plc(0)
    assert window._vehicle_secured()


def test_refusal_popup_is_not_modal(window) -> None:
    window._popup_refusal("수동 제어 거절", "까닭")
    box = window._refusal_box
    assert box.isVisible() and not box.isModal() and box.text() == "까닭"
    window._popup_refusal("로봇 홈 거절", "다른 까닭")
    assert window._refusal_box is box and box.windowTitle() == "로봇 홈 거절", "창 하나를 다시 쓴다"
    assert "다른 까닭" in window.main_screen.activity_label.text()
    box.close()
