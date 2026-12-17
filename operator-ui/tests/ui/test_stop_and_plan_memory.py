"""정지 · 초기화 뒤 TPAC 스캔 좌표 0 · ERUT 작업 계획 유지 (2026-11-12)."""

import copy

import pytest

from smr_operator_ui.app import OperatorWindow
from smr_operator_ui.services.tpac_bridge.robot_map import RobotData

# speed_mm_s = 스캔 속도(탐촉자 중심, 시험 창은 노그리퍼라 40 mm/s = 40 %), speed_pct = 전체 속도 막대.
SCAN = {"pitch_left": 25, "pitch_right": 35, "speed_mm_s": 40, "speed_pct": 100, "overlap": 10}
JOB = {"job_id": "jb-mem", "surface": "outer", "geometry": {"shape": "cylinder", "diameter": 1300, "height": 800},
       "area": {"start": {"x": 0, "y": 0}, "end": {"x": 300, "y": 200}}, "scan": SCAN}


def _window(qtbot, monkeypatch):
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    sent: list = []
    monkeypatch.setattr(window.ros_status, "send_value",
                        lambda name, value: sent.append((name, int(value))) or True)
    monkeypatch.setattr(window.ros_status, "writable", lambda name: True)
    monkeypatch.setattr(window.ros_status, "send_pose", lambda *a: True)
    monkeypatch.setattr(window.ros_status, "call_command", lambda *a: True)
    window.erut.publish_event = lambda *a, **k: True
    window.erut.publish_res = lambda *a, **k: True
    window.erut_session._calibrated = True
    # 설정은 비동기로 읽힌다 — 다 읽은 뒤 홀더를 노그리퍼로 둔다(100 mm/s = 100 %, 스캔 속도 환산이 순서를 안 타게).
    qtbot.waitUntil(lambda: not window._initial_scopes, timeout=5000)
    window._work_area_extra = {**window._work_area_extra, "eoat_type": 0.0}
    window._robot_link_up = True
    window.main_screen.orbit_view.set_target_dimensions(1.3, 0.8)
    return window, sent


def _scanning_data(state=6):
    data = RobotData()
    data.tcp_scan = [1200, 3500, 400, 0, 0, 0]
    data.arc_pos = 350.0
    data.arc_total = 1050.0
    data.scan_state = state
    return data


# ---- TPAC 스캔 좌표 --------------------------------------------------------------
def test_hold_zeroes_scan_values_until_the_robot_starts_again(qtbot) -> None:
    from smr_operator_ui.screens.tpac_bridge_screen import TpacBridgeScreen
    screen = TpacBridgeScreen()
    qtbot.addWidget(screen)
    frozen = _scanning_data()
    screen._on_data(frozen)
    screen.hold_scan_zero("ERUT 정지")

    masked = screen._masked(copy.copy(frozen))
    assert masked.tcp_scan == [0] * 6 and masked.arc_pos == 0 and masked.arc_total == 0
    assert frozen.tcp_scan[1] == 3500, "원본은 건드리지 않는다"
    assert masked.tcp_raw == frozen.tcp_raw, "스캔 좌표만 비운다"

    # 다음 작업 — dus6_init 이 290 = 0 을 쓰면 놓는다.
    restarted = _scanning_data(state=0)
    assert screen._masked(restarted) is restarted and not screen.scan_zero_held


def test_erut_abort_and_reset_hold_the_tpac_values(qtbot, monkeypatch) -> None:
    window, _sent = _window(qtbot, monkeypatch)
    tpac = window.screens["tpac_bridge"]
    window.erut_session.handle_request("abort", {"req_id": "a-1"})
    assert tpac.scan_zero_held
    tpac.release_scan_zero()
    window.erut_session.handle_request("reset", {"req_id": "r-1"})
    assert tpac.scan_zero_held
    window.close()


def test_normal_completion_keeps_the_last_values(qtbot, monkeypatch) -> None:
    """정상 완료 뒤에는 마지막 값을 일부러 남긴다(TPAC 기록에 0 이 섞이지 않게)."""
    window, _sent = _window(qtbot, monkeypatch)
    window._finish_job()
    assert not window.screens["tpac_bridge"].scan_zero_held
    window.close()


# ---- ERUT 작업 계획 유지 ------------------------------------------------------------
def test_local_start_keeps_the_last_erut_plan(qtbot, monkeypatch) -> None:
    window, sent = _window(qtbot, monkeypatch)
    window.erut_session.handle_request("prepare", {"req_id": "p-mem", **JOB})
    # 구역 값이 작업 영역으로 들어온다(시퀀서가 첫 구간에서 보내는 것과 같다).
    window._send_work_area(300.0, 200.0, 30.0, 10.0, pitch_left=25.0, pitch_right=35.0)
    window.erut_session._forget_work()          # ERUT 작업이 끝났다
    sent.clear()

    started = []
    monkeypatch.setattr(window, "_begin_grid_job",
                        lambda grid, scan_h, source="RCS", job_id="", **_k: started.append(grid))
    window._start_inspection()

    grid = started[-1]
    assert (grid.cell_width, grid.cell_height, grid.pitch_y) == (300.0, 200.0, 10.0)
    assert (grid.pitch_left, grid.pitch_right) == (25.0, 35.0), "ERUT 줄 상승이 사라졌다"
    assert window._scan_ratio_now() == (40, "ERUT 마지막")
    assert window.main_screen.orbit_view.target_dimensions() == (1.3, 0.8)
    window.close()


def test_user_input_replaces_the_erut_values(qtbot, monkeypatch) -> None:
    window, _sent = _window(qtbot, monkeypatch)
    window.erut_session.speed_requested.emit(40)
    window._send_work_area(300.0, 200.0, 30.0, 10.0, pitch_left=25.0, pitch_right=35.0)

    window.main_screen.speed_changed.emit(70)                       # 사람이 속도를 바꿨다
    window.main_screen.work_area_changed.emit(300.0, 200.0, 30.0, 10.0, 0.0, 0.0)   # 자동으로

    assert window._scan_ratio_now() == (70, "속도 바")
    assert window._side_pitch is None
    window.close()


def test_plan_survives_a_restart(qtbot, monkeypatch) -> None:
    window, _sent = _window(qtbot, monkeypatch)
    window._apply_stored_settings("scan_speed", {"ratio": 35, "source": "ERUT"})
    window._apply_stored_settings("work_area", {
        "width_mm": 300, "height_mm": 200, "scan_h_mm": 30, "overlap_mm": 10,
        "eoat_w_mm": 0, "eoat_h_mm": 0, "eoat_type": 0,
        "pitch_left_mm": 25.0, "pitch_right_mm": 35.0})
    assert window._scan_ratio_now() == (35, "ERUT 마지막")
    assert window._side_pitch == (25.0, 35.0)
    window.close()


# ---- 로봇 알람 복구 (2026-12-01) ---------------------------------------------------------
def test_erut_reset_unlocks_a_protective_stop_and_folds_after_running(qtbot, monkeypatch) -> None:
    """ERUT reset — 로봇 알람 창을 닫고 보호정지를 풀고(팔 켜짐 → unlockProtectiveStop), RUNNING · 정상이
    된 뒤에 펴진 팔을 홈으로 거둔다(풀리는 동안 홈을 보내면 거절된다)."""
    window, _sent = _window(qtbot, monkeypatch)
    calls: list[str] = []
    monkeypatch.setattr(window.ros_status, "call_command", lambda name: calls.append(name) or True)
    r = window.robot_recovery
    r.on_connected(True)
    r.on_control_method(2)
    r.on_operation_mode(0)
    r.on_mode(7)
    r.on_safety_mode(3)
    window.erut_session.home_state = lambda: "deployed"
    window.erut_session.raise_error({"code": "E9206", "level": "warning", "detail": "시험 장애"})
    window.erut_session.handle_request("reset", {"req_id": "r-rec"})
    assert calls[:2] == ["close_safety_dialog", "unlock_protective_stop"] and "safety_reset" not in calls
    assert "home" not in calls, "보호정지가 풀리기 전에는 팔을 거두지 않는다"
    r.on_safety_mode(1)
    assert "home" not in calls, "정상이 SETTLE_S 동안 이어진 뒤에 거둔다"
    r.SETTLE_S = 0.0
    r._step()
    assert not r.active and "home" in calls
    window.close()


@pytest.mark.parametrize("via", ["erut", "button"])
def test_collision_stop_reset_stops_the_job_and_tells_erut(qtbot, monkeypatch, via) -> None:
    """충돌 정지(보호정지 → 브레이크 잠김 IDLE) 뒤 리셋 — 로봇은 RUNNING 까지 되살리지만 사람이 끼었을 수 있어
    작업은 정지하고 ERUT 에 실패(E9204)로 알린다. 리셋이 끝나도 홈 · 출발을 보내지 않는다(2026-12-17)."""
    window, _sent = _window(qtbot, monkeypatch)
    calls: list[str] = []
    events: list = []
    monkeypatch.setattr(window.ros_status, "call_command", lambda name, *a, **k: calls.append(name) or True)
    window.erut.publish_event = lambda *a, **k: events.append((a, k)) or True
    r = window.robot_recovery
    for setter, value in ((r.on_connected, True), (r.on_control_method, 2), (r.on_operation_mode, 0),
                          (r.on_mode, 5), (r.on_safety_mode, 1)):
        setter(value)
    window.ros_status.robot_mode_changed.emit(5, "IDLE")
    window.erut_session._start_req_id = "s-col"
    window.erut_session._job_id = "jb-col"
    window.erut_session.home_state = lambda: "deployed"
    window._play_after_safety = True                      # 재개 출발이 정상 모드를 기다리던 중
    if via == "erut":
        window.erut_session.raise_error({"code": "E9202", "level": "stop", "detail": "충돌로 태스크 멈춤"})
        window.erut_session.handle_request("reset", {"req_id": "r-col"})
    else:
        window._reset_alarms()
    assert "brake_release" in calls and r.brake_lock_seen
    done = [(a, k) for a, k in events if a[:3] == ("complete", "s-col", "start")]
    assert len(done) == 1 and done[0][0][3] >= 500, events
    # 장애(stop)로 이미 실패를 알렸으면 그 번호, 아니면 리셋 때 충돌 정지(E9204)로 알린다.
    assert done[0][0][4]["code"] == ("E9202" if via == "erut" else "E9204"), events
    assert not window.erut_session._start_req_id
    r.on_mode(7)
    window.ros_status.robot_mode_changed.emit(7, "RUNNING")
    r.SETTLE_S = 0.0
    r._step()
    assert not r.active
    assert "home" not in calls and not any(c.startswith("start_") for c in calls), calls
    assert not window._play_after_safety and not window._normal_waiters
    assert "충돌 정지였으므로" in window.main_screen.activity_label.text()
    window.close()


def test_alarm_reset_button_runs_the_power_fault_recovery(qtbot, monkeypatch) -> None:
    window, _sent = _window(qtbot, monkeypatch)
    calls: list[str] = []
    monkeypatch.setattr(window.ros_status, "call_command", lambda name: calls.append(name) or True)
    r = window.robot_recovery
    for setter, value in ((r.on_connected, True), (r.on_control_method, 2), (r.on_operation_mode, 0),
                          (r.on_mode, 3), (r.on_safety_mode, 9)):
        setter(value)
    window._reset_alarms()
    assert calls[:2] == ["close_safety_dialog", "safety_reset"]
    window.close()


def test_reset_during_the_plc_safeguard_stop_is_not_a_failure(qtbot, monkeypatch) -> None:
    """자동 모드 세이프가드 정지(12) — PLC 가 걸고 PLC 가 재설정한다(2026-12-14). 리셋은 알람 창만 닫고 넘긴다
    (보호정지 해제 · safety -r 을 보내지 않는다 — safety -r 은 켜져 있던 팔까지 끈다). 예전에는 unlockProtectiveStop 을
    180 초 보내다 「로봇 리셋 실패」(E9206)를 냈다. ERUT 리셋의 팔 거두기는 로봇이 정상이 된 뒤에 보낸다."""
    window, _sent = _window(qtbot, monkeypatch)
    calls: list[str] = []
    alarms: list[str] = []
    said: list[str] = []
    monkeypatch.setattr(window.ros_status, "call_command", lambda name: calls.append(name) or True)
    monkeypatch.setattr(window, "_add_alarm", lambda code, text: alarms.append(code))
    window.main_screen.activity_shown.connect(said.append)
    r = window.robot_recovery
    for setter, value in ((r.on_connected, True), (r.on_control_method, 2), (r.on_operation_mode, 0),
                          (r.on_mode, 7)):
        setter(value)
    window.ros_status.safety_mode_changed.emit(12)
    window.ros_status.safety_stop_changed.emit(True)
    window.erut_session.home_state = lambda: "deployed"
    window.erut_session.raise_error({"code": "E9201", "level": "warning", "detail": "시험 장애"})
    window.erut_session.handle_request("reset", {"req_id": "r-sg"})
    assert calls == ["close_safety_dialog"], "풀 명령도 팔 거두기도 아직 보내지 않는다"
    assert not r.active and "E9206" not in alarms
    assert any("차량 안전 정지(세이프가드) 중이라 알람 창만 닫았습니다" in text for text in said), said
    assert any("로봇 홈 대기" in text for text in said), said
    window.ros_status.safety_mode_changed.emit(1)            # PLC 가 재설정했다 — 정상 확인 뒤 홈
    window.ros_status.safety_stop_changed.emit(False)
    assert calls.count("home") == 1
    window.close()


@pytest.mark.parametrize("safety", [5, 12])
def test_input_safeguard_never_gets_a_safety_reset(qtbot, monkeypatch, safety) -> None:
    """팔 전원이 꺼진 것처럼 보여도(POWER_OFF) 입력으로 건 세이프가드에는 safety -r 을 보내지 않는다."""
    window, _sent = _window(qtbot, monkeypatch)
    calls: list[str] = []
    monkeypatch.setattr(window.ros_status, "call_command", lambda name: calls.append(name) or True)
    r = window.robot_recovery
    for setter, value in ((r.on_connected, True), (r.on_control_method, 2), (r.on_operation_mode, 0),
                          (r.on_mode, 3), (r.on_safety_mode, safety)):
        setter(value)
    window._reset_alarms()
    assert "safety_reset" not in calls and "unlock_protective_stop" not in calls
    assert not r.active
    window.close()


def test_a_stopped_drive_preparation_does_not_drive_later(qtbot, tmp_path) -> None:
    """주행 준비(리프트 0 mm 등) 중에 정지하면, 다음 작업의 준비가 이어질 때 옛 주행이 같이 나가지 않는다
    (2026-12-17 — 옛 목표 · 새 목표 두 번 보냈다)."""
    from smr_operator_ui.app import OperatorWindow
    from smr_operator_ui.services.access_control import AccessStore
    window = OperatorWindow(start_ros=False, start_erut=False, access_store=AccessStore(tmp_path / "a.json"))
    qtbot.addWidget(window)
    window._rest_before_drive = lambda then: then()
    calls: list[str] = []
    window.lift.reset(500.0)
    window._prepare_to_drive(lambda: calls.append("old"), guard=lambda: "go")
    window._stop_job_locally()
    window._prepare_to_drive(lambda: calls.append("new"), guard=lambda: "go")
    qtbot.waitUntil(lambda: bool(calls), timeout=15000)
    qtbot.wait(200)
    assert calls == ["new"]
    window.close()
