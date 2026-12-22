"""로봇 태스크 관문 — 아웃트리거 고정 → 로봇 정상 모드 확인 → 보낸다(2026-12-14 현장).

PLC 는 자동 · 코봇 모드에서 아웃트리거가 고정돼야 로봇 세이프가드(CI0 · CI1)에 전원을 넣고 재설정(CI4 · CI5)한다 —
그 전에는 로봇이 자동 모드 세이프가드 정지(안전 모드 12)라 태스크를 틀면 거절돼 에러가 났다.
  · 파킹 · 홈: 코봇 수동(0)에서 아웃트리거가 올라가 있으면 알리고 보내지 않는다. 자동(2)이면 RCS 가 먼저 고정한다.
  · 그다음 로봇이 정상(안전 모드 1 · 2)이 되기를 기다렸다 보낸다(PLC 재설정 · 로봇 리셋 중에는 보내지 않는다).
  · 스캔 · 마킹 출발(play)도 정상이 된 뒤 — 쏘는 순간에도 다시 본다.
  · 코봇 수동에서 파킹이 끝나면 아웃트리거를 해제하고 주행 수동으로 바꾸라고 알린다.
"""

import pytest

from smr_operator_ui.app import OperatorWindow
from smr_operator_ui.services import vehicle_client


@pytest.fixture
def window(qtbot):
    w = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(w)
    qtbot.waitUntil(lambda: not w._initial_scopes, timeout=5000)
    w.jobs = []
    w.vehicle.set_job = lambda job_id, dist, speed, standoff=0.0, radius=0.0: w.jobs.append(dist) or True
    w.commands = []
    w.ros_status.call_command = lambda name, *args, **kwargs: w.commands.append(name) or True
    w.ros_status.send_value = lambda name, value: True
    w.said = []
    w.main_screen.activity_shown.connect(w.said.append)
    yield w
    w.close()


def _vehicle(w, monkeypatch, mode: int, **values) -> None:
    for motion in (w.amr, w.lift, w.outrigger):
        motion.select("vehicle")
    monkeypatch.setattr(vehicle_client.VehicleClient, "plc_mode", property(lambda self: mode))
    base = {"state": "STOP", "hold": "RELEASE", "error_code": 0, "lift_h": 0.0}
    base.update(values)
    w.vehicle._online = True
    w.vehicle._last = base


def _at_home(w) -> None:
    w._on_robot_task_state(3)
    w._on_robot_at_home(True)


def _safety(w, mode: int) -> None:
    w.ros_status.safety_mode_changed.emit(mode)
    w.ros_status.safety_stop_changed.emit(mode not in (1, 2))


# ---- 파킹 ------------------------------------------------------------------------------------------
def test_cobot_manual_park_with_outriggers_up_is_refused(window, monkeypatch) -> None:
    _vehicle(window, monkeypatch, 0, hold="RELEASE")
    _at_home(window)
    window._request_rest()
    assert "rest" not in window.commands and window.jobs == []
    title, text = window._last_popup
    assert title == "로봇 거치 거절"
    assert "파킹은(는) 아웃트리거가 고정됐을 때만 합니다" in text and "「전체 내리기 (고정)」" in text
    assert not window._rest_sent


def test_cobot_manual_park_waits_for_the_plc_reset_then_tells_to_release(window, monkeypatch) -> None:
    _vehicle(window, monkeypatch, 0, hold="SET")
    _at_home(window)
    _safety(window, 12)                      # 아웃트리거는 내렸다 — PLC 재설정 전
    window._request_rest()
    assert "rest" not in window.commands, "재설정 전에 보내면 태스크가 거절된다"
    assert any("파킹 대기" in text for text in window.said), window.said
    _safety(window, 1)                       # PLC 재설정 — 정상
    assert window.commands.count("rest") == 1 and window._rest_sent
    window._on_arm_park(2)                   # 받침대 위
    assert any("아웃트리거를 해제(올리기)" in text and "「주행 수동」으로" in text for text in window.said)


def test_auto_mode_park_fixes_the_vehicle_then_waits_for_normal(window, monkeypatch) -> None:
    _vehicle(window, monkeypatch, 2, state="FINISH", hold="RELEASE")
    _at_home(window)
    _safety(window, 12)
    window._request_rest()
    assert window.jobs == [0.0] and "rest" not in window.commands, "먼저 거리 0 작업으로 고정한다"
    window.vehicle._last = {"state": "HOLD", "hold": "SET", "error_code": 0, "lift_h": 0.0}
    window.outrigger.backend._finish(True)    # 고정됐다 — 로봇은 아직 세이프가드(PLC 재설정 전)
    assert "rest" not in window.commands
    _safety(window, 1)
    assert window.commands.count("rest") == 1


def test_park_wait_gives_up_with_the_reason(window, monkeypatch, qtbot) -> None:
    _vehicle(window, monkeypatch, 0, hold="SET")
    _at_home(window)
    window.ROBOT_NORMAL_WAIT_MS = 50
    _safety(window, 12)
    window._request_rest()
    qtbot.waitUntil(lambda: getattr(window, "_last_popup", ("",))[0] == "로봇 거치 거절", timeout=3000)
    assert "정상 모드가 되지 않아 보내지 않았습니다" in window._last_popup[1]
    _safety(window, 1)
    assert "rest" not in window.commands, "포기한 파킹은 나중에 저절로 나가지 않는다"


def test_stop_drops_the_waiting_park(window, monkeypatch) -> None:
    _vehicle(window, monkeypatch, 0, hold="SET")
    _at_home(window)
    _safety(window, 12)
    window._request_rest()
    window._stop_inspection()
    _safety(window, 1)
    assert "rest" not in window.commands


# ---- 홈 · 출발 --------------------------------------------------------------------------------------
def test_home_waits_for_the_robot_reset(window) -> None:
    window._on_robot_task_state(3)
    window._on_robot_at_home(False)
    _safety(window, 12)
    window._request_home()
    assert "home" not in window.commands
    _safety(window, 1)
    assert window.commands.count("home") == 1


def test_home_waits_while_the_robot_is_being_reset(window) -> None:
    window._on_robot_task_state(3)
    window._on_robot_at_home(False)
    window.robot_recovery._active = True     # 알람 해제 · 전원 ON · 브레이크 해제 중
    window._request_home()
    assert "home" not in window.commands
    window.robot_recovery._active = False
    window._on_robot_recovery_finished(True, "")
    assert window.commands.count("home") == 1


def test_home_and_play_wait_while_the_brakes_are_locked_after_a_collision(window, qtbot) -> None:
    """충돌 정지를 풀면 안전 모드는 정상이지만 브레이크가 잠겨 IDLE(5) — 홈 · 출발은 브레이크가 풀려
    RUNNING(7)이 된 뒤에 보낸다(2026-12-17)."""
    window._on_robot_task_state(3)
    window._on_robot_at_home(False)
    _safety(window, 1)
    window.ros_status.robot_mode_changed.emit(5, "IDLE")
    assert "브레이크가 잠겨" in window._robot_not_normal_reason()
    window._request_home()
    window._schedule_play("start_scan_task")             # 정상이 아니라 바로 미룬다
    assert "home" not in window.commands and "start_scan_task" not in window.commands
    window.ros_status.robot_mode_changed.emit(7, "RUNNING")
    assert window.commands.count("home") == 1
    qtbot.waitUntil(lambda: "start_scan_task" in window.commands, timeout=5000)


def test_play_waits_for_normal_even_if_the_stop_comes_late(window, qtbot) -> None:
    window.mark_runner._points, window.mark_runner._index = [{"id": "1", "x": 0, "y": 0}], 0      # 마킹 중
    window._schedule_play("start_mark_task")
    _safety(window, 12)                      # play 를 쏘기 전에 세이프가드가 걸렸다
    qtbot.wait(window._play_timer.interval() + 200)
    assert "start_mark_task" not in window.commands
    _safety(window, 1)
    qtbot.waitUntil(lambda: "start_mark_task" in window.commands, timeout=5000)


def test_deferred_play_keeps_its_command(window, qtbot) -> None:
    window.mark_runner._points, window.mark_runner._index = [{"id": "1", "x": 0, "y": 0}], 0      # 마킹 중
    _safety(window, 12)
    window._play_command = "start_scan_task"
    window._schedule_play("start_mark_task")
    _safety(window, 1)
    qtbot.waitUntil(lambda: bool(window.commands), timeout=5000)
    assert window.commands == ["start_mark_task"]


def test_a_home_waiting_from_before_a_new_job_is_dropped(window, monkeypatch) -> None:
    """ERUT 정지 뒤 홈이 세이프가드로 기다리는 사이 다음 작업이 시작됐다 — 정상이 돼도 홈을 보내지 않는다."""
    window._on_robot_task_state(3)
    window._on_robot_at_home(False)
    _safety(window, 12)
    window._send_home()
    monkeypatch.setattr(window, "_job_running", lambda: True)
    _safety(window, 1)
    assert "home" not in window.commands
    assert any("새 작업이 시작됐습니다" in text for text in window.said), window.said


def test_no_fixing_job_is_slipped_in_while_the_vehicle_drives(window, monkeypatch) -> None:
    _vehicle(window, monkeypatch, 2, state="RUNNING", hold="RELEASE")
    window._on_robot_task_state(3)
    window._on_robot_at_home(False)
    window._send_home()
    assert window.jobs == [], "주행 중인 차량에 거리 0 작업을 보내지 않는다"


def test_brakes_count_as_locked_only_when_both_robot_modes_say_so(window, qtbot) -> None:
    """레지스터 66 만 IDLE 이고 30001 은 RUNNING — 잠김으로 보지 않고 보낸다. 두 값은 알림에 남긴다(2026-12-18)."""
    window._on_robot_task_state(3)
    window._on_robot_at_home(False)
    _safety(window, 1)
    window.ros_status.primary_robot_mode_changed.emit(7)
    window.ros_status.robot_mode_changed.emit(5, "IDLE")
    assert window._robot_not_normal_reason() == ""
    qtbot.waitUntil(lambda: any("두 곳에서 다릅니다" in s for s in window.said), timeout=3000)
    assert any("레지스터 66 IDLE(5) · 30001 RUNNING(7)" in s for s in window.said)
    window.ros_status.primary_robot_mode_changed.emit(5)
    assert "브레이크가 잠겨" in window._robot_not_normal_reason()
    assert "30001 IDLE(5)" in window._robot_not_normal_reason()
    assert any("다시 같습니다" in s for s in window.said)


def test_a_drop_from_running_to_idle_is_logged_with_both_modes(window) -> None:
    window.ros_status.robot_mode_changed.emit(7, "RUNNING")
    window.ros_status.primary_robot_mode_changed.emit(7)
    window.ros_status.robot_mode_changed.emit(5, "IDLE")
    window.ros_status.primary_robot_mode_changed.emit(5)
    assert any("브레이크 잠김으로 바뀌었습니다" in s and "30001 IDLE(5)" in s for s in window.said)


def test_physical_buttons_on_di14_and_di15_press_stop_and_alarm_reset(window) -> None:
    """PLC 물리 버튼 — 로봇 DI14 정지 · DI15 알람 리셋. 눌리는 순간(꺼짐 → 켜짐)만, 처음 값은 눌림이 아니다(2026-12-21)."""
    stops, resets = [], []
    window.main_screen.stop_requested.connect(lambda: stops.append(1))
    window.main_screen.alarm_reset_requested.connect(lambda: resets.append(1))
    window.ros_status.digital_in_changed.emit(1 << 14)          # 처음 받은 값 — 이미 켜져 있었다
    assert stops == [] and resets == []
    window.ros_status.digital_in_changed.emit(0)
    window.ros_status.digital_in_changed.emit(1 << 14)
    assert stops == [1] and resets == []
    window.ros_status.digital_in_changed.emit((1 << 14) | (1 << 15))   # 정지는 계속 눌림 — 리셋만 새로
    assert stops == [1] and resets == [1]
    assert any("DI15" in s for s in window.said)
    assert window.screens["io"].value_items["DI15"].text() == "ON"


def test_the_first_physical_press_after_a_reconnect_counts(window) -> None:
    """로봇이 끊겼다 붙은 뒤 첫 누름도 듣는다. 눌린 채 다시 붙은 버튼은 누름이 아니다(2026-12-22)."""
    from types import SimpleNamespace as Msg
    stops = []
    window.main_screen.stop_requested.connect(lambda: stops.append(1))
    link, bits = window.ros_status._on_connected, window.ros_status._on_digital_in
    link(Msg(data=True))
    bits(Msg(data=0))
    link(Msg(data=False))
    link(Msg(data=True))
    bits(Msg(data=0))                    # 끊기기 전과 같은 값
    bits(Msg(data=1 << 14))
    assert stops == [1]
    link(Msg(data=False))
    link(Msg(data=True))
    bits(Msg(data=1 << 14))              # 누르고 있는 채 다시 붙었다
    assert stops == [1]


def test_a_physical_press_stays_in_the_notice(window) -> None:
    """정지 · 알람 리셋이 알림을 새로 써도 물리 버튼이 눌렸다는 말은 남는다(2026-12-22)."""
    notice = window.main_screen.activity_label
    window.ros_status.digital_in_changed.emit(0)
    window.ros_status.digital_in_changed.emit(1 << 15)
    assert "알람 리셋" in notice.text() and "DI15" in notice.text()
    window.ros_status.digital_in_changed.emit(1 << 14)
    assert "정지" in notice.text() and "DI14" in notice.text()


def test_errors_that_only_reset_clears_are_sent_as_reset_required(window) -> None:
    """if-0.20 Q-88 — [장애 해제]로만 풀리는 번호는 recovery reset_required(2026-12-21). E9204 만 스스로 풀려 manual."""
    values = [0] * (window._PROBE_ERROR_INDEX + 1)
    values[window._PROBE_ERROR_INDEX] = 1
    window._handle_probe_error(values)                        # E3001 센터 프로브 접촉 실패
    window._on_vehicle_problem("차량이 멈췄습니다")             # E2001
    errors = window.erut_session._errors
    assert errors["E3001"]["recovery"] == "reset_required"
    assert errors["E2001"]["recovery"] == "reset_required"
