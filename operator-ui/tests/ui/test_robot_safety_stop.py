"""로봇 세이프가드 정지 — PLC 가 차량 이동 중(아웃트리거 해제)에 걸고, 고정되면 재설정으로 푼다 (2026-11-17 · 12-14).

차량 이동 인터락은 비상정지가 아니다. RCS 는 화면(상단 Cobot 램프 · 알림)에만 보이고 ERUT 에는 보내지 않는다
(원인별 처리는 test_robot_safeguard_causes).
"""

from smr_operator_ui.app import OperatorWindow


def _window(qtbot):
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.ros_status.call_command = lambda name: True
    window.ros_status.send_value = lambda *a: True
    raised: list[dict] = []
    window.erut_session.raise_error = lambda fields: raised.append(fields)
    return window, raised


def test_safety_stop_is_shown_on_the_cobot_lamp_only(qtbot) -> None:
    window, raised = _window(qtbot)
    window.ros_status.connected_changed.emit(True)
    badge = window.top_bar.badges["Cobot"]
    window.ros_status.safety_stop_changed.emit(True)
    assert "안전정지" in badge.state_label.text()
    assert "세이프가드 정지" in window.main_screen.activity_label.text()
    window.ros_status.safety_stop_changed.emit(False)
    assert "연결됨" in badge.state_label.text()
    assert raised == [], "안전정지는 ERUT 로 내보내지 않는다"
    window.close()


def test_robot_alarms_during_the_safety_stop_are_not_sent_out(qtbot) -> None:
    window, raised = _window(qtbot)
    window.ros_status.safety_stop_changed.emit(True)
    window._handle_robot_alarm("[ALARM] safeguard stop")
    assert raised == []
    # 한참 뒤(안전정지도 풀리고 차량도 선 뒤)의 알람은 예전처럼 ERUT 경고로 간다.
    window.ros_status.safety_stop_changed.emit(False)
    window._safety_stop_changed_at -= 10.0
    window._handle_robot_alarm("[ALARM] something else")
    assert raised and raised[-1]["code"] == "E9201"
    window.close()


def test_robot_start_waits_for_the_safety_reset(qtbot) -> None:
    window, _raised = _window(qtbot)
    played: list[int] = []
    window.ros_status.safety_stop_changed.emit(True)
    window._schedule_play()
    assert not getattr(window, "_play_timer", None) or not window._play_timer.isActive()
    assert window._play_after_safety
    window.ros_status.call_command = lambda name: played.append(1) or True
    window.ros_status.safety_stop_changed.emit(False)       # 안전재설정
    assert window._play_timer.isActive()
    window._cancel_play()
    window.close()


def test_stop_drops_a_start_waiting_for_the_reset(qtbot) -> None:
    window, _raised = _window(qtbot)
    window.ros_status.safety_stop_changed.emit(True)
    window._schedule_play()
    window._cancel_play()
    window.ros_status.safety_stop_changed.emit(False)
    assert not getattr(window, "_play_timer", None) or not window._play_timer.isActive()
    window.close()


# ---- Config IO: CI0 · CI1 세이프가드 정지(B접점 — 켜짐 정상), CI4 · CI5 재설정 (2026-12-14) ------------
def test_config_inputs_drive_the_safety_display(qtbot) -> None:
    window, raised = _window(qtbot)
    window.ros_status.connected_changed.emit(True)
    badge = window.top_bar.badges["Cobot"]
    io = window.screens["io"]
    emit = window.ros_status.config_digital_in_changed.emit

    emit(0b000011)                                   # CI0 · CI1 켜짐 — 정상(PLC 가 전원을 넣었다)
    assert not getattr(window, "_robot_safety_stop", False) and "연결됨" in badge.state_label.text()
    emit(0b000001)                                   # CI1 꺼짐 — 세이프가드 정지
    assert "안전정지" in badge.state_label.text() and io.value_items["CI1"].text() == "OFF"
    assert io.value_items["SAFETY"].text().startswith("안전정지")
    emit(0b000011)                                   # 신호는 돌아왔다 — 재설정 전이라 아직 정지
    assert "재설정 대기" in badge.state_label.text()
    assert window._robot_safety_stop
    emit(0b010011)                                   # CI4 — 재설정
    assert "연결됨" in badge.state_label.text() and not window._robot_safety_stop
    assert io.value_items["SAFETY"].text() == "정상"
    assert raised == [], "차량 이동 인터락은 밖으로 내보내지 않는다"
    window.close()


def test_reset_input_while_the_stop_is_still_on_does_not_clear(qtbot) -> None:
    window, _raised = _window(qtbot)
    emit = window.ros_status.config_digital_in_changed.emit
    emit(0b000010)                                   # CI0 꺼짐 — 정지
    emit(0b100010)                                   # CI5 가 들어와도 CI0 이 꺼져 있으면 그대로 정지
    assert window._robot_safety_stop
    emit(0b100011)                                   # 신호가 켜지고 재설정 입력이 있다 → 풀림
    assert not window._robot_safety_stop
    window.close()


def test_old_reset_inputs_ci2_ci3_no_longer_reset(qtbot) -> None:
    window, _raised = _window(qtbot)
    emit = window.ros_status.config_digital_in_changed.emit
    emit(0b000000)
    emit(0b001111)                                   # CI2 · CI3 은 재설정이 아니다(배선은 CI4 · CI5)
    assert window._robot_safety_stop
    window.close()


def test_robot_state_rules_over_unwired_inputs(qtbot) -> None:
    """B접점이라 배선 없는 시험대는 입력이 늘 「정지」다 — 로봇 상태(safety_mode)가 정상이면 서 있지 않다."""
    window, _raised = _window(qtbot)
    window.ros_status.config_digital_in_changed.emit(0)
    assert window._robot_safety_stop, "로봇 상태를 받기 전에는 입력으로 본다"
    window.ros_status.safety_stop_changed.emit(False)
    assert not window._robot_safety_stop
    window._schedule_play()
    assert window._play_timer.isActive(), "서 있지 않은 로봇의 출발을 막지 않는다"
    window._cancel_play()
    window.close()
