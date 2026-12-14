"""로봇 세이프가드 정지의 원인을 가린다(2026-12-14).

PLC 는 아웃트리거가 고정(자동 · 코봇 모드)되면 로봇 「자동 모드 세이프가드 정지」(CI0 · CI1, B접점)에 전원을 넣고
재설정(CI4 · CI5)을 준다 — 차량이 움직이는 동안(아웃트리거 해제)과 비상정지 때는 끊긴다.
  · 비상정지 → 알림 「비상정지로 걸렸습니다」, ERUT 에는 E1002 만(이미 _update_estop 이 낸다).
  · 차량 이동(아웃트리거 해제) → 알림 「차량 이동 인터락」, ERUT 에는 보내지 않는다(사용자 결정).
  · 아웃트리거 고정 · 비상정지 아님인데 걸림 → 알림, 잠시 뒤에도 그대로면 ERUT E9204(stop), 풀리면 지운다.
"""

import pytest

from smr_operator_ui.app import OperatorWindow


@pytest.fixture
def window(qtbot):
    w = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(w)
    qtbot.waitUntil(lambda: not w._initial_scopes, timeout=5000)
    for motion in (w.amr, w.lift, w.outrigger):
        motion.select("vehicle")
    w.ros_status.call_command = lambda *a, **k: True
    w.ros_status.send_value = lambda *a: True
    w.raised, w.cleared = [], []
    w.erut_session.raise_error = lambda fields: w.raised.append(fields)
    w.erut_session.clear_error = lambda code: w.cleared.append(code) or True
    w.erut_session.error_codes = lambda: [f["code"] for f in w.raised if f["code"] not in w.cleared]
    w.SAFEGUARD_UNEXPLAINED_MS = 50
    w.said = []
    w.main_screen.activity_shown.connect(w.said.append)
    yield w
    w.close()


def _status(w, **values) -> None:
    base = {"state": "STOP", "hold": "RELEASE", "error_code": 0, "lift_h": 0.0}
    base.update(values)
    w.vehicle._online = True
    w.vehicle._last = base
    w.vehicle.status_changed.emit(dict(base))


def test_vehicle_motion_interlock_is_only_shown(window, qtbot) -> None:
    _status(window, state="STOP", hold="RELEASE")
    window.ros_status.safety_stop_changed.emit(True)
    assert any("차량 이동 인터락" in text for text in window.said), window.said
    window.ros_status.connected_changed.emit(True)
    assert "안전정지·차량" in window.top_bar.badges["Cobot"].state_label.text()
    qtbot.wait(200)
    assert window.raised == [], "차량 이동 인터락은 ERUT 에 보내지 않는다"


def test_estop_safeguard_reports_only_the_estop(window, qtbot) -> None:
    _status(window, state="HOLD", hold="SET")
    window.ros_status.estop_changed.emit(True)            # 로봇 컨트롤러 비상정지
    window.ros_status.safety_stop_changed.emit(True)
    assert any("비상정지(로봇 컨트롤러)로 걸렸습니다" in text for text in window.said), window.said
    qtbot.wait(200)
    assert [f["code"] for f in window.raised] == ["E1002"], "비상정지는 E1002 하나로"


def test_unexplained_safeguard_goes_to_erut_and_clears(window, qtbot) -> None:
    _status(window, state="HOLD", hold="SET")
    window.ros_status.safety_stop_changed.emit(True)
    assert any("아웃트리거가 고정돼 있고 비상정지도 아닌데" in text for text in window.said), window.said
    qtbot.waitUntil(lambda: any(f["code"] == "E9204" for f in window.raised), timeout=3000)
    error = next(f for f in window.raised if f["code"] == "E9204")
    assert error["level"] == "stop" and "CI4 · CI5" in error["detail"]
    window.ros_status.safety_stop_changed.emit(False)
    assert window.cleared == ["E9204"]


def test_outriggers_set_just_in_time_do_not_report(window, qtbot) -> None:
    """아웃트리거가 고정되는 순간 — 재설정이 곧 들어오면 E9204 를 내지 않는다."""
    _status(window, state="STOP", hold="RELEASE")
    window.ros_status.safety_stop_changed.emit(True)
    _status(window, state="HOLD", hold="SET")              # 고정됐다 — 원인이 바뀌어 다시 본다
    window.ros_status.safety_stop_changed.emit(False)       # 곧 재설정
    qtbot.wait(200)
    assert window.raised == []


def test_cause_follows_the_vehicle_while_stopped(window) -> None:
    _status(window, state="HOLD", hold="SET")
    window.ros_status.safety_stop_changed.emit(True)
    window.said.clear()
    _status(window, state="STOP", hold="RELEASE")
    assert any("차량 이동 인터락" in text for text in window.said), window.said


def test_stop_with_normal_plc_inputs_is_called_a_protective_stop(window, qtbot) -> None:
    _status(window, state="HOLD", hold="SET")
    window.ros_status.config_digital_in_changed.emit(0b000011)    # CI0 · CI1 켜짐 — PLC 신호 정상
    window.ros_status.safety_stop_changed.emit(True)
    qtbot.waitUntil(lambda: any(f["code"] == "E9204" for f in window.raised), timeout=3000)
    assert "보호정지" in window.raised[-1]["detail"]
