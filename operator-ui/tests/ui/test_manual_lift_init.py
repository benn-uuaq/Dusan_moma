"""수동 제어 화면 리프트 카드의 「리프트 초기화」(2026-12-16).

ManualCommand(cmd_init = 1) → PLC DM105. 자동 모드에서는 수동 버튼이 잠긴다(2026-12-23). 리프트가 짧게 오르내리므로
로봇 팔이 홈이어야 하고, 차량은 정지(STOP) · HOLD 로 서 있어야 한다 — 안 되면 보내지 않고 까닭을 팝업으로 알린다.
"""

import pytest

from smr_operator_ui.app import OperatorWindow
from smr_operator_ui.services import vehicle_client


@pytest.fixture
def window(qtbot, monkeypatch):
    w = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(w)
    qtbot.waitUntil(lambda: not w._initial_scopes, timeout=5000)
    for motion in (w.amr, w.lift, w.outrigger):
        motion.select("vehicle")
    monkeypatch.setattr(vehicle_client.VehicleClient, "plc_mode", property(lambda self: 0))   # 자동은 버튼이 잠긴다(12-23)
    w.sent = []
    w.vehicle.manual = lambda **fields: w.sent.append(fields) or True
    manual = w.screens["manual"]
    manual.confirm = lambda _text: True
    manual.set_available(True)
    yield w
    w.close()


def _status(w, **values) -> None:
    base = {"state": "HOLD", "hold": "SET", "error_code": 0, "lift_h": 0.0, "lift_state": "FINISH"}
    base.update(values)
    w.vehicle._online = True
    w.vehicle._last = base


def _home(w) -> None:
    w._on_robot_task_state(3)
    w._on_robot_at_home(True)


def test_the_button_sits_in_the_lift_card_and_sends_cmd_init(window) -> None:
    manual = window.screens["manual"]
    assert manual.init_button.text() == "리프트 초기화"
    lift_card = manual.lift_button.parentWidget()
    assert manual.init_button.parentWidget() is lift_card, "리프트 카드 안에 있다"
    _status(window)
    _home(window)
    manual.init_button.click()
    assert window.sent == [{"cmd_init": 1}], "ManualCommand 로 보낸다"


def test_it_is_refused_while_the_robot_is_off_home(window) -> None:
    _status(window)
    window._on_robot_task_state(3)
    window._on_robot_at_home(True)
    window._on_robot_at_home(False)
    window.screens["manual"].init_button.click()
    assert window.sent == []
    title, text = window._last_popup
    assert title == "수동 제어 거절" and "홈" in text


@pytest.mark.parametrize("state", ["RUNNING", "FINISH", "PAUSE"])
def test_it_is_refused_unless_the_vehicle_is_stopped_or_holding(window, state) -> None:
    _status(window, state=state)
    _home(window)
    window.screens["manual"].init_button.click()
    assert window.sent == []
    assert "서 있을 때만" in window._last_popup[1]


def test_it_is_refused_while_the_lift_moves(window) -> None:
    _status(window, lift_state="RUNNING")
    _home(window)
    window.screens["manual"].init_button.click()
    assert window.sent == [] and "리프트가 움직이는 중" in window._last_popup[1]


def test_the_activity_line_follows_the_initialization(window) -> None:
    _status(window)
    _home(window)
    said = []
    window.main_screen.show_activity = lambda text: said.append(text)
    window.screens["manual"].init_button.click()
    window.vehicle.status_changed.emit({"state": "INITIALIZE", "lift_h": 0.0})
    window.vehicle.status_changed.emit({"state": "STOP", "lift_h": 0.0})
    assert said[0] == "[차량] 리프트 초기화를 보냈습니다."
    assert any("초기화 중" in text for text in said)
    assert said[-1].startswith("[차량] 리프트 초기화가 끝났습니다(차량 STOP")
