"""수동 제어 화면 리프트 카드의 「리프트 초기화」(2026-12-16).

ManualCommand(cmd_init = 1) → PLC DM105. 차량 「코봇 수동」 모드에서만 한다(2026-12-23 사용자). 리프트가 짧게 오르내리므로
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
    for state in ("INITIALIZE", "STOP"):           # AGV_BUSY 를 싣지 않는 옛 AGV 판
        _status(window, state=state)
        window.vehicle.status_changed.emit(window.vehicle.last_status)
    assert said[0] == "[차량] 리프트 초기화를 보냈습니다."
    assert any("초기화 중" in text for text in said)
    assert said[-1].startswith("[차량] 리프트 초기화가 끝났습니다(차량 STOP")


@pytest.fixture
def started(window):
    """초기화를 보냈다 — 차량 상태는 내내 STOP 이고 AGV_BUSY(DM003)만 바뀐다(2026-12-23)."""
    _status(window, state="STOP")
    _home(window)
    window.vehicle._set_busy(0)
    said = []
    window.main_screen.show_activity = said.append
    window.screens["manual"].init_button.click()
    window.vehicle.status_changed.emit(window.vehicle.last_status)
    assert said == ["[차량] 리프트 초기화를 보냈습니다."], "아직 BUSY 0 — 끝난 것이 아니다"
    return window, said


def test_initialization_ends_when_agv_busy_drops(started) -> None:
    window, said = started
    window.vehicle._set_busy(1)
    assert said[-1] == "[차량] 리프트 초기화 중…"
    window.vehicle.status_changed.emit(window.vehicle.last_status)
    assert len(said) == 2, "차량 상태가 STOP 이어도 BUSY 가 1 이면 끝나지 않았다"
    window.vehicle._set_busy(-1)
    assert len(said) == 2, "진단이 잠깐 끊긴 것은 끝이 아니다"
    window.vehicle._set_busy(1)
    window.vehicle._set_busy(0)
    assert said[-1].startswith("[차량] 리프트 초기화가 끝났습니다")
    window.vehicle._set_busy(1)
    window.vehicle._set_busy(0)
    assert len(said) == 3, "그 뒤의 BUSY 는 초기화가 아니다"


def test_initialization_that_ends_with_a_vehicle_error_is_not_called_done(started) -> None:
    window, said = started
    window.vehicle._set_busy(1)
    _status(window, state="ERROR", error_code=201)
    window.vehicle._set_busy(0)
    assert "차량 오류 201" in said[-1]


def test_other_manual_moves_wait_for_the_initialization(started) -> None:
    window, _said = started
    window.vehicle._set_busy(1)
    for kind in ("drive", "lift", "init", "outrigger_set", "outrigger_release"):
        assert "초기화 중" in window._manual_blocker(kind)
    window.vehicle._set_busy(0)
    assert "초기화 중" not in window._manual_blocker("lift")


def test_agv_busy_is_read_from_the_diagnostics(window) -> None:
    from types import SimpleNamespace as NS

    def send(**values):
        items = [NS(key=k, value=v) for k, v in values.items()]
        window.vehicle._on_diagnostics(NS(status=[NS(name=vehicle_client.PLC_FEEDBACK_NAME, values=items)]))
        return window.vehicle.busy

    assert send(mode="0", busy="True") == 1
    assert send(mode="0", busy="False") == 0
    assert send(mode="0") == -1, "옛 AGV 판에는 없다"


def test_a_low_lift_goes_outriggers_then_home_then_initialization(window, monkeypatch) -> None:
    """리프트 0 이하 → 아웃트리거 고정 → 로봇 홈 → 초기화(2026-12-23 사용자). 하나라도 안 맞으면 보내지 않고 알린다."""
    arm = {"why": "로봇 팔이 받침대 위에 있습니다"}
    monkeypatch.setattr(window, "_robot_motion_block_reason", lambda kind="lift": arm["why"] if kind == "lift" else "")
    manual = window.screens["manual"]
    _status(window, state="STOP", hold="RELEASE", lift_h=-0.012)
    manual.init_button.click()
    assert window.sent == [] and "아웃트리거를 고정한 뒤" in window._last_popup[1]
    manual.outrigger_set_button.click()
    assert window.sent == [{"cmd_outrg_set": 2}], "음수여도 고정은 된다"
    _status(window, state="STOP", hold="SET", lift_h=-0.012)
    manual.init_button.click()
    assert window.sent == [{"cmd_outrg_set": 2}], "거의 10 cm 움직인다 — 받침대 위에서는 안 된다"
    assert "홈일 때만" in window._last_popup[1] and "받침대 위" in window._last_popup[1]
    arm["why"] = ""
    manual.init_button.click()
    assert window.sent[-1] == {"cmd_init": 1}


@pytest.mark.parametrize("lift_h, sent", [(0.1, False), (0.001, False), (0.0, True), (-0.03, True)])
def test_initialization_needs_the_lift_at_zero_or_below(window, lift_h, sent) -> None:
    _status(window, lift_h=lift_h)
    _home(window)
    window.screens["manual"].init_button.click()
    assert (window.sent == [{"cmd_init": 1}]) is sent
    if not sent:
        assert "0 mm 이하일 때만" in window._last_popup[1]


@pytest.mark.parametrize("mode", [1, 2])
def test_initialization_is_only_for_cobot_manual_mode(window, monkeypatch, mode) -> None:
    _status(window)
    _home(window)
    assert window._manual_blocker("init") == ""
    monkeypatch.setattr(vehicle_client.VehicleClient, "plc_mode", property(lambda self: mode))
    why = window._manual_blocker("init")
    assert "「코봇 수동」 모드에서만" in why and vehicle_client.PLC_MODE_NAMES[mode] in why
