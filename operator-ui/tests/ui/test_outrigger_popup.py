"""수동 제어 아웃트리거 — 움직이는 동안 팝업, 끝나면 저절로 닫힘, 먼저 닫을 수 있음(2026-12-15)."""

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
    monkeypatch.setattr(vehicle_client.VehicleClient, "plc_mode", property(lambda self: 0))
    w.sent = []
    w.vehicle.manual = lambda **fields: w.sent.append(fields) or True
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


def test_popup_shows_while_moving_and_closes_when_done(window) -> None:
    _status(window, hold="RELEASE")
    window._manual_command({"cmd_outrg_set": 2})
    assert window.sent == [{"cmd_outrg_set": 2}]
    box = window._outrigger_box
    assert box.isVisible() and "내리는(고정)" in box.text()
    _status(window, hold="RELEASE")
    assert box.isVisible(), "아직 고정 전이면 그대로"
    _status(window, hold="SET")
    assert not box.isVisible()
    assert any("고정 완료" in t for t in window.said)


def test_popup_can_be_closed_early_and_stays_closed(window) -> None:
    _status(window, hold="SET")
    window._manual_command({"cmd_outrg_set": 1})
    box = window._outrigger_box
    assert "올리는(해제)" in box.text()
    box.button(box.StandardButton.Close).click()
    assert not box.isVisible()
    _status(window, hold="RELEASE")
    assert not box.isVisible() and not any("해제 완료" in t for t in window.said)


def test_refusal_or_vehicle_error_closes_the_popup(window) -> None:
    _status(window, hold="SET")
    window._manual_command({"cmd_outrg_set": 1})
    window.vehicle.command_result.emit("manual_command", False, "outrigger release requires lift height 0 mm")
    assert not window._outrigger_box.isVisible()
    window._manual_command({"cmd_outrg_set": 1})
    _status(window, hold="SET", error_code=302)
    assert not window._outrigger_box.isVisible()


def test_popup_gives_up_after_the_limit(window, qtbot) -> None:
    window.OUTRIGGER_POPUP_LIMIT_MS = 50
    _status(window, hold="RELEASE")
    window._manual_command({"cmd_outrg_set": 2})
    qtbot.waitUntil(lambda: not window._outrigger_box.isVisible(), timeout=2000)
    assert any("끝을 확인하지 못했습니다" in t for t in window.said)


def test_other_manual_commands_do_not_pop_up(window) -> None:
    window._manual_command({"cmd_mv_fwd": True})
    assert getattr(window, "_outrigger_box", None) is None
