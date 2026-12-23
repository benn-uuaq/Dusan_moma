"""작업자 · 관리자 모드 (2026-12-17).

  · 늘 작업자 모드로 켠다. 로고를 연달아 다섯 번 누르면 비밀번호 → 권한 설정(작업자 / 관리자 · 비밀번호 재설정 · 확인).
  · 작업자 모드는 버튼 동작만 — 값 입력 · 모드 선택 · 설정 저장은 막는다(메인 「시작 구역」 · 기록 거르개는 연다).
  · 메인 화면 「시작 구역」 — 차량 열(현재 자리 · 1열 …)과 높이 층(1층 …)을 골라 「검사 시작」.
"""

from __future__ import annotations

import pytest
from PyQt6.QtCore import QPoint, Qt
from PyQt6.QtWidgets import QAbstractSpinBox, QComboBox, QDialog, QFrame

from smr_operator_ui import app as app_module
from smr_operator_ui import keypad
from smr_operator_ui.app import OperatorWindow
from smr_operator_ui.screens.access_dialogs import AccessSettingsDialog, PasswordChangeDialog, PasswordDialog
from smr_operator_ui.services.access_control import ADMIN, DEFAULT_PASSWORD, OPERATOR, AccessStore
from smr_operator_ui.services.job_sequencer import cell_label


@pytest.fixture
def store(tmp_path):
    return AccessStore(tmp_path / "access.json")


@pytest.fixture
def window(qtbot, store):
    w = OperatorWindow(start_ros=False, start_erut=False, access_store=store)
    qtbot.addWidget(w)
    qtbot.waitUntil(lambda: not w._initial_scopes, timeout=5000)
    w.show()
    yield w
    w.close()


# ---- 로고 다섯 번 ------------------------------------------------------------------------
def test_starts_in_operator_mode_without_the_admin_badge(window) -> None:
    assert window.access_mode == OPERATOR and not window.is_admin()
    assert window.top_bar.admin_badge.isHidden()
    assert window.bottom_bar.access_label.text() == "● 작업자"


def test_starts_in_operator_mode_even_after_admin_last_time(qtbot, store) -> None:
    """관리자로 쓰다 껐어도 다시 켜면 작업자 모드다 — 권한은 저장하지 않는다."""
    first = OperatorWindow(start_ros=False, start_erut=False, access_store=store)
    qtbot.addWidget(first)
    first.set_access_mode(ADMIN)
    first.close()
    second = OperatorWindow(start_ros=False, start_erut=False, access_store=store)
    qtbot.addWidget(second)
    assert second.access_mode == OPERATOR and second.bottom_bar.access_label.text() == "● 작업자"
    second.close()


def test_bottom_bar_shows_the_access_mode(window) -> None:
    window.set_access_mode(ADMIN)
    assert window.bottom_bar.access_label.text() == "● 관리자"
    assert window.bottom_bar.access_label.property("mode") == "admin"
    window.set_access_mode(OPERATOR)
    assert window.bottom_bar.access_label.text() == "● 작업자"


def test_five_quick_logo_taps_ask_for_the_password(window, qtbot, monkeypatch) -> None:
    clock = [100.0]
    monkeypatch.setattr(app_module.time, "monotonic", lambda: clock[0])
    window.top_bar.unlock_requested.disconnect()
    asked: list[bool] = []
    window.top_bar.unlock_requested.connect(lambda: asked.append(True))
    brand = window.top_bar.findChild(app_module.LogoLabel)
    for _ in range(4):
        qtbot.mouseClick(brand, Qt.MouseButton.LeftButton)
        clock[0] += 0.5
    assert asked == []
    clock[0] += 3.0                                   # 쉬었다 — 처음부터 다시 센다
    for _ in range(4):
        qtbot.mouseClick(brand, Qt.MouseButton.LeftButton)
        clock[0] += 0.5
    assert asked == []
    qtbot.mouseClick(brand, Qt.MouseButton.LeftButton)
    assert asked == [True]


def test_right_password_opens_settings_and_confirm_switches_the_mode(window, monkeypatch) -> None:
    def password_exec(dialog):
        dialog.password.setText(DEFAULT_PASSWORD)
        dialog._check()
        return dialog.result()

    def settings_exec(dialog):
        dialog.mode_buttons[ADMIN].click()
        dialog.ok_button.click()
        return dialog.result()

    monkeypatch.setattr(PasswordDialog, "exec", password_exec)
    monkeypatch.setattr(AccessSettingsDialog, "exec", settings_exec)
    window._open_access_settings()
    assert window.is_admin() and not window.top_bar.admin_badge.isHidden()
    assert "관리자 모드로 바꿨습니다" in window.main_screen.activity_label.text()


def test_wrong_password_never_shows_the_settings(window, monkeypatch) -> None:
    opened: list[bool] = []

    def password_exec(dialog):
        dialog.password.setText("9999")
        dialog._check()
        assert "맞지 않습니다" in dialog.message.text() and dialog.password.text() == ""
        return QDialog.DialogCode.Rejected

    monkeypatch.setattr(PasswordDialog, "exec", password_exec)
    monkeypatch.setattr(AccessSettingsDialog, "exec", lambda dialog: opened.append(True) or 0)
    window._open_access_settings()
    assert opened == [] and not window.is_admin()


# ---- 권한 설정 창 -------------------------------------------------------------------------
def test_mode_buttons_stay_pressed_switch_and_unpress(qtbot, store) -> None:
    dialog = AccessSettingsDialog(store, OPERATOR)
    qtbot.addWidget(dialog)
    admin, operator = dialog.mode_buttons[ADMIN], dialog.mode_buttons[OPERATOR]
    admin.click()
    assert admin.isChecked() and dialog.selected_mode() == ADMIN
    operator.click()
    assert operator.isChecked() and not admin.isChecked()
    operator.click()                                  # 다시 누르면 풀린다
    assert dialog.selected_mode() is None
    dialog.ok_button.click()
    assert dialog.chosen_mode == OPERATOR, "아무것도 안 골랐으면 지금 권한 그대로"


def test_password_reset_closes_only_its_own_popup(qtbot, store, monkeypatch) -> None:
    dialog = AccessSettingsDialog(store, ADMIN)
    qtbot.addWidget(dialog)
    seen: list[str] = []

    def change_exec(popup):
        popup.current.setText("1111")
        popup.new.setText("abcd")
        popup.again.setText("abcd")
        popup._save()
        seen.append(popup.message.text())
        popup.current.setText(DEFAULT_PASSWORD)
        popup._save()
        return popup.result()

    monkeypatch.setattr(PasswordChangeDialog, "exec", change_exec)
    dialog.reset_button.click()
    assert seen == ["현재 비밀번호가 맞지 않습니다."]
    assert store.verify("abcd") and "바꿨습니다" in dialog.message.text()
    assert dialog.result() == 0, "권한 설정 창은 그대로 — 「확인」으로 닫는다"


def test_password_keyboard_is_masked(qtbot, store, monkeypatch) -> None:
    masks: list[bool] = []

    class Spy:
        def __init__(self, value, title="", parent=None, masked=False):
            masks.append(masked)
            self.result_text = "1234"

        def exec(self):
            return QDialog.DialogCode.Accepted

    monkeypatch.setattr(keypad, "VirtualKeyboardDialog", Spy)
    dialog = PasswordDialog(store)
    qtbot.addWidget(dialog)
    dialog.show()
    qtbot.mouseClick(dialog.password, Qt.MouseButton.LeftButton)
    assert masks == [True] and dialog.password.text() == "1234"


# ---- 작업자 모드에서 막는 것 ---------------------------------------------------------------
def _keypad_calls(monkeypatch) -> list[str]:
    calls: list[str] = []
    monkeypatch.setattr(keypad.NumericKeypadDialog, "exec", lambda self: calls.append("keypad") or 0)
    monkeypatch.setattr(keypad.TouchSelectDialog, "exec", lambda self: calls.append("select") or 0)
    return calls


def test_operator_cannot_touch_values_or_save(window, qtbot, monkeypatch) -> None:
    calls = _keypad_calls(monkeypatch)
    vehicle = window.screens["vehicle"]
    window.navigate("vehicle")
    spin = next(w for w in vehicle._fields.values() if isinstance(w, keypad.TouchSpinBox))
    saved: list[str] = []
    vehicle.save_requested.connect(lambda scope, _values: saved.append(scope))
    qtbot.mouseClick(spin, Qt.MouseButton.LeftButton)
    qtbot.mouseClick(vehicle.save_button, Qt.MouseButton.LeftButton)
    assert calls == [] and saved == []
    assert spin.property("accessLocked") and vehicle.save_button.property("accessLocked")
    window.set_access_mode(ADMIN)
    assert not spin.property("accessLocked")
    qtbot.mouseClick(spin, Qt.MouseButton.LeftButton)
    qtbot.mouseClick(vehicle.save_button, Qt.MouseButton.LeftButton)
    assert calls == ["keypad"] and saved == ["vehicle"]


def test_sensor_mode_check_is_admin_only(window, qtbot) -> None:
    cobot = window.screens["cobot"]
    window.navigate("cobot")
    check = cobot.nosensor_check
    clicks: list[bool] = []
    check.clicked.connect(clicks.append)
    qtbot.mouseClick(check, Qt.MouseButton.LeftButton, pos=QPoint(8, check.height() // 2))
    assert clicks == [] and check.property("accessLocked")
    window.set_access_mode(ADMIN)
    qtbot.mouseClick(check, Qt.MouseButton.LeftButton, pos=QPoint(8, check.height() // 2))
    assert len(clicks) == 1


def test_operator_buttons_still_work(window, qtbot) -> None:
    pressed: list[bool] = []
    window.main_screen.stop_requested.disconnect()
    window.main_screen.stop_requested.connect(lambda: pressed.append(True))
    qtbot.mouseClick(window.main_screen.stop_button, Qt.MouseButton.LeftButton)
    assert pressed == [True]


def _accept_with_zone(index: int, seen: list):
    """검사 대상 · 작업 영역 창 — 시작 열 · 층 칸에서 index 를 고르고 확인. 잠긴 칸 · 열린 칸을 seen 에 남긴다."""
    def run(dialog):
        zone = next(c for c in dialog.findChildren(QComboBox) if c.objectName() == "ZoneChoice")
        zone.setCurrentIndex(index)
        others = [w for w in dialog.findChildren((QAbstractSpinBox, QComboBox)) if w is not zone]
        seen.append((zone.isEnabled(), [w.isEnabled() for w in others], dialog.windowTitle()))
        return QDialog.DialogCode.Accepted
    return run


def test_operator_picks_only_the_start_zone_in_the_target_and_work_area_popups(window, monkeypatch) -> None:
    _setup_target(window)
    emitted: list = []
    window.main_screen.target_dimensions_changed.connect(lambda *a: emitted.append("target"))
    window.main_screen.work_area_changed.connect(lambda *a: emitted.append("area"))
    seen: list = []
    monkeypatch.setattr(window, "_zone_height_blocker", lambda bottom, height: "")
    monkeypatch.setattr(QDialog, "exec", _accept_with_zone(3, seen))
    window.main_screen._edit_target_dimensions()           # 차량 쪽 — 시작 열
    window.main_screen._edit_work_area()                   # 로봇 격자 쪽 — 시작 층
    assert window.main_screen.selected_zone() == (3, 4)
    assert emitted == [], "작업자는 치수를 바꾸지 않는다"
    assert [(zone_on, any(others)) for zone_on, others, _title in seen] == [(True, True), (True, False)], "작업자는 지름만 더 연다(12-23)"
    assert [title for *_x, title in seen] == ["검사 대상 · 시작 열", "작업 영역 · 시작 층"]
    assert "시작 구역: 3열 · 4층" in window.main_screen.activity_label.text()


def test_admin_popups_change_dimensions_and_zone(window, monkeypatch) -> None:
    _setup_target(window)
    window.set_access_mode(ADMIN)
    emitted: list = []
    window.main_screen.target_dimensions_changed.connect(lambda *a: emitted.append("target"))
    seen: list = []
    monkeypatch.setattr(QDialog, "exec", _accept_with_zone(2, seen))
    window.main_screen._edit_target_dimensions()
    assert emitted == ["target"] and window.main_screen.selected_zone()[0] == 2
    assert any(seen[0][1]), "관리자는 치수 칸도 열려 있다"


def test_operator_can_filter_logs(window, qtbot, monkeypatch) -> None:
    calls = _keypad_calls(monkeypatch)
    window.navigate("errors")
    qtbot.mouseClick(window.screens["errors"].kind_combo, Qt.MouseButton.LeftButton)
    assert calls == ["select"]


def test_main_rail_has_no_zone_pickers(window) -> None:
    rail = window.main_screen.findChild(QFrame, "RightRail")
    assert not [c for c in rail.findChildren(QComboBox)], "알림 칸이 좁아진다 — 시작 구역은 그림을 눌러 고른다"


# ---- 시작 구역 -----------------------------------------------------------------------------
def _setup_target(window) -> None:
    window._set_target_geometry({"shape": "cylinder", "diameter": 1300, "height": 800})
    window.main_screen.set_work_area(300, 200, 30, 10)


def test_zone_choices_follow_the_target_and_work_area(window) -> None:
    _setup_target(window)
    columns, rows = window._zone_choice_counts()
    assert columns == 15                               # π × 1300 / (300 - 10) = 14.08 → 15
    assert 1 <= rows <= 5                              # 800 / (200 - 10) = 4.2 → 5, 닿는 층까지만
    main = window.main_screen
    main.set_start_zone(column=20, row=9)                  # 범위를 벗어나면 당긴다
    assert main.selected_zone() == (0, rows)


def test_start_on_a_column_needs_the_origin(window, monkeypatch) -> None:
    _setup_target(window)
    monkeypatch.setattr(window, "_vehicle_start_blocker", lambda: "")
    started: list = []
    monkeypatch.setattr(window.sequencer, "start", lambda *a, **k: started.append((a, k)))
    window.main_screen.set_start_zone(column=3)
    window._start_inspection()
    assert started == [] and "정렬 시작" in window.main_screen.activity_label.text()
    window._local_origin_known = True
    monkeypatch.setattr(window, "_zone_height_blocker", lambda bottom, height: "")
    window.main_screen.set_start_zone(row=2)
    window._start_inspection()
    (plan, _scan_h), kwargs = started[-1]
    assert plan.origin_x == pytest.approx(2 * 290) and plan.origin_y == pytest.approx(190)
    assert kwargs == {"base_lift_mm": pytest.approx(190), "move_first": True}
    assert window._erut_layout_plan is plan
    assert cell_label(plan.section_column, plan.section_row) == "3B"


def test_current_spot_does_not_drive(window, monkeypatch) -> None:
    _setup_target(window)
    monkeypatch.setattr(window, "_vehicle_start_blocker", lambda: "")
    started: list = []
    said: list[str] = []
    window.main_screen.activity_shown.connect(said.append)
    monkeypatch.setattr(window.sequencer, "start", lambda *a, **k: started.append((a, k)))
    window._start_inspection()
    (plan, _scan_h), kwargs = started[-1]
    assert plan.origin_x == 0 and plan.origin_y == 0 and kwargs["move_first"] is False
    assert any("지금 자리 · 1층 — 차량은 주행하지 않습니다" in text for text in said), said
