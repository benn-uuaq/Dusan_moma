"""ERUT 모재 지름은 1 mm 단위로 받는다 · 작업 영역 그림의 시작 높이는 잘리지 않는다(2026-12-11)."""

from __future__ import annotations

import pytest
from PyQt6.QtWidgets import QDialog

from smr_operator_ui.app import OperatorWindow


def test_target_dialog_keeps_the_erut_diameter_to_1_mm(qtbot, monkeypatch) -> None:
    """화면 「검사 대상」 입력창이 소수 둘째 자리(10 mm)라 ERUT 1669 mm 가 확인 한 번에 1670 mm 가 되었다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window._set_target_geometry({"shape": "cylinder", "diameter": 1669, "height": 6000})
    assert window._target_geometry()["diameter"] == pytest.approx(1669)
    window.set_access_mode("admin")                          # 검사 대상은 관리자 모드에서만 바꾼다
    monkeypatch.setattr(QDialog, "exec", lambda self: QDialog.DialogCode.Accepted)
    window.main_screen._edit_target_dimensions()            # 손대지 않고 확인
    assert window._target_geometry()["diameter"] == pytest.approx(1669)
    window.close()


def test_start_height_has_its_own_line(qtbot) -> None:
    """제목 줄에 이어 붙이면 메인 화면 폭에서 「410 mm」가 잘렸다 — 제목 아래 따로 한 줄을 둔다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    view = window.main_screen.rect_view
    view.set_start_height(None)
    top = view._plot_rect().top()
    view.set_start_height(410)
    assert view._plot_rect().top() == top + view.START_LINE_PX
    window.close()
