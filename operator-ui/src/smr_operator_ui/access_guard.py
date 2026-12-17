"""작업자 모드에서 값 입력을 막는다 (2026-12-17).

작업자 모드는 **버튼으로 하는 동작만** 된다. 값을 넣는 칸(숫자 · 글자 · 선택 · 체크 — 세부 파라미터, 센서 /
논센서 태스크 같은 모드 선택)과 「관리자 전용」으로 표시한 버튼(설정 저장 · 운전 모드 저장 등)은 관리자 모드에서만
된다. 화면마다 따로 막지 않고 앱 전체에 이벤트 필터 하나를 건다 — 누르기 · 키 입력을 삼키고 「관리자 모드에서만」
안내를 띄운다. 화면이 스스로 켜고 끄는(setEnabled) 것과 부딪치지 않게 enabled 는 건드리지 않고, 막힌 칸은
`accessLocked` 속성으로 흐리게만 칠한다(app.qss).

예외 — 작업자도 쓰는 선택(메인 화면 시작 열 · 층, 기록 화면 거르개)은 `mark_operator_allowed` 로 연다.
메인 창 밖의 대화상자(비밀번호 창 · 화면 키보드 등)는 막지 않는다 — 그 창을 여는 칸이 이미 막혀 있다.
"""

from __future__ import annotations

from collections.abc import Callable

from PyQt6.QtCore import QEvent, QObject
from PyQt6.QtWidgets import (
    QAbstractButton, QAbstractSpinBox, QApplication, QCheckBox, QComboBox, QLineEdit, QRadioButton, QToolTip,
    QWidget,
)

ADMIN_ONLY = "adminOnly"
OPERATOR_ALLOWED = "operatorAllowed"
LOCKED = "accessLocked"
LOCKED_TEXT = "관리자 모드에서만 바꿀 수 있습니다."

#: 값을 넣는 위젯 — 작업자 모드에서 막는다.
INPUT_TYPES = (QLineEdit, QAbstractSpinBox, QComboBox, QCheckBox, QRadioButton)
_BLOCKED_EVENTS = (
    QEvent.Type.MouseButtonPress, QEvent.Type.MouseButtonRelease, QEvent.Type.MouseButtonDblClick,
    QEvent.Type.TouchBegin, QEvent.Type.TouchUpdate, QEvent.Type.TouchEnd,
    QEvent.Type.KeyPress, QEvent.Type.KeyRelease,
)
_PRESS_EVENTS = (QEvent.Type.MouseButtonPress, QEvent.Type.TouchBegin, QEvent.Type.KeyPress)


def mark_admin_only(*widgets: QWidget) -> None:
    """버튼 등 — 관리자 모드에서만 누른다."""
    for widget in widgets:
        widget.setProperty(ADMIN_ONLY, True)


def mark_operator_allowed(*widgets: QWidget) -> None:
    """값 입력 칸이지만 작업자도 쓴다(메인 화면 시작 열 · 층 등). 안쪽 칸까지 함께 열린다."""
    for widget in widgets:
        widget.setProperty(OPERATOR_ALLOWED, True)


def _flag(widget: QWidget, name: str) -> bool:
    return bool(widget.property(name))


def is_locked(widget: QWidget) -> bool:
    """작업자 모드에서 이 위젯을 막는가 — 위젯 하나만 본다(조상은 locked_target 이 본다)."""
    if _flag(widget, OPERATOR_ALLOWED):
        return False
    if _flag(widget, ADMIN_ONLY):
        return True
    if isinstance(widget, QAbstractButton) and not isinstance(widget, (QCheckBox, QRadioButton)):
        return False
    return isinstance(widget, INPUT_TYPES)


def locked_target(widget: QWidget | None, levels: int = 3) -> QWidget | None:
    """누른 위젯(또는 스핀박스 안쪽 칸처럼 바로 위 몇 단계)이 막힌 위젯이면 그 위젯. 작업자 허용이 위에 있으면 None."""
    target = None
    w = widget
    depth = 0
    while w is not None:
        if _flag(w, OPERATOR_ALLOWED):
            return None
        if target is None and depth < levels and is_locked(w):
            target = w
        w = w.parentWidget()
        depth += 1
    return target


class AccessGuard(QObject):
    """앱 전체 이벤트 필터 — `is_admin()` 이 거짓이면 `root` 창 안의 막힌 위젯 입력을 삼킨다."""

    def __init__(self, root: QWidget, is_admin: Callable[[], bool], parent: QObject | None = None) -> None:
        super().__init__(parent)
        self._root = root
        self._is_admin = is_admin

    def install(self) -> None:
        app = QApplication.instance()
        if app is not None:
            app.installEventFilter(self)

    def remove(self) -> None:
        app = QApplication.instance()
        if app is not None:
            app.removeEventFilter(self)

    def eventFilter(self, watched, event) -> bool:  # noqa: N802
        if event.type() not in _BLOCKED_EVENTS or not isinstance(watched, QWidget):
            return False
        try:
            if watched.window() is not self._root or self._is_admin():
                return False
        except RuntimeError:            # 창이 닫히는 중
            return False
        target = locked_target(watched)
        if target is None:
            return False
        if event.type() in _PRESS_EVENTS:
            try:
                pos = target.mapToGlobal(target.rect().center())
                QToolTip.showText(pos, LOCKED_TEXT, target)
            except RuntimeError:
                pass
        return True


def refresh_visuals(root: QWidget, admin: bool) -> None:
    """막힌 위젯에 `accessLocked` 를 달거나 뗀다(흐리게 — app.qss). 화면을 열 때 · 권한이 바뀔 때 부른다."""
    for widget in root.findChildren(QWidget):
        want = (not admin) and is_locked(widget) and locked_target(widget, levels=1) is widget
        if bool(widget.property(LOCKED)) == want:
            continue
        widget.setProperty(LOCKED, want)
        style = widget.style()
        style.unpolish(widget)
        style.polish(widget)
