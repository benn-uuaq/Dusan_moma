"""권한 팝업 세 개 — 비밀번호 확인 · 권한 설정 · 비밀번호 재설정 (2026-12-17).

로고를 다섯 번 누르면 PasswordDialog → 맞으면 AccessSettingsDialog(작업자 / 관리자 · 비밀번호 재설정 · 확인).
「비밀번호 재설정」은 PasswordChangeDialog 를 하나 더 띄우고, 바꿔 저장되면 그 창만 닫는다.
"""

from __future__ import annotations

from PyQt6.QtCore import Qt
from PyQt6.QtWidgets import (
    QDialog, QFormLayout, QHBoxLayout, QLabel, QPushButton, QVBoxLayout, QWidget,
)

from smr_operator_ui.keypad import TouchLineEdit
from smr_operator_ui.services.access_control import ADMIN, MODE_NAMES, OPERATOR, AccessStore


def _password_edit(title: str) -> TouchLineEdit:
    edit = TouchLineEdit("")
    edit.setEchoMode(TouchLineEdit.EchoMode.Password)
    edit.dialog_title = title
    edit.setObjectName("SettingsInput")
    edit.setMinimumWidth(260)
    return edit


def _message_label() -> QLabel:
    label = QLabel("")
    label.setObjectName("StatusDanger")
    label.setWordWrap(True)
    return label


class PasswordDialog(QDialog):
    """관리자 비밀번호를 묻는다. 맞으면 accept."""

    def __init__(self, store: AccessStore, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._store = store
        self.setWindowTitle("비밀번호 입력")
        self.setModal(True)
        self.setMinimumWidth(400)
        layout = QVBoxLayout(self)
        layout.addWidget(QLabel("관리자 비밀번호를 입력하세요."))
        self.password = _password_edit("비밀번호 입력")
        layout.addWidget(self.password)
        self.message = _message_label()
        layout.addWidget(self.message)
        row = QHBoxLayout()
        cancel = QPushButton("취소")
        cancel.clicked.connect(self.reject)
        self.ok_button = QPushButton("확인")
        self.ok_button.setObjectName("PrimarySettingsButton")
        self.ok_button.clicked.connect(self._check)
        row.addWidget(cancel)
        row.addWidget(self.ok_button)
        layout.addLayout(row)

    def _check(self) -> None:
        if self._store.verify(self.password.text()):
            self.accept()
            return
        self.password.clear()
        self.message.setText("비밀번호가 맞지 않습니다.")


class PasswordChangeDialog(QDialog):
    """현재 · 신규 · 재입력 → 확인. 바꿔 저장되면 accept(이 창만 닫는다)."""

    def __init__(self, store: AccessStore, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._store = store
        self.setWindowTitle("비밀번호 재설정")
        self.setModal(True)
        self.setMinimumWidth(460)
        layout = QVBoxLayout(self)
        form = QFormLayout()
        self.current = _password_edit("현재 비밀번호")
        self.new = _password_edit("신규 비밀번호")
        self.again = _password_edit("비밀번호 재입력")
        form.addRow("현재 비밀번호", self.current)
        form.addRow("신규 비밀번호", self.new)
        form.addRow("비밀번호 재입력", self.again)
        layout.addLayout(form)
        self.message = _message_label()
        layout.addWidget(self.message)
        row = QHBoxLayout()
        cancel = QPushButton("취소")
        cancel.clicked.connect(self.reject)
        self.ok_button = QPushButton("확인")
        self.ok_button.setObjectName("PrimarySettingsButton")
        self.ok_button.clicked.connect(self._save)
        row.addWidget(cancel)
        row.addWidget(self.ok_button)
        layout.addLayout(row)

    def _save(self) -> None:
        ok, why = self._store.change(self.current.text(), self.new.text(), self.again.text())
        if ok:
            self.accept()
            return
        self.message.setText(why)


class AccessSettingsDialog(QDialog):
    """권한 선택(작업자 / 관리자) · 비밀번호 재설정 · 확인.

    권한 버튼은 누르면 눌린 채로 남고, 다른 쪽을 누르면 그쪽으로 바뀌고, 눌린 버튼을 다시 누르면 풀린다.
    「확인」을 누르면 고른 권한으로 바꾼다(아무것도 안 골랐으면 지금 권한 그대로). `chosen_mode` 에 남는다.
    """

    def __init__(self, store: AccessStore, current_mode: str, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._store = store
        self._current = current_mode
        self.chosen_mode = current_mode
        self.setWindowTitle("권한 설정")
        self.setModal(True)
        self.setMinimumWidth(460)
        layout = QVBoxLayout(self)
        self.current_label = QLabel(f"지금 권한: {MODE_NAMES.get(current_mode, current_mode)} 모드")
        self.current_label.setObjectName("Muted")
        layout.addWidget(self.current_label)
        title = QLabel("권한 선택")
        title.setObjectName("SectionTitle")
        layout.addWidget(title)
        row = QHBoxLayout()
        self.mode_buttons: dict[str, QPushButton] = {}
        for mode in (OPERATOR, ADMIN):
            button = QPushButton(MODE_NAMES[mode])
            button.setObjectName("AccessModeButton")
            button.setCheckable(True)
            button.setMinimumHeight(64)
            button.clicked.connect(lambda checked, m=mode: self._toggle(m, checked))
            self.mode_buttons[mode] = button
            row.addWidget(button)
        layout.addLayout(row)
        self.reset_button = QPushButton("비밀번호 재설정")
        self.reset_button.clicked.connect(self._change_password)
        layout.addWidget(self.reset_button)
        self.message = QLabel("")
        self.message.setObjectName("StatusGood")
        self.message.setWordWrap(True)
        layout.addWidget(self.message)
        self.ok_button = QPushButton("확인")
        self.ok_button.setObjectName("PrimarySettingsButton")
        self.ok_button.clicked.connect(self._confirm)
        layout.addWidget(self.ok_button, alignment=Qt.AlignmentFlag.AlignRight)

    def selected_mode(self) -> str | None:
        """눌려 있는 권한 버튼. 없으면 None."""
        for mode, button in self.mode_buttons.items():
            if button.isChecked():
                return mode
        return None

    def _toggle(self, mode: str, checked: bool) -> None:
        if checked:
            for other, button in self.mode_buttons.items():
                if other != mode:
                    button.setChecked(False)

    def _change_password(self) -> None:
        dialog = PasswordChangeDialog(self._store, parent=self)
        if dialog.exec() == QDialog.DialogCode.Accepted:
            self.message.setText("비밀번호를 바꿨습니다.")

    def _confirm(self) -> None:
        self.chosen_mode = self.selected_mode() or self._current
        self.accept()
