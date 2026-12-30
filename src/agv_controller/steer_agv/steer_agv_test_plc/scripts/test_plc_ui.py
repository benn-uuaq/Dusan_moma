#!/usr/bin/env python3
"""가상 PLC 창. PC 통신은 따로 도는 스레드(virtual_plc.PlcServer)가 맡고 화면은 값만 보여 준다."""
import signal

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from PyQt5 import QtCore, QtGui, QtWidgets as W

from steer_agv_controller_py.dm_labels import LABELS
from virtual_plc import AUTO, COBOT_MANUAL, DRIVE_MANUAL, MODE_NAMES, PlcServer, Registers


class TestPlcPanel(W.QWidget):
    def __init__(self, node, port):
        super().__init__()
        self.node = node
        self.bank = Registers()
        try:
            self.server = PlcServer(self.bank, port)
        except OSError as exc:
            raise RuntimeError(f"127.0.0.1:{port} · {exc}") from exc
        self.setWindowTitle("Steer AGV · 가상 PLC (모의)")
        layout = W.QVBoxLayout(self)
        self.status = W.QLabel()
        layout.addWidget(self.status)
        self.summary = W.QLabel()
        self.summary.setWordWrap(True)
        self.summary.setStyleSheet("font-weight: bold; font-size: 15px; padding: 4px;")
        layout.addWidget(self.summary)
        layout.addWidget(self.build_controls())
        life = W.QCheckBox("DM000 LIFE 자동 증가 (1 ms)")
        life.setChecked(True)
        life.toggled.connect(self.toggle_life)
        layout.addWidget(life)
        guide = W.QCheckBox("가이드 정렬 자동 완료 · DM130 기동 뒤 DM035를 1로 (끄면 직접 입력)")
        guide.setChecked(True)
        guide.toggled.connect(lambda on: setattr(self.bank, "auto_guide", on))
        layout.addWidget(guide)
        motion = W.QCheckBox("동작 모의 · 주행, 조그, 아웃트리거, 리프트, 초기화 (끄면 피드백 직접 입력)")
        motion.setChecked(True)
        motion.toggled.connect(self.toggle_motion)
        layout.addWidget(motion)
        layout.addWidget(W.QLabel("입력 후 Enter로 적용 · UINT16 원시 워드 · DINT는 L/H 두 주소 사용"))
        self.tabs = W.QTabWidget()
        layout.addWidget(self.tabs)
        self.items = []
        self.editors = []
        for title, addresses in (("피드백 DM000–049", range(50)),
                                 ("피드백 DM050–099", range(50, 100)),
                                 ("명령 DM100–130", range(100, 131))):
            table = W.QTableWidget(len(addresses), 4)
            table.setHorizontalHeaderLabels(["주소", "신호 (PLC 단위)", "현재 워드", "입력 (Enter)"])
            table.horizontalHeader().setSectionResizeMode(1, W.QHeaderView.Stretch)
            table.verticalHeader().hide()
            table.setEditTriggers(W.QAbstractItemView.NoEditTriggers)
            for row, addr in enumerate(addresses):
                table.setItem(row, 0, W.QTableWidgetItem(f"DM{addr:03}"))
                table.setItem(row, 1, W.QTableWidgetItem(LABELS.get(addr, "예약")))
                item = W.QTableWidgetItem()
                table.setItem(row, 2, item)
                self.items.append(item)
                editor = W.QLineEdit()
                editor.setValidator(QtGui.QIntValidator(0, 65535, editor))
                editor.returnPressed.connect(lambda a=addr, e=editor: self.apply_word(a, e))
                table.setCellWidget(row, 3, editor)
                self.editors.append(editor)
            self.tabs.addTab(table, title)
        self.editors[0].setEnabled(False)
        self.update_motion_editors(True)
        self.resize(860, 820)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(100)
        self.refresh()

    def build_controls(self):
        """차량 조작반 대신 누르는 버튼. 누르는 즉시 DM 값을 바꾼다."""
        box = W.QGroupBox("차량 조작반")
        grid = W.QGridLayout(box)
        self.mode_buttons = {}
        grid.addWidget(W.QLabel("시스템 모드 (DM001)"), 0, 0)
        for column, mode in enumerate((AUTO, DRIVE_MANUAL, COBOT_MANUAL), 1):
            button = W.QPushButton(MODE_NAMES[mode])
            button.setCheckable(True)
            button.clicked.connect(lambda _on, m=mode: self.press(self.bank.set_mode, m))
            grid.addWidget(button, 0, column)
            self.mode_buttons[mode] = button
        grid.addWidget(W.QLabel("운전 준비 (DM031)"), 1, 0)
        self.ready_buttons = {}
        for column, (text, on) in enumerate((("스타트", 1), ("스톱", 0)), 1):
            button = W.QPushButton(text)
            button.setCheckable(True)
            button.clicked.connect(lambda _on, v=on: self.press(self.bank.set_auto_ready, v))
            grid.addWidget(button, 1, column)
            self.ready_buttons[on] = button
        self.estop_button = W.QPushButton("비상정지 (DM030)")
        self.estop_button.setCheckable(True)
        self.estop_button.clicked.connect(lambda on: self.press(self.bank.set_estop, on))
        grid.addWidget(self.estop_button, 1, 3)
        grid.addWidget(W.QLabel("앞 장애물 (DM050)"), 2, 0)
        self.obstacle_buttons = {}
        for column, (text, bits) in enumerate((("없음", 0), ("감속", 2), ("정지", 1)), 1):
            button = W.QPushButton(text)
            button.setCheckable(True)
            button.clicked.connect(lambda _on, v=bits: self.press(self.bank.set_obstacle, v))
            grid.addWidget(button, 2, column)
            self.obstacle_buttons[bits] = button
        grid.addWidget(W.QLabel("오류 (DM004)"), 3, 0)
        self.error_code = W.QSpinBox()
        self.error_code.setRange(1, 999)
        self.error_code.setValue(101)
        grid.addWidget(self.error_code, 3, 1)
        raise_error = W.QPushButton("오류 내기")
        raise_error.clicked.connect(lambda: self.press(self.bank.set_error, self.error_code.value()))
        grid.addWidget(raise_error, 3, 2)
        clear_error = W.QPushButton("오류 없애기")
        clear_error.clicked.connect(lambda: self.press(self.bank.set_error, 0))
        grid.addWidget(clear_error, 3, 3)
        grid.addWidget(W.QLabel("배터리 % (DM060)"), 4, 0)
        battery = W.QSpinBox()
        battery.setRange(0, 100)
        battery.setValue(self.bank.words[60] // 10)
        battery.valueChanged.connect(lambda value: self.bank.words.__setitem__(60, value * 10))
        grid.addWidget(battery, 4, 1)
        return box

    def press(self, action, value):
        action(value)
        self.refresh()

    def toggle_life(self, enabled):
        self.bank.tick()
        self.bank.auto_life = enabled
        self.editors[0].setEnabled(not enabled)

    def update_motion_editors(self, enabled):
        for addr in (2, 3, *range(5, 25), 26, 27, 32, 33):
            self.editors[addr].setEnabled(not enabled)

    def toggle_motion(self, enabled):
        self.bank.set_drive_simulation(enabled)
        self.update_motion_editors(enabled)

    def apply_word(self, address, editor):
        if editor.hasAcceptableInput():
            if address == 103 and int(editor.text()) not in (0, 1, 2, 4, 16, 32):
                W.QMessageBox.warning(self, "잘못된 명령", "DM103 허용값: 0, 1, 2, 4, 16, 32")
                return
            self.bank.words[address] = int(editor.text())
            editor.clear()
            self.refresh()

    def refresh(self):
        if not rclpy.ok():
            self.close()
            return
        rclpy.spin_once(self.node, timeout_sec=0)
        self.bank.tick()
        for item, word in zip(self.items, self.bank.words):
            if item.text() != str(word):
                item.setText(str(word))
        w = self.bank.words
        self.summary.setText(self.bank.summary())
        for buttons, now in ((self.mode_buttons, w[1]), (self.ready_buttons, w[31]),
                             (self.obstacle_buttons, w[50])):
            for value, button in buttons.items():
                button.setChecked(value == now)
        self.estop_button.setChecked(bool(w[30]))
        self.status.setText(f"127.0.0.1:{self.server.port}   |   연결 {len(self.server.connections)}개"
                            f"   |   최근 요청 {self.server.last_request}")

    def closeEvent(self, event):
        self.timer.stop()
        self.server.close()
        event.accept()


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node("steer_agv_test_plc")
    try:
        port = node.declare_parameter("port", 8501).value
        if not 1 <= port <= 65535:
            raise ValueError("port must be in 1..65535")
        app = W.QApplication([])
        panel = TestPlcPanel(node, port)
        signal.signal(signal.SIGINT, lambda *_: panel.close())
        signal.signal(signal.SIGTERM, lambda *_: panel.close())
        panel.show()
        app.exec_()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
