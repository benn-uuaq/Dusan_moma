"""메인 화면 — 원주 그림 · 작업 영역 그림 자리에 3D 화면 하나를 넣는다.

두 그림(orbit_view · rect_view)은 숨겨 두고 계속 쓴다 — RCS 가 거기에 값을 넣고 읽기 때문이다. 3D 를 못 그리는
PC 에서는 숨긴 그림을 다시 보인다.
"""

from __future__ import annotations

from PyQt6.QtCore import Qt
from PyQt6.QtWidgets import QButtonGroup, QGridLayout, QHBoxLayout, QLabel, QPushButton, QVBoxLayout, QWidget

from smr_operator_ui.screens import MainScreen
from smr_operator_ui.styles.tokens import COLORS

from smr_operator_ui_opengl.state import SceneState
from smr_operator_ui_opengl.view import SHIFT, TRAIL, TURN, VIEWS, ZONE, SceneView, opengl_problem

#: 3D 화면 위에 얹는 단추 · 글 — RCS 공통 모양(높이 64 px 등)보다 작게.
STYLE = """
QPushButton { min-height: 30px; padding: 5px 9px; font-size: 13px; font-weight: 600; border: 1px solid #C7D0D9;
              border-radius: 6px; background: rgba(255, 255, 255, 235); color: #17212B; }
QPushButton:hover { background: #EAF5FD; }
QPushButton:checked { background: #0070C0; color: #FFFFFF; border-color: #0070C0; }
QPushButton#SceneCard { text-align: left; }
QPushButton#HandButton { min-width: 52px; max-width: 52px; min-height: 40px; padding: 2px; font-size: 15px; font-weight: 700;
                         background: rgba(255, 255, 255, 180); border: 1px solid rgba(96, 112, 128, 150); }
QPushButton#HandButton:pressed { background: rgba(0, 112, 192, 120); }
QPushButton#HandButton:checked { background: rgba(0, 112, 192, 200); color: #FFFFFF; }
QLabel { font-size: 12px; color: #17212B; background: rgba(255, 255, 255, 215); padding: 1px 5px; }
"""
SHAPES = {"cylinder": "원통", "curved_plate": "곡판", "cylinder_top": "원통 상단면"}


class SceneMainScreen(MainScreen):
    """`MainScreen` 과 같은 화면 — 가운데 그림만 3D 다."""

    def __init__(self, parent: QWidget | None = None) -> None:
        self.shown_row = self.shown_rows = 0
        self._grid_known = None
        self._lengths: dict = {}
        self.scene: SceneView | None = None
        super().__init__(parent)
        self.scene_problem = opengl_problem()
        if not self.scene_problem:
            self._put_scene()

    # ---- 화면 짜기 ----------------------------------------------------------------
    def _put_scene(self) -> None:
        layout = self._layout_with(self.orbit_view)
        self.scene = SceneView()
        self.scene.failed.connect(self._back_to_2d, Qt.ConnectionType.QueuedConnection)
        self.target_card = QPushButton()
        self.target_card.setToolTip("누르면 검사 대상 크기와 시작 열을 정합니다.")
        self.target_card.clicked.connect(self._edit_target_dimensions)
        self.area_card = QPushButton()
        self.area_card.setToolTip("누르면 작업 영역과 시작 층을 정합니다.")
        self.area_card.clicked.connect(self._edit_work_area)
        for card in (self.target_card, self.area_card):
            card.setObjectName("SceneCard")
            card.setCursor(Qt.CursorShape.PointingHandCursor)
        self.view_buttons = QButtonGroup(self)

        # 얹는 위젯은 3D 화면의 배치에 바로 넣는다 — 빈 곳은 끌어서 돌릴 수 있게 비워 둔다.
        grid = QGridLayout(self.scene)
        grid.setContentsMargins(8, 8, 8, 8)
        grid.setRowStretch(1, 1)
        grid.setColumnStretch(1, 1)
        top = Qt.AlignmentFlag.AlignTop
        grid.addWidget(self.target_card, 0, 0, Qt.AlignmentFlag.AlignLeft | top)
        grid.addWidget(self.area_card, 0, 2, Qt.AlignmentFlag.AlignRight | top)
        buttons = QHBoxLayout()
        buttons.setSpacing(4)
        for name in VIEWS:
            button = QPushButton(name)
            button.setCheckable(True)
            button.clicked.connect(lambda _on, n=name: self.scene.set_view(n))
            self.view_buttons.addButton(button)
            buttons.addWidget(button)
        grid.addLayout(buttons, 2, 0, 1, 2, Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignBottom)
        grid.addLayout(self._hand_buttons(), 1, 2, Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignVCenter)
        self.legend = "&nbsp; ".join(
            f'<span style="color:{color};">■</span>&nbsp;{name}' for color, name in
            ((ZONE[2], "완료"), (ZONE[1], "현재"), (ZONE[0], "대기"), (COLORS["primary"], "경로"), (TRAIL, "진행")))
        self.note = QLabel()
        self.note.setTextFormat(Qt.TextFormat.RichText)
        self.note.setAlignment(Qt.AlignmentFlag.AlignRight)
        self.note.setWordWrap(False)
        grid.addWidget(self.note, 2, 2, Qt.AlignmentFlag.AlignRight | Qt.AlignmentFlag.AlignBottom)
        self.scene.setStyleSheet(STYLE)

        for view in (self.orbit_view, self.rect_view):
            view.hide()
        layout.addWidget(self.scene, 1)
        self.scene.view_changed.connect(self._mark_view)
        self._mark_view(VIEWS[0])
        self.show_scene(SceneState())

    def _hand_buttons(self) -> QVBoxLayout:
        """오른쪽 가운데의 반투명 단추 — 「회전」 「이동」 은 켜고 끌기, 「+」 「−」 는 누르고 있으면 계속."""
        column = QVBoxLayout()
        column.setSpacing(6)
        self.drag_buttons: dict[str, QPushButton] = {}
        for name, tip in ((TURN, "켜고 화면을 끌면 돌아갑니다. 다시 누르면 꺼집니다."),
                          (SHIFT, "켜고 화면을 끌면 옮겨집니다. 다시 누르면 꺼집니다.")):
            button = QPushButton(name)
            button.setCheckable(True)
            button.setToolTip(tip)
            button.clicked.connect(lambda on, n=name: self.scene.set_drag(n if on else ""))
            self.drag_buttons[name] = button
        self.zoom_buttons = []
        for text, factor in (("+", 0.93), ("−", 1 / 0.93)):
            button = QPushButton(text)
            button.setAutoRepeat(True)
            button.setAutoRepeatDelay(250)
            button.setAutoRepeatInterval(50)
            button.clicked.connect(lambda _on, f=factor: self.scene.zoom(f))
            self.zoom_buttons.append(button)
        for button in (*self.drag_buttons.values(), *self.zoom_buttons):
            button.setObjectName("HandButton")
            column.addWidget(button)
        self.scene.drag_changed.connect(self._mark_drag)
        return column

    def _mark_drag(self, name: str) -> None:
        for text, button in self.drag_buttons.items():
            button.setChecked(text == name)

    def _layout_with(self, widget: QWidget):
        """그 위젯이 든 가로 배치."""
        def find(layout):
            for i in range(layout.count()):
                item = layout.itemAt(i)
                if item.widget() is widget:
                    return layout
                found = find(item.layout()) if item.layout() is not None else None
                if found is not None:
                    return found
            return None
        return find(self.layout())

    def _back_to_2d(self, reason: str) -> None:
        """그리다 실패했다 — 원래 그림 둘로 돌아간다."""
        if self.scene is None:
            return
        self.scene_problem = reason
        self.scene.hide()
        self.scene.deleteLater()
        self.scene = None
        self.orbit_view.show()
        self.rect_view.show()
        self.show_activity(f"3D 화면을 쓸 수 없어 원래 그림으로 보입니다 — {reason}")

    def _mark_view(self, name: str) -> None:
        self.view_buttons.setExclusive(False)
        for button in self.view_buttons.buttons():
            button.setChecked(button.text() == name)
        self.view_buttons.setExclusive(bool(name))

    # ---- 값 ---------------------------------------------------------------------
    def show_scene(self, s: SceneState) -> None:
        if self.scene is None:
            return
        self.scene.set_state(s)
        shape = "평판" if s.diameter <= 0 else SHAPES.get(s.shape, s.shape)
        size = [f"Ø {s.diameter:,.0f}"] if s.diameter > 0 else []
        if s.width > 0:
            size.append(f"가로 {s.width:,.0f}")
        size.append(f"높이 {s.height:,.0f} mm")
        note = "" if s.thickness_known else " (가정 — 받은 값 없음)"
        self._set_text(self.target_card, f"검사 대상 · {shape}\n{' · '.join(size)}\n"
                                         f"두께 {s.thickness:,.0f} mm{note}\n거치 높이 {s.mount:,.0f} mm")
        x0, y0, width, height = s.area
        where = "대기 중" if not s.area_shown else "미리보기 (차량 앞)" if s.preview else f"x {x0:,.0f} · y {y0:,.0f} mm"
        name = f" · {s.area_name}" if s.area_name else ""
        self._set_text(self.area_card, f"작업 영역{name}\n{where}\n{width:,.0f} × {height:,.0f} mm\n{s.path_note}")
        robot = "로봇 자세 실시간" if s.joints_live else "로봇 연결 없음(홈 자세)"
        self._set_text(self.note, f"리프트 {s.lift:,.0f} mm · {robot}<br>{self.legend}")

    @staticmethod
    def _set_text(widget, text: str) -> None:
        if widget.text() != text:
            widget.setText(text)

    # ---- 현재 구간 · 현재 행 -------------------------------------------------------
    def watch_grid(self, known) -> None:
        """known() 이 False 면(ERUT 배치도 도는 작업도 없음) 구간 · 행을 「–」 로 보인다."""
        self._grid_known = known
        self._show_grid()

    def _show_grid(self) -> None:
        if self._grid_known is not None and not self._grid_known():
            for label in (self.segment_label, self.row_label):
                label.setText("–")
            for label in (self.segment_total, self.row_total):
                label.setText("/ –")
        for label in (self.segment_label, self.row_label, self.segment_total, self.row_total):
            if len(label.text()) != self._lengths.get(label, 0):
                # FitLabel 은 짧은 글자에 맞춰 줄어든 폭에서 다시 커지지 못한다 — 폭을 넓혀 제 크기로 되돌린다.
                self._lengths[label] = len(label.text())
                label.resize(label.width() + 200, label.height())

    def set_grid_position(self, column: int, columns: int, row: int, rows: int) -> None:
        super().set_grid_position(column, columns, row, rows)
        self.shown_row, self.shown_rows = row, rows
        self._show_grid()

    def set_total_cells(self, total: int) -> None:
        super().set_total_cells(total)
        self._show_grid()

    def update_snapshot(self, snapshot) -> None:
        super().update_snapshot(snapshot)
        self._show_grid()
