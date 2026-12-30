"""검사 상태, 주요 제어, 검사 대상 설정을 제공하는 메인 화면이다."""

from __future__ import annotations

import html
from datetime import datetime

from PyQt6.QtCore import Qt, pyqtSignal
from PyQt6.QtWidgets import (
    QComboBox,
    QDialog,
    QDialogButtonBox,
    QFormLayout,
    QFrame,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QVBoxLayout,
    QScrollArea,
    QWidget,
)

from smr_operator_ui.components import (
    FitLabel, OrbitView, RectWorkView, SequenceStep, SpeedBar,
)
from smr_operator_ui.keypad import TouchComboBox, TouchDoubleSpinBox, TouchSpinBox
from smr_operator_ui.state import AppSnapshot, CyclePhase


def _fit_dialog(dialog: QDialog) -> None:
    """줄바꿈되는 안내가 있으면 Qt 가 창을 낮게 잡아 입력칸이 눌린다 — 제 높이로 편다(화면은 넘지 않게)."""
    layout = dialog.layout()
    width = max(dialog.minimumWidth(), layout.sizeHint().width())
    screen = dialog.screen()
    limit = screen.availableGeometry().height() - 40 if screen is not None else 720
    dialog.resize(width, min(max(layout.totalHeightForWidth(width), layout.sizeHint().height()), limit))


def _zone_combo(items: list[tuple[str, int]], current: int) -> TouchComboBox:
    """시작 열 · 층 고르기 칸(검사 대상 · 작업 영역 창 안)."""
    combo = TouchComboBox()
    combo.setObjectName("ZoneChoice")
    for text, value in items:
        combo.addItem(text, value)
    index = combo.findData(current)
    combo.setCurrentIndex(index if index >= 0 else 0)
    return combo


class MainScreen(QWidget):
    """검사 사이클을 표시하고 사용자 동작은 시그널로 위임한다."""

    # 화면은 장비나 저장 서비스를 직접 호출하지 않고 동작을 요청한다.
    # OperatorWindow가 아래 시그널을 알맞은 서비스에 연결한다.
    start_requested = pyqtSignal()
    #: 「정렬 시작」 — 캘리브레이션(차량 한 바퀴)만 따로 한다(2026-11-12).
    measure_requested = pyqtSignal()
    # 알림 상자에 뜬 문구. 운영 기록(알람이벤트)이 받아 적는다.
    activity_shown = pyqtSignal(str)
    pause_requested = pyqtSignal()
    stop_requested = pyqtSignal()
    IDLE_NOTICE = "검사 시작을 기다리고 있습니다."
    #: 알림 상자에 보이는 줄 수 — 맨 위 최신 알림 1 줄 + 안 풀린 장애(2026-12-17).
    NOTICE_LINES = 4
    #: 작업자 모드의 검사 대상 · 작업 영역 창 — 시작 열 · 층만 고르고 치수는 잠근다(2026-12-17).
    DIAMETER_TEXT = "지름은 바꿀 수 있습니다 — ERUT 명령이 오면 ERUT 값으로 바뀝니다. 모양 · 높이는 관리자 모드에서만."
    EDIT_LOCKED_TEXT = "치수는 관리자 모드에서만 바꿀 수 있습니다 — 시작 구역만 고르세요."
    #: 검사 대상 · 작업 영역 치수를 바꿔도 되는가 — app 이 권한(관리자 모드)으로 바꿔 단다.
    edit_allowed = staticmethod(lambda: True)
    #: 검사 대상 치수를 지금 바꾸면 안 되는 까닭(ERUT 일 · 작업 중) — app 이 바꿔 단다. 괜찮으면 "".
    target_blocker = staticmethod(lambda: "")
    #: 시작 구역으로 고를 수 있는 (열 수, 층 수) — app 이 검사 대상 · 작업 영역 · 높이 한계로 셈해 바꿔 단다.
    zone_counts = staticmethod(lambda: (0, 1))

    settings_requested = pyqtSignal()
    # 로봇을 홈 자세로 보낸다. 언제든 누를 수 있다(작업 중이면 확인 후).
    home_requested = pyqtSignal()
    # 로봇 팔을 받침대 위(파킹 위치)로 보낸다 — 홈에서만(2026-11-26).
    rest_requested = pyqtSignal()
    alarm_reset_requested = pyqtSignal()
    target_dimensions_changed = pyqtSignal(float, float)
    # 너비/높이/스캐너 높이/겹침. Modbus 256~259와 같은 mm 단위다.
    # 너비 · 높이 · 스캐너 높이 · 겹침 · 왼쪽 끝 상승 · 오른쪽 끝 상승 [mm].
    # 상승 두 값이 모두 0 이면 「자동」(스캐너 높이로 고르게 나눔)이다(2026-11-12).
    work_area_changed = pyqtSignal(float, float, float, float, float, float)
    # 스캔 시작 높이(검사체 받침대 높이 = ERUT 거치 높이)는 ERUT 가 정한다 — 화면에서 바꾸지 않는다(2026-12-14).
    # 세로 속도 바에서 로봇 동작 속도 비율(2~100 %)을 바꿨다.
    speed_changed = pyqtSignal(int)

    # 화면에 늘어놓는 안전 순서. 한 구간에서 이 5단계를 순환한다.
    _phase_order = (
        CyclePhase.SECURING,
        CyclePhase.LEVELING,
        CyclePhase.INSPECTING,
        CyclePhase.RETRACTING,
        CyclePhase.MOVING,
    )

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        root = QHBoxLayout(self)
        root.setContentsMargins(20, 14, 0, 14)
        root.setSpacing(14)

        content = QVBoxLayout()
        content.setSpacing(10)
        root.addLayout(content, 1)

        hero = QHBoxLayout()
        # 상단 네 칸은 같은 규칙으로 만든다: 큰 값 한 개 + (있으면) 같은
        # 모양의 "/ 전체" 접미사. 예전에는 구간만 값·접미사를 나누고 행은
        # "01 / 6" 을 통째로 한 라벨에 넣어, 같은 자리인데 슬래시의 크기와
        # 색이 서로 달라 보였다.
        self.segment_label = FitLabel("01", base_px=40)
        self.segment_label.setObjectName("HeroCurrent")
        segment_box, self.segment_total = self._hero_box(
            "현재 구간", self.segment_label, "/ 12")
        # 열(구간)만으로는 리프트가 몇 칸 올라갔는지 알 수 없어 행도 함께 보여준다.
        self.row_label = FitLabel("01", base_px=40)
        self.row_label.setObjectName("HeroCurrent")
        row_box, self.row_total = self._hero_box(
            "현재 행 (리프트)", self.row_label, "/ 6")
        self.progress_label = FitLabel("0 %")
        self.progress_label.setObjectName("HeroValue")
        progress_box, _ = self._hero_box("원주 진행률", self.progress_label)
        # 여기 문구가 가장 길다("구간 검사 중"). 창이 좁아지면 먼저 줄어야
        # 네 칸이 다 들어간다.
        self.phase_label = FitLabel("대기")
        self.phase_label.setObjectName("HeroValue")
        phase_box, _ = self._hero_box("현재 단계", self.phase_label)
        hero.addWidget(segment_box, 1)
        hero.addWidget(row_box, 1)
        hero.addWidget(progress_box, 1)
        hero.addWidget(phase_box, 2)
        content.addLayout(hero)

        # 구간마다 반복하는 안전 순서 — 제목 없이 얇은 한 줄(2026-12-30 사용자). 진행 중인 단계의 램프가 천천히 깜빡인다.
        sequence = QHBoxLayout()
        sequence.setSpacing(6)
        names = ("정지·고정", "수평 보정", "Cobot 검사", "안전 위치", "다음 구간 이동")
        self.steps: list[SequenceStep] = []
        for index, name in enumerate(names, 1):
            step = SequenceStep(index, name)
            self.steps.append(step)
            sequence.addWidget(step, 4 + len(name))         # 긴 이름에 폭을 더
        content.addLayout(sequence)

        workspace = QHBoxLayout()
        self.orbit_view = OrbitView()
        self.orbit_view.target_clicked.connect(self._edit_target_dimensions)
        workspace.addWidget(self.orbit_view, 1)
        self.rect_view = RectWorkView()
        self.rect_view.target_clicked.connect(self._edit_work_area)
        workspace.addWidget(self.rect_view, 1)
        content.addLayout(workspace, 1)

        rail = QFrame()
        rail.setObjectName("RightRail")
        # 폭은 app.qss의 QFrame#RightRail min/max-width로 고정한다(전체
        # UI 배율에 맞춰 같이 커지도록 — speed_bar.py의 SpeedBar와 같은 이유).
        rail_layout = QVBoxLayout(rail)
        rail_layout.setContentsMargins(24, 10, 24, 10)
        rail_layout.setSpacing(7)
        # 지금 운전 모드(운전 모드 저장 슬롯) — 모재마다 받침대 높이 · 기준 위치가 달라 무엇으로 도는지 보인다
        # (2026-11-25). 껐다 켜면 마지막 운전 모드를 다시 불러온다(앱).
        mode_title = QLabel("운전 모드")
        mode_title.setObjectName("NoticeTitle")
        rail_layout.addWidget(mode_title)
        self.mode_label = QLabel("없음 — 설정 / 로그 › 운전 모드 저장에서 불러오세요")
        self.mode_label.setTextFormat(Qt.TextFormat.PlainText)      # 이름에 든 < > 를 서식으로 읽지 않게
        self.mode_label.setObjectName("CurrentMode")
        self.mode_label.setWordWrap(True)
        rail_layout.addWidget(self.mode_label)
        title = QLabel("주요 제어")
        title.setObjectName("SectionTitle")
        rail_layout.addWidget(title)
        self.start_button = QPushButton("검사 시작")
        self.start_button.setObjectName("PrimaryButton")
        self.start_button.clicked.connect(self.start_requested)
        # 캘리브레이션만 — 차량이 모재를 한 바퀴 돌며 좌표계를 잡는다(검사는 하지 않는다).
        # 차량에도 같은 일을 하는 물리 버튼이 생긴다(차량 담당, 2026-11-12).
        self.measure_button = QPushButton("정렬 시작")
        self.measure_button.setObjectName("MeasureButton")
        self.measure_button.setToolTip("캘리브레이션만 합니다 — 차량이 모재를 한 바퀴 돌며 좌표계를 잡습니다.")
        self.measure_button.clicked.connect(self.measure_requested)
        # 검사 시작 위, 정렬 시작 아래(2026-12-18 — 잠깐 나란히 뒀다가 되돌렸다. 알림 상자는 장애 줄만 보여 충분하다).
        rail_layout.addWidget(self.start_button)
        rail_layout.addWidget(self.measure_button)
        # 「검사 시작」이 훑을 구역 — 차량 열(현재 자리 · 1열 …)은 원주 그림, 층(1층 = 스캔 시작 높이, 2층 …)은
        # 작업 영역 그림을 눌러 뜨는 창에서 고른다(2026-12-17 — 오른쪽에 두면 알림 칸이 좁아졌다).
        self._zone_column = 0
        self._zone_row = 1
        controls = QHBoxLayout()
        self.pause_button = QPushButton("일시정지")
        self.pause_button.setObjectName("PauseButton")
        self.pause_button.setEnabled(False)
        self.pause_button.clicked.connect(self.pause_requested)
        # 수동 제어는 설정 / 로그 메뉴에 이미 있으므로 여기서는 뺀다.
        self.stop_button = QPushButton("정지")
        self.stop_button.setObjectName("DangerButton")
        self.stop_button.clicked.connect(self.stop_requested)
        controls.addWidget(self.pause_button)
        controls.addWidget(self.stop_button)
        rail_layout.addLayout(controls)
        # "사이클 요약"은 상단 타일(현재 구간·현재 행·원주 진행률·현재 단계)과
        # 내용이 겹쳐 뺐다. 남은 자리는 아래 알림 상자가 받는다.
        rail_layout.addSpacing(6)
        # 홈 이동 · 파킹은 자주 쓰므로 메인 화면에 둔다. 설정/로그는 그 아래 줄(2026-11-26 — 검사 시작 ·
        # 정렬 시작을 조금 줄여 한 줄을 냈다).
        bottom = QHBoxLayout()
        self.home_button = QPushButton("로봇 홈")
        self.home_button.setObjectName("HomeButton")
        self.home_button.setToolTip("벽에서 물러난 뒤 홈 높이로 올라가 홈 자세로 갑니다. "
                                    "팔이 받침대 위면 받침대에서 들어 홈으로 되돌립니다.")
        self.home_button.clicked.connect(self.home_requested)
        self.rest_button = QPushButton("로봇 파킹")
        self.rest_button.setObjectName("HomeButton")
        self.rest_button.setToolTip("팔을 받침대 위(파킹 위치)로 올립니다 — 차량 주행 전 자세. 홈 밖이면 홈으로 먼저 갑니다.")
        self.rest_button.clicked.connect(self.rest_requested)
        bottom.addWidget(self.home_button)
        bottom.addWidget(self.rest_button)
        rail_layout.addLayout(bottom)
        self.settings_button = QPushButton("설정 / 로그")
        self.settings_button.clicked.connect(self.settings_requested)
        rail_layout.addWidget(self.settings_button)
        # 알림·장애 통보 자리. 예전에는 남는 공간에 얹혀 있어 다른 항목에
        # 밀리면 글자가 잘렸다("알람 띄우는 영역이 너무 좁음"). 자리를 미리
        # 잡아 두는 상자로 만들어 메시지가 없어도 높이가 유지되게 한다.
        notice = QFrame()
        notice.setObjectName("NoticeBox")
        notice_layout = QVBoxLayout(notice)
        notice_layout.setContentsMargins(12, 10, 12, 10)
        notice_layout.setSpacing(4)
        notice_title = QLabel("알림")
        notice_title.setObjectName("NoticeTitle")
        notice_layout.addWidget(notice_title)
        self.activity_label = QLabel(self.IDLE_NOTICE)
        self.activity_label.setTextFormat(Qt.TextFormat.PlainText)
        self.activity_label.setObjectName("NoticeText")
        self.activity_label.setWordWrap(True)
        self.activity_label.setAlignment(
            Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignTop)
        notice_layout.addWidget(self.activity_label)
        # 아직 안 풀린 장애(2026-12-17) — 장애로 멈추면 맨 위에는 마지막 「정지」 문구만 남아 까닭을 알기 어려웠다.
        # 풀리지 않은 장애 · 알람을 빨강으로 최근 것부터 NOTICE_LINES - 1 줄까지 보인다. 장애가 풀리거나(해제 통보)
        # 「알람 리셋」을 누르면 지운다. 직전 알림(회색)은 위 글과 겹쳐 뺐다(2026-12-18 사용자).
        self.notice_history = QLabel()
        self.notice_history.setObjectName("NoticeHistory")
        self.notice_history.setWordWrap(True)
        self.notice_history.setTextFormat(Qt.TextFormat.RichText)
        self.notice_history.setAlignment(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignTop)
        notice_layout.addWidget(self.notice_history, 1)
        self._notice_errors: dict[str, tuple[str, str]] = {}                       # 번호 → (시각, 글)
        # 장애·알람이 뜬 뒤 지울 방법이 없어서 문구가 계속 남아 있었다.
        # 자주 쓰는 조작이라 목록 아래에 제 크기로 둔다.
        self.notice_clear_button = QPushButton("알람 리셋")
        self.notice_clear_button.setObjectName("NoticeClear")
        self.notice_clear_button.clicked.connect(self.alarm_reset_requested)
        notice_layout.addWidget(self.notice_clear_button)
        # 남는 세로는 알림 상자가 쓴다 — 주요 제어와 아래 버튼 사이가
        # 휑하게 비지 않고, 문구도 여러 줄 들어간다.
        rail_layout.addWidget(notice, 1)
        root.addWidget(rail)

        # 로봇 속도는 작업 중에도 자주 만지므로 화면 오른쪽 끝에 세로 바로 둔다.
        self.speed_bar = SpeedBar()
        self.speed_bar.speed_changed.connect(self.speed_changed)
        root.addWidget(self.speed_bar)

    AUTO_LOCK_TEXT = "차량이 자동 모드라 잠겨 있습니다 — 쓰려면 차량 조작반에서 「코봇 수동」으로 바꾸세요."

    def set_auto_lock(self, on: bool) -> None:
        """차량 PLC 가 자동 모드다 — 「로봇 홈」 · 「로봇 파킹」을 잠근다(2026-12-23 사용자). 검사 시작 · 정렬 시작 ·
        일시정지 · 정지와 설정/로그 · 알람 리셋은 그대로 쓴다."""
        for button in (self.home_button, self.rest_button):
            if not hasattr(button, "_free_tip"):
                button._free_tip = button.toolTip()
            button.setEnabled(not on)
            button.setToolTip(self.AUTO_LOCK_TEXT if on else button._free_tip)

    #: 검사 대상 모양 — (ERUT geometry.shape, 화면 이름). 곡판은 판 가로도 받는다(2026-11-18).
    TARGET_SHAPES = (("cylinder", "원통"), ("curved_plate", "곡판"), ("cylinder_top", "원통 상단면"))

    # ---- 시작 구역 (2026-12-17) ----------------------------------------------
    CURRENT_SPOT = "현재 자리"

    def _zone_limits(self) -> tuple[int, int]:
        """지금 고를 수 있는 (열 수, 층 수)."""
        try:
            columns, rows = self.zone_counts()
        except Exception:                       # noqa: BLE001 — 셈이 안 되면 지금 자리 · 1층만
            columns, rows = 0, 1
        return max(int(columns), 0), max(int(rows), 1)

    def set_start_zone(self, column: int | None = None, row: int | None = None) -> None:
        """시작 구역을 정한다(None 은 그대로). 범위는 selected_zone 이 다시 본다."""
        if column is not None:
            self._zone_column = max(int(column), 0)
        if row is not None:
            self._zone_row = max(int(row), 1)

    def selected_zone(self) -> tuple[int, int]:
        """(열 — 0 이면 현재 자리, 층 — 1 부터). 검사 대상 · 작업 영역이 바뀌어 범위를 벗어났으면 당긴다."""
        columns, rows = self._zone_limits()
        if self._zone_column > columns:
            self._zone_column = 0
        self._zone_row = min(self._zone_row, rows)
        return self._zone_column, self._zone_row

    def zone_text(self) -> str:
        column, row = self.selected_zone()
        return f"{f'{column}열' if column else self.CURRENT_SPOT} · {row}층"

    def _announce_zone(self, before: tuple[int, int]) -> None:
        if self.selected_zone() != before:
            self.show_activity(f"시작 구역: {self.zone_text()} — 「검사 시작」 때 이 구역을 검사합니다.")

    def _edit_target_dimensions(self) -> None:
        """터치 전용 숫자 필드로 검사 대상의 모양 · 지름 · 높이(곡판은 가로)를 입력받는다."""
        blocker = self.target_blocker()
        locked = bool(blocker) or not self.edit_allowed()      # 지름 말고 다른 칸
        before = self.selected_zone()
        dialog = QDialog(self)
        dialog.setWindowTitle("검사 대상 · 시작 열")
        dialog.setModal(True)
        dialog.setMinimumWidth(360)

        layout = QVBoxLayout(dialog)
        form = QFormLayout()
        diameter_m, height_m = self.orbit_view.target_dimensions()
        shape, width_m = self.orbit_view.target_shape()
        thickness_m = self.orbit_view.target_thickness()

        shape_input = QComboBox()
        shape_input.setObjectName("TargetShape")
        for key, name in self.TARGET_SHAPES:
            shape_input.addItem(name, key)
        shape_input.setCurrentIndex(max(0, shape_input.findData(shape)))

        diameter_input = TouchDoubleSpinBox()
        diameter_input.dialog_title = "검사 대상 지름 입력 (0 = 평면)"
        # 0 은 평면이다(2026-12-04) — 로봇이 직선(아주 큰 반지름의 호)으로 훑는다.
        diameter_input.setRange(0.00, 100.00)
        # 1 mm 단위(2026-12-11) — ERUT 모재 지름을 그대로 받는다. 소수 둘째 자리(10 mm)였을 때는 ERUT 가 준
        # 1669 mm 가 1.67 m 로 보이고, 확인을 누르면 1670 mm 로 바뀌어 원점을 잡은 지름(±1 mm)과 어긋났다.
        diameter_input.setDecimals(3)
        diameter_input.setSingleStep(0.10)
        diameter_input.setSuffix(" m")
        diameter_input.setValue(diameter_m)

        height_input = TouchDoubleSpinBox()
        height_input.dialog_title = "검사 대상 높이 입력"
        height_input.setRange(0.10, 100.00)
        height_input.setDecimals(2)
        height_input.setSingleStep(0.10)
        height_input.setSuffix(" m")
        height_input.setValue(height_m)

        width_input = TouchDoubleSpinBox()
        width_input.dialog_title = "곡판 가로 입력 (바깥면을 따라 잰 길이)"
        width_input.setRange(0.10, 100.00)
        width_input.setDecimals(2)
        width_input.setSingleStep(0.10)
        width_input.setSuffix(" m")
        width_input.setValue(width_m if width_m > 0 else 1.00)

        thickness_input = TouchSpinBox()
        thickness_input.dialog_title = "벽 두께 입력"
        thickness_input.setRange(1, 5000)
        thickness_input.setSuffix(" mm")
        thickness_input.setValue(round(thickness_m * 1000) or 150)

        def show_width() -> None:
            width_input.setEnabled(not locked and shape_input.currentData() == "curved_plate")
            thickness_input.setEnabled(not locked and shape_input.currentData() == "cylinder_top")

        shape_input.currentIndexChanged.connect(lambda _i: show_width())
        show_width()
        if locked:
            for field in (shape_input, height_input):
                field.setEnabled(False)
        diameter_input.setEnabled(not blocker)       # 작업자도 넣는다(2026-12-23)
        shown_diameter = diameter_input.value()
        columns, _rows = self._zone_limits()
        column_input = _zone_combo(
            [(self.CURRENT_SPOT, 0)] + [(f"{i}열", i) for i in range(1, columns + 1)], before[0])

        form.addRow("모양", shape_input)
        form.addRow("지름 (곡판: 반경 × 2 · 0 = 평면)", diameter_input)
        form.addRow("높이", height_input)
        form.addRow("곡판 가로", width_input)
        form.addRow("벽 두께 (상단면)", thickness_input)
        form.addRow("시작 열 (차량)", column_input)
        layout.addLayout(form)
        column_note = QLabel("고른 열의 구역 가운데로 차량이 갑니다 — 원점(「정렬 시작」)이 필요합니다. "
                             "「현재 자리」는 차량이 움직이지 않습니다.")
        column_note.setObjectName("Muted")
        column_note.setWordWrap(True)
        layout.addWidget(column_note)
        if locked:
            locked_note = QLabel(f"{blocker}." if blocker else self.DIAMETER_TEXT)
            locked_note.setObjectName("Muted")
            locked_note.setWordWrap(True)
            layout.addWidget(locked_note)

        buttons = QDialogButtonBox(
            QDialogButtonBox.StandardButton.Ok | QDialogButtonBox.StandardButton.Cancel
        )
        buttons.accepted.connect(dialog.accept)
        buttons.rejected.connect(dialog.reject)
        layout.addWidget(buttons)

        _fit_dialog(dialog)
        if dialog.exec() == QDialog.DialogCode.Accepted:
            self.set_start_zone(column=int(column_input.currentData() or 0))
            typed = diameter_input.value() != shown_diameter
            if blocker or (locked and not typed):
                self._announce_zone(before)
                return
            if (self.target_blocker() or self.orbit_view.target_dimensions() != (diameter_m, height_m)
                    or self.orbit_view.target_shape() != (shape, width_m)
                    or self.orbit_view.target_thickness() != thickness_m):
                # 창을 열어 둔 사이 ERUT 명령이 왔다 — ERUT 값을 덮지 않는다.
                self._announce_zone(before)
                self.show_activity("창을 연 사이 ERUT 값이 들어왔거나 작업이 시작돼 치수를 바꾸지 않았습니다.")
                return
            if locked:                                # 작업자 — 지름만
                typed_m = diameter_input.value()
                self.set_target_dimensions(typed_m, height_m)
                self.target_dimensions_changed.emit(typed_m, height_m)
                self._announce_zone(before)
                self.show_activity(f"검사 대상 지름을 {typed_m * 1000:,.0f} mm 로 바꿨습니다 — "
                                   "ERUT 명령이 오면 ERUT 값으로 바뀝니다.")
                return
            # 화면에는 값을 즉시 반영하고, 같은 값의 비동기 저장은
            # 애플리케이션 계층에 요청한다.
            diameter_m = diameter_input.value()
            height_m = height_input.value()
            shape = shape_input.currentData()
            thickness_m = thickness_input.value() / 1000.0
            if shape == "cylinder_top" and thickness_m >= diameter_m / 2:
                self._announce_zone(before)
                self.show_activity("벽 두께가 반지름보다 커서 치수를 바꾸지 않았습니다.")
                return
            # 모양 · 가로를 먼저 바꾼다 — 받는 쪽(app)이 지름 · 높이와 함께 저장한다.
            self.orbit_view.set_target_shape(
                shape, width_input.value() if shape == "curved_plate" else 0.0, thickness_m)
            self.set_target_dimensions(diameter_m, height_m)
            self.target_dimensions_changed.emit(diameter_m, height_m)
            self._announce_zone(before)

    def set_target_dimensions(self, diameter_m: float, height_m: float) -> None:
        """외부 설정 또는 사용자 입력으로 검사 대상 크기를 변경한다."""
        self.orbit_view.set_target_dimensions(diameter_m, height_m)

    def _edit_work_area(self) -> None:
        """터치 전용 숫자 필드로 작업 영역 치수를 입력받는다. 단위는 mm이다."""
        locked = not self.edit_allowed()
        before = self.selected_zone()
        dialog = QDialog(self)
        dialog.setWindowTitle("작업 영역 · 시작 층")
        dialog.setModal(True)
        dialog.setMinimumWidth(360)

        layout = QVBoxLayout(dialog)
        form = QFormLayout()
        width_mm, height_mm, scan_h_mm, overlap_mm = self.rect_view.work_area()

        def mm_field(value: float, title: str, minimum: int = 1) -> TouchSpinBox:
            field = TouchSpinBox()
            field.dialog_title = title
            field.setRange(minimum, 20000)
            field.setSuffix(" mm")
            field.setValue(int(value))
            return field

        pitch_left, pitch_right = getattr(self, "_side_pitch", None) or (0.0, 0.0)
        start_mm = self.scan_start_mm()
        # 스캔 시작 높이는 ERUT 거치 높이(mount_height)를 보이기만 한다(2026-12-14 — 예전에는 여기서 넣었다).
        start_value = QLabel(f"{start_mm:,.0f} mm — ERUT 거치 높이(바꾸지 않음)")
        start_note = QLabel("")
        start_note.setObjectName("Muted")
        start_note.setWordWrap(True)
        width_input = mm_field(width_mm, "작업 영역 너비 입력")
        height_input = mm_field(height_mm, "작업 영역 높이 입력")
        scan_h_input = mm_field(scan_h_mm, "스캐너 세로 유효높이 입력")
        # 겹침만 0 을 허용한다 — 바깥(MQTT)에서 0 을 보내는데 화면에서만
        # 1 부터라면 같은 값을 다시 넣을 수 없다. 나머지는 0 이면 계산이
        # 성립하지 않아 1 이 하한이다.
        overlap_input = mm_field(overlap_mm, "세로 최소 겹침 입력", minimum=0)

        form.addRow("스캔 시작 높이 (바닥)", start_value)
        form.addRow("", start_note)
        form.addRow("너비", width_input)
        form.addRow("높이", height_input)
        form.addRow("스캐너 높이", scan_h_input)
        # 실제 겹침은 로봇이 계산한다 — 가운데 프로브가 밑면과 윗면을
        # 모두 지나야 해서 줄 위치가 먼저 정해지고, 겹침은 그 결과다.
        # 여기 값은 "최소 이만큼은 겹쳐라"는 하한일 뿐이다.
        form.addRow("최소 겹침", overlap_input)
        # ERUT 좌 · 우 끝 이동높이(if-0.12)와 같은 값 — 마지막으로 받은 값이 들어 있다.
        # 둘 다 0 이면 스캐너 높이로 고르게 나눈다(예전 방식).
        left_input = mm_field(pitch_left, "왼쪽 끝 상승 높이 입력 (0 = 자동)", minimum=0)
        right_input = mm_field(pitch_right, "오른쪽 끝 상승 높이 입력 (0 = 자동)", minimum=0)
        form.addRow("왼쪽 끝 상승", left_input)
        form.addRow("오른쪽 끝 상승", right_input)
        _columns, rows = self._zone_limits()
        row_input = _zone_combo([(f"{i}층", i) for i in range(1, rows + 1)], before[1])
        form.addRow("시작 층 (높이)", row_input)
        layout.addLayout(form)
        row_note = QLabel("1층이 스캔 시작 높이입니다 — 리프트 · 로봇 팔이 닿는 층까지만 고를 수 있습니다.")
        row_note.setObjectName("Muted")
        row_note.setWordWrap(True)
        layout.addWidget(row_note)
        if locked:
            for field in (width_input, height_input, scan_h_input, overlap_input, left_input, right_input):
                field.setEnabled(False)
            locked_note = QLabel(self.EDIT_LOCKED_TEXT)
            locked_note.setObjectName("Muted")
            locked_note.setWordWrap(True)
            layout.addWidget(locked_note)

        def show_start_note() -> None:
            # 닿지 않는 높이면 그 까닭만 보인다 — 계산은 app 이 한다(start_height_preview).
            text = self.start_height_preview(start_mm, float(height_input.value()))
            start_note.setText(text)
            form.setRowVisible(start_note, bool(text))

        height_input.valueChanged.connect(lambda _v: show_start_note())
        show_start_note()

        buttons = QDialogButtonBox(
            QDialogButtonBox.StandardButton.Ok | QDialogButtonBox.StandardButton.Cancel
        )
        buttons.accepted.connect(dialog.accept)
        buttons.rejected.connect(dialog.reject)
        layout.addWidget(buttons)

        _fit_dialog(dialog)
        if dialog.exec() == QDialog.DialogCode.Accepted:
            self.set_start_zone(row=int(row_input.currentData() or 1))
            if locked:
                self._announce_zone(before)
                return
            values = (width_input.value(), height_input.value(),
                      scan_h_input.value(), overlap_input.value())
            self.set_work_area(*values)
            self.work_area_changed.emit(*(float(v) for v in values),
                                        float(left_input.value()), float(right_input.value()))
            self._announce_zone(before)

    #: 작업 영역 대화상자에 보일 경고 (시작 높이, 구역 세로) → 닿지 않으면 그 까닭, 닿으면 "". app 이 바꿔 단다.
    start_height_preview = staticmethod(lambda _start_mm, _span_mm: "")

    def scan_start_mm(self) -> float:
        """스캔 시작 높이 [mm] — 바닥 기준."""
        return float(getattr(self, "_scan_start_mm", 0.0))

    def set_scan_start(self, mm: float) -> None:
        """스캔 시작 높이를 받아 두고 작업 영역 제목에 보인다."""
        self._scan_start_mm = float(mm)
        self.rect_view.set_start_height(self._scan_start_mm)

    def set_work_area(
        self, width_mm: float, height_mm: float, scan_h_mm: float, overlap_mm: float,
        eoat_w_mm: float | None = None,
        radius_mm: float | None = None,
    ) -> None:
        """외부 설정 또는 사용자 입력으로 작업 영역 치수를 변경한다.

        반지름(벽 바깥 반지름 = 바깥 지름 / 2)은 그림에서 경로를 **현**으로 그리는
        데 쓴다 — 로봇이 내보내는 가로 좌표가 현 기준이라 그래야 마커가 경로 위에
        놓인다.
        """
        self.rect_view.set_work_area(width_mm, height_mm, scan_h_mm, overlap_mm,
                                     eoat_w_mm, radius_mm)

    def apply_wall_position(self, horizontal_mm: float, vertical_mm: float,
                            along_arc: bool = False) -> None:
        """원점 기준 상대좌표(가로/세로)를 사각형 작업 모델에 표시한다.

        `along_arc` 면 가로가 호를 따라 간 거리(경로 길이 그대로), 아니면 베이스 Y 변위(현).
        """
        self.rect_view.set_position(horizontal_mm, vertical_mm, along_arc)

    def set_grid_position(self, column: int, columns: int,
                          row: int, rows: int) -> None:
        """지금 열(구간)과 행(리프트 단계)을 함께 표시한다.

        열은 AMR 정차 구역, 행은 리프트 높이다. 리프트가 한 칸 오를 때마다
        행이 올라가고, 열이 바뀌면 행은 다시 01 로 내려온다.
        """
        self._columns, self._rows = columns, rows
        self.segment_label.setText(f"{column:02d}")
        self.row_label.setText(f"{row:02d}")
        self._refresh_hero_totals()
        self.orbit_view.set_row_position(row, rows)

    def set_global_scale(self, scale: float) -> None:
        """창 배율을 받아 요약 칸 글자 기준 크기에 반영한다.

        스타일시트는 배율만큼 커진 크기를 주는데, FitLabel 은 자기 폰트를
        직접 잡고 있어 그 변화를 못 받는다. 여기서 같은 배율을 넘겨 준다.
        """
        for label in (self.segment_label, self.row_label,
                      self.progress_label, self.phase_label,
                      self.segment_total, self.row_total):
            if isinstance(label, FitLabel):
                label.set_scale(scale)
        for step in self.steps:
            step.set_scale(scale)

    def set_motion_values(self, lift_mm: float, amr_mm: float) -> None:
        """가상 차량 이동 거리와 리프트 높이를 받아 둔다.

        칸이 좁아 헤드라인에는 전체 구간·행 수만 적는다(mm 값은 안 붙인다).
        값은 차량·리프트 표시와 ERUT 응답 쪽에서 쓴다.
        """
        self._lift_mm, self._amr_mm = float(lift_mm), float(amr_mm)

    def _refresh_hero_totals(self) -> None:
        self.segment_total.setText(f"/ {getattr(self, '_columns', 12)}")
        self.row_total.setText(f"/ {getattr(self, '_rows', 6)}")

    def set_base_speed(self, mm_s: float) -> None:
        """속도 바가 % 를 mm/s 로 환산할 기준값을 갱신한다."""
        self.speed_bar.set_base_speed(mm_s)

    def set_side_pitch(self, pitch: tuple[float, float] | None) -> None:
        """작업 영역 대화상자에 미리 채울 좌 · 우 끝 상승 [mm]. None 이면 자동(0, 0)."""
        self._side_pitch = tuple(pitch) if pitch else None

    def set_scan_speed(self, percent: int, mm_s: float, source: str, sent: bool = True) -> None:
        """ㄹ자 스캔 줄 속도(307)를 속도 바 아래에 보인다."""
        self.speed_bar.set_scan_speed(percent, mm_s, source, sent)

    def set_speed_scale(self, percent: int) -> None:
        """로봇이 실제로 쓰고 있는 동작 속도 비율[%]을 표시한다."""
        self.speed_bar.set_actual(percent)

    def clear_activity(self) -> None:
        """알림 상자를 비운다(기본 문구로 되돌린다) — 직전 알림 · 장애 줄도 지운다(알람 리셋)."""
        self.activity_label.setText(self.IDLE_NOTICE)
        self._notice_errors.clear()
        self._render_notice_history()

    def add_error(self, code: str, text: str) -> None:
        """풀릴 때까지 알림 상자에 남길 장애 — 같은 번호면 새 글로 바꾼다."""
        code = str(code or "").strip()
        if not code:
            return
        self._notice_errors.pop(code, None)
        self._notice_errors[code] = (datetime.now().strftime("%H:%M:%S"), str(text))
        self._render_notice_history()

    def clear_error(self, code: str) -> None:
        """풀린 장애를 알림 상자에서 지운다."""
        if self._notice_errors.pop(str(code or "").strip(), None) is not None:
            self._render_notice_history()

    def clear_errors(self) -> None:
        """남겨 둔 장애 · 알람 줄을 모두 지운다(ERUT 리셋) — 직전 알림 줄은 둔다."""
        if self._notice_errors:
            self._notice_errors.clear()
            self._render_notice_history()

    def notice_error_codes(self) -> list[str]:
        return list(self._notice_errors)

    def _render_notice_history(self) -> None:
        room = self.NOTICE_LINES - 1
        top = self.activity_label.text()
        lines = []
        for code, (stamp, text) in reversed(self._notice_errors.items()):
            if len(lines) >= room:
                break
            if text and text in top:
                continue                                  # 맨 위 글이 바로 이 장애다 — 두 번 쓰지 않는다
            lines.append(f'<span style="color:#C62828; font-weight:700;">{stamp} [{html.escape(code)}] '
                         f'{html.escape(text)}</span>')
        self.notice_history.setText("<br>".join(lines))

    def set_work_cell_label(self, text: str) -> None:
        """현재 스캔 중인 격자 이름(예: "A0 (1/9)")을 표시한다."""
        self.rect_view.set_cell_label(text)

    def set_total_cells(self, total: int) -> None:
        """MQTT(ERUT)가 보낸 열 수 × 행 수(전체 셀 수)를 상단 타일에 반영한다.

        "사이클 요약"을 뺀 뒤로는 "현재 구간" 타일의 "/ 전체" 자리가 이 값을
        보여 준다.
        """
        self.segment_total.setText(f"/ {total}")

    def _hero_box(self, label: str, value: QLabel,
                  suffix: str = "") -> tuple[QFrame, QLabel | None]:
        """대시보드 상단에서 재사용할 요약 카드를 만든다.

        접미사("/ 12")도 돌려준다 — 격자 크기가 바뀌면 갱신해야 하는데,
        예전에는 만들어만 두고 잡아 두지 않아 12·6 이 그대로 굳어 있었다.
        """
        frame = QFrame()
        frame.setObjectName("Surface")
        layout = QVBoxLayout(frame)
        layout.setContentsMargins(16, 8, 16, 8)
        title = QLabel(label)
        title.setObjectName("MetricLabel")
        line = QHBoxLayout()
        line.setSpacing(8)
        line.addWidget(value)
        suffix_label = None
        if suffix:
            suffix_label = FitLabel(suffix, base_px=22, min_px=11)
            suffix_label.setObjectName("HeroSuffix")
            line.addWidget(suffix_label)
        line.addStretch()
        layout.addWidget(title)
        layout.addLayout(line)
        return frame, suffix_label

    def update_snapshot(self, snapshot: AppSnapshot) -> None:
        """하나의 일관된 상태 스냅샷을 대시보드 전체에 반영한다."""
        cycle = snapshot.cycle
        self.segment_label.setText(f"{cycle.current_segment:02d}")
        self.progress_label.setText(f"{cycle.progress_percent} %")
        self.phase_label.setText(cycle.phase.value)
        self.orbit_view.set_state(cycle)

        # 일반 검사 순서 안에서는 다음 단계가 순환한다. 완료나 대기처럼
        # 순서 밖의 상태는 별도의 문구를 명시해야 한다.
        if cycle.phase in self._phase_order:
            index = self._phase_order.index(cycle.phase)
            next_phase = self._phase_order[(index + 1) % len(self._phase_order)].value
        elif cycle.phase is CyclePhase.COMPLETE:
            next_phase = "사이클 종료"
        else:
            next_phase = "정지·고정"
        for step, phase in zip(self.steps, self._phase_order):
            step.set_active(cycle.phase is phase)

        self.start_button.setText("새 검사 시작" if cycle.phase is CyclePhase.COMPLETE else "검사 시작")
        self.start_button.setEnabled(not cycle.running or cycle.paused)
        self._cycle_pause_state = (cycle.running, cycle.paused)
        override = getattr(self, "_pause_override", None)
        if override is None:
            self.pause_button.setEnabled(cycle.running)
            self.pause_button.setText("재개" if cycle.paused else "일시정지")
        else:
            self._apply_pause_override(override)

    def set_pause_override(self, paused: bool | None) -> None:
        """캘리브레이션(계측) 중에는 일시정지 · 재개 버튼이 차량을 맡는다(2026-11-12).

        None 이면 검사 순서(사이클) 상태를 따른다. False 면 「일시정지」, True 면 「재개」로 켠다.
        """
        self._pause_override = paused
        if paused is not None:
            self._apply_pause_override(paused)
            return
        # 검사 순서(사이클)의 마지막 상태로 되돌린다.
        running, cycle_paused = getattr(self, "_cycle_pause_state", (False, False))
        self.pause_button.setEnabled(running)
        self.pause_button.setText("재개" if cycle_paused else "일시정지")

    def _apply_pause_override(self, paused: bool) -> None:
        self.pause_button.setEnabled(True)
        self.pause_button.setText("재개" if paused else "일시정지")

    def set_current_mode(self, text: str) -> None:
        """지금 운전 모드(슬롯 번호 · 이름). 빈 글자면 「없음」."""
        self.mode_label.setText(text or "없음 — 설정 / 로그 › 운전 모드 저장에서 불러오세요")

    def show_activity(self, message: str) -> None:
        """서비스 또는 시뮬레이터의 최근 활동 메시지를 표시한다. 안 풀린 장애는 그 아래 빨강으로 남는다."""
        self.activity_label.setText(message)
        self._render_notice_history()
        self.activity_shown.emit(message)
