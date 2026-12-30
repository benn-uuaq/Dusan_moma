"""보조 운영 화면과 공통 설정 폼을 제공한다."""

from __future__ import annotations

import math

import json
import os
import re
from datetime import datetime

from PyQt6.QtCore import QEvent, QTimer, Qt, pyqtSignal
from PyQt6.QtWidgets import (
    QMessageBox,
    QAbstractItemView, QCheckBox, QComboBox, QFormLayout, QFrame, QGridLayout,
    QHBoxLayout, QLabel, QListWidget, QProgressBar, QPushButton,
    QScrollArea, QTableWidget, QTableWidgetItem, QVBoxLayout,
    QWidget,
)

from smr_operator_ui.components import MetricRow
from smr_operator_ui.folder_picker import FolderPathEdit
from smr_operator_ui.services.scan_height import (
    DEFAULT_BASE_HEIGHT_MM, DEFAULT_EOAT_CENTER_MM, DEFAULT_TOP_PROBE_MM, DEFAULT_TOP_SCAN_MM,
)
from smr_operator_ui.keypad import (
    TouchComboBox, TouchDoubleSpinBox, TouchLineEdit, TouchSpinBox,
)


def load_plc_signals(path: str | None = None) -> list[dict]:
    """PLC 신호 목록을 설정 파일에서 읽는다.

    신호가 늘어나도 코드를 고치지 않도록 목록을 밖으로 뺐다. 파일이 없거나
    형식이 어긋나면 빈 목록을 돌려주고 화면은 그대로 뜬다.
    """
    if path is None:
        path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                            "config", "plc_io.json")
    try:
        with open(path, encoding="utf-8") as handle:
            return list(json.load(handle).get("signals", []))
    except (OSError, ValueError):
        return []


class BaseScreen(QWidget):
    """제목, 본문, 이전 화면 요청을 제공하는 공통 보조 화면 틀."""

    navigate = pyqtSignal(str)
    back_requested = pyqtSignal()

    def __init__(self, title: str, subtitle: str = "", parent=None) -> None:
        super().__init__(parent)
        # 화면 전체를 스크롤 영역에 담는다(2026-12-03) — 좌우 · 상하 모두 필요할 때 막대가 생긴다.
        # 예전에는 화면이 창보다 크면(Cobot 조그 최소 폭 ≈ 1050 px, 화면 비율이 다른 현장 PC, 긴 PLC
        # 메시지) 창이 모니터 밖으로 넘치거나 오른쪽 · 아래가 그대로 잘렸다. 내용 레이아웃은 그대로
        # self.body 다 — 하위 화면은 바뀌는 것이 없다.
        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)
        outer.setSpacing(0)
        self.page_scroll = QScrollArea()
        self.page_scroll.setObjectName("PageScroll")
        self.page_scroll.setWidgetResizable(True)
        self.page_scroll.setFrameShape(QFrame.Shape.NoFrame)
        self.page_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAsNeeded)
        self.page_scroll.setVerticalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAsNeeded)
        self.page = QWidget()
        self.page.setObjectName("PageContent")
        self.page_scroll.setWidget(self.page)
        outer.addWidget(self.page_scroll)
        self.body = QVBoxLayout(self.page)
        self.body.setContentsMargins(24, 16, 24, 18)
        self.body.setSpacing(12)
        head = QHBoxLayout()
        title_box = QVBoxLayout()
        heading = QLabel(title); heading.setObjectName("HeroValue")
        title_box.addWidget(heading)
        if subtitle:
            sub = QLabel(subtitle); sub.setObjectName("Muted")
            # 부제는 한 줄로 쓰기엔 긴 안내문이 많다. wordWrap이 없으면
            # "이전" 버튼과 여백에 밀려 오른쪽이 그대로 잘렸다(예: Cobot
            # 설정 화면 부제).
            sub.setWordWrap(True)
            title_box.addWidget(sub)
        # 부제를 좁은 칸에 두면 3줄로 접혀 본문 높이를 잡아먹는다. 남는
        # 가로를 쓰게 해서 한 줄로 눕힌다.
        head.addLayout(title_box, 1)
        back = QPushButton("이전")
        back.setObjectName("BackButton")
        back.clicked.connect(self.back_requested.emit)
        head.addWidget(back)
        self.body.addLayout(head)

    def surface(self, title: str) -> tuple[QFrame, QVBoxLayout]:
        """스타일이 적용된 내용 카드를 만들고 내부 레이아웃을 반환한다."""
        frame = QFrame(); frame.setObjectName("Surface")
        layout = QVBoxLayout(frame); layout.setContentsMargins(16, 12, 16, 12); layout.setSpacing(9)
        label = QLabel(title); label.setObjectName("SectionTitle"); layout.addWidget(label)
        return frame, layout


class ManualScreen(BaseScreen):
    """차량(AMR·리프트·아웃트리거) 수동 제어 — 주행 · 아웃트리거 · 리프트 모두 ManualCommand.

    조그(전진·후진·회전)는 **누르는 동안만** 움직인다. 누르고 있으면 REPEAT_MS 마다
    같은 명령을 다시 보내고, 떼면 "명령 없음"을 보낸다 — 떼는 신호를 놓쳐도 차량이
    계속 가지 않게(차량 쪽 deadman). 아웃트리거는 균형 때문에 **전체로만** 내리고(고정)
    올린다(해제) — 개별 버튼은 뺐다(2026-11-19). 리프트는 입력한 높이로 — 앱이
    ManualCommand(cmd_mv_lift · lift_height)로 보내고 속도는 PLC 가 정한다(AGV 판 2026-11-20).
    차량 위치(odometry)는 「위치 다시 맞추기」로 x · y · yaw 를 넣어 맞춘다(ResetOdometry).

    화면은 명령만 알린다(manual_requested / lift_requested / odometry_reset_requested /
    stop_requested / reset_requested).
    앱이 차량 제어가 'ROS 차량 노드'이고 상태가 들어올 때만 버튼을 연다.
    버튼은 잠그지 않는다(2026-12-09) — 누를 때 앱의 `blocker(kind)` 로 묻고, 안 되면 보내지 않고
    `refused` 로 까닭을 알린다(앱이 팝업으로 안내). kind: drive · lift · outrigger_set · outrigger_release · pose · init.
    set_interlock 은 안내 줄과, 조그 중 인터락이 걸리면 조그를 놓는 데만 쓴다.
    """

    manual_requested = pyqtSignal(dict)
    #: 리프트 목표 높이 [m] — 앱이 ManualCommand(cmd_mv_lift 1, lift_height)로 보낸다.
    lift_requested = pyqtSignal(float)
    #: 차량 위치 다시 맞추기 (x m, y m, yaw rad) — 앱이 ResetOdometry 로 보낸다(2026-11-20).
    odometry_reset_requested = pyqtSignal(float, float, float)
    stop_requested = pyqtSignal()
    reset_requested = pyqtSignal()
    #: 누른 동작을 보내지 않았다 — 까닭(앱이 팝업으로 안내한다, 2026-12-09).
    refused = pyqtSignal(str)

    REPEAT_MS = 200

    def __init__(self) -> None:
        super().__init__("수동 제어", "차량 담당자의 제어 노드로 AMR·리프트·아웃트리거를 움직입니다. 조그는 누르는 동안만 움직입니다.")
        self._held: dict | None = None
        self._enabled = False
        self._interlock = False
        self._interlock_reason = ""
        self._auto_lock = False              # PLC 자동 모드 — 수동 버튼을 잠근다(2026-12-23)
        # 리프트만 따로 잠근다(2026-11-26) — 팔이 받침대 위면 주행은 되지만 리프트는 안 된다.
        self._lift_interlock = False
        self._lift_interlock_reason = ""
        #: 누를 때 묻는 거절 까닭 — 앱이 바꿔 넣는다(모드 · 로봇 자세). 기본은 set_interlock 으로 받은 까닭.
        self.blocker = self._interlock_block
        self.confirm = lambda text: QMessageBox.question(
            self, "차량 수동 제어 확인", text,
            QMessageBox.StandardButton.Yes | QMessageBox.StandardButton.No,
            QMessageBox.StandardButton.No) == QMessageBox.StandardButton.Yes
        self._repeat = QTimer(self)
        self._repeat.setInterval(self.REPEAT_MS)
        self._repeat.timeout.connect(self._resend_held)

        page = QWidget()
        grid = QGridLayout(page); grid.setSpacing(12); grid.setContentsMargins(0, 0, 0, 0)

        amr, a = self.surface("AMR 조그")
        pad = QGridLayout(); pad.setSpacing(8)
        self.jog_buttons: dict[str, QPushButton] = {}
        for text, key, r, c in (("전진", "cmd_mv_fwd", 0, 1), ("좌회전", "cmd_trn_left", 1, 0),
                                ("우회전", "cmd_trn_right", 1, 2), ("후진", "cmd_mv_rear", 2, 1)):
            b = QPushButton(text); b.setMinimumSize(88, 64)
            b.pressed.connect(lambda k=key: self._hold({k: True}))
            b.released.connect(self._release)
            self.jog_buttons[key] = b
            pad.addWidget(b, r, c)
        # 조그는 누르는 동안만 움직여 「정지」가 따로 없다(2026-11-24 — 정지는 리프트 카드로 옮겼다).
        # 제목은 카드 위에 붙이고(리프트 카드와 같게) 십자 버튼은 남는 자리 가운데에
        # 둔다. 예전에는 남는 높이를 제목이 받아 제목이 카드 가운데에 떠 있었고,
        # 버튼 묶음은 왼쪽 아래로 몰려 있었다(2026-11-03).
        pad_row = QHBoxLayout()
        pad_row.addStretch(1); pad_row.addLayout(pad); pad_row.addStretch(1)
        a.addStretch(1)
        a.addLayout(pad_row)
        a.addStretch(1)
        grid.addWidget(amr, 0, 0)

        lift, l = self.surface("리프트")
        self.lift_value = QLabel("- mm"); self.lift_value.setObjectName("HeroValue")
        l.addWidget(QLabel("현재 높이")); l.addWidget(self.lift_value)
        row = QHBoxLayout()
        self.lift_target = spin(0, 0, 3000); self.lift_target.setSuffix(" mm")
        self.lift_button = QPushButton("이 높이로 이동")
        self.lift_button.clicked.connect(self._move_lift)
        row.addWidget(self.lift_target, 1); row.addWidget(self.lift_button)
        l.addLayout(row)
        # 정지(2026-11-24) — RobotControl STOP. AGV 노드가 리프트를 그 자리 높이에 붙잡는다(halt_lift).
        # (올리기 · 내리기 버튼은 같은 날 뺐다 — 높이를 넣고 「이 높이로 이동」만 쓴다.)
        self.stop_button = QPushButton("정지"); self.stop_button.setObjectName("DangerButton")
        self.stop_button.setMinimumHeight(56)
        self.stop_button.clicked.connect(self._stop)
        l.addWidget(self.stop_button)
        # 리프트 초기화(2026-12-16) — ManualCommand(cmd_init = 1) → PLC DM105. 코봇 수동 모드에서만 한다(2026-12-23
        # 사용자, 앱 _manual_blocker). 예전 「원점/초기화」(차량 상태 카드)를 여기로 옮겼다.
        self.init_button = QPushButton("리프트 초기화")
        self.init_button.setMinimumHeight(48)
        self.init_button.clicked.connect(self._init)
        l.addWidget(self.init_button)
        note = QLabel("아웃트리거 고정 상태에서만 움직입니다. 초기화는 코봇 수동 모드 · 리프트 0 mm 이하 · 아웃트리거 고정 · 로봇 팔 홈일 때만 됩니다(위아래로 5 cm 쯤 움직임).")
        note.setObjectName("Muted"); note.setWordWrap(True)
        l.addWidget(note)
        l.addStretch()
        grid.addWidget(lift, 0, 1)

        out, o = self.surface("아웃트리거")
        sets = QHBoxLayout()
        self.outrigger_set_button = QPushButton("전체 내리기 (고정)")
        self.outrigger_release_button = QPushButton("전체 올리기 (해제)")
        for b in (self.outrigger_set_button, self.outrigger_release_button):
            b.setMinimumHeight(56)
        self.outrigger_set_button.clicked.connect(lambda: self._outrigger(2))
        self.outrigger_release_button.clicked.connect(lambda: self._outrigger(1))
        sets.addWidget(self.outrigger_set_button); sets.addWidget(self.outrigger_release_button)
        o.addLayout(sets)
        # 홀드 확인 램프(2026-11-24) — 차량 상태의 hold(SET · RELEASE) · state(HOLD).
        hold_row = QHBoxLayout(); hold_row.setSpacing(8)
        self.hold_lamp = QLabel(); self.hold_lamp.setFixedSize(22, 22)
        self.hold_text = QLabel("")
        hold_row.addWidget(QLabel("홀드 확인")); hold_row.addWidget(self.hold_lamp); hold_row.addWidget(self.hold_text, 1)
        o.addLayout(hold_row)
        self._plc_mode = -1                  # PLC 모드(DM001) — 자동(2)이면 램프가 HOLD 까지 본다
        self._hold_status: dict | None = None
        self.set_hold_lamp(None)
        out_note = QLabel("세 개를 함께 내리고 올립니다.")
        out_note.setObjectName("Muted"); out_note.setWordWrap(True)
        o.addWidget(out_note)
        grid.addWidget(out, 1, 0, 1, 2)

        status, st = self.surface("차량 상태")
        self.status_blocks: dict[str, StatusBlock] = {}
        sg = QGridLayout(); sg.setSpacing(6)
        for index, (key, label) in enumerate((
                ("state", "상태"), ("hold", "아웃트리거"), ("error", "오류"), ("job_id", "작업 ID"),
                ("dist", "이동 / 목표"), ("speed", "속도"), ("sensors", "센서 1 / 2"), ("position", "위치 x / y / yaw"))):
            block = StatusBlock(label)
            self.status_blocks[key] = block
            sg.addWidget(block, index // 2, index % 2)
        st.addLayout(sg)
        tools = QHBoxLayout()
        self.reset_button = QPushButton("오류 리셋")
        self.reset_button.clicked.connect(self.reset_requested)
        tools.addWidget(self.reset_button)
        st.addStretch()
        st.addLayout(tools)
        # 차량 위치 다시 맞추기(ResetOdometry, AGV 판 2026-11-20) — 위 「위치 x / y / yaw」를 이 값으로.
        pose_title = QLabel("위치 다시 맞추기 (x · y · yaw)"); pose_title.setObjectName("Muted")
        st.addWidget(pose_title)
        pose = QHBoxLayout(); pose.setSpacing(6)
        self.pose_inputs: dict[str, TouchDoubleSpinBox] = {}
        for key, suffix, lo, hi, decimals in (("x", " m", -9999, 9999, 3), ("y", " m", -9999, 9999, 3),
                                              ("yaw", " °", -180, 180, 1)):
            box = TouchDoubleSpinBox(); box.setRange(lo, hi); box.setDecimals(decimals)
            box.setSuffix(suffix); box.setValue(0.0)
            self.pose_inputs[key] = box
            pose.addWidget(box, 1)
        st.addLayout(pose)
        self.pose_button = QPushButton("위치 다시 맞추기")
        self.pose_button.clicked.connect(self._reset_odometry)
        st.addWidget(self.pose_button)
        grid.addWidget(status, 0, 2, 2, 1)
        grid.setColumnStretch(0, 3); grid.setColumnStretch(1, 3); grid.setColumnStretch(2, 3)

        scroll = QScrollArea()
        scroll.setObjectName("SettingsScroll")
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAsNeeded)
        scroll.setWidget(page)
        self.body.addWidget(scroll, 1)

        self.notice = QLabel("")
        self.notice.setObjectName("StatusWarn"); self.notice.setWordWrap(True)
        self.body.addWidget(self.notice)
        # 마지막 명령 결과 — 차량이 거절하면 까닭을 한글로(2026-11-24, 예: PLC 가 자동 모드).
        self.result_label = QLabel("")
        self.result_label.setObjectName("StatusDanger"); self.result_label.setWordWrap(True)
        self.result_label.setVisible(False)
        self.body.addWidget(self.result_label)
        self.set_available(False, "차량 제어가 '더미'입니다 — 연결 설정에서 'ROS 차량 노드'로 바꾸면 쓸 수 있습니다.")

    def show_result(self, text: str) -> None:
        """차량이 거절한 까닭(빈 글자면 숨긴다)."""
        self.result_label.setText(text)
        self.result_label.setVisible(bool(text))

    # ---- 상태 --------------------------------------------------------------
    def set_available(self, on: bool, reason: str = "") -> None:
        """차량에 명령을 보낼 수 있는지(ROS 차량 노드 + 상태 수신)."""
        self._enabled = bool(on)
        self._refresh_enabled(reason)

    def set_interlock(self, on: bool, reason: str = "", lift_reason: str | None = None) -> None:
        """로봇이 동작 중이거나 홈을 벗어나 있으면 주행·리프트를 잠근다.

        `reason` 은 왜 잠겼는지다(예: "로봇이 홈 위치가 아님"). 안 주면
        기본 문구를 쓴다. `lift_reason` 이 있으면 리프트만 따로 잠근다 — 팔이 받침대 위면
        주행 · 아웃트리거 해제는 되지만 리프트는 안 된다(2026-11-26). 안 주면 주행과 같다.
        """
        self._interlock = bool(on)
        self._interlock_reason = reason
        if lift_reason is None:
            lift_reason = reason if on else ""
        self._lift_interlock = bool(on) or bool(lift_reason)
        self._lift_interlock_reason = lift_reason or reason
        self._refresh_enabled()

    def set_auto_lock(self, on: bool) -> None:
        """차량 PLC 가 자동 모드다 — 「정지」만 남기고 수동 버튼을 모두 잠근다(2026-12-23 사용자)."""
        if bool(on) != self._auto_lock:
            self._auto_lock = bool(on)
            self._refresh_enabled()

    def _refresh_enabled(self, reason: str = "") -> None:
        # 차량에 보낼 수 있으면 다 연다 — 안 되는 것은 누를 때 거절 · 안내(2026-12-09). 자동 모드만 잠근다(2026-12-23).
        for b in (*self.jog_buttons.values(), self.outrigger_release_button, self.pose_button, self.lift_button,
                  self.outrigger_set_button, self.reset_button, self.init_button):
            b.setEnabled(self._enabled and not self._auto_lock)
        self.stop_button.setEnabled(self._enabled)
        if (not self._enabled or self._interlock or self._auto_lock) and self._held is not None:
            self._release()                     # 조그 중에 로봇이 움직이기 시작했다 — 놓는다
        if not self._enabled:
            self.set_hold_lamp(None)
            self.notice.setText(reason or "차량 상태가 들어오지 않습니다 — 차량 제어 노드를 확인하세요.")
        elif self._auto_lock:
            self.notice.setText("차량이 자동 모드라 수동 버튼을 잠갔습니다(「정지」만 됩니다) — 쓰려면 차량 조작반에서 "
                                "「코봇 수동」이나 「주행 수동」으로 바꾸세요.")
        elif self._interlock:
            why = getattr(self, "_interlock_reason", "") or "로봇이 동작 중입니다"
            self.notice.setText(
                f"안전 인터락 — {why}. 지금은 주행 · 아웃트리거 해제 · 리프트 이동을 거절합니다.")
        elif self._lift_interlock:
            why = self._lift_interlock_reason or "로봇이 홈 위치에 있지 않습니다"
            self.notice.setText(
                f"안전 인터락 — {why}. 지금은 리프트 이동을 거절합니다(0 아래로 처진 리프트를 0 mm 로 올리는 것은 됩니다) — "
                "「로봇 홈」으로 팔을 받침대에서 되돌린 뒤 움직이세요.")
        else:
            self.notice.setText("")
        # 할 말이 없으면 줄을 숨겨 화면 높이를 돌려준다.
        self.notice.setVisible(bool(self.notice.text()))

    def set_status(self, status: dict) -> None:
        b = self.status_blocks
        b["state"].set_value(status.get("state", "-") or "-")
        b["hold"].set_value({"SET": "고정", "RELEASE": "해제"}.get(status.get("hold"), status.get("hold") or "-"))
        code = int(status.get("error_code", 0) or 0)
        message = str(status.get("error_msg", "") or "")
        # error_msg 는 「번호 이름 — 상세」로 온다 — 번호가 이미 앞에 있으면 두 번 쓰지 않는다.
        b["error"].set_value("정상" if code == 0 else
                             message if message.startswith(str(code)) else f"{code} {message}".strip())
        b["job_id"].set_value(status.get("job_id") or "-")
        b["dist"].set_value(f"{status.get('mv_dist', 0.0):.3f} / {status.get('set_dist', 0.0):.3f} m")
        b["speed"].set_value(f"{status.get('speed', 0.0):.2f} m/s")
        b["sensors"].set_value(f"{status.get('sen1_dist', 0.0):.3f} / {status.get('sen2_dist', 0.0):.3f} m")
        # AGV 노드는 x · y · yaw 를 다 낸다 — y 도 보인다(2026-12-01).
        b["position"].set_value(f"{status.get('x', 0.0):.3f} / {status.get('y', 0.0):.3f} m / "
                                f"{status.get('yaw', 0.0):.2f} rad")
        self.lift_value.setText(f"{status.get('lift_h', 0.0) * 1000:,.0f} mm")
        self.set_hold_lamp(status)

    # ---- 명령 --------------------------------------------------------------
    def _interlock_block(self, kind: str) -> str:
        """기본 거절 까닭 — set_interlock 으로 받은 것. 앱은 blocker 를 자기 판단으로 바꿔 넣는다."""
        if kind in ("drive", "outrigger_release", "pose") and self._interlock:
            return self._interlock_reason or "로봇이 동작 중입니다"
        if kind == "lift" and self._lift_interlock:
            return self._lift_interlock_reason or "로봇이 홈 위치에 있지 않습니다"
        return ""

    def _allowed(self, kind: str) -> bool:
        """보내도 되는가 — 안 되면 까닭을 refused 로 알리고 결과 줄에도 남긴다."""
        if not self._enabled:
            return False
        reason = self.blocker(kind)
        if reason:
            self.show_result(f"거절 — {reason}")
            self.refused.emit(reason)
            return False
        return True

    def _send(self, fields: dict) -> None:
        if self._enabled:
            self.manual_requested.emit(dict(fields))

    def _outrigger(self, value: int) -> None:
        """2 = 전체 내리기(고정), 1 = 전체 올리기(해제)."""
        if self._allowed("outrigger_set" if value == 2 else "outrigger_release"):
            self._send({"cmd_outrg_set": value})

    def _hold(self, fields: dict) -> None:
        if not self._allowed("drive"):
            return
        self._held = dict(fields)
        self._send(self._held)
        self._repeat.start()

    def _resend_held(self) -> None:
        if self._held is not None:
            self._send(self._held)

    def _release(self) -> None:
        self._repeat.stop()
        if self._held is not None:
            self._held = None
            self._send({})                      # 명령 없음 = 멈춤

    def _stop(self) -> None:
        self._release()
        self.stop_requested.emit()

    def _move_lift(self) -> None:
        if self._allowed("lift"):
            self.lift_requested.emit(self.lift_target.value() / 1000.0)

    #: 홀드 램프 색 — 켜짐(고정) · 꺼짐(해제) · 모름.
    HOLD_LAMP_COLORS = {"on": "#198754", "warn": "#F5A000", "off": "#9AA5B1", "unknown": "#D5DBE1"}

    def set_plc_mode(self, mode: int) -> None:
        """PLC 모드가 바뀌었다 — 홀드 램프를 다시 그린다(자동 모드에서만 HOLD 를 따진다)."""
        self._plc_mode = int(mode)
        self.set_hold_lamp(self._hold_status)

    def set_hold_lamp(self, status: dict | None) -> None:
        """아웃트리거 홀드 확인 램프 — hold SET 이면 켠다(state HOLD 면 「HOLD」까지 적는다).

        자동 모드인데 HOLD 가 아니면(아웃트리거만 내려감) 주황으로 띄운다(2026-12-10 현장 — 차량이 HOLD 에서
        STOP 으로 떨어졌는데 램프는 초록 「고정됨」이라 HOLD 로 알았고, 리셋 뒤 리프트가 거절됐다). 자동 모드
        리프트는 HOLD 에서만 움직이고, 아웃트리거가 내려가 있으면 출발도 안 된다.
        """
        self._hold_status = status
        hold = (status or {}).get("hold")
        state = (status or {}).get("state")
        tip = ""
        if hold == "SET" and state != "HOLD" and self._plc_mode == 2:
            kind, text = "warn", f"아웃트리거 내려감 · 리프트 대기 아님({state or '?'})"
            tip = ("로봇 작업은 됩니다. 리프트를 옮길 때는 RCS 가 차량을 다시 고정합니다(리프트 0 mm 일 때). "
                   "리프트가 올라가 있으면 차량 조작반을 수동으로 바꿔 리프트를 내린 뒤 자동으로 돌리세요.")
        elif hold == "SET":
            kind, text = "on", "고정됨" + (" — HOLD" if state == "HOLD" else "")
        elif hold == "RELEASE":
            kind, text = "off", "해제됨"
        else:
            kind, text = "unknown", "모름 — 차량 상태가 안 옵니다"
        color = self.HOLD_LAMP_COLORS[kind]
        self.hold_lamp.setStyleSheet(f"background: {color}; border-radius: 11px; border: 1px solid #6B7785;")
        self.hold_lamp.setProperty("lamp", kind)
        self.hold_text.setText(text)
        self.hold_text.setToolTip(tip)
        self.hold_lamp.setToolTip(tip)

    def _init(self) -> None:
        """리프트 초기화 — 앱의 blocker("init")가 리프트 0 이하 · 아웃트리거 고정 · 로봇 홈을 먼저 본다."""
        if not self._allowed("init"):
            return
        if self.confirm("리프트 초기화를 보냅니다. 리프트가 위아래로 5 cm 쯤 움직이며 0 mm 기준을 다시 잡습니다.\n\n"
                        f"지금 리프트 {self.lift_value.text()} — 리프트 주변을 확인하세요. 보낼까요?"):
            self._send({"cmd_init": 1})

    def _reset_odometry(self) -> None:
        """입력한 x · y [m] · yaw [°] 로 차량 위치를 다시 맞춘다 — 보내는 값은 rad."""
        if not self._allowed("pose"):
            return
        x, y, yaw_deg = (self.pose_inputs[k].value() for k in ("x", "y", "yaw"))
        if self.confirm(f"차량 위치를 x {x:.3f} m · y {y:.3f} m · yaw {yaw_deg:.1f}° 로 다시 맞춥니다."):
            self.odometry_reset_requested.emit(float(x), float(y), math.radians(yaw_deg))


class StatusBlock(QWidget):
    """항목명 아래에 값을 두는 좁은 상태 표시 블록.

    `MetricRow`는 항목명과 값을 한 줄에 놓아 값이 길면 항목명을 덮는다.
    상태 문구는 길어질 수 있으므로 여기서는 두 줄로 나눈다.
    """

    def __init__(self, label: str, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        layout=QVBoxLayout(self); layout.setContentsMargins(0,0,0,0); layout.setSpacing(2)
        name=QLabel(label); name.setObjectName("MetricLabel")
        self.value_label=QLabel("-"); self.value_label.setObjectName("MetricValue")
        layout.addWidget(name); layout.addWidget(self.value_label)

    def set_value(self, value: str) -> None:
        self.value_label.setText(value)


class CobotManualScreen(BaseScreen):
    """엘리트 협동로봇의 연결, 전원, 프로그램 제어와 상태를 다루는 화면.

    화면은 장비를 직접 호출하지 않고 `command_requested`로 요청만 알린다.
    실제 통신 연결 시 이 시그널을 Dashboard 명령이나 ROS 2 서비스에 잇는다.
    """

    command_requested = pyqtSignal(str)
    # 알람 목록에 올라간 알람. 운영 기록(알람이벤트)이 받아 적는다.
    #: (글, 번호) — 번호는 docs/RCS_알람_목록 의 코드(없으면 빈 글자).
    alarm_added = pyqtSignal(str, str)

    # 버튼 문구와 명령 키를 함께 둔다. 명령 키는 robot_control_node가 제공하는
    # robot/dashboard/* 서비스 이름과 일치시켜 이후 연결을 단순하게 만든다.
    _POWER = (("전원 ON", "power_on"), ("전원 OFF", "power_off"), ("브레이크 해제", "brake_release"))
    _PROGRAM = (("재생", "play"), ("일시정지", "pause"), ("정지", "stop"),
                ("그리퍼 부착", "attach_gripper"))
    # 홈 이동은 메인 화면에 있다. 조립 위치 이동(홀더·EOAT 탈착)은 없앴다(2026-12-03) —
    # 홀더는 홈이나 받침대(파킹) 위치에서도 충분히 바꿀 수 있다.

    # 알람은 계속 쌓이므로 표시 개수를 제한한다.
    MAX_ALARMS = 50

    # TCP 자세를 구성하는 6개 성분. 위치와 회전 성분의 단위가 서로 다르므로
    # 표시 순서와 단위를 이 한 곳에서만 정의한다.
    _POSE_AXES = (
        ("x", "mm"), ("y", "mm"), ("z", "mm"),
        ("rx", "mrad"), ("ry", "mrad"), ("rz", "mrad"),
    )

    def __init__(self) -> None:
        super().__init__("Cobot 수동 제어", "점검 모드에서만 사용합니다. 검사 사이클 진행 중에는 사용하지 마십시오.")
        # 720 px 높이 안에서 카드가 서로 밀리지 않도록 조작부는 4열 격자에
        # 담고, TCP 6개 성분은 아래쪽 영역 전체를 사용한다.
        top=QGridLayout(); top.setSpacing(12); self.body.addLayout(top,3)

        conn,c=self.surface("연결")
        self.endpoint_label=QLabel(); self.endpoint_label.setObjectName("Muted"); c.addWidget(self.endpoint_label)
        self.connection_state=QLabel("● 연결 안 됨"); self.connection_state.setObjectName("StatusDanger"); c.addWidget(self.connection_state)
        # 연결/연결 해제는 "연결 설정" 화면 한 곳에서만 한다 — 화면마다 따로
        # 걸고 끊으면 지금 어디에 붙어 있는지 알 수 없어진다. 여기서는 상태만
        # 보여 주고, 조작은 그 화면으로 보낸다.
        goto=QPushButton("연결 설정"); goto.setMinimumHeight(52)
        goto.clicked.connect(lambda: self.navigate.emit("connection"))
        c.addWidget(goto)
        c.addStretch()
        top.addWidget(conn,0,0)

        power,p=self.surface("전원 · 브레이크")
        self.power_buttons: dict[str, QPushButton] = {}
        self.program_buttons: dict[str, QPushButton] = {}
        self._auto_lock = False              # 차량 PLC 자동 모드 — 「정지」만 남긴다(2026-12-23)
        self._brake_ok = True
        p.addLayout(self._button_row(self._POWER, self.power_buttons))
        # 전원 ON 뒤 로봇이 IDLE 이 될 때까지 기다렸다가 브레이크를 풀어야 한다.
        # 로봇 모드(레지스터 66)를 보고 지금 무엇을 누를 차례인지 바로 보여 준다.
        self.power_guide=QLabel(); self.power_guide.setWordWrap(True)
        p.addWidget(self.power_guide)
        p.addWidget(self._note("브레이크 해제 전 로봇 주변을 확인하십시오."))
        p.addStretch()
        top.addWidget(power,0,1)

        program,pg=self.surface("프로그램 제어")
        pg.addLayout(self._button_row(self._PROGRAM, self.program_buttons))
        pg.addWidget(self._note("정지는 프로그램을 처음으로 되돌립니다. 차량이 자동 모드면 정지만 됩니다. "
                                "그리퍼 부착은 홈에서 모재로 가 센서가 닿으면 멈춥니다."))
        pg.addStretch()
        # 이동 카드(조립 위치 이동)가 있던 넷째 열까지 쓴다 — 아래 로봇 상태 카드와 폭이 같다.
        top.addWidget(program,0,2,1,2)

        alarms,al=self.surface("알람")
        self.alarm_list=QListWidget(); self.alarm_list.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.alarm_list.setMinimumHeight(44)
        al.addWidget(self.alarm_list,1)
        # 알람 문구는 길어서 좁은 열에서는 읽을 수 없다. 아래 행을 상태와
        # 절반씩 나눠 쓴다.
        top.addWidget(alarms,1,0,1,2)

        status,s=self.surface("로봇 상태")
        self.metrics={
            "robot_mode": StatusBlock("로봇 모드"),
            "control_method": StatusBlock("제어 방식"),
            "operation_mode": StatusBlock("운전 모드"),
            # 작업 영역 전송이 막히는 조건이라(도는 중에는 안 보낸다)
            # 지금 어떤 상태로 보고되는지 늘 보이게 둔다.
            "task_state": StatusBlock("태스크 상태"),
        }
        # 세로로 쌓으면 아래 카드를 밀어내므로 세 항목을 가로로 배치한다.
        status_row=QHBoxLayout(); status_row.setSpacing(12)
        # 로봇 모드 값(CONFIRM_SAFETY 등)이 가장 길어 폭을 더 준다.
        # zip 은 짧은 쪽에서 끊긴다 — 항목을 늘리면 이 튜플도 같이 늘려야
        # 새 항목이 화면에서 통째로 빠지지 않는다.
        for row,stretch in zip(self.metrics.values(),(3,2,2,2)):
            status_row.addWidget(row,stretch)
        s.addLayout(status_row)
        s.addStretch()
        top.addWidget(status,1,2,1,2)
        # 버튼 수와 문구 길이가 열마다 다르므로 너비를 같게 나누지 않는다.
        for column,stretch in enumerate((3,4,4,2)):
            top.setColumnStretch(column,stretch)

        bottom=QHBoxLayout(); bottom.setSpacing(12); self.body.addLayout(bottom,2)
        self.tcp_rows=self._pose_card(bottom,"TCP 현재값")
        self.zero_rows=self._pose_card(bottom,"제로점 기준")

        self.activity_label=QLabel("장비에 연결되어 있지 않습니다. 화면 동작만 확인할 수 있습니다.")
        self.activity_label.setObjectName("Muted"); self.activity_label.setWordWrap(True)
        self.body.addWidget(self.activity_label)
        self._alarm_empty = True
        self.set_endpoint("192.168.227.134")
        self.set_alarms([])
        self.set_robot_mode(-1, "")

    def _note(self, text: str) -> QLabel:
        """카드 폭을 넘지 않도록 줄바꿈되는 안내 문구를 만든다."""
        label=QLabel(text); label.setObjectName("Muted"); label.setWordWrap(True)
        return label

    def _pose_card(self, parent: QHBoxLayout, title: str) -> dict[str, MetricRow]:
        """TCP 6개 성분을 개별 행으로 보여주는 카드를 만든다."""
        card,layout=self.surface(title)
        grid=QGridLayout(); grid.setSpacing(6); grid.setContentsMargins(0,0,0,0)
        rows: dict[str, MetricRow] = {}
        for index,(axis,unit) in enumerate(self._POSE_AXES):
            # 위치 성분과 회전 성분을 각각 한 줄에 두어 3열 2행으로 배치한다.
            row=MetricRow(f"{axis.upper()} ({unit})","-")
            rows[axis]=row
            grid.addWidget(row,index//3,index%3)
        for column in range(3):
            grid.setColumnStretch(column,1)
        layout.addLayout(grid)
        layout.addStretch()
        parent.addWidget(card,1)
        return rows

    def _button_row(self, items: tuple[tuple[str, str], ...],
                    keep: dict[str, QPushButton] | None = None) -> QHBoxLayout:
        """명령 버튼을 한 줄로 배치하고 눌림을 시그널로 전달한다."""
        row=QHBoxLayout()
        for text,command in items:
            button=QPushButton(text); button.setMinimumHeight(52)
            # 1024 폭에서는 네 칸의 최소 폭 합이 화면보다 커 「브레이크 해제」가
            # 잘렸다 — 이 화면의 명령 버튼은 좌우 여백을 줄인다(app.qss).
            button.setObjectName("CompactButton")
            if keep is not None:
                keep[command]=button
            # command를 기본 인자로 고정하지 않으면 모든 버튼이 반복문의
            # 마지막 명령만 전달하게 된다.
            button.clicked.connect(lambda _,key=command,label=text:self._request(key,label))
            row.addWidget(button)
        return row

    def _request(self, command: str, label: str) -> None:
        """명령 요청을 기록하고 상위 계층에 전달한다."""
        self.activity_label.setText(f"'{label}' 명령을 요청했습니다. (장비 미연결)")
        self.command_requested.emit(command)

    def set_endpoint(self, ip: str) -> None:
        """연결 설정 화면에서 지정한 대상 주소를 표시한다."""
        self.endpoint_label.setText(f"대상  {ip}")

    def set_connected(self, connected: bool) -> None:
        """세 채널 연결 여부를 화면 상단에 표시한다."""
        self.connection_state.setText("● 연결됨" if connected else "● 연결 안 됨")
        self.connection_state.setObjectName("StatusGood" if connected else "StatusDanger")
        self.connection_state.style().unpolish(self.connection_state)
        self.connection_state.style().polish(self.connection_state)

    #: 로봇 모드(레지스터 66)별 안내 — (문구, 색, 브레이크 해제 가능)
    #: 0 DISCONNECTED 1 CONFIRM_SAFETY 2 BOOTING 3 POWER_OFF 4 POWER_ON
    #: 5 IDLE 6 BACKDRIVE 7 RUNNING 8 UPDATING_FW 9 WAIT_CALIB
    _POWER_STEPS = {
        0: ("로봇 컨트롤러가 준비되지 않았습니다.", "StatusDanger", False),
        1: ("안전 설정 확인이 필요합니다 — 펜던트에서 확인하세요.", "StatusWarn", False),
        2: ("로봇 부팅 중… 잠시 기다리세요.", "StatusWarn", False),
        3: ("① 전원 OFF 상태 — [전원 ON]을 누르세요.", "StatusWarn", False),
        4: ("전원 켜는 중… IDLE 이 되면 브레이크를 해제할 수 있습니다.", "StatusWarn", False),
        5: ("② IDLE — 지금 [브레이크 해제]를 누르세요.", "StatusGood", True),
        6: ("백드라이브 모드입니다.", "StatusWarn", False),
        7: ("✔ 브레이크 해제됨 (RUNNING) — 준비 완료.", "StatusGood", False),
        8: ("펌웨어 업데이트 중입니다.", "StatusDanger", False),
        9: ("캘리브레이션 대기 중입니다.", "StatusWarn", False),
    }

    def set_robot_mode(self, code: int, name: str) -> None:
        """로봇 모드에 맞춰 전원·브레이크 안내와 브레이크 해제 버튼을 바꾼다.

        브레이크 해제는 **IDLE 일 때만** 누를 수 있다. 전원 ON 직후에는
        POWER_ON(전원 켜는 중)을 거쳐 IDLE 이 되는데, 그 전에 누르면 먹지
        않아 언제 눌러야 할지 알 수 없었다. 모드를 모르면(연결 전·읽기 실패)
        막지 않고 그렇다고만 알린다.
        """
        code = int(code)
        if code < 0:
            text, kind, brake = "로봇 모드를 모릅니다 — 연결을 확인하세요.", "Muted", True
        else:
            text, kind, brake = self._POWER_STEPS.get(
                code, (f"로봇 모드 {name or code}", "Muted", True))
        self.power_guide.setText(text)
        self.power_guide.setObjectName(kind)
        self.power_guide.style().unpolish(self.power_guide)
        self.power_guide.style().polish(self.power_guide)
        self._brake_ok = bool(brake)
        self._refresh_buttons()

    def set_auto_lock(self, on: bool) -> None:
        """차량 PLC 가 자동 모드다 — 「정지」만 남기고 수동 버튼을 모두 잠근다(2026-12-23 사용자)."""
        self._auto_lock = bool(on)
        self._refresh_buttons()

    def _refresh_buttons(self) -> None:
        for command, button in {**self.power_buttons, **self.program_buttons}.items():
            if command == "stop":
                continue
            button.setEnabled(not self._auto_lock and (command != "brake_release" or self._brake_ok))

    def apply_status(self, values: dict[str, str]) -> None:
        """robot/status/* 토픽에 대응하는 표시값을 갱신한다."""
        for key, row in self.metrics.items():
            if key in values:
                row.set_value(values[key])

    def apply_tcp(self, values: dict[str, str]) -> None:
        """현재 TCP 자세를 성분별로 표시한다. 키는 x, y, z, rx, ry, rz이다."""
        self._apply_pose(self.tcp_rows, values)

    def apply_zero_point(self, values: dict[str, str]) -> None:
        """제로점 기준 TCP 자세를 성분별로 표시한다."""
        self._apply_pose(self.zero_rows, values)

    def _apply_pose(self, rows: dict[str, MetricRow], values: dict[str, str]) -> None:
        """전달된 성분만 갱신하고 나머지는 이전 값을 유지한다."""
        for axis, row in rows.items():
            if axis in values:
                row.set_value(values[axis])

    def set_alarms(self, alarms: list[str]) -> None:
        """알람 목록 전체를 지정한 내용으로 교체한다."""
        self.alarm_list.clear()
        self._alarm_empty = not alarms
        self.alarm_list.addItems(alarms or ["활성 알람 없음"])

    def add_alarm(self, text: str, code: str = "") -> None:
        """수신한 알람을 최신 항목이 위에 오도록 추가한다 — 「시각  [번호] 글」."""
        if self._alarm_empty:
            # 비어 있음 안내 문구를 실제 알람과 섞이지 않게 먼저 지운다.
            self.alarm_list.clear()
            self._alarm_empty = False
        stamp = datetime.now().strftime("%H:%M:%S")
        label = f"[{code}] {text}" if code else text
        self.alarm_list.insertItem(0, f"{stamp}  {label}")
        while self.alarm_list.count() > self.MAX_ALARMS:
            self.alarm_list.takeItem(self.alarm_list.count() - 1)
        self.alarm_list.scrollToTop()
        self.alarm_added.emit(text, code)


class RunScreen(BaseScreen):
    """검사 계획과 사전 조건을 확인하는 화면."""

    def __init__(self) -> None:
        super().__init__("검사 실행", "검사 계획을 선택하고 사전 조건을 확인한 뒤 원주 사이클을 시작합니다.")
        row=QHBoxLayout(); self.body.addLayout(row,1)
        plan,p=self.surface("검사 계획")
        combo=TouchComboBox(); combo.addItems(["SMR Shell UT · 12구간", "교정 시편 · 4구간"]); p.addWidget(combo)
        p.addWidget(QLabel("대상: Ø 2.0 m\n시작 구간: 01\n회전 방향: 시계 방향\n구간당 검사 폭: 설정값 사용"))
        row.addWidget(plan,1)
        checks,c=self.surface("사전 조건")
        for text in ("비상정지 정상","AMR 정지","아웃트리거 접지","수평 허용 범위","Cobot 준비"):
            cb=QCheckBox(text); cb.setChecked(True); cb.setEnabled(False); c.addWidget(cb)
        row.addWidget(checks,1)
        action,ac=self.surface("실행")
        progress=QProgressBar(); progress.setValue(0); ac.addWidget(progress)
        ac.addWidget(QLabel("현재 구간 01 / 12\n상태: 대기\n예상 데이터 파일: SMR_20260716_001"))
        start=QPushButton("검사 사이클 시작"); start.setObjectName("PrimaryButton"); ac.addWidget(start)
        row.addWidget(action,1)


class SettingsMenuScreen(BaseScreen):
    """설정, 진단, 로그, 수동 제어 화면으로 이동하는 타일 메뉴."""

    #: 한 줄의 타일 수.
    COLUMNS = 3

    def __init__(self) -> None:
        super().__init__("설정 / 진단", "장비 설정과 운전 기록을 관리합니다.")
        self.setObjectName("SettingsScreen")
        grid=QGridLayout(); grid.setSpacing(14); self.body.addLayout(grid,1)
        items=(("manual","수동 제어","AMR·리프트·아웃트리거"),("cobot_manual","Cobot 수동 제어","연결·전원·프로그램 제어"),("scan_setup","스캔 작업 설정","시작 높이·로봇 베이스·홀더 치수"),("io","I/O 상태","로봇·PLC 입출력 진단"),("connection","연결 설정","협동로봇·PLC·ERUT"),("system","시스템 설정","장비·기록 위치·보존 기간"),("cobot","Cobot 설정","검사 작업 슬롯"),("vehicle","차량 설정","센서 거리·모재 거리·리프트·속도"),("tpac_bridge","TPAC 설정 / TCP 인코딩","로봇 값을 외부 Modbus로 중계"),("errors","오류 로그","활성 오류 해제·과거 기록"),("logs","로그 파일","기록 파일 보기·내보내기·삭제"),("modes","운전 모드 저장","작업 조건 묶음 저장·불러오기"))
        self.tiles: dict[str, QPushButton] = {}
        for i,(key,title,desc) in enumerate(items):
            # key를 기본 인자로 고정한다. 그렇지 않으면 모든 lambda가
            # 반복문의 마지막 key만 참조하게 된다.
            # 1024x768(4:3) 에서는 4열이면 타일이 좁아 설명이 잘린다 — 3열로 둔다.
            b=QPushButton(f"{title}\n{desc}"); b.setObjectName("SettingsTile"); self.tiles[key]=b; b.clicked.connect(lambda _,k=key:self.navigate.emit(k)); grid.addWidget(b,i//self.COLUMNS,i%self.COLUMNS)


class IOStatusScreen(BaseScreen):
    """로봇 밀착 센서와 차량 상태를 보는 모니터링 화면 — 조회만 한다(2026-11-12).

    조작(출력 켜고 끄기)은 수동 제어 · Cobot 수동 제어 화면에 있어 여기서는 뺐다. 목록은
    `config/plc_io.json` 에서 읽는다 — 항목이 늘어도 파일만 고친다. 신호마다 `bus` 가 값의 출처다:
    robot_config = 로봇 레지스터 1 비트(Config 입력 · 툴 입력), vehicle = 차량 제어 노드 상태(RobotStatus 칸),
    derived = RCS 가 판단한 값(로봇 안전정지).
    """

    COLUMNS = ("항목", "신호명", "방향", "값", "상태")

    def __init__(self, signals: list[dict] | None = None) -> None:
        super().__init__("I/O 상태",
                         "로봇 밀착 센서와 차량 상태를 조회만 합니다 — 조작은 수동 제어 화면에서 합니다. "
                         "툴 입력은 로봇 태스크가 도는 동안, 차량 값은 차량 제어 노드가 상태를 보내는 동안 "
                         "갱신됩니다.")
        self.signals = signals if signals is not None else load_plc_signals()

        table = QTableWidget(len(self.signals), len(self.COLUMNS))
        table.setHorizontalHeaderLabels(list(self.COLUMNS))
        table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        self.value_items: dict[str, QTableWidgetItem] = {}
        self.status_items: dict[str, QTableWidgetItem] = {}
        for row, signal in enumerate(self.signals):
            cells = (signal.get("address", ""), signal.get("name", ""),
                     signal.get("direction", ""), signal.get("value", ""),
                     signal.get("status", ""))
            for column, text in enumerate(cells):
                item = QTableWidgetItem(str(text)); table.setItem(row, column, item)
                if column == 3:
                    self.value_items[str(signal.get("address", ""))] = item
                if column == 4:
                    self.status_items[str(signal.get("address", ""))] = item
        header = table.horizontalHeader()
        table.resizeColumnsToContents()
        header.setStretchLastSection(False)
        header.setSectionResizeMode(1, header.ResizeMode.Stretch)
        header.setSectionResizeMode(3, header.ResizeMode.Stretch)
        # 상태 글자(수신 없음 · 칸 없음 등)가 잘리지 않게 내용에 맞춘다.
        for column in (0, 2, 4):
            header.setSectionResizeMode(column, header.ResizeMode.ResizeToContents)
        self.body.addWidget(table, 1)

    def set_bits(self, bus: str, direction: str, bits: int) -> None:
        """비트묶음 하나로 그 장비의 신호 값을 한꺼번에 갱신한다(로봇 툴 입력)."""
        for signal in self.signals:
            if signal.get("bus") != bus or signal.get("direction") != direction:
                continue
            bit = signal.get("bit")
            if bit is None:
                continue
            self.set_value(str(signal.get("address", "")),
                           "ON" if bits >> int(bit) & 1 else "OFF", "정상")

    def set_vehicle_status(self, status: dict | None) -> None:
        """차량 제어 노드 상태(RobotStatus 사전)를 목록에 옮긴다. None 이면 수신 없음."""
        for signal in self.signals:
            if signal.get("bus") != "vehicle":
                continue
            address = str(signal.get("address", ""))
            if status is None:
                self.set_value(address, "-", "수신 없음")
                continue
            value, state = self._vehicle_value(str(signal.get("field", "")), status)
            self.set_value(address, value, state)

    @staticmethod
    def _vehicle_value(field: str, status: dict) -> tuple[str, str]:
        """(값, 상태) 문자열. 차량이 아직 모르는 값이면 ("-", "모름")."""
        if field == "level":
            if "level_ok" in status:
                ok = bool(status["level_ok"])
                return ("맞음" if ok else "안 맞음"), ("정상" if ok else "확인")
            if "roll" in status and "pitch" in status:
                return (f"roll {math.degrees(float(status['roll'])):.2f}° · "
                        f"pitch {math.degrees(float(status['pitch'])):.2f}°"), "정상"
            return "-", "모름"
        if field == "state":
            state = str(status.get("state", "") or "-")
            code = int(status.get("error_code", 0) or 0)
            if code:
                return f"{state} · 오류 {code}", "오류"
            return state, ("오류" if state == "ERROR" else "정상")
        if field not in status:
            return "-", "모름"
        value = status[field]
        if field in ("estop", "obstacle_stop"):
            return ("ON" if value else "OFF"), ("정지" if value else "정상")
        if field == "hold":
            text = {"SET": "고정", "RELEASE": "해제"}.get(str(value), str(value) or "-")
            return text, "정상"
        if field in ("lift_h", "standoff_meas"):
            return f"{float(value) * 1000.0:,.0f} mm", "정상"
        if field == "battery_pct":
            charging = " · 충전 중" if status.get("charging") else ""
            return f"{int(value)} %{charging}", "정상"
        return str(value), "정상"

    def set_value(self, address: str, value: str, status: str | None = None) -> None:
        """한 항목의 값(과 상태)을 목록에 반영한다."""
        item = self.value_items.get(address)
        if item is not None:
            item.setText(value)
        if status is not None:
            state = self.status_items.get(address)
            if state is not None:
                state.setText(status)


class FormScreen(BaseScreen):
    """입력 위젯 값을 항목명 기준으로 직렬화하는 공통 설정 폼."""

    save_requested = pyqtSignal(str, dict)

    # 화면에 보일 짧은 이름. 항목명(= 저장 키)은 그대로 두고 표시만 줄인다 —
    # 구역 제목("협동로봇" 등) 아래에서는 접두어가 군더더기라 칸만 좁히고,
    # 저장된 설정과의 호환도 깨진다.
    DISPLAY_LABELS: dict[str, str] = {}

    def __init__(self,scope:str,title:str,subtitle:str,fields:list[tuple[str,QWidget|None]],columns:int=1) -> None:
        super().__init__(title,subtitle)
        self.settings_scope = scope
        self._fields: dict[str, QWidget] = {}
        self._saved_values: dict[str, object] = {}
        # 구역 제목 -> 그 구역 입력칸 폼. 하위 화면이 입력칸 아래에 버튼을 붙인다.
        self._section_forms: dict[str, QFormLayout] = {}
        self.setObjectName("SettingsScreen")
        surface,layout=self.surface("설정값")

        # 위젯이 없는 항목은 입력이 아니라 구역 제목이다. 구역을 기준으로
        # 항목을 묶어 두면 열 배치와 단일 폼 배치를 같은 정의로 처리할 수 있다.
        groups: list[tuple[str, list[tuple[str, QWidget]]]] = []
        for label,widget in fields:
            if widget is None:
                groups.append((label, []))
                continue
            if not groups:
                groups.append(("", []))
            groups[-1][1].append((label, widget))

        # 화면 높이는 720 px로 고정되어 있어 항목이 많으면 세로 한 줄로는
        # 넘친다. 구역을 열로 나누어 배치한다. 구역 하나(제목 + 입력칸 폼)를 위젯 하나로
        # 묶어 두고, 창 폭에 들어가는 만큼만 열을 쓴다(_reflow_columns, 2026-12-03).
        fields_area=QWidget()
        self._group_boxes: list[QWidget] = []
        for section_title,entries in groups:
            box=QWidget(fields_area); box_layout=QVBoxLayout(box)
            box_layout.setContentsMargins(0,0,0,0); box_layout.setSpacing(8)
            if section_title:
                section=QLabel(section_title); section.setObjectName("SectionTitle"); box_layout.addWidget(section)
            form=QFormLayout(); form.setSpacing(16 if columns == 1 else 10)
            for label,widget in entries:
                field_label = QLabel(self.DISPLAY_LABELS.get(label, label))
                field_label.setObjectName("SettingsFieldLabel")
                widget.setObjectName("SettingsInput")
                self._fields[label] = widget
                form.addRow(field_label,widget)
            self._section_forms[section_title] = form
            box_layout.addLayout(form)
            self._group_boxes.append(box)
        self._max_columns = max(1, columns)
        self._shown_columns = 0
        self._columns_layout = QHBoxLayout(fields_area); self._columns_layout.setSpacing(24)
        self._place_groups(self._max_columns)
        # 입력칸만 스크롤 영역에 담는다. 배율이 커지면(창을 키우면) 입력칸
        # min-height 도 같이 커져 세로가 모자랄 때가 있는데, 그대로 두면
        # 위젯끼리 **겹쳐 보였다**. 모자라면 이 안에서만 스크롤되고, 아래
        # 저장/연결 버튼은 항상 보이는 자리에 남는다.
        # 가로도 그렇다(2026-12-03) — 열을 다 펼친 폭이 창보다 넓으면(연결 설정 3열 ≈ 1380 px,
        # 차량 설정 2열 ≈ 1230 px 인데 창은 1024 px 기준) 오른쪽이 잘렸다. 들어가는 만큼 열을 줄여
        # 아래로 잇고(세로 스크롤), 한 열도 안 들어가면 가로 스크롤이 생긴다.
        scroll=QScrollArea()
        scroll.setObjectName("SettingsScroll")
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAsNeeded)
        scroll.setWidget(fields_area)
        self._fields_scroll = scroll
        # 창 배율이 바뀌면(QSS 다시 적용) 글자 폭이 바뀐다 — 스타일이 다 걸린 뒤 한 번 더 잰다.
        self._reflow_timer = QTimer(self)
        self._reflow_timer.setSingleShot(True)
        self._reflow_timer.setInterval(0)
        self._reflow_timer.timeout.connect(self._reflow_columns)
        scroll.installEventFilter(self)
        layout.addWidget(scroll,1)
        row=QHBoxLayout()
        # 하위 화면이 이 줄 왼쪽에 조작부를 끼워 넣을 수 있게 남겨 둔다
        # (카드를 하나 더 만들면 그만큼 입력칸 자리가 줄어든다).
        self._action_row = row
        row.addStretch()
        cancel=QPushButton("변경 취소"); cancel.setObjectName("SettingsButton"); cancel.clicked.connect(self.restore_saved_values)
        save=QPushButton("저장"); save.setObjectName("PrimarySettingsButton"); save.clicked.connect(self._request_save)
        # 문구 길이가 달라도 두 버튼이 같은 크기로 보이도록 폭을 맞춘다.
        for button in (cancel,save):
            button.setMinimumWidth(140); row.addWidget(button)
        # 권한(2026-12-17) — 저장 · 변경 취소는 관리자 모드에서만(app 이 adminOnly 를 단다).
        self.cancel_button, self.save_button = cancel, save
        layout.addLayout(row)
        self.save_status = QLabel("저장된 설정을 불러오는 중입니다.")
        self.save_status.setObjectName("Muted")
        # 저장소 오류 문구("저장소 오류: SMR_DATABASE_URL 환경변수가
        # 설정되지 않았습니다." 등)는 길어질 수 있어 한 줄로 두면 잘린다.
        self.save_status.setWordWrap(True)
        layout.addWidget(self.save_status)

        self.body.addWidget(surface,1)
        self._saved_values = self.values()

    def _place_groups(self, count: int) -> None:
        """구역들을 `count` 열에 차례로 나눠 담는다(앞 열부터 같은 개수씩 — 예전 배치와 같다)."""
        count = max(1, min(int(count), self._max_columns, len(self._group_boxes) or 1))
        if count == self._shown_columns:
            return
        self._shown_columns = count
        columns_layout = self._columns_layout
        while columns_layout.count():
            item = columns_layout.takeAt(0)
            column = item.layout()
            if column is not None:
                while column.count():
                    column.takeAt(0)           # 구역 위젯은 fields_area 에 그대로 남는다 — 새 열에 다시 담는다
                column.deleteLater()
        for boxes in self._assign_groups(count):
            column = QVBoxLayout(); column.setSpacing(8); columns_layout.addLayout(column, 1)
            for box in boxes:
                column.addWidget(box)
            column.addStretch()

    def _assign_groups(self, count: int) -> list[list[QWidget]]:
        """구역 → 열. 설정한 열 수면 예전 그대로(앞 열부터 같은 개수씩), 줄였으면 짧은 열부터 채운다.

        연결 설정을 2열로 줄일 때 앞 열부터 채우면 협동로봇 + 차량(긴 구역)이 한 열, ERUT 만 다른 열이라
        한쪽만 길었다 — 구역을 차례로 지금 가장 짧은 열에 넣는다.
        """
        boxes = self._group_boxes
        count = max(1, min(count, len(boxes) or 1))
        if count >= self._max_columns:
            per_column = max(1, -(-len(boxes) // count))
            return [boxes[i:i + per_column] for i in range(0, len(boxes), per_column)]
        columns: list[list[QWidget]] = [[] for _ in range(count)]
        heights = [0] * count
        for box in boxes:
            shortest = heights.index(min(heights))
            columns[shortest].append(box)
            heights[shortest] += box.sizeHint().height()
        return [column for column in columns if column]

    def _columns_width(self, count: int) -> int:
        """구역을 `count` 열로 펼쳤을 때 필요한 최소 폭 [px]."""
        widths = [max(box.minimumSizeHint().width() for box in column)
                  for column in self._assign_groups(count)]
        margins = self._columns_layout.contentsMargins()
        return (sum(widths) + self._columns_layout.spacing() * (len(widths) - 1)
                + margins.left() + margins.right())

    def _reflow_columns(self) -> None:
        """스크롤 영역 폭에 들어가는 가장 많은 열 수로 다시 담는다(설정한 열 수까지).

        세로 스크롤 막대가 생기고 없어질 때 열 수가 오락가락하지 않게 막대 폭은 늘 뺀 채로 잰다.
        """
        if self._max_columns <= 1 or not self._group_boxes:
            return
        scroll = self._fields_scroll
        available = scroll.width() - scroll.verticalScrollBar().sizeHint().width()
        if available <= 0:
            return
        count = 1
        for n in range(self._max_columns, 1, -1):
            if self._columns_width(n) <= available:
                count = n
                break
        self._place_groups(count)

    def eventFilter(self, watched, event) -> bool:  # noqa: N802
        if watched is getattr(self, "_fields_scroll", None):
            if event.type() in (QEvent.Type.Resize, QEvent.Type.Show):
                self._reflow_columns()
            elif event.type() == QEvent.Type.StyleChange:
                self._reflow_timer.start()
        return super().eventFilter(watched, event)

    def field(self, name: str):
        """이름으로 입력 위젯을 돌려준다.

        값이 바뀌는 즉시 다른 화면에 반영해야 하는 항목(로봇 IP 등)이 있어
        바깥에서 시그널을 걸 수 있게 열어 둔다.
        """
        return self._fields.get(name)

    def values(self) -> dict[str, object]:
        """입력값을 JSONB와 호환되는 Python 자료형으로 수집한다."""
        values: dict[str, object] = {}
        for key, widget in self._fields.items():
            if isinstance(widget, TouchLineEdit):
                values[key] = widget.text()
            elif isinstance(widget, (TouchSpinBox, TouchDoubleSpinBox)):
                values[key] = widget.value()
            elif isinstance(widget, QComboBox):
                values[key] = widget.currentText()
            elif isinstance(widget, QCheckBox):
                values[key] = widget.isChecked()
        return values

    def apply_values(self, values: dict[str, object]) -> None:
        """불러온 설정값을 자료형이 맞는 입력 위젯에 적용한다."""
        for key, value in values.items():
            widget = self._fields.get(key)
            if isinstance(widget, TouchLineEdit):
                widget.setText(str(value))
            elif isinstance(widget, TouchSpinBox):
                widget.setValue(int(value))
            elif isinstance(widget, TouchDoubleSpinBox):
                widget.setValue(float(value))
            elif isinstance(widget, QComboBox):
                index = widget.findText(str(value))
                if index >= 0:
                    widget.setCurrentIndex(index)
            elif isinstance(widget, QCheckBox):
                widget.setChecked(bool(value))
        self._saved_values = self.values()
        self.save_status.setObjectName("Muted")
        self.save_status.setText("저장된 설정을 불러왔습니다.")
        self.save_status.style().unpolish(self.save_status)
        self.save_status.style().polish(self.save_status)

    def restore_saved_values(self) -> None:
        """저장하지 않은 변경을 버리고 최근 확정값으로 복원한다."""
        self.apply_values(self._saved_values)
        self.save_status.setText("저장된 값으로 되돌렸습니다.")

    def _request_save(self) -> None:
        """직접 DB를 호출하지 않고 서비스 계층에 저장을 요청한다."""
        self.save_status.setText("저장하는 중입니다.")
        self.save_requested.emit(self.settings_scope, self.values())

    def mark_saved(self) -> None:
        """현재 값을 이후 변경 취소 시 사용할 기준값으로 기록한다."""
        self._saved_values = self.values()
        self.save_status.setObjectName("StatusGood")
        self.save_status.setText("저장했습니다.")
        self.save_status.style().unpolish(self.save_status)
        self.save_status.style().polish(self.save_status)

    def show_storage_error(self, message: str) -> None:
        """저장소 오류를 해당 설정 화면에 사용자용 문구로 표시한다."""
        self.save_status.setObjectName("StatusDanger")
        self.save_status.setText(f"저장소 오류: {message}")
        self.save_status.style().unpolish(self.save_status)
        self.save_status.style().polish(self.save_status)


def line(text:str)->TouchLineEdit:
    """공통 가상 키보드를 여는 텍스트 입력 필드를 만든다."""
    return TouchLineEdit(text)
def spin(value:int,lo:int=0,hi:int=9999)->TouchSpinBox:
    """공통 터치 키패드를 여는 정수 입력 필드를 만든다."""
    w=TouchSpinBox(); w.setRange(lo,hi); w.setValue(value); return w
def dspin(value:float,suffix:str)->TouchDoubleSpinBox:
    """공학 단위가 표시되는 실수 터치 입력 필드를 만든다."""
    w=TouchDoubleSpinBox(); w.setRange(-9999,9999); w.setDecimals(2); w.setValue(value); w.setSuffix(suffix); return w


def _password_line() -> TouchLineEdit:
    """입력은 받되 화면에는 가리는 칸 (브로커 비밀번호)."""
    edit = line("")
    edit.setEchoMode(TouchLineEdit.EchoMode.Password)
    return edit


class SystemSettingsScreen(FormScreen):
    """콘솔, 갱신 주기, 보존 기간, 저장 경로를 설정하는 화면."""

    def __init__(self):
        lang=TouchComboBox(); lang.addItems(["한국어","English"])
        super().__init__("system","시스템 설정","운영 환경과 기록 정책을 설정합니다. 데이터 저장 위치·로그 보존 기간은 로그 파일·오류 로그 화면이 따릅니다.",[("장비 이름",line("SMR Operator Console")),("언어",lang),("상태 갱신 주기",spin(200,50,5000)),("로그 보존 기간",spin(365,1,3650)),("데이터 저장 위치",FolderPathEdit("D:/SMR/Data", title="데이터 저장 위치 선택")),("안전 설정",QLabel("PLC 관리 · 읽기 전용"))])

class VehicleSettingsScreen(FormScreen):
    """차량(AGV · 리프트) 설정 — 원주 거리 환산 · 리프트 한계 · 그리퍼 접촉 위치 높이 · 상승 한계 · 주행 속도.

    차량은 가이드 센서(모재 거리 센서)가 모재에서 모재 목표 거리(처음 850 mm — 2026-12-08 에 고정했다가
    2026-12-11 다시 입력칸)가 되게 붙어 차량 중심을 기준으로 모재를 돈다. 모재 표면에서 s 만큼 옮기려면 차량은
    s × R_v ÷ R 만큼 달려야 한다(R = 모재 반지름, R_v = 모재 중심 ↔ 차량 중심).

    거리 센서 두 개(간격 g, 차량 가운데에서 양쪽 g/2)는 차량 옆면에 수직으로 모재까지를 재고, 차량은 둘 다
    850 이 되게 붙는다. 센서 빛은 모재 맨 앞(차량 가운데 앞)이 아니라 g/2 옆에 닿아, 차량 가운데 쪽은 모재가
    볼록해 센서 면이 모재 맨 앞에서 850 보다 h = R − √(R² − (g/2)²) 만큼 가깝다(2026-12-09, 센서 간격 806 mm).
    차량 중심은 센서 면에서 가이드 센서 거리 b(AGV 중심 → 가이드 센서, 2026-12-11 — 예전에는 차량 폭 ÷ 2)만큼
    더 바깥이라 R_v = √(R² − (g/2)²) + 850 + b — 센서 간격 0 이면 R + 850 + b.

    AGV 노드 형상값(SetParms, 2026-12-11) — 「가이드 센서 거리」(AGV 중심 → 가이드 센서, body_offset) ·
    「모재 목표 거리」(standoff) · 모재 반지름을 RCS 가 켜져 노드와 이어질 때와 이 화면에서 「저장」을 누를 때만
    노드에 넣는다(VehicleParmsSender — ERUT 모재 정보 · 정렬 · 구간 검사 때는 보내지 않는다).
    """

    #: 예전 「차량 폭」 저장 키 — 주행 환산의 차량 중심을 폭 ÷ 2 로 잡던 칸. 2026-12-11 가이드 센서 거리로 바꾸며
    #: 뺐다(저장된 옛 값은 읽지 않는다).
    OLD_WIDTH_FIELD = "차량 폭"
    #: 모재 거리 센서(레이저) 두 개 사이 [mm] — 차량 진행 방향, 차량 가운데에서 양쪽 반씩(2026-12-09 도면 806.16).
    SENSOR_GAP_FIELD = "거리 센서 간격"
    #: 차량 안쪽 면 ↔ 모재 표면 목표 거리 [mm] (2026-12-11 다시 입력칸, 처음 850). SetParms · SetJob.standoff 로
    #: 차량에 싣고 주행 배율에 쓴다. 차량 가이드 센서 값(sen1 · sen2)은 차량 상태 화면에 보이기만 한다.
    STANDOFF_FIELD = "모재 목표 거리"
    #: 예전 「모재 거리 유지」 입력칸 이름(저장 키) — 2026-12-08 에 850 고정으로 뺐던 칸이다. 그 옛 저장값은 읽지
    #: 않는다(새 칸은 처음 850 에서 시작한다).
    OLD_STANDOFF_FIELD = "모재 거리 유지"
    #: AGV 중심 → 가이드 센서 거리 [mm] — SetParms.body_offset 이자 주행 환산의 센서 면 ↔ 차량 중심(2026-12-11,
    #: 우선 600).
    BODY_OFFSET_FIELD = "가이드 센서 거리"
    LIFT_MAX_FIELD = "리프트 한계 높이"
    #: 예전 「로봇팔 하강 한계」(그리퍼 접촉 높이) 저장 키 — 2026-12-09 에 뺐다(높이는 스캔 시작 높이로 셈한다).
    #: 저장된 옛 값은 읽지 않는다.
    OLD_CONTACT_FIELD = "그리퍼 접촉 높이"
    #: 로봇팔 상승 한계 [mm] — 처음 값 840(2026-12-29 사용자, 예전 1600). 모재가 떨어져 있어 센서가 닿을 때까지 앞으로
    #: 뻗고 좌우로도 훑으면 플랜지가 이보다 높이 오르지 못한다. 저장된 값이 있으면 그 값을 쓴다.
    REACH_FIELD = "로봇 상승 한계"
    SPEED_FIELD = "차량 주행 속도"
    #: 리프트 속도 [mm/s] — 자동 작업의 SetMvLift.set_speed 로 싣는다. 수동 화면 리프트 속도는 PLC 가
    #: 정한다(AGV 판 2026-11-20).
    LIFT_SPEED_FIELD = "리프트 속도"
    #: AGV 노드가 받는 상한 — 주행 SetJob.set_speed ≤ 0.98 m/s, 자동 리프트 0 < set_speed ≤ 0.2 m/s(2026-11-23).
    MAX_SPEED_MM_S = 980
    MAX_LIFT_SPEED_MM_S = 200
    #: 정렬 최대 시간 [s] (2026-11-24) — 캘리브레이션 = 차량 QR 정렬(measure_lap ALIGN) + 아웃트리거 고정의 한도.
    #: 한 바퀴는 작업자가 수동으로 돌므로 예전 「캘리브레이션 최대 시간」(한 바퀴 계산)과 「곡판 QR 정렬 최대
    #: 시간」을 이것 하나로 합쳤다. ERUT 에 알리는 calibrate 시간(evt/info complete_within_ms.calibrate)도 이 값.
    ALIGN_FIELD = "정렬 최대 시간"
    #: 배터리가 이보다 낮으면 새 일(ERUT calibrate · prepare · start · mark, RCS 「정렬 시작」 · 「검사 시작」)을
    #: 409 E5001 LOW_BATTERY 로 거절한다 [%] (2026-12-03). 0 이면 보지 않는다. 차량이 배터리를 모르면(255) 거절하지
    #: 않는다 — 멈춤 · 홈 · 리셋 · 재개는 막지 않는다. PLC 도 자체 기준으로 차량 오류 501 BATTERY_CRITICAL 을
    #: 내고(DM004 — 2026-12-03 현장에서 29 % 에 났다) 그때는 AGV 노드가 주행을 받지 않는다 — 그보다 낮게는 못 내린다.
    BATTERY_MIN_FIELD = "배터리 최소"
    #: 예전 칸 이름 — 저장된 설정에 이것만 있으면 그 값을 옮겨 쓴다.
    OLD_ALIGN_FIELD = "곡판 QR 정렬 최대 시간"
    #: 처음 값.
    #: 리프트가 오를 수 있는 가장 높은 곳 [mm] — 2026-12-21 사용자: 4.4 m. 「리프트 한계 높이」 칸의 처음 값이자
    #: 상한이다 — 예전에 더 크게 저장한 값(5000)은 불러올 때 이 값으로 잘린다. AGV 노드 max_lift_height 는 4.5 m.
    LIFT_LIMIT_MM = 4400
    DEFAULTS = {SENSOR_GAP_FIELD: 806, STANDOFF_FIELD: 850, BODY_OFFSET_FIELD: 600,
                LIFT_MAX_FIELD: LIFT_LIMIT_MM,
                REACH_FIELD: 840, SPEED_FIELD: 100,
                ALIGN_FIELD: 120, LIFT_SPEED_FIELD: 50, BATTERY_MIN_FIELD: 30}
    DISPLAY_LABELS = {
        SENSOR_GAP_FIELD: "거리 센서 간격 (모재 거리 센서 두 개 사이)",
        STANDOFF_FIELD: "모재 목표 거리 (가이드 센서 ↔ 모재 표면)",
        BODY_OFFSET_FIELD: "가이드 센서 거리 (AGV 중심 → 가이드 센서)",
        LIFT_MAX_FIELD: "리프트 한계 높이",
        LIFT_SPEED_FIELD: "리프트 속도",
        REACH_FIELD: "로봇팔 상승 한계 (로봇 베이스 기준 플랜지 높이)",
        SPEED_FIELD: "차량 주행 속도",
        ALIGN_FIELD: "정렬 최대 시간 (QR 정렬 + 아웃트리거 고정)",
        BATTERY_MIN_FIELD: "배터리 최소 (이보다 낮으면 작업 명령 거절, 0 = 안 봄)",
    }

    def __init__(self):
        def mm(value: int, hi: int, suffix: str = " mm") -> TouchSpinBox:
            box = spin(value, 0, hi)
            box.setSuffix(suffix)
            return box

        self._diameter_mm = 0.0
        self.center_label = QLabel("-")
        self.scale_label = QLabel("-")
        self.reach_label = QLabel("-")
        for label in (self.center_label, self.scale_label, self.reach_label):
            label.setWordWrap(True)
        sensor_gap = mm(self.DEFAULTS[self.SENSOR_GAP_FIELD], 3000)
        sensor_gap.setToolTip("모재까지 거리를 재는 레이저 센서 두 개 사이(차량 진행 방향). 차량은 두 센서가 모두 "
                              "모재 목표 거리가 되게 붙는데, 둥근 모재에서는 센서가 모재 맨 앞이 아닌 "
                              "옆을 재서 차량이 그만큼 더 붙습니다 — 주행 거리 환산에 넣습니다. 0 이면 넣지 않습니다.")
        standoff = mm(self.DEFAULTS[self.STANDOFF_FIELD], 5000)
        standoff.setToolTip("가이드 센서 두 개가 모두 모재 표면에서 이 거리가 되게 붙어 돕니다(차량 안쪽 면 ↔ 모재). "
                            "AGV 노드 형상값(SetParms standoff)과 주행 작업(SetJob · 정렬)에 실어 보내고, 주행 거리 "
                            "환산에도 씁니다.")
        body_offset = mm(self.DEFAULTS[self.BODY_OFFSET_FIELD], 5000)
        body_offset.setToolTip("AGV 중심에서 가이드 센서(모재 거리 센서)까지의 거리 — 주행 거리 환산의 센서 면 ↔ "
                               "차량 중심이고, AGV 노드 형상값(SetParms body_offset)으로도 넣습니다(RCS 시작 · "
                               "「저장」 때).")
        # 상한은 AGV 노드가 받는 값(SetJob.set_speed ≤ 0.98 m/s — 차량 MAX_SPEED 980 mm/s, 2026-11-23).
        speed = mm(self.DEFAULTS[self.SPEED_FIELD], self.MAX_SPEED_MM_S, " mm/s")
        speed.setMinimum(10)
        align = mm(self.DEFAULTS[self.ALIGN_FIELD], 3600, " s")
        align.setMinimum(10)
        align.setToolTip("calibrate 를 받으면 차량이 QR 마커에 맞춰 정렬하고 아웃트리거를 고정하기까지의 한도 — "
                         "ERUT 에 알리는 calibrate 시간도 이 값입니다(한 바퀴는 작업자가 미리 돕니다).")
        battery_min = mm(self.DEFAULTS[self.BATTERY_MIN_FIELD], 100, " %")
        battery_min.setToolTip("차량 배터리가 이 값보다 낮으면 ERUT calibrate · prepare · start · mark 와 RCS "
                               "「정렬 시작」 · 「검사 시작」을 거절합니다(ERUT 에는 409 E5001 LOW_BATTERY). "
                               "멈춤 · 홈 · 리셋 · 재개는 막지 않습니다. 0 이면 보지 않습니다. "
                               "PLC 가 자체 기준으로 내는 차량 오류 501(BATTERY_CRITICAL)은 이 값과 따로 "
                               "차량을 세웁니다 — 그 기준은 PLC(AGV 담당)에서 바꿔야 합니다.")
        lift_max = mm(self.DEFAULTS[self.LIFT_MAX_FIELD], self.LIFT_LIMIT_MM)
        lift_max.setToolTip(f"리프트가 오를 수 있는 가장 높은 곳 — 상한 {self.LIFT_LIMIT_MM:,} mm(2026-12-21).")
        lift_speed = mm(self.DEFAULTS[self.LIFT_SPEED_FIELD], self.MAX_LIFT_SPEED_MM_S, " mm/s")
        lift_speed.setMinimum(1)
        lift_speed.setToolTip("자동 작업에서 리프트를 움직이는 속도(SetMvLift · lift_control). 수동 제어 화면은 "
                              f"PLC 속도를 씁니다. 상한 {self.MAX_LIFT_SPEED_MM_S} mm/s — AGV 노드 max_lift_speed.")
        reach = mm(self.DEFAULTS[self.REACH_FIELD], 3000)
        super().__init__(
            "vehicle", "차량 설정",
            "차량 주행과 리프트 · 로봇 높이 값을 설정합니다. 차량이 서 있고 작업이 없을 때 저장하세요.",
            [
                ("주행 · 원주 이동 환산", None),
                (self.STANDOFF_FIELD, standoff),
                (self.BODY_OFFSET_FIELD, body_offset),
                (self.SENSOR_GAP_FIELD, sensor_gap),
                ("벽 ↔ 차량 중심", self.center_label),
                ("주행 배율", self.scale_label),
                (self.SPEED_FIELD, speed),
                (self.ALIGN_FIELD, align),
                (self.BATTERY_MIN_FIELD, battery_min),
                ("리프트 · 로봇 높이", None),
                (self.LIFT_MAX_FIELD, lift_max),
                (self.LIFT_SPEED_FIELD, lift_speed),
                (self.REACH_FIELD, reach),
                ("작업 가능 높이", self.reach_label),
            ],
            columns=2,
        )
        for box in (body_offset, sensor_gap, standoff, lift_max, reach, speed):
            box.valueChanged.connect(lambda _v: self._update_derived())
        self._update_derived()

    def _number(self, field: str) -> float:
        return float(self.values().get(field, self.DEFAULTS[field]) or 0.0)

    def sensor_gap_mm(self) -> float:
        """모재 거리 센서 두 개 사이 [mm] (2026-12-09)."""
        return self._number(self.SENSOR_GAP_FIELD)

    def standoff_mm(self) -> float:
        """모재 목표 거리 — 차량 안쪽 면 ↔ 모재 표면 [mm] (2026-12-11 다시 입력칸, 처음 850)."""
        return self._number(self.STANDOFF_FIELD)

    def body_offset_mm(self) -> float:
        """가이드 센서 거리 — AGV 중심 → 가이드 센서 [mm] (SetParms.body_offset, 2026-12-11)."""
        return self._number(self.BODY_OFFSET_FIELD)

    def lift_max_mm(self) -> float:
        return self._number(self.LIFT_MAX_FIELD)

    def reach_mm(self) -> float:
        """로봇팔 상승 한계 — 로봇 베이스 기준으로 플랜지가 오를 수 있는 높이 [mm]."""
        return self._number(self.REACH_FIELD)

    def arm_reach_mm(self) -> float:
        """리프트를 그대로 두고 팔로 닿는 높이(v6 전 태스크의 리프트 계산) = 로봇팔 상승 한계.

        예전에는 「상승 한계 − 하강 한계(그리퍼 접촉 높이)」였다 — 하강 한계 칸을 뺐다(2026-12-09).
        """
        return self.reach_mm()

    def top_limit_mm(self) -> float:
        """최대 작업 가능 높이(v6 전 태스크, 모재 아래 끝 기준) = 리프트 한계 + 로봇팔 상승 한계.

        로봇 태스크에는 이 검사가 없고 RCS 가 구역을 받을 때 · 리프트를 정할 때 본다.
        """
        return self.lift_max_mm() + self.arm_reach_mm()

    def speed_mm_s(self) -> float:
        return self._number(self.SPEED_FIELD)

    def lift_speed_mm_s(self) -> float:
        """리프트 속도 [mm/s] — SetMvLift.set_speed(m/s 로 바꿔 싣는다)."""
        return self._number(self.LIFT_SPEED_FIELD)

    def align_time_s(self) -> float:
        """정렬 최대 시간 [s] — 캘리브레이션(QR 정렬 + 아웃트리거 고정)의 한도이자 ERUT 에 알리는 시간."""
        return self._number(self.ALIGN_FIELD)

    def battery_min_pct(self) -> int:
        """작업 명령을 받는 최소 배터리 [%] — 0 이면 보지 않는다."""
        return int(self._number(self.BATTERY_MIN_FIELD))

    def calibration_time_s(self) -> float:
        """ERUT 에 알리는 캘리브레이션 시간 [s] — 정렬 최대 시간과 같다(2026-11-24)."""
        return self.align_time_s()

    def sensor_sag_mm(self, diameter_mm: float | None = None) -> float:
        """센서 처짐 h = R − √(R² − (간격/2)²) [mm] — 센서 면이 모재 맨 앞에 850 보다 이만큼 더 붙는다.

        센서가 모재를 못 보면(지름 ≤ 간격) R 로 둔다(sensors_miss 가 그 까닭을 준다). 지름을 모르면 0.
        """
        radius = (self._diameter_mm if diameter_mm is None else float(diameter_mm)) / 2.0
        if radius <= 0:
            return 0.0
        half = self.sensor_gap_mm() / 2.0
        return radius - math.sqrt(max(radius * radius - half * half, 0.0))

    def sensors_miss(self, diameter_mm: float | None = None) -> str:
        """두 거리 센서가 모재를 함께 못 보면(지름 ≤ 센서 간격) 그 까닭, 아니면 ""."""
        diameter = self._diameter_mm if diameter_mm is None else float(diameter_mm)
        gap = self.sensor_gap_mm()
        if diameter <= 0 or gap <= 0 or diameter > gap:
            return ""
        return (f"모재 지름 {diameter:,.0f} mm 가 차량 거리 센서 간격 {gap:,.0f} mm 보다 크지 않아 두 센서가 모재를 "
                "함께 볼 수 없습니다 — 차량이 모재를 따라 돌 수 없습니다(차량 설정 「거리 센서 간격」 확인)")

    def center_distance_mm(self, diameter_mm: float | None = None) -> float:
        """벽(모재 맨 앞) ↔ 차량 중심(회전 · 주행 기준점) = 모재 목표 거리 + 가이드 센서 거리 − 센서 처짐."""
        return self.standoff_mm() + self.body_offset_mm() - self.sensor_sag_mm(diameter_mm)

    def travel_scale(self, diameter_mm: float | None = None) -> float:
        """차량 주행 배율 R_v ÷ R = (√(R² − (센서 간격/2)²) + 모재 목표 거리 + 가이드 센서 거리) ÷ R.

        지름을 모르면 1. 가이드 센서 거리 = AGV 중심 → 가이드 센서(2026-12-11, 예전 차량 폭 ÷ 2).
        """
        diameter = self._diameter_mm if diameter_mm is None else float(diameter_mm)
        radius = diameter / 2.0
        if radius <= 0:
            return 1.0
        return (radius + self.center_distance_mm(diameter)) / radius

    def set_target_diameter(self, diameter_mm: float) -> None:
        """배율 표시에 쓰는 모재 바깥 지름 [mm]."""
        self._diameter_mm = max(float(diameter_mm), 0.0)
        self._update_derived()

    def _update_derived(self) -> None:
        if self._diameter_mm > 0 and self.sensor_gap_mm() > 0:
            self.center_label.setText(
                f"{self.center_distance_mm():,.0f} mm = 모재 목표 거리 {self.standoff_mm():,.0f} + 가이드 센서 거리 "
                f"{self.body_offset_mm():,.0f} − 센서 처짐 {self.sensor_sag_mm():,.1f} "
                f"(모재 지름 {self._diameter_mm:,.0f} · 센서 간격 {self.sensor_gap_mm():,.0f})")
        else:
            self.center_label.setText(
                f"{self.center_distance_mm():,.0f} mm (모재 목표 거리 {self.standoff_mm():,.0f} + 가이드 센서 거리 "
                f"{self.body_offset_mm():,.0f})")
        self.reach_label.setText(
            f"플랜지가 로봇 베이스보다 {self.reach_mm():,.0f} mm 위까지 · 리프트까지 "
            f"{self.top_limit_mm():,.0f} mm (+ 리프트 한계 — 바닥 높이는 스캔 작업 설정의 로봇 베이스 높이를 "
            f"더합니다)")
        if self._diameter_mm > 0:
            scale = self.travel_scale()
            # 예시 거리(표면 200)는 빼고 쓰는 값만 적는다 — 배율은 입력한 거리들로 바로 바뀐다.
            miss = self.sensors_miss()
            self.scale_label.setText(
                f"⚠ {miss}" if miss else
                f"× {scale:.3f} = (√(R² − (센서 간격/2)²) + 모재 목표 거리 {self.standoff_mm():,.0f} + 가이드 센서 거리 "
                f"{self.body_offset_mm():,.0f}) ÷ R, "
                f"R = 모재 지름 {self._diameter_mm:,.0f} mm ÷ 2")
        else:
            self.scale_label.setText("모재 지름을 받으면 계산합니다")

    def apply_values(self, values: dict[str, object]) -> None:
        values = dict(values)
        values.pop(self.OLD_STANDOFF_FIELD, None)    # 옛 「모재 거리 유지」 — 읽지 않는다(2026-12-08 · 12-11)
        values.pop(self.OLD_CONTACT_FIELD, None)     # 옛 「로봇팔 하강 한계」 — 칸을 뺐다(2026-12-09)
        values.pop(self.OLD_WIDTH_FIELD, None)       # 옛 「차량 폭」 — 가이드 센서 거리로 바꿨다(2026-12-11)
        if self.ALIGN_FIELD not in values and values.get(self.OLD_ALIGN_FIELD):
            values[self.ALIGN_FIELD] = values[self.OLD_ALIGN_FIELD]     # 예전 「곡판 QR 정렬 최대 시간」
        super().apply_values(values)
        self._update_derived()


class ScanSetupScreen(FormScreen):
    """스캔 작업 설정(2026-12-08, v7) — 스캔 시작 높이(받침대 높이)와 높이 계산에 쓰는 로봇 · EOAT 치수.

    예전 「Cobot 조그 / 위치 저장」 화면 자리다. v7 로봇 태스크는 펜던트에서 티칭한 그리퍼 부착 위치의
    X · Y · 회전을 그대로 쓰고, 높이(플랜지 Z)만 RCS 가 여기 값으로 계산해 준다(services/scan_height).
    스캔 시작 높이는 ERUT 가 보낸 거치 높이(geometry.mount_height, if-0.16 — 칸이 없으면 0)만 보인다
    (2026-12-14 사용자 결정). 작업자가 바꾸지 않고 운전 모드 슬롯에도 넣지 않는다.
    """

    START_FIELD = "스캔 시작 높이"
    BASE_FIELD = "로봇 베이스 높이"
    #: 5축 · 8축 홀더 같은 값 한 칸(2026-12-10) — 예전 「5축 · 8축 홀더 아래 끝」(최하단 탐촉자) 두 칸을 합쳤다.
    EOAT_FIELD = "EOAT 중심거리"
    #: 스캔 시작 높이는 ERUT 가 정한다 — 받은 적이 없으면 0(거치 높이 칸이 없을 때와 같다).
    #: 원통 상단면(ㄱ자 홀더) — 모재 윗면을 0 으로 본 툴 플랜지 높이(2026-12-30). 아래가 −다.
    TOP_PROBE_FIELD = "상단면 3점 측정 높이"
    TOP_SCAN_FIELD = "상단면 스캔 높이"
    DEFAULTS = {START_FIELD: 0, BASE_FIELD: int(DEFAULT_BASE_HEIGHT_MM), EOAT_FIELD: int(DEFAULT_EOAT_CENTER_MM),
                TOP_PROBE_FIELD: int(DEFAULT_TOP_PROBE_MM), TOP_SCAN_FIELD: int(DEFAULT_TOP_SCAN_MM)}
    DISPLAY_LABELS = {
        START_FIELD: "스캔 시작 높이 (ERUT 거치 높이 — 보기만)",
        BASE_FIELD: "로봇 베이스 높이 (리프트 0 에서 바닥 → 베이스)",
        EOAT_FIELD: "EOAT 중심거리 (플랜지 축 → EOAT 중심, 툴 −Y 쪽 거리 · 양수)",
        TOP_PROBE_FIELD: "3점 측정 높이 (윗면 기준 플랜지)",
        TOP_SCAN_FIELD: "스캔 높이 (윗면 기준 플랜지)",
    }

    def __init__(self) -> None:
        def mm(value: int, hi: int, lo: int = 0) -> TouchSpinBox:
            box = spin(value, lo, hi)
            box.setSuffix(" mm")
            return box

        start_box = mm(self.DEFAULTS[self.START_FIELD], 20000)
        # ERUT 값만 보인다(2026-12-14) — 눌러도 키패드가 뜨지 않는다.
        start_box.setReadOnly(True)
        start_box.setCursor(Qt.CursorShape.ArrowCursor)
        start_box.lineEdit().setCursor(Qt.CursorShape.ArrowCursor)
        super().__init__(
            "scan_setup", "스캔 작업 설정",
            "로봇 · EOAT 치수를 설정합니다. 스캔 시작 높이는 ERUT 가 보낸 값이라 여기서 바꾸지 않습니다.",
            [
                ("스캔 시작", None),
                (self.START_FIELD, start_box),
                ("로봇 · EOAT 치수", None),
                (self.BASE_FIELD, mm(self.DEFAULTS[self.BASE_FIELD], 5000)),
                (self.EOAT_FIELD, mm(self.DEFAULTS[self.EOAT_FIELD], 1000)),
                ("원통 상단면 검사", None),
                (self.TOP_PROBE_FIELD, mm(self.DEFAULTS[self.TOP_PROBE_FIELD], 1000, -1000)),
                (self.TOP_SCAN_FIELD, mm(self.DEFAULTS[self.TOP_SCAN_FIELD], 1000, -1000)),
            ],
            columns=2,
        )

    def _number(self, field: str) -> float:
        return float(self.values().get(field, self.DEFAULTS[field]) or 0.0)

    def start_height_mm(self) -> float:
        return self._number(self.START_FIELD)

    def set_start_height(self, mm: float) -> None:
        """ERUT 가 보낸 거치 높이를 칸에 넣는다(저장은 app 이 한다)."""
        self.field(self.START_FIELD).setValue(int(round(float(mm))))

    def base_height_mm(self) -> float:
        return self._number(self.BASE_FIELD)

    def holder_drop_mm(self, eoat_type: int) -> float:
        """EOAT 중심거리(플랜지 축 → EOAT 중심) — 5축 · 8축 홀더는 같은 값, 노그리퍼(0)는 0."""
        return self._number(self.EOAT_FIELD) if int(eoat_type) in (5, 8) else 0.0

    def top_probe_mm(self) -> float:
        """상단면 3점 측정 때의 플랜지 높이 [mm] — 모재 윗면 기준."""
        return self._top_number(self.TOP_PROBE_FIELD)

    def top_scan_mm(self) -> float:
        """상단면 스캔(부착) 때의 플랜지 높이 [mm] — 모재 윗면 기준."""
        return self._top_number(self.TOP_SCAN_FIELD)

    def _top_number(self, field: str) -> float:
        value = self.values().get(field)              # 0 도 값이다
        return float(self.DEFAULTS[field] if value is None else value)


class CobotSettingsScreen(FormScreen):
    """협동로봇 작업 슬롯을 설정하는 화면.

    태스크는 펜던트/로봇 쪽에서 이미 고정되어 있어 여기서 고르지 않는다.
    대신 29999 대시보드의 "task -s"로 지금 로봇에 실제로 올라가 있는
    태스크가 뭔지만 물어와 표시한다(읽기 전용).
    """

    # 저장할 때 이 항목을 로봇에도 보낸다. 항목명이 곧 저장 키이므로
    # 값을 꺼낼 때도 이 이름을 쓴다.
    SPEED_FIELD = "작업 속도"
    RATIO_FIELD = "속도 비율"
    #: ㄹ자 스캔 줄 속도[%] — 로봇 307, 100 % = 플랜지 100 mm/s(2026-12-03 · 보이는 mm/s 는 홀더 중심 기준, 12-08). ERUT 가 scan.speed_pct 를 보내면 그 값이
    #: 여기에 그대로 보인다. 폼이 모으지 않는 줄 위젯이다 — 값은 「scan_speed」 설정 하나에만 둔다(cobot 설정에
    #: 따로 저장하면 ERUT 값과 어긋난다). 손으로 바꾸고 「저장」하면 다음 스캔부터 이 값이다.
    SCAN_FIELD = "스캔 속도"
    #: 장착 EOAT(검사장비) 종류 — (로봇 eoat_type 값, 화면 문구). 로봇 레지스터 264 로
    #: 간다. 0 이면 오프셋 없이 툴 플랜지 그대로 돈다. 5축 · 8축은 「홀더」라 부른다
    #: (2026-11-05). 어느 쪽이든 ㄹ자 경로는 홀더(그리퍼) 중심이 지나는 선이다.
    EOAT_CHOICES = ((0, "노그리퍼 (툴 플랜지)"), (5, "5축 홀더"), (8, "8축 홀더"))
    #: 화면 이름만 바꾼다 — 항목명은 저장 키라 그대로 둔다(저장해 둔 값이 남도록).
    DISPLAY_LABELS = {"장착 EOAT": "장착 홀더"}

    task_refresh_requested = pyqtSignal()
    #: 장착 EOAT 를 목록에서 골랐다(0 · 5 · 8). 고르는 즉시 나간다.
    eoat_changed = pyqtSignal(int)
    # 논센서 태스크를 쓸지. 센서 없이 시험할 때만 켠다(기본은 센서판).
    nosensor_changed = pyqtSignal(bool)
    # 불러올 태스크 버전(로봇 폴더 이름). 사용자가 목록에서 고를 때만 나간다.
    task_version_changed = pyqtSignal(str)

    #: 고를 수 있는 태스크 버전 = 로봇의 Dusan/<버전> 폴더. 앞의 것이 기본값.
    #: v7 이 기준이다 — 그리퍼 부착 위치의 높이(Z)를 RCS 가 스캔 시작 높이로 계산해 준다(361 · 362).
    #: v8 은 v7 과 같은 옆면 검사에 상단면 태스크를 더한 판이다(2026-12-29, 임시판). v4 ~ v6 은 2026-12-30 에 뺐다.
    TASK_VERSIONS = ("dusan_v7", "dusan_v8")

    def __init__(self):
        # pyqtSignal은 QObject.__init__()이 돌기 전에는 바인딩되지 않으므로,
        # self.task_refresh_requested를 쓰는 connect()는 super().__init__()
        # 뒤로 미룬다. 위젯 자체를 만드는 건 상관없다.
        #
        # 태스크는 이제 RCS 가 29999 `task -p` 로 불러와 쓴다(마킹 태스크와
        # 스캔 태스크를 오가야 해서). 그래서 어느 판을 불러올지 여기서 고른다.
        # 체크 = 논센서판(<버전>_nosensor / _nosensor_mark),
        # 해제 = 센서판(<버전> / _mark). 기본은 해제(센서판)다.
        self.nosensor_check = QCheckBox("논센서 태스크 사용 (센서 없이 시험할 때만)")
        self.nosensor_check.setChecked(False)
        task_row = QWidget()
        task_layout = QHBoxLayout(task_row)
        task_layout.setContentsMargins(0, 0, 0, 0)
        self.task_status_label = QLabel("확인 전")
        task_layout.addWidget(self.task_status_label, 1)
        refresh = QPushButton("새로고침")
        task_layout.addWidget(refresh)
        # 태스크 버전. 폼 필드로 두면 Cobot '저장' 때 cobot 설정에도 따로
        # 들어가 두 곳 값이 어긋날 수 있어서, 줄 위젯으로 감싸 폼이 모으지
        # 않게 한다 — 값은 태스크 판과 함께 robot_task 설정에만 둔다.
        self.task_version_combo = TouchComboBox()
        self.task_version_combo.addItems(self.TASK_VERSIONS)
        self.task_version_combo.setCurrentIndex(0)
        version_row = QWidget()
        version_layout = QHBoxLayout(version_row)
        version_layout.setContentsMargins(0, 0, 0, 0)
        version_layout.addWidget(self.task_version_combo, 1)
        # 장착 EOAT. 값은 작업 영역 설정(work_area.eoat_type)에 하나만 둔다 — 폼
        # 필드로 두면 cobot 설정에도 따로 저장돼 두 곳이 어긋난다(태스크 선택과 같은
        # 까닭으로 줄 위젯으로 감싼다). 그래서 '저장'이 아니라 고르는 즉시 적용된다.
        self.eoat_combo = TouchComboBox()
        for _probes, text in self.EOAT_CHOICES:
            self.eoat_combo.addItem(text)
        eoat_row = QWidget()
        eoat_layout = QHBoxLayout(eoat_row)
        eoat_layout.setContentsMargins(0, 0, 0, 0)
        eoat_layout.addWidget(self.eoat_combo, 1)
        self.scan_ratio_spin = spin(100, 2, 100)
        self.scan_ratio_spin.setSuffix(" %")
        self.scan_ratio_spin.setObjectName("SettingsInput")
        self.scan_source_label = QLabel("ERUT 가 스캔 속도를 보내면 여기 보입니다")
        self.scan_source_label.setObjectName("Muted")
        self.scan_source_label.setWordWrap(True)
        self._scan_ratio_shown = 100
        scan_row = QWidget()
        scan_layout = QHBoxLayout(scan_row)
        scan_layout.setContentsMargins(0, 0, 0, 0)
        scan_layout.addWidget(self.scan_ratio_spin)
        scan_layout.addWidget(self.scan_source_label, 1)
        # 스캔 상승 높이 제한(5축 · 8축 홀더)은 설정에서 뺐다(2026-11-06) — ERUT 가 줄
        # 간격(좌·우 끝 이동높이)을 관리해 보내 준다. RCS 단독 작업은 홀더 기본 유효
        # 높이(job_sequencer.PROBE_COVERAGE_MM)로 고르게 나눈다.
        super().__init__(
            "cobot","Cobot 설정",
            "로봇 태스크 · 속도 · 장착 홀더를 설정합니다. 홀더는 고르는 즉시 로봇에 적용됩니다(작업 중에는 바꿀 수 없습니다).",
            [
                ("현재 태스크",task_row),
                ("태스크 선택",version_row),
                ("태스크 판",self.nosensor_check),
                # 상한 250 = app.MAX_LINEAR_SPEED_MM_S(로봇 안전 TCP 한계).
                (self.SPEED_FIELD,spin(100,1,250)),
                (self.RATIO_FIELD,spin(100,2,100)),
                (self.SCAN_FIELD,scan_row),
                ("장착 EOAT",eoat_row),
                ("연결 상태",QLabel("● 연결됨")),
                ("마지막 응답",QLabel("12 ms")),
            ],
        )
        refresh.clicked.connect(self.task_refresh_requested)
        self.nosensor_check.toggled.connect(self.nosensor_changed)
        self.task_version_combo.activated.connect(
            lambda index: self.task_version_changed.emit(self.task_version_combo.itemText(index)))
        self.eoat_combo.activated.connect(
            lambda index: self.eoat_changed.emit(self.EOAT_CHOICES[index][0]))

    def eoat_type(self) -> int:
        """지금 고른 장착 EOAT (0 = 노그리퍼, 5 = 5축 홀더, 8 = 8축 홀더)."""
        return self.EOAT_CHOICES[max(self.eoat_combo.currentIndex(), 0)][0]

    def set_eoat_type(self, probes) -> None:
        """저장된 값으로 목록을 맞춘다. 신호는 내지 않는다(불러오기용).

        모르는 값이면 '없음'으로 둔다 — 로봇도 5 · 8 이 아니면 오프셋을 안 쓴다.
        """
        try:
            probes = int(float(probes or 0))
        except (TypeError, ValueError):
            probes = 0
        index = next((i for i, (value, _text) in enumerate(self.EOAT_CHOICES)
                      if value == probes), 0)
        self.eoat_combo.blockSignals(True)
        self.eoat_combo.setCurrentIndex(index)
        self.eoat_combo.blockSignals(False)

    def task_version(self) -> str:
        """지금 고른 태스크 버전 (예: "dusan_v7")."""
        return self.task_version_combo.currentText()

    def set_task_version(self, version: str) -> None:
        """저장된 값으로 목록을 맞춘다. 신호는 내지 않는다(불러오기용).

        목록에 없는 값(지워진 버전 등)이면 기본값으로 둔다.
        """
        index = self.task_version_combo.findText(str(version))
        self.task_version_combo.blockSignals(True)
        self.task_version_combo.setCurrentIndex(index if index >= 0 else 0)
        self.task_version_combo.blockSignals(False)

    def set_nosensor(self, on: bool) -> None:
        """저장된 값으로 체크 상태를 맞춘다. 신호는 내지 않는다(불러오기용)."""
        self.nosensor_check.blockSignals(True)
        self.nosensor_check.setChecked(bool(on))
        self.nosensor_check.blockSignals(False)

    def set_task_status(self, text: str) -> None:
        """29999 응답(task -s · task -p)으로 현재 태스크 표시를 갱신한다 — 명령과 앞 경로는 빼고 「Dusan/…」 부터."""
        text = str(text or "").split("Result: ", 1)[-1]
        text = re.sub(r"/\S*/(?=Dusan/)", "", text).replace("Loaded task: ", "").strip()
        self.task_status_label.setText(text or "확인 전")

    def linear_speed(self) -> int:
        """저장 시 로봇으로 보낼 직선 동작 속도(mm/s)를 돌려준다."""
        return int(self.values().get(self.SPEED_FIELD, 0))

    def speed_ratio(self) -> int:
        """로봇 자체 속도 비율(2~100 %)을 돌려준다."""
        return int(self.values().get(self.RATIO_FIELD, 100))

    def set_scan_ratio(self, percent: int, mm_s: float, source: str) -> None:
        """지금 스캔 줄 속도와 출처를 보인다(신호 없이) — ERUT 에서 받거나 속도 바 · 설정으로 바뀔 때마다."""
        self._scan_ratio_shown = int(percent)
        self.scan_ratio_spin.blockSignals(True)
        self.scan_ratio_spin.setValue(int(percent))
        self.scan_ratio_spin.blockSignals(False)
        where = {"ERUT": "ERUT 에서 받은 값", "ERUT 마지막": "ERUT 에서 마지막으로 받은 값"}.get(source, source)
        self.scan_source_label.setText(f"= {round(mm_s, 1):g} mm/s · {where}")

    def scan_ratio(self) -> int:
        """입력칸의 스캔 줄 속도 [%]."""
        return int(self.scan_ratio_spin.value())

    def scan_ratio_edited(self) -> bool:
        """마지막으로 보인 값에서 손으로 바꿨는가 — 「저장」 때 이때만 스캔 속도를 바꾼다."""
        return self.scan_ratio() != self._scan_ratio_shown

    def restore_saved_values(self) -> None:
        """「변경 취소」 — 폼 값과 함께 스캔 속도 칸도 보이던 값으로 되돌린다."""
        super().restore_saved_values()
        self.scan_ratio_spin.blockSignals(True)
        self.scan_ratio_spin.setValue(self._scan_ratio_shown)
        self.scan_ratio_spin.blockSignals(False)


class ConnectionSettingsScreen(FormScreen):
    #: '차량 제어' 목록 -> 앱이 쓰는 값. 앞의 것이 기본.
    #: 자동 = 차량 상태가 들어오면 차량으로, 없으면 더미로 스스로 고른다.
    VEHICLE_MODES = {"자동 (차량이 있으면 차량)": "auto",
                     "더미 (차량 없이)": "dummy",
                     "ROS 차량 노드 고정": "vehicle"}
    #: 목록에서 고르는 즉시 나간다 — 저장을 눌러야만 바뀌면, 바꿔 놓고도
    #: 차량이 안 움직이는 이유를 알기 어렵다(실제로 그렇게 헤맸다).
    vehicle_mode_changed = pyqtSignal(str)
    #: RCS 명령을 받는 AGV 제어 노드(AGV 담당 steer_agv)가 어디 있나(2026-11-24). 내부면 차량 제어가 「ROS 차량
    #: 노드 고정」일 때 RCS 가 자식으로 띄운다(같은 ROS 도메인). 외부 PC 면 그 PC 에서 띄운 노드에 붙는다.
    AGV_NODE_MODES = {"RCS 내부 프로그램 (이 PC)": "internal", "외부 PC (그 PC 에서 실행)": "external"}
    #: 예전 저장값 → 지금 이름.
    OLD_AGV_NODE_LABELS = {"RCS 에서 실행 (내장)": "RCS 내부 프로그램 (이 PC)",
                           "외부 (다른 PC · 따로 실행)": "외부 PC (그 PC 에서 실행)"}
    EXTERNAL_PC_FIELD = "외부 PC 주소"
    #: 내부 프로그램에만 쓰는 칸 — 외부 PC 면 그 PC 의 노드 설정이 정한다.
    INTERNAL_ONLY_FIELDS = ("PLC 명령 쓰기", "AGV 조작 패널", "마커 카메라", "마커 보정 파일")
    PLC_WRITE_MODES = {"켬 (명령을 PLC 에 씀)": True, "끔 (읽기만)": False}
    AGV_PANEL_MODES = {"끔": False, "켬 (AGV 담당 조작 패널 창)": True}
    AGV_FIELDS = ("AGV 제어 노드", "PLC 주소", "PLC 포트", "PLC 명령 쓰기", "AGV 조작 패널",
                  "마커 카메라", "마커 보정 파일")

    """협동로봇, 차량, ERUT 의 연결 정보를 한 화면에서 설정한다(PLC 는 차량 노드가 맡는다).

    PLC 와는 차량(AGV) 노드만 통신한다. 이 화면은 차량 상태로 본 PLC 연결(오류 701 PLC_COMM_LOST 면
    「연결 실패」)을 보여 주고, 끊겼으면 「PLC 다시 연결」로 차량에 리셋을 보낸다(2026-11-20 — AGV 판
    인터페이스에는 PLC 전용 필드 · 서비스가 없다).

    로봇 연결/연결 해제도 **이 화면에서만** 한다. 예전에는 Cobot 수동 제어와
    TPAC 설정이 각자 연결 버튼을 갖고 있어서, 어느 화면에서 무엇에 붙어
    있는지 알기 어려웠고 주소도 화면마다 따로 입력해야 했다.
    """

    ROBOT_IP_FIELD = "협동로봇 IP"
    ROBOT_PORT_FIELD = "Modbus 포트"

    DISPLAY_LABELS = {
        "협동로봇 IP": "IP", "Dashboard 포트": "Dashboard",
        "Primary 포트": "Primary", "Modbus 포트": "Modbus",
        "ERUT Broker 주소": "주소", "ERUT 포트": "포트",
        "ERUT 장치 ID": "장치 ID", "ERUT 계정": "계정", "ERUT 비밀번호": "비밀번호",
        "AGV 제어 노드": "받는 노드 위치", "AGV 노드 상태": "받는 노드",
        "PLC 연결": "PLC (노드 보고)",
    }

    #: 값이 바뀌면 ERUT 에 다시 붙는 항목. 비워 둘 수 있다 — 주소나 장치 ID 가
    #: 비어 있으면 ERUT 에 붙지 않는다(RCS 단독).
    ERUT_FIELDS = ("ERUT Broker 주소", "ERUT 포트", "ERUT 장치 ID",
                   "ERUT 계정", "ERUT 비밀번호")

    connect_requested = pyqtSignal()
    disconnect_requested = pyqtSignal()
    # ERUT 브로커 접속 · 해제(2026-11-26) — 해제하고 값을 바꾼 뒤 다시 접속할 수 있게.
    erut_connect_requested = pyqtSignal()
    erut_disconnect_requested = pyqtSignal()
    #: 「로봇 VNC 열기」 — 이 로봇엔 티치 펜던트를 달지 않아 화면을 VNC 로 본다.
    vnc_requested = pyqtSignal()
    #: PLC 다시 연결 — 앱이 차량에 리셋(RobotControl reset=1)을 보낸다(2026-11-20).
    plc_reconnect_requested = pyqtSignal()
    #: 「PLC 포트 확인」 — 노드와 따로, 이 PC 에서 PLC 주소:포트로 TCP 접속해 본다(2026-11-24).
    plc_check_requested = pyqtSignal()
    #: 「차량 모의기로 임시 연결」 — PLC 주소만 이 PC 의 모의기로 돌린다(2026-12-30).
    plc_sim_requested = pyqtSignal()
    #: 모의기의 PLC 주소 — 차량 모의기(vehicle_sim) · 가상 PLC(steer_agv_test_plc) 둘 다 여기서 답한다.
    PLC_SIM_ENDPOINT = ("127.0.0.1", 8501)
    #: 「외부 PC 확인」 — 외부 PC 주소로 ping, ROS 로 그 노드가 보이는지(2026-11-24).
    external_check_requested = pyqtSignal()
    #: 받는 노드 위치를 바꿨다(내부 ↔ 외부 PC) — 저장 전에도 칸을 켜고 끈다.
    agv_node_mode_changed = pyqtSignal(str)

    def __init__(self):
        # 차량(AMR·리프트·아웃트리거)을 무엇으로 움직일지. 더미는 장비 없이
        # 순서만 흉내 내고, ROS 차량 노드는 차량 담당자의 제어 노드
        # (vehicle_interfaces: robot_status / set_job / robot_control /
        # manual_command)로 실제로 움직인다. 기본은 더미.
        vehicle_mode=TouchComboBox(); vehicle_mode.addItems(list(self.VEHICLE_MODES))
        vehicle_mode.activated.connect(
            lambda index, c=vehicle_mode: self.vehicle_mode_changed.emit(c.itemText(index)))
        def combo(items) -> TouchComboBox:
            box = TouchComboBox(); box.addItems(list(items))
            return box
        # AGV 제어 노드 — 어디서 띄우나 · PLC 주소(2026-11-24). 상태는 입력칸이 아니라 표시.
        self.agv_state_label = QLabel("꺼짐"); self.agv_state_label.setWordWrap(True)
        self.agv_state_label.setObjectName("Muted")
        self.ros_domain_label = QLabel()
        self.ros_domain_label.setWordWrap(True); self.ros_domain_label.setObjectName("Muted")
        self._ros_domain_pending = False
        ros_domain = line(""); ros_domain.setPlaceholderText("비우면 셸 환경 그대로 — 저장하면 바로 다시 붙습니다")
        # 외부 PC 주소 — 외부 PC 에서 받을 때 그 PC 를 확인(ping)하는 데 쓴다. ROS 는 주소가 아니라 같은 도메인으로 붙는다.
        external_pc = line(""); external_pc.setPlaceholderText("예: 192.168.11.13 (확인용)")
        marker_calibration = line("")
        marker_calibration.setPlaceholderText("비우면 src/agv_controller/steer_agv/…/camera_1152x864.yaml")
        # PLC 연결 상태 — 차량 상태(robot_status.error_code 701)로 본다(입력칸이 아니라 표시).
        self.plc_state_label = QLabel("● 모름"); self.plc_state_label.setWordWrap(True)
        self.plc_state_label.setProperty("plc", "unknown")
        super().__init__(
            "connection","연결 설정",
            "각 장비의 유선 연결 정보를 설정합니다. 변경한 값은 다음 연결 시도부터 적용됩니다.",
            [
                ("협동로봇",None),
                ("협동로봇 IP",line("192.168.227.134")),
                ("Dashboard 포트",spin(29999,1,65535)),
                ("Primary 포트",spin(30001,1,65535)),
                ("Modbus 포트",spin(502,1,65535)),
                # PLC 통신은 차량(AMR) 노드가 맡는다 — RCS 에는 PLC 접속 칸이 없고, 차량 상태로 본
                # 연결 상태를 보이며 끊기면 다시 연결(차량 리셋)을 시킨다(2026-11-20).
                ("차량",None),
                ("차량 제어",vehicle_mode),
                ("AGV 제어 노드",combo(self.AGV_NODE_MODES)),
                (self.EXTERNAL_PC_FIELD,external_pc),
                ("PLC 주소",line("192.168.11.10")),
                ("PLC 포트",spin(8501,1,65535)),
                ("PLC 명령 쓰기",combo(self.PLC_WRITE_MODES)),
                ("AGV 조작 패널",combo(self.AGV_PANEL_MODES)),
                # 곡판 ALIGN 용 마커 노드(2026-11-30) — RCS 가 AGV 노드와 함께 띄운다. 보정 파일을 비우면
                # 워크스페이스 src/agv_controller/steer_agv/steer_agv_marker/config/camera_1152x864.yaml. 카메라는 현장 PC 의
                # udev 고정 이름 /dev/camera_qr(AGV 담당 실행 명령과 같다, 2026-12-02 — 예전 /dev/video2).
                ("마커 카메라",line("/dev/camera_qr")),
                ("마커 보정 파일",marker_calibration),
                ("AGV 노드 상태",self.agv_state_label),
                ("ROS 도메인 ID",ros_domain),
                ("ROS 도메인",self.ros_domain_label),
                ("PLC 연결",self.plc_state_label),
                # 외부 통신은 ERUT MQTT 하나다(사내 MC MQTT 는 2026-10-07 에 뺐다).
                # 접속 정보는 ERUT 가 알려 준다(나중에는 랜선으로 ERUT 쪽 PC). 비어
                # 있으면 붙지 않는다 — 예전에는 127.0.0.1 로 붙었다(2026-10-14).
                ("ERUT 접속",None),
                ("ERUT Broker 주소",line("")),
                ("ERUT 포트",spin(1883,1,65535)),
                ("ERUT 장치 ID",line("")),
                # 계정은 ERUT 가 정해 알려 준다. 비밀번호는 화면에 보이지 않게.
                ("ERUT 계정",line("")),
                ("ERUT 비밀번호",_password_line()),
            ],
            columns=3,
        )
        # 로봇 화면(티치 펜던트 대신) — Modbus 칸 바로 아래(2026-11-05). 입력칸의
        # IP 를 그대로 쓴다(저장 전 값이어도).
        self.vnc_btn=QPushButton("로봇 VNC 열기"); self.vnc_btn.setObjectName("SettingsButton")
        self.vnc_btn.clicked.connect(self.vnc_requested.emit)
        self._section_forms["협동로봇"].addRow(QLabel(""), self.vnc_btn)
        self._build_connection_controls()       # 그 아래 연결 상태 · [연결] [연결 해제]
        self._build_plc_controls()
        self._build_check_controls()
        # 「ROS 도메인」 표시는 칸을 고치는 대로 · 저장 뒤 바로 바뀐다(2026-11-26).
        domain_field = self.field("ROS 도메인 ID")
        if domain_field is not None:
            domain_field.textChanged.connect(lambda _text: self.set_ros_domain_state())
        self.set_ros_domain_state()

    def _insert_below(self, field: str, widget: QWidget) -> None:
        """차량 칸의 `field` 줄 바로 아래에 이름 없는 줄을 넣는다."""
        form = self._section_forms["차량"]
        row, _role = form.getWidgetPosition(self._fields[field])
        form.insertRow(row + 1, QLabel(""), widget)

    def _check_row(self, text: str, signal) -> tuple[QPushButton, QLabel, QWidget]:
        box = QWidget(); column = QVBoxLayout(box); column.setContentsMargins(0, 0, 0, 0); column.setSpacing(4)
        button = QPushButton(text); button.setObjectName("SettingsButton"); button.clicked.connect(signal.emit)
        result = QLabel(""); result.setObjectName("Muted"); result.setWordWrap(True)
        column.addWidget(button); column.addWidget(result)
        return button, result, box

    def _build_check_controls(self) -> None:
        """「외부 PC 확인」(외부 PC 주소 아래) · 「PLC 포트 확인」(PLC 포트 아래) — 2026-11-24."""
        self.external_check_btn, self.external_check_label, box = self._check_row(
            "외부 PC 확인", self.external_check_requested)
        self.external_check_btn.setToolTip("외부 PC 주소로 ping 하고, ROS 로 그 PC 의 AGV 노드(차량 상태)가 보이는지 봅니다.")
        self._insert_below(self.EXTERNAL_PC_FIELD, box)
        self.plc_check_btn, self.plc_check_label, box = self._check_row("PLC 포트 확인", self.plc_check_requested)
        self.plc_check_btn.setToolTip("AGV 노드와 따로, 이 PC 에서 PLC 주소:포트로 TCP 접속만 해 보고 바로 끊습니다"
                                      "(아무것도 보내지 않습니다).")
        # 임시 연결 — 저장하지 않는다. PLC 주소 칸은 그대로 두고, 끝내거나 RCS 를 다시 켜면 그 주소로 돌아간다.
        self._plc_sim = False
        self.plc_sim_btn = QPushButton(); self.plc_sim_btn.setObjectName("SettingsButton")
        self.plc_sim_btn.clicked.connect(self.plc_sim_requested.emit)
        self.plc_sim_btn.setToolTip("이 PC 에서 켠 차량 모의기(127.0.0.1:8501)를 PLC 로 씁니다. 저장하지 않습니다 — "
                                    "RCS 를 다시 켜면 원래 PLC 주소로 돌아갑니다.")
        box.layout().insertWidget(1, self.plc_sim_btn)
        self.set_plc_sim(False)
        self._insert_below("PLC 포트", box)
        mode = self.field("AGV 제어 노드")
        mode.currentIndexChanged.connect(lambda _i: self._update_agv_mode_fields())
        mode.currentIndexChanged.connect(lambda _i: self.agv_node_mode_changed.emit(self.agv_node_mode()))
        self._update_agv_mode_fields()

    def _update_agv_mode_fields(self) -> None:
        """받는 노드 위치에 맞게 칸을 켜고 끈다 — 외부 PC 주소는 외부일 때만, 쓰기 · 조작 패널은 내부일 때만."""
        if not hasattr(self, "external_check_btn"):
            return
        external = self.agv_node_mode() == "external"
        for name, on in ((self.EXTERNAL_PC_FIELD, external), *((n, not external) for n in self.INTERNAL_ONLY_FIELDS)):
            widget = self.field(name)
            if widget is not None:
                widget.setEnabled(on)
                widget.setToolTip("" if on else ("외부 PC 에서 받을 때만 씁니다." if name == self.EXTERNAL_PC_FIELD
                                                 else "RCS 내부 프로그램일 때만 씁니다 — 외부 PC 노드는 그 PC 설정을 따릅니다."))
        self.external_check_btn.setEnabled(external)

    def apply_values(self, values: dict[str, object]) -> None:
        values = dict(values)
        old = str(values.get("AGV 제어 노드", ""))
        if old in self.OLD_AGV_NODE_LABELS:
            values["AGV 제어 노드"] = self.OLD_AGV_NODE_LABELS[old]
        super().apply_values(values)
        self._update_agv_mode_fields()

    def external_pc_address(self) -> str:
        return str(self.values().get(self.EXTERNAL_PC_FIELD, "") or "").strip()

    @staticmethod
    def _set_kind(label: QLabel, kind: str) -> None:
        """글자 색 — "StatusGood" · "StatusWarn" · "StatusDanger" · "Muted"."""
        if label.objectName() != kind:
            label.setObjectName(kind)
            label.style().unpolish(label)
            label.style().polish(label)

    def set_receiver(self, text: str, kind: str = "Muted") -> None:
        """받는 노드 — 지금 RCS 명령을 실제로 받는 AGV 노드가 어디인지(내부 프로그램 · 외부 PC · 없음)."""
        self.agv_state_label.setText(text)
        self._set_kind(self.agv_state_label, kind)

    def set_plc_check(self, text: str, kind: str = "Muted") -> None:
        self.plc_check_label.setText(text)
        self._set_kind(self.plc_check_label, kind)

    def set_external_check(self, text: str, kind: str = "Muted") -> None:
        self.external_check_label.setText(text)
        self._set_kind(self.external_check_label, kind)

    def _build_plc_controls(self) -> None:
        """「PLC 다시 연결」 · 결과 줄 — 차량 칸 아래(2026-11-20)."""
        self.plc_reconnect_btn = QPushButton("PLC 다시 연결"); self.plc_reconnect_btn.setObjectName("SettingsButton")
        self.plc_reconnect_btn.clicked.connect(self.plc_reconnect_requested.emit)
        self._section_forms["차량"].addRow(QLabel(""), self.plc_reconnect_btn)
        self.plc_message = QLabel(""); self.plc_message.setObjectName("Muted"); self.plc_message.setWordWrap(True)
        self._section_forms["차량"].addRow(QLabel(""), self.plc_message)
        self.set_plc_reconnect_enabled(False, "차량 상태가 들어오지 않습니다.")

    #: PLC 상태 → (표시 글자, 색 이름). "" = 모름(차량 상태가 안 온다).
    PLC_TEXTS = {"CONNECTED": ("연결됨", "StatusGood"), "FAILED": ("연결 실패", "StatusDanger")}

    def set_plc_state(self, state: str, error: str = "") -> None:
        """차량 상태로 본 PLC 연결 — "CONNECTED" · "FAILED"(오류 701) · "" 모름."""
        text, kind = self.PLC_TEXTS.get(state, ("모름", "Muted"))
        if state == "FAILED" and error:
            text += f" — {error}"
        self.plc_state_label.setText(f"● {text}")
        self.plc_state_label.setToolTip(
            "차량 노드가 PLC 통신 끊김(오류 701 PLC_COMM_LOST)을 내면 「연결 실패」, 차량 상태가 오고 "
            "701 이 없으면 「연결됨」입니다.")
        if self.plc_state_label.objectName() != kind:
            self.plc_state_label.setObjectName(kind)
            self.plc_state_label.style().unpolish(self.plc_state_label)
            self.plc_state_label.style().polish(self.plc_state_label)

    # ---- AGV 제어 노드 (2026-11-24) ------------------------------------------------
    def _combo_value(self, field: str, table: dict, default):
        box = self.field(field)
        return table.get(box.currentText(), default) if box is not None else default

    def agv_node_mode(self) -> str:
        """"internal"(RCS 가 띄움) 또는 "external"(다른 PC · 따로 띄운 노드에 붙음)."""
        return self._combo_value("AGV 제어 노드", self.AGV_NODE_MODES, "internal")

    @property
    def plc_sim(self) -> bool:
        """차량 모의기에 임시 연결 중인가."""
        return self._plc_sim

    def set_plc_sim(self, on: bool) -> None:
        self._plc_sim = bool(on)
        self.plc_sim_btn.setText("임시 연결 끝내기" if on else "차량 모의기로 임시 연결")

    def plc_endpoint(self) -> tuple[str, int]:
        """PLC 주소 · 포트 — 임시 연결 중이면 칸에 적힌 값 대신 모의기."""
        if getattr(self, "_plc_sim", False):
            return self.PLC_SIM_ENDPOINT
        values = self.values()
        return (str(values.get("PLC 주소", "") or "192.168.11.10").strip(),
                int(values.get("PLC 포트") or 8501))

    def plc_writes(self) -> bool:
        return bool(self._combo_value("PLC 명령 쓰기", self.PLC_WRITE_MODES, True))

    def agv_panel(self) -> bool:
        return bool(self._combo_value("AGV 조작 패널", self.AGV_PANEL_MODES, False))

    def marker_settings(self) -> tuple[str, str]:
        """(마커 카메라 장치, 마커 보정 파일 — 비면 워크스페이스에서 찾음)."""
        values = self.values()
        return (str(values.get("마커 카메라", "") or "").strip() or "/dev/camera_qr",
                str(values.get("마커 보정 파일", "") or "").strip())

    def set_ros_domain_state(self, pending: bool = False) -> None:
        """「ROS 도메인」 표시 — 지금 쓰는 도메인(ROS_DOMAIN_ID)과 칸에 넣은 값이 다르면 그것도 적는다(2026-11-26).

        예전에는 켤 때 한 번만 적어, 값을 바꿔 저장해도 RCS 를 다시 켜야 표시가 바뀌었다. `pending` 이면
        저장했지만 작업 중이라 아직 적용하지 않은 것이다.
        """
        self._ros_domain_pending = bool(pending)
        domain = os.environ.get("ROS_DOMAIN_ID", "") or "0"
        local_only = os.environ.get("ROS_LOCALHOST_ONLY", "") == "1"
        text = (f"지금 {domain}" + (" · 이 PC 안에서만(ROS_LOCALHOST_ONLY=1)" if local_only else " · 네트워크에 열림")
                + " — 외부 PC 는 같은 도메인으로 붙는다")
        wanted = self.ros_domain_setting() if getattr(self, "_fields", None) else ""
        if wanted and wanted != domain:
            if not (wanted.isdigit() and 0 <= int(wanted) <= 232):
                text += f"\n입력 {wanted} — 0~232 만 됩니다"
            elif pending:
                text += f"\n저장 {wanted} — 작업 중이라 멈춘 뒤 다시 저장하면 적용합니다"
            else:
                text += f"\n입력 {wanted} — 저장하면 {wanted} 로 다시 붙습니다"
        self.ros_domain_label.setText(text)

    def ros_domain_setting(self) -> str:
        """「ROS 도메인 ID」 칸(빈 글자 = 환경 그대로). 다음 실행부터 적용된다."""
        return str(self.values().get("ROS 도메인 ID", "") or "").strip()

    def set_agv_state(self, text: str) -> None:
        self.agv_state_label.setText(text)

    def set_plc_reconnect_enabled(self, on: bool, reason: str = "") -> None:
        """「PLC 다시 연결」을 누를 수 있는지 — PLC 가 끊겼을 때만. `reason` 은 못 누르는 까닭(풍선 도움말)."""
        self.plc_reconnect_btn.setEnabled(bool(on))
        self.plc_reconnect_btn.setToolTip("" if on else reason)

    def set_plc_message(self, text: str) -> None:
        self.plc_message.setText(text)

    def _build_connection_controls(self) -> None:
        """저장과는 별개로 지금 바로 연결/해제를 걸 수 있는 조작부 — 장비 칸 안에 둔다(2026-11-26).

        협동로봇: Modbus 칸 아래에 상태 · [연결] [연결 해제] · 결과 글. 예전에는 저장 버튼 줄에 얹어
        어느 장비 연결인지 헷갈렸다. 연결 시도 중에도 [연결 해제]로 시도를 멈출 수 있다(set_connecting).
        ERUT: 비밀번호 칸 아래에 상태 · [접속] [해제] — 해제하고 값을 바꾼 뒤 다시 접속한다.
        """
        def link_row(state: QLabel, first: QPushButton, second: QPushButton) -> QWidget:
            box = QWidget(); row = QHBoxLayout(box); row.setContentsMargins(0, 0, 0, 0); row.setSpacing(8)
            row.addWidget(state); row.addWidget(first, 1); row.addWidget(second, 1)
            return box

        self.link_state=QLabel("● 연결 안 됨"); self.link_state.setObjectName("StatusDanger")
        self.connect_btn=QPushButton("연결")
        self.connect_btn.setObjectName("PrimarySettingsButton")
        self.connect_btn.clicked.connect(self.connect_requested.emit)
        self.disconnect_btn=QPushButton("연결 해제")
        self.disconnect_btn.setObjectName("SettingsButton")
        self.disconnect_btn.setEnabled(False)
        self.disconnect_btn.clicked.connect(self.disconnect_requested.emit)
        robot_form = self._section_forms["협동로봇"]
        robot_form.addRow(QLabel(""), link_row(self.link_state, self.connect_btn, self.disconnect_btn))
        self.link_message = QLabel(""); self.link_message.setObjectName("Muted"); self.link_message.setWordWrap(True)
        robot_form.addRow(QLabel(""), self.link_message)
        self._connecting = False

        self.erut_state = QLabel("● 연결 안 됨"); self.erut_state.setObjectName("StatusDanger")
        self.erut_connect_btn = QPushButton("접속"); self.erut_connect_btn.setObjectName("PrimarySettingsButton")
        self.erut_connect_btn.clicked.connect(self.erut_connect_requested.emit)
        self.erut_disconnect_btn = QPushButton("해제"); self.erut_disconnect_btn.setObjectName("SettingsButton")
        self.erut_disconnect_btn.setEnabled(False)
        self.erut_disconnect_btn.clicked.connect(self.erut_disconnect_requested.emit)
        erut_form = self._section_forms.get("ERUT 접속")
        if erut_form is not None:
            erut_form.addRow(QLabel(""), link_row(self.erut_state, self.erut_connect_btn, self.erut_disconnect_btn))

    def set_erut_state(self, enabled: bool, connected: bool, halted: bool = False) -> None:
        """ERUT 접속 상태 — 켜 둔(enabled) 동안은 붙는 중이어도 [해제]로 멈출 수 있다."""
        if halted:
            text, name = "● ID 중복", "StatusDanger"
        elif connected:
            text, name = "● 연결됨", "StatusOk"
        elif enabled:
            text, name = "● 접속 중", "StatusWarn"
        else:
            text, name = "● 연결 안 됨", "StatusDanger"
        self.erut_state.setText(text)
        self.erut_state.setObjectName(name)
        style = self.erut_state.style(); style.unpolish(self.erut_state); style.polish(self.erut_state)
        self.erut_connect_btn.setEnabled(not enabled or halted)
        self.erut_disconnect_btn.setEnabled(enabled)

    def set_connecting(self, on: bool) -> None:
        """로봇 연결 시도 중 — [연결]은 막고 [연결 해제]로 시도를 멈출 수 있게 한다."""
        self._connecting = bool(on)
        if on:
            self.link_state.setText("● 연결 중")
            self.link_state.setObjectName("StatusWarn")
            style = self.link_state.style(); style.unpolish(self.link_state); style.polish(self.link_state)
            self.connect_btn.setEnabled(False)
            self.disconnect_btn.setEnabled(True)
        elif self.link_state.text() == "● 연결 중":
            self.set_link_state(False)

    def erut_endpoint(self) -> dict:
        """ERUT 접속 값. 주소 · 장치 ID 는 비어 있을 수 있다(그러면 붙지 않는다)."""
        values = self.values()
        return {
            "host": str(values.get("ERUT Broker 주소", "")).strip(),
            "port": int(values.get("ERUT 포트") or 1883),
            "device_id": str(values.get("ERUT 장치 ID", "")).strip(),
            "username": str(values.get("ERUT 계정", "")).strip(),
            "password": str(values.get("ERUT 비밀번호", "")),
        }

    def robot_ip(self) -> str:
        return str(self.values().get(self.ROBOT_IP_FIELD, "")).strip()

    def robot_port(self) -> int:
        return int(self.values().get(self.ROBOT_PORT_FIELD, 502))

    def set_link_message(self, text: str) -> None:
        """연결 시도 결과를 글자로 알린다.

        버튼만 있고 결과가 안 보이면 눌러도 됐는지 알 수 없다 — 실패 사유
        (노드 미동작, 주소 오류 등)를 이 자리에 그대로 보여 준다. 협동로봇 칸의 연결 버튼 아래다
        (2026-11-26 — 예전에는 저장 버튼 줄 아래였다).
        """
        self.link_message.setText(text)

    def set_link_state(self, connected: bool) -> None:
        """연결 상태 표시와 버튼 활성 상태를 함께 갱신한다."""
        self.link_state.setText("● 연결됨" if connected else "● 연결 안 됨")
        self.link_state.setObjectName("StatusOk" if connected else "StatusDanger")
        style=self.link_state.style()
        style.unpolish(self.link_state); style.polish(self.link_state)
        self._connecting = False
        self.connect_btn.setEnabled(not connected)
        self.disconnect_btn.setEnabled(connected)


