"""TPAC 등 외부 Modbus 장비로 로봇 값을 중계하는 화면.

로봇 Modbus(502)를 직접 폴링해 관절/TCP 값을 읽고, 그 값을 이 화면이 여는
Modbus TCP 서버로 다시 내보낸다. 로직은 `services/tpac_bridge`(원본:
`\\wsl.localhost\\...\\src\\tpac_bridge\\modbus_bridge.py`)를 그대로 쓰고,
여기서는 표시만 간추린다: 모니터링은 "주소 + 값" 수준으로, 연결 여부는
배지 색으로 보여준다.

ROS 쪽 `robot_control_node`가 이미 로봇을 폴링하고 있지만 그건 별개의
Modbus 접속이다 — 이 화면은 TPAC이 보는 서버를 독립적으로 열고 켜 두어야
하므로, 운영 UI 프로세스가 로봇에 두 번째 Modbus 클라이언트로 붙는다.

다만 로봇 노드가 이미 붙어 있는데 이 화면에서 또 손으로 "연결"을 누르게
하는 건 불합리하다. 그래서 `robot/status/connected`(ROS, robot_control_node
연결 여부)를 따라 "로봇에서 읽기"를 자동으로 켜고 끄고, 그게 실제로 붙으면
"외부에 제공" 서버도 자동으로 켠다 — `app.py`의 `on_robot_link_changed()`
호출이 그 경로다.
버튼은 다른 IP로 시험하거나 수동으로 다시 걸 때 쓰는 보조 수단으로 남긴다.

작은 화면(펜던트, 저해상도 모니터)에서도 카드가 잘리지 않도록 본문 전체를
QScrollArea에 담는다 — 이 화면은 다른 720px 고정 화면과 달리 입력 항목이
많아 세로 공간을 다 채우지 못할 수 있다.
"""

from __future__ import annotations

import copy
import errno
import os
import time

from PyQt6.QtCore import QObject, Qt, QTimer, pyqtSignal
from PyQt6.QtWidgets import (
    QAbstractItemView, QCheckBox, QComboBox, QFormLayout, QFrame, QHBoxLayout,
    QLabel, QListWidget, QListWidgetItem, QPushButton, QScrollArea, QTableWidget,
    QTableWidgetItem, QVBoxLayout, QWidget,
)

from smr_operator_ui.keypad import TouchComboBox, TouchLineEdit, TouchSpinBox
from smr_operator_ui.screens.all_screens import BaseScreen
from smr_operator_ui.services.tpac_bridge import JOINT_NAMES, OUT_FORMATS, TCP_NAMES, WORD_ORDERS
from smr_operator_ui.services.tpac_bridge.bridge_core import (
    ELITE_STATUS_RANGES, MAPPING_ELITE, MAPPING_UR, MAPPINGS, MIRROR_ELITE, MIRROR_UR,
    ExternalServer, RobotPoller,
)
from smr_operator_ui.services.tpac_bridge.robot_map import (
    CONTROL_TXT, DEFAULT_READ_MAP, OPERATION_TXT, ROBOT_MODE_TXT, RUNNING_TXT,
    clamp_int16, to_uint16,
)

MAX_LOG_LINES = 200
# 외부 요청이 이 시간(초) 안에 한 번도 없으면 TPAC이 끊겼다고 본다.
TPAC_LINK_TIMEOUT_S = 5.0
_SCAN = MIRROR_ELITE["scan"]
#: 「주소 매핑」 드롭다운 (2026-11-25) — TPAC 이 ELITE 협동로봇에 맞춘 판을 새로 만들었다.
MAPPING_LABELS = {
    MAPPING_ELITE: (f"ELITE 로봇 매핑 (로봇 주소 그대로 — CSCAN {_SCAN}~{_SCAN + 7} · "
                    f"pose {MIRROR_ELITE['pose']} · 속도 {MIRROR_ELITE['speed']})"),
    MAPPING_UR: (f"UR 주소 매핑 (관절 {MIRROR_UR['joint']} · pose {MIRROR_UR['pose']} · "
                 f"속도 {MIRROR_UR['speed']} · offset {MIRROR_UR['offset']})"),
}
#: 매핑을 고르면 아래 칸이 이 값으로 바뀐다(그 뒤 손으로 바꿀 수 있다).
#   ELITE 는 로봇 자기 자리 — 280~285 제로점 기준 좌표(평면) · 286 호 위치(Cscan, 0.1mm) ·
#   287 누적 호 길이(Odometer, mm) · 384 베이스 TCP(pose) · 400 실제 TCP 속도. 상태는 ELITE 배치.
#   UR 은 지금까지 쓰던 자리 — pose 400 에 스캔 값, 평면 420, Odometer 430, Cscan 431. 상태는 UR 배치.
MAPPING_PRESETS = {
    MAPPING_ELITE: {"pose_source": "pose", "pose_addr": MIRROR_ELITE["pose"],
                    "speed_addr": MIRROR_ELITE["speed"], "plane_addr": _SCAN,
                    "cscan_addr": _SCAN + 6, "odometer_addr": _SCAN + 7,
                    "ur_mode": False, "elite_status": True},
    MAPPING_UR: {"pose_source": "scan", "pose_addr": MIRROR_UR["pose"],
                 "speed_addr": MIRROR_UR["speed"], "plane_addr": MIRROR_UR["offset"],
                 "cscan_addr": 431, "odometer_addr": 430,
                 "ur_mode": True, "elite_status": False},
}
#: 처음 켤 때(저장값 없음)의 매핑 — 지금까지 쓰던 UR 판.
DEFAULT_MAPPING = MAPPING_UR
#: 저장 형식. 1(키 없음)은 ELITE 를 골라도 주소가 UR 그대로 남던 판 — 불러올 때 매핑 기본값으로 맞춘다.
SERVER_SETTINGS_VERSION = 2


def _port_taken(err) -> bool:
    """서버 시작 실패가 '그 포트를 이미 누가 쓰고 있다'는 뜻인지.

    pyModbusTCP 는 OSError 를 NetworkError 로 한 번 싸서 던진다. Windows 는
    사용 중이면 10048, 다른 프로세스가 독점(IP Helper 포트프록시 등)했거나
    예약 범위면 10013 을 낸다.
    """
    if err is not None and err.args and isinstance(err.args[0], OSError):
        err = err.args[0]
    code = getattr(err, "winerror", None) or getattr(err, "errno", None)
    return code in (errno.EADDRINUSE, 10048, 10013)



class _BridgeSignals(QObject):
    """폴링/서버 스레드에서 온 콜백을 GUI 스레드로 넘기는 신호 모음.

    `RobotPoller`/`ExternalServer`는 자기 스레드에서 콜백을 그냥 부르므로,
    직접 위젯을 만지면 안 된다. 신호로만 emit 하면 Qt가 GUI 스레드로
    큐잉해 안전하게 슬롯을 실행한다.
    """

    data = pyqtSignal(object)
    log = pyqtSignal(str)
    robot_conn = pyqtSignal(bool, str)
    srv_state = pyqtSignal(bool, str)
    srv_request = pyqtSignal(float, str, int, int, int)
    # TPAC 동기 신호(DO[0..2])가 바뀌었다 — (Outputs, 사유). 출력 스레드에서 온다.
    do_changed = pyqtSignal(object, str)


class TpacBridgeScreen(BaseScreen):
    """로봇 Modbus 값을 읽어 TPAC 등 외부 Modbus 장비에 서버로 제공한다."""

    # 실제 TPAC(외부 마스터)이 서버에서 값을 읽어가고 있는지. 상단 바
    # 배지가 이 신호를 구독한다.
    tpac_link_changed = pyqtSignal(bool)
    # 「외부에 제공」 주소 배치(매핑 · 포즈 · 평면 · Odometer · Cscan · UR 배치 · 동기 신호)를
    # 바꿨다 — 앱이 설정 범위 "tpac_bridge" 로 저장한다(껐다 켜도 남게).
    server_settings_changed = pyqtSignal(dict)

    def __init__(self) -> None:
        super().__init__("TPAC 설정 / TCP 인코딩",
                         "로봇에서 읽은 관절·TCP 값을 외부 Modbus 서버로 중계합니다.")
        self.setObjectName("SettingsScreen")

        self.sig = _BridgeSignals()
        self.poller: RobotPoller | None = None
        self.server = ExternalServer(
            on_log=self.sig.log.emit,
            on_state=self.sig.srv_state.emit,
            on_request=self.sig.srv_request.emit,
        )
        self.server.on_signal = self.sig.do_changed.emit
        self._last_ext_request_ts = 0.0
        self._tpac_connected = False
        # 작업 평면(제로점 기준 스캔 좌표) 위치 — 표 갱신용으로 마지막 값만
        # 들고 있는다. 속도는 베이스와 공용이라(둘 다 같은 로봇 동작을
        # 다른 원점 기준으로 볼 뿐이라 변화율은 같다) 따로 계산하지 않는다.
        self._last_plane = [0] * 6
        # 정지 · 초기화 뒤 스캔 좌표를 0 으로 붙든다(2026-11-12) — hold_scan_zero 참고.
        # 값은 붙든 순간의 로봇 진행 상태(290). 그 값이 바뀌면(다음 작업 시작) 놓는다.
        self._scan_zero_hold = False
        self._scan_zero_state: int | None = None
        self._last_data = None
        # 저장값을 칸에 넣는 동안에는 「바뀜 → 저장」을 내지 않는다.
        self._applying_settings = False

        # 본문이 길어질 수 있어 스크롤 영역에 담는다. 작은 화면에서도
        # 아래쪽 표·로그가 잘리지 않고 스크롤로 보인다.
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        scroll.setStyleSheet("QScrollArea, QScrollArea > QWidget > QWidget { background: transparent; }")
        inner = QWidget()
        content = QVBoxLayout(inner)
        content.setContentsMargins(0, 0, 0, 0)
        content.setSpacing(14)
        scroll.setWidget(inner)
        self.body.addWidget(scroll, 1)

        top = QHBoxLayout(); top.setSpacing(14); content.addLayout(top)
        top.addWidget(self._build_robot_card(), 1)
        top.addWidget(self._build_server_card(), 1)

        tables = QHBoxLayout(); tables.setSpacing(14); content.addLayout(tables)
        tables.addWidget(self._build_table_card("읽은 값 (로봇 → 여기)", "read_table"), 1)
        tables.addWidget(self._build_table_card("제공 값 (여기 → 외부)", "serve_table"), 1)

        log_card, log_layout = self.surface("통신 로그")
        self.log_list = QListWidget()
        self.log_list.setMinimumHeight(140)
        log_layout.addWidget(self.log_list)
        content.addWidget(log_card)
        # 같은 내용의 메시지(외부요청 반복 등)를 무한히 쌓지 않고, 이미
        # 있으면 그 줄을 맨 아래로 옮기기만 한다. 메시지 문자열 그대로를
        # 키로 쓴다 — 요청 로그는 who/fc/addr/count가 그대로 문자열에
        # 들어가 있어 내용이 같으면 문자열도 완전히 같다.
        self._log_items: dict[str, QListWidgetItem] = {}

        self.sig.data.connect(self._on_data)
        self.sig.log.connect(self._append_log)
        self.sig.robot_conn.connect(self._on_robot_conn)
        self.sig.srv_state.connect(self._on_srv_state)
        self.sig.srv_request.connect(self._on_srv_request)
        self.sig.do_changed.connect(self._on_do_changed)

        # 외부(TPAC)가 최근에 실제로 읽어갔는지 주기적으로 확인한다.
        # on_request 콜백만으로는 "더 이상 안 읽어간다"를 알 수 없어서다.
        self._link_timer = QTimer(self)
        self._link_timer.timeout.connect(self._check_tpac_link)
        self._link_timer.start(1000)

    # ------------------------------------------------------------ 자동 연동
    def on_robot_link_changed(self, connected: bool) -> None:
        """robot_control_node(ROS)의 로봇 연결 여부를 그대로 따라간다.

        노드가 이미 로봇에 붙어 있는데 이 화면에서 또 수동으로 연결을
        누르게 하는 건 불합리하다는 지적에 따라, 여기서 자동으로 켜고 끈다.
        서버("외부에 제공")는 손대지 않는다 — `_on_robot_conn`에서 로봇 폴링이 실제로
        성공했을 때 자동으로 켠다. 로봇 연결이 잠깐 끊겨도 서버는 계속
        열어 둬, TPAC이 alive 카운터로 정지 여부를 스스로 판단하게 한다.
        """
        if connected:
            if self.poller is None:
                self._start_robot()
        elif self.poller is not None:
            self._stop_robot()

    def _check_tpac_link(self) -> None:
        """외부 요청이 최근에 있었는지로 TPAC 실제 연결 여부를 추정한다."""
        connected = (self.server.running and
                    time.monotonic() - self._last_ext_request_ts < TPAC_LINK_TIMEOUT_S)
        if connected != self._tpac_connected:
            self._tpac_connected = connected
            self.tpac_link_changed.emit(connected)

    def set_robot_endpoint(self, ip: str, port: int | None = None) -> None:
        """"연결 설정"의 협동로봇 주소를 그대로 받아 쓴다.

        이 화면은 로봇 주소의 주인이 아니라 사용자다 — 표시만 하고,
        수정은 "연결 설정" 화면에서만 한다.
        """
        if ip:
            self.robot_ip.setText(ip)
        if port:
            self.robot_port.setValue(int(port))

    # ------------------------------------------------------------ 카드 구성
    def _build_robot_card(self) -> QWidget:
        card, layout = self.surface("로봇에서 읽기")
        form = QFormLayout(); form.setSpacing(8)
        self.robot_ip = TouchLineEdit("192.168.227.134")
        self.robot_port = TouchSpinBox(); self.robot_port.setRange(1, 65535); self.robot_port.setValue(502)
        self.robot_unit = TouchSpinBox(); self.robot_unit.setRange(0, 247); self.robot_unit.setValue(1)
        self.robot_interval = TouchSpinBox(); self.robot_interval.setRange(20, 2000); self.robot_interval.setValue(100)
        self.robot_interval.setSuffix(" ms")
        # 로봇 IP/포트는 "연결 설정" 화면 하나에서만 관리한다 — 같은 주소를
        # 화면마다 따로 입력하다 서로 어긋나는 것을 막는다. 여기서는 그 값을
        # 받아 보여 주기만 하므로 직접 고칠 수 없게 잠근다
        # (app.py `_sync_robot_endpoint` 가 값을 넣어 준다).
        self.robot_ip.setReadOnly(True)
        self.robot_ip.setEnabled(False)
        self.robot_port.setReadOnly(True)
        self.robot_port.setEnabled(False)
        form.addRow("로봇 IP", self.robot_ip)
        form.addRow("포트", self.robot_port)
        form.addRow("Unit ID", self.robot_unit)
        form.addRow("폴링 주기", self.robot_interval)
        layout.addLayout(form)

        # 읽어올 주소만 사용자가 바꿀 수 있게 둔다. 기본값은 로봇 팀
        # config/modbus_registers.json 이 현재 쓰는 자리(robot_map.
        # DEFAULT_READ_MAP)다 — 주소가 바뀌면 여기만 고치면 된다.
        addr_label = QLabel("읽어올 주소"); addr_label.setObjectName("SectionTitle")
        layout.addWidget(addr_label)
        addr_form = QFormLayout(); addr_form.setSpacing(8)
        self.read_scan_addr = TouchSpinBox(); self.read_scan_addr.setRange(0, 9999)
        self.read_scan_addr.setValue(DEFAULT_READ_MAP["scan"])
        self.read_pose_addr = TouchSpinBox(); self.read_pose_addr.setRange(0, 9999)
        self.read_pose_addr.setValue(DEFAULT_READ_MAP["pose"])
        self.read_speed_addr = TouchSpinBox(); self.read_speed_addr.setRange(0, 9999)
        self.read_speed_addr.setValue(DEFAULT_READ_MAP["speed"])
        # 로봇이 직접 주는 실제 TCP 속도(베이스 프레임). 좌표 변화량으로
        # 추정하지 않고 이 값을 그대로 쓴다 — robot_map.REG_TCP_SPEED.
        self.read_tcp_speed_addr = TouchSpinBox(); self.read_tcp_speed_addr.setRange(0, 9999)
        self.read_tcp_speed_addr.setValue(DEFAULT_READ_MAP["tcp_speed"])
        addr_form.addRow("스캔 좌표 (제로점 기준)", self.read_scan_addr)
        addr_form.addRow("TCP pose (베이스 기준)", self.read_pose_addr)
        addr_form.addRow("작업 속도/속도 비율", self.read_speed_addr)
        addr_form.addRow("TCP 속도 (베이스 기준)", self.read_tcp_speed_addr)
        layout.addLayout(addr_form)
        self._read_addr_fields = (self.read_scan_addr, self.read_pose_addr,
                                  self.read_speed_addr, self.read_tcp_speed_addr)

        self.robot_status = QLabel("● 연결 안 됨")
        self.robot_status.setObjectName("StatusDanger")
        layout.addWidget(self.robot_status)

        auto_note = QLabel("로봇 제어 노드가 붙으면 자동으로 연결됩니다. "
                           "아래 버튼은 다른 주소로 시험하거나 수동으로 다시 걸 때만 쓰세요.")
        auto_note.setObjectName("Muted")
        auto_note.setWordWrap(True)
        layout.addWidget(auto_note)

        # 연결/연결 해제는 "연결 설정" 화면 한 곳에서만 한다. 여기서 또 걸 수
        # 있게 두면 같은 로봇에 화면마다 따로 붙는 꼴이 되고, 지금 어느
        # 주소로 붙어 있는지 알기 어려워진다.
        goto = QPushButton("연결 설정")
        goto.setMinimumHeight(52)
        goto.clicked.connect(lambda: self.navigate.emit("connection"))
        layout.addWidget(goto)
        return card

    @staticmethod
    def _shrinkable(combo: QComboBox) -> QComboBox:
        """가장 긴 항목 폭을 고집하지 않게 한다 — 1024 폭에서 카드가 화면을 넘었다.

        펼친 목록에는 문구가 그대로 다 보이고, 닫힌 칸에서만 줄여 보인다.
        """
        combo.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        combo.setMinimumContentsLength(14)
        return combo

    def _build_server_card(self) -> QWidget:
        card, layout = self.surface("외부에 제공 (Modbus 서버)")
        form = QFormLayout(); form.setSpacing(8)
        self.srv_bind_ip = TouchLineEdit("0.0.0.0")
        self.srv_port = TouchSpinBox(); self.srv_port.setRange(1, 65535); self.srv_port.setValue(502)
        self.srv_start_addr = TouchSpinBox(); self.srv_start_addr.setRange(0, 65000); self.srv_start_addr.setValue(0)
        self.srv_fmt = TouchComboBox()
        for key, (label, _n, desc) in OUT_FORMATS.items():
            self.srv_fmt.addItem(f"{label} — {desc}", key)
        self.srv_fmt.setCurrentIndex(list(OUT_FORMATS).index("float32"))
        self._shrinkable(self.srv_fmt)
        self.srv_word_order = TouchComboBox()
        for key, label in WORD_ORDERS.items():
            self.srv_word_order.addItem(label, key)
        # 폭주하는 장치가 스스로 죽는 것을 막는 응답 지연. 0이면 지연 없음.
        self.srv_delay_ms = TouchSpinBox(); self.srv_delay_ms.setRange(0, 5000); self.srv_delay_ms.setValue(0)
        self.srv_delay_ms.setSuffix(" ms")
        self._shrinkable(self.srv_word_order)
        form.addRow("Bind IP", self.srv_bind_ip)
        form.addRow("포트", self.srv_port)
        form.addRow("시작 주소", self.srv_start_addr)
        form.addRow("데이터 타입", self.srv_fmt)
        form.addRow("워드 순서", self.srv_word_order)
        form.addRow("최소 응답 간격", self.srv_delay_ms)
        layout.addLayout(form)

        # 주소 매핑(2026-11-25) — TPAC 이 ELITE 협동로봇에 맞춘 판을 새로 만들었다.
        #   ELITE: ELITE 로봇 자기 주소 그대로 — 280~287 C-scan · 384 pose · 400 속도 · 상태 63~110 등.
        #   UR   : 로봇 매뉴얼(S_series_UserManual_Modbus_Server_Data.xlsx)의 UR 표준 자리 —
        #          관절 270 / pose 400 / 속도 410 / offset 420. UR 판 TPAC 이 그대로 읽는다.
        # 매핑을 고르면 아래 포즈 · 속도 · 평면 · Odometer · Cscan 주소와 UR/ELITE 배치가 그 매핑
        # 기본값(MAPPING_PRESETS)으로 바뀐다. 그 뒤 주소는 손으로 바꿀 수 있다.
        # bridge_core.ExternalServer.mapping 참고.
        self.srv_mapping = TouchComboBox()
        for key in MAPPINGS:
            self.srv_mapping.addItem(MAPPING_LABELS[key], key)
        self.srv_mapping.setCurrentIndex(MAPPINGS.index(DEFAULT_MAPPING))
        self._shrinkable(self.srv_mapping)
        mapping_form = QFormLayout(); mapping_form.setSpacing(8)
        mapping_form.addRow("주소 매핑", self.srv_mapping)
        layout.addLayout(mapping_form)

        extra_note = QLabel("매핑을 바꾸면 아래 주소 · 배치가 그 매핑 기본값으로 바뀝니다 — "
                            "그 뒤 주소를 바꿔 쓸 수 있습니다.")
        extra_note.setObjectName("Muted")
        extra_note.setWordWrap(True)
        layout.addWidget(extra_note)

        # TPAC은 두 버전이 있다: ① 관절·pose·속도·offset 네 자리를 다 읽는
        # 것, ② pose 3개·속도 3개만 읽는 것. ②는 offset(420) 자체를 안
        # 물어보므로, 아래 "작업 평면" 자리를 아무리 채워도 못 읽어간다 —
        # 그런 장비를 위해 pose 자리에 뭘 넣을지 여기서 고른다.
        self.srv_pose_source = TouchComboBox()
        self.srv_pose_source.addItem("실제 TCP (베이스 기준)", "pose")
        self.srv_pose_source.addItem("제로점 기준 스캔 값", "scan")
        self.srv_pose_source.addItem("자동 (스캔 중엔 스캔값, 아니면 실제 TCP)", "auto")
        # TPAC(UR 판)은 로봇이 호를 그리며 훑는 동안의 이동 거리를 받아 평면으로
        # 펴는 장치다. 그러니 UR 기본값은 베이스 좌표가 아니라 제로점 기준
        # 스캔 값이어야 한다. ELITE 는 로봇처럼 pose 자리(384)에 베이스 TCP 를 낸다.
        self.srv_pose_source.setCurrentIndex(1)
        self._shrinkable(self.srv_pose_source)
        # pose · 속도 자리 주소 — 매핑 기본값(UR 400/410, ELITE 384/400)에서 바꿀 수 있다.
        self.srv_pose_addr = TouchSpinBox(); self.srv_pose_addr.setRange(0, 9999)
        self.srv_pose_addr.setValue(MIRROR_UR["pose"])
        self.srv_speed_addr = TouchSpinBox(); self.srv_speed_addr.setRange(0, 9999)
        self.srv_speed_addr.setValue(MIRROR_UR["speed"])
        pose_form = QFormLayout(); pose_form.setSpacing(8)
        pose_form.addRow("포즈 값", self.srv_pose_source)
        pose_form.addRow("포즈 주소", self.srv_pose_addr)
        pose_form.addRow("속도 주소", self.srv_speed_addr)
        layout.addLayout(pose_form)       # 아래 평면 · Odometer · Cscan 주소도 같은 칸에 줄 맞춰 넣는다

        # UR 에서 420~425 는 매뉴얼상 "TCP offset(툴 프레임)"이지만 로봇이 채워 주지 않아 항상
        # 0이었으므로(bridge_core.RobotData.tcp_off), 그 자리를 우리 스캔 좌표(제로점 기준)로 대신
        # 쓴다. ELITE 는 로봇이 같은 값을 내는 280~285 가 기본이다. bridge_core 는 이 블록을
        # 모르므로(주소를 바꿀 수 있는 화면 쪽 설정) 화면(_write_plane_block)에서 직접 쓴다.
        plane_form = pose_form
        self.plane_pos_addr = TouchSpinBox(); self.plane_pos_addr.setRange(0, 9999)
        self.plane_pos_addr.setValue(MIRROR_UR["offset"])
        plane_form.addRow("작업 평면(스캔) 위치 주소", self.plane_pos_addr)
        # TPAC "Robot readings" 화면의 Odometer/Cscan 자리. 로봇이 계산해
        # 주는 **호 길이** 기준 값이다(화면 _write_scan_axis_block 에서 직접 쓴다).
        #   Odometer : 누적 호 길이 [mm]        (로봇 레지스터 287 그대로)
        #   Cscan    : 이번 줄의 호 위 위치 [0.1mm] (로봇 레지스터 286 그대로)
        self.odometer_addr = TouchSpinBox(); self.odometer_addr.setRange(0, 9999)
        self.odometer_addr.setValue(430)
        self.cscan_addr = TouchSpinBox(); self.cscan_addr.setRange(0, 9999)
        self.cscan_addr.setValue(431)
        plane_form.addRow("누적 거리(Odometer) 주소", self.odometer_addr)
        plane_form.addRow("C-scan 위치 주소", self.cscan_addr)

        # UR 배치 — bridge_core.ExternalServer.ur_mode 그대로. UR 로봇
        # 자신의 Modbus 맵(Outputs@1, 버전@256~257, 모드@258, 전원·정지
        # 상태@260~265, 전류@450~451)을 따라 외부에 그대로 채운다.
        # TPAC처럼 UR 기준으로 만들어진 장비가 접속 확인 때 이 자리를
        # 먼저 확인하므로, 비어 있으면 접속을 거부할 수 있다.
        # ELITE 배치 — 같은 일을 ELITE 로봇 자기 자리(63~110 · 306~307 · 500)로 한다
        # (bridge_core.ExternalServer.elite_status). 매핑을 고르면 맞는 쪽만 켜진다.
        self.srv_ur_mode = QCheckBox("UR 배치 — UR 상태 자리 채움 (1 · 256~258 · 260~265 · 450~451)")
        self.srv_ur_mode.setChecked(True)
        layout.addWidget(self.srv_ur_mode)
        self.srv_elite_mode = QCheckBox("ELITE 배치 — ELITE 상태 · 관절 자리 채움 (63~110 · 306~307 · 500)")
        self.srv_elite_mode.setChecked(False)
        layout.addWidget(self.srv_elite_mode)

        # TPAC 엔코더 보드 동기 신호 — DO[0] 방향 / DO[1] 스캔 / DO[2] 리셋을
        # Coil 16~18 과 Register 1 bit 0~2 에 같은 값으로 낸다. 로봇 태스크가
        # 쓰는 스캔 구간(277)·진행 상태(290)로 정하고, 바뀔 때마다 latch 시간
        # 이상 유지한다(services/tpac_bridge/scan_signals.py).
        self.srv_signals = QCheckBox("TPAC 동기 신호 (Coil 16~18 / Reg 1 bit 0~2)")
        self.srv_signals.setChecked(True)
        layout.addWidget(self.srv_signals)
        latch_form = QFormLayout(); latch_form.setSpacing(8)
        self.srv_latch_ms = TouchSpinBox(); self.srv_latch_ms.setRange(20, 1000)
        self.srv_latch_ms.setValue(50); self.srv_latch_ms.setSuffix(" ms")
        latch_form.addRow("신호 최소 유지(Latch)", self.srv_latch_ms)
        layout.addLayout(latch_form)
        self.do_status = QLabel("DO 신호: 서버 정지")
        self.do_status.setObjectName("Muted")
        self.do_status.setWordWrap(True)
        layout.addWidget(self.do_status)

        self.srv_status = QLabel("● 정지됨")
        self.srv_status.setObjectName("StatusDanger")
        layout.addWidget(self.srv_status)

        auto_note = QLabel("'로봇에서 읽기'가 연결되면 자동으로 시작됩니다. "
                           "아래 버튼은 설정을 바꿔 수동으로 다시 시작할 때만 쓰세요.")
        auto_note.setObjectName("Muted")
        auto_note.setWordWrap(True)
        layout.addWidget(auto_note)

        buttons = QHBoxLayout()
        self.srv_start_btn = QPushButton("서버 시작"); self.srv_start_btn.clicked.connect(self._start_server)
        self.srv_stop_btn = QPushButton("정지"); self.srv_stop_btn.setEnabled(False)
        self.srv_stop_btn.clicked.connect(self._stop_server)
        buttons.addWidget(self.srv_start_btn); buttons.addWidget(self.srv_stop_btn)
        layout.addLayout(buttons)

        # 매핑을 바꾸면 아래 주소 · 배치를 그 매핑 기본값으로 바꾼다.
        self.srv_mapping.currentIndexChanged.connect(self._on_mapping_changed)
        # 주소 배치를 바꾸면 저장한다(앱이 "tpac_bridge" 범위로) — 껐다 켜도 고른 매핑이 남는다.
        self.srv_pose_source.currentIndexChanged.connect(self._emit_server_settings)
        for box in (self.srv_pose_addr, self.srv_speed_addr, self.plane_pos_addr,
                    self.odometer_addr, self.cscan_addr, self.srv_latch_ms):
            box.valueChanged.connect(self._emit_server_settings)
        for check in (self.srv_ur_mode, self.srv_elite_mode, self.srv_signals):
            check.toggled.connect(self._emit_server_settings)
        return card

    def _build_table_card(self, title: str, attr: str) -> QWidget:
        card, layout = self.surface(title)
        table = QTableWidget(0, 4)
        table.setHorizontalHeaderLabels(["주소", "항목", "값", "단위"])
        table.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        table.verticalHeader().setVisible(False)
        table.setMinimumHeight(320)
        header = table.horizontalHeader()
        header.setStretchLastSection(False)
        header.setSectionResizeMode(1, header.ResizeMode.Stretch)
        layout.addWidget(table)
        setattr(self, attr, table)
        return card

    # ------------------------------------------------------------ 로봇 폴링
    def _set_read_fields_enabled(self, enabled: bool) -> None:
        # robot_ip / robot_port 는 "연결 설정"이 주인이라 항상 잠긴 채로 둔다
        # (여기서 다시 켜면 잠금이 풀려 버린다).
        for field in (self.robot_unit, self.robot_interval, *self._read_addr_fields):
            field.setEnabled(enabled)

    def _start_robot(self) -> None:
        if self.poller is not None:
            return
        read_map = {
            "scan": self.read_scan_addr.value(),
            "pose": self.read_pose_addr.value(),
            "speed": self.read_speed_addr.value(),
            "tcp_speed": self.read_tcp_speed_addr.value(),
        }
        self.poller = RobotPoller(
            self.robot_ip.text().strip(), self.robot_port.value(),
            self.robot_unit.value(), self.robot_interval.value(),
            on_data=self.sig.data.emit, on_log=self.sig.log.emit,
            on_conn=self.sig.robot_conn.emit, read_map=read_map,
        )
        self._set_read_fields_enabled(False)
        self.robot_status.setText("● 연결 시도 중")
        self.robot_status.setObjectName("Muted")
        self._repolish(self.robot_status)
        self.poller.start()

    def _stop_robot(self) -> None:
        if self.poller is None:
            return
        # 연결 시도 중이면 1초(접속 타임아웃)까지 막혀 있다 — 그 뒤에 끝난다.
        self.poller.stop(wait=2.0)
        self.poller = None
        self._set_read_fields_enabled(True)
        self.robot_status.setText("● 연결 안 됨")
        self.robot_status.setObjectName("StatusDanger")
        self._repolish(self.robot_status)

    # ------------------------------------------------------------ 외부 서버
    def _set_server_fields_enabled(self, enabled: bool) -> None:
        for field in (self.srv_bind_ip, self.srv_port, self.srv_start_addr,
                      self.srv_fmt, self.srv_word_order, self.srv_delay_ms,
                      self.srv_mapping, self.srv_ur_mode, self.srv_elite_mode, self.srv_pose_source,
                      self.srv_pose_addr, self.srv_speed_addr, self.plane_pos_addr,
                      self.odometer_addr, self.cscan_addr,
                      self.srv_signals, self.srv_latch_ms):
            field.setEnabled(enabled)

    def _start_server(self) -> None:
        fmt = self.srv_fmt.currentData()
        word_order = self.srv_word_order.currentData()
        ok = self.server.start(
            host=self.srv_bind_ip.text().strip(), port=self.srv_port.value(),
            start_addr=self.srv_start_addr.value(), mirror=True,
            mapping=self.srv_mapping.currentData(),
            mirror_map={"pose": self.srv_pose_addr.value(), "speed": self.srv_speed_addr.value()},
            elite_status=self.srv_elite_mode.isChecked(),
            fmt=fmt, word_order=word_order, ur_mode=self.srv_ur_mode.isChecked(),
            delay_ms=self.srv_delay_ms.value(),
            # pose 자리에 뭘 낼지는 위 "포즈 값" 콤보로 고른다.
            # offset(420)만 따로 읽는 장비는 "작업 평면" 블록(_write_plane_block)
            # 으로 스캔 좌표를 받지만, pose·속도 두 블록만 읽는 TPAC은 그
            # 자리를 아예 안 물어보므로 이 pose 자리로 골라 보내야 한다.
            pose_source=self.srv_pose_source.currentData(),
            scan_signals=self.srv_signals.isChecked(),
            signal_latch_ms=self.srv_latch_ms.value(),
        )
        if not ok:
            return
        # 화면이 따로 채우는 자리도 서버에 알려 둔다(외부 요청 로그의 '채워지지 않은 주소' 판정).
        self.server.extra_ranges = self._extra_ranges()
        for warning in self.address_overlaps():
            self._append_log(f"[주소 겹침] {warning}")
        self._append_log(f"주소 매핑: {self.srv_mapping.currentText()}")
        if not self.srv_signals.isChecked():
            self.do_status.setText("DO 신호: 꺼짐")
        self._set_server_fields_enabled(False)
        self.srv_start_btn.setEnabled(False)
        self.srv_stop_btn.setEnabled(True)
        self._last_plane = [0] * 6
        self._render_serve_table()

    def _stop_server(self) -> None:
        self.server.stop()
        self._set_server_fields_enabled(True)
        self.srv_start_btn.setEnabled(True)
        self.srv_stop_btn.setEnabled(False)
        self.serve_table.setRowCount(0)
        self.do_status.setText("DO 신호: 서버 정지")

    # ------------------------------------------------------------ 주소 배치 저장 · 겹침
    def server_settings(self) -> dict:
        """저장할 주소 배치 — 매핑 · 포즈(값 · 주소) · 속도 · 평면 · Odometer · Cscan · UR/ELITE 배치 · 동기 신호."""
        return {
            "version": SERVER_SETTINGS_VERSION,
            "mapping": self.srv_mapping.currentData(),
            "pose_source": self.srv_pose_source.currentData(),
            "pose_addr": self.srv_pose_addr.value(),
            "speed_addr": self.srv_speed_addr.value(),
            "plane_addr": self.plane_pos_addr.value(),
            "odometer_addr": self.odometer_addr.value(),
            "cscan_addr": self.cscan_addr.value(),
            "ur_mode": self.srv_ur_mode.isChecked(),
            "elite_status": self.srv_elite_mode.isChecked(),
            "scan_signals": self.srv_signals.isChecked(),
            "latch_ms": self.srv_latch_ms.value(),
        }

    def _fill_server_fields(self, values: dict) -> None:
        """칸에 값을 넣는다(있는 키만). 저장 신호는 내지 않는다."""
        applying, self._applying_settings = self._applying_settings, True
        try:
            for key, combo in (("mapping", self.srv_mapping), ("pose_source", self.srv_pose_source)):
                index = combo.findData(values.get(key))
                if index >= 0:
                    combo.setCurrentIndex(index)
            for key, box in (("pose_addr", self.srv_pose_addr), ("speed_addr", self.srv_speed_addr),
                             ("plane_addr", self.plane_pos_addr), ("odometer_addr", self.odometer_addr),
                             ("cscan_addr", self.cscan_addr), ("latch_ms", self.srv_latch_ms)):
                try:
                    box.setValue(int(values[key]))
                except (KeyError, TypeError, ValueError):
                    pass
            for key, check in (("ur_mode", self.srv_ur_mode), ("elite_status", self.srv_elite_mode),
                               ("scan_signals", self.srv_signals)):
                if key in values:
                    check.setChecked(bool(values[key]))
        finally:
            self._applying_settings = applying

    def _on_mapping_changed(self, _index: int = 0) -> None:
        """작업자가 매핑을 바꿨다 — 아래 주소 · 배치를 그 매핑 기본값으로 바꾸고 저장한다.

        저장값을 불러오는 중에는 바꾸지 않는다(저장된 주소를 그대로 쓴다).
        """
        if self._applying_settings:
            return
        self._fill_server_fields(MAPPING_PRESETS[self.srv_mapping.currentData()])
        self._emit_server_settings()

    def apply_server_settings(self, values: dict) -> None:
        """저장해 둔 주소 배치를 칸에 넣는다. 서버가 다른 배치로 이미 떠 있으면 다시 켠다.

        매핑 기본값을 먼저 깔고 저장된 값을 덮는다. 옛 형식(version 없음)은 ELITE 를 골라도 주소가
        UR 그대로 남던 판이라 주소는 버리고 매핑 기본값을 쓴다.
        """
        values = dict(values or {})
        mapping = values.get("mapping")
        if mapping not in MAPPINGS:
            mapping = self.srv_mapping.currentData()
        before = self.server_settings()
        merged = {"mapping": mapping, **MAPPING_PRESETS[mapping]}
        if int(values.get("version") or 1) >= SERVER_SETTINGS_VERSION:
            merged.update(values)
        else:
            merged.update({k: values[k] for k in ("scan_signals", "latch_ms") if k in values})
        merged["mapping"] = mapping
        self._fill_server_fields(merged)
        if self.server.running and self.server_settings() != before:
            self._append_log("저장된 주소 배치로 서버를 다시 시작합니다.")
            self._stop_server()
            self._start_server()

    def _emit_server_settings(self, *_args) -> None:
        if not self._applying_settings:
            self.server_settings_changed.emit(self.server_settings())

    def _extra_ranges(self) -> list[tuple[int, int, str]]:
        """화면이 직접 채우는 자리(두 매핑 공통) — 작업 평면 6 · Cscan 1 · Odometer 1."""
        plane, odo, cscan = (self.plane_pos_addr.value(), self.odometer_addr.value(),
                             self.cscan_addr.value())
        return [(plane, plane + 5, "작업 평면"), (cscan, cscan, "Cscan"), (odo, odo, "Odometer")]

    def _planned_ranges(self) -> list[tuple[int, int, str]]:
        """지금 칸 값대로 서버를 켜면 채울 자리. UR offset(420)은 뺀다 — 작업 평면이 덮어쓰는 자리다."""
        n = OUT_FORMATS[self.srv_fmt.currentData()][1]
        base = self.srv_start_addr.value()
        out = [(base, base + n + 7, "데이터 · 상태 블록")]
        if self.srv_mapping.currentData() == MAPPING_UR:
            out.append((MIRROR_UR["joint"], MIRROR_UR["joint"] + 5, "UR 관절"))
        pose, speed = self.srv_pose_addr.value(), self.srv_speed_addr.value()
        out += [(pose, pose + 5, "포즈"), (speed, speed + 5, "속도")]
        out += self._extra_ranges()
        if self.srv_ur_mode.isChecked():
            out += [(256, 258, "UR 버전·모드"), (260, 265, "UR 전원·정지"), (450, 451, "UR 전류")]
        if self.srv_elite_mode.isChecked():
            out += list(ELITE_STATUS_RANGES)
        return out

    def address_overlaps(self) -> list[str]:
        """서로 겹치는 자리 — 겹치면 나중에 쓴 값만 남아 TPAC 이 엉뚱한 값을 읽는다."""
        def span(lo: int, hi: int) -> str:
            return str(lo) if lo == hi else f"{lo}~{hi}"

        ranges = self._planned_ranges()
        out = []
        for i, (a0, a1, a_name) in enumerate(ranges):
            for b0, b1, b_name in ranges[i + 1:]:
                if a0 <= b1 and b0 <= a1:
                    out.append(f"{a_name}({span(a0, a1)})와 {b_name}({span(b0, b1)})이 겹칩니다 — "
                               "주소를 옮기세요.")
        return out

    # ------------------------------------------------------------ 콜백 슬롯
    # ------------------------------------------------------------ 정지 · 초기화
    def hold_scan_zero(self, reason: str = "") -> None:
        """TPAC 에 내보내는 스캔 좌표(280~287 중계값)를 0 으로 붙든다(2026-11-12).

        로봇 태스크를 스캔 도중 세우면 발행 스레드도 같이 서서 280~287 에 마지막 스캔
        좌표가 굳는다 — 그대로 중계하면 TPAC 은 로봇이 아직 그 자리에서 스캔하는 줄 안다.
        ERUT 정지(abort) · 장애 해제(reset) · RCS 정지에서 부른다. 정상 완료 뒤에는 부르지
        않는다 — 그때는 마지막 값을 일부러 남긴다(dus6_finish, TPAC 기록에 0 이 섞이지 않게).
        로봇 진행 상태(290)가 붙든 때와 달라지면(다음 작업의 dus6_init 이 0 을 쓴다) 놓는다.
        """
        self._scan_zero_hold = True
        last = self._last_data
        self._scan_zero_state = int(last.scan_state) if last is not None else None
        self._append_log(f"스캔 좌표를 0 으로 고정합니다{' — ' + reason if reason else ''}")
        if last is not None:
            self._on_data(last)          # 다음 폴링을 기다리지 않고 바로 0 을 써 둔다

    def release_scan_zero(self) -> None:
        if self._scan_zero_hold:
            self._scan_zero_hold = False
            self._scan_zero_state = None
            self._append_log("다음 작업이 시작돼 스캔 좌표 0 고정을 풉니다")

    @property
    def scan_zero_held(self) -> bool:
        return self._scan_zero_hold

    def _masked(self, data):
        """붙든 동안은 스캔 좌표만 0 으로 바꾼 사본. 진행 상태가 바뀌면 놓고 원본을 쓴다."""
        if not self._scan_zero_hold:
            return data
        state = int(getattr(data, "scan_state", 0))
        if self._scan_zero_state is None:
            self._scan_zero_state = state
        elif state != self._scan_zero_state:
            self.release_scan_zero()
            return data
        masked = copy.copy(data)
        masked.tcp_scan = [0] * 6
        masked.arc_pos = 0.0
        masked.arc_total = 0.0
        return masked

    def _on_data(self, data) -> None:
        """폴링 스레드가 값을 읽을 때마다(기본 100ms) 불린다."""
        self._last_data = data
        data = self._masked(data)
        if self.server.running:
            self.server.update(data)
            if self.server.mirror:
                if self.server.mapping == MAPPING_UR:
                    self._write_real_speed(data)      # 속도(410)는 UR 자리다
                self._write_plane_block(data)
                self._write_scan_axis_block(data)
        self._render_read_table(data)
        if self.server.running:
            self._render_serve_table(data)

    def _write_real_speed(self, data) -> None:
        """로봇이 직접 주는 실제 TCP 속도(400~405)로 410~415를 덮어쓴다.

        bridge_core.ExternalServer.update()는 좌표 변화량으로 속도를
        추정해(_calc_speed) 이미 410~415에 넣어 뒀는데, 로봇이 레지스터
        400~405로 실제 속도를 직접 주므로 그걸로 덮어쓴다 — 추정값은
        폴링 주기·통신 지연에 따라 흔들리지만 실제값은 그렇지 않다.
        `server.update(data)` 다음에 불려야 한다.

        스캔 좌표를 내는 동안에는 스캔 구간(290 = 6)이 아니면 0 이다 —
        `ExternalServer.speed_live` 참고.
        """
        addr = self.server.mirror_map["speed"]
        speed = data.tcp_spd_real if self.server.speed_live(data) else [0] * 6
        self.server.bridge.set_hr(addr, [to_uint16(v) for v in speed])

    def _write_plane_block(self, data) -> None:
        """작업 평면(제로점 기준 스캔 좌표) 위치를 420~425에 낸다.

        420~425는 매뉴얼상 "TCP offset(툴 프레임)"이지만, 로봇이 그 값을
        채워 주지 않아(RobotData.tcp_off) 항상 0이었다. 그 자리를 우리
        작업에 실제로 필요한 스캔 위치(원점에서 시작하는 값)로 대신 쓴다.
        속도는 베이스/평면 공용이라 여기서 따로 안 낸다 — 평면 좌표는
        베이스 좌표를 제로점만큼 평행이동한 것뿐이라(회전 없음) 속도(위치
        변화율)가 두 좌표계에서 같다. 410~415는 `_write_real_speed`가
        이미 실제 속도로 채웠으니 그걸 그대로 쓰면 된다.
        `server.update(data)` 다음에 불려야 한다 — mirror의 offset 쓰기(0)
        를 우리 값으로 덮어써야 하기 때문이다.
        """
        pose = list(data.tcp_scan)
        self._last_plane = pose
        self.server.bridge.set_hr(self.plane_pos_addr.value(), [to_uint16(v) for v in pose])

    def _write_scan_axis_block(self, data) -> None:
        """호 길이 기준 스캔 축 값(Odometer/Cscan)을 낸다.

        좌표(pose/plane)를 그대로 주면 현(chord)으로 눌리고 호 위치에
        비례하지도 않아 TPAC의 C-scan이 실제 위치와 어긋난다(최대 14.6mm).
        그래서 로봇이 atan2로 직접 계산해 286/287에 낸 **호 길이** 기준
        값(RobotData.arc_pos/arc_total)을 그대로 옮겨 쓴다 — 로봇 레지스터와
        같은 단위를 그대로 따른다: Cscan은 0.1mm, Odometer는 mm.
        `server.update(data)` 다음에 불려야 한다(다른 미러 쓰기와 순서만
        다를 뿐 겹쳐 쓰는 자리는 없다).
        """
        self.server.bridge.set_hr(self.cscan_addr.value(),
                                  [to_uint16(clamp_int16(data.arc_pos * 10))])
        self.server.bridge.set_hr(self.odometer_addr.value(),
                                  [to_uint16(clamp_int16(data.arc_total))])

    def _on_robot_conn(self, ok: bool, message: str) -> None:
        self.robot_status.setText(f"● {message}")
        self.robot_status.setObjectName("StatusGood" if ok else "StatusDanger")
        self._repolish(self.robot_status)
        # 로봇 읽기가 실제로 붙으면 외부 제공 서버를 자동으로 켠다.
        # 사용자가 이미 서버 설정을 손봐 뒀을 수 있으니 값은 화면에 있는
        # 그대로 쓴다. 로봇이 잠깐 끊겨도(ok=False) 서버는 정지하지 않는다.
        if ok and not self.server.running:
            self._start_server()

    def _on_srv_state(self, ok: bool, message: str) -> None:
        self.srv_status.setText(f"● {message}")
        self.srv_status.setObjectName("StatusGood" if ok else "StatusDanger")
        self._repolish(self.srv_status)
        # 1024 미만 포트(502 포함)는 리눅스에서 일반 사용자가 bind할 수
        # 없다("Errno 13 허가 거부"). TPAC이 502 고정이라 포트를 바꿀 수
        # 없으므로, 해결 방법을 로그에 바로 남긴다.
        #
        # python3에 setcap으로 권한을 직접 주면 안 된다 — ROS 2도 같은
        # python3을 쓰는데, capability가 걸린 실행 파일에서는 리눅스 동적
        # 로더가 LD_LIBRARY_PATH를 무시해 버려 ROS 2가 라이브러리를 못
        # 찾고 깨진다(ImportError: librcl_action.so). authbind로 이
        # 프로세스 하나에만 권한을 줘야 한다 — operator-ui/README.md 참고.
        if not ok and _port_taken(getattr(self.server.bridge, "last_error", None)):
            port = self.srv_port.value()
            self.srv_status.setText(f"● 시작 실패 — 포트 {port} 사용 중")
            if os.name == "nt":
                # WSL 의 RCS 로 TPAC 을 넘기려고 걸어 둔 포트프록시가 남아 있는
                # 경우가 흔하다 — svchost(IP Helper)가 502 를 잡고 있다.
                self._append_log(
                    f"[안내] 포트 {port} 를 이 PC 의 다른 프로그램이 쓰고 있습니다. "
                    f"확인: netstat -ano | findstr :{port} — WSL 로 넘기는 포트프록시"
                    f"(svchost · IP Helper)면 관리자 PowerShell 에서 "
                    f"'netsh interface portproxy delete v4tov4 listenport={port} "
                    f"listenaddress=0.0.0.0' 로 지운 뒤 [서버 시작]을 누르세요."
                )
            else:
                self._append_log(
                    f"[안내] 포트 {port} 를 다른 프로그램이 쓰고 있습니다 — 다른 RCS 나 "
                    f"TPAC 브리지가 떠 있는지 확인하세요: ss -ltnp 'sport = :{port}'"
                )
            return
        permission_denied = "Errno 13" in message or "허가 거부" in message or "Permission denied" in message
        if not ok and permission_denied and self.srv_port.value() < 1024:
            self._append_log(
                "[안내] 1024 미만 포트는 일반 사용자 권한으로 열 수 없습니다. "
                "python3에 setcap을 걸면 ROS 2가 깨지니 authbind를 쓰세요 "
                "(최초 1회): sudo apt-get install -y authbind && "
                "sudo touch /etc/authbind/byport/502 && "
                "sudo chmod 500 /etc/authbind/byport/502 && "
                "sudo chown \"$(whoami)\" /etc/authbind/byport/502 — 이후 "
                "'authbind --deep python -m smr_operator_ui'로 실행하세요."
            )

    def _on_do_changed(self, outputs, reason: str) -> None:
        """출력 스레드가 DO 신호를 바꿨다 — 화면에 지금 값을 보인다."""
        self.do_status.setText(
            f"DO 신호: [0] {'Forward' if outputs.direction else 'Backward'} · "
            f"[1] {'스캔 유효' if outputs.scan else '동결'} · "
            f"[2] {'리셋' if outputs.reset else '준비 완료'}  (Reg 1 = {outputs.word})\n{reason}")

    def _on_srv_request(self, ts: float, who: str, fc: int, addr: int, count: int) -> None:
        self._last_ext_request_ts = time.monotonic()
        covers = self.server.covers(addr, count, fc)
        note = "" if covers else "  ⚠ 채워지지 않은 주소"
        self._append_log(f"[외부요청] {who} FC{fc} addr {addr}~{addr + count - 1} ({count}개){note}")

    def _append_log(self, message: str) -> None:
        """같은 내용이면 새로 쌓지 않고 기존 줄을 맨 아래로 옮긴다.

        TPAC처럼 몇 가지 주소를 반복해서 읽는 외부 장치는 매 폴링마다
        같은 문구를 그대로 다시 내보낸다 — 그걸 매번 새 줄로 쌓으면
        로그가 무한히 길어지고 정작 새로운 내용(연결 끊김, 오류)이
        파묻힌다.
        """
        existing = self._log_items.get(message)
        if existing is not None:
            row = self.log_list.row(existing)
            self.log_list.takeItem(row)
            self.log_list.addItem(existing)
        else:
            item = QListWidgetItem(message)
            self.log_list.addItem(item)
            self._log_items[message] = item
            if self.log_list.count() > MAX_LOG_LINES:
                stale = self.log_list.takeItem(0)
                stale_key = next(
                    (key for key, value in self._log_items.items() if value is stale), None)
                if stale_key is not None:
                    del self._log_items[stale_key]
        self.log_list.scrollToBottom()

    # ------------------------------------------------------------ 표 갱신
    def _render_read_table(self, data) -> None:
        """실제 필요한 것만 보여준다: TCP 위치·속도(베이스), 스캔 위치.

        관절값·로봇 상태 코드는 여전히 읽고(외부 제공에 필요) 있지만,
        이 표에는 안 보여준다 — 확인할 게 너무 많으면 정작 봐야 할
        TCP/속도/스캔 값이 묻힌다.
        """
        rows = []
        for i, name in enumerate(TCP_NAMES):
            unit = "0.1mm" if i < 3 else "mRad"
            rows.append((384 + i, name, f"{data.tcp_raw[i]}", unit))
        for i, name in enumerate(TCP_NAMES):
            unit = "mm/s" if i < 3 else "mRad/s"
            rows.append((400 + i, f"속도 {name}", f"{data.tcp_spd_real[i]}", unit))
        for i, name in enumerate(TCP_NAMES):
            unit = "0.1mm" if i < 3 else "mRad"
            rows.append((280 + i, f"스캔 {name}", f"{data.tcp_scan[i]}", unit))
        # TPAC 이 실제로 쓸 스캔 축. 좌표가 아니라 **호 길이** 기준이라
        # C-scan 이 눌리거나(7%) 비선형으로 밀리지(최대 14.6mm) 않는다.
        rows.append((286, "호 위치 (이번 줄)", f"{data.arc_pos:.1f}", "mm"))
        rows.append((287, "호 위치 (누적)", f"{data.arc_total:.0f}", "mm"))
        self._fill_table(self.read_table, rows)

    def _render_serve_table(self, data=None) -> None:
        eng_names = [f"관절 {n.split(' ')[-1].strip('()')}" for n in JOINT_NAMES] + TCP_NAMES
        eng_units = ["deg"] * 6 + ["mm"] * 3 + ["deg"] * 3
        fmt = self.server.fmt
        n_words = OUT_FORMATS[fmt][1]
        step = n_words // 12
        base = self.server.start_addr
        rows = []
        eng = list(data.eng_values()) if data is not None else [None] * 12
        for i, (name, unit) in enumerate(zip(eng_names, eng_units)):
            addr = base + i * step
            value = f"{eng[i]:.2f}" if eng[i] is not None else "-"
            rows.append((addr, name, value, unit))

        status_names = ["Robot Mode", "운전 상태", "Power", "P-Stop", "E-Stop",
                        "제어 방식", "운전 모드", "alive"]
        if data is not None:
            status_vals = [
                ROBOT_MODE_TXT.get(data.robot_mode, str(data.robot_mode)),
                RUNNING_TXT.get(data.running_state, str(data.running_state)),
                str(data.power_on), str(data.protective_stop), str(data.emergency_stop),
                CONTROL_TXT.get(data.control_method, str(data.control_method)),
                OPERATION_TXT.get(data.operation_mode, str(data.operation_mode)),
                str(self.server.alive),
            ]
        else:
            status_vals = ["-"] * 8
        status_base = base + n_words
        for i, (name, value) in enumerate(zip(status_names, status_vals)):
            rows.append((status_base + i, name, value, "-"))

        # 주소 매핑 — UR 은 관절(270)까지, ELITE 는 관절을 ELITE 배치(73~78)로 낸다.
        # pose · 속도 · 평면 · Odometer · Cscan 은 두 매핑 공통(주소는 칸 값).
        if self.server.mirror:
            m = self.server.mirror_map
            ur = self.server.mapping == MAPPING_UR
            tag = "[UR]" if ur else "[ELITE]"
            if ur:
                joint_vals = [str(v) for v in data.joint_raw] if data is not None else ["-"] * 6
                for i, (name, value) in enumerate(zip(JOINT_NAMES, joint_vals)):
                    rows.append((m["joint"] + i, f"[UR] {name}", value, "mRad"))
            # "포즈 값" 콤보로 고른 소스를 그대로 보여준다 — 실제로
            # 서버가 그 자리에 내보내는 값과 항상 같아야 하기 때문이다.
            pose_vals = ([str(v) for v in data.pose_by_source(self.server.pose_source)]
                        if data is not None else ["-"] * 6)
            for i, (name, value) in enumerate(zip(TCP_NAMES, pose_vals)):
                unit = "0.1mm" if i < 3 else "mRad"
                rows.append((m["pose"] + i, f"{tag} {name}", value, unit))
            # 속도는 베이스/평면 공용이다 — 좌표계가 제로점만큼 평행이동한
            # 차이뿐이라 변화율(속도)은 같다. tcp_spd_real은 로봇이 직접
            # 주는 실제 속도(로봇 400~405). 스캔 좌표를 내는 동안 스캔 구간이
            # 아니면 0 이다(ExternalServer.speed_live) — 실제로 낸 값과 같게 보인다.
            if data is not None:
                speed = data.tcp_spd_real if self.server.speed_live(data) else [0] * 6
                speed_vals = [str(v) for v in speed]
            else:
                speed_vals = ["-"] * 6
            for i, (name, value) in enumerate(zip(TCP_NAMES, speed_vals)):
                unit = "mm/s" if i < 3 else "mRad/s"
                rows.append((m["speed"] + i, f"{tag} 속도(Base/평면 공용) {name.split(' ')[-1]}", value, unit))

            # 작업 평면(제로점 기준 스캔 좌표) 위치 — 매뉴얼상 offset 자리
            # (420~425)를 대신 쓴다. 로봇이 offset을 채워 주지 않아 항상
            # 0이었으므로 [UR] offset 행은 따로 보여주지 않는다.
            for i, (name, value) in enumerate(
                    zip(TCP_NAMES, (str(v) for v in self._last_plane))):
                unit = "0.1mm" if i < 3 else "mRad"
                rows.append((self.plane_pos_addr.value() + i, f"[평면] {name}", value, unit))

            # 호 길이 기준 스캔 축 (Odometer/Cscan) — _write_scan_axis_block 참고.
            cscan_val = f"{data.arc_pos:.1f}" if data is not None else "-"
            odo_val = f"{data.arc_total:.0f}" if data is not None else "-"
            rows.append((self.cscan_addr.value(), "[평면] Cscan (호 위치)", cscan_val, "mm"))
            rows.append((self.odometer_addr.value(), "[평면] Odometer (누적)", odo_val, "mm"))

        if self.server.ur_mode:
            if data is not None:
                cur_sum = str(sum(abs(c) for c in data.joint_cur))
                power = str(1 if data.power_on else 0)
                pstop = str(1 if data.protective_stop else 0)
                estop = str(1 if data.emergency_stop else 0)
            else:
                cur_sum = power = pstop = estop = "-"
            rows += [
                (256, "[UR] 컨트롤러 버전", "-", "-"),
                (258, "[UR] Robot Mode", "-", "-"),
                (260, "[UR] Power On", power, "-"),
                (261, "[UR] P-Stop", pstop, "-"),
                (262, "[UR] E-Stop", estop, "-"),
                (450, "[UR] 관절 전류합", cur_sum, "mA"),
            ]
        if self.server.elite_status:
            if data is not None:
                vals = [".".join(str(v) for v in data.version),
                        ROBOT_MODE_TXT.get(data.robot_mode, str(data.robot_mode)),
                        str(data.power_on), str(data.protective_stop), str(data.emergency_stop),
                        RUNNING_TXT.get(data.running_state, str(data.running_state))]
                joints = [str(v) for v in data.joint_raw]
            else:
                vals, joints = ["-"] * 6, ["-"] * 6
            rows += [(63, "[ELITE] 컨트롤러 버전", vals[0], "-"),
                     (66, "[ELITE] Robot Mode", vals[1], "-"),
                     (67, "[ELITE] Power On", vals[2], "-"),
                     (68, "[ELITE] P-Stop", vals[3], "-"),
                     (69, "[ELITE] E-Stop", vals[4], "-")]
            rows += [(73 + i, f"[ELITE] {name}", value, "mRad")
                     for i, (name, value) in enumerate(zip(JOINT_NAMES, joints))]
            rows.append((500, "[ELITE] 운전 상태", vals[5], "-"))
        if self.server.signals is not None:
            do = self.server.signals.current
            # 코일은 레지스터와 주소 공간이 따로라 "Coil 16" 처럼 적는다
            # (데이터 블록의 레지스터 16 과 헷갈리지 않게).
            rows = [
                ("Coil 16", "[TPAC] DO[0] 스캔 방향", "Forward" if do.direction else "Backward", "bit"),
                ("Coil 17", "[TPAC] DO[1] 스캔 플래그", "유효" if do.scan else "동결", "bit"),
                ("Coil 18", "[TPAC] DO[2] 호밍/초기화", "리셋" if do.reset else "준비 완료", "bit"),
                ("Reg 1", "[TPAC] DO 워드 (bit 0~2)", f"{do.word} ({do.word:03b})", "bits"),
            ] + rows
        self._fill_table(self.serve_table, rows)

    @staticmethod
    def _fill_table(table: QTableWidget, rows: list[tuple]) -> None:
        table.setRowCount(len(rows))
        for r, (addr, name, value, unit) in enumerate(rows):
            for c, text in enumerate((str(addr), name, value, unit)):
                item = QTableWidgetItem(text)
                item.setTextAlignment(Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignLeft)
                table.setItem(r, c, item)

    @staticmethod
    def _repolish(widget: QWidget) -> None:
        widget.style().unpolish(widget)
        widget.style().polish(widget)

    # ------------------------------------------------------------ 종료 정리
    def shutdown(self) -> None:
        """앱 종료 시 폴링 스레드와 서버 소켓을 정리한다."""
        self._link_timer.stop()
        self._stop_robot()
        self.server.stop()
