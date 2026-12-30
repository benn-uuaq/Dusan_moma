"""애플리케이션 초기화, 최상위 화면 전환, 서비스 연결을 담당한다."""

from __future__ import annotations

from dataclasses import replace

import math
import os
import platform
import re
import sys
import time
from datetime import datetime
from pathlib import Path
from importlib.resources import files
from types import SimpleNamespace
from typing import Any

from PyQt6.QtCore import QObject, QTimer, Qt, pyqtSignal
from PyQt6.QtGui import QFontDatabase, QGuiApplication
from PyQt6.QtWidgets import (
    QApplication,
    QFrame,
    QHBoxLayout,
    QLabel,
    QMainWindow,
    QMessageBox,
    QStackedWidget,
    QVBoxLayout,
    QWidget,
)

from smr_operator_ui.components import ConnectionBadge
from smr_operator_ui.components.rect_work_view import (
    MAX_PROBE_CHORD_MM, max_safe_arc_mm, probe_chord_mm,
)
from smr_operator_ui.screens import (
    CobotManualScreen, CobotSettingsScreen, ConnectionSettingsScreen,
    ErrorLogScreen, IOStatusScreen, LogFilesScreen, MainScreen, ManualScreen,
    ModeSlotsScreen, RunScreen, ScanSetupScreen, SettingsMenuScreen, SystemSettingsScreen,
    TpacBridgeScreen, VehicleSettingsScreen,
)
from smr_operator_ui.gc_guard import install_gc_guard
from smr_operator_ui.keypad import install_wheel_guard
from smr_operator_ui.state import CyclePhase
from smr_operator_ui.components.speed_bar import SPEED_MAX, SPEED_MIN
from smr_operator_ui.services import (
    DummyMotionAdapter,
    MarkRunner,
    ErutClient,
    ErutSession,
    GridPlan,
    InspectionSimulator,
    JobSequencer,
    RobotNodeSupervisor,
    RosStatusClient,
    SequencerState,
    SettingsService,
    cell_label,
)
from smr_operator_ui.services import calibration
from smr_operator_ui.services.data_recorder import DataRecorder
from smr_operator_ui.services.motion_adapters import SwitchableMotion
from smr_operator_ui.services.agv_node_supervisor import AgvNodeSupervisor
from smr_operator_ui.services.link_probe import LinkProbe, ping, probe_tcp
from smr_operator_ui.services.settings_repository_file import JsonFileSettingsRepository
from smr_operator_ui.services.vehicle_adapters import (
    VehicleAmrAdapter, VehicleFinishAdapter, VehicleLiftAdapter, VehicleOutriggerAdapter, vehicle_fixed,
    vehicle_held,
)
from smr_operator_ui.services.vehicle_client import (
    PARMS_RESULT, PARMS_SERVICE, PLC_COMM_LOST, PLC_MODE_NAMES, PLC_STATE_NAMES, VehicleClient, explain_reject,
)
from smr_operator_ui.services.vehicle_parms import VehicleParmsSender
from smr_operator_ui.services.wrapup_sequence import WrapUpSequence
from smr_operator_ui.services.vehicle_parms import describe as describe_parms
from smr_operator_ui.services.job_sequencer import (
    PROBE_COVERAGE_MM, SCAN_ROW_LIMIT, CellStatus, scan_row_heights,
)
from smr_operator_ui.services.erut_errors import LOW_BATTERY as E_LOW_BATTERY, operator_text
from smr_operator_ui.services.erut_session import (
    SHAPE_CYLINDER,
    SHAPE_CYLINDER_TOP,
    SHAPE_NAMES,
    SHAPE_PLATE,
    CONTACT_LEAD_MS,
    HOME_BUSY_TEXT,
    MSG_AREA_APPLY_PENDING,
    MSG_ARC_LIMIT_CLAMPED,
    MSG_HOLDER_MISMATCH,
    DEFAULT_HOLDER_REACH_MM,
    SCAN_SPEED_MAX,
    holder_scan_speed_max,
)
from smr_operator_ui.services.ros_status_client import TASK_STATE_NAMES
from smr_operator_ui.services.robot_vnc import open_robot_vnc
from smr_operator_ui.services.scan_height import (
    HeightLimits, check_at_lift, plan_start_height, reach_problem,
)
from smr_operator_ui.styles import load_stylesheet

# 「작업 속도」(스캔 외 이동 movel 속도, 레지스터 306)의 상한 [mm/s]. 로봇 안전 설정의
# TCP 속도 한계(maxTcpSpeed 0.25 m/s)와 같다 — 넘게 시키면 컨트롤러가 안전 정지한다.
# v6 태스크는 이 값을 스캔 외 이동(v_move)에 쓰고 같은 값으로 자른다. ㄹ자 스캔은 따로
# 100 mm/s(SCAN_SPEED_MAX)에 속도 비율을 곱해 간다(2026-11-04). v5 태스크는 306 을
# 벽 접근 · 이동 공용 속도(v_l)로 받아 100 mm/s 로 자른다.
MAX_LINEAR_SPEED_MM_S = 250
# 한 구간 세로의 상한 [mm]. 리프트를 한 높이에 세운 채 로봇 팔이 위아래로
# 훑을 수 있는 범위다(2026-10-06 결정). 넘는 구간은 받지 않는다 — ERUT 는 400
# area_height, RCS '검사 시작'은 시작 전에 막는다. 모재 전체 높이는 리프트로
# 구간을 올려 가며 채우므로 이 값과 상관없다.
MAX_AREA_HEIGHT_MM = 1200

# 로봇 태스크를 stop 한 뒤 play 하기까지 두는 간격. 컨트롤러가 태스크를
# 정리할 시간을 주지 않으면 play 가 거부된다.
ROBOT_RESTART_DELAY_MS = 1200
#: 스캔을 틀고 이만큼 지나도 로봇 태스크가 실행(500 = 1)으로 안 바뀌면 출발 실패로
#: 본다 [ms]. play 가 거부됐거나(태스크 파일 없음 · 로컬 제어) 로봇이 안 붙었을 때다.
#: 그대로 두면 ERUT 는 running · 진행률 0 으로 완료를 끝없이 기다린다(Q-29).
ROBOT_START_TIMEOUT_MS = 20_000

#: 기본 태스크 버전. Cobot 설정의 '태스크 선택'으로 바꾼다(dusan_v7 / v8 — v4 ~ v6 은 2026-12-30 에 뺐다).
#: v7(2026-12-08)은 그리퍼 부착 위치의 높이를 RCS 가 스캔 시작 높이로 계산해 준다(361 · 362 —
#: 로봇은 티칭 높이와의 차이를 툴 +Y 로 옮긴다, 2026-12-10).
DEFAULT_TASK_VERSION = "dusan_v7"


def robot_task_paths(version: str, nosensor: bool, top: bool = False) -> tuple[str, str]:
    """(스캔 태스크, 마킹 태스크) 경로. 29999 `task -p` 에 붙는다.

    로봇 컨트롤러 안의 폴더는 `Dusan/<버전>` 이고, 파일 이름도 버전으로
    시작한다(robot_task/dusan_task_v7, dusan_task_v8 와 같은 구성).
      센서판   : <버전>.task,           <버전>_mark.task
      논센서판 : <버전>_nosensor.task,  <버전>_nosensor_mark.task
    원통 상단면(`top`, 2026-12-30)은 스캔 태스크만 다르다 — <버전>_top.task · <버전>_top_nosensor.task.
    현장에서 실제 경로를 한 번 확인해야 한다(펜던트의 태스크 목록 기준).
    """
    base = f"Dusan/{version}/{version}"
    kind = "_nosensor" if nosensor else ""
    return f"{base}{'_top' if top else ''}{kind}.task", f"{base}{kind}_mark.task"


def park_task_paths(version: str) -> tuple[str, str]:
    """(받침대 거치, 되돌리기) 태스크 경로 — 고른 판의 폴더에 있다(설치 변수 Home_joint 등을 같이 쓴다)."""
    return (f"Dusan/{version}/{version}_park.task", f"Dusan/{version}/{version}_unpark.task")


#: 로봇에 보낼 수 있는 가장 큰 벽 바깥 반지름 [mm] — 261 이 16bit(32767 m)라 넉넉하다. 화면 · ERUT 의
#: 지름 한계(100 m)보다 크게 둔다.
MAX_ROBOT_RADIUS_MM = 1_000_000.0


def radius_registers(radius_mm: float) -> tuple[int, int]:
    """벽 바깥 반지름 [mm] → (260, 261) 레지스터 값(2026-12-04).

    16bit 한 칸(0.1 mm)으로는 3276.7 mm(지름 6.55 m)까지라 큰 모재를 못 받았다. 261 에 m 자리,
    260 에 나머지 0.1 mm(0~9999)를 쓴다 — 태스크가 261 x 1000 + 260 x 0.1 [mm] 로 합친다(dus6_init).
    261 은 예전 두께 칸으로 RCS 가 늘 0 을 보내던 자리다. 0 이하(평면)면 (0, 0).
    """
    tenths = round(min(max(float(radius_mm), 0.0), MAX_ROBOT_RADIUS_MM) * 10)
    return tenths % 10000, tenths // 10000


# abort 뒤 홈을 보내기까지 [ms]. 정지·태스크 교체가 먼저 처리되게 둔다.
ABORT_HOME_DELAY_MS = 500
# 저장된 연결 설정이 끝내 안 오면 이만큼 기다린 뒤 기본값으로 ERUT 에 붙는다 [ms].
ERUT_START_FALLBACK_MS = 5000

# 시퀀서 상태를 화면의 "안전 순서" 5단계에 대응시킨다.
# 5단계는 **구간(열)마다** 반복된다: 정지·고정 → 수평 보정 → Cobot 검사
# → 안전 위치 → 다음 구간 이동. 한 열 안에서 리프트로 셀을 옮기는 것은
# 3단계(검사) 안에서 일어나므로 표시가 뒤로 가지 않는다.
_SEQUENCER_PHASES = {
    SequencerState.IDLE: CyclePhase.IDLE,
    SequencerState.SECURING: CyclePhase.SECURING,        # 1
    SequencerState.LEVELING: CyclePhase.LEVELING,        # 2
    # 셀과 셀 사이 리프트 이동은 아직 3단계(검사) 안이다. 2단계로 되돌리면
    # 화면이 3 → 2 → 3 으로 뒤로 간다.
    SequencerState.MOVING_LIFT: CyclePhase.INSPECTING,   # 3
    SequencerState.READY: CyclePhase.INSPECTING,         # 3 (로봇 시작 대기)
    SequencerState.SCANNING: CyclePhase.INSPECTING,      # 3
    SequencerState.RETRACTING: CyclePhase.RETRACTING,    # 4
    SequencerState.MOVING_AMR: CyclePhase.MOVING,        # 5
    SequencerState.PAUSED: CyclePhase.PAUSED,
    SequencerState.DONE: CyclePhase.COMPLETE,
    SequencerState.STOPPED: CyclePhase.IDLE,
}

# 저장 문구에 쓰는 축 이름. 홈은 관절, 시작 포즈는 TCP 좌표다.
_JOINT_LABELS = ("J1", "J2", "J3", "J4", "J5", "J6")
_POSE_LABELS = ("X", "Y", "Z", "RX", "RY", "RZ")

_PX_RE = re.compile(r"(-?\d+)px")


#: 1024x768(4:3) 화면의 글자·버튼·여백 배율(2026-10-16). app.qss 의 px 값은
#: 1280x720 시절 그대로 두고 여기서 한꺼번에 줄인다 — 글자 20px -> 16px,
#: 버튼 높이 64px -> 51px, 오른쪽 제어 패널 340px -> 272px, 속도 바 112px -> 90px.
#: 창이 커지면(전체화면 등) 이 값에 창 배율을 곱한다(OperatorWindow._apply_ui_scale).
UI_BASE_SCALE = 0.8


def _scale_stylesheet(base_qss: str, scale: float) -> str:
    """QSS 안의 모든 px 값(글자 크기·여백·버튼 높이 등)을 같은 비율로 늘린다.

    전체화면처럼 창이 커져도 화면을 채우는 상자·그래픽만 커지고 글자·여백은
    그대로라 작은 창과 비율이 안 맞았다("전체 화면과 작은 화면 비율이 유지가
    되었으면 좋겠음", "작업 영역 아래의 글자는 전체 화면에 맞춰 조금 커지게").
    폰트 크기뿐 아니라 버튼 높이·여백까지 전부 같은 비율로 늘려야 실제로
    "화면 비율이 유지"된 것처럼 보인다.
    """
    def _scale_one(match: re.Match[str]) -> str:
        base = int(match.group(1))
        scaled = round(base * scale)
        if scaled == 0 and base != 0:
            # 0px로 반올림되면 (예: 음수 마진, 얇은 테두리) 그 값이
            # 아예 사라진 것처럼 보인다 — 원래 부호를 살려 최소 1(또는
            # -1)로 둔다.
            scaled = 1 if base > 0 else -1
        return f"{scaled}px"

    return _PX_RE.sub(_scale_one, base_qss)


def _call_later(owner: QObject, delay_ms: int, slot) -> None:
    """잠시 뒤 한 번 부른다 — owner 의 자식 타이머로 건다.

    QTimer.singleShot 은 창이 닫혀도 남아 닫힌 뒤에 불릴 수 있다(시험에서
    드물게 프로세스가 죽었다). 자식 타이머는 창의 closeEvent 가 함께 세우고,
    owner 가 없어지면 같이 없어진다.
    """
    timer = QTimer(owner)
    timer.setSingleShot(True)
    timer.timeout.connect(slot)
    timer.timeout.connect(timer.deleteLater)
    timer.start(int(delay_ms))


class LogoLabel(QLabel):
    """로고 — 누를 때마다 tapped (2026-12-17 — 다섯 번 연달아 누르면 권한 설정)."""

    tapped = pyqtSignal()

    def mousePressEvent(self, event) -> None:  # noqa: N802
        if event.button() == Qt.MouseButton.LeftButton:
            self.tapped.emit()
        super().mousePressEvent(event)


class TopBar(QFrame):
    """제품 정보와 시스템 요약 상태를 항상 표시하는 상단 바.

    브랜드+부제+날짜/시간+배지 5개+배터리를 기본 글자 크기 그대로 다 늘어놓으면
    1280px 폭보다 훨씬 넓어져(배지만 5개, 각각 두 줄) 창 폭이 좁을 때 글자가
    잘렸다("상단부 글자와 날짜 잘리는 문제"). 위젯 하나하나를 눌러 찌그러뜨리는
    대신, 실제로 필요한 폭과 지금 창 폭을 비교해 부족한 만큼 전체 글자 크기를
    비례해서 줄인다("화면 비율에 맞춰서 글자 크기가 줄어들어야 할듯" — 사용자
    제안 그대로).
    """

    _MIN_FONT_SCALE = 0.55
    #: 로고를 이만큼 연달아 누르면 비밀번호 창 — 누름 사이가 LOGO_TAP_GAP_S 보다 길면 처음부터 센다.
    LOGO_TAPS = 5
    LOGO_TAP_GAP_S = 1.2

    #: 로고를 LOGO_TAPS 번 연달아 눌렀다.
    unlock_requested = pyqtSignal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("TopBar")
        self.setFixedHeight(68)
        # OperatorWindow가 창 크기에 맞춰 넘겨주는 전체 UI 배율. 여기에
        # 좁을 때만 작동하는 자체 축소 로직(shrink-to-fit)이 더해진다.
        self._global_scale = 1.0
        layout = QHBoxLayout(self)
        layout.setContentsMargins(20, 3, 20, 3)
        layout.setSpacing(14)
        # (라벨, 기본 폭(px)) — resizeEvent에서 이 기본값에 배율을 곱해 되돌린다.
        self._scalable_labels: list[tuple[QLabel, int]] = []
        brand = LogoLabel("3S-Robotics")
        brand.setObjectName("Brand")
        brand.tapped.connect(self._on_logo_tap)
        self._logo_taps: list[float] = []
        layout.addWidget(brand)
        # 관리자 모드일 때만 보인다(2026-12-17).
        self.admin_badge = QLabel("관리자 모드")
        self.admin_badge.setObjectName("AdminBadge")
        self.admin_badge.setVisible(False)
        layout.addWidget(self.admin_badge)
        # 날짜 · 시간은 맨 아래 줄(BottomBar)로 옮겼다(2026-12-03). 남는 폭은 로고 쪽 2 : 배터리 쪽 1 로
        # 나눈다 — 연결 배지를 로고 쪽으로 조금 당기고 배터리 앞에 여유를 둔다.
        layout.addStretch(2)
        self._register_scalable(brand, 26)
        self.badges: dict[str, ConnectionBadge] = {}
        # AMR 은 차량 상태(online)를 받는다. UT 표시는 실제 통신이 없어 뺐다
        # (2026-10-07 — 초음파 장비와는 TPAC 로 붙는다). ERUT 는 맨 끝에 둔다.
        # Cobot은 ros_status의
        # connected_changed 신호로 실제 상태를 받으므로 TPAC과 마찬가지로
        # "연결 안 됨"에서 시작해, 실제 연결이 확인돼야 초록으로 바뀐다
        # (버그 리포트: "Cobot 실제로 연결 안되어 있는데 연결됨으로 뜸").
        # AMR = 차량(주행 · 리프트 · 아웃트리거). PLC 통신은 차량(AMR) 노드가 맡는다 — PLC 표시는
        # 차량 상태로 본다: 상태가 안 오면 「모름」, 차량 노드가 오류 701(PLC_COMM_LOST)을 내면 「연결 실패」
        # (2026-11-20 다시 넣음. 11-17 에 뺀 것은 실제 신호 없이 늘 「연결됨」인 자리표시자였다).
        amr_badge = ConnectionBadge("AMR")
        self.badges["AMR"] = amr_badge
        layout.addWidget(amr_badge)
        plc_badge = ConnectionBadge("PLC", initial_connected=False)
        plc_badge.set_state("모름")
        self.badges["PLC"] = plc_badge
        layout.addWidget(plc_badge)
        cobot_badge = ConnectionBadge("Cobot", initial_connected=False)
        self.badges["Cobot"] = cobot_badge
        layout.addWidget(cobot_badge)
        # TPAC은 실제 외부 장비라 상태를 그대로 표시한다. 마찬가지로
        # 처음엔 "연결 안 됨"에서 시작해, 실제로 값을 읽어가야 초록으로 바뀐다.
        tpac_badge = ConnectionBadge("TPAC", initial_connected=False)
        self.badges["TPAC"] = tpac_badge
        layout.addWidget(tpac_badge)
        # ERUT — RCS 가 ERUT MQTT 에 붙어 있는가(외부 통신은 이것 하나다).
        erut_badge = ConnectionBadge("ERUT", initial_connected=False)
        self.badges["ERUT"] = erut_badge
        layout.addWidget(erut_badge)
        for badge in self.badges.values():
            for label in badge.findChildren(QLabel):
                self._register_scalable(label, 20)
        # 문제가 있는 배지는 같은 박자로 깜빡인다.
        self._blink_lit = True
        self._blink = QTimer(self)
        self._blink.timeout.connect(self._blink_badges)
        self._blink.start(self.BLINK_MS)
        layout.addStretch(1)
        # 차량이 battery_pct 를 알려 주면 그 값(2026-11-17). 모르면 「-」.
        battery = QLabel("배터리  -")
        battery.setObjectName("Product")
        battery.setAlignment(Qt.AlignmentFlag.AlignCenter)
        layout.addWidget(battery)
        self._register_scalable(battery, 20)
        self.battery_label = battery
        self._sync_battery_width()
        # 창이 뜨는 도중에 오는 첫 resizeEvent는 QSS 폰트 적용이 아직
        # 안 끝난 시점이라 sizeHint 계산이 살짝 부정확할 때가 있다.
        # 이벤트 루프가 레이아웃/스타일 적용을 마친 다음 한 번 더
        # 재보정해 첫 화면부터 정확히 맞게 한다.
        _call_later(self, 0, self._rescale_to_fit)

    BLINK_MS = 700

    def _blink_badges(self) -> None:
        self._blink_lit = not self._blink_lit
        for badge in self.badges.values():
            badge.blink(self._blink_lit)

    def _on_logo_tap(self) -> None:
        now = time.monotonic()
        if self._logo_taps and now - self._logo_taps[-1] > self.LOGO_TAP_GAP_S:
            self._logo_taps = []
        self._logo_taps.append(now)
        if len(self._logo_taps) >= self.LOGO_TAPS:
            self._logo_taps = []
            self.unlock_requested.emit()

    def set_admin(self, admin: bool) -> None:
        self.admin_badge.setVisible(bool(admin))

    #: 배터리 칸이 늘 확보해 두는 폭의 기준 글 — 값이 바뀌어도(「-」 ↔ 「100%」) 칸이 들썩이지 않는다.
    _BATTERY_WIDTH_TEXT = "배터리  100%"

    def _sync_battery_width(self) -> None:
        """배터리 칸의 최소 폭을 지금 글자 크기로 「배터리  100%」 + 여백만큼 잡는다(2026-12-03)."""
        try:
            metrics = self.battery_label.fontMetrics()
            self.battery_label.setMinimumWidth(metrics.horizontalAdvance(self._BATTERY_WIDTH_TEXT) + 16)
        except RuntimeError:
            return

    def set_battery(self, percent: int | None, charging: bool = False) -> None:
        """배터리 표시를 바꾸고 상단 바 글자 크기를 다시 맞춘다(2026-12-03).

        「 (충전 중)」을 한 줄에 붙이면 맨 끝의 배터리 라벨이 잘렸다 — 글자 크기는 창 크기가 바뀔 때만
        다시 쟀고, 좁은 창에서는 이미 가장 작은 글자라 더 줄일 수도 없었다. 연결 배지처럼 둘째 줄에
        「충전 중」을 써서 폭이 거의 늘지 않게 하고, 글이 실제로 바뀔 때만 다시 잰다(차량 상태는 10 Hz).
        """
        if percent is None:
            text = "배터리  -"
        else:
            text = f"배터리  {int(percent)}%" + ("\n충전 중" if charging else "")
        if self.battery_label.text() == text:
            return
        self.battery_label.setText(text)
        self.battery_label.updateGeometry()
        self._rescale_to_fit()

    def _register_scalable(self, label: QLabel, base_px: int) -> None:
        """resizeEvent에서 배율을 적용할 대상으로 라벨을 등록한다."""
        self._scalable_labels.append((label, base_px))

    def set_global_scale(self, scale: float) -> None:
        """OperatorWindow가 창 크기 비율에 맞춰 계산한 전체 UI 배율을 받는다.

        전체화면에서 나머지 화면 글자가 커지는데 상단바만 그대로면 어색해
        보인다. 높이도 같이 늘려야 커진 두 줄(날짜/시간)이 안 잘린다.
        """
        self._global_scale = scale
        self.setFixedHeight(round(68 * scale))
        self._rescale_to_fit()

    def _apply_font_scale(self, scale: float) -> None:
        # 창이 닫히는 중이면 Qt 가 라벨을 이미 지웠는데 이 목록에는 남아
        # 있을 수 있다. 그대로 만지면 RuntimeError 로 죽으므로(종료 중
        # 크래시) 살아 있는 것만 남기고 넘어간다.
        alive = []
        for label, base_px in self._scalable_labels:
            try:
                font = label.font()
                font.setPixelSize(max(11, round(base_px * scale)))
                label.setFont(font)
                # setFont만으로는 레이아웃이 캐시해 둔 sizeHint가 갱신되지
                # 않아, 그대로 두면 폰트를 줄여도 sizeHint()가 이전 값을
                # 그대로 돌려준다 — 새 글자 크기 기준으로 다시 재도록 한다.
                label.updateGeometry()
            except RuntimeError:
                continue
            alive.append((label, base_px))
        self._scalable_labels = alive
        # 배지 폭은 글자 폭으로 계산해 고정해 두므로, 글자 크기가 바뀌면
        # 다시 재야 한다(안 그러면 줄인 글자에 옛 폭이 남는다).
        for badge in getattr(self, "badges", {}).values():
            try:
                badge.sync_width()
            except RuntimeError:
                continue
        if hasattr(self, "battery_label"):
            self._sync_battery_width()

    def resizeEvent(self, event) -> None:  # noqa: N802
        super().resizeEvent(event)
        self._rescale_to_fit()

    def _rescale_to_fit(self) -> None:
        """실제 필요한 폭을 기본 글자 크기로 재보고, 지금 폭에 맞춰 줄인다.

        배지 안쪽 여백·라벨 사이 spacing 등 글자 크기와 무관하게 고정된
        폭이 섞여 있어, natural/available 비율 그대로 한 번만 줄이면
        고정폭 비중만큼 살짝 못 미쳐 여전히 넘친다. 몇 번 다시 재서
        좁혀 가면 빠르게 수렴한다.
        """
        # 창을 닫는 중에 예약된 호출이 뒤늦게 들어오면 이 위젯이 이미
        # 지워져 있을 수 있다. 그때 만지면 프로세스가 죽는다.
        try:
            available = self.width()
            if available <= 0:
                return
            self._apply_font_scale(self._global_scale)
            self.layout().invalidate()
            scale = self._global_scale
            for _ in range(8):
                natural = self.layout().sizeHint().width()
                if natural <= available:
                    break
                # 글자 크기는 정수 px 로 반올림된다 — 몇 px 만 넘칠 때 비율대로만 줄이면 같은 px 로
                # 반올림돼 제자리걸음이었다(2026-12-03). 한 번에 적어도 2 % 는 줄인다.
                scale = min(scale * available / natural, scale * 0.98)
                if scale <= self._MIN_FONT_SCALE:
                    scale = self._MIN_FONT_SCALE
                    self._apply_font_scale(scale)
                    self.layout().invalidate()
                    break
                self._apply_font_scale(scale)
                self.layout().invalidate()
            self.layout().activate()
        except RuntimeError:
            return



class BottomBar(QFrame):
    """RCS 맨 아래 한 줄 — 왼쪽 시스템 모드, 오른쪽 날짜 · 시간(2026-12-03).

    날짜 · 시간은 상단 바에 두 줄로 있었는데 배지 · 배터리와 폭을 다퉈 상단이 잘렸다. 여기로 내려
    한 줄로 쓰고, AGV PLC 의 시스템 모드(DM001 — 자동 · 코봇 · 차량)를 같이 보인다. 글자 크기는
    QSS 가 정한다(창 배율을 따라 함께 커진다).
    """

    #: 모드 → (표시, QSS 속성). -1 = 모름(차량 노드 · PLC 진단이 안 온다).
    MODE_STYLES = {2: ("자동", "auto"), 0: ("코봇", "manual"), 1: ("차량", "manual"), -1: ("모름", "unknown")}

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("BottomBar")
        layout = QHBoxLayout(self)
        layout.setContentsMargins(16, 3, 16, 3)
        layout.setSpacing(10)
        title = QLabel("시스템 모드")
        title.setObjectName("BottomMeta")
        layout.addWidget(title)
        self.mode_label = QLabel()
        self.mode_label.setObjectName("SystemMode")
        layout.addWidget(self.mode_label)
        # 자동 운전 준비(DM031) — 차량 「스타트」면 켜지고 「스톱」 등으로 PLC 가 내리면 꺼진다(2026-12-10).
        ready_title = QLabel("운전 준비")
        ready_title.setObjectName("BottomMeta")
        layout.addSpacing(14)
        layout.addWidget(ready_title)
        self.ready_label = QLabel()
        self.ready_label.setObjectName("SystemMode")
        layout.addWidget(self.ready_label)
        # 시스템 권한 — 작업자(파랑) · 관리자(빨강)(2026-12-17). RCS 는 늘 작업자로 켠다.
        access_title = QLabel("시스템 권한")
        access_title.setObjectName("BottomMeta")
        layout.addSpacing(14)
        layout.addWidget(access_title)
        self.access_label = QLabel()
        self.access_label.setObjectName("SystemMode")
        layout.addWidget(self.access_label)
        layout.addStretch()
        self.clock = QLabel()
        self.clock.setObjectName("BottomMeta")
        layout.addWidget(self.clock)
        self.set_mode(-1)
        self.set_auto_ready(-1)
        self.set_access(False)
        timer = QTimer(self)
        timer.timeout.connect(self._update_clock)
        timer.start(1000)
        self._update_clock()

    def set_mode(self, mode: int) -> None:
        """PLC 시스템 모드를 보인다 — 2 자동(초록), 0 코봇 · 1 차량(주황, 수동), -1 모름(회색)."""
        from smr_operator_ui.services.vehicle_client import PLC_MODE_HINTS
        text, kind = self.MODE_STYLES.get(int(mode), self.MODE_STYLES[-1])
        self.mode_label.setText(f"● {text}")
        self.mode_label.setToolTip(
            f"AGV PLC 시스템 모드(DM001): {PLC_MODE_HINTS[int(mode)]}" if int(mode) in PLC_MODE_HINTS
            else "AGV 노드의 PLC 진단(/diagnostics)이 들어오지 않습니다 — 차량 노드 · PLC 연결을 확인하세요.")
        if self.mode_label.property("mode") != kind:
            self.mode_label.setProperty("mode", kind)
            self.mode_label.style().unpolish(self.mode_label)
            self.mode_label.style().polish(self.mode_label)

    #: 자동 운전 준비(DM031) → (표시, QSS 속성).
    READY_STYLES = {1: ("● 준비됨 (스타트)", "auto"), 0: ("○ 아님", "unknown"), -1: ("모름", "unknown")}

    def set_auto_ready(self, ready: int) -> None:
        """PLC 자동 운전 준비(DM031)를 보인다 — 1 준비(초록), 0 아님 · -1 모름(회색)."""
        text, kind = self.READY_STYLES.get(int(ready), self.READY_STYLES[-1])
        self.ready_label.setText(text)
        self.ready_label.setToolTip(
            "AGV PLC 자동 운전 준비(DM031 AUTO_READY) — 차량 「스타트」를 누르면 1, 「스톱」 등으로 PLC 가 내리면 0. "
            "RCS 는 알리기만 하고 아무것도 움직이지 않습니다." if int(ready) in (0, 1)
            else "AGV 노드의 PLC 진단(/diagnostics)이 들어오지 않습니다 — 차량 노드 · PLC 연결을 확인하세요.")
        if self.ready_label.property("mode") != kind:
            self.ready_label.setProperty("mode", kind)
            self.ready_label.style().unpolish(self.ready_label)
            self.ready_label.style().polish(self.ready_label)

    def set_access(self, admin: bool) -> None:
        """시스템 권한 — 작업자(파랑) · 관리자(빨강)."""
        kind = "admin" if admin else "operator"
        self.access_label.setText("● 관리자" if admin else "● 작업자")
        self.access_label.setToolTip("관리자 모드 — 설정 값을 바꿀 수 있습니다." if admin
                                     else "작업자 모드 — 버튼 동작만 됩니다. 설정 값은 관리자 모드에서 바꿉니다.")
        if self.access_label.property("mode") != kind:
            self.access_label.setProperty("mode", kind)
            self.access_label.style().unpolish(self.access_label)
            self.access_label.style().polish(self.access_label)

    #: 요일 표시. strftime 의 %a 는 PC 지역 설정마다 다르게 나와 고정해 둔다.
    _WEEKDAYS = ("Mon", "Tue", "Wed", "Thu", "Fri", "Sat", "Sun")

    def _update_clock(self) -> None:
        """운영자에게 표시되는 현재 날짜와 시각을 갱신한다.

        한글은 strftime 형식 문자열에 넣지 않는다 — Windows 의 strftime 은 형식을
        「유니코드를 지원하지 않는 프로그램용 언어」(시스템 로캘) 코드페이지로 바꾸는데,
        그게 한국어가 아닌 PC 에서는 「날」을 못 바꿔 RCS 가 켜지지도 않았다
        (UnicodeEncodeError: 'locale' codec, 2026-10-27 다른 PC 에서 확인).
        """
        now = datetime.now()
        self.clock.setText(f"날짜  {now:%Y-%m-%d} ({self._WEEKDAYS[now.weekday()]})     "
                           f"시간  {now:%H:%M:%S}")


def _saved_connection_values() -> dict:
    """저장된 연결 설정을 바로 읽는다(화면 설정 읽기는 비동기라 ROS · 노드보다 늦다). 못 읽으면 빈 dict.

    DB 저장소(SMR_DATABASE_URL)를 쓰면 읽지 않는다.
    """
    if os.environ.get("SMR_DATABASE_URL", ""):
        return {}
    try:
        return dict(JsonFileSettingsRepository().load("connection") or {})
    except Exception:  # noqa: BLE001 — 설정을 못 읽어도 RCS 는 뜬다
        return {}


def saved_robot_endpoint() -> tuple[str, int] | None:
    """저장된 협동로봇 IP · Modbus 포트 — 로봇 제어 노드를 처음부터 그 주소로 띄운다(2026-11-24)."""
    values = _saved_connection_values()
    ip = str(values.get("협동로봇 IP", "") or "").strip()
    if not ip:
        return None
    try:
        port = int(values.get("Modbus 포트") or 502)
    except (TypeError, ValueError):
        port = 502
    return ip, port


def apply_ros_domain_setting() -> str:
    """연결 설정의 「ROS 도메인 ID」(0~232)를 ROS 가 뜨기 전에 ROS_DOMAIN_ID 로 넣는다(2026-11-24).

    설정 읽기는 비동기라 ROS 보다 늦다 — 그래서 설정 파일에서 바로 읽는다. 비어 있으면 환경(셸의 export)
    그대로다. DB 저장소(SMR_DATABASE_URL)를 쓰면 읽지 않는다. 넣은 값(없으면 빈 글자)을 돌려준다.
    """
    values = _saved_connection_values()
    raw = str(values.get("ROS 도메인 ID", "") or "").strip()
    if raw.isdigit() and 0 <= int(raw) <= 232:
        os.environ["ROS_DOMAIN_ID"] = raw
        return raw
    return ""


#: Fast DDS 전송 설정(한 데이터그램 1400 B + 공유 메모리) — WSL 미러 네트워크에서 같은 PC 의 노드끼리 통하게.
DDS_PROFILE = Path(__file__).resolve().parent / "config" / "fastdds_profile.xml"


def apply_dds_profile() -> str:
    """ROS 가 뜨기 전에 Fast DDS 전송 설정을 건다(2026-11-24). 건 파일 경로(안 걸었으면 빈 글자)를 돌려준다.

    WSL 미러 네트워크에서 127.0.0.1 로 가는 1.4 KB 넘는 UDP 가 사라져 RCS 가 로봇 · AGV 노드를 못 봤다
    (config/fastdds_profile.xml 설명). 셸에서 이미 다른 파일을 걸었거나 Fast DDS 가 아닌 RMW 를 쓰면 손대지 않는다.
    RCS 가 띄우는 로봇 · AGV 제어 노드도 이 환경을 물려받는다.
    """
    if os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE", ""):
        return ""
    if os.environ.get("RMW_IMPLEMENTATION", "") not in ("", "rmw_fastrtps_cpp"):
        return ""
    if not DDS_PROFILE.is_file():
        return ""
    os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(DDS_PROFILE)
    return str(DDS_PROFILE)


class OperatorWindow(QMainWindow):
    """화면 스택을 소유하고 UI·시뮬레이터·설정 서비스를 조정한다."""

    # 1024x768(4:3)이 창의 최소 크기이자 UI 배율의 기준이다(2026-10-16, 예전
    # 1280x720). 기준 크기에서 글자·버튼은 UI_BASE_SCALE 배다. 전체화면 등으로
    # 창이 커지면 폭/높이 중 더 여유 없는 쪽 비율로 전체 QSS를 같이 키운다
    # ("전체 화면과 작은 화면 비율이 유지가 되었으면 좋겠음").
    _UI_SCALE_REFERENCE_W = 1024
    _UI_SCALE_REFERENCE_H = 768
    # 창이 커진 만큼 글자·버튼을 그대로 키우면(배율 = 창 배수) 전체화면에서
    # 너무 커진다 — 1920x1080 이면 1.5배라 글자가 눈에 띄게 굵어졌다. 커지긴
    # 하되 창 배수보다 완만하게 따라가도록 눌러 준다.
    _UI_SCALE_DAMPING = 0.45
    _UI_SCALE_MAX = 1.35
    # 창 안쪽이 기준보다 작으면(제목 표시줄 · 작업 표시줄을 빼면 1024x768 이 안 남는
    # 화면) 그 비율만큼 그대로 줄여 화면 아래가 잘리지 않게 한다(2026-11-03). 글자가
    # 읽기 어렵게 작아지지 않도록 기준의 이 비율까지만 줄인다.
    _UI_SCALE_MIN = 0.8
    # 창 안쪽의 최소 크기. 모든 화면이 잘리지 않는 것을 재서 정했다 — 1024x768 모니터에서
    # 최대화하면 안쪽이 1024 x 690~700 정도 남는다(Windows 작업 표시줄 · GNOME 상단 막대).
    # 폭은 테두리가 있는 창(1024 - 16)까지, 높이는 그보다 넉넉히 낮게.
    _MIN_WIDTH = 1008
    _MIN_HEIGHT = 640
    # 창 크기(resize)는 안쪽 크기다. 제목 표시줄(최소화 · 전체화면 · 닫기)과 테두리가
    # 이만큼 더 붙는다고 보고, 화면이 그만큼을 못 담으면 최대화로 띄운다(show_fitted).
    _FRAME_ALLOWANCE_W = 16
    _FRAME_ALLOWANCE_H = 48

    def __init__(
        self,
        *,
        start_ros: bool = True,
        start_erut: bool = True,
        restore_mode: bool | None = None,
        access_store=None,
    ) -> None:
        super().__init__()
        # 켤 때 마지막 운전 모드를 다시 불러오는가(2026-11-25). 기본은 실제 실행(ROS 켬)일 때만 —
        # 시험은 세션 공용 설정 파일을 쓰므로 앞 시험의 운전 모드가 뒤 시험에 끼어들지 않게.
        self._restore_mode_on_start = bool(start_ros) if restore_mode is None else bool(restore_mode)
        # 연결 설정의 「ROS 도메인 ID」 — ROS 가 뜨기 전에 환경에 넣는다(로봇 · AGV 노드도 물려받는다).
        self._ros_started = bool(start_ros)
        if start_ros:
            apply_ros_domain_setting()
            apply_dds_profile()
        # 입력값은 클릭해서 키패드·키보드로만 바꾼다 — 휠로는 안 바뀐다.
        install_wheel_guard()
        # 앱 전체 파이썬 필터가 이벤트마다 돌므로, 자동 GC 가 이벤트 전달 도중에 Qt 객체를
        # 지우지 못하게 GUI 스레드 타이머에서만 거둔다(gc_guard — 시험이 드물게 죽던 원인).
        install_gc_guard()
        self.setWindowTitle("3S-Robotics | SMR Operator Console")
        self.resize(self._UI_SCALE_REFERENCE_W, self._UI_SCALE_REFERENCE_H)
        # 최소 크기를 1024x768 로 묶으면 그 크기의 모니터에서는 제목 표시줄 · 작업
        # 표시줄만큼 아래가 화면 밖으로 잘렸다. 줄어든 만큼 UI 배율을 낮춰 맞춘다.
        self.setMinimumSize(self._MIN_WIDTH, self._MIN_HEIGHT)
        self._base_qss = load_stylesheet()
        # 지금 적용된 배율. create_application 이 기준 배율로 QSS 를 걸어 둔다.
        self._current_ui_scale = UI_BASE_SCALE
        root = QWidget()
        root.setObjectName("AppRoot")
        layout = QVBoxLayout(root)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)
        self.top_bar = TopBar()
        layout.addWidget(self.top_bar)
        self.stack = QStackedWidget()
        layout.addWidget(self.stack, 1)
        # 맨 아래 한 줄 — 시스템 모드 · 날짜 · 시간(2026-12-03).
        self.bottom_bar = BottomBar()
        layout.addWidget(self.bottom_bar)
        self.setCentralWidget(root)

        self.simulator = InspectionSimulator(self)
        self.settings_service = SettingsService(self)
        # 격자 순회. 리프트/AMR은 실제 장비가 없어 더미 어댑터가 대신한다.
        self.sequencer = JobSequencer(self)
        # ERUT(스테이션)와의 통신. doosan/* 규격과 봉투가 달라 접속을 따로 둔다.
        self.erut = ErutClient(parent=self)
        # 차량 쪽(리프트·AMR·아웃트리거)은 더미와 ROS 차량을 바꿔 끼운다
        # (연결 설정의 '차량 제어'). ROS 차량 쪽은 ROS 노드가 생긴 뒤 붙인다.
        self.lift = SwitchableMotion(
            {"dummy": DummyMotionAdapter("리프트", parent=self)}, "dummy", parent=self)
        self.amr = SwitchableMotion(
            {"dummy": DummyMotionAdapter("AMR", parent=self)}, "dummy", parent=self)
        self.outrigger = SwitchableMotion(
            {"dummy": DummyMotionAdapter("아웃트리거", travel_ms=700, parent=self)},
            "dummy", parent=self)
        # 안전 위치 = 로봇이 물러나는 동작이라 차량과 상관없다(아직 더미).
        self.retractor = DummyMotionAdapter("안전 위치", travel_ms=700, parent=self)
        self.main_screen = MainScreen()
        # 화면 키를 탐색 시그널에도 사용하여, 화면 전환 로직이 구체적인
        # QWidget 인스턴스에 직접 의존하지 않게 한다.
        self.cobot_manual_screen = CobotManualScreen()
        self.screens = {
            "main": self.main_screen,
            "manual": ManualScreen(), "run": RunScreen(),
            "settings": SettingsMenuScreen(), "io": IOStatusScreen(),
            "connection": ConnectionSettingsScreen(),
            "system": SystemSettingsScreen(),
            "cobot": CobotSettingsScreen(), "vehicle": VehicleSettingsScreen(),
            "errors": ErrorLogScreen(),
            "logs": LogFilesScreen(), "modes": ModeSlotsScreen(),
            "cobot_manual": self.cobot_manual_screen,
            "scan_setup": ScanSetupScreen(),
            "tpac_bridge": TpacBridgeScreen(),
        }
        self._current_screen_key = "main"
        self._navigation_history: list[str] = []
        for screen in self.screens.values():
            self.stack.addWidget(screen)
            if hasattr(screen, "navigate"):
                screen.navigate.connect(self.navigate)
            if hasattr(screen, "back_requested"):
                screen.back_requested.connect(self.navigate_back)

        # '검사 시작'은 실제 순회를 시작한다(차량·
        # 리프트·로봇). 예전에는 데모 사이클(simulator.start_cycle)에만 이어져
        # 안전 순서 표시만 돌고 장비는 하나도 움직이지 않았다.
        self.main_screen.start_requested.connect(self._start_inspection)
        self.main_screen.measure_requested.connect(self._start_local_calibration)
        self.main_screen.pause_requested.connect(self._toggle_pause)
        self.main_screen.stop_requested.connect(self._stop_inspection)
        self.main_screen.home_requested.connect(self._request_home)
        self.main_screen.rest_requested.connect(self._request_rest)
        self.main_screen.alarm_reset_requested.connect(self._reset_alarms)
        self.main_screen.settings_requested.connect(lambda: self.navigate("settings"))
        self.main_screen.target_dimensions_changed.connect(self._on_target_dimensions)
        self.main_screen.speed_changed.connect(
            lambda percent: self._apply_speed_ratio(percent, source="속도 바")
        )
        self.main_screen.work_area_changed.connect(self._apply_work_area_edit)
        # 스캔 시작 높이(2026-12-08) — ERUT 거치 높이만 들어온다(2026-12-14). 메인 화면 작업 영역 대화상자는 보이기만 한다.
        self.main_screen.start_height_preview = self._start_height_preview
        self.simulator.snapshot_changed.connect(self.main_screen.update_snapshot)
        self.simulator.activity.connect(self.main_screen.show_activity)
        self.main_screen.update_snapshot(self.simulator.snapshot)

        # FormScreen 기반 화면만 settings_scope를 제공한다. 이 조회표를 한 번
        # 구성해 두면 서비스 콜백이 결과를 전달할 화면을 빠르게 찾을 수 있다.
        self._settings_screens = {
            screen.settings_scope: screen
            for screen in self.screens.values()
            if hasattr(screen, "settings_scope")
        }
        for screen in self._settings_screens.values():
            screen.save_requested.connect(self.settings_service.save)
        self.settings_service.loaded.connect(self._apply_stored_settings)
        self.settings_service.saved.connect(self._mark_settings_saved)
        self.settings_service.failed.connect(self._show_settings_error)
        # 태스크 판(센서/논센서). 기본은 센서판 — 불러온 값이 있으면 덮는다.
        self._nosensor = False
        self._task_version = DEFAULT_TASK_VERSION
        # 운전 모드 슬롯 {"1": {...}, ...}. 비운 슬롯은 {} 로 둔다(DB 저장소는
        # 키를 지우지 않고 덮어쓰기만 하므로).
        self._mode_slots: dict[str, dict] = {}
        # 로봇이 홈에 있는지(레지스터 276). None = 아직 받은 적 없음.
        self._robot_at_home: bool | None = None
        # 홈 플래그를 1 로 받아 본 적이 있는가 — 그때부터 인터락에 넣는다.
        self._home_flag_seen = False
        # 팔 받침대 상태(레지스터 360, 2026-11-26) — 0 모름 · 1 올리는 중 · 2 받침대 위 · 3 되돌리는 중 · 4 ready.
        self._arm_park = 0
        # 홈 명령이 받침대 되돌리기 태스크로 갔다 — 끝나면 기다리는 표시를 푼다(_finish_unpark).
        self._unpark_sent = False
        # 받침대 거치(주행 전 자동 · 「로봇 거치」)를 보냈다.
        self._rest_sent = False
        # 로봇 태스크가 끝나기를 기다리는 차량·리프트 이동. (문구, 실행 함수, 종류 drive · lift · robot)
        self._pending_motions: list = []
        self._motion_wait_timer = QTimer(self)
        self._motion_wait_timer.setSingleShot(True)
        self._motion_wait_timer.timeout.connect(lambda: self._run_pending_motions(True))
        # 켤 때 불러오기는 비동기라, 그 전에 슬롯을 저장·비웠으면 늦게 온
        # 옛 값이 방금 바꾼 슬롯을 덮는다. 바꾼 뒤에는 불러온 값을 버린다.
        self._mode_slots_touched = False
        cobot_screen = self.screens.get("cobot")
        if cobot_screen is not None:
            cobot_screen.nosensor_changed.connect(self._set_nosensor)
            cobot_screen.task_version_changed.connect(self._set_task_version)
        # 지금 운전 모드 · 지난번 운전 모드(2026-11-25). 켤 때 설정을 다 불러온 뒤 지난번 운전 모드를 다시 적용한다.
        self._current_mode: dict | None = None
        self._last_mode: dict | None = None
        startup_scopes = (*self._settings_screens.keys(), "inspection_target",
                          "work_area", "robot_task", "mode_slots", "scan_speed", "mode_current",
                          "tpac_bridge")
        self._initial_scopes = set(startup_scopes)
        self.settings_service.loaded.connect(lambda scope, _values: self._on_initial_scope(scope))
        self.settings_service.failed.connect(lambda scope, _message: self._on_initial_scope(scope))
        for scope in startup_scopes:
            self.settings_service.load(scope)


        # Paho 네트워크 스레드에서 수신한 명령은 Qt 시그널을 통해 GUI
        # 스레드의 이 처리기로 전달된다.
        # 로봇 자세는 robot_control_node가 Modbus에서 읽어 발행한다. 화면은
        # ROS 실행기 스레드가 아닌 GUI 스레드에서 시그널로 값을 받는다.
        self.ros_status = RosStatusClient(parent=self)
        self.ros_status.command_sent.connect(self._robot_command_sent)
        self._setup_vehicle()
        self.ros_status.tcp_pose_changed.connect(self._show_tcp_pose)
        self.ros_status.tcp_pose_zero_changed.connect(self._show_tcp_pose_zero)
        self.ros_status.robot_mode_changed.connect(
            lambda _code, name: self.cobot_manual_screen.apply_status({"robot_mode": name})
        )
        # 전원·브레이크 카드의 단계 안내와 브레이크 해제 버튼(IDLE 에서만).
        self.ros_status.robot_mode_changed.connect(self.cobot_manual_screen.set_robot_mode)
        self.ros_status.connected_changed.connect(
            lambda connected: None if connected else self.cobot_manual_screen.set_robot_mode(-1, ""))
        self.ros_status.control_method_changed.connect(
            lambda _code, name: self.cobot_manual_screen.apply_status({"control_method": name})
        )
        self.ros_status.operation_mode_changed.connect(
            lambda _code, name: self.cobot_manual_screen.apply_status({"operation_mode": name})
        )
        self.ros_status.alarm_received.connect(lambda text: self._add_alarm("E9201", text))
        self.ros_status.alarm_received.connect(self._handle_robot_alarm)
        self.ros_status.write_fault.connect(self._on_robot_write_fault)
        self.ros_status.joint_position_changed.connect(self._remember_joint)
        self.ros_status.command_result.connect(self._show_command_result)
        self.ros_status.connected_changed.connect(self.cobot_manual_screen.set_connected)
        self.ros_status.connected_changed.connect(self._restore_robot_settings)
        # 상단 바 Cobot 배지도 같은 신호로 실제 연결 여부를 반영한다
        # (이전엔 항상 "연결됨"으로 고정된 자리표시자였다).
        self.ros_status.connected_changed.connect(self._show_cobot_link)
        # 로봇 안전정지 — 화면에만 보인다(외부로 내보내지 않는다, 2026-11-17).
        self.ros_status.safety_stop_changed.connect(self._on_robot_safety_stop)
        self.ros_status.estop_changed.connect(self._on_robot_estop)
        # 로봇 태스크는 안전 모드가 정상(1 · 2)일 때만 보낸다 — 기다리던 것을 깨운다(2026-12-14).
        self.ros_status.safety_mode_changed.connect(self._on_robot_safety_mode)
        self.ros_status.robot_mode_changed.connect(self._on_robot_mode)
        # 30001 robot_mode — 레지스터 66 과 맞대어 본다(2026-12-18).
        self.ros_status.primary_robot_mode_changed.connect(self._on_primary_robot_mode)
        self.ros_status.connected_changed.connect(
            lambda up: None if up else (self._on_robot_mode(-1), self._on_primary_robot_mode(-1)))
        # 세이프가드 정지(CI0 · CI1, B접점) · 재설정(CI4 · CI5) 입력 — 모니터링(2026-11-17 · 12-14).
        self.ros_status.config_digital_in_changed.connect(self._on_config_inputs)
        # 표준 디지털 입력 — DI14 정지 · DI15 알람 리셋 물리 버튼(PLC, 2026-12-21).
        self.ros_status.digital_in_changed.connect(self._on_robot_digital_inputs)
        self.ros_status.connected_changed.connect(
            lambda up: None if up else setattr(self, "_robot_di_last", None))
        self.ros_status.digital_out_changed.connect(
            lambda bits: self.screens["io"].set_bits("robot_do", "OUT", bits))
        # robot_control_node가 이미 로봇에 Modbus로 붙어 있는데 TPAC 화면에서
        # 또 수동으로 연결을 누르게 하는 건 불합리하다 — 그 노드의 연결
        # 여부를 그대로 따라가게 한다. "외부에 제공" 서버는 로봇 읽기가
        # 성공하면 TpacBridgeScreen 안에서 알아서 켠다.
        tpac_screen = self.screens["tpac_bridge"]
        self.ros_status.connected_changed.connect(tpac_screen.on_robot_link_changed)
        tpac_screen.tpac_link_changed.connect(self.top_bar.badges["TPAC"].set_connected)
        # TPAC 주소 배치(ELITE / UR 매핑 · 포즈 · 평면 · Odometer · Cscan 주소)는 바꾸면 저장한다(2026-11-25).
        tpac_screen.server_settings_changed.connect(
            lambda values: self.settings_service.save("tpac_bridge", dict(values)))
        # 설정을 아직 못 불러왔더라도 시작할 때 한 번은 맞춰 둔다.
        self._sync_cobot_endpoint()

        # 로봇 IP/포트는 "연결 설정" 한 곳에서만 입력하고, **값이 바뀌는 즉시**
        # 다른 화면으로 퍼뜨린다. 예전에는 PostgreSQL 저장에 성공했을 때만
        # 반영해서, DB가 없는 환경(SMR_DATABASE_URL 미설정)에서는 주소를
        # 고쳐도 다른 화면이 옛 주소를 그대로 들고 있었다.
        conn_screen = self.screens["connection"]
        ip_field = conn_screen.field(conn_screen.ROBOT_IP_FIELD)
        if ip_field is not None:
            ip_field.textChanged.connect(lambda _text: self._sync_cobot_endpoint())
        port_field = conn_screen.field(conn_screen.ROBOT_PORT_FIELD)
        if port_field is not None:
            port_field.valueChanged.connect(lambda _value: self._sync_cobot_endpoint())
        # 연결/연결 해제도 이 화면에서만 한다.
        conn_screen.connect_requested.connect(self._connect_robot)
        conn_screen.disconnect_requested.connect(self._disconnect_robot)
        # ERUT 접속 · 해제(2026-11-26) — 해제하고 값을 바꾼 뒤 다시 접속한다.
        conn_screen.erut_connect_requested.connect(self._erut_connect_now)
        conn_screen.erut_disconnect_requested.connect(self._erut_disconnect_now)
        # 로봇 연결 명령이 실패하면 「연결 중」을 푼다(자동 재시도는 다시 건다).
        self.ros_status.command_result.connect(self._on_robot_connect_result)
        conn_screen.vnc_requested.connect(self._open_robot_vnc)
        self.ros_status.connected_changed.connect(conn_screen.set_link_state)
        self.ros_status.connected_changed.connect(self._announce_robot_link)
        self.ros_status.link_detail_changed.connect(self._on_robot_link_detail)
        self.cobot_manual_screen.command_requested.connect(self._handle_cobot_command)
        self.screens["cobot"].save_requested.connect(self._send_linear_speed)
        self.screens["vehicle"].save_requested.connect(self._on_vehicle_settings_saved)
        self.screens["vehicle"].save_requested.connect(lambda *_a: self._refresh_scan_setup())
        self.screens["scan_setup"].save_requested.connect(lambda *_a: self._refresh_scan_setup())
        self.screens["cobot"].eoat_changed.connect(self._apply_eoat_choice)
        self.screens["cobot"].task_refresh_requested.connect(
            lambda: self.ros_status.call_command("task_status")
        )
        # 화면을 열 때마다 손으로 새로고침을 누르게 하는 대신, 로봇이
        # 연결될 때 한 번 자동으로 물어 채워 둔다.
        self.robot_node = RobotNodeSupervisor(self)
        self.robot_node.activity.connect(self.main_screen.show_activity)
        self.robot_node.duplicate_nodes.connect(self.cobot_manual_screen.add_alarm)
        self.ros_status.connected_changed.connect(
            lambda connected: self.ros_status.call_command("task_status") if connected else None
        )
        # 작업 영역을 실시간으로 밀어 주려면 연결·태스크 상태를 알아야 한다.
        self.ros_status.connected_changed.connect(self._on_robot_link_changed)
        self.ros_status.task_state_changed.connect(self._on_robot_task_state)
        self.ros_status.at_home_changed.connect(self._on_robot_at_home)
        self.ros_status.arm_park_changed.connect(self._on_arm_park)
        self.ros_status.attach_state_changed.connect(self._on_attach_state)
        # I/O 화면은 모니터링만 한다(2026-11-12) — 밀착 센서 · 안전 입력은 레지스터 1(_on_config_inputs),
        # 차량 값은 차량 상태.
        self.ros_status.speed_scale_changed.connect(self._show_speed_scale)
        self.ros_status.error_occurred.connect(self._show_ros_error)
        if start_ros:
            self.ros_status.start()
            # 프로그램 하나만 켜면 되도록 로봇 제어 노드도 UI 가 데리고 있는다.
            # 이미 떠 있으면(터미널에서 따로 띄웠거나) 그대로 쓴다. 연결 설정의 로봇 주소로 띄운다
            # (2026-11-24 — 주소 없이 띄워 노드가 기본값 192.168.227.134 에만 붙으려 했다).
            self._sync_cobot_endpoint()
            saved = saved_robot_endpoint()
            if saved:
                # 화면 설정은 아직 안 불러왔다(비동기) — 저장 파일의 주소로 띄운다.
                self.robot_node.robot_ip, self.robot_node.modbus_port = saved
            self.robot_node.start(already_running=self.ros_status.node_is_running())
            # 설비 전원을 켜면 로봇 컨트롤러 부팅이 가장 늦다 — 「로봇 부팅 중」 창을 띄우고 붙으면 전원 ON ·
            # 브레이크 해제까지 한다(2026-11-27, robot_boot.py).
            self._start_robot_boot_assist()
            self._start_safeguard_handover()

        # RCS 리셋(ERUT reset · 알람 리셋) 때 로봇 알람도 푼다(2026-12-01, robot_boot.RobotRecovery).
        self._setup_robot_recovery()
        self._connect_sequencer()
        # 외부 통신은 ERUT(MQTT) 하나다 — 사내 MC MQTT 는 2026-10-07 에 뺐다.
        # 시험은 start_erut=False 로 네트워크를 열지 않는다.
        self._connect_erut(start_erut)
        # 운영 기록(작업·스캔 좌표·알람이벤트·통신)을 데이터 저장 위치에 남긴다.
        self._setup_data_recorder()
        # 오류 로그·로그 파일·운전 모드 화면을 기록기와 설정에 잇는다.
        self._setup_record_screens()
        # 작업자 · 관리자 권한(2026-12-17) — 늘 작업자 모드로 켠다.
        self._setup_access(access_store)
        # 상단바·요약 칸은 QSS 가 아니라 스스로 글자 크기를 잡는다 — 기준 배율을
        # 처음부터 넘겨 둔다(창이 기준 크기면 _apply_ui_scale 이 다시 부르지 않는다).
        self._apply_widget_scale(self._current_ui_scale)

    def resizeEvent(self, event) -> None:  # noqa: N802
        super().resizeEvent(event)
        self._apply_ui_scale()

    def _apply_ui_scale(self) -> None:
        """창 크기(폭·높이 중 여유 없는 쪽 기준)에 맞춰 전체 UI 배율을 다시 잰다.

        전체화면으로 커져도 글자·버튼·여백이 그대로면 상자만 커 보여 작은
        창과 비율이 안 맞고, 특히 작업 영역 아래 안내 문구 등은 상대적으로
        더 작아 보였다. QSS의 모든 px 값을 같은 비율로 다시 적용해 전체가
        함께 커지게 한다.
        """
        width, height = self.width(), self.height()
        if width <= 0 or height <= 0:
            return
        raw = min(width / self._UI_SCALE_REFERENCE_W, height / self._UI_SCALE_REFERENCE_H)
        if raw >= 1.0:
            # 창 배수를 그대로 쓰지 않고 눌러서 반영한다(_UI_SCALE_DAMPING 참고).
            scale = min(1.0 + (raw - 1.0) * self._UI_SCALE_DAMPING, self._UI_SCALE_MAX)
        else:
            # 기준보다 작은 창은 그 비율 그대로 줄인다 — 눌러서 반영하면 내용이 창보다
            # 커져 아래가 잘린다(_UI_SCALE_MIN 참고).
            scale = max(raw, self._UI_SCALE_MIN)
        scale *= UI_BASE_SCALE
        if abs(scale - self._current_ui_scale) < 0.02:
            return
        self._current_ui_scale = scale
        app = QApplication.instance()
        if app is not None:
            app.setStyleSheet(_scale_stylesheet(self._base_qss, scale))
        self._apply_widget_scale(scale)

    def show_fitted(self) -> None:
        """제목 표시줄과 작업 표시줄까지 넣어 화면 안에 들어오게 띄운다.

        창 크기 1024x768 은 **안쪽** 크기라, 그 크기의 모니터에서는 제목 표시줄
        (최소화 · 전체화면 · 닫기)과 작업 표시줄만큼 아래가 화면 밖으로 잘렸다
        (2026-11-03). 쓸 수 있는 영역(작업 표시줄 제외)이 1024x768 과 창 테두리를
        못 담으면 최대화로 띄운다 — 창 전체가 그 영역에 들어오고, UI 는 남은 크기에
        맞춰 줄어든다(_apply_ui_scale). 여유가 있으면 1024x768 그대로 가운데에 둔다.
        """
        screen = self.screen() or QGuiApplication.primaryScreen()
        if screen is None:
            self.show()
            return
        area = screen.availableGeometry()
        need_w = self._UI_SCALE_REFERENCE_W + self._FRAME_ALLOWANCE_W
        need_h = self._UI_SCALE_REFERENCE_H + self._FRAME_ALLOWANCE_H
        if area.width() < need_w or area.height() < need_h:
            self.showMaximized()
            return
        self.move(area.x() + (area.width() - need_w) // 2,
                  area.y() + (area.height() - need_h) // 2)
        self.show()

    def _apply_widget_scale(self, scale: float) -> None:
        """QSS 밖에서 글자 크기를 직접 잡는 위젯에 배율을 넘긴다."""
        # 상단바는 배지 개수가 많아 넓은 화면에서도 자체적으로 다시 줄일
        # 필요가 있을 수 있어, 전체 QSS를 다시 적용한 *다음*에 불러야
        # 상단바의 세밀한 계산이 QSS 재적용으로 덮이지 않는다.
        self.top_bar.set_global_scale(scale)
        # 요약 칸 값들도 같은 배율을 받는다 — 스타일시트가 키운 만큼
        # 기준을 올려야 전체화면에서 나머지 글자와 어울린다.
        self.main_screen.set_global_scale(scale)

    def _connect_erut(self, start: bool) -> None:
        """ERUT 표준 인터페이스(if-0.4)를 로봇·차량과 잇는다.

        캘리브레이션의 총 둘레는 싣지 않는다 — 한 바퀴를 작업자가 돌아 잰 값이 없다.
        나머지는 실제 장비가 움직인다.
        """
        self.erut_session = ErutSession(self.erut, self.sequencer, parent=self)
        self.erut_session.activity.connect(self.main_screen.show_activity)
        # 장애는 풀릴 때까지 알림 상자에 남긴다(2026-12-17) — 멈춘 까닭이 마지막 「정지」 문구에 가려지지 않게.
        self.erut_session.error_published.connect(
            lambda code, name, _level: self.main_screen.add_error(code, self._erut_error_text(code, name)))
        self.erut_session.error_cleared.connect(lambda code, _name: self.main_screen.clear_error(code))
        self.erut_session.reset_requested.connect(self.main_screen.clear_errors)     # ERUT 리셋 — 알람 줄도 지운다
        self.erut.activity.connect(self.main_screen.show_activity)
        self.erut.error_occurred.connect(self.main_screen.show_activity)
        # 상단 ERUT 표시 — ERUT MQTT 에 붙었는가(접속 ID 충돌이면 그 사유).
        self.erut.connected_changed.connect(self._show_erut_link)
        self.erut.link_halted.connect(self._show_erut_link)
        # 브로커에 붙어 있어도 ERUT 브릿지가 꺼지면 「연결됨」이 아니다(2026-12-15).
        self.erut.erut_online_changed.connect(self._show_erut_link)
        self.erut.link_halted.connect(self.cobot_manual_screen.add_alarm)
        self._show_erut_link()

        # ERUT 요청 → 로봇 (진짜)
        self.erut_session.job_requested.connect(self._start_erut_job)
        self.erut_session.pause_requested.connect(self.sequencer.pause)
        self.erut_session.robot_stop_requested.connect(self._stop_robot_scan)
        # 가상 차량·리프트 값을 ERUT 응답에 실어 보낸다 (규격 탭5).
        self.erut_session.motion_state = self.motion_state
        # ERUT 의 홈 요청: 동작 중이면 세션이 409 + 사유로 거절하고,
        # 쉬고 있으면 여기로 온다.
        self.erut_session.robot_busy = self._robot_busy
        # 로봇 위치(호 위 거리·줄 높이·진행률)와 홈 플래그도 응답에 싣는다.
        self.erut_session.position_state = self._erut_position
        self.erut_session.max_area_width = self._max_area_width
        self.erut_session.max_area_height = lambda: float(MAX_AREA_HEIGHT_MM)
        self.erut_session.home_within_ms = self._home_within_ms
        self.erut_session.estimate_timings = self._estimate_timings
        self.erut_session.vehicle_surface_x = self._vehicle_surface_x
        self.erut_session.calibrate_within_ms = (
            lambda: int(self.screens["vehicle"].calibration_time_s() * 1000))
        # 차량 배터리 · 충전 — 차량이 알려 줄 때만 ERUT 에 싣는다(2026-11-17).
        self.erut_session.battery_state = self._battery_fields
        # 새 일을 받는 최소 배터리 — 차량 설정 「배터리 최소」(2026-12-03, 낮으면 409 E5001).
        self.erut_session.battery_min_pct = lambda: self.screens["vehicle"].battery_min_pct()
        # 차량 PLC 시스템 모드가 자동이 아니면(모를 때도) query 말고 모두 거절 — 409 E6101(2026-12-03).
        self.erut_session.system_mode_blocker = self._system_mode_blocker
        self.erut_session.area_diameter = (
            lambda: self.main_screen.orbit_view.target_dimensions()[0] * 1000.0)
        # 100 % 스캔 속도 = 홀더 중심이 검사면을 지나는 속도(if-0.15) — 모재 지름 · 홀더에 따라 다르다.
        self.erut_session.scan_speed_max = self._scan_speed_max
        self.erut_session.side_pitch_blocker = self._side_pitch_blocker
        self.erut_session.scan_lines_blocker = self._scan_lines_blocker
        self.erut_session.top_face_blocker = self._top_face_blocker
        self.erut_session.surface_scale = self._surface_scale
        self.erut_session.motion_remain = self._segment_remain_mm
        self.erut_session.zone_reach_blocker = self._zone_reach_blocker
        # Cobot 설정 「논센서 태스크」 = 비접촉(허공 시험) — start 답에 contact_mode none(if-0.16 Q-60).
        self.erut_session.contact_mode = lambda: "none" if getattr(self, "_nosensor", False) else "contact"
        self.erut_session.mark_waiting_point = lambda: self.mark_runner.waiting_point
        self.erut_session.pause_settled = self._pause_settled
        self.erut_session.pause_holds_position = self._pause_holds_position
        self.erut_session.errors_cleared.connect(self._home_after_reset)
        self.erut_session.fold_requested.connect(lambda: self._home_after_reset([]))
        self.erut_session.can_fold = self._can_fold
        self.erut_session.at_home = self._erut_at_home
        self.erut_session.home_requested.connect(self._send_home_for_erut)
        # 처음 자리로 거두기(ERUT initialize, if-0.17) — 순서는 WrapUpSequence 머리말.
        self.erut_session.initialize_requested.connect(self._start_wrapup_for_erut)
        self.erut_session.work_forgotten.connect(self._forget_erut_work)
        self.erut_session.zone_plan_changed.connect(self._on_zone_plan_changed)
        self.erut_session.initialize_pause_requested.connect(self._pause_wrapup)
        self.erut_session.initialize_resume_requested.connect(self._resume_wrapup)
        self.erut_session.at_initial_position = self._at_initial_position
        # 구역 마감(로봇 홈 · 리프트 0) 중 일시정지 · 재개(Q-62, 2026-12-16).
        self.erut_session.finish_pause_requested.connect(self._pause_zone_finish)
        self.erut_session.finish_resume_requested.connect(self._resume_zone_finish)
        self.erut_session.job_dropped.connect(self._drop_erut_job)
        self.erut_session.stop_fault.connect(self._on_stop_fault)
        self.ros_status.scan_arc_changed.connect(self._on_scan_arc)
        self.ros_status.scan_state_changed.connect(self._track_erut_contact)
        # 로봇이 다음에 움직일 방향 → ERUT evt/motion (if-0.11). 홀더 채널 수는 견주기만.
        self.ros_status.scan_segment_changed.connect(self._on_scan_segment)
        self.erut_session.holder_reported.connect(self._check_holder_channels)
        self.ros_status.command_result.connect(self._on_home_command_result)
        self.ros_status.command_result.connect(self._on_pause_command_result)
        self.ros_status.command_result.connect(self._clear_home_pending_on_failure)
        self.ros_status.command_result.connect(self._note_unpark_reply)
        self.ros_status.command_result.connect(self._on_rest_command_result)
        self.ros_status.command_result.connect(self._on_attach_command_result)
        # 캘리브레이션: 모재 치수를 받아 작업 영역을 고치고 로봇 3점 측정을 돌린다.
        self.erut_session.calibration_requested.connect(self._run_calibration)
        self.erut_session.calibration_stop_requested.connect(self._pause_calibration_lap)
        self.erut_session.calibration_resume_requested.connect(self._resume_calibration_lap)
        self.ros_status.probe_result_changed.connect(self._on_probe_result)
        self.ros_status.probe_poses_changed.connect(self._on_probe_poses)
        # 원점에서 멈춰 선 로봇을 ERUT 의 "작업 시작"으로 풀어 준다.
        self.erut_session.scan_go_requested.connect(self._release_scan_gate)
        # 마킹: 점마다 차량 -> 고정 -> 리프트 -> 로봇(마킹 태스크) -> 복귀.
        self.mark_runner = MarkRunner(
            self.amr, self.lift, self.outrigger, self.retractor,
            send_target=lambda u, v: self.ros_status.send_pose("mark_target", [u, v]),
            start_mark_task=self._start_mark_task,
            restore_scan_task=self._load_scan_task,
            # 로봇은 마킹 자리(290 = 11)에서 이게 올 때까지 선다(레지스터 278).
            release_hold=lambda: self.ros_status.send_value("mark_go", 1),
            parent=self,
        )
        # 점이 로봇 중심(호 가운데)에 오게 차량을 세운다 — 구역과 같은 환산, 반시계(앞) 방향으로만 간다.
        self.mark_runner.vehicle_x = self._mark_vehicle_target
        # 점 높이 — 팔이 받침대 위면 먼저 되돌리고(언파킹), v7 은 리프트 · 플랜지 Z 를 스캔처럼 정한다(2026-12-16).
        self.mark_runner.move_lift = self._move_lift_for_mark
        self.mark_runner.after_secured = self._prepare_after_fixed
        self.mark_runner.finished.connect(lambda *_args: self._wrap_vehicle_position())
        self.mark_runner.activity.connect(self.main_screen.show_activity)
        self.mark_runner.paused_changed.connect(
            lambda paused: self.main_screen.set_pause_override(paused if self.mark_runner.running else None))
        self.mark_runner.finished.connect(lambda *_args: self.main_screen.set_pause_override(None))
        self.mark_runner.finished.connect(self.erut_session.finish_mark)
        # 마커는 ERUT 것이다: 자리에 붙으면 evt/mark_ready, mark_next 가 오면 다음 점.
        self.mark_runner.point_reached.connect(self.erut_session.mark_point_ready)
        self.erut_session.mark_next_requested.connect(self.mark_runner.point_marked)
        self.erut_session.mark_stop_requested.connect(self._stop_erut_marking)
        self.erut_session.mark_pause_requested.connect(self.mark_runner.pause)
        self.erut_session.mark_resume_requested.connect(self._resume_erut_marking)
        self.mark_runner.robot_pause_requested.connect(self._pause_mark_robot)
        self.mark_runner.robot_resume_requested.connect(self._resume_mark_robot)
        # 다른 자리로 갈 때는 리프트를 내리고 아웃트리거를 푼 뒤에 달린다.
        self.mark_runner.prepare_drive = lambda drive: self._prepare_to_drive(
            drive, guard=self._drive_guard_for_mark)
        self.erut_session.mark_requested.connect(self._start_marking)
        self.ros_status.scan_state_changed.connect(self.mark_runner.handle_scan_state)
        self.erut_session.resume_requested.connect(self.sequencer.resume)
        self.erut_session.abort_requested.connect(self._abort_job)
        self.erut_session.reset_requested.connect(
            lambda: self._zero_scan_outputs("ERUT 장애 해제"))
        self.erut_session.reset_requested.connect(self._reset_vehicle_error)
        self.erut_session.reset_requested.connect(self._reset_robot_errors)
        self.erut_session.target_reported.connect(self._keep_erut_target)
        self.erut_session.target_restore_requested.connect(self._restore_erut_target)
        self.erut_session.mount_height_reported.connect(self._apply_erut_mount_height)
        # ERUT 스캔 속도는 ㄹ자 스캔에만 건다(307) — 스캔 밖 이동은 느려지지 않는다.
        self.erut_session.speed_requested.connect(self._apply_scan_speed_ratio)
        # scan.speed_pct = 메인 화면 오른쪽 전체 속도(스캔 밖 이동) — 스캔 줄 속도가 아니다(2026-12-15).
        self.erut_session.global_speed_requested.connect(self._apply_erut_global_speed)
        # scan.speed_mm_s = 탐촉자 중심 스캔 속도 — 로봇 363 에 0.1 mm/s 로(2026-12-15).
        self.erut_session.probe_speed_requested.connect(self._set_erut_probe_speed)

        # 로봇 진행 → ERUT
        self.sequencer.cell_changed.connect(self.erut_session.on_cell_changed)
        # 구간을 다 돌면 로봇이 홈에 들어간 뒤(마지막 높이 구간이면 리프트 0 까지) ERUT 에 완료(2026-11-24).
        self.sequencer.job_complete.connect(self._on_zone_complete)

        # 저장된 연결 설정을 읽은 **뒤에** 붙는다(_apply_stored_settings ·
        # _show_settings_error). 설정 읽기는 비동기라, 여기서 바로 붙으면 기본값
        # 127.0.0.1:1883 에 먼저 붙었다가 다시 붙는다 — 그 PC 의 1883 에 다른
        # 브로커가 있으면 엉뚱한 접속 거부가 뜨고(2026-10-07 리눅스 PC rc=3),
        # 있으면 거기에 online 을 흘린다. 설정 읽기가 끝내 안 오면 기본값으로 붙는다.
        self._erut_start_pending = bool(start)
        if start:
            _call_later(self, ERUT_START_FALLBACK_MS, self._start_erut_link)

    def _show_erut_link(self, *_args) -> None:
        """상단 ERUT 표시를 지금 접속 상태로 맞춘다(2026-10-14 — 두 가지만).

          연결됨           ERUT MQTT 에 붙었고 ERUT 브릿지가 온라인(erut/status online)
          브릿지 끊김      브로커에는 붙었는데 브릿지가 offline 이거나 20초 넘게 조용하다(2026-12-15 — 예전에는
                           브로커만 보고 「연결됨」이 그대로였다)
          브릿지 확인 중   브로커에 막 붙어 아직 erut/status 를 못 받았다
          연결 안 됨       붙지 않았다(접속 정보 비어 있음 · 주소 · 계정 · 네트워크)
          ID 중복          같은 장치 ID 의 다른 RCS 와 번갈아 끊겨 다시 붙기를 멈췄다
        """
        conn = getattr(self, "screens", {}).get("connection")
        if conn is not None and hasattr(conn, "set_erut_state"):
            conn.set_erut_state(self.erut.enabled, self.erut.is_connected, self.erut.halted)
        badge = self.top_bar.badges.get("ERUT")
        if badge is None:
            return
        if self.erut.halted:
            badge.set_state("ID 중복", "StatusDanger")
        elif not self.erut.is_connected:
            badge.set_connected(False)
        else:
            bridge = getattr(self.erut, "erut_bridge_state", True)
            if bridge is False:
                badge.set_state("브릿지 끊김", "StatusDanger")
            elif bridge is None:
                badge.set_state("브릿지 확인 중", "StatusWarn")
            else:
                badge.set_connected(True)

    def _erut_connect_now(self) -> None:
        """연결 설정 「접속」 — 화면의 ERUT 값으로 지금 붙는다(저장 전 값이어도)."""
        self._sync_broker_endpoints()
        if getattr(self, "_erut_start_pending", False):
            self._start_erut_link()
        elif not self.erut.is_connected:
            self.erut.start()
        self._show_erut_link()

    def _erut_disconnect_now(self) -> None:
        """연결 설정 「해제」 — ERUT 에서 끊고 다시 붙지 않는다(「접속」을 누를 때까지). 붙는 중이어도 멈춘다."""
        self._erut_start_pending = False
        self.erut.stop()
        self.main_screen.show_activity("ERUT 접속을 해제했습니다 — 값을 바꾼 뒤 「접속」을 누르면 다시 붙습니다.")
        self._show_erut_link()

    def _start_erut_link(self) -> None:
        """ERUT 브로커 접속을 한 번만 연다(연결 설정을 읽은 뒤)."""
        if not getattr(self, "_erut_start_pending", False):
            return
        self._erut_start_pending = False
        self.erut.start()
        self.erut_session.start()

    def _scan_band_mm(self, plan) -> float:
        """한 줄이 덮는 세로 밴드 높이 [mm].

        EOAT 를 골랐으면 **그 유효 세로 커버가 곧 스캐너 밴드**다 — 몸통도,
        프로브 뭉치 전체 크기도 아니라 **한 번 지날 때 실제로 검사되는
        범위**다(5축 30, 8축 167.5 — services/job_sequencer 의
        PROBE_COVERAGE_MM). 그래서 이 값이 곧 ㄹ자 up 동작의 최대 상승량이
        된다. 로봇도 같은 규칙을 쓴다(dus_init 의 `if eoat_h > 0:
        scan_h = eoat_h`).

        EOAT 를 안 골랐으면 예전처럼 로컬 설정의 스캐너 높이를 쓴다.
        """
        _w, h = plan.eoat_size
        if h <= 0:
            h = self.main_screen.rect_view.work_area()[2]
        return h

    def _fill_from_local_setup(self, plan):
        """ERUT 가 안 준 장비 값(반지름·EOAT)을 RCS 설정으로 채운다.

        기준 규격 20260812 의 prepare/start 에는 area 와 scan 만 있다.
        반지름(바깥 지름 / 2)·검사장비 종류는 prepare/start 에 없는 **우리 쪽 장비 값**이라
        ERUT 가 보내지 않는다. 그대로 두면 0 이 되어 로봇이 굽은 벽을
        평면으로 보고 직선으로 훑고(반지름 0), 프로브 커버도 모른다
        (EOAT 0). 게다가 _send_work_area 가 그 0 을 **설정에 저장**까지
        해서 다음 작업에서도 틀린 값이 남았다.
        """
        extra = self._work_area_extra
        changes = {}
        if plan.radius <= 0:
            # 벽 반지름은 검사 대상 **바깥 지름**의 절반 하나뿐이다(2026-10-19 — 두께는
            # 쓰지 않는다). 검사 대상 지름도 0 이면 평면으로 훑는다(2026-12-04 — 태스크가
            # 1 km 호로 훑는다. 예전에는 "ARC IS ZERO" 로 멈췄다).
            radius = self._outer_radius_mm()
            if radius > 0:
                changes["radius"] = radius
        if plan.eoat_probes <= 0 and float(extra.get("eoat_type", 0) or 0) > 0:
            changes["eoat_probes"] = int(float(extra["eoat_type"]))
        # 상승 높이는 설정이 아니다(2026-11-06) — ERUT 줄 간격은 좌·우 끝 이동높이
        # (if-0.12)로 로봇에 따로 가고(356 · 357), 홀더 유효 높이(263)는 장착 홀더의
        # 기본값(PROBE_COVERAGE_MM)이다.
        return replace(plan, **changes) if changes else plan

    def _start_erut_job(self, plan, prepare_only: bool = False) -> None:
        """ERUT start 로 구간을 시작한다 — 차량 이동 → 아웃트리거 고정 → 리프트 → 로봇.

        prepare 는 값만 확인하고 아무것도 움직이지 않으므로(2026-10-14) ERUT 는
        늘 `prepare_only=False` 로 부른다. 시퀀서의 READY 대기(hold_before_scan)는
        쓰지 않는다.
        """
        self._zone_finish = None               # 앞 구역의 「리프트 0 뒤 완료」는 이 구역과 상관없다
        plan = self._fill_from_local_setup(plan)
        scan_h_mm = self._scan_band_mm(plan)
        # 로봇이 이번 구역에서 3점 측정을 시작할 때까지 290~299 는 지난 구역 값이다 —
        # 진행률 100 · 끝 줄 위치를 그대로 내보내지 않는다(if-0.12 탭11 Q-48 ②).
        self._contact_armed = False
        self.simulator.begin_external(plan.column_count)
        # 구간 하나 = job 하나. prepare 가 오면 차량을 구간 x 로, 리프트를
        # 구간 y 로 정렬한 뒤 로봇이 프로브 3점을 잡고 원점에 선다.
        # 펜던트에 무엇이 올라가 있든 **체크한 판**의 스캔 태스크로 돈다 — 경로만 노드에 넘긴다.
        # 불러오기는 스캔을 틀 때 노드(start_scan_task)가 한다(task -p → task -s → play → 500 확인).
        # 여기서 미리 불러오지 않는다(2026-12-04 현장): 바로 뒤에 나가는 주행 전 파킹(rest)과 노드에서
        # 순서가 뒤바뀐다 — rclpy 는 한꺼번에 온 서비스 요청을 서비스를 만든 순서(move_rest 가
        # load_scan_task 보다 앞)로 처리해, 막 튼 받침대 태스크를 스캔 태스크가 덮어 파킹이 실패했다.
        self._push_task_paths()
        self._record_job("ERUT", self.erut_session.job_id, plan)
        self._erut_layout_plan = plan
        self._layout_zone_id = self.erut_session.zone_id
        self.sequencer.label_override = self._erut_cell_name
        self.sequencer.start(plan, scan_h_mm, base_lift_mm=plan.lift_offset_mm,
                             move_first=True, hold_before_scan=prepare_only)

    def _abort_job(self) -> None:
        """ERUT 중단 요청(작업자 검사 종료). 멈추고 벽에서 물러나 홈으로 간다.

        규격 탭1: abort = 검사 마감, "로봇을 대기 상태로 되돌림". pause 처럼
        그 자리에서 이어갈 일이 없으므로 제자리에 두지 않는다 — 프로브가
        벽에 눌린 채로 있으면 다음 차량 이동을 못 한다. 홈 이동은 TCP -Z 로
        먼저 물러난 뒤 올라가므로(노드 move_home) 곡면을 긁지 않는다.
        """
        self._drop_robot_starts()           # 걸려 있던 play 가 뒤늦게 가지 않게
        self._stop_wrapup(robot=False)      # 작업 끝 정리도 멈춘다(로봇은 세션이 robot_stop_requested 로 세운다)
        self._pending_motions.clear()       # 미뤄 둔 차량·리프트 이동도 버린다
        self._paused_motions = []           # 일시정지로 세워 둔 이동의 목표도 버린다
        self._new_drive_generation()        # 걸어 둔 주행 준비(리프트 0 · FINISH · 파킹 뒤 주행)도 버린다
        self._auto_home_sent = False
        self._forget_rest()                 # 파킹을 기다리던 표시도 — 다음 주행 때 다시 보낸다
        self._motion_wait_timer.stop()
        self._zero_scan_outputs("ERUT 정지")
        self._cancel_measured_lap()          # 먼저 — 아래가 한 바퀴 기록을 지운다
        self._end_local_calibration("ERUT 정지")
        self._calibration_lap = None
        self.main_screen.set_pause_override(None)
        self.sequencer.stop()
        self._normal_waiters = []              # 로봇 정상 모드를 기다리던 태스크(홈 · 파킹)도 버린다
        for adapter in (self.lift, self.amr, self.outrigger, self.retractor, self._vehicle_finish):
            adapter.cancel()
        self.simulator.stop_cycle()
        # 마킹 중이었으면 마킹을 접고 스캔 태스크로 되돌린다(cancel 이 한다).
        self.mark_runner.cancel()
        # 원점 대기 표시를 푼다. 로봇은 290 = 7 을 들고 멈추므로 표시가 남아
        # query 가 계속 ready 로 답했다.
        self._origin_waiting = False
        why = self._system_mode_blocker()
        if why:
            # 자동이 아닐 때 받은 정지(2026-12-22) — 세우기만 한다. 사람이 조작반으로 차량을 다루는 중이라 팔 · 리프트를
            # 스스로 움직이지 않는다.
            self.main_screen.show_activity(
                f"작업을 그 자리에서 정지했습니다 — {why}. 로봇 홈 · 리프트 0 은 자동으로 바꾼 뒤 하세요.")
            return
        if self._arm_on_rest():
            # 받침대 위(파킹)는 이동 안전 자세다 — 되돌리지 않는다(2026-12-01). 홈은 스캔 전에만 간다.
            self.main_screen.show_activity("작업을 중단했습니다 — 팔은 받침대 위(파킹)에 그대로 둡니다.")
        else:
            self.main_screen.show_activity("작업을 중단했습니다 — 벽에서 물러나 홈으로 갑니다.")
            # 정지·태스크 교체가 먼저 처리되도록 잠깐 뒤에 홈을 보낸다.
            _call_later(self, ABORT_HOME_DELAY_MS, self._send_home)
        # 로봇이 홈에 들어간 뒤 리프트를 0 으로(2026-11-24 — ERUT 정지). 홈은 위에서 보냈다.
        if self.lift.position > self.DRIVE_TOLERANCE_MM:
            self._auto_home_sent = True
            self.main_screen.show_activity("로봇이 홈에 들어간 뒤 리프트를 0 mm 로 내립니다.")
            self._defer_until_robot_idle(
                self.LIFT_ZERO_AFTER_STOP, lambda: self.lift.move_to(0.0, " mm", label="정지 뒤 0 mm"))

    # ---- ERUT 구간 마감 (2026-11-24) ------------------------------------------------
    #: 구역 위 끝이 모재 높이에서 이 안 [mm] 이면 마지막 높이 구간으로 본다.
    LAST_ZONE_TOLERANCE_MM = 1.0

    def _zone_top_mm(self) -> float | None:
        """지금 ERUT 구역의 위 끝 [mm, 모재 아래 끝부터]. 모르면 None."""
        plan = self.erut_session._plan
        if plan is None:
            return None
        rows = max(int(plan.row_count or 1), 1)
        return float(plan.origin_y) + rows * float(plan.cell_height) - (rows - 1) * float(plan.pitch_y or 0.0)

    def _is_last_height_zone(self) -> bool:
        """구역 위 끝이 모재 높이(검사 대상 높이 — ERUT geometry.height)에 닿거나 넘으면 마지막 높이 구간이다.

        ERUT start 에는 「마지막 높이」 표시가 없어 이렇게 판단한다(2026-11-24 사용자 결정).
        """
        if self._top_face():
            return True                      # 상단면 구역은 모두 같은 높이(모재 위 끝)다
        top = self._zone_top_mm()
        height_mm = self.main_screen.orbit_view.target_dimensions()[1] * 1000.0
        return top is not None and height_mm > 0 and top >= height_mm - self.LAST_ZONE_TOLERANCE_MM

    def _on_zone_complete(self) -> None:
        """구간을 다 돌았다 — 로봇이 홈에 들어간 뒤 ERUT 에 완료를 낸다(2026-11-24).

        마지막 높이 구간이면 다음 일이 리프트 하강이라 로봇 홈 → 리프트 0 mm 까지 마친 뒤 낸다. 그동안 ERUT
        에는 running 이다(완료 전). 로봇은 구간 끝 플래그(290 = 5)를 먼저 쓰고 스스로 홈으로 간다 — 예전에는
        그 플래그를 보자마자 완료를 냈다.
        """
        session = self.erut_session
        if not session._start_req_id:
            session.on_job_complete()          # ERUT 구간이 아니다 — 낼 것이 없다
            return
        last = self._is_last_height_zone()
        note = " · 리프트를 0 mm 로 내린 뒤" if last and self.lift.position > self.DRIVE_TOLERANCE_MM else ""
        self.main_screen.show_activity(f"구간 검사를 마쳤습니다 — 로봇이 홈에 들어간 뒤{note} ERUT 에 완료를 알립니다.")

        # 완료는 이 구역 것만 낸다(2026-12-22). 리프트가 실패해 닫힌 구역의 「도착하면 완료」가 남아 있다가, 다음
        # 구역의 리프트 도착에 스캔도 하지 않은 구역을 완료(200)로 알렸다. 정지 · 장애 · 새 구역이 표를 지운다.
        token = self._zone_finish = object()

        def complete() -> None:
            if self._zone_finish is token and session._start_req_id:
                self._zone_finish = None
                session.on_job_complete()
                self._note_battery_after_zone()

        def after_home() -> None:
            if self._zone_finish is not token or not session._start_req_id:
                return                             # 그사이 정지 · 장애로 닫혔다
            if last and self.lift.position > self.DRIVE_TOLERANCE_MM:
                self.main_screen.show_activity("마지막 높이 구간 — 리프트를 0 mm 로 내린 뒤 ERUT 에 완료를 알립니다.")
                self._once(self.lift.arrived, complete)
                self.lift.move_to(0.0, " mm", label="마지막 높이 구간 뒤 0 mm")
                return
            complete()

        self._defer_until_robot_idle("ERUT 구간 완료 통보", after_home)

    def _connect_sequencer(self) -> None:
        """격자 순회를 로봇·리프트·AMR·화면·MQTT에 잇는다.

        시퀀서는 어느 셀인지만 판단하고, 실제 동작은 전부 시그널로 넘긴다.
        나중에 실제 PLC/AMR이 생기면 더미 어댑터만 갈아끼우면 된다.
        """
        seq = self.sequencer
        seq.activity.connect(self.main_screen.show_activity)
        self.lift.activity.connect(self.main_screen.show_activity)
        self.amr.activity.connect(self.main_screen.show_activity)
        self.outrigger.activity.connect(self.main_screen.show_activity)
        self.retractor.activity.connect(self.main_screen.show_activity)
        self.lift.position_changed.connect(self._show_motion_position)
        self.amr.position_changed.connect(self._show_motion_position)

        # 이동 요청 → 더미 어댑터 → 도착 신호 → 시퀀서
        # 구역 아래 끝 높이를 받는다 — 로봇 팔이 닿으면 리프트를 그대로 두고 팔을 든다
        # (_move_lift_for_cell, 2026-11-09).
        seq.lift_target_requested.connect(
            lambda mm: self._defer_until_robot_idle(
                f"리프트 {mm:,.0f} mm", lambda: self._move_lift_for_cell(mm)))
        # AMR 은 시퀀서가 **열 번호**로 부르는데, 바깥에는 이동 거리(mm)를
        # 알려야 한다(ERUT 규격 탭5 progress.moved). 열 간격으로 환산해
        # 어댑터에는 거리를 주고, 화면 문구에만 열 번호를 남긴다.
        seq.amr_move_requested.connect(
            lambda column: self._defer_until_robot_idle(
                f"{column}구역 차량 이동", lambda: self._move_amr_to_column(column), kind="drive"))
        self.lift.arrived.connect(seq.lift_arrived)
        # 고정 → 리프트 0(음수였으면) → 로봇 정상 모드 → 홈 → 구역 높이(2026-12-23).
        seq.after_secured = self._prepare_after_fixed
        # 일시정지 뒤 장비가 다 섰는지 다시 본다(if-0.6 — paused 는 선 뒤에만).
        for motion in (self.lift, self.amr, self.outrigger, self.retractor):
            motion.arrived.connect(self._on_pause_tick)
        seq.state_changed.connect(self._on_pause_tick)
        seq.state_changed.connect(self._resume_waiting_drive)
        self.ros_status.task_state_changed.connect(self._on_pause_tick)
        self.amr.arrived.connect(seq.amr_arrived)
        # 아웃트리거 고정(1단계)과 안전 위치 복귀(4단계)도 아직 더미다.
        seq.secure_requested.connect(lambda: self.outrigger.move_to(1, " 고정"))
        seq.retract_requested.connect(lambda: self.retractor.move_to(1, " 복귀"))
        self.outrigger.arrived.connect(seq.secured)
        self.retractor.arrived.connect(seq.retracted)

        # 로봇: 셀 치수는 한 번만, play는 셀마다.
        seq.work_area_requested.connect(self._send_job_work_area)
        seq.robot_start_requested.connect(self._start_robot_scan)
        seq.robot_stop_requested.connect(self._stop_robot_scan)
        seq.robot_pause_requested.connect(self._pause_robot_scan)
        seq.motion_pause_requested.connect(self._pause_motions)
        seq.motion_resume_requested.connect(self._resume_motions)
        seq.robot_resume_requested.connect(self._resume_robot_scan)
        self.ros_status.scan_state_changed.connect(seq.handle_scan_state)
        self.ros_status.scan_state_changed.connect(self._handle_probe_error)
        self.ros_status.scan_state_changed.connect(self._check_scan_lines_taken)
        self.ros_status.scan_state_changed.connect(self._handle_alive)
        self.ros_status.scan_state_changed.connect(self._handle_origin_wait)
        self.ros_status.scan_state_changed.connect(self._handle_vehicle_wait)
        self.ros_status.scan_state_changed.connect(self._report_probe_fit)

        # 화면
        seq.state_changed.connect(self._show_sequencer_state)
        seq.cell_changed.connect(self._show_sequencer_cell)
        seq.job_complete.connect(self._finish_job)

    def _show_motion_position(self, _value: float) -> None:
        """가상 차량·리프트가 움직일 때마다 화면 값을 갱신한다."""
        self.main_screen.set_motion_values(self.lift.position, self.amr.position)

    def _move_amr_to_column(self, column: int) -> None:
        """열 번호를 이동 거리로 바꿔 AMR 더미에 넘긴다."""
        plan = self.sequencer.plan
        pitch = plan.column_pitch if plan is not None else 0.0
        if plan is not None and plan is getattr(self, "_erut_layout_plan", None):
            # ERUT 구역(원통 · 곡판 같음, 2026-11-30): 로봇 중심이 구역 가운데에 오게 선다 — 로봇이 거기서
            # 좌우로 가로/2 씩 훑어 start.x ~ end.x 를 덮는다(0~150 구역이면 차량 75). 곡판도 QR 이 영점이다.
            distance = self._vehicle_x(plan.section_center_x)
        else:
            # RCS 격자: 1구역(지금 자리 0)에서 열 간격(가로 - 겹침)씩 간다.
            distance = max(0, int(column) - 1) * pitch
        name = self._erut_cell_name()
        # 괄호 안은 영점에서의 목표 위치다 — 차량에 보내는 거리는 지금 자리에서의 차이(set_dist)이고, 어댑터가
        # 「이번 이동 ±… mm」로 붙인다(2026-12-10 — 괄호 숫자를 보낸 거리로 읽었다).
        label = f"{name or f'{column}구역'} (영점에서 {distance:,.0f} mm)"
        # 앞(반시계)으로만 간다 — 목표가 뒤면 QR 을 지나 한 바퀴 돌아간다(2026-12-16). 곡판은 뒤로 갈 수 없다.
        forward = self._forward_vehicle_target(distance)
        if forward is None:
            self._on_vehicle_problem(
                f"{name or f'{column}구역'} 은(는) 차량보다 뒤쪽 구역이라 갈 수 없습니다(곡판) — 차량을 QR(원점) 앞으로 옮겨 캘리브레이션부터 다시 하세요")
            return
        distance = forward
        if abs(distance - self.amr.position) <= self.DRIVE_TOLERANCE_MM:
            # 같은 세로 줄(바로 위·아래 구간) — 차량은 그대로 두고 리프트만 옮긴다.
            self.amr.move_to(distance, " mm", label=label)
            return
        self._prepare_to_drive(
            lambda: self.amr.move_to(distance, " mm", label=label),
            guard=self._drive_guard_for_job)

    def _erut_cell_name(self) -> str:
        """ERUT 구역의 셀 이름(4B 등, 2026-12-01). ERUT 작업이 아니면 빈 글자.

        ERUT 는 구역을 하나씩 보내 시퀀서 안에서는 늘 1A 다 — 알림이 계속 「1A」로 나왔다. ERUT evt/progress 의
        location.cell 과 같은 이름(area 원점으로 센 전체 격자 자리)을 쓴다. 요청에 zone_id 가 실렸으면(if-0.21) ERUT
        화면과 같은 그 이름이다.
        """
        plan = self.sequencer.plan
        if plan is None or plan is not getattr(self, "_erut_layout_plan", None):
            return ""
        return self._layout_zone_id or cell_label(plan.section_column, plan.section_row)

    #: 이보다 가까우면 차량은 안 움직인다고 본다 [mm].
    DRIVE_TOLERANCE_MM = 1.0

    def _vehicle_x(self, surface_x: float) -> float:
        """검사면 x [mm] → 차량 주행 거리 [mm] (캘리브레이션 QR 영점에서).

        차량 위치는 로봇 중심(호 가운데)의 x 다. 둘레를 넘은 x 는 이음매를 지나
        감긴 자리로 접고(한 바퀴를 더 돌지 않는다), 차량 설정의 주행 배율(_travel_scale)을
        곱한다 — 차량은 모재에서 떨어진 바깥 궤적을 돌아 같은 각도라도 더 달린다.
        """
        x = float(surface_x)
        shape, width_m = self.main_screen.orbit_view.target_shape()
        if shape == SHAPE_PLATE:
            # 곡판은 이음매가 없어 감지 않는다. QR 은 원통처럼 영점(x 0 = 판 왼쪽 끝)에 붙인다 — 차량 위치 0 이
            # 판의 x 0 이다(2026-11-30, ERUT Q-55 답). 넓은 곡판은 차량을 옮겨 가며 구역 가운데에서 훑는다.
            pass
        else:
            circumference = self._target_length_mm()
            if circumference > 0:
                x %= circumference
        return x * self._surface_scale() * self._travel_scale()

    def _vehicle_lap_mm(self) -> float:
        """원통 한 바퀴의 차량 주행 거리 [mm](주행 배율 포함). 곡판 · 모를 때 0."""
        shape, _width = self.main_screen.orbit_view.target_shape()
        if shape == SHAPE_PLATE:
            return 0.0
        circumference = math.pi * self.main_screen.orbit_view.target_dimensions()[0] * 1000.0
        return circumference * self._travel_scale() if circumference > 0 else 0.0

    def _wrap_vehicle_position(self) -> None:
        """차량 위치를 한 바퀴 안(0 ~ 한 바퀴)으로 접는다 — QR 을 넘어 간 뒤. 움직이는 중이면 두지 않는다."""
        lap = self._vehicle_lap_mm()
        position = float(self.amr.position)
        if lap <= 0 or self.amr.moving or 0.0 <= position < lap:
            return
        if self.amr.active == "vehicle" and self._vehicle_amr.paused:
            return                              # 일시정지로 세워 둔 주행 — 같은 목표로 이어 가야 한다
        self.amr.reset(position % lap)

    def _forward_vehicle_target(self, target: float) -> float | None:
        """차량 목표 위치(영점에서 [mm]) → 지금 자리에서 **앞(반시계)으로만** 가는 목표(2026-12-16 사용자).

        RCS 는 차량에 뒤로(−) 가는 거리를 보내지 않는다 — 뒤로 가는 것은 차량이 스스로 위치를 잡는 동작(QR 정렬
        등)뿐이다. 목표가 지금 자리보다 뒤(영점 쪽이 가깝거나 목표를 지나 있음)면 원통은 QR 을 지나 한 바퀴를 돌아
        「지금 → QR 가운데 + QR → 목표」만큼 간다. 같은 자리(DRIVE_TOLERANCE_MM 안)면 지금 자리. 곡판은 감기지
        않아 뒤 목표로 갈 수 없다 — None.
        """
        self._wrap_vehicle_position()
        position = float(self.amr.position)
        delta = float(target) - position
        if abs(delta) <= self.DRIVE_TOLERANCE_MM:
            return position
        if delta > 0:
            return float(target)
        lap = self._vehicle_lap_mm()
        if lap <= 0:
            return None
        forward = delta % lap
        if forward > lap - self.DRIVE_TOLERANCE_MM:
            return position
        return position + forward

    def _mark_vehicle_target(self, surface_x: float) -> float:
        """마킹 점 x → 차량 목표 위치. 차량은 스캔처럼 반시계(앞) 방향으로만 돈다(2026-12-16 사용자).

        마지막 구역은 구역 가운데에 맞추느라 QR(위치 0)보다 뒤에 서 있다. 점이 그보다 앞(작은 x)이면 뒤로 가지
        않고 QR 을 지나 「지금 위치 → QR 가운데 + QR → 점 가운데」만큼 간다. 곡판은 감기지 않아 그대로다.
        """
        target = self._vehicle_x(surface_x)
        forward = self._forward_vehicle_target(target)
        # 곡판의 뒤 점은 갈 수 없다 — 목표를 그대로 넘기면 어댑터가 뒤로 가는 이동을 거절해 알린다.
        return target if forward is None else forward

    def _move_lift_for_mark(self, point: dict) -> None:
        """마킹 점 높이로 리프트를 — 팔이 홈에 선 뒤에만(받침대 위면 먼저 되돌린다, 2026-12-16).

        v7 은 스캔과 같은 셈이다: 점 높이 = 스캔 시작 높이(ERUT 거치 높이) + y 를 EOAT 중심으로 두고, 리프트 높이와
        플랜지 Z(361)를 함께 정한다 — 마킹 태스크가 그 높이에서 3점을 재고 원점 높이(v = 0)에 붙는다. 예전에는 y 를
        그대로 리프트 높이로 써서 마지막 스캔 구역의 플랜지 Z 가 남은 엉뚱한 높이에 붙었다.
        """
        y = float(point.get("y", 0.0))

        def move() -> None:
            if not self.mark_runner.running:
                return
            if self._uses_start_z():
                floor = self._zone_floor_mm(y)
                plan = plan_start_height(floor, 0.0, self._height_limits())
                reason = plan.reason or self._start_z_blocker()
                if reason:
                    self._on_vehicle_problem(f"마킹 높이: {reason}")
                    return
                self._start_z_zone = (floor, 0.0)
                self._send_start_z(plan.start_z_mm)
                self.main_screen.show_activity(
                    f"마킹 {point.get('id', '')}: 높이 {floor:,.0f} mm(바닥 기준) — 리프트 {plan.lift_mm:,.0f} mm 로 갑니다.")
                self.lift.move_to(plan.lift_mm, " mm", label=f"마킹 {point.get('id', '')}")
                return
            self.lift.move_to(y, " mm", label=f"마킹 {point.get('id', '')}")

        self._defer_until_robot_idle(f"마킹 {point.get('id', '')} 리프트", move)

    def _prepare_to_drive(self, drive, guard=None) -> None:
        """차량이 달리기 전에 리프트를 내리고 아웃트리거를 푼 뒤 drive() 한다.

        옆 세로 줄로 갈 때 순서: 리프트 0 mm(아웃트리거가 고정된 채 — 차량은
        고정돼 있어야 리프트를 움직인다) → 아웃트리거 해제 → 주행. 도착하면
        시퀀서가 다시 고정(1단계) → 리프트를 그 구간 높이로(2단계) 한다.
        예전에는 리프트를 올린 채, 아웃트리거를 고정한 채 차량을 달렸다.

        실제 차량이면 아웃트리거 해제 대신 **작업 끝**(RobotControl state "FINISH")을 보낸다 — 차량은
        도착하면 스스로 HOLD(아웃트리거 고정)하고 이 신호를 기다리며, 받으면 홀딩을 풀고 아웃트리거를 올려
        이동할 수 있는 상태(FINISH)가 된다. 아웃트리거가 이미 올라가 있어도 보낸다. 다만 PAUSE 로 세워 둔
        주행이 있으면(재개) 보내지 않는다 — FINISH 가 그 작업을 끝내 버린다.

        `guard()` 는 단계마다 "go"/"wait"/"drop" 을 돌려준다 — 그 사이 작업이
        일시정지되면 기다렸다 재개 때 잇고, 정지되면 버린다.
        """
        # 세대 번호(2026-12-17) — 준비 단계는 「도착하면 다음 단계」로 걸어 두는데, 정지 · abort 로 장비가 도착 없이
        # 서도 걸어 둔 것은 남는다. 다음 작업이 같은 준비를 다시 걸면 도착 때 옛 것과 새 것이 둘 다 이어져 차량에
        # 주행을 두 번 보냈다(옛 목표 · 새 목표). 새 준비 · 정지 · abort 가 번호를 올리고, 옛 번호는 잇지 않는다.
        generation = self._new_drive_generation()
        steps = []
        below = self.lift.position < -self.REST_LIFT_TOLERANCE_MM
        held = self.amr.active == "vehicle" and vehicle_held(self.vehicle.last_status or {})
        if below and (held or self._rest_required() and not self._arm_on_rest()):
            # 리프트가 0 아래로 처져 있다(2026-12-23) — 0 mm 로 맞춘 뒤 아웃트리거를 푼다. 팔이 홈이든 받침대 위든 같다.
            # 아웃트리거가 이미 올라가 있으면 리프트는 움직일 수 없으니(AGV) 팔이 받침대 위일 때 그대로 달린다.
            steps.append((self.lift, "주행 전에 리프트를 0 mm 로 맞춥니다.",
                          lambda: self.lift.move_to(0.0, " mm", label="주행 전 0 mm")))
        elif self.lift.position > self.DRIVE_TOLERANCE_MM:
            steps.append((self.lift, "주행 전에 리프트를 내립니다.",
                          lambda: self.lift.move_to(0.0, " mm", label="주행 전 0 mm")))
        # 리프트가 0 mm 에 선 뒤(아웃트리거가 고정된 채) 팔을 받침대에 올린다(2026-11-26).
        steps.append((None, "", None))
        if self.amr.active == "vehicle" and not self._vehicle_amr.paused:
            steps.append((self._vehicle_finish,
                          "주행 전에 차량에 작업 끝(finish)을 보냅니다 — 홀딩 해제 · 아웃트리거 올림.",
                          lambda: self._vehicle_finish.move_to(0)))
        elif self.amr.active != "vehicle" and self.outrigger.position >= 1:
            steps.append((self.outrigger, "주행 전에 아웃트리거를 풉니다.",
                          lambda: self.outrigger.move_to(0, " 해제")))

        def run(index: int) -> None:
            if generation != self._drive_generation:
                return                              # 정지 · 다음 작업으로 버린 준비 — 잇지 않는다
            state = guard() if guard else "go"
            if state == "drop":
                return
            if state == "wait":
                self._drive_waiting = lambda: run(index)
                return
            if index >= len(steps):
                drive()
                return
            motion, text, start = steps[index]
            if motion is None:
                self._rest_before_drive(lambda: run(index + 1))
                return
            self.main_screen.show_activity(text)
            self._once(motion.arrived, lambda: run(index + 1))
            start()

        run(0)

    def _new_drive_generation(self) -> int:
        """주행 준비 세대 번호를 올린다 — 앞서 걸어 둔 주행 준비는 더 잇지 않는다."""
        self._drive_generation = getattr(self, "_drive_generation", 0) + 1
        self._drive_waiting = None
        return self._drive_generation

    def _rest_before_drive(self, then) -> None:
        """주행 전에 팔을 받침대에 올린 뒤 then() — 로봇이 있는 장비면 **언제나**(2026-11-26).

        못 올리면(위치 미저장 · 태스크 없음 · 리프트가 0 mm 아님) 달리지 않는다(_rest_failed · E2002).
        로봇이 없는 구성(홈 플래그를 한 번도 못 봄)만 그냥 달린다.
        """
        if self._arm_on_rest() or not self._rest_required():
            then()
            return
        self._defer_until_robot_idle("주행 전 팔 받침대 파킹", then, kind="rest")

    def _drive_guard_for_job(self) -> str:
        state = self.sequencer.state
        if state is SequencerState.MOVING_AMR:
            return "go"
        if state is SequencerState.PAUSED and self.sequencer.resume_state is SequencerState.MOVING_AMR:
            return "wait"
        return "drop"

    def _pause_motions(self) -> None:
        """일시정지 — 구간 이동 중인 차량 · 오르내리는 리프트 · 아웃트리거를 그 자리에 세운다.

        예전에는 가던 곳까지 가고 도착만 미뤘다(2026-11-12 — 일시정지면 바로 서야 한다). 목표를
        기억해 두었다가 재개하면 같은 목표로 다시 보낸다 — 닿으면 하던 순서(시퀀서 · 주행 준비)가
        이어진다. 정지는 목표를 버린다(_stop_job_locally · _abort_job).
        """
        held = []
        for motion in (self.amr, self.lift, self.outrigger):
            if motion.moving:
                held.append((motion, motion.target))
                motion.pause()
        self._paused_motions = held
        if held:
            self.main_screen.show_activity("일시정지 — 움직이던 차량 · 리프트를 그 자리에 세웠습니다.")

    def _resume_motions(self) -> None:
        """재개 — 세워 둔 차량 · 리프트를 같은 목표로 다시 보내고, 미뤄 둔 이동도 잇는다."""
        held, self._paused_motions = getattr(self, "_paused_motions", []), []
        for motion, target in held:
            motion.move_to(target, label=f"{target:g} (재개)")
        if held:
            self.main_screen.show_activity("재개 — 세워 둔 차량 · 리프트가 가던 곳으로 다시 갑니다.")
        if self._pending_motions:
            self._run_pending_motions()
            if self._pending_motions and not self._motion_wait_timer.isActive():
                self._motion_wait_timer.start(self._robot_wait_ms())

    def _motions_on_hold(self) -> bool:
        """일시정지 중이라 차량 · 리프트를 새로 움직이면 안 되는가 — 구역 마감 · 거두기의 일시정지도(2026-12-16)."""
        return (self.sequencer.state is SequencerState.PAUSED
                or getattr(self.erut_session, "_paused_work", "") in ("finish", "initialize"))

    def _resume_waiting_drive(self, *_args) -> None:
        """일시정지로 멈춰 둔 주행 준비를 재개 때 잇는다."""
        waiting = getattr(self, "_drive_waiting", None)
        if waiting is None:
            return
        if self.sequencer.state is SequencerState.PAUSED or self.mark_runner.paused:
            return
        self._drive_waiting = None
        waiting()

    def motion_state(self) -> dict:
        """가상 차량·리프트의 현재 값. ERUT 응답에 실어 나간다.

        규격 탭5 에 이미 자리가 있는 값들이다 — query 응답의 `lift_height`
        (리프트 있는 장치만, 화면 표시용)와 evt/progress 의 `moved`(mm,
        선택, 표시용). 새 필드를 만드는 게 아니라 비어 있던 자리를 채운다.

        실제 PLC/AMR 이 붙으면 DummyMotionAdapter 만 갈아끼우면 되고
        여기는 그대로다.
        """
        return {
            "lift_height": round(self.lift.position, 1),
            "moved": round(self.amr.position, 1),
        }

    def _on_target_dimensions(self, diameter_m: float, height_m: float) -> None:
        """검사 대상 바깥 지름 · 높이가 바뀌었다 — 저장하고 로봇 반지름(260 · 261)도 맞춘다.

        로봇 반지름은 바깥 지름의 절반 하나뿐이라(2026-10-19), 지름을 고치면 작업
        영역을 다시 보낸다. 로봇과 끊겨 있거나 태스크가 돌면 붙은 뒤 · 끝난 뒤에 보낸다.
        """
        shape, width_m = self.main_screen.orbit_view.target_shape()
        self.settings_service.save(
            "inspection_target", {"diameter_m": diameter_m, "height_m": height_m,
                                  "shape": shape, "width_m": width_m,
                                  "thickness_m": self.main_screen.orbit_view.target_thickness()})
        # 차량 주행 배율도 모재 지름에 따라 바뀐다(차량 설정 화면 표시).
        self.screens["vehicle"].set_target_diameter(float(diameter_m) * 1000.0)
        width, height, scan_h, overlap = self.main_screen.rect_view.work_area()
        self._send_work_area(width, height, scan_h, overlap, **self._work_area_extra)
        self._show_erut_layout()               # 받아 둔 ERUT 구역 배치가 이 모재 것이면 그린다

    def _set_target_dimensions(self, diameter_m: float, height_m: float) -> None:
        """검사 대상 바깥 지름 · 높이를 바꾼다(ERUT calibrate 등) — 화면 · 저장 · 로봇."""
        self.main_screen.orbit_view.set_target_dimensions(diameter_m, height_m)
        self._on_target_dimensions(diameter_m, height_m)

    def _set_target_geometry(self, geometry: dict) -> None:
        """검사 대상을 ERUT geometry{shape, diameter, height[, width]} [mm] 로 바꾼다.

        곡판(curved_plate)은 판 가로(width)도 남긴다 — 구역 배치 · 차량 이동이 감기지 않는다.
        높이가 0 이면 지금 높이를 그대로 둔다.
        """
        _old_d, old_h = self.main_screen.orbit_view.target_dimensions()
        height = float(geometry.get("height") or 0.0)
        shape = str(geometry.get("shape") or SHAPE_CYLINDER)
        width_m = float(geometry.get("width") or 0.0) / 1000.0 if shape == SHAPE_PLATE else 0.0
        self.main_screen.orbit_view.set_target_shape(shape, width_m, float(geometry.get("thickness") or 0.0) / 1000.0)
        self._set_target_dimensions(float(geometry.get("diameter") or 0.0) / 1000.0,
                                    height / 1000.0 if height > 0 else old_h)

    def _target_geometry(self) -> dict:
        """지금 RCS 검사 대상 — ERUT 와 같은 꼴 {shape, diameter, height[, width]} [mm]."""
        diameter_m, height_m = self.main_screen.orbit_view.target_dimensions()
        shape, width_m = self.main_screen.orbit_view.target_shape()
        geometry = {"shape": shape, "diameter": diameter_m * 1000.0, "height": height_m * 1000.0}
        if shape == SHAPE_PLATE:
            geometry["width"] = width_m * 1000.0
        if shape == SHAPE_CYLINDER_TOP:
            geometry["thickness"] = self.main_screen.orbit_view.target_thickness() * 1000.0
        return geometry

    def _target_length_mm(self) -> float:
        """검사면 x 의 길이 [mm] — 원통은 둘레 π × 지름, 상단면은 벽 두께 한가운데 원의 둘레, 곡판은 판 가로(감기지 않는다)."""
        geometry = self._target_geometry()
        if geometry["shape"] == SHAPE_PLATE:
            return float(geometry.get("width") or 0.0)
        return math.pi * geometry["diameter"] / self._surface_scale()

    # ---- 원통 상단면 (cylinder_top, 2026-12-30) ------------------------------------------
    #: 원통 상단면 태스크(<버전>_top · _top_nosensor)가 있는 로봇 태스크 판.
    TOP_FACE_TASKS = frozenset({"dusan_v8"})

    def _top_face(self) -> bool:
        """지금 검사 대상이 원통 상단면인가."""
        return self.main_screen.orbit_view.target_shape()[0] == SHAPE_CYLINDER_TOP

    def _surface_scale(self) -> float:
        """검사면 x 1 mm 가 모재 바깥 둘레에서는 몇 mm 인가.

        상단면의 x 는 벽 두께 한가운데 원을 따라 잰다. 로봇 호(256 · 286) · 탐촉자 속도(363)와 차량 주행은 바깥면
        기준이라, 같은 각도가 되도록 지름 ÷ (지름 − 두께) 를 곱해 보내고 받은 값은 나눈다. 다른 모양은 1 이다.
        """
        if not self._top_face():
            return 1.0
        view = self.main_screen.orbit_view
        diameter, thickness = view.target_dimensions()[0], view.target_thickness()
        return diameter / (diameter - thickness) if 0 < thickness < diameter / 2 else 1.0

    def _face_height_mm(self) -> float:
        """검사면 y 의 길이 [mm] — 모재 높이, 상단면은 폭(벽 두께)."""
        geometry = self._target_geometry()
        return geometry["thickness"] if geometry["shape"] == SHAPE_CYLINDER_TOP else geometry["height"]

    def _top_face_blocker(self) -> str:
        """원통 상단면을 지금 못 하면 그 까닭(→ 501 E6501 · 「검사 시작」 거절). 하면 ""."""
        version = getattr(self, "_task_version", "") or DEFAULT_TASK_VERSION
        if version not in self.TOP_FACE_TASKS:
            return f"로봇 태스크를 {', '.join(sorted(self.TOP_FACE_TASKS))} 로 바꿔야 합니다"
        if self.ros_status.lacks_write("top_probe_drop"):
            return ("로봇 제어 노드가 상단면 높이 칸(레지스터 382)을 모릅니다 — "
                    "RCS PC 에서 colcon build 를 다시 해야 합니다")
        if self._top_drop_mm() <= 0:
            return "스캔 작업 설정의 상단면 스캔 높이가 3점 측정 높이보다 낮아야 합니다"
        return ""

    def _top_drop_mm(self) -> float:
        """상단면 — 3점 측정 높이에서 스캔 높이까지 내려가는 거리 [mm]."""
        setup = self.screens["scan_setup"]
        return setup.top_probe_mm() - setup.top_scan_mm()

    def _outer_radius_mm(self) -> float:
        """벽 바깥 반지름 [mm] = 검사 대상 **바깥 지름** / 2. 모르면 0.

        2026-10-19 부터 RCS 는 바깥 지름 하나만 가지고 작업한다 — 두께는 쓰지 않는다.
        로봇이 훑는 면이 바깥면이라 호 · 3점 측정 · 좌우 한계가 모두 이 반지름이다.
        ERUT 의 diameter 도 외경이다(if-0.10 탭5 77행). 화면 「검사 대상」에서 고치거나
        ERUT calibrate 가 오면 바뀐다.
        """
        diameter_m, _height_m = self.main_screen.orbit_view.target_dimensions()
        return max(float(diameter_m), 0.0) * 500.0

    def _holder_reach_mm(self) -> float:
        """툴 플랜지 → 홀더 중심 거리 [mm] (2026-12-08). 노그리퍼면 0.

        로봇이 dus6_init 에서 349 로 알린 값(펜던트 eoat5/8_offset 의 z)이 있으면 그것, 아직 없으면
        펜던트 기본값(245). 공칭값이다 — 홀더가 눌리는 만큼 실제 거리는 짧아지고 그 양은 알 수 없다.
        """
        if float(self._work_area_extra.get("eoat_type", 0) or 0) <= 0:
            return 0.0
        poses = getattr(self, "_probe_poses", None) or []
        index = calibration.EOAT_OFFSET + 2
        if len(poses) > index and poses[index] > 0:
            return poses[index] * calibration.MM_PER_COUNT
        return DEFAULT_HOLDER_REACH_MM

    def _scan_speed_max(self, diameter_mm: float | None = None, exact: bool = False) -> float:
        """100 % 일 때 홀더 중심이 검사면을 지나는 스캔 속도 [mm/s] (if-0.15, Q-58).

        로봇은 플랜지를 100 mm/s × 비율로 돌리고, 바깥면에서 홀더 중심은 R / (R + 홀더 거리) 배로
        느리다(`holder_scan_speed_max`). 평면(지름 0) · 노그리퍼는 100 그대로.
        diameter_mm — 요청에 실린 모재 지름(2026-12-15: 같은 요청에서 지름이 바뀌면 옛 지름으로 셈했다).
        exact — 알리는 값(0.1 mm/s 내림)이 아니라 계산 그대로 — 받은 mm/s 를 플랜지 비율로 바꿀 때.
        """
        radius = float(diameter_mm) / 2.0 if diameter_mm and float(diameter_mm) > 0 else self._outer_radius_mm()
        reach = self._holder_reach_mm()
        scale = self._surface_scale()          # 상단면은 홀더 중심이 바깥면보다 안쪽 원을 돈다
        if exact:
            if radius <= 0 or reach <= 0:
                return float(SCAN_SPEED_MAX) / scale
            return float(SCAN_SPEED_MAX) * radius / (radius + reach) / scale
        top = holder_scan_speed_max(radius, reach)
        return top if scale == 1.0 else math.floor(top / scale * 10.0) / 10.0

    def _scan_speed_max_changed(self) -> None:
        """100 % 스캔 속도가 바뀌었을 수 있다 — ERUT 자기소개(바뀌었을 때만)와 속도 바 mm/s 를 맞춘다."""
        session = getattr(self, "erut_session", None)
        if session is not None:
            session.refresh_info()
        main = getattr(self, "main_screen", None)
        if main is not None:
            main.set_base_speed(self._scan_speed_max())

    def _max_area_width(self) -> float:
        """로봇이 한 번에 훑을 수 있는 최대 구간 가로(호 길이) [mm]. 모르면 0.

        현 한계(MAX_PROBE_CHORD_MM, 700 mm)와 벽 바깥 반지름으로 정한다. 상단면은 그 각도만큼의 x 다.
        """
        return max_safe_arc_mm(self._outer_radius_mm()) / self._surface_scale()

    def _clamp_work_width(self, width_mm: float, radius_mm: float,
                          eoat_w_mm: float) -> float:
        """호 길이를 충돌 안전 한계로 자르고, 잘렸으면 알린다.

        호를 길게 잡을수록 좌우 프로브 사이 **현**이 길어지는데, 굽은 벽에서
        이 값이 한계를 넘으면 프로브가 벽에 닿는다. 로봇은 자기 안전 한계
        안에서만 움직이므로, 그보다 긴 값을 그대로 그리면 **로봇이 따라올 수
        없는 경로를 화면에만 그리게 된다**(마커가 경로 끝에 못 닿는다).
        """
        # 한계는 로봇 팔이 좌우로 갈 수 있는 현 길이다(700 mm) — EOAT 를
        # 골랐든 안 골랐든 같다. 예전에는 EOAT 가 없으면 자르지 않아, 호
        # 1000 mm 가 그대로 나가 로봇이 왼쪽 끝 자세를 못 풀고 멈췄다.
        scale = self._surface_scale()
        limit = max_safe_arc_mm(radius_mm, eoat_w_mm) / scale
        if limit <= 0 or width_mm <= limit:
            return width_mm

        chord = probe_chord_mm(width_mm * scale - eoat_w_mm, radius_mm)
        message = (f"작업 호 길이 {width_mm:.0f} mm 는 최대 작업 길이를 넘습니다 — "
                   f"로봇 좌우 이동 거리가 {chord:.0f} mm 로 한계"
                   f"({MAX_PROBE_CHORD_MM:.0f} mm)를 초과합니다. "
                   f"가능한 최대는 {limit:.0f} mm 이며, 그 값으로 진행합니다.")
        self.main_screen.show_activity(message)
        self._add_alarm("M2001", message)
        # 장애가 아니다 — 줄여서 그대로 진행하므로 알림(evt/message)으로 낸다.
        # ERUT 가 시킨 일이 있을 때만(ERUT 구간은 넘으면 앞에서 400 으로 거절한다).
        if self.erut_session.has_work():
            self.erut_session.notify(
                *MSG_ARC_LIMIT_CLAMPED,
                f"구간 폭 {width_mm:.0f} mm 가 최대 작업 폭을 넘어 "
                f"최대값 {limit:.0f} mm 로 줄여 진행합니다.")
        return limit

    #: 지금 작업의 ERUT 스캔 줄 목록(if-0.21 scan.lines) — 줄 높이 [mm, 첫 줄 기준]. 없으면 ().
    _line_heights: tuple[float, ...] = ()

    def _send_job_work_area(self, *values: float) -> None:
        """시퀀서가 구역을 시작했다 — 그 구역의 줄 목록(있으면)과 함께 작업 영역을 보낸다."""
        plan = self.sequencer.plan
        self._send_work_area(*values, line_heights=tuple(getattr(plan, "line_heights", None) or ()))

    def _send_work_area(
        self, width_mm: float, height_mm: float, scan_h_mm: float,
        overlap_mm: float, radius_mm: float = 0.0,
        eoat_w_mm: float = 0.0, eoat_h_mm: float = 0.0,
        eoat_type: float = 0.0,
        pitch_left: float | None = None, pitch_right: float | None = None,
        line_heights: tuple[float, ...] | None = None,
    ) -> None:
        """셀 치수와 호 정보를 로봇(레지스터 256~264)과 저장소에 반영한다.

        좌 · 우 끝 상승(`pitch_left` · `pitch_right`, if-0.12)을 주지 않으면(None) 지금
        값을 그대로 잇는다 — ERUT 에서 마지막으로 받은 값이 RCS 「검사 시작」까지 남는다
        (2026-11-12). 0 이상 두 값이면 그 값으로, 음수 · 합 0 이면 「자동」(고르게 나눔)으로.

        스캔 줄 목록(`line_heights`, if-0.21)은 그 구역에만 쓴다 — 주지 않으면 작업 중에는 지금 목록을
        잇고(도중에 다시 보내도 경로가 안 바뀌게), 작업 중이 아니면 비운다.

        `width_mm` 은 **호 길이**다(현이 아니다). 로봇이 반지름과 함께
        현을 계산해 호 세 점을 만든다. `radius_mm` 은 벽 바깥 반지름이고, 주지
        않으면(0) 검사 대상 바깥 지름의 절반을 쓴다(`_outer_radius_mm`).
        두께는 쓰지 않는다 — 로봇 261 에는 늘 0 이 간다(2026-10-19).

        반지름은 0.1mm 단위로 보낸다. 반지름이 834.6 처럼 소수라
        정수 mm 로는 호 모양이 눈에 띄게 틀어지기 때문이다. 260 · 261 두 칸에 나눠 써
        지름 100 m 도 담긴다(radius_registers). 반지름 0 은 평면이다.
        """
        if radius_mm <= 0:
            radius_mm = self._outer_radius_mm()
        # 다이얼로그는 너비/높이/스캐너/겹침만 묻는다. EOAT 값은 여기서
        # 기억해 뒀다가 그때 이어 붙인다(_apply_work_area_edit 참고).
        self._work_area_extra = {
            "eoat_w_mm": eoat_w_mm, "eoat_h_mm": eoat_h_mm,
            "eoat_type": eoat_type,
        }
        self._show_eoat_choice(eoat_type)
        width_mm = self._clamp_work_width(width_mm, radius_mm, eoat_w_mm)
        if line_heights is not None:
            self._line_heights = tuple(line_heights)
        elif not self._job_running():
            self._line_heights = ()
        side = self._set_side_pitch(pitch_left, pitch_right)
        self.main_screen.set_work_area(width_mm, height_mm, scan_h_mm, overlap_mm,
                                       eoat_w_mm, radius_mm)
        self.settings_service.save(
            "work_area",
            {"width_mm": width_mm, "height_mm": height_mm,
             "scan_h_mm": scan_h_mm, "overlap_mm": overlap_mm,
             "eoat_w_mm": eoat_w_mm, "eoat_h_mm": eoat_h_mm,
             "eoat_type": eoat_type,
             "pitch_left_mm": side[0] if side else None,
             "pitch_right_mm": side[1] if side else None},
        )
        self._push_work_area_to_robot(width_mm, height_mm, scan_h_mm, overlap_mm,
                                      radius_mm, eoat_w_mm, eoat_h_mm, eoat_type,
                                      *(side if side else (-1.0, -1.0)))
        # 지름 · 홀더가 바뀌면 100 % 스캔 속도(홀더 중심 기준)도 바뀐다 — ERUT 자기소개 · 화면 mm/s.
        self._scan_speed_max_changed()
        # 홀더 · 구역 세로가 바뀌면 시작 높이 계산(EOAT 중심거리 · 팔 범위)도 바뀐다.
        self._refresh_scan_setup()

    #: 지금 작업 계획의 좌 · 우 끝 상승 [mm] — ERUT 에서 받았거나 화면에서 넣은 값. None = 자동.
    _side_pitch: tuple[float, float] | None = None

    def _set_side_pitch(self, pitch_left, pitch_right) -> tuple[float, float] | None:
        """좌 · 우 끝 상승을 정한다 — None 이면 지금 값 그대로. 정한 값을 돌려준다."""
        if pitch_left is not None and pitch_right is not None:
            left, right = float(pitch_left), float(pitch_right)
            self._side_pitch = ((left, right) if left >= 0 and right >= 0 and left + right > 0
                                else None)
        self.main_screen.set_side_pitch(self._side_pitch)
        return self._side_pitch

    # 로봇 컨트롤러가 주는 태스크 상태(레지스터 500). 1 = 실행 중.
    _TASK_STATE_RUNNING = 1
    _TASK_STATE_STOPPED = 3
    #: 29999 pause 로 세운 태스크. 팔은 벽에 붙은 채 그 자리에 서 있고, play 가
    #: 오면 거기서 잇는다 — 실행 중과 똑같이 취급한다(차량·리프트·홈 금지).
    _TASK_STATE_PAUSED = 2
    # 작업 영역 중 다이얼로그가 안 묻는 값들(EOAT). 화면에서 고칠 때 이어 붙인다.
    # 반지름은 여기 두지 않는다 — 늘 검사 대상 바깥 지름에서 구한다.
    _work_area_extra: dict = {
        "eoat_w_mm": 0.0, "eoat_h_mm": 0.0, "eoat_type": 0.0,
    }

    def _apply_work_area_edit(self, width_mm: float, height_mm: float,
                              scan_h_mm: float, overlap_mm: float,
                              pitch_left: float | None = None,
                              pitch_right: float | None = None) -> None:
        """화면에서 고친 작업 영역을 저장하고 **로봇에도 보낸다**.

        예전에는 저장만 해서, 겹침을 바꿔도 로봇은 옛 값으로 계속 돌았다.
        게다가 네 항목만 저장해 반지름·EOAT 가 통째로 지워졌고, 다음에
        불러올 때 반지름 0(=평면)으로 로봇에 내려가 굽은 벽을 직선으로
        훑을 뻔했다. 다이얼로그가 안 묻는 값은 지금 값을 그대로 잇는다.
        """
        extra = dict(self._work_area_extra)
        self._send_work_area(width_mm, height_mm, scan_h_mm, overlap_mm, **extra,
                             pitch_left=pitch_left, pitch_right=pitch_right)

    def _work_area_block_reason(self) -> str:
        """지금 작업 영역을 로봇에 못 보내는 이유. 보낼 수 있으면 빈 문자열.

        도는 중에 작업 계획을 바꾸면 안 된다 — 진행 중인 검사가 중간에
        다른 격자로 바뀐다. Modbus 가 끊겨 있으면 애초에 쓸 통로가 없다.
        어느 쪽이든 보류해 뒀다가 조건이 풀리면 자동으로 다시 보낸다.
        """
        if not getattr(self, "_robot_link_up", False):
            return "로봇 Modbus 연결이 없습니다"
        if self._robot_task_running():
            return "로봇 태스크가 실행 중입니다"
        return ""

    def _push_work_area_to_robot(
        self, width_mm: float, height_mm: float, scan_h_mm: float,
        overlap_mm: float, radius_mm: float,
        eoat_w_mm: float, eoat_h_mm: float, eoat_type: float = 0.0,
        pitch_left: float = -1.0, pitch_right: float = -1.0,
    ) -> None:
        """작업 영역을 로봇 레지스터(256~264)에 쓰고 param_src(266)를 세운다.

        값은 **아홉 개**여야 한다 — 하나라도 모자라면 노드가 통째로
        거부한다(레지스터 264 = EOAT 종류). 벽 바깥 반지름은 260 · 261 두 칸에 나눠 쓴다
        (`radius_registers`, 2026-12-04 — 지름 100 m 까지). 반지름 0 은 평면이다 — 로봇
        태스크가 아주 큰 반지름(1 km)의 호로 훑는다.

        보낼 수 없는 상황이면(태스크 실행 중·연결 없음) 조용히 넘어가지 않고
        사유를 알린다. 안 그러면 화면 값과 로봇 값이 말없이 어긋난다.
        """
        # 소수가 나오는 자리(스캐너 높이·반지름·EOAT)는 0.1mm 단위로
        # 보낸다 — 커버 167.5, 반지름 834.6 처럼 정수 mm 로 반올림하면
        # 호 모양과 줄 간격이 눈에 띄게 틀어진다. 로봇 쪽 dus_init 이 같은
        # 자리에 0.1 을 곱해 되돌린다.
        # 상단면의 가로는 벽 두께 한가운데 원에서 잰 값이다 — 로봇 호는 바깥면이라 같은 각도로 바꾼다.
        values = [width_mm if self._surface_scale() == 1.0 else round(width_mm * self._surface_scale()),
                  height_mm, round(scan_h_mm * 10), overlap_mm,
                  *radius_registers(radius_mm),
                  round(eoat_w_mm * 10), round(eoat_h_mm * 10), eoat_type]
        # ERUT 좌·우 끝 이동높이 [0.1 mm] → 356 · 357 (if-0.12). 없으면 0 · 0 이고 로봇은
        # 예전처럼 상승 제한(263)으로 구역 세로를 고르게 나눈다. 구역 높이보다 큰
        # 상승은 어차피 위 끝에서 잘리므로 높이로 줄여 16bit 칸에 담는다.
        # 줄 높이는 그 값으로 정해진다 — 로봇 태스크와 같은 규칙으로 미리 구해 화면 ·
        # ERUT 위치 계산에 쓴다(job_sequencer.scan_row_heights).
        # ERUT 줄 목록(if-0.21)이 있으면 그 높이가 먼저다 → 366 · 367~381. 0.1 mm 로 보낸다.
        self._pending_scan_lines = [] if self._top_face() else [round(h * 10) for h in self._line_heights]
        if self._top_face():
            self._pending_scan_pitch = [0, 0]
            self._robot_row_heights = [0.0]             # 상단면은 한 줄이다(태스크 dus8_top_set)
        elif self._line_heights:
            self._pending_scan_pitch = [0, 0]
            self._robot_row_heights = list(self._line_heights)
        elif pitch_left >= 0 and pitch_right >= 0:
            top = max(float(height_mm), 0.0)
            self._pending_scan_pitch = [round(min(pitch_left, top) * 10),
                                        round(min(pitch_right, top) * 10)]
            self._robot_row_heights = scan_row_heights(
                round(top), self._pending_scan_pitch[0] / 10, self._pending_scan_pitch[1] / 10)
        else:
            self._pending_scan_pitch = [0, 0]
            self._robot_row_heights = None
        self.main_screen.rect_view.set_row_heights(
            self._robot_row_heights, "상단면 한 줄" if self._top_face()
            else "ERUT 줄 목록" if self._line_heights else "ERUT 좌·우 이동높이")
        self._pending_work_area = values
        # 로봇이 다음 play 에서 읽을 값. 스캔 시작 전에 0 이 없는지 본다.
        self._robot_work_area = values

        reason = self._work_area_block_reason()
        if reason:
            if not (self.erut_session.has_work() or self._job_running()):
                # 하는 일이 없을 때(RCS 를 막 켰을 때 등)는 정상이다 — 빨간 알람으로 올리지 않는다(2026-12-22).
                # 예전에는 켤 때마다 「보내지 못했습니다」가 빨갛게 떠서, 연결돼 보낸 뒤에도 남아 있었다.
                self.main_screen.show_activity(
                    f"작업 영역은 로봇이 준비되면 자동으로 보냅니다 — {reason}.")
                return
            message = (f"작업 영역을 로봇에 보내지 못했습니다 — {reason}"
                       f"{self._task_state_note()}. "
                       f"조건이 풀리면 자동으로 다시 보냅니다.")
            self.main_screen.show_activity(message)
            self._add_alarm("M2002", message)
            # 장애가 아니다 — 조건이 풀리면 스스로 다시 보내므로 알림으로 낸다.
            # ERUT 에는 내부 통신 사정(연결·태스크 상태)을 싣지 않는다. ERUT 가
            # 시킨 일이 있을 때만 알린다 — 프로그램을 켤 때마다 저장된 작업 영역을
            # 다시 보내다 막혀 나가던 것은 ERUT 와 상관없는 소음이었다(ERUT Q-09).
            if self.erut_session.has_work():
                self.erut_session.notify(
                    *MSG_AREA_APPLY_PENDING,
                    "구간 설정을 아직 반영하지 못했습니다. 준비되면 자동으로 다시 반영합니다.")
            return

        self._send_work_area_now(values)

    def _send_work_area_now(self, values: list) -> None:
        self._send_scan_pitch()
        self._send_scan_lines()
        if self.ros_status.send_pose("work_area", values):
            self._pending_work_area = None
            self.main_screen.clear_error("M2002")       # 못 보냈다던 빨간 줄은 보냈으면 지운다
            self.main_screen.show_activity("작업 영역을 로봇에 보냈습니다 — 로봇 태스크가 시작될 때 적용됩니다.")

    def _on_robot_write_fault(self, text: str) -> None:
        """제어 노드가 알린 진짜 쓰기 실패 — 연결된 채 거절됐거나, 태스크가 도는데도 보낸 값이 안 보인다."""
        self.main_screen.show_activity(f"로봇에 값을 쓰지 못했습니다 — {text}")
        self._add_alarm("E9210", f"로봇에 값을 쓰지 못했습니다 — {text}")

    def _send_scan_pitch(self) -> None:
        """좌·우 끝 이동높이(356 · 357)를 작업 영역보다 먼저 보낸다.

        0 · 0(ERUT 값 없음)인데 제어 노드가 그 칸을 모르면(옛 노드) 보낼 것이 없다 —
        옛 노드로도 RCS '검사 시작'은 그대로 돈다.
        """
        values = getattr(self, "_pending_scan_pitch", None) or [0, 0]
        if not any(values) and not self.ros_status.writable("scan_pitch"):
            return
        self.ros_status.send_pose("scan_pitch", values)

    def _send_scan_lines(self) -> None:
        """스캔 줄 목록(366 · 367~381)을 작업 영역보다 먼저 보낸다. 없으면 빈 목록을 보내 지난 구역 것을 지운다."""
        values = getattr(self, "_pending_scan_lines", None) or []
        if not values and not self.ros_status.writable("scan_lines"):
            return                              # 줄 목록 칸을 모르는 옛 제어 노드 — 지울 것도 없다
        self.ros_status.send_pose("scan_lines", values)

    #: 스캔 줄 목록(366 · 367~381)을 읽는 로봇 태스크 판(2026-12-29).
    SCAN_LINES_TASKS = frozenset({"dusan_v7", "dusan_v8"})

    def _scan_lines_blocker(self) -> str:
        """ERUT 스캔 줄 목록(scan.lines)을 지금 못 쓰면 그 까닭(→ 501 E6501 detail). 쓰면 ""."""
        version = getattr(self, "_task_version", "") or DEFAULT_TASK_VERSION
        if version not in self.SCAN_LINES_TASKS:
            return (f"로봇 태스크 {version} 는 스캔 줄 목록(scan.lines)을 쓰지 못합니다 — "
                    f"{', '.join(sorted(self.SCAN_LINES_TASKS))} 로 바꿔야 합니다")
        if self.ros_status.lacks_write("scan_lines"):
            return ("로봇 제어 노드가 스캔 줄 목록 칸(레지스터 366 ~ 381)을 모릅니다 — "
                    "RCS PC 에서 colcon build 를 다시 해야 합니다")
        return ""

    #: 로봇이 줄 목록과 다른 경로를 알리는 값이 이만큼 이어지면 세운다 — 방금 튼 태스크가 지난 구역 값을
    #: 지우기 전 한두 번은 봐준다(로봇 상태는 0.1 초마다 온다).
    SCAN_LINES_MISMATCH_LIMIT = 5

    def _check_scan_lines_taken(self, values: list) -> None:
        """줄 목록 구역에서 로봇이 그 목록을 받았는지 3점 측정 중에(벽을 훑기 전에) 확인한다.

        로봇에 올라간 태스크가 옛 판이면 366 을 모르고 구역을 고르게 나눠 훑는다 — ERUT 계획과 다른 경로가
        말없이 검사된다. 태스크가 시작하며 내는 줄 수(292)와 가장 큰 상승(296, 0.1 mm)을 목록과 견준다.
        고르게 나눈 줄이 둘 다 맞으면 목록도 고른 간격이라 같은 경로다.
        """
        plan = self.sequencer.plan
        heights = list(getattr(plan, "line_heights", None) or []) if self._job_running() else []
        if (not heights or self.mark_runner.running or len(values) <= 6
                or int(values[0]) not in self._CONTACT_ARM_STATES
                or getattr(self, "_robot_task_state", 0) != self._TASK_STATE_RUNNING):
            self._scan_lines_mismatch = 0
            return
        rise = max(b - a for a, b in zip(heights, heights[1:]))
        if int(values[2]) == len(heights) and abs(int(values[6]) - rise * 10) <= 1:
            self._scan_lines_mismatch = 0
            return
        self._scan_lines_mismatch = getattr(self, "_scan_lines_mismatch", 0) + 1
        if self._scan_lines_mismatch != self.SCAN_LINES_MISMATCH_LIMIT:
            return
        text = (f"로봇이 ERUT 스캔 줄 목록을 받지 않아 멈췄습니다 — 보낸 줄 {len(heights)}개, 로봇이 훑으려는 줄 "
                f"{int(values[2])}개. 로봇의 태스크({getattr(self, '_task_version', '') or DEFAULT_TASK_VERSION})가 최신인지 확인하세요")
        self.main_screen.show_activity(text)
        self._add_alarm("E9211", text)
        self.erut_session.raise_error({"code": "E9211", "name": "SCAN_LINES_NOT_APPLIED", "level": "stop",
                                       "recovery": "reset_required", "detail": text})

    #: 좌·우 끝 이동높이(356 · 357)를 읽는 로봇 태스크 판. v6 은 목록에서 뺐고(2026-12-30) 옛 높이 계산과 함께 남아 있다.
    SIDE_PITCH_TASKS = frozenset({"dusan_v6", "dusan_v7", "dusan_v8"})

    def _side_pitch_blocker(self) -> str:
        """ERUT 좌·우 이동높이를 지금 못 쓰면 그 까닭(→ 400 E6001 detail). 쓰면 ""."""
        version = getattr(self, "_task_version", "") or DEFAULT_TASK_VERSION
        if version not in self.SIDE_PITCH_TASKS:
            return (f"로봇 태스크 {version} 는 좌·우 끝 이동높이(pitch_left · pitch_right)를 "
                    f"쓰지 못합니다 — {', '.join(sorted(self.SIDE_PITCH_TASKS))} 로 바꿔야 합니다")
        if self.ros_status.lacks_write("scan_pitch"):
            return ("로봇 제어 노드가 좌·우 끝 이동높이 칸(레지스터 356 · 357)을 모릅니다 — "
                    "RCS PC 에서 colcon build 를 다시 해야 합니다")
        return ""

    def _task_state_note(self) -> str:
        """막힌 이유를 따질 수 있게 로봇이 보고한 태스크 상태를 덧붙인다.

        화면에서는 "실행 중이 아닌데 왜 안 나가냐"로 보이는데 로봇이 1 을
        주고 있는 경우가 있어, 값을 그대로 보여 줘야 어디가 어긋났는지
        가려낼 수 있다.
        """
        state = getattr(self, "_robot_task_state", None)
        if state is None:
            return " (로봇 태스크 상태 수신 전)"
        return f" (로봇 보고 태스크 상태 = {state}: {TASK_STATE_NAMES.get(state, '알 수 없음')})"

    def _retry_pending_work_area(self) -> None:
        """보류해 둔 작업 영역이 있으면 조건이 풀렸을 때 다시 보낸다."""
        values = getattr(self, "_pending_work_area", None)
        if values is None or self._work_area_block_reason():
            return
        self._send_work_area_now(values)

    #: 작업 중 로봇 · 차량 연결이 이만큼 끊긴 채면 작업을 장애로 끝낸다 [ms]. 다시 붙기(2 초마다)를 기다려 준다.
    LINK_LOST_FAULT_MS = 15_000

    def _watch_job_link(self, which: str, up: bool) -> None:
        """작업 중 연결이 끊기면 시간을 잰다 — 못 붙으면 ERUT 에도 알린다(2026-12-22, 예전에는 running 으로 남았다)."""
        timers = self.__dict__.setdefault("_link_lost_timers", {})
        timer = timers.get(which)
        if timer is None:
            timer = timers[which] = QTimer(self)
            timer.setSingleShot(True)
            timer.timeout.connect(lambda: self._link_lost_too_long(which))
        if up:
            timer.stop()
        elif self._job_running() or self.erut_session.has_work():
            timer.start(self.LINK_LOST_FAULT_MS)

    def _link_lost_too_long(self, which: str) -> None:
        if not (self._job_running() or self.erut_session.has_work()):
            return
        code, name, what = (("E9205", "ROBOT_LINK_LOST", "로봇") if which == "robot"
                            else ("E9311", "VEHICLE_LINK_LOST", "차량"))
        text = f"{what} 연결이 {self.LINK_LOST_FAULT_MS // 1000}초 넘게 끊겨 작업을 멈췄습니다"
        self.main_screen.show_activity(text)
        self._add_alarm(code, text)
        self.erut_session.raise_error({"code": code, "name": name, "level": "stop",
                                       "recovery": "reset_required", "detail": text})
        if self._job_running():
            self._stop_job_locally()               # RCS 가 시작한 작업

    def _on_vehicle_online_for_job(self, online: bool) -> None:
        self._watch_job_link("vehicle", bool(online) or self.amr.active != "vehicle")

    def _on_robot_link_changed(self, connected: bool) -> None:
        self._robot_link_up = bool(connected)
        self._watch_job_link("robot", self._robot_link_up)
        if connected and getattr(self, "_robot_stop_wanted", False):
            # 끊긴 동안 보낸 정지는 닿지 않았다 — 붙자마자 다시 세운다(상태가 「실행 중」 그대로면 알림이 안 온다).
            self._robot_stop_sent_at = 0.0
            _call_later(self, 500, self._enforce_robot_stop)
        self._retry_pending_work_area()
        if connected:
            # 노드가 다시 뜨면 파라미터가 기본값(센서판)으로 돌아가 있다.
            self._push_task_paths()

    def _task_paths(self) -> tuple[str, str]:
        """지금 고른 버전·판의 (스캔, 마킹) 태스크 경로 — 검사 대상이 원통 상단면이면 상단면 태스크다."""
        version = getattr(self, "_task_version", DEFAULT_TASK_VERSION)
        return robot_task_paths(version, bool(getattr(self, "_nosensor", False)),
                                top=self._top_face() and version in self.TOP_FACE_TASKS)

    def _save_robot_task(self) -> None:
        """태스크 판·버전을 함께 저장한다.

        파일 저장소는 범위(robot_task)를 통째로 바꿔 쓰므로, 하나만 저장하면
        다른 하나가 지워진다. 늘 둘 다 넣는다.
        """
        self.settings_service.save("robot_task", {
            "nosensor": bool(getattr(self, "_nosensor", False)),
            "task_version": getattr(self, "_task_version", DEFAULT_TASK_VERSION),
        })

    def _push_task_paths(self) -> bool:
        """고른 판의 태스크 경로(스캔 · 마킹 · 받침대 거치 · 되돌리기)를 로봇 노드 파라미터로 넘긴다."""
        scan, mark = self._task_paths()
        park, unpark = park_task_paths(getattr(self, "_task_version", DEFAULT_TASK_VERSION))
        return self.ros_status.set_task_paths(scan, mark, park, unpark)

    def _set_nosensor(self, on: bool) -> None:
        """Cobot 설정의 '논센서 태스크' 체크가 바뀌었다.

        저장하고, 노드에 경로를 넘기고, 작업 중이 아니면 **바로 그 판의
        스캔 태스크를 불러온다** — 펜던트에 무엇이 올라가 있든 체크한 판이
        돌게 하려고. 작업 중이면 지금 구간을 흔들지 않고 다음 작업부터 쓴다.
        """
        self._nosensor = bool(on)
        self._apply_task_choice("논센서판" if self._nosensor else "센서판", "태스크 판")

    def _set_task_version(self, version: str) -> None:
        """Cobot 설정의 '태스크 선택'이 바뀌었다 (dusan_v7 / dusan_v8).

        태스크 판 체크와 같다 — 저장하고, 노드에 경로를 넘기고, 작업 중이
        아니면 바로 그 버전의 스캔 태스크를 불러온다.
        """
        self._task_version = str(version)
        self._apply_task_choice(self._task_version, "태스크")
        self._refresh_scan_setup()

    def _take_task_version(self, saved: str) -> None:
        """저장된 태스크 버전을 화면 목록에 맞춘다. 목록에서 뺀 옛 판(v4 ~ v6)이면 기본값으로 바꾸고 알린다."""
        cobot = self.screens["cobot"]
        cobot.set_task_version(saved)
        self._task_version = cobot.task_version()
        if self._task_version != saved:
            self.main_screen.show_activity(f"저장된 로봇 태스크 {saved} 는 이제 쓰지 않습니다 — {self._task_version} 로 씁니다. "
                                           "로봇에 그 태스크가 올라가 있는지 확인하세요.")

    def _apply_task_choice(self, label: str, what: str) -> None:
        self._save_robot_task()
        self.erut_session.refresh_info()        # 태스크 판에 따라 scan_lines 기능을 넣고 뺀다
        pushed = self._push_task_paths()
        busy = (self.sequencer.state not in (
            SequencerState.IDLE, SequencerState.DONE, SequencerState.STOPPED)
            or self.mark_runner.running)
        if not pushed:
            self.main_screen.show_activity(
                f"{what}을(를) {label}(으)로 저장했습니다 — 로봇 노드가 연결되면 적용됩니다.")
            return
        if busy:
            self.main_screen.show_activity(
                f"{what}을(를) {label}(으)로 바꿨습니다 — 다음 작업부터 적용됩니다.")
            return
        if (self._robot_task_running() or getattr(self, "_rest_sent", False)
                or getattr(self, "_unpark_sent", False)):
            # 받침대 태스크(거치 · 되돌리기)나 다른 태스크가 도는 중에 불러오면 그 태스크를 멈추고
            # 덮는다(2026-12-04). 경로는 넘겼으니 스캔을 틀 때 노드가 이 판으로 불러온다.
            self.main_screen.show_activity(
                f"{what}을(를) {label}(으)로 바꿨습니다 — 로봇 태스크가 도는 중이라 지금 불러오지 않고, "
                "스캔을 시작할 때 이 판으로 불러옵니다.")
            return
        scan, _mark = self._task_paths()
        self.main_screen.show_activity(f"스캔 태스크를 불러옵니다: {scan}")
        self._load_scan_task()

    def _load_scan_task(self) -> None:
        """고른 판의 스캔 태스크를 로봇에 불러온다(정지 -> task -p)."""
        self.ros_status.call_command("remote_control_on")
        self.ros_status.call_command("stop")
        self.ros_status.call_command("load_scan_task")
        self._scan_task_loaded = True

    #: 로봇 태스크가 끝나기를 기다리는 한도 [ms]. 넘으면 그냥 진행한다
    #: (루프판처럼 태스크가 스스로 안 끝나는 구성에서 멈춰 있지 않게).
    ROBOT_TASK_WAIT_MS = 30_000

    def _robot_task_running(self) -> bool:
        """태스크가 살아 있는가 — 실행 중이거나 **일시정지**(그 자리에 서 있음)."""
        return getattr(self, "_robot_task_state", 0) in (
            self._TASK_STATE_RUNNING, self._TASK_STATE_PAUSED)

    def _home_interlock_active(self) -> bool:
        """홈 위치까지 확인해야 하는 상황인가.

        홈 플래그(276)를 **한 번이라도 1 로 받아 본 뒤에만** 건다. 로봇에
        올라가 있는 태스크가 이 값을 쓰는지 RCS 는 미리 알 수 없다 —
        v4·v5 는 쓰지만, 예전에 올려 둔 판은 안 쓴다. 안 쓰는 판이면
        레지스터가 계속 0 이라 그대로 걸면 차량이 영영 못 움직인다.
        1 을 한 번 본 뒤부터는 그 값을 믿는다(그때부터는 0 = 홈 밖).
        """
        return bool(getattr(self, "_home_flag_seen", False))

    # ---- 팔 받침대 (레지스터 360, 2026-11-26) ---------------------------------------------
    #: 로봇 받침대 태스크(dus6_park / dus6_unpark)가 360 에 쓰는 값.
    ARM_PARKING, ARM_PARKED, ARM_UNPARKING, ARM_READY, ARM_UNTAUGHT = 1, 2, 3, 4, 9
    #: 홈 명령이 되돌리기 태스크로 갔다는 노드 응답 표시(robot_control_node.UNPARK_MARK).
    UNPARK_MARK = "받침대 되돌리기"
    #: 받침대에서 홈으로 되돌리는 데 100 % 속도에서 걸리는 가장 긴 시간 [ms] — 직선 구간이 느리다
    #: (받침대에 닿는 구간 20 mm/s). 홈 거두기 한도 · 미뤄 둔 이동 대기에 더한다.
    UNPARK_WITHIN_MS_AT_FULL_SPEED = 90_000

    def _arm_on_park_path(self) -> bool:
        """팔이 받침대 길(올리는 중 · 받침대 위 · 되돌리는 중)에 있는가 — 홈 플래그가 서 있으면 아니다."""
        return (getattr(self, "_arm_park", 0) in (self.ARM_PARKING, self.ARM_PARKED, self.ARM_UNPARKING)
                and not getattr(self, "_robot_at_home", False))

    def _arm_on_rest(self) -> bool:
        """팔이 받침대 위에 내려져 쉬고 있는가(360 = 2, 태스크 멈춤) — 차량이 주행해도 되는 자세."""
        return (getattr(self, "_arm_park", 0) == self.ARM_PARKED
                and not getattr(self, "_robot_at_home", False)
                and not self._robot_task_running())

    def _arm_block_reason(self, kind: str = "lift") -> str:
        """팔 자세 때문에 지금 움직이면 안 되는 이유(태스크 실행 여부는 빼고). 괜찮으면 빈 문자열.

        kind "drive"(차량 주행 · 아웃트리거 해제 · QR 정렬)는 홈이거나 **받침대 위**면 된다.
        "lift"(리프트) · "robot"(로봇 작업)은 홈에서만 — 받침대 위에서 리프트가 움직이면 팔이
        받침대에 걸리고, 스캔 태스크는 홈에서 나가는 길(대기 위치)로 받침대를 끌고 간다.
        """
        if kind == "rest":
            # 주행 직전 — 받침대 위여야 한다(무조건, 2026-11-26). 거치는 리프트 0 mm 에서만 된다.
            if self._arm_on_rest():
                return ""
            if getattr(self, "_rest_sent", False):
                # 거치를 보냈다 — 받침대 위(360 = 2, 태스크 멈춤)로 확인될 때까지 출발하지 않는다(2026-11-27).
                return "로봇 팔을 받침대에 올리는 중입니다"
            if self._rest_required():
                if not self._lift_at_zero():
                    return "리프트가 0 mm 가 아니라 팔을 받침대에 올릴 수 없습니다"
                return "로봇 팔을 받침대에 올리기 전입니다"
            kind = "drive"
        if kind == "drive" and self._arm_on_rest():
            return ""
        if self._arm_on_park_path():
            if getattr(self, "_arm_park", 0) == self.ARM_PARKED:
                return "로봇 팔이 받침대 위에 있습니다"
            return "로봇 팔이 받침대로 오가는 중입니다"
        if self._home_interlock_active() and not self._robot_at_home:
            return "로봇이 홈 위치에 있지 않습니다"
        return ""

    def _robot_motion_block_reason(self, kind: str = "lift") -> str:
        """지금 차량·리프트를 움직이면 안 되는 이유. 움직여도 되면 빈 문자열.

        kind 는 _arm_block_reason 참고 — 차량 주행("drive")만 받침대 위에서 허가한다.
        """
        if self._robot_task_running():
            return "로봇 태스크가 실행 중입니다"
        return self._arm_block_reason(kind)

    #: 거치는 리프트 0 mm 에서만 된다(2026-11-26) — 리프트 도착 허용 오차(5 mm) 안이면 0 으로 본다.
    REST_LIFT_TOLERANCE_MM = 5.0

    def _rest_required(self) -> bool:
        """차량이 달리기 전에 팔을 받침대에 올려야 하는가 — 로봇이 있는 장비면 언제나(2026-11-26).

        홈 플래그를 한 번이라도 받은(인터락이 걸린) 장비다. 로봇이 없는 구성만 예전처럼 그냥 달린다.
        로봇 연결이 끊겨 있어도 올려야 한다 — 못 올리면 달리지 않는다.
        """
        return self._home_interlock_active()

    def _lift_at_zero(self) -> bool:
        # 0 아래로 처진 것도 0 이 아니다(2026-12-23) — 받침대는 차량에 붙어 있어, 처진 만큼 팔이 받침대를 누른다.
        return abs(self.lift.position) <= self.REST_LIFT_TOLERANCE_MM

    #: 파킹 명령에 노드가 이 안에 답해야 한다 [ms]. 노드는 remoteControl -on · stop · task -p · play 를 다
    #: 보낸 **뒤에** 답하고, 명령을 한 줄로 처리해 앞선 명령(구역 시작의 스캔 태스크 불러오기 등)이 끝나야
    #: 시작한다 — 컨트롤러의 task -p 가 느리면 20 초를 넘긴다(2026-12-02 현장: 20 초 감시가 늦게 시작한
    #: 정상 파킹을 끊었다). 넘으면 E9206 으로 알리고 표시를 푼다.
    REST_REPLY_TIMEOUT_MS = 60_000
    #: 노드가 받침대 태스크를 틀었다고 답한 뒤 이 안에 태스크가 돌거나 받침대 위(2)가 돼야 한다 [ms].
    REST_START_TIMEOUT_MS = 15_000
    #: 받침대 태스크가 멈춘 뒤 360 = 2 가 들어오기를 기다리는 시간 [ms].
    REST_END_GRACE_MS = 1500

    def _send_rest(self) -> None:
        """팔을 홈에서 받침대 위로 — 노드가 받침대 태스크(<버전>_park)를 튼다.

        보낸 뒤 실제로 받침대 태스크가 돌고(태스크 실행 중) 360 = 2 로 끝나는지 지켜본다(2026-12-02). 예전에는
        「보냈다」 표시(_rest_sent)가 360 = 2 가 되거나 노드가 거절할 때만 풀려, 노드 응답이 없거나 태스크가
        펜던트 팝업 · 정지로 중간에 멈추면 표시가 남았다 — 그 뒤 구역마다 「팔을 받침대에 올린 뒤 주행합니다」만
        뜨고 파킹 명령은 다시 나가지 않았다(자동 진행 몇 구역 뒤 현장).

        아웃트리거가 고정됐을 때만 보낸다(2026-12-14) — 로봇은 그때만 PLC 가 세이프가드를 재설정해 움직인다.
        자동(2)이면 RCS 가 먼저 고정하고, 코봇 수동(0)이면 알리고 거절한다. 그다음 로봇이 정상 모드가 된 뒤 보낸다.
        """
        if self._robot_task_vehicle_gate("파킹", self._send_rest, self._refuse_rest):
            return
        if self._when_robot_normal("파킹", self._send_rest, self._refuse_rest):
            return
        self._rest_sent = True
        self._rest_task_seen = False
        self._rest_end_check = False
        self._rest_replied = False
        self._rest_sent_at = time.monotonic()
        self._scan_task_loaded = False             # 노드가 받침대 태스크(<버전>_park)로 바꿔 끼운다
        if self._motion_wait_timer.isActive():
            # 차량 고정 · 로봇 정상을 기다렸다 늦게 나갔으면, 걸려 있는 대기는 30 초뿐이다 — 파킹이 도는 중에 끝나
            # E2002 로 이동을 멈췄다(2026-12-30). 나간 때부터 받침대 동작만큼 다시 기다린다.
            self._motion_wait_timer.start(self._robot_wait_ms())
        self.main_screen.show_activity("로봇 팔을 받침대에 올립니다(파킹).")
        self._rest_watch_id = getattr(self, "_rest_watch_id", 0) + 1
        watch_id = self._rest_watch_id
        _call_later(self, self.REST_REPLY_TIMEOUT_MS, lambda: self._check_rest_replied(watch_id))
        self.ros_status.call_command("rest")

    def _refuse_rest(self, why: str) -> None:
        """파킹을 보내지 않는다 — 팝업 · 알림(2026-12-14)."""
        self._popup_refusal("로봇 거치 거절", why)
        self.cobot_manual_screen.activity_label.setText(why)
        self._wrapup_robot_failed("park", f"로봇 파킹 거절 — {why}")

    def _forget_rest(self) -> None:
        """파킹을 기다리는 표시를 푼다 — 정지 · 실패 · 끝났을 때. 걸어 둔 감시도 버린다."""
        self._rest_sent = False
        self._auto_rest_sent = False
        self._rest_task_seen = False
        self._rest_end_check = False
        self._rest_replied = False
        self._rest_watch_id = getattr(self, "_rest_watch_id", 0) + 1

    def _rest_progressed(self) -> bool:
        return getattr(self, "_rest_task_seen", False) or getattr(self, "_arm_park", 0) == self.ARM_PARKED

    def _check_rest_replied(self, watch_id: int) -> None:
        """파킹을 보냈는데 노드가 끝내 답하지 않았다(받침대 태스크도 안 돌았다)."""
        if watch_id != getattr(self, "_rest_watch_id", 0) or not getattr(self, "_rest_sent", False):
            return
        if getattr(self, "_rest_replied", False) or self._rest_progressed():
            return
        self._rest_failed(f"파킹 명령에 로봇이 {self.REST_REPLY_TIMEOUT_MS // 1000}초 안에 답하지 않았습니다 — 로봇 연결을 확인하세요")

    def _check_rest_started(self, watch_id: int) -> None:
        """노드가 받침대 태스크를 틀었다고 답했는데 태스크가 끝내 돌지 않았다."""
        if watch_id != getattr(self, "_rest_watch_id", 0) or not getattr(self, "_rest_sent", False):
            return
        if self._rest_progressed():
            return
        self._rest_failed(f"파킹을 보냈지만 {self.REST_START_TIMEOUT_MS // 1000}초 안에 로봇이 움직이지 않았습니다 — 펜던트(알림창 · 원격 모드)를 확인하세요")

    def _watch_rest_task(self) -> None:
        """파킹 중 태스크 상태 — 받침대 태스크가 돈 것을 보고, 멈췄는데 받침대 위(2)가 아니면 실패로 푼다."""
        if not getattr(self, "_rest_sent", False):
            return
        if self._robot_task_running():
            self._rest_task_seen = True
            return
        if (getattr(self, "_rest_task_seen", False) and getattr(self, "_arm_park", 0) != self.ARM_PARKED
                and not getattr(self, "_rest_end_check", False)):
            self._rest_end_check = True
            watch_id = getattr(self, "_rest_watch_id", 0)
            _call_later(self, self.REST_END_GRACE_MS, lambda: self._check_rest_finished(watch_id))

    def _check_rest_finished(self, watch_id: int) -> None:
        self._rest_end_check = False
        if watch_id != getattr(self, "_rest_watch_id", 0) or not getattr(self, "_rest_sent", False):
            return
        if self._robot_task_running() or getattr(self, "_arm_park", 0) == self.ARM_PARKED:
            return
        self._rest_failed("파킹 동작이 멈췄지만 팔이 받침대 위에 놓이지 않았습니다 — 펜던트 알림창을 확인하세요."
                          + self._park_resume_hint())

    #: 노드가 팔이 받침대 길에서 벗어나 거절했다는 응답 표시(robot_control_node.OFF_PATH_MARK).
    OFF_PATH_MARK = "파킹 경로에서 벗어나"
    #: 일시정지된 받침대 태스크를 정지시키고 멈춘 것을 확인하는 한도 [ms] / 보는 주기.
    PARK_STOP_WAIT_MS = 5000
    PARK_STOP_POLL_MS = 200

    def _stop_paused_park_then(self, label: str, retry) -> bool:
        """파킹 · 되돌리기가 **일시정지**로 서 있으면 정지시킨 뒤 retry() 한다(2026-12-22). 처리했으면 True.

        일시정지한 태스크는 살아 있어 홈 · 파킹이 「동작 중」으로 거절됐다. 정지하면 팔은 받침대 길 위에 서 있고,
        받침대 태스크가 그 자리에서 이어 간다. RCS · ERUT 작업과 작업 끝 정리의 일시정지는 「재개」로만 잇는다.
        """
        if (getattr(self, "_robot_task_state", 0) != self._TASK_STATE_PAUSED or self._job_running()
                or self._wrapup_active() or self._calibration_in_progress()):
            return False
        if not (self._arm_on_park_path() or getattr(self, "_rest_sent", False)
                or getattr(self, "_unpark_sent", False)):
            return False
        self._stop_inspection()
        self.main_screen.show_activity(f"일시정지된 로봇을 정지하고 {label}을(를) 이어 합니다.")
        seq = self._park_retry_seq = getattr(self, "_park_retry_seq", 0) + 1
        deadline = time.monotonic() + self.PARK_STOP_WAIT_MS / 1000.0

        def check() -> None:
            if seq != getattr(self, "_park_retry_seq", 0):
                return                                    # 그 사이 정지를 눌렀거나 다시 눌렀다
            if not self._robot_task_running():
                retry()
            elif time.monotonic() >= deadline:
                self._popup_refusal(f"{label} 거절", "일시정지된 로봇 태스크가 정지되지 않았습니다 — 펜던트에서 "
                                    "태스크를 정지한 뒤 다시 누르세요")
            else:
                _call_later(self, self.PARK_STOP_POLL_MS, check)
        _call_later(self, self.PARK_STOP_POLL_MS, check)
        return True

    def _park_resume_hint(self) -> str:
        """받침대 길에서 멈췄을 때 덧붙이는 안내. 길이 아니면 빈 문자열."""
        if not self._arm_on_park_path() or getattr(self, "_arm_park", 0) == self.ARM_PARKED:
            return ""
        return " 「로봇 홈」이나 「로봇 파킹」을 누르면 멈춘 자리에서 이어 갑니다."

    def _park_after_home(self) -> None:
        """홈 밖(스캔 자세 등)에서 「로봇 파킹」 — 홈으로 먼저 보내고, 홈에 선 것을 본 뒤 파킹한다(2026-12-22 사용자).

        「로봇 홈」 → 「로봇 파킹」을 차례로 누른 것과 같다. 정지 · 홈 거절 · 홈 실패 · 다른 명령이면 파킹하지 않는다.
        """
        self._drop_park_retry()
        seq = self._park_retry_seq
        self.main_screen.show_activity("로봇이 홈 밖에 있습니다 — 홈으로 먼저 보낸 뒤 받침대에 올립니다(파킹).")

        def check() -> None:
            if seq != self._park_retry_seq or self._wrapup_active():
                return
            if (getattr(self, "_robot_at_home", False) and not getattr(self, "_home_move_pending", False)
                    and not self._robot_task_running() and self._robot_still()):
                self._request_rest()
            else:
                _call_later(self, self.PARK_STOP_POLL_MS, check)
        _call_later(self, self.PARK_STOP_POLL_MS, check)
        if not getattr(self, "_home_move_pending", False) or self._robot_still():
            self._send_home()                     # 이미 홈으로 가는 중이면 다시 보내지 않고 기다린다

    def _drop_park_retry(self) -> None:
        """이어 하려던 홈 · 파킹을 버린다(정지 · 홈 거절 · 홈 실패 · 새 명령)."""
        self._park_retry_seq = getattr(self, "_park_retry_seq", 0) + 1

    def _request_rest(self) -> None:
        """메인 화면 「로봇 거치」 — 로봇이 쉬고 있을 때만 받침대로 보낸다(홈 밖이면 홈부터 간다)."""
        self._drop_park_retry()                    # 앞서 기다리던 홈 대신 파킹한다
        if self._stop_paused_park_then("로봇 파킹", self._request_rest):
            return
        if self._robot_busy():
            self.main_screen.show_activity(f"파킹 거절 — {HOME_BUSY_TEXT}")
            return
        why = self._robot_mode_blocker()
        if why:
            self._popup_refusal("로봇 거치 거절", why)
            return
        if self._arm_on_rest() and not self._vehicle_secured():
            # 차량이 고정돼 있으면 노드에 보낸다 — 3 도 안에서 덜 내려놓고 멈춘 팔이면 마저 내리고, 다 내려놓았으면
            # 노드가 「이미」라고만 답한다(2026-12-22).
            self.main_screen.show_activity("팔이 이미 받침대 위에 있습니다.")
            return
        if not self._lift_at_zero():
            self.main_screen.show_activity(
                f"파킹은 리프트 0 mm 에서만 합니다 — 지금 리프트 {self.lift.position:,.0f} mm. 수동 제어 화면에서 0 mm 로 "
                "옮긴 뒤 다시 누르세요.")
            return
        if not getattr(self, "_robot_at_home", False) and not self._arm_on_park_path():
            self._park_after_home()
            return
        self._send_rest()

    def _on_rest_command_result(self, name: str, ok: bool, message: str) -> None:
        """거치 명령의 노드 답. 거절이면 차량을 움직이지 않는다(태스크 없음 등).

        받아들였으면 노드 답을 알림에 남긴다(2026-12-02 — 명령이 노드에 닿았는지 기록으로 가리려고). 노드가
        「이미 받침대 위」라 아무것도 안 했으면 기다리던 표시를 푼다 — 360 은 바뀌지 않아 그 소식이 다시 안 온다.
        """
        if name != "rest":
            return
        if not ok:
            if self.OFF_PATH_MARK in str(message):
                self._popup_refusal("로봇 파킹 거절", str(message))
            self._rest_failed(f"받침대 파킹을 못 했습니다 — {message}")
            return
        sent_at = getattr(self, "_rest_sent_at", None)
        took = f" (응답 {time.monotonic() - sent_at:.1f} s)" if sent_at is not None else ""
        self.main_screen.show_activity(f"로봇: {message}{took}")
        if not getattr(self, "_rest_sent", False):
            return
        if "이미" in str(message) and getattr(self, "_arm_park", 0) == self.ARM_PARKED:
            self._forget_rest()
            self._run_pending_motions()
            return
        # 노드가 태스크를 틀었다 — 이제부터 태스크가 도는지 본다.
        self._rest_replied = True
        if not self._rest_progressed():
            watch_id = getattr(self, "_rest_watch_id", 0)
            _call_later(self, self.REST_START_TIMEOUT_MS, lambda: self._check_rest_started(watch_id))

    def _rest_failed(self, text: str) -> None:
        """거치 실패 — 주행 전 거치를 기다리던 이동은 버리고 E2002(이동 안전 자세 실패)로 멈춘다.

        받침대 위가 아니면 차량을 움직이지 않는다(2026-11-26 「무조건 거치」) — 예전처럼 홈 자세로 달리지 않는다.
        """
        self._forget_rest()
        self._add_alarm("E9206", text)
        self._wrapup_robot_failed("park", text)
        waiting = [entry for entry in self._pending_motions if entry[2] == "rest"]
        if not waiting:
            self.main_screen.show_activity(text)
            return
        self._pending_motions = [entry for entry in self._pending_motions if entry[2] != "rest"]
        if not self._pending_motions:
            self._motion_wait_timer.stop()
        self.main_screen.show_activity(f"{text} — 받침대 위가 아니라 차량을 움직이지 않습니다.")
        self._raise_home_failed(f"주행 전 받침대 파킹를 못 해 차량 이동을 멈췄습니다 — {text}")

    def _robot_wait_ms(self) -> int:
        """미뤄 둔 이동이 로봇을 기다리는 한도 — 받침대로 오가는 중이면 그만큼 더 기다린다."""
        # 홈으로 접는 동작도 속도 비율을 따른다 — 느리게 돌리면 그만큼 더 기다린다(2026-12-22 — 10 % 에서 접는 데
        # 200 초인데 30 초만 기다려, 다 훑은 구역을 E2002 실패로 냈다).
        percent = max(SPEED_MIN, min(SPEED_MAX, int(getattr(self, "_speed_scale_percent", 0) or 100)))
        wait = int(self.ROBOT_TASK_WAIT_MS * 100 / percent)
        if self._top_face():
            wait = wait * 3 // 2               # 들어 올리고 뺀 뒤 대기 높이까지 내려온다 — 옆면의 두 배 가까이 걸린다
        if getattr(self, "_unpark_sent", False) or getattr(self, "_rest_sent", False):
            return wait + self._unpark_extra_ms()
        return wait

    #: 태스크가 돌고 팔이 이 안에 움직였으면 아직 가는 중이다 [s].
    ARM_MOVING_WITHIN_S = 5.0
    #: 한도를 넘긴 뒤 다시 보는 간격 [ms] · 움직이고 있어도 여기까지만 더 기다린다(한도의 배수).
    ARM_RECHECK_MS = 3_000
    ARM_WAIT_LIMIT_TIMES = 3

    def _arm_on_its_way(self) -> bool:
        """태스크가 실행 중이고 팔이 실제로 움직이고 있는가 — 자세를 못 받으면 아니라고 본다."""
        moved_at = getattr(self, "_tcp_moved_at", None)
        return (getattr(self, "_robot_task_state", 0) == self._TASK_STATE_RUNNING
                and moved_at is not None and time.monotonic() - moved_at < self.ARM_MOVING_WITHIN_S)

    def _wait_longer_for_arm(self) -> bool:
        """기다리는 한도가 지났지만 팔이 가는 중이다 — 더 기다리면 True(2026-12-30).

        상단면은 스캔 자리에서 홈까지 28 ~ 30 초 넘게 걸리는데 30 초만 세고 다 훑은 구역을 E2002 로 끊었다.
        """
        first = self._pending_motions[0]
        now = time.monotonic()
        waiting = getattr(self, "_arm_wait_more", None)
        if waiting is None or waiting[0] is not first:
            limit = now + (self.ARM_WAIT_LIMIT_TIMES - 1) * self._robot_wait_ms() / 1000.0
            waiting = self._arm_wait_more = (first, limit)
            if self._arm_on_its_way():
                self.main_screen.show_activity("로봇이 아직 홈으로 가는 중이라 더 기다립니다.")
        if now >= waiting[1] or not self._arm_on_its_way():
            return False
        self._motion_wait_timer.start(self.ARM_RECHECK_MS)
        return True

    def _unpark_extra_ms(self) -> int:
        percent = int(getattr(self, "_speed_scale_percent", 0) or 100)
        percent = max(SPEED_MIN, min(SPEED_MAX, percent))
        return int(self.UNPARK_WITHIN_MS_AT_FULL_SPEED * 100 / percent)

    def _defer_until_robot_idle(self, label: str, run, kind: str = "lift") -> None:
        """로봇이 홈에서 쉬고 있을 때만 차량·리프트를 움직인다.

        로봇은 한 셀을 마칠 때 **완료 플래그(290 = 5)를 먼저 쓰고 그 다음에
        홈으로 이동**한다(dus_finish -> 홈). 플래그만 보고 리프트를 올리면
        로봇이 아직 움직이는 중에 발판이 올라간다. 두 가지를 다 보고서야
        움직인다.
          * 태스크 상태(레지스터 500)가 실행 중이 아니다
          * 홈 위치 플래그(레지스터 276)가 1 이다 — 홈을 벗어나면 0 이므로
            펜던트에서 직접 돌리거나 조그로 빼낸 경우도 걸린다
        차량 주행(kind "drive")은 팔이 받침대 위(360 = 2)여도 된다(2026-11-26). 리프트 · 로봇 작업은
        홈에서만이라, 팔이 받침대 위면 먼저 홈으로 보내고(노드가 되돌리기 태스크를 돌린다) 기다린다.
        """
        if self._motions_on_hold():
            # 일시정지 중 — 재개할 때 한다(_resume_motions).
            self._pending_motions.append((label, run, kind))
            return
        reason = self._robot_motion_block_reason(kind)
        if not reason:
            run()
            return
        self._pending_motions.append((label, run, kind))
        if kind == "rest":
            self.main_screen.show_activity(f"{label} — 팔을 받침대에 올린 뒤 주행합니다.")
        else:
            self.main_screen.show_activity(f"{reason} — {label}은(는) 로봇이 홈에서 멈춘 뒤에 합니다.")
        self._auto_arm_action(kind, label)
        if not self._motion_wait_timer.isActive():
            self._motion_wait_timer.start(self._robot_wait_ms())

    def _auto_arm_action(self, kind: str, label: str) -> None:
        """미뤄 둔 이동을 위해 팔을 스스로 옮긴다 — 주행 직전이면 받침대로, 아니면 홈으로.

        이동하기 전에 스스로 홈으로 간다(ERUT if-0.5) — 태스크가 끝났는데 팔이
        펴져 있으면(캘리브레이션 뒤·조그 뒤 등) 기다려도 저절로 접히지 않는다.
        주행 직전(kind "rest")이면 홈에 선 뒤 받침대에 올린다(2026-11-26).
        """
        if self._robot_task_running():
            return
        if getattr(self, "_rest_sent", False) or getattr(self, "_unpark_sent", False):
            # 받침대로 오가는 중이다 — 노드가 태스크를 틀기 전에 홈 플래그부터 내리므로 그 틈에 「홈 아님」으로
            # 보고 홈(= 받침대에서 내리기)을 보내면 안 된다(2026-11-27 현장 — 거치 직후 홈을 보내고 출발했다).
            return
        if kind in ("rest", "drive") and getattr(self, "_arm_park", 0) == self.ARM_PARKED:
            return                                   # 받침대 위 — 주행하려고 내리지 않는다
        if (kind == "rest" and self._rest_required() and self._lift_at_zero()
                and getattr(self, "_robot_at_home", False) and not self._arm_on_park_path()):
            if not getattr(self, "_auto_rest_sent", False):
                self._auto_rest_sent = True
                self._send_rest()
                if self._motion_wait_timer.isActive():
                    self._motion_wait_timer.start(self._robot_wait_ms())
            return
        if kind in ("rest", "drive") and self._arm_on_park_path():
            # 차량이 움직이기 전의 안전 자세는 파킹(받침대 위)이다 — 받침대 길에 있는 팔을 홈으로 되돌리지
            # 않는다(2026-12-01). 되돌리기는 차량 고정(309)을 기다려 주행 · QR 정렬 전에는 멈춰 버렸다.
            # 받침대 위인데 360 이 지워졌으면 노드가 2 로 맞춘다(_settle_arm_rest). 오가다 멈췄으면 손으로.
            return
        if not getattr(self, "_auto_home_sent", False) and not getattr(self, "_robot_at_home", False):
            self._auto_home_sent = True
            if self._arm_on_park_path():
                self.main_screen.show_activity(f"{label} 전에 팔을 받침대에서 홈으로 되돌립니다.")
            else:
                self.main_screen.show_activity(f"{label} 전에 로봇을 홈으로 거둡니다.")
            self._send_home()

    def _pending_block_reason(self) -> str:
        """미뤄 둔 이동 중 아직 못 하는 것의 이유(첫 번째). 다 해도 되면 빈 문자열."""
        for _label, _run, kind in self._pending_motions:
            reason = self._robot_motion_block_reason(kind)
            if reason:
                return reason
        return ""

    def _run_pending_motions(self, timed_out: bool = False) -> None:
        if not self._pending_motions:
            self._motion_wait_timer.stop()
            return
        if self._motions_on_hold():
            # 일시정지 중에는 미뤄 둔 이동을 하지 않는다 — 재개 때 잇는다.
            self._motion_wait_timer.stop()
            return
        reason = self._pending_block_reason()
        if reason and not timed_out:
            # 아직 로봇이 움직인다 — 더 기다린다. 홈에 막 닿았으면 다음 동작(받침대 거치)을 건다.
            label, _run, kind = self._pending_motions[0]
            self._auto_arm_action(kind, label)
            return
        if reason and self._wait_longer_for_arm():
            return
        if timed_out and any(self._arm_block_reason(kind) for _l, _r, kind in self._pending_motions):
            # 팔이 펴진 채로는 차량·리프트를 움직이지 않는다(ERUT if-0.5 — 이동
            # 중에는 home 이어야 한다). 예전에는 한도가 지나면 그대로 움직였다.
            pending, self._pending_motions = self._pending_motions, []
            self._auto_home_sent = False
            self._auto_rest_sent = False
            labels = ", ".join(label for label, _run, _kind in pending)
            # 차량 주행 전에는 파킹(받침대 위), 리프트 · 로봇 작업 전에는 홈이어야 한다(2026-12-01).
            drive = all(kind in ("rest", "drive") for _l, _r, kind in pending)
            pose = "파킹(받침대 위)" if drive else "홈"
            self.main_screen.show_activity(
                f"로봇 팔이 {pose} 자세가 아니라 {labels}을(를) 하지 않습니다.")
            # 먼저 보냈는데도 그 자세가 안 됐다 — 표준 E2002 HOME_FAILED(if-0.8, 이동 안전 자세 실패).
            self._raise_home_failed(
                f"로봇 팔이 {pose} 자세가 아니라 이동을 멈췄습니다 — {labels}")
            return
        pending, self._pending_motions = self._pending_motions, []
        self._auto_home_sent = False
        self._auto_rest_sent = False
        self._motion_wait_timer.stop()
        if timed_out:
            self.main_screen.show_activity(
                f"{reason or '로봇 태스크가 실행 중입니다'} — "
                f"{self._robot_wait_ms() // 1000}초가 지나 그대로 진행합니다: "
                + ", ".join(label for label, _run, _kind in pending))
        for _label, run, _kind in pending:
            run()

    def _on_robot_at_home(self, at_home: bool) -> None:
        """홈 위치 플래그(276)가 바뀌었다. 홈에 닿으면 미뤄 둔 이동을 한다."""
        self._robot_at_home = bool(at_home)
        if not self._robot_at_home:
            self._home_pending_saw_low = True
        elif getattr(self, "_home_move_pending", False) and getattr(
                self, "_home_pending_saw_low", False):
            # 노드는 홈 이동 전에 276 을 0 으로 내린다 — 내려갔다 다시 선 것이 도착이다.
            self._home_fold_done()
        if self._robot_at_home:
            # 이 값을 쓰는 태스크가 올라가 있다는 뜻 — 이제부터 믿는다.
            self._home_flag_seen = True
            if getattr(self, "_erut_home_armed", False):
                self._erut_home_armed = False
                self.erut_session.home_arrived()
        elif self._home_interlock_active() and any(m.moving for m in (self.amr, self.lift)):
            # 이동 중에 팔이 펴지면 스스로 멈춘다(ERUT if-0.5 탭2 30행).
            self._stop_motions_arm_left("차량·리프트가 움직이는 중에 로봇이 홈을 벗어나 이동을 멈췄습니다")
        # ERUT evt/home 을 바로 바꿔 낸다(바뀔 때만 나간다).
        self.erut_session.refresh_status()
        self._finish_unpark()
        self._run_pending_motions()
        self._sync_manual_interlock()

    def _stop_motions_arm_left(self, detail: str) -> None:
        """차량 · 리프트가 움직이는 중에 팔이 이동 안전 자세(홈 · 받침대 위)를 벗어났다 — 세운다(E2003)."""
        for motion in (self.amr, self.lift):
            motion.cancel()
        self._add_alarm("E2003", detail)
        self.erut_session.raise_error({
            # if-0.10 표준 번호(예전 3S E9303 ROBOT_LEFT_HOME_WHILE_MOVING, 탭11 Q-33).
            "code": "E2003", "name": "HOME_LOST_WHILE_MOVING",
            "level": "stop", "recovery": "reset_required",
            "detail": detail,
        })

    def _on_arm_park(self, state: int) -> None:
        """팔 받침대 상태(360)가 바뀌었다(2026-11-26).

        받침대 위(2)면 차량 주행만 허가한다. 주행 중에 팔이 받침대를 떠나면(되돌리기를 펜던트에서
        튼 경우 등) 홈을 떠난 것처럼 세운다.
        """
        before = getattr(self, "_arm_park", 0)
        resting = getattr(self, "_rest_sent", False)
        self._arm_park = int(state)
        if self._arm_park == self.ARM_PARKED:
            self._forget_rest()
            if resting and before != self.ARM_PARKED:
                self._announce_parked()
        elif self._arm_park == self.ARM_UNTAUGHT and getattr(self, "_rest_sent", False):
            self._rest_failed("받침대 자세(Park_*_joint)가 펜던트에 저장되어 있지 않아 파킹을 못 했습니다")
        if (before == self.ARM_PARKED and self._arm_park != self.ARM_PARKED
                and not getattr(self, "_robot_at_home", False) and self.amr.moving):
            self._stop_motions_arm_left("차량이 주행하는 중에 로봇 팔이 받침대를 벗어나 이동을 멈췄습니다")
        self.erut_session.refresh_status()
        self._run_pending_motions()
        self._sync_manual_interlock()

    def _announce_parked(self) -> None:
        """RCS 가 보낸 파킹이 끝났다 — 코봇 수동(0)이면 차량을 옮기기 전에 할 일을 알린다(2026-12-14)."""
        if self.amr.active == "vehicle" and self.vehicle.plc_mode == 0:
            self.main_screen.show_activity(
                "파킹 완료 — 차량을 옮기려면 리프트가 0 mm 인지 보고 수동 제어 화면에서 아웃트리거를 해제(올리기)한 뒤 "
                "차량 조작반에서 「주행 수동」으로 바꾸세요.")

    def _note_unpark_reply(self, name: str, ok: bool, message: str) -> None:
        """노드가 홈 명령을 받침대 되돌리기 태스크로 돌렸다 — 끝나면 기다리는 표시를 푼다(_finish_unpark).

        360 이 0(전원을 껐다 켬)이어도 노드는 관절값으로 받침대 자세를 알아본다 — 응답으로도 본다.
        """
        if name != "home":
            return
        if ok and self.UNPARK_MARK in str(message):
            self._unpark_sent = True
            self._scan_task_loaded = False
            if not self._vehicle_secured():
                # 360 을 몰라(전원을 껐다 켬) RCS 가 미리 못 막았다 — 노드가 관절값으로 받침대 자세를 알아보고
                # 되돌리기를 틀었다. 태스크는 309 를 기다리며 움직이기 전이다 — 바로 멈춘다(2026-12-14).
                self._abandon_unpark()
                if self._secure_vehicle_then("팔 받침대 되돌리기", self._send_home):
                    return
                self._refuse_home(self._unpark_vehicle_blocker())
                return
            if self._motion_wait_timer.isActive():
                self._motion_wait_timer.start(self._robot_wait_ms())
        else:
            # 보통 홈(받침대 길이 아니었다)이거나 거절 — 되돌리기를 기다리는 표시를 남기지 않는다(2026-12-02).
            self._unpark_sent = False

    def _abandon_unpark(self) -> None:
        """되돌리기를 접는다 — 로봇 태스크를 멈추고, 홈 도착 · 되돌리기를 기다리던 표시를 푼다(늦게 E2002 가
        나지 않게)."""
        self._stop_robot_scan()
        self._unpark_sent = False
        self._unpark_task_seen = False
        self._cancel_home_wait()

    def _cancel_home_wait(self) -> None:
        """보낸 홈 이동을 더 기다리지 않는다(정지 · 거절) — 시간이 지나 E2002 를 내지 않는다."""
        self._home_move_pending = False
        timer = getattr(self, "_home_watch_timer", None)
        if timer is not None:
            timer.stop()
        self.erut_session.refresh_status()

    def _watch_unpark_task(self) -> None:
        """되돌리기 태스크가 홈에 닿기 전에 멈췄으면(차량 미고정 · 자세 사이 · 정지) 기다리는 표시를 푼다(2026-12-02).

        표시가 남으면 주행 전 거치 · 홈 보내기가 「받침대로 오가는 중」으로 보고 아무것도 보내지 않고, 스캔
        태스크가 도는 것도 받침대 태스크로 보고 지나쳐 E9203 이 났다.
        """
        if not getattr(self, "_unpark_sent", False):
            self._unpark_task_seen = False
            return
        if self._robot_task_running():
            self._unpark_task_seen = True
            return
        if (getattr(self, "_unpark_task_seen", False) and not getattr(self, "_robot_at_home", False)
                and not getattr(self, "_unpark_end_check", False)):
            # 태스크 멈춤과 홈 플래그는 따로 온다 — 잠시 뒤에도 홈이 아니면 멈춘 것으로 본다.
            self._unpark_end_check = True
            _call_later(self, self.REST_END_GRACE_MS, self._check_unpark_finished)

    def _check_unpark_finished(self) -> None:
        self._unpark_end_check = False
        if (not getattr(self, "_unpark_sent", False) or self._robot_task_running()
                or getattr(self, "_robot_at_home", False)):
            return
        self._unpark_task_seen = False
        self._unpark_sent = False
        self._auto_home_sent = False
        why = self._vehicle_unsecured_reason()
        text = ("받침대 되돌리기 태스크가 홈에 닿기 전에 멈췄습니다 — "
                + (f"차량 고정 확인(309)이 없었습니다({why})" if why
                   else "펜던트 알림창(경로에서 벗어남 · 위치 미저장)이나 정지를 확인하세요"))
        self.main_screen.show_activity(text + "." + self._park_resume_hint())
        if getattr(self, "_home_move_pending", False):
            # 홈 도착을 기다리던 중이면 지금 끝낸다 — 그대로 두면 한도가 지나 「N초 안에 로봇을 홈으로 거두지
            # 못했습니다」라는 엉뚱한 E2002 가 났다(2026-12-14).
            self._cancel_home_wait()
            self._raise_home_failed(text)
            if getattr(self.erut_session, "_home_req_id", ""):
                self.erut_session.finish_home(False, text)

    def _finish_unpark(self) -> None:
        """되돌리기 태스크가 홈에서 끝났다 — 기다리는 표시를 푼다.

        스캔 태스크를 여기서 다시 불러 두지 않는다(2026-12-04). 스캔을 틀 때 노드(start_scan_task)가 늘
        불러오고, 여기서 부르면 같은 순간 이어 나가는 미뤄 둔 동작(주행 전 파킹 등)과 노드에서 순서가
        뒤바뀌어 막 튼 받침대 태스크를 스캔 태스크가 덮었다(_start_erut_job 참고).
        """
        if not getattr(self, "_unpark_sent", False):
            return
        if not getattr(self, "_robot_at_home", False) or self._robot_task_running():
            return
        self._unpark_sent = False
        self.main_screen.show_activity("팔을 받침대에서 홈으로 되돌렸습니다.")

    def _on_robot_task_state(self, state: int) -> None:
        self._robot_task_state = int(state)
        self._enforce_robot_stop()
        # 태스크가 돌면 팔은 홈이 아니다 — ERUT evt/home 을 바로 맞춘다.
        self.erut_session.refresh_status()
        self._watch_scan_task(self._robot_task_state)
        self._watch_rest_task()
        self._watch_unpark_task()
        if not self._robot_task_running():
            # 태스크가 끝났다 — 홈 이동까지 마친 시점이다. 미뤄 둔 것을 한다.
            self._finish_unpark()
            self._run_pending_motions()
        self._sync_manual_interlock()
        self.cobot_manual_screen.apply_status({
            "task_state": TASK_STATE_NAMES.get(self._robot_task_state,
                                               f"알 수 없음({self._robot_task_state})"),
        })
        self._retry_pending_work_area()

    #: 태스크 상태(500) — 정지됨.
    _TASK_STATE_STOPPED = 3

    #: 정지를 보낸 뒤 이만큼은 「실행 중」이 보여도 정지가 먹는 중으로 본다 [s].
    ROBOT_STOP_SETTLE_S = 2.0

    def _enforce_robot_stop(self) -> None:
        """RCS 가 세운 태스크가 정지되지 않은 채 다시 돌면(리셋 · 세이프가드 재설정으로 이어 돌기) 다시 세운다."""
        if not getattr(self, "_robot_stop_wanted", False):
            return
        state = getattr(self, "_robot_task_state", 0)
        if state == self._TASK_STATE_STOPPED:
            self._robot_stop_wanted = False      # 정지가 먹었다
            return
        if state == self._TASK_STATE_PAUSED:
            self._robot_stop_sent_at = 0.0       # 정지가 안 먹고 일시정지로 남았다 — 다시 돌면 바로 세운다
            return
        if state == self._TASK_STATE_RUNNING:
            # 정지는 보낸 뒤 조금 있다 먹는다 — 상태가 10 Hz 로 오는 동안 정지와 알림을 되풀이하지 않는다.
            now = time.monotonic()
            if now - getattr(self, "_robot_stop_sent_at", 0.0) < self.ROBOT_STOP_SETTLE_S:
                return
            self._robot_stop_sent_at = now
            self.main_screen.show_activity("정지했던 로봇 태스크가 리셋 뒤 이어서 돌아 다시 세웁니다 — 이전 작업은 "
                                           "이어 하지 않습니다.")
            self.ros_status.call_command("remote_control_on")
            self.ros_status.call_command("stop")

    def _robot_command_sent(self, name: str) -> None:
        """RCS 가 로봇에 새 동작을 시켰다 — 정지 확인 대기를 푼다(새 일은 다시 세우지 않는다)."""
        if name == "stop" or (name in self.ROBOT_MOTION_COMMANDS and name not in self.ATTACH_COMMANDS.values()):
            self._attach_pending = False           # 세웠거나 다른 동작을 시켰다 — 부착 결과를 기다리지 않는다
        if name in self.ROBOT_MOTION_COMMANDS:
            self._robot_stop_wanted = False
            if name not in ("home", "rest"):
                self._drop_park_retry()            # 다른 동작을 시켰다 — 홈 뒤에 하려던 파킹은 버린다

    def _start_robot_scan(self) -> None:
        """로봇 태스크를 멈췄다가 제로점에서 다시 재생한다.

        **stop 없이 play만 보내면 안 된다.** 로봇 태스크는 한 셀을 끝낸 뒤에도
        RUNNING 상태로 남아 있어서, play를 다시 보내면 컨트롤러가
        `Failed to execute: play`로 거부한다. 게다가 `dus_init`은 **태스크가
        시작될 때 한 번만** 작업 영역(레지스터 256~259)을 읽으므로, 멈췄다
        켜지 않으면 이전 값으로 계속 돈다.

        play 명령의 응답값으로 성공을 판단하지 않는다. 실제 진행 여부는
        로봇이 레지스터에 쓰는 상태(`robot/status/scan_state`)로만 본다.
        """
        self._start_secure_waiting = False
        if self._hold_robot_start("start_scan_task") or not self._work_area_ready_for_scan():
            return
        # 스캔 태스크는 차량 고정(309)을 기다린다 — 차량이 HOLD 가 아니면 RCS 가 먼저 고정한다(2026-12-09).
        if self._secure_vehicle_then(self.SCAN_START_LABEL, self._start_robot_scan):
            self._start_secure_waiting = True
            return
        if self._uses_start_z() and not self._confirm_start_z():
            return
        if self._arm_on_park_path():
            # 받침대 위에서 스캔 태스크를 틀면 홈에서 나가는 길(대기 위치)로 받침대를 끌고 간다 —
            # 먼저 되돌리고(홈 명령 → 받침대 되돌리기 태스크) 홈에서 튼다(2026-11-26).
            self._defer_until_robot_idle(self.SCAN_START_LABEL, self._start_robot_scan, kind="robot")
            return
        # 지난 셀의 스캔 허가(267)가 남아 있으면 로봇이 원점에서 서지 않고
        # 그냥 지나간다 — 프로브 확인을 건너뛴 채 훑게 된다. 태스크는 시작할
        # 때 이 칸을 지우지 않으므로 여기서 지운다.
        self.ros_status.send_value("scan_go", 0)
        # 이번 play 에서 3점 측정을 볼 때까지는 290 의 옛 값을 접촉으로 치지 않는다.
        self._contact_armed = False
        # 이번 play 에서 태스크가 도는 걸 볼 때까지는 멈춤(3)을 장애로 안 본다.
        self._scan_task_seen_running = False
        # 받침대 태스크(거치 · 되돌리기)나 마킹 태스크가 올라가 있으면 그대로 play 하면 그 태스크가 돈다
        # (2026-11-27 현장: park 태스크가 돌고 멈춰 E9202). 노드의 start_scan_task 가 매번 스캔 태스크를
        # 불러와(task -p) 불려 있는지(task -s) 보고 play 한 뒤 실제로 도는지(500)까지 보고, 안 되면 다시
        # 불러와 튼다(2026-12-03 — 노드는 처리됨인데 로봇이 안 돈 일이 있었다).
        # 원격 제어 모드가 아니면 컨트롤러가 play/stop 을 모두 거부한다
        # ("not supported in local control mode"). 펜던트를 만지면 로컬로
        # 돌아가므로 셀마다 켜 준다.
        self.ros_status.call_command("remote_control_on")
        self.ros_status.call_command("stop")
        self._schedule_play("start_scan_task")
        self._scan_task_loaded = True
        self._last_scan_command_failure = ""
        self._scan_start_at = time.monotonic()
        self._watch_robot_start(ROBOT_RESTART_DELAY_MS + ROBOT_START_TIMEOUT_MS)

    def _watch_robot_start(self, within_ms: int) -> None:
        """이만큼 뒤에 로봇이 출발했는지 본다. 다시 틀면(재개 · 다음 셀) 앞서 건 확인은 버린다 — 번호로 가린다."""
        self._start_watch_id = getattr(self, "_start_watch_id", 0) + 1
        watch_id = self._start_watch_id
        _call_later(self, within_ms, lambda: self._check_robot_started(watch_id))

    SCAN_START_LABEL = "로봇 스캔 시작"

    def _hold_robot_start(self, command: str) -> bool:
        """로봇 태스크를 틀기 직전에 그 일이 아직 살아 있는지 본다 — 틀면 안 되면 True(2026-12-22).

        출발은 차량 고정 · 세이프가드 재설정을 기다렸다 나간다. 그사이 작업이 장애 · 정지로 끝났으면 버리고(예전에는
        세이프가드가 풀리는 순간 끝난 작업의 로봇이 스스로 출발했다), 일시정지면 재개 때 처음부터 튼다.
        """
        if command == "start_scan_task":
            if self.sequencer.state is SequencerState.PAUSED:
                self._resume_needs_restart = self._paused_before_play = True
                return True
            dead = self.sequencer.state in (SequencerState.STOPPED, SequencerState.DONE)
        elif command == "start_mark_task":
            if self.mark_runner.paused:
                self._mark_needs_restart = True
                return True
            dead = not self.mark_runner.running
        else:
            return False
        if dead:
            self.main_screen.show_activity("작업이 끝나 기다리던 로봇 출발을 버립니다.")
        return dead

    def _robot_start_waiting(self) -> bool:
        """로봇 출발이 예약만 돼 있고 아직 보내지 않았는가 — play 대기 · 세이프가드 재설정 대기 · 차량 고정 대기."""
        timer = getattr(self, "_play_timer", None)
        return bool(timer is not None and timer.isActive()
                    or getattr(self, "_play_after_safety", False)
                    or getattr(self, "_start_secure_waiting", False))

    def _drop_robot_starts(self) -> None:
        """예약해 둔 로봇 출발을 모두 버린다 — play 대기 · 세이프가드 재설정 대기 · 차량 고정 뒤 하려던 일."""
        self._cancel_play()
        self._cancel_release_wait()            # 리프트 0 뒤에 하려던 수동 해제
        self._fixed_prep = None                # 고정 뒤 준비(리프트 0 · 로봇 정상)도 버린다
        self._start_secure_waiting = False
        self._mark_needs_restart = False
        self._secure_seq = getattr(self, "_secure_seq", 0) + 1
        self._start_watch_id = getattr(self, "_start_watch_id", 0) + 1

    # ---- 고정 뒤 준비 (2026-12-23) --------------------------------------------------------
    PREP_LABEL = "검사 준비"

    def _prepare_after_fixed(self, then) -> None:
        """차량이 고정됐다 — 리프트가 0 아래면 0 mm 로, 그다음 로봇을 정상 모드로 만든 뒤 then()(2026-12-23 사용자).

        전원을 껐다 켜거나 차량이 달리는 동안 리프트가 0 아래로 처질 수 있다. 오류가 아니다 — 아웃트리거를 먼저
        고정하고, 팔이 받침대 위(또는 홈)인 채로 리프트를 0 mm 에 맞춘다. then() 뒤는 예전과 같다(로봇 홈 → 구역
        높이 → 스캔). 로봇이 브레이크 잠김(IDLE)이면 RCS 가 스스로 리셋하고, 세이프가드 정지면 DO4 재설정을 기다린다.
        """
        if getattr(self, "_fixed_prep", None) is not None and self.lift.moving:
            return                                 # 0 mm 로 가는 리프트가 스스로 건 고정의 도착이다
        token = self._fixed_prep = object()
        self._normal_waiters = [w for w in getattr(self, "_normal_waiters", None) or [] if w[1] != self.PREP_LABEL]

        def refuse(why: str) -> None:
            if self._fixed_prep is token:
                self._fixed_prep = None
                self._fail_robot_start(why)

        def robot() -> None:
            if self._fixed_prep is not token:
                return                             # 정지 · 장애 · 다음 구역으로 버린 준비
            if self._when_robot_normal(self.PREP_LABEL, robot, refuse):
                self._release_idle_brakes()
                return
            self._fixed_prep = None
            then()

        if (self.lift.position < -self.REST_LIFT_TOLERANCE_MM and not self._robot_motion_block_reason("drive")):
            self.main_screen.show_activity(
                f"리프트가 {self.lift.position:,.0f} mm 로 처져 있어 0 mm 로 맞춘 뒤 이어 합니다.")
            self._once(self.lift.arrived, robot)
            self.lift.move_to(0.0, " mm", label="검사 전 0 mm")
            return
        robot()

    def _release_idle_brakes(self) -> None:
        """검사 준비 중인데 팔이 브레이크 잠김(IDLE)이다 — 「알람 리셋」과 같은 되살리기를 스스로 건다(2026-12-23).

        보호정지(충돌, 3)를 본 뒤 잠긴 것은 풀지 않는다 — 사람이 끼어 있을 수 있어 「알람 리셋」으로만 푼다
        (2026-12-17 결정). 팔 전원 꺼짐 · 비상정지도 스스로 켜지 않는다.
        """
        from smr_operator_ui.robot_boot import MODE_IDLE, arm_mode

        recovery, boot = getattr(self, "robot_recovery", None), getattr(self, "robot_boot", None)
        safety = getattr(self, "_robot_safety_mode", None)
        if (recovery is None or recovery.active or (boot is not None and boot.active)
                or getattr(self, "_robot_estop", False) or getattr(self, "_collision_seen", False)
                or getattr(self, "_robot_safety_stop", False) or safety not in (None, 1, 2)
                or arm_mode(*self._arm_modes()) != MODE_IDLE):
            return
        self.main_screen.show_activity("로봇 브레이크가 잠겨 있어 풀고 이어 합니다.")
        recovery.start(idle_expected=True)

    def _fail_robot_start(self, text: str) -> None:
        """로봇이 준비되지 않아 작업을 멈춘다(E9203)."""
        self.main_screen.show_activity(text)
        self._add_alarm("E9203", text)
        self.erut_session.raise_error({
            "code": "E9203", "name": "ROBOT_START_FAILED", "detail": text,
            "level": "stop", "recovery": "reset_required",
        })
        if self.sequencer.state not in (SequencerState.IDLE, SequencerState.DONE, SequencerState.STOPPED):
            self.sequencer.stop()

    def _check_robot_started(self, watch_id: int) -> None:
        """스캔을 틀었는데 로봇 태스크가 끝내 돌지 않았으면 장애로 끝낸다(Q-29).

        play 응답으로 성공을 가리지 않는다 — 로봇이 레지스터 500 에 실행(1)을
        써야 출발한 것이다. 출발 전에 일시정지·정지됐으면(순회가 스캔 중이
        아니면) 따지지 않는다. 장애(E9203)로 올리면 ERUT 작업은 evt/complete
        500 으로 끝나고 브릿지가 작업자에게 알린다.
        """
        if (watch_id != getattr(self, "_start_watch_id", 0)
                or self.sequencer.state is not SequencerState.SCANNING
                or getattr(self, "_scan_task_seen_running", False)):
            return
        failure = getattr(self, "_last_scan_command_failure", "")
        if getattr(self, "_play_after_safety", False):
            # 아직 보내지 않았다 — 세이프가드 재설정을 기다리는 중이다. 홈 · 파킹과 같은 한도까지 기다린다. 풀려서
            # 보내면 그때부터 다시 잰다(_fire_play).
            waited_ms = (time.monotonic() - getattr(self, "_scan_start_at", 0.0)) * 1000
            if waited_ms < self.ROBOT_NORMAL_WAIT_MS:
                _call_later(self, ROBOT_START_TIMEOUT_MS, lambda: self._check_robot_started(watch_id))
                return
            failure = self._robot_not_normal_reason() or failure
        cause = f" — {failure}" if failure else (
            " — 로봇이 연결돼 있는지, 펜던트에 태스크 파일이 있는지, 원격 제어 모드인지 확인하세요")
        text = (f"로봇 태스크가 {ROBOT_START_TIMEOUT_MS // 1000}초 안에 시작되지 않았습니다"
                f"{cause}")
        self.main_screen.show_activity(text)
        self._add_alarm("E9203", text)
        self.erut_session.raise_error({
            "code": "E9203", "name": "ROBOT_START_FAILED", "detail": text,
            "level": "stop", "recovery": "reset_required",
        })
        if self.sequencer.state is SequencerState.SCANNING:
            self.sequencer.stop()

    def _work_area_ready_for_scan(self) -> bool:
        """호 길이(256)가 0 이면 스캔 태스크를 틀지 않는다.

        태스크는 호 길이가 0 이면 펜던트에 "ARC IS ZERO" 팝업을 띄우고 멈춘다(dus6_probe_l).
        로봇까지 가서 멈추게 두지 말고 여기서 사유를 알리고 작업을 접는다. 반지름(260 · 261)이
        0 인 것은 막지 않는다 — 평면이다(2026-12-04, 태스크가 1 km 호로 훑는다).
        """
        values = getattr(self, "_robot_work_area", None)
        if values is None:
            return True
        if float(values[0]) > 0:
            return True
        text = ("작업 영역의 호 길이(가로)가 0 이라 스캔을 시작하지 않습니다"
                " — 구간 설정을 먼저 받아야 합니다.")
        self.main_screen.show_activity(text)
        self._add_alarm("E9304", text)
        self.erut_session.raise_error({
            "code": "E9304", "name": "WORK_AREA_NOT_SET", "level": "stop",
            "recovery": "reset_required", "detail": text,
        })
        self.sequencer.stop()
        return False

    def _schedule_play(self, command: str | None = None) -> None:
        """잠시 뒤 play 를 보낸다. abort 가 오면 취소된다(_cancel_play).

        예전에는 QTimer.singleShot 으로 걸어 두어 되돌릴 수 없었다. 시작 직후
        abort 가 오면 그 뒤에 play 가 날아가 **멈춘 로봇이 다시 출발**했다.
        """
        if command:
            self._play_command = command       # 미뤄도 무엇을 틀지는 남긴다(예전에는 지난번 것을 틀 수 있었다)
        if self._defer_play_until_normal():
            return
        # 출발 직전에 스캔 줄 속도(307)를 지금 값으로 다시 써 둔다 — 그사이 무엇이 덮었어도
        # 이번 구간은 ERUT 속도(ERUT 작업) · 속도 바 값(RCS 작업)으로 돈다(2026-11-11).
        self._sync_scan_ratio(alarm=True)
        # 무엇을 틀지 — start_scan_task · start_mark_task(노드가 불러와 틀고 실행까지 확인). 안 주면 지난번 것
        # (안전재설정 뒤 다시 걸 때).
        if not hasattr(self, "_play_timer"):
            self._play_timer = QTimer(self)
            self._play_timer.setSingleShot(True)
            self._play_timer.timeout.connect(self._fire_play)
        self._play_timer.start(ROBOT_RESTART_DELAY_MS)

    def _defer_play_until_normal(self) -> bool:
        """로봇이 정상 모드(안전 모드 1 · 2)가 아니면 출발을 미룬다 — 정상이 되면 그때 보낸다(_kick_robot_normal_waiters).
        세이프가드 재설정(PLC) · 로봇 리셋 중에 play 를 보내면 컨트롤러가 거절한다(2026-12-14)."""
        why = self._robot_not_normal_reason()
        if not why:
            return False
        self._play_after_safety = True
        self.main_screen.show_activity(f"로봇 출발 대기 — {why}. 로봇이 정상 모드가 되면 출발시킵니다.")
        return True

    def _fire_play(self) -> None:
        command = getattr(self, "_play_command", "start_scan_task")
        if self._hold_robot_start(command) or self._defer_play_until_normal():      # 기다리는 사이 세이프가드가 걸렸다
            return
        self.ros_status.call_command(command)
        if command == "start_scan_task":
            self._watch_robot_start(ROBOT_START_TIMEOUT_MS)

    def _cancel_play(self) -> None:
        timer = getattr(self, "_play_timer", None)
        if timer is not None:
            timer.stop()
        self._play_after_safety = False      # 안전재설정을 기다리던 출발도 버린다

    def _start_marking(self, points: list) -> None:
        """ERUT 마킹 점들을 돈다. 격자 크기는 지금 작업 영역을 쓴다.

        마커가 ERUT 것이라 점마다 자리에서 서서 mark_next 를 기다린다(hold).
        """
        width, height, _scan_h, _overlap = self.main_screen.rect_view.work_area()
        self.main_screen.set_pause_override(False)          # 마킹 중에도 「일시정지」를 누를 수 있게
        self.mark_runner.start(points, width, height, hold=True)

    def _drive_guard_for_mark(self) -> str:
        runner = self.mark_runner
        if not runner.running:
            return "drop"
        return "wait" if runner.paused else "go"

    def _resume_erut_marking(self) -> None:
        """ERUT 마킹 재개 — 멈춘 자리에서 잇는다(기다리던 점이면 mark_ready 다시)."""
        self.mark_runner.resume()
        self._resume_waiting_drive()

    def _pause_mark_robot(self) -> None:
        """점으로 가거나 물러나던 로봇을 그 자리에 세운다(29999 pause). 아직 출발 전이면 출발을 거둬 둔다."""
        if self._robot_start_waiting():
            self._drop_robot_starts()
            self._mark_needs_restart = True
            return
        self.ros_status.call_command("remote_control_on")
        self.ros_status.call_command("pause")

    def _resume_mark_robot(self) -> None:
        """세워 둔 마킹 태스크를 그 자리에서 잇는다(29999 play). 출발 전에 멈췄으면 처음부터 튼다."""
        if getattr(self, "_mark_needs_restart", False):
            self._mark_needs_restart = False
            self._start_mark_task()
            return
        if getattr(self, "_robot_task_state", None) == self._TASK_STATE_PAUSED:
            self.ros_status.call_command("remote_control_on")
            self.ros_status.call_command("play")

    def _stop_erut_marking(self) -> None:
        """ERUT 마킹을 도중에 접는다(일시정지·장애). 찍은 점까지는 완료에 싣는다."""
        marked, failed = self.mark_runner.progress()
        self.mark_runner.cancel()
        self._stop_robot_scan()
        self.erut_session.finish_mark(marked, failed, code=500)

    # ---- ERUT 에 싣는 로봇 위치 · 접촉 · 홈 ------------------------------------
    #: 탐촉자가 벽에 붙어 있는 로봇 상태(290): 원점 대기 · 적심 · 스캔.
    _CONTACT_STATES = frozenset({7, 8, 6})
    #: ㄹ자 스캔 중인 로봇 상태(290).
    _SCAN_STATE_SCANNING = 6

    def _arc_position_mm(self) -> float | None:
        """ㄹ자 스캔 중(290 = 6) 지금 줄의 호 위 거리 [mm] (레지스터 286). 아니면 None.

        로봇은 원점 기준 좌표(280~285)를 스캔 중에만 내고 그 밖에는 0 을 쏘지만, 286 은
        호가 잡혀 있으면 원점 복귀 · 후퇴 중에도 낸다 — 스캔 중일 때만 써야 점이 세로 0 에
        가로만 떠 있지 않는다. 호가 안 잡혔으면(0) None.
        """
        state = getattr(self, "_last_scan_state", None) or []
        if not state or int(state[0]) != self._SCAN_STATE_SCANNING:
            return None
        arc = getattr(self, "_scan_arc", None) or []
        if arc and arc[0] > 0:
            return arc[0] / 10.0 / self._surface_scale()
        return None

    def _on_scan_arc(self, values: list) -> None:
        # 288(눌림 상태)은 RCS 가 시간을 재지 않는다(2026-12-16 사용자) — 접촉을 못 잡으면 로봇 태스크가 스스로
        # 멈추고 팝업 · 299 = 6 으로 알린다(_handle_probe_error → E3002).
        before = self._water_off_for_row()
        self._scan_arc = [int(v) for v in values]
        # 288 = 4(줄 바꿈으로 벽에서 물러섬)가 들고 나면 물을 다시 정한다 — 290 은 6 그대로라 그쪽으로는 안 온다.
        if self._water_off_for_row() != before and getattr(self, "_last_scan_state", None):
            self._track_erut_contact(self._last_scan_state)

    # ---- ERUT 이동 방향 알림 (evt/motion · if-0.11) -------------------------------
    def _on_scan_segment(self, segment: int) -> None:
        """로봇 태스크가 다음 스캔 구간(277)을 세웠다 — 움직이기 전에 ERUT 에 알린다."""
        self.erut_session.set_scan_segment(segment, self._segment_remain_mm(segment))

    def _segment_remain_mm(self, segment: int) -> float | None:
        """그 구간에서 움직일 남은 거리 [mm] (evt/motion remain_mm, 선택). 모르면 None.

        줄(1 전진 · 3 후진)은 로봇에 보낸 호 길이(256)에서 지금 호 위치(286, 원점부터
        0.1 mm)를 뺀다 — 전진은 원점에서 멀어지고 후진은 원점으로 온다. 줄 바꿈(2)은
        로봇이 정한 줄 간격(296, 0.1 mm)이다.
        """
        if segment in (1, 3):
            area = getattr(self, "_robot_work_area", None) or []
            length = float(area[0]) if area else 0.0
            if length <= 0:
                return None
            arc = getattr(self, "_scan_arc", None) or []
            pos = min(max(arc[0] / 10.0, 0.0), length) if arc else (0.0 if segment == 1 else length)
            return (length - pos if segment == 1 else pos) / self._surface_scale()
        if segment == 2:
            state = getattr(self, "_last_scan_state", None) or []
            # 좌·우 끝 이동높이(if-0.12)면 이번 상승 = 다음 줄 높이 - 지금 줄 높이.
            # 로봇은 줄을 끝내고 291(끝낸 줄 수)을 올린 뒤 상승한다.
            heights = getattr(self, "_robot_row_heights", None)
            row = int(state[1]) if len(state) > 1 else 0
            if heights and 1 <= row < len(heights):
                rise = heights[row] - heights[row - 1]
                return round(rise, 1) if rise > 0 else None
            pitch = state[6] / 10.0 if len(state) > 6 else 0.0
            return pitch if pitch > 0 else None
        return None

    def _check_holder_channels(self, channels: int) -> None:
        """ERUT 가 알린 홀더 채널 수(holder.channel_count)로 장착 홀더를 맞춘다(2026-11-26).

        5 · 8 이면 Cobot 설정 「장착 홀더」를 그 값으로 바로 바꾸고 로봇(264)에 보낸다 — ERUT 계획이
        먼저다. 예전에는 견주기만 하고 RCS 설정으로 움직였다. 작업 · 로봇 태스크가 도는 중이거나
        5 · 8 이 아니면(맞는 홀더가 없다) 바꾸지 않고 작업자와 ERUT 에 알린다(M2003).
        """
        probes = int(float(self._work_area_extra.get("eoat_type") or 0))
        if channels == probes:
            return
        choices = {value for value, _text in CobotSettingsScreen.EOAT_CHOICES if value}
        if channels in choices and not self._job_running() and not self._robot_task_running():
            self._apply_eoat_choice(channels)
            self._show_eoat_choice(channels)
            self.main_screen.show_activity(
                f"ERUT 가 보낸 홀더 채널 수 {channels} 로 장착 홀더를 {channels}축 홀더로 바꿨습니다.")
            return
        mounted = f"{probes}축 홀더" if probes else "노그리퍼(툴 플랜지)"
        text = (f"ERUT 홀더 채널 수 {channels} 가 RCS 의 장착 홀더 {mounted} 와 다릅니다 — "
                f"로봇은 RCS 설정({mounted})으로 움직입니다. 홀더 설정을 확인하세요.")
        self.main_screen.show_activity(text)
        self._add_alarm("M2003", text)
        self.erut_session.notify(*MSG_HOLDER_MISMATCH, text,
                                 channel_count=channels, eoat_type=probes)

    def _row_pitch_01mm(self, state: list) -> int:
        """줄 간격(296)을 0.1 mm 로. 옛 태스크(정수 mm)가 올라가 있어도 맞게 읽는다.

        2026-10-06 부터 태스크는 296 을 0.1 mm 로 쓴다. 로봇에 태스크를 다시 올리기
        전에는 mm 로 와서 10 배 틀린다 — 작업 영역 높이 ÷ (줄 수 - 1) 과 비교해
        더 가까운 쪽 단위로 읽는다.
        """
        raw = int(state[6]) if len(state) > 6 else 0
        rows = int(state[2]) if len(state) > 2 else 0
        area = getattr(self, "_robot_work_area", None)
        if raw > 0 and rows > 1 and area and float(area[1]) > 0:
            expected = float(area[1]) / (rows - 1)
            if abs(raw - expected) < abs(raw / 10.0 - expected):
                return raw * 10          # 옛 태스크 — mm 로 왔다
        return raw

    def _erut_position(self) -> dict:
        """격자 안 로봇 위치와 진행률 (ERUT pos·progress 용).

        가로 = 이번 줄에서 원점부터 호를 따라 간 거리(286, 0.1mm), 세로 = 지금 줄의
        높이. 줄 높이는 좌·우 끝 이동높이(if-0.12)면 그 규칙으로 구한 높이, 아니면
        줄 번호(291) x 줄 간격(296, 0.1mm)이다. 진행률은 로봇이 내는 298, 스캔한
        거리는 287(누적 mm).

        로봇은 다음 구역의 3점 측정을 시작하기 전까지 지난 구역 값(진행률 100 · 끝 줄)을
        들고 있다. 이번 구역에서 로봇이 출발한 걸 볼 때까지(_contact_armed) 진행률은
        싣지 않고 위치는 구역 원점으로 둔다(if-0.12 탭11 Q-48 ②).
        """
        if not getattr(self, "_contact_armed", False):
            return {"arc_mm": 0.0, "row_mm": 0.0, "progress": None, "scanned_mm": None}
        arc = getattr(self, "_scan_arc", None) or []
        state = getattr(self, "_last_scan_state", None) or []
        row = int(state[1]) if len(state) > 1 else 0
        rows = int(state[2]) if len(state) > 2 else 0
        # 291 은 끝낸 줄 수라 마지막 줄을 끝내면 줄 수와 같아진다 — 그대로 곱하면 위
        # 끝보다 한 줄 위(y 229 / 구역 200)가 나갔다(Q-48 ③). 끝 줄에 묶는다.
        heights = getattr(self, "_robot_row_heights", None)
        if heights:
            row_mm = heights[min(max(row, 0), len(heights) - 1)]
        else:
            if rows > 0:
                row = min(row, rows - 1)
            # 296 은 0.1 mm 단위다(2026-10-06 — 정수 mm 면 29.6 이 30 이 되어 줄마다
            # 0.4 mm 씩 위로 밀렸다).
            row_mm = row * self._row_pitch_01mm(state) / 10.0
        return {
            "arc_mm": (arc[0] / 10.0 / self._surface_scale()) if arc else 0.0,
            "row_mm": row_mm,
            # 290~299 의 9번째(298)가 진행률이다. 예전엔 8번째(297, 스캔한 경로
            # 0.1 단위)를 읽어 1 m 만 가도 100 이 됐다(ERUT Q-02, 2026-10-02).
            "progress": int(state[8]) if len(state) > 8 else None,
            "scanned_mm": float(arc[1]) / self._surface_scale() if len(arc) > 1 and arc[1] > 0 else None,
        }

    #: 이번 play 에서 로봇이 3점 측정·원점 복귀를 시작했다는 표시(290 = 2, 3).
    _CONTACT_ARM_STATES = frozenset({2, 3})
    #: 3점 측정 중 상태(290) — 측정 · 원점으로 붙는 중 3, 차량 고정 기다림 14.
    _PROBE_PHASE_STATES = frozenset({3, 14})
    #: probe_result(300~305)의 측정 횟수(304) 자리.
    _PROBE_COUNT_INDEX = 4
    #: 이만큼 잰 뒤부터 물을 켠다 — 측정 순서가 가운데 → 오른쪽 → 왼쪽이라 3 = 왼쪽(원점)까지 잰 때다. 왼쪽을 잰
    #: 바로 뒤 원점 앞으로 물러서며 물을 켜고, 원점에 다시 붙어 남은 리드 시간만 기다린다(2026-12-17 사용자 —
    #: 12-16 에는 오른쪽 = 2 부터 켰다).
    WATER_FROM_PROBE_COUNT = 3
    #: scan_arc(286~289) 안의 눌림 상태(288) 자리와, 줄 바꿈으로 벽에서 물러선 동안의 값(dus7_up, 2026-12-17).
    _PRESS_STATE_INDEX = 2
    _PRESS_WATER_OFF = 4

    def _water_off_for_row(self) -> bool:
        """줄 바꿈으로 벽에서 물러서 있는가(290 = 6 · 288 = 4) — 그동안 물을 끈다(2026-12-17 사용자).

        로봇은 물러서기 직전에 288 = 4, 오른 뒤 다시 붙기 직전에 0 을 쓴다. 다시 붙는 동안 물이 오고(관이 차 있어
        리드 시간이 짧다 — ERUT), 줄 출발 전 눌림 자리 잡기를 마치면 스캔한다.
        """
        arc = getattr(self, "_scan_arc", None) or []
        state = list(getattr(self, "_last_scan_state", None) or [0])
        return (len(arc) > self._PRESS_STATE_INDEX and int(arc[self._PRESS_STATE_INDEX]) == self._PRESS_WATER_OFF
                and int(state[0]) == self._SCAN_STATE_SCANNING)

    def _track_erut_contact(self, values: list) -> None:
        """탐촉자 접촉을 ERUT 에 알린다 — ERUT 가 이것으로 물을 켜고 끈다.

        로봇은 태스크를 멈춰도 290 에 마지막 상태(원점 대기·적심·스캔)를 들고
        있다. 그대로 믿으면 abort 뒤 다음 구역의 start 를 받자마자, 팔이 펴지기도
        전에 attached 가 나가 물이 켜졌다(ERUT Q-18, 2026-10-06). 그래서 RCS 가
        로봇을 출발시킨 뒤 이번 play 에서 3점 측정·원점 복귀(2·3)를 본 다음에만
        접촉으로 친다. 멈추면(정지·abort·장애) 다시 막는다.
        """
        if not values:
            return
        self._last_scan_state = list(values)
        state = int(values[0])
        if (state in self._CONTACT_ARM_STATES
                and getattr(self, "_robot_task_state", 0) == self._TASK_STATE_RUNNING):
            self._contact_armed = True
        # 물은 3점 측정의 왼쪽(세 번째 — 원점)을 잰 뒤 물러설 때부터 켠다(2026-12-17) — 원점에 다시 붙는 동안 물이
        # 오고, 남은 리드 시간만 기다린다. 마킹 태스크도 3점을 재지만 물은 켜지 않는다. 줄 바꿈으로 벽에서
        # 물러선 동안(288 = 4)은 끈다.
        probes = list(getattr(self, "_probe_result", None) or [])
        count = int(probes[self._PROBE_COUNT_INDEX]) if len(probes) > self._PROBE_COUNT_INDEX else 0
        probing_wet = (state in self._PROBE_PHASE_STATES and count >= self.WATER_FROM_PROBE_COUNT
                       and not self.mark_runner.running)
        attached = (getattr(self, "_contact_armed", False) and (state in self._CONTACT_STATES or probing_wet)
                    and not self._water_off_for_row())
        self.erut_session.set_contact(attached)

    def _drop_erut_job(self) -> None:
        """준비해 둔(또는 장애로 실패한) ERUT 구간을 접는다. 홈으로는 안 보낸다."""
        self._origin_waiting = False
        self.sequencer.stop()

    def _erut_at_home(self) -> bool | None:
        """ERUT 에 home 으로 알려도 되는가 — 접혀 있고 **쉬고 있을 때만**.

        홈 플래그(276) 하나만 믿으면 안 된다(ERUT Q-01·Q-05, 2026-10-02):
        스캔 중 탐촉자가 붙어 있는데도 home 이 나갔고, abort 뒤 홈으로 접는
        중인데도 query 에 home 이 나갔다(플래그가 내려가기 전 0.5초). 그래서
        아래 중 하나라도 맞으면 deployed 다(접는 중 포함 deployed — 탭2 14행).
          * 홈 플래그가 1 이 아니다
          * 로봇 태스크가 실행 중이거나 일시정지다 — 팔이 움직이거나 벽 앞이다
          * 탐촉자가 붙어 있다(evt/contact attached)
          * 홈으로 보내 놓고 아직 닿은 걸 못 봤다
        """
        if self._arm_on_rest() and not getattr(self, "_home_move_pending", False):
            # 받침대 위도 이동 안전 자세다(2026-11-26) — 차량이 그 자세로 이동한다.
            return True
        at_home = getattr(self, "_robot_at_home", None)
        if at_home is not True:
            return at_home
        if self._robot_task_running():
            return False
        if getattr(self.erut_session, "_contact", None):
            return False
        if getattr(self, "_home_move_pending", False):
            return False
        return True

    #: 리프트를 0 mm 로 내리는 미뤄 둔 이동의 이름 — ERUT 정지(abort)와 리셋이 겹쳐도 한 번만 보낸다.
    LIFT_ZERO_AFTER_STOP = "정지 뒤 리프트 0 mm"
    LIFT_ZERO_AFTER_RESET = "리셋 뒤 리프트 0 mm"

    def _home_after_reset(self, codes: list) -> None:
        """ERUT 장애 해제(req/reset)로 장애가 풀리면 펴져 있는 팔을 스스로 홈으로 거두고 리프트를 0 mm 로 내린다.

        화면 「알람 리셋」은 알람만 푼다 — 팔 · 리프트를 움직이지 않는다(2026-12-10 사용자 결정, 아래 첫 줄).
        리프트 0 mm 는 규격에 없다 — ERUT 정지(abort)와 같게 사용자가 정했다(2026-12-10). 팔이 홈에 선 뒤 내린다.

        쉬는 동안(idle)에는 팔을 접어 둔다는 규칙(if-0.5/0.6 탭2 30행)을
        비상정지·장애 뒤에도 지키려는 것이다 — 그때는 하던 구간이 끝난 것으로
        처리돼 팔이 벽 앞에 그대로 남는다. 규격도 초기화 때 장치가 스스로 하는
        복구 동작(원점 복귀 등)을 허용한다(탭4 reset). 사람이 가까이 있으면
        차량 라이다가 막아 로봇이 움직이지 못한다.

        안 하는 때: 이어 갈 작업을 멈춰 둔 채다(일시정지는 제자리 — 이어 가려면
        그 자리를 지켜야 한다) · 작업이나 로봇 태스크가 돌고 있다 · 로봇과 연결이 없다.
        이미 홈이면 팔은 그대로 두고 리프트만 내린다.
        """
        if getattr(self, "_alarm_reset_only", False):
            return
        if self.erut_session.home_state() == "home":
            self._lower_lift_after_reset()
            return
        recovery = getattr(self, "robot_recovery", None)
        if recovery is not None and recovery.active:
            # 로봇 알람을 푸는 중이다(전원 ON · 브레이크 해제) — RUNNING 이 된 뒤 거둔다.
            self._fold_after_recovery = list(codes)
            return
        if not getattr(self, "_robot_link_up", False):
            self.main_screen.show_activity(
                "초기화했지만 로봇과 연결이 없어 팔을 홈으로 거두지 못했습니다.")
            return
        if not self._can_fold():
            return
        what = f"({', '.join(codes)}) " if codes else ""
        self.main_screen.show_activity(f"초기화{what}— 펴져 있는 팔을 홈으로 거둡니다.")
        self._send_home()
        self._lower_lift_after_reset()

    def _lower_lift_after_reset(self) -> None:
        """ERUT 장애 해제(reset) — 팔이 홈에 선 뒤 리프트를 0 mm 로(ERUT 정지와 같다). 이미 0 이거나 내리는 중이면 그만둔다.

        자동 모드에서 차량이 HOLD 가 아니면(아웃트리거만 내려감) 리프트는 거절된다 — 그때는 리프트 쪽이 E2001 로
        조치(조작반 수동 → 리프트 내림 → 자동)를 알린다.
        """
        if not self._can_fold() or self.lift.position <= self.DRIVE_TOLERANCE_MM:
            return
        if self.lift.moving and abs(self.lift.target) <= self.DRIVE_TOLERANCE_MM:
            return                                   # 정지(abort)가 이미 내리는 중
        if any(label in (self.LIFT_ZERO_AFTER_STOP, self.LIFT_ZERO_AFTER_RESET)
               for label, _run, _kind in self._pending_motions):
            return                                   # 정지(abort)가 이미 기다리게 걸었다
        self._auto_home_sent = True                  # 홈은 보냈다 — 기다리는 동안 또 보내지 않는다
        self.main_screen.show_activity("초기화 — 로봇이 홈에 들어간 뒤 리프트를 0 mm 로 내립니다.")
        self._defer_until_robot_idle(
            self.LIFT_ZERO_AFTER_RESET, lambda: self.lift.move_to(0.0, " mm", label="리셋 뒤 0 mm"))

    def _can_fold(self) -> bool:
        """초기화로 팔을 거둘 수 있는가 — 돌거나 멈춰 둔 작업이 없고 로봇과 붙어 있다.

        일시정지는 제자리(이어 가려면 그 자리를 지켜야 한다), 작업 중이면 그
        작업이 팔을 쓴다 — 둘 다 reset 은 200 으로 아무것도 안 한다(if-0.8 탭9).
        """
        if (self.sequencer.state is SequencerState.PAUSED
                or getattr(self.erut_session, "_paused_work", "")):
            return False
        if self._job_running() or self._robot_task_running():
            return False
        return bool(getattr(self, "_robot_link_up", False))

    def _refuse_home(self, why: str) -> None:
        """로봇 홈을 보내지 않는다 — 팝업 · 알림, ERUT 홈 요청이 기다리고 있으면 바로 실패로 끝낸다(2026-12-14 —
        예전에는 HOME_TIMEOUT 120 초를 기다려 까닭 없이 실패를 냈다)."""
        self._drop_park_retry()
        self._popup_refusal("로봇 홈 거절", why)
        self.cobot_manual_screen.activity_label.setText(why)
        if getattr(self.erut_session, "_home_req_id", ""):
            self.erut_session.finish_home(False, why)
        self._wrapup_robot_failed("home", f"로봇 홈 거절 — {why}")

    def _send_home_for_erut(self) -> None:
        """ERUT 홈 요청(이동 안전 자세로 거두기) — 보내고, 로봇이 실제로 홈에 닿으면 완료를 낸다.

        팔이 받침대 위(파킹)면 그 자세가 이동 안전 자세라 그대로 끝낸다(2026-12-01 — 예전에는 받침대에서
        홈으로 되돌렸다). 홈은 스캔 전에만 필요하다 — 스캔 시작 때 RCS 가 스스로 되돌린다.
        """
        self._erut_home_armed = False
        if self._arm_on_rest():
            # ERUT home = 이동 안전 자세 — 받침대 위(파킹)가 그 자세다(2026-12-01). 되돌리지 않고 바로 끝낸다.
            self.main_screen.show_activity("ERUT 홈 요청 — 팔이 받침대 위(파킹, 이동 안전 자세)라 그대로 둡니다.")
            self.erut_session.finish_home(True)
            return
        self._send_home()

    # ---- 작업 끝 정리 (ERUT initialize, 2026-12-16) ---------------------------------------------------
    def _forget_erut_work(self) -> None:
        """ERUT initialize 를 마쳤다 — 끝낸 구역 표시 · 차량 위치를 비운다(원점 · 마지막 작업은 세션이 비웠다)."""
        # 화면의 차량을 원점(0)에 둔다(2026-12-30 사용자) — 원점을 비워 마지막 구역의 위치는 뜻이 없다. 실제 차량은
        # 움직이지 않는다. 다음 작업은 calibrate(QR 정렬)부터라 그때 다시 0 으로 잡는다.
        self.amr.reset_all(0.0)
        self._erut_done_sections = set()
        self._erut_done_zones = set()
        self._local_origin_known = False
        self._erut_layout_plan = None
        self._layout_zone_id = None
        self.sequencer.label_override = None
        self.main_screen.orbit_view.clear_sections()
        self._show_erut_layout()               # 받아 둔 구역 배치는 남는다 — 브릿지가 빈 목록으로 지운다

    def _wrapup_active(self) -> bool:
        wrapup = getattr(self, "wrapup", None)
        return bool(wrapup is not None and wrapup.active)

    def _start_wrapup_for_erut(self) -> None:
        """ERUT 작업 완료 — 아웃트리거 확인 → 로봇 홈 → 리프트 0 → 파킹 → 아웃트리거 올림(WrapUpSequence)."""
        wrapup = getattr(self, "wrapup", None)
        if wrapup is None:
            self.erut_session.finish_initialize(False, "차량 연결 준비 전이라 작업 끝 정리를 할 수 없습니다")
            return
        if not wrapup.start():
            self.erut_session.finish_initialize(False, "이미 작업 끝 정리를 하는 중입니다")

    def _stop_wrapup(self, robot: bool = True) -> None:
        """작업 끝 정리를 멈춘다 — 이 순서가 움직이던 리프트 · 아웃트리거는 세운다. 홈 · 파킹 단계면 로봇도 세운다
        (robot False 면 부른 쪽이 이미 세운다 — ERUT abort · RCS 정지)."""
        if not self._wrapup_active():
            return
        step = self.wrapup.cancel()
        if step in ("home", "park"):
            self._forget_rest()
            self._normal_waiters = []
            self._secure_seq = getattr(self, "_secure_seq", 0) + 1
            if robot:
                self._stop_robot_scan()

    def _at_initial_position(self) -> bool:
        """이미 처음 자리인가(if-0.17 initialize 200) — 팔이 받침대 위 · 리프트 0 · 아웃트리거 올림(차량이 있으면)."""
        if not self._arm_on_rest() or self.lift.position > self.REST_LIFT_TOLERANCE_MM:
            return False
        if self.amr.active == "vehicle":
            return (self.vehicle.last_status or {}).get("hold") == "RELEASE"
        return True

    def _pause_wrapup(self) -> None:
        """거두기 일시정지(if-0.17) — 그 자리에 선다. 홈 이동은 세우고(재개 때 다시 보낸다), 파킹 태스크는 29999
        pause(재개 때 play), 리프트 0 은 WrapUpSequence 가 세운다. 아웃트리거는 PLC 가 마저 한다."""
        if not self._wrapup_active():
            return
        step = self.wrapup.pause()
        if step == "home":
            self._normal_waiters = []
            self._secure_seq = getattr(self, "_secure_seq", 0) + 1
            self._cancel_home_wait()
            self._stop_robot_scan()
        elif step == "park" and self._robot_task_running():
            self._wrapup_park_paused = True
            self.ros_status.call_command("remote_control_on")
            self.ros_status.call_command("pause")

    def _resume_wrapup(self) -> None:
        if not self._wrapup_active():
            return
        step = self.wrapup.resume()
        if step == "park" and getattr(self, "_wrapup_park_paused", False):
            self._wrapup_park_paused = False
            self.ros_status.call_command("remote_control_on")
            self.ros_status.call_command("play")
        self._run_pending_motions()

    def _pause_zone_finish(self) -> None:
        """구역 마감 중 일시정지(Q-62) — 스캔은 끝났고 로봇이 홈으로 접는 중(스캔 태스크 끝부분)이거나 마지막 높이
        구간의 리프트 0 이다. 로봇 태스크는 29999 pause 로, 리프트는 그 자리에 세운다. 완료는 재개 뒤에 낸다."""
        self._finish_robot_paused = False
        self._finish_lift_target = None
        if self._robot_task_running():
            self._finish_robot_paused = True
            self.ros_status.call_command("remote_control_on")
            self.ros_status.call_command("pause")
            self.main_screen.show_activity("일시정지 — 홈으로 접던 로봇을 그 자리에 세웠습니다(재개하면 잇습니다).")
        if self.lift.moving:
            self._finish_lift_target = self.lift.target
            self.lift.pause()
            self.main_screen.show_activity("일시정지 — 0 mm 로 내리던 리프트를 그 자리에 세웠습니다.")

    def _resume_zone_finish(self) -> None:
        if getattr(self, "_finish_robot_paused", False):
            self._finish_robot_paused = False
            self.ros_status.call_command("remote_control_on")
            self.ros_status.call_command("play")
        target = getattr(self, "_finish_lift_target", None)
        if target is not None:
            self._finish_lift_target = None
            self.lift.move_to(target, " mm", label="마지막 높이 구간 뒤 0 mm")
        self._run_pending_motions()

    def _wrapup_robot_failed(self, step: str, text: str) -> None:
        """홈 · 파킹이 거절 · 실패했다 — 작업 끝 정리가 그 단계를 기다리고 있으면 실패로 끝낸다."""
        if self._wrapup_active() and self.wrapup.step == step:
            self.wrapup.fail(text)

    def _on_wrapup_finished(self, ok: bool, reason: str) -> None:
        step = self.wrapup.failed_step
        code = "E2002" if step in ("home", "park") else "E2001"
        if not ok:
            self._popup_refusal("작업 끝 정리 실패", reason)
        self.erut_session.finish_initialize(ok, reason, code)

    def _clear_home_pending_on_failure(self, name: str, ok: bool, message: str) -> None:
        """홈 명령의 결과. 받았으면 그때부터 도착을 살피고, 거절되면 E2002."""
        if name != "home" or not getattr(self, "_home_move_pending", False):
            return
        if ok:
            self._home_acked_at = time.monotonic()
            return
        self._home_move_pending = False
        if getattr(self, "_home_watch_timer", None) is not None:
            self._home_watch_timer.stop()
        if self.OFF_PATH_MARK in str(message):
            self._popup_refusal("로봇 홈 거절", str(message))
        self._raise_home_failed(f"로봇이 홈 명령을 거절했습니다 — {message}")
        self.erut_session.refresh_status()

    def _on_home_command_result(self, name: str, ok: bool, message: str) -> None:
        """노드가 홈 스크립트를 받았다. 그 뒤로 홈 플래그가 서면 도착이다.

        노드는 홈 이동을 보내기 **전에** 276 을 0 으로 내리므로, 이 응답 뒤에
        보는 1 은 새로 도착한 것이다(이미 홈에 있어도 한 번 내렸다 올린다).
        """
        if name != "home" or not getattr(self.erut_session, "_home_req_id", ""):
            return
        if not ok:
            self.erut_session.finish_home(False, message)
            return
        self._erut_home_armed = True
        if getattr(self, "_robot_at_home", False) and not self._robot_task_running():
            _call_later(self, 1500, self._check_erut_home)

    def _check_erut_home(self) -> None:
        if getattr(self, "_erut_home_armed", False) and getattr(self, "_robot_at_home", False):
            self._erut_home_armed = False
            self.erut_session.home_arrived()

    def _start_mark_task(self) -> None:
        """마킹 태스크로 바꿔 끼우고 튼다.

        스캔 때처럼 원격 제어를 켜고 세운 뒤, 29999 `task -p` 로 마킹
        태스크를 불러와 play 한다. 다 끝나면 MarkRunner 가 스캔 태스크를
        다시 불러 둔다. 팔이 받침대 길에 있으면 먼저 되돌린 뒤 튼다(2026-11-26).
        """
        self._start_secure_waiting = False
        if self._hold_robot_start("start_mark_task"):
            return
        # 마킹 태스크도 차량 고정(309)을 기다린다 — 자동 모드면 RCS 가 먼저 고정한다(2026-12-14).
        if self._secure_vehicle_then("마킹 시작", self._start_mark_task):
            self._start_secure_waiting = True
            return
        if self._arm_on_park_path():
            self._defer_until_robot_idle("마킹 시작", self._start_mark_task, kind="robot")
            return
        # v7 — 리프트가 실제로 선 높이에서 플랜지 Z 를 다시 셈해 보낸다(스캔과 같다). 못 닿으면 틀지 않는다.
        if self._uses_start_z() and getattr(self, "_start_z_zone", None) and not self._confirm_start_z():
            return
        self.ros_status.call_command("remote_control_on")
        self.ros_status.call_command("stop")
        # 마킹은 시작 자세 높이 그대로 한다 — 스캔 때 들어 둔 팔 높이(358)를 지운다.
        self._send_scan_z_offset(0)
        # 노드의 start_mark_task 가 마킹 태스크를 불러와 틀고 실제로 도는지까지 본다(2026-12-03).
        self._scan_task_loaded = False
        self._schedule_play("start_mark_task")

    def _stop_inspection(self) -> None:
        """주요 제어의 '정지' 버튼. 화면 시뮬레이터와 실제 순회·로봇을 모두 멈춘다.

        시뮬레이터는 데모 사이클(장비 없이 화면만 도는 경로)이고 순회는
        실제 MQTT/ERUT 작업이다 — 둘 중 어느 쪽이 돌고 있어도 이 하나로
        정지된다. `sequencer.stop()`이 `robot_stop_requested`를 내보내
        `_stop_robot_scan()`까지 이어지므로 로봇도 같이 선다.
        """
        # 작업이 없으면 시퀀서 정지는 로봇까지 내려가지 않는다(계획이 없으면 아무것도 안 함) — 홈 · 받침대
        # 태스크만 돌고 있어도 로봇을 세운다(2026-12-14 현장: 정지를 눌러도 되돌리기 태스크가 그대로 돌았다).
        robot_only = (not self._job_running()
                      and (self._robot_task_running() or getattr(self, "_unpark_sent", False)
                           or getattr(self, "_rest_sent", False) or getattr(self, "_home_move_pending", False)
                           or getattr(self, "_attach_pending", False)))
        self._stop_job_locally()
        if robot_only:
            self._stop_robot_scan()
            self._unpark_sent = False
            self._unpark_task_seen = False
            self._cancel_home_wait()
            self.main_screen.show_activity("정지 — 로봇 태스크를 멈췄습니다." + self._park_resume_hint())

    def _job_running(self) -> bool:
        """순회나 마킹이 돌고 있는가(일시정지 포함)."""
        return (self.sequencer.state not in (
            SequencerState.IDLE, SequencerState.DONE, SequencerState.STOPPED)
            or self.mark_runner.running)

    def _stop_job_locally(self, error: dict | None = None) -> None:
        """작업자가 RCS 에서 작업을 끊는다(정지 버튼·홈 이동).

        순회·마킹·더미 장비를 모두 멈추고, 걸려 있던 play 도 취소한다.
        ERUT 가 시킨 작업이었으면 **ERUT 에 실패로 알린다** — 안 알리면
        ERUT 는 오지 않을 complete 를 계속 기다린다(규격 탭2).
        """
        self._drop_robot_starts()
        self._zone_finish = None
        self._drop_park_retry()                    # 이어 하려던 홈 · 파킹도 버린다
        self._stop_wrapup(robot=False)         # 작업 끝 정리 — ERUT 에는 아래 interrupt_active_job 이 실패로 알린다
        self._pending_motions.clear()          # 미뤄 둔 차량·리프트 이동도 버린다
        self._paused_motions = []              # 일시정지로 세워 둔 이동의 목표도 버린다
        self._new_drive_generation()           # 걸어 둔 주행 준비(리프트 0 · FINISH · 파킹 뒤 주행)도 버린다
        self._auto_home_sent = False
        self._forget_rest()                    # 파킹을 기다리던 표시도 — 다음 주행 때 다시 보낸다
        self._motion_wait_timer.stop()
        if self._job_running():
            self._zero_scan_outputs("RCS 정지")
        # 캘리브레이션 중이면 차량만 세우고 접는다(ERUT calibrate 는 아래에서 실패로 알린다).
        if self._calibration_in_progress():
            self._cancel_measured_lap()
            self._calibration_lap = None
            self.main_screen.set_pause_override(None)
        self._end_local_calibration("정지")
        self.simulator.stop_cycle()
        self.sequencer.stop()
        # 찍은 점까지는 완료에 싣는다 — 접기 전에 받아 둔다.
        mark_progress = self.mark_runner.progress() if self.mark_runner.running else None
        self.mark_runner.cancel()
        self._normal_waiters = []              # 로봇 정상 모드를 기다리던 태스크(홈 · 파킹)도 버린다
        for adapter in (self.lift, self.amr, self.outrigger, self.retractor, self._vehicle_finish):
            adapter.cancel()
        self._origin_waiting = False
        self.erut_session.interrupt_active_job(error=error, mark_progress=mark_progress)

    def _on_stop_fault(self, reason: str) -> None:
        """멈춤 장애(stop · estop)가 났다 — 움직이던 차량 · 리프트도 세우고, 예약해 둔 일을 모두 버린다(2026-12-22).

        로봇 정지와 ERUT 통보(evt/error · complete 5xx)는 세션이 이미 했다. 예전에는 로봇만 세워, 달리던 차량과
        오르내리던 리프트는 가던 곳까지 갔고 세이프가드 재설정을 기다리던 출발은 남아 있었다.
        작업과 상관없이 기다리던 홈(「로봇 홈」 등)은 그대로 둔다.
        """
        self._drop_robot_starts()
        self._zone_finish = None
        self._normal_waiters = [w for w in getattr(self, "_normal_waiters", None) or [] if not w[4]]
        self._stop_wrapup(robot=False)
        self._pending_motions.clear()
        self._paused_motions = []
        self._new_drive_generation()
        self._auto_home_sent = False
        self._motion_wait_timer.stop()
        if getattr(self, "_calibration_lap", None) and not getattr(self, "_local_calibration", False):
            self._cancel_measured_lap()
            self._calibration_lap = None
            self.main_screen.set_pause_override(None)
        self._end_local_calibration(reason)
        moving = [m for m in (self.amr, self.lift, self.outrigger, self.retractor, self._vehicle_finish) if m.moving]
        for motion in moving:
            motion.cancel()
        if any(m in moving for m in (self.amr, self.lift)):
            self.main_screen.show_activity(f"장애로 움직이던 차량 · 리프트를 세웠습니다 — {reason}")

    def _robot_busy(self) -> bool:
        """로봇이 동작 중인가 — 이때는 홈 명령을 거절한다.

        둘 중 하나면 동작 중으로 본다.
          * RCS 작업이 도는 중 (스캔 순회·마킹, 일시정지 포함)
          * 로봇 태스크가 실행 중·일시정지 (레지스터 500 == 1, 2) — 프로브·원점 대기·
            ㄹ자·마킹 어느 단계든, 펜던트에서 직접 튼 경우도 여기 걸린다.
        """
        return self._job_running() or self._robot_task_running()

    def _request_home(self) -> None:
        """RCS 의 '로봇 홈' — 로봇이 쉬고 있을 때만 홈으로 보낸다.

        스캔·프로브·마킹 등 **로봇이 동작 중이면 보내지 않고** 로그에만
        "현재 로봇이 동작 중이므로 홈 이동이 불가합니다." 를 남긴다(팝업
        없음). 작업 도중 홈으로 가면 그 작업이 깨지므로, 먼저 '정지'로
        멈춘 뒤 누른다. ERUT 에서 온 홈 요청은 세션이 같은 문장으로 409
        응답한다(규격 20260914 탭4 E-1).
        """
        self._drop_park_retry()                    # 앞서 기다리던 파킹 대신 홈으로 간다
        if self._stop_paused_park_then("로봇 홈", self._request_home):
            return
        if self._robot_busy():
            text = HOME_BUSY_TEXT
            if getattr(self, "_unpark_sent", False) and not self._vehicle_secured():
                # 되돌리기 태스크가 309 를 기다리며 서 있다 — 「동작 중」만으로는 까닭을 모른다(2026-12-14).
                text = (f"받침대 되돌리기 태스크가 차량 고정 확인(309)을 기다리는 중입니다 — "
                        f"{self._vehicle_unsecured_reason()}. 「정지」로 멈춘 뒤 차량을 고정하고 다시 누르세요.")
            self.main_screen.show_activity(f"홈 이동 거절 — {text}")
            self.cobot_manual_screen.activity_label.setText(text)
            return
        self._send_home()

    # ---- 차량을 RCS 가 스스로 고정한다(2026-12-09) ----------------------------------------
    def _vehicle_needs_hold(self) -> bool:
        """실제 차량 · 자동 모드인데 고정이 아닌가 — 로봇이 309 를 기다리는 동작 전에 본다.

        아웃트리거가 내려가 차량이 서 있으면(STOP · HOLD) 고정이다(2026-12-15) — 예전에는 HOLD 가 아니면 거리 0
        작업을 걸었고, 아웃트리거가 내려간 STOP 이면 그 작업이 아웃트리거를 풀었다 다시 내렸다(현장에서 HOLD 까지
        못 가 로봇이 출발하지 못함). 자동 리프트는 따로 HOLD 를 만든다(VehicleLiftAdapter).
        """
        if self.amr.active != "vehicle" or self.vehicle.plc_mode != 2:
            return False
        return not vehicle_fixed(self.vehicle.last_status or {})

    def _secure_vehicle_then(self, label: str, then) -> bool:
        """차량이 HOLD 가 아니면 거리 0 작업으로 고정한 뒤 then(). 고정이 필요 없으면 False(then 은 부르지 않는다).

        로봇은 받침대 되돌리기 · 스캔 시작에서 차량 고정 확인(309)을 기다린다 — 예전에는 RCS 가 고정을 하지 않고
        기다리기만 해, 캘리브레이션(QR 정렬) 뒤처럼 차량이 풀린 채면 로봇이 309 를 못 받고 멈췄다.
        """
        if not self._vehicle_needs_hold():
            return False
        self._after_secured(then)
        if self.outrigger.moving:
            return True
        status = self.vehicle.last_status
        self.main_screen.show_activity(
            f"{label} 전에 차량을 고정합니다.")
        self.outrigger.move_to(1, " 고정", label=f"{label} 전 고정")
        return True

    def _after_secured(self, then) -> None:
        """고정이 끝나면 then() 을 한 번 — 고정이 실패하거나 그 사이 정지했으면 버린다(늦게 온 다른 고정 도착에
        엉뚱하게 홈 · 스캔이 걸리지 않게)."""
        self._secure_seq = getattr(self, "_secure_seq", 0) + 1
        token = self._secure_seq
        motion = self.outrigger

        def unhook() -> None:
            for signal, slot in ((motion.arrived, done), (motion.problem, failed)):
                try:
                    signal.disconnect(slot)
                except TypeError:
                    pass

        def done(*_args) -> None:
            unhook()
            if token == getattr(self, "_secure_seq", 0):
                then()

        def failed(*_args) -> None:
            unhook()

        motion.arrived.connect(done)
        motion.problem.connect(failed)

    # ---- 로봇 태스크 관문 — 아웃트리거 고정 → 로봇 정상 모드 → 보낸다(2026-12-14) -------------------------
    #: 로봇 태스크(홈 · 파킹)를 보내기 전에 로봇이 정상(안전 모드 1 · 2)이 되기를 기다리는 한도 [ms] — 아웃트리거가
    #: 고정된 뒤 PLC 가 세이프가드 재설정(CI4 · CI5)을 넣기까지 · 로봇 리셋(전원 ON · 브레이크 해제)이 끝나기까지.
    ROBOT_NORMAL_WAIT_MS = 60_000
    SAFETY_MODE_NAMES = {3: "보호정지", 4: "복구 모드(관절 한계 밖)", 5: "세이프가드 정지", 6: "시스템 비상정지",
                         7: "로봇 비상정지", 8: "안전 위반", 9: "안전 고장", 12: "자동 모드 세이프가드 정지",
                         13: "3위치 스위치 정지"}

    def _on_robot_safety_mode(self, code: int) -> None:
        self._robot_safety_mode = None if int(code) < 0 else int(code)
        if self._robot_safety_mode == 3:
            self._collision_seen = True            # 충돌 정지 — 로봇이 정상으로 돌아올 때까지 기억한다
        self._kick_robot_normal_waiters()

    def _on_robot_mode(self, code: int, _name: str = "") -> None:
        self._robot_mode_code = None if int(code) < 0 else int(code)
        self._note_arm_modes()
        self._kick_robot_normal_waiters()

    def _on_primary_robot_mode(self, code: int) -> None:
        """30001 robot_mode — 레지스터 66 로봇 모드와 맞대어 본다(2026-12-18)."""
        self._robot_mode_primary = None if int(code) < 0 else int(code)
        self._note_arm_modes()
        self._kick_robot_normal_waiters()

    #: 두 곳의 로봇 모드가 이만큼 다르게 이어져야 알린다 [ms] — 바뀌는 순간 한쪽이 먼저 읽히는 차이는 넘긴다.
    ARM_MODE_MISMATCH_MS = 1_000

    def _arm_modes(self) -> tuple[int | None, int | None]:
        return getattr(self, "_robot_mode_code", None), getattr(self, "_robot_mode_primary", None)

    def _note_arm_modes(self) -> None:
        """로봇 모드를 알림 · 기록에 남긴다(2026-12-18) — 두 곳이 1 초 넘게 다르면 둘 다, 같은 값으로 RUNNING 에서
        IDLE · POWER_OFF 로 떨어지면 그것도. 세이프가드 뒤 「브레이크 잠김」 판단의 근거를 나중에 가릴 수 있게."""
        from smr_operator_ui.robot_boot import MODE_IDLE, MODE_POWER_OFF, MODE_RUNNING, arm_mode, arm_modes_text

        register, primary = self._arm_modes()
        agreed = arm_mode(register, primary) if primary is not None else None
        before = getattr(self, "_arm_mode_agreed", None)
        if agreed is not None:
            self._arm_mode_agreed = agreed
            if before == MODE_RUNNING and agreed in (MODE_IDLE, MODE_POWER_OFF):
                self.main_screen.show_activity(
                    f"로봇 팔이 {'브레이크 잠김' if agreed == MODE_IDLE else '전원 꺼짐'}으로 바뀌었습니다 — "
                    f"{arm_modes_text(register, primary)}.")
        self._arm_mismatch_seq = getattr(self, "_arm_mismatch_seq", 0) + 1
        token = self._arm_mismatch_seq
        if agreed is None and register is not None and primary is not None:
            _call_later(self, self.ARM_MODE_MISMATCH_MS, lambda: self._report_arm_mismatch(token))
        elif getattr(self, "_arm_mismatch_shown", False) and agreed is not None:
            self._arm_mismatch_shown = False
            self.main_screen.show_activity(f"로봇 모드가 다시 같습니다 — {arm_modes_text(register, primary)}.")

    def _report_arm_mismatch(self, token: int) -> None:
        from smr_operator_ui.robot_boot import arm_modes_differ, arm_modes_text

        if token != getattr(self, "_arm_mismatch_seq", 0) or not arm_modes_differ(*self._arm_modes()):
            return
        self._arm_mismatch_shown = True
        self.main_screen.show_activity(
            f"로봇 모드가 두 곳에서 다릅니다 — {arm_modes_text(*self._arm_modes())}. "
            "브레이크 잠김 · 전원 꺼짐으로 보지 않습니다.")

    def _robot_not_normal_reason(self) -> str:
        """로봇이 태스크를 받을 수 없는 까닭 — 비상정지 · 로봇 리셋 · 부팅 보조 중 · 안전 모드가 정상(1 · 2)이 아님.
        받을 수 있으면 "". 안전 모드를 아직 모르면 안전정지 표시로 본다(로봇 없이 도는 시험 · 오프라인)."""
        if getattr(self, "_robot_estop", False):
            return "로봇 컨트롤러 비상정지가 눌려 있습니다"
        recovery = getattr(self, "robot_recovery", None)
        if recovery is not None and recovery.active:
            return "로봇 리셋(알람 해제 · 전원 ON · 브레이크 해제) 중입니다"
        boot = getattr(self, "robot_boot", None)
        if boot is not None and boot.active:
            return "로봇 부팅 보조(전원 ON · 브레이크 해제) 중입니다"
        mode = getattr(self, "_robot_safety_mode", None)
        stopped = getattr(self, "_robot_safety_stop", False) if mode is None else mode not in (1, 2)
        if not stopped:
            # 안전 모드는 정상인데 팔 전원이 꺼졌거나 브레이크가 잠겼다 — 충돌 정지를 풀면 IDLE 로 남는다(2026-12-17).
            # 레지스터 66 과 30001 robot_mode 가 같을 때만 그렇게 본다(2026-12-18 — 66 만 보고 잠김으로 판단했다).
            from smr_operator_ui.robot_boot import MODE_IDLE, MODE_POWER_OFF, arm_mode, arm_modes_text
            arm = arm_mode(*self._arm_modes())
            if arm == MODE_IDLE:
                return (f"로봇 브레이크가 잠겨 있습니다({arm_modes_text(*self._arm_modes())}) — "
                        "「알람 리셋」으로 푸세요")
            if arm == MODE_POWER_OFF:
                return (f"로봇 팔 전원이 꺼져 있습니다({arm_modes_text(*self._arm_modes())}) — "
                        "「알람 리셋」으로 켜세요")
            return ""
        if mode is None or mode in (5, 12):
            return f"로봇 세이프가드 정지 중입니다 — {self._safeguard_text(self._safeguard_cause())}"
        return f"로봇 안전 모드가 {mode}({self.SAFETY_MODE_NAMES.get(mode, '정상 아님')})입니다 — 「알람 리셋」으로 푸세요"

    def _when_robot_normal(self, label: str, then, refuse) -> bool:
        """로봇이 정상이면 False(then 은 부르지 않는다 — 바로 보내면 된다). 아니면 정상이 되기를 기다렸다가 then() 을
        다시 부르고, ROBOT_NORMAL_WAIT_MS 안에 안 되면 refuse(까닭). 기다리기 시작했으면 True."""
        why = self._robot_not_normal_reason()
        if not why:
            return False
        waiters = getattr(self, "_normal_waiters", None)
        if waiters is None:
            waiters = self._normal_waiters = []
        if not any(item[1] == label for item in waiters):
            self._normal_seq = getattr(self, "_normal_seq", 0) + 1
            token = self._normal_seq
            # 작업 밖에서 건 것(ERUT 정지 뒤 홈 등)은 그사이 새 작업이 시작되면 버린다 — 정상이 된 순간 새 작업의
            # 스캔 태스크 대신 홈이 나가지 않게.
            waiters.append((token, label, then, refuse, self._job_running()))
            _call_later(self, self.ROBOT_NORMAL_WAIT_MS, lambda: self._robot_normal_wait_expired(token))
        self.main_screen.show_activity(f"{label} 대기 — {why}. 로봇이 정상 모드가 되면 보냅니다.")
        return True

    def _kick_robot_normal_waiters(self) -> None:
        """로봇이 정상이 됐으면 기다리던 태스크 · 출발을 보낸다."""
        if self._robot_not_normal_reason():
            if getattr(self, "_fixed_prep", None) is not None:
                self._release_idle_brakes()
            return
        if self._robot_mode_running():
            self._collision_seen = False
        waiters, self._normal_waiters = list(getattr(self, "_normal_waiters", None) or []), []
        for _token, label, then, _refuse, in_job in waiters:
            if not in_job and self._job_running():
                self.main_screen.show_activity(f"{label} 대기를 버립니다 — 그사이 새 작업이 시작됐습니다.")
                continue
            self.main_screen.show_activity(f"로봇이 정상 모드입니다 — {label}을(를) 보냅니다.")
            then()
        if getattr(self, "_play_after_safety", False):
            self._play_after_safety = False
            self._schedule_play()

    def _robot_mode_running(self) -> bool:
        from smr_operator_ui.robot_boot import MODE_RUNNING, arm_mode

        return arm_mode(*self._arm_modes()) == MODE_RUNNING

    def _robot_normal_wait_expired(self, token: int) -> None:
        waiters = getattr(self, "_normal_waiters", None) or []
        for item in waiters:
            if item[0] == token:
                waiters.remove(item)
                why = self._robot_not_normal_reason() or "까닭 모름"
                item[3](f"{item[1]} — {self.ROBOT_NORMAL_WAIT_MS // 1000}초 안에 로봇이 정상 모드가 되지 않아 "
                        f"보내지 않았습니다: {why}")
                return

    def _robot_task_vehicle_gate(self, label: str, retry, refuse) -> bool:
        """로봇 태스크 전 차량 — 로봇은 아웃트리거가 고정돼야 움직인다(자동 · 코봇 모드에서 PLC 가 그때만 세이프가드에
        전원을 넣고 재설정한다). 자동(2)이면 RCS 가 거리 0 작업으로 고정한 뒤 retry(), 코봇 수동(0)이면 알리고
        거절한다. 처리했으면 True. 실제 차량일 때만 — 차량 상태를 모르면 로봇 상태(세이프가드)로 가린다."""
        if self.amr.active != "vehicle":
            return False
        status = self.vehicle.last_status or {}
        if self.amr.moving or self.lift.moving or status.get("state") == "RUNNING":
            # 차량이 움직이는 중 — 고정 작업(거리 0)을 끼워 넣지 않는다. 로봇 상태(세이프가드)로 기다린다.
            return False
        if self._secure_vehicle_then(label, retry):
            return True
        hold = status.get("hold")
        if not hold or hold == "SET" or self.vehicle.plc_mode != 0:
            return False
        refuse(f"{label}은(는) 아웃트리거가 고정됐을 때만 합니다(지금 아웃트리거 {hold}) — 로봇은 아웃트리거가 고정돼야 움직입니다. 「코봇 수동」에서 수동 제어 화면 "
               "「전체 내리기 (고정)」(또는 차량 조작반)으로 아웃트리거를 내린 뒤 다시 누르세요")
        return True

    def _send_home(self) -> None:
        """홈 이동 자체는 노드가 한다: 태스크 정지 -> TCP -Z 로 물러남(홈보다
        뒤로는 안 감) -> 홈 높이로 상승 -> moveJ.

        현재 위치 표시는 영점으로 되돌린다. 태스크가 멈추면 로봇이 좌표를
        더 쓰지 않아 마지막 스캔 좌표가 그대로 남는데, 그걸 계속 그리면
        홈에 가 있는 로봇이 벽 위 어딘가에 있는 것처럼 보인다.
        """
        # 주행 수동(1)에서는 로봇을 움직이지 않는다(2026-12-09).
        why = self._robot_mode_blocker()
        if not why and self._arm_on_park_path():
            # 받침대 되돌리기는 차량 고정(309)을 기다린다 — 자동 모드면 RCS 가 먼저 고정한다(2026-12-09).
            if self._secure_vehicle_then("팔 받침대 되돌리기", self._send_home):
                return
            # 고정할 수 없으면(코봇 수동 · 더미 · 차량 오류 등) 태스크를 틀지 않는다(2026-12-14).
            why = self._unpark_vehicle_blocker()
        elif not why and self._robot_task_vehicle_gate("로봇 홈", self._send_home, self._refuse_home):
            return
        if why:
            self._refuse_home(why)
            return
        # 로봇이 정상(안전 모드 1 · 2)이 된 뒤에 보낸다 — PLC 재설정 · 로봇 리셋 중에 보내면 태스크가 거절된다.
        label = "팔 받침대 되돌리기" if self._arm_on_park_path() else "로봇 홈"
        if self._when_robot_normal(label, self._send_home, self._refuse_home):
            return
        # 팔이 받침대 길에 있으면 노드가 받침대 되돌리기 태스크를 돌린다(2026-11-26) — 끝나면 기다리는
        # 표시를 푼다(_finish_unpark). 관절값으로만 알아본 경우는 응답으로 안다.
        self._unpark_sent = self._arm_on_park_path()
        if self._unpark_sent:
            self._scan_task_loaded = False         # 되돌리기 태스크(<버전>_unpark)로 바꿔 끼운다
        self.main_screen.show_activity("로봇 팔을 받침대에서 들어 홈으로 되돌립니다." if self._unpark_sent
                                       else "로봇을 홈으로 보냅니다.")
        self._park_position()
        # 닿은 걸 볼 때까지 ERUT 에는 deployed(접는 중)로 낸다.
        self._home_move_pending = True
        self._home_pending_saw_low = not getattr(self, "_robot_at_home", False)
        self._home_sent_at = time.monotonic()
        self._home_acked_at = None
        if getattr(self, "_home_watch_timer", None) is None:
            self._home_watch_timer = QTimer(self)
            self._home_watch_timer.setInterval(self.HOME_WATCH_MS)
            self._home_watch_timer.timeout.connect(self._watch_home_fold)
        self._home_watch_timer.start()
        self.erut_session.refresh_status()
        self.ros_status.call_command("home")

    #: 접기를 살피는 주기 [ms].
    HOME_WATCH_MS = 500
    #: 홈 명령을 노드가 받은 뒤 이만큼 지나야 홈 플래그를 믿는다 [s] — 노드는
    #: 움직이기 전에 플래그를 내리는데 RCS 는 10 Hz 로 읽어 그 순간을 놓칠 수 있다.
    HOME_SETTLE_S = 1.0

    def _watch_home_fold(self) -> None:
        """보낸 홈 이동이 끝났는지 본다. 끝나면 「접는 중」을 풀고, 시간을 넘기면 E2002.

        예전에는 홈 플래그가 0 → 1 로 바뀌는 것만 도착으로 봤다. 이미 홈에 있던
        팔이면(일시정지 직후 abort 등) 그 변화를 못 봐 deployed 로 굳었다(ERUT
        Q-19, 2026-10-06 16:29). 이제는 노드가 명령을 받은 뒤 잠시 지나 홈 플래그가
        1 이고 태스크가 쉬고 팔이 서 있으면 도착이다.
        """
        if not getattr(self, "_home_move_pending", False):
            self._home_watch_timer.stop()
            return
        now = time.monotonic()
        acked = getattr(self, "_home_acked_at", None)
        if (acked is not None and now - acked >= self.HOME_SETTLE_S
                and getattr(self, "_robot_at_home", False)
                and not self._robot_task_running() and self._robot_still()):
            self._home_fold_done()
            return
        within_s = self._home_within_ms() / 1000.0
        unpark = getattr(self, "_unpark_sent", False)
        if unpark:
            within_s += self._unpark_extra_ms() / 1000.0     # 받침대에서 되돌리기는 더 오래 걸린다
        waited = now - getattr(self, "_home_sent_at", now)
        if within_s < waited < within_s * self.ARM_WAIT_LIMIT_TIMES and self._arm_on_its_way():
            return                                 # 아직 접는 중이다 — 멈추면 그때 실패로 낸다
        if waited > within_s:
            # 무엇에 실패했는지 그대로 적는다(2026-12-01 — 이동 안전 자세는 파킹, 홈은 스캔 전 자세다).
            self._raise_home_failed(
                f"{within_s:.0f}초 안에 팔을 받침대에서 홈으로 되돌리지 못했습니다(되돌리기는 차량 고정 확인 309 를 "
                "기다립니다)" if unpark else f"{within_s:.0f}초 안에 로봇을 홈으로 거두지 못했습니다")

    def _home_fold_done(self) -> None:
        self._home_move_pending = False
        if getattr(self, "_home_watch_timer", None) is not None:
            self._home_watch_timer.stop()
        if "E2002" in self.erut_session.error_codes():
            self.erut_session.clear_error("E2002")
        self.erut_session.refresh_status()
        self._finish_unpark()

    def _raise_home_failed(self, detail: str) -> None:
        """표준 장애 E2002 HOME_FAILED (if-0.8). home 이 되면 같은 code 로 풀린다.

        「아직 접는 중」 과 「접기가 멈춤」 을 ERUT 가 가릴 수 있게 한다. 초기화(reset)
        하면 다시 거둔다.
        """
        self._drop_park_retry()                    # 홈에 못 갔다 — 뒤이은 파킹도 하지 않는다
        if "E2002" in self.erut_session.error_codes():
            return
        self.main_screen.show_activity(f"E2002 HOME_FAILED — {detail}")
        self._add_alarm("E2002", f"홈 거두기 실패 — {detail}")
        self.erut_session.raise_error({
            "code": "E2002", "name": "HOME_FAILED", "level": "stop",
            "recovery": "reset_required", "detail": detail,
        })

    def _zero_scan_outputs(self, reason: str) -> None:
        """정지 · 초기화 — TPAC 에 내보내는 스캔 좌표를 0 으로 비우고 화면 점도 원점에 둔다.

        스캔 도중 로봇 태스크가 서면 280~287 에 마지막 스캔 좌표가 굳어 TPAC 에 그대로
        나갔다(2026-11-12). 다음 작업이 시작되면(로봇 진행 상태가 바뀌면) 저절로 풀린다.
        """
        self.screens["tpac_bridge"].hold_scan_zero(reason)
        self._park_position()

    def _park_position(self) -> None:
        """현재 위치를 영점에 세우고, 로봇이 다시 좌표를 낼 때까지
        (생존 카운터가 움직일 때까지) 굳은 좌표를 무시한다."""
        self._position_stale = True
        self.main_screen.rect_view.park_position()

    # ---- 일시정지가 실제로 섰는가 · 자리를 지키는가 (if-0.6) ------------------
    #: 이만큼 안 움직이면 팔이 선 것으로 본다 [mm, 한 번 받을 때(10 Hz)].
    TCP_STILL_MM = 0.2
    #: 이만큼 가만히 있어야 섰다고 본다 [s].
    STILL_FOR_S = 0.5
    #: 선 뒤로 이만큼 넘게 옮겨지면 「밀렸다」 — 그 자리로 못 돌아간다 [mm].
    PUSHED_TCP_MM = 2.0
    PUSHED_MOTION_MM = 5.0
    #: 차량이 섰다고 볼 상태값(vehicle/robot_status 의 state).
    _VEHICLE_STOPPED = ("PAUSE", "PAUSED", "STOP", "HOLD", "FINISH")

    @staticmethod
    def _tcp_distance(a: list, b: list) -> float:
        if len(a) < 3 or len(b) < 3:
            return 0.0
        return math.dist([float(v) for v in a[:3]], [float(v) for v in b[:3]])

    def _robot_still(self) -> bool:
        """팔이 멈춰 있는가. 자세를 한 번도 못 받았으면(ROS 없음) 섰다고 본다."""
        moved_at = getattr(self, "_tcp_moved_at", None)
        return moved_at is None or time.monotonic() - moved_at >= self.STILL_FOR_S

    def _pause_settled(self) -> bool:
        """일시정지 뒤 장비가 실제로 다 섰는가 — 섰을 때만 activity=paused (if-0.6).

        팔: 태스크가 실행 중(1)이 아니고 TCP 가 가만히 있다(pause 를 받아도
        감속하는 동안은 움직인다). 차량: 더미면 이동이 끝났고, 실제 차량이면
        차량이 보고한 상태가 PAUSED/STOP/HOLD 다. 리프트·아웃트리거: 이동 중이
        아니다(일시정지면 그 자리에 세운다 — _pause_motions, 2026-11-12).
        """
        holding_at_point = self.mark_runner.paused and self.mark_runner.step == "marking"
        if (getattr(self, "_robot_task_state", 0) == self._TASK_STATE_RUNNING
                and not holding_at_point):
            # 마킹 점에서 기다리는 중이면 태스크는 돌지만(278 대기) 팔은 서 있다.
            return False
        if not self._robot_still():
            return False
        if any(m.moving for m in (self.lift, self.outrigger, self.retractor)):
            return False
        # ERUT 정지(abort) 뒤의 거두기(로봇 홈 → 리프트 0)는 세지 않는다(2026-12-16, if-0.18 Q-74) — 다 서는 순간
        # idle 이고, 거두는 동안은 evt/home deployed 로만 알린다(쉬는 동안 스스로 거둔다). 예전에는 거두기까지
        # 마쳐야 idle 이라 29 초 걸려 브릿지가 E7203 을 냈다.
        if self.amr.active == "vehicle":
            state = (self.vehicle.last_status or {}).get("state")
            if self.amr.moving and state not in self._VEHICLE_STOPPED:
                return False
            if state == "RUNNING":
                return False
        elif self.amr.moving:
            return False
        return True

    def _pause_anchor_now(self) -> tuple:
        return (self.amr.position, self.lift.position,
                list(getattr(self, "_last_tcp_pose", None) or []))

    def _on_pause_tick(self, *_args) -> None:
        """일시정지 중이면 선 순간의 자리를 잡아 두고 ERUT 상태를 맞춘다.

        자세(10 Hz)·태스크 상태·차량 상태·이동 도착마다 불린다. evt/status 는
        값이 바뀔 때만 나가므로 자주 불러도 된다.
        """
        if getattr(self.erut_session, "stopping", False):
            # abort 뒤 서는 중 — 다 서는 순간 idle 을 바로 낸다(if-0.10 탭11 Q-35).
            self.erut_session.refresh_status()
        paused = (self.sequencer.state is SequencerState.PAUSED
                  or getattr(self.erut_session, "_paused_work", ""))
        if not paused:
            self._pause_anchor = None
            return
        anchor = getattr(self, "_pause_anchor", None)
        if self._pause_settled():
            if anchor is None:
                self._pause_anchor = self._pause_anchor_now()
            elif not anchor[2] and getattr(self, "_last_tcp_pose", None):
                # 선 자리를 잡을 때 자세가 아직 없었다 — 처음 받은 자세로 채운다.
                self._pause_anchor = (anchor[0], anchor[1], list(self._last_tcp_pose))
        self.erut_session.refresh_status()

    def _pause_holds_position(self) -> bool:
        """선 자리를 그대로 지키고 있는가 — False 면 resumable=false (if-0.6).

        * 스캔 중 멈췄는데 태스크가 일시정지(2)가 아니다 — pause 를 거절해
          stop 했거나, 펜던트에서 멈췄다. 그 자리에서 이을 수 없다.
          (play 를 보내기 전에 멈춘 것은 아직 아무것도 안 했으니 괜찮다.)
        * 선 뒤로 팔(TCP)이나 차량·리프트가 옮겨졌다 — 밀렸다.
        """
        if (self.sequencer.state is SequencerState.PAUSED
                and self.sequencer.resume_state is SequencerState.SCANNING
                and not getattr(self, "_paused_before_play", False)
                and getattr(self, "_robot_task_state", 0) != self._TASK_STATE_PAUSED):
            return False
        if (self.mark_runner.paused and self.mark_runner.step == "robot"
                and not getattr(self, "_mark_needs_restart", False)
                and getattr(self, "_robot_task_state", 0) != self._TASK_STATE_PAUSED):
            # 점으로 가던 로봇을 세웠는데 태스크가 일시정지가 아니다 — 못 잇는다.
            return False
        anchor = getattr(self, "_pause_anchor", None)
        if anchor is None:
            return True
        amr, lift, tcp = anchor
        now_amr, now_lift, now_tcp = self._pause_anchor_now()
        if abs(now_amr - amr) > self.PUSHED_MOTION_MM or abs(now_lift - lift) > self.PUSHED_MOTION_MM:
            return False
        if tcp and now_tcp and self._tcp_distance(tcp, now_tcp) > self.PUSHED_TCP_MM:
            return False
        return True

    def _pause_robot_scan(self) -> None:
        """스캔 중 일시정지 — 로봇 태스크를 29999 `pause` 로 그 자리에 세운다.

        stop 이 아니다. stop 은 태스크를 끝내 버려 재개가 처음(3점 측정)부터
        다시 시작된다. pause 는 줄 한가운데서도 그 자리에 서고, 재개(`play`)
        하면 멈춘 곳에서 잇는다.

        play 를 아직 안 보냈으면(시작 직후 대기 중) 태스크는 이미 서 있다 —
        play 만 거둬 두고 재개 때 처음부터 튼다.
        """
        starting = self._robot_start_waiting()
        waiting = [e for e in self._pending_motions if e[0] == self.SCAN_START_LABEL]
        if not starting and waiting and not self._robot_task_running():    # 팔이 홈에 서기를 기다리던 출발
            self._pending_motions = [e for e in self._pending_motions if e[0] != self.SCAN_START_LABEL]
            starting = True
        if starting:
            self._drop_robot_starts()
            self._resume_needs_restart = True
            self._paused_before_play = True
            self.main_screen.show_activity("일시정지 — 로봇은 아직 출발 전입니다.")
            return
        self._resume_needs_restart = False
        self._paused_before_play = False
        self._pause_sent = True
        self.ros_status.call_command("remote_control_on")
        self.ros_status.call_command("pause")
        self.main_screen.show_activity("로봇을 그 자리에 일시정지합니다.")

    def _resume_robot_scan(self) -> None:
        """일시정지한 자리에서 잇는다 — 29999 `play`.

        태스크가 일시정지(500 = 2)여야 그 자리에서 이어진다. 그 사이 펜던트·
        장애 등으로 태스크가 **중지**됐으면 이어 갈 자리가 없으므로 구간을
        처음부터 다시 튼다(알리고 한다).
        """
        if getattr(self, "_resume_needs_restart", False):
            self._resume_needs_restart = False
            self._start_robot_scan()
            return
        state = getattr(self, "_robot_task_state", None)
        if state == self._TASK_STATE_PAUSED:
            self._sync_scan_ratio(alarm=True)
            self.ros_status.call_command("remote_control_on")
            self.ros_status.call_command("play")
            self.main_screen.show_activity("재개 — 로봇이 멈춘 자리에서 이어 갑니다.")
            return
        if state == self._TASK_STATE_RUNNING:
            # pause 가 안 먹었다(그동안 계속 돌았다). 더 할 것 없다.
            self.main_screen.show_activity("재개 — 로봇 태스크가 이미 돌고 있습니다.")
            return
        text = (f"재개 — 로봇 태스크가 일시정지 상태가 아니라"
                f"{self._task_state_note()} 멈춘 자리에서 이을 수 없습니다. "
                f"{self.sequencer.current_cell()} 구간을 처음부터 다시 합니다.")
        self.main_screen.show_activity(text)
        self._add_alarm("E9208", text)
        self._start_robot_scan()

    def _on_pause_command_result(self, name: str, ok: bool, message: str) -> None:
        """pause 를 로봇이 거절하면 세우기만은 반드시 한다 — stop 으로 대신한다.

        이 경우 태스크가 끝나므로 재개는 구간을 처음부터 다시 한다.
        """
        if name != "pause" or not getattr(self, "_pause_sent", False):
            return
        self._pause_sent = False
        if ok:
            return
        text = f"로봇이 일시정지를 거절했습니다 — {message}. 대신 정지(stop)합니다."
        self.main_screen.show_activity(text)
        self._add_alarm("E9207", text)
        self._resume_needs_restart = True
        self._stop_robot_scan()

    def _stop_robot_scan(self) -> None:
        """로봇 태스크를 멈춘다. 장애·정지·abort 가 여기로 모인다.

        순회(시퀀서)를 멈추는 것만으로는 로봇이 서지 않는다 — 로봇은 자기
        태스크를 계속 돌리기 때문이다. 장애가 로봇 자신이 아니라 차량·리프트·
        배터리 쪽에서 나도 팔은 계속 벽을 훑게 되므로, 멈춤은 반드시 로봇까지
        내려가야 한다.

        여기는 **끝내는** 멈춤(장애·정지·abort)이다. 스캔 중 일시정지는
        `_pause_robot_scan()` 이 29999 `pause` 로 그 자리에 세우고, 재개는
        `play` 로 잇는다. 원격 제어 모드가 아니면 컨트롤러가 stop 을 거부하므로
        (`not supported in local control mode`) 먼저 켜 준다.

        같은 정지가 여러 경로로 겹쳐 들어올 수 있는데(장애 + 순회 일시정지),
        `stop` 은 멱등이라 여러 번 나가도 문제없다.
        """
        self.ros_status.call_command("remote_control_on")
        self.ros_status.call_command("stop")
        # 정지가 실제로 먹었는지 본다(2026-12-16) — 세이프가드 · 보호정지 중이면 정지가 안 먹고 태스크가 일시정지로
        # 남았다가, 리셋으로 풀리는 순간 이어서 돌았다. 정지됨(3)을 볼 때까지, RCS 가 새로 시키지 않은 실행은 다시 세운다.
        if self._robot_task_running():
            self._robot_stop_wanted = True
            self._robot_stop_sent_at = time.monotonic()
        # 멈춘 로봇의 290 은 옛 값이다 — 다음 출발 전까지 접촉으로 치지 않는다.
        self._contact_armed = False
        self.erut_session.set_contact(False)

    def _show_sequencer_cell(
        self, column: int, row: int, label: str, ordinal: int
    ) -> None:
        """현재 셀을 메인 화면(AMR 위치 + 격자 이름표)에 반영한다."""
        plan = self.sequencer.plan
        total = plan.total_cells if plan is not None else 0
        self.main_screen.set_work_cell_label(f"{label} ({ordinal}/{total})")
        if plan is not None:
            self.main_screen.set_grid_position(
                column + 1, plan.column_count, row + 1, plan.row_count)
            # "총 구간 수"는 MQTT(ERUT)가 보낸 열 수 × 행 수를 그대로 따른다.
            self.main_screen.set_total_cells(total)
        self._sync_cycle_display()
        self._show_erut_layout()

    #: 지금 도는 ERUT 구역의 이름(zone_id). ERUT 작업이 아니면 None, 요청에 안 실렸으면 "".
    _layout_zone_id: str | None = None
    #: 끝낸 ERUT 구역의 이름들과, 지금 배치에서 구역마다의 자리(outline).
    _erut_done_zones: frozenset[str] | set[str] = frozenset()
    _zone_outlines: dict[str, tuple] = {}
    #: 지금 링이 ERUT 구역 배치로 그려져 있는가 — 배치가 지워지거나 모재가 달라지면 거둔다.
    _zone_ring_shown = False

    def _zone_plan_layout(self):
        """ERUT 구역 배치(plan_info, if-0.21)로 센 (열 수, 층 수, 열, 층, 이 층에서 끝낸 열들, 이 층에 없는 열들).

        예전에는 지금 구역의 크기로 전체를 나눠 셌다 — 맨 윗줄 · 마지막 열처럼 작은 구역이 오면 전체 수가 바뀌었다.
        지금 구역을 모르면(아직 시작 전 · zone_id 가 없거나 목록에 없음) 열은 -1 이고 아무 구역도 강조하지 않는다.
        배치가 없거나 다른 모재 것이거나 RCS 혼자 하는 작업이 도는 중이면 None.
        """
        zone_plan = getattr(getattr(self, "erut_session", None), "zone_plan", None)
        if zone_plan is None or not zone_plan.fits(self._target_geometry()):
            return None
        if self._layout_zone_id is None and self._job_running():
            return None
        column, row = zone_plan.cell(self._layout_zone_id or "") or (-1, -1)
        shown_row = max(row, 0)
        done = {c for c, r in (zone_plan.cell(z) or (-1, -1) for z in self._erut_done_zones) if r == shown_row}
        absent = frozenset(range(zone_plan.columns)) - zone_plan.columns_in_row(shown_row)
        return zone_plan.columns, zone_plan.rows, column, row, done, absent

    def _on_zone_plan_changed(self) -> None:
        """ERUT 구역 배치가 왔거나 지워졌다 — 화면만 다시 그린다(움직이지 않고 검사 대상도 안 바꾼다)."""
        plan = self.erut_session.zone_plan
        # 자리가 그대로인 구역만 끝낸 표시를 이어 간다 — 같은 이름이라도 다른 자리면 새 구역이다.
        outlines = {z.zone_id: z.outline for z in plan.zones} if plan is not None else {}
        self._erut_done_zones = {z for z in self._erut_done_zones
                                 if z in outlines and outlines[z] == self._zone_outlines.get(z)}
        self._zone_outlines = outlines
        self._show_erut_layout()

    def _clear_zone_ring(self) -> None:
        """구역 배치로 그린 링을 거둔다 — 도는 작업이 없으면 구간 · 층 수도 비운다(지난 배치가 남지 않게)."""
        if not self._zone_ring_shown:
            return
        self._zone_ring_shown = False
        self.main_screen.orbit_view.clear_sections()
        if not self._job_running():
            self.simulator.apply_external_state(self.simulator.snapshot.cycle.phase, 0, 0, 1)
            self.main_screen.set_grid_position(0, 0, 0, 0)
            self.main_screen.set_work_cell_label("")

    def _erut_layout(self):
        """ERUT 구간의 모재 전체 배치 — (열 수, 층 수, 열, 층, 이 층에서 끝낸 열들).

        열 수 = 둘레(π × 모재 지름) / (가로 - 겹침), 층 수 = 높이 / (세로 - 겹침)
        (둘 다 올림). ERUT 작업이 아니거나 모재 크기를 모르면 None.
        """
        zones = self._zone_plan_layout()
        if zones is not None:
            return zones[:5]
        plan = self.sequencer.plan
        if plan is None or plan is not getattr(self, "_erut_layout_plan", None):
            return None
        circumference = self._target_length_mm()       # 곡판은 판 가로
        if circumference <= 0 or plan.cell_width <= 0:
            return None
        columns = max(1, math.ceil(circumference / plan.column_pitch - 1e-6))
        rows = max(1, math.ceil(self._face_height_mm() / plan.lift_pitch - 1e-6))
        column, row = plan.section_column, plan.section_row
        # ERUT 계획이 먼저다 — 모재 높이로 센 층 수보다 위 구역도 한다(2026-11-26). 표시도 그만큼 늘린다.
        rows = max(rows, row + 1)
        done = {c for c, r in getattr(self, "_erut_done_sections", set()) if r == row}
        return columns, rows, column, row, done

    def _show_erut_layout(self) -> None:
        """ERUT 구간을 모재 전체에서의 자리로 보여 준다.

        ERUT 는 구간을 하나씩 보내므로 시퀀서 안에서는 늘 1/1 이다. 그대로
        그리면 원주 전체가 한 칸으로 칠해진다. 둘레(π × 모재 지름)를 area 가로
        길이로 잘라 그리고(구간끼리는 겹침만큼 덜 떨어진다), 지금 구간을 실제
        자리에, 층은 높이 / (세로 - 겹침) 으로 센다.
        """
        layout = self._erut_layout()
        zones = self._zone_plan_layout()
        if zones is None:
            self._clear_zone_ring()
        if layout is None:
            return
        columns, rows, column, row, done = layout
        view = self.main_screen.orbit_view
        if zones is not None:
            self._zone_ring_shown = True
            view.set_zone_columns(columns, column, done, zones[5])
            if column < 0 and not self._job_running():
                cycle = self.simulator.snapshot.cycle
                self.simulator.apply_external_state(cycle.phase, 0, len(done), columns)
            self.main_screen.set_grid_position(column + 1, columns, row + 1, rows)
            self.main_screen.set_total_cells(columns)
            self.main_screen.set_work_cell_label(
                f"{self._layout_zone_id} (구간 {column + 1}/{columns} · 층 {row + 1}/{rows})" if column >= 0
                else self._layout_zone_id or "")
            return
        plan = self.sequencer.plan
        circumference = self._target_length_mm()       # 곡판은 판 가로 — 링의 판 몫에 그린다
        view.set_sections(circumference, plan.cell_width, plan.column_pitch,
                          column % columns, done)
        self.main_screen.set_grid_position(column + 1, columns, row + 1, rows)
        self.main_screen.set_total_cells(columns)
        self.main_screen.set_work_cell_label(
            f"{cell_label(column, row)} (구간 {column + 1}/{columns} · 층 {row + 1}/{rows})")

    def _show_sequencer_state(self, _state_name: str) -> None:
        """시퀀서 상태가 바뀔 때마다 화면 진행 단계를 맞춘다."""
        self._sync_cycle_display()
        self._show_erut_layout()

    def _sync_cycle_display(self) -> None:
        """화면의 구간/단계 표시를 시퀀서의 실제 진행에 맞춘다.

        예전에는 `InspectionSimulator`가 자체 타이머로 단계를 넘겼는데,
        그러면 로봇이 아직 첫 셀에 있어도 화면만 마지막 구간까지 가버린다.
        진행 표시의 출처는 시퀀서 하나뿐이어야 한다.
        """
        seq = self.sequencer
        plan = seq.plan
        if plan is None:
            return
        phase = _SEQUENCER_PHASES.get(seq.state, CyclePhase.INSPECTING)
        layout = self._erut_layout()
        if layout is not None:
            # ERUT 구간은 시퀀서 안에서 늘 1/1 이다 — 모재 전체에서의 번호와
            # 이 층에서 끝낸 구간 수로 보여 준다(원주 진행률).
            columns, _rows, column, _row, done = layout
            self.simulator.apply_external_state(
                phase, current_segment=column + 1, completed_segments=len(done),
                total_segments=columns)
            return
        column = seq.cell_ordinal() - 1
        column_index = column // plan.row_count if plan.row_count else 0
        self.simulator.apply_external_state(
            phase,
            current_segment=column_index + 1,
            completed_segments=column_index,
        )

    def _finish_job(self) -> None:
        """전체 격자를 다 돌면 검사 사이클도 함께 멈춘다."""
        plan = self.sequencer.plan
        if plan is not None and plan is getattr(self, "_erut_layout_plan", None):
            # ERUT 구간 하나를 끝냈다 — 원주 표시에서 완료로 칠한다.
            done = getattr(self, "_erut_done_sections", set())
            done.add((plan.section_column, plan.section_row))
            self._erut_done_sections = done
            if self._layout_zone_id:
                self._erut_done_zones = {*self._erut_done_zones, self._layout_zone_id}
            self._show_erut_layout()
        self.simulator.stop_cycle()
        self.main_screen.show_activity("전체 격자 스캔을 완료했습니다.")
        if not self.erut_session.has_work():
            self._note_battery_after_zone()        # RCS 「검사 시작」 — ERUT 구역은 완료를 낸 뒤 알린다

    def _apply_stored_settings(self, scope: str, values: dict) -> None:
        """DB 조회 결과를 해당 설정 범위의 소유 화면으로 전달한다."""
        if scope == "mode_current":
            last = values if isinstance(values, dict) else {}
            if last.get("slot"):
                self._last_mode = {"slot": int(last["slot"]), "name": str(last.get("name", ""))}
                self.main_screen.set_current_mode(f"슬롯 {last['slot']} · {last.get('name', '')} (불러오는 중)")
            return
        if scope == "tpac_bridge":
            if values:
                self.screens["tpac_bridge"].apply_server_settings(values)
            return
        if scope == "mode_slots":
            if self._mode_slots_touched:
                return
            self._mode_slots = {str(k): dict(v or {}) for k, v in (values or {}).items()}
            self.screens["modes"].set_slots(self._mode_slots)
            return
        if scope == "robot_task":
            self._nosensor = bool(values.get("nosensor", False))
            self._task_version = str(values.get("task_version", DEFAULT_TASK_VERSION))
            cobot_screen = self.screens.get("cobot")
            if cobot_screen is not None:
                cobot_screen.set_nosensor(self._nosensor)
                self._take_task_version(self._task_version)
            self.erut_session.refresh_info()
            self._push_task_paths()
            return
        if scope == "inspection_target":
            if "diameter_m" in values and "height_m" in values:
                # 모양 · 판 가로(2026-11-18)는 예전 저장값에 없다 — 없으면 원통이다.
                self.main_screen.orbit_view.set_target_shape(
                    str(values.get("shape") or SHAPE_CYLINDER), float(values.get("width_m") or 0.0),
                    float(values.get("thickness_m") or 0.0))
                self.main_screen.orbit_view.set_target_dimensions(
                    float(values["diameter_m"]), float(values["height_m"])
                )
            return
        if scope == "work_area":
            keys = ("width_mm", "height_mm", "scan_h_mm", "overlap_mm")
            if all(k in values for k in keys):
                eoat_w_mm = values.get("eoat_w_mm")
                # 반지름은 저장값이 아니라 검사 대상 바깥 지름에서 구한다(옛 설정의
                # radius_mm · thickness_mm 은 읽지 않는다 — 2026-10-19). 검사 대상은
                # 작업 영역보다 먼저 불러온다.
                radius_mm = self._outer_radius_mm()
                self.main_screen.set_work_area(
                    *(float(values[k]) for k in keys),
                    eoat_w_mm=float(eoat_w_mm) if eoat_w_mm is not None else None,
                    radius_mm=radius_mm,
                )
                # 화면만 맞추면 로봇은 예전 레지스터 값으로 계속 돈다
                # (겹침을 바꿨는데 로봇이 옛 행 수로 도는 원인이었다).
                # 저장된 값을 로봇에도 그대로 밀어 준다.
                self._work_area_extra = {
                    "eoat_w_mm": float(values.get("eoat_w_mm") or 0.0),
                    "eoat_h_mm": float(values.get("eoat_h_mm") or 0.0),
                    "eoat_type": float(values.get("eoat_type") or 0.0),
                }
                scan_h_mm = float(values["scan_h_mm"])
                # 홀더 유효 높이는 기본값이다 — 예전 설정(스캔 상승 높이 제한, 2026-11-06 에
                # 뺐다)으로 줄여 저장된 값이 남아 있으면 기본값으로 되돌린다.
                probes = int(self._work_area_extra["eoat_type"])
                if probes in PROBE_COVERAGE_MM:
                    cover_w, cover_h = PROBE_COVERAGE_MM[probes]
                    self._work_area_extra.update(eoat_w_mm=cover_w, eoat_h_mm=cover_h)
                    scan_h_mm = cover_h
                    self.main_screen.set_work_area(
                        float(values["width_mm"]), float(values["height_mm"]), scan_h_mm,
                        float(values["overlap_mm"]), eoat_w_mm=cover_w, radius_mm=radius_mm)
                self._show_eoat_choice(values.get("eoat_type"))
                # 마지막 작업 계획의 좌 · 우 끝 상승(ERUT 또는 화면 입력, 2026-11-12).
                left, right = values.get("pitch_left_mm"), values.get("pitch_right_mm")
                side = self._set_side_pitch(
                    *((left, right) if left is not None and right is not None else (-1, -1)))
                self._push_work_area_to_robot(
                    float(values["width_mm"]), float(values["height_mm"]),
                    scan_h_mm, float(values["overlap_mm"]),
                    radius_mm,
                    self._work_area_extra["eoat_w_mm"],
                    self._work_area_extra["eoat_h_mm"],
                    self._work_area_extra["eoat_type"],
                    *(side if side else (-1.0, -1.0)),
                )
            return
        if scope == "scan_speed":
            ratio = values.get("ratio")
            if isinstance(ratio, (int, float)) and SPEED_MIN <= int(ratio) <= SPEED_MAX:
                self._local_scan_ratio = int(ratio)
                self._local_scan_source = str(values.get("source") or "속도 바")
                mm_s = values.get("mm_s")          # ERUT 속도는 mm/s 로 되살린다 — 비율만으로는 100 % 에서 잘린다
                if self._local_scan_source == "ERUT" and isinstance(mm_s, (int, float)) and 0 < mm_s <= 150:
                    self._erut_probe_mm_s = float(mm_s)
                self._show_scan_ratio_setting(int(ratio), self._local_scan_source)
            return
        screen = self._settings_screens.get(scope)
        if screen is not None:
            screen.apply_values(values)
        if scope in ("scan_setup", "vehicle"):
            self._refresh_scan_setup()
        if scope == "system":
            self._apply_system_settings(scope, values)
        if scope in ("vehicle", "inspection_target"):
            self._apply_vehicle_settings()
        # 예전에는 이 줄들이 위 if 안에 들어가 있어 한 번도 돌지 않았다 —
        # 저장된 차량 제어 방식과 브로커 주소가 시작할 때 반영되지 않았다.
        if scope == "connection":
            self._sync_cobot_endpoint()
            self._apply_vehicle_mode()
            self._sync_broker_endpoints()
            self._start_erut_link()
            # 저장된 로봇 주소로 저절로 붙는다(「연결」을 안 눌러도).
            self._auto_connect_robot()
            # AGV 제어 노드(내장) — ROS 탐색이 한 바퀴 돈 뒤에 띄운다(다른 PC 의 노드가 이미 있으면 안 띄운다).
            _call_later(self, self.AGV_NODE_START_DELAY_MS, self._apply_agv_node)

    #: 로봇 화면을 여는 함수(시험에서 바꿔 끼운다).
    _vnc_opener = staticmethod(open_robot_vnc)

    def _open_robot_vnc(self) -> None:
        """「로봇 VNC 열기」 — 티치 펜던트 대신 로봇 화면을 VNC 로 연다(2026-11-05).

        Windows · WSL 은 RealVNC Viewer, 우분투는 Remmina. 연결 설정 입력칸의 IP 를 쓴다.
        """
        screen = self.screens["connection"]
        _ok, message = self._vnc_opener(screen.robot_ip())
        screen.set_link_message(message)
        self.main_screen.show_activity(message)

    def _connect_robot(self) -> None:
        """"연결 설정" 화면의 주소로 로봇에 붙는다.

        붙어야 하는 경로가 둘이다 — 대시보드(로봇 제어)와 TPAC 브리지의
        Modbus 폴러. 예전에는 화면마다 따로 눌러야 했는데, 같은 로봇에
        같은 주소로 붙는 것이라 한 번에 같이 건다.

        **주소를 먼저 제어 노드에 심고** 연결한다. 예전에는 노드를 띄울 때
        읽은 주소로만 붙어서, 화면에 적힌 IP와 실제 붙은 IP가 달랐다.
        """
        conn = self.screens["connection"]
        ip, port = conn.robot_ip(), conn.robot_port()
        self._robot_manual_disconnect = False
        conn.set_link_message(f"{ip} 로 연결하는 중…")
        if not self.ros_status.set_robot_endpoint(ip, port):
            conn.set_link_message(
                "로봇과 연결되지 않습니다 — 로봇 전원과 연결을 확인하세요.")
            return
        self._robot_endpoint_sent = (ip, port)
        if not getattr(self, "_robot_link_up", False):
            conn.set_connecting(True)        # 붙는 동안 [연결 해제]로 시도를 멈출 수 있다(2026-11-26)
        self._handle_cobot_command("connect")
        tpac_screen = self.screens["tpac_bridge"]
        if tpac_screen.poller is None:
            tpac_screen._start_robot()

    def _on_robot_connect_result(self, name: str, ok: bool, message: str) -> None:
        """로봇 연결 명령이 실패했다 — 「연결 중」을 푼다. 자동 재연결이 다시 시도하면 다시 건다."""
        if name == "connect" and not ok and not getattr(self, "_robot_link_up", False):
            self.screens["connection"].set_connecting(False)

    def _announce_robot_link(self, connected: bool) -> None:
        """운영자가 끊은 게 아닌데 연결이 바뀌면 알린다(끊김 / 자동 재연결)."""
        was = getattr(self, "_robot_link_announced", None)
        self._robot_link_announced = bool(connected)
        if was is None or was == bool(connected):
            return
        conn = self.screens["connection"]
        if connected:
            text = "로봇에 다시 연결됐습니다."
        elif getattr(self, "_robot_disconnect_requested", False):
            self._robot_disconnect_requested = False
            return
        else:
            detail = self._recent_link_loss()
            text = (f"로봇 연결이 끊겼습니다{f'({detail})' if detail else ''} — 연결 가능해지면 자동으로 "
                    "다시 연결합니다.")
            if not self._robot_link_alarm_recent() and not self._robot_link_quiet():
                self._add_alarm("E9205", text)
                self._robot_link_alarm_at = time.monotonic()
        conn.set_link_message(text)
        self.main_screen.show_activity(text)

    # ---- 로봇 포트별 끊김 알림 (2026-11-24) -----------------------------------------
    #: 같은 끊김을 두 번 알람으로 올리지 않는 시간 [s] — 포트 알림과 연결 상태 알림이 거의 같이 온다.
    ROBOT_LINK_ALARM_GAP_S = 3.0

    #: ROS 도메인을 바꿔 노드를 다시 띄우는 동안 로봇 끊김을 알람으로 올리지 않는 시간 [s](2026-11-26).
    ROBOT_LINK_QUIET_S = 30.0

    def _robot_link_quiet(self) -> bool:
        """일부러 다시 붙이는 중(ROS 도메인 바꿈)이라 끊김 알람을 띄우지 않는가."""
        return time.monotonic() < getattr(self, "_robot_link_quiet_until", 0.0)

    def _robot_link_alarm_recent(self) -> bool:
        return time.monotonic() - getattr(self, "_robot_link_alarm_at", -1e9) < self.ROBOT_LINK_ALARM_GAP_S

    def _recent_link_loss(self) -> str:
        """방금 온 「끊김 …」 알림의 내용(포트 · 까닭). 없으면 빈 글자."""
        text = getattr(self, "_robot_link_detail", "")
        if text.startswith("끊김") and time.monotonic() - getattr(self, "_robot_link_detail_at", -1e9) \
                < self.ROBOT_LINK_ALARM_GAP_S:
            return text[len("끊김"):].strip()
        return ""

    def _on_robot_link_detail(self, text: str) -> None:
        """로봇 노드가 알린 포트별 끊김 · 재연결 — 29999 · 30001 · 502 중 하나라도 끊기면 알린다."""
        text = str(text or "").strip()
        if not text or text == getattr(self, "_robot_link_detail", ""):
            return                                     # 붙으려다 실패하는 동안 같은 글이 되풀이된다
        self._robot_link_detail = text
        self._robot_link_detail_at = time.monotonic()
        if getattr(self, "_robot_disconnect_requested", False) or getattr(self, "_robot_manual_disconnect", False):
            return                                     # 작업자가 끊었다
        conn = self.screens["connection"]
        if text.startswith("끊김"):
            message = f"로봇 연결 끊김 — {text[len('끊김'):].strip()} · 자동으로 다시 연결합니다."
            conn.set_link_message(message)
            self.main_screen.show_activity(message)
            # 붙어 있다가 끊긴 때만 알람(처음 붙으려다 실패하는 것은 연결 화면 글로만).
            if (getattr(self, "_robot_link_up", False) and not self._robot_link_alarm_recent()
                    and not self._robot_link_quiet()):
                self._add_alarm("E9205", message)
                self._robot_link_alarm_at = time.monotonic()
        elif text.startswith("다시 연결됨"):
            message = f"로봇 {text[len('다시 연결됨'):].strip()} 다시 연결됐습니다."
            conn.set_link_message(message)
            self.main_screen.show_activity(message)

    def _setup_robot_recovery(self) -> None:
        """로봇 알람 복구(2026-12-01) — 상태는 늘 따라가고, 리셋 때만 움직인다."""
        from smr_operator_ui.robot_boot import RobotRecovery

        # 늦게 묶는다 — 시험이 ros_status.call_command 를 바꿔 끼울 수 있게.
        recovery = self.robot_recovery = RobotRecovery(
            lambda name: self.ros_status.call_command(name), parent=self)
        recovery.activity.connect(self.main_screen.show_activity)
        status = self.ros_status
        status.connected_changed.connect(recovery.on_connected)
        status.robot_mode_changed.connect(recovery.on_mode)
        status.primary_robot_mode_changed.connect(recovery.on_primary_mode)
        status.safety_mode_changed.connect(recovery.on_safety_mode)
        status.safety_stop_changed.connect(recovery.on_safety_stop)
        status.estop_changed.connect(recovery.on_estop)
        status.control_method_changed.connect(recovery.on_control_method)
        status.operation_mode_changed.connect(recovery.on_operation_mode)
        status.command_result.connect(recovery.on_command_result)
        recovery.finished.connect(self._on_robot_recovery_finished)
        recovery.held_by_plc.connect(self._on_robot_reset_held_by_plc)
        recovery.brakes_locked.connect(self._on_robot_brakes_locked)

    def _reset_robot_errors(self) -> None:
        """RCS 리셋(ERUT reset · 화면 알람 리셋) — 로봇 알람 창을 닫고 알람을 풀어 RUNNING 까지 되살린다.

        보호정지면 unlockProtectiveStop, 팔 전원이 꺼진 오류면 safety -r → 전원 ON → 브레이크 해제
        (RobotRecovery). 부팅 보조가 도는 중이면 그쪽에 맡긴다.
        """
        boot = getattr(self, "robot_boot", None)
        if boot is not None and boot.active:
            return
        recovery = getattr(self, "robot_recovery", None)
        if recovery is not None:
            recovery.start()

    #: 충돌 정지로 작업을 정지했을 때 ERUT 에 싣는 까닭.
    COLLISION_STOP_TEXT = "로봇 충돌 정지 — 작업을 정지했습니다. 주변을 확인한 뒤 작업을 다시 시작하세요"

    def _on_robot_brakes_locked(self) -> None:
        """리셋 중 켜져 있던 팔의 브레이크가 잠겨 있다 — 충돌 정지(2026-12-17 사용자 결정).

        로봇은 정상(RUNNING)까지 되살리지만 하던 작업은 잇지 않는다 — 사람이 끼어 있을 수 있다. 작업을 정지하고
        ERUT 에 실패(complete 5xx, E9204)로 알린다. 리셋이 끝나도 기다리던 홈 · 출발 · 리셋 뒤 거두기를 보내지 않는다.
        """
        from smr_operator_ui.services.erut_errors import make_error

        self._collision_hold = True
        self._fold_after_recovery = None
        self._stop_job_locally(error=make_error("E9204", "ROBOT_SAFETY_STOP", self.COLLISION_STOP_TEXT))
        self.main_screen.show_activity(
            "로봇 충돌 정지 — 작업을 정지했습니다. 로봇 브레이크는 풀지만 움직이지 않습니다.")

    def _on_robot_recovery_finished(self, ok: bool, why: str) -> None:
        codes = getattr(self, "_fold_after_recovery", None)
        self._fold_after_recovery = None
        if getattr(self, "_collision_hold", False):
            # 충돌 정지 — 되살렸어도 로봇을 움직이지 않는다(홈 거두기 · 기다리던 태스크 · 출발을 버린다).
            self._collision_hold = False
            self._normal_waiters = []
            self._cancel_play()
            if ok:
                self.main_screen.show_activity(
                    "로봇 리셋 완료 — 충돌 정지였으므로 작업을 이어 가지 않습니다. 주변을 확인한 뒤 다시 시작하세요.")
                return
        if not ok:
            self._add_alarm("E9206", f"로봇 리셋 실패 — {why}")
            return
        if codes is not None:
            self._home_after_reset(codes)
        self._kick_robot_normal_waiters()

    def _on_robot_reset_held_by_plc(self) -> None:
        """리셋했는데 로봇이 자동 모드 세이프가드 정지(12)다 — PLC 가 걸고 PLC 가 푼다. 알람이 아니다(2026-12-14)."""
        self._fold_after_recovery = None
        cause = self._safeguard_cause()
        self.main_screen.show_activity(
            f"로봇 리셋 — 로봇이 차량 안전 정지(세이프가드) 중이라 알람 창만 닫았습니다. {self._safeguard_text(cause)}.")

    def _start_robot_boot_assist(self) -> None:
        from smr_operator_ui.robot_boot import RobotBootAssist

        boot = self.robot_boot = RobotBootAssist(self.ros_status.call_command, parent=self)
        boot.finished.connect(lambda _ok: self._kick_robot_normal_waiters())
        boot.activity.connect(self.main_screen.show_activity)
        self.ros_status.connected_changed.connect(boot.on_connected)
        self.ros_status.control_method_changed.connect(boot.on_control_method)
        self.ros_status.operation_mode_changed.connect(boot.on_operation_mode)
        self.ros_status.robot_mode_changed.connect(boot.on_mode)
        self.ros_status.command_result.connect(boot.on_command_result)
        self.ros_status.estop_changed.connect(boot.on_fault)
        self.ros_status.safety_stop_changed.connect(boot.on_fault)
        boot.start()

    def _start_safeguard_handover(self) -> None:
        """로봇이 RUNNING 이 되면 DO4 로 PLC 에 알려 안전정지를 걸게 하고, 그 뒤 세이프가드를 풀 때마다 DO4 로
        재설정을 요청한다 — 정상이 되면 끈다(2026-12-22)."""
        from smr_operator_ui.robot_boot import SafeguardHandover

        status = self.ros_status
        handover = self.safeguard_handover = SafeguardHandover(
            lambda index, on: self.ros_status.send_digital_out(index, on), parent=self,
            reset_ready=self._safeguard_reset_ready, handover_ready=self._safeguard_handover_ready)
        self.vehicle.status_changed.connect(handover.check)
        self.vehicle.plc_mode_changed.connect(handover.check)
        handover.activity.connect(self.main_screen.show_activity)
        handover.not_engaged.connect(self._on_safeguard_not_engaged)
        status.connected_changed.connect(handover.on_connected)
        status.robot_mode_changed.connect(handover.on_mode)
        status.primary_robot_mode_changed.connect(handover.on_primary_mode)
        status.safety_mode_changed.connect(handover.on_safety_mode)
        status.digital_out_changed.connect(handover.on_digital_out)

    def _safeguard_reset_ready(self) -> bool:
        """PLC 에 세이프가드 재설정(DO4)을 요청해도 되는가 — 실제 차량 · 자동(2)이나 코봇(0) 모드에서 아웃트리거가
        고정돼 있고, 차량이 움직이지 않고, 비상정지가 아닐 때만. 하나라도 모르면 요청하지 않는다."""
        return (self.amr.active == "vehicle" and self.vehicle.plc_mode in (0, 2)
                and self._safeguard_cause() == "unexplained")

    def _safeguard_handover_ready(self) -> bool:
        """DO4 를 켜면 PLC 가 안전정지를 걸 때인가 — 실제 차량 · 자동(2)이나 코봇(0) 모드에서 아웃트리거가 풀려 있을
        때만. 고정돼 있으면 PLC 가 걸 까닭이 없어 DO4 가 켜진 채 남는다(2026-12-22 현장)."""
        return (self.amr.active == "vehicle" and self.vehicle.online and self.vehicle.plc_mode in (0, 2)
                and (self.vehicle.last_status or {}).get("hold") not in (None, "", "SET"))

    def _on_safeguard_not_engaged(self) -> None:
        """아웃트리거가 풀려 있어 DO4 를 켰는데 안전정지가 안 걸려 껐다."""
        self.main_screen.show_activity(
            "주의 — 로봇이 켜졌는데 PLC 안전정지가 걸리지 않습니다. 아웃트리거가 올라간 채 로봇이 움직일 수 있으니 "
            "로봇 가까이 가지 말고 담당자에게 알리세요(DO4 는 껐습니다 — 다음에 아웃트리거가 풀릴 때 다시 알립니다).")

    def _disconnect_robot(self) -> None:
        """연결한 경로를 같이 끊는다."""
        self._robot_disconnect_requested = True
        self._robot_manual_disconnect = True
        boot = getattr(self, "robot_boot", None)
        if boot is not None:
            boot.cancel("연결 해제")
        tpac_screen = self.screens["tpac_bridge"]
        if tpac_screen.poller is not None:
            tpac_screen._stop_robot()
        conn = self.screens["connection"]
        trying = getattr(conn, "_connecting", False)
        conn.set_connecting(False)
        self._handle_cobot_command("disconnect")
        conn.set_link_message("연결 시도를 멈췄습니다 — 값을 고친 뒤 다시 「연결」하세요." if trying
                              else "연결을 끊었습니다.")

    def _sync_cobot_endpoint(self) -> None:
        """연결 설정의 협동로봇 주소를 로봇 주소가 필요한 모든 화면에 반영한다.

        로봇 IP는 "연결 설정" 한 곳에서만 입력한다 — 예전에는 Cobot 수동
        제어, TPAC 설정이 각자 IP 칸을 따로 갖고 있어 같은 로봇 주소를
        화면마다 다시 입력해야 했고, 한 곳만 고치면 서로 어긋났다.
        """
        values = self.screens["connection"].values()
        ip = str(values.get("협동로봇 IP", "")).strip()
        port = values.get("Modbus 포트")
        if ip:
            self.cobot_manual_screen.set_endpoint(ip)
        self.screens["tpac_bridge"].set_robot_endpoint(ip, port)
        node = getattr(self, "robot_node", None)
        if node is not None:
            # 다음에 띄울 때 이 주소로 띄운다. 떠 있는 노드에는 연결할 때 넘긴다(_connect_robot).
            node.robot_ip = ip
            node.modbus_port = int(port or 502)

    #: 연결 설정을 불러온 뒤 로봇 제어 노드가 뜨기를 기다리며 자동 연결을 다시 해 보는 횟수 · 간격 [ms].
    ROBOT_AUTO_CONNECT_TRIES = 20
    ROBOT_AUTO_CONNECT_RETRY_MS = 1000

    def _auto_connect_robot(self, attempt: int = 0) -> None:
        """저장된 로봇 주소로 저절로 붙는다(2026-11-24) — 「연결」을 누르지 않아도.

        연결 설정을 불러왔을 때 · 저장했을 때 부른다. 노드가 아직 안 떴으면(막 띄웠다) 잠깐씩 기다렸다
        다시 해 본다. 이미 같은 주소로 붙어 있거나 작업자가 「연결 해제」를 눌렀으면 하지 않는다.
        """
        if not getattr(self, "_ros_started", False) or getattr(self, "_robot_manual_disconnect", False):
            return
        conn = self.screens["connection"]
        target = (conn.robot_ip(), conn.robot_port())
        if not target[0]:
            return
        if getattr(self, "_robot_link_up", False) and getattr(self, "_robot_endpoint_sent", None) == target:
            return
        if not self.ros_status.robot_params_ready():
            if attempt < self.ROBOT_AUTO_CONNECT_TRIES:
                _call_later(self, self.ROBOT_AUTO_CONNECT_RETRY_MS,
                            lambda: self._auto_connect_robot(attempt + 1))
            else:
                conn.set_link_message("로봇과 연결되지 않습니다 — 로봇 전원과 연결을 확인하고 「연결」을 누르세요.")
            return
        self._connect_robot()

    def _sync_broker_endpoints(self) -> None:
        """연결 설정의 ERUT 접속 정보를 실제 접속에 반영한다.

        주소를 코드나 환경변수가 아니라 화면에서 정할 수 있어야 한다. 접속 중이면
        끊고 새 값으로 다시 붙는다(값이 그대로면 그냥 둔다). 주소나 장치 ID 를
        비우면 끊고 붙지 않는다 — 비워 두는 것도 허용한다(RCS 단독, 2026-10-14).
        """
        erut = self.screens["connection"].erut_endpoint()
        # 접속 ID 는 장치 ID 로 정한다(3s-<장치 ID>) — 장치 ID 를 바꾸면 같이 바뀐다.
        config = replace(
            self.erut.config, client_id="",
            host=erut["host"], port=erut["port"], device_id=erut["device_id"],
            username=erut["username"], password=erut["password"],
        )
        was_halted = self.erut.halted
        if not self.erut.apply_config(config):
            return
        if not (erut["host"] and erut["device_id"]):
            self.main_screen.show_activity(
                "ERUT 접속 주소 · 장치 ID 가 비어 있어 ERUT 에 붙지 않습니다.")
        else:
            self.main_screen.show_activity(
                f"ERUT({erut['host']}:{erut['port']}, 장치 {erut['device_id']}) 에 "
                + ("다시 붙어 봅니다." if was_halted and config == self.erut.config
                   else "접속하도록 바꿨습니다."))
        self._show_erut_link()

    def _mark_settings_saved(self, scope: str) -> None:
        """저장 완료 후 해당 화면의 상태를 갱신한다."""
        screen = self._settings_screens.get(scope)
        if screen is not None:
            screen.mark_saved()
            if scope == "connection":
                self._apply_ros_domain()
                self._sync_cobot_endpoint()
                self._apply_vehicle_mode()
                self._sync_broker_endpoints()
                self._apply_agv_node()
                self._auto_connect_robot()
        elif scope == "inspection_target":
            self.main_screen.show_activity("검사 대상 크기를 저장했습니다.")

    def _show_settings_error(self, scope: str, message: str) -> None:
        """Python 스택 추적을 노출하지 않고 저장소 오류를 표시한다."""
        if scope == "connection":
            # 저장된 주소를 못 읽었으면 화면의 기본값으로라도 붙는다.
            self._start_erut_link()
        screen = self._settings_screens.get(scope)
        if screen is not None:
            screen.show_storage_error(message)
        elif scope == "inspection_target":
            self.main_screen.show_activity(f"설정 저장소 오류: {message}")

    def _begin_grid_job(self, grid, scan_h_mm: float, source: str = "RCS",
                        job_id: str = "", drive: bool = False) -> None:
        """RCS '검사 시작'의 격자 순회를 시작한다(ERUT 구역은 _start_erut_job).

        체크한 판(센서/논센서)의 스캔 태스크 경로를 노드에 넘기고(불러오기는 스캔을 틀 때 노드가 한다 —
        _start_erut_job 참고), 화면 진행 표시는 시퀀서가 주도하게 한다(데모 타이머로 혼자 앞서 나가지 않게).
        `drive` 면 고른 열(grid.origin_x)로 차량부터 옮긴다 — ERUT 구역처럼 구역 가운데에 선다(2026-12-17).
        리프트는 grid.origin_y(고른 층의 아래 끝)에서 시작한다.
        """
        grid = self._fill_from_local_setup(grid)
        if drive:
            # 모재 전체 배치의 한 구역 — ERUT 구역과 같게 이름(3B 등) · 차량 자리 · 끝낸 구역 표시를 쓴다.
            self._erut_layout_plan = grid
            self._layout_zone_id = None          # RCS 가 고른 구역 — ERUT 구역 배치로 보이지 않는다
            self.sequencer.label_override = self._erut_cell_name
        else:
            # RCS 격자는 열 수로 똑같이 나눠 그린다.
            self._erut_layout_plan = None
            self._layout_zone_id = None
            self.sequencer.label_override = None
            self.main_screen.orbit_view.clear_sections()
        self.simulator.begin_external(grid.column_count)
        self._push_task_paths()
        self._record_job(source, job_id, grid)
        self.sequencer.start(grid, scan_h_mm, base_lift_mm=grid.origin_y, move_first=drive)

    # ---- 시작 구역 (2026-12-17) ------------------------------------------------------------
    def _zone_height_blocker(self, bottom_mm: float, height_mm: float) -> str:
        """구역 [아래 끝, 아래 끝 + 세로] 을 리프트 · 로봇이 닿지 못하면 그 까닭. 닿으면 ""."""
        try:
            if self._uses_start_z():
                return plan_start_height(*self._face_heights(bottom_mm, height_mm)).reason
            return self._plan_lift(bottom_mm, height_mm)[2]
        except Exception as exc:              # noqa: BLE001 — 셈이 안 되면 그 층은 고르지 않는다
            return str(exc) or "높이를 셈하지 못했습니다"

    def _zone_choice_counts(self) -> tuple[int, int]:
        """메인 화면 「시작 구역」에서 고를 수 있는 (열 수, 층 수).

        열 = 둘레(곡판은 판 가로) / (작업 영역 가로 - 겹침), 층 = 검사 대상 높이 / (작업 영역 세로 - 겹침) — 둘 다
        올림(ERUT 배치와 같다). 층은 리프트 · 로봇이 닿는 데까지만 — 맨 위부터 못 닿는 층을 뺀다.
        """
        width, height, _scan_h, overlap = self.main_screen.rect_view.work_area()
        column_pitch = max(width - overlap, 1.0)
        lift_pitch = max(height - overlap, 1.0)
        length = self._target_length_mm()
        columns = math.ceil(length / column_pitch - 1e-6) if length > 0 and width > 0 else 0
        target_h = self._face_height_mm()
        rows = max(1, math.ceil(target_h / lift_pitch - 1e-6)) if target_h > 0 and height > 0 else 1
        while rows > 1 and self._zone_height_blocker((rows - 1) * lift_pitch, height):
            rows -= 1
        return columns, rows

    def _origin_known(self) -> bool:
        """차량이 QR 원점을 알고 있는가 — ERUT 캘리브레이션이나 RCS 「정렬 시작」이 끝났다."""
        return bool(self.erut_session._calibrated or getattr(self, "_local_origin_known", False))

    def _start_inspection(self) -> None:
        """RCS '검사 시작' — **지금 차량 자리에서 한 구역**만 스캔한다(2026-12-10 사용자).

        아웃트리거 고정(자동 모드는 거리 0 작업 → 도착 HOLD) → 리프트를 구역 높이(스캔 설정 「스캔 시작 높이」
        기준)로 → 로봇 스캔 태스크 play → 안전 위치. **차량은 주행하지 않는다** — 차량 정렬(곡판 ALIGN)은
        「정렬 시작」이 따로 한다. 예전에는 원주 / 열 간격만큼 열(최대 12)을 돌며 구역마다 차량을 옮겼다.
        ERUT 구간 작업(1열 × 1행, 차량 이동부터)에서 차량 이동만 뺀 것과 같다.

        값은 RCS 가 가진 값으로 채운다.
          셀 크기·겹침  : 작업 영역 설정 (Modbus 256~259 로 나가는 값)
          반지름          : 검사 대상 바깥 지름 / 2 (두께는 쓰지 않는다)
          EOAT            : 작업 영역의 장비 값
        """
        if (self.sequencer.state not in (
                SequencerState.IDLE, SequencerState.DONE, SequencerState.STOPPED)
                or self.mark_runner.running):
            self.main_screen.show_activity("이미 작업 중입니다 — 끝나거나 정지한 뒤 시작하세요.")
            return
        if self._calibration_in_progress():
            # 계측(차량 QR 정렬) 중에 검사를 걸면 AGV 노드가 고정 작업을 「set_job requires idle automatic mode」로
            # 거절한다(2026-12-10).
            self.main_screen.show_activity(
                "검사 시작 거절 — 정렬(캘리브레이션) 중입니다. 끝나거나 정지한 뒤 시작하세요.")
            return
        blocker = self._vehicle_start_blocker()
        if blocker:
            self.main_screen.show_activity(f"검사 시작 거절 — {blocker}")
            self._add_alarm("E9307", blocker)
            return
        blocker = self._top_face_blocker() if self._top_face() else ""
        if blocker:
            self.main_screen.show_activity(f"검사 시작 거절 — {blocker}")
            return
        width, height, _scan_h, overlap = self.main_screen.rect_view.work_area()
        if height > MAX_AREA_HEIGHT_MM:
            text = (f"작업 영역 세로 {height:g} mm 는 한 구간 최대 {MAX_AREA_HEIGHT_MM} mm 를"
                    " 넘어 시작하지 않습니다 — 작업 영역 세로를 줄이세요.")
            self.main_screen.show_activity(text)
            self._add_alarm("E9404", text)
            return
        if self._side_pitch:
            rows_needed = len(scan_row_heights(round(height), *self._side_pitch)) - 1
            if rows_needed > SCAN_ROW_LIMIT:
                text = (f"좌·우 끝 상승 {self._side_pitch[0]:g}·{self._side_pitch[1]:g} mm 로는 "
                        f"높이 {height:g} mm 에 줄이 {SCAN_ROW_LIMIT} 개를 넘어 시작하지 않습니다 — "
                        "작업 영역에서 상승 높이를 키우거나 0 (자동)으로 두세요.")
                self.main_screen.show_activity(text)
                self._add_alarm("E9404", text)
                return
        # 한 구역(1열 × 1행) — 메인 화면 「시작 구역」에서 고른 차량 열 · 높이 층(2026-12-17).
        # 열이 「현재 자리」면 차량은 그대로, 고른 열이면 QR 원점에서 그 구역 가운데로 간다(앞으로만).
        column, row = self.main_screen.selected_zone()
        column_pitch = max(width - overlap, 1.0)
        lift_pitch = max(height - overlap, 1.0)
        origin_x = (column - 1) * column_pitch if column else 0.0
        origin_y = (row - 1) * lift_pitch
        if column and not self._origin_known():
            self.main_screen.show_activity(
                "검사 시작 거절 — 차량 열을 고르려면 먼저 「정렬 시작」으로 원점(QR)을 잡으세요. "
                "지금 자리에서 하려면 「현재 자리」를 고르세요.")
            return
        if row > 1:
            reason = self._zone_height_blocker(origin_y, height)
            if reason:
                self.main_screen.show_activity(f"검사 시작 거절 — {row}층은 닿지 않습니다: {reason}")
                return
        extra = self._work_area_extra
        grid = GridPlan(
            column_count=1, row_count=1,
            cell_width=width, cell_height=height,
            scan_overlap=0.0, pitch_x=overlap, pitch_y=overlap,
            radius=self._outer_radius_mm(),
            eoat_probes=int(float(extra.get("eoat_type", 0) or 0)),
            origin_x=origin_x, origin_y=origin_y,
            # 줄 높이도 마지막 작업 계획(ERUT 에서 받았거나 화면에서 넣은 좌 · 우 끝 상승) 그대로.
            pitch_left=self._side_pitch[0] if self._side_pitch else None,
            pitch_right=self._side_pitch[1] if self._side_pitch else None,
        )
        side = (f", 좌·우 끝 상승 {self._side_pitch[0]:g}·{self._side_pitch[1]:g} mm"
                if self._side_pitch else "")
        scan, scan_source = self._scan_ratio_now()
        where = (f"{column}열 · {row}층 — 차량이 그 구역으로 갑니다" if column
                 else f"지금 자리 · {row}층 — 차량은 주행하지 않습니다")
        self.main_screen.show_activity(
            f"검사 시작: {where} (구역 {width:.0f} x {height:.0f} mm{side}, 스캔 속도 {scan} %).")
        self._begin_grid_job(grid, self._scan_band_mm(grid), source="RCS", drive=bool(column))

    def _toggle_pause(self) -> None:
        """RCS '일시정지' — 실제 순회·로봇도 같이 멈추고 다시 이어간다.

        ERUT pause/resume 과 같다. 순회가 안 돌 때는 예전처럼 데모
        사이클만 토글한다.

        캘리브레이션(RCS 「정렬 시작」 · ERUT calibrate) 중에는 **차량**을 세우고 잇는다 — 검사
        중에는 지금처럼 로봇 팔(태스크 pause · play)이다(2026-11-12).
        """
        resuming = (self.sequencer.state is SequencerState.PAUSED or self.mark_runner.paused
                    or (self._calibration_in_progress() and self._calibration_paused()))
        if resuming and self.amr.active == "vehicle":
            # 수동 모드(코봇 · 주행)에서는 잇지 않는다 — 차량이 자동 명령을 모두 거절한다(ERUT resume 과 같다).
            why = self._system_mode_blocker()
            if why:
                self.main_screen.show_activity(f"재개 거절 — {why}")
                return
        if self._calibration_in_progress():
            self._toggle_calibration_pause()
            return
        if self.mark_runner.running:
            self._toggle_mark_pause()
            return
        state = self.sequencer.state
        if state is SequencerState.PAUSED:
            self.simulator.start_cycle()
            self.sequencer.resume()
        elif state not in (SequencerState.IDLE, SequencerState.DONE,
                           SequencerState.STOPPED):
            self.sequencer.pause()
            self.simulator.pause_cycle()
        else:
            self.simulator.toggle_pause()

    def _toggle_mark_pause(self) -> None:
        """마킹 일시정지 · 재개 — ERUT pause · resume 과 같은 상태로 맞춘다(2026-12-22)."""
        if self.mark_runner.paused:
            self.erut_session.resume_mark_locally()
            self._resume_erut_marking()
        else:
            self.erut_session.pause_mark_locally()
            self.mark_runner.pause()

    def _apply_speed_ratio(self, raw: Any, source: str = "UI", remember_scan: bool = True) -> None:
        """로봇 전체 동작 속도 비율[%]을 로봇에 보낸다. 2~100.

        노드가 29999 `speed -v` 로 실시간 반영한다. 돌고 있는 동작에도
        바로 먹으므로 스캔 중에 줄여도 된다.

        `remember_scan` 이면(속도 바) 다음 스캔 줄 속도도 이 값이 된다. Cobot 설정 저장은 따로 있는
        「스캔 속도」 칸이 스캔 줄을 맡으므로 False 다 — 저장할 때마다 ERUT 가 준 스캔 속도를 전체
        비율로 덮던 것을 막는다(2026-12-03).
        """
        try:
            percent = int(str(raw).strip())
        except (TypeError, ValueError):
            self.main_screen.show_activity(f"{source} 속도 값을 읽지 못했습니다: {raw!r}")
            return
        if not SPEED_MIN <= percent <= SPEED_MAX:
            self.main_screen.show_activity(
                f"속도 비율은 {SPEED_MIN}~{SPEED_MAX} % 여야 합니다: {percent}"
            )
            return
        self.ros_status.send_value("speed_ratio", percent)
        self._speed_ratio_sent = percent
        self._apply_global_speed(percent)
        # 사람이 바꾼 속도다 — 다음 RCS 작업의 스캔 속도도 이 값이 된다(ERUT 값을 바꾼다).
        if remember_scan:
            self._remember_scan_ratio(percent, source)
        # 전체 비율은 29999 로만 간다 — 스캔 줄(307)은 따로 맞춘다. ERUT 작업 중이면
        # ERUT 속도를 그대로 지킨다(2026-11-11, 예전에는 바가 307 까지 덮었다).
        _sent, scan, scan_source = self._sync_scan_ratio()
        note = (f" — ERUT 작업 중이라 스캔 줄은 ERUT 속도 {scan} % 그대로입니다."
                if scan_source == "ERUT" else "")
        self.main_screen.show_activity(f"{source} 속도 비율 {percent} % 를 로봇에 보냈습니다.{note}")

    def _apply_scan_speed_ratio(self, percent: int) -> None:
        """ERUT 가 보낸 스캔 속도[%]를 ㄹ자 스캔에만 건다 — 레지스터 307 (2026-11-04).

        예전에는 로봇 전체 속도 비율(29999 `speed -v`)로 걸어 3점 측정 · 대기 위치 ·
        홈 이동까지 같이 느려졌다. 이제 스캔 줄(servoj 호)과 줄 바꿈만 이 비율을 따르고,
        스캔 밖 이동은 「작업 속도」 · 펜던트 이동 속도(v_move)로 간다.

        ERUT 작업이 걸려 있는 동안은 이 값이 307 의 주인이다 — 속도 바 · 설정 저장 ·
        재연결 복원이 덮지 않고, play 직전에 다시 써 둔다(`_sync_scan_ratio`, 2026-11-11).
        """
        percent = int(percent)
        if not SPEED_MIN <= percent <= SPEED_MAX:
            self.main_screen.show_activity(
                f"스캔 속도 비율은 {SPEED_MIN}~{SPEED_MAX} % 여야 합니다: {percent}")
            return
        self._erut_scan_ratio = percent
        # 마지막으로 받은 ERUT 속도를 남긴다 — RCS 「검사 시작」도 이 속도로 돈다(2026-11-12).
        self._remember_scan_ratio(percent, "ERUT")
        # 이 신호는 ERUT 구역을 받아 들이는 도중에 온다 — 세션이 아직 일을 등록하기 전일 수
        # 있으므로 「지금 ERUT 작업 중인가」를 따지지 않고 이 값을 바로 쓴다.
        sent = self._send_scan_ratio(percent, "ERUT")
        probe = self._scan_probe_now("ERUT")
        mm_s = f"{probe or self._scan_speed_max(exact=True) * percent / 100:.1f}"
        if sent:
            self.main_screen.show_activity(
                f"ERUT 스캔 속도 {percent} % ({mm_s} mm/s)를 로봇에 보냈습니다 — 스캔 줄에만 걸립니다.")
        else:
            self._add_alarm("E9209", f"ERUT 스캔 속도 {percent} % ({mm_s} mm/s)를 로봇에 보내지 못했습니다 — "
                                     "로봇 연결을 확인하세요. 스캔은 로봇에 남은 속도로 돕니다.")

    def _set_erut_probe_speed(self, mm_s: float) -> None:
        """ERUT speed_mm_s(탐촉자 중심 mm/s)를 남긴다 — 307 을 쓸 때 363 에 0.1 mm/s 로 같이 쓴다(2026-12-15)."""
        self._erut_probe_mm_s = float(mm_s)

    def _scan_probe_now(self, source: str) -> float:
        """지금 스캔 줄에 걸 탐촉자 중심 속도 [mm/s] — ERUT 속도일 때만, 아니면 0(로봇은 307 비율을 쓴다)."""
        if str(source).startswith("ERUT"):
            return float(getattr(self, "_erut_probe_mm_s", 0.0) or 0.0)
        return 0.0

    def _apply_erut_global_speed(self, percent: int) -> None:
        """ERUT scan.speed_pct — 메인 화면 오른쪽 전체 속도 막대(29999 `speed -v`, 스캔 밖 이동)에 건다(2026-12-15).
        스캔 줄(307)은 건드리지 않는다 — 스캔 속도는 speed_mm_s(탐촉자 중심)가 정한다."""
        self.main_screen.set_speed_scale(int(percent))
        self._apply_speed_ratio(int(percent), source="ERUT 전체", remember_scan=False)

    def _scan_ratio_now(self) -> tuple[int, str]:
        """ㄹ자 스캔 줄에 걸어야 할 속도 비율과 그 출처.

        ERUT 작업(준비 · 구간)이 걸려 있으면 ERUT 가 준 값. 아니면 마지막으로 정해진 값 —
        ERUT 에서 받았거나 사람이 속도 바 · 설정으로 바꾼 것 중 나중 것(2026-11-12, 저장해
        두어 다시 켜도 남는다). 그것도 없으면 RCS 가 보낸 전체 속도 비율.
        """
        erut = getattr(self, "_erut_scan_ratio", None)
        if erut is not None and self.erut_session.has_work():
            return int(erut), "ERUT"
        local = getattr(self, "_local_scan_ratio", None)
        if local is not None:
            source = getattr(self, "_local_scan_source", "속도 바")
            return int(local), ("ERUT 마지막" if source == "ERUT" else source)
        bar = getattr(self, "_speed_ratio_sent", None)
        if bar is None:
            bar = self.screens["cobot"].speed_ratio()
        return int(bar), "속도 바"

    def _remember_scan_ratio(self, percent: int, source: str) -> None:
        """다음 작업에 쓸 스캔 줄 속도를 남긴다 — ERUT 값이든 사람이 넣은 값이든 나중 것."""
        self._local_scan_ratio = int(percent)
        self._local_scan_source = str(source)
        self.settings_service.save("scan_speed", {"ratio": int(percent), "source": str(source),
                                                  "mm_s": self._scan_probe_now(source)})
        self._show_scan_ratio_setting(int(percent), str(source))

    def _show_scan_ratio_setting(self, percent: int, source: str) -> None:
        """Cobot 설정 「스캔 속도」 칸에 지금 스캔 줄 속도와 출처를 보인다(2026-12-03 — ERUT 값이 안 보였다)."""
        cobot = getattr(self, "screens", {}).get("cobot")
        if cobot is not None and hasattr(cobot, "set_scan_ratio"):
            # ERUT 속도(363)는 비율로 되돌려 셈하지 않는다 — 150 mm/s 가 76 mm/s 로 보였다(2026-12-30).
            mm_s = self._scan_probe_now(source) or self._scan_speed_max() * int(percent) / 100
            cobot.set_scan_ratio(int(percent), mm_s, source)

    def _set_scan_ratio_by_hand(self, percent: int, source: str = "설정") -> None:
        """Cobot 설정 「스캔 속도」를 손으로 바꿔 저장했다 — 다음 스캔 줄부터 이 값(ERUT 작업 중이면 ERUT 값 그대로)."""
        if not SPEED_MIN <= int(percent) <= SPEED_MAX:
            return
        self._remember_scan_ratio(int(percent), source)
        _sent, scan, scan_source = self._sync_scan_ratio()
        mm_s = f"{self._scan_speed_max() * int(percent) / 100:.0f}"
        if scan_source == "ERUT":
            self.main_screen.show_activity(
                f"스캔 속도 {percent} % ({mm_s} mm/s)를 남겼습니다 — ERUT 작업 중이라 지금 스캔 줄은 ERUT 속도 "
                f"{scan} % 그대로이고, ERUT 작업이 끝난 뒤 RCS 작업부터 씁니다.")
        else:
            self.main_screen.show_activity(f"스캔 속도를 {percent} % ({mm_s} mm/s)로 바꿨습니다 — 다음 스캔 줄부터.")

    def _keep_erut_target(self, geometry: dict) -> None:
        """ERUT 구역의 모재 모양 · 크기를 RCS 검사 대상으로 남긴다(다를 때만, 2026-11-12)."""
        old = self._target_geometry()
        changed = old["shape"] != geometry.get("shape") or any(
            abs(float(old.get(key) or 0.0) - float(geometry.get(key) or 0.0)) > 0.5
            for key in ("diameter", "height", "width", "thickness"))
        if changed:
            self._set_target_geometry(geometry)
        # AGV 노드 형상값(SetParms)은 여기서 넣지 않는다 — RCS 시작 · 차량 설정 저장 때만(2026-12-11 사용자 결정).

    def _restore_erut_target(self, geometry: dict) -> None:
        """ERUT 명령이 왔다 — 화면에서 바꾼 검사 대상을 ERUT 모재로 되돌린다(2026-12-23). 도는 작업은 건드리지 않는다."""
        if self._job_running():
            return
        before = self._target_geometry()["diameter"]
        self._keep_erut_target(geometry)
        after = self._target_geometry()["diameter"]
        if abs(after - before) > 0.5:
            self.main_screen.show_activity(f"ERUT 명령 — 검사 대상 지름을 ERUT 값 {after:,.0f} mm 로 바꿨습니다"
                                           f"(화면에서 넣은 {before:,.0f} mm).")

    def _target_edit_blocker(self) -> str:
        """지금 검사 대상 치수를 바꾸면 안 되는 까닭 — ERUT 일이나 작업이 도는 중이면(2026-12-23)."""
        if self.erut_session.has_work():
            return "ERUT 작업 중이라 치수는 ERUT 값을 씁니다"
        if self._job_running() or self._calibration_in_progress():
            return "작업 중에는 치수를 바꿀 수 없습니다"
        return ""

    def _send_scan_ratio(self, percent: int, source: str) -> bool:
        """307 에 쓰고 화면의 「스캔 줄」 표시를 맞춘다. 보냈는지 돌려준다."""
        sent = self.ros_status.send_value("scan_speed_ratio", int(percent))
        # 363 — 탐촉자 중심 속도(0.1 mm/s). ERUT speed_mm_s 면 그 값, 아니면 0(로봇은 307 을 쓴다) — 2026-12-15.
        # 로봇은 바깥면 반지름의 속도로 읽는다 — 상단면은 안쪽 원에서 그 속도가 나오게 배율만큼 키운다.
        probe = self._scan_probe_now(source)
        self.ros_status.send_value("scan_probe_speed", int(round(probe * self._surface_scale() * 10)))
        self.main_screen.set_scan_speed(int(percent), probe or self._scan_speed_max() * int(percent) / 100,
                                        source, sent)
        self._show_scan_ratio_setting(int(percent), source)
        return sent

    def _sync_scan_ratio(self, alarm: bool = False) -> tuple[bool, int, str]:
        """스캔 줄 속도(307)를 지금 맞는 값으로 다시 쓴다 — (보냈나, 비율, 출처).

        전체 비율을 바꾼 뒤 · 재연결 복원 뒤 · 로봇 play 직전에 부른다. `alarm` 이면 못
        보냈을 때 알람을 띄운다(ERUT 값이 걸려야 하는 자리).
        """
        percent, source = self._scan_ratio_now()
        sent = self._send_scan_ratio(percent, source)
        if not sent and alarm:
            self._add_alarm("E9209", f"스캔 속도 {percent} % ({source})를 로봇에 보내지 못했습니다 — "
                                     "로봇 연결을 확인하세요.")
        return sent, percent, source

    def _show_speed_scale(self, percent: int) -> None:
        """로봇이 실제로 쓰고 있는 속도 비율을 화면에 표시한다.

        펜던트에서 직접 바꿔도 이 값으로 들어온다. Modbus 레지스터 17을
        노드가 읽어 발행한 것이다.
        """
        self.main_screen.set_speed_scale(percent)
        self._speed_scale_percent = int(percent)
        self._apply_global_speed(percent)
        # 접는 시간이 속도 비율을 따라 바뀐다 — ERUT 자기소개의 home_within_ms 를 맞춘다.
        self.erut_session.refresh_info()

    def _apply_global_speed(self, percent: int) -> None:
        """전체 속도 비율 — 코봇(29999 speed -v)과 같은 비율을 차량 주행 · 리프트 속도에도 건다(2026-11-26).

        차량 설정의 주행 속도 · 리프트 속도에 곱해 다음 SetJob · 리프트 명령부터 쓴다(가던 이동은 그대로).
        """
        try:
            percent = int(percent)
        except (TypeError, ValueError):
            return
        if not SPEED_MIN <= percent <= SPEED_MAX:
            return
        self._global_speed_percent = percent
        for adapter in (getattr(self, "_vehicle_amr", None), getattr(self, "_vehicle_lift", None)):
            if adapter is not None:
                adapter.speed_scale = percent / 100.0

    #: 속도 비율 100 % 에서 펴진 자세 → home 이 가장 오래 걸릴 때 [ms].
    #: 시험 기록 최대 약 17초(2026-10-02·06)에 여유를 둔 값.
    HOME_WITHIN_MS_AT_FULL_SPEED = 20_000
    #: 원통 상단면 — 모재 위에서 들어 올려 빼고 내려온다(2026-12-30 잰 값 28 초 · 30 초 넘음).
    HOME_WITHIN_MS_TOP_FACE = 45_000
    #: 예상 검사 시간 계산값(if-0.14 evt/info timings, 노트북 어림용 대표값 — 실측 전 대략값, 2026-11-30).
    #: 대표값 — 속도 막대로 바꾸지 않는다(2026-12-16 사용자, if-0.18 Q-71 · Q-76: 하루 93 번 바뀌어 예상 시간이
    #: 흔들렸고 실제보다 짧았다). 예전 값(2000 · 90000)의 2 배.
    #:   줄 바꿈 한 번: 줄 끝에서 서고(TPAC 신호 대기) 물러섰다 다음 줄 높이로 올라 다시 붙고 센서로 자리를 잡는다
    LINE_SHIFT_MS = 4_000
    #:   구역 시작 전 준비: 거치 풀기 · 아웃트리거 고정 · 리프트 · 대기 위치 → 시작 자세 · 3점 측정 · 원점
    AREA_APPROACH_MS = 180_000
    #:   구역 사이 이동 속도 = 차량 설정 주행 속도(속도 막대 무시)의 1/2 — 정렬 · 고정까지 넣은 대표값
    TRAVEL_SPEED_FACTOR = 0.5

    def _estimate_timings(self) -> dict:
        """evt/info 의 line_shift_ms · travel_speed_mm_s · area_approach_ms (if-0.14, 대표값).

        travel_speed_mm_s 는 모재 x(바깥면) 기준 — 차량은 모재에서 떨어진 바깥 궤적을 돌아 같은 시간에 모재
        위로는 1 / 궤적 배율(_travel_scale)만큼만 간다. 정렬 동작 때문에 실제로는 거의 늘 더 걸린다(최소값).
        """
        out = {"line_shift_ms": self.LINE_SHIFT_MS, "area_approach_ms": self.AREA_APPROACH_MS}
        amr = getattr(self, "_vehicle_amr", None)
        if amr is not None and amr.speed_mps > 0:
            scale = self._travel_scale()
            out["travel_speed_mm_s"] = round(amr.speed_mps * 1000.0 * self.TRAVEL_SPEED_FACTOR
                                             / (scale if scale > 0 else 1.0), 1)
        return out

    def _vehicle_surface_x(self) -> float | None:
        """차량이 구역 사이를 옮겨 가는 중이면 그 자리(모재 x [mm], QR 영점에서), 아니면 None(if-0.18 Q-68).

        차량 위치는 로봇 중심(호 가운데)의 주행 거리다 — 궤적 배율로 나눠 모재 위 거리로, 원통은 둘레 안으로 접는다.
        """
        if not self.amr.moving:
            return None
        scale = self._travel_scale()
        x = float(self.amr.position) / (scale if scale > 0 else 1.0)
        lap = math.pi * self.main_screen.orbit_view.target_dimensions()[0] * 1000.0
        shape, _width = self.main_screen.orbit_view.target_shape()
        if shape != SHAPE_PLATE and lap > 0:
            x %= lap
        return x / self._surface_scale()

    def _home_within_ms(self) -> int:
        """지금 속도 비율에서 home 으로 접는 데 가장 오래 걸리는 시간 [ms].

        접는 동작도 로봇 속도 비율을 그대로 따른다(접을 때 따로 올리지 않는다
        — 2026-10-06 결정). 그래서 100 % 기준값을 비율로 나눠 늘린다. 비율을
        모르면(로봇 값 수신 전) 100 % 로 본다.
        """
        percent = int(getattr(self, "_speed_scale_percent", 0) or 100)
        percent = max(SPEED_MIN, min(SPEED_MAX, percent))
        full = self.HOME_WITHIN_MS_TOP_FACE if self._top_face() else self.HOME_WITHIN_MS_AT_FULL_SPEED
        ms = full * 100 / percent
        return int(-(-ms // 1000) * 1000)        # 초 단위로 올림

    def _remember_joint(self, values: list) -> None:
        """마지막으로 받은 관절값을 기억한다."""
        self._last_joint = list(values)

    def _show_tcp_pose(self, values: list) -> None:
        """현재 TCP 자세를 수동 제어 화면에 표시한다."""
        previous = getattr(self, "_last_tcp_pose", None)
        if previous is None or self._tcp_distance(previous, values) > self.TCP_STILL_MM:
            self._tcp_moved_at = time.monotonic()
        self._last_tcp_pose = list(values)
        self._on_pause_tick()
        formatted = self._format_pose(values)
        self.cobot_manual_screen.apply_tcp(formatted)

    def _show_tcp_pose_zero(self, values: list) -> None:
        """원점 기준 상대 자세(cur-zero)를 화면에 표시한다.

        검사 좌표는 이 값이다. 베이스 프레임 좌표(`tcp_pose`)는 모니터링용이다.
        """
        self.cobot_manual_screen.apply_zero_point(self._format_pose(values))
        if len(values) >= 3:
            # 로봇 태스크(dus_init.script)가 베이스 좌표계로 cur-zero를 낸다.
            # v3부터 원점이 Y+ 에서 Y- 로 바뀌어(dus_probe_l.script), 첫 패스가
            # Y- 에서 Y+ 로 움직인다 — cur-zero(rel_y)를 부호 그대로 넘긴다.
            # 화면에서 어느 쪽이 되는지는 RectWorkView.to_px()가 정한다(원점을
            # 오른쪽 끝에 그리도록 뒤집어 둠). 가로 = Y, 세로 = +Z(위 +).
            # register_map.txt 4항 참고.
            # 현재 위치는 **항상** 그린다. 스캔 중이 아니면 로봇이 0 을
            # 보내므로 점이 영점에 가만히 서 있게 된다 — 표시가 생겼다
            # 없어졌다 하는 것보다 그쪽이 읽기 쉽고, 같은 값을 받는 TPAC
            # 쪽과도 어긋나지 않는다.
            # 홈 이동·태스크 정지 뒤에는 레지스터에 마지막 스캔 좌표가 굳어
            # 남는다 — 생존 카운터가 다시 움직일 때까지는 그리지 않는다.
            if not getattr(self, "_position_stale", False):
                # ㄹ자 줄 위에서는 가로를 로봇이 내는 **호 위 거리**(286)로 그린다 — 경로 폭이 곧
                # 호 길이라 점이 선을 따라간다. 베이스 Y 변위(현)는 호 위 거리에 비례하지 않아
                # 줄 가운데서 점이 앞서거나 처졌다(2026-11-09). 세로는 원점 기준 높이 그대로.
                along_arc = self._arc_position_mm()
                if along_arc is not None:
                    self.main_screen.apply_wall_position(along_arc, values[2], along_arc=True)
                else:
                    self.main_screen.apply_wall_position(values[1], values[2])

    @staticmethod
    def _format_pose(values: list) -> dict[str, str]:
        """[X, Y, Z, Rx, Ry, Rz] 배열을 화면이 쓰는 성분별 문자열로 바꾼다.

        단위는 항목명에 이미 표시되므로 값에는 붙이지 않는다.
        """
        axes = ("x", "y", "z", "rx", "ry", "rz")
        return {axis: f"{value:.1f}" for axis, value in zip(axes, values)}

    #: 로봇 기준 위치 레지스터(스캔 대기 310~315 · 그리퍼 부착 316~321 · 홈 322~327). RCS 는 더는 저장하지
    #: 않는다(2026-12-08 — 조그 / 위치 저장 화면을 없앴다). 붙을 때마다 0 을 써 펜던트 값(Standby_joint ·
    #: gripper_target_pose · Home_joint)을 쓰게 한다 — 예전에 RCS 가 쓴 값이 레지스터에 남아 있을 수 있다.
    PENDANT_POSE_TARGETS = ("standby_joint", "start_pose", "home_joint")

    def _restore_robot_settings(self, connected: bool) -> None:
        """로봇에 붙으면 저장해 둔 값을 레지스터에 다시 쓴다.

        레지스터는 전원을 내리면 사라진다. 설정 화면의 속도를 다시 올려야 태스크가 같은 값으로
        동작한다. 기준 위치 칸은 비운다(PENDANT_POSE_TARGETS).
        """
        if not connected:
            return

        restored = []
        for target in self.PENDANT_POSE_TARGETS:
            self.ros_status.send_pose(target, [0] * 6)

        cobot = self.screens["cobot"]
        # 속도 바의 mm/s 는 ㄹ자 스캔 속도로 보인다 — 홀더 중심 기준 100 % 속도(2026-12-08, 지름 · 홀더에
        # 따라 다르다). 스캔 외 이동 속도(작업 속도)는 따로라 바의 기준이 아니다(2026-11-04).
        self.main_screen.set_base_speed(self._scan_speed_max())
        for value, name in ((cobot.linear_speed(), "linear_speed"),
                            (cobot.speed_ratio(), "speed_ratio")):
            if self.ros_status.send_value(name, int(value)):
                restored.append(name)
        self._speed_ratio_sent = int(cobot.speed_ratio())
        # 스캔 줄 속도(307)는 전체 비율과 따로 — ERUT 작업 중이면 ERUT 값을 다시 쓴다.
        # 예전에는 재연결 복원이 307 을 저장해 둔 비율로 덮어 ERUT 속도가 소리 없이 풀렸다.
        if self._sync_scan_ratio(alarm=self.erut_session.has_work())[0]:
            restored.append("scan_speed_ratio")

        if restored:
            self.cobot_manual_screen.activity_label.setText(
                f"저장된 설정을 로봇에 다시 적용했습니다: {', '.join(restored)}"
            )

    #: 로봇을 움직이는 명령 — 주행 수동(1)에서는 거절한다(2026-12-09). 정지 · 일시정지 · 전원 · 알람 복구는 늘 받는다.
    ROBOT_MOTION_COMMANDS = frozenset({"play", "home", "rest", "move_standby", "move_gripper",
                                       "attach_gripper_5", "attach_gripper_8",
                                       "start_scan_task", "start_mark_task"})

    def _robot_mode_blocker(self) -> str:
        """차량 PLC 모드가 주행 수동(1)이면 로봇을 움직이지 않는다 — 그 까닭, 아니면 "" (2026-12-09).

        모드 0(코봇 수동)은 로봇 · 리프트 · 아웃트리거, 1(주행 수동)은 차량 주행, 2(자동)는 RCS 작업이다. 차량 제어를
        「더미」로 둔 시험과 모드를 모를 때(진단이 안 옴)는 막지 않는다.
        """
        if self._vehicle_mode() == "dummy" or self.vehicle.plc_mode != 1:
            return ""
        return ("차량이 「주행 수동」 모드라 로봇은 움직이지 않습니다 — 차량 조작반에서 「코봇 수동」이나 「자동」으로 바꾸세요")

    def _popup_refusal(self, title: str, text: str) -> None:
        """거절 까닭을 팝업으로 안내한다 — 모달이 아니다(다른 조작을 막지 않는다). 알림 줄에도 남긴다."""
        self._last_popup = (title, text)
        self.main_screen.show_activity(f"{title} — {text}")
        box = getattr(self, "_refusal_box", None)
        if box is None:
            box = self._refusal_box = QMessageBox(self)
            box.setIcon(QMessageBox.Icon.Warning)
            box.setStandardButtons(QMessageBox.StandardButton.Ok)
            box.setModal(False)
        box.setWindowTitle(title)
        box.setText(text)
        box.show()
        box.raise_()

    def _handle_cobot_command(self, command: str) -> None:
        """수동 제어 화면의 명령을 robot/dashboard/* 서비스로 보낸다."""
        if command == "home":
            # 메인 화면 '로봇 홈'과 같은 규칙 — 로봇이 동작 중이면 무시한다.
            self._request_home()
            return
        if command == "attach_gripper":
            self._request_attach_gripper()
            return
        why = self._robot_mode_blocker() if command in self.ROBOT_MOTION_COMMANDS else ""
        if why:
            self._popup_refusal("로봇 동작 거절", why)
            self.cobot_manual_screen.activity_label.setText(why)
            return
        if command in self.ros_status.COMMAND_SERVICES:
            self.ros_status.call_command(command)
        else:
            self.cobot_manual_screen.activity_label.setText(
                f"'{command}'에 연결된 명령이 없습니다."
            )

    # ---- 그리퍼 부착 (2026-12-24) — 모재에 붙여 놓고 프로브 상태를 본다 -------------------------------
    #: 고른 홀더 → 노드 명령. 볼 밀착 센서(툴 DI)가 홀더마다 다르다.
    ATTACH_COMMANDS = {5: "attach_gripper_5", 8: "attach_gripper_8"}
    #: 부착 결과(레지스터 365).
    ATTACH_TOUCHED, ATTACH_NOT_FOUND, ATTACH_SENSOR_ON = 2, 3, 4

    def _attach_blocker(self) -> str:
        """그리퍼 부착을 보내면 안 되는 까닭 — 없으면 ""."""
        if not getattr(self, "_robot_link_up", False):
            return "로봇에 연결되어 있지 않습니다."
        why = self._robot_mode_blocker()
        if why:
            return why
        if self._robot_busy() or self._wrapup_active():
            return "작업이나 로봇 태스크가 도는 중입니다 — 먼저 「정지」로 멈추세요."
        if (not getattr(self, "_robot_at_home", False) or getattr(self, "_home_move_pending", False)
                or self._arm_on_park_path() or not self._robot_still()):
            return "로봇이 홈에 있지 않습니다. 먼저 「로봇 홈」으로 로봇을 홈에 보낸 뒤 다시 누르세요."
        if getattr(self, "_nosensor", False):
            return ("Cobot 설정이 「논센서 태스크」로 되어 있습니다 — 센서가 닿아야 멈추는 동작이라 센서판에서만 "
                    "할 수 있습니다.")
        if int(float(self._work_area_extra.get("eoat_type") or 0)) not in self.ATTACH_COMMANDS:
            return "장착 홀더가 「노그리퍼」로 되어 있습니다 — Cobot 설정에서 5축 · 8축 홀더를 먼저 고르세요."
        if self.amr.active == "vehicle":
            why = self._vehicle_unsecured_reason()
            if why:
                return f"{why} — 아웃트리거를 고정하고 차량 · 리프트가 멈춘 뒤 다시 누르세요."
        elif any(m.moving for m in (self.amr, self.lift, self.outrigger)):
            return "차량 · 리프트 · 아웃트리거가 움직이는 중입니다 — 멈춘 뒤 다시 누르세요."
        return self._robot_not_normal_reason()

    def _request_attach_gripper(self) -> None:
        """「그리퍼 부착」 — 로봇이 홈일 때만 부착 위치로 보내고, 센서가 닿으면 로봇이 스스로 선다.

        안 되면 까닭을 팝업으로 알리고 거절한다. 조건이 풀리기를 기다렸다 보내지 않는다 — 벽으로 가는 동작이라
        누른 때에만 움직인다.
        """
        why = self._attach_blocker()
        if why:
            self._popup_refusal("그리퍼 부착 거절", why)
            self.cobot_manual_screen.activity_label.setText(why)
            return
        holder = int(float(self._work_area_extra.get("eoat_type") or 0))
        self.main_screen.show_activity(f"그리퍼 부착 — {holder}축 홀더를 모재로 보냅니다. 센서가 닿으면 멈춥니다.")
        self.ros_status.call_command(self.ATTACH_COMMANDS[holder])
        self._attach_pending = True

    def _on_attach_command_result(self, name: str, ok: bool, message: str) -> None:
        if name not in self.ATTACH_COMMANDS.values() or ok:
            return
        self._attach_pending = False
        self._popup_refusal("그리퍼 부착 거절", str(message))

    def _on_attach_state(self, state: int) -> None:
        """부착 결과(365)가 왔다 — RCS 가 보낸 부착일 때만 알린다(연결 때 들어오는 지난 값은 넘긴다)."""
        if not getattr(self, "_attach_pending", False) or state not in (
                self.ATTACH_TOUCHED, self.ATTACH_NOT_FOUND, self.ATTACH_SENSOR_ON):
            return
        self._attach_pending = False
        if state == self.ATTACH_TOUCHED:
            text = ("그리퍼 부착 완료 — 센서가 닿아 멈췄습니다. 프로브 상태를 확인한 뒤 「로봇 홈」으로 되돌리세요.")
            self.main_screen.show_activity(text)
        elif state == self.ATTACH_NOT_FOUND:
            text = ("모재에 닿지 않아 멈췄습니다 — 끝까지 전진해도 센서가 켜지지 않았습니다. 「로봇 홈」으로 되돌린 뒤 "
                    "모재 위치 · 리프트 높이 · 밀착 센서를 확인하세요.")
            self._popup_refusal("그리퍼 부착 실패", text)
        else:
            text = ("출발하기 전부터 밀착 센서가 켜져 있어 움직이지 않았습니다 — 홀더가 눌려 있는지, 센서와 장착 홀더 "
                    "설정이 맞는지 I/O 화면에서 확인하세요.")
            self._popup_refusal("그리퍼 부착 실패", text)
        self.cobot_manual_screen.activity_label.setText(text)

    def _send_linear_speed(self, scope: str, values: dict) -> None:
        """Cobot 설정을 저장할 때 작업 속도를 로봇에도 반영한다."""
        if scope != "cobot":
            return
        # 작업 속도(movel v)는 운영 기준상 100 mm/s 를 넘길 수 없다(가속도 400 mm/s^2). 로봇
        # 태스크도 같은 값으로 자르지만, 넘는 값을 아예 보내지 않는다.
        speed = values.get(CobotSettingsScreen.SPEED_FIELD)
        if speed is not None and self.ros_status.writable("linear_speed"):
            capped = min(int(speed), MAX_LINEAR_SPEED_MM_S)
            if capped != int(speed):
                self.main_screen.show_activity(
                    f"작업 속도(스캔 외 이동)를 안전 상한 {MAX_LINEAR_SPEED_MM_S} mm/s 로 제한했습니다."
                )
            self.ros_status.send_value("linear_speed", capped)

        # 속도 비율은 29999로 실시간 반영되는 경로를 탄다. 스캔 줄은 「스캔 속도」 칸이 맡는다 — 손으로
        # 바꿨을 때만 바꾼다(그대로 저장하면 ERUT 가 준 값이 남는다, 2026-12-03).
        # 손으로 고친 스캔 속도는 먼저 읽어 둔다 — 전체 비율을 보내면 307 도 다시 써지며 칸이 그 값으로 바뀐다.
        cobot = self.screens["cobot"]
        edited_scan = cobot.scan_ratio() if cobot.scan_ratio_edited() else None
        ratio = values.get(CobotSettingsScreen.RATIO_FIELD)
        if ratio is not None:
            self._apply_speed_ratio(ratio, source="설정", remember_scan=False)
        if edited_scan is not None:
            self._set_scan_ratio_by_hand(edited_scan, "설정")

    def _show_eoat_choice(self, eoat_type) -> None:
        """Cobot 설정의 「장착 EOAT」 목록을 지금 값에 맞춘다(신호 없이)."""
        cobot = getattr(self, "screens", {}).get("cobot")
        if cobot is not None:
            cobot.set_eoat_type(eoat_type)

    def _apply_eoat_choice(self, probes: int) -> None:
        """Cobot 설정에서 장착 EOAT(0 · 5 · 8)를 골랐다 — 저장하고 로봇에 바로 보낸다.

        ERUT 규격에는 EOAT 종류 칸이 없다(if-0.9). 예전에는 MC 시험 도구가 보냈는데
        MC 를 빼면서 고를 곳이 없어져, 저장된 0 이 그대로 로봇 264 로 가 RCS 로 돌리면
        EOAT 오프셋(eoat5_offset 등)이 안 걸렸다(2026-10-14). 그래서 RCS 설정에서 고른다.

        값은 작업 영역 설정(work_area.eoat_type)에 둔다 — 작업을 시작할 때
        _fill_from_local_setup 이 여기서 채운다. 유효 커버(eoat_w/h)와 스캐너 밴드(258)도
        같이 바꾼다(세로 = Cobot 설정의 스캔 상승 높이 제한). 작업 중이면 지금 구간의
        로봇 값이 중간에 바뀌므로 받지 않고 목록을 되돌린다.
        """
        current = int(float(self._work_area_extra.get("eoat_type") or 0))
        names = dict(CobotSettingsScreen.EOAT_CHOICES)
        probes = int(probes)
        if probes == current:
            return
        if self._job_running() or self._robot_task_running():
            self._show_eoat_choice(current)
            message = "작업 중에는 장착 홀더를 바꿀 수 없습니다 — 작업을 마친 뒤 바꾸세요."
            self.main_screen.show_activity(message)
            self._add_alarm("E9405", message)
            return
        extra = dict(self._work_area_extra)
        extra["eoat_type"] = float(probes)
        width, height, scan_h, overlap = self.main_screen.rect_view.work_area()
        if probes in PROBE_COVERAGE_MM:
            cover_w, cover_h = PROBE_COVERAGE_MM[probes]
            extra["eoat_w_mm"] = cover_w
            extra["eoat_h_mm"] = cover_h
            # EOAT 를 골랐으면 스캐너 밴드(258)도 그 세로 커버다(_scan_band_mm).
            scan_h = extra["eoat_h_mm"]
        else:
            extra["eoat_w_mm"] = 0.0
            extra["eoat_h_mm"] = 0.0
        self._send_work_area(width, height, scan_h, overlap, **extra)
        self.main_screen.show_activity(
            f"장착 홀더를 {names.get(probes, probes)}(으)로 바꿨습니다.")

    #: 스캔을 띄우고 멈추는 명령. 실패가 메인 화면에도 보여야 한다.
    _SCAN_COMMANDS = ("play", "stop", "remote_control_on",
                      "load_mark_task", "load_scan_task", "home",
                      "start_scan_task", "start_mark_task")

    def _show_command_result(self, name: str, success: bool, message: str) -> None:
        """명령 결과를 요청한 화면의 안내 문구로 보여준다."""
        text = message if success else f"실패: {message}"
        if name in ("connect", "disconnect"):
            # 연결 설정 화면에서 누른 경우 결과가 거기 보여야 한다.
            self.screens["connection"].set_link_message(text)
            self.cobot_manual_screen.activity_label.setText(text)
        elif name in ("load_scan_task", "load_mark_task") and success:
            self.screens["cobot"].set_task_status(message)
            self.cobot_manual_screen.activity_label.setText(text)
        elif name in self._SCAN_COMMANDS:
            # 스캔을 띄우는 명령이다. 실패하면 **작업 중인 사람이 보는 곳**
            # 에도 띄운다 — 예전에는 코봇 수동 화면에만 남아서, 메인 화면
            # 에서는 "로봇 스캔을 시작합니다" 만 뜨고 로봇은 가만히 있는데
            # 이유를 알 수 없었다.
            self.cobot_manual_screen.activity_label.setText(text)
            if not success:
                self.main_screen.show_activity(f"로봇 {name} 실패: {message}")
                self._add_alarm("E9206", f"로봇 {name} 실패: {message}")
                # 출발 확인(_check_robot_started)이 까닭으로 싣는다.
                self._last_scan_command_failure = f"로봇 {name} 실패: {message}"
        elif name == "task_status":
            # _execute_dash_cmd가 "[task -s] Result: ..." 로 감싸 보내므로
            # 표시용으로는 결과값만 뽑아 보여준다.
            if success:
                text = message.split("Result: ", 1)[-1]
            self.screens["cobot"].set_task_status(text)
        else:
            self.cobot_manual_screen.activity_label.setText(text)

    # scan_state 의 4번째 값(레지스터 293) — 로봇의 발행 스레드가 주기마다
    # 1 씩 올리는 생존 카운터다. 태스크가 멈추면 이 값이 그대로 굳는다.
    # 그때 마지막 좌표를 화면에 남겨 두면 지금도 거기 있는 것처럼 보이므로,
    # 잠시 안 바뀌면 현재 위치를 대기 자리로 되돌린다.
    _ALIVE_INDEX = 3
    _ALIVE_STALL_LIMIT = 10        # 10Hz 기준 약 1 초

    def _handle_alive(self, values: list) -> None:
        """로봇이 좌표 발행을 멈췄는지 생존 카운터로 본다."""
        if len(values) <= self._ALIVE_INDEX:
            return
        alive = int(values[self._ALIVE_INDEX])
        if alive != getattr(self, "_last_alive", None):
            if getattr(self, "_last_alive", None) is not None:
                self._position_stale = False    # 다시 좌표를 낸다
            self._last_alive = alive
            self._alive_stall = 0
            return
        self._alive_stall = getattr(self, "_alive_stall", 0) + 1
        if self._alive_stall == self._ALIVE_STALL_LIMIT:
            self._park_position()

    # scan_state(레지스터 290~299)의 10번째 값 — 센서판 probe_c/l/r 이
    # 벽 접촉을 못 찾고 halt() 하기 직전에 남긴다(config/modbus_registers.json
    # 참고). 0=정상, 그 외는 실패 코드.
    _PROBE_ERROR_INDEX = 9
    #: 299 값 → (ERUT 장애 code, name, 화면 문구, error 에 더 싣는 칸).
    #: 탐촉자가 벽에 안 닿는 것은 어느 장비에나 생기므로 공통 번호 E3001
    #: PROBE_CONTACT_FAILED 에 어느 탐촉자인지(probe)를 싣는다(if-0.9 탭11 Q-26 —
    #: ERUT 제안). 스캔 중 접촉을 잃음 E3002 · 마킹 자리 접촉 실패 E3003 도 if-0.10
    #: 표준 번호다(Q-33 — 예전 3S E9106 · E9105). 둘 다 가운데 눌림 센서로 본다.
    #: 나머지는 3S 제조사 대역 E9xxx 다. 문구는 detail 로 싣는다.
    _PROBE_ERROR_MESSAGES = {
        1: ("E3001", "PROBE_CONTACT_FAILED", "센터 프로브 벽 접촉 실패", {"probe": "center"}),
        2: ("E3001", "PROBE_CONTACT_FAILED", "좌측(원점) 프로브 벽 접촉 실패", {"probe": "left"}),
        3: ("E3001", "PROBE_CONTACT_FAILED", "우측 프로브 벽 접촉 실패", {"probe": "right"}),
        4: ("E9104", "ARC_ZERO", "호 길이가 0 — 작업 영역 값을 확인하세요", {}),
        5: ("E3003", "MARKER_CONTACT_FAILED", "마킹 자리에서 벽 접촉을 찾지 못했습니다",
            {"probe": "center"}),
        # v5 (servoj 스캔) — 호를 도는 동안 눌림을 계속 확인한다.
        6: ("E3002", "PROBE_CONTACT_LOST", "스캔 중 접촉(눌림)을 유지하지 못해 멈췄습니다 — 보정 한계(press_max) 초과",
            {"probe": "center"}),
        7: ("E9107", "SCAN_IK_FAILED", "스캔 호 경로에 역기구학 해가 없어 멈췄습니다 — 로봇 위치·자세를 확인하세요", {}),
        # v5 인터락 — 차량 고정 확인(레지스터 309)을 기다리다 시간이 넘었다.
        8: ("E9108", "VEHICLE_HOLD_TIMEOUT", "차량 고정 확인을 못 받아 로봇이 멈췄습니다 — 아웃트리거 고정·차량 정지를 확인하세요", {}),
        # v6 — 줄 수가 펜던트 Loop 한도(200)를 넘었다. RCS 가 ERUT 요청을 먼저 거르므로
        # 보통은 펜던트에서 값을 직접 바꿨을 때만 난다.
        # v7(2026-12-22) — RCS 생존 신호(364)가 15 초 멈춰 로봇이 스스로 섰다.
        10: ("E9110", "RCS_SIGNAL_LOST", "RCS 신호가 끊겨 로봇이 스스로 멈췄습니다 — RCS PC · 로봇 통신을 확인하세요", {}),
        9: ("E9109", "SCAN_ROWS_OVER_LIMIT", "줄 수가 로봇 한도를 넘었거나 스캔 줄 목록이 맞지 않아 멈췄습니다 — "
            "구역 높이·이동높이·줄 목록을 확인하세요", {}),
    }

    def _handle_probe_error(self, values: list) -> None:
        """작업면(벽) 감지 실패를 알람 목록 + MQTT evt/error 로 내보낸다.

        로봇이 halt() 전에 레지스터 299에 코드를 남기고, 다시 dus_init이
        돌 때만 0으로 되돌린다 — 그래서 값이 **바뀔 때만** 알린다(같은
        코드가 10Hz로 계속 들어와도 알람이 반복해서 쌓이지 않게).
        erut_session.raise_error()는 이미 있는 경로를 그대로 쓴다 — level이
        "stop"이면 로봇도 같이 세우고(halt()로 이미 서 있어 중복이지만
        멱등하다), MQTT evt/error 로 나간다.
        """
        if len(values) <= self._PROBE_ERROR_INDEX:
            return
        code = int(values[self._PROBE_ERROR_INDEX])
        prev_code = getattr(self, "_last_probe_error_code", 0)
        if code == prev_code:
            return
        self._last_probe_error_code = code

        if code == 0:
            if prev_code in self._PROBE_ERROR_MESSAGES:
                err_code, err_name, _text, _fields = self._PROBE_ERROR_MESSAGES[prev_code]
                # 발생 때와 같은 code 에 cleared=true (if-0.3 부터).
                self.erut_session.raise_error({
                    "code": err_code, "name": err_name, "cleared": True,
                })
            return

        err_code, err_name, text, fields = self._PROBE_ERROR_MESSAGES.get(
            code, (f"E91{code:02d}", "ROBOT_TASK_STOPPED", "로봇 태스크가 멈췄습니다", {}))
        self.main_screen.show_activity(f"{text} (로봇 오류 {code})")
        self._add_alarm(err_code, text)
        if err_code in self.erut_session.error_codes():
            # 같은 장애를 이미 알렸다(예: 같은 코드가 다른 경로로 먼저 올라왔다) — 두 번 내지 않는다.
            return
        self.erut_session.raise_error({
            "code": err_code, "name": err_name,
            "level": "stop", "recovery": "reset_required", "detail": text, **fields,
        })

    # 스캔 진행 상태(290)에서 "원점 도착, 시작 신호 대기"를 뜻하는 값.
    # dus_goto_zero.script 가 세우고, 레지스터 267 에 1 이 들어오면 푼다.
    _SCAN_STATE_INDEX = 0
    _STATE_AT_ORIGIN = 7
    #: 로봇이 차량 고정 확인(레지스터 309)을 기다리는 중 (v5 dus5_init/goto_zero).
    _STATE_WAIT_VEHICLE = 14

    def _handle_vehicle_wait(self, values: list) -> None:
        """로봇이 차량 고정을 기다리며 서 있으면 한 번 알린다.

        이 상태로 오래 서 있으면 원인을 알기 어렵다 — 아웃트리거가 안
        고정됐거나, 차량 상태가 안 들어와 RCS 가 309 를 못 세운 것이다.
        """
        if not values:
            return
        waiting = int(values[self._SCAN_STATE_INDEX]) == self._STATE_WAIT_VEHICLE
        if waiting == getattr(self, "_robot_waiting_vehicle", False):
            return
        self._robot_waiting_vehicle = waiting
        if waiting:
            why = self._vehicle_unsecured_reason()
            self.main_screen.show_activity(
                f"로봇이 차량 고정 확인(309)을 기다립니다 — {why}." if why else
                "로봇이 차량 고정 확인(309)을 기다립니다 — 아웃트리거 고정·차량 정지를 확인하세요.")

    #: 스캔 상태(290)에서 오류를 뜻하는 값.
    _STATE_ERROR = 9
    #: scan_state 에서 zero_ok(294)·probe_error(299) 자리.
    _ZERO_OK_INDEX = 4
    _PROBE_ERROR_INDEX = 9

    def _on_probe_result(self, values: list) -> None:
        """3점 측정 결과(300~305)를 들고 있는다. 측정 횟수(304)가 늘면 물(접촉)을 다시 본다 — 290 은 그대로 3 이다."""
        self._probe_result = [int(v) for v in values]
        last = getattr(self, "_last_scan_state", None)
        if last:
            self._track_erut_contact(last)

    def _on_probe_poses(self, values: list) -> None:
        """접촉 자세(330~355)를 들고 있는다."""
        self._probe_poses = [int(v) for v in values]
        # 349 = 플랜지 → 홀더 중심 거리 — 100 % 스캔 속도(홀더 중심 기준)가 바뀔 수 있다.
        self._scan_speed_max_changed()

    # ---- ERUT 캘리브레이션 = 차량 QR 정렬 (2026-11-24 · 12-01 끝의 아웃트리거 고정은 뺐다) ----------
    def _run_calibration(self, geometry: dict) -> None:
        """ERUT 캘리브레이션: 차량이 QR 마커에서 좌표계 원점을 잡는다 — geometry{shape, diameter, height[, width]} [mm].

        한 바퀴는 **작업자가 수동으로** 돈다(2026-11-24). 그 뒤 차량을 QR 앞에 가져다 두면 기다린다. calibrate 가
        오면 RCS 는 차량에 QR 정렬만 시키고(measure_lap mode ALIGN — 방향 · 거리), 끝나면 바로 결과(evt/complete)를
        낸다 — 그다음 prepare 를 받는다. 아웃트리거는 고정하지 않는다(2026-12-01) — 다음 start 에서 차량이 구역
        가운데로 옮겨 가 그 자리에서 고정한다(예전에는 고정했다가 start 의 FINISH 로 바로 풀었다). 한 바퀴 측정(LAP)은 쓰지 않는다. 원통 · 곡판 같다
        (곡판은 QR 이 판 가운데이고 스캔 때 차량이 더 움직이지 않는다). 좌표 x 는 규격대로 원통은 QR(원점),
        곡판은 판 왼쪽 끝이 0 이다.

        로봇의 3점 측정은 여기서 하지 않는다 — 구간 검사(start) 안에서 한다.
        순서: 모재 지름으로 작업 영역 반지름을 고친다 → 리프트를 내리고 작업 끝(FINISH) → 로봇이 홈인지 확인
        → QR 정렬 → 결과. 한도는 차량 설정 「정렬 최대 시간」(ERUT 에 알리는 calibrate 시간도
        같다). 캘리브레이션 중에는 일시정지 · 정지가 차량을 맡는다.
        """
        # 좌표계를 새로 잡는다 — 앞서 끝낸 구간 표시는 지운다.
        self._erut_done_sections = set()
        self._erut_done_zones = set()
        # ERUT 의 diameter 는 **바깥 지름**이다(곡판은 바깥면 반경 × 2). 검사 대상 바깥 지름을
        # 바꾸면 로봇 반지름도 그 절반이 된다(_outer_radius_mm) — 두께는 쓰지 않는다.
        self._set_target_geometry(geometry)
        diameter_mm = float(geometry.get("diameter") or 0.0)
        plate = geometry.get("shape") == SHAPE_PLATE
        self.main_screen.set_pause_override(False)
        limit_s = int(self.screens["vehicle"].align_time_s())
        self.erut_session.refresh_info()
        self._calibration_lap = {"mode": "ALIGN", "plate": plate, "start": self.amr.position,
                                 "limit_s": limit_s,
                                 # 한 바퀴는 작업자가 돌아 RCS 가 잰 둘레가 없다 — 원통은 π × 바깥 지름을 싣는다.
                                 "circumference_mm": 0.0 if plate else math.pi * diameter_mm}
        self.main_screen.show_activity(
            f"캘리브레이션: {SHAPE_NAMES.get(geometry.get('shape'), '원통')}(지름 {diameter_mm:g} mm) — 차량이 "
            "영점(x 0)의 QR 마커에 맞춰 정렬합니다"
            f"(한 바퀴는 작업자가 미리 돕니다 · 최대 {limit_s} s).")
        self._drive_calibration_lap()

    def _drive_calibration_lap(self) -> None:
        """리프트를 내리고 작업 끝(FINISH)을 보낸 뒤, 로봇이 홈에 서면 QR 정렬."""
        if not self._calibration_active():
            return
        self._prepare_to_drive(
            lambda: self._defer_until_robot_idle("캘리브레이션 QR 정렬", self._start_calibration_lap,
                                                 kind="drive"),
            # 일시정지·abort 면 버린다(calibrating 이 거짓) — 재개가 처음부터 다시 부른다.
            guard=lambda: "go" if self._calibration_active() else "drop")

    def _start_calibration_lap(self) -> None:
        lap = getattr(self, "_calibration_lap", None)
        if lap is None or not self._calibration_active():
            return
        if self.amr.active == "vehicle":
            if self.vehicle.supports("measure_lap"):
                self._start_measured_lap(lap)
                return
            # 실제 차량인데 정렬 명령이 없다 — 원점을 잡았다고 할 수 없다.
            self._calibration_lap = None
            self._finish_calibration(
                False, "이 차량 프로그램 판은 QR 정렬을 지원하지 않아 원점을 잡지 못했습니다")
            return
        # 차량 없는 모의(더미 차량) — 정렬하는 셈 치고 잠깐 뒤 놓인 자리를 원점(QR)으로 잡는다. 그 사이
        # 일시정지 · 정지가 먹는다(예전에는 아웃트리거 고정 시간이 그 틈이었다 — 2026-12-01 고정을 뺐다).
        def aligned() -> None:
            if getattr(self, "_calibration_lap", None) is lap and self._calibration_active():
                self._secure_after_align(lap, "놓인 자리를 원점(QR)으로 잡았습니다(차량 없음 · 모의)")
        # 창에 딸린 타이머로 건다 — QTimer.singleShot 은 창이 닫힌 뒤에도 불려 사라진 객체를 만졌다.
        _call_later(self, self.DUMMY_ALIGN_MS, aligned)

    #: 더미 차량의 QR 정렬 흉내 시간 [ms].
    DUMMY_ALIGN_MS = 1000

    # ---- QR 정렬 (MeasureLap mode ALIGN) ------------------------------------------------
    def _lap_timer(self) -> QTimer:
        timer = getattr(self, "_measured_lap_timer", None)
        if timer is None:
            timer = self._measured_lap_timer = QTimer(self)
            timer.setSingleShot(True)
            timer.timeout.connect(self._measured_lap_timeout)
        return timer

    @staticmethod
    def _lap_name(_lap: dict | None = None) -> str:
        """작업자 알림에 쓰는 이름 — 캘리브레이션은 QR 정렬 하나다(한 바퀴는 작업자가 돈다)."""
        return "QR 정렬"

    def _start_measured_lap(self, lap: dict) -> None:
        """measure_lap(mode ALIGN) — 진행 · 결과는 차량 상태의 lap_* 로 본다(_track_measured_lap)."""
        before = self.vehicle.last_status
        # 보내기 전 상태 — 그때 이미 DONE 이던(지난 정렬의) 결과를 이번 것으로 잘못 보지 않게.
        lap.update(measured=True, job_id=self.vehicle.new_job_id("ALN"), running_seen=False, paused=False,
                   accepted=False, vehicle_paused=False, job_before=str(before.get("job_id") or ""),
                   lap_before=str(before.get("lap_state") or ""), left_before=False)
        limit_s = int(lap.get("limit_s") or 0)
        if limit_s:
            self._lap_timer().start(limit_s * 1000)
        self.main_screen.show_activity(
            "캘리브레이션 QR 정렬 — 차량이 QR 마커에 맞춰 방향 · 거리를 맞춥니다"
            + (f", 최대 {limit_s} s" if limit_s else ""))
        self._send_align(lap)

    def _send_align(self, lap: dict) -> None:
        """measure_lap ALIGN 을 보낸다. 다시 보낼 때(아웃트리거가 덜 올라가 거절됨)는 새 job_id 로 보낸다."""
        if lap.get("align_retries"):
            lap["job_id"] = self.vehicle.new_job_id("ALN")
        # 주행(SetJob)과 같이 **저장한** 차량 설정 값을 쓴다 — 입력칸의 저장 안 한 값이 아니라(2026-11-24).
        amr = self._vehicle_amr
        # ALIGN 속도는 0.01 ~ 0.98 m/s 만 받는다(AGV 2026-11-30 판).
        speed = min(amr.effective_speed_mps, self.ALIGN_MAX_SPEED_MPS)
        if not self.vehicle.measure_lap(lap["job_id"], speed, amr.standoff_m, 0.0, mode="ALIGN"):
            self._fail_measured_lap("QR 정렬 명령을 보내지 못했습니다")

    def _track_measured_lap(self, status: dict) -> None:
        """QR 정렬 진행 · 결과(lap_state)를 본다.

        2026-11-24 현장: AGV 가 정렬 명령을 받자마자 DONE 을 냈는데 RCS 가 반응하지 않았다 — 예전에는
        RUNNING 을 한 번 봐야 DONE 을 믿었다. 이제는
          · status.job_id 가 이번 정렬 job_id 면 그대로 믿는다(RUNNING 없이 바로 DONE 이어도).
          · job_id 가 비었거나 보내기 전 작업의 것이면(AGV 가 job_id 를 안 바꾸는 경우) 명령이 받아들여진 뒤의
            DONE 을 믿는다 — 다만 보내기 전에 이미 DONE 이었으면 그 값이 한 번 바뀐 뒤에만.
          · 다른 새 job_id 면 이번 정렬 것이 아니다.
        """
        lap = getattr(self, "_calibration_lap", None)
        if not lap or not lap.get("measured") or lap.get("paused"):
            return
        job = str(status.get("job_id") or "")
        mine = job == lap.get("job_id")
        if job and not mine and job != lap.get("job_before"):
            return
        state = str(status.get("lap_state") or "")
        if state == "RUNNING":
            lap["running_seen"] = True
        if state != lap.get("lap_before"):
            lap["left_before"] = True
        if state not in ("DONE", "FAILED"):
            return
        fresh = mine or lap.get("running_seen") or (
            lap.get("accepted") and (lap.get("left_before") or lap.get("lap_before") not in ("DONE", "FAILED")))
        if not fresh:
            return
        if state == "FAILED":
            # 실패한 정렬을 차량에서 지운다 — 남겨 두면 차량이 402(마커 놓침)를 계속 내고, 마커가 안 보이는 동안은
            # 리셋도 거절한다(AGV 판 2026-12-23).
            self.vehicle.control("STOP", job_cancel=True)
            self._fail_measured_lap(status.get("lap_error") or "차량이 QR 정렬을 마치지 못했습니다")
        elif not status.get("lap_origin_ok", False):
            self._fail_measured_lap("QR 마커에 맞춰 서지 못했습니다(lap_origin_ok 거짓)")
        else:
            self._finish_measured_lap(float(status.get("lap_path_m", 0.0)) * 1000.0)

    def _on_measure_lap_result(self, name: str, ok: bool, message: str) -> None:
        lap = getattr(self, "_calibration_lap", None)
        if name != "measure_lap" or not lap or not lap.get("measured"):
            return
        if not ok:
            if self._align_retryable(message) and self._retry_align(lap):
                return
            self._fail_measured_lap(f"차량이 QR 정렬 명령을 거절했습니다 — {message}")
            return
        lap["accepted"] = True
        # 답보다 상태가 먼저 왔을 수 있다(받자마자 끝낸 AGV) — 받아들여진 지금 마지막 상태를 다시 본다.
        self._track_measured_lap(self.vehicle.last_status)

    #: FINISH 뒤 아웃트리거가 다 올라가기 전에 보낸 ALIGN 은 거절된다 — 이 간격으로 이만큼 다시 보낸다(2026-11-27).
    ALIGN_RETRY_MS = 1000
    #: AGV 가 받는 ALIGN 속도 상한 [m/s].
    ALIGN_MAX_SPEED_MPS = 0.98
    ALIGN_RETRY_TRIES = 20

    @staticmethod
    def _align_retryable(message: str) -> bool:
        """「아직 서지 않았다 · 아웃트리거가 덜 올라갔다」 거절 — 잠시 뒤 다시 보내면 된다."""
        text = str(message).lower()
        # 「requires idle automatic STOP or FINISH, stationary wheels and released outriggers」(AGV 2026-11-30 판)
        # · 마커가 아직 안 잡혔다(「requires a fresh filtered marker observation」) — 잠시 뒤 다시 보낸다.
        return ("requires stationary" in text or "released outriggers" in text
                or "fresh filtered marker" in text)

    def _retry_align(self, lap: dict) -> bool:
        tries = int(lap.get("align_retries", 0))
        if tries >= self.ALIGN_RETRY_TRIES:
            return False
        lap["align_retries"] = tries + 1
        if tries == 0:
            self.main_screen.show_activity("차량이 아직 아웃트리거를 올리는 중입니다 — 끝나면 QR 정렬을 다시 보냅니다.")
        if tries == 2 and self.vehicle.last_status.get("state") == "FINISH":
            # ALIGN 은 STOP 에서만 받는다 — FINISH 에 머물러 있으면 끝난 작업을 지워 STOP 으로 둔다(아웃트리거는 그대로).
            self.vehicle.control("STOP", job_cancel=True)

        def again() -> None:
            if getattr(self, "_calibration_lap", None) is lap and lap.get("measured") and not lap.get("accepted"):
                self._send_align(lap)
        _call_later(self, self.ALIGN_RETRY_MS, again)
        return True

    def _finish_measured_lap(self, moved_mm: float) -> None:
        lap = self._calibration_lap
        self._lap_timer().stop()
        lap["measured"] = False                    # 정렬은 끝 — 이제 고정
        self._secure_after_align(
            lap, f"QR 마커에 맞춰 정렬했습니다(정렬하며 {moved_mm:.0f} mm 움직임{self._guide_distance_text()})")

    def _guide_distance_text(self) -> str:
        """정렬 뒤 차량 가이드 센서 거리(sen1 · sen2) — 기준 850 mm 근처면 정상(2026-12-08). 보이기만 한다.

        주행 중에는 값이 튈 수 있어 RCS 는 이 값으로 멈추거나 거절하지 않는다 — 차량 상태(AGV)만 본다.
        """
        status = self.vehicle.last_status or {}
        values = [float(status.get(key, 0.0) or 0.0) * 1000.0 for key in ("sen1_dist", "sen2_dist")]
        if not any(v > 0 for v in values):
            return ""
        standoff = self.screens["vehicle"].standoff_mm()
        return f" · 가이드 센서 {values[0]:,.0f} / {values[1]:,.0f} mm, 기준 {standoff:,.0f} mm"

    def _secure_after_align(self, lap: dict, detail: str) -> None:
        """QR 정렬이 끝났다 — 차량 위치를 0(원점)으로 맞추고 결과를 낸다. 그다음 prepare 를 받는다(2026-11-24).

        아웃트리거는 고정하지 않는다(2026-12-01 사용자 결정) — 캘리브레이션 뒤에는 차량이 검사 구역 가운데로
        옮겨 가므로 여기서 고정하면 start 의 FINISH 로 곧바로 푼다. 고정은 구역에 선 뒤 시퀀서가 한다.
        total_length_mm 는 싣지 않는다 — 한 바퀴는 작업자가 수동으로 돌아 잰 값이 없다. 계산값(π × 지름)을 실으면
        ERUT 브릿지의 모재 크기 대조가 늘 맞아 지름을 잘못 등록해도 못 잡는다(if-0.14 Q-57, 2026-11-30).
        고정 중 일시정지되면 고정은 마저 하고(안전 쪽) 결과는 재개 때 낸다(_resume_calibration_lap).
        """
        lap["securing"] = True
        lap["detail"] = detail
        # 차량 · 더미 모두 0 — 고른 쪽만 0 으로 두면 자동 모드가 차량으로 다시 붙을 때 옛 위치가 살아나 다음 start
        # 가 그 자리에서 한 칸만 갔다(2026-12-11 현장).
        self.amr.reset_all(0.0)
        if getattr(self, "_calibration_lap", None) is not lap:
            return
        lap["secured"] = True
        if self._calibration_active():
            self._complete_secured_calibration(lap)

    def _complete_secured_calibration(self, lap: dict) -> None:
        self._calibration_lap = None
        self._finish_calibration(True, f"{lap.get('detail', 'QR 정렬')}", 0.0,
                                 total_length_mm=None)

    def _fail_measured_lap(self, reason: str) -> None:
        self._lap_timer().stop()
        self._calibration_lap = None
        self._finish_calibration(False, f"캘리브레이션 QR 정렬 실패 — {reason}")

    def _measured_lap_timeout(self) -> None:
        lap = getattr(self, "_calibration_lap", None)
        if not lap or not lap.get("measured"):
            return
        self._stop_measured_lap_vehicle()          # 받아들인 정렬을 차량에서 지운다
        self._fail_measured_lap(f"정렬 최대 시간 {int(lap.get('limit_s') or 0)} s 안에 끝나지 않았습니다")

    def _stop_measured_lap_vehicle(self) -> None:
        """정렬을 접을 때 차량을 세우고 정렬 작업을 지운다(STOP + job_cancel).

        차량이 받아들인 정렬(ALIGN)은 상태와 상관없이 지운다 — 남아 있으면 다음 FINISH 가 「ALIGN is active」로
        거절돼 캘리브레이션 · 주행이 모두 막혔다(2026-11-27 현장). 받아들이지 않은 정렬은 움직이는 중일 때만 세운다.
        job_cancel 을 같이 보내므로 FINISH 에 서 있어도 거절되지 않는다.
        """
        lap = getattr(self, "_calibration_lap", None) or {}
        if lap.get("accepted") or self.vehicle.last_status.get("state") in ("RUNNING", "PAUSE"):
            self.vehicle.control("STOP", job_cancel=True)

    def _cancel_measured_lap(self) -> None:
        """정지 · ERUT 정지 — 돌던 한 바퀴 측정을 세운다(차량에 STOP)."""
        lap = getattr(self, "_calibration_lap", None)
        if lap and lap.get("measured") and lap.get("job_id"):
            self._lap_timer().stop()
            self._stop_measured_lap_vehicle()

    # ---- 차량 안전 · 상태 칸 (2026-11-17) ---------------------------------------------
    def _on_vehicle_safety(self, status: dict) -> None:
        """비상정지 · 접근 감지에 반응한다(바뀔 때만). PLC 는 차량 노드가 맡는다 — RCS 는 보지 않는다."""
        estop = bool(status.get("estop", False))
        if estop != getattr(self, "_vehicle_estop", False):
            self._vehicle_estop = estop
            self._update_estop()
        obstacle = bool(status.get("obstacle_stop", False))
        if obstacle != getattr(self, "_vehicle_obstacle", False):
            self._vehicle_obstacle = obstacle
            if obstacle:
                paused = self._pause_work_for_vehicle()
                text = ("접근 감지로 차량이 섰습니다"
                        + (" — 작업을 일시정지했습니다. 주변을 확인하고 「재개」하세요." if paused else "."))
                self.main_screen.show_activity(text)
                self._add_alarm("E9305", text)
            else:
                self.main_screen.show_activity("접근 감지가 풀렸습니다 — 주변을 확인하고 재개하세요.")
        self._on_vehicle_error(status)

    def _on_plc_mode_changed(self, mode: int) -> None:
        """작업 중 PLC 모드(DM001)가 수동(0 코봇 · 1 주행)으로 바뀌었다 — 작업을 일시정지한다(2026-12-09).

        AGV 노드는 모드가 바뀌면 리프트 작업을 끊고(그 높이 유지) 자동 명령(주행 · 리프트 HOLD · 작업 끝)을 모두
        거절한다. 수동 모드에서는 조작반으로 리프트 · 아웃트리거(0 · 1) · 주행(1)을 움직일 수 있어, 로봇이 그대로
        스캔하면 위험하다 — 예전에는 하단 표시만 바뀌고 작업은 계속 돌다가 다음 차량 명령에서 E2001 로 섰다.
        자동으로 돌린 뒤 「재개」로 잇는다(수동 모드에서는 RCS 재개 · ERUT resume 을 받지 않는다).
        모름(-1, 진단 끊김)은 여기서 멈추지 않는다 — PLC 끊김은 차량 오류(701)로 따로 선다.
        """
        if mode not in (0, 1) or self.amr.active != "vehicle":
            return
        name = PLC_MODE_NAMES.get(mode, str(mode))
        if self._pause_work_for_vehicle():
            self.main_screen.show_activity(
                f"차량 PLC 모드가 「{name}」(수동)으로 바뀌어 작업을 일시정지했습니다 — 수동 모드에서는 조작반으로 "
                "리프트 · 아웃트리거 · 주행을 움직일 수 있습니다. 자동으로 돌린 뒤 「재개」하세요.")

    def _pause_work_for_vehicle(self) -> bool:
        """차량이 자동 명령을 받지 않게 됐다(수동 모드 · 외부 정지) — 도는 작업을 일시정지한다. 멈췄으면 True."""
        if self.sequencer.state not in (SequencerState.IDLE, SequencerState.DONE,
                                        SequencerState.STOPPED, SequencerState.PAUSED):
            self.sequencer.pause()
            return True
        if self._calibration_in_progress() and not self._calibration_paused():
            self._toggle_calibration_pause()
            return True
        if self.mark_runner.running and not self.mark_runner.paused:
            self._toggle_mark_pause()
            return True
        return False

    # ---- 비상정지 — 차량(PLC) · 로봇 컨트롤러 어느 쪽이든 (2026-11-18) ------------------------
    def _on_robot_estop(self, pressed: bool) -> None:
        """로봇 컨트롤러 비상정지(robot/status/estop). 차량과 같이 서는 것은 안전 회로가 맡는다.

        AGV 노드(2026-11-23)는 <ns>/robot_estop 을 **자기가 내는**(PLC 비상정지) 토픽으로 쓴다 — RCS 는 더 이상
        그 토픽에 내지 않는다(같은 이름에 뜻이 다른 두 발행자가 생긴다).
        """
        self._robot_estop = bool(pressed)
        self._update_estop()
        self._kick_robot_normal_waiters()

    def _estop_sources(self) -> list[str]:
        sources = []
        if getattr(self, "_vehicle_estop", False):
            sources.append("차량(PLC)")
        if getattr(self, "_robot_estop", False):
            sources.append("로봇 컨트롤러")
        return sources

    def _update_estop(self) -> None:
        """비상정지 — 어느 쪽 버튼이 눌려도 로봇 · 차량 · 작업을 세우고 ERUT 에 E1002 하나를 낸다.

        차량(PLC) 비상정지는 robot_status.estop, 로봇 컨트롤러 비상정지는 robot/status/estop 로 온다.
        실제로 같이 서는 것은 안전 회로(PLC ↔ 로봇 컨트롤러 비상정지 직결)가 맡고, 이 처리는 작업을 접고
        알리는 쪽이다(ERUT R-18). 둘 다 풀려야 E1002 를 푼다.
        """
        sources = self._estop_sources()
        robot = getattr(self, "_robot_estop", False)
        self.screens["io"].set_value("R_ESTOP", "눌림" if robot else "정상", "정지" if robot else "정상")
        self._show_cobot_link(getattr(self, "_cobot_link", True))
        before = getattr(self, "_estop_active", [])
        self._estop_active = sources
        if sources == before:
            return
        names = " · ".join(sources)
        if sources and not before:
            text = f"비상정지 — {names} 비상정지가 눌렸습니다. 로봇 · 차량 · 작업을 세웁니다."
            self.main_screen.show_activity(text)
            self._add_alarm("E1002", text)
            self.erut_session.raise_error({
                "code": "E1002", "name": "E_STOP", "level": "estop",
                "recovery": "reset_required", "detail": f"{names} 비상정지가 눌렸습니다"})
            self._cancel_measured_lap()
            self._stop_job_locally()
            self._stop_robot_scan()
            self._recheck_safeguard()
            return
        if sources:
            self.main_screen.show_activity(f"비상정지 — {names} 비상정지가 아직 눌려 있습니다.")
            return
        if "E1002" in self.erut_session.error_codes():
            self.erut_session.clear_error("E1002")
        self.main_screen.show_activity("비상정지가 모두 풀렸습니다 — 확인 뒤 다시 시작하세요.")
        self._recheck_safeguard()            # 세이프가드 정지가 남았으면 원인을 다시 가린다

    #: 카메라 영상 끊김 — AGV 노드 camera_required(마커 노드를 RCS 가 함께 띄울 때, 2026-12-02).
    CAMERA_FAULT = 703
    #: RCS 가 AGV 노드를 띄운 뒤 이 안에 생긴 703 은 카메라가 켜지는 중이라 보고 리셋한다 [s].
    STARTUP_CAMERA_RESET_S = 60.0
    #: 리셋을 다시 보내기까지 [s].
    CAMERA_RESET_RETRY_S = 3.0

    def _reset_startup_camera_fault(self, status: dict) -> None:
        """AGV 노드 시작 직후 걸린 카메라 703 을 리셋으로 푼다(2026-12-02 현장 — 캘리브레이션이 703 으로 멈췄다).

        AGV 노드는 camera_required 면 뜬 뒤 startup_grace(3 s) 안에 마커 노드의 카메라 영상 신호가 없으면 703 을
        걸고 **리셋 전까지 둔다**. 카메라를 열어 첫 영상을 받기까지 그보다 오래 걸려 RCS 가 노드를 띄우자마자
        703 이 남았다. RCS 가 띄운 노드이고 띄운 지 STARTUP_CAMERA_RESET_S 안이면 리셋을 보낸다 — 카메라가 정말
        안 들어오면 AGV 노드가 리셋을 거절해 703 이 남고, 그때는 카메라를 확인하라고 한 번 알린다. 운전 중
        (시작 뒤 한참 지나)의 703 은 진짜 카메라 끊김이라 건드리지 않는다.
        """
        code = int(status.get("error_code", 0) or 0)
        if code != self.CAMERA_FAULT:
            self._camera_reset_told = False
            return
        started = getattr(getattr(self, "agv_node", None), "started_at", None)
        if started is None:
            return                                   # RCS 가 띄운 노드가 아니다(외부 PC · 따로 띄움)
        now = time.monotonic()
        if now - started > self.STARTUP_CAMERA_RESET_S:
            if not getattr(self, "_camera_reset_told", False) and getattr(self, "_camera_reset_at", None):
                self._camera_reset_told = True
                self.main_screen.show_activity(
                    f"AGV 노드를 띄운 뒤 {int(self.STARTUP_CAMERA_RESET_S)}초가 지나도 카메라 영상이 들어오지 않습니다"
                    f"(차량 오류 703) — 마커 카메라 장치(연결 설정 「마커 카메라」 — 지금 {self.agv_node.camera_device()})와 "
                    "~/.ros/log/smr_agv_marker.log 를 확인하세요.")
            return
        if now - getattr(self, "_camera_reset_at", -1e9) < self.CAMERA_RESET_RETRY_S:
            return
        if any(m.moving for m in (self.amr, self.lift, self.outrigger)):
            return
        self._camera_reset_at = now
        self.vehicle.control(reset=True)
        self.main_screen.show_activity(
            "차량 카메라가 켜지는 중이라 차량 오류를 자동으로 리셋합니다.")

    def _on_vehicle_error(self, status: dict) -> None:
        """차량 오류(error_code ≠ 0)가 생기거나 풀렸다 — RCS_AGV 인터페이스 「차량 오류 번호」(2026-11-19).

        움직이던 동작이면 그 동작이 실패로 끝나며 이미 E2001 이 났다(_on_vehicle_problem). 서 있을 때
        생긴 오류는 작업 중(구역 검사 · 마킹 · 캘리브레이션)이면 E2001 로 작업을 세우고 — 예를 들어
        로봇이 스캔하는 동안 아웃트리거 접지가 풀렸다 — 쉬는 중이면 알람 목록에만 올린다.
        """
        code = int(status.get("error_code", 0) or 0)
        before = getattr(self, "_vehicle_error_code", 0)
        if code == before:
            return
        self._vehicle_error_code = code
        if not code:
            self.main_screen.show_activity("차량 오류가 풀렸습니다.")
            return
        text = f"차량 오류 {code} {status.get('error_msg', '')}".strip()
        if "E2001" in self.erut_session.error_codes() or any(
                m.moving and getattr(m, "active", "") == "vehicle"
                for m in (self.amr, self.lift, self.outrigger)):
            return                       # 실제 차량이 움직이던 동작의 실패로 이미 알렸다(또는 곧 알린다)
        self.main_screen.show_activity(text)
        if (self._job_running() or self.erut_session.has_work()
                or self._calibration_in_progress()):
            self._on_vehicle_problem(text)
        else:
            self._add_alarm("E2001", f"차량: {text}")

    def _reset_vehicle_error(self) -> None:
        """알람 리셋 · ERUT reset — 차량이 오류 상태면 차량에도 리셋(robot_control reset = 1)을 보낸다."""
        status = self.vehicle.last_status if self.vehicle.online else {}
        if int(status.get("error_code", 0) or 0) or status.get("state") == "ERROR":
            self.vehicle.control(reset=True)
            self.main_screen.show_activity("차량에 오류 리셋을 보냈습니다.")

    def _show_vehicle_extras(self, status: dict) -> None:
        """상단 배터리, ERUT 자기소개(배터리 기능)를 차량 상태로 맞춘다."""
        battery = status.get("battery_pct") if status else None
        self.top_bar.set_battery(battery, bool(status.get("charging")) if status else False)
        known = battery is not None
        if known != getattr(self, "_battery_known", False):
            self._battery_known = known
            self.erut_session.refresh_info()        # 기능 목록에 battery · charging 을 넣고 뺀다
        self._watch_battery()

    #: 배터리 경고(E5001)를 푸는 여유 [%] — 기준 근처에서 1 % 씩 오르내릴 때 경고가 났다 풀렸다 하지 않게.
    BATTERY_CLEAR_MARGIN = 2

    def _watch_battery(self) -> None:
        """작업 중 배터리가 「배터리 최소」 아래로 떨어지면 ERUT 에 E5001 경고(warning)로 알린다(2026-12-22 사용자).

        warning 이라 하던 구역은 끝까지 한다 — stop 이면 ERUT 가 물을 끄고 구역을 접는다. 다음 구역은 시작하지
        않는다: 구역 완료에 배터리를 실으면 ERUT 가 멈추고, 그래도 온 start 는 RCS 가 409 E5001 로 거절한다. 완료
        뒤에는 멈춰 둔 작업이 없어 규격상 idle 이다(paused 로 내면 ERUT 가 start 대신 resume 을 보낸다).
        충전돼 기준을 넘으면 푼다.
        """
        session = self.erut_session
        low, told = session.low_battery(), E_LOW_BATTERY in session.error_codes()
        if low is None:
            fields, need = self._battery_fields(), self.screens["vehicle"].battery_min_pct()
            if told and fields and (fields["charging"] or need <= 0
                                    or fields["battery"] >= need + self.BATTERY_CLEAR_MARGIN):
                session.clear_error(E_LOW_BATTERY)
        elif not told and (self._job_running() or session.has_work()):
            session.raise_error({
                "code": E_LOW_BATTERY, "level": "warning", "recovery": "manual",
                "detail": f"배터리 {low[0]}% - {low[1]}% 이상 필요. 하던 작업까지 마치고 멈춥니다. 충전한 뒤 이어 가세요"})

    def _note_battery_after_zone(self) -> None:
        low = self.erut_session.low_battery()
        if low is not None:
            self.main_screen.show_activity(
                f"배터리가 {low[0]}%라 여기서 멈춥니다 — {low[1]}% 이상으로 충전한 뒤 다음 구역을 시작하세요.")

    def _battery_fields(self) -> dict:
        """ERUT 에 싣는 배터리 칸 — 차량이 알려 줄 때만(모르면 빈 사전: 규격은 칸을 빼라고 한다)."""
        status = self.vehicle.last_status if self.vehicle.online else {}
        if "battery_pct" not in status:
            return {}
        return {"battery": int(status["battery_pct"]), "charging": bool(status.get("charging", False))}

    def _on_vehicle_start_button(self) -> None:
        """차량 「스타트」 버튼(<ns>/start_request — PLC 자동 운전 준비 DM031 이 0 → 1) — 알리기만 한다.

        예전(2026-11-17 인터페이스)에는 RCS 「정렬 시작」과 같은 순서로 돌았다 — 오토로 두고 스타트를 누르면
        팔이 받침대로 가고 차량이 혼자 QR 정렬로 움직였다(2026-12-10 현장). 사용자 결정으로 연동을 끊었다:
        스타트는 자동 운전 준비일 뿐이고, 계측은 「정렬 시작」, 검사는 「검사 시작」으로만 한다.
        """
        self.main_screen.show_activity(
            "차량 「스타트」 — 자동 운전 준비가 됐습니다. 정렬은 「정렬 시작」, 검사는 「검사 시작」으로 하세요.")

    def _on_auto_ready_changed(self, ready: int) -> None:
        """PLC 자동 운전 준비(DM031)가 바뀌었다(start_request Bool · /diagnostics auto_ready, 2026-12-10 · 12-11).

        start_request 는 0 → 1 만 알려, 차량 「스톱」을 눌러도 RCS 알림이 「스타트 — 준비됐습니다」에 머물렀다.
        1 → 0 이면 알린다. 모름(-1, 진단 끊김)을 거친 변화는 알리지 않는다 — 노드가 PLC 에 다시 붙은 것이다.
        """
        before = getattr(self, "_auto_ready_seen", -1)
        self._auto_ready_seen = int(ready)
        if before == 1 and ready == 0:
            mode = self.vehicle.plc_mode
            why = ("" if mode in (2, -1) else
                   f" 차량이 「{PLC_MODE_NAMES.get(mode, str(mode))}」 모드입니다.")
            # 2026-12-11 AGV 판: DM031 0 = 외부 정지 — 노드가 차량을 세우고(작업 · 간 거리는 둔다) 출발 · 리프트를
            # 받지 않는다. 남은 거리는 RCS 가 따로 RUNNING 을 보내야 잇는다 — 수동 모드 전환처럼 작업을 일시정지한다.
            paused = self.amr.active == "vehicle" and self._pause_work_for_vehicle()
            then = (" 작업을 일시정지했습니다 — 차량 「스타트」를 누른 뒤 「재개」하세요." if paused else
                    " 다시 자동으로 쓰려면 차량 「스타트」를 누르세요.")
            self.main_screen.show_activity(
                f"차량 「스톱」 — 자동 운전이 멈췄습니다.{why}{then}")

    def _calibration_active(self) -> bool:
        """캘리브레이션 주행 중인가(일시정지 아님) — ERUT calibrate 또는 RCS 「정렬 시작」."""
        return self.erut_session.calibrating or (
            getattr(self, "_local_calibration", False)
            and not getattr(self, "_local_calibration_paused", False))

    def _calibration_in_progress(self) -> bool:
        """캘리브레이션이 걸려 있는가(일시정지 포함)."""
        return (getattr(self, "_local_calibration", False)
                or bool(self.erut_session._calibrate_req_id))

    def _calibration_paused(self) -> bool:
        if getattr(self, "_local_calibration", False):
            return getattr(self, "_local_calibration_paused", False)
        return self.erut_session.calibration_paused

    def _toggle_calibration_pause(self) -> None:
        """캘리브레이션 중 「일시정지」 · 「재개」 — 차량을 세우고, 남은 거리를 이어 간다."""
        if self._calibration_paused():
            if getattr(self, "_local_calibration", False):
                self._local_calibration_paused = False
            else:
                self.erut_session.resume_calibration_locally()
            self._resume_calibration_lap()
            return
        if getattr(self, "_local_calibration", False):
            self._local_calibration_paused = True
        else:
            self.erut_session.pause_calibration_locally()
        self._pause_calibration_lap()

    def _start_local_calibration(self) -> None:
        """주요 제어 「정렬 시작」 — 캘리브레이션(QR 정렬)만 RCS 에서 따로 한다(2026-11-12).

        ERUT calibrate 와 같은 순서다: 리프트를 내리고 팔을 받침대에 올린 뒤 작업 끝(FINISH), 차량이 QR 마커에
        맞춰 정렬한다(2026-11-24 — 한 바퀴는 작업자가 미리 돈다. 12-01 — 끝의 아웃트리거 고정은 뺐다). 검사는 하지 않는다. ERUT 에는 calibrating 으로 보이고 끝날 때까지 이동 명령을 받지 않지만, 결과
        (evt/complete)는 내지 않고 ERUT 의 원점(calibrated)도 바꾸지 않는다 — ERUT 가 시킨 일이 아니다.
        「정지」로 멈춘다.
        """
        geometry = self._target_geometry()
        diameter_m = geometry["diameter"] / 1000.0
        plate = geometry["shape"] == SHAPE_PLATE
        refuse = ""
        if self._calibration_active():
            refuse = "이미 캘리브레이션 중입니다"
        elif self._job_running() or self.erut_session.has_work():
            refuse = "작업 중입니다 — 끝나거나 정지한 뒤 누르세요"
        elif self._robot_task_running():
            refuse = "로봇 태스크가 도는 중입니다"
        elif any(m.moving for m in (self.amr, self.lift)):
            refuse = "차량·리프트가 움직이는 중입니다"
        elif diameter_m <= 0:
            refuse = "검사 대상 지름이 없습니다 — 검사 대상에서 지름을 넣으세요"
        else:
            refuse = self._vehicle_start_blocker()
        if refuse:
            self.main_screen.show_activity(f"정렬 시작 거절 — {refuse}")
            return
        self._local_calibration = True
        self.erut_session.begin_local_calibration()
        self.main_screen.show_activity(
            "정렬 시작 — 차량이 영점(x 0)의 QR 마커에 맞춰 정렬합니다"
            "(한 바퀴는 작업자가 미리 돕니다). 멈추려면 「정지」.")
        self._run_calibration(geometry)

    def _end_local_calibration(self, reason: str = "") -> None:
        """RCS 「정렬 시작」을 끝낸다(완료 · 실패 · 정지)."""
        if not getattr(self, "_local_calibration", False):
            return
        self._local_calibration = False
        self._local_calibration_paused = False
        self._calibration_lap = None
        self.main_screen.set_pause_override(None)
        self.erut_session.end_local_calibration()
        if reason:
            self.main_screen.show_activity(f"정렬을 멈췄습니다 — {reason}")

    def _pause_calibration_lap(self) -> None:
        """캘리브레이션 주행 일시정지 — 차량을 세운다. 재개하면 남은 거리를 간다."""
        lap = getattr(self, "_calibration_lap", None)
        if lap and lap.get("measured") and lap.get("job_id"):
            # 한 바퀴 측정은 끊으면 처음부터라 PAUSE · RUNNING 으로 세우고 잇는다.
            lap["paused"] = True
            timer = self._lap_timer()
            lap["remaining_ms"] = max(timer.remainingTime(), 0) if timer.isActive() else 0
            timer.stop()
            # 차량이 정렬 중일 때만 세운다 — FINISH 등에 서 있으면 PAUSE 는 거절된다.
            lap["vehicle_paused"] = self.vehicle.last_status.get("state") == "RUNNING"
            if lap["vehicle_paused"]:
                self.vehicle.control("PAUSE")
            self.main_screen.set_pause_override(True)
            self.main_screen.show_activity(
                f"캘리브레이션 {self._lap_name(lap)}을 멈췄습니다 — 「재개」로 이어 갑니다.")
            return
        if lap and lap.get("securing"):
            self.main_screen.set_pause_override(True)
            self.main_screen.show_activity("캘리브레이션을 멈췄습니다 — 아웃트리거 고정은 마저 하고, 「재개」로 끝냅니다.")
            return
        self.amr.pause()
        self.main_screen.set_pause_override(True)
        self.main_screen.show_activity("캘리브레이션을 멈췄습니다 — 「재개」로 QR 정렬부터 다시 합니다.")

    def _resume_calibration_lap(self) -> None:
        lap = getattr(self, "_calibration_lap", None)
        if lap and lap.get("securing"):
            # 정렬은 끝났고 고정 중이었다 — 다시 정렬하지 않는다(FINISH 가 고정을 풀어 버린다).
            self.main_screen.set_pause_override(False)
            if lap.get("secured"):
                self._complete_secured_calibration(lap)
            else:
                self.main_screen.show_activity("캘리브레이션을 이어 갑니다 — 아웃트리거 고정을 마칩니다.")
            return
        if lap and lap.get("measured") and lap.get("paused"):
            lap["paused"] = False
            if lap.get("remaining_ms"):
                self._lap_timer().start(int(lap["remaining_ms"]))
            if lap.pop("vehicle_paused", False):
                self.vehicle.control("RUNNING")
            self.main_screen.set_pause_override(False)
            self._track_measured_lap(self.vehicle.last_status)    # 멈춘 사이 끝났을 수 있다
            self.main_screen.show_activity(f"캘리브레이션 {self._lap_name(lap)}을 이어 갑니다.")
            return
        self.main_screen.set_pause_override(False)
        self.main_screen.show_activity("캘리브레이션을 이어 갑니다 — QR 정렬부터 다시 합니다.")
        self._drive_calibration_lap()

    @staticmethod
    def _once(signal, slot) -> None:
        """시그널이 한 번 오면 slot 을 부르고 연결을 끊는다."""
        def fire(*_args):
            try:
                signal.disconnect(fire)
            except TypeError:
                pass
            slot()
        signal.connect(fire)

    def _finish_calibration(self, ok: bool, detail: str, error_mm: float = 0.0,
                            total_length_mm: float | None = None) -> None:
        """결과를 ERUT 에 낸다. 로봇은 주행 내내 홈에 있었으므로 그대로 둔다.

        RCS 「정렬 시작」이면 화면에만 알린다 — ERUT 가 시킨 일이 아니다.
        """
        self.main_screen.set_pause_override(None)
        if getattr(self, "_local_calibration", False):
            self._end_local_calibration()
            # 메인 화면 「시작 구역」에서 차량 열을 고를 수 있다(2026-12-17).
            self._local_origin_known = bool(ok)
            text = f"정렬 {'완료' if ok else '실패'} — {detail}"
            self.main_screen.show_activity(text)
            if not ok:
                self._add_alarm("E9310", text)
            return
        self.main_screen.show_activity(f"캘리브레이션 결과 — {detail}")
        if not ok:
            self._add_alarm("E1004", f"캘리브레이션 실패 — {detail}")
        self.erut_session.finish_calibration(ok, error_mm, detail,
                                             total_length_mm=total_length_mm)

    # ---- 구간 검사(start) 안의 로봇 3점 측정 ------------------------------------
    def _report_probe_fit(self, values: list) -> None:
        """로봇이 3점 측정을 마치고 시작점에 섰을 때 잰 벽을 기록에 남긴다.

        ERUT 에 따로 보내는 값은 아니다(규격에 자리가 없다). 입력 반지름과
        잰 벽이 크게 다르면 작업자가 알 수 있게 진행 알림에 남긴다.
        """
        if not values or not self.erut_session._start_req_id:
            return
        at_origin = (int(values[self._SCAN_STATE_INDEX]) == self._STATE_AT_ORIGIN
                     and len(values) > self._ZERO_OK_INDEX
                     and int(values[self._ZERO_OK_INDEX]))
        if at_origin == getattr(self, "_probe_fit_reported", False):
            return
        self._probe_fit_reported = at_origin
        if not at_origin:
            return
        result = calibration.evaluate(
            getattr(self, "_probe_poses", []),
            self._expected_wall_radius_mm(),
            # 논센서 판은 눌림 센서가 없어 접촉 수(305)가 늘 0 이다 — 계산한 접점을
            # 그대로 쓰므로 접촉 수는 보지 않는다.
            None if getattr(self, "_nosensor", False) else getattr(self, "_probe_result", []),
        )
        self.main_screen.show_activity(f"3점 측정 — {result.describe()}")

    def _expected_wall_radius_mm(self) -> float:
        """로봇이 호를 그릴 때 쓰는 반지름 = 벽 바깥 반지름(바깥 지름 / 2)."""
        return self._outer_radius_mm()

    def _handle_origin_wait(self, values: list) -> None:
        """로봇이 시작점(원점)에 붙어 서면 적심 → 스캔으로 넘어가게 풀어 준다.

        ERUT 작업이면 접촉(evt/contact attached)을 알리고 ERUT 가 물을 켤 시간을
        준 뒤(CONTACT_LEAD_MS) 세션이 푼다. RCS 에서 시작한 작업이면 같은
        시간 뒤 여기서 바로 푼다 — 예전에는 사내 MC 의 probe_ack 를 기다렸다
        (사내 MC 는 2026-10-07 에 뺐다). 10Hz 로 같은 값이 계속 들어오므로
        **상태가 바뀔 때만** 본다.
        """
        if not values:
            return
        # 원점 대기는 **스캔 구간이 도는 중일 때만** 뜻이 있다. 로봇은 멈춰도
        # 290 = 7 을 그대로 들고 있어서, 이걸 안 거르면 abort·정지 뒤에도
        # 대기로 다시 잡혀 evt/ready 가 또 나간다.
        waiting = (int(values[self._SCAN_STATE_INDEX]) == self._STATE_AT_ORIGIN
                   and self.sequencer.state is SequencerState.SCANNING)
        if waiting == getattr(self, "_origin_waiting", False):
            return
        self._origin_waiting = waiting
        if not waiting:
            self.erut_session.clear_at_origin()
            return
        if self.erut_session.has_work():
            self.main_screen.show_activity(
                "로봇이 시작점에 붙었습니다 — ERUT 에 접촉을 알리고 잠시 뒤 적심으로 넘어갑니다.")
            self.erut_session.notify_at_origin()
            return
        self.main_screen.show_activity(
            f"로봇이 시작점에 붙었습니다 — {CONTACT_LEAD_MS / 1000:g}초 뒤 적심으로 넘어갑니다.")
        _call_later(self, CONTACT_LEAD_MS, self._release_local_origin)

    def _release_local_origin(self) -> None:
        """RCS 에서 시작한 작업의 원점 대기를 푼다 — 그 사이 멈췄으면 풀지 않는다."""
        if (getattr(self, "_origin_waiting", False)
                and self.sequencer.state is SequencerState.SCANNING):
            self._release_scan_gate()

    def _release_scan_gate(self) -> bool:
        """스캔 시작 허가(레지스터 267 = 1)를 로봇에 보낸다.

        로봇은 이 값을 보고 적심(비비기) -> 스캔으로 넘어가며, 통과하면서
        스스로 0 으로 되돌린다 — 다음 사이클에 지난 허가가 남아 확인 없이
        통과하는 것을 막기 위해서다.
        """
        sent = self.ros_status.send_value("scan_go", 1)
        if sent:
            self._origin_waiting = False
            self.erut_session.clear_at_origin()
            self.main_screen.show_activity("스캔 시작 허가를 보냈습니다 — 적심 후 스캔.")
        else:
            self._add_alarm("E9209",
                "스캔 시작 허가를 보내지 못했습니다 — 로봇 연결을 확인하세요.")
        return sent

    # ---- 로봇 세이프가드 정지 (PLC — 차량 이동 · 비상정지, 2026-11-17 · 12-14) --------------------
    #: 안전정지가 풀린 뒤에도 이만큼은 로봇 알람을 ERUT 로 보내지 않는다 [s] — 상태 · 알람 도착 순서 차이.
    SAFETY_STOP_GRACE_S = 3.0
    #: 원인을 모르는 세이프가드 정지(아웃트리거 고정 · 비상정지 아님)를 E9204 로 알리기 전 기다리는 시간 [ms] —
    #: 아웃트리거가 고정되면 RCS 가 DO4 로 요청하고 PLC 가 재설정(CI4 · CI5)을 넣기까지 걸린다(12-22 에 5 → 10 초).
    SAFEGUARD_UNEXPLAINED_MS = 10_000
    #: Config 입력 비트 — CI0 · CI1 자동 모드 세이프가드 정지(B접점: 켜짐 = 정상 · 꺼짐 = 정지), CI4 · CI5 재설정.
    SAFEGUARD_STOP_BITS = 0b000011
    SAFEGUARD_RESET_BITS = 0b110000

    def _safety_label(self) -> str:
        if getattr(self, "_safety_waiting_reset", False):
            return "재설정 대기"
        return {"estop": "안전정지·비상", "vehicle": "안전정지·차량"}.get(
            getattr(self, "_safeguard_cause_now", ""), "안전정지")

    def _show_cobot_link(self, connected: bool) -> None:
        self._cobot_link = bool(connected)
        badge = self.top_bar.badges["Cobot"]
        if connected and getattr(self, "_robot_estop", False):
            badge.set_state("비상정지", "StatusDanger")
        elif connected and getattr(self, "_robot_safety_stop", False):
            # 차량이 움직이는 동안의 안전정지는 정상이다 — 비상정지일 때만 문제(깜빡임)로 보인다.
            estop = getattr(self, "_safeguard_cause_now", "") == "estop"
            badge.set_state(self._safety_label(), "StatusDanger" if estop else "StatusWarn")
        else:
            badge.set_connected(bool(connected))

    def _on_robot_safety_stop(self, stopped: bool) -> None:
        """로봇 상태(30001 safety_mode 3 · 5 · 12)로 본 안전정지 — 노드가 낸다. 로봇이 실제로 서 있는지의 기준이다."""
        self._safety_from_state = bool(stopped)
        self._update_safety_stop()

    def _on_config_inputs(self, bits: int) -> None:
        """레지스터 1(xxxxTTTTCCCCCCCC) — Config 입력 · 툴 입력. I/O 화면에 그대로 보인다.

        CI0 · CI1 = 자동 모드 세이프가드 정지 — **B접점**이다(2026-12-14): PLC 가 아웃트리거 고정(자동 · 코봇 모드)
        이면 전원을 넣고(켜짐 = 정상), 차량이 움직이거나(아웃트리거 해제) 비상정지가 눌리면 끊는다(꺼짐 = 정지).
        둘 중 하나라도 꺼지면 정지 신호다. 신호가 다시 켜진 뒤 CI4 · CI5(자동 모드 세이프가드 재설정) 중 하나가
        들어오면 풀린다(예전 코드는 켜짐 = 정지 · 재설정 CI2 · CI3 으로 봤다). 툴 입력(비트 8~)은 밀착 센서다.
        """
        self.screens["io"].set_bits("robot_config", "IN", bits)
        stop_in = (bits & self.SAFEGUARD_STOP_BITS) != self.SAFEGUARD_STOP_BITS
        reset_in = bool(bits & self.SAFEGUARD_RESET_BITS)
        self._ci_stop_now = stop_in
        if stop_in:
            self._safety_from_io = True
            self._safety_waiting_reset = False
        elif getattr(self, "_safety_from_io", False):
            if reset_in:
                self._safety_from_io = False
                self._safety_waiting_reset = False
            else:
                self._safety_waiting_reset = True        # 정지 신호는 켜졌다(정상) — 재설정을 기다린다
        self._update_safety_stop()

    #: 표준 디지털 입력의 물리 버튼(2026-12-21) — PLC 가 로봇 DI14 · DI15 에 넣는다.
    PHYSICAL_STOP_BIT = 14
    PHYSICAL_RESET_BIT = 15

    def _on_robot_digital_inputs(self, bits: int) -> None:
        """레지스터 0 표준 디지털 입력 — I/O 화면에 보이고, 물리 버튼이 눌리는 순간(꺼짐 → 켜짐) RCS 「정지」 ·
        「알람 리셋」을 누른 것과 같이 한다(2026-12-21). 처음 받은 값 · 다시 붙은 뒤 첫 값은 눌림으로 보지 않는다 —
        그때 이미 켜져 있던 버튼으로 정지 · 리셋이 나가지 않게."""
        self.screens["io"].set_bits("robot_di", "IN", bits)
        before = getattr(self, "_robot_di_last", None)
        self._robot_di_last = int(bits)
        if before is None:
            return
        pressed = int(bits) & ~int(before)
        if pressed >> self.PHYSICAL_STOP_BIT & 1:
            self._press_physical_button("물리 버튼 「정지」가 눌렸습니다(로봇 DI14).", self.main_screen.stop_requested)
        if pressed >> self.PHYSICAL_RESET_BIT & 1:
            self._press_physical_button(
                "물리 버튼 「알람 리셋」이 눌렸습니다(로봇 DI15).", self.main_screen.alarm_reset_requested)

    def _press_physical_button(self, notice: str, action) -> None:
        """화면 버튼과 같은 일을 하고, 눌린 것이 알림에 남게 한다 — 정지 · 리셋이 알림을 새로 쓰거나 비워
        눌렀는지 알 수 없었다(2026-12-22)."""
        screen = self.main_screen
        screen.show_activity(notice)
        action.emit()
        after = screen.activity_label.text()
        if after != notice:
            screen.show_activity(notice if after == screen.IDLE_NOTICE else f"{notice} {after}")

    def _safety_stopped_now(self) -> bool:
        """로봇이 세이프가드로 서 있는가 — 로봇 상태(safety_mode)가 기준이다. 상태를 아직 못 받았으면 입력으로 본다.

        B접점이라 배선이 없는 시험대에서는 입력이 늘 「정지」다 — 입력만 믿으면 서지 않은 로봇의 출발을 막는다.
        """
        state = getattr(self, "_safety_from_state", None)
        if state is not None:
            if state and getattr(self, "_safety_from_io", False) and not getattr(self, "_ci_stop_now", True):
                self._safety_waiting_reset = True        # 신호는 정상인데 로봇은 아직 정지 — 재설정 대기
            elif not state:
                self._safety_waiting_reset = False
            return bool(state)
        return bool(getattr(self, "_safety_from_io", False))

    def _safeguard_cause(self) -> str:
        """세이프가드 정지의 원인 — "estop"(비상정지) · "vehicle"(차량 이동 · 아웃트리거 해제) · "unknown"(차량 상태
        모름) · "unexplained"(아웃트리거 고정 · 비상정지 아님인데 걸림)."""
        if self._estop_sources():
            return "estop"
        if self.amr.active == "vehicle":
            status = dict(self.vehicle.last_status or {})
            if not self.vehicle.online or not status:
                return "unknown"
            fixed = status.get("hold") == "SET"
        else:
            fixed = self.outrigger.position >= 1
        if not fixed or self.amr.moving or self.outrigger.moving:
            return "vehicle"
        return "unexplained"

    def _safeguard_text(self, cause: str) -> str:
        if cause == "estop":
            return (f"비상정지({' · '.join(self._estop_sources())})로 걸렸습니다 — 비상정지를 풀고 초기화하세요"
                    "(ERUT 에는 E1002 비상정지로 알립니다)")
        if cause == "vehicle":
            return ("차량 이동 인터락입니다 — 아웃트리거가 해제된 동안(차량 이동) PLC 가 로봇을 세웁니다. "
                    "아웃트리거를 고정하면 RCS 가 PLC 에 재설정을 요청합니다(DO4)")
        if cause == "unknown":
            return "차량 상태가 들어오지 않아 원인(비상정지 · 차량 이동)을 가릴 수 없습니다"
        if getattr(self, "_ci_stop_now", None) is False and not getattr(self, "_safety_from_io", False):
            # PLC 신호는 정상이고 재설정을 기다리는 것도 아니다 — 세이프가드가 아니라 보호정지(충돌 등)다.
            return ("PLC 세이프가드 신호(CI0 · CI1)는 정상인데 로봇이 정지 상태입니다(보호정지 등) — "
                    "펜던트 알림을 확인하세요")
        if self.amr.active == "vehicle" and self.vehicle.plc_mode not in (0, 2):
            return ("아웃트리거는 고정돼 있지만 차량이 자동 · 코봇 모드가 아니라 재설정을 요청하지 않습니다 — "
                    "차량 조작반에서 모드를 바꾸세요")
        return ("아웃트리거가 고정돼 있어 PLC 에 재설정을 요청합니다(DO4). 계속 안 풀리면 PLC 의 세이프가드 신호"
                "(CI0 · CI1)와 재설정(CI4 · CI5) · 로봇 출력 DO4 를 확인하세요")

    def _recheck_safeguard(self) -> None:
        """차량 상태 · 비상정지가 바뀌었다 — 세이프가드 정지 중이면 원인을 다시 가린다."""
        if getattr(self, "_robot_safety_stop", False):
            self._update_safety_stop()

    def _update_safety_stop(self) -> None:
        """로봇 세이프가드 정지 — 차량이 움직이는 동안(아웃트리거 해제) · 비상정지 때 PLC 가 걸고, 아웃트리거가
        고정되면 재설정으로 푼다.

        원인을 가려 알린다(2026-12-14): 비상정지면 ERUT 에는 비상정지(E1002 — _update_estop)만 나간다. 차량 이동
        인터락은 정상 동작이라 ERUT 에 따로 보내지 않는다(사용자 결정 — 그 사이 로봇 알람도 싣지 않는다). 아웃트리거가
        고정돼 있고 비상정지도 아닌데 SAFEGUARD_UNEXPLAINED_MS 넘게 걸려 있으면 E9204(stop)로 알리고, 풀리면 지운다.
        세이프가드 정지 중에는 로봇을 출발(play)시키지 않고, 풀리면 미뤄 둔 출발을 한다.
        """
        stopped = self._safety_stopped_now()
        cause = self._safeguard_cause() if stopped else ""
        io = self.screens["io"]
        before_cause = getattr(self, "_safeguard_cause_now", "")
        before_wait = getattr(self, "_safeguard_wait_shown", False)
        self._safeguard_cause_now = cause
        if stopped:
            io.set_value("SAFETY", self._safety_label(),
                         "대기" if getattr(self, "_safety_waiting_reset", False) else "정지")
        else:
            io.set_value("SAFETY", "정상", "정상")
        if stopped == getattr(self, "_robot_safety_stop", False):
            self._show_cobot_link(getattr(self, "_cobot_link", True))     # 정지 ↔ 재설정 대기 글자
            if stopped and cause != before_cause:
                self.main_screen.show_activity(f"로봇 세이프가드 정지 — {self._safeguard_text(cause)}.")
                self._watch_unexplained_safeguard(cause)
            waiting = stopped and getattr(self, "_safety_waiting_reset", False)
            if waiting and not before_wait:
                self.main_screen.show_activity(
                    "로봇 세이프가드 신호가 정상으로 돌아왔습니다 — 재설정(CI4 · CI5)을 기다립니다.")
            self._safeguard_wait_shown = waiting
            return
        self._robot_safety_stop = stopped
        self._safety_stop_changed_at = time.monotonic()
        self._safeguard_wait_shown = False
        self._show_cobot_link(getattr(self, "_cobot_link", True))
        if stopped:
            self.main_screen.show_activity(f"로봇 세이프가드 정지 — {self._safeguard_text(cause)}.")
            self._watch_unexplained_safeguard(cause)
            return
        self._clear_unexplained_safeguard()
        self.main_screen.show_activity("로봇 세이프가드 정지가 풀렸습니다(재설정).")
        self._kick_robot_normal_waiters()

    def _watch_unexplained_safeguard(self, cause: str) -> None:
        """원인 모를 세이프가드 정지 — 잠시 뒤에도 그대로면 E9204 로 알린다. 다른 원인이 되면 지운다."""
        if cause != "unexplained":
            self._clear_unexplained_safeguard()
            return
        self._safeguard_watch_id = getattr(self, "_safeguard_watch_id", 0) + 1
        watch_id = self._safeguard_watch_id
        _call_later(self, self.SAFEGUARD_UNEXPLAINED_MS, lambda: self._report_unexplained_safeguard(watch_id))

    def _report_unexplained_safeguard(self, watch_id: int) -> None:
        if watch_id != getattr(self, "_safeguard_watch_id", 0) or getattr(self, "_safeguard_reported", False):
            return
        if not getattr(self, "_robot_safety_stop", False) or self._safeguard_cause() != "unexplained":
            return
        self._safeguard_reported = True
        detail = f"로봇 세이프가드 정지 — {self._safeguard_text('unexplained')}"
        self._add_alarm("E9204", detail)
        self.erut_session.raise_error({
            "code": "E9204", "name": "ROBOT_SAFETY_STOP", "level": "stop",
            "recovery": "manual", "detail": detail,
        })

    def _clear_unexplained_safeguard(self) -> None:
        self._safeguard_watch_id = getattr(self, "_safeguard_watch_id", 0) + 1
        if getattr(self, "_safeguard_reported", False):
            self._safeguard_reported = False
            if "E9204" in self.erut_session.error_codes():
                self.erut_session.clear_error("E9204")

    def _in_safety_stop_window(self) -> bool:
        """안전정지 중이거나 막 풀렸거나, 차량 · 리프트가 움직이는 중인가 — 로봇 알람을 밖에 안 낸다."""
        if getattr(self, "_robot_safety_stop", False):
            return True
        if time.monotonic() - getattr(self, "_safety_stop_changed_at", -1e9) < self.SAFETY_STOP_GRACE_S:
            return True
        return any(m.moving for m in (self.amr, self.lift, self.outrigger))

    def _handle_robot_alarm(self, text: str) -> None:
        """로봇(30001 포트) 실시간 알람 스트림을 MQTT evt/error 로도 내보낸다.

        ROS 쪽 AlarmManager가 이미 짧은 시간 창(기본 2초) 안에서만 중복을
        누르고 그 창이 지나 다시 발생한 알람은 새로 흘려보내므로, 여기서는
        받은 그대로 한 번 raise_error 한다. probe_error(레지스터 299)와
        달리 이 알람은 레지스터에 남아 계속 폴링되는 '상태'가 아니라
        그 순간 로봇이 찍어 보낸 로그성 이벤트라서 "-CLEAR" 짝이 따로
        필요 없다 — cobot_manual_screen.add_alarm 쪽 목록 표시와는 별개로,
        여기서는 MQTT 전달만 담당한다.
        """
        # 알람 스트림은 그 순간의 기록이라 「풀렸다」가 따로 오지 않는다. 경고로
        # 내고, 같은 알람이 잠잠해지면 스스로 해제를 보낸다(recovery=auto) —
        # 예전엔 manual 로 내고 풀지 않아 errors[] 에 계속 남았다(ERUT Q-03).
        # 태스크를 멈추게 한 알람이면 E9202 가 따로 stop 으로 나간다.
        self._last_robot_alarm = (time.monotonic(), str(text))
        if self._in_safety_stop_window():
            # 차량 이동 중 PLC 안전정지에 딸린 알람 — 화면 알람 목록에만 남고 ERUT 로는 안 보낸다.
            return
        self.erut_session.raise_error({
            "code": "E9201", "name": "ROBOT_ALARM", "detail": text,
            "level": "warning", "recovery": "auto",
        })
        timer = getattr(self, "_robot_alarm_clear_timer", None)
        if timer is None:
            timer = self._robot_alarm_clear_timer = QTimer(self)
            timer.setSingleShot(True)
            timer.timeout.connect(lambda: self.erut_session.clear_error("E9201"))
        timer.start(self.ROBOT_ALARM_CLEAR_MS)

    #: 로봇 알람(E9201) 경고를 스스로 푸는 때 — 같은 알람이 이만큼 잠잠하면 [ms].
    ROBOT_ALARM_CLEAR_MS = 10_000
    #: 스캔 중 태스크가 멈춘 것을 장애로 보기 전에 기다리는 시간 [ms]. 정상 완료면
    #: 로봇이 완료(290 = 5)를 먼저 쓰고 홈으로 간 뒤 멈추므로 그 사이 넘어간다.
    TASK_STOP_GRACE_MS = 1_500

    def _watch_scan_task(self, state: int) -> None:
        """스캔 중 로봇 태스크가 스스로 멈췄는지 본다 — 멈췄으면 E9202(stop).

        역기구학 해 없음·특이점처럼 컨트롤러가 태스크를 세우는 오류는 299 에
        사유가 안 남는다. 그대로 두면 RCS 는 스캔 중인 줄 알고 기다리고, ERUT 는
        완료(evt/complete)를 영영 못 받는다(ERUT Q-08, 2026-10-02 15:07). 이번
        play 에서 태스크가 도는 걸 본 뒤에 멈춘(3) 것만 본다 — 셀을 시작할 때
        RCS 가 보내는 stop 은 거르기 위해서다.
        """
        if self.sequencer.state is not SequencerState.SCANNING:
            return
        if getattr(self, "_unpark_sent", False) or getattr(self, "_rest_sent", False):
            return                       # 받침대 태스크가 도는 중이다 — 스캔 태스크가 아니다
        if state == self._TASK_STATE_RUNNING:
            self._scan_task_seen_running = True
            return
        if state != self._TASK_STATE_STOPPED or not getattr(self, "_scan_task_seen_running", False):
            return
        _call_later(self, self.TASK_STOP_GRACE_MS, self._report_scan_task_stopped)

    def _report_scan_task_stopped(self) -> None:
        if (self.sequencer.state is not SequencerState.SCANNING
                or getattr(self, "_robot_task_state", 0) != self._TASK_STATE_STOPPED
                or not getattr(self, "_scan_task_seen_running", False)):
            return
        self._scan_task_seen_running = False
        alarm = getattr(self, "_last_robot_alarm", None)
        cause = ""
        if alarm is not None and time.monotonic() - alarm[0] < 30.0:
            cause = f" — 로봇 알람: {alarm[1]}"
        text = f"스캔 중 로봇 태스크가 멈췄습니다{cause}"
        self.main_screen.show_activity(text)
        self._add_alarm("E9202", text)
        self.erut_session.raise_error({
            "code": "E9202", "name": "ROBOT_TASK_STOPPED", "detail": text,
            "level": "stop", "recovery": "reset_required",
        })
        if self.sequencer.state is SequencerState.SCANNING:
            self.sequencer.stop()

    def _add_alarm(self, code: str, text: str) -> None:
        """RCS 알람 목록에 번호를 붙여 올린다 — 번호는 docs/RCS_알람_목록 과 같다(2026-11-19).

        ERUT 로 보내는 detail 에는 번호를 붙이지 않는다(error.code 가 따로 있다). 운영 기록
        (알람이벤트)의 코드 칸에도 같은 번호가 남는다.
        """
        self.cobot_manual_screen.add_alarm(text, code)
        # 알람도 「알람 리셋」까지 알림 상자에 남긴다(2026-12-17).
        self.main_screen.add_error(code, text)

    def _reset_alarms(self) -> None:
        """화면에 남은 알림·알람을 지우고, 걸려 있던 장애도 해제한다.

        예전에는 장애 통보가 뜨면 지울 방법이 없어 문구가 계속 남았다.
        ERUT 가 `req/reset` 을 보냈을 때와 같은 해제를 운영자가 화면에서도
        할 수 있게 한다 — 현장에서 스테이션 조작을 기다릴 수 없다.
        """
        self._reset_robot_errors()              # 로봇 알람도
        # 알람만 푼다 — 팔 · 리프트는 움직이지 않는다(2026-12-10 사용자 결정). 장애가 풀려도 ERUT reset 처럼
        # 거두지 않는다(_home_after_reset 이 이 표시를 본다). 팔은 「로봇 홈」으로 거둔다.
        self._alarm_reset_only = True
        try:
            cleared = self.erut_session.clear_errors()
        finally:
            self._alarm_reset_only = False
        for code in cleared:
            self.data_recorder.log_event("해제", "운영자 알람 리셋", code=code)
        self.cobot_manual_screen.set_alarms([])
        self.main_screen.clear_activity()
        self._reset_vehicle_error()
        if cleared:
            self.main_screen.show_activity(f"장애 해제: {', '.join(cleared)}")

    def _show_ros_error(self, message: str) -> None:
        """ROS 수신 오류를 메인 화면에 간단한 운영 메시지로 표시한다."""
        self.main_screen.show_activity(f"ROS 오류: {message}")

    def navigate(self, key: str) -> None:
        """새 화면을 열고 이전 화면 복귀를 위해 현재 화면을 기록한다."""
        screen = self.screens.get(key)
        if screen is None or key == self._current_screen_key:
            return
        if key == "modes" and not self.is_admin():
            self._popup_refusal("운전 모드 저장", "관리자 모드에서만 쓸 수 있습니다.")
            return

        if key == "main":
            # 메인 화면은 탐색의 기준점이므로 이전 경로를 남기지 않는다.
            self._navigation_history.clear()
        else:
            self._navigation_history.append(self._current_screen_key)

        self._current_screen_key = key
        self.stack.setCurrentWidget(screen)
        self._refresh_access_visuals()
        # 기록을 보여 주는 화면은 열 때마다 파일을 다시 읽는다.
        if key in ("errors", "logs"):
            screen.refresh()

    # ------------------------------------------------------------ 작업자 · 관리자 권한 (2026-12-17)
    def _setup_access(self, store=None) -> None:
        """작업자 모드는 버튼 동작만 — 값 입력 · 모드 선택 · 설정 저장은 관리자 모드에서만(access_guard).

        늘 작업자 모드로 켠다. 로고를 다섯 번 연달아 누르면 비밀번호 → 권한 설정 창.
        """
        from smr_operator_ui.access_guard import AccessGuard, mark_admin_only, mark_operator_allowed
        from smr_operator_ui.screens.all_screens import FormScreen
        from smr_operator_ui.services.access_control import OPERATOR, AccessStore

        self.access_store = store if store is not None else AccessStore()
        self.access_mode = OPERATOR
        self._access_guard = AccessGuard(self, self.is_admin, parent=self)
        self._access_guard.install()
        self.top_bar.unlock_requested.connect(self._open_access_settings)
        for screen in self.screens.values():
            if isinstance(screen, FormScreen):
                mark_admin_only(screen.save_button, screen.cancel_button)
        modes = self.screens["modes"]
        mark_admin_only(modes.load_button, modes.save_button, modes.clear_button)
        mark_admin_only(self.screens["settings"].tiles["modes"])      # 화면도 작업자는 열지 못한다(2026-12-23)
        mark_admin_only(self.screens["logs"].delete_button, self.screens["manual"].pose_button)
        # 기록 화면 거르개는 작업자도 쓴다.
        mark_operator_allowed(self.screens["errors"].day_combo, self.screens["errors"].kind_combo,
                              self.screens["logs"].kind_combo)
        # 메인 화면 검사 대상 · 작업 영역 창 — 작업자는 시작 열 · 층과 검사 대상 지름만 바꾼다(2026-12-23).
        self.main_screen.edit_allowed = self.is_admin
        self.main_screen.target_blocker = self._target_edit_blocker
        self.main_screen.zone_counts = self._zone_choice_counts
        self._apply_access_mode()

    def is_admin(self) -> bool:
        from smr_operator_ui.services.access_control import ADMIN
        return getattr(self, "access_mode", "") == ADMIN

    def set_access_mode(self, mode: str) -> None:
        from smr_operator_ui.services.access_control import ADMIN, MODE_NAMES, OPERATOR
        mode = ADMIN if mode == ADMIN else OPERATOR
        if mode == self.access_mode:
            return
        self.access_mode = mode
        self._apply_access_mode()
        if not self.is_admin() and self._current_screen_key == "modes":
            self.navigate_back()                   # 작업자는 운전 모드 저장을 쓰지 못한다
        self.main_screen.show_activity(f"{MODE_NAMES[mode]} 모드로 바꿨습니다.")
        recorder = getattr(self, "data_recorder", None)
        if recorder is not None:
            recorder.log_event("권한", f"{MODE_NAMES[mode]} 모드로 바꿈")

    def _apply_access_mode(self) -> None:
        self.top_bar.set_admin(self.is_admin())
        self.bottom_bar.set_access(self.is_admin())
        self._refresh_access_visuals()

    def _refresh_access_visuals(self) -> None:
        if getattr(self, "_access_guard", None) is None:
            return
        from smr_operator_ui.access_guard import refresh_visuals
        refresh_visuals(self, self.is_admin())

    def _open_access_settings(self) -> None:
        """로고 다섯 번 — 비밀번호가 맞으면 권한 설정 창(작업자 / 관리자 · 비밀번호 재설정 · 확인)."""
        from smr_operator_ui.screens.access_dialogs import AccessSettingsDialog, PasswordDialog

        if PasswordDialog(self.access_store, parent=self).exec() != PasswordDialog.DialogCode.Accepted:
            return
        dialog = AccessSettingsDialog(self.access_store, self.access_mode, parent=self)
        if dialog.exec() == AccessSettingsDialog.DialogCode.Accepted:
            self.set_access_mode(dialog.chosen_mode)

    def navigate_back(self) -> None:
        """탐색 기록이 있으면 가장 최근에 방문한 화면으로 돌아간다."""
        if not self._navigation_history:
            return
        key = self._navigation_history.pop()
        if key == "modes" and not self.is_admin():       # 작업자는 운전 모드 저장으로 되돌아가지 않는다
            key = self._navigation_history.pop() if self._navigation_history else "main"
        screen = self.screens.get(key)
        if screen is not None:
            if key == "main":
                # 이전 버튼으로 메인에 도착한 경우에도 오래된 경로를 제거한다.
                self._navigation_history.clear()
            self._current_screen_key = key
            self.stack.setCurrentWidget(screen)
            self._refresh_access_visuals()

    # ------------------------------------------------------------ 운영 기록
    # 시스템 설정의 두 항목 이름. 저장 위치 아래에 기록을 남기고, 보존
    # 기간이 지난 파일은 지운다(services/data_recorder.py).
    DATA_DIR_FIELD = "데이터 저장 위치"
    RETENTION_FIELD = "로그 보존 기간"

    def _setup_data_recorder(self) -> None:
        """네 가지 운영 기록(작업·스캔 좌표·알람이벤트·통신)을 잇는다."""
        system = self.screens["system"]
        self.data_recorder = rec = DataRecorder(
            root_value=system.field(self.DATA_DIR_FIELD).text(),
            retention_days=system.field(self.RETENTION_FIELD).value(),
            parent=self,
        )
        rec.problem.connect(self._show_recorder_problem)
        # 알람·이벤트
        self.main_screen.activity_shown.connect(lambda text: rec.log_event("정보", text))
        self.cobot_manual_screen.alarm_added.connect(
            lambda text, code: rec.log_event("알람", text, code=code))
        self.erut_session.error_published.connect(self._record_erut_error)
        self.erut_session.error_cleared.connect(
            lambda code, message: self.data_recorder.log_event("해제", message, code=code))
        self.erut_session.message_published.connect(
            lambda code, text: rec.log_event("알림", text, code=code))
        # 통신 (MQTT 수신 스레드에서도 불린다 — 기록기가 잠금으로 막는다)
        self.erut.traffic = lambda d, topic, payload: rec.comms(d, "ERUT", topic, payload)
        # 작업기록·스캔 좌표
        self.sequencer.cell_status_changed.connect(self._record_cell_status)
        self.sequencer.state_changed.connect(self._record_sequencer_state)
        self.mark_runner.finished.connect(rec.mark_finished)
        self.ros_status.scan_state_changed.connect(
            lambda values: rec.set_robot_state(int(values[0])) if values else None)
        self.ros_status.tcp_pose_zero_changed.connect(rec.scan_point)
        # 설정 화면에서 저장하면 바로 반영한다.
        system.save_requested.connect(self._apply_system_settings)
        system.field(self.DATA_DIR_FIELD).setToolTip(f"실제 저장 폴더: {rec.root}")
        rec.purge_old()

    def _apply_system_settings(self, scope: str, values: dict) -> None:
        """저장 위치·보존 기간을 기록기에 넣는다(불러올 때·저장할 때)."""
        if scope != "system" or not hasattr(self, "data_recorder"):
            return
        rec = self.data_recorder
        before = rec.root
        if self.DATA_DIR_FIELD in values:
            rec.set_root(str(values[self.DATA_DIR_FIELD]))
        if self.RETENTION_FIELD in values:
            rec.set_retention_days(values[self.RETENTION_FIELD])
        self.screens["system"].field(self.DATA_DIR_FIELD).setToolTip(
            f"실제 저장 폴더: {rec.root}")
        if rec.root != before:
            self.main_screen.show_activity(f"운영 기록 저장 위치: {rec.root}")

    #: 차량 주행 속도 [m/s] 처음 값(0.1, 2026-11-12). SetJob.set_speed 로 싣는다 — 차량 설정
    #: 「차량 주행 속도」가 덮는다.
    VEHICLE_SPEED_MPS = 0.1

    # ---- 차량 설정 (2026-11-09) ----------------------------------------------------
    def _apply_vehicle_settings(self) -> None:
        """차량 설정을 반영한다 — 주행 속도 · 수동 화면 리프트 상한 · 배율 표시."""
        vehicle = self.screens["vehicle"]
        amr = getattr(self, "_vehicle_amr", None)
        if amr is not None:
            amr.speed_mps = vehicle.speed_mm_s() / 1000.0
            amr.standoff_m = vehicle.standoff_mm() / 1000.0
        lift = getattr(self, "_vehicle_lift", None)
        if lift is not None:
            lift.speed_mps = vehicle.lift_speed_mm_s() / 1000.0
        lift_max = int(vehicle.lift_max_mm())
        if lift_max > 0:
            self.screens["manual"].lift_target.setMaximum(lift_max)
        vehicle.set_target_diameter(self.main_screen.orbit_view.target_dimensions()[0] * 1000.0)

    def _on_vehicle_settings_saved(self, scope: str, _values: dict) -> None:
        if scope == "vehicle":
            amr = getattr(self, "_vehicle_amr", None)
            before = (amr.speed_mps, amr.standoff_m) if amr is not None else None
            self._apply_vehicle_settings()
            # 리프트 한계 높이는 AGV 노드 max_lift_height 로도 간다 — 바뀌었으면 노드를 다시 띄운다(작업 중이면 안 함).
            if hasattr(self, "agv_node"):
                self._apply_agv_node()
            if amr is not None and before != (amr.speed_mps, amr.standoff_m):
                # 주행 속도 · 모재 거리는 주행 작업(SetJob)마다 실어 보낸다(2026-11-24 검토). 모재 목표 거리 ·
                # 가이드 센서 거리는 아래 형상값(SetParms)으로 저장할 때 노드에 넣는다(2026-12-11).
                moving = " 지금 달리는(멈춰 둔) 작업은 처음 받은 값 그대로 끝까지 갑니다." if (
                    self.amr.moving or getattr(amr, "paused", False)) else ""
                self.main_screen.show_activity(
                    f"차량 설정 저장 — 주행 속도 {amr.speed_mps * 1000:,.0f} mm/s · 모재 목표 거리 "
                    f"{amr.standoff_m * 1000:,.0f} mm 는 다음 주행부터 적용됩니다.{moving}")
            # 「저장」을 누르면 AGV 노드 형상값(SetParms)을 넣는다 — RCS 시작과 함께 보내는 두 때 중 하나(2026-12-11).
            self._put_vehicle_parms("차량 설정 저장")
            # 정렬 최대 시간이 바뀌었으면 ERUT 자기소개를 다시 낸다(calibrate 시간).
            self.erut_session.refresh_info()

    def _vehicle_parms(self) -> tuple[float, float, float] | None:
        """AGV 노드 형상값(SetParms) [m] — (가이드 센서 거리, 모재 목표 거리, 모재 반지름). 지름을 모르면 None."""
        radius_mm = self._outer_radius_mm()
        if radius_mm <= 0:
            return None
        vehicle = self.screens["vehicle"]
        return (round(vehicle.body_offset_mm() / 1000.0, 4), round(vehicle.standoff_mm() / 1000.0, 4),
                round(radius_mm / 1000.0, 4))

    def _vehicle_parms_busy(self) -> str:
        """차량이 형상값을 받을 수 없는 까닭(AGV 노드는 서 있고 작업 · 정렬 · 리프트가 없을 때만 받는다). 없으면 ""."""
        status = self.vehicle.last_status
        state = str(status.get("state", ""))
        if state not in ("STOP", "HOLD", "FINISH"):
            return f"차량 상태 {state or '모름'}"
        if abs(float(status.get("speed", 0.0) or 0.0)) > 0.005:
            return "차량이 움직이는 중"
        if status.get("lift_state") in ("RUNNING", "PAUSE"):
            return "리프트 동작 중"
        if self.amr.moving or self.lift.moving or self._calibration_in_progress():
            return "주행 · 리프트 · 캘리브레이션 작업 중"
        return ""

    def _put_vehicle_parms(self, reason: str) -> None:
        """형상값을 AGV 노드에 한 번 넣는다 — RCS 시작(노드 연결) · 차량 설정 「저장」 때만 부른다(2026-12-11).

        차량이 일하는 중이면 보내지 않고 알리기만 한다(노드가 거절한다) — 다시 보내지도 않는다. 노드와 아직
        이어지지 않았으면 이어질 때 넣는다.
        """
        values = self._vehicle_parms()
        if values is None:
            self.main_screen.show_activity(
                f"[차량] 검사 대상 지름이 없어 차량 형상값을 넣지 않았습니다({reason}).")
            return
        if not self.vehicle.online or not self.vehicle.supports(PARMS_SERVICE):
            self._parms_on_link = True
            if reason != "RCS 시작":
                self.main_screen.show_activity(
                    f"[차량] 차량과 연결되지 않아 형상값은 연결되면 넣습니다({reason}).")
            return
        busy = self._vehicle_parms_busy()
        if busy:
            self.main_screen.show_activity(
                f"[차량] 차량 형상값을 넣지 않았습니다 — {busy}({reason}). 차량이 선 뒤 차량 설정에서 "
                "「저장」을 다시 누르세요.")
            return

        def done(ok: bool, message: str) -> None:
            if ok:
                self.main_screen.show_activity(
                    f"[차량] 차량 형상값을 넣었습니다 — {describe_parms(values)} ({reason})")
            else:
                why = explain_reject(message, self.screens["vehicle"].lift_max_mm())
                self.main_screen.show_activity(
                    f"[차량] 차량이 형상값을 받지 않았습니다 — {why}({reason}). 차량이 서 있고 작업이 "
                    "없을 때 차량 설정에서 「저장」을 다시 누르세요.")
        self.vehicle_parms.send(values, done)

    def _put_parms_on_link(self, *_args) -> None:
        """RCS 가 켜져(또는 차량 노드가 다시 켜져) 노드와 이어지면 형상값을 한 번 넣는다."""
        if not getattr(self, "_parms_on_link", False):
            return
        if not self.vehicle.online or not self.vehicle.supports(PARMS_SERVICE):
            return                      # 상태는 왔는데 서비스가 아직 안 보인다 — 다음 상태에서 다시 본다
        self._parms_on_link = False
        self._put_vehicle_parms("RCS 시작")

    def _on_vehicle_link_for_parms(self, online: bool) -> None:
        if online:
            self._put_parms_on_link()
        else:
            # 노드가 꺼졌을 수 있다 — 다시 켜지면 노드 기본값으로 뜬다. 이어지면 다시 넣는다.
            self._parms_on_link = True

    def _travel_scale(self) -> float:
        """모재 표면 거리 → 차량 주행 거리 배율 (√(R² − (센서 간격/2)²) + 모재 목표 거리 + 가이드 센서 거리) ÷ R."""
        diameter_mm = self.main_screen.orbit_view.target_dimensions()[0] * 1000.0
        return self.screens["vehicle"].travel_scale(diameter_mm)

    #: 시작 높이를 올려(358) 팔로 스캔할 수 있는 로봇 태스크 판.
    ARM_RAISE_TASKS = frozenset({"dusan_v6"})

    def _can_raise_arm(self) -> bool:
        version = getattr(self, "_task_version", "") or DEFAULT_TASK_VERSION
        return (version in self.ARM_RAISE_TASKS
                and not self.ros_status.lacks_write("scan_z_offset"))

    def _plan_lift(self, bottom_mm: float, height_mm: float) -> tuple[float, float, str]:
        """구역 [아래 끝, 아래 끝 + 세로] 을 훑을 (리프트 높이, 팔 올림 높이, 못 하는 까닭).

        높이 0 은 모재 아래 끝 = 리프트 최하단에서 그리퍼를 붙인 그리퍼 접촉 위치다(모재는 받침대 위,
        로봇은 리프트 위). 그 위치는 로봇 베이스에서 「그리퍼 접촉 위치 높이」(아래면 음수)에 있고,
        팔은 베이스 기준 「상승 한계」까지 오른다 — 리프트가 L 이면 모재 높이 L 에서 「상승 한계 −
        접촉 위치 높이」 만큼 위까지 닿는다(2026-11-23 — 예전에는 손으로 넣는 베이스 높이를 더했다). 그래서
          * 지금 리프트 높이에서 팔만 들어 닿으면 리프트는 그대로 두고 팔을 그만큼 든다
            (주행 전에 리프트를 0 으로 내리므로 낮은 구역은 리프트를 올리지 않는다).
          * 아니면 예전처럼 리프트를 구역 아래 끝으로 올린다. 리프트 한계 높이를 넘으면
            한계까지 올리고 나머지를 팔로 든다.
        팔을 못 드는 태스크(v6 전)면 늘 리프트로 구역 아래 끝까지 간다.
        """
        vehicle = self.screens["vehicle"]
        reach = vehicle.arm_reach_mm()
        lift_max = vehicle.lift_max_mm()
        bottom = max(float(bottom_mm), 0.0)
        top = bottom + max(float(height_mm), 0.0)
        if not self._can_raise_arm():
            if bottom > lift_max + 0.5:
                return lift_max, 0.0, (f"구역 아래 끝 {bottom:,.0f} mm 가 리프트 한계 높이 "
                                       f"{lift_max:,.0f} mm 를 넘습니다")
            return bottom, 0.0, ""
        current = max(float(self.lift.position), 0.0)
        if current <= bottom + 0.5 and top <= current + reach + 0.5:
            return current, max(bottom - current, 0.0), ""
        lift = min(bottom, lift_max)
        offset = bottom - lift
        if offset + (top - bottom) > reach + 0.5:
            return lift, 0.0, self._top_limit_text(top)
        return lift, offset, ""

    def _top_limit_text(self, top: float) -> str:
        """최대 작업 가능 높이를 넘었다 — 로봇 쪽에는 이 검사가 없고 RCS 가 본다(2026-11-09)."""
        vehicle = self.screens["vehicle"]
        return (f"구역 위 끝 {top:,.0f} mm 가 최대 작업 가능 높이 {vehicle.top_limit_mm():,.0f} mm "
                f"(리프트 한계 {vehicle.lift_max_mm():,.0f} + 로봇팔 상승 한계 {vehicle.reach_mm():,.0f})를 넘습니다")

    def _zone_reach_blocker(self, bottom_mm: float, height_mm: float, start_mm: float | None = None,
                            geometry: dict | None = None) -> str:
        """ERUT 구역을 리프트 · 팔로 닿을 수 없으면 그 까닭(→ 400 E6003). 지금 리프트와 무관하다.

        `start_mm` 은 ERUT 가 실어 보낸 거치 높이(geometry.mount_height) — 받아들이면 스캔 시작 높이가 될 값으로 본다.
        `geometry` 는 그 요청의 모재 — 원통 상단면이면 높이를 모재 위 끝으로 잡는다(없으면 지금 검사 대상).
        """
        if self._uses_start_z():
            return reach_problem(*self._face_heights(bottom_mm, height_mm, start_mm, geometry))
        vehicle = self.screens["vehicle"]
        bottom = max(float(bottom_mm), 0.0)
        top = bottom + max(float(height_mm), 0.0)
        if self._can_raise_arm():
            if top > vehicle.top_limit_mm() + 0.5:
                return self._top_limit_text(top)
            return ""
        if bottom > vehicle.lift_max_mm() + 0.5:
            return (f"구역 아래 끝 {bottom:,.0f} mm 가 리프트 한계 높이 "
                    f"{vehicle.lift_max_mm():,.0f} mm 를 넘습니다")
        return ""

    def _send_scan_z_offset(self, offset_mm: float) -> None:
        """팔을 들어 스캔할 높이를 로봇에 쓴다(358). 0 인데 노드가 칸을 모르면 보낼 것이 없다."""
        value = int(round(max(float(offset_mm), 0.0)))
        self._scan_z_offset_mm = value
        if value == 0 and not self.ros_status.writable("scan_z_offset"):
            return
        self.ros_status.send_value("scan_z_offset", value)

    def _send_scan_y_base(self, bottom_mm: float) -> None:
        """이번 구역 아래 끝의 모재 높이 [mm] 를 로봇에 쓴다(359, 2026-11-23). v7 은 바닥 기준 높이다
        (스캔 시작 높이 + 구역 아래 끝, 2026-12-08).

        로봇은 「이 값 + 지금 줄 높이」가 태스크 변수 up_clear_h 안이면 줄 바꿈에서 벽에서 up_clear_d
        만큼 물러섰다 오른다 — 받침대 위에 뜬 모재 아래 끝에 스캐너 홀더가 걸리지 않게. 노드가 칸을
        모르면(옛 판) 보내지 않는다 — 그러면 로봇은 0 으로 보고 구역마다 아래쪽을 물러서며 오른다.
        """
        value = int(round(max(float(bottom_mm), 0.0)))
        self._scan_y_base_mm = value
        if self.ros_status.writable("scan_y_base"):
            self.ros_status.send_value("scan_y_base", value)

    # ---- v7 스캔 시작 높이(2026-12-08) ------------------------------------------------
    #: 그리퍼 부착 위치의 높이(플랜지 Z)를 RCS 가 정해 361 · 362 로 주는 로봇 태스크 판.
    START_Z_TASKS = frozenset({"dusan_v7", "dusan_v8"})
    #: 이번 구역 (첫 줄 바닥 높이, 세로) [mm] — 리프트가 선 뒤 로봇을 틀 때 다시 셈한다.
    _start_z_zone: tuple[float, float] | None = None
    #: 마지막으로 보낸 플랜지 Z [mm].
    _start_z_mm: float | None = None

    def _uses_start_z(self) -> bool:
        version = getattr(self, "_task_version", "") or DEFAULT_TASK_VERSION
        return version in self.START_Z_TASKS

    def _height_limits(self) -> HeightLimits:
        """높이 계산에 쓰는 한계 — 로봇 베이스 · 홀더는 스캔 작업 설정, 리프트 · 팔은 차량 설정.

        팔 상승 한계 = 차량 설정 「로봇팔 상승 한계」(로봇 베이스 기준 플랜지 높이). 하강 한계는 두지 않는다
        (2026-12-09 — 시작 높이에 맞춰 계산한 대로 움직인다).
        """
        vehicle = self.screens["vehicle"]
        setup = self.screens["scan_setup"]
        eoat = int(float(self._work_area_extra.get("eoat_type") or 0))
        return HeightLimits(base_mm=setup.base_height_mm(), lift_max_mm=vehicle.lift_max_mm(),
                            z_max_mm=vehicle.reach_mm(), holder_drop_mm=setup.holder_drop_mm(eoat))

    def _zone_floor_mm(self, bottom_mm: float, start_mm: float | None = None) -> float:
        """구역 첫 줄 EOAT 중심의 바닥 높이 = 스캔 시작 높이(받침대 높이 = ERUT y 0) + 구역 아래 끝 y.

        플랜지 축은 그보다 EOAT 중심거리만큼 위다 — services/scan_height(2026-12-10). `start_mm` 을 주면 스캔 시작
        높이 대신 그 값을 쓴다(아직 넣지 않은 ERUT 거치 높이로 미리 볼 때).
        """
        start = self.screens["scan_setup"].start_height_mm() if start_mm is None else float(start_mm)
        return start + max(float(bottom_mm), 0.0)

    def _face_heights(self, bottom_mm: float, height_mm: float, start_mm: float | None = None,
                      geometry: dict | None = None) -> tuple[float, float, HeightLimits]:
        """scan_height 에 넘길 (첫 줄 바닥 높이, 로봇이 오르는 높이, 한계).

        원통 상단면은 구역 y 가 높이가 아니다 — 늘 모재 위 끝이고 한 줄이다. 3점 측정 때의 플랜지 높이(윗면 + 스캔
        작업 설정 값)를 그대로 주고, 스캔 높이로 내려가는 것은 로봇이 한다(382).
        """
        limits = self._height_limits()
        geometry = geometry or self._target_geometry()
        if geometry["shape"] != SHAPE_CYLINDER_TOP:
            return self._zone_floor_mm(bottom_mm, start_mm), height_mm, limits
        top = self._zone_floor_mm(0.0, start_mm) + float(geometry["height"])
        return top + self.screens["scan_setup"].top_probe_mm(), 0.0, replace(limits, holder_drop_mm=0.0)

    def _send_top_drop(self) -> None:
        """상단면이면 측정 높이에서 스캔 높이까지 내려갈 거리를 로봇에 쓴다(382, 0.1 mm)."""
        if self._top_face():
            self.ros_status.send_value("top_probe_drop", int(round(self._top_drop_mm() * 10.0)))

    def _cell_span_mm(self) -> float:
        sequencer = getattr(self, "sequencer", None)
        plan = sequencer.plan if sequencer is not None else None
        if plan is not None:
            return float(plan.cell_height)
        return float(self.main_screen.rect_view.work_area()[1])

    def _send_start_z(self, z_mm: float) -> bool:
        """플랜지 Z 를 로봇에 쓴다(361 = 0.1 mm, 362 = 1 은 노드가 함께 쓴다)."""
        self._start_z_mm = float(z_mm)
        return self.ros_status.send_value("start_z", int(round(float(z_mm) * 10.0)))

    def _start_z_blocker(self) -> str:
        if self.ros_status.lacks_write("start_z"):
            return ("로봇 제어 노드가 그리퍼 부착 높이 칸(레지스터 361 · 362)을 모릅니다 — RCS PC 에서 "
                    "colcon build 를 다시 해야 합니다")
        return ""

    def _apply_erut_mount_height(self, mm: float) -> None:
        """ERUT geometry.mount_height(거치 높이 — 바닥 → 지그 윗면)를 「스캔 시작 높이」로 넣는다(if-0.16 Q-61).

        스캔 시작 높이는 받침대 높이(바닥 → 검사체 아래 끝 = ERUT y 0)라 같은 값이다. 구역 첫 줄 높이 = 이 값 +
        구역 y. calibrate · prepare · start 를 받아들일 때 geometry 가 실려 오면 넣고 저장한다(같으면 그대로) —
        mount_height 칸이 없으면 0 이다(규격). geometry 가 통째로 없는 요청은 마지막으로 받은 값을 쓴다.
        이 값만 스캔 시작 높이를 바꾼다 — 화면 · 운전 모드 슬롯에서는 바꾸지 않는다(2026-12-14 사용자 결정).
        """
        setup = self.screens["scan_setup"]
        wanted = int(round(float(mm)))
        if abs(setup.start_height_mm() - wanted) < 0.5:
            return
        before = setup.start_height_mm()
        setup.set_start_height(wanted)
        setup.save_requested.emit(setup.settings_scope, setup.values())
        self.main_screen.show_activity(
            f"스캔 시작 높이(거치 높이)를 {wanted:,} mm 로 바꿨습니다(예전 {before:,.0f} mm).")

    def _refresh_scan_setup(self) -> None:
        """메인 화면 제목 줄을 지금 시작 높이로 맞춘다. 상단면 높이에 따라 ERUT 자기소개(shapes)도 바뀔 수 있다."""
        if not hasattr(self, "screens") or "scan_setup" not in self.screens:
            return
        self.main_screen.set_scan_start(self.screens["scan_setup"].start_height_mm())
        session = getattr(self, "erut_session", None)
        if session is not None:
            session.refresh_info()

    def _start_height_preview(self, start_mm: float, span_mm: float) -> str:
        """이 시작 높이 · 구역 세로에 로봇이 닿지 않으면 그 까닭, 닿으면 "" — 계산 과정은 보이지 않는다(2026-12-30 사용자)."""
        if not self._uses_start_z():
            version = getattr(self, "_task_version", "") or DEFAULT_TASK_VERSION
            return f"로봇 태스크 {version} 은(는) 시작 높이를 쓰지 않습니다."
        return plan_start_height(*self._face_heights(0.0, span_mm, start_mm)).reason

    def _move_lift_for_cell_v7(self, bottom_mm: float, height: float) -> None:
        """v7 — 구역 첫 줄 바닥 높이 H 에서 리프트 · 플랜지 Z 를 정한다(services/scan_height)."""
        floor, height, limits = self._face_heights(bottom_mm, height)
        plan = plan_start_height(floor, height, limits)
        reason = plan.reason or self._start_z_blocker()
        if reason:
            self._on_vehicle_problem(f"리프트 · 로봇 높이: {reason}")
            return
        self._start_z_zone = (floor, height)
        self._send_top_drop()
        self._send_start_z(plan.start_z_mm)
        self._send_scan_y_base(floor)
        self.main_screen.show_activity(
            f"상단면 측정 높이 {floor:,.0f} mm(바닥 기준) — 리프트 {plan.lift_mm:,.0f} mm 에서 스캔합니다."
            if self._top_face() else
            f"구역 높이 {floor:,.0f}~{floor + height:,.0f} mm(바닥 기준) — 리프트 {plan.lift_mm:,.0f} mm 에서 스캔합니다.")
        self.lift.move_to(plan.lift_mm, " mm")

    def _confirm_start_z(self) -> bool:
        """로봇을 틀기 전에 리프트가 실제로 선 높이에서 플랜지 Z 를 다시 셈해 보낸다(v7).

        리프트는 목표에서 조금 어긋나 설 수 있다 — 그만큼 Z 로 맞춘다. 못 닿으면 틀지 않는다.
        """
        floor, span, limits = self._face_heights(0.0, self._cell_span_mm())
        zone = self._start_z_zone or (floor, span)
        plan = check_at_lift(zone[0], zone[1], float(self.lift.position), limits)
        reason = plan.reason or self._start_z_blocker()
        if reason:
            self._on_vehicle_problem(f"리프트 · 로봇 높이: {reason}")
            return False
        self._send_top_drop()
        self._send_start_z(plan.start_z_mm)
        self._send_scan_y_base(zone[0])
        return True

    def _move_lift_for_cell(self, bottom_mm: float) -> None:
        """이번 구역 높이로 — 팔이 닿으면 리프트는 그대로 두고 팔을 든다(_plan_lift)."""
        plan = self.sequencer.plan
        height = float(plan.cell_height) if plan is not None else 0.0
        if self._uses_start_z():
            self._move_lift_for_cell_v7(bottom_mm, height)
            return
        lift, offset, reason = self._plan_lift(bottom_mm, height)
        if reason:
            self._on_vehicle_problem(f"리프트 · 로봇 높이: {reason}")
            return
        self._send_scan_z_offset(offset)
        self._send_scan_y_base(bottom_mm)
        if offset > 0:
            self.main_screen.show_activity(
                f"리프트 {lift:,.0f} mm 에서 로봇이 팔을 {offset:,.0f} mm 들어 스캔합니다"
                f"(구역 {bottom_mm:,.0f}~{bottom_mm + height:,.0f} mm).")
        self.lift.move_to(lift, " mm")

    def _setup_vehicle(self) -> None:
        """ROS 차량 제어 노드와 붙는다(vehicle_interfaces). 없으면 더미로만 돈다."""
        self.vehicle = VehicleClient(self.ros_status, parent=self)
        self._vehicle_amr = VehicleAmrAdapter(self.vehicle, self.VEHICLE_SPEED_MPS, parent=self)
        # 차량 설정이 먼저 불러와졌으면 그 속도를 쓴다.
        self._vehicle_amr.speed_mps = self.screens["vehicle"].speed_mm_s() / 1000.0
        # SetJob.radius = 목표 대상(모재) 반지름 [m] — 보낼 때마다 검사 대상 바깥 지름 / 2 를 묻는다.
        self._vehicle_amr.radius_source = lambda: self._outer_radius_mm() / 1000.0
        self.amr.add_backend("vehicle", self._vehicle_amr)
        # 리프트 — 자동 동작 중에는 SetMvLift(lift_control), 속도는 차량 설정 「리프트 속도」.
        self._vehicle_lift = VehicleLiftAdapter(
            self.vehicle, self.screens["vehicle"].lift_speed_mm_s() / 1000.0, parent=self)
        self.lift.add_backend("vehicle", self._vehicle_lift)
        # 아웃트리거 — 자동 모드에서는 고정 = 거리 0 작업(도착 HOLD), 해제 = FINISH. 작업 값은 AMR 과 같다.
        vehicle_outrigger = VehicleOutriggerAdapter(self.vehicle, parent=self)
        vehicle_outrigger.job_values = self._vehicle_amr.job_values
        self.outrigger.add_backend("vehicle", vehicle_outrigger)
        self._vehicle_outrigger = vehicle_outrigger
        # 자동 모드의 리프트는 HOLD 에서만 움직인다 — HOLD 가 아니면 리프트가 이것(거리 0 작업)으로 먼저 고정한다.
        self._vehicle_lift.holder = vehicle_outrigger
        # 그 자리 작업 끝(RobotControl state "FINISH") — 차량이 홀딩을 풀고 아웃트리거를 올린다.
        # 다음 주행 전에 보낸다(_prepare_to_drive). 더미 차량에는 없다.
        self._vehicle_finish = VehicleFinishAdapter(self.vehicle, parent=self)
        self._vehicle_finish.activity.connect(self.main_screen.show_activity)
        # 작업 끝 정리(ERUT initialize, 2026-12-16) — 순서는 WrapUpSequence, 장비 동작은 앱이 넘긴다.
        self.wrapup = WrapUpSequence(SimpleNamespace(
            outriggers_down=lambda: (vehicle_fixed(self.vehicle.last_status or {}) if self.amr.active == "vehicle"
                                     else self.outrigger.position >= 1),
            robot_at_home=lambda: not self._robot_motion_block_reason("lift"),
            arm_on_rest=self._arm_on_rest,
            send_home=self._send_home,
            send_rest=self._send_rest,
            rest_timeout_ms=lambda: self.REST_REPLY_TIMEOUT_MS + self._unpark_extra_ms(),
            lift=self.lift, outrigger=self.outrigger,
        ), parent=self)
        self.wrapup.activity.connect(self.main_screen.show_activity)
        self.wrapup.finished.connect(self._on_wrapup_finished)
        self._vehicle_hinted = False
        for motion in (self.amr, self.lift, self.outrigger, self._vehicle_finish):
            motion.problem.connect(self._on_vehicle_problem)
        # E2001 다음에 — 출발한 뒤 접힌 주행은 위치를 잃었다(원점 무효 E1003).
        self._vehicle_amr.problem.connect(self._on_drive_position_lost)
        self.vehicle.online_changed.connect(self._apply_vehicle_mode)
        self.vehicle.online_changed.connect(self._on_vehicle_online_for_job)
        self.vehicle.online_changed.connect(self._hint_vehicle_available)
        # 형상값(SetParms) — RCS 가 켜져 노드와 이어질 때 · 차량 설정 「저장」 때만 넣는다(2026-12-11 사용자 결정).
        self.vehicle_parms = VehicleParmsSender(self.vehicle, parent=self)
        self._parms_on_link = True
        self.vehicle.online_changed.connect(self._on_vehicle_link_for_parms)
        self.vehicle.status_changed.connect(self._put_parms_on_link)
        # AGV 제어 노드(AGV 담당 steer_agv) — 내장이면 RCS 가 자식으로 띄운다(2026-11-24).
        self.agv_node = AgvNodeSupervisor(self)
        self.agv_node.external_present = lambda: self.vehicle.online
        self.agv_node.activity.connect(self.main_screen.show_activity)
        self.agv_node.state_changed.connect(lambda _text: self._refresh_receiver())
        # 「AGV 테스트 PLC」 연결권 넘기기(2026-12-10) — 요청 파일을 1 초마다 본다.
        self._agv_handed_over = False
        self._agv_take_back_since: float | None = None
        self._agv_handover_timer = QTimer(self)
        self._agv_handover_timer.setInterval(self.AGV_HANDOVER_POLL_MS)
        self._agv_handover_timer.timeout.connect(self._check_agv_handover)
        self._agv_handover_timer.start()
        # 받는 노드(내부 프로그램 · 외부 PC) 표시 · 외부 PC 확인 · PLC 포트 확인 (2026-11-24).
        connection = self.screens["connection"]
        self._agv_off_reason = ""
        self.link_probe = LinkProbe(self)
        self.link_probe.finished.connect(self._on_probe_finished)
        connection.plc_check_requested.connect(self._check_plc_port)
        connection.plc_sim_requested.connect(self._toggle_plc_sim)
        connection.external_check_requested.connect(self._check_external_pc)
        connection.agv_node_mode_changed.connect(lambda _mode: self._refresh_receiver())
        self.vehicle.online_changed.connect(lambda _online: self._refresh_receiver())
        self._receiver_timer = QTimer(self)
        self._receiver_timer.setInterval(self.RECEIVER_REFRESH_MS)
        self._receiver_timer.timeout.connect(self._refresh_receiver)
        self._receiver_timer.start()
        # 수동 제어 화면 — ManualCommand(리프트 포함) / ResetOdometry / RobotControl 로 보낸다.
        manual = self.screens["manual"]
        manual.manual_requested.connect(self._manual_command)
        # 버튼은 잠그지 않고 누를 때 묻는다 — 모드 · 로봇 자세로 안 되면 팝업으로 안내(2026-12-09).
        manual.blocker = self._manual_blocker
        manual.refused.connect(lambda text: self._popup_refusal("수동 제어 거절", text))
        manual.lift_requested.connect(self._manual_lift)
        manual.odometry_reset_requested.connect(self._reset_vehicle_odometry)
        # 수동 화면 「정지」(리프트 카드) — STOP 이면 AGV 노드가 리프트를 그 자리 높이에 붙잡는다(halt_lift).
        # 자동 모드 HOLD 에서는 STOP 대신 리프트를 그 자리에 세운다(_manual_vehicle_stop).
        manual.stop_requested.connect(self._manual_vehicle_stop)
        manual.reset_requested.connect(lambda: self.vehicle.control(reset=True))
        self.vehicle.status_changed.connect(manual.set_status)
        # 홀드 램프는 자동 모드에서 HOLD 까지 본다(2026-12-10) — PLC 모드를 같이 넘긴다.
        self.vehicle.plc_mode_changed.connect(manual.set_plc_mode)
        manual.set_plc_mode(self.vehicle.plc_mode)
        # I/O 화면의 차량 항목(비상정지 · 접근 감지 · 아웃트리거 · 리프트 · 수평 · 상태 등).
        self.vehicle.status_changed.connect(self.screens["io"].set_vehicle_status)
        self.vehicle.online_changed.connect(
            lambda online: None if online else self.screens["io"].set_vehicle_status(None))
        self.vehicle.status_changed.connect(self._on_pause_tick)
        self.vehicle.command_result.connect(self._show_vehicle_command_result)
        # 2026-11-17 에 더한 칸 — 비상정지 · 접근 감지 · 배터리 · 한 바퀴 측정 · 작업 시작 버튼.
        self.vehicle.status_changed.connect(self._on_vehicle_safety)
        self.vehicle.status_changed.connect(self._show_vehicle_extras)
        # 세이프가드 정지의 원인(차량 이동 · 비상정지)은 차량 상태로 가린다 — 바뀌면 다시 본다(2026-12-14).
        self.vehicle.status_changed.connect(lambda _status: self._recheck_safeguard())
        self.vehicle.plc_mode_changed.connect(self.bottom_bar.set_mode)
        self.vehicle.plc_mode_changed.connect(self._on_plc_mode_changed)
        self.vehicle.plc_mode_changed.connect(self._sync_auto_lock)
        self.vehicle.online_changed.connect(
            lambda online: None if online else self._show_vehicle_extras({}))
        self.vehicle.status_changed.connect(self._track_measured_lap)
        self.vehicle.command_result.connect(self._on_measure_lap_result)
        self.vehicle.start_requested.connect(self._on_vehicle_start_button)
        self.vehicle.auto_ready_changed.connect(self.bottom_bar.set_auto_ready)
        self.vehicle.auto_ready_changed.connect(self._on_auto_ready_changed)
        # PLC 연결 — 차량 상태로 본다(상단 PLC · 연결 설정), 끊기면 「PLC 다시 연결」 = 차량 리셋(2026-11-20).
        self.vehicle.status_changed.connect(self._show_plc_status)
        # RCS 가 띄운 AGV 노드가 시작 직후 걸어 둔 카메라 703 을 푼다(2026-12-02).
        self.vehicle.status_changed.connect(self._reset_startup_camera_fault)
        self.vehicle.online_changed.connect(lambda online: None if online else self._show_plc_status(None))
        self.vehicle.command_result.connect(self._on_plc_reconnect_result)
        self.screens["connection"].plc_reconnect_requested.connect(self._request_plc_reconnect)
        # 목록에서 고르는 즉시 적용한다(저장은 값을 남길 뿐이다).
        self.screens["connection"].vehicle_mode_changed.connect(
            lambda _text: self._apply_vehicle_mode())
        self.screens["connection"].vehicle_mode_changed.connect(lambda _text: self._apply_agv_node())
        self.sequencer.state_changed.connect(self._sync_manual_interlock)
        # 작업 일시정지 · 재개 때 차량은 _pause_motions · _resume_motions 가 맡는다(STOP → 같은 목표로
        # 다시 보냄, 2026-11-12). 예전에는 여기서 PAUSED/RUNNING 도 보내 차량에 명령이 겹쳐 나갔다.
        self._show_vehicle_link(False)      # 시작할 때부터 '더미'라고 보이게
        # 차량 고정 확인(레지스터 309)을 로봇에 계속 알린다 — 로봇은 이
        # 값이 1 이어야 움직인다(dus5_init / dus5_goto_zero).
        self._vehicle_ready_ticks = 0
        self._vehicle_ready_timer = QTimer(self)
        self._vehicle_ready_timer.setInterval(self.VEHICLE_READY_MS)
        self._vehicle_ready_timer.timeout.connect(self._push_vehicle_ready)
        self._vehicle_ready_timer.start()
        # RCS 생존 신호(364) — 로봇 태스크(v7)는 이 값이 15 초 멈추면 스스로 선다(2026-12-22). 화면 스레드의 타이머라
        # RCS 가 얼어도 멈춘다.
        self._rcs_alive_timer = QTimer(self)
        self._rcs_alive_timer.setInterval(self.RCS_ALIVE_MS)
        self._rcs_alive_timer.timeout.connect(self.ros_status.send_rcs_alive)
        self._rcs_alive_timer.start()

    #: 차량 고정 확인을 다시 재는 주기 [ms].
    VEHICLE_READY_MS = 500
    #: 값이 그대로여도 다시 보내는 간격(위 주기의 배수). 로봇 노드가 다시
    #: 뜨면 레지스터가 0 으로 돌아가 있어 되풀이가 필요하다.
    VEHICLE_READY_REPEAT = 10
    #: RCS 생존 신호를 보내는 간격 [ms].
    RCS_ALIVE_MS = 1_000

    def _vehicle_secured(self) -> bool:
        """차량 쪽이 굳어 있는가 — 로봇이 팔을 뻗어도 되는 상태인가(레지스터 309 = 1).

        아웃트리거 고정 + 차량 정지 + 리프트 정지, 셋을 다 본다. 실제
        차량이면 차량이 주는 상태로, 더미면 어댑터 상태로 판단한다. 아니면 그 까닭은
        _vehicle_unsecured_reason 이 준다(같은 조건 하나로 309 와 거절 안내를 낸다, 2026-12-14).
        """
        return not self._vehicle_unsecured_reason()

    def _vehicle_unsecured_reason(self) -> str:
        """차량이 고정이 아닌 까닭(309 = 0 인 까닭) — 고정이면 "". 처음 걸리는 것 하나만 준다."""
        if self.amr.moving:
            return "차량이 주행 중입니다"
        if self.lift.moving:
            return "리프트가 움직이는 중입니다"
        if self.outrigger.moving:
            return "아웃트리거가 움직이는 중입니다"
        if self.amr.active != "vehicle":
            # 더미는 어댑터 값만 본다.
            return "" if self.outrigger.position >= 1 else "아웃트리거 해제 상태입니다(더미 차량)"
        status = self.vehicle.last_status
        if not self.vehicle.online or not status:
            return "차량 상태가 들어오지 않습니다(AGV 노드 · PLC 연결 확인)"   # 확인할 수 없다
        # 아웃트리거가 내려가 차량이 서 있으면(STOP · HOLD) 고정이다 — 자동 모드도 HOLD 까지 요구하지 않는다
        # (2026-12-15 현장: HOLD 를 만들려고 아웃트리거를 풀었다 다시 내렸는데 HOLD 가 안 돼 로봇이 309 를 못 받았다).
        # 자동 리프트만 HOLD 가 필요하다 — 리프트 어댑터가 그때 HOLD 를 만든다.
        mode = self.vehicle.plc_mode
        if mode == 1:
            return "차량 PLC 모드가 「주행 수동」(1)입니다"       # 로봇을 움직이지 않는다(2026-12-09)
        if status.get("hold") != "SET":
            return f"아웃트리거 해제 상태입니다(아웃트리거 {status.get('hold') or '?'})"
        code = int(status.get("error_code", 0) or 0)
        if code:
            return f"차량 오류 {code} 가 걸려 있습니다"
        if status.get("state") not in ("STOP", "HOLD"):
            return f"차량이 서 있지 않습니다(지금 {status.get('state') or '?'})"
        # 2026-11-17 에 더한 칸 — 모르면(칸 없음) 조건에서 뺀다.
        if status.get("estop", False):
            return "차량 비상정지가 눌려 있습니다"
        if not status.get("level_ok", True):
            return "차량 수평이 맞지 않습니다"
        return ""

    def _unpark_vehicle_blocker(self) -> str:
        """받침대 되돌리기를 틀면 안 되는 까닭 — 로봇이 309 를 영영 못 받아 태스크만 돌고 서 있게 된다(2026-12-14).

        되돌리기 태스크는 움직이기 전에 차량 고정 확인(309)을 기다린다. 자동 모드는 RCS 가 먼저 고정하지만
        (_secure_vehicle_then), 코봇 수동(0)은 조작반에서 아웃트리거를 내려야 한다 — 예전에는 그대로 틀어
        「로봇 동작 중」만 떴다(현장 12-14).
        """
        why = self._vehicle_unsecured_reason()
        if not why:
            return ""
        if self.amr.active == "vehicle" and self.vehicle.plc_mode == 0 and "아웃트리거" in why:
            hint = ("수동 제어 화면 「전체 내리기 (고정)」(또는 차량 조작반)으로 아웃트리거를 내린 뒤 다시 「로봇 홈」을 "
                    "누르세요")
        elif self.amr.active != "vehicle" and "아웃트리거" in why:
            hint = "수동 제어 화면에서 아웃트리거를 고정한 뒤 다시 「로봇 홈」을 누르세요"
        else:
            hint = "차량을 고정한 뒤 다시 「로봇 홈」을 누르세요"
        return (f"{why} — 받침대 위 팔을 홈으로 되돌리려면 차량이 고정돼 있어야 합니다(로봇이 차량 고정 확인 "
                f"309 를 기다립니다). 로봇 태스크는 틀지 않았습니다. {hint}")

    def _push_vehicle_ready(self) -> None:
        self._vehicle_ready_ticks += 1
        force = self._vehicle_ready_ticks % self.VEHICLE_READY_REPEAT == 0
        self.ros_status.send_vehicle_ready(self._vehicle_secured(), force=force)

    def _vehicle_mode(self) -> str:
        """설정값 — "auto" / "dummy" / "vehicle"."""
        screen = self.screens["connection"]
        field = screen.field("차량 제어")
        return screen.VEHICLE_MODES.get(field.currentText(), "auto") if field else "auto"

    def _wanted_backend(self) -> str:
        """지금 써야 할 장비. 자동이면 차량 상태가 들어오는지로 고른다."""
        mode = self._vehicle_mode()
        if mode != "auto":
            return mode
        return "vehicle" if self.vehicle.online else "dummy"

    def _apply_vehicle_mode(self) -> None:
        """연결 설정의 '차량 제어'를 반영한다. 움직이는 중이면 다음에 바꾼다."""
        mode = self._wanted_backend()
        if self.amr.active == mode:
            self._show_vehicle_link(self.vehicle.online)
            return
        motions = (self.amr, self.lift, self.outrigger)
        # 셋이 늘 같은 쪽을 보게 한다 — 하나라도 움직이는 중이면 아무것도 안 바꾼다.
        if any(m.moving for m in motions) or self._job_running():
            self.main_screen.show_activity(
                "차량이 움직이거나 작업 중이라 차량 제어를 바꾸지 않았습니다 — 멈춘 뒤 다시 저장하세요.")
            return
        for m in motions:
            m.select(mode)
        auto = " (자동)" if self._vehicle_mode() == "auto" else ""
        if mode == "vehicle":
            note = "" if self.vehicle.available else " — ROS·vehicle_interfaces 가 없어 명령을 보낼 수 없습니다"
            self.main_screen.show_activity(
                f"차량 제어{auto}: 차량 노드로 움직입니다 ({self.vehicle.topic('robot_status')}){note}")
        else:
            self.main_screen.show_activity(
                f"차량 제어{auto}: 더미 — 차량·리프트·아웃트리거는 실제로 움직이지 않습니다.")
        self._show_vehicle_link(self.vehicle.online)

    # ---- AGV 제어 노드 (내장, 2026-11-24) -------------------------------------------
    #: 연결 설정을 읽은 뒤 이만큼 기다렸다 띄운다 [ms] — ROS 탐색이 돌아야 다른 PC 의 노드가 보인다.
    AGV_NODE_START_DELAY_MS = 3000

    def _apply_ros_domain(self) -> None:
        """저장한 「ROS 도메인 ID」를 바로 적용한다 — RCS 를 다시 켜지 않아도 된다(2026-11-26).

        ROS 연결(로봇 상태 · 차량 클라이언트)을 새 도메인으로 다시 열고, RCS 가 띄운 로봇 제어 노드 ·
        AGV 제어 노드도 새 도메인으로 다시 띄운다(자식 프로세스는 환경 ROS_DOMAIN_ID 를 물려받는다).
        작업 중이거나 차량이 움직이면 미룬다 — 표시에 「멈춘 뒤 다시 저장」이 남는다. 칸을 비우면
        지금 도메인을 그대로 둔다(셸 환경으로는 되돌릴 수 없다).
        """
        screen = self.screens["connection"]
        wanted = screen.ros_domain_setting()
        current = os.environ.get("ROS_DOMAIN_ID", "") or "0"
        valid = wanted.isdigit() and 0 <= int(wanted) <= 232
        if not self._ros_started or not valid or wanted == current:
            screen.set_ros_domain_state()
            return
        if self._job_running() or any(m.moving for m in (self.amr, self.lift, self.outrigger)):
            screen.set_ros_domain_state(pending=True)
            self.main_screen.show_activity(
                f"작업 중이라 ROS 도메인을 {current} → {wanted} 로 바꾸지 않았습니다 — 멈춘 뒤 다시 저장하세요.")
            return
        os.environ["ROS_DOMAIN_ID"] = wanted
        # 노드를 다시 띄우는 동안 로봇이 잠깐 끊긴다 — 알람 없이 붙인다(2026-11-26).
        self._robot_link_quiet_until = time.monotonic() + self.ROBOT_LINK_QUIET_S
        self.ros_status.stop()
        self.ros_status.start()
        notes = []
        node = self.robot_node
        if getattr(node, "_process", None) is not None:
            node.stop()
            node.start()
            notes.append("로봇 제어 노드")
        elif node.local_node_pids():
            notes.append("따로 띄운 로봇 제어 노드는 그대로 — 그 터미널에서 새 도메인으로 다시 띄우세요")
        agv = getattr(self, "agv_node", None)
        if agv is not None and agv.running:
            agv.restart()
            notes.append("AGV 제어 노드")
        screen.set_ros_domain_state()
        tail = f" — 다시 띄움: {', '.join(notes)}" if notes else ""
        self.main_screen.show_activity(f"ROS 도메인을 {current} → {wanted} 로 바꿔 다시 붙었습니다{tail}.")
        # 차량 노드처럼 로봇도 그냥 다시 붙인다 — 저장 뒤 이어서 부르는 _auto_connect_robot 이 새 노드가 뜨기를
        # 기다렸다 붙는다(작업자가 「연결 해제」해 둔 경우는 빼고). 붙었던 주소 기억은 지워 다시 붙게 한다.
        self._robot_endpoint_sent = None

    # ---- 「AGV 테스트 PLC」 연결권 넘기기 (2026-12-10) -----------------------------------------
    #: 요청 파일을 보는 간격 [ms].
    AGV_HANDOVER_POLL_MS = 1000
    #: 돌려받을 때 넘겨받았던 노드의 차량 상태가 끊기기를 기다리는 한도 [s] — 넘으면 그냥 띄워 본다.
    AGV_TAKE_BACK_WAIT_S = 6.0

    def _agv_busy(self) -> bool:
        """작업 중이거나 차량 · 리프트 · 아웃트리거가 움직이는 중 — AGV 제어 노드를 바꾸지 않는다."""
        return self._job_running() or any(m.moving for m in (self.amr, self.lift, self.outrigger))

    def _check_agv_handover(self) -> None:
        """「AGV 테스트 PLC」가 연결권을 달라고 하면 RCS 의 AGV 제어 노드 · 마커 노드를 내려놓고, 그 창이 닫히면
        다시 띄워 돌려받는다. 차량 명령 · 상태는 넘긴 동안에도 같은 /vehicle/* 로 그 노드와 주고받는다.

        PLC 연결 · 마커 카메라는 한 프로그램만 쥘 수 있다. 작업 중 · 차량이 움직이는 중이면 끝날 때까지 미룬다
        (넘기면 컨트롤러가 새로 떠 받던 작업이 없어진다) — 실행 스크립트는 그동안 기다린다.
        """
        if not self._ros_started:
            return
        node = self.agv_node
        pid = node.handover_pid()
        if pid is not None:
            self._agv_take_back_since = None
            if node.running:
                if self._agv_busy():
                    if not node._reply.startswith("wait"):
                        self.main_screen.show_activity(
                            "「AGV 테스트 PLC」가 AGV 제어 노드 연결권을 달라고 합니다 — 작업 · 차량 동작이 끝나면 "
                            "넘깁니다.")
                    node.answer_handover("wait RCS 작업 중 — 작업이 끝나거나 멈추면 넘깁니다")
                    return
                node.stop()
            if not self._agv_handed_over:
                self._agv_handed_over = True
                node.start()                  # 띄우지 않고 상태 글만 「넘김」으로 바꾼다
                self.main_screen.show_activity(
                    f"「AGV 테스트 PLC」(pid {pid})에 AGV 제어 노드 연결권을 넘겼습니다 — PLC · 마커 카메라는 그쪽이 "
                    "쥐고, RCS 는 그 노드와 차량 명령 · 상태를 그대로 주고받습니다. 그 창을 닫으면 돌려받습니다.")
                self._refresh_receiver()
            node.answer_handover("released")
            return
        node.answer_handover("")
        if not self._agv_handed_over:
            return
        # 창을 닫았다 — 넘겨준 노드가 다 내려가고 그 노드의 차량 상태가 끊기면 다시 띄운다.
        if AgvNodeSupervisor.local_pids():
            return
        now = time.monotonic()
        if self._agv_take_back_since is None:
            self._agv_take_back_since = now
        if self.vehicle.online and now - self._agv_take_back_since < self.AGV_TAKE_BACK_WAIT_S:
            return
        self._agv_handed_over = False
        self._agv_take_back_since = None
        if self._agv_node_wanted():
            self.main_screen.show_activity("「AGV 테스트 PLC」를 닫았습니다 — 연결권을 돌려받아 AGV 제어 노드를 다시 "
                                           "띄웁니다.")
        self._apply_agv_node()

    def _agv_node_wanted(self) -> bool:
        """연결 설정상 RCS 가 AGV 제어 노드를 띄우는가 — 「ROS 차량 노드 고정」 + 「RCS 에서 실행」."""
        return (self._ros_started and self._vehicle_mode() == "vehicle"
                and self.screens["connection"].agv_node_mode() == "internal")

    def _apply_agv_node(self) -> None:
        """연결 설정대로 AGV 제어 노드를 켜고 끈다 — 차량 제어 「ROS 차량 노드 고정」 + 「RCS 에서 실행」일 때만.

        PLC 주소 · 포트 · 쓰기 · 조작 패널이 바뀌면 다시 띄운다. 작업 중 · 차량이 움직이는 중이면 바꾸지 않는다.
        「AGV 테스트 PLC」에 연결권을 넘긴 동안은 값만 받아 두고 띄우지 않는다(돌려받을 때 그 값으로 띄운다).
        """
        screen = self.screens["connection"]
        node = self.agv_node
        host, port = screen.plc_endpoint()
        lift_mm = self.screens["vehicle"].lift_max_mm()
        device, calibration = screen.marker_settings()
        config = (host, port, screen.plc_writes(), screen.agv_panel(), lift_mm / 1000.0 if lift_mm > 0 else None,
                  device, calibration)
        changed = config != (node.plc_host, node.plc_port, node.writes, node.panel, node.max_lift_m,
                             node.marker_device, node.marker_calibration)
        want = self._agv_node_wanted()
        busy = self._agv_busy()
        if node.running and (not want or changed) and busy:
            self.main_screen.show_activity("작업 중이라 AGV 제어 노드를 바꾸지 않았습니다 — 멈춘 뒤 다시 저장하세요.")
            return
        (node.plc_host, node.plc_port, node.writes, node.panel, node.max_lift_m,
         node.marker_device, node.marker_calibration) = config
        if not want:
            if node.running:
                node.stop()
                self.main_screen.show_activity("AGV 제어 노드를 껐습니다.")
            if screen.agv_node_mode() == "external":
                why = "외부 — 다른 PC · 따로 띄운 노드에 붙습니다"
            elif not self._ros_started:
                why = "꺼짐 — ROS 없이 실행"
            else:
                why = "꺼짐 — 차량 제어가 「ROS 차량 노드 고정」일 때만 RCS 가 띄웁니다"
            self._agv_off_reason = why
            self._refresh_receiver()
            return
        self._agv_off_reason = ""
        if getattr(self, "_agv_handed_over", False):
            self._refresh_receiver()          # 넘긴 동안은 띄우지 않는다 — 받아 둔 값은 돌려받을 때 쓴다
            return
        if node.running:
            if changed:
                node.restart()
            self._refresh_receiver()
            return
        node.start()
        self._refresh_receiver()

    # ---- 받는 노드 · 외부 PC 확인 · PLC 포트 확인 (2026-11-24) ----------------------------------
    #: 받는 노드 표시를 다시 보는 간격 [ms] — 이 PC 의 프로세스 목록 · ROS 발행자를 본다.
    RECEIVER_REFRESH_MS = 3000

    def _receiver_status(self) -> tuple[str, str]:
        """지금 RCS 명령을 받는 AGV 노드가 어디인지 — (글, 색 이름).

        고른 위치(RCS 내부 프로그램 · 외부 PC)와 실제를 맞대 본다. 차량 상태가 오는데 이 PC 에 차량 노드
        프로세스가 없으면 외부 PC 다. 같은 도메인에 차량 노드가 둘 이상이면 명령이 둘 다로 가므로 알린다.
        """
        screen = self.screens["connection"]
        node = self.agv_node
        domain = os.environ.get("ROS_DOMAIN_ID", "") or "0"
        if not self._ros_started:
            return "없음 — ROS 없이 실행", "Muted"
        mine = node.pid
        local = AgvNodeSupervisor.local_vehicle_nodes(exclude=mine)
        local_text = ", ".join(f"{name} pid {pid}" for pid, name in local)
        online = self.vehicle.online
        publishers = self.vehicle.status_publishers() if online else []
        many = (f" · 같은 도메인에 차량 노드가 {len(publishers)}개({', '.join(publishers)}) — 명령이 모두에게 갑니다"
                if len(publishers) > 1 else "")
        if screen.plc_sim and online and (local or mine is not None):
            who = local_text or f"RCS 내부 프로그램 (pid {mine})"
            return f"차량 모의기에 임시 연결 — {who} · 차량 상태 수신 중 (ROS 도메인 {domain}){many}", "StatusWarn"
        if screen.plc_sim and not online:
            return (f"차량 모의기에 임시 연결 — 차량 상태가 안 옵니다. 모의기의 ROS 도메인이 {domain} 인지 확인하세요",
                    "StatusDanger")
        if screen.agv_node_mode() == "external":
            ip = screen.external_pc_address()
            where = f"외부 PC{f' {ip}' if ip else ''}"
            if online and not local and mine is None:
                return f"{where} — 차량 상태 수신 중 (ROS 도메인 {domain}){many}", "StatusWarn" if many else "StatusGood"
            if online:
                return (f"이 PC 의 노드({local_text or f'pid {mine}'})가 받습니다 — 외부 PC 가 아닙니다{many}",
                        "StatusWarn")
            if self.vehicle.status_publishers():
                return f"{where} — {self._status_unreadable_text()}", "StatusDanger"
            return f"{where} 노드가 안 보입니다 — 「외부 PC 확인」을 누르세요 (ROS 도메인 {domain})", "StatusDanger"
        if getattr(self, "_agv_handed_over", False):
            who = local_text or "AGV 테스트 PLC"
            if online:
                return (f"「AGV 테스트 PLC」에 연결권을 넘김 — {who} 가 PLC 와 주고받고, RCS 는 그 노드로 차량 명령 · "
                        f"상태를 주고받습니다{many}", "StatusWarn" if many else "StatusGood")
            return (f"「AGV 테스트 PLC」에 연결권을 넘김 — 그 노드의 차량 상태가 아직 안 옵니다({who}, "
                    f"ROS 도메인 {domain} · PLC 연결 확인)", "StatusWarn")
        if mine is not None:
            text = f"RCS 내부 프로그램 (pid {mine}, PLC {node.endpoint()})"
            if online:
                return text + f" — 차량 상태 수신 중{many}", "StatusWarn" if many else "StatusGood"
            return text + " — 아직 차량 상태가 안 옵니다(PLC 연결 확인)", "StatusWarn"
        if online:
            if local:
                return f"이 PC 의 다른 노드({local_text})가 받습니다 — RCS 내부 프로그램은 띄우지 않았습니다{many}", \
                    "StatusWarn"
            return ("외부 PC 의 노드가 받습니다 — 같은 ROS 도메인에 이미 있어 RCS 내부 프로그램을 띄우지 않았습니다"
                    f"(「외부 PC」로 바꾸거나 그 노드를 끄세요){many}", "StatusWarn")
        reason = self._agv_off_reason or node.state
        return f"없음 — {reason}", "Muted" if self._agv_off_reason else "StatusDanger"

    def _refresh_receiver(self) -> None:
        screen = self.screens.get("connection")
        if screen is None or not hasattr(self, "agv_node"):
            return
        text, kind = self._receiver_status()
        screen.set_receiver(text, kind)

    def _check_plc_port(self) -> None:
        """「PLC 포트 확인」 — 노드와 따로, 이 PC 에서 PLC 주소:포트로 TCP 접속만 해 본다."""
        host, port = self.screens["connection"].plc_endpoint()
        if self.link_probe.run("plc", lambda: probe_tcp(host, port)):
            self.screens["connection"].set_plc_check(f"확인 중 — {host}:{port} …")

    # ---- 차량 모의기로 임시 연결 (2026-12-30) -------------------------------------------------
    def _real_vehicle_online(self) -> bool:
        """차량 상태를 이 PC 가 아닌 곳(외부 PC 의 AGV 노드)이 내고 있는가."""
        return (self.vehicle.online and self.agv_node.pid is None
                and not AgvNodeSupervisor.local_vehicle_nodes())

    def _toggle_plc_sim(self) -> None:
        """「차량 모의기로 임시 연결」 · 「임시 연결 끝내기」 — PLC 주소를 모의기로 돌리거나 되돌린다(저장 안 함).

        모의기가 답할 때만 돌린다. 실제 차량 노드가 보이는 동안은 거절한다 — 차량 명령은 ROS 로 가므로 주소만
        바꿔서는 실제 차량이 움직인다.
        """
        screen = self.screens["connection"]
        if self._agv_busy():
            screen.set_plc_check("작업 중 · 차량이 움직이는 중에는 바꿀 수 없습니다 — 멈춘 뒤 누르세요.", "StatusWarn")
            return
        if screen.plc_sim:
            screen.set_plc_sim(False)
            self._apply_plc_target("임시 연결을 끝냈습니다 — PLC 는 {} 입니다.")
            return
        if self._real_vehicle_online():
            screen.set_plc_check("외부 PC 의 실제 차량 노드가 연결돼 있어 바꾸지 않았습니다 — 그 노드를 끄거나 ROS 도메인을 "
                                 "바꾼 뒤 누르세요.", "StatusDanger")
            return
        host, port = screen.PLC_SIM_ENDPOINT
        if self.link_probe.run("plc_sim", lambda: probe_tcp(host, port)):
            screen.set_plc_check(f"차량 모의기 찾는 중 — {host}:{port} …")

    def _on_plc_sim_found(self, result) -> None:
        screen = self.screens["connection"]
        if not result.ok:
            host, port = screen.PLC_SIM_ENDPOINT
            screen.set_plc_check(f"● 차량 모의기가 없습니다({host}:{port}) — 이 PC 에서 차량 모의기를 먼저 켜세요.",
                                 "StatusDanger")
            return
        if self._agv_busy() or self._real_vehicle_online():      # 찾는 사이에 바뀌었다
            screen.set_plc_check("찾는 사이 차량이 움직이거나 실제 차량 노드가 연결돼 바꾸지 않았습니다.", "StatusWarn")
            return
        screen.set_plc_sim(True)
        self._apply_plc_target("차량 모의기에 임시로 연결했습니다 — {} (저장 안 함).")

    def _apply_plc_target(self, text: str) -> None:
        """바뀐 PLC 주소를 노드 · 표시에 반영한다. text 의 {} 는 주소:포트."""
        screen = self.screens["connection"]
        text = text.format("{}:{}".format(*screen.plc_endpoint()))
        screen.set_plc_check(f"● {text}" if screen.plc_sim else text, "StatusWarn" if screen.plc_sim else "Muted")
        self.main_screen.show_activity(text)
        self._apply_agv_node()                       # 내부 프로그램이면 새 주소로 다시 띄운다
        self._show_plc_status(self.vehicle.last_status if self.vehicle.online else None)

    def _check_external_pc(self) -> None:
        """「외부 PC 확인」 — 외부 PC 주소로 ping 하고, ROS 로 그 PC 의 노드가 보이는지 함께 알린다."""
        screen = self.screens["connection"]
        ip = screen.external_pc_address()
        if not ip:
            screen.set_external_check("외부 PC 주소를 넣으세요(예: 192.168.11.13).", "StatusWarn")
            return
        if self.link_probe.run("external", lambda: ping(ip)):
            screen.set_external_check(f"확인 중 — {ip} …")

    def _on_probe_finished(self, name: str, result) -> None:
        screen = self.screens["connection"]
        if name == "plc_sim":
            self._on_plc_sim_found(result)
            return
        if name == "plc":
            screen.set_plc_check(f"● {result.text}", "StatusGood" if result.ok else "StatusDanger")
            self.main_screen.show_activity(f"PLC 포트 확인 — {result.text}")
            return
        if name != "external":
            return
        domain = os.environ.get("ROS_DOMAIN_ID", "") or "0"
        local = AgvNodeSupervisor.local_vehicle_nodes(exclude=self.agv_node.pid)
        if not result.ok:
            text, kind = result.text, "StatusDanger"
        elif self.vehicle.online and not local:
            text, kind = f"{result.text} · ROS 로 그 PC 의 노드가 보입니다(차량 상태 수신 중)", "StatusGood"
        elif self.vehicle.online:
            names = ", ".join(f"{name} pid {pid}" for pid, name in local)
            text, kind = f"{result.text} · 차량 상태는 들어오지만 이 PC 의 노드({names})가 내는 것입니다", "StatusWarn"
        elif self.vehicle.status_publishers():
            text, kind = f"{result.text} · {self._status_unreadable_text()}", "StatusWarn"
        else:
            hints = [f"그 PC 의 ROS_DOMAIN_ID 가 {domain} 인지", "ROS_LOCALHOST_ONLY 가 1 이 아닌지"]
            if "microsoft" in platform.release().lower():
                hints.append("이 PC(WSL)의 Windows Hyper-V 방화벽이 들어오는 UDP 를 막지 않는지(docs/run_guide.md)")
            hints.append("그 PC 도 fastdds_profile.xml 을 쓰는지")
            text = (f"{result.text} · 길은 있지만 ROS 로 그 PC 의 노드가 안 보입니다 — 확인: "
                    + " · ".join(f"{i}) {h}" for i, h in enumerate(hints, 1)))
            kind = "StatusWarn"
        screen.set_external_check(f"● {text}", kind)
        self.main_screen.show_activity(f"외부 PC 확인 — {text}")

    def _status_unreadable_text(self) -> str:
        """차량 상태를 내는 노드는 ROS 로 보이는데 상태가 안 들어올 때 — 메시지 정의가 다르다(2026-11-24).

        이 PC 의 RobotStatus.msg 에 lift_state 를 더한 뒤 외부 PC 의 옛 정의와 어긋나 상태를 못 읽었다(서비스는 된다).
        """
        names = ", ".join(self.vehicle.status_publishers())
        return (f"ROS 로 차량 노드({names})는 보이는데 차량 상태(RobotStatus)를 읽지 못합니다 — 두 PC 의 "
                "vehicle_interfaces 메시지 정의가 다릅니다(lift_state 등). 양쪽에서 `ros2 interface show "
                "vehicle_interfaces/msg/RobotStatus` 를 비교하고, 같은 RobotStatus.msg 로 다시 빌드 · 노드를 다시 띄우세요")

    def _vehicle_offline_text(self) -> str:
        if self.vehicle.status_publishers():
            return f"차량 상태({self.vehicle.topic('robot_status')})가 들어오지 않습니다 — {self._status_unreadable_text()}."
        domain = os.environ.get("ROS_DOMAIN_ID", "") or "0"
        return (f"차량 상태({self.vehicle.topic('robot_status')})가 들어오지 않습니다 — AGV 제어 노드: "
                f"{self.agv_node.state}. RCS 의 ROS 도메인은 {domain} 입니다 — 따로 띄운 노드는 같은 "
                "ROS_DOMAIN_ID 여야 보입니다(연결 설정 「AGV 제어 노드」를 「RCS 에서 실행」으로 두면 RCS 가 띄웁니다).")

    def _system_mode_blocker(self) -> str:
        """차량 PLC 시스템 모드가 자동(DM001 = 2)이 아니거나 외부 정지(DM031 = 0)면 그 까닭, 아니면 "" (2026-12-03 · 12-11).

        ERUT 요청(query 빼고)과 RCS 「검사 시작」 · 「정렬 시작」을 막는다. AGV 노드는 자동 모드에서만 주행 ·
        정렬 · 작업 끝을 받아, 수동 모드로 받아 두면 팔부터 움직인 뒤 차량 단계에서 E2001 로 멈췄다.
        모드를 모를 때(AGV 노드 /diagnostics 가 안 옴 — 「자동 (차량이 있으면 차량)」인데 차량이 없을 때 포함)도
        막는다. 차량 제어를 「더미 (차량 없이)」로 둔 시험만 PLC 가 없어 보지 않는다.
        """
        if self._vehicle_mode() == "dummy":
            return ""
        if self.screens["connection"].plc_sim and self._real_vehicle_online():
            return ("차량 모의기에 임시 연결 중인데 실제 차량 노드가 받고 있습니다 — 연결 설정에서 「임시 연결 끝내기」를 "
                    "누르거나 실제 차량 노드를 끄세요")
        mode = self.vehicle.plc_mode
        if mode == 2:
            # 2026-12-11 AGV 판: 자동 모드여도 DM031 0(차량 「스톱」 = 외부 정지)이면 노드가 출발 · 리프트 · 재개를
            # 모두 거절한다 — 수동 모드처럼 받지 않는다. 모름(-1)은 막지 않는다.
            if getattr(self.vehicle, "auto_ready", -1) == 0:
                return ("차량이 정지(스톱) 상태입니다 — 차량 「스타트」를 누른 뒤 다시 하세요")
            return ""
        if mode in PLC_MODE_NAMES:
            return (f"차량 PLC 시스템 모드가 「{PLC_MODE_NAMES[mode]}」(수동)입니다 — 차량 조작반에서 자동으로 "
                    "바꾼 뒤 다시 하세요")
        return ("차량 모드를 알 수 없습니다 — 차량 연결을 확인하세요")

    def _vehicle_start_blocker(self) -> str:
        """차량으로 움직여야 하는데 차량이 안 보이면 그 까닭 — 시작하면 첫 차량 동작에서 멈추므로 시작하지 않는다."""
        mode_blocker = self._system_mode_blocker()
        if mode_blocker:
            return mode_blocker
        if self._vehicle_mode() != "vehicle" and self.amr.active != "vehicle":
            return ""
        if not self.vehicle.available:
            return ("차량 인터페이스를 쓸 수 없습니다 — ROS 워크스페이스를 소싱하고 RCS 를 다시 띄우세요"
                    " (source install/setup.bash).")
        if not self.vehicle.online:
            return self._vehicle_offline_text()
        miss = self.screens["vehicle"].sensors_miss(self.main_screen.orbit_view.target_dimensions()[0] * 1000.0)
        if miss:
            return miss
        low = self.erut_session.low_battery()
        if low is not None:
            return (f"배터리 {low[0]}% — {low[1]}% 이상 필요합니다(차량 설정 「배터리 최소」). "
                    "충전한 뒤 시작하세요.")
        return ""

    def _show_vehicle_link(self, online: bool) -> None:
        # 상단 AMR 은 차량 상태가 실제로 들어오는지만 보여 준다(PLC 는 차량 노드가 맡는다).
        self.top_bar.badges["AMR"].set_connected(bool(online))
        vehicle = self.amr.active == "vehicle"
        self._sync_auto_lock()
        manual = self.screens["manual"]
        if not vehicle:
            manual.set_available(False, "차량 제어가 '더미'입니다 — 연결 설정에서 'ROS 차량 노드'로 바꾸면 쓸 수 있습니다.")
        elif not online:
            manual.set_available(False, f"차량 상태({self.vehicle.topic('robot_status')})가 들어오지 않습니다 — 차량 제어 노드를 확인하세요.")
        else:
            manual.set_available(True)

    def _hint_vehicle_available(self, online: bool) -> None:
        """더미인데 차량 상태가 들어오면 한 번 알려 준다.

        차량 노드는 떠 있는데 RCS 가 더미인 채로 작업을 돌리면, 화면 순서만
        흐르고 차량은 가만히 있는다. 그 상황을 먼저 짚어 준다.
        """
        if not online or self.amr.active == "vehicle" or getattr(self, "_vehicle_hinted", False):
            return
        self._vehicle_hinted = True
        message = (f"차량 상태({self.vehicle.topic('robot_status')})가 들어오는데 차량 제어가 "
                   "'더미'로 고정돼 있습니다 — 연결 설정에서 '자동'이나 'ROS 차량 노드 고정'으로 바꾸세요.")
        self.main_screen.show_activity(message)
        self._add_alarm("E9309", message)

    # ---- PLC 연결 (2026-11-20) -----------------------------------------------------
    # AGV 판 인터페이스에는 PLC 전용 필드 · 서비스가 없다 — 차량 상태로 본다. 상태가 안 오면 모름,
    # 오류 701(PLC_COMM_LOST)이면 연결 실패, 그 밖에는 연결됨(차량 노드가 PLC 값을 싣고 있다).
    PLC_BADGE = {"CONNECTED": ("연결됨", "StatusGood"), "FAILED": ("연결 실패", "StatusDanger")}

    @staticmethod
    def _plc_state_of(status: dict | None) -> str:
        """차량 상태 → "CONNECTED" · "FAILED" · ""(모름)."""
        if not status:
            return ""
        return "FAILED" if int(status.get("error_code", 0) or 0) == PLC_COMM_LOST else "CONNECTED"

    def _show_plc_status(self, status: dict | None) -> None:
        """상단 PLC · 연결 설정의 PLC 연결을 차량 상태로 맞춘다. None = 차량 상태가 안 온다."""
        state = self._plc_state_of(status)
        error = str((status or {}).get("error_msg", "") or "") if state == "FAILED" else ""
        text, kind = self.PLC_BADGE.get(state, ("모름", "StatusWarn"))
        if state == "CONNECTED" and self.screens["connection"].plc_sim:
            text, kind = "모의기", "StatusWarn"       # 실제 PLC 로 착각하지 않게(임시 연결 중)
        self.top_bar.badges["PLC"].set_state(text, kind)
        connection = self.screens["connection"]
        connection.set_plc_state(state, error)
        connection.set_plc_reconnect_enabled(
            state == "FAILED",
            "차량 상태가 들어오지 않습니다 — PLC 는 차량 노드를 거쳐서만 봅니다." if not state
            else "PLC 가 연결돼 있습니다.")
        before = getattr(self, "_plc_state", None)
        self._plc_state = state
        if state == before:
            return
        if not state:
            connection.set_plc_message("차량 상태가 들어오지 않습니다 — PLC 는 차량 노드를 거쳐서만 봅니다.")
        elif state == "FAILED":
            connection.set_plc_message("")
            self.main_screen.show_activity(
                f"PLC 연결 실패{' — ' + error if error else ''}. 연결 설정의 「PLC 다시 연결」로 다시 시도할 수 있습니다.")
        elif before == "FAILED":
            connection.set_plc_message("PLC 가 다시 연결됐습니다.")
            self.main_screen.show_activity("PLC 가 다시 연결됐습니다.")
        else:
            connection.set_plc_message("")

    def _request_plc_reconnect(self) -> None:
        """「PLC 다시 연결」 — 차량에 리셋(RobotControl reset=1)을 보낸다.

        AGV 노드는 끊긴 PLC 에 1 초마다 스스로 다시 붙어 보지만, 701 은 걸어 두고(latched) 리셋을 받아야
        푼다. PLC 가 아직 안 붙었으면 리셋을 "reset cause still active" 로 거절한다 — 붙은 뒤 다시 누른다.
        결과는 command_result(robot_control)로 온다(_on_plc_reconnect_result)."""
        connection = self.screens["connection"]
        if getattr(self, "_plc_state", None) != "FAILED":
            connection.set_plc_message("PLC 가 끊겨 있지 않습니다 — 다시 연결할 것이 없습니다.")
            return
        self._plc_reconnect_pending = True
        connection.set_plc_message("PLC 다시 연결 — 차량에 리셋을 보냅니다…")
        self.vehicle.control(reset=True)

    def _on_plc_reconnect_result(self, name: str, ok: bool, message: str) -> None:
        if name != "robot_control" or not getattr(self, "_plc_reconnect_pending", False):
            return
        self._plc_reconnect_pending = False
        if ok:
            text = ("PLC 다시 연결 — 차량이 리셋을 받았습니다. 다시 붙으면 위 상태가 「연결됨」으로 바뀝니다"
                    + (f" ({message})" if message else ""))
        elif "cause still active" in message:
            text = (f"PLC 다시 연결을 못 했습니다 — PLC 가 아직 붙지 않았습니다({message}). 차량 노드가 스스로 "
                    "다시 붙어 봅니다 — PLC 를 확인하고 잠시 뒤 다시 누르세요.")
        else:
            text = f"PLC 다시 연결을 못 했습니다 — {message}"
        self.screens["connection"].set_plc_message(text)
        self.main_screen.show_activity(text)

    def _manual_blocker(self, kind: str) -> str:
        """수동 화면에서 누른 동작을 거절할 까닭 — 괜찮으면 "" (2026-12-09).

        주행은 「주행 수동」(1)에서만, 로봇 팔이 받침대 위(파킹)이고 아웃트리거가 해제돼 있을 때만 된다.
        아웃트리거 · 수동 리프트는 「코봇 수동」(0)과 「자동」(2 — RCS 가 자동 명령으로 바꿔 보낸다)에서만 된다 —
        AGV 판 2026-12-14 는 주행 수동(1)에서 둘 다 거절한다. 코봇 수동의 아웃트리거 고정(Set)은 늘 되고, 해제(Reset)는
        리프트가 0 mm 에 서 있을 때만 된다(AGV: DM026~027 ≤ 0 · DM033 = 0). 수동 리프트는 아웃트리거 고정(DM025) 뒤에만.
        팔이 펴져 있거나 로봇 태스크가 도는 동안의 리프트 · 아웃트리거 해제 거절(안전 인터락)은 그대로다.
        """
        if kind != "pose" and getattr(self, "_manual_init_phase", "") == "running":
            return "리프트 초기화 중입니다 — 끝난 뒤 하세요"
        job = ("작업이 진행 중입니다" if self._job_running() else
               "작업 끝 정리(ERUT initialize) 중입니다" if self._wrapup_active() else "")
        mode = self.vehicle.plc_mode
        vehicle = self.amr.active == "vehicle"
        status = dict(self.vehicle.last_status or {}) if vehicle else {}
        cobot_only = ("아웃트리거 · 수동 리프트는 차량 「코봇 수동」 모드에서만 됩니다 — 차량 조작반에서 코봇 수동으로 바꾸세요")
        if kind == "drive":
            if mode in (0, 2):
                return (f"수동 주행은 차량 「주행 수동」 모드에서만 됩니다 — 지금 「{PLC_MODE_NAMES[mode]}」입니다. 차량 조작반에서 주행 수동으로 바꾸세요")
            why = (job or ("로봇 태스크가 실행 중입니다" if self._robot_task_running() else "")
                   or self._arm_block_reason("rest"))
            if why:
                return (f"주행은 로봇 팔이 받침대 위(파킹)일 때만 됩니다 — {why}. 「코봇 수동」이나 「자동」에서 「로봇 거치」로 파킹한 뒤 주행 수동으로 바꾸세요")
            if status.get("hold") == "SET":
                return ("아웃트리거가 고정돼 있어 주행하지 않습니다 — 「코봇 수동」에서 리프트를 0 mm 로 내리고 아웃트리거를 해제한 뒤 주행 수동으로 바꾸세요")
            return ""
        if kind == "lift":
            # 0 아래로 처진 리프트를 0 mm 로 올리는 것은 팔이 받침대 위여도 된다(2026-12-23 사용자) — 양수로는 안 된다.
            to_zero = (vehicle and float(status.get("lift_h", 0.0) or 0.0) < 0.0
                       and self.screens["manual"].lift_target.value() == 0)
            why = self._robot_motion_block_reason("drive" if to_zero else "lift") or job
            if not why and vehicle and mode == 1:
                why = cobot_only
            if not why and vehicle and mode == 0 and status.get("hold") != "SET":
                why = "리프트는 아웃트리거를 고정한 뒤에 움직입니다 — 먼저 「전체 내리기 (고정)」을 누르세요"
            return why
        if kind == "init":
            # 리프트 초기화 — PLC 가 리프트를 위아래로 5 cm 씩(거의 10 cm) 움직인다. 차례로 본다(2026-12-23 사용자):
            # 코봇 수동 모드 → 리프트 0 mm 이하 → 아웃트리거 고정 → 로봇 팔 홈(받침대 위도 안 된다). AGV 는 차량
            # STOP · HOLD · 리프트 정지에서만 받는다.
            why = job
            if not why and vehicle and mode in (1, 2):
                why = (f"리프트 초기화는 차량 「코봇 수동」 모드에서만 됩니다 — 지금 「{PLC_MODE_NAMES[mode]}」입니다. "
                       "차량 조작반에서 코봇 수동으로 바꾸세요")
            elif not why and vehicle:
                why = self._init_vehicle_blocker(status)
            arm = "" if why else self._robot_motion_block_reason("lift")
            if arm:
                why = (f"리프트 초기화는 로봇 팔이 홈일 때만 됩니다 — {arm}. 초기화 중 리프트가 위아래로 5 cm 쯤 움직입니다. "
                       "「로봇 홈」으로 보낸 뒤 다시 누르세요")
            return why
        if kind == "outrigger_release":
            why = self._robot_motion_block_reason("drive") or job
            if not why and vehicle and mode == 1:
                why = cobot_only
            if not why and vehicle and mode == 0:
                why = self._manual_release_lift_blocker(status)
            if not why and mode == 2 and self.lift.position >= self.RELEASE_LIFT_MM:
                # 자동 모드의 해제는 작업 끝(FINISH)이다 — RCS 순서처럼 리프트를 내린 뒤에만 보낸다.
                why = (f"리프트가 {self.lift.position:,.0f} mm 올라가 있습니다 — 0 mm 로 내린 뒤 아웃트리거를 "
                       "푸세요")
            return why
        if kind == "outrigger_set":
            if vehicle and mode == 1:
                return cobot_only
            return job if mode == 2 else ""
        if kind == "pose":
            return job
        return ""

    def _init_vehicle_blocker(self, status: dict) -> str:
        """리프트 초기화를 보내면 안 되는 차량 쪽 까닭 — 리프트 0 이하 · 아웃트리거 고정 · 차량 정지."""
        height_mm = float(status.get("lift_h", 0.0) or 0.0) * 1000.0
        if self.lift.moving or status.get("lift_state") == "RUNNING":
            return "리프트가 움직이는 중입니다 — 리프트가 멈춘 뒤 초기화하세요"
        if height_mm >= self.RELEASE_LIFT_MM:
            return (f"리프트 초기화는 리프트가 0 mm 이하일 때만 됩니다 — 지금 {height_mm:,.0f} mm 입니다. "
                    "리프트를 0 mm 로 내린 뒤 다시 누르세요")
        if status.get("hold") != "SET":
            return ("리프트 초기화는 아웃트리거를 고정한 뒤에 합니다 — 「전체 내리기 (고정)」을 먼저 누르세요"
                    "(리프트가 0 아래여도 내려갑니다)")
        if status.get("state") not in ("STOP", "HOLD"):
            return f"리프트 초기화는 차량이 서 있을 때만 됩니다 — 지금 {status.get('state') or '모름'}"
        return ""

    #: 리프트가 이만큼 [mm] 이상 올라가 있을 때만 아웃트리거 해제를 거절한다(2026-12-23 사용자).
    RELEASE_LIFT_MM = 1.0

    def _manual_release_lift_blocker(self, status: dict) -> str:
        """코봇 수동 아웃트리거 해제 — 리프트가 1 mm 이상 올라가 있으면 거절한다(2026-12-23 사용자). 0 아래(음수)면
        RCS 가 0 mm 로 맞춘 뒤 해제한다(_release_after_lift_zero). AGV 노드는 0 mm 이하면 해제를 받는다."""
        height_mm = float(status.get("lift_h", 0.0) or 0.0) * 1000.0
        if self.lift.moving or status.get("lift_state") == "RUNNING":
            return "리프트가 움직이는 중입니다 — 아웃트리거 해제는 리프트가 0 mm 에 멈춘 뒤에만 됩니다"
        if height_mm >= self.RELEASE_LIFT_MM:
            return (f"리프트가 {height_mm:,.0f} mm 에 있습니다 — 아웃트리거 해제는 리프트가 0 mm 에 내려와 있을 때만 됩니다. "
                    "리프트를 0 mm 로 내린 뒤 푸세요")
        return ""

    #: 리프트를 0 mm 로 맞추는 한도 [ms] / 보냈는데 이만큼 지나도 안 움직이면 움직일 일이 없는 것으로 본다 [ms]
    #: (AGV 노드는 3 mm 안 차이면 리프트를 돌리지 않는다).
    RELEASE_ZERO_LIMIT_MS = 60_000
    RELEASE_ZERO_GRACE_MS = 3_000
    LIFT_DEADBAND_MM = 3.0

    def _release_after_lift_zero(self) -> None:
        """코봇 수동 해제인데 리프트가 0 아래다 — 0 mm 로 맞춘 뒤 해제를 보낸다(2026-12-23 사용자).

        리프트가 출발하지 않으면(3 mm 안 등) 그대로 해제한다 — AGV 노드가 음수에서도 받는다. 팔은 홈이든 받침대 위든 된다. 정지 · 새 수동 명령 ·
        거절 · 모드 바뀜 · 차량 오류면 버린다. 해제 직전에 거절 까닭을 다시 본다.
        """
        self._cancel_release_wait()
        started = time.monotonic()
        seen = {"running": False}

        def finish(why: str = "") -> None:
            self._cancel_release_wait()
            if why:
                self._popup_refusal("아웃트리거 해제 멈춤", why)

        def result(name: str, ok: bool, _message: str) -> None:
            if name == "manual_command" and not ok:
                finish("차량이 리프트 0 mm 명령을 받지 않아 아웃트리거를 해제하지 않았습니다")

        def watch(status: dict) -> None:
            if (self.vehicle.plc_mode != 0 or status.get("hold") != "SET" or status.get("estop")
                    or int(status.get("error_code", 0) or 0)):
                finish("리프트를 0 mm 로 맞추는 중에 차량 상태가 바뀌어 아웃트리거를 해제하지 않았습니다")
                return
            waited_ms = (time.monotonic() - started) * 1000
            if status.get("lift_state") == "RUNNING":
                seen["running"] = True
                if waited_ms > self.RELEASE_ZERO_LIMIT_MS:
                    finish("리프트가 0 mm 에 닿지 않아 아웃트리거를 해제하지 않았습니다(시간 초과)")
                return
            height_mm = float(status.get("lift_h", 0.0) or 0.0) * 1000.0
            if height_mm < 0.0 and not seen["running"] and waited_ms < self.RELEASE_ZERO_GRACE_MS:
                return                             # 아직 출발 전이다
            finish()
            why = self._manual_blocker("outrigger_release")
            if why:
                self._popup_refusal("수동 제어 거절", why)
                return
            if seen["running"] and height_mm < -self.LIFT_DEADBAND_MM:
                self._popup_refusal("아웃트리거 해제 멈춤",
                                    f"리프트가 {height_mm:,.0f} mm 에서 멈춰 아웃트리거를 해제하지 않았습니다 — 다시 눌러 주세요")
                return
            self._send_manual_release()

        self._release_wait = ((self.vehicle.status_changed, watch), (self.vehicle.command_result, result))
        for signal, slot in self._release_wait:
            signal.connect(slot)
        self.main_screen.show_activity("[차량] 리프트를 0 mm 로 맞춘 뒤 아웃트리거를 올립니다(해제).")
        if not self.vehicle.manual_lift(0.0) and self._release_wait:
            finish("리프트 0 mm 명령을 보내지 못해 아웃트리거를 해제하지 않았습니다")

    def _cancel_release_wait(self) -> None:
        """리프트 0 뒤에 하려던 해제를 버린다."""
        waiting, self._release_wait = getattr(self, "_release_wait", ()), ()
        for signal, slot in waiting:
            signal.disconnect(slot)

    def _send_manual_release(self) -> None:
        self._show_outrigger_popup("RELEASE")
        self.vehicle.manual(cmd_outrg_set=1)

    def _manual_command(self, fields: dict) -> None:
        """수동 화면의 ManualCommand. 자동 모드(2)의 아웃트리거는 ManualCommand 가 거절되므로 자동 명령으로 바꾼다 —
        고정 = 거리 0 작업(HOLD), 해제 = 작업 끝(FINISH) (2026-12-09)."""
        self._cancel_release_wait()
        if (int(fields.get("cmd_outrg_set", 0) or 0) == 1 and self.vehicle.plc_mode == 0 and self.amr.active == "vehicle"
                and (self.vehicle.last_status or {}).get("hold") == "SET"
                and float((self.vehicle.last_status or {}).get("lift_h", 0.0) or 0.0) < 0.0):
            self._release_after_lift_zero()
            return
        if int(fields.get("cmd_outrg_set", 0) or 0) in (1, 2):
            self._show_outrigger_popup("SET" if int(fields["cmd_outrg_set"]) == 2 else "RELEASE")
        if int(fields.get("cmd_init", 0) or 0) == 1:
            self._watch_manual_init()
        if "cmd_outrg_set" in fields and self.vehicle.plc_mode == 2 and self.amr.active == "vehicle":
            if int(fields["cmd_outrg_set"]) == 2:
                self.main_screen.show_activity("[차량] 아웃트리거를 내립니다(고정).")
                self.outrigger.move_to(1, " 고정", label="수동 화면 고정")
            elif int(fields["cmd_outrg_set"]) == 1:
                self.main_screen.show_activity("[차량] 아웃트리거를 올립니다(해제).")
                self.outrigger.move_to(0, label="수동 화면 해제")
            return
        self.vehicle.manual(**fields)

    # ---- 수동 리프트 초기화 지켜보기 (2026-12-16) --------------------------------------------------------
    #: 보낸 뒤 이 안에 초기화 끝(AGV_BUSY 1 → 0)이 안 보이면 지켜보기를 그만둔다 [ms].
    MANUAL_INIT_WATCH_MS = 180_000

    def _watch_manual_init(self) -> None:
        """수동 화면 「리프트 초기화」를 보냈다 — AGV_BUSY(DM003)가 1 이 됐다 0 이 되면 끝이다(2026-12-23 사용자).
        그 값을 싣지 않는 옛 AGV 판이면 예전처럼 INITIALIZE 상태로 본다."""
        self.main_screen.show_activity("[차량] 리프트 초기화를 보냈습니다.")
        if not getattr(self, "_manual_init_hooked", False):
            self._manual_init_hooked = True
            self.vehicle.status_changed.connect(self._track_manual_init)
            self.vehicle.busy_changed.connect(self._track_manual_init)
            self.vehicle.command_result.connect(self._manual_init_result)
        self._manual_init_phase = "sent"
        self._manual_init_by_busy = False
        self._manual_init_id = getattr(self, "_manual_init_id", 0) + 1
        watch_id = self._manual_init_id
        _call_later(self, self.MANUAL_INIT_WATCH_MS, lambda: self._manual_init_timeout(watch_id))

    def _manual_init_result(self, name: str, ok: bool, _message: str) -> None:
        if name == "manual_command" and not ok and getattr(self, "_manual_init_phase", "") == "sent":
            self._manual_init_phase = ""        # 거절 — 까닭은 거절 안내가 보인다

    def _track_manual_init(self, *_args) -> None:
        phase = getattr(self, "_manual_init_phase", "")
        if not phase:
            return
        status, busy = self.vehicle.last_status, self.vehicle.busy
        if busy >= 0:
            self._manual_init_by_busy = True
        elif self._manual_init_by_busy:
            return                                 # 진단이 잠깐 끊겼다 — AGV_BUSY 가 다시 들어오면 본다
        in_init = busy == 1 if self._manual_init_by_busy else status.get("state") == "INITIALIZE"
        if phase == "sent" and in_init:
            self._manual_init_phase = "running"
            self.main_screen.show_activity("[차량] 리프트 초기화 중…")
        elif phase == "running" and not in_init:
            self._manual_init_phase = ""
            code = int(status.get("error_code", 0) or 0)
            if code:
                self.main_screen.show_activity(f"[차량] 리프트 초기화 중 차량 오류 {code} — 끝났는지 확인하세요.")
                return
            self.main_screen.show_activity(
                f"[차량] 리프트 초기화가 끝났습니다(차량 {status.get('state') or '?'}, 리프트 "
                f"{float(status.get('lift_h', 0.0) or 0.0) * 1000:,.0f} mm).")

    def _manual_init_timeout(self, watch_id: int) -> None:
        if watch_id != getattr(self, "_manual_init_id", 0) or not getattr(self, "_manual_init_phase", ""):
            return
        self._manual_init_phase = ""
        self.main_screen.show_activity("[차량] 리프트 초기화 끝을 확인하지 못했습니다 — 수동 제어 화면 「차량 상태」를 "
                                       "확인하세요.")

    # ---- 아웃트리거 동작 중 팝업 (수동 제어, 2026-12-15) ------------------------------------------------
    #: 이 안에 끝나지 않으면 팝업을 닫고 알린다 [ms] — 아웃트리거 고정 · 해제는 수십 초 걸린다.
    OUTRIGGER_POPUP_LIMIT_MS = 90_000

    def _show_outrigger_popup(self, goal: str) -> None:
        """아웃트리거를 움직이는 동안 팝업으로 알린다 — 차량 상태가 목표(SET · RELEASE)가 되면 저절로 닫힌다.
        「닫기」로 먼저 닫아도 아웃트리거는 계속 움직인다. 거절 · 차량 오류 · 비상정지 · 시간 초과면 닫는다."""
        word = "내리는(고정)" if goal == "SET" else "올리는(해제)"
        box = getattr(self, "_outrigger_box", None)
        if box is None:
            box = self._outrigger_box = QMessageBox(self)
            box.setIcon(QMessageBox.Icon.Information)
            box.setWindowTitle("아웃트리거 동작 중")
            box.setStandardButtons(QMessageBox.StandardButton.Close)
            box.button(QMessageBox.StandardButton.Close).setText("닫기")
            box.setModal(False)
            box.finished.connect(lambda _r: setattr(self, "_outrigger_goal", ""))
            self.vehicle.status_changed.connect(self._watch_outrigger_popup)
            self.vehicle.command_result.connect(self._outrigger_popup_command_result)
            self.outrigger.problem.connect(lambda _text: self._close_outrigger_popup())
        self._outrigger_goal = goal
        self._outrigger_popup_id = getattr(self, "_outrigger_popup_id", 0) + 1
        popup_id = self._outrigger_popup_id
        box.setText(f"아웃트리거를 {word} 중입니다. 시간이 조금 걸립니다.\n\n"
                    "끝나면 이 창은 저절로 닫힙니다. 「닫기」로 먼저 닫아도 아웃트리거는 계속 움직입니다.")
        box.show()
        box.raise_()
        _call_later(self, self.OUTRIGGER_POPUP_LIMIT_MS, lambda: self._outrigger_popup_timeout(popup_id))

    def _close_outrigger_popup(self) -> None:
        self._outrigger_goal = ""
        box = getattr(self, "_outrigger_box", None)
        if box is not None and box.isVisible():
            box.hide()

    def _watch_outrigger_popup(self, status: dict) -> None:
        goal = getattr(self, "_outrigger_goal", "")
        if not goal:
            return
        if status.get("estop") or int(status.get("error_code", 0) or 0) or status.get("state") == "ERROR":
            self._close_outrigger_popup()          # 차량이 섰다 — 까닭은 알림 · 알람이 따로 보인다
            return
        if status.get("hold") == goal:
            self._close_outrigger_popup()
            self.main_screen.show_activity(
                f"[차량] 아웃트리거 {'고정' if goal == 'SET' else '해제'} 완료.")

    def _outrigger_popup_command_result(self, name: str, ok: bool, _message: str) -> None:
        if name == "manual_command" and not ok and getattr(self, "_outrigger_goal", ""):
            self._close_outrigger_popup()          # 거절 — 까닭은 거절 안내가 보인다

    def _outrigger_popup_timeout(self, popup_id: int) -> None:
        if popup_id != getattr(self, "_outrigger_popup_id", 0) or not getattr(self, "_outrigger_goal", ""):
            return
        self._close_outrigger_popup()
        self.main_screen.show_activity("[차량] 아웃트리거 동작 끝을 확인하지 못했습니다 — 수동 제어 화면 「차량 상태」의 "
                                       "아웃트리거 값을 확인하세요.")

    def _manual_lift(self, height_m: float) -> None:
        """수동 제어 화면의 리프트 — ManualCommand(cmd_mv_lift 1, lift_height). 속도는 PLC 가 정한다."""
        self._cancel_release_wait()
        self._last_manual_lift_mm = height_m * 1000.0          # 거절되면 안내에 쓴다
        if self.vehicle.plc_mode == 2 and self.amr.active == "vehicle":
            # 자동 모드에서는 ManualCommand 가 거절된다 — 자동 리프트(lift_control)로 보낸다. HOLD 가 아니면
            # 리프트 어댑터가 먼저 차량을 고정한다(2026-12-09).
            self.lift.move_to(height_m * 1000.0, " mm", label="수동 화면")
            self.main_screen.show_activity(f"[차량] 리프트(자동 모드) → {height_m * 1000:,.0f} mm")
            return
        if self.vehicle.manual_lift(height_m):
            self.main_screen.show_activity(f"[차량] 리프트(수동) → {height_m * 1000:,.0f} mm")

    def _manual_vehicle_stop(self) -> None:
        """수동 제어 화면 「정지」. 자동 모드 HOLD 에서 STOP 을 보내면 차량이 HOLD 를 벗어나 아웃트리거만 내려간
        채 남고, 그 뒤 리프트(HOLD 필요) · 출발(아웃트리거 해제 필요)이 모두 거절된다(2026-12-09). 그때는 리프트를
        지금 높이로 다시 줘 그 자리에 세운다 — 차량은 HOLD 라 주행하지 않는다. 그 밖에는 예전처럼 STOP."""
        self._cancel_release_wait()
        status = self.vehicle.last_status
        if self.vehicle.plc_mode == 2 and status.get("state") == "HOLD" and status.get("hold") == "SET":
            if self.lift.moving:
                self.lift.cancel()
            else:
                height_m = float(status.get("lift_h", 0.0) or 0.0)
                if height_m < 0.0:
                    # 0 아래로는 명령할 수 없다 — 서 있는 리프트를 0 mm 로 움직이지 않게 보내지 않는다(2026-12-23).
                    self.main_screen.show_activity("[차량] 정지 — 리프트는 서 있습니다.")
                    return
                self.vehicle.lift(self.vehicle.new_job_id("LST"), height_m,
                                  self._vehicle_lift.speed_mps)
            self.main_screen.show_activity("[차량] 정지 — 리프트를 그 자리에 세웠습니다.")
            return
        self.vehicle.control("STOP")

    def _reset_vehicle_odometry(self, x: float, y: float, yaw: float) -> None:
        """수동 제어 화면 「위치 다시 맞추기」 — ResetOdometry(x m, y m, yaw rad)."""
        self._odometry_pose = (x, y, yaw)
        self.vehicle.reset_odometry(x, y, yaw)

    #: AGV 노드가 PLC 모드 · 상태로 거절하는 문구 — 거절 안내 뒤에 지금 PLC 값을 붙인다(2026-12-10).
    _PLC_STATE_REJECTS = ("requires idle automatic mode", "stop or pause before RUNNING",
                          "requires stationary automatic mode", "requires idle automatic STOP")

    def _vehicle_plc_now(self) -> str:
        """「지금 PLC 모드 2(자동) · 상태 4(일시정지 PAUSE) · 차량 노드 PAUSED · 리프트 STOP」."""
        vehicle = self.vehicle
        mode, state = vehicle.plc_mode, getattr(vehicle, "plc_state", -1)
        mode_text = f"{mode}({PLC_MODE_NAMES[mode]})" if mode in PLC_MODE_NAMES else "모름"
        state_text = f"{state}({PLC_STATE_NAMES[state]})" if state in PLC_STATE_NAMES else (
            "모름" if state < 0 else str(state))
        status = dict(getattr(vehicle, "last_status", None) or {})
        parts = [f"지금 PLC 모드 {mode_text}", f"상태 {state_text}"]
        if status.get("state"):
            parts.append(f"차량 {status['state']}")
        if status.get("lift_state"):
            parts.append(f"리프트 {status['lift_state']}")
        return " · ".join(parts)

    #: 같은 거절을 다시 알리지 않는 시간 [s] — 수동 조그는 누르는 동안 0.2 s 마다 다시 보낸다.
    VEHICLE_REJECT_REPEAT_S = 3.0
    #: 수동 제어 화면에도 거절 까닭을 보이는 명령.
    _MANUAL_SCREEN_COMMANDS = ("manual_command", "reset_odometry", "robot_control", "lift_control")

    def _show_vehicle_command_result(self, name: str, ok: bool, message: str) -> None:
        if name == PARMS_RESULT:
            return                      # 형상값 결과는 _put_vehicle_parms 가 한 번만 알린다
        if not ok:
            lift_max = self.screens["vehicle"].lift_max_mm()
            reason = explain_reject(message, lift_max)
            if any(key in message for key in self._PLC_STATE_REJECTS):
                reason += f" — {self._vehicle_plc_now()}"
            asked = getattr(self, "_last_manual_lift_mm", None)
            if "lift height out of range" in message and name == "manual_command" and asked is not None:
                reason += f" — 요청 {asked:,.0f} mm"
                if 0 <= asked <= lift_max:
                    # 한계 안인데 거절 — AGV 노드가 옛 상한(노드 기본 1,500 mm)으로 떠 있다.
                    reason += (f". 한계 안인데 거절됐습니다 — AGV 노드가 옛 상한으로 떠 있습니다. RCS 를 다시 켜거나 "
                               f"차량 설정 「리프트 한계 높이」를 저장하면 {lift_max:,.0f} mm 로 다시 띄웁니다"
                               "(외부 PC 노드면 그 실행 명령에 max_lift_height 를 붙이세요)")
            if name in self._MANUAL_SCREEN_COMMANDS:
                self.screens["manual"].show_result(f"차량이 거절했습니다 — {reason}")
            key = (name, message)
            now = time.monotonic()
            last = getattr(self, "_vehicle_reject_last", (None, 0.0))
            if last[0] == key and now - last[1] < self.VEHICLE_REJECT_REPEAT_S:
                return
            self._vehicle_reject_last = (key, now)
            note = f" ({message})" if reason != message else ""
            self.main_screen.show_activity(f"차량 {name} 거절: {reason}{note}")
            return
        if name in self._MANUAL_SCREEN_COMMANDS:
            self.screens["manual"].show_result("")
        if name == "reset_odometry":
            x, y, yaw = getattr(self, "_odometry_pose", (0.0, 0.0, 0.0))
            self.main_screen.show_activity(
                f"[차량] 위치를 x {x:.3f} m · y {y:.3f} m · yaw {math.degrees(yaw):.1f}° 로 맞췄습니다.")

    def _sync_manual_interlock(self, *_args) -> None:
        """로봇이 동작 중이거나 홈을 벗어나 있으면 수동 주행·리프트를 잠근다.

        태스크가 멈춰 있어도 팔이 벽 앞에 뻗어 있으면(홈 플래그 0) 차량을
        움직이면 안 된다. 잠겨 있으면 먼저 로봇을 홈으로 보낸다.
        """
        job = "작업이 진행 중입니다" if self._job_running() else ""
        # 팔이 받침대 위면 주행 · 아웃트리거 해제는 되고 리프트만 거절한다(2026-11-26). 버튼은 잠그지 않는다 —
        # 안내 줄과, 조그 중에 걸리면 조그를 놓는 데만 쓴다(2026-12-09).
        drive = self._robot_motion_block_reason("drive") or job
        lift = self._robot_motion_block_reason("lift") or job
        self.screens["manual"].set_interlock(bool(drive), drive, lift_reason=lift)
        self._sync_auto_lock()

    def _sync_auto_lock(self, *_args) -> None:
        """차량 PLC 가 자동 모드면 수동 제어 버튼을 잠근다(2026-12-23 사용자) — 메인 화면 로봇 홈 · 파킹, 수동 제어,
        Cobot 수동 제어. 정지는 어느 화면에서나 된다. 더미 차량이거나 모드를 모르면 잠그지 않는다."""
        on = self.amr.active == "vehicle" and self.vehicle.plc_mode == 2
        for screen in (self.main_screen, self.screens["manual"], self.cobot_manual_screen):
            screen.set_auto_lock(on)

    def _on_vehicle_problem(self, message: str) -> None:
        """차량이 도착을 못 냈다 — 장애로 올린다(작업을 멈추고 로봇도 세운다).

        차량 · 리프트 · 아웃트리거가 움직이지 못한 것은 표준 E2001 DRIVE_ERROR 다
        (구동 · 이동 대역 — if-0.9 탭5 119행). 예전 3S 코드는 E9301 이었다.
        """
        self.erut_session.raise_error({
            "code": "E2001", "name": "DRIVE_ERROR", "level": "stop",
            "recovery": "reset_required", "detail": f"차량 동작 실패 — {message}",
        })
        self._add_alarm("E2001", f"차량: {message}")
        # 「정렬 시작」 주행이 실패했다 — 계측을 접는다. ERUT 캘리브레이션은 장애(stop)로 세션이 접는다.
        self._end_local_calibration(f"차량 동작 실패 — {message}")
        if not self.erut_session._calibrate_req_id:
            self.main_screen.set_pause_override(None)

    def _on_drive_position_lost(self, message: str) -> None:
        """주행이 도착하지 못하고 접혔다 — 차량이 이미 출발했으면 원점(캘리브레이션)을 무효로 돌린다(2026-12-11).

        다음 start 의 주행 거리는 「구역 가운데(영점에서) − RCS 가 든 지금 위치」다. AGV 는 이동을 마칠 때마다 간
        거리를 0 으로 되돌리므로(AGV 기준) 영점 기준 위치는 RCS 만 든다 — 오류 · 시간 초과로 중간에 선 차량은
        어디 섰는지 RCS 가 모르고, 작업자가 차량을 QR 로 옮기기도 한다. 원점이 그대로 유효하면 calibrate 가
        빠지거나 거절된 채 온 start 를 받아 옛 위치에서 거리를 계산한다(현장: 2번째 줄 위치에서 한 칸만 갔다).
        무효(E1003 · calibrated=false)면 그 start 는 E6104 로 거절되고 브릿지가 calibrate 를 다시 보낸다 —
        calibrate 가 끝나면 위치가 0(QR)이다. 출발 전 거절(설정 · 모드)은 차량이 서 있었으므로 그대로 둔다.
        """
        if not self._vehicle_amr.may_have_moved:
            return
        self._local_origin_known = False
        self.erut_session.invalidate_calibration(f"차량이 주행 중에 서서 위치를 잃었습니다 — {message}")

    def _record_job(self, source: str, job_id: str, plan) -> None:
        self.data_recorder.begin_job(source, job_id, plan, nosensor=self._nosensor)
        self._warn_vehicle_mode()

    def _warn_vehicle_mode(self) -> None:
        """작업을 시작할 때 차량이 실제로 붙어 있는지 알려 준다.

        더미인 채로 작업을 돌리면 화면 순서는 다 흐르는데 차량은 가만히
        있는다 — 무엇이 잘못됐는지 알기 어려우므로 시작할 때 못박아 둔다.
        """
        if self.amr.active != "vehicle":
            self.main_screen.show_activity(
                "차량 제어가 '더미'입니다 — 차량·리프트·아웃트리거는 실제로 움직이지 않습니다"
                " (연결 설정 > 차량 제어).")
            return
        if not self.vehicle.available:
            self._add_alarm("E9308",
                "차량 인터페이스를 쓸 수 없습니다 — ROS 워크스페이스를 소싱하고 RCS 를 다시 띄우세요"
                " (source install/setup.bash).")
        elif not self.vehicle.online:
            self._add_alarm("E9307", self._vehicle_offline_text() + " 이대로 두면 첫 동작에서 멈춥니다.")

    def _record_cell_status(self, label: str, status: str) -> None:
        if status == CellStatus.EXECUTING.value:
            self.data_recorder.cell_started(label)
        elif status == CellStatus.COMPLETED.value:
            self.data_recorder.cell_finished(label, "완료")

    def _record_sequencer_state(self, name: str) -> None:
        if name == SequencerState.STOPPED.name:
            self.data_recorder.job_stopped("중단")

    def _erut_error_text(self, code: str, name: str) -> str:
        """알림 상자에 남길 장애 글 — 자세한 설명(detail)이 있으면 그것, 없으면 이름."""
        entry = getattr(self.erut_session, "_errors", {}).get(code) or {}
        return operator_text(code, name, entry.get("detail"))

    def _record_erut_error(self, code: str, message: str, level: str) -> None:
        self.data_recorder.log_event("장애", message, code=code, level=level)

    # ------------------------------------------------------------ 기록 화면
    def _setup_record_screens(self) -> None:
        errors, logs, modes = self.screens["errors"], self.screens["logs"], self.screens["modes"]
        errors.bind(self.data_recorder, self.erut_session.error_codes)
        errors.clear_requested.connect(self._clear_errors)
        self.data_recorder.event_logged.connect(errors.on_event_logged)
        self.erut_session.error_published.connect(errors.refresh_active)
        self.erut_session.error_cleared.connect(errors.refresh_active)
        logs.bind(self.data_recorder)
        logs.system_settings_requested.connect(lambda: self.navigate("system"))
        modes.load_requested.connect(self._load_mode_slot)
        modes.save_requested.connect(self._save_mode_slot)
        modes.clear_requested.connect(self._clear_mode_slot)

    def _clear_errors(self, codes: list) -> None:
        """오류 로그 화면의 해제. 빈 목록이면 전체 해제(= 메인 화면 알람 리셋)."""
        if not codes:
            self._reset_alarms()
        else:
            for code in codes:
                if self.erut_session.clear_error(str(code)):
                    self.data_recorder.log_event("해제", "운영자가 오류 로그에서 해제", code=str(code))
            self.main_screen.show_activity(f"오류 해제: {', '.join(map(str, codes))}")
        self.screens["errors"].refresh_active()

    # ---- 운전 모드 슬롯 --------------------------------------------------------
    #: 슬롯에 넣는 폼 화면 — 불러올 때 이 순서로 적용한다(2026-11-24: 연결 · 시스템 · 차량 설정도 넣는다.
    #: 예전에는 장비 고유값이라 뺐다). 연결이 먼저라야 차량 · 로봇 값이 맞는 장비로 간다.
    #: 스캔 작업 설정(스캔 시작 높이 · 로봇 베이스 · 홀더 치수, 2026-12-08)도 넣는다 — 모재마다 시작 높이가 다르다.
    MODE_FORM_SCOPES = ("system", "connection", "vehicle", "cobot", "scan_setup")
    #: 폼에 있어도 슬롯에서 빼는 항목 — 태스크 판은 robot_task 에 따로 있다. 스캔 시작 높이는 ERUT 거치 높이만
    #: 들어온다(2026-12-14) — 넣지도 되돌리지도 않는다(예전 슬롯에 있어도 불러올 때 뺀다).
    MODE_SKIP_FIELDS = ("태스크 판", ScanSetupScreen.START_FIELD)

    def _mode_snapshot(self) -> dict:
        """지금 작업 조건을 한데 묶는다(작업 영역·검사 대상·Cobot·태스크)."""
        width, height, scan_h, overlap = self.main_screen.rect_view.work_area()
        area = {"width_mm": width, "height_mm": height, "scan_h_mm": scan_h,
                "overlap_mm": overlap, **self._work_area_extra}
        target = self.settings_service.known("inspection_target")
        diameter_m, height_m = self.main_screen.orbit_view.target_dimensions()
        shape, width_m = self.main_screen.orbit_view.target_shape()
        target.update({"diameter_m": diameter_m, "height_m": height_m,
                       "shape": shape, "width_m": width_m,
                       "thickness_m": self.main_screen.orbit_view.target_thickness()})
        snap = {"work_area": area, "inspection_target": target,
                "robot_task": {"nosensor": self._nosensor, "task_version": self._task_version}}
        for scope in self.MODE_FORM_SCOPES:
            values = self._settings_screens[scope].values()
            for key in self.MODE_SKIP_FIELDS:      # 태스크 판은 robot_task 에 있다 · 시작 높이는 ERUT 가 정한다
                values.pop(key, None)
            snap[scope] = values
        # 로봇 기준 위치는 더 넣지 않는다(2026-12-08) — 펜던트 값을 쓰고, 높이는 스캔 시작 높이로 정한다.
        return snap

    def _save_mode_slot(self, slot: int, name: str) -> None:
        snap = self._mode_snapshot()
        snap["name"] = name
        snap["saved_at"] = datetime.now().strftime("%Y-%m-%d %H:%M")
        self._mode_slots[str(slot)] = snap
        self._mode_slots_touched = True
        self.settings_service.save("mode_slots", self._mode_slots)
        modes = self.screens["modes"]
        modes.set_slots(self._mode_slots)
        self._set_current_mode(slot, name)
        modes.show_status(f"슬롯 {slot}에 '{name}'을(를) 저장했습니다(스캔 시작 높이는 ERUT 가 정해 넣지 않습니다).",
                          "StatusGood")
        self.data_recorder.log_event("정보", f"운전 모드 저장: 슬롯 {slot} '{name}'")

    def _clear_mode_slot(self, slot: int) -> None:
        if self._current_mode and self._current_mode.get("slot") == slot:
            self._set_current_mode(None, "")
        self._mode_slots[str(slot)] = {}
        self._mode_slots_touched = True
        self.settings_service.save("mode_slots", self._mode_slots)
        modes = self.screens["modes"]
        modes.set_slots(self._mode_slots)
        modes.show_status(f"슬롯 {slot}을(를) 비웠습니다.")

    def _load_mode_slot(self, slot: int, startup: bool = False) -> None:
        """슬롯의 작업 조건을 적용하고 저장한다. 작업 중에는 받지 않는다."""
        modes = self.screens["modes"]
        if self._job_running():
            modes.show_status("작업 중에는 운전 모드를 불러올 수 없습니다 — 끝나거나 정지한 뒤 불러오세요.",
                              "StatusDanger")
            return
        snap = dict(self._mode_slots.get(str(slot)) or {})
        if not snap:
            modes.show_status(f"슬롯 {slot}은(는) 비어 있습니다.", "StatusWarn")
            return
        name = snap.get("name", f"슬롯 {slot}")
        domain_before = self.screens["connection"].ros_domain_setting()
        # 0) 시스템 · 연결 · 차량 · Cobot 폼 — 저장 버튼을 누른 것과 같다(MODE_FORM_SCOPES 순서). 연결이 바뀌면
        #    ERUT · 로봇 · AGV 노드가 저장할 때처럼 다시 붙고, Cobot 속도는 로봇으로 간다.
        for scope in self.MODE_FORM_SCOPES:
            values = dict(snap.get(scope) or {})
            for key in self.MODE_SKIP_FIELDS:      # 예전 슬롯의 스캔 시작 높이도 되돌리지 않는다
                values.pop(key, None)
            if values:
                screen = self._settings_screens[scope]
                screen.apply_values(values)
                screen.save_requested.emit(scope, screen.values())
        # 1) 작업 영역·검사 대상 — 저장하고, 화면·로봇에 적용(로봇 전송은 기존 규칙대로)
        for scope in ("work_area", "inspection_target"):
            values = snap.get(scope)
            if values:
                self.settings_service.save(scope, dict(values))
                self._apply_stored_settings(scope, dict(values))
        # 2) 태스크 버전·판 — 화면만 먼저 맞춘다(불러오기는 맨 끝에 한 번)
        task = snap.get("robot_task") or {}
        cobot = self.screens["cobot"]
        if task:
            self._nosensor = bool(task.get("nosensor", False))
            cobot.set_nosensor(self._nosensor)
            self._take_task_version(str(task.get("task_version", DEFAULT_TASK_VERSION)))
        # 3) 태스크 — 저장하고 경로를 넘기고, 한가하면 그 스캔 태스크를 불러온다
        if task:
            self._apply_task_choice(self._task_version, "운전 모드 태스크")
        # 4) 예전 슬롯의 로봇 기준 위치(reference_poses)는 쓰지 않는다(2026-12-08) — 펜던트 값 + 스캔 시작 높이.
        note = ""
        if snap.get("reference_poses"):
            note += " · 예전 슬롯의 로봇 기준 위치는 쓰지 않습니다(펜던트 값 + 스캔 시작 높이)"
        if "scan_setup" not in snap:
            note += " · 스캔 작업 설정(로봇 베이스 · EOAT 치수)이 없는 예전 슬롯이라 지금 값을 그대로 둡니다"
        if self.screens["connection"].ros_domain_setting() != domain_before:
            note += " · ROS 도메인 ID 가 바뀌어 새 도메인으로 다시 붙습니다"
        modes.show_status(f"슬롯 {slot} '{name}'을(를) 불러왔습니다{note}.",
                          "StatusWarn" if "scan_setup" not in snap else "StatusGood")
        self._set_current_mode(slot, name)
        self.main_screen.show_activity(
            f"{'지난번 ' if startup else ''}운전 모드 '{name}'을(를) {'다시 ' if startup else ''}불러왔습니다{note}.")

    # ---- 지금 운전 모드 (2026-11-25) -------------------------------------------------
    def _set_current_mode(self, slot: int | None, name: str) -> None:
        """지금 운전 모드를 메인 화면에 보이고, 다음에 켤 때 다시 불러오도록 남긴다."""
        self._current_mode = {"slot": int(slot), "name": str(name)} if slot else None
        self.main_screen.set_current_mode(f"슬롯 {slot} · {name}" if slot else "")
        self.settings_service.save("mode_current", dict(self._current_mode or {"slot": 0, "name": ""}))

    def _on_initial_scope(self, scope: str) -> None:
        """켤 때 불러오는 설정이 다 오면 지난번 운전 모드를 다시 적용한다(한 번)."""
        pending = getattr(self, "_initial_scopes", None)
        if not pending or scope not in pending:
            return
        pending.discard(scope)
        if not pending:
            self._restore_last_mode()

    def _restore_last_mode(self) -> None:
        last = self._last_mode
        if not last:
            return
        slot, name = last["slot"], last.get("name", "")
        if not self._restore_mode_on_start:
            self.main_screen.set_current_mode(f"슬롯 {slot} · {name}")
            return
        if not self._mode_slots.get(str(slot)):
            self.main_screen.set_current_mode("")
            self.main_screen.show_activity(f"지난번 운전 모드(슬롯 {slot} · {name})가 비어 있어 불러오지 않았습니다.")
            return
        self._load_mode_slot(slot, startup=True)
        if not self._current_mode:
            self.main_screen.set_current_mode(
                f"슬롯 {slot} · {name} (불러오지 못함 — 설정 / 로그 › 운전 모드 저장에서 다시 불러오세요)")

    def _show_recorder_problem(self, message: str) -> None:
        self.main_screen.show_activity(f"운영 기록 문제: {message}")
        self._add_alarm("E9506", message)

    def closeEvent(self, event) -> None:  # noqa: N802
        """창 종료 전에 ERUT 접속과 ROS 구독을 정리한다."""
        # ERUT 도 닫는다 — offline 을 직접 남기고 paho 스레드를 거둔다. 안 하면
        # 창이 사라진 뒤에도 스레드가 신호를 쏴 프로세스가 죽는다.
        self.erut.stop()
        guard = getattr(self, "_access_guard", None)
        if guard is not None:
            guard.remove()
        self.ros_status.stop()
        self.data_recorder.close()
        self.screens["tpac_bridge"].shutdown()
        # 우리가 띄운 노드만 거둔다(따로 띄운 노드는 남의 것이다).
        self.robot_node.stop()
        self.agv_node.stop()
        self._agv_handover_timer.stop()
        self.agv_node.answer_handover("")         # RCS 가 닫힌다 — 「AGV 테스트 PLC」가 낡은 답을 읽지 않게
        # 걸어 둔 지연 동작(play·홈·대기 해제 등)도 거둔다 — 창이 닫힌 뒤
        # 로봇에 명령이 나가면 안 되고, 사라진 객체를 부르다 프로세스가 죽는다.
        for timer in self.findChildren(QTimer):
            timer.stop()
        super().closeEvent(event)


def create_application(argv: list[str] | None = None) -> QApplication:
    """QApplication을 생성하거나 재사용하고 공통 글꼴과 QSS를 적용한다."""
    app = QApplication.instance() or QApplication(argv or sys.argv)
    app.setApplicationName("SMR Operator UI")
    app.setStyle("Fusion")
    font_path = files("smr_operator_ui.resources").joinpath("malgun.ttf")
    if font_path.is_file():
        QFontDatabase.addApplicationFont(str(font_path))
    # 1024x768 기준 크기로 줄여 건다(UI_BASE_SCALE).
    app.setStyleSheet(_scale_stylesheet(load_stylesheet(), UI_BASE_SCALE))
    install_wheel_guard(app)
    return app


def main() -> int:
    """Qt 이벤트 루프를 실행하고 프로세스 종료 코드를 반환한다."""
    if "--offscreen" in sys.argv:
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    app = create_application()
    window = OperatorWindow()
    window.show_fitted()
    return app.exec()
