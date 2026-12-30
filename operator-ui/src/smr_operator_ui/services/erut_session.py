"""ERUT 표준 인터페이스(if-0.11)의 검사로봇 쪽을 구현하는 프로토콜 계층.

규격은 `mqtt_test/MQTT_인터페이스/ERUT_검사로봇_MQTT_표준인터페이스_if-0.11.xlsx` 다.
3S 가 구현할 것은 탭1~5·8~10 이고, 탭6·7 은 ERUT 내부(클라이언트↔브릿지) 규격이라
무관하다. 상대는 ERUT 의 Robot Service(로봇 브릿지)다.

답(res · evt/ready · evt/complete)의 결과는 맨 바깥 status_code(HTTP 원래 뜻) 하나,
문제는 content.error{code, name, detail} 다(if-0.9 — 번호는 erut_errors.py).

    query     → res 200 (activity·resumable·calibrated·errors[]·last_job …)
    calibrate → res 202 → evt/complete (origin, calibration_error_mm, total_length_mm)
                **차량(AGV) 캘리브레이션**: 원통 · 곡판 모두 영점(x 0) 아래 바닥에 세운 QR 스탠드에 정렬만 한다.
                모재 한 바퀴는 작업자가 수동으로 미리 돈다(2026-11-26 Q-56 · 11-30 Q-55)
    prepare   → res 202 → evt/ready  (작업 값만 확인해 둔다 — 아무것도 움직이지 않는다)
    start     → res 202 → 차량 이동 → 아웃트리거 고정 → 리프트 → 로봇 3점 측정 →
                시작점에 붙음 → evt/contact attached → 적심 → ㄹ자 스캔 →
                evt/progress … → evt/complete
    pause · abort · reset → res 2xx (「받았다」 — 섰는지는 evt/status 의 activity 로)
    resume    → res 202 (완료는 처음 요청의 req_id 로)
    mark      → res 202 → [evt/mark_ready → req/mark_next] × 점 → evt/complete
    home      → res 202 → evt/complete (action=home)        ※ 3S 확장 (명령은 표준에 없다)
    initialize → res 202 → 처음 자리로 거두기(아웃트리거 확인 → 로봇 홈 → 리프트 0 → 파킹 → 아웃트리거 올림 → 원점 비움)
                → evt/complete (action=initialize)          (if-0.17 — 이미 거둬 있으면 200)
    그 밖     → res 501 + error E6501 NOT_IMPLEMENTED

상시 발행: evt/status(5초 + 바뀌면 바로) · evt/contact(2초 + 바뀌면 바로) ·
evt/home(접속 시 + 바뀔 때만) · evt/info(접속 시) · evt/progress(작업 중 2초) ·
evt/motion(구역 검사 중 방향이 바뀔 때 움직이기 전에 — if-0.11, 로봇 스캔 구간 277).

if-0.13: 모재 모양 · 크기는 geometry{shape, diameter, height, width} 묶음으로 온다(맨 바깥
diameter · height 는 없다). 모양은 cylinder(원통) · curved_plate(곡판) 둘 다 받는다 —
evt/info shapes 로 알린다. 요청 자체 검사(400 → 501)를 원점 판정(409 E6104)보다 먼저 한다(R-17).

if-0.11: 속도는 scan.speed_pct(%) · scan.speed_mm_s(mm/s) 두 칸으로 오고 로봇은
speed_pct 를 쓴다(없으면 mm/s 를 100 mm/s = 100 % 로). holder.channel_count 는 형식만
검사하고 이동에는 쓰지 않는다 — RCS 의 장착 EOAT 와 다르면 작업자에게 알린다.

**아직 시험용·미구현**: 배터리·충전(차량 개발자에게 받기로 했다 — 그때까지는
칸을 싣지 않는다. 규격이 0 으로 채우지 말라고 한다), 캘리브레이션의 총 둘레
(`total_length_mm` — 차량을 한 바퀴 돌려 잰 거리라 역시 차량 쪽 값이다).
"""

from __future__ import annotations

import json
import math
import time
from dataclasses import replace
from typing import Any, Callable

from PyQt6.QtCore import QObject, QTimer, pyqtSignal

from smr_operator_ui.services import erut_errors as E
from smr_operator_ui.services.erut_client import ErutClient
from smr_operator_ui.services.erut_errors import make_error
from smr_operator_ui.services.job_sequencer import (
    SCAN_ROW_LIMIT, GridPlan, SequencerState, cell_label, scan_row_heights,
)
from smr_operator_ui.services.scan_lines import SCAN_LINES_MAX, read_scan_lines
from smr_operator_ui.services.zone_plan import ZonePlan, read_zones, zone_id_of

# ---- 자기소개 (탭8 evt/info) ------------------------------------------------
INTERFACE_VERSION = "0.21"
VENDOR = "3S"
MODEL = "SMR-UT-CS612"
DEVICE_TYPE = "articulated_arm"
#: 지원하는 기능. battery · charging 은 차량이 배터리를 알려 줄 때만 더한다(_info_content).
#: 마킹은 마커가 ERUT 것이라 marking 이 아니라 mark_positioning 이다(탭2 초안).
#: home(if-0.5): 이동 안전 자세를 evt/home 으로 알린다 — 3S 가 요청한 기능.
#: motion_direction(if-0.11): 구역 검사 중 움직이기 전에 방향을 evt/motion 으로 알린다.
CAPABILITIES = (
    "core_control", "core_events", "calibration", "prepare",
    "probe_contact", "mark_positioning", "position_feedback", "home",
    "motion_direction",
    "initialize",          # if-0.17 — 처음 자리로 거두기(작업 끝 정리)
    "plan_info",           # if-0.21 — 구역 배치를 받아 화면에 그린다(Q-92)
)

#: 받는 모재 모양(evt/info shapes · geometry.shape, if-0.13). 없는 모양은 501 E6501 이다.
#: 곡판은 원기둥에서 세로로 잘라낸 한 조각 — 로봇은 원통과 같은 곡률로 훑는다. x 는 0(판 왼쪽 끝) ~ width
#: 이고 감기지 않는다. QR 은 원통처럼 영점(x 0)에 세우고, 스캔 때 차량이 구역 가로 가운데로 옮겨 간다
#: — 넓은 곡판도 여러 구역으로 나눠 찍는다(2026-11-30 Q-55 답. 예전에는 QR 이 판 가운데라 차량이 안 움직였다).
SHAPE_CYLINDER = "cylinder"
SHAPE_PLATE = "curved_plate"
SHAPES = (SHAPE_CYLINDER, SHAPE_PLATE)
#: 원통 상단면(if-0.20) — 로봇 태스크가 상단면을 할 수 있을 때만 받는다(`top_face_blocker`, 2026-12-30). x 는 벽 두께
#: 한가운데 원의 둘레 π × (diameter − thickness), y 는 바깥 가장자리 0 → 안쪽 thickness 다.
SHAPE_CYLINDER_TOP = "cylinder_top"
#: 평판(if-0.21 제안) — 세움 · 눕힘 모두 받지 않는다(501 E6501, 2026-12-29 사용자). 세운 평판은 차량 정렬용 QR 을
#: 어디에 세울지 기준이 정해지지 않았고, 눕힌 평판은 추가 과업이다.
SHAPE_FLAT = "flat_plate"
#: 화면 · 작업 알림에 쓰는 모양 이름.
SHAPE_NAMES = {SHAPE_CYLINDER: "원통", SHAPE_PLATE: "곡판", SHAPE_CYLINDER_TOP: "원통 상단면"}

#: 합의한 검사면. 모르는 surface 는 400 으로 거절한다(탭4 E-1 11번) — 짐작으로
#: 다른 면을 검사하면 보고서에는 요청한 면으로 적힌다.
SURFACES = ("outer",)
#: 원통 상단면은 검사면이 모양과 짝이다(if-0.20) — cylinder_top 은 top, 다른 모양에는 top 을 싣지 않는다.
TOP_SURFACES = ("top",)
#: 속도 비율 100 % 일 때 로봇 **툴 플랜지**가 스캔 호를 도는 속도 [mm/s]. 로봇 태스크의 스캔 속도
#: 변수(v_scan_set)가 100 mm/s 이고 태스크가 그 위로는 자른다(dus6_init). 307(비율 %)은 이 값에 곱한다.
SCAN_SPEED_MAX = 100
#: 로봇 태스크 v7 스캔 줄의 상한(2026-12-15) — 탐촉자(프로브) 중심 150 mm/s, 툴 플랜지 240 mm/s(안전 설정 TCP
#: 250 mm/s 아래). 363(탐촉자 중심 속도, 0.1 mm/s)을 받는 태스크가 이 값에서 자른다.
PROBE_SPEED_LIMIT = 150.0
FLANGE_SPEED_LIMIT = 240.0
#: 툴 플랜지 → 홀더 중심 거리의 기본값 [mm] — 펜던트 eoat5_offset · eoat8_offset 의 z(245). 로봇이
#: 349 로 알려 주면 그 값을 쓴다(app `_holder_reach_mm`).
DEFAULT_HOLDER_REACH_MM = 245.0


def holder_scan_speed_max(radius_mm: float, reach_mm: float,
                          flange_max: float = SCAN_SPEED_MAX) -> float:
    """홀더 중심이 검사면을 지나는 최고 스캔 속도 [mm/s] (evt/info timings.scan_speed_max_mm_s, if-0.15).

    if-0.15 부터 스캔 속도는 탐촉자(홀더) 중심이 검사면을 지나는 속도(호 길이 기준)다. 로봇은 툴
    플랜지를 `flange_max` × 비율로 돌리는데, 바깥면을 훑으면 플랜지는 곡률 중심에서
    반지름 + 홀더 거리에 있어 홀더 중심은 R / (R + 거리) 배로 느리다(2026-12-08 — 11/11 현장에서 30 %
    요청에 약 20 mm/s, Q-58). 그래서 100 % 를 이 값으로 알리면 비율 그대로 홀더 중심 속도가 된다.
    반지름 0(평면) · 거리 0(노그리퍼)이면 플랜지 속도 그대로. 0.1 mm/s 아래는 버린다(알린 값보다
    빨리 가지 않게). 실제 홀더 거리는 눌림에 따라 달라 이 값은 공칭값이다.
    """
    radius = float(radius_mm)
    reach = float(reach_mm)
    if radius <= 0 or reach <= 0:
        return float(flange_max)
    return math.floor(float(flange_max) * radius / (radius + reach) * 10.0) / 10.0

#: 로봇 속도 비율의 하한 [%] — RCS 속도 바 · 29999 `speed -v` 와 같다. 더 느리게는
#: 못 가므로 거절한다(탭8 45행 「못 하면 400 E6001 로 분명히 거절」).
SPEED_PCT_MIN = 2

STATUS_PERIOD_MS = 5_000       # evt/status 재발행 (탭2 11행 「5초 안팎」)
CONTACT_PERIOD_MS = 2_000      # evt/contact 재발행 (탭2 12행 「2초마다」)
PROGRESS_PERIOD_MS = 2_000     # evt/progress 주기 (자기소개 timings 로 알린다)
HOME_TIMEOUT_MS = 120_000      # 홈 도착을 기다리는 한도
#: 시작점에 붙어 evt/contact(attached)를 낸 뒤 적심을 시작하기까지 [ms].
#: ERUT 는 attached 를 받으면 물을 켠다 — 물이 나오기 전에 비비면 마른 채로 문지른다.
CONTACT_LEAD_MS = 2_000
#: pause · abort 를 받고 장비(팔·차량·리프트)가 다 서기까지 가장 오래 걸릴 때 [ms]
#: (evt/info timings.stop_latency_ms — 탭8 51행 · Q-30). 팔은 29999 pause/stop 로
#: 1초 안에 서고, 차량(0.3 m/s)·리프트도 감속해 서는 데 1~2초다. 상태 확인 주기와
#: 통신 지연을 더해 넉넉히 잡았다.
STOP_LATENCY_MS = 10_000
#: 초기화(initialize) 중 pause · abort 를 받고 서기까지 가장 오래 걸릴 때 [ms] (evt/info
#: timings.initialize_stop_latency_ms — if-0.19 · Q-82). 아웃트리거 내림 · 올림은 차량 PLC 가
#: 한 번에 하는 동작이라 중간에 세우지 않는다 — 그 시간까지 넣는다(실장비에서 재고 맞춘다). 12-16 ~ 12-17 에는 이 120 초를 stop_latency_ms 하나에
#: 넣었다(Q-64). 이 칸을 따로 알리면서 stop_latency_ms 는 초기화 밖의 정지만 담는다(2026-12-18). abort 는 다 서는
#: 순간 idle 이고 거두기(홈 · 리프트 0)는 그 뒤 evt/home 으로만 알린다 — 두 시간 어디에도 넣지 않는다(Q-74).
INITIALIZE_STOP_LATENCY_MS = 120_000
#: 일을 시키는 요청이 보낸 시각보다 이만큼 늦게 오면 실행하지 않는다 [s]
#: (탭2 34행 · 400 E6005 REQUEST_EXPIRED). 세우는 명령은 늦어도 실행한다.
REQUEST_EXPIRY_S = 10.0
_WORK_ACTIONS = frozenset({"calibrate", "prepare", "start", "resume", "mark"})

# 시퀀서 상태 → activity (탭5 8값). 준비·원점 대기·장애는 세션이 따로 가린다.
_ACTIVITY_MAP = {
    SequencerState.IDLE: "idle",
    SequencerState.SECURING: "running",
    SequencerState.LEVELING: "running",
    SequencerState.MOVING_LIFT: "running",
    SequencerState.READY: "ready",
    SequencerState.SCANNING: "running",
    SequencerState.RETRACTING: "running",
    SequencerState.MOVING_AMR: "running",
    SequencerState.PAUSED: "paused",
    SequencerState.DONE: "idle",
    SequencerState.STOPPED: "idle",
}
_SEQ_IDLE = (SequencerState.IDLE, SequencerState.DONE, SequencerState.STOPPED)
#: 일하는 중 · 일시정지해 둔 때 — reset 은 200 으로 아무것도 하지 않는다(if-0.10 탭0 173행).
_WORKING_ACTIVITIES = frozenset({"calibrating", "preparing", "running", "marking", "paused", "initializing"})
#: prepare · start 의 모재 지름이 원점을 잡을 때 받은 지름과 이만큼 넘게 다르면 지금
#: 시스템 모드(PLC 자동 · 수동)와 상관없이 받는 요청 — 상태 묻기뿐이다(2026-12-03).
MODE_FREE_ACTIONS = ("query", "pause", "abort", "plan_info")
#: 일을 시작하는 요청 — 시스템 모드는 요청 자체 검사 뒤 상태 검사(_refuse_by_state)에서 본다(R-17).
MODE_CHECKED_IN_STATE = ("calibrate", "prepare", "start", "mark")

#: 원점으로는 할 수 없다 — 409 E6104 [mm]. 원점(좌표계)은 차량이 바깥 둘레를 따라
#: 한 바퀴 돌아(곡판은 QR 에 정렬해) 잡으므로 모양과 지름에만 기댄다. 높이 · 판 가로는
#: 견주지 않는다(if-0.10 탭11 Q-32 · if-0.13 — 모양이 다르면 E6104).
ORIGIN_DIAMETER_TOLERANCE_MM = 1.0

#: 로봇이 동작 중이라 홈 요청을 받을 수 없을 때 보여 주는 문장.
HOME_BUSY_TEXT = "현재 로봇이 동작 중이므로 홈 이동이 불가합니다."

#: evt/message 알림 (3S 확장 — 표준에 없는 토픽이라 브릿지는 무시할 수 있다).
MSG_HOME_NOT_ALLOWED = ("M1001", "HOME_NOT_ALLOWED")
MSG_ARC_LIMIT_CLAMPED = ("M2001", "ARC_LIMIT_CLAMPED")
MSG_AREA_APPLY_PENDING = ("M2002", "AREA_APPLY_PENDING")
MSG_HOLDER_MISMATCH = ("M2003", "HOLDER_MISMATCH")

#: 원점을 잡을 수 없는 까닭 — E1003 · E1004 의 error.cause(if-0.18). 작업자가 할 일이 다르다.
CAUSE_AWAY_FROM_ORIGIN = "away_from_origin"      # 원점을 잡을 자리가 아님(QR 앞이 아님 · 주행 중 섬) — 장비를 옮긴다
CAUSE_MOTION_BLOCKED = "motion_blocked"          # 외부 정지 · 자동 모드 아님 등 — 정지를 푼다


def calibration_cause(detail: str) -> str | None:
    """원점 잡기 실패 까닭 글 → error.cause(if-0.18). 모르면 None(칸을 뺀다)."""
    text = str(detail or "").lower()
    if any(key in text for key in ("external stop", "dm031", "automatic", "auto mode", "manual mode",
                                   "e-stop", "estop", "비상정지", "외부 정지", "자동 모드", "수동 모드")):
        return CAUSE_MOTION_BLOCKED
    if any(key in text for key in ("marker", "qr", "observation", "마커")):
        return CAUSE_AWAY_FROM_ORIGIN
    return None


#: 좌표계가 무효가 되는 순간 내는 장애 (탭2 10행).
E_CALIBRATION_LOST = ("E1003", "CALIBRATION_LOST")

#: 3S 제조사 코드(E9xxx) 가운데 세션이 쓰는 것 — 완료(evt/complete)를 실패로
#: 끝낼 때 까닭으로 싣는다. 장애(evt/error)로 끝났으면 그 장애의 번호를 쓴다.
E_OPERATOR_STOPPED = ("E9401", "STOPPED_BY_OPERATOR")
# 원점을 잡지 못함 — if-0.10 표준 번호(예전 3S E9402, 탭11 Q-33).
E_CALIBRATION_FAILED = ("E1004", "CALIBRATION_FAILED")
E_MARK_FAILED = ("E9403", "MARK_FAILED")


def _number(value: Any) -> float | None:
    """요청의 숫자 칸. 참거짓 · 글자 · null · 무한대면 None (if-0.11 탭8 76행)."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    value = float(value)
    return value if math.isfinite(value) else None


def _mm(value: Any) -> float:
    """요청에 실려 온 치수를 mm 실수로 바꾼다. 못 읽으면 0."""
    try:
        return float(value)
    except (TypeError, ValueError):
        return 0.0


def describe_geometry(geometry: dict) -> str:
    """작업자에게 보여 줄 모재 한 줄 — 「원통 지름 1690 mm · 높이 6000 mm」."""
    shape = geometry.get("shape", "")
    text = (f"{SHAPE_NAMES.get(shape, shape)} 지름 {float(geometry.get('diameter', 0)):g} mm · "
            f"높이 {float(geometry.get('height', 0)):g} mm")
    if shape == SHAPE_PLATE:
        text += f" · 판 가로 {float(geometry.get('width', 0)):g} mm"
    if shape == SHAPE_CYLINDER_TOP:
        text += f" · 두께 {float(geometry.get('thickness', 0)):g} mm"
    return text


def outside_material(plan: GridPlan, geometry: dict) -> str:
    """구역이 모재 밖이면 그 까닭, 안이면 "" — **알림만** 한다(2026-11-26).

    ERUT 작업 계획이 먼저다. 모재 크기로 RCS 가 센 구간 · 행을 넘는 구역도 로봇 · 리프트가 닿으면
    한다 — 닿는지는 `_fits_origin` 이 따로 본다(구역 가로 · 세로 한계 · 리프트 + 팔 높이 · 둘레).
    예전(if-0.13 「모재 밖 구역」)에는 400 E6001 로 거절했다. 원통 · 곡판 모두 y 는 0 ~ height,
    곡판은 x 도 0 ~ width. 모재 아래 끝보다 아래(y < 0)는 `below_material` 이 따로 거절한다.
    """
    if geometry.get("shape") == SHAPE_CYLINDER_TOP:
        return ""                    # y 는 높이가 아니라 폭이다 — 두께를 넘는 구역은 `_parsed_plan` 이 400 으로 거절한다
    y0, y1 = plan.origin_y, plan.origin_y + plan.cell_height
    height = float(geometry.get("height") or 0.0)
    if height > 0 and y1 > height + 1e-6:
        return (f"모재 밖 구역 — y {y0:g}~{y1:g} mm 가 모재 높이 0~{height:g} mm 를 넘습니다")
    if geometry.get("shape") == SHAPE_PLATE:
        x0, x1 = plan.origin_x, plan.origin_x + plan.cell_width
        width = float(geometry.get("width") or 0.0)
        if x0 < 0 or x1 > width + 1e-6:
            return (f"모재 밖 구역 — 곡판 x {x0:g}~{x1:g} mm 가 판 가로 0~{width:g} mm 를 벗어납니다")
    return ""


def below_material(plan: GridPlan) -> str:
    """구역이 모재 아래 끝(y 0)보다 아래에서 시작하면 그 까닭(400 E6001).

    리프트 0 mm 에서 팔이 모재 아래 끝보다 얼마나 더 내려가는지 RCS 는 모른다 — 닿는지 볼 수 없어
    예전처럼 거절한다.
    """
    if plan.origin_y < 0:
        return (f"모재 아래 끝보다 아래 구역 — y {plan.origin_y:g} mm 는 0 이상이어야 합니다")
    return ""


class ErutSession(QObject):
    """ERUT 요청을 받아 로봇·차량을 움직이고 표준대로 답한다."""

    activity = pyqtSignal(str)
    # 구역 검사를 시작해 달라는 요청 (app.py 가 시퀀서에 넘긴다) — start 를 받았을 때.
    # (GridPlan, 준비만 하는가) — 지금은 늘 False 다: prepare 는 아무것도 움직이지
    # 않고(2026-10-14), start 가 차량 → 아웃트리거 → 리프트 → 로봇을 한 번에 한다.
    job_requested = pyqtSignal(object, bool)
    # 장애가 풀렸다(ERUT req/reset 또는 화면 알람 리셋). 푼 코드 목록.
    # 앱은 이걸 받아 쉬는 팔을 홈으로 거둔다(쉬는 동안 home — if-0.5/0.6).
    errors_cleared = pyqtSignal(list)
    # 걸린 장애 없이 reset 이 왔는데 팔이 펴져 있다 — home 으로 거둬 달라(if-0.8).
    fold_requested = pyqtSignal()
    pause_requested = pyqtSignal()
    resume_requested = pyqtSignal()
    abort_requested = pyqtSignal()
    #: 장애 해제(reset)를 받아들였다(일하는 중이라 그대로 둔 때는 안 낸다, 2026-11-12).
    reset_requested = pyqtSignal()
    #: 받은 구역의 모재 geometry {shape, diameter, height[, width]} [mm] (prepare · start, 실려
    #: 왔을 때만 — 2026-11-12, if-0.13 묶음).
    target_reported = pyqtSignal(dict)
    #: ERUT 명령(prepare · start · mark)이 왔다 — 화면에서 바꿔 넣은 검사 대상을 마지막으로 받은 ERUT 모재로 되돌린다
    #: (2026-12-23 사용자 — 지름은 ERUT 값이 먼저다).
    target_restore_requested = pyqtSignal(dict)
    #: 받은 geometry.mount_height(거치 높이 — 바닥 → 지그 윗면) [mm] (calibrate · prepare · start 를 받아들일 때 geometry
    #: 가 실려 왔으면 — 칸이 없으면 0, if-0.16 Q-61). RCS 는 「스캔 시작 높이」(받침대 높이)로 넣는다.
    mount_height_reported = pyqtSignal(float)
    speed_requested = pyqtSignal(int)
    #: 전체 속도 비율 % (scan.speed_pct — 메인 화면 속도 막대, 스캔 밖 이동, 2026-12-15).
    global_speed_requested = pyqtSignal(int)
    #: 탐촉자 중심 스캔 속도 [mm/s] (scan.speed_mm_s — 로봇 363 에 0.1 mm/s 로, 2026-12-15).
    probe_speed_requested = pyqtSignal(float)
    # ERUT 가 실어 보낸 홀더 장착 채널 수(holder.channel_count, if-0.11). 이동에는
    # 쓰지 않는다 — app.py 가 RCS 의 장착 EOAT 와 견줘 다르면 작업자에게 알린다.
    holder_reported = pyqtSignal(int)
    # 로봇을 세워 달라는 요청. 순회(시퀀서)와 별개로 나간다.
    robot_stop_requested = pyqtSignal()
    # 준비해 둔(또는 돌던) 작업을 버리라는 요청 — 홈으로 보내지 않고 순회만 접는다.
    # 준비 상태(ready)에서 새 요청이 오거나, 장애로 구간이 실패했을 때 나간다.
    job_dropped = pyqtSignal()
    # 로봇이 원점에서 멈춰 기다리는 것을 풀어 달라는 요청 (레지스터 267).
    scan_go_requested = pyqtSignal()
    # 마킹 점들을 돌아 달라는 요청. [{id, x, y}, ...] (검사면 좌표 mm)
    mark_requested = pyqtSignal(list)
    # 마킹 자리에서 마킹이 끝났다 (점 id, 찍었는가). 로봇 대기를 푼다.
    mark_next_requested = pyqtSignal(str, bool)
    # 마킹을 도중에 접어 달라는 요청(일시정지·장애). 완료는 세션이 낸다.
    mark_stop_requested = pyqtSignal()
    # 마킹 일시정지·재개 — 그 자리에 섰다가 잇는다(if-0.7 마킹 ② ⑥).
    mark_pause_requested = pyqtSignal()
    mark_resume_requested = pyqtSignal()
    # 로봇을 홈으로 보내 달라는 요청. 로봇이 쉬고 있을 때만 나간다.
    home_requested = pyqtSignal()
    # 처음 자리로 거두기(ERUT initialize, if-0.17) — 시작 · 일시정지 · 재개. abort 는 abort_requested 로 함께 멈춘다.
    initialize_requested = pyqtSignal()
    # initialize 를 마쳤다 — 원점 · 끝낸 구역 등 이번 검사의 정보를 비운다(다 거둔 뒤, 2026-12-23 사용자). 앱이 화면을 비운다.
    work_forgotten = pyqtSignal()
    # ERUT 구역 배치(req/plan_info)가 바뀌었다 — zone_plan 을 다시 그린다(지웠으면 None).
    zone_plan_changed = pyqtSignal()
    #: 멈춤 장애(stop · estop)가 났다 — 까닭. 앱이 움직이던 차량 · 리프트를 세우고 예약해 둔 로봇 출발을 버린다.
    stop_fault = pyqtSignal(str)
    initialize_pause_requested = pyqtSignal()
    initialize_resume_requested = pyqtSignal()
    # 구역 마감(스캔은 끝났고 로봇이 홈으로 접는 중 · 마지막 높이면 리프트 0) 중 일시정지 · 재개(Q-62, 2026-12-16).
    finish_pause_requested = pyqtSignal()
    finish_resume_requested = pyqtSignal()
    # 모재 기준 좌표계를 잡아 달라는 요청 — geometry {shape, diameter, height[, width]} [mm].
    # 원통은 차량이 한 바퀴 돌고, 곡판은 QR 에 정렬만 한다(2026-11-18).
    calibration_requested = pyqtSignal(dict)
    # 캘리브레이션 주행을 멈추라 / 이어 가라(일시정지·재개).
    calibration_stop_requested = pyqtSignal()
    calibration_resume_requested = pyqtSignal()
    # evt/error 를 냈다 (코드, 이름, level).
    error_published = pyqtSignal(str, str, str)
    # 장애가 풀렸다고 evt/error(cleared=true)를 냈다 (코드, 이름).
    error_cleared = pyqtSignal(str, str)
    # evt/message 를 냈다 (코드, 문장).
    message_published = pyqtSignal(str, str)

    def __init__(self, client: ErutClient, sequencer,
                 parent: QObject | None = None) -> None:
        super().__init__(parent)
        self.client = client
        self.sequencer = sequencer
        self._calibrated = False
        self._job_id = ""
        #: 검사를 마친(complete 200) job_id — 같은 job_id 의 prepare · start 를 다시 받지 않는다(2026-12-17 현장:
        #: 같은 job_id 로 좌표가 여러 번 와 차량이 거듭 움직였다). 켠 동안만 기억한다.
        self._done_job_ids: dict[str, None] = {}
        self._plan: GridPlan | None = None
        #: ERUT 가 알린 구역 배치(화면 표시용, if-0.21) — 껐다 켜면 비어 있고 브릿지가 다시 보낸다.
        self.zone_plan: ZonePlan | None = None
        #: 지금 구역의 이름(prepare · start 의 zone_id). 안 실렸으면 "".
        self.zone_id = ""
        # 요청별로 살아 있는 req_id. 완료·준비 통보는 **처음 받은 요청**의
        # 번호로 낸다(resume 의 번호가 아니라 — 탭2 7·8행).
        self._prepare_req_id = ""
        self._ready_sent = False
        # prepare 로 받은 작업 값을 확인해 두고 start 를 기다리는 중인가(activity ready).
        self._prepared = False
        self._start_req_id = ""
        self._started_at = 0.0
        self._calibrate_req_id = ""
        self._calibrate_target: dict = {}
        # RCS 「정렬 시작」으로 돌리는 캘리브레이션(ERUT 가 시킨 일이 아니다, 2026-11-12).
        self._local_calibration = False
        # 지금 원점을 잡을 때 받은 geometry {shape, diameter, height[, width]} [mm]. prepare ·
        # start 의 geometry 와 견준다(모양 · 지름이 다르면 409 E6104).
        self._calibrated_geometry: dict = {}
        # 마지막으로 받아들인 요청의 모재 — 화면에서 바꿨어도 다음 ERUT 명령 때 이 값으로 되돌린다(2026-12-23).
        self._erut_geometry: dict = {}
        # abort 를 받고 장비가 다 서기를 기다리는 중 — 그동안 activity 는 running,
        # 다 서면 idle(if-0.10 탭11 Q-35 — idle 은 「다 섰다」는 신호다).
        self._stopping = False
        self._mark_req_id = ""
        self._mark_ids: list[str] = []
        self._home_req_id = ""
        self._init_req_id = ""
        # 로봇이 원점에 도착해 시작 신호를 기다리는 중인가 (activity = ready).
        self._at_origin = False
        # 시퀀서가 아닌 일(캘리브레이션)을 일시정지해 둔 것.
        self._paused_work = ""
        # 걸려 있는 장애: code → error{code, name, level, recovery, detail…}
        self._errors: dict[str, dict] = {}
        self._last_job: dict | None = None
        self._progress = 0
        self._moved_mm = 0
        self._contact: bool | None = None
        #: 지금 구역(start 를 받은 구역)의 접촉 방식 — none 이면 evt/contact 는 늘 detached(허공 시험).
        self._zone_contact_mode = "contact"
        self._status_sig: tuple | None = None
        # 이동 방향 알림(evt/motion). 마지막으로 낸 방향 · 그 구역의 seq · 로봇 스캔 구간.
        self._motion_dir: str | None = None
        self._motion_job = ""
        self._motion_seq = 0
        self._segment = 0

        # app.py 가 물려 주는 값들. 기본값은 장비 없이도 돌게 비워 둔다.
        # 차량·리프트 현재 값 {"lift_height", "moved"} (mm)
        self.motion_state: Callable[[], dict] = dict
        # 로봇 위치 {"arc_mm": 호 위 거리, "row_mm": 줄 높이, "progress": %}
        self.position_state: Callable[[], dict] = dict
        # 로봇이 동작 중인가 (RCS 작업·로봇 태스크 실행)
        self.robot_busy: Callable[[], bool] = lambda: False
        #: 차량이 구역 사이를 옮겨 가는 중이면 그 자리(모재 x [mm]), 아니면 None — evt/progress pos.x(Q-68).
        self.vehicle_surface_x: Callable[[], float | None] = lambda: None
        #: 이미 처음 자리(팔 받침대 위 · 리프트 0 · 아웃트리거 올림)인가 — initialize 가 200 으로 끝난다(if-0.17).
        self.at_initial_position: Callable[[], bool] = lambda: False
        # 로봇이 한 번에 훑을 수 있는 최대 구간 가로(호 길이)·세로 [mm]. 0 이면
        # 모름(한계를 따지지 않는다).
        self.max_area_width: Callable[[], float] = lambda: 0.0
        self.max_area_height: Callable[[], float] = lambda: 0.0
        # 그 한계를 정한 모재 지름 [mm] (evt/info area_limit.diameter). 0 이면 모름.
        self.area_diameter: Callable[[], float] = lambda: 0.0
        # 100 % 일 때 홀더 중심이 검사면을 지나는 속도 [mm/s] (if-0.15 — 모재 지름 · 홀더에 따라 다르다).
        #: (지름 mm | None, exact) → 100 % 홀더 중심 스캔 속도 [mm/s]. 지름을 주면 그 지름으로(요청에 실린 값).
        self.scan_speed_max: Callable[..., float] = lambda *_a, **_k: float(SCAN_SPEED_MAX)
        # 좌·우 끝 이동높이(if-0.12)를 지금 로봇 태스크가 못 쓰면 그 까닭, 쓰면 "".
        self.side_pitch_blocker: Callable[[], str] = lambda: ""
        # 스캔 줄 목록(if-0.21 scan.lines)을 지금 로봇 태스크가 못 쓰면 그 까닭, 쓰면 "". 까닭이 있으면
        # evt/info 의 scan_lines 기능 · scan_lines_max 를 빼고 501 로 거절한다.
        self.scan_lines_blocker: Callable[[], str] = lambda: ""
        # 원통 상단면(cylinder_top)을 지금 로봇 태스크로 못 하면 그 까닭, 하면 "" — evt/info shapes 도 이것을 따른다.
        self.top_face_blocker: Callable[[], str] = lambda: "지금 로봇 태스크로 검사하지 못합니다"
        # 검사면 x 1 mm 가 모재 바깥 둘레에서는 몇 mm 인가 — 상단면은 D ÷ (D − 두께), 나머지는 1.
        self.surface_scale: Callable[[], float] = lambda: 1.0
        # 그 구간(277)에서 움직일 남은 거리 [mm] — 재개할 때 evt/motion 에 다시 싣는다.
        self.motion_remain: Callable[[int], float | None] = lambda _segment: None
        # 구역(아래 끝 y, 세로)을 리프트 · 로봇 팔로 닿을 수 없으면 그 까닭, 닿으면 "".
        # ERUT 가 거치 높이(geometry.mount_height)를 실어 보냈으면 그 값으로 본다 — start_mm=… (if-0.16).
        self.zone_reach_blocker: Callable[..., str] = lambda _y0, _height, **_kw: ""
        # 구역을 탐촉자를 붙여 검사하나 — "contact"(접촉) · "none"(비접촉: RCS Cobot 설정 「논센서 태스크」).
        # start 를 받아들일 때 한 번 읽어 그 구역 내내 쓴다(if-0.16 Q-60 — 한 구역 안에서 바꾸지 않는다).
        self.contact_mode: Callable[[], str] = lambda: "contact"
        # 펴진 자세에서 home 까지 가장 오래 걸릴 때 [ms] (evt/info timings.home_within_ms).
        # 0 이면 싣지 않는다(ERUT 는 30초를 쓴다).
        self.home_within_ms: Callable[[], int] = lambda: 0
        # 캘리브레이션이 가장 오래 걸릴 때 [ms] (evt/info timings.complete_within_ms.calibrate). 0 이면
        # 싣지 않는다 — ERUT 기본 5 분(2026-11-12, RCS 차량 설정 「캘리브레이션 최대 시간」).
        self.calibrate_within_ms: Callable[[], int] = lambda: 0
        # 차량 배터리 {"battery": %, "charging": bool} — 모르면 빈 사전(칸을 싣지 않는다, 2026-11-17).
        self.battery_state: Callable[[], dict] = dict
        # 새 일(calibrate · prepare · start · mark)을 받는 최소 배터리 [%] — 0 이면 보지 않는다
        # (RCS 차량 설정 「배터리 최소」, 2026-12-03). 배터리를 모르면 거절하지 않는다.
        self.battery_min_pct: Callable[[], int] = lambda: 0
        # 차량 PLC 시스템 모드가 자동(2)이 아니면 그 까닭(자동이면 "") — query 말고 모두 409 E6101 로 거절한다
        # (2026-12-03). 모드를 모를 때도 거절한다 — 판단은 RCS(app._system_mode_blocker)가 한다.
        self.system_mode_blocker: Callable[[], str] = lambda: ""
        # reset 으로 팔을 거둘 수 있는 때인가(돌거나 멈춰 둔 작업이 없고 로봇이 붙어 있다).
        self.can_fold: Callable[[], bool] = lambda: False
        # 마킹 ②: 지금 자리에서 마킹을 기다리는 점 id (없으면 빈 문자열).
        self.mark_waiting_point: Callable[[], str] = lambda: ""
        # 일시정지 뒤 장비(팔·차량·리프트)가 실제로 다 섰는가 (if-0.6 — paused 는
        # 선 뒤에만 알린다. 감속 중에는 아직 running).
        self.pause_settled: Callable[[], bool] = lambda: True
        # 선 자리를 그대로 지키고 있어 그 자리에서 이어 갈 수 있는가 (if-0.6 —
        # 밀렸거나 태스크가 중지됐으면 False → resumable=false, resume 은 412).
        self.pause_holds_position: Callable[[], bool] = lambda: True
        # 로봇이 홈에 있는가 (레지스터 276). 모르면 None.
        self.at_home: Callable[[], bool | None] = lambda: None
        # 캘리브레이션 때 차량으로 잰 총 둘레 [mm]. 차량 자료가 오기 전엔 None.
        self.total_length_mm: Callable[[], float | None] = lambda: None
        #: 예상 검사 시간 계산값(if-0.14 evt/info timings) — line_shift_ms · travel_speed_mm_s · area_approach_ms.
        #: 앱이 속도 비율 · 차량 속도로 채운다. 빈 사전이면 싣지 않는다.
        self.estimate_timings: Callable[[], dict] = lambda: {}

        # 같은 req_id 를 다시 받으면 재실행하지 않고 이전 응답을 되돌려준다(탭2 22행).
        #: 받아들인 요청 — 키 → (status_code, error, extra, 내용, 받은 시각). 재전송 판정용.
        self._handled: dict[str, tuple[int, dict | None, dict, str, float]] = {}
        self._request_body = ""
        self._pending: dict[int, QTimer] = {}

        client.request_received.connect(self.handle_request)
        client.erut_online_changed.connect(self._on_erut_online)
        # 접속은 비동기라 start() 시점엔 아직 붙기 전이다. 붙은 뒤에 올린다.
        client.connected_changed.connect(self._on_broker_connected)
        client.test_error_injected.connect(self.raise_error)
        if hasattr(sequencer, "state_changed"):
            sequencer.state_changed.connect(lambda *_: self.refresh_status())

        self._status_timer = QTimer(self)
        self._status_timer.setInterval(STATUS_PERIOD_MS)
        self._status_timer.timeout.connect(self.publish_status)
        self._contact_timer = QTimer(self)
        self._contact_timer.setInterval(CONTACT_PERIOD_MS)
        self._contact_timer.timeout.connect(self._publish_contact)
        self._progress_timer = QTimer(self)
        self._progress_timer.setInterval(PROGRESS_PERIOD_MS)
        self._progress_timer.timeout.connect(self._publish_progress)
        self._home_timer = QTimer(self)
        self._home_timer.setSingleShot(True)
        self._home_timer.setInterval(HOME_TIMEOUT_MS)
        self._broker_lost_timer = QTimer(self)
        self._broker_lost_timer.setSingleShot(True)
        self._broker_lost_timer.timeout.connect(self._on_broker_lost)
        self._home_timer.timeout.connect(lambda: self.finish_home(False, "HOME_TIMEOUT"))

    @property
    def job_id(self) -> str:
        """지금 구간의 job_id (prepare/start 가 준 값). 작업기록에 쓴다."""
        return self._job_id

    @property
    def calibrating(self) -> bool:
        return bool(self._calibrate_req_id) and self._paused_work != "calibrate"

    # ------------------------------------------------------------ 상시 발행
    def start(self) -> None:
        """상시 발행을 시작한다. online 통보는 접속이 붙은 뒤에 나간다."""
        if self.client.is_connected:
            self._on_broker_connected(True)
        self._status_timer.start()
        self._contact_timer.start()
        self._progress_timer.start()

    def stop(self) -> None:
        for timer in (self._status_timer, self._contact_timer, self._progress_timer, self._broker_lost_timer):
            timer.stop()

    #: ERUT(브로커)에서 끊긴 뒤 이만큼 안에 다시 붙지 못하면 하던 일을 일시정지한다 [ms].
    BROKER_LOST_PAUSE_MS = 10_000

    def _on_broker_connected(self, connected: bool) -> None:
        if not connected:
            # 잠깐 끊긴 것은 넘긴다. 오래 끊기면 브릿지가 사라진 것과 같다 — 지켜볼 쪽이 없고 정지도 받을 수 없다
            # (2026-12-22 — 예전에는 브릿지 offline 만 봐서, 통신이 끊기면 스캔이 끝까지 갔다).
            self._broker_lost_timer.start(self.BROKER_LOST_PAUSE_MS)
            return
        self._broker_lost_timer.stop()
        self.publish_info()
        self._status_sig = None
        self.publish_status()
        self.publish_home()
        self._publish_contact()

    def _info_content(self) -> dict:
        scan_lines = not self.scan_lines_blocker()
        content: dict[str, Any] = {
            "interface_version": INTERFACE_VERSION,
            "vendor": VENDOR, "model": MODEL, "device_type": DEVICE_TYPE,
            "capabilities": list(CAPABILITIES) + (["scan_lines"] if scan_lines else []) + (
                ["battery", "charging"] if self.battery_state() else []),
            # 받는 모재 모양(if-0.13 필수) — 없으면 브릿지가 [시작]을 막는다.
            "shapes": self._shapes(),
            "timings": {
                "progress_interval_ms": PROGRESS_PERIOD_MS,
                "stop_latency_ms": STOP_LATENCY_MS,
                "initialize_stop_latency_ms": INITIALIZE_STOP_LATENCY_MS,
                "scan_speed_max_mm_s": self._speed_top(),
            },
        }
        if scan_lines:
            content["scan_lines_max"] = SCAN_LINES_MAX      # 한 구역에 받는 줄 수(if-0.21 Q-91)
        home_ms = int(self.home_within_ms() or 0)
        if home_ms > 0:
            # 이동 명령 전에 ERUT 가 home 을 기다리는 시간(if-0.7 탭8 69행).
            content["timings"]["home_within_ms"] = home_ms
        calibrate_ms = int(self.calibrate_within_ms() or 0)
        if calibrate_ms > 0:
            # 캘리브레이션 완료를 기다릴 시간(if-0.12 탭8 52행) — 지나면 ERUT 가 query 로 묻는다.
            content["timings"]["complete_within_ms"] = {"calibrate": calibrate_ms}
        for key, value in (self.estimate_timings() or {}).items():
            if value:
                content["timings"][key] = value          # 노트북 예상 시간 어림용(if-0.14) — 최소 · 대표값
        limit = self._area_limit()
        if limit:
            content["area_limit"] = limit
        return content

    def _shapes(self) -> list[str]:
        """지금 받는 모재 모양."""
        return list(SHAPES) + ([] if self.top_face_blocker() else [SHAPE_CYLINDER_TOP])

    def _speed_max(self, diameter_mm: float | None = None, exact: bool = False) -> float:
        """100 % 스캔 속도 [mm/s] — 홀더 중심 기준(if-0.15). 정수면 정수로 싣는다.

        diameter_mm 를 주면 그 지름으로(요청에 실린 모재), exact 면 알리는 값처럼 내리지 않은 계산값이다.
        """
        try:
            try:
                value = float(self.scan_speed_max(diameter_mm, exact) if (diameter_mm or exact)
                              else self.scan_speed_max() or 0.0)
            except TypeError:
                value = float(self.scan_speed_max() or 0.0)      # 지름을 받지 않는 훅(시험 · 옛 연결)
        except (TypeError, ValueError):
            value = 0.0
        if value <= 0:
            value = float(SCAN_SPEED_MAX)
        return int(value) if value == int(value) else value

    def _speed_top(self, diameter_mm: float | None = None) -> float:
        """낼 수 있는 탐촉자 중심 최고 스캔 속도 [mm/s] — evt/info scan_speed_max_mm_s · speed_mm_s 상한(2026-12-15).

        로봇 태스크가 탐촉자 150 mm/s, 플랜지 240 mm/s 에서 자른다. 플랜지 240 mm/s 일 때 탐촉자는
        240 × R ÷ (R + 홀더 거리) — 플랜지 100 % 의 탐촉자 속도(`_speed_max(exact)`)의 2.4 배다. 0.1 mm/s 아래는 버린다.
        """
        flange100 = float(self._speed_max(diameter_mm, exact=True))
        # 상단면은 탐촉자가 바깥면보다 안쪽 원을 돈다 — 로봇의 한도는 바깥면 속도라 그만큼 낮다.
        limit = math.floor(PROBE_SPEED_LIMIT / self.surface_scale() * 10.0) / 10.0
        top = min(limit, math.floor(flange100 * FLANGE_SPEED_LIMIT / SCAN_SPEED_MAX * 10.0) / 10.0)
        return int(top) if top == int(top) else top

    def _area_limit(self) -> dict:
        """한 구간으로 검사할 수 있는 최대 가로·세로 (if-0.7 탭2 13행, 선택).

        모재 지름에 따라 달라지므로 좌표계(캘리브레이션)가 서서 지름을 알 때만
        싣는다. 한계가 있는 쪽만 — 세로 한계는 정해지면 싣는다.
        """
        diameter = float(self.area_diameter() or 0.0)
        if not self._calibrated or diameter <= 0:
            return {}
        limit: dict[str, int] = {}
        width = float(self.max_area_width() or 0.0)
        height = float(self.max_area_height() or 0.0)
        if width > 0:
            limit["max_width"] = int(width)
        if height > 0:
            limit["max_height"] = int(height)
        if limit:
            limit = {"diameter": int(round(diameter)), **limit}
        return limit

    def publish_info(self) -> None:
        """장비 자기소개 (탭8). 안 보내면 브릿지는 core 기능만 있는 장비로 본다."""
        content = self._info_content()
        self._info_published = content
        self.client.publish_info(content)

    def refresh_info(self) -> None:
        """자기소개가 바뀌었으면 다시 보낸다(evt/info 는 값이 바뀔 때 다시 보낸다)."""
        if self._info_content() != getattr(self, "_info_published", None):
            self.publish_info()

    def publish_status(self) -> None:
        """장치 상태 (탭2 11행). 모든 칸이 맨 바깥이다.

        battery · charging 은 차량이 알려 줄 때만 싣는다(2026-11-17). 규격은
        배터리가 없는 장비는 칸을 빼라고 한다(0 으로 채우면 시작을 영영 못 한다).
        홈 자세는 if-0.5 부터 따로 `evt/home` 으로 낸다(예전 at_home 칸은 뺐다).
        """
        sig = self._signature()
        self._status_sig = sig
        activity, calibrated, job_id = sig
        self.client.publish_status(
            "online", activity=activity, calibrated=calibrated,
            job_id=job_id or None, **self.battery_state())

    def refresh_status(self) -> None:
        """값이 바뀌었으면 주기를 기다리지 않고 바로 낸다(탭2 11·14행)."""
        if self._signature() != self._status_sig:
            self.publish_status()
        self.refresh_home()

    def _signature(self) -> tuple:
        return (self.activity_state(), self._calibrated,
                self._job_id if self._job_active() else "")

    # ---- 이동 안전 자세 (if-0.5 evt/home) ----------------------------------------
    def home_state(self) -> str:
        """home / deployed. 모르면 deployed 다 — 모르면 위험한 쪽(탭5 130행).

        홈 플래그(레지스터 276)를 쓴다. 태스크가 제어주기마다 **실제 관절값**을
        홈 관절과 비교해 쓰는 값이라 「접으라고 명령했다」가 아니라 「접힌 것을
        확인했다」다. 홈으로 가는 동안(접는 중)은 0 이라 deployed 로 나간다.
        """
        return "home" if self.at_home() is True else "deployed"

    def publish_home(self) -> None:
        """evt/home — 붙을 때 + 바뀔 때만(주기 재전송 없음)."""
        state = self.home_state()
        self._home_published = state
        self.client.publish_home(state)

    def refresh_home(self) -> None:
        if self.home_state() != getattr(self, "_home_published", None):
            self.publish_home()

    def set_contact(self, attached: bool) -> None:
        """탐촉자가 검사면에 붙었는가. 바뀌면 바로 알린다(evt/contact).

        if-0.13: RCS 단독 작업 · 수동 조작처럼 로봇 주도로 움직일 때도 닿음 · 떨어짐을
        알린다 — 그때는 job_id 를 빼므로 브릿지는 물을 켜지 않는다. job_id 는 ERUT 가 맡긴
        구역을 검사하는 동안(start 를 받은 뒤)만 싣는다(_publish_contact). 언제 붙었다고
        치는지(3점 측정 뒤 시작점 대기 · 스캔)는 app.py 가 로봇 상태로 정한다.
        """
        # 비접촉(논센서판 — 허공 시험) 구역은 탐촉자를 일부러 붙이지 않는다 — 로봇이 스캔하는 동안에도 늘
        # detached 다. 브릿지는 attached 일 때만 물을 켠다(if-0.16 Q-60 ②, 2026-12-14 사용자 결정).
        attached = bool(attached) and self.contact_mode_now() != "none"
        if attached == self._contact:
            return
        self._contact = attached
        # 언제부터 붙었다고 알렸나 — 원점 대기에서 물을 얼마나 더 기다릴지 정한다(notify_at_origin).
        self._contact_since = time.monotonic() if attached else None
        self._publish_contact()
        self.refresh_home()          # 붙어 있는 동안은 home 이 아니다

    def contact_mode_now(self) -> str:
        """지금의 접촉 방식 — ERUT 구역을 검사하는 동안은 그 구역 start 때 정한 값, 그 밖에는 지금 설정."""
        if self._start_req_id:
            return self._zone_contact_mode
        return "none" if str(self.contact_mode() or "").strip() == "none" else "contact"

    def _publish_contact(self) -> None:
        if self._contact is None:
            return
        # job_id 는 그 구역의 req/start 를 받은 뒤에만(if-0.13 A1) — prepare 만 받은 때 ·
        # RCS 단독 작업 · 수동 조작에는 칸을 뺀다(빈 글자 금지, Q-41).
        job_id = self._job_id if self._start_req_id else ""
        self.client.publish_contact("attached" if self._contact else "detached", job_id)

    # ------------------------------------------------------------ 이동 방향
    #: 로봇 태스크의 스캔 구간(레지스터 277 — TPAC 동기 신호와 같은 값) → 구역 좌표의
    #: 방향(탭2 49행 ① · 탭5 77행: +x 는 바깥에서 마주 볼 때 오른쪽, +y 는 위).
    #: 1 전진 = 원점(구역 왼쪽 끝)에서 오른쪽으로 → +x, 3 후진 → -x, 2 줄 바꿈(위로) → +y.
    #: 0(줄 끝 · 적심 · 3점 측정 · 끝)은 none 이다.
    _MOTION_DIRS = {1: "+x", 3: "-x", 2: "+y"}

    def set_scan_segment(self, segment: int, remain_mm: float | None = None) -> None:
        """로봇이 다음에 움직일 스캔 구간을 알려 왔다 → evt/motion (if-0.11 탭2 48행).

        로봇 태스크는 277 을 먼저 쓰고 sig_hold(0.25 s) 뒤에 움직이므로 움직이기
        전에 나간다. 멈춰 둔(paused) 동안은 이미 none 을 냈다 — 재개할 때 다시 낸다.
        """
        self._segment = int(segment)
        if self.activity_state() == "paused":
            return
        self._send_motion(self._MOTION_DIRS.get(self._segment, "none"), remain_mm)

    def _send_motion(self, direction: str, remain_mm: float | None = None) -> None:
        """방향이 바뀔 때만 한 번 보낸다. ERUT 가 시킨 구역 검사(start) 중에만.

        seq 는 job_id 마다 1 부터 커진다 — 같은 job_id 를 다시 받아도 이어서 센다
        (ERUT 는 앞서 받은 것보다 크지 않은 seq 를 늦게 온 옛 알림으로 버린다).
        아직 움직이지 않은 구역에 none 은 보내지 않는다.
        """
        if not self._start_req_id or not self._job_id:
            return
        if self._job_id != self._motion_job:
            self._motion_job, self._motion_seq, self._motion_dir = self._job_id, 0, None
        if direction == self._motion_dir or (self._motion_dir is None and direction == "none"):
            return
        self._motion_dir = direction
        self._motion_seq += 1
        self.client.publish_motion(self._job_id, direction, self._motion_seq,
                                   remain_mm if direction != "none" else None)

    # ------------------------------------------------------------ 활동 상태
    def activity_state(self) -> str:
        """지금 장치가 하는 일 (탭5 activity 8값)."""
        levels = {e["level"] for e in self._errors.values()}
        if "estop" in levels:
            return "estop"
        if "stop" in levels:
            return "error"
        if self._stopping:
            if not self.pause_settled():
                return "running"
            self._stopping = False
        if self._paused_work or self.sequencer.state is SequencerState.PAUSED:
            if self.pause_settled():
                return "paused"
            # 아직 감속 중이다 — 선 뒤에야 paused (if-0.6, 탭2 25행). 작업자는
            # 「일시정지」를 보고 장비에 다가간다.
            if self._paused_work == "calibrate":
                return "calibrating"
            if self._paused_work == "initialize":
                return "initializing"
            if self._paused_work == "mark":
                return "marking"
            if self._paused_work == "finish":
                return "running"
            return _ACTIVITY_MAP.get(self.sequencer.resume_state, "running")
        if self._calibrate_req_id or self._local_calibration:
            return "calibrating"
        if self._start_req_id and self.sequencer.state in _SEQ_IDLE:
            # 구간은 다 돌았지만 완료 전 — 로봇 홈 · (마지막 높이면) 리프트 0 을 마치는 중(2026-11-24).
            return "running"
        if self._is_ready():
            return "ready"
        if self._prepare_req_id and not self._ready_sent:
            return "preparing"
        if self._mark_req_id:
            # mark 를 받고 complete 를 낼 때까지 — 점으로 가는 중·점에서 기다리는
            # 중 모두(if-0.8). running 은 구역 검사라 ERUT 가 물을 켤 수 있다.
            return "marking"
        if self._init_req_id:
            # if-0.17 — running 이 아니다(받는 쪽이 물을 켤 수 있다).
            return "initializing"
        if self._home_req_id:
            return "running"
        return _ACTIVITY_MAP.get(self.sequencer.state, "idle")

    #: 옛 이름. 화면·기록이 부른다.
    robot_state = activity_state

    def _is_ready(self) -> bool:
        """준비가 끝나 start 를 기다리는가 (activity = ready)."""
        return self._prepared or self._at_origin

    def has_work(self) -> bool:
        """ERUT 가 시킨 일(캘리브레이션·준비·구간·마킹)이 걸려 있는가."""
        return bool(self._calibrate_req_id or self._prepare_req_id
                    or self._start_req_id or self._mark_req_id)

    def _job_active(self) -> bool:
        return bool(self._prepare_req_id or self._start_req_id
                    or self.sequencer.state is SequencerState.PAUSED)

    def _resumable(self) -> bool:
        """멈춘 자리를 지키고 있어 이어 갈 수 있는가 (if-0.6 탭5 59행).

        일시정지는 제자리에서 서므로 보통 True. 아직 서는 중이거나, 밀렸거나,
        태스크가 중지돼(pause 거절·펜던트 stop 등) 그 자리로 정확히 못 돌아가면
        False — ERUT 는 abort → query → home → start 로 구간을 처음부터 다시 한다.
        """
        if self._paused_work in ("initialize", "finish"):
            return self.pause_settled()          # 거두는 일 · 구역 마감 — 서기만 하면 그대로 잇는다
        if not (self._paused_work in ("calibrate", "mark")
                or self.sequencer.state is SequencerState.PAUSED):
            return False
        return self.pause_settled() and self.pause_holds_position()

    # ------------------------------------------------------------ 요청 처리
    def handle_request(self, action: str, content: dict,
                       timestamp: float | None = None) -> None:
        """요청 하나를 처리한다. timestamp 는 브릿지가 보낸 시각(UTC ms, 없으면 None)."""
        req_id = str(content.get("req_id", "")).strip()
        if not req_id:
            self.activity.emit(f"ERUT {action} 요청을 거절했습니다 — 요청 번호가 없습니다.")
            self.client.publish_res("", action, 400,
                                    make_error(E.BAD_REQUEST, detail="req_id 가 없습니다"))
            return

        # 재전송이면 다시 실행하지 않고 이전 응답만 되풀이한다(브릿지는 응답이
        # 없으면 같은 요청을 몇 초 간격으로 다시 보낸다). mark_next 는 마킹
        # 요청의 req_id 를 그대로 싣고 점마다 오므로 점까지 본다.
        key = f"{action}:{req_id}"
        if action == "mark_next":
            key = f"{key}#{content.get('point_id', '')}"
        body = json.dumps(content, sort_keys=True, ensure_ascii=False, default=str)
        if self._is_retransmission(key, req_id, body):
            status, error, extra, _body, _at = self._handled[key]
            self.client.publish_res(req_id, action, status, error, **extra)
            self.activity.emit(f"ERUT {action} 요청을 다시 받았습니다 — 앞 답을 다시 보냅니다.")
            return
        if self._handled.pop(key, None) is not None:
            self.activity.emit(
                f"ERUT {action} 요청을 새 요청으로 처리합니다"
                " — 내용이 다르거나 앞 작업이 이미 끝났습니다.")
        self._request_body = body

        handler = getattr(self, f"_do_{action}", None)
        if handler is None:
            # 모르는 동작은 못 본 척하지 말고 거절한다 — 무시하면 브릿지가 세 번
            # 다시 보낸 뒤 통신 오류로 본다. 501 은 다시 보내지 않는다(탭5).
            self._refuse(req_id, action, E.NOT_IMPLEMENTED, f"모르는 동작: {action}",
                         key=key)
            return
        if self._expired(req_id, action, timestamp):
            return
        # 시스템 모드가 자동이 아니면 query 와 **세우는 명령**(pause · abort — 2026-12-22, 모드를 모를 때도 로봇은
        # 세울 수 있어야 한다) 말고는 받지 않는다(2026-12-03). 일을 시작하는 네 요청은 요청
        # 자체 검사(400 · 501) 뒤 상태 검사에서 본다(R-17) — 여기서는 나머지(resume · home ·
        # reset · mark_next …)를 막는다.
        if action not in MODE_FREE_ACTIONS + MODE_CHECKED_IN_STATE and self._refuse_by_mode(req_id, action, key):
            self.refresh_status()
            return
        handler(req_id, content)
        self.refresh_status()

    def _expired(self, req_id: str, action: str, timestamp: float | None) -> bool:
        """일 요청이 보낸 시각보다 10초 넘게 늦게 왔으면 400 E6005 로 거절한다.

        브릿지는 1초 간격으로 세 번 보내 보고 포기하므로 10초 넘게 늦은 요청은
        아무도 기다리지 않는다 — 실행하면 기록에 없는 검사가 된다(탭2 34행).
        세우는 명령(pause · abort · reset · query)은 늦어도 실행한다. 보낸 시각이
        없는 요청은 받는다 — 현장에서 MQTT Explorer 로 손으로 보내 시험한다.
        """
        if action not in _WORK_ACTIONS or timestamp is None:
            return False
        late_s = time.time() - float(timestamp) / 1000.0
        if late_s <= REQUEST_EXPIRY_S:
            return False
        self.activity.emit(
            f"ERUT {action}: 보낸 지 {late_s:.0f}초 지난 요청이라 실행하지 않습니다(E6005).")
        self._refuse(req_id, action, E.REQUEST_EXPIRED,
                     f"보낸 지 {late_s:.1f}초 지나 도착했습니다(한도 {REQUEST_EXPIRY_S:g}초)")
        return True

    #: 같은 req_id·같은 내용이 이 시간 안에 다시 오면 재전송으로 본다 [s].
    RETRANSMIT_WINDOW_S = 30.0

    def _is_retransmission(self, key: str, req_id: str, body: str) -> bool:
        """재전송인가 — 다시 실행하면 안 되는 같은 요청인가.

        받아들인 요청만 기억한다(거절은 안 남긴다 — 조건이 풀린 뒤 같은
        req_id 로 다시 보내면 다시 따져야 한다. 예: calibrate 전에 428 을 받은
        prepare 를 캘리브레이션 뒤에 그대로 다시 보낸 경우). 그리고 내용이
        같고, 받은 지 RETRANSMIT_WINDOW_S 안이거나 그 요청이 시작한 일이 아직
        돌고 있을 때만 재전송이다. 작업을 정지한 뒤 같은 req_id 로 다시 보낸
        calibrate·prepare 는 새 요청이다.
        """
        seen = self._handled.get(key)
        if seen is None or seen[3] != body:
            return False
        recent = time.monotonic() - seen[4] <= self.RETRANSMIT_WINDOW_S
        return recent or self._work_in_progress(req_id)

    def _work_in_progress(self, req_id: str) -> bool:
        """이 req_id 가 시작한 일이 아직 끝나지 않았는가."""
        return req_id in {r for r in (
            getattr(self, "_calibrate_req_id", ""), getattr(self, "_prepare_req_id", ""),
            getattr(self, "_start_req_id", ""), getattr(self, "_mark_req_id", ""),
            getattr(self, "_home_req_id", ""), getattr(self, "_init_req_id", "")) if r}

    def _reply(self, key: str, req_id: str, action: str, status: int,
               error: dict | None = None, **extra) -> None:
        if status < 300:
            self._handled[key] = (status, error, extra, self._request_body,
                                  time.monotonic())
        self.client.publish_res(req_id, action, status, error, **extra)

    def _answer(self, req_id: str, action: str, status: int,
                error: dict | None = None, **extra) -> None:
        self._reply(f"{action}:{req_id}", req_id, action, status, error, **extra)

    def _refuse(self, req_id: str, action: str, code: str, detail: str = "",
                key: str = "", **fields) -> None:
        """표준 번호로 거절한다 — status_code 는 번호가 정한다(탭5 145행~)."""
        self._reply(key or f"{action}:{req_id}", req_id, action, E.STATUS[code],
                    make_error(code, detail=detail or None, **fields))

    def _refuse_by_state(self, req_id: str, action: str) -> bool:
        """지금 상태로 받을 수 없는 일이면 거절하고 True (탭9).

        받는 때는 idle · ready 뿐이다. 장애가 걸려 있으면 409 E6103, 다른 일을
        하는 중이면 409 E6101 — 하던 일을 스스로 그만두지 않는다.
        """
        activity = self.activity_state()
        if activity in ("error", "estop"):
            self._refuse(req_id, action, E.FAULT_ACTIVE,
                         f"걸린 장애: {', '.join(self._errors) or activity}")
            return True
        if activity not in ("idle", "ready"):
            self._refuse(req_id, action, E.BUSY, f"지금 {activity}")
            return True
        if activity == "idle" and self.robot_busy():
            # 펜던트에서 직접 튼 태스크 등 — RCS 가 모르는 동작 중이다.
            self._refuse(req_id, action, E.BUSY, "로봇이 다른 동작 중입니다")
            return True
        return self._refuse_by_mode(req_id, action)

    def _refuse_by_mode(self, req_id: str, action: str, key: str = "") -> bool:
        """차량 PLC 시스템 모드가 자동이 아니면(모를 때도) 409 E6101 BUSY 로 거절하고 True (2026-12-03).

        수동(코봇 · 차량) 모드는 사람이 장비를 직접 다루는 중이다 — 펜던트로 로봇을 직접 돌릴 때와 같은
        E6101 이다(E6103 FAULT_ACTIVE 는 브릿지가 리셋하라는 뜻으로 받는다). 자동으로 바꾸면 다시 받는다.
        """
        why = self.system_mode_blocker()
        if not why:
            return False
        self._refuse(req_id, action, E.BUSY, why, key=key)
        self.activity.emit(f"ERUT {action} 거절(E6101) — {why}")
        return True

    def low_battery(self) -> tuple[int, int] | None:
        """배터리가 기준보다 낮으면 (지금 %, 기준 %), 아니면 None — 기준 0 · 배터리 모름이면 None."""
        try:
            need = int(self.battery_min_pct() or 0)
        except (TypeError, ValueError):
            need = 0
        battery = self.battery_state().get("battery")
        if need <= 0 or battery is None or int(battery) >= need:
            return None
        return int(battery), need

    def _refuse_low_battery(self, req_id: str, action: str) -> bool:
        """배터리가 기준보다 낮으면 409 E5001 LOW_BATTERY 로 거절하고 True (if-0.14 예시 그대로).

        content 에 battery · required 를 싣는다: {"battery": 18, "required": 30, "error": {"code": "E5001",
        "name": "LOW_BATTERY", "detail": "배터리 18% - 30% 이상 필요"}}. 새 일만 막는다 — 멈춤 · 홈 · 리셋 ·
        재개 · 중단은 받는다. 상태 검사(E6101 · E6103) 뒤, 원점 검사(E6104) 앞에 부른다.
        """
        low = self.low_battery()
        if low is None:
            return False
        battery, need = low
        detail = f"배터리 {battery}% - {need}% 이상 필요"
        self._reply(f"{action}:{req_id}", req_id, action, E.STATUS[E.LOW_BATTERY],
                    make_error(E.LOW_BATTERY, detail=detail), battery=battery, required=need)
        self.activity.emit(f"ERUT {action} 거절(E5001) — {detail}. 차량 설정 「배터리 최소」가 기준입니다.")
        return True

    def _needs_calibration(self, req_id: str, action: str, geometry: dict | None = None) -> bool:
        """지금 원점으로 이 요청을 할 수 없으면 409 E6104 로 거절하고 True (탭4 D-4).

        원점이 없거나(calibrated=false), 요청의 모재 모양 · 지름이 원점을 잡을 때와 다를 때다
        (if-0.10 탭11 Q-32 · if-0.13). 장비는 스스로 원점을 다시 잡지 않는다 — 브릿지가
        이번 geometry 로 calibrate 를 보낸다. geometry 가 없는 요청은 견주지 않는다.
        요청 자체 검사(400 · 501) 뒤, 둘레 범위 같은 원점 기준 검사 앞에 부른다(R-17).
        """
        if not self._calibrated:
            self._refuse(req_id, action, E.CALIBRATION_REQUIRED, "원점을 먼저 잡아야 합니다")
            self.activity.emit(
                f"ERUT {action} 거절 — 캘리브레이션이 무효합니다(E6104). 재캘리브레이션이 필요합니다.")
            return True
        mismatch = self._origin_mismatch(geometry)
        if not mismatch:
            return False
        self._refuse(req_id, action, E.CALIBRATION_REQUIRED, mismatch)
        self.activity.emit(f"ERUT {action} 거절(E6104) — {mismatch}. 원점을 다시 잡아야 합니다.")
        return True

    def _origin_mismatch(self, geometry: dict | None) -> str:
        """요청의 모재 모양 · 지름이 원점을 잡을 때와 다르면 그 설명. 같거나 geometry 가 없으면 ""."""
        if not geometry:
            return ""
        origin_shape = self._calibrated_geometry.get("shape")
        if origin_shape and geometry["shape"] != origin_shape:
            return (f"모재 모양 {SHAPE_NAMES.get(geometry['shape'], geometry['shape'])} 이(가) 원점을 잡을 때의 "
                    f"{SHAPE_NAMES.get(origin_shape, origin_shape)} 와 다릅니다")
        diameter = float(geometry["diameter"])
        origin = float(self._calibrated_geometry.get("diameter") or 0.0)
        if diameter <= 0 or origin <= 0:
            return ""
        if abs(diameter - origin) <= ORIGIN_DIAMETER_TOLERANCE_MM:
            # 상단면은 두께가 달라지면 x 의 둘레 π × (diameter − thickness) 가 달라진다.
            thickness = float(geometry.get("thickness") or 0.0)
            before = float(self._calibrated_geometry.get("thickness") or 0.0)
            if (geometry["shape"] == SHAPE_CYLINDER_TOP and before > 0
                    and abs(thickness - before) > ORIGIN_DIAMETER_TOLERANCE_MM):
                return f"벽 두께 {thickness:g} mm 가 원점을 잡을 때의 {before:g} mm 와 다릅니다"
            return ""
        return (f"모재 지름 {diameter:g} mm 가 원점을 잡을 때의 {origin:g} mm 와 다릅니다"
                f"(허용 ±{ORIGIN_DIAMETER_TOLERANCE_MM:g} mm)")

    def _drop_prepared(self) -> None:
        """준비해 둔 구간을 버린다(ready 에서 새 요청이 왔을 때 — 탭9)."""
        if not (self._at_origin or self._prepare_req_id or self._prepared):
            return
        self._at_origin = False
        self._prepared = False
        self._prepare_req_id = ""
        self._ready_sent = False
        self.activity.emit("준비해 둔 구간을 버리고 새 요청을 받습니다.")
        self.job_dropped.emit()

    def invalidate_calibration(self, reason: str = "", cause: str | None = CAUSE_AWAY_FROM_ORIGIN) -> None:
        """좌표계를 무효로 돌린다 (탭2 중요사항 23행).

        자리를 벗어나거나 옮겨져 좌표계를 더는 믿을 수 없으면 calibrated=false
        로 바꾸고, **그 순간** E1003 CALIBRATION_LOST 를 낸다 — query 로 물어봐야만
        알면 그 사이 다음 구역까지 엉뚱한 좌표로 검사하고 정상 완료로 끝난다.
        """
        if not self._calibrated:
            return
        self._calibrated = False
        note = f" — {reason}" if reason else ""
        self.activity.emit(f"캘리브레이션을 무효로 표시했습니다{note}.")
        code, name = E_CALIBRATION_LOST
        # recovery 는 장비가 정한다(if-0.18) — RCS 는 차량이 QR 앞에 다시 놓였는지 알 수 없어 reset_required 다.
        # E1003 이 풀려도 calibrated 는 false — 원점은 calibrate 200 으로만 돌아온다.
        fields = {"code": code, "name": name, "level": "stop",
                  "recovery": "reset_required", "detail": reason or None}
        if cause:
            fields["cause"] = cause
        self.raise_error(fields)
        self.refresh_info()          # 지름이 무효 — area_limit 을 뺀다

    # ---- query --------------------------------------------------------------
    def _do_query(self, req_id: str, content: dict) -> None:
        extra: dict[str, Any] = {
            "activity": self.activity_state(),
            "resumable": self._resumable(),
            "calibrated": self._calibrated,
            # ERUT 는 이동 명령 직전에 이 칸으로 판단한다(evt/home 보다 기준).
            "home": self.home_state(),
        }
        if self._job_active() and self._job_id:
            extra["job_id"] = self._job_id
            extra["progress"] = self._progress
        if self._errors:
            # 항목은 evt/error 의 error 와 같은 칸이다 — cleared 만 없다(탭5 72행).
            extra["errors"] = [dict(e) for e in self._errors.values()]
        if self._last_job:
            extra["last_job"] = dict(self._last_job)
        # battery · charging — 차량이 알려 줄 때만(2026-11-17).
        extra.update(self.battery_state())
        # query 는 재실행 금지 대상이 아니라 기록하지 않는다(늘 지금 상태로 답한다).
        self.client.publish_res(req_id, "query", 200, **extra)

    # ---- calibrate ----------------------------------------------------------
    def _do_calibrate(self, req_id: str, content: dict) -> None:
        """모재 기준 좌표계 수립 (탭1 · 탭3 ②) — **차량(AGV) 캘리브레이션**이다.

        geometry(모재 모양 · 크기, if-0.13 필수)를 받아 좌표계(맵)를 잡는다. 원통은 차량이
        원통 · 곡판 모두 영점(x 0)의 QR 마커에 정렬만 한다(모재 한 바퀴는 작업자가 수동으로 — Q-56).
        검사 시작 전 1회, 자리를 옮겼다 돌아왔을 때 다시 한다.
        로봇의 3점 측정은 여기가 아니라 구간 검사(start) 안에서 한다. 차량이 움직이므로
        로봇은 홈(이동 안전 자세)에 있어야 한다. 검사 순서는 400 → 501 → 409(R-17).
        """
        geometry, code, reason = self._read_geometry(content, required=True)
        if code:
            self._refuse(req_id, "calibrate", code, reason)
            return
        if self._refuse_by_state(req_id, "calibrate"):
            return
        if self._refuse_low_battery(req_id, "calibrate"):
            return
        self._drop_prepared()
        self._calibrate_req_id = req_id
        self._calibrate_target = dict(geometry)
        self._erut_geometry = dict(geometry)
        self._calibrated = False
        self._answer(req_id, "calibrate", 202)
        self.activity.emit(f"ERUT 캘리브레이션 — {describe_geometry(geometry)} — " + (
            "차량이 영점(x 0)의 QR 마커에 정렬합니다."))
        self._take_mount_height(geometry)
        self.calibration_requested.emit(dict(geometry))

    def begin_local_calibration(self) -> None:
        """RCS 「정렬 시작」 — ERUT 에는 calibrating 으로 보이고, 끝날 때까지 이동 명령을 409 로 받지 않는다.

        ERUT 가 시킨 일이 아니라 evt/complete 는 내지 않고, ERUT 의 원점(calibrated)도 바꾸지 않는다.
        """
        self._local_calibration = True
        self.refresh_status()

    def end_local_calibration(self) -> None:
        if self._local_calibration:
            self._local_calibration = False
            self.refresh_status()

    @property
    def local_calibrating(self) -> bool:
        return self._local_calibration

    def pause_calibration_locally(self) -> bool:
        """RCS 「일시정지」로 ERUT 캘리브레이션 주행을 세웠다 — ERUT 에는 paused 로 보인다.

        ERUT pause 와 같은 상태라 ERUT 의 resume 로도, RCS 「재개」로도 잇는다(2026-11-12).
        """
        if self._calibrate_req_id and not self._paused_work:
            self._paused_work = "calibrate"
            self.refresh_status()
            return True
        return False

    def resume_calibration_locally(self) -> bool:
        if self._paused_work == "calibrate":
            self._paused_work = ""
            self.refresh_status()
            return True
        return False

    def pause_mark_locally(self) -> bool:
        """RCS 가 ERUT 마킹을 세웠다(「일시정지」 · 차량 수동 전환 · 접근 감지) — ERUT 에는 paused 로 보인다.

        ERUT pause 와 같은 상태라 ERUT resume 로도, RCS 「재개」로도 잇는다. 예전에는 RCS 만 세우고 ERUT 에는
        marking 으로 남아 resume 이 409 로 거절됐다(2026-12-22).
        """
        if self._mark_req_id and not self._paused_work:
            self._paused_work = "mark"
            self.refresh_status()
            return True
        return False

    def resume_mark_locally(self) -> bool:
        if self._paused_work == "mark":
            self._paused_work = ""
            self.refresh_status()
            return True
        return False

    @property
    def calibration_paused(self) -> bool:
        return self._paused_work == "calibrate"

    def finish_calibration(self, ok: bool, error_mm: float = 0.0,
                           detail: str = "", total_length_mm: float | None = None) -> None:
        """3점 측정이 끝났다. 결과를 evt/complete 로 낸다 (탭3 8번).

        실패해도 반드시 발행한다 — 안 내면 브릿지가 영영 기다린다(탭2 8행).
        """
        req_id, self._calibrate_req_id = self._calibrate_req_id, ""
        self._paused_work = ""
        if not req_id:
            return
        if not ok:
            code, name = E_CALIBRATION_FAILED
            self.client.publish_event(
                "complete", req_id, "calibrate", 500,
                self._fault_error() or make_error(code, name, detail, cause=calibration_cause(detail)))
            self._record_last(req_id, "calibrate", 500)
            self.activity.emit(f"ERUT 캘리브레이션 실패를 알렸습니다 — {detail}")
            self.refresh_status()
            return
        self._calibrated = True
        self._calibrated_geometry = dict(self._calibrate_target)
        extra: dict[str, Any] = {
            # 좌표계의 원점이므로 그 자신은 (0, 0) 이다(탭5 x·y 정의).
            "origin": {"x": 0, "y": 0},
            "calibration_error_mm": round(float(error_mm), 2),
        }
        total = total_length_mm if total_length_mm is not None else self.total_length_mm()
        if total:
            extra["total_length_mm"] = int(round(total))
        self.client.publish_event("complete", req_id, "calibrate", **extra)
        self._record_last(req_id, "calibrate", 200)
        note = f" ({detail})" if detail else ""
        self.activity.emit(
            f"ERUT 캘리브레이션 완료 — 오차 {error_mm:.2f} mm{note}")
        # 지름을 알게 됐다 — 한 구간 최대 가로를 자기소개에 실어 다시 보낸다.
        self.refresh_info()
        self.refresh_status()

    # ---- plan_info ----------------------------------------------------------
    def _do_plan_info(self, req_id: str, content: dict) -> None:
        """모재 크기와 구역 배치(if-0.21 Q-92) — 화면 표시에만 쓴다. 움직이지 않고 원점 · 검사 대상도 안 바꾼다.

        무엇을 하는 중이든 받는다. 빈 목록이면 지운다. 거절하면 앞의 목록을 그대로 둔다. 구역이 많으면 90 KB 라
        재전송 확인용으로 내용을 기억하지 않는다 — 같은 것을 다시 받아도 결과가 같다.
        """
        zones, reason = read_zones(content.get("zones"))
        code, geometry = "", None
        plan_id = str(content.get("plan_id") or "").strip()
        if not plan_id:
            reason = "plan_id 가 없습니다"
        elif not reason and zones:
            if not str(content.get("surface") or "").strip():
                reason = "surface 가 없습니다"
            else:
                geometry, code, reason = self._read_geometry(content, required=True)
        if code or reason:
            self._refuse(req_id, "plan_info", code or E.BAD_REQUEST, reason)
            return
        self.client.publish_res(req_id, "plan_info", 200)
        before, self.zone_plan = self.zone_plan, ZonePlan(plan_id, geometry, zones) if zones else None
        if self.zone_plan == before:
            return
        if self.zone_plan is None:
            self.activity.emit("ERUT 구역 배치를 지웠습니다.")
        else:
            self.activity.emit(f"ERUT 구역 배치를 받았습니다 — 구역 {len(zones)}개 "
                               f"({self.zone_plan.columns}열 × {self.zone_plan.rows}층)")
        self.zone_plan_changed.emit()

    # ---- prepare ------------------------------------------------------------
    def _do_prepare(self, req_id: str, content: dict) -> None:
        """구간 검사 준비 (탭1 7행) — **작업 값을 확인해 두기만 한다**(2026-10-14).

        캘리브레이션을 마친 장비는 QR 영점에 서 있다. prepare 에서는 아무것도
        움직이지 않는다 — area · scan 값과 좌표계 · 크기 한계를 확인해 보관하고
        바로 evt/ready 를 낸다(activity ready). start 를 받으면 그때 차량 이동 →
        아웃트리거 고정 → 리프트 → 로봇 순으로 간다.
        """
        self._restore_erut_target()
        parsed = self._parsed_plan(req_id, "prepare", content)
        if parsed is None:
            return
        plan, geometry = parsed
        if self._refuse_done_job(req_id, "prepare", content):
            return
        if self._refuse_by_state(req_id, "prepare"):
            return
        if self._refuse_low_battery(req_id, "prepare"):
            return
        # 요청 자체 검사(400 · 501) 뒤, 둘레 범위 · 구역 한계 같은 원점 기준 검사 앞(R-17).
        if self._needs_calibration(req_id, "prepare", geometry):
            return
        if not self._fits_origin(req_id, "prepare", plan, geometry):
            return
        self._drop_prepared()
        self._begin_job(content, plan, geometry)
        self._prepare_req_id = req_id
        self._prepared = True
        self._answer(req_id, "prepare", 202)
        self.client.publish_event("ready", req_id, "prepare", job_id=self._job_id)
        self._ready_sent = True
        self.activity.emit(
            f"ERUT 검사 준비 ({self._job_id}) — 구역 x {plan.origin_x:.0f}~"
            f"{plan.origin_x + plan.cell_width:.0f} · y {plan.origin_y:.0f}~"
            f"{plan.origin_y + plan.cell_height:.0f} mm 를 확인했습니다. start 를 받으면 차량부터 움직입니다.")

    # ---- start --------------------------------------------------------------
    def _do_start(self, req_id: str, content: dict) -> None:
        """구간 검사 실행 (탭1 8행). 매번 그 구간의 좌표·스캔 값 전체가 온다.

        차량 이동 → 아웃트리거 고정 → 리프트 → 로봇(3점 측정 → 적심 → 스캔)을
        한 번에 한다. 준비해 둔 **같은 구간**이면 start 의 값으로 이어 가고(값이
        없으면 준비해 둔 값), 다른 구간이면(앞 구역 완료를 못 받은 채 다음 구역이
        온 경우 등) 준비를 버리고 새로 돈다 — 다른 구역 이름으로 검사하지 않게.
        prepare 없이 온 start 도 같다(「prepare 가 없으면 query 다음에 바로 start」).
        """
        self._restore_erut_target()
        job_id = str(content.get("job_id", "")).strip()
        if self._refuse_done_job(req_id, "start", content):
            return
        same = self._prepared and (not job_id or job_id == self._job_id)
        reuse = same and not content.get("area")
        geometry = None
        if reuse:
            plan = self._plan
        else:
            parsed = self._parsed_plan(req_id, "start", content)
            if parsed is None:
                return
            plan, geometry = parsed
        if self._refuse_by_state(req_id, "start"):
            return
        if self._refuse_low_battery(req_id, "start"):
            return
        if self._needs_calibration(req_id, "start", geometry):
            return
        if not reuse and not self._fits_origin(req_id, "start", plan, geometry):
            return
        if same:
            self._plan = plan
            self.zone_id = zone_id_of(content.get("zone_id")) or self.zone_id
            self._apply_speed(content)
            self._take_holder(content)
            self._take_target(geometry)
            self._take_mount_height(geometry)
            self._prepared = False
        else:
            self._drop_prepared()
            self._begin_job(content, plan, geometry)
        self._start_req_id = req_id
        self._started_at = time.time()
        self._progress = 0
        self._moved_mm = 0
        # 접촉 방식은 이 구역 내내 같다 — 지금 설정(논센서 태스크면 none)을 붙잡아 둔다(if-0.16 Q-60).
        self._zone_contact_mode = "none" if str(self.contact_mode() or "").strip() == "none" else "contact"
        if self._zone_contact_mode == "none":
            # 비접촉 구역만 싣는다 — 붙여 검사하는 구역은 칸을 뺀다(없으면 contact).
            self._answer(req_id, "start", 202, contact_mode="none")
            self.activity.emit("논센서 작업 — 이 구역은 탐촉자를 붙이지 않고 스캔합니다(물 분사 없음).")
        else:
            self._answer(req_id, "start", 202)
        self.activity.emit(f"ERUT 구간 검사 시작 ({self._job_id}) — 차량 이동부터")
        self.job_requested.emit(plan, False)

    #: 기억해 두는 끝낸 job_id 수 — 넘으면 오래된 것부터 잊는다.
    DONE_JOB_MEMORY = 500

    def _remember_done_job(self, job_id: str) -> None:
        if not job_id:
            return
        self._done_job_ids.pop(job_id, None)
        self._done_job_ids[job_id] = None
        while len(self._done_job_ids) > self.DONE_JOB_MEMORY:
            self._done_job_ids.pop(next(iter(self._done_job_ids)))

    def _refuse_done_job(self, req_id: str, action: str, content: dict) -> bool:
        """이미 검사를 마친 job_id 면 400 E6001 로 거절하고 True (2026-12-17).

        job_id 하나 = 구역 하나다. 끝낸 job_id 로 다시 오면(좌표가 같든 다르든) 브릿지가 같은 요청을 거듭 보낸
        것으로 보고 움직이지 않는다 — 같은 구역을 다시 검사하려면 새 job_id 로 보낸다. 실패 · 중단으로 끝난
        job_id 는 기억하지 않는다(브릿지가 같은 job_id 로 다시 시작할 수 있다).
        """
        job_id = str(content.get("job_id", "")).strip()
        if not job_id or job_id not in self._done_job_ids:
            return False
        self._refuse(req_id, action, E.BAD_REQUEST,
                     f"이미 검사를 마친 job_id 입니다({job_id}) — 같은 구역을 다시 하려면 새 job_id 로 보내세요")
        self.activity.emit(f"ERUT {action} 거절 — 이미 끝낸 작업({job_id})이 다시 왔습니다. 차량은 움직이지 않습니다.")
        return True

    def _begin_job(self, content: dict, plan: GridPlan, geometry: dict | None = None) -> None:
        self._job_id = str(content.get("job_id", "")).strip()
        self.zone_id = zone_id_of(content.get("zone_id"))
        self._plan = plan
        self._progress = 0
        self._moved_mm = 0
        self._contact = None           # 새 구역 — 접촉 상태는 모름에서 시작
        self._apply_speed(content)
        self._take_holder(content)
        # 모재 모양 · 크기를 RCS 에 남긴다 — RCS 「검사 시작」도 마지막으로 받은 모재로 돈다.
        self._take_target(geometry)
        self._take_mount_height(geometry)

    def _take_target(self, geometry: dict | None) -> None:
        if geometry:
            self._erut_geometry = dict(geometry)
            self.target_reported.emit(dict(geometry))

    def _restore_erut_target(self) -> None:
        """ERUT 명령이 왔다 — 속도 · 구역 한계를 셈하기 전에 검사 대상을 마지막 ERUT 모재로 되돌린다."""
        if self._erut_geometry:
            self.target_restore_requested.emit(dict(self._erut_geometry))

    def _take_mount_height(self, geometry: dict | None) -> None:
        """받아들인 요청의 거치 높이(geometry.mount_height)를 RCS 에 넘긴다(if-0.16 Q-61).

        geometry 가 있는데 칸이 없으면 0 이다(규격 「없으면 0」, 2026-12-14 사용자 결정). geometry 가 통째로 없는
        요청(준비해 둔 구역의 start 등)은 넘기지 않는다 — 마지막으로 받은 값(calibrate 는 늘 geometry 가 있다).
        원점(QR)은 둘레 방향 기준이라 이 값만 바뀌어도 원점을 다시 잡지 않는다(E6104 없음).
        """
        if geometry:
            self.mount_height_reported.emit(float(geometry.get("mount_height", 0.0)))

    def _parsed_plan(self, req_id: str, action: str,
                     content: dict) -> tuple[GridPlan, dict | None] | None:
        """요청 자체 검사 — (구간, geometry 또는 None). 거절했으면 None.

        원점과 무관하게 요청만 보고 알 수 있는 잘못을 본다(R-17): area · scan.overlap ·
        surface · speed · holder · geometry · 모재 밖 구역은 400 E6001, 그 뒤 모르는 모양은
        501 E6501. 원점에 기대는 검사(둘레 범위 · 구역 한계)는 원점 판정(E6104) 뒤에
        `_fits_origin` 이 한다. geometry 가 통째로 없으면 받는다(견주지 않는다 — if-0.13).
        """
        scan = content.get("scan")
        with_lines = isinstance(scan, dict) and "lines" in scan
        if with_lines:
            blocker = self.scan_lines_blocker()
            if blocker:
                # 줄 목록을 못 하는 로봇 태스크다 — 줄 간격이 없다는 400 보다 이 답이 맞다.
                self._refuse(req_id, action, E.NOT_IMPLEMENTED, blocker)
                return None
        plan, reason = self._read_plan(content)
        if plan is None:
            self._refuse(req_id, action, E.BAD_REQUEST, reason)
            return None
        cannot = ""
        if with_lines:
            lines = read_scan_lines(scan, (plan.origin_x, plan.origin_y, plan.origin_x + plan.cell_width,
                                           plan.origin_y + plan.cell_height))
            if lines.reason:
                self._refuse(req_id, action, E.BAD_REQUEST, lines.reason, **lines.fields)
                return None
            cannot = lines.unsupported             # 값은 맞지만 못 하는 줄 — 400 을 다 본 뒤 501
            plan = replace(plan, line_heights=lines.heights)
        surface = str(content.get("surface", "")).strip()
        raw = content.get("geometry")
        # geometry 가 없으면 원점을 잡을 때의 모재다.
        shape = raw.get("shape") if isinstance(raw, dict) else self._calibrated_geometry.get("shape")
        top_face = shape == SHAPE_CYLINDER_TOP
        surfaces = TOP_SURFACES if top_face else SURFACES
        if surface and surface not in surfaces:
            self._refuse(req_id, action, E.BAD_REQUEST,
                         f"합의하지 않은 surface: {surface} (지원: {', '.join(surfaces)})")
            return None
        _percent, reason, fields = self._read_speed(content.get("scan") or {}, self._request_diameter(content))
        if reason:
            self._refuse(req_id, action, E.BAD_REQUEST, reason, **fields)
            return None
        _channels, reason = self._read_holder(content)
        if reason:
            self._refuse(req_id, action, E.BAD_REQUEST, reason)
            return None
        geometry, code, reason = self._read_geometry(content, required=False)
        if code == E.BAD_REQUEST:
            self._refuse(req_id, action, code, reason)
            return None
        reason = below_material(plan)
        if reason:
            self._refuse(req_id, action, E.BAD_REQUEST, reason)
            return None
        if top_face:
            thickness = float((geometry or self._calibrated_geometry).get("thickness")
                              or (raw or {}).get("thickness") or 0.0)
            y1 = plan.origin_y + plan.cell_height
            if y1 > thickness + 1e-6:
                self._refuse(req_id, action, E.BAD_REQUEST,
                             f"구역 y {plan.origin_y:g}~{y1:g} mm 가 상단면 폭(벽 두께) 0~{thickness:g} mm 를 넘습니다")
                return None
            if with_lines and not cannot:
                cannot = "원통 상단면은 한 줄로만 검사합니다 — scan.lines 는 받지 않습니다"
        if geometry is not None:
            self._note_outside_material(action, plan, geometry)
        if code or cannot:
            self._refuse(req_id, action, code or E.NOT_IMPLEMENTED, reason if code else cannot)
            return None
        return plan, geometry

    def _note_outside_material(self, action: str, plan: GridPlan, geometry: dict) -> None:
        """모재 밖 구역 — 거절하지 않고 알린다(ERUT 계획이 먼저, 2026-11-26)."""
        note = outside_material(plan, geometry)
        if note:
            self.activity.emit(f"ERUT {action}: {note} — ERUT 계획대로 합니다"
                               "(로봇 · 리프트가 닿는지는 따로 봅니다).")

    def _read_geometry(self, content: dict, required: bool) -> tuple[dict | None, str, str]:
        """content.geometry → (geometry, 거절 번호, 까닭). 받을 수 있으면 번호가 "".

        if-0.13 묶음 {shape, diameter, height, width}. 400 E6001: 묶음이 객체가 아님 ·
        calibrate 에 없음 · shape 가 글자가 아님 · diameter · height 가 0 이하 · 곡판에 width 가
        없거나 0 초과 π × diameter 미만이 아님. 400 을 다 본 뒤 shapes 에 없는 모양은
        501 E6501 — 이때 geometry 는 돌려주지 않는다. 원통의 width 는 읽지 않는다.
        """
        raw = content.get("geometry")
        if raw is None:
            if required:
                return None, E.BAD_REQUEST, ("geometry(모재 모양 · 크기)가 없습니다 — "
                                             "원점을 잡을 기준을 모릅니다")
            return None, "", ""
        if not isinstance(raw, dict):
            return None, E.BAD_REQUEST, "geometry 는 객체여야 합니다"
        shape = raw.get("shape")
        if not isinstance(shape, str) or not shape.strip():
            return None, E.BAD_REQUEST, "geometry.shape 가 없습니다"
        shape = shape.strip()
        if shape == SHAPE_FLAT:
            # 평판에는 지름이 없다 — 지름이 없다는 400 보다 못 하는 모양이라는 답이 맞다. 다른 칸은 보지 않는다.
            return None, E.NOT_IMPLEMENTED, (f"평판({shape})은 세움 · 눕힘 모두 아직 받지 않습니다 "
                                             f"(지원: {', '.join(SHAPES)})")
        diameter, height = _number(raw.get("diameter")), _number(raw.get("height"))
        if diameter is None or diameter <= 0:
            return None, E.BAD_REQUEST, "geometry.diameter 는 0 보다 큰 수여야 합니다"
        if height is None or height <= 0:
            return None, E.BAD_REQUEST, "geometry.height 는 0 보다 큰 수여야 합니다"
        geometry: dict[str, Any] = {"shape": shape, "diameter": diameter, "height": height}
        if raw.get("mount_height") is not None:
            # 거치 높이(if-0.16) — 선택, 0 이상. 바닥에서 모재를 받친 지그 윗면까지(지그가 여럿이면 가장 높은 값).
            mount = _number(raw.get("mount_height"))
            if mount is None or mount < 0:
                return None, E.BAD_REQUEST, (f"geometry.mount_height 는 0 이상인 수여야 합니다 "
                                             f"(받은 값 {raw.get('mount_height')!r})")
            geometry["mount_height"] = mount
        if "thickness" in raw:
            # 벽 두께(if-0.20) — 원통 상단면(cylinder_top)의 폭. 측면 · 곡판은 쓰지 않지만 실었으면 0 초과여야 한다.
            thickness = _number(raw.get("thickness"))
            if thickness is None or thickness <= 0:
                return None, E.BAD_REQUEST, (f"geometry.thickness 는 0 보다 큰 수여야 합니다 "
                                             f"(받은 값 {raw.get('thickness')!r})")
            if shape == SHAPE_CYLINDER_TOP and not thickness < diameter / 2:
                return None, E.BAD_REQUEST, (f"원통 상단면 geometry.thickness 는 diameter / 2({diameter / 2:.0f} mm) "
                                             f"미만이어야 합니다 (받은 값 {raw.get('thickness')!r})")
            if shape == SHAPE_CYLINDER_TOP:
                geometry["thickness"] = thickness
        elif shape == SHAPE_CYLINDER_TOP:
            return None, E.BAD_REQUEST, "원통 상단면은 geometry.thickness(벽 두께)가 있어야 합니다"
        if shape == SHAPE_PLATE:
            width = _number(raw.get("width"))
            if width is None or not 0 < width < math.pi * diameter:
                return None, E.BAD_REQUEST, (
                    f"곡판 geometry.width 는 0 초과 π × diameter({math.pi * diameter:.0f} mm) "
                    f"미만이어야 합니다 (받은 값 {raw.get('width')!r})")
            geometry["width"] = width
        if shape == SHAPE_CYLINDER_TOP:
            blocker = self.top_face_blocker()
            if blocker:
                return None, E.NOT_IMPLEMENTED, f"원통 상단면({shape})을 받지 않습니다 — {blocker}"
        elif shape not in SHAPES:
            return None, E.NOT_IMPLEMENTED, (f"받지 않는 모재 모양: {shape} "
                                             f"(지원: {', '.join(SHAPES)})")
        return geometry, "", ""

    def _fits_origin(self, req_id: str, action: str, plan: GridPlan,
                     geometry: dict | None = None) -> bool:
        """원점(모재 둘레 · 지름)에 기대는 값 검사. 안 맞으면 400 + error 로 답하고 False."""
        if geometry is None and self._calibrated_geometry:
            # geometry 없이 온 요청 — 원점을 잡을 때의 모재로 본다(모재 밖은 알림만).
            self._note_outside_material(action, plan, self._calibrated_geometry)
        # 원통 이음매 (if-0.8 탭5 77행 · Q-25): start.x 는 0 이상 둘레 미만, 구역
        # 가로는 둘레 이하. end.x 는 둘레를 넘어도 된다 — 이음매를 지나 0 부터 감긴
        # 자리로 이어 훑는다(차량은 start.x 에 서고 팔이 이음매를 넘어 훑는다).
        circumference = self._circumference()
        if circumference > 0 and not (0 <= plan.origin_x < circumference
                                      and plan.cell_width <= circumference):
            self._refuse(req_id, action, E.BAD_REQUEST,
                         f"구역 x {plan.origin_x:.0f}~{plan.origin_x + plan.cell_width:.0f} mm"
                         f" — start.x 는 0 이상 둘레({circumference:.0f} mm) 미만,"
                         " 가로는 둘레 이하여야 합니다")
            return False
        # 로봇은 좌우 현 700 mm 넘게 못 움직인다(호 1000 mm 를 받아 왼쪽 끝 자세의
        # 역기구학이 안 풀려 멈춘 일이 있다 — 2026-10-02). 줄여서 하면 구간 일부를
        # 안 훑은 채 끝나므로 거절하고 최대값을 알려 준다.
        height_limit = float(self.max_area_height() or 0.0)
        if height_limit > 0 and plan.cell_height > height_limit:
            self.activity.emit(
                f"ERUT {action}: 구간 세로 {plan.cell_height:.0f} mm 는 한 구간 최대"
                f" {height_limit:.0f} mm 를 넘어 거절합니다.")
            self._refuse(req_id, action, E.AREA_HEIGHT,
                         f"구역 세로 {plan.cell_height:.0f} mm > 최대 {height_limit:.0f} mm",
                         max_height=int(height_limit))
            return False
        limit = float(self.max_area_width() or 0.0)
        if limit > 0 and plan.cell_width > limit:
            self.activity.emit(
                f"ERUT {action}: 구간 가로 {plan.cell_width:.0f} mm 는 로봇이 한 번에 훑을 수"
                f" 있는 최대 {limit:.0f} mm 를 넘어 거절합니다.")
            self._refuse(req_id, action, E.AREA_WIDTH,
                         f"구역 가로 {plan.cell_width:.0f} mm > 최대 {limit:.0f} mm",
                         max_width=int(limit))
            return False
        # 높이 위치 — 리프트 한계 높이 + 로봇 세로 작업 범위 안이어야 한다(2026-11-09).
        if geometry is None:
            # geometry 가 없는 요청 — 마지막으로 받은 거치 높이(스캔 시작 높이) 그대로.
            reason = self.zone_reach_blocker(plan.origin_y, plan.cell_height)
        else:
            # 받아들이면 스캔 시작 높이가 거치 높이(칸이 없으면 0)가 된다 — 그 높이로 닿는지 본다(아직 바꾸지 않는다).
            extra = {"geometry": geometry} if geometry["shape"] == SHAPE_CYLINDER_TOP else {}
            reason = self.zone_reach_blocker(plan.origin_y, plan.cell_height,
                                             start_mm=float(geometry.get("mount_height", 0.0)), **extra)
        if reason:
            self.activity.emit(f"ERUT {action}: {reason} — 거절합니다.")
            self._refuse(req_id, action, E.AREA_HEIGHT, reason)
            return False
        return True

    # ---- 원점 도착 ------------------------------------------------------------
    def notify_at_origin(self) -> None:
        """로봇이 3점 측정을 마치고 시작점에 붙어 섰다(레지스터 290 = 7).

        ERUT 구간 검사(start) 중이면, 붙은 사실은 evt/contact(attached)로 이미
        나간다(app.py 가 로봇 상태로 알린다). ERUT 는 그걸 보고 물을 켜므로
        CONTACT_LEAD_MS 뒤에 대기를 풀어 적심 → ㄹ자 스캔으로 넘어간다.
        ERUT 작업이 아니면 아무것도 안 한다(RCS 단독 작업은 app.py 가 스스로 푼다).
        """
        req_id = self._start_req_id
        if not req_id:
            return
        # 물은 3점 측정 왼쪽(원점)을 잰 뒤 물러설 때부터 켜 둔다(2026-12-17) — 이미 CONTACT_LEAD_MS 넘게 붙었다고 알렸으면 기다리지 않는다.
        since = getattr(self, "_contact_since", None)
        flowing_ms = (time.monotonic() - since) * 1000.0 if (self._contact and since is not None) else 0.0
        wait_ms = max(0, int(CONTACT_LEAD_MS - flowing_ms))
        if wait_ms:
            self.activity.emit(
                f"시작점에 붙었습니다 — 물 공급을 기다렸다가 {wait_ms / 1000:.1f}초 뒤 스캔을 시작합니다.")
        else:
            self.activity.emit("시작점에 붙었습니다 — 물이 이미 나오고 있어 바로 스캔을 시작합니다.")

        def release() -> None:
            # 그 사이 abort·장애로 작업이 바뀌었거나 일시정지했으면 풀지 않는다.
            # 일시정지 중이면 재개 뒤 로봇이 다시 원점 대기로 잡혀 새로 센다.
            if (self._start_req_id == req_id
                    and self.sequencer.state is not SequencerState.PAUSED):
                self.scan_go_requested.emit()

        self._after(wait_ms, release)

    def clear_at_origin(self) -> None:
        """로봇이 대기에서 풀렸다. 다음 도착까지 초기화한다."""
        self._at_origin = False

    # ---- 진행률 · 완료 -------------------------------------------------------
    def _position(self, robot: dict | None = None) -> tuple[dict, dict]:
        """(pos, location). pos 는 표준 칸(검사면 좌표 정수 mm), location 은 3S 확장.

        좌표 하나로는 모자라다 — 브릿지가 앞 구역 완료를 못 받은 채 다음 구역을
        보냈을 때, 어느 구역·어느 자리의 값인지 가를 수 있게 격자 이름·차량
        위치·리프트 높이·격자 안 로봇 위치를 같이 싣는다(모르는 칸은 무시된다).
        """
        motion = self.motion_state() or {}
        if robot is None:
            robot = self.position_state() or {}
        arc = float(robot.get("arc_mm") or 0.0)
        row = float(robot.get("row_mm") or 0.0)
        plan = self._plan
        ox, oy = (plan.origin_x, plan.origin_y) if plan else (0.0, 0.0)
        x = ox + arc
        moving_x = self.vehicle_surface_x()
        if moving_x is not None:
            # 구역 사이를 옮겨 가는 중 — 팔은 접혀 있어 위치가 그대로다. 차량 자리(모재 x)를 싣는다(if-0.18 Q-68).
            x, row = float(moving_x), 0.0
        circumference = self._circumference()
        if circumference > 0:
            # 이음매를 넘은 자리는 감긴 자리(0 이상 둘레 미만)로 낸다(탭10 32번).
            x %= circumference
        pos = {"x": int(round(x)), "y": int(round(oy + row))}
        location = {
            "cell": self._cell_label(),
            "vehicle_mm": int(round(float(motion.get("moved") or 0.0))),
            "lift_mm": int(round(float(motion.get("lift_height") or 0.0))),
            "robot": {"x": int(round(arc)), "y": int(round(row))},
        }
        return pos, location

    def _cell_label(self) -> str:
        """이 구역이 전체 격자에서 몇 열·몇 행인가 (1A, 2B …).

        ERUT 는 구역 하나씩 보내므로 시퀀서 안에서는 늘 1A 다. area 원점을
        구간 길이로 나눠 전체 격자에서의 자리를 센다(GridPlan.section_column).
        ERUT 가 구역 이름(zone_id, if-0.21)을 실었으면 그 이름이다 — 작은 끝 구역은 자리를 잘못 센다.
        """
        if self.zone_id:
            return self.zone_id
        plan = self._plan
        if plan is None:
            return self.sequencer.current_cell() if self.sequencer.plan else ""
        return cell_label(plan.section_column, plan.section_row)

    def _publish_progress(self) -> None:
        """구간 검사 중 진행률 (탭2 9행, QoS 0). 0~100 정수, 뒤로 가지 않는다."""
        if not self._start_req_id or self.activity_state() != "running":
            return
        robot = self.position_state() or {}
        value = robot.get("progress")
        if value is not None:
            self._progress = max(self._progress, min(100, int(value)))
        # moved_mm(선택, 표시용) = 이 구간에서 지금까지 훑은 거리 — 끝나면
        # evt/complete 의 scanned_distance_mm 가 된다(탭3 예: 45 % · 2100 → 4600).
        # 예전엔 차량 위치를 실어 첫 구간(차량 0 mm)에서 늘 0 이었다. 왼쪽으로
        # 가는 줄에서는 로봇 값이 잠깐 줄 수 있어 뒤로 가지 않게 잡는다.
        scanned = robot.get("scanned_mm")
        if scanned is not None:
            self._moved_mm = max(getattr(self, "_moved_mm", 0), int(round(float(scanned))))
        pos, location = self._position(robot)
        self.client.publish_progress(
            self._start_req_id, "start", job_id=self._job_id,
            progress=self._progress, activity="running",
            moved_mm=getattr(self, "_moved_mm", 0), pos=pos, location=location)

    def on_cell_changed(self, *_args) -> None:
        """셀이 넘어갈 때 진행률을 한 번 더 알린다(주기 발행과 같은 내용)."""
        self._publish_progress()

    def on_job_complete(self) -> None:
        """구간을 다 돌았다 (탭3 16번). 완료는 처음 start 의 req_id 로 낸다."""
        if not self._start_req_id:
            return
        self._send_motion("none")
        req_id, self._start_req_id = self._start_req_id, ""
        self._progress = 100
        robot = self.position_state() or {}
        pos, location = self._position(robot)
        scanned = robot.get("scanned_mm")
        if scanned is None:
            plan = self._plan
            scanned = plan.cell_width if plan else 0
        self.client.publish_event(
            "complete", req_id, "start",
            job_id=self._job_id,
            scanned_distance_mm=int(round(float(scanned))),
            duration_ms=int((time.time() - self._started_at) * 1000),
            pos=pos, location=location,
            **{k: v for k, v in self.battery_state().items() if k == "battery"},
        )
        self._record_last(req_id, "start", 200, job_id=self._job_id)
        self._remember_done_job(self._job_id)
        self._prepare_req_id = ""
        self._ready_sent = False
        self._prepared = False
        self.activity.emit("ERUT 에 구역 검사 완료를 알렸습니다.")
        self.refresh_status()

    def _record_last(self, req_id: str, action: str, code: int,
                     job_id: str = "") -> None:
        """query 의 last_job {job_id, status_code, progress} (탭5 73행 · if-0.9).

        탭5 초안 A안대로 action 을 함께 싣는다 — 무엇의 결과인지 가를 수 있게.
        """
        self._last_job = {"job_id": job_id or req_id, "action": action,
                          "status_code": code, "progress": self._progress
                          if action == "start" else (100 if code < 300 else 0)}

    # ---- pause / resume / abort ---------------------------------------------
    def _do_pause(self, req_id: str, content: dict) -> None:
        """일시정지. 준비·캘리브레이션 중에도 받는다 — 그때도 로봇은 움직인다.

        200 은 「받았다」다. 섰다는 것은 evt/status 의 activity=paused 로 알린다.
        """
        self._answer(req_id, "pause", 200)
        if self._calibrate_req_id and not self._paused_work:
            self._paused_work = "calibrate"
            self.calibration_stop_requested.emit()
            self.activity.emit("ERUT 일시정지 — 캘리브레이션 주행을 멈췄습니다.")
        elif self._mark_req_id and not self._paused_work:
            # 그 자리에 선다 — 점에서 기다리던 중이면 그대로, 가던 중이면 거기서
            # (if-0.7 마킹 ② ⑥). 재개하면 기다리던 점의 mark_ready 를 다시 낸다.
            self._paused_work = "mark"
            self.mark_pause_requested.emit()
        elif self._home_req_id:
            self.robot_stop_requested.emit()
            self.finish_home(False, "INTERRUPTED")
        elif self._init_req_id and not self._paused_work:
            # if-0.17 — 그 자리에 서고 초기화는 걸린 채 남는다(resume 으로 잇는다).
            self._paused_work = "initialize"
            self.initialize_pause_requested.emit()
            self.activity.emit("ERUT 일시정지 — 처음 자리로 거두던 것을 그 자리에 세웠습니다.")
        elif (self._start_req_id and self.sequencer.state in _SEQ_IDLE and not self._paused_work):
            # 구역 스캔은 끝났고 로봇이 홈으로 접는 중(마지막 높이면 리프트 0 까지) — 완료 전이라 running 이다.
            # 예전에는 여기서 아무것도 세우지 않아 200 뒤 그대로 끝까지 가 완료를 냈다(12-15 현장 · Q-62).
            self._paused_work = "finish"
            self.finish_pause_requested.emit()
            self.activity.emit("ERUT 일시정지 — 구역 마감(로봇 홈 · 리프트 0)을 그 자리에 세웠습니다.")
        elif self.sequencer.state not in _SEQ_IDLE:
            self.pause_requested.emit()
        self._send_motion("none")          # 선다 — 재개하면 그 방향을 다시 낸다
        self._at_origin = False

    def _do_resume(self, req_id: str, content: dict) -> None:
        """멈춘 자리에서 이어 간다. 완료는 처음 요청의 req_id 로 낸다."""
        if self._paused_work in ("initialize", "finish"):
            if not self.pause_settled():
                self._refuse(req_id, "resume", E.BUSY, "아직 서는 중입니다")
                return
            work, self._paused_work = self._paused_work, ""
            self._answer(req_id, "resume", 202)
            (self.initialize_resume_requested if work == "initialize" else self.finish_resume_requested).emit()
            what = "처음 자리로 거두기를" if work == "initialize" else "구역 마감(로봇 홈 · 리프트 0)을"
            self.activity.emit(f"ERUT 재개 — {what} 잇습니다.")
            return
        if self._paused_work == "mark":
            if not self.pause_settled():
                self._refuse(req_id, "resume", E.BUSY, "아직 서는 중입니다")
                return
            if not self.pause_holds_position():
                self._refuse(req_id, "resume", E.NOT_RESUMABLE, "멈춘 자리를 지키지 못했습니다")
                return
            self._paused_work = ""
            self._answer(req_id, "resume", 202)
            self.mark_resume_requested.emit()
            return
        if self._paused_work == "calibrate":
            if not self.pause_settled():
                self._refuse(req_id, "resume", E.BUSY, "차량이 아직 서는 중입니다")
                return
            self._paused_work = ""
            self._answer(req_id, "resume", 202)
            self.calibration_resume_requested.emit()
            return
        if self.sequencer.state is SequencerState.PAUSED:
            if not self.pause_settled():
                # 아직 서는 중이다(activity 는 running) — 탭9: running 에 resume 은 409 E6101.
                self._refuse(req_id, "resume", E.BUSY, "아직 서는 중입니다")
                return
            if not self.pause_holds_position():
                # 자리를 못 지켰다 — 이어 가지 않는다. abort 뒤 처음부터(탭9·탭7 S-3 4b).
                self._refuse(req_id, "resume", E.NOT_RESUMABLE, "멈춘 자리를 지키지 못했습니다")
                self.activity.emit("ERUT 재개 거절(E6102) — 멈춘 자리를 지키지 못했습니다."
                                   " 구간을 처음부터 다시 해야 합니다.")
                return
            self._answer(req_id, "resume", 202)
            self.resume_requested.emit()
            # 멈췄던 방향을 남은 거리와 함께 다시 낸다 — 없으면 ERUT 는 줄 끝을 몰라
            # 그 줄을 양쪽 물로 둔다(if-0.12 탭11 Q-48 ①).
            self._send_motion(self._MOTION_DIRS.get(self._segment, "none"),
                              self.motion_remain(self._segment))
            return
        activity = self.activity_state()
        if activity in ("error", "estop"):
            self._refuse(req_id, "resume", E.FAULT_ACTIVE, "장애를 먼저 풀어야 합니다")
        elif activity in ("idle", "ready"):
            # 멈춰 둔 작업이 없다 (탭9 — idle · ready 의 resume 은 409 E6102).
            self._refuse(req_id, "resume", E.NOT_RESUMABLE, "멈춘 작업이 없습니다")
        else:
            self._refuse(req_id, "resume", E.BUSY, f"지금 {activity}")

    def _do_abort(self, req_id: str, content: dict) -> None:
        """작업자 종료 (탭4 D-3). job_id 없이 와도 지금 하는 일을 멈춘다.

        abort 된 작업은 완료를 내지 않는다. 캘리브레이션·마킹·홈 중이어도 같다.
        """
        self._answer(req_id, "abort", 200)
        self._forget_work()
        # idle 은 「다 섰다」는 신호다 — 팔 · 차량 · 리프트가 모두 선 것을 본 뒤에
        # 낸다(if-0.10 탭11 Q-35). 서는 동안은 running 이다(일시정지의 paused 와 같다).
        self._stopping = True
        self.robot_stop_requested.emit()
        self.abort_requested.emit()
        self.refresh_status()

    @property
    def stopping(self) -> bool:
        """abort 뒤 아직 서는 중인가(다 서면 activity 가 idle 이 된다)."""
        return self._stopping

    def _forget_work(self) -> None:
        self._send_motion("none")          # 하던 구역이 끝났다(중단 · 장애)
        self._prepare_req_id = self._start_req_id = ""
        self._calibrate_req_id = self._mark_req_id = self._home_req_id = ""
        self._init_req_id = ""
        self._ready_sent = False
        self._prepared = False
        self._at_origin = False
        self._paused_work = ""
        self._home_timer.stop()

    # ---- home 명령 (3S 확장 — if-0.5 는 확인 신호 evt/home 만 넣었다) ------------
    def _do_home(self, req_id: str, content: dict) -> None:
        """로봇을 홈으로 보낸다. 202 → 홈에 닿으면 evt/complete(action=home).

        if-0.5 는 홈 **확인 신호**(evt/home)만 표준에 넣었고, 홈으로 보내는
        명령은 없다(장비가 이동 전·쉬는 동안 스스로 간다). 이 명령은 3S 확장으로
        남겨 둔다 — 표준의 작업 요청 모양(202 → complete)을 따른다.
        """
        if self.activity_state() not in ("idle",) or self.robot_busy():
            self._refuse(req_id, "home", E.BUSY, HOME_BUSY_TEXT)
            self.notify(*MSG_HOME_NOT_ALLOWED, HOME_BUSY_TEXT,
                        req_id=req_id, action="home")
            return
        self._answer(req_id, "home", 202)
        self._home_req_id = req_id
        self._home_timer.start()
        self.activity.emit("ERUT 요청으로 로봇을 홈으로 보냅니다.")
        self.home_requested.emit()

    def home_arrived(self) -> None:
        """로봇이 홈에 닿았다(레지스터 276 = 1)."""
        if self._home_req_id:
            self.finish_home(True)
        else:
            self.refresh_status()

    def finish_home(self, ok: bool, reason: str = "") -> None:
        req_id, self._home_req_id = self._home_req_id, ""
        self._home_timer.stop()
        if not req_id:
            return
        if ok:
            self.client.publish_event("complete", req_id, "home", home="home")
            self._record_last(req_id, "home", 200)
            self.activity.emit("ERUT 에 홈 도착을 알렸습니다.")
        else:
            self.client.publish_event("complete", req_id, "home", 500,
                                      make_error("E2002", detail=reason))
            self._record_last(req_id, "home", 500)
            self.activity.emit(f"ERUT 홈 이동 실패를 알렸습니다 — {reason}")
        self.refresh_status()

    # ---- initialize — 작업 끝 정리 (3S 확장, ERUT 와 2026-12-15 합의) ------------
    def _do_initialize(self, req_id: str, content: dict) -> None:
        """처음 자리로 거둔다(if-0.17 req/initialize). 202 → 다 거두면 evt/complete(action=initialize, 200).

        3S 의 처음 자리는 **그 자리에서 거둔 모습**이다 — 차량은 옮기지 않는다.
        순서(2026-12-23 사용자): 아웃트리거 내려감 확인 → 로봇 홈 → 리프트 0 mm → 로봇 파킹 →
        아웃트리거 올림(앱 WrapUpSequence) → 원점(calibrated) 등 이번 검사 정보 비움(finish_initialize). 못 거뒀거나
        abort 면 정보는 그대로 남는다 — 차량을 옮기지 않아 원점이 아직 맞고, 다시 initialize 하면 된다.
        받는 때: idle · ready(준비는 버린다). 이미 거둬 있으면 200 으로 아무것도 안 한다(멱등). 일하는 중 · 멈춰 둔
        작업 409 E6101, 장애 409 E6103. 시스템 모드는 자동이어야 한다(공통 검사 — 아니면 409 E6101).
        가는 동안 pause → 그 자리에 서고(paused) resume 으로 잇는다. abort → 서고 idle, 완료를 내지 않는다.
        못 거두면 evt/complete(500 + error) — 홈 · 파킹은 E2002 HOME_FAILED, 차량 · 리프트 · 아웃트리거는 E2001.
        """
        activity = self.activity_state()
        if activity in ("error", "estop"):
            self._refuse(req_id, "initialize", E.FAULT_ACTIVE,
                         f"걸린 장애: {', '.join(self._errors) or activity} — reset 먼저")
            return
        if activity not in ("idle", "ready"):
            self._refuse(req_id, "initialize", E.BUSY, f"지금 {activity} — 멈춘 작업이 있으면 abort 먼저")
            return
        if activity == "idle" and self.robot_busy():
            self._refuse(req_id, "initialize", E.BUSY, "로봇이 다른 동작 중입니다")
            return
        if activity == "ready":
            # 준비해 둔 구역은 버린다 — 거두면 그 자리(시작점)를 떠난다.
            self._prepare_req_id = ""
            self._ready_sent = False
            self._prepared = False
            self._at_origin = False
        if self.at_initial_position():
            self.forget_work()                 # 거둘 것이 없다 — 이번 검사 정보만 비운다
            self._answer(req_id, "initialize", 200)
            self.activity.emit("ERUT 초기화 — 이미 거둬 있습니다(팔 받침대 위 · 리프트 0 · 아웃트리거 올림).")
            return
        self._answer(req_id, "initialize", 202)
        self._init_req_id = req_id
        self.activity.emit("ERUT 초기화 — 장비를 거둡니다.")
        self.initialize_requested.emit()

    def forget_work(self) -> None:
        """이번 검사의 정보를 비운다 — 원점(calibrated) · 캘리브레이션 모재 · 마지막 작업 · 진행률 · 구역 계획.

        장애(E1003)는 내지 않는다 — 작업자가 검사를 끝낸 것이다. evt/status · evt/info 로 바로 알린다.
        """
        self._calibrated = False
        self._calibrated_geometry = {}
        self._erut_geometry = {}
        self._calibrate_target = {}
        self._last_job = None
        self._progress = 0
        self._plan = None
        self._job_id = ""
        self.zone_id = ""
        self.activity.emit("검사 정보를 비웠습니다 — 원점 · 끝낸 구역 · 마지막 작업(다음은 캘리브레이션부터).")
        self.work_forgotten.emit()
        self.refresh_info()
        self.refresh_status()

    def finish_initialize(self, ok: bool, reason: str = "", code: str = "E2001") -> None:
        """작업 끝 정리가 끝났다 — evt/complete(action=initialize). 기다리는 요청이 없으면 아무것도 안 한다."""
        req_id = self._init_req_id
        if not req_id:
            return
        if ok:
            # 다 거뒀다 — 원점(calibrated) · 끝낸 구역 · 마지막 작업 정보를 마지막에 비운다(2026-12-23 사용자). 완료보다
            # 먼저 calibrated=false 를 알린다(if-0.17 req/initialize 5). 다음 작업은 calibrate 부터다.
            self.forget_work()
        self._init_req_id = ""
        if self._paused_work == "initialize":
            self._paused_work = ""             # 일시정지한 채 실패로 끝났다 — 이을 것이 없다
        if ok:
            self.client.publish_event("complete", req_id, "initialize")
            self._record_last(req_id, "initialize", 200)
            self.activity.emit("ERUT 에 작업 끝 정리 완료를 알렸습니다.")
        else:
            self.client.publish_event("complete", req_id, "initialize", 500,
                                      make_error(code, detail=reason or None))
            self._record_last(req_id, "initialize", 500)
            self.activity.emit(f"ERUT 에 작업 끝 정리 실패를 알렸습니다 — {reason}")
        self.refresh_status()

    @property
    def initializing(self) -> bool:
        """ERUT initialize 로 처음 자리로 거두는 중인가(일시정지 포함)."""
        return bool(self._init_req_id)

    # ---- reset --------------------------------------------------------------
    def _do_reset(self, req_id: str, content: dict) -> None:
        """장애 해제 (탭4 D-2). 여러 번 와도 결과가 같다(멱등).

        걸린 장애가 없으면 200 으로 답하고 아무것도 안 한다 — 409 로 거절하면
        받는 쪽이 「현장 조치 필요」로 오판한다. 풀리면 장애마다 cleared=true 를
        한 번씩 내고 activity 가 idle 이 된다(비상정지 때 하던 구간은 이미
        끝난 것으로 처리했다 — if-0.4).
        """
        # 일하는 중이거나 일시정지해 둔 때는 200 으로 아무것도 하지 않는다 — 걸린
        # 장애가 있어도(경고 등) 하던 일을 그대로 둔다(if-0.10 탭0 173행 · 탭9).
        activity = self.activity_state()
        if activity in _WORKING_ACTIVITIES:
            self._answer(req_id, "reset", 200)
            self.activity.emit(f"ERUT 리셋 요청 — {activity} 중이라 하던 일을 그대로 둡니다")
            return
        # 하던 일이 없거나 장애로 섰다 — 굳은 스캔 좌표를 비우게 알린다(TPAC 중계 0).
        self.reset_requested.emit()
        # 장애로 선 때(error)는 풀고, 멈춰 둔 작업이 있으면 버린다(탭9 8~10행).
        dropping = activity in ("error", "estop") and bool(
            self._paused_work or self.sequencer.state is SequencerState.PAUSED)
        # home 기능이 있는 장비는 reset 으로 home 까지 거둔다 — 걸린 장애가 없어도
        # (if-0.8 탭5 47행). 돌거나 멈춰 둔 작업이 있으면 거두지 않는다(탭9).
        fold = self.home_state() != "home" and bool(self.can_fold())
        if not self._errors and not fold:
            self._answer(req_id, "reset", 200)
            self.activity.emit("ERUT 리셋 요청 (해제할 장애 없음 · 이미 home)")
            return
        self._answer(req_id, "reset", 202)
        if dropping:
            self.activity.emit("ERUT 리셋 — 장애로 멈춰 둔 작업을 버립니다.")
            self._forget_work()
            self.abort_requested.emit()
        cleared = self.clear_errors()          # 풀리면 앱이 팔을 거둔다(errors_cleared)
        if cleared:
            self.activity.emit(f"ERUT 리셋 — 장애 해제: {', '.join(cleared)}")
        elif fold:
            self.activity.emit("ERUT 리셋 — 펴진 팔을 home 으로 거둡니다.")
            self.fold_requested.emit()

    # ---- mark (mark_positioning — 마커는 ERUT 것) -----------------------------
    def _do_mark(self, req_id: str, content: dict) -> None:
        """결함 자리 마킹 (탭3 ⑤ + 탭2 초안 「마킹 주체」 ②).

        마커는 ERUT 미니 PC 의 것이다. 장비는 점까지 옮겨 가 멈추기만 한다:
          점에 붙음 → evt/mark_ready{req_id, point_id}
          ERUT 가 찍음 → req/mark_next{req_id, point_id, marked} → 다음 점
          다 끝 → evt/complete{marked[], failed[]}
        """
        self._restore_erut_target()
        points = content.get("points")
        if not isinstance(points, list) or not points:
            self._refuse(req_id, "mark", E.BAD_REQUEST, "points 가 없습니다")
            return
        clean = []
        for pt in points:
            try:
                clean.append({"id": str(pt["id"]), "x": float(pt["x"]),
                              "y": float(pt["y"])})
            except (KeyError, TypeError, ValueError):
                self._refuse(req_id, "mark", E.BAD_REQUEST, "points 의 id·x·y 를 읽지 못했습니다")
                return
        # marker 가 없거나 device 면 장비가 찍는 마킹(①)이다 — 3S 는 마커가
        # ERUT 것이라(mark_positioning ②) ① 은 없다 → 501 (if-0.7 탭2 44행 ①).
        marker = str(content.get("marker", "") or "device").strip().lower()
        if marker != "erut":
            # 장비가 가진 마커로 찍는 방식(marking)은 지원하지 않는다.
            self._refuse(req_id, "mark", E.NOT_IMPLEMENTED,
                         "장비 마커로 찍는 마킹(marking)은 없습니다 — marker=erut 만")
            return
        if self._calibrated_geometry.get("shape") == SHAPE_CYLINDER_TOP:
            # mark 에는 검사면 칸이 없다 — 상단면 좌표를 옆면 좌표로 읽어 엉뚱한 곳에 갈 수 있다.
            self._refuse(req_id, "mark", E.NOT_IMPLEMENTED, "원통 상단면 마킹은 지원하지 않습니다")
            return
        if self._refuse_by_state(req_id, "mark"):
            return
        if self._refuse_low_battery(req_id, "mark"):
            return
        if self._needs_calibration(req_id, "mark"):
            return
        self._drop_prepared()
        self._answer(req_id, "mark", 202)
        self._mark_req_id = req_id
        self._mark_ids = [p["id"] for p in clean]
        self.activity.emit(f"ERUT 마킹 요청 {len(clean)}점 — 차례로 이동합니다.")
        self.mark_requested.emit(clean)

    def mark_point_ready(self, point_id: str) -> None:
        """로봇이 마킹 자리에 붙어 섰다. ERUT 에 쏘라고 알린다."""
        if not self._mark_req_id:
            return
        pos, location = self._position()
        self.client.publish_event("mark_ready", self._mark_req_id, "mark",
                                  point_id=str(point_id), pos=pos, location=location)

    def _do_mark_next(self, req_id: str, content: dict) -> None:
        """ERUT 가 점 하나를 찍었다(또는 못 찍었다) — 다음 점으로."""
        point_id = str(content.get("point_id", "")).strip()
        key = f"mark_next:{req_id}#{point_id}"
        waiting = str(self.mark_waiting_point() or "") if self._mark_req_id else ""
        if not self._mark_req_id or req_id != self._mark_req_id or not point_id:
            # 이 마킹에서 기다리는 점이 아니다(없는 마킹 · 다른 req_id 포함).
            self._refuse(req_id, "mark_next", E.WRONG_POINT, "기다리는 점이 아닙니다",
                         key=key, waiting_point_id=waiting or None)
            return
        if self._paused_work == "mark":
            # 멈춰 있다 — 재개해 mark_ready 를 다시 낸 뒤에 받는다(⑥).
            self._refuse(req_id, "mark_next", E.BUSY, "일시정지 중입니다", key=key)
            return
        if point_id != waiting:
            # 기다리는 점이 아니다 — 거절하고 그 자리에 그대로 선다(if-0.7 ④).
            self._refuse(req_id, "mark_next", E.WRONG_POINT,
                         f"기다리는 점은 {waiting or '(없음)'} 입니다",
                         key=key, waiting_point_id=waiting or None)
            return
        marked = content.get("marked", True)
        if isinstance(marked, str):
            marked = marked.strip().lower() in ("true", "1", "yes", "ok")
        self._reply(key, req_id, "mark_next", 200)
        self.mark_next_requested.emit(point_id, bool(marked))

    def finish_mark(self, marked: list, failed: list, code: int | None = None) -> None:
        """마킹을 다 돌았다 (탭3 19번). 일부 실패도 200 — 전부 실패면 5xx.

        장애로 접었으면(code=500) 그때까지의 marked[] · failed[] 를 싣고 까닭은
        걸린 장애의 번호다(마킹 ② ⑩).
        """
        req_id, self._mark_req_id = self._mark_req_id, ""
        if not req_id:
            return
        if code is None:
            code = 500 if failed and not marked else 200
        error = None
        if code >= 300:
            name_code, name = E_MARK_FAILED
            error = self._fault_error() or make_error(
                name_code, name, f"찍은 점 {len(marked)} · 못 찍은 점 {len(failed)}")
        self.client.publish_event("complete", req_id, "mark", code, error,
                                  marked=list(marked), failed=list(failed))
        self._record_last(req_id, "mark", code)
        self.activity.emit(
            f"ERUT 에 마킹 완료를 알렸습니다(성공 {len(marked)}, 실패 {len(failed)}).")
        self.refresh_status()

    # ---- 우리 쪽에서 끊었을 때 ------------------------------------------------
    def interrupt_active_job(self, code: int = 500, error: dict | None = None,
                             mark_progress: tuple[list, list] | None = None) -> None:
        """ERUT 가 시킨 일을 **우리 쪽에서** 끊었다(작업자 정지·장애·홈 이동).

        ERUT 가 모르는 사이에 끊겼으므로 반드시 알린다 — 안 오면 브릿지가 계속
        기다린다(탭2 8행). 202 로 받은 일은 res 가 아니라 evt/complete 에 싣는다:
          start      → evt/complete(action=start)   5xx
          prepare    → evt/complete(action=prepare) 5xx  (evt/ready 는 성공 전용)
          calibrate  → evt/complete(action=calibrate) 5xx
          mark       → evt/complete(action=mark)    5xx {marked, failed}
          home       → evt/complete(action=home)    5xx
        까닭(error)은 걸린 장애의 번호다 — 장애가 아니라 RCS 화면에서 작업자가
        멈췄으면 E9401 STOPPED_BY_OPERATOR. mark_progress 는 (찍은 점, 못 찍은 점) — 이미 찍은 점까지 실패로
        알리면 ERUT 가 같은 자리에 다시 찍는다. 모르면 모두 못 찍은 것으로 낸다.
        """
        marked, failed = mark_progress or ([], list(self._mark_ids))
        if error is None:
            op_code, op_name = E_OPERATOR_STOPPED
            error = self._fault_error() or make_error(
                op_code, op_name, "RCS 에서 작업을 정지했습니다")
        if self._start_req_id:
            self.client.publish_event(
                "complete", self._start_req_id, "start", code, error,
                job_id=self._job_id)
            self._record_last(self._start_req_id, "start", code, job_id=self._job_id)
        elif self._prepare_req_id and not self._ready_sent:
            self.client.publish_event(
                "complete", self._prepare_req_id, "prepare", code, error,
                job_id=self._job_id)
            self._record_last(self._prepare_req_id, "prepare", code, job_id=self._job_id)
        if self._calibrate_req_id:
            self.client.publish_event(
                "complete", self._calibrate_req_id, "calibrate", code, error)
            self._record_last(self._calibrate_req_id, "calibrate", code)
        if self._mark_req_id:
            self.client.publish_event(
                "complete", self._mark_req_id, "mark", code, error,
                marked=list(marked), failed=list(failed))
            self._record_last(self._mark_req_id, "mark", code)
        if self._home_req_id:
            self.client.publish_event(
                "complete", self._home_req_id, "home", code, error)
        if self._init_req_id:
            self.client.publish_event(
                "complete", self._init_req_id, "initialize", code, error)
            self._record_last(self._init_req_id, "initialize", code)
        had_job = bool(self._start_req_id or self._prepare_req_id or self._calibrate_req_id
                       or self._mark_req_id or self._home_req_id or self._init_req_id)
        self._forget_work()
        if had_job:
            self.activity.emit(f"ERUT 작업을 이쪽에서 중단했다고 알렸습니다({code}).")
        self.refresh_status()

    # ------------------------------------------------------------ 알림
    def notify(self, code: str, name: str, text: str, **extra) -> None:
        """장애가 아닌 안내를 evt/message 로 알린다 (3S 확장 — 표준에 없다)."""
        self.client.publish_message(code, name, text, **extra)
        self.message_published.emit(code, text)
        self.activity.emit(f"ERUT 알림: {code} {text}")

    # ------------------------------------------------------------ 장애
    def raise_error(self, fields: dict) -> None:
        """장애를 `evt/error` 로 알린다 (탭2 10행). 해제면 cleared=true.

        해제는 발생 때와 **같은 code** 에 `cleared: true` 로 낸다(level·recovery 는
        발생 때 값 그대로). 옛 시험 도구가 보내는 `-CLEAR` 접미사도 해제로 읽는다.

        fields: code · name(옛 이름 message 도 읽는다) · level · recovery · detail ·
        cleared. 그 밖의 칸(예: E3001 의 probe)은 error 객체 안에 그대로 싣는다.

        level 이 stop·estop 이면 로봇을 세우고, **하던 일을 실패로 끝낸다** —
        evt/error 와 따로 evt/complete 에 5xx 를 낸다(탭4 B-2). 비상정지 때 하던
        구간은 끝난 것으로 보고 이어 가지 않는다(if-0.4). 풀린 뒤에는 브릿지가
        처음 순서(query → calibrate → prepare → start)로 새로 보낸다.
        """
        code = str(fields.get("code", "E9999")).strip()
        name = str(fields.get("name") or fields.get("message")
                   or E.NAMES.get(code, "UNKNOWN")).strip()
        cleared = bool(fields.get("cleared", False))
        if code.endswith("-CLEAR"):
            code, cleared = code[: -len("-CLEAR")], True
        if cleared:
            self._clear(code)
            return

        level = str(fields.get("level", "warning")).strip()
        recovery = str(fields.get("recovery", "manual")).strip()
        detail = fields.get("detail")
        error: dict[str, Any] = {"code": code, "name": name, "level": level,
                                 "recovery": recovery}
        if detail:
            error["detail"] = str(detail)
        known = {"code", "name", "message", "level", "recovery", "detail", "cleared"}
        error.update({k: v for k, v in fields.items() if k not in known and v is not None})
        job_id = self._job_id if self._job_id and self._job_active() and level != "warning" else ""
        self._errors[code] = error
        self.client.publish_error({**error, "cleared": False}, job_id)
        self.error_published.emit(code, name, level)
        self.activity.emit(f"장애 [{code}] {E.operator_text(code, name, detail)}")

        if level in ("stop", "estop"):
            # 장애는 로봇 자신이 아니라 차량·리프트 쪽에서도 난다 — 그때 팔이
            # 계속 벽을 훑으면 안 되므로 순회 상태와 무관하게 세운다.
            self.robot_stop_requested.emit()
            if self._mark_req_id:
                self.mark_stop_requested.emit()
            # 완료의 까닭은 이 장애의 번호 · 이름이다(탭2 8행).
            self.interrupt_active_job(500, make_error(code, name, detail or None))
            if self.sequencer.state not in _SEQ_IDLE:
                self.job_dropped.emit()
            self.stop_fault.emit(str(detail or name))
        self.refresh_status()

    def _clear(self, code: str) -> bool:
        entry = self._errors.pop(code, None)
        if entry is None:
            return False
        job_id = self._job_id if self._job_id and self._job_active() else ""
        self.client.publish_error({**entry, "cleared": True}, job_id)
        self.error_cleared.emit(code, entry["name"])
        self.activity.emit(f"장애 해제 통보: {code}")
        self.refresh_status()
        return True

    def clear_error(self, code: str) -> bool:
        """걸려 있던 장애 하나를 풀고 ERUT 에 알린다(오류 로그 화면의 '선택 해제')."""
        return self._clear(code)

    def clear_errors(self) -> list[str]:
        """걸려 있던 장애를 모두 풀고, 푼 코드를 돌려준다.

        ERUT 의 `req/reset` 과 운영자의 화면 리셋이 같은 길을 쓴다 — 조치가
        끝나면 장치가 「풀렸다」를 보내야 한다(탭5 recovery=manual).
        """
        codes = list(self._errors)
        for code in codes:
            self._clear(code)
        if codes:
            self.errors_cleared.emit(codes)
        return codes

    def error_codes(self) -> list[str]:
        """지금 걸려 있는 장애 코드 목록."""
        return list(self._errors)

    def _fault_error(self) -> dict | None:
        """작업을 멈추게 한 장애(stop · estop) — 완료의 까닭으로 싣는다. 없으면 None.

        어느 탐촉자인지(probe)도 함께 옮긴다 — complete 의 error 에도 같은 칸을
        싣는다(if-0.10 탭2 6 · 8행).
        """
        for entry in reversed(list(self._errors.values())):
            if entry.get("level") in ("stop", "estop"):
                return make_error(entry["code"], entry["name"], entry.get("detail"),
                                  probe=entry.get("probe"))
        return None

    def _circumference(self) -> float:
        """검사면 둘레 [mm] = π × 모재 지름. 좌표계가 서서 지름을 알 때만, 모르면 0.

        ERUT 의 x 는 이 둘레 위의 거리다(탭5 77행) — 이음매(둘레)를 넘는 x 는
        감긴 자리(x − 둘레)로 읽는다. 곡판은 이음매가 없어 감기지 않으므로 0 이다.
        """
        diameter = float(self.area_diameter() or 0.0)
        if not self._calibrated or diameter <= 0:
            return 0.0
        if self._calibrated_geometry.get("shape") == SHAPE_PLATE:
            return 0.0
        if self._calibrated_geometry.get("shape") == SHAPE_CYLINDER_TOP:
            # 상단면 x 는 벽 두께 한가운데 원을 따라 잰다(if-0.20).
            diameter -= float(self._calibrated_geometry.get("thickness") or 0.0)
        return math.pi * diameter

    # ------------------------------------------------------------ 도우미
    def _read_plan(self, content: dict) -> tuple[GridPlan | None, str]:
        """요청의 `area` · `scan` 으로 구간 하나를 만든다 (탭1 7·8행). (구간, 거절 까닭).

            area : { start:{x,y}, end:{x,y} }   검사면 좌표 mm — end 가 start 보다 커야 한다
            scan : { pitch_left, pitch_right, overlap, speed_mm_s?, speed_pct? }
                   pitch_* 대신 lines(스캔 줄 목록, if-0.21)가 올 수 있다 — `_parsed_plan` 이 읽는다.

        **구간 하나 = job 하나.** 크기와 위치는 area 가 정한다. 반지름(검사 대상
        바깥 지름 / 2)·검사장비 종류는 RCS 설정에서 채운다(app.py
        `_fill_from_local_setup`). 두께는 쓰지 않는다(2026-10-19).

        if-0.10 부터 이웃 구역끼리의 겹침은 `scan.overlap`(필수, 0 이상 정수 mm)이다
        — 예전에는 scan.pitch 를 겹침으로 읽었다(탭11 Q-06 · Q-39). 차량 · 리프트는
        구역 좌표로 옮기므로 겹침은 기록(레지스터 259)과 구역 번호 계산에만 쓴다.
        if-0.12 부터 줄 간격은 **좌·우 끝 이동높이** 두 칸이다(탭5 161행 — 옛 단일
        scan.pitch 를 대신하고, 옛 칸으로 채우지 않는다). pitch_left 는 왼쪽 끝,
        pitch_right 는 오른쪽 끝에서 다음 줄로 올라가는 높이 [mm] 이고 그대로 쓴다 —
        평균 · 채널 수로 바꾸지 않는다. 둘 다 필수인 유한수, 각각 0 이상, 합 > 0.
        줄 높이 규칙은 job_sequencer.scan_row_heights(로봇 태스크와 같다). 줄 수가 로봇
        한도(SCAN_ROW_LIMIT)를 넘거나 지금 로봇 태스크가 두 칸을 못 쓰면 장비가 할 수
        없는 요청이라 400 E6001 에 까닭을 싣는다(탭5 161행 끝).
        크기가 0 이하인 구역(end 가 start 보다 크지 않음)은 400 이다(if-0.10).
        """
        area = content.get("area")
        scan = content.get("scan")
        try:
            start, end = area["start"], area["end"]
            x0, y0 = float(start["x"]), float(start["y"])
            x1, y1 = float(end["x"]), float(end["y"])
        except (TypeError, KeyError, ValueError):
            return None, "area.start/end 의 x·y 가 없습니다"
        if x1 <= x0 or y1 <= y0:
            return None, (f"구역 크기가 0 이하입니다 — end 가 start 보다 커야 합니다"
                          f" (x {x0:g}→{x1:g}, y {y0:g}→{y1:g})")
        if not isinstance(scan, dict) or scan.get("overlap") is None:
            return None, "scan.overlap 이 없습니다 (if-0.10 필수 — 0 이상 정수 mm, 0 은 겹치지 않음)"
        raw = scan["overlap"]
        # 정수 mm 다 — 소수 · 참거짓 · 글자면 400(if-0.10 탭10 45번). 20.0 처럼
        # 소수점 아래가 0 인 수는 정수로 받는다.
        if isinstance(raw, bool) or not isinstance(raw, (int, float)) or not float(raw).is_integer():
            return None, f"scan.overlap 은 0 이상의 정수 mm 여야 합니다 (받은 값 {raw!r})"
        overlap = float(raw)
        if overlap < 0:
            return None, "scan.overlap 은 0 이상이어야 합니다"
        pitches: tuple[float | None, float | None] = (None, None)
        if "lines" not in scan:
            pitches, reason = self._read_side_pitch(scan, y1 - y0)
            if reason:
                return None, reason
        return GridPlan(
            column_count=1, row_count=1,
            cell_width=x1 - x0, cell_height=y1 - y0,
            scan_overlap=0.0, pitch_x=overlap, pitch_y=overlap,
            origin_x=x0, origin_y=y0,
            pitch_left=pitches[0], pitch_right=pitches[1],
        ), ""

    def _read_side_pitch(self, scan: dict, height: float) -> tuple[tuple[float, float], str]:
        """scan.pitch_left · pitch_right → ((좌, 우) mm, 거절 까닭) (if-0.12 탭5 161행 · 탭10 61·62번)."""
        missing = [key for key in ("pitch_left", "pitch_right") if key not in scan]
        if missing:
            old = " — 옛 scan.pitch 는 쓰지 않습니다" if "pitch" in scan else ""
            return (0.0, 0.0), (f"scan.{' · scan.'.join(missing)} 가 없습니다 (if-0.12 필수 — "
                                f"좌·우 끝 이동높이 mm){old}")
        values = []
        for key in ("pitch_left", "pitch_right"):
            value = _number(scan[key])
            if value is None:
                return (0.0, 0.0), f"scan.{key} 는 유한한 수(mm)여야 합니다 (받은 값 {scan[key]!r})"
            if value < 0:
                return (0.0, 0.0), f"scan.{key} 는 0 이상이어야 합니다 (받은 값 {value:g})"
            values.append(value)
        left, right = values
        total = left + right
        if not math.isfinite(total) or total <= 0:
            return (0.0, 0.0), (f"scan.pitch_left · pitch_right 의 합이 0 보다 커야 합니다 "
                                f"(좌 {left:g} · 우 {right:g})")
        # 로봇에는 0.1 mm 로 간다 — 그보다 작으면 둘 다 0 이 되어 줄이 끝나지 않는다.
        if round(left * 10) + round(right * 10) <= 0:
            return (0.0, 0.0), (f"좌·우 이동높이가 너무 작습니다 — 로봇은 0.1 mm 단위로 오릅니다 "
                                f"(좌 {left:g} · 우 {right:g})")
        blocker = self.side_pitch_blocker()
        if blocker:
            return (0.0, 0.0), blocker
        rows = len(scan_row_heights(round(height), round(left * 10) / 10,
                                    round(right * 10) / 10))
        if rows > SCAN_ROW_LIMIT:
            return (0.0, 0.0), (f"줄 수가 로봇 한도 {SCAN_ROW_LIMIT} 줄을 넘습니다 — 구역 높이 "
                                f"{height:g} mm 를 좌 {left:g} · 우 {right:g} mm 로 오르면 "
                                f"{SCAN_ROW_LIMIT} 줄 넘게 걸립니다")
        return (left, right), ""

    @staticmethod
    def _request_diameter(content: dict | None) -> float | None:
        """요청 geometry.diameter [mm] — 있고 0 보다 크면. 속도 환산은 이 지름으로 한다(2026-12-15)."""
        geometry = (content or {}).get("geometry")
        if not isinstance(geometry, dict):
            return None
        value = _number(geometry.get("diameter"))
        return value if value is not None and value > 0 else None

    def _read_speed(self, scan: dict, diameter_mm: float | None = None) -> tuple[int | None, str, dict]:
        """요청의 스캔 속도 → (로봇 스캔 비율 % — 없으면 None, 거절 까닭, error 에 덧붙일 칸).

        두 칸은 뜻이 다르다(2026-12-15 사용자 정리):
          scan.speed_mm_s [mm/s] **스캔 동작 속도** — 탐촉자(홀더) 중심이 모재 표면을 지나는 속도. 0 < 값 ≤ 최고 속도.
          scan.speed_pct  [%]    **전체 속도**(메인 화면 오른쪽 속도 막대 — 스캔 밖 이동) — `_read_global_speed`.
                                  스캔 속도 환산에는 쓰지 않는다(스캔 최대가 100 mm/s 라 숫자가 같아 보일 뿐이다).
        로봇은 307 비율을 툴 플랜지가 도는 호에 곱하므로(플랜지 100 mm/s = 100 %), 그 지름에서 탐촉자 속도가
        받은 mm/s 가 되는 플랜지 비율로 바꿔 건다 — 플랜지 비율 = 탐촉자 mm/s × (R + 홀더 거리) ÷ R ÷ 100 mm/s × 100.
        지름은 요청에 실린 값(diameter_mm)을 쓴다 — 같은 요청에서 지름이 바뀌어도 맞게. speed_mm_s 가 없으면 옛 칸
        scan.speed(0.10 브릿지 · mm/s)를 보고, 그것도 없으면 스캔 속도는 그대로 둔다(None). 세 칸이 모두 없으면 400.
        실린 칸은 잘못된 값이면 다른 칸이 멀쩡해도 400 E6001(탭10 50번). 비율은 정수 % 로 걸리므로 반올림하고,
        2 % 보다 느리면 낼 수 없어 거절한다.
        """
        top = self._speed_top(diameter_mm)
        exact_top = self._speed_max(diameter_mm, exact=True)

        def bad_mm(key: str) -> tuple[float | None, str, dict]:
            value = _number(scan[key])
            if value is None or value <= 0:
                return None, (f"scan.{key} 는 0 보다 큰 수(mm/s)여야 합니다 "
                              f"(받은 값 {scan[key]!r})"), {}
            if value > top:
                return None, (f"scan.{key} {value:g} mm/s 가 이 모재에서 낼 수 있는 탐촉자 최고 {top:g} mm/s 를 "
                              f"넘습니다"), {"max_speed_mm_s": top}
            return value, "", {}

        _global, reason, fields = self._read_global_speed(scan)
        if reason:
            return None, reason, fields
        mm_s = None
        for key in ("speed_mm_s", "speed"):
            if key in scan:
                mm_s, reason, fields = bad_mm(key)
                if reason:
                    return None, reason, fields
                break
        if mm_s is None:
            if "speed_pct" in scan:
                return None, "", {}                      # 전체 속도만 왔다 — 스캔 속도는 그대로
            return None, ("스캔 속도가 없습니다 — scan.speed_mm_s(mm/s) · scan.speed_pct(%) "
                          "가운데 하나는 있어야 합니다"), {}
        # 탐촉자 중심 mm/s → 플랜지 비율(307 — 363 을 모르는 옛 태스크용, 100 % 에서 자른다). 새 태스크는 363 의
        # 0.1 mm/s 값으로 그 줄의 실제 반지름에서 플랜지 속도를 셈한다.
        percent = min(100.0, mm_s / exact_top * 100)
        whole = math.floor(percent + 0.5)
        if whole < SPEED_PCT_MIN:
            return None, (f"스캔 속도 {mm_s:g} mm/s 는 장비 최저 {top * SPEED_PCT_MIN / 100:g} mm/s 보다 "
                          "느립니다"), {"min_speed_pct": SPEED_PCT_MIN}
        return whole, "", {}

    @staticmethod
    def _read_global_speed(scan: dict) -> tuple[int | None, str, dict]:
        """scan.speed_pct → 전체 속도 비율(메인 화면 속도 막대, 2~100 %). 없으면 None (2026-12-15)."""
        if "speed_pct" not in scan:
            return None, "", {}
        percent = _number(scan["speed_pct"])
        if percent is None or not 0 < percent <= 100:
            return None, (f"scan.speed_pct 는 0 보다 크고 100 이하인 수(%)여야 합니다 "
                          f"(받은 값 {scan['speed_pct']!r})"), {"max_speed_pct": 100}
        return max(SPEED_PCT_MIN, min(100, math.floor(percent + 0.5))), "", {}

    #: scan.speed_pct 를 전체 속도 막대에 거는가 — 12-15 ~ 12-16 에 걸었고, 12-17 에 받기만 하고 걸지 않게 했다가
    #: 12-18 사용자 결정으로 다시 건다(if-0.19 Q-80 · Q-84 — 스캔 줄 밖의 동작 비율).
    APPLY_SPEED_PCT = True

    def _apply_speed(self, content: dict) -> None:
        """요청의 속도를 건다 — speed_mm_s 는 스캔 줄(307, 탐촉자 중심 환산), speed_pct 는 전체 속도(속도 막대 —
        APPLY_SPEED_PCT). 값 검사는 앞(`_parsed_plan`)에서 끝났다 — 여기서는 쓸 수 있는 값만 건다."""
        scan = content.get("scan")
        if not isinstance(scan, dict):
            return
        percent, _reason, _fields = self._read_speed(scan, self._request_diameter(content))
        if percent is not None:
            for key in ("speed_mm_s", "speed"):
                mm_s = _number(scan.get(key)) if key in scan else None
                if mm_s:
                    self.probe_speed_requested.emit(float(mm_s))   # 307 보다 먼저 — 363 을 같이 쓴다
                    break
            self.speed_requested.emit(percent)
        overall, _reason, _fields = self._read_global_speed(scan)
        if overall is not None and self.APPLY_SPEED_PCT:
            self.global_speed_requested.emit(overall)

    @staticmethod
    def _read_holder(content: dict) -> tuple[int | None, str]:
        """holder.channel_count — 홀더에 장착된 검사 채널 수 (if-0.11 탭5 160행, 선택).

        holder 가 통째로 없으면 옛 요청이다 — 받고 개수를 짐작하지 않는다. 있으면
        channel_count 는 양의 정수여야 한다(null · 참거짓 · 글자 · 소수 · 0 · 음수 ·
        holder 가 null · 배열 · 빈 객체면 400 E6001, 탭10 59번). 5 · 8 로 막지 않는다.
        8.0 처럼 소수점 아래가 0 인 수는 정수로 받는다(scan.overlap 과 같다).
        """
        if "holder" not in content:
            return None, ""
        holder = content["holder"]
        if not isinstance(holder, dict) or "channel_count" not in holder:
            return None, (f"holder 는 {{channel_count}} 객체여야 합니다 (받은 값 {holder!r})")
        count = _number(holder["channel_count"])
        if count is None or not count.is_integer() or count < 1:
            return None, (f"holder.channel_count 는 1 이상의 정수여야 합니다 "
                          f"(받은 값 {holder['channel_count']!r})")
        return int(count), ""

    def _take_holder(self, content: dict) -> None:
        """받은 구역의 홀더 채널 수를 알린다 — 이동 · 줄 간격에는 쓰지 않는다.

        줄 간격은 받은 scan.pitch 를 넘지 않게 장착 EOAT 의 유효 높이로 정한다 —
        채널 수로 pitch 를 다시 계산하거나 겹침을 또 빼지 않는다(탭5 161행).
        """
        channels, _reason = self._read_holder(content)
        if channels is not None:
            self.holder_reported.emit(channels)

    def _after(self, delay_ms: int, callback) -> None:
        """지연 후 한 번 실행. 타이머를 붙잡아 두어 중간에 사라지지 않게 한다."""
        timer = QTimer(self)
        timer.setSingleShot(True)
        timer.setInterval(delay_ms)
        timer.timeout.connect(callback)
        timer.timeout.connect(lambda: self._pending.pop(id(timer), None))
        self._pending[id(timer)] = timer
        timer.start()

    def _on_erut_online(self, online: bool) -> None:
        """브릿지가 사라지면 하던 일을 스스로 일시정지한다(탭2 18행).

        명령하고 지켜볼 쪽이 없고 물도 못 켠다 — 기록되지 않는 헛검사를 막는다.
        다시 붙으면 브릿지가 query 로 상태를 맞춘다.
        """
        if online:
            self.activity.emit("ERUT 브릿지가 온라인입니다.")
            return
        self.activity.emit("ERUT 브릿지가 오프라인입니다. 하던 일을 일시정지합니다.")
        self._pause_unwatched_work()

    def _on_broker_lost(self) -> None:
        """ERUT 와의 통신이 끊긴 채 BROKER_LOST_PAUSE_MS 가 지났다 — ERUT 가 시킨 일이면 일시정지한다."""
        if not self.has_work():
            return
        self.activity.emit(
            f"ERUT 연결이 {self.BROKER_LOST_PAUSE_MS // 1000}초 넘게 끊겨 하던 일을 일시정지합니다 — "
            "다시 붙으면 ERUT 나 「재개」로 잇습니다.")
        self._pause_unwatched_work()

    def _pause_unwatched_work(self) -> None:
        if self._calibrate_req_id and not self._paused_work:
            self._paused_work = "calibrate"
            self.calibration_stop_requested.emit()
        elif self._mark_req_id and not self._paused_work:
            self._paused_work = "mark"
            self.mark_pause_requested.emit()
        elif self.sequencer.state not in _SEQ_IDLE:
            self.pause_requested.emit()
        self.refresh_status()
