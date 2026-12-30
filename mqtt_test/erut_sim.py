#!/usr/bin/env python3
"""ERUT 시뮬레이터 — ERUT Robot Service(MQTT 브릿지) 대역 (if-0.21, 2026-11-24 다시 만듦 · 12-30 구역 직접 입력).

실제 ERUT 대신 MQTT 브로커로 RCS 에 명령을 보내고 답을 본다. 화면에서 모재 · 격자 · 스캔 값을 넣고
버튼으로 보낸다.

  연결        브로커 주소 · 포트 · 계정(선택) · 장치 ID. 붙으면 erut/status(online)를 5초마다 낸다
              — RCS 는 20초 넘게 조용하면 브릿지가 없는 것으로 보고 하던 일을 멈춘다(끄고 시험할 수 있다).
              장치 ID 는 RCS 연결 설정 「ERUT 장치 ID」와 같아야 RCS 의 답(erut/<장치>/res · evt)을 받는다.
              요청(doosan/robot/req/…)은 장치와 상관없이 가므로 다르면 RCS 는 답하는데 여기서는 못 받는다
              (2026-12-01 — query 응답을 못 받아 자동 진행이 멈췄다). 그래서 erut/+/# 를 받아 보다가 다른 장치
              ID 로 **실시간** 메시지(retained 아님)가 오면 알리고 그 장치 ID 로 맞춘다.
  모재        원통(cylinder) · 곡판(curved_plate) — 지름 · 높이 · (곡판) 가로 · 거치 높이 → geometry
              거치 높이(mount_height, if-0.16)는 바닥 → 지그 윗면 mm = RCS 「스캔 시작 높이」(모재 아래 끝 = y 0 의
              바닥 높이). ERUT 는 calibrate · prepare · start 에 **늘** 싣는다(0 도 — Q-61 ERUT 후속) — 이 시뮬레이터도
              기본 0 으로 늘 싣는다. 비우면 「칸 없음」 시험(RCS 는 0 으로 본다). 구역마다 RCS 가 쓸 바닥 기준 높이
              (거치 높이 + y)를 미리보기 아래에 보인다.
  격자        시작 x · y, 구역 가로 · 세로, 열 · 행, 겹침 → 구역마다 area{start, end} · scan.overlap
              순서는 열 우선, 아래에서 위로(A-01 → A-02 → B-01 …). 곡판도 원통처럼 QR 이 영점(x 0)이고
              차량이 구역 가운데로 옮겨 가므로 열을 나눠 만든다(2026-11-30 ERUT Q-55 답).
  스캔        좌 · 우 끝 이동높이(pitch_left · pitch_right, if-0.12), 속도 두 칸(if-0.20 — 서로 계산하지 않는다):
              스캔 속도 speed_mm_s = 탐촉자(홀더) 중심이 스캔 줄을 지나는 속도(RCS evt/info
              timings.scan_speed_max_mm_s 이하, 넘으면 400), 이동 비율 speed_pct = 그 밖의 동작(접근 · 3점 측정 ·
              줄 바꿈 · 거두기 · 구역 사이 이동)의 %. 하나는 비워도 된다(칸을 싣지 않는다 — 장비 자기 값),
              홀더 채널 수(holder.channel_count, 비우면 안 실음), Job ID(구역마다 끝 숫자 + 1)
  if-0.15     job_id 는 검사마다 다르다 — 구역 job_id 뒤에 검사를 시작한 시각(UTC)을 붙인다
              (예: jb00000001-t261210053005Z, ERUT Q-59 의 모양). prepare 가 새 시각을 붙이고 이어지는 start 는
              그 값을, prepare 없이 보낸 start 는 새 시각을 쓴다. pause · resume · abort 는 그 구역의 지금 job_id.
  if-0.16     start 답(res 202)의 contact_mode none(비접촉 · 허공 시험 구역)을 로그와 결과에 보인다.
  if-0.17     초기화(req/initialize) — 처음 자리로 거둔다(3S: 그 자리에서 아웃트리거 확인 → 로봇 홈 → 리프트 0 →
              파킹 → 아웃트리거 올림 → 원점 비움). 202 → evt/complete(action=initialize), 이미 거둬 있으면 200. activity initializing.
              자동 진행에 「다 끝나면 초기화」를 켜면 마지막 구역 뒤 보낸다. reset 버튼 이름은 [장애 해제].
  if-0.18     error.cause(E1003 · E1004)를 결과에 보인다.
  if-0.19     정지 시간 감시 — pause · abort · resume 이 2xx 면 activity 가 바뀌기를 timings.stop_latency_ms(초기화
              중이면 initialize_stop_latency_ms, 없으면 30 초)까지 본다. 안 바뀌면 브릿지처럼 query 로 한 번 묻고,
              그래도면 E7203 감이라고 로그에 알린다.
  if-0.20     원통 상단면(cylinder_top) — 벽 두께(thickness) · surface top 을 싣는다. x 는 벽 두께 한가운데 원의 둘레,
              y 는 폭(0 ~ thickness). RCS 는 로봇 태스크가 dusan_v8 일 때만 받는다(v7 이면 501).
  if-0.21     스캔 줄 목록(scan.lines, Q-91) — 「줄마다 오르는 높이」에 17, 16, 167 처럼 넣으면 그 차례를 구역 세로
              안에서 되풀이해 줄 목록을 만들고 pitch_left · pitch_right 는 뺀다(비우면 지금처럼 두 값). area 의 위 끝은
              끝 줄 높이다. 장비가 알린 scan_lines_max 를 넘으면 화면에 알린다.
              줄 높이 · 양 끝까지 바로 적으려면 아래 「구역 계획」 창의 스캔 줄 칸을 쓴다.
              구역 배치(req/plan_info, Q-92) — 모재 크기와 모든 구역의 outline · area 를 미리 알린다. plan_info 를 알린
              장비에는 자동 진행이 맨 먼저 보내고 다 끝나면 빈 목록으로 지운다. prepare · start 에 zone_id 를 싣는다.
              평판(flat_plate, Q-90) — 거치 방식 mount_type(standing 세움 · lying 눕힘), 지름은 싣지 않는다. RCS 는 아직
              둘 다 501 E6501 로 답하는 것이 맞다.

  구역 계획   격자 대신 구역을 하나씩 적는다(2026-12-30) — 「직접 입력」을 고르고 「구역 · 작업 경로 편집…」.
              구역마다 이름 · 사각형(outline) · 스캔 줄. 표의 차례가 검사 차례다. 크기가 제각각인 구역 · 뺀 구역 ·
              구역마다 다른 경로를 시험한다. 스캔 줄은 한 줄에 「시작 x, 끝 x, 높이 y」 또는 높이만 적는다. 비우면
              화면의 공통 값(이동높이 · 오르는 높이)을 쓴다. 경로는 규격대로 구역마다 prepare · start 에 실린다 —
              plan_info 에는 경로를 싣는 칸이 없다.
  홀더 여백   구역 사각형(outline)에서 홀더 중심이 지나는 범위(area)까지의 거리. 0 이면 둘이 같다.
  벽 두께     어느 모양이든 geometry.thickness 로 싣는다(상단면은 필수). 비우면 싣지 않는다.

  버튼        query · calibrate · prepare · start · pause · resume(리스타트) · abort(스탑) · reset(장애 해제) ·
              initialize(초기화) · home · mark · 구역 배치 보내기 · 지우기, 구역 앞 · 뒤, 자동 진행(query → plan_info →
              calibrate → 구역마다 prepare → start [→ initialize] → 배치 지움)
  if-0.14     자동 진행은 이동을 시키는 명령(calibrate · prepare) 직전에 브릿지처럼 query 로 home(이동 안전
              자세)을 본다. deployed 면 evt/home 이 home 이 되기를 timings.home_within_ms(없으면 30 초)까지
              기다리고, 그래도 아니면 보내지 않고 멈춘다. 준비가 끝난(ready) 구역의 start 는 확인하지 않는다.
              home 기능을 선언하지 않았고 evt/home 도 본 적 없는 장비는 확인하지 않는다. evt/info timings 를 로그에 보인다.
  모양마다    구역 계획 · 스캔 · 작업 · 마킹 점은 모재 모양마다 따로 남는다. 마킹 점은 「마킹 점 편집」 창에서 적는다.
  보임        미리보기(펼친 모재 위 구역 — 눌러서 고른다), RCS 상태(evt/status · progress · contact ·
              home), 명령별 마지막 결과, 송수신 로그

규격: 요청 doosan/robot/req/<명령> {timestamp, content}, 답 erut/<장치>/res · erut/<장치>/evt/…
(evt/status 만 칸이 맨 바깥). 결과는 맨 바깥 status_code, 까닭은 content.error{code, name, detail}.

실행:
    python3 mqtt_test/erut_sim.py                 # WSL · 리눅스 (tkinter + paho-mqtt)
    mqtt_test/win_sim.sh erut_sim                 # WSL 에서 마우스 포인터가 안 보일 때 Windows 로
브로커 계정 · 비밀번호는 화면에서만 넣는다 — 파일에 적지 않는다.
다른 PC 의 RCS 로 보내려면 그 RCS 가 붙은 브로커(ERUT 시험 브로커 등)에 같은 장치 ID 로 붙는다 — 현장 PC 의 mosquitto 는
그 PC 안(localhost)에서만 받는다.
"""

from __future__ import annotations

import json
import math
import os
import queue
import re
import time
import uuid
from dataclasses import asdict, dataclass, replace
from pathlib import Path
from typing import Any, Callable

REQ_PREFIX = "doosan/robot/req/"
ERUT_STATUS = "erut/status"
HEARTBEAT_MS = 5000
#: RCS 연결 설정 「ERUT 장치 ID」 기본값과 같게(2026-12-01 — 예전 robot1 이면 RCS 답을 못 받았다).
DEVICE_DEFAULT = "3S"
#: 모든 장치의 답 · 이벤트를 받는다 — 장치 ID 가 달라도 알아채고 맞춘다.
SUBSCRIBE_TOPIC = "erut/+/#"
DEVICE_TOPIC = re.compile(r"^erut/([^/]+)/.+$")
BROKER_DEFAULT = "127.0.0.1"
# win_sim.sh 로 Windows 에서 띄우면 1884 (Windows 쪽 1883 은 Windows mosquitto 몫).
PORT_DEFAULT = int(os.environ.get("SIM_MQTT_PORT", "1883"))
SHAPE_CYLINDER, SHAPE_PLATE, SHAPE_TOP = "cylinder", "curved_plate", "cylinder_top"
SHAPE_FLAT = "flat_plate"
SHAPE_NAMES = {SHAPE_CYLINDER: "원통", SHAPE_PLATE: "곡판", SHAPE_TOP: "원통 상단면", SHAPE_FLAT: "평판"}
#: 평판의 거치 방식(if-0.21 제안) — 세움 · 눕힘.
MOUNT_TYPES = ("standing", "lying")
#: 줄 목록을 만들 때의 안전 한도 — 장비 한도(scan_lines_max)와는 따로다.
LINES_LIMIT = 400
#: 구역을 나누는 방법 — 격자로 / 구역 계획 표에 직접.
MODE_GRID, MODE_TABLE = "grid", "table"
#: 구역 이름(zone_id)에 쓸 수 있는 글자 · 길이 — 규격의 job_id 와 같다.
ZONE_NAME = re.compile(r"[A-Za-z0-9_#-]{1,64}")
#: 모재 모양마다 따로 두는 칸(2026-12-30) — 구역 계획 · 스캔 · 작업 · 마킹. 모재 치수는 같은 몸체라 함께 쓴다.
#: 구역 표(zone_rows)와 고른 구역(section)도 모양마다 따로다.
PROFILE_DEFAULTS = {
    "start_x": "0", "start_y": "0", "cell_w": "600", "cell_h": "800", "columns": "2", "rows": "2", "overlap": "20",
    "margin_x": "0", "margin_y": "0", "zone_mode": MODE_GRID,
    "pitch_left": "30", "pitch_right": "30", "speed_mm_s": "100", "speed_pct": "100", "channels": "5",
    "job_base": "jb00000001", "line_rises": "",
    "mark_text": "", "mark_method": "paint", "mark_marker": "erut",
}
#: req/mark marker — erut = 장비는 점에 서고 ERUT 가 찍는다, device = 장비가 찍는다(3S 는 501).
MARKERS = ("erut", "device")
#: 0.20 전 저장값(속도 % 하나)을 두 칸으로 옮길 때의 100 % — 그때 RCS 가 알리던 scan_speed_max_mm_s.
OLD_SPEED_TOP_MM_S = 150.0
#: evt/info 에 정지 시간이 없을 때 섰다는 신호를 기다리는 시간 [s] (값 사전 timings.stop_latency_ms).
STOP_WAIT_S = 30.0
#: 시간이 지나 query 로 물은 뒤 답을 기다리는 시간 [s].
STOP_ASK_S = 10.0
#: 이 시뮬레이터가 따르는 규격 판 — 장비 evt/info interface_version 과 견주어 로그에 보인다.
INTERFACE_VERSION = "0.21"


def job_stamp(seconds: float | None = None) -> str:
    """if-0.15 job_id 꼬리 — 검사를 시작한 시각(UTC). ERUT Q-59 예 jb-A-01-t261206053005Z 의 「t…Z」."""
    return time.strftime("t%y%m%d%H%M%SZ", time.gmtime(time.time() if seconds is None else seconds))


def version_tuple(text: Any) -> tuple[int, ...]:
    """「0.15」 → (0, 15). 자리마다 정수로 견준다(0.10 은 0.9 다음). 읽지 못하면 빈 튜플."""
    try:
        return tuple(int(part) for part in str(text).strip().split("."))
    except ValueError:
        return ()


def utc_ms() -> int:
    """ERUT 규격의 timestamp — UTC 밀리초 숫자."""
    return int(time.time() * 1000)


def topic_device(topic: str) -> str:
    """erut/<장치>/… 의 장치 ID. ERUT 자신의 erut/status 등 장치가 없는 토픽이면 빈 글자."""
    match = DEVICE_TOPIC.match(topic)
    return match.group(1) if match else ""


# ================================================================== 검사 계획 (화면 없이 쓰는 부분)
@dataclass
class Section:
    """구역 하나 = job 하나. 좌표는 펼친 검사면 mm(x 원주 · 곡판 가로, y 높이)."""

    index: int
    column: int
    row: int
    x0: float
    y0: float
    x1: float
    y1: float
    name: str = ""                   # 직접 입력한 구역 이름 — 비었으면 격자 자리로 짓는다
    path: str = ""                   # 직접 입력한 스캔 줄 — 비었으면 화면의 공통 값

    @property
    def label(self) -> str:
        """구역 이름 = zone_id. 26열을 넘으면 AA, AB … — 목록 안에서 겹치면 RCS 가 400 으로 거절한다."""
        if self.name:
            return self.name
        letters, column = "", self.column + 1
        while column:
            column, rest = divmod(column - 1, 26)
            letters = chr(65 + rest) + letters
        return f"{letters}-{self.row + 1:02d}"

    @property
    def width(self) -> float:
        return self.x1 - self.x0

    @property
    def height(self) -> float:
        return self.y1 - self.y0


@dataclass
class ZoneRow:
    """「구역 계획」 표의 한 줄 — 구역 사각형(outline)과 그 구역의 스캔 줄."""

    zone_id: str
    x0: float
    y0: float
    x1: float
    y1: float
    path: str = ""


def read_zone_rows(raw: Any) -> list[ZoneRow]:
    """저장 파일의 zone_rows → 표. 읽지 못하는 줄은 버린다."""
    rows = []
    for item in raw if isinstance(raw, list) else []:
        try:
            rows.append(ZoneRow(str(item["zone_id"]), *(float(item[key]) for key in ("x0", "y0", "x1", "y1")),
                                path=str(item.get("path") or "")))
        except (TypeError, KeyError, ValueError, AttributeError):
            continue
    return rows


def read_path(text: str, left: float, right: float) -> list[tuple[float, float, float]] | None:
    """「스캔 줄」 칸 → [(시작 x, 끝 x, 높이 y)]. 비었으면 [], 잘못 적었으면 None.

    한 줄에 「시작 x, 끝 x, 높이 y」 또는 높이 y 만 적는다. 높이만 적은 줄은 앞 줄이 끝난 쪽에서 반대쪽 끝으로
    간다(첫 줄은 왼쪽 끝에서). 규격에 어긋난 줄도 그대로 돌려준다 — 장비가 거절하는지 시험할 수 있게.
    """
    out: list[tuple[float, float, float]] = []
    for row in text.splitlines():
        words = [w for w in re.split(r"[,;\s]+", row.strip()) if w]
        if not words:
            continue
        try:
            values = [float(w) for w in words]
        except ValueError:
            return None
        if len(values) not in (1, 3) or not all(math.isfinite(v) for v in values):
            return None
        if len(values) == 1:
            at_right = bool(out) and abs(out[-1][1] - right) < abs(out[-1][1] - left)
            values = [right, left, values[0]] if at_right else [left, right, values[0]]
        out.append((values[0], values[1], values[2]))
    return out


def read_marks(text: str) -> list[dict] | None:
    """「마킹 점」 칸 → req/mark points [{id, x, y}]. 비었으면 [], 잘못 적었으면 None.

    한 줄에 「이름, x, y」 또는 「x, y」(이름은 p1 · p2 … 줄 차례).
    """
    points = []
    for row in text.splitlines():
        words = [w for w in re.split(r"[,;\s]+", row.strip()) if w]
        if not words:
            continue
        if len(words) == 2:
            words = [f"p{len(points) + 1}", *words]
        try:
            name, x, y = words[0], float(words[1]), float(words[2])
        except (ValueError, IndexError):
            return None
        if len(words) != 3 or not (math.isfinite(x) and math.isfinite(y)):
            return None
        points.append({"id": name, "x": _int_or_float(x), "y": _int_or_float(y)})
    return points


def ring_profile(diameter: float, thickness: float | None) -> dict[str, str]:
    """원통 상단면을 처음 고를 때의 값 — 한 바퀴를 600 mm 안쪽으로 고르게 나누고 폭(벽 두께) 전체를 훑는다.

    둘레는 벽 두께 한가운데 원 π × (지름 − 두께). 줄 간격 10 mm · 8채널은 규격 예시 값이다.
    """
    width = thickness if thickness and thickness > 0 else 50.0
    around, overlap = math.pi * max(diameter - width, 1.0), 20
    columns = max(1, math.ceil(around / (600 - overlap)))
    return {**PROFILE_DEFAULTS, "cell_w": str(math.ceil(around / columns) + overlap), "cell_h": f"{width:g}",
            "columns": str(columns), "rows": "1", "overlap": str(overlap), "pitch_left": "10", "pitch_right": "10",
            "speed_mm_s": "40", "speed_pct": "50", "channels": "8", "job_base": "jb-T01"}


def pitch_heights(height: float, pitch_left: float, pitch_right: float) -> list[float]:
    """좌 · 우 끝 이동높이로 훑는 줄 높이(구역 아래 끝 = 0) — 값 사전 「스캔 경로」의 규칙.

    첫 줄은 왼쪽 끝에서 시작한다. 오른쪽 끝에서 pitch_right, 왼쪽 끝에서 pitch_left 만큼 오르고(0 이면 같은 높이를
    되돌아 훑는다) 위 끝을 넘는 상승은 위 끝까지로 줄인다.
    """
    left, right = round(pitch_left, 1), round(pitch_right, 1)
    out = [0.0]
    if height <= 0 or left < 0 or right < 0 or left + right <= 0:
        return out
    while len(out) < LINES_LIMIT:
        rise = right if len(out) % 2 else left
        if rise > 0 and out[-1] >= height - 0.001:
            break
        out.append(min(out[-1] + rise, float(height)))
    return out


@dataclass
class Plan:
    """화면에 넣은 값 한 벌."""

    shape: str = SHAPE_CYLINDER
    diameter: float = 2500.0
    height: float = 6000.0
    thickness: float | None = None   # 벽 두께(상단면이면 폭) — None 이면 싣지 않는다. 상단면은 필수다
    width: float = 1500.0            # 곡판 가로(펼친 길이) — 원통은 쓰지 않는다
    mount_height: float | None = 0.0   # 거치 높이(바닥 → 지그 윗면 = RCS 스캔 시작 높이) — None 이면 싣지 않는다
    start_x: float = 0.0
    start_y: float = 0.0
    cell_w: float = 600.0
    cell_h: float = 800.0
    columns: int = 2
    rows: int = 2
    overlap: int = 20
    pitch_left: float = 30.0
    pitch_right: float = 30.0
    speed_mm_s: float | None = 100.0   # 스캔 줄 속도 — None 이면 싣지 않는다
    speed_pct: float | None = 100.0    # 그 밖의 동작 비율 — None 이면 싣지 않는다
    channels: str = "5"              # 빈 글자면 holder 를 싣지 않는다
    job_base: str = "jb00000001"
    line_rises: str = ""             # 줄마다 오르는 높이 「17, 16, 167」 — 비우면 pitch 두 값으로 보낸다(if-0.21)
    mount_type: str = MOUNT_TYPES[0]   # 평판의 거치 방식(if-0.21)
    margin_x: float = 0.0            # 구역 사각형(outline) → 홀더 중심 범위(area) 여백, 좌우
    margin_y: float = 0.0            # 〃 상하
    zone_rows: list[ZoneRow] | None = None   # 직접 입력한 구역 — None 이면 격자로 나눈다
    mark_text: str = ""              # 마킹 점 — 비우면 고른 구역 안 두 점
    mark_method: str = "paint"
    mark_marker: str = MARKERS[0]

    @property
    def plate(self) -> bool:
        return self.shape == SHAPE_PLATE

    @property
    def flat(self) -> bool:
        return self.shape == SHAPE_FLAT

    @property
    def panel(self) -> bool:
        """가로가 정해져 감기지 않는 판(곡판 · 평판)."""
        return self.plate or self.flat

    def rises(self) -> list[float] | None:
        """「줄마다 오르는 높이」 칸 → 수 목록. 비었으면 [], 잘못 적었으면 None."""
        words = [w for w in re.split(r"[,\s·/]+", self.line_rises.strip()) if w]
        try:
            values = [float(w) for w in words]
        except ValueError:
            return None
        if values and (not all(math.isfinite(v) and v >= 0 for v in values) or sum(values) <= 0):
            return None
        return values

    def reach(self, section: Section) -> tuple[int, int, int, int]:
        """홀더 중심이 지나는 범위 (x0, y0, x1, y1) — 구역 사각형에서 홀더 여백을 뺀 정수 mm."""
        return (round(section.x0 + self.margin_x), round(section.y0 + self.margin_y),
                round(section.x1 - self.margin_x), round(section.y1 - self.margin_y))

    def line_ys(self, section: Section) -> list[float]:
        """오르는 높이를 차례로 되풀이해 구역 세로 안에 드는 줄 높이(모재 y). 그 칸을 안 쓰면 []."""
        rises = self.rises()
        if not rises:
            return []
        _x0, y0, _x1, top = self.reach(section)
        out = [float(y0)]
        while len(out) < LINES_LIMIT:
            y = round(out[-1] + rises[(len(out) - 1) % len(rises)], 1)
            if y > top + 1e-6:
                break
            out.append(y)
        return out

    def _zigzag(self, section: Section, ys: list[float]) -> list[tuple[float, float, float]]:
        """줄 높이 → (시작 x, 끝 x, y). 왼쪽 끝에서 시작해 번갈아 훑는다."""
        left, _y0, right, _y1 = self.reach(section)
        return [(right, left, y) if k % 2 else (left, right, y) for k, y in enumerate(ys)]

    def listed(self, section: Section) -> list[tuple[float, float, float]]:
        """줄 목록(scan.lines)으로 보낼 줄 — 그 구역에 적은 줄이 먼저, 없으면 공통 오르는 높이. 안 쓰면 []."""
        left, _y0, right, _y1 = self.reach(section)
        return read_path(section.path, left, right) or self._zigzag(section, self.line_ys(section))

    def path(self, section: Section) -> list[tuple[float, float, float]]:
        """그 구역에서 홀더 중심이 훑는 줄 전부 — 줄 목록이 없으면 좌 · 우 끝 이동높이로 센다(미리보기)."""
        _x0, y0, _x1, y1 = self.reach(section)
        return self.listed(section) or self._zigzag(
            section, [y0 + y for y in pitch_heights(y1 - y0, self.pitch_left, self.pitch_right)])

    def area(self, section: Section) -> dict:
        """area(정수 mm) — 홀더 중심이 지나는 범위. 줄 목록이면 줄을 모두 감싸는 가장 작은 사각형이다."""
        x0, y0, x1, y1 = self.reach(section)
        lines = self.listed(section)
        if len(lines) > 1:
            xs = [x for line in lines for x in line[:2]]
            ys = [line[2] for line in lines]
            x0, x1 = round(min(xs)), round(max(xs))
            y0, y1 = math.floor(min(ys) + 1e-6), math.ceil(max(ys) - 1e-6)
        return {"start": {"x": x0, "y": y0}, "end": {"x": x1, "y": y1}}

    def lines(self, section: Section) -> list[dict]:
        """scan.lines — 훑는 차례대로. 줄 목록을 쓰지 않는 구역이면 []."""
        return [{"start": {"x": _int_or_float(a), "y": _int_or_float(y)},
                 "end": {"x": _int_or_float(b), "y": _int_or_float(y)}} for a, b, y in self.listed(section)]

    def zones(self) -> list[dict]:
        """req/plan_info zones — outline 은 구역 사각형, area 는 그 구역의 start 에 실을 값이다."""
        return [{"zone_id": s.label,
                 "outline": {"start": {"x": _int_or_float(s.x0), "y": _int_or_float(s.y0)},
                             "end": {"x": _int_or_float(s.x1), "y": _int_or_float(s.y1)}},
                 "area": self.area(s)} for s in self.sections()]

    @property
    def top(self) -> bool:
        return self.shape == SHAPE_TOP

    @property
    def surface(self) -> str:
        """검사면 — 상단면은 모양과 짝(top)이고 나머지는 바깥면이다(if-0.20)."""
        return "top" if self.top else "outer"

    def marks(self, section: Section | None) -> list[dict] | None:
        """req/mark points — 적은 점, 비웠으면 고른 구역 안 두 점(가로 30 % · 70 %, 세로 가운데). 잘못 적었으면 None."""
        points = read_marks(self.mark_text)
        if points or points is None or section is None:
            return points
        y = round(section.y0 + section.height / 2.0)
        return [{"id": f"p{k}", "x": round(section.x0 + section.width * share), "y": y}
                for k, share in ((1, 0.3), (2, 0.7))]

    def mark_problems(self) -> list[str]:
        """적은 마킹 점이 규격에 맞는지(탭2 req/mark — id · 정수 x · y, area 와 같은 기준)."""
        points = read_marks(self.mark_text)
        if points is None:
            return ["한 줄에 「이름, x, y」 또는 「x, y」 로 적습니다 — 고치기 전에는 보내지 않습니다"]
        notes = []
        names = [pt["id"] for pt in points]
        twice = sorted({name for name in names if names.count(name) > 1})
        if twice:
            notes.append(f"점 이름이 겹칩니다 — {_some(twice)}")
        loose = [pt["id"] for pt in points if not (isinstance(pt["x"], int) and isinstance(pt["y"], int))]
        if loose:
            notes.append(f"x · y 는 정수 mm 여야 합니다 — {_some(loose)}")
        width, height = self.surface_width(), self.surface_height()
        out = [pt["id"] for pt in points
               if not (0 <= pt["x"] <= width if self.panel else 0 <= pt["x"] < width) or not 0 <= pt["y"] <= height]
        if out:
            notes.append(f"검사면 밖입니다(x 0~{width:,.0f}, y 0~{height:,.0f}) — {_some(out)}")
        if self.mark_marker != "erut" and points:
            notes.append("marker=device 는 장비가 직접 찍는 방식입니다 — 3S 장비는 501 로 거절합니다")
        return notes

    def axes_text(self) -> str:
        """이 모양에서 x · y 가 무엇인지 한 줄로(값 사전 「좌표」)."""
        width, height = self.surface_width(), self.surface_height()
        if self.top:
            return (f"x = 벽 두께 한가운데 둘레 0~{width:,.0f} · y = 바깥 가장자리 0 → 안쪽 {height:g}"
                    " (구역 세로 · 이동높이도 안쪽 방향)")
        if self.panel:
            return f"x = 판 왼쪽 끝 0~{width:,.0f} · y = 아래 끝 0 → 위 {height:,.0f}"
        return f"x = 바깥 둘레 0~{width:,.0f} · y = 모재 아래 끝 0 → 위 {height:,.0f}"

    def surface_width(self) -> float:
        """펼친 검사면 가로 — 원통은 둘레 π × 지름, 상단면은 벽 두께 한가운데 원의 둘레, 곡판 · 평판은 판 가로."""
        if self.panel:
            return self.width
        return math.pi * (self.diameter - ((self.thickness or 0.0) if self.top else 0.0))

    def surface_height(self) -> float:
        """검사면 세로 — 모재 높이, 상단면은 폭(벽 두께)."""
        return (self.thickness or 0.0) if self.top else self.height

    def geometry(self) -> dict:
        """geometry 묶음(if-0.13). 곡판 · 평판만 width 를 싣는다. 거치 높이 · 벽 두께는 넣었을 때만."""
        geometry: dict[str, Any] = {"shape": self.shape, "diameter": _int_or_float(self.diameter),
                                    "height": _int_or_float(self.height)}
        if self.flat:
            geometry.pop("diameter")                      # 평판은 지름이 없다(if-0.21)
            geometry["mount_type"] = self.mount_type
        if self.panel:
            geometry["width"] = _int_or_float(self.width)
        if self.thickness is not None:                    # 상단면은 필수, 나머지는 선택(if-0.20)
            geometry["thickness"] = _int_or_float(self.thickness)
        if self.mount_height is not None:
            geometry["mount_height"] = _int_or_float(self.mount_height)
        return geometry

    def floor_mm(self, y: float) -> float:
        """검사면 y → 바닥 기준 높이 = 거치 높이 + y(RCS 가 구역 첫 줄 · 마킹 점 높이로 쓰는 값). 상단면은 늘 모재 위 끝."""
        return float(self.mount_height or 0.0) + float(self.height if self.top else y)

    def sections(self) -> list[Section]:
        """검사할 차례의 구역들 — 직접 입력했으면 표의 차례 그대로, 아니면 격자.

        격자는 열 우선, 아래에서 위로. 이웃 구역과 겹침만큼 당겨 잡는다(ERUT 화면의 타일 배치).

        곡판도 원통처럼 시작 x 부터 열을 나눈다 — QR 이 영점(x 0)이고 차량이 구역 가운데로 옮겨 간다
        (2026-11-30 ERUT Q-55 답). 예전에는 판 가운데 QR 앞에서 차량이 안 움직여 열이 1 개였다.
        """
        if self.zone_rows is not None:
            return [Section(i, 0, i, z.x0, z.y0, z.x1, z.y1, name=z.zone_id, path=z.path)
                    for i, z in enumerate(self.zone_rows)]
        columns = max(1, int(self.columns))
        rows = max(1, int(self.rows))
        step_x, step_y = self.cell_w - self.overlap, self.cell_h - self.overlap
        out = []
        for column in range(columns):
            for row in range(rows):
                x0 = self.start_x + column * step_x
                y0 = self.start_y + row * step_y
                out.append(Section(len(out), column, row, x0, y0, x0 + self.cell_w, y0 + self.cell_h))
        return out

    def job_id(self, index: int) -> str:
        """구역 job_id(규격 탭3 ④) — 끝 숫자를 구역 순번만큼 올린다. 보낼 때는 검사 시작 시각을 붙인다
        (if-0.15, Requests.content)."""
        base = self.job_base.strip() or "jb00000001"
        match = re.search(r"(\d+)$", base)
        if not match:
            return f"{base}-{index + 1}"
        number = int(match.group(1)) + index
        return f"{base[:match.start()]}{number:0{len(match.group(1))}d}"

    def problems(self, scan_speed_max: float = 0.0, area_limit: dict | None = None,
                 lines_max: int = 0) -> list[str]:
        """RCS 가 거절할 만한 값 — 보내기 전에 화면에 알린다(보내는 것은 막지 않는다).

        scan_speed_max · area_limit · lines_max(scan_lines_max) 는 장비가 evt/info 로 알린 값(모르면 견주지 않는다).
        """
        notes = []
        if (self.diameter <= 0 and not self.flat) or self.height <= 0:
            notes.append("지름 · 높이는 0 보다 커야 합니다")
        if self.mount_height is not None and self.mount_height < 0:
            notes.append("거치 높이는 0 이상이어야 합니다")
        if self.mount_height is None:
            notes.append("거치 높이가 비어 geometry 에 싣지 않습니다 — ERUT 는 늘 싣습니다(0 도). RCS 는 0 으로 봅니다")
        if self.plate and not 0 < self.width < math.pi * self.diameter:
            notes.append(f"곡판 가로는 0 초과 π × 지름({math.pi * self.diameter:,.0f}) 미만이어야 합니다")
        if self.flat and self.width <= 0:
            notes.append("평판 가로는 0 보다 커야 합니다")
        if self.top and self.thickness is None:
            notes.append("원통 상단면은 벽 두께가 있어야 합니다(400 E6001)")
        elif self.thickness is not None and self.thickness <= 0:
            notes.append("벽 두께는 0 보다 커야 합니다(400 E6001) — 안 실으려면 비우세요")
        elif self.thickness is not None and not self.flat and self.thickness >= self.diameter / 2:
            notes.append(f"벽 두께는 지름 / 2({self.diameter / 2:,.0f}) 미만이어야 합니다")
        if self.margin_x < 0 or self.margin_y < 0:
            notes.append("홀더 여백은 0 이상이어야 합니다")
        sections = self.sections()
        if not sections:
            notes.append("구역이 없습니다 — 「구역 · 작업 경로 편집」에서 구역을 넣으세요")
        areas = [self.area(s) for s in sections]
        sizes = [(a["end"]["x"] - a["start"]["x"], a["end"]["y"] - a["start"]["y"]) for a in areas]
        small = [s.label for s, (w, h) in zip(sections, sizes) if w <= 0 or h <= 0]
        if small:
            notes.append(f"구역 가로 · 세로는 (홀더 여백을 빼고) 0 보다 커야 합니다 — {_some(small)}")
        if self.overlap < 0:
            notes.append("겹침은 0 이상이어야 합니다")
        rises = self.rises()
        if rises is None:
            notes.append("줄마다 오르는 높이는 0 이상의 수를 쉼표로 적고 합이 0 보다 커야 합니다(예: 17, 16, 167) — "
                         "지금은 좌 · 우 끝 이동높이로 보냅니다")
        counts = {s.label: len(self.listed(s)) for s in sections}
        if rises and any(counts[s.label] < 2 and not s.path.strip() for s in sections):
            notes.append("줄 목록이 1줄뿐입니다 — 구역 세로보다 작은 상승이 있어야 합니다(2줄 이상)")
        if lines_max and counts and max(counts.values()) > lines_max:
            notes.append(f"스캔 줄 {max(counts.values())}개가 장비 한도 {lines_max}줄을 넘습니다(400 E6001, scan_lines_max)"
                         f" — {_some([name for name, n in counts.items() if n > lines_max])}")
        if self.zone_rows is not None:
            notes += self._zone_problems(sections)
        if not rises and (self.pitch_left < 0 or self.pitch_right < 0 or self.pitch_left + self.pitch_right <= 0):
            notes.append("좌 · 우 끝 이동높이는 0 이상이고 합이 0 보다 커야 합니다")
        if self.speed_mm_s is None and self.speed_pct is None:
            notes.append("스캔 속도 · 이동 비율 중 하나는 있어야 합니다")
        if self.speed_mm_s is not None and self.speed_mm_s <= 0:
            notes.append("스캔 속도는 0 보다 커야 합니다")
        elif self.speed_mm_s is not None and 0 < scan_speed_max < self.speed_mm_s:
            notes.append(f"스캔 속도 {self.speed_mm_s:g} mm/s 가 장비 최고 {scan_speed_max:g} 를 넘습니다(400 E6001)")
        if self.speed_pct is not None and not 0 < self.speed_pct <= 100:
            notes.append("이동 속도 비율은 0 초과 100 % 이하여야 합니다")
        elif self.speed_pct is not None and self.speed_pct < 2:
            notes.append("이동 속도 비율이 2 % 아래면 RCS 는 2 % 로 겁니다")
        channels = self.channels.strip()
        if channels and (not channels.isdigit() or int(channels) < 1):
            notes.append("홀더 채널 수는 1 이상의 정수(또는 비움)여야 합니다")
        if sections and max(s.y1 for s in sections) > self.surface_height() + 1e-6:
            notes.append(f"위 끝 {max(s.y1 for s in sections):,.0f} mm 가 {'벽 두께' if self.top else '모재 높이'} "
                         f"{self.surface_height():,.0f} 를 넘습니다")
        if not self.panel and sections and max(s.x0 for s in sections) >= self.surface_width():
            notes.append(f"시작 x 가 둘레 {self.surface_width():,.0f} 이상인 구역이 있습니다(시작 x 는 둘레 미만)")
        limit = area_limit or {}
        if limit.get("diameter") in (None, round(self.diameter)):      # 한계는 그 지름에서만 맞는다
            for name, size, key in (("가로", max([w for w, _h in sizes], default=0), "max_width"),
                                    ("세로", max([h for _w, h in sizes], default=0), "max_height")):
                if limit.get(key) and size > float(limit[key]):
                    notes.append(f"구역 {name} {size:,.0f} mm 가 장비 한도 {float(limit[key]):,.0f} 를 넘습니다(area_limit)")
        if self.panel and max([s.width for s in sections], default=0) > self.width:
            notes.append(f"{SHAPE_NAMES[self.shape]} 구역 가로가 판 가로보다 큽니다")
        if not self.panel and sections and max(s.x1 for s in sections) > self.surface_width() + 1e-6:
            notes.append(f"오른쪽 끝 {max(s.x1 for s in sections):,.0f} mm 가 둘레 "
                         f"{self.surface_width():,.0f} 를 넘습니다(이음매를 지나 감깁니다)")
        return notes

    def _zone_problems(self, sections: list[Section]) -> list[str]:
        """직접 입력한 구역의 이름 · 스캔 줄이 규격에 맞는지(규칙은 값 사전 「줄 목록」)."""
        notes = []
        names = [s.label for s in sections]
        twice = sorted({name for name in names if names.count(name) > 1})
        if twice:
            notes.append(f"구역 이름이 겹칩니다(400 E6001) — {_some(twice)}")
        wrong = [name for name in names if not ZONE_NAME.fullmatch(name)]
        if wrong:
            notes.append(f"구역 이름은 영문 · 숫자 · _ # - 로 64자까지입니다 — {_some(wrong)}")
        for section in sections:
            why = self.path_problem(section)
            if why:
                notes.append(f"{section.label} 스캔 줄 — {why}")
        return notes[:6]

    def path_problem(self, section: Section) -> str:
        """그 구역에 적은 스캔 줄이 거절당할 까닭. 비웠거나 괜찮으면 ""."""
        left, _y0, right, _y1 = self.reach(section)
        lines = read_path(section.path, left, right)
        if lines is None:
            return "한 줄에 「시작 x, 끝 x, 높이 y」 또는 높이만 적습니다. 지금은 공통 값으로 보냅니다"
        if not lines:
            return ""
        for k, (a, b, y) in enumerate(lines):
            if abs(a - b) <= 0.05:
                return f"{k + 1}번째 줄의 길이가 0 입니다(400)"
            if k and abs(a - lines[k - 1][1]) > 0.05:
                return f"{k + 1}번째 줄이 앞 줄이 끝난 x {lines[k - 1][1]:g} 에서 시작하지 않습니다(400)"
            if k and y < lines[k - 1][2] - 0.05:
                return f"{k + 1}번째 줄이 앞 줄보다 낮습니다(400)"
        if len(lines) < 2 or lines[-1][2] - lines[0][2] <= 0.05:
            return "2줄 이상, 서로 다른 높이가 둘 이상이어야 합니다(400)"
        area = self.area(section)
        x0, x1 = area["start"]["x"], area["end"]["x"]
        xs = [x for line in lines for x in line[:2]]
        if max(abs(min(xs) - x0), abs(max(xs) - x1), abs(lines[0][2] - area["start"]["y"])) > 0.05:
            return "양 끝 x 와 첫 줄 높이는 정수여야 합니다(400 — area 가 정수라 어긋납니다)"
        if lines[0][0] > lines[0][1]:
            return "오른쪽 끝에서 시작합니다 — RCS 는 아직 지원하지 않습니다(501)"
        if any(abs(abs(b - a) - (x1 - x0)) > 0.05 for a, b, _y in lines):
            return "구역 폭보다 짧은 줄이 있습니다 — RCS 는 아직 지원하지 않습니다(501)"
        return ""


def _some(names: list[str], limit: int = 4) -> str:
    """이름 몇 개만 — 「A-01, A-02 외 3개」."""
    return ", ".join(names[:limit]) + (f" 외 {len(names) - limit}개" if len(names) > limit else "")


def _text(value: float) -> str:
    """화면에 적는 수 — 0.1 mm 까지, 정수면 소수점 없이."""
    return str(_int_or_float(round(value, 1)))


def _int_or_float(value: float) -> int | float:
    return int(value) if float(value).is_integer() else float(value)


#: 「현재 값 저장」 파일(2026-11-24) — 저장소 밖(브로커 계정 · 비밀번호가 들어갈 수 있다). ERUT_SIM_SETTINGS 로 바꾼다.
SETTINGS_PATH = Path(os.environ.get("ERUT_SIM_SETTINGS")
                     or Path.home() / ".config" / "smr-erut-sim" / "settings.json")
#: 저장하는 체크박스(값 칸 self.v 는 전부 저장한다).
SAVED_FLAGS = ("heartbeat_on", "auto_marker", "skip_calibrated", "zoom", "auto_initialize", "show_path")


def save_settings(values: dict, path: Path = SETTINGS_PATH) -> Path:
    """값을 JSON 으로 남긴다(나만 읽게 0600)."""
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(values, ensure_ascii=False, indent=2), encoding="utf-8")
    os.chmod(tmp, 0o600)
    os.replace(tmp, path)
    return path


def load_settings(path: Path = SETTINGS_PATH) -> dict:
    """저장한 값(없거나 깨졌으면 빈 dict)."""
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


def split_old_speed(data: dict) -> dict:
    """0.20 전 저장값(속도 % 하나)이면 그때 보내던 스캔 속도(mm/s)를 채운다 — 이동 비율은 그대로 둔다."""
    if "speed_mm_s" in data or "speed_pct" not in data:
        return data
    try:
        speed = float(data["speed_pct"]) / 100.0 * OLD_SPEED_TOP_MM_S
    except (TypeError, ValueError):
        return data
    return {**data, "speed_mm_s": f"{speed:g}"}


class Requests:
    """요청 content 를 만든다 — req_id 는 보낼 때마다 새 번호.

    job_id(if-0.15)는 검사마다 다르다: 구역 job_id 뒤에 검사를 시작한 시각(UTC)을 붙인다. prepare 가 새 값을
    만들고 이어지는 start 는 그 값을 쓴다. prepare 없이 보내거나 이미 start 한 구역의 start 는 새 값을 만든다
    (같은 구역을 다시 검사). pause · resume · abort 는 그 구역의 지금 job_id 를 싣는다(없으면 싣지 않는다).
    """

    def __init__(self, clock: Callable[[], float] = time.time) -> None:
        self.seq = 0
        self.clock = clock
        #: 모양/구역 이름 → 지금 검사의 job_id(시각이 붙은 값). 순번이면 표에서 구역을 옮길 때 다른 구역 것이 된다.
        self.jobs: dict[str, str] = {}
        self._started: set[str] = set()
        self._last_stamp_s = -1
        #: 장비가 evt/info 에 plan_info 를 알렸으면 True — prepare · start 에 zone_id 를 싣는다(if-0.21).
        self.with_zone_id = False
        self._plan_info = ""                    # 마지막에 보낸 배치 — 값이 바뀌면 새 plan_id
        self._plan_number = 0

    def next_req_id(self) -> str:
        self.seq += 1
        return f"req-{time.strftime('%Y%m%d')}-{self.seq:06d}"

    @staticmethod
    def job_key(plan: Plan, section: Section) -> str:
        """옆면 A-01 과 상단면 A-01 은 다른 구역이다."""
        return f"{plan.shape}/{section.label}"

    def job_of(self, plan: Plan, section: Section) -> str:
        """그 구역의 지금 job_id. 아직 없으면 빈 글자."""
        return self.jobs.get(self.job_key(plan, section), "")

    def _new_job(self, plan: Plan, section: Section) -> str:
        """새 검사의 job_id. 같은 초에 두 번 만들면 다음 초를 쓴다 — 검사마다 다른 값이어야 한다."""
        seconds = max(int(self.clock()), self._last_stamp_s + 1)
        self._last_stamp_s = seconds
        name = self.job_key(plan, section)
        self.jobs[name] = f"{plan.job_id(section.index)}-{job_stamp(seconds)}"
        self._started.discard(name)
        return self.jobs[name]

    def job_for(self, action: str, plan: Plan, section: Section) -> str:
        """이 명령에 실을 job_id."""
        name = self.job_key(plan, section)
        if action == "prepare":
            return self._new_job(plan, section)
        if action == "start":
            job = self.jobs[name] if name in self.jobs and name not in self._started else self._new_job(plan, section)
            self._started.add(name)
            return job
        return self.jobs.get(name, "")

    def content(self, action: str, plan: Plan, section: Section | None) -> dict:
        c: dict[str, Any] = {"req_id": self.next_req_id()}
        if action in ("plan_info", "plan_clear"):
            return {**c, **self._plan_info_content(plan, clear=action == "plan_clear")}
        job_id = self.job_for(action, plan, section) if section is not None else ""
        if action == "calibrate":
            c["geometry"] = plan.geometry()
        elif action in ("prepare", "start") and section is not None:
            scan: dict[str, Any] = {"overlap": int(plan.overlap)}
            lines = plan.lines(section)
            if lines:
                scan["lines"] = lines                     # if-0.21 — 실으면 pitch 두 칸은 뺀다
            else:
                scan.update(pitch_left=_int_or_float(plan.pitch_left), pitch_right=_int_or_float(plan.pitch_right))
            # if-0.20 — 서로 별개의 값이다. 한쪽으로 다른 쪽을 계산하지 않고, 비운 칸은 싣지 않는다.
            if plan.speed_mm_s is not None:
                scan["speed_mm_s"] = _int_or_float(plan.speed_mm_s)
            if plan.speed_pct is not None:
                scan["speed_pct"] = _int_or_float(plan.speed_pct)
            c.update(job_id=job_id, surface=plan.surface,         # area 는 규격이 정수 mm 다
                     area=plan.area(section), scan=scan, geometry=plan.geometry())
            if self.with_zone_id:
                c["zone_id"] = section.label
            if plan.channels.strip():
                c["holder"] = {"channel_count": int(plan.channels.strip())}
        elif action == "mark":
            # 규격의 칸은 이 셋뿐이다 — 검사면(surface) · 모재(geometry)는 싣지 않는다.
            c.update(method=plan.mark_method.strip() or "paint", marker=plan.mark_marker,
                     points=plan.marks(section) or [])
        elif action in ("pause", "resume", "abort") and job_id:
            c["job_id"] = job_id
            if action == "pause":
                c["reason"] = "operator"
        return c

    def _plan_info_content(self, plan: Plan, clear: bool) -> dict:
        """req/plan_info(if-0.21) — 같은 배치를 다시 보내면 plan_id 가 같고, 값이 바뀌면 새 번호다. 지울 때는 빈 목록."""
        body: dict[str, Any] = {} if clear else {"surface": plan.surface, "geometry": plan.geometry(),
                                                 "zones": plan.zones()}
        key = json.dumps(body, sort_keys=True)
        if not clear and key != self._plan_info:
            self._plan_info = key
            self._plan_number += 1
        return {"plan_id": f"pl-{time.strftime('%Y%m%d')}-{max(self._plan_number, 1):02d}", "zones": [], **body}

    @staticmethod
    def message(content: dict) -> dict:
        return {"timestamp": utc_ms(), "content": content}


# ================================================================== MQTT
class MqttLink:
    """paho 클라이언트 — 받은 것은 큐로 넘긴다(Tk 는 주 스레드에서 꺼내 그린다)."""

    def __init__(self, events: "queue.Queue[tuple[str, Any]]") -> None:
        self.events = events
        self.client: Any | None = None
        self.connected = False
        self.device = DEVICE_DEFAULT

    def connect(self, host: str, port: int, device: str, user: str = "", password: str = "") -> str:
        """연결을 시작한다. 못 하면 까닭(글), 되면 빈 글자."""
        try:
            import paho.mqtt.client as mqtt
        except ImportError:
            return "paho-mqtt 가 없습니다 — pip install paho-mqtt"
        self.device = device
        kwargs: dict[str, Any] = {"client_id": f"erut-sim-{uuid.uuid4().hex[:8]}"}
        if hasattr(mqtt, "CallbackAPIVersion"):
            kwargs["callback_api_version"] = mqtt.CallbackAPIVersion.VERSION2
        client = mqtt.Client(**kwargs)
        if user:
            client.username_pw_set(user, password or None)
        client.on_connect = self._on_connect
        client.on_disconnect = self._on_disconnect
        client.on_message = self._on_message
        # ERUT 도 자기 생존을 알린다 — 끊기면 브로커가 offline 을 대신 낸다.
        client.will_set(ERUT_STATUS, json.dumps({"timestamp": utc_ms(), "state": "offline"}),
                        qos=1, retain=True)
        try:
            client.connect_async(host, int(port), 30)
        except Exception as exc:  # noqa: BLE001
            return f"연결 실패: {exc}"
        client.loop_start()
        self.client = client
        return ""

    def disconnect(self) -> None:
        if self.client is not None:
            if self.connected:
                self.client.publish(ERUT_STATUS, json.dumps({"timestamp": utc_ms(), "state": "offline"}),
                                    qos=1, retain=True)
            self.client.loop_stop()
            self.client.disconnect()
        self.client = None
        self.connected = False

    def publish(self, topic: str, payload: dict, retain: bool = False) -> bool:
        if self.client is None or not self.connected:
            return False
        self.client.publish(topic, json.dumps(payload, ensure_ascii=False), qos=1, retain=retain)
        return True

    def heartbeat(self) -> bool:
        return self.publish(ERUT_STATUS, {"timestamp": utc_ms(), "state": "online"}, retain=True)

    # paho 2.x(VERSION2) · 1.x 둘 다 받게 인자를 넉넉히 둔다.
    def _on_connect(self, client, _userdata, _flags, reason_code, *_rest) -> None:  # noqa: ANN001
        code = getattr(reason_code, "value", reason_code)
        if code not in (0, None) and str(reason_code) != "Success":
            self.events.put(("log", ("error", f"연결 거부 — {reason_code}")))
            return
        self.connected = True
        client.subscribe(SUBSCRIBE_TOPIC, qos=1)
        self.events.put(("connected", None))

    def _on_disconnect(self, _client, _userdata, *rest) -> None:  # noqa: ANN001
        self.connected = False
        self.events.put(("disconnected", rest[-2] if len(rest) >= 2 else rest[0] if rest else ""))

    def _on_message(self, _client, _userdata, msg) -> None:  # noqa: ANN001
        try:
            payload = json.loads(msg.payload.decode("utf-8"))
        except Exception:  # noqa: BLE001
            payload = msg.payload.decode("utf-8", "ignore")
        self.events.put(("message", (msg.topic, payload, bool(getattr(msg, "retain", False)))))


# ================================================================== 화면
def main() -> None:
    import tkinter as tk

    root = tk.Tk()
    root.configure(cursor="left_ptr")              # WSLg 에서 포인터가 사라지지 않게
    root.option_add("*Toplevel.cursor", "left_ptr")
    root.option_add("*Dialog.cursor", "left_ptr")
    ErutSimApp(root)
    root.mainloop()


class ErutSimApp:
    CANVAS_W, CANVAS_H = 600, 310

    def __init__(self, root) -> None:  # noqa: ANN001
        import tkinter as tk
        from tkinter import ttk

        self.tk, self.ttk = tk, ttk
        self.root = root
        root.title(f"ERUT 시뮬레이터 — MQTT 브릿지 대역 (if-{INTERFACE_VERSION})")
        root.geometry("1280x1000")
        root.minsize(1100, 900)
        self.events: queue.Queue[tuple[str, Any]] = queue.Queue()
        self.link = MqttLink(self.events)
        self.requests = Requests()
        self.section = 0
        self.done_jobs: set[str] = set()
        self._start_jobs: dict[str, str] = {}        # start req_id → job_id
        self.last_status: dict = {}
        self._wait: dict | None = None            # 자동 진행이 기다리는 답
        #: if-0.14 home 기능 — evt/info capabilities 에 home 이 있거나 evt/home 을 본 장비만 이동 전 확인을 한다.
        self.home_feature = False
        self.home_within_s = 30.0                 # evt/info timings.home_within_ms 가 오면 그 값
        #: 장비가 evt/info 로 알린 값 — 모르면 0 · 빈 값.
        self.scan_speed_max = 0.0
        self.area_limit: dict = {}
        self.shapes: list[str] = []
        self.lines_max = 0                        # scan_lines_max(if-0.21)
        self.stop_latency_s = STOP_WAIT_S
        self.initialize_stop_latency_s = STOP_WAIT_S
        self._stop_watch: dict | None = None      # pause · abort · resume 뒤 activity 가 바뀌기를 보는 중
        self._auto_steps: list[Callable[[], None]] = []
        self._redraw_pending = False
        self._log_lines: dict[str, str] = {}

        s = tk.StringVar
        self.v = {
            "host": s(value=BROKER_DEFAULT), "port": s(value=str(PORT_DEFAULT)), "user": s(value=""),
            "password": s(value=""), "device": s(value=DEVICE_DEFAULT),
            "shape": s(value=SHAPE_CYLINDER), "diameter": s(value="2500"), "height": s(value="6000"),
            "width": s(value="1500"), "thickness": s(value="50"), "mount_height": s(value="0"),
            "mount_type": s(value=MOUNT_TYPES[0]),
            **{key: s(value=value) for key, value in PROFILE_DEFAULTS.items()},
        }
        #: 지금 고르지 않은 모양들의 구역 계획 · 스캔 · 마킹 값 — 모양을 바꾸면 화면의 값과 바꿔 넣는다.
        self.profiles: dict[str, dict] = {}
        self._shape = SHAPE_CYLINDER              # 화면의 값이 어느 모양 것인가
        self._loading = False                     # 저장값을 넣는 중 — 모양이 바뀌어도 값을 바꿔 넣지 않는다
        #: 「구역 계획」 표(2026-12-30) — 「직접 입력」일 때만 쓴다. 격자로 돌아가도 지우지 않는다.
        self.zone_rows: list[ZoneRow] = []
        self.zone_editor: ZoneEditor | None = None
        self.mark_editor: MarkEditor | None = None
        self.show_path = tk.BooleanVar(value=True)
        self.heartbeat_on = tk.BooleanVar(value=True)
        self.auto_marker = tk.BooleanVar(value=True)
        self.skip_calibrated = tk.BooleanVar(value=True)
        self.zoom = tk.BooleanVar(value=True)
        self.auto_initialize = tk.BooleanVar(value=False)
        #: evt/info capabilities(if-0.17 — initialize 를 선언하지 않은 장비에는 브릿지가 보내지 않는다).
        self.capabilities: list[str] = []
        self.conn_text = s(value="연결 안 됨")
        self.section_text = s(value="")
        self.problem_text = s(value="")
        self.axes_text = s(value="")
        self.mark_summary = s(value="")
        self.status_vars = {key: s(value="-") for key in (
            "link", "activity", "calibrated", "job", "progress", "contact", "home", "battery", "auto")}
        self.saved_text = s(value="")
        loaded = self._apply_saved(load_settings())
        if not self.v["mount_height"].get().strip():
            self.v["mount_height"].set("0")      # 예전 저장값(빈칸) — ERUT 는 늘 싣는다(if-0.17 기준)

        self._build()
        if loaded:
            self._log("info", f"저장값을 불러왔습니다 — {SETTINGS_PATH}")
        for var in self.v.values():
            var.trace_add("write", lambda *_a: self._schedule_redraw())
        self.v["shape"].trace_add("write", lambda *_a: self._shape_changed())
        self._redraw()
        root.after(100, self._pump)
        root.protocol("WM_DELETE_WINDOW", self._close)

    # ------------------------------------------------------------------ 화면 만들기
    def _build(self) -> None:
        tk, ttk = self.tk, self.ttk
        outer = ttk.Frame(self.root, padding=8)
        outer.pack(fill=tk.BOTH, expand=True)
        outer.columnconfigure(0, weight=0)
        outer.columnconfigure(1, weight=1)
        outer.rowconfigure(3, weight=1)

        conn = ttk.LabelFrame(outer, text="MQTT 브로커", padding=6)
        conn.grid(row=0, column=0, columnspan=2, sticky=tk.EW, pady=(0, 6))
        items = (("주소", "host", 14), ("포트", "port", 6), ("계정", "user", 10),
                 ("비밀번호", "password", 10), ("장치 ID", "device", 9))
        col = 0
        for label, key, width in items:
            ttk.Label(conn, text=label).grid(row=0, column=col, padx=(0, 3))
            entry = ttk.Entry(conn, textvariable=self.v[key], width=width,
                              show="*" if key == "password" else "")
            entry.grid(row=0, column=col + 1, padx=(0, 10))
            col += 2
        self.connect_btn = ttk.Button(conn, text="연결", command=self._connect)
        self.connect_btn.grid(row=0, column=col)
        self.disconnect_btn = ttk.Button(conn, text="끊기", command=self._disconnect, state=tk.DISABLED)
        self.disconnect_btn.grid(row=0, column=col + 1, padx=(4, 10))
        ttk.Checkbutton(conn, text="생존 신호(erut/status 5초)", variable=self.heartbeat_on).grid(
            row=0, column=col + 2)
        ttk.Label(conn, textvariable=self.conn_text, foreground="#a33").grid(
            row=1, column=0, columnspan=6, sticky=tk.W, pady=(4, 0))
        # 현재 값 저장 · 불러오기(2026-11-24) — 브로커 · 모재 · 구역 · 스캔 · 체크박스 전부. 켤 때 저장값을 불러온다.
        keep = ttk.Frame(conn)
        keep.grid(row=1, column=6, columnspan=col, sticky=tk.W, pady=(4, 0))
        ttk.Button(keep, text="현재 값 저장", command=self._save_values).pack(side=tk.LEFT)
        ttk.Button(keep, text="저장값 불러오기", command=self._load_values).pack(side=tk.LEFT, padx=6)
        ttk.Label(keep, textvariable=self.saved_text, foreground="#666").pack(side=tk.LEFT)

        # ---- 값
        params = ttk.Frame(outer)
        params.grid(row=1, column=0, sticky=tk.NSEW, padx=(0, 8))
        material = ttk.LabelFrame(params, text="모재 (geometry)", padding=6)
        material.pack(fill=tk.X)
        ttk.Radiobutton(material, text="원통", value=SHAPE_CYLINDER, variable=self.v["shape"]).grid(
            row=0, column=0, sticky=tk.W)
        ttk.Radiobutton(material, text="곡판", value=SHAPE_PLATE, variable=self.v["shape"]).grid(
            row=0, column=1, sticky=tk.W)
        ttk.Radiobutton(material, text="원통 상단면", value=SHAPE_TOP, variable=self.v["shape"]).grid(
            row=0, column=2, columnspan=2, sticky=tk.W)
        ttk.Radiobutton(material, text="평판", value=SHAPE_FLAT, variable=self.v["shape"]).grid(
            row=1, column=0, sticky=tk.W)
        ttk.Label(material, text="거치 방식").grid(row=1, column=1, sticky=tk.E)
        ttk.Combobox(material, textvariable=self.v["mount_type"], values=MOUNT_TYPES, state="readonly",
                     width=10).grid(row=1, column=2, columnspan=2, sticky=tk.W, padx=(4, 0))
        self._fields(material, 2, (("지름 diameter", "diameter"), ("높이 height", "height"),
                                   ("판 가로 width", "width"), ("거치 높이(시작 높이)", "mount_height"),
                                   ("벽 두께 thickness", "thickness")))
        self.grid_frame = grid = ttk.LabelFrame(params, text="구역 계획 (구역 = job)", padding=6)
        grid.pack(fill=tk.X, pady=(6, 0))
        mode = ttk.Frame(grid)
        mode.grid(row=0, column=0, columnspan=4, sticky=tk.EW)
        ttk.Radiobutton(mode, text="격자로 나누기", value=MODE_GRID, variable=self.v["zone_mode"]).pack(side=tk.LEFT)
        ttk.Radiobutton(mode, text="직접 입력", value=MODE_TABLE, variable=self.v["zone_mode"],
                        command=self._edit_zones).pack(side=tk.LEFT, padx=8)
        ttk.Button(mode, text="구역 · 작업 경로 편집…", command=self._edit_zones).pack(side=tk.LEFT)
        self._fields(grid, 1, (("시작 x", "start_x"), ("시작 y", "start_y"), ("구역 가로", "cell_w"),
                               ("구역 세로", "cell_h"), ("열", "columns"), ("행", "rows"),
                               ("겹침 overlap", "overlap"), None, ("홀더 여백 좌우", "margin_x"),
                               ("홀더 여백 상하", "margin_y")))
        self.ring_btn = ttk.Button(grid, text="지름 · 두께로 한 바퀴 채우기", command=self.fill_ring)
        self.ring_btn.grid(row=4, column=2, columnspan=2, sticky=tk.W)      # 겹침 옆 빈 자리 — 상단면에서만 보인다
        self.scan_frame = scan = ttk.LabelFrame(params, text="스캔 · 작업", padding=6)
        scan.pack(fill=tk.X, pady=(6, 0))
        self._fields(scan, 0, (("왼쪽 끝 이동높이", "pitch_left"), ("오른쪽 끝 이동높이", "pitch_right"),
                               ("스캔 속도 mm/s", "speed_mm_s"), ("이동 속도 비율 %", "speed_pct"), ("홀더 채널 수", "channels"),
                               ("Job ID 시작", "job_base")))
        # if-0.21 줄 목록 — 넣으면 위의 두 이동높이 대신 scan.lines 를 싣는다.
        ttk.Label(scan, text="줄마다 오르는 높이").grid(row=3, column=0, sticky=tk.W, pady=2)
        ttk.Entry(scan, textvariable=self.v["line_rises"]).grid(
            row=3, column=1, columnspan=3, sticky=tk.EW, padx=(4, 10), pady=2)
        ttk.Label(scan, text="예: 17, 16, 167 → scan.lines (비우면 좌 · 우 끝 이동높이)", foreground="#666").grid(
            row=4, column=0, columnspan=4, sticky=tk.W)
        self.mark_frame = mark = ttk.LabelFrame(params, text="마킹", padding=6)
        mark.pack(fill=tk.X, pady=(6, 0))
        ttk.Button(mark, text="마킹 점 편집…", command=self._edit_marks).pack(side=tk.LEFT)
        ttk.Label(mark, textvariable=self.mark_summary, wraplength=310, justify=tk.LEFT).pack(side=tk.LEFT, padx=8)
        ttk.Label(params, textvariable=self.problem_text, foreground="#b40", wraplength=440,
                  justify=tk.LEFT).pack(fill=tk.X, pady=(6, 0))
        # ---- 미리보기 · 상태
        right = ttk.Frame(outer)
        right.grid(row=1, column=1, sticky=tk.NSEW)
        right.columnconfigure(0, weight=1)
        preview = ttk.LabelFrame(right, text="미리보기 — 펼친 검사면 (구역을 눌러 고른다)", padding=6)
        preview.grid(row=0, column=0, sticky=tk.EW)
        self.canvas = tk.Canvas(preview, width=self.CANVAS_W, height=self.CANVAS_H, bg="#fbfbf8",
                                highlightthickness=0)
        self.canvas.pack(fill=tk.X)
        self.canvas.bind("<Button-1>", self._click_canvas)
        nav = ttk.Frame(preview)
        nav.pack(fill=tk.X, pady=(4, 0))
        ttk.Button(nav, text="◀ 앞 구역", command=lambda: self._step_section(-1)).pack(side=tk.LEFT)
        ttk.Button(nav, text="다음 구역 ▶", command=lambda: self._step_section(1)).pack(side=tk.LEFT, padx=4)
        ttk.Checkbutton(nav, text="구역에 맞춰 확대", variable=self.zoom,
                        command=self._redraw).pack(side=tk.RIGHT)
        ttk.Checkbutton(nav, text="전체 작업 경로", variable=self.show_path,
                        command=self._redraw).pack(side=tk.RIGHT, padx=(0, 8))
        ttk.Label(preview, textvariable=self.section_text).pack(fill=tk.X, pady=(4, 0))
        ttk.Label(preview, textvariable=self.axes_text, foreground="#555", wraplength=760, justify=tk.LEFT).pack(
            fill=tk.X, pady=(2, 0))

        below = ttk.Frame(right)
        below.grid(row=1, column=0, sticky=tk.NSEW, pady=(6, 0))
        below.columnconfigure(1, weight=1)
        status = ttk.LabelFrame(below, text="RCS 상태", padding=6)
        status.grid(row=0, column=0, sticky=tk.NS, padx=(0, 6))
        names = (("link", "장치"), ("activity", "활동"), ("calibrated", "원점"), ("job", "작업"),
                 ("progress", "진행"), ("contact", "접촉"), ("home", "홈"), ("battery", "배터리"),
                 ("auto", "자동 진행"))
        for i, (key, label) in enumerate(names):
            r, c = divmod(i, 2)
            ttk.Label(status, text=label, foreground="#555").grid(row=r, column=c * 2, sticky=tk.W)
            ttk.Label(status, textvariable=self.status_vars[key], width=15).grid(
                row=r, column=c * 2 + 1, sticky=tk.W, padx=(4, 8))
        results = ttk.LabelFrame(below, text="명령별 마지막 결과", padding=6)
        results.grid(row=0, column=1, sticky=tk.NSEW)
        self.results = ttk.Treeview(results, columns=("result", "time"), height=4)
        self.results.heading("#0", text="명령")
        self.results.heading("result", text="결과")
        self.results.heading("time", text="시각")
        self.results.column("#0", width=80)
        self.results.column("result", width=230)
        self.results.column("time", width=64)
        self.results.pack(fill=tk.BOTH, expand=True)

        # ---- 버튼
        cmd = ttk.LabelFrame(outer, text="명령", padding=6)
        cmd.grid(row=2, column=0, columnspan=2, sticky=tk.EW, pady=(6, 0))
        rows = (
            (("접속 확인 query", "query"), ("캘리브레이션 calibrate", "calibrate"),
             ("준비 prepare", "prepare"), ("시작 start", "start"), ("마킹 mark", "mark"),
             ("홈 home", "home")),
            (("일시정지 pause", "pause"), ("재개 · 리스타트 resume", "resume"),
             ("정지 · 스탑 abort", "abort"), ("장애 해제 reset", "reset")),
        )
        for r, row in enumerate(rows):
            for c, (label, action) in enumerate(row):
                ttk.Button(cmd, text=label, command=lambda a=action: self.send(a)).grid(
                    row=r, column=c, padx=3, pady=3, sticky=tk.EW)
        # if-0.21 구역 배치 알림 — RCS 화면 표시용이라 장비는 움직이지 않는다.
        zones = ttk.Frame(nav)
        zones.pack(side=tk.LEFT, padx=(12, 0))
        ttk.Button(zones, text="구역 배치 보내기 plan_info", command=lambda: self.send("plan_info")).pack(side=tk.LEFT)
        ttk.Button(zones, text="배치 지우기", command=lambda: self.send("plan_clear")).pack(side=tk.LEFT, padx=4)
        for c in range(6):
            cmd.columnconfigure(c, weight=1)
        # if-0.17 처음 자리로 거두기 — 팔 · 리프트 · 아웃트리거가 모두 움직이는 명령이라 따로 크게 둔다(2026-12-23).
        self.initialize_btn = tk.Button(
            cmd, text="초기화 initialize — 처음 모습으로 거두기 · 원점 비움",
            bg="#dbe8f6", activebackground="#c5daf0", command=lambda: self.send("initialize"))
        self.initialize_btn.grid(row=1, column=4, columnspan=2, padx=3, pady=3, sticky=tk.EW)
        auto = ttk.Frame(cmd)
        auto.grid(row=2, column=0, columnspan=6, sticky=tk.W, pady=(4, 0))
        ttk.Button(auto, text="▶ 자동 진행 (지금 구역부터 끝까지)", command=self._auto_start).pack(side=tk.LEFT)
        ttk.Button(auto, text="■ 자동 멈춤", command=lambda: self._auto_stop("작업자가 멈췄습니다")).pack(
            side=tk.LEFT, padx=6)
        ttk.Checkbutton(auto, text="원점이 잡혀 있으면 캘리브레이션 건너뛰기",
                        variable=self.skip_calibrated).pack(side=tk.LEFT, padx=10)
        ttk.Checkbutton(auto, text="마커 자동 발사 (mark_ready → mark_next)",
                        variable=self.auto_marker).pack(side=tk.LEFT, padx=10)
        ttk.Checkbutton(auto, text="다 끝나면 초기화(initialize)",
                        variable=self.auto_initialize).pack(side=tk.LEFT, padx=10)

        # ---- 로그
        log = ttk.LabelFrame(outer, text="송수신 로그", padding=6)
        log.grid(row=3, column=0, columnspan=2, sticky=tk.NSEW, pady=(6, 0))
        log.columnconfigure(0, weight=1)
        log.rowconfigure(0, weight=1)
        from tkinter import scrolledtext
        self.log = scrolledtext.ScrolledText(log, height=9, state=tk.DISABLED, font=("Monospace", 9))
        self.log.grid(row=0, column=0, sticky=tk.NSEW)
        self.log.tag_configure("send", foreground="#1f5fa8")
        self.log.tag_configure("error", foreground="#c0262d")
        self.log.tag_configure("info", foreground="#666")
        ttk.Button(log, text="로그 지우기", command=self._clear_log).grid(row=1, column=0, sticky=tk.E, pady=(4, 0))

    def _fields(self, parent, first_row: int, fields) -> None:  # noqa: ANN001
        for i, field in enumerate(fields):
            if field is None:                     # 빈 자리
                continue
            label, key = field
            r, c = divmod(i, 2)
            self.ttk.Label(parent, text=label).grid(row=first_row + r, column=c * 2, sticky=self.tk.W, pady=2)
            self.ttk.Entry(parent, textvariable=self.v[key], width=11).grid(
                row=first_row + r, column=c * 2 + 1, padx=(4, 10), pady=2)

    # ------------------------------------------------------------------ 값
    def plan(self) -> Plan:
        def num(key: str, default: float) -> float:
            try:
                return float(self.v[key].get())
            except ValueError:
                return default

        def optional(key: str) -> float | None:
            try:
                return float(self.v[key].get())
            except ValueError:
                return None                       # 비우면 싣지 않는다

        p = Plan()
        return Plan(
            shape=self.v["shape"].get(), diameter=num("diameter", p.diameter), height=num("height", p.height),
            width=num("width", p.width), thickness=optional("thickness"),
            mount_height=optional("mount_height"), start_x=num("start_x", 0), start_y=num("start_y", 0),
            cell_w=num("cell_w", p.cell_w), cell_h=num("cell_h", p.cell_h),
            columns=int(num("columns", 1)), rows=int(num("rows", 1)), overlap=int(num("overlap", 0)),
            pitch_left=num("pitch_left", p.pitch_left), pitch_right=num("pitch_right", p.pitch_right),
            speed_mm_s=optional("speed_mm_s"), speed_pct=optional("speed_pct"), channels=self.v["channels"].get(),
            job_base=self.v["job_base"].get(), line_rises=self.v["line_rises"].get(),
            mount_type=self.v["mount_type"].get(), margin_x=num("margin_x", 0), margin_y=num("margin_y", 0),
            zone_rows=list(self.zone_rows) if self.v["zone_mode"].get() == MODE_TABLE else None,
            mark_text=self.v["mark_text"].get(), mark_method=self.v["mark_method"].get(),
            mark_marker=self.v["mark_marker"].get())

    # ------------------------------------------------------------------ 모양마다 따로 두는 값 (2026-12-30)
    def _profile(self) -> dict:
        """화면에 있는 구역 계획 · 스캔 · 작업 · 마킹 값 한 벌."""
        return {**{key: self.v[key].get() for key in PROFILE_DEFAULTS},
                "zone_rows": [asdict(row) for row in self.zone_rows], "section": self.section}

    def _show_profile(self, profile: dict) -> None:
        for key, default in PROFILE_DEFAULTS.items():
            value = profile.get(key)
            self.v[key].set(default if value is None else str(value))
        self.zone_rows = read_zone_rows(profile.get("zone_rows"))
        section = profile.get("section")
        self.section = section if isinstance(section, int) and section >= 0 else 0
        for editor in (self.zone_editor, self.mark_editor):
            if editor is not None:
                editor.reload()

    def _shape_changed(self) -> None:
        """모양을 바꿨다 — 화면의 값을 앞 모양 몫으로 넣어 두고 이 모양의 값을 꺼낸다. 처음이면 기본값."""
        shape = self.v["shape"].get()
        if self._loading or shape == self._shape:
            return
        self.profiles[self._shape] = self._profile()
        self._shape = shape
        self._show_profile(self.profiles.pop(shape, None) or self._first_profile(shape))

    def _first_profile(self, shape: str) -> dict:
        plan = self.plan()
        return ring_profile(plan.diameter, plan.thickness) if shape == SHAPE_TOP else dict(PROFILE_DEFAULTS)

    def fill_ring(self) -> None:
        """상단면 구역 칸만 지금 지름 · 벽 두께로 다시 채운다 — 스캔 · 마킹 값은 그대로."""
        ring = self._first_profile(SHAPE_TOP)
        for key in ("start_x", "start_y", "cell_w", "cell_h", "columns", "rows", "overlap", "zone_mode"):
            self.v[key].set(ring[key])
        self.section = 0

    def _edit_marks(self) -> None:
        if self.mark_editor is None:
            self.mark_editor = MarkEditor(self)
        self.mark_editor.show()

    # ------------------------------------------------------------------ 구역 계획 (직접 입력)
    def _edit_zones(self) -> None:
        """「구역 계획 · 작업 경로」 창 — 표가 비었으면 지금 격자로 채워서 연다."""
        if not self.zone_rows:
            self.fill_zones_from_grid()
        self.v["zone_mode"].set(MODE_TABLE)
        if self.zone_editor is None:
            self.zone_editor = ZoneEditor(self)
        self.zone_editor.show()

    def fill_zones_from_grid(self) -> None:
        plan = self.plan()
        plan.zone_rows = None
        self.zone_rows = [ZoneRow(s.label, s.x0, s.y0, s.x1, s.y1) for s in plan.sections()]

    def current(self) -> Section | None:
        sections = self.plan().sections()
        if not sections:
            return None
        self.section = min(max(self.section, 0), len(sections) - 1)
        return sections[self.section]

    # ------------------------------------------------------------------ 미리보기
    def _schedule_redraw(self) -> None:
        if not self._redraw_pending:
            self._redraw_pending = True
            self.root.after(120, self._redraw)

    def _redraw(self) -> None:
        self._redraw_pending = False
        plan = self.plan()
        sections = plan.sections()
        current = self.current()
        c = self.canvas
        c.delete("all")
        width, height = max(plan.surface_width(), 1.0), max(plan.surface_height(), 1.0)
        if self.zoom.get() and sections:
            # 구역들만 크게 — 모재는 그 둘레만 보인다.
            vx0, vx1 = min(s.x0 for s in sections), max(s.x1 for s in sections)
            vy0, vy1 = min(s.y0 for s in sections), max(s.y1 for s in sections)
            pad_x = pad_y = 0.08 * max(vx1 - vx0, vy1 - vy0)
            if plan.top:
                pad_x, pad_y = 0.08 * (vx1 - vx0), 0.08 * (vy1 - vy0)
            vx0, vy0, vx1, vy1 = vx0 - pad_x, vy0 - pad_y, vx1 + pad_x, vy1 + pad_y
        else:
            vx0, vy0 = 0.0, 0.0
            vx1 = max([width] + [s.x1 for s in sections])
            vy1 = max([height] + [s.y1 for s in sections])
        margin = 22
        canvas_w = max(c.winfo_width(), self.CANVAS_W)    # 창에 맞춰 늘어난 실제 폭
        fit_x, fit_y = (canvas_w - 2 * margin) / max(vx1 - vx0, 1.0), (self.CANVAS_H - 2 * margin) / max(vy1 - vy0, 1.0)
        # 상단면은 둘레 수천 mm × 폭 수십 mm 다 — 같은 축척이면 실처럼 보여 폭 방향만 늘려 그린다.
        scale, tall = (fit_x, fit_y) if plan.top else (min(fit_x, fit_y),) * 2
        self._view = (margin, self.CANVAS_H - margin, scale, tall, vx0, vy0)

        def xy(x: float, y: float) -> tuple[float, float]:
            return margin + (x - vx0) * scale, self.CANVAS_H - margin - (y - vy0) * tall

        x0, y0 = xy(0, 0)
        x1, y1 = xy(width, height)
        c.create_rectangle(x0, y1, x1, y0, fill="#e9edf1", outline="#7d8b99")
        name = SHAPE_NAMES.get(plan.shape, plan.shape)
        c.create_text(6, 9, anchor="w", fill="#444",
                      text=f"{name} — 펼친 가로 {width:,.0f} mm"
                           + {SHAPE_CYLINDER: " (π × 지름)", SHAPE_TOP: " (벽 두께 한가운데 둘레)"}.get(plan.shape, "")
                           + f" · {'폭' if plan.top else '높이'} {height:,.0f} mm"
                           + (f" · 벽 두께 {plan.thickness:g}" if plan.thickness and not plan.top else "")
                           + ("  (폭 방향 늘림 · 아래 = 바깥, 위 = 안쪽)" if plan.top else "")
                           + ("  (구역 확대)" if self.zoom.get() else ""))
        for s in sections:
            job = self.requests.job_of(plan, s)
            fill = "#cfe8c8" if job and job in self.done_jobs else ""
            if current is not None and s.index == current.index:
                fill = "#ffe08a"
            outline = "#c0262d" if s.y1 > plan.surface_height() or (plan.panel and s.x1 > width) else "#2d6db0"
            a, b = xy(s.x0, s.y0)
            d, e = xy(s.x1, s.y1)
            c.create_rectangle(a, e, d, b, fill=fill, outline=outline, width=2 if fill else 1)
            now = current is not None and s.index == current.index
            if now or self.show_path.get():               # 홀더 중심이 훑는 경로 — 줄 사이 이동까지 한 선으로
                points = [xy(x, y) for x_from, x_to, y in plan.path(s) for x in (x_from, x_to)]
                if len(points) > 1:
                    c.create_line(*[v for point in points for v in point], fill="#b06a00" if now else "#8fb0d4")
            if d - a >= 34:
                c.create_text((a + d) / 2, (b + e) / 2, text=s.label, fill="#223",
                              font=("TkDefaultFont", 9 if d - a >= 60 else 7))
        if self.show_path.get() and len(sections) > 1:    # 구역을 도는 차례
            centers = [xy((s.x0 + s.x1) / 2, (s.y0 + s.y1) / 2) for s in sections]
            c.create_line(*[v for point in centers for v in point], fill="#5a8f5a", dash=(4, 3), arrow="last")
        marks = plan.marks(current) or []
        typed = bool(plan.mark_text.strip())
        for pt in marks if typed else []:                 # 적어 둔 마킹 점
            a, b = xy(pt["x"], pt["y"])
            for sign in (-1, 1):
                c.create_line(a - 5, b - 5 * sign, a + 5, b + 5 * sign, fill="#c0262d", width=2)
            c.create_text(a + 8, b, anchor="w", text=pt["id"], fill="#c0262d", font=("TkDefaultFont", 8))
        self.mark_summary.set(
            f"{len(marks)}점 · marker {plan.mark_marker} — " + ", ".join(
                f"{pt['id']}({pt['x']}, {pt['y']})" for pt in marks[:3]) + (" …" if len(marks) > 3 else "")
            + ("" if typed else "\n적은 점이 없어 고른 구역 안 두 점을 보냅니다"))
        self.axes_text.set(plan.axes_text())
        shape_name = SHAPE_NAMES.get(plan.shape, plan.shape)
        for frame, title in ((self.grid_frame, "구역 계획 (구역 = job)"), (self.scan_frame, "스캔 · 작업"),
                             (self.mark_frame, "마킹 (req/mark)")):
            frame.configure(text=f"{title} — {shape_name} 값")
        (self.ring_btn.grid if plan.top else self.ring_btn.grid_remove)()
        if plan.panel:
            qr, _ = xy(0.0, 0)
            c.create_text(qr + 18, y0 + 12, text="QR (x 0)", fill="#777")
        if plan.mount_height and not plan.top:
            c.create_text(canvas_w - 6, self.CANVAS_H - 9, anchor="e", fill="#7a5c00",
                          text=f"y 0 = 바닥에서 {plan.mount_height:,.0f} mm(거치 높이)")
        if current is not None:
            job = self.requests.job_of(plan, current)
            done = "  (끝남)" if job and job in self.done_jobs else ""
            shown = job or f"{plan.job_id(current.index)}-t…Z(보낼 때 시각)"
            mount = ("거치 높이 없음(칸 안 실음 — RCS 0)" if plan.mount_height is None
                     else f"거치 높이 {plan.mount_height:,.0f}")
            path = plan.path(current)
            listed = (f" · {'줄 목록' if plan.listed(current) else '이동높이'} {len(path)}줄"
                      f"(y {path[0][2]:g}~{path[-1][2]:g})")
            self.section_text.set(
                f"구역 {current.index + 1}/{len(sections)} · {current.label} · job {shown} · "
                f"x {current.x0:,.0f}~{current.x1:,.0f} · y {current.y0:,.0f}~{current.y1:,.0f} mm{listed}{done}\n"
                f"바닥 기준 높이 {plan.floor_mm(current.y0):,.0f}~{plan.floor_mm(current.y1):,.0f} mm "
                f"({mount} + {'모재 높이' if plan.top else 'y'} — RCS 가 리프트 · 플랜지 Z 를 정하는 기준)")
        problems = plan.problems(self.scan_speed_max, self.area_limit, self.lines_max)
        notes = [("구역 직접 입력 중 — 시작 x · y, 구역 가로 · 세로, 열 · 행은 쓰지 않습니다"
                  if plan.zone_rows is not None else ""),
                 (f"{name}: QR 은 영점(x 0) — 판 가로 밖 구역은 빨갛게 보입니다" if plan.panel else "")]
        problems += [f"마킹 점 — {p}" for p in plan.mark_problems()]
        self.problem_text.set("\n".join([n for n in notes if n] + [f"⚠ {p}" for p in problems]))
        if current is None:
            self.section_text.set("구역이 없습니다")
        if self.zone_editor is not None:
            self.zone_editor.refresh(plan)
        if self.mark_editor is not None:
            self.mark_editor.refresh(plan)

    def _click_canvas(self, event) -> None:  # noqa: ANN001
        margin, base, scale, tall, vx0, vy0 = getattr(self, "_view", (24, self.CANVAS_H - 24, 1.0, 1.0, 0.0, 0.0))
        x, y = (event.x - margin) / scale + vx0, (base - event.y) / tall + vy0
        for s in self.plan().sections():
            if s.x0 <= x <= s.x1 and s.y0 <= y <= s.y1:
                self.section = s.index
                self._redraw()
                return

    def _step_section(self, delta: int) -> None:
        self.section += delta
        self._redraw()

    # ------------------------------------------------------------------ 연결
    def _connect(self) -> None:
        try:
            port = int(self.v["port"].get())
        except ValueError:
            self._log("error", "포트는 숫자여야 합니다")
            return
        reason = self.link.connect(self.v["host"].get().strip(), port, self.v["device"].get().strip(),
                                   self.v["user"].get().strip(), self.v["password"].get())
        if reason:
            self._log("error", reason)
            return
        self.conn_text.set(f"연결 중 — {self.v['host'].get()}:{port}")
        self.connect_btn.configure(state=self.tk.DISABLED)
        self.disconnect_btn.configure(state=self.tk.NORMAL)

    def _disconnect(self) -> None:
        self._auto_stop("연결을 끊었습니다")
        self.link.disconnect()
        self.conn_text.set("연결 안 됨")
        self.connect_btn.configure(state=self.tk.NORMAL)
        self.disconnect_btn.configure(state=self.tk.DISABLED)

    def _heartbeat(self) -> None:
        if not self.link.connected:
            return
        if self.heartbeat_on.get():
            self.link.heartbeat()
        self.root.after(HEARTBEAT_MS, self._heartbeat)

    # ------------------------------------------------------------------ 보내기
    def send(self, action: str) -> str:
        """명령 하나를 보낸다. 돌려준 값은 req_id(못 보냈으면 빈 글자)."""
        if not self.link.connected:
            self._log("error", "브로커에 연결되어 있지 않습니다")
            return ""
        if action == "initialize" and self.capabilities and "initialize" not in self.capabilities:
            # 브릿지는 선언하지 않은 장비에 보내지 않는다(if-0.17) — 시험이라 보내되 알린다.
            self._log("error", "장비가 evt/info capabilities 에 initialize 를 선언하지 않았습니다(브릿지라면 보내지 "
                               "않는다) — 시험으로 보냅니다.")
        plan = self.plan()
        if action in ("calibrate", "prepare", "start", "plan_info") and self.shapes and plan.shape not in self.shapes:
            self._log("error", f"장비가 evt/info shapes 에 {plan.shape} 을(를) 선언하지 않았습니다(브릿지라면 보내지 "
                               "않는다) — 시험으로 보냅니다. 501 E6501 이 맞습니다.")
        needs = ("plan_info" if action in ("plan_info", "plan_clear")
                 else "scan_lines" if action in ("prepare", "start") and plan.rises() else "")
        if needs and self.capabilities and needs not in self.capabilities:
            self._log("error", f"장비가 evt/info capabilities 에 {needs} 를 선언하지 않았습니다(브릿지라면 보내지 "
                               "않는다) — 시험으로 보냅니다. 501 E6501 이 맞습니다.")
        if action == "mark" and not self._may_mark(plan):
            return ""
        if action in ("prepare", "start", "plan_info") and self.current() is None:
            self._log("error", "구역이 없습니다 — 「구역 · 작업 경로 편집」에서 구역을 넣으세요")
            return ""
        content = self.requests.content(action, plan, self.current())
        action = "plan_info" if action == "plan_clear" else action
        payload = Requests.message(content)
        topic = f"{REQ_PREFIX}{action}"
        self.link.publish(topic, payload)
        self._log("send", f"→ {topic}  {json.dumps(payload['content'], ensure_ascii=False)}")
        self._result(action, f"보냄 ({content['req_id']})")
        if action == "start" and content.get("job_id"):
            self._start_jobs[content["req_id"]] = content["job_id"]   # 완료가 job_id 없이 와도 칠한다
        if action in ("prepare", "start"):
            self._redraw()                                # 새 job_id(검사 시작 시각)를 보인다
        if action == "abort":
            self._auto_stop("정지(abort)를 보냈습니다")     # 버린 일은 완료가 오지 않는다
        return content["req_id"]

    def _may_mark(self, plan: Plan) -> bool:
        """마킹을 보내도 되는가 — 못 읽는 점은 막고, 상단면은 물어본다."""
        if not plan.marks(self.current()):
            self._log("error", "마킹 점이 없거나 잘못 적었습니다 — 「마킹 점 편집」에서 한 줄에 「이름, x, y」 로 적으세요")
            return False
        if plan.top and not self._confirm(
                "규격의 mark 에는 검사면(surface) 칸이 없습니다. 상단면으로 원점을 "
                "잡은 RCS 는 501 로 거절합니다.\n그래도 보냅니까?"):
            self._log("info", "상단면 마킹을 보내지 않았습니다")
            return False
        return True

    def _confirm(self, text: str) -> bool:
        from tkinter import messagebox
        return bool(messagebox.askokcancel("마킹", text, parent=self.root, default="cancel", icon="warning"))

    # ------------------------------------------------------------------ 정지 시간 감시 (if-0.19)
    def _watch_stop(self, action: str) -> None:
        """pause · abort · resume 이 2xx — 「받았다」일 뿐이라 activity 로 실제로 섰는지(다시 도는지) 본다."""
        initializing = self.last_status.get("activity") == "initializing"
        limit = self.initialize_stop_latency_s if initializing else self.stop_latency_s
        self._stop_watch = {"action": action, "limit": limit, "deadline": time.time() + limit, "asked": False}
        self._see_activity(self.last_status.get("activity"))
        self.root.after(500, self._check_stop_watch)

    def _see_activity(self, activity: Any) -> None:
        """새 activity — 기다리던 상태가 됐으면 감시를 끝낸다."""
        watch = self._stop_watch
        if watch is None or not activity:
            return
        done = {"pause": activity in ("paused", "idle"), "abort": activity == "idle",
                "resume": activity != "paused"}[watch["action"]]
        if done:
            self._stop_watch = None

    def _check_stop_watch(self) -> None:
        watch = self._stop_watch
        if watch is None:
            return
        if time.time() > watch["deadline"]:
            if watch["asked"]:
                self._stop_watch = None
                self._log("error", f"{watch['action']} 을(를) 받았다고 했지만 {watch['limit']:g} 초 안에 상태가 바뀌지 "
                                   f"않았습니다(activity {self.last_status.get('activity', '-')}) — 브릿지는 E7203 을 "
                                   "알립니다.")
                return
            watch["asked"], watch["deadline"] = True, time.time() + STOP_ASK_S
            self.send("query")
        self.root.after(500, self._check_stop_watch)

    # ------------------------------------------------------------------ 자동 진행
    def _auto_start(self) -> None:
        if not self.link.connected:
            self._log("error", "먼저 브로커에 연결하세요")
            return
        plan = self.plan()
        start = self.current()
        if start is None:
            return
        steps: list[Callable[[], None]] = [self._auto_query, lambda: self._auto_plan_info("plan_info")]
        if not (self.skip_calibrated.get() and self.last_status.get("calibrated") is True):
            steps.append(lambda: self._auto_home_check("calibrate"))
            steps.append(self._auto_calibrate)
        for s in plan.sections()[start.index:]:
            steps.append(lambda: self._auto_home_check("prepare"))
            steps.append(lambda s=s: self._auto_prepare(s))
            steps.append(lambda s=s: self._auto_start_section(s))
        if self.auto_initialize.get():
            steps.append(self._auto_initialize)
        steps.append(lambda: self._auto_plan_info("plan_clear"))
        self._auto_steps = steps
        self._log("info", f"자동 진행 시작 — 구역 {start.label}부터 {len(plan.sections()) - start.index}개")
        self.status_vars["auto"].set("진행 중")
        self._auto_next()

    def _auto_next(self) -> None:
        if not self._auto_steps:
            self._wait = None
            self.status_vars["auto"].set("끝")
            self._log("info", "자동 진행 끝 — 모든 구역을 보냈습니다")
            return
        self._auto_steps.pop(0)()

    def _auto_stop(self, why: str) -> None:
        if self._auto_steps or self._wait:
            self._log("info", f"자동 진행 멈춤 — {why}")
            self.status_vars["auto"].set(f"멈춤 — {why}")
        self._auto_steps = []
        self._wait = None

    def _expect(self, tail: str, action: str, req_id: str, timeout_s: float, label: str) -> None:
        if not req_id:
            self._auto_stop("보내지 못했습니다")
            return
        self._wait = {"tail": tail, "action": action, "req_id": req_id,
                      "deadline": time.time() + timeout_s, "label": label}
        self.status_vars["auto"].set(f"{label} 기다리는 중")
        self.root.after(500, self._check_deadline)

    def _check_deadline(self) -> None:
        wait = self._wait
        if wait is None:
            return
        if time.time() > wait["deadline"]:
            self._auto_stop(f"{wait['label']} 을(를) 시간 안에 받지 못했습니다")
            return
        self.root.after(500, self._check_deadline)

    def _auto_query(self) -> None:
        self._expect("res", "query", self.send("query"), 20, "query 응답")

    def _auto_plan_info(self, action: str) -> None:
        """if-0.21 — 첫 calibrate 전에 구역 배치를 알리고 검사를 마치면 지운다. 기능을 알린 장비에만.

        답을 기다리지 않는다 — 장비가 거절하거나 답하지 않아도 브릿지는 검사를 막지 않는다(규격).
        """
        if "plan_info" in self.capabilities:
            self.send(action)
        self._auto_next()

    def _auto_home_check(self, before: str) -> None:
        """if-0.14 — 이동을 시키는 명령 직전에 query 로 home 을 본다(브릿지와 같다)."""
        if not self.home_feature:
            self._auto_next()                     # home 기능이 없는 장비 — 확인하지 않는다
            return
        req_id = self.send("query")
        self._expect("res", "query", req_id, 20, f"{before} 전 home 확인(query)")
        if self._wait is not None:
            self._wait["gate"] = before

    def _home_gate(self, content: dict) -> None:
        """home 확인 query 의 답 — home 이면 다음, 아니면 evt/home 이 home 이 되기를 기다린다."""
        wait = self._wait
        before = wait.get("gate", "")
        home = content.get("home")
        if home == "home":
            self._wait = None
            self._auto_next()
            return
        self._log("info", f"   home 이 아닙니다({home or '모름'}) — {before} 을(를) 보내기 전에 evt/home 이 home 이 "
                          f"되기를 {self.home_within_s:g} 초까지 기다립니다.")
        self._wait = {"tail": "evt/home", "action": "", "req_id": "", "home_wait": before,
                      "deadline": time.time() + self.home_within_s,
                      "label": f"{before} 전 home(이동 안전 자세)"}
        self.status_vars["auto"].set(f"{before} 전 home 기다리는 중")
        self.root.after(500, self._check_deadline)

    def _auto_calibrate(self) -> None:
        # 차량 QR 정렬 + 아웃트리거 고정 — RCS 차량 설정 「정렬 최대 시간」보다 넉넉히.
        self._expect("evt/complete", "calibrate", self.send("calibrate"), 3600, "calibrate 완료")

    def _auto_select(self, section: Section) -> bool:
        """자동 진행을 시작할 때의 구역을 고른다 — 그새 구역 계획이 바뀌어 다른 구역이면 멈춘다."""
        self.section = section.index
        now = self.current()
        if now is None or (now.index, now.label) != (section.index, section.label):
            self._auto_stop(f"구역 계획이 바뀌었습니다({section.label})")
            return False
        return True

    def _auto_prepare(self, section: Section) -> None:
        if not self._auto_select(section):
            return
        self._redraw()
        self._expect("evt/ready", "prepare", self.send("prepare"), 600, f"{self.current().label} 준비(ready)")

    def _auto_start_section(self, section: Section) -> None:
        if not self._auto_select(section):
            return
        self._expect("evt/complete", "start", self.send("start"), 7200, f"{self.current().label} 완료")

    def _auto_initialize(self) -> None:
        """if-0.17 — 검사를 끝내고 처음 자리로 거둔다. 202 → evt/complete, 이미 거둬 있으면 res 200 으로 끝."""
        self._expect("evt/complete", "initialize", self.send("initialize"), 1800, "초기화(initialize) 완료")
        if self._wait is not None:
            self._wait["done_on_200"] = True

    # ------------------------------------------------------------------ 받기
    def _pump(self) -> None:
        try:
            while True:
                kind, data = self.events.get_nowait()
                if kind == "connected":
                    self.conn_text.set(f"연결됨 — {self.v['host'].get()}:{self.v['port'].get()} · "
                                       f"장치 {self.link.device} (erut/+/# 구독)")
                    self._log("info", "연결됨 — erut/status online 을 5초마다 냅니다")
                    self._heartbeat()
                elif kind == "disconnected":
                    self.conn_text.set(f"연결 끊김 {data}")
                    self._log("error", f"연결 끊김 {data}")
                elif kind == "log":
                    self._log(*data)
                elif kind == "message":
                    self._on_message(*data)
        except queue.Empty:
            pass
        self.root.after(100, self._pump)

    def _on_message(self, topic: str, payload: Any, retain: bool = False) -> None:
        if topic == ERUT_STATUS:
            return                                   # 우리가 내는 생존 신호
        device = topic_device(topic)
        if device and device != self.link.device:
            if retain:
                return                               # 예전 장치가 남겨 둔 retained — 지금 RCS 가 아니다
            self._adopt_device(device)
        prefix = f"erut/{self.link.device}/"
        tail = topic[len(prefix):] if topic.startswith(prefix) else topic
        if not isinstance(payload, dict):
            self._log("info", f"← {tail}  {payload}")
            return
        content = payload.get("content") if isinstance(payload.get("content"), dict) else {}
        if tail == "evt/status":
            self.last_status = payload
            self.status_vars["link"].set(str(payload.get("state", "-")))
            self.status_vars["activity"].set(str(payload.get("activity", "-")))
            calibrated = payload.get("calibrated")
            self.status_vars["calibrated"].set("잡힘" if calibrated else "안 잡힘" if calibrated is False else "-")
            self.status_vars["job"].set(str(payload.get("job_id", "-")))
            battery = payload.get("battery")
            self.status_vars["battery"].set(("모름" if battery is None else f"{battery} %")
                                            + (" · 충전 중" if payload.get("charging") else ""))
            self._see_activity(payload.get("activity"))
            self._log_once("status", f"← 상태 {payload.get('activity')} · 원점 {calibrated} · "
                                     f"job {payload.get('job_id', '-')}")
            return
        if tail == "evt/progress":
            loc = content.get("location") or {}
            self.status_vars["progress"].set(f"{content.get('progress', '-')} % · {content.get('job_id', '')}"
                                             f" {loc.get('cell', '')}")
            return
        if tail == "evt/contact":
            self.status_vars["contact"].set(f"{content.get('state', '-')} {content.get('job_id', '')}")
            self._log_once("contact", f"← 접촉 {content.get('state')} · job {content.get('job_id', '-')}")
            return
        if tail == "evt/home":
            self.home_feature = True
            self.status_vars["home"].set(str(content.get("state", "-")))
            self._log("info", f"← 이동 안전 자세 {content.get('state')}")
            wait = self._wait
            if wait is not None and wait.get("home_wait") and content.get("state") == "home":
                self._wait = None
                self._auto_next()
            return
        if tail == "evt/info":
            timings = content.get("timings") or {}
            self.scan_speed_max = float(timings.get("scan_speed_max_mm_s") or 0.0)
            self.stop_latency_s = float(timings.get("stop_latency_ms") or STOP_WAIT_S * 1000.0) / 1000.0
            self.initialize_stop_latency_s = (float(timings["initialize_stop_latency_ms"]) / 1000.0
                                              if timings.get("initialize_stop_latency_ms") else self.stop_latency_s)
            self.area_limit = content.get("area_limit") or {}
            self.shapes = [str(shape) for shape in (content.get("shapes") or [])]
            if timings.get("home_within_ms"):
                self.home_within_s = float(timings["home_within_ms"]) / 1000.0
            self.capabilities = [str(c) for c in (content.get("capabilities") or [])]
            self.requests.with_zone_id = "plan_info" in self.capabilities
            self.lines_max = int(content.get("scan_lines_max") or 0) if "scan_lines" in self.capabilities else 0
            if "home" in self.capabilities:
                self.home_feature = True
            self._log("info", "   capabilities " + " · ".join(self.capabilities))
            version = content.get("interface_version", "")
            self._log("info", f"← 자기소개 {content.get('model', '')} if-{version} "
                              f"shapes {content.get('shapes', '')}")
            if version_tuple(version) != version_tuple(INTERFACE_VERSION):
                mine, theirs = version_tuple(INTERFACE_VERSION), version_tuple(version)
                major = bool(theirs) and theirs[:1] != mine[:1]
                self._log("error" if major else "info",
                          f"   장비 규격 if-{version or '?'} · 이 시뮬레이터 if-{INTERFACE_VERSION}"
                          + (" — major 가 다릅니다(브릿지는 E7901 로 알린다)" if major else ""))
            if timings:
                self._log("info", "   timings " + " · ".join(f"{k} {v}" for k, v in timings.items()))
            if self.lines_max:
                self._log("info", f"   scan_lines_max {self.lines_max}")
            if self.area_limit:
                self._log("info", "   area_limit " + " · ".join(f"{k} {v}" for k, v in self.area_limit.items()))
            self._schedule_redraw()                       # 최고 속도 · 구역 한도로 다시 견준다
            return
        if tail == "evt/motion":
            self._log("info", f"← 이동 방향 {content.get('dir')} · seq {content.get('seq')}"
                              + (f" · 남은 {content['remain_mm']} mm" if content.get("remain_mm") is not None else ""))
            return
        action = str(content.get("action", ""))
        status = payload.get("status_code")
        error = content.get("error") or {}
        text = f"{tail} {status if status is not None else ''}"
        if error:
            text += f" {error.get('code', '')} {error.get('name', '')} — {error.get('detail', '')}"
            if error.get("cause"):
                text += f" · cause {error['cause']}"            # if-0.18 E1003 · E1004
            if error.get("max_lines"):
                text += f" · max_lines {error['max_lines']}"    # if-0.21 줄 목록이 너무 길다
        if tail == "res" and action == "start" and content.get("contact_mode") == "none":
            # if-0.16 — 비접촉(허공 시험) 구역: 브릿지는 밀착 없이 기록하고 물은 attached 일 때만 켠다.
            text += " · 비접촉(contact_mode none)"
        failed = isinstance(status, int) and status >= 300
        self._log("error" if failed or tail == "evt/error" else "",
                  f"← {tail}  {json.dumps(payload, ensure_ascii=False)}")
        if action:
            self._result(action, text.strip())
        if tail == "evt/complete" and action == "start" and not failed:
            job = content.get("job_id") or self._start_jobs.get(str(content.get("req_id", "")))
            if job:
                self.done_jobs.add(str(job))
                self._redraw()
        if tail == "evt/mark_ready" and self.auto_marker.get():
            req_id, point = content.get("req_id", ""), content.get("point_id", "")
            self._log("info", f"   마커 발사 — 점 {point} (1초 뒤 mark_next)")
            self.root.after(1000, lambda: self._fire_marker(req_id, point))
        if tail == "res" and not failed and action in ("pause", "abort", "resume"):
            self._watch_stop(action)
        if tail == "res" and action == "query" and not failed:
            self._see_activity(content.get("activity"))
        self._match_wait(tail, action, content, failed, text, status)

    def _adopt_device(self, device: str) -> None:
        """RCS 가 다른 장치 ID 로 낸다 — 알리고 그 ID 로 맞춘다(답 · 이벤트를 받게)."""
        old = self.link.device
        self.link.device = device
        self.v["device"].set(device)
        self._log("error", f"RCS 가 장치 ID '{device}' 로 냅니다 — 시뮬레이터 장치 ID '{old}' 와 달라 RCS 의 답"
                           f"(res · evt)을 못 받고 있었습니다. 장치 ID 를 '{device}' 로 바꿉니다"
                           "(RCS 연결 설정 「ERUT 장치 ID」와 같게).")
        self.conn_text.set(f"연결됨 — {self.v['host'].get()}:{self.v['port'].get()} · 장치 {device}")

    def _match_wait(self, tail: str, action: str, content: dict, failed: bool, text: str,
                    status: Any = None) -> None:
        wait = self._wait
        if wait is None or action != wait["action"]:
            return
        if content.get("req_id") and content.get("req_id") != wait["req_id"]:
            return
        if failed and tail in ("res", wait["tail"]):
            self._auto_stop(f"{action} 실패 — {text}")
            return
        if tail == "res" and status == 200 and wait.get("done_on_200"):
            # if-0.17 initialize — 이미 처음 자리 · home 이라 할 일이 없었다(complete 없이 끝).
            self._wait = None
            self._auto_next()
            return
        if tail == wait["tail"]:
            if wait.get("gate") and tail == "res":
                self._home_gate(content)          # if-0.14 이동 전 home 확인
                return
            self._wait = None
            self._auto_next()

    def _fire_marker(self, req_id: str, point_id: str) -> None:
        """ERUT 마커로 찍은 셈 치고 다음 점으로 보낸다."""
        payload = Requests.message({"req_id": req_id, "point_id": point_id, "marked": True})
        if self.link.publish(f"{REQ_PREFIX}mark_next", payload):
            self._log("send", f"→ {REQ_PREFIX}mark_next  {json.dumps(payload['content'], ensure_ascii=False)}")

    # ------------------------------------------------------------------ 기록
    def _result(self, action: str, text: str) -> None:
        stamp = time.strftime("%H:%M:%S")
        if self.results.exists(action):
            self.results.item(action, values=(text, stamp))
        else:
            self.results.insert("", "end", iid=action, text=action, values=(text, stamp))

    def _log_once(self, key: str, text: str) -> None:
        if self._log_lines.get(key) != text:
            self._log_lines[key] = text
            self._log("info", text)

    def _log(self, tag: str, text: str) -> None:
        tk = self.tk
        self.log.configure(state=tk.NORMAL)
        self.log.insert(tk.END, f"{time.strftime('%H:%M:%S')}  {text}\n", (tag,) if tag else ())
        self.log.see(tk.END)
        self.log.configure(state=tk.DISABLED)

    def _clear_log(self) -> None:
        self.log.configure(state=self.tk.NORMAL)
        self.log.delete("1.0", self.tk.END)
        self.log.configure(state=self.tk.DISABLED)

    def _close(self) -> None:
        self._disconnect()
        self.root.destroy()

    # ------------------------------------------------------------------ 현재 값 저장 (2026-11-24)
    def current_values(self) -> dict:
        values = {key: var.get() for key, var in self.v.items()}
        values.update({name: bool(getattr(self, name).get()) for name in SAVED_FLAGS})
        values["section"] = self.section
        values["zone_rows"] = [asdict(row) for row in self.zone_rows]
        # 지금 모양의 값은 위의 칸들이고, 나머지 모양의 값은 여기 — 파일 하나에 모두 남는다.
        values["profiles"] = {shape: dict(profile) for shape, profile in self.profiles.items()}
        values["saved_at"] = time.strftime("%Y-%m-%d %H:%M:%S")
        return values

    def _apply_saved(self, data: dict) -> bool:
        """저장값을 칸에 넣는다(모르는 칸은 버린다). 넣었으면 True."""
        if not data:
            return False
        data = split_old_speed(data)
        self._loading = True
        try:
            for key, var in self.v.items():
                if key in data and data[key] is not None:
                    var.set(str(data[key]))
        finally:
            self._loading = False
        self._shape = self.v["shape"].get()
        saved = data.get("profiles")                      # 없으면 예전 파일 — 그때 모양의 값만 있다
        self.profiles = {shape: dict(profile) for shape, profile in (saved if isinstance(saved, dict) else {}).items()
                         if shape in SHAPE_NAMES and shape != self._shape and isinstance(profile, dict)}
        for name in SAVED_FLAGS:
            if name in data:
                getattr(self, name).set(bool(data[name]))
        if "zone_rows" in data:
            self.zone_rows = read_zone_rows(data["zone_rows"])
        if isinstance(data.get("section"), int) and data["section"] >= 0:
            self.section = data["section"]
        for editor in (self.zone_editor, self.mark_editor):
            if editor is not None:
                editor.reload()
        if data.get("saved_at"):
            self.saved_text.set(f"저장값 {data['saved_at']} — {SETTINGS_PATH}")
        return True

    def _save_values(self) -> None:
        values = self.current_values()
        try:
            path = save_settings(values)
        except OSError as exc:
            self._log("error", f"현재 값을 저장하지 못했습니다 — {exc}")
            return
        self.saved_text.set(f"저장값 {values['saved_at']} — {path}")
        self._log("info", f"현재 값을 저장했습니다 — {path}")

    def _load_values(self) -> None:
        if not self._apply_saved(load_settings()):
            self._log("error", f"저장값이 없습니다 — {SETTINGS_PATH}")
            return
        self.section = min(self.section, max(len(self.plan().sections()) - 1, 0))
        self._redraw()
        self._log("info", f"저장값을 불러왔습니다 — {SETTINGS_PATH}")


class ZoneEditor:
    """「구역 계획 · 작업 경로」 창(2026-12-30) — 구역을 하나씩 적고 차례 · 스캔 줄을 정한다.

    칸에 적는 대로 표와 미리보기에 바로 들어간다. 수가 아닌 값은 넣지 않고 아래에 까닭을 보인다.
    """

    FIELDS = (("구역 이름", "zone_id"), ("x 시작", "x0"), ("x 끝", "x1"), ("y 시작", "y0"), ("y 끝", "y1"))
    COLUMNS = (("zone_id", "구역", 80), ("x0", "x 시작", 70), ("x1", "x 끝", 70), ("y0", "y 시작", 70),
               ("y1", "y 끝", 70), ("path", "스캔 줄", 130))

    def __init__(self, app: "ErutSimApp") -> None:
        self.app = app
        tk, ttk = app.tk, app.ttk
        self.tk = tk
        self._loading = False                     # 표 → 칸으로 옮기는 중(칸 바뀜을 입력으로 보지 않는다)
        self._shown: list[tuple] = []
        self.window = tk.Toplevel(app.root)
        self.window.title("구역 계획 · 작업 경로")
        self.window.geometry("960x560")
        self.window.minsize(860, 460)
        self.window.protocol("WM_DELETE_WINDOW", self.window.withdraw)
        outer = ttk.Frame(self.window, padding=8)
        outer.pack(fill=tk.BOTH, expand=True)
        outer.columnconfigure(0, weight=3)
        outer.columnconfigure(1, weight=2)
        outer.rowconfigure(0, weight=1)

        left = ttk.LabelFrame(outer, text="구역 — 표의 차례대로 검사한다", padding=6)
        left.grid(row=0, column=0, sticky=tk.NSEW, padx=(0, 8))
        left.columnconfigure(0, weight=1)
        left.rowconfigure(0, weight=1)
        self.table = ttk.Treeview(left, columns=[c[0] for c in self.COLUMNS], show="headings",
                                  selectmode="browse", height=12)
        for key, label, width in self.COLUMNS:
            self.table.heading(key, text=label)
            self.table.column(key, width=width, anchor=tk.W if key in ("zone_id", "path") else tk.E)
        self.table.grid(row=0, column=0, sticky=tk.NSEW)
        bar = ttk.Scrollbar(left, command=self.table.yview)
        bar.grid(row=0, column=1, sticky=tk.NS)
        self.table.configure(yscrollcommand=bar.set)
        self.table.bind("<<TreeviewSelect>>", self._selected)
        fields = ttk.Frame(left)
        fields.grid(row=1, column=0, columnspan=2, sticky=tk.EW, pady=(6, 0))
        self.v = {key: tk.StringVar() for _label, key in self.FIELDS}
        for i, (label, key) in enumerate(self.FIELDS):
            ttk.Label(fields, text=label).grid(row=0, column=i, sticky=tk.W, padx=(0, 6))
            ttk.Entry(fields, textvariable=self.v[key], width=10).grid(row=1, column=i, padx=(0, 6))
            self.v[key].trace_add("write", self._typed)
        buttons = ttk.Frame(left)
        buttons.grid(row=2, column=0, columnspan=2, sticky=tk.W, pady=(6, 0))
        for label, command in (("구역 추가", self.add), ("지우기", self.remove), ("▲ 앞으로", lambda: self.move(-1)),
                               ("▼ 뒤로", lambda: self.move(1)), ("격자 값으로 다시 채우기", self.fill)):
            ttk.Button(buttons, text=label, command=command).pack(side=tk.LEFT, padx=(0, 4))

        right = ttk.LabelFrame(outer, text="스캔 줄 — 고른 구역", padding=6)
        right.grid(row=0, column=1, sticky=tk.NSEW)
        right.columnconfigure(0, weight=1)
        right.rowconfigure(1, weight=1)
        ttk.Label(right, justify=tk.LEFT, foreground="#666", text=(
            "한 줄에 「시작 x, 끝 x, 높이 y」 또는 높이만.\n비우면 공통 값(이동높이 · 오르는 높이).")).grid(
                row=0, column=0, sticky=tk.W)
        from tkinter import scrolledtext
        self.path = scrolledtext.ScrolledText(right, width=30, height=12, font=("Monospace", 10), undo=True)
        self.path.grid(row=1, column=0, sticky=tk.NSEW, pady=(4, 0))
        self.path.bind("<<Modified>>", self._path_typed)
        row = ttk.Frame(right)
        row.grid(row=2, column=0, sticky=tk.W, pady=(6, 0))
        ttk.Button(row, text="지금 경로 채우기", command=self.fill_path).pack(side=tk.LEFT)
        ttk.Button(row, text="비우기(공통 값)", command=lambda: self.set_path("")).pack(side=tk.LEFT, padx=4)
        ttk.Button(row, text="모든 구역 비우기", command=self.clear_paths).pack(side=tk.LEFT)
        self.note = tk.StringVar()
        ttk.Label(outer, textvariable=self.note, foreground="#b40", wraplength=920, justify=tk.LEFT).grid(
            row=1, column=0, columnspan=2, sticky=tk.W, pady=(6, 0))
        self.reload()

    # ---- 표
    @property
    def rows(self) -> list[ZoneRow]:
        return self.app.zone_rows

    @property
    def index(self) -> int:
        return min(max(self.app.section, 0), len(self.rows) - 1)

    def show(self) -> None:
        self.window.deiconify()
        self.window.lift()
        self.reload()

    def reload(self) -> None:
        """표를 다시 채우고 고른 구역을 칸에 옮긴다 — 구역을 더하거나 옮겼을 때."""
        self._shown = []
        self._fill_fields()
        self.app._redraw()

    def refresh(self, plan: Plan) -> None:
        """미리보기를 다시 그릴 때마다 — 표의 값과 고른 줄을 맞춘다."""
        shown = []
        for section, row in zip(replace(plan, zone_rows=self.rows).sections(), self.rows):
            count = len(plan.path(section))
            wrong = bool(plan.path_problem(section))
            shown.append((row.zone_id, *(_text(v) for v in (row.x0, row.x1, row.y0, row.y1)),
                          (f"직접 {count}줄" if row.path.strip() else f"공통 {count}줄") + (" ⚠" if wrong else "")))
        if len(shown) != len(self._shown):
            self.table.delete(*self.table.get_children())
            for i, values in enumerate(shown):
                self.table.insert("", self.tk.END, iid=str(i), values=values)
        else:
            for i, (old, new) in enumerate(zip(self._shown, shown)):
                if old != new:
                    self.table.item(str(i), values=new)
        self._shown = shown
        if shown and self.table.selection() != (str(self.index),):
            self.table.selection_set(str(self.index))     # 미리보기에서 다른 구역을 눌렀다
            self.table.see(str(self.index))
            self._fill_fields()
        now = self.app.current() if self.app.v["zone_mode"].get() == MODE_TABLE else None
        why = plan.path_problem(now) if now is not None else ""
        self.note.set((f"⚠ {now.label} — {why}" if why else "") if self.app.v["zone_mode"].get() == MODE_TABLE
                      else "지금은 「격자로 나누기」라 이 표를 쓰지 않습니다 — 「직접 입력」을 고르세요.")

    def _selected(self, _event=None) -> None:  # noqa: ANN001
        chosen = self.table.selection()
        if chosen and int(chosen[0]) != self.app.section:
            self.app.section = int(chosen[0])
            self._fill_fields()
            self.app._redraw()

    # ---- 칸
    def _fill_fields(self) -> None:
        self._loading = True
        row = self.rows[self.index] if self.rows else None
        for _label, key in self.FIELDS:
            value = getattr(row, key) if row else ""
            self.v[key].set(_text(value) if isinstance(value, float) else value)
        self.path.delete("1.0", self.tk.END)
        self.path.insert("1.0", row.path if row else "")
        self.path.edit_modified(False)
        self._loading = False

    def _typed(self, *_args) -> None:  # noqa: ANN002
        if self._loading or not self.rows:
            return
        try:
            values = {key: float(self.v[key].get()) for key in ("x0", "x1", "y0", "y1")}
        except ValueError:
            self.note.set("x · y 는 수로 적으세요 — 아직 넣지 않았습니다.")
            return
        row = self.rows[self.index]
        row.zone_id = self.v["zone_id"].get().strip()
        for key, value in values.items():
            setattr(row, key, value)
        self.app._schedule_redraw()

    def _path_typed(self, _event=None) -> None:  # noqa: ANN001
        if not self.path.edit_modified():
            return
        self.path.edit_modified(False)
        if not self._loading and self.rows:
            self.rows[self.index].path = self.path.get("1.0", "end-1c")
            self.app._schedule_redraw()

    # ---- 버튼
    def add(self) -> None:
        """고른 구역 바로 뒤에, 같은 크기로 그 오른쪽에 하나 더한다."""
        names = {row.zone_id for row in self.rows}
        number = next(n for n in range(1, len(names) + 2) if f"Z-{n:02d}" not in names)
        if self.rows:
            base, at = self.rows[self.index], self.index + 1
            new = ZoneRow(f"Z-{number:02d}", base.x1, base.y0, base.x1 + (base.x1 - base.x0), base.y1)
        else:
            at, new = 0, ZoneRow(f"Z-{number:02d}", 0.0, 0.0, 600.0, 800.0)
        self.rows.insert(at, new)
        self.app.section = at
        self.reload()

    def remove(self) -> None:
        if self.rows:
            del self.rows[self.index]
            self.app.section = max(self.index, 0)
            self.reload()

    def move(self, delta: int) -> None:
        here, there = self.index, self.index + delta
        if self.rows and 0 <= there < len(self.rows):
            self.rows[here], self.rows[there] = self.rows[there], self.rows[here]
            self.app.section = there
            self.reload()

    def fill(self) -> None:
        from tkinter import messagebox
        if self.rows and not messagebox.askokcancel(
                "구역 계획", "지금 표를 지우고 격자 값으로 다시 채웁니다.", parent=self.window):
            return
        self.app.fill_zones_from_grid()
        self.app.section = 0
        self.reload()

    def set_path(self, text: str) -> None:
        if self.rows:
            self.rows[self.index].path = text
            self.reload()

    def fill_path(self) -> None:
        """지금 보내는 경로를 줄로 적어 준다 — 여기서 고쳐 쓴다."""
        section = self.app.current() if self.app.v["zone_mode"].get() == MODE_TABLE else None
        if section is not None:
            self.set_path("\n".join(", ".join(map(_text, line)) for line in self.app.plan().path(section)))

    def clear_paths(self) -> None:
        for row in self.rows:
            row.path = ""
        self.reload()


class MarkEditor:
    """「마킹 점」 창(2026-12-30) — req/mark 의 method · marker · points 를 적는다. 모재 모양마다 따로 남는다."""

    def __init__(self, app: "ErutSimApp") -> None:
        self.app = app
        tk, ttk = app.tk, app.ttk
        self.tk = tk
        self._loading = False
        self.window = tk.Toplevel(app.root)
        self.window.title("마킹 점")
        self.window.geometry("560x520")
        self.window.minsize(480, 420)
        self.window.protocol("WM_DELETE_WINDOW", self.window.withdraw)
        outer = ttk.Frame(self.window, padding=8)
        outer.pack(fill=tk.BOTH, expand=True)
        outer.columnconfigure(0, weight=1)
        outer.rowconfigure(2, weight=1)
        top = ttk.Frame(outer)
        top.grid(row=0, column=0, sticky=tk.W)
        ttk.Label(top, text="표시 방법 method").pack(side=tk.LEFT)
        ttk.Entry(top, textvariable=app.v["mark_method"], width=10).pack(side=tk.LEFT, padx=(4, 12))
        ttk.Label(top, text="마커 marker").pack(side=tk.LEFT)
        ttk.Combobox(top, textvariable=app.v["mark_marker"], values=MARKERS, state="readonly", width=8).pack(
            side=tk.LEFT, padx=(4, 0))
        self.guide = tk.StringVar()
        ttk.Label(outer, textvariable=self.guide, foreground="#555", wraplength=530, justify=tk.LEFT).grid(
            row=1, column=0, sticky=tk.W, pady=(8, 0))
        from tkinter import scrolledtext
        self.text = scrolledtext.ScrolledText(outer, width=40, height=12, font=("Monospace", 11), undo=True)
        self.text.grid(row=2, column=0, sticky=tk.NSEW, pady=(4, 0))
        self.text.bind("<<Modified>>", self._typed)
        row = ttk.Frame(outer)
        row.grid(row=3, column=0, sticky=tk.W, pady=(6, 0))
        ttk.Button(row, text="고른 구역 안 두 점 더하기", command=self.add_from_zone).pack(side=tk.LEFT)
        ttk.Button(row, text="모두 지우기", command=lambda: self.set_text("")).pack(side=tk.LEFT, padx=4)
        ttk.Button(row, text="마킹 보내기 mark", command=lambda: app.send("mark")).pack(side=tk.LEFT, padx=(12, 0))
        self.note = tk.StringVar()
        ttk.Label(outer, textvariable=self.note, foreground="#b40", wraplength=530, justify=tk.LEFT).grid(
            row=4, column=0, sticky=tk.W, pady=(6, 0))
        self.reload()

    def show(self) -> None:
        self.window.deiconify()
        self.window.lift()
        self.reload()

    def reload(self) -> None:
        """값을 창에 다시 옮긴다 — 창을 열 때, 모양을 바꾸거나 저장값을 불러왔을 때."""
        self._loading = True
        self.text.delete("1.0", self.tk.END)
        self.text.insert("1.0", self.app.v["mark_text"].get())
        self.text.edit_modified(False)
        self._loading = False
        self.refresh(self.app.plan())

    def refresh(self, plan: Plan) -> None:
        name = SHAPE_NAMES.get(plan.shape, plan.shape)
        self.window.title(f"마킹 점 — {name}")
        self.guide.set(f"한 줄에 점 하나 — 「이름, x, y」 또는 「x, y」(정수 mm). 적은 차례대로 갑니다.\n{plan.axes_text()}")
        notes = plan.mark_problems()
        if plan.top:
            notes.append("규격의 mark 에는 검사면(surface) 칸이 없습니다 — RCS 는 옆면 좌표로 읽습니다")
        self.note.set("\n".join(f"⚠ {n}" for n in notes))

    def _typed(self, _event=None) -> None:  # noqa: ANN001
        if not self.text.edit_modified():
            return
        self.text.edit_modified(False)
        if not self._loading:
            self.app.v["mark_text"].set(self.text.get("1.0", "end-1c"))

    def set_text(self, text: str) -> None:
        self.app.v["mark_text"].set(text)
        self.reload()

    def add_from_zone(self) -> None:
        """고른 구역의 가로 30 % · 70 % 자리를 다음 번호로 더한다."""
        section = self.app.current()
        plan = self.app.plan()
        if section is None:
            return
        names = {pt["id"] for pt in read_marks(plan.mark_text) or []}
        free = (f"p{n}" for n in range(1, len(names) + 3) if f"p{n}" not in names)
        rows = [f"{name}, {pt['x']}, {pt['y']}"
                for name, pt in zip(free, replace(plan, mark_text="").marks(section))]
        self.set_text("\n".join([*([plan.mark_text.rstrip()] if plan.mark_text.strip() else []), *rows]))


if __name__ == "__main__":
    main()
