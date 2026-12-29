#!/usr/bin/env python3
"""ERUT 시뮬레이터 — ERUT Robot Service(MQTT 브릿지) 대역 (if-0.21, 2026-11-24 다시 만듦 · 12-29 0.21).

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
              y 는 폭(0 ~ thickness). RCS 는 아직 shapes 에 없어 501 E6501 로 답하는 것이 맞다.
  if-0.21     스캔 줄 목록(scan.lines, Q-91) — 「줄마다 오르는 높이」에 17, 16, 167 처럼 넣으면 그 차례를 구역 세로
              안에서 되풀이해 줄 목록을 만들고 pitch_left · pitch_right 는 뺀다(비우면 지금처럼 두 값). area 의 위 끝은
              끝 줄 높이다. 장비가 알린 scan_lines_max 를 넘으면 화면에 알린다.
              구역 배치(req/plan_info, Q-92) — 모재 크기와 모든 구역의 outline · area 를 미리 알린다. plan_info 를 알린
              장비에는 자동 진행이 맨 먼저 보내고 다 끝나면 빈 목록으로 지운다. prepare · start 에 zone_id 를 싣는다.
              평판(flat_plate, Q-90) — 거치 방식 mount_type(standing 세움 · lying 눕힘), 지름은 싣지 않는다. RCS 는 아직
              둘 다 501 E6501 로 답하는 것이 맞다.

  버튼        query · calibrate · prepare · start · pause · resume(리스타트) · abort(스탑) · reset(장애 해제) ·
              initialize(초기화) · home · mark · 구역 배치 보내기 · 지우기, 구역 앞 · 뒤, 자동 진행(query → plan_info →
              calibrate → 구역마다 prepare → start [→ initialize] → 배치 지움)
  if-0.14     자동 진행은 이동을 시키는 명령(calibrate · prepare) 직전에 브릿지처럼 query 로 home(이동 안전
              자세)을 본다. deployed 면 evt/home 이 home 이 되기를 timings.home_within_ms(없으면 30 초)까지
              기다리고, 그래도 아니면 보내지 않고 멈춘다. 준비가 끝난(ready) 구역의 start 는 확인하지 않는다.
              home 기능을 선언하지 않았고 evt/home 도 본 적 없는 장비는 확인하지 않는다. evt/info timings 를 로그에 보인다.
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
from dataclasses import dataclass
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

    @property
    def label(self) -> str:
        return f"{chr(65 + self.column % 26)}-{self.row + 1:02d}"

    @property
    def width(self) -> float:
        return self.x1 - self.x0

    @property
    def height(self) -> float:
        return self.y1 - self.y0


@dataclass
class Plan:
    """화면에 넣은 값 한 벌."""

    shape: str = SHAPE_CYLINDER
    diameter: float = 2500.0
    height: float = 6000.0
    thickness: float = 50.0          # 벽 두께(= 상단면 폭) — 원통 상단면만 싣는다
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

    def line_ys(self, section: Section) -> list[float]:
        """구역의 스캔 줄 높이(모재 y) — 오르는 높이를 차례로 되풀이해 구역 세로 안에 드는 줄까지. 목록을 안 쓰면 []."""
        rises = self.rises()
        if not rises:
            return []
        y = float(round(section.y0))
        top = round(section.y1)
        out = [y]
        while len(out) < LINES_LIMIT:
            y = round(y + rises[(len(out) - 1) % len(rises)], 1)
            if y > top + 1e-6:
                break
            out.append(y)
        return out

    def area(self, section: Section) -> dict:
        """area(정수 mm). 줄 목록이면 줄을 모두 감싸는 가장 작은 사각형 — 위 끝은 끝 줄 높이다."""
        ys = self.line_ys(section)
        return {"start": {"x": round(section.x0), "y": round(section.y0)},
                "end": {"x": round(section.x1), "y": math.ceil(ys[-1] - 1e-6) if len(ys) > 1 else round(section.y1)}}

    def lines(self, section: Section) -> list[dict]:
        """scan.lines — 왼쪽 끝에서 시작해 번갈아 훑는다. 다음 줄은 앞 줄이 끝난 x 에서 시작한다."""
        left, right = round(section.x0), round(section.x1)
        out = []
        for k, y in enumerate(self.line_ys(section)):
            a, b = (left, right) if k % 2 == 0 else (right, left)
            out.append({"start": {"x": a, "y": _int_or_float(y)}, "end": {"x": b, "y": _int_or_float(y)}})
        return out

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

    def surface_width(self) -> float:
        """펼친 검사면 가로 — 원통은 둘레 π × 지름, 상단면은 벽 두께 한가운데 원의 둘레, 곡판 · 평판은 판 가로."""
        if self.panel:
            return self.width
        return math.pi * (self.diameter - (self.thickness if self.top else 0.0))

    def surface_height(self) -> float:
        """검사면 세로 — 모재 높이, 상단면은 폭(벽 두께)."""
        return self.thickness if self.top else self.height

    def geometry(self) -> dict:
        """geometry 묶음(if-0.13). 곡판 · 평판만 width 를 싣는다. 거치 높이는 넣었을 때만(if-0.16)."""
        geometry: dict[str, Any] = {"shape": self.shape, "diameter": _int_or_float(self.diameter),
                                    "height": _int_or_float(self.height)}
        if self.flat:
            geometry.pop("diameter")                      # 평판은 지름이 없다(if-0.21)
            geometry["mount_type"] = self.mount_type
        if self.panel:
            geometry["width"] = _int_or_float(self.width)
        if self.top:
            geometry["thickness"] = _int_or_float(self.thickness)
        if self.mount_height is not None:
            geometry["mount_height"] = _int_or_float(self.mount_height)
        return geometry

    def floor_mm(self, y: float) -> float:
        """검사면 y → 바닥 기준 높이 = 거치 높이 + y(RCS 가 구역 첫 줄 · 마킹 점 높이로 쓰는 값). 상단면은 늘 모재 위 끝."""
        return float(self.mount_height or 0.0) + float(self.height if self.top else y)

    def sections(self) -> list[Section]:
        """열 우선, 아래에서 위로. 이웃 구역과 겹침만큼 당겨 잡는다(ERUT 화면의 타일 배치).

        곡판도 원통처럼 시작 x 부터 열을 나눈다 — QR 이 영점(x 0)이고 차량이 구역 가운데로 옮겨 간다
        (2026-11-30 ERUT Q-55 답). 예전에는 판 가운데 QR 앞에서 차량이 안 움직여 열이 1 개였다.
        """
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
        if self.top and not 0 < self.thickness < self.diameter / 2:
            notes.append(f"벽 두께는 0 초과 지름 / 2({self.diameter / 2:,.0f}) 미만이어야 합니다")
        if self.cell_w <= 0 or self.cell_h <= 0:
            notes.append("구역 가로 · 세로는 0 보다 커야 합니다")
        if self.overlap < 0:
            notes.append("겹침은 0 이상이어야 합니다")
        rises = self.rises()
        if rises is None:
            notes.append("줄마다 오르는 높이는 0 이상의 수를 쉼표로 적고 합이 0 보다 커야 합니다(예: 17, 16, 167) — "
                         "지금은 좌 · 우 끝 이동높이로 보냅니다")
        elif rises:
            counts = [len(self.line_ys(s)) for s in self.sections()]
            if min(counts) < 2:
                notes.append("줄 목록이 1줄뿐입니다 — 구역 세로보다 작은 상승이 있어야 합니다(2줄 이상)")
            elif lines_max and max(counts) > lines_max:
                notes.append(f"스캔 줄 {max(counts)}개가 장비 한도 {lines_max}줄을 넘습니다(400 E6001, scan_lines_max)")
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
        sections = self.sections()
        if sections and max(s.y1 for s in sections) > self.surface_height() + 1e-6:
            notes.append(f"위 끝 {max(s.y1 for s in sections):,.0f} mm 가 {'벽 두께' if self.top else '모재 높이'} "
                         f"{self.surface_height():,.0f} 를 넘습니다")
        if not self.panel and sections and max(s.x0 for s in sections) >= self.surface_width():
            notes.append(f"시작 x 가 둘레 {self.surface_width():,.0f} 이상인 구역이 있습니다(시작 x 는 둘레 미만)")
        limit = area_limit or {}
        if limit.get("diameter") in (None, round(self.diameter)):      # 한계는 그 지름에서만 맞는다
            for name, size, key in (("가로", self.cell_w, "max_width"), ("세로", self.cell_h, "max_height")):
                if limit.get(key) and size > float(limit[key]):
                    notes.append(f"구역 {name} {size:,.0f} mm 가 장비 한도 {float(limit[key]):,.0f} 를 넘습니다(area_limit)")
        if self.panel and self.cell_w > self.width:
            notes.append(f"{SHAPE_NAMES[self.shape]} 구역 가로가 판 가로보다 큽니다")
        if not self.panel and sections and max(s.x1 for s in sections) > self.surface_width() + 1e-6:
            notes.append(f"오른쪽 끝 {max(s.x1 for s in sections):,.0f} mm 가 둘레 "
                         f"{self.surface_width():,.0f} 를 넘습니다(이음매를 지나 감깁니다)")
        return notes


def _int_or_float(value: float) -> int | float:
    return int(value) if float(value).is_integer() else float(value)


#: 「현재 값 저장」 파일(2026-11-24) — 저장소 밖(브로커 계정 · 비밀번호가 들어갈 수 있다). ERUT_SIM_SETTINGS 로 바꾼다.
SETTINGS_PATH = Path(os.environ.get("ERUT_SIM_SETTINGS")
                     or Path.home() / ".config" / "smr-erut-sim" / "settings.json")
#: 저장하는 체크박스(값 칸 self.v 는 전부 저장한다).
SAVED_FLAGS = ("heartbeat_on", "auto_marker", "skip_calibrated", "zoom", "auto_initialize")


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
        #: 구역 순번 → 지금 검사의 job_id(시각이 붙은 값)
        self.jobs: dict[int, str] = {}
        self._started: set[int] = set()
        self._last_stamp_s = -1
        #: 장비가 evt/info 에 plan_info 를 알렸으면 True — prepare · start 에 zone_id 를 싣는다(if-0.21).
        self.with_zone_id = False
        self._plan_info = ""                    # 마지막에 보낸 배치 — 값이 바뀌면 새 plan_id
        self._plan_number = 0

    def next_req_id(self) -> str:
        self.seq += 1
        return f"req-{time.strftime('%Y%m%d')}-{self.seq:06d}"

    def _new_job(self, plan: Plan, index: int) -> str:
        """새 검사의 job_id. 같은 초에 두 번 만들면 다음 초를 쓴다 — 검사마다 다른 값이어야 한다."""
        seconds = max(int(self.clock()), self._last_stamp_s + 1)
        self._last_stamp_s = seconds
        self.jobs[index] = f"{plan.job_id(index)}-{job_stamp(seconds)}"
        self._started.discard(index)
        return self.jobs[index]

    def job_for(self, action: str, plan: Plan, index: int) -> str:
        """이 명령에 실을 job_id."""
        if action == "prepare":
            return self._new_job(plan, index)
        if action == "start":
            job = self.jobs[index] if index in self.jobs and index not in self._started else self._new_job(plan, index)
            self._started.add(index)
            return job
        return self.jobs.get(index, "")

    def content(self, action: str, plan: Plan, section: Section | None) -> dict:
        c: dict[str, Any] = {"req_id": self.next_req_id()}
        if action in ("plan_info", "plan_clear"):
            return {**c, **self._plan_info_content(plan, clear=action == "plan_clear")}
        job_id = self.job_for(action, plan, section.index) if section is not None else ""
        if action == "calibrate":
            c["geometry"] = plan.geometry()
        elif action in ("prepare", "start") and section is not None:
            scan: dict[str, Any] = {"overlap": int(plan.overlap)}
            if plan.rises():
                scan["lines"] = plan.lines(section)       # if-0.21 — 실으면 pitch 두 칸은 뺀다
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
        elif action == "mark" and section is not None:
            # 마커는 ERUT 것이다 — 이 구역 안 두 점(가로 30 % · 70 %, 세로 가운데)을 보낸다.
            y = round(section.y0 + section.height / 2.0)
            c.update(method="paint", marker="erut", points=[
                {"id": "p1", "x": round(section.x0 + section.width * 0.3), "y": y},
                {"id": "p2", "x": round(section.x0 + section.width * 0.7), "y": y}])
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
    CANVAS_W, CANVAS_H = 600, 270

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
            "start_x": s(value="0"), "start_y": s(value="0"), "cell_w": s(value="600"),
            "cell_h": s(value="800"), "columns": s(value="2"), "rows": s(value="2"), "overlap": s(value="20"),
            "pitch_left": s(value="30"), "pitch_right": s(value="30"), "speed_mm_s": s(value="100"),
            "speed_pct": s(value="100"),
            "channels": s(value="5"), "job_base": s(value="jb00000001"),
            "line_rises": s(value=""), "mount_type": s(value=MOUNT_TYPES[0]),
        }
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
            row=1, column=0, columnspan=col + 3, sticky=tk.W, pady=(4, 0))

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
                                   ("벽 두께(상단면)", "thickness")))
        grid = ttk.LabelFrame(params, text="격자 (구역 = job)", padding=6)
        grid.pack(fill=tk.X, pady=(6, 0))
        self._fields(grid, 0, (("시작 x", "start_x"), ("시작 y", "start_y"), ("구역 가로", "cell_w"),
                               ("구역 세로", "cell_h"), ("열", "columns"), ("행", "rows"),
                               ("겹침 overlap", "overlap")))
        scan = ttk.LabelFrame(params, text="스캔 · 작업", padding=6)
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
        ttk.Label(params, textvariable=self.problem_text, foreground="#b40", wraplength=330,
                  justify=tk.LEFT).pack(fill=tk.X, pady=(6, 0))
        # 현재 값 저장 · 불러오기(2026-11-24) — 브로커 · 모재 · 격자 · 스캔 · 체크박스 전부. 켤 때 저장값을 불러온다.
        keep = ttk.Frame(params)
        keep.pack(fill=tk.X, pady=(6, 0))
        ttk.Button(keep, text="현재 값 저장", command=self._save_values).pack(side=tk.LEFT)
        ttk.Button(keep, text="저장값 불러오기", command=self._load_values).pack(side=tk.LEFT, padx=6)
        ttk.Label(params, textvariable=self.saved_text, foreground="#666", wraplength=330,
                  justify=tk.LEFT).pack(fill=tk.X, pady=(2, 0))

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
        ttk.Label(preview, textvariable=self.section_text).pack(fill=tk.X, pady=(4, 0))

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
        for i, (label, key) in enumerate(fields):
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
            width=num("width", p.width), thickness=num("thickness", p.thickness),
            mount_height=optional("mount_height"), start_x=num("start_x", 0), start_y=num("start_y", 0),
            cell_w=num("cell_w", p.cell_w), cell_h=num("cell_h", p.cell_h),
            columns=int(num("columns", 1)), rows=int(num("rows", 1)), overlap=int(num("overlap", 0)),
            pitch_left=num("pitch_left", p.pitch_left), pitch_right=num("pitch_right", p.pitch_right),
            speed_mm_s=optional("speed_mm_s"), speed_pct=optional("speed_pct"), channels=self.v["channels"].get(),
            job_base=self.v["job_base"].get(), line_rises=self.v["line_rises"].get(),
            mount_type=self.v["mount_type"].get())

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
            pad = 0.08 * max(vx1 - vx0, vy1 - vy0)
            vx0, vy0, vx1, vy1 = vx0 - pad, vy0 - pad, vx1 + pad, vy1 + pad
        else:
            vx0, vy0 = 0.0, 0.0
            vx1 = max([width] + [s.x1 for s in sections])
            vy1 = max([height] + [s.y1 for s in sections])
        margin = 22
        scale = min((self.CANVAS_W - 2 * margin) / max(vx1 - vx0, 1.0),
                    (self.CANVAS_H - 2 * margin) / max(vy1 - vy0, 1.0))
        self._view = (margin, self.CANVAS_H - margin, scale, vx0, vy0)

        def xy(x: float, y: float) -> tuple[float, float]:
            return margin + (x - vx0) * scale, self.CANVAS_H - margin - (y - vy0) * scale

        x0, y0 = xy(0, 0)
        x1, y1 = xy(width, height)
        c.create_rectangle(x0, y1, x1, y0, fill="#e9edf1", outline="#7d8b99")
        name = SHAPE_NAMES.get(plan.shape, plan.shape)
        c.create_text(6, 9, anchor="w", fill="#444",
                      text=f"{name} — 펼친 가로 {width:,.0f} mm"
                           + {SHAPE_CYLINDER: " (π × 지름)", SHAPE_TOP: " (벽 두께 한가운데 둘레)"}.get(plan.shape, "")
                           + f" · {'폭' if plan.top else '높이'} {height:,.0f} mm"
                           + ("  (구역 확대)" if self.zoom.get() else ""))
        for s in sections:
            job = self.requests.jobs.get(s.index, "")
            fill = "#cfe8c8" if job and job in self.done_jobs else ""
            if current is not None and s.index == current.index:
                fill = "#ffe08a"
            outline = "#c0262d" if s.y1 > plan.surface_height() or (plan.panel and s.x1 > width) else "#2d6db0"
            a, b = xy(s.x0, s.y0)
            d, e = xy(s.x1, s.y1)
            c.create_rectangle(a, e, d, b, fill=fill, outline=outline, width=2 if fill else 1)
            if current is not None and s.index == current.index:
                for line in plan.lines(s):                # 지금 구역의 스캔 줄(if-0.21 줄 목록)
                    c.create_line(*xy(line["start"]["x"], line["start"]["y"]),
                                  *xy(line["end"]["x"], line["end"]["y"]), fill="#b06a00")
            if d - a >= 34:
                c.create_text((a + d) / 2, (b + e) / 2, text=s.label, fill="#223",
                              font=("TkDefaultFont", 9 if d - a >= 60 else 7))
        if plan.panel:
            qr, _ = xy(0.0, 0)
            c.create_text(qr + 18, y0 + 12, text="QR (x 0)", fill="#777")
        if plan.mount_height and not plan.top:
            c.create_text(self.CANVAS_W - 6, self.CANVAS_H - 9, anchor="e", fill="#7a5c00",
                          text=f"y 0 = 바닥에서 {plan.mount_height:,.0f} mm(거치 높이)")
        if current is not None:
            job = self.requests.jobs.get(current.index, "")
            done = "  (끝남)" if job and job in self.done_jobs else ""
            shown = job or f"{plan.job_id(current.index)}-t…Z(보낼 때 시각)"
            mount = ("거치 높이 없음(칸 안 실음 — RCS 0)" if plan.mount_height is None
                     else f"거치 높이 {plan.mount_height:,.0f}")
            lines = plan.lines(current)
            listed = (f" · 줄 목록 {len(lines)}줄(y {lines[0]['start']['y']:g}~{lines[-1]['start']['y']:g})"
                      if lines else "")
            self.section_text.set(
                f"구역 {current.index + 1}/{len(sections)} · {current.label} · job {shown} · "
                f"x {current.x0:,.0f}~{current.x1:,.0f} · y {current.y0:,.0f}~{current.y1:,.0f} mm{listed}{done}\n"
                f"바닥 기준 높이 {plan.floor_mm(current.y0):,.0f}~{plan.floor_mm(current.y1):,.0f} mm "
                f"({mount} + {'모재 높이' if plan.top else 'y'} — RCS 가 리프트 · 플랜지 Z 를 정하는 기준)")
        problems = plan.problems(self.scan_speed_max, self.area_limit, self.lines_max)
        notes = [(f"{name}: QR 은 영점(x 0) — 판 가로 밖 구역은 빨갛게 보입니다" if plan.panel else "")]
        self.problem_text.set("\n".join([n for n in notes if n] + [f"⚠ {p}" for p in problems]))

    def _click_canvas(self, event) -> None:  # noqa: ANN001
        margin, base, scale, vx0, vy0 = getattr(self, "_view", (24, self.CANVAS_H - 24, 1.0, 0.0, 0.0))
        x, y = (event.x - margin) / scale + vx0, (base - event.y) / scale + vy0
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
            steps.append(lambda i=s.index: self._auto_prepare(i))
            steps.append(lambda i=s.index: self._auto_start_section(i))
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

    def _auto_prepare(self, index: int) -> None:
        self.section = index
        self._redraw()
        self._expect("evt/ready", "prepare", self.send("prepare"), 600, f"{self.current().label} 준비(ready)")

    def _auto_start_section(self, index: int) -> None:
        self.section = index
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
        values["saved_at"] = time.strftime("%Y-%m-%d %H:%M:%S")
        return values

    def _apply_saved(self, data: dict) -> bool:
        """저장값을 칸에 넣는다(모르는 칸은 버린다). 넣었으면 True."""
        if not data:
            return False
        data = split_old_speed(data)
        for key, var in self.v.items():
            if key in data and data[key] is not None:
                var.set(str(data[key]))
        for name in SAVED_FLAGS:
            if name in data:
                getattr(self, name).set(bool(data[name]))
        if isinstance(data.get("section"), int) and data["section"] >= 0:
            self.section = data["section"]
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


if __name__ == "__main__":
    main()
