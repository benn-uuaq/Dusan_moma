"""ERUT 구역 배치(req/plan_info, if-0.21 Q-92) — **화면 표시에만** 쓴다.

예전에는 지금 받은 구역의 크기로 모재 전체를 나눠 구간 · 층 수를 셌다. 맨 윗줄이나 마지막 열처럼 작은 구역이
오면 그 크기로 다시 나눠 전체 수가 달라졌다(지름 1690 · 가로 600 이면 10 구간인데 마지막 89 mm 에서 77 구간).
ERUT 가 구역 목록을 보내면 그 목록에서 센다. 검사할 자리는 언제나 prepare · start 의 area 로만 정한다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

#: 구역 시작 자리가 이만큼 안에서 같으면 같은 열(층)로 본다 [mm] — 소수 반올림 차이.
SAME_LINE_MM = 1.0


@dataclass(frozen=True)
class Zone:
    """구역 하나 — outline 은 ERUT 스캔 계획 화면의 칸 (x0, y0, x1, y1) [mm]."""

    zone_id: str
    outline: tuple[float, float, float, float]


def _lines(values: list[float]) -> list[float]:
    """시작 자리들을 작은 것부터 — SAME_LINE_MM 안은 하나로."""
    out: list[float] = []
    for value in sorted(values):
        if not out or value - out[-1] > SAME_LINE_MM:
            out.append(value)
    return out


def _index(lines: list[float], value: float) -> int:
    return min(range(len(lines)), key=lambda i: abs(lines[i] - value))


@dataclass(frozen=True)
class ZonePlan:
    """구역 배치 한 벌. 열 = 서로 다른 왼쪽 끝, 층 = 서로 다른 아래 끝."""

    plan_id: str
    geometry: dict
    zones: tuple[Zone, ...]

    def __post_init__(self) -> None:
        columns = _lines([z.outline[0] for z in self.zones])
        rows = _lines([z.outline[1] for z in self.zones])
        cells = {z.zone_id: (_index(columns, z.outline[0]), _index(rows, z.outline[1])) for z in self.zones}
        object.__setattr__(self, "columns", len(columns))
        object.__setattr__(self, "rows", len(rows))
        object.__setattr__(self, "_cells", cells)

    def cell(self, zone_id: str) -> tuple[int, int] | None:
        """그 구역의 (열, 층) — 0 부터. 목록에 없으면 None."""
        return self._cells.get(zone_id)

    def columns_in_row(self, row: int) -> frozenset[int]:
        """그 층에 구역이 있는 열들 — 검사에서 뺀 구역은 목록에 없다."""
        return frozenset(c for c, r in self._cells.values() if r == row)

    def outline(self, zone_id: str) -> tuple[float, float, float, float] | None:
        return next((z.outline for z in self.zones if z.zone_id == zone_id), None)

    def fits(self, target: dict) -> bool:
        """지금 RCS 검사 대상과 같은 모재인가 — 다르면 아직 그리지 않는다(calibrate 가 오면 맞춰진다)."""
        return self.geometry.get("shape") == target.get("shape") and all(
            abs(float(self.geometry.get(key) or 0.0) - float(target.get(key) or 0.0)) <= 0.5
            for key in ("diameter", "height", "width", "thickness"))


def zone_id_of(value) -> str:
    """요청에 실린 zone_id — 글자가 아니거나 너무 길면 "" (모르는 값이어도 거절하지 않는다)."""
    text = value.strip() if isinstance(value, str) else ""
    return text if len(text) <= 64 else ""


def _rect(raw) -> tuple[float, float, float, float] | None:
    """{start{x, y}, end{x, y}} → (x0, y0, x1, y1). 수가 아니거나 크기가 0 이하면 None."""
    try:
        values = [raw["start"]["x"], raw["start"]["y"], raw["end"]["x"], raw["end"]["y"]]
    except (TypeError, KeyError):
        return None
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in values):
        return None
    x0, y0, x1, y1 = (float(v) for v in values)
    return (x0, y0, x1, y1) if x1 > x0 and y1 > y0 else None


def read_zones(raw) -> tuple[tuple[Zone, ...], str]:
    """content.zones → (구역들, 거절 까닭). 빈 목록은 「지우라」는 뜻이라 받는다."""
    if not isinstance(raw, list):
        return (), "zones 목록이 없습니다"
    zones: list[Zone] = []
    seen: set[str] = set()
    for number, item in enumerate(raw, 1):
        zone_id = zone_id_of(item.get("zone_id")) if isinstance(item, dict) else ""
        if not zone_id:
            return (), f"zones {number}번째에 zone_id 가 없습니다"
        if zone_id in seen:
            return (), f"zone_id 가 겹칩니다: {zone_id}"
        seen.add(zone_id)
        outline = _rect(item.get("outline"))
        if outline is None or _rect(item.get("area")) is None:
            return (), f"구역 {zone_id} 의 outline · area 가 없거나 틀렸습니다"
        zones.append(Zone(zone_id, outline))
    return tuple(zones), ""
