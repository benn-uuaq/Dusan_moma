"""ERUT 스캔 줄 목록(if-0.21 `scan.lines`, Q-91)을 읽는다.

구역 하나에서 홀더 중심이 지나는 줄을 훑는 차례대로 적은 목록이다. 줄마다 오르는 높이가 다른 구역
(「조금, 조금, 크게」)에만 온다 — pitch_left · pitch_right 두 값으로 나타낼 수 없는 경우다. RCS 는 높이를
다시 계산하지 않고 **받은 값 그대로** 로봇에 넘긴다(레지스터 366 = 줄 수, 367~381 = 높이).

규격에 어긋난 목록은 400, 규격에는 맞지만 로봇이 못 하는 줄(오른쪽 끝에서 시작 · 구역 폭보다 짧은 줄)은
501 이다. 로봇의 원점은 구역 왼쪽 아래 끝이고 모든 줄이 원점과 반대쪽 끝 사이를 오간다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

#: 한 구역에 받는 최대 줄 수(evt/info scan_lines_max) — 로봇 레지스터 367~381(2026-12-29 사용자).
SCAN_LINES_MAX = 15
#: 줄 높이를 담는 16 bit 칸의 한계 [mm] (0.1 mm 단위).
MAX_HEIGHT_MM = 3200.0
#: 같은 자리로 보는 차이 [mm] — 로봇 단위(0.1 mm)의 절반.
SAME_MM = 0.05


@dataclass(frozen=True)
class ScanLines:
    """읽은 결과. `reason` 이 있으면 400, `unsupported` 가 있으면 501 로 거절한다."""

    heights: tuple[float, ...] = ()       # 첫 줄 기준 줄 높이 [mm, 0.1 mm 단위]
    reason: str = ""
    unsupported: str = ""
    fields: dict = field(default_factory=dict)   # 거절 error 에 더 싣는 칸(max_lines)


def _number(value: Any) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        return None
    return float(value)


def _line(raw: Any) -> tuple[float, float, float, float] | None:
    """줄 하나 → (시작 x, 시작 y, 끝 x, 끝 y). 칸이 없거나 수가 아니면 None."""
    try:
        values = [_number(raw[end][axis]) for end in ("start", "end") for axis in ("x", "y")]
    except (TypeError, KeyError, IndexError):
        return None
    return None if None in values else tuple(values)      # type: ignore[return-value]


def read_scan_lines(scan: dict, area: tuple[float, float, float, float]) -> ScanLines:
    """`scan.lines` 를 읽는다. `area` 는 구역 (x0, y0, x1, y1) [mm]."""
    raw = scan.get("lines")
    both = [key for key in ("pitch_left", "pitch_right") if key in scan]
    if both:
        return ScanLines(reason=f"scan.lines 와 scan.{' · scan.'.join(both)} 를 함께 실을 수 없습니다")
    if not isinstance(raw, list):
        return ScanLines(reason="scan.lines 는 배열이어야 합니다")
    if len(raw) < 2:
        return ScanLines(reason=f"scan.lines 는 2줄 이상이어야 합니다 (받은 줄 {len(raw)})")
    if len(raw) > SCAN_LINES_MAX:
        return ScanLines(reason=f"scan.lines 는 한 구역에 {SCAN_LINES_MAX}줄까지 됩니다 (받은 줄 {len(raw)})",
                         fields={"max_lines": SCAN_LINES_MAX})
    lines = []
    for number, item in enumerate(raw, start=1):
        line = _line(item)
        if line is None:
            return ScanLines(reason=f"scan.lines {number}번째 줄의 start · end 의 x · y 가 없거나 수가 아닙니다")
        sx, sy, ex, ey = line
        if abs(sy - ey) > SAME_MM:
            return ScanLines(reason=f"scan.lines {number}번째 줄의 start.y 와 end.y 가 다릅니다 ({sy:g} → {ey:g})")
        if abs(sx - ex) <= SAME_MM:
            return ScanLines(reason=f"scan.lines {number}번째 줄의 길이가 0 입니다 (x {sx:g})")
        if lines and abs(sx - lines[-1][2]) > SAME_MM:
            return ScanLines(reason=f"scan.lines {number}번째 줄이 앞 줄이 끝난 x {lines[-1][2]:g} 에서 "
                                    f"시작하지 않습니다 (x {sx:g})")
        if lines and sy < lines[-1][1] - SAME_MM:
            return ScanLines(reason=f"scan.lines {number}번째 줄이 앞 줄보다 낮습니다 ({lines[-1][1]:g} → {sy:g})")
        lines.append(line)

    first, last = lines[0][1], lines[-1][1]
    heights = tuple(round(line[1] * 10 - first * 10) / 10 for line in lines)
    if heights[-1] <= 0:
        return ScanLines(reason="scan.lines 에 서로 다른 높이가 둘 이상 있어야 합니다")
    x0, y0, x1, y1 = area
    left, right = min(min(li[0], li[2]) for li in lines), max(max(li[0], li[2]) for li in lines)
    # 위 끝은 1 mm 안의 차이를 봐준다 — area 는 정수 mm 라 소수 높이의 끝 줄을 그대로 못 담는다.
    if (abs(left - x0) > SAME_MM or abs(right - x1) > SAME_MM or abs(first - y0) > SAME_MM
            or abs(last - y1) >= 1.0):
        return ScanLines(reason=f"area 가 scan.lines 를 감싸는 가장 작은 사각형과 다릅니다 — "
                                f"area x {x0:g}~{x1:g} · y {y0:g}~{y1:g}, "
                                f"줄 x {left:g}~{right:g} · y {first:g}~{last:g}")
    if heights[-1] > MAX_HEIGHT_MM:
        return ScanLines(reason=f"scan.lines 의 높이 {heights[-1]:g} mm 가 로봇 한계 {MAX_HEIGHT_MM:g} mm 를 넘습니다")

    if lines[0][0] > lines[0][2]:
        return ScanLines(heights, unsupported="scan.lines 의 첫 줄은 구역 왼쪽 끝에서 시작해야 합니다 — "
                                              "오른쪽 끝에서 시작하는 줄 목록은 지원하지 않습니다")
    for number, line in enumerate(lines, start=1):
        if abs(abs(line[2] - line[0]) - (x1 - x0)) > SAME_MM:
            return ScanLines(heights, unsupported=f"scan.lines {number}번째 줄이 구역 전체 폭이 아닙니다 — "
                                                  "구역 폭보다 짧은 줄은 지원하지 않습니다")
    return ScanLines(heights)
