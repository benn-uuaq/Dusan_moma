"""v7 스캔 시작 높이 계산 (2026-12-08).

v7 로봇 태스크는 펜던트에서 티칭한 그리퍼 부착 위치(gripper_target_pose)의 X · Y · 회전만 쓰고,
높이(Z, 로봇 베이스 기준 플랜지 높이)는 RCS 가 계산해 레지스터 361(0.1 mm, 부호 있음) · 362(= 1 이면 씀)로
준다. 로봇은 그 자리를 접근 시작 위치로 삼아 TCP +Z 로 다가가 센서가 닿은 곳을 진짜 부착 위치로 본다.

높이는 모두 **바닥 기준 mm** 로 맞춘다.

    H   = 이번 구역 첫 줄 탐촉자 중심의 바닥 높이 = 스캔 시작 높이 H_s + 구역 아래 끝(ERUT start.y)
    B0  = 리프트 0 에서 로봇 베이스의 바닥 높이(기본 960)
    L   = 리프트 높이
    Z_f = 플랜지 Z(로봇 베이스 기준) = H − B0 − L
          (툴 Z 가 수평이라 탐촉자 중심은 플랜지 축 위에 있다 — 둘의 높이가 같다)
    D_h = 홀더 맨 아래가 플랜지 축보다 아래인 거리(5축 233 · 8축 275) → 홀더 바닥 = H − D_h ≥ 0

팔은 구역 하나를 리프트를 세운 채 훑는다 — 구역 세로(span)만큼 플랜지가 오른다.
    Z_min ≤ Z_f   ·   Z_f + span ≤ Z_max      (Z_min · Z_max = 차량 설정의 팔 하강 · 상승 한계)
지금 리프트로 되면 그대로 두고, 아니면 팔을 가장 낮게 두는 리프트 L = clamp(H − B0 − Z_min, 0, L_max).
"""

from __future__ import annotations

from dataclasses import dataclass

#: 리프트 0 에서 로봇 베이스의 바닥 높이 [mm] — 2026-12-08 실측값(사용자).
DEFAULT_BASE_HEIGHT_MM = 960.0
#: 홀더 맨 아래가 플랜지 축보다 아래인 거리 [mm] — 홀더 종류(탐촉자 수)별. 노그리퍼는 0.
DEFAULT_HOLDER_DROP_MM = {5: 233.0, 8: 275.0}
#: 0.5 mm 까지는 같은 것으로 본다(정수 mm 입력과 반올림).
TOLERANCE_MM = 0.5


@dataclass(frozen=True)
class HeightLimits:
    base_mm: float          # B0
    lift_max_mm: float      # L_max
    z_min_mm: float         # 팔 하강 한계(플랜지 Z, 베이스 기준)
    z_max_mm: float         # 팔 상승 한계(플랜지 Z, 베이스 기준)
    holder_drop_mm: float   # D_h

    @property
    def lowest_mm(self) -> float:
        """첫 줄 탐촉자 중심이 갈 수 있는 가장 낮은 바닥 높이 — 리프트 0 · 팔 하강 한계."""
        return self.base_mm + self.z_min_mm

    @property
    def top_mm(self) -> float:
        """탐촉자 중심이 갈 수 있는 가장 높은 바닥 높이 = B0 + L_max + Z_max."""
        return self.base_mm + self.lift_max_mm + self.z_max_mm

    @property
    def stroke_mm(self) -> float:
        """리프트를 세운 채 팔로 훑을 수 있는 세로 = Z_max − Z_min."""
        return self.z_max_mm - self.z_min_mm


@dataclass(frozen=True)
class StartHeightPlan:
    target_mm: float        # H — 첫 줄 탐촉자 중심 바닥 높이
    lift_mm: float          # L
    start_z_mm: float       # Z_f
    holder_bottom_mm: float  # H − D_h
    reason: str = ""        # 못 하면 그 까닭

    @property
    def ok(self) -> bool:
        return not self.reason


def start_z_mm(target_mm: float, lift_mm: float, base_mm: float) -> float:
    """Z_f = H − B0 − L."""
    return float(target_mm) - float(base_mm) - float(lift_mm)


def reach_problem(target_mm: float, span_mm: float, limits: HeightLimits) -> str:
    """리프트를 어떻게 두든 이 구역을 못 훑으면 그 까닭(지금 리프트와 무관). 되면 ""."""
    h = float(target_mm)
    span = max(float(span_mm), 0.0)
    bottom = h - limits.holder_drop_mm
    if bottom < -TOLERANCE_MM:
        return (f"첫 줄 홀더 맨 아래가 바닥보다 {-bottom:,.0f} mm 낮습니다(탐촉자 중심 {h:,.0f} mm − "
                f"홀더 {limits.holder_drop_mm:,.0f} mm) — 스캔 시작 높이를 올려야 합니다")
    if h < limits.lowest_mm - TOLERANCE_MM:
        return (f"첫 줄 높이 {h:,.0f} mm 가 가장 낮은 높이 {limits.lowest_mm:,.0f} mm (로봇 베이스 "
                f"{limits.base_mm:,.0f} + 팔 하강 한계 {limits.z_min_mm:,.0f}, 리프트 0)보다 낮습니다")
    if h + span > limits.top_mm + TOLERANCE_MM:
        return (f"구역 위 끝 {h + span:,.0f} mm 가 최대 작업 높이 {limits.top_mm:,.0f} mm (로봇 베이스 "
                f"{limits.base_mm:,.0f} + 리프트 한계 {limits.lift_max_mm:,.0f} + 팔 상승 한계 "
                f"{limits.z_max_mm:,.0f})를 넘습니다")
    if span > limits.stroke_mm + TOLERANCE_MM:
        return (f"구역 세로 {span:,.0f} mm 가 팔이 리프트를 세운 채 오를 수 있는 높이 "
                f"{limits.stroke_mm:,.0f} mm (상승 한계 − 하강 한계)보다 큽니다")
    return ""


def plan_start_height(target_mm: float, span_mm: float, current_lift_mm: float,
                      limits: HeightLimits) -> StartHeightPlan:
    """구역(첫 줄 바닥 높이 H, 세로 span)을 훑을 리프트 높이와 플랜지 Z.

    지금 리프트에서 팔만으로 되면 리프트를 그대로 둔다(주행 전에 0 으로 내리므로 낮은 구역은 리프트를
    올리지 않는다). 아니면 팔을 하강 한계에 두는 높이로 리프트를 옮긴다(위로 가장 넉넉하다).
    """
    h = float(target_mm)
    span = max(float(span_mm), 0.0)
    current = float(current_lift_mm)
    z_now = start_z_mm(h, current, limits.base_mm)
    if (0.0 <= current <= limits.lift_max_mm + TOLERANCE_MM
            and z_now >= limits.z_min_mm - TOLERANCE_MM
            and z_now + span <= limits.z_max_mm + TOLERANCE_MM):
        lift = current
    else:
        lift = min(max(h - limits.base_mm - limits.z_min_mm, 0.0), max(limits.lift_max_mm, 0.0))
    z = start_z_mm(h, lift, limits.base_mm)
    return StartHeightPlan(h, lift, z, h - limits.holder_drop_mm, reach_problem(h, span, limits))


def check_at_lift(target_mm: float, span_mm: float, lift_mm: float,
                  limits: HeightLimits) -> StartHeightPlan:
    """리프트가 실제로 선 높이에서 다시 셈한다 — 리프트가 목표와 조금 달라도 Z 로 맞춘다."""
    h = float(target_mm)
    span = max(float(span_mm), 0.0)
    z = start_z_mm(h, lift_mm, limits.base_mm)
    reason = reach_problem(h, span, limits)
    if not reason and z < limits.z_min_mm - TOLERANCE_MM:
        reason = (f"리프트 {lift_mm:,.0f} mm 에서는 플랜지 Z {z:,.0f} mm 가 팔 하강 한계 "
                  f"{limits.z_min_mm:,.0f} mm 보다 낮습니다 — 리프트가 너무 높습니다")
    if not reason and z + span > limits.z_max_mm + TOLERANCE_MM:
        reason = (f"리프트 {lift_mm:,.0f} mm 에서는 구역 위 끝 플랜지 Z {z + span:,.0f} mm 가 팔 상승 "
                  f"한계 {limits.z_max_mm:,.0f} mm 를 넘습니다 — 리프트가 너무 낮습니다")
    return StartHeightPlan(h, float(lift_mm), z, h - limits.holder_drop_mm, reason)
