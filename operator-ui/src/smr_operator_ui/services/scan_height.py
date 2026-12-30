"""v7 스캔 시작 높이 계산 (2026-12-08).

v7 로봇 태스크는 펜던트에서 티칭한 그리퍼 부착 위치(gripper_target_pose)의 깊이 · 좌우 · 회전을 그대로 쓰고,
높이(로봇 베이스 기준 플랜지 높이)는 RCS 가 계산해 레지스터 361(0.1 mm, 부호 있음) · 362(= 1 이면 씀)로 준다.
로봇은 티칭한 높이와의 차이(361 − 티칭 Z)만큼 **툴 +Y**(벽을 따라 위)로 옮긴다(2026-12-10) — 베이스 Z(수직)로
옮기면 툴이 수평에서 기운 만큼(1.9° 면 1 m 에 33 mm) 벽과의 거리가 앞뒤로 바뀌었다. 줄 높이 · 마킹 높이(ERUT
작업 영역의 y)도 툴 +Y 다. 툴 Y 는 수직에서 2° 안쪽이라(12-10 티칭) 바닥 높이로는 1 m 에 0.6 mm 밖에 차이 나지 않는다 —
여기 계산은 수직 높이 그대로 둔다. 센서판은 그 자리에서 툴 +Z 로 다가가 센서가 닿은 곳을 진짜 부착 위치로 보고,
논센서판은 그 자리가 곧 부착 위치(프로브 센터)다.

높이는 모두 **바닥 기준 mm** 로 맞춘다.

    H_s = 스캔 시작 높이 = 검사체(모재)를 올려 둔 받침대의 높이 — 바닥에서 검사체 아래 끝(ERUT 구역 y 0)까지
    H   = 이번 구역 첫 줄 **EOAT 중심**(ㄹ자 경로가 지나는 점)의 바닥 높이 = H_s + 구역 아래 끝(ERUT start.y)
    D_e = EOAT 중심거리 — 플랜지 축에서 EOAT 중심까지 툴 −Y 쪽(5축 · 8축 홀더 같은 값 140, 노그리퍼 0 — 스캔 작업 설정)
    C   = 플랜지 축의 바닥 높이 = H + D_e
    B0  = 리프트 0 에서 로봇 베이스의 바닥 높이(기본 960)
    L   = 리프트 높이
    Z_f = 플랜지 Z(로봇 베이스 기준) = C − B0 − L = H + D_e − B0 − L
    EOAT 중심 H ≥ 0 — 받침대 높이 0 이면 첫 줄 EOAT 중심이 바닥 높이 0 에서 시작한다.

2026-12-10 사용자 — 개념만 바꿨다(계산식 · 베이스 높이 그대로): 「5축 · 8축 홀더 최하단 탐촉자」(233 · 275) 두 칸을
「EOAT 중심거리」 한 칸(140)으로 합쳤고, 스캔 시작 높이는 검사체 받침대의 높이다. 코드 이름 holder_drop_mm 은 D_e 다.

팔은 구역 하나를 리프트를 세운 채 훑는다 — 구역 세로(span)만큼 플랜지가 오른다.
    Z_f + span ≤ Z_max      (Z_max = 차량 설정의 로봇팔 상승 한계)
리프트는 시작 높이로 정한다 — 구역 위 끝(플랜지)이 팔 상승 한계에 들어오는 가장 낮은 높이
    L = clamp(C + span − B0 − Z_max + 여유, 0, L_max)     (여유 = 리프트 도착 허용 오차 ±5 mm 를 넘는 10 mm)
팔 하강 한계는 두지 않는다(2026-12-09 사용자 결정 — 시작 높이에 맞춰 계산한 대로 움직여야 한다). 지금 리프트
높이와 상관없이 같은 시작 높이면 늘 같은 리프트 · Z 다.
"""

from __future__ import annotations

from dataclasses import dataclass

#: 리프트 0 에서 로봇 베이스의 바닥 높이 [mm] — 2026-12-08 실측값(사용자).
DEFAULT_BASE_HEIGHT_MM = 960.0
#: EOAT 중심거리 [mm] — 플랜지 축에서 EOAT 중심까지 툴 −Y 쪽. 5축 · 8축 홀더 같은 값(2026-12-10), 노그리퍼는 0.
DEFAULT_EOAT_CENTER_MM = 140.0
#: 원통 상단면(ㄱ자 홀더) — 모재 윗면을 0 으로 본 플랜지 높이 [mm] (2026-12-29 사용자: 측정 −100 + 50, 스캔 −100 − 50).
DEFAULT_TOP_PROBE_MM = -50.0
DEFAULT_TOP_SCAN_MM = -150.0
#: 0.5 mm 까지는 같은 것으로 본다(정수 mm 입력과 반올림).
TOLERANCE_MM = 0.5


@dataclass(frozen=True)
class HeightLimits:
    base_mm: float          # B0
    lift_max_mm: float      # L_max
    z_max_mm: float         # 팔 상승 한계(플랜지 Z, 베이스 기준)
    holder_drop_mm: float   # D_e — EOAT 중심거리(플랜지 축 → EOAT 중심), 노그리퍼 0

    @property
    def lowest_mm(self) -> float:
        """첫 줄 EOAT 중심이 갈 수 있는 가장 낮은 바닥 높이 — 바닥(0)."""
        return 0.0

    @property
    def top_mm(self) -> float:
        """플랜지 축이 갈 수 있는 가장 높은 바닥 높이 = B0 + L_max + Z_max."""
        return self.base_mm + self.lift_max_mm + self.z_max_mm

    def center_mm(self, eoat_mm: float) -> float:
        """EOAT 중심 바닥 높이 H → 플랜지 축 바닥 높이 C = H + D_e."""
        return float(eoat_mm) + max(float(self.holder_drop_mm), 0.0)


@dataclass(frozen=True)
class StartHeightPlan:
    target_mm: float        # H — 첫 줄 EOAT 중심 바닥 높이
    lift_mm: float          # L
    start_z_mm: float       # Z_f
    center_mm: float        # C = H + D_e — 플랜지 축 바닥 높이
    reason: str = ""        # 못 하면 그 까닭

    @property
    def ok(self) -> bool:
        return not self.reason


def start_z_mm(center_mm: float, lift_mm: float, base_mm: float) -> float:
    """Z_f = C − B0 − L (C = 플랜지 축의 바닥 높이)."""
    return float(center_mm) - float(base_mm) - float(lift_mm)


#: 리프트를 올릴 때 더 올리는 여유 [mm] — 리프트는 목표 ±5 mm 에서 도착으로 본다(VehicleLiftAdapter). 덜 올라가
#: 서도 구역 위 끝이 팔 상승 한계를 넘지 않게 한다.
LIFT_MARGIN_MM = 10.0


def lift_for(target_mm: float, span_mm: float, limits: HeightLimits) -> float:
    """구역 위 끝(플랜지)이 팔 상승 한계에 들어오는 가장 낮은 리프트 = clamp(C + span − B0 − Z_max + 여유, 0, L_max).

    리프트가 필요 없으면(0 이하) 0 — 여유도 더하지 않는다. target_mm 은 EOAT 중심 높이 H.
    """
    need = limits.center_mm(target_mm) + max(float(span_mm), 0.0) - limits.base_mm - limits.z_max_mm
    if need <= 0.0:
        return 0.0
    return min(need + LIFT_MARGIN_MM, max(limits.lift_max_mm, 0.0))


def reach_problem(target_mm: float, span_mm: float, limits: HeightLimits) -> str:
    """이 구역을 못 훑으면 그 까닭(지금 리프트와 무관). 되면 "". target_mm 은 EOAT 중심 높이 H."""
    h = float(target_mm)
    span = max(float(span_mm), 0.0)
    if h < -TOLERANCE_MM:
        return (f"첫 줄 EOAT 중심이 바닥보다 {-h:,.0f} mm 낮습니다 — 스캔 시작 높이(받침대 높이)를 올려야 합니다")
    center = limits.center_mm(h)
    if center + span > limits.top_mm + TOLERANCE_MM:
        return (f"구역 위 끝 플랜지 {center + span:,.0f} mm (EOAT 중심 {h + span:,.0f} + EOAT 중심거리 "
                f"{limits.holder_drop_mm:,.0f})가 최대 작업 높이 {limits.top_mm:,.0f} mm (로봇 베이스 "
                f"{limits.base_mm:,.0f} + 리프트 한계 {limits.lift_max_mm:,.0f} + 팔 상승 한계 "
                f"{limits.z_max_mm:,.0f})를 넘습니다")
    return ""


def plan_start_height(target_mm: float, span_mm: float, limits: HeightLimits) -> StartHeightPlan:
    """구역(첫 줄 EOAT 중심 바닥 높이 H, 세로 span)을 훑을 리프트 높이와 플랜지 Z — 시작 높이만으로 정한다."""
    h = float(target_mm)
    center = limits.center_mm(h)
    lift = lift_for(h, span_mm, limits)
    z = start_z_mm(center, lift, limits.base_mm)
    return StartHeightPlan(h, lift, z, center, reach_problem(h, span_mm, limits))


def check_at_lift(target_mm: float, span_mm: float, lift_mm: float,
                  limits: HeightLimits) -> StartHeightPlan:
    """리프트가 실제로 선 높이에서 다시 셈한다 — 리프트가 목표와 조금 달라도 Z 로 맞춘다."""
    h = float(target_mm)
    span = max(float(span_mm), 0.0)
    center = limits.center_mm(h)
    z = start_z_mm(center, lift_mm, limits.base_mm)
    reason = reach_problem(h, span, limits)
    if not reason and z + span > limits.z_max_mm + TOLERANCE_MM:
        reason = (f"리프트 {lift_mm:,.0f} mm 에서는 구역 위 끝 플랜지 Z {z + span:,.0f} mm 가 팔 상승 "
                  f"한계 {limits.z_max_mm:,.0f} mm 를 넘습니다 — 리프트가 너무 낮습니다")
    return StartHeightPlan(h, float(lift_mm), z, center, reason)
