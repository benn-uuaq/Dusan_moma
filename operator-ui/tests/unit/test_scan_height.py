"""v7 스캔 시작 높이 계산(services/scan_height, 2026-12-08 · 하강 한계 없앰 12-09 · EOAT 중심 기준 12-10).

H = 첫 줄 EOAT 중심 바닥 높이(받침대 높이 + 구역 y), C = H + D_e(EOAT 중심거리 → 플랜지 축), Z_f = C − B0 − L, H ≥ 0,
Z_f + 세로 ≤ Z_max, C + 세로 ≤ B0 + L_max + Z_max.
리프트 = clamp(C + 세로 − B0 − Z_max + 여유 10, 0, L_max) — 시작 높이만으로 정한다.
"""

import pytest

from smr_operator_ui.services.scan_height import (
    LIFT_MARGIN_MM, HeightLimits, check_at_lift, plan_start_height, reach_problem, start_z_mm,
)

LIMITS = HeightLimits(base_mm=960, lift_max_mm=3500, z_max_mm=960, holder_drop_mm=93)


def test_flange_z_is_holder_centre_minus_base_minus_lift():
    assert start_z_mm(1000, 0, 960) == 40
    assert start_z_mm(2000, 1340, 960) == -300
    assert LIMITS.center_mm(1000) == 1093, "플랜지 축 = EOAT 중심 + D_e"


def test_limits():
    assert LIMITS.lowest_mm == 0, "EOAT 중심은 바닥 0 까지 간다"
    assert LIMITS.top_mm == 5420
    assert LIFT_MARGIN_MM == 10


def test_the_eoat_centre_goes_to_the_start_height_not_the_flange():
    """2026-12-10 — 시작 높이(받침대 높이)에는 EOAT 중심이 가고, 플랜지 축은 EOAT 중심거리만큼 위다."""
    plan = plan_start_height(1000, 500, LIMITS)
    assert (plan.lift_mm, plan.start_z_mm, plan.center_mm, plan.reason) == (0, 133, 1093, "")
    assert plan.center_mm - LIMITS.holder_drop_mm == 1000, "EOAT 중심 = 시작 높이(받침대 높이)"


def test_start_height_zero_puts_the_lowest_probe_on_the_floor():
    plan = plan_start_height(0, 500, LIMITS)
    assert plan.ok and plan.center_mm == 93 and plan.start_z_mm == 93 - 960


def test_no_holder_means_the_flange_itself():
    plan = plan_start_height(1000, 500, HeightLimits(960, 3500, 960, 0))
    assert plan.center_mm == 1000 and plan.start_z_mm == 40


def test_lift_is_the_lowest_that_brings_the_zone_top_inside_the_arm():
    plan = plan_start_height(2000, 500, LIMITS)              # 2093 + 500 − 1920 = 673 + 10
    assert plan.ok and plan.lift_mm == 683 and plan.start_z_mm == 450
    assert plan.start_z_mm + 500 <= LIMITS.z_max_mm


def test_there_is_no_arm_lower_limit():
    plan = plan_start_height(200, 500, LIMITS)               # Z = 293 − 960 = −667 — 막지 않는다
    assert plan.ok and plan.lift_mm == 0 and plan.start_z_mm == -667


def test_lift_is_capped_at_its_limit():
    plan = plan_start_height(4910, 415, LIMITS)              # 5003 + 415 − 1920 = 3498 + 10 → 3500
    assert plan.ok and plan.lift_mm == 3500 and plan.start_z_mm == 543


@pytest.mark.parametrize("target, span, words", [
    (-50, 500, "바닥보다 50 mm"),
    (5000, 600, "5,420"),
    (4800, 600, "5,493"),                                    # EOAT 중심 위 끝 5400 이어도 플랜지 5493 > 5420
])
def test_unreachable_zones_say_why(target, span, words):
    reason = reach_problem(target, span, LIMITS)
    assert words in reason
    assert plan_start_height(target, span, LIMITS).reason == reason


def test_rechecks_at_the_height_the_lift_actually_stopped():
    plan = check_at_lift(2000, 500, 678, LIMITS)             # 5 mm 덜 올라갔다 — 여유 안
    assert plan.ok and plan.start_z_mm == 455
    assert "너무 낮" in check_at_lift(2000, 500, 663, LIMITS).reason      # 위 끝 Z 970 > 960
    assert check_at_lift(2000, 500, 1400, LIMITS).ok, "더 올라간 것은 막지 않는다(하강 한계 없음)"
