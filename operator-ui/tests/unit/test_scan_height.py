"""v7 스캔 시작 높이 계산(services/scan_height, 2026-12-08).

Z_f = H − B0 − L, 홀더 맨 아래 = H − D_h ≥ 0, 팔 Z_min ≤ Z_f · Z_f + 세로 ≤ Z_max, 위 끝 ≤ B0 + L_max + Z_max.
"""

import pytest

from smr_operator_ui.services.scan_height import (
    HeightLimits, check_at_lift, plan_start_height, reach_problem, start_z_mm,
)

LIMITS = HeightLimits(base_mm=960, lift_max_mm=3500, z_min_mm=-300, z_max_mm=960, holder_drop_mm=93)


def test_flange_z_is_floor_height_minus_base_minus_lift():
    assert start_z_mm(1000, 0, 960) == 40
    assert start_z_mm(2000, 1340, 960) == -300


def test_limits():
    assert LIMITS.lowest_mm == 660
    assert LIMITS.top_mm == 5420
    assert LIMITS.stroke_mm == 1260


def test_keeps_the_lift_when_the_arm_reaches():
    plan = plan_start_height(1000, 500, 0, LIMITS)
    assert (plan.lift_mm, plan.start_z_mm, plan.holder_bottom_mm, plan.reason) == (0, 40, 907, "")


def test_moves_the_lift_so_the_arm_starts_at_its_lowest():
    plan = plan_start_height(2000, 500, 0, LIMITS)
    assert plan.ok and plan.lift_mm == 1340 and plan.start_z_mm == -300


def test_a_raised_lift_is_kept_if_the_zone_fits():
    plan = plan_start_height(2000, 500, 1000, LIMITS)          # Z = 40, 위 끝 540
    assert plan.ok and plan.lift_mm == 1000 and plan.start_z_mm == 40


def test_lift_is_capped_and_the_arm_takes_the_rest():
    plan = plan_start_height(4800, 500, 0, LIMITS)            # 리프트 4140 → 3500, Z 340
    assert plan.ok and plan.lift_mm == 3500 and plan.start_z_mm == 340


@pytest.mark.parametrize("target, span, words", [
    (50, 500, "바닥보다 43 mm"),                    # 홀더 맨 아래 50 − 93
    (600, 500, "가장 낮은 높이 660"),
    (5000, 600, "5,420"),
    (2000, 1300, "1,260"),
])
def test_unreachable_zones_say_why(target, span, words):
    reason = reach_problem(target, span, LIMITS)
    assert words in reason
    assert plan_start_height(target, span, 0, LIMITS).reason == reason


def test_rechecks_at_the_height_the_lift_actually_stopped():
    plan = check_at_lift(2000, 500, 1335, LIMITS)
    assert plan.ok and plan.start_z_mm == -295
    assert "너무 높" in check_at_lift(2000, 500, 1400, LIMITS).reason     # Z −360 < −300
    assert "너무 낮" in check_at_lift(2000, 500, 500, LIMITS).reason      # 위 끝 Z 1040 > 960
