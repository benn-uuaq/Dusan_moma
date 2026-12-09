"""v7 스캔 시작 높이 계산(services/scan_height, 2026-12-08 · 하강 한계 없앰 2026-12-09).

Z_f = H − B0 − L, 홀더 맨 아래 = H − D_h ≥ 0, Z_f + 세로 ≤ Z_max, 위 끝 ≤ B0 + L_max + Z_max.
리프트 = clamp(H + 세로 − B0 − Z_max + 여유 10, 0, L_max) — 시작 높이만으로 정한다.
"""

import pytest

from smr_operator_ui.services.scan_height import (
    LIFT_MARGIN_MM, HeightLimits, check_at_lift, plan_start_height, reach_problem, start_z_mm,
)

LIMITS = HeightLimits(base_mm=960, lift_max_mm=3500, z_max_mm=960, holder_drop_mm=93)


def test_flange_z_is_floor_height_minus_base_minus_lift():
    assert start_z_mm(1000, 0, 960) == 40
    assert start_z_mm(2000, 1340, 960) == -300


def test_limits():
    assert LIMITS.lowest_mm == 93, "홀더 맨 아래가 바닥에 닿는 높이"
    assert LIMITS.top_mm == 5420
    assert LIFT_MARGIN_MM == 10


def test_no_lift_when_the_zone_top_is_within_the_arm():
    plan = plan_start_height(1000, 500, LIMITS)
    assert (plan.lift_mm, plan.start_z_mm, plan.holder_bottom_mm, plan.reason) == (0, 40, 907, "")


def test_lift_is_the_lowest_that_brings_the_zone_top_inside_the_arm():
    plan = plan_start_height(2000, 500, LIMITS)              # 2500 − 1920 = 580 + 10
    assert plan.ok and plan.lift_mm == 590 and plan.start_z_mm == 450
    assert plan.start_z_mm + 500 <= LIMITS.z_max_mm


def test_there_is_no_arm_lower_limit():
    plan = plan_start_height(200, 500, LIMITS)               # Z = 200 − 960 = −760 — 막지 않는다
    assert plan.ok and plan.lift_mm == 0 and plan.start_z_mm == -760


def test_lift_is_capped_at_its_limit():
    plan = plan_start_height(5000, 415, LIMITS)              # 3495 + 10 → 3500
    assert plan.ok and plan.lift_mm == 3500 and plan.start_z_mm == 540


@pytest.mark.parametrize("target, span, words", [
    (50, 500, "바닥보다 43 mm"),                    # 홀더 맨 아래 50 − 93
    (5000, 600, "5,420"),
])
def test_unreachable_zones_say_why(target, span, words):
    reason = reach_problem(target, span, LIMITS)
    assert words in reason
    assert plan_start_height(target, span, LIMITS).reason == reason


def test_rechecks_at_the_height_the_lift_actually_stopped():
    plan = check_at_lift(2000, 500, 585, LIMITS)             # 5 mm 덜 올라갔다 — 여유 안
    assert plan.ok and plan.start_z_mm == 455
    assert "너무 낮" in check_at_lift(2000, 500, 570, LIMITS).reason      # 위 끝 Z 970 > 960
    assert check_at_lift(2000, 500, 1400, LIMITS).ok, "더 올라간 것은 막지 않는다(하강 한계 없음)"
