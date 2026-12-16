"""스캔이 끝난 뒤 마킹(2026-12-16 사용자 검토).

순서: 리프트 0 → 로봇 파킹 → 아웃트리거 올림 → 차량 이동 → 아웃트리거 고정(도착 HOLD) → 로봇 언파킹 → 점 높이로
리프트 → 마킹 태스크.

  · 차량은 스캔처럼 반시계(앞) 방향으로만 돈다. 마지막 구역은 구역 가운데에 맞추느라 QR(위치 0)보다 뒤에 서 있다 —
    점이 그보다 앞(작은 x)이면 뒤로 거의 한 바퀴를 가지 않고 QR 을 지나 「지금 → QR 가운데 + QR → 점」만큼 간다.
  · 예전에는 팔이 받침대 위(파킹)인 채로 점 높이까지 리프트를 올렸다 — 언파킹은 마킹 태스크를 틀 때에야 했다.
    이제 리프트 전에 팔을 홈으로 되돌린다.
  · 예전에는 ERUT y 를 그대로 리프트 높이로 쓰고 플랜지 Z(361)를 안 보내 마지막 스캔 구역의 Z 가 남았다. v7 은 스캔처럼
    스캔 시작 높이 + y 로 리프트 · 플랜지 Z 를 함께 정한다.
"""

import math

import pytest

from smr_operator_ui.app import OperatorWindow
from smr_operator_ui.services.scan_height import plan_start_height

PARKED = 2


@pytest.fixture
def window(qtbot):
    w = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(w)
    qtbot.waitUntil(lambda: not w._initial_scopes, timeout=5000)
    w.main_screen.orbit_view.set_target_dimensions(2.0, 6.0)        # 지름 2 m 원통
    w.commands, w.values = [], []
    w.ros_status.call_command = lambda name, *args, **kwargs: w.commands.append(name) or True
    w.ros_status.send_value = lambda name, value: w.values.append((name, value)) or True
    w.ros_status.send_pose = lambda name, values: True
    yield w
    w.close()


def _lap(w) -> float:
    return math.pi * 2000.0 * w._travel_scale()


def test_the_vehicle_keeps_going_forward_past_the_qr(window) -> None:
    lap = _lap(window)
    window.amr.reset(lap - 300.0)                    # 마지막 구역 가운데 — QR 보다 300 mm 뒤
    point_x = 500.0                                  # QR 에서 조금 앞의 점
    target = window._mark_vehicle_target(point_x)
    expected = window._vehicle_x(point_x)
    assert target == pytest.approx(lap - 300.0 + 300.0 + expected), "QR 까지 300 + QR 에서 점까지"
    assert target > window.amr.position, "뒤로 가지 않는다"


def test_a_point_ahead_goes_straight_and_the_same_place_stays(window) -> None:
    window.amr.reset(1000.0)
    ahead = window._vehicle_x(3000.0)
    assert window._mark_vehicle_target(3000.0) == pytest.approx(ahead)
    window.amr.reset(ahead + 0.5)                    # 0.5 mm 지나 있다 — 한 바퀴 다시 돌지 않는다
    assert window._mark_vehicle_target(3000.0) == pytest.approx(ahead + 0.5)


def test_past_the_qr_the_position_folds_back_into_one_lap(window) -> None:
    lap = _lap(window)
    window.amr.reset(lap + 120.0)
    window._wrap_vehicle_position()
    assert window.amr.position == pytest.approx(120.0)


def test_mark_lift_unparks_first_then_moves_to_the_planned_height(window) -> None:
    window._task_version = "dusan_v7"
    window.screens["scan_setup"].start_height_mm = lambda: 400.0       # ERUT 거치 높이
    lifts: list = []
    window.lift.move_to = lambda target, unit="", label="", **kw: lifts.append(target)
    window.mark_runner.start([{"id": "p1", "x": 0.0, "y": 1200.0}], 600.0, 800.0)
    # 점에 도착해 아웃트리거가 고정됐고 팔은 받침대 위(파킹) — 리프트를 부른다.
    window.outrigger.reset(1.0)
    window._on_robot_task_state(3)
    window._on_robot_at_home(True)
    window._on_robot_at_home(False)
    window._on_arm_park(PARKED)
    window._move_lift_for_mark({"id": "p1", "x": 0.0, "y": 1200.0})
    assert lifts == [], "팔이 받침대 위면 리프트를 올리지 않는다"
    assert "home" in window.commands, "먼저 팔을 받침대에서 홈으로 되돌린다(언파킹)"
    # 홈에 닿았다 — 이제 리프트.
    window._on_arm_park(0)
    window._on_robot_at_home(True)
    plan = plan_start_height(400.0 + 1200.0, 0.0, window._height_limits())
    assert lifts == [pytest.approx(plan.lift_mm)]
    assert ("start_z", int(round(plan.start_z_mm * 10.0))) in window.values, "플랜지 Z 도 함께 보낸다"
    window.mark_runner.cancel()
