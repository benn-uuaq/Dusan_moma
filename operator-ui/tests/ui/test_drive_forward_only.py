"""차량은 앞(반시계)으로만 — RCS 는 뒤로(−) 가는 거리를 보내지 않는다(2026-12-16 사용자).

현장: 구역이 영점(−) 쪽이 가깝거나 목표를 한참 지나 있으면 RCS 가 「지금 위치 − 목표」로 − 거리를 보냈다. 뒤로 가는
것은 차량이 스스로 위치를 잡는 동작(QR 정렬 등)뿐이어야 한다. 원통은 QR 을 지나 한 바퀴 돌아 목표로 가고, 곡판은
감기지 않아 뒤 목표면 보내지 않고 장애로 알린다.
"""

import math

import pytest

from smr_operator_ui.app import OperatorWindow


@pytest.fixture
def window(qtbot):
    w = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(w)
    qtbot.waitUntil(lambda: not w._initial_scopes, timeout=5000)
    w.main_screen.orbit_view.set_target_dimensions(2.0, 6.0)        # 지름 2 m 원통
    yield w
    w.close()


def _lap(w) -> float:
    return math.pi * 2000.0 * w._travel_scale()


def test_a_target_behind_goes_forward_past_the_qr(window) -> None:
    lap = _lap(window)
    window.amr.reset(lap - 200.0)
    assert window._forward_vehicle_target(300.0) == pytest.approx(lap - 200.0 + 200.0 + 300.0)
    window.amr.reset(1500.0)
    assert window._forward_vehicle_target(1000.0) == pytest.approx(1500.0 + lap - 500.0), "지난 목표 — 한 바퀴"


def test_ahead_or_same_place_is_unchanged(window) -> None:
    window.amr.reset(1000.0)
    assert window._forward_vehicle_target(2500.0) == pytest.approx(2500.0)
    assert window._forward_vehicle_target(999.5) == pytest.approx(1000.0), "같은 자리 — 움직이지 않는다"


def test_a_plate_target_behind_is_refused(window) -> None:
    window.main_screen.orbit_view.set_target_shape("curved_plate", 1.5)
    window.amr.reset(1000.0)
    assert window._forward_vehicle_target(400.0) is None
    assert window._forward_vehicle_target(1400.0) == pytest.approx(1400.0)


def test_vehicle_surface_x_only_while_driving(window) -> None:
    """if-0.18 Q-68 — 차량이 움직이는 동안만 모재 x 를 낸다(주행 거리 ÷ 궤적 배율, 둘레 안으로 접음)."""
    assert window._vehicle_surface_x() is None
    window.amr.reset(1000.0)
    window.amr.move_to(5000.0, " mm")                  # 더미 차량 — 움직이는 중
    assert window.amr.moving
    x = window._vehicle_surface_x()
    assert x is not None and x == pytest.approx(window.amr.position / window._travel_scale(), rel=0.05)
    window.amr.cancel()
