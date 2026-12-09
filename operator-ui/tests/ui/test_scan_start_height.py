"""v7 스캔 시작 높이 — RCS 가 리프트와 그리퍼 부착 높이(플랜지 Z, 361 · 362)를 정한다(2026-12-08)."""

import pytest

from smr_operator_ui.app import OperatorWindow


@pytest.fixture
def window(qtbot):
    w = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(w)
    qtbot.waitUntil(lambda: not w._initial_scopes, timeout=5000)
    w._task_version = "dusan_v7"
    w._work_area_extra = {"eoat_w_mm": 30.0, "eoat_h_mm": 30.0, "eoat_type": 5.0}
    vehicle = w.screens["vehicle"]
    vehicle.field(vehicle.REACH_FIELD).setValue(960)
    vehicle.field(vehicle.LIFT_MAX_FIELD).setValue(3500)
    w.screens["scan_setup"].set_start_height(1000)
    w.sent = []
    w.ros_status.writable = lambda name: True
    w.ros_status.lacks_write = lambda name: False
    w.ros_status.send_value = lambda name, value: w.sent.append((name, value)) or True
    w._cell_span_mm = lambda: 500.0
    yield w
    w.close()


def test_low_zone_keeps_the_lift_and_sends_the_flange_z(window) -> None:
    window.lift.reset(0.0)
    window._move_lift_for_cell_v7(0.0, 500.0)
    assert ("start_z", 400) in window.sent, "40 mm = 1000 − 960 − 0 → 0.1 mm 단위"
    assert ("scan_y_base", 1000) in window.sent, "359 는 바닥 기준"
    assert "scan_z_offset" not in [name for name, _ in window.sent], "v7 은 358 을 쓰지 않는다"
    assert window.lift.target == 0.0


def test_high_zone_raises_the_lift_then_rechecks_at_the_real_height(window) -> None:
    window.lift.reset(0.0)
    window._move_lift_for_cell_v7(1000.0, 500.0)               # 첫 줄 2000 mm, 위 끝 2500
    # 리프트 = 2500 − 960 − 960 + 여유 10 = 590, Z = 2000 − 960 − 590 = 450(위 끝 Z 950 ≤ 960)
    assert window.lift.target == 590.0
    assert ("start_z", 4500) in window.sent
    window.sent.clear()
    window.lift.reset(585.0)                                    # 리프트가 5 mm 덜 올라가 섰다
    assert window._confirm_start_z()
    assert ("start_z", 4550) in window.sent


def test_same_start_height_gives_the_same_lift_whatever_the_lift_is_now(window) -> None:
    """하강 한계가 없다(2026-12-09) — 지금 리프트 높이와 상관없이 시작 높이만으로 리프트 · Z 를 정한다."""
    window.lift.reset(1500.0)
    window._move_lift_for_cell_v7(0.0, 500.0)                  # 첫 줄 1000 — 리프트 0 · Z 40
    assert window.lift.target == 0.0
    assert ("start_z", 400) in window.sent


def test_holder_below_the_floor_is_refused(window) -> None:
    problems: list[str] = []
    window._on_vehicle_problem = problems.append
    window.screens["scan_setup"].set_start_height(200)
    window._move_lift_for_cell_v7(0.0, 500.0)
    assert problems and "바닥보다 33 mm" in problems[0]
    assert not [name for name, _ in window.sent if name == "start_z"]


def test_erut_zone_blocker_uses_the_floor_limits(window) -> None:
    assert window._zone_reach_blocker(3000, 600) == ""         # 4000 ~ 4600 ≤ 5420
    reason = window._zone_reach_blocker(4000, 600)              # 5000 ~ 5600
    assert "5,420" in reason and "960" in reason


def test_old_node_without_the_register_is_refused(window) -> None:
    problems: list[str] = []
    window._on_vehicle_problem = problems.append
    window.ros_status.lacks_write = lambda name: name == "start_z"
    window._move_lift_for_cell_v7(0.0, 500.0)
    assert problems and "colcon build" in problems[0]


def test_main_screen_start_height_is_saved_with_the_scan_setup(window) -> None:
    saved: list[tuple] = []
    setup = window.screens["scan_setup"]
    setup.save_requested.connect(lambda scope, values: saved.append((scope, dict(values))))
    window.main_screen.scan_start_changed.emit(1450.0)
    assert setup.start_height_mm() == 1450
    assert ("scan_setup", setup.values()) in saved
    assert window.main_screen.scan_start_mm() == 1450
    preview = window.main_screen.start_height_preview(1450.0, 500.0)
    # 위 끝 1950 − 960 − 960 = 30 → 리프트 30 + 여유 10 = 40, Z = 1450 − 960 − 40 = 450.
    assert "리프트 40 mm · 플랜지 Z 450" in preview and "5축 홀더 맨 아래 1,217" in preview
    assert "하강" not in preview


def test_v6_does_not_use_the_start_height(window) -> None:
    window._task_version = "dusan_v6"
    assert "쓰지 않습니다" in window._start_height_preview(1000.0, 500.0)
