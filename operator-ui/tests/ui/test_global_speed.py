"""메인 화면 속도 바 = 전체 속도 — 코봇 · 차량 주행 · 리프트에 같은 비율 (2026-11-26)."""

from smr_operator_ui.app import OperatorWindow


def test_speed_bar_scales_vehicle_and_lift_speeds(qtbot) -> None:
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    sent = []
    window.ros_status.send_value = lambda name, value: sent.append((name, value)) or True
    amr, lift = window._vehicle_amr, window._vehicle_lift
    amr.speed_mps, lift.speed_mps = 0.2, 0.05

    window._apply_speed_ratio(50, source="속도 바")
    assert ("speed_ratio", 50) in sent, "코봇에도 그대로 간다"
    assert amr.effective_speed_mps == 0.1
    assert amr.job_values()[0] == 0.1, "SetJob 주행 속도에 비율이 걸린다"
    assert lift.speed_scale == 0.5

    window._show_speed_scale(30)                         # 펜던트에서 바꾼 실제 비율도 따른다
    assert abs(amr.effective_speed_mps - 0.06) < 1e-9
    window._show_speed_scale(0)                          # 범위 밖(값 없음)은 무시
    assert abs(amr.effective_speed_mps - 0.06) < 1e-9
    window.close()


def test_speed_bar_shows_only_the_percent(qtbot) -> None:
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    bar = window.main_screen.speed_bar
    window.show()
    assert not bar.mms_label.isVisible() and not bar.scan_label.isVisible()
    assert bar.value_label.isVisible()
    window.close()


def test_drive_speed_never_drops_below_the_agv_minimum(qtbot) -> None:
    """AGV 노드는 0.01 m/s 보다 느린 주행을 거절한다(2026-11-30) — 비율을 낮춰도 그 아래로 안 보낸다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    amr = window._vehicle_amr
    amr.speed_mps = 0.1
    window._apply_global_speed(5)                        # 0.005 m/s 가 될 자리
    assert amr.effective_speed_mps == amr.MIN_DRIVE_SPEED_MPS == 0.01
    amr.speed_mps = 0.0
    assert amr.effective_speed_mps == 0.0
    window.close()


def test_estimate_timings_are_fixed_representative_values(qtbot) -> None:
    """if-0.18 Q-71 · Q-76 (2026-12-16 사용자) — 예상 시간 값은 속도 막대로 바꾸지 않는 대표값이고 예전 값의 2 배다.
    이동 속도는 차량 설정 속도의 1/2 을 모재 x 기준(궤적 배율로 나눔)으로."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window._vehicle_amr.speed_mps = 0.1
    window._apply_global_speed(100)
    first = window._estimate_timings()
    window._apply_global_speed(30)
    window._speed_scale_percent = 30
    assert window._estimate_timings() == first, "속도 막대를 바꿔도 그대로"
    assert (first["line_shift_ms"], first["area_approach_ms"]) == (4000, 180000)
    assert first["travel_speed_mm_s"] == round(100.0 * 0.5 / window._travel_scale(), 1)
    window.close()
