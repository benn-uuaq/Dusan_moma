"""차량 설정 화면 · 원주 거리 환산 · 리프트 대신 팔 올리기 (2026-11-09).

차량은 모재에서 「모재 거리 유지」만큼 떨어져 차량 폭의 가운데를 기준으로 돈다 —
모재 표면에서 s 만큼 옮기려면 차량은 s × (R + 거리 + 폭/2) ÷ R 만큼 달린다.
구역이 「로봇 세로 작업 범위」(1600) 안이면 리프트를 올리지 않고 팔을 든다(358).
"""


import math

import pytest
from PyQt6.QtWidgets import QPushButton

from smr_operator_ui.app import OperatorWindow


def _window(qtbot):
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window._work_area_extra = {"eoat_w_mm": 0.0, "eoat_h_mm": 0.0, "eoat_type": 0.0}
    window._task_version = "dusan_v6"
    return window


def _set(window, **values):
    vehicle = window.screens["vehicle"]
    fields = {"body": vehicle.BODY_OFFSET_FIELD, "gap": vehicle.SENSOR_GAP_FIELD, "standoff": vehicle.STANDOFF_FIELD,
              "lift_max": vehicle.LIFT_MAX_FIELD, "reach": vehicle.REACH_FIELD,
              "speed": vehicle.SPEED_FIELD}
    for key, value in values.items():
        vehicle.field(fields[key]).setValue(value)
    return vehicle


def _tap(window):
    events: list[tuple] = []
    window.erut.publish_event = lambda name, req, action, status_code=200, error=None, **kw: (
        events.append((name, action, {"status_code": status_code,
                                      **({"error": error} if error else {}), **kw})) or True)
    responses: list[dict] = []
    window.erut.publish_res = lambda req_id, action, status_code=200, error=None, **kw: (
        responses.append({"action": action, "status_code": status_code, "error": error}) or True)
    window._push_work_area_to_robot = lambda *values: None
    return events, responses


# ---- 화면 ----------------------------------------------------------------------
def test_vehicle_settings_is_in_the_settings_menu(qtbot) -> None:
    window = _window(qtbot)
    menu = window.screens["settings"]
    texts = [b.text() for b in menu.findChildren(QPushButton)]
    assert any("차량 설정" in t for t in texts)
    window.navigate("vehicle")
    assert window.stack.currentWidget() is window.screens["vehicle"]
    window.close()


def test_defaults_keep_todays_behaviour_and_lift_limit_is_4400(qtbot) -> None:
    """실제 리프트 한계 높이는 4400 mm(2026-12-21 — 그전 5000, 11-24 전 3500)."""
    window = _window(qtbot)
    vehicle = window.screens["vehicle"]
    vehicle.apply_values({vehicle.LIFT_MAX_FIELD: vehicle.DEFAULTS[vehicle.LIFT_MAX_FIELD]})
    assert vehicle.lift_max_mm() == 4400
    assert vehicle.reach_mm() == 840                  # 로봇 상승 한계 — 베이스 위로
    assert vehicle.field(vehicle.OLD_CONTACT_FIELD) is None   # 로봇팔 하강 한계 칸은 뺐다(2026-12-09)
    assert vehicle.arm_reach_mm() == 840 and vehicle.top_limit_mm() == 5240
    assert vehicle.speed_mm_s() == 100                 # 차량 주행 속도 기본 0.1 m/s
    # 모재 목표 거리는 다시 입력칸(2026-12-11, 처음 850) · 가이드 센서 거리 처음 600(SetParms).
    assert (vehicle.standoff_mm(), vehicle.body_offset_mm()) == (850, 600)
    assert vehicle.field(vehicle.STANDOFF_FIELD) is not None and vehicle.field(vehicle.BODY_OFFSET_FIELD) is not None
    # 차량 폭 칸은 뺐다 — 주행 환산의 센서 면 ↔ 차량 중심은 가이드 센서 거리다(2026-12-11).
    assert vehicle.field(vehicle.OLD_WIDTH_FIELD) is None
    vehicle.apply_values({vehicle.OLD_WIDTH_FIELD: 1330})
    assert vehicle.OLD_WIDTH_FIELD not in vehicle.values()
    assert vehicle.sensor_gap_mm() == 806              # 모재 거리 센서 간격(도면 806.16, 2026-12-09)
    assert vehicle.travel_scale(1300) == pytest.approx((math.sqrt(650 ** 2 - 403 ** 2) + 850 + 600) / 650)
    window.close()


def test_surface_move_becomes_a_longer_vehicle_move(qtbot) -> None:
    """지름 1300, 모재 목표 거리 850, 가이드 센서 거리 500, 센서 간격 0 → 차량 중심 1350 mm, 배율 (650 + 1350) ÷ 650.
    센서 간격 0 은 예전 식(센서가 모재 맨 앞을 잰다고 본다)과 같다."""
    window = _window(qtbot)
    window.main_screen.orbit_view.set_target_dimensions(1.3, 6.0)
    vehicle = _set(window, body=500, gap=0)
    vehicle.set_target_diameter(1300)

    assert vehicle.center_distance_mm() == 1350
    assert "850" in vehicle.center_label.text()
    scale = (650 + 1350) / 650
    assert vehicle.travel_scale() == pytest.approx(scale)
    assert window._vehicle_x(200) == pytest.approx(200 * scale)        # 표면 200 → 차량 508
    assert f"× {scale:.3f}" in vehicle.scale_label.text()
    window.close()


def test_saving_applies_speed_and_the_manual_lift_limit(qtbot) -> None:
    window = _window(qtbot)
    vehicle = _set(window, speed=450, lift_max=3200)
    vehicle.save_requested.emit("vehicle", vehicle.values())

    assert window._vehicle_amr.speed_mps == pytest.approx(0.45)
    assert window.screens["manual"].lift_target.maximum() == 3200
    window.close()


# ---- 리프트 대신 팔 올리기 --------------------------------------------------------
@pytest.mark.parametrize("lift_now, bottom, height, expected", (
    (0, 800, 200, (0, 800)),          # 1.6 m 안 — 리프트 그대로, 팔 800
    (0, 0, 800, (0, 0)),
    (0, 1000, 600, (0, 1000)),        # 위 끝 1600 — 딱 닿는다
    (0, 1500, 500, (1500, 0)),        # 위 끝 2000 > 1600 — 리프트를 구역 아래 끝으로
    (1500, 1600, 800, (1500, 100)),   # 지금 리프트에서 닿는다 — 그대로, 팔 100
    (1500, 0, 800, (0, 0)),           # 리프트가 구역보다 높다 — 내린다
    (0, 3600, 600, (3500, 100)),      # 리프트 한계 3500 까지, 나머지는 팔
))
def test_lift_stays_when_the_arm_reaches(qtbot, lift_now, bottom, height, expected) -> None:
    window = _window(qtbot)
    _set(window, lift_max=3500, reach=1600)
    window.lift.reset(float(lift_now))
    lift, offset, reason = window._plan_lift(bottom, height)
    assert reason == ""
    assert (lift, offset) == pytest.approx(expected)
    window.close()


def test_zone_beyond_the_lift_limit_and_the_arm_is_not_reachable(qtbot) -> None:
    window = _window(qtbot)
    _set(window, lift_max=3500, reach=1600)
    _lift, _offset, reason = window._plan_lift(4600, 600)           # 위 끝 5200 > 3500 + 1600
    assert "5,200" in reason and "3,500" in reason
    assert "리프트 한계" in window._zone_reach_blocker(4600, 600)
    assert window._zone_reach_blocker(3600, 600) == ""
    window.close()


def test_older_tasks_always_use_the_lift(qtbot) -> None:
    """팔을 못 드는 태스크(v5)면 예전처럼 리프트를 구역 아래 끝으로 — 리프트 한계까지만."""
    window = _window(qtbot)
    _set(window, lift_max=3500)
    window._task_version = "dusan_v5"
    window.lift.reset(0.0)
    assert window._plan_lift(800, 200) == (800, 0.0, "")
    assert window._plan_lift(3600, 200)[2]
    assert "리프트 한계" in window._zone_reach_blocker(3600, 200)
    window.close()


def test_erut_zone_out_of_reach_is_refused_with_the_reason(qtbot) -> None:
    window = _window(qtbot)
    _set(window, lift_max=3500, reach=1600)             # 위 끝 5200 > 3500 + 1600
    _events, responses = _tap(window)
    window.erut_session._calibrated = True
    window.main_screen.orbit_view.set_target_dimensions(1.69, 6.0)

    window.erut_session.handle_request("start", {
        "req_id": "s-high", "job_id": "jb-high", "surface": "outer",
        "area": {"start": {"x": 0, "y": 4600}, "end": {"x": 600, "y": 5200}},
        "scan": {"pitch_left": 200, "pitch_right": 200, "speed": 100, "overlap": 20}})

    refused = responses[-1]
    assert refused["status_code"] == 400 and refused["error"]["code"] == "E6003"
    assert "리프트 한계" in refused["error"]["detail"]
    window.close()


def test_marking_clears_the_arm_raise(qtbot) -> None:
    window = _window(qtbot)
    sent: list[int] = []
    window._send_scan_z_offset = lambda mm: sent.append(int(mm))
    window.ros_status.call_command = lambda name: True
    window._schedule_play = lambda command=None: None
    window.mark_runner._points, window.mark_runner._index = [{"id": "1", "x": 0, "y": 0}], 0      # 마킹 중
    window._start_mark_task()
    assert sent == [0]
    window.close()


def test_calibration_does_not_drive_a_lap_and_reports_the_surface(qtbot) -> None:
    """한 바퀴는 작업자가 돈다(2026-11-24) — 차량은 달리지 않고, ERUT 에는 표면 둘레(π × 지름)로 낸다."""
    window = _window(qtbot)
    events, _responses = _tap(window)
    window._start_robot_scan = lambda: None
    window.outrigger.reset(0)
    _set(window, body=500)
    targets: list[float] = []
    original = window.amr.move_to

    def record(target, unit="", label=None, timeout_ms=None):
        targets.append(float(target))
        return original(target, unit, label=label) if label is not None else original(target, unit)
    window.amr.move_to = record

    window.erut_session.handle_request("calibrate", {"req_id": "cal-v", "geometry": {"shape": "cylinder", "diameter": 1300,
                                                     "height": 6000}})
    qtbot.waitUntil(lambda: bool(events), timeout=10000)

    assert targets == []
    name, action, payload = events[-1]
    assert (name, action) == ("complete", "calibrate")
    assert "total_length_mm" not in payload, "잰 둘레가 없으면 싣지 않는다(if-0.14 Q-57)"
    window.close()


def test_arm_reach_is_the_raise_limit_without_a_lower_limit(qtbot) -> None:
    """로봇팔 하강 한계(예전 그리퍼 접촉 높이) 칸을 뺐다(2026-12-09) — 팔로 닿는 높이 = 상승 한계.

    상승 한계 1260 · 리프트 한계 3500 이면 최대 작업 가능 높이 4760. 저장된 옛 하강 한계 값은 읽지 않는다.
    """
    window = _window(qtbot)
    vehicle = _set(window, reach=1260, lift_max=3500)
    vehicle.apply_values({vehicle.OLD_CONTACT_FIELD: -300, vehicle.REACH_FIELD: 1260})
    assert vehicle.field(vehicle.OLD_CONTACT_FIELD) is None
    assert vehicle.OLD_CONTACT_FIELD not in vehicle.values()
    assert vehicle.arm_reach_mm() == 1260
    assert vehicle.top_limit_mm() == 4760
    assert "4,760" in vehicle.reach_label.text() and "하강" not in vehicle.reach_label.text()

    window.lift.reset(0.0)
    assert window._plan_lift(1100, 150) == (0.0, 1100.0, "")          # 위 끝 1250 — 리프트 그대로, 팔 1100
    assert window._plan_lift(1100, 200)[:2] == (1100.0, 0.0)          # 위 끝 1300 — 리프트로
    assert window._zone_reach_blocker(4100, 600) == ""                 # 4700 ≤ 4760
    reason = window._zone_reach_blocker(4300, 600)                     # 4900 > 4760
    assert "4,900" in reason and "4,760" in reason and "접촉" not in reason
    window.close()


def test_each_zone_tells_the_robot_its_bottom_height(qtbot) -> None:
    """구역마다 아래 끝의 모재 높이를 로봇에 쓴다(359) — 바닥 근처 줄 바꿈에서 물러섰다 오르는 기준."""
    window = _window(qtbot)
    _set(window, reach=1300)
    sent: list[tuple] = []
    window.ros_status.writable = lambda name: True
    window.ros_status.send_value = lambda name, value: sent.append((name, value)) or True
    window.lift.reset(0.0)
    window._move_lift_for_cell(1100.0)
    assert ("scan_z_offset", 1100) in sent and ("scan_y_base", 1100) in sent
    sent.clear()
    window._move_lift_for_cell(0.0)
    assert ("scan_y_base", 0) in sent
    window.close()


# ---- 캘리브레이션 최대 시간 (2026-11-12) ------------------------------------------------
def test_align_time_limits_the_calibration_and_is_announced_to_erut(qtbot) -> None:
    """「정렬 최대 시간」(QR 정렬 + 아웃트리거 고정) 하나가 캘리브레이션 한도이자 ERUT 에 알리는 calibrate 시간이다
    (2026-11-24 — 「캘리브레이션 최대 시간」 · 「곡판 QR 정렬 최대 시간」을 합쳤다)."""
    window = _window(qtbot)
    events, _responses = _tap(window)
    window._start_robot_scan = lambda: None
    window.outrigger.reset(0)
    infos: list[dict] = []
    window.erut_session.client.publish_info = lambda content: infos.append(content) or True
    vehicle = window.screens["vehicle"]
    assert not hasattr(vehicle, "CALIB_FIELD")
    vehicle.field(vehicle.ALIGN_FIELD).setValue(90)
    assert vehicle.calibration_time_s() == vehicle.align_time_s() == 90

    window.erut_session.handle_request("calibrate", {"req_id": "cal-t", "geometry": {"shape": "cylinder", "diameter": 1690,
                                                     "height": 2000}})
    # 계산값으로 바꾸지 않는다 — 넣은 값 그대로.
    assert vehicle.field(vehicle.ALIGN_FIELD).value() == 90
    assert window._calibration_lap is None or window._calibration_lap["limit_s"] == 90
    # ERUT 에 알린다 — evt/info timings.complete_within_ms.calibrate
    assert infos and infos[-1]["timings"]["complete_within_ms"] == {"calibrate": 90_000}
    window.close()


def test_default_align_time_is_announced_and_old_plate_value_carries_over(qtbot) -> None:
    window = _window(qtbot)
    vehicle = window.screens["vehicle"]
    assert vehicle.calibration_time_s() == 120
    assert window.erut_session._info_content()["timings"]["complete_within_ms"] == {"calibrate": 120_000}
    # 예전 저장값(「곡판 QR 정렬 최대 시간」)은 새 칸으로 옮긴다.
    vehicle.apply_values({vehicle.OLD_ALIGN_FIELD: 75})
    assert vehicle.align_time_s() == 75
    window.close()


def test_vehicle_keeps_the_standoff_the_rcs_sends(qtbot) -> None:
    """거리 유지는 RCS 가 SetJob.standoff 로 보낸다(2026-11-12). 2026-12-11 「모재 목표 거리」 입력칸으로 다시 열었다 —
    예전 「모재 거리 유지」 저장값(이 PC 에는 1000 이 남아 있다)은 읽지 않고 850 에서 시작한다."""
    window = _window(qtbot)
    vehicle = window.screens["vehicle"]
    vehicle.apply_values({vehicle.OLD_STANDOFF_FIELD: 1000})      # 예전 설정 파일에 남은 값
    vehicle.save_requested.emit("vehicle", vehicle.values())
    assert vehicle.OLD_STANDOFF_FIELD not in vehicle.values()
    assert window._vehicle_amr.standoff_m == pytest.approx(0.85)
    vehicle.field(vehicle.STANDOFF_FIELD).setValue(900)
    vehicle.save_requested.emit("vehicle", vehicle.values())
    assert window._vehicle_amr.standoff_m == pytest.approx(0.90)
    assert vehicle.values()[vehicle.STANDOFF_FIELD] == 900
    window.close()


def test_align_result_shows_the_guide_sensors_against_850(qtbot, monkeypatch) -> None:
    """정렬 뒤 가이드 센서(sen1 · sen2)를 기준 850 mm 와 함께 보이기만 한다(2026-12-08) — 값으로 막지 않는다."""
    window = _window(qtbot)
    monkeypatch.setattr(type(window.vehicle), "last_status",
                        property(lambda _self: {"sen1_dist": 0.852, "sen2_dist": 0.847}))
    assert window._guide_distance_text() == " · 가이드 센서 852 / 847 mm, 기준 850 mm"
    monkeypatch.setattr(type(window.vehicle), "last_status", property(lambda _self: {}))
    assert window._guide_distance_text() == ""
    window.close()


def test_sensor_gap_brings_the_vehicle_closer_on_a_round_plate(qtbot) -> None:
    """거리 센서 두 개(간격 806)가 둘 다 850 을 재면 센서 면은 모재 맨 앞에서 h = R − √(R² − 403²) 만큼 더
    붙는다(차량 가운데 쪽은 모재가 볼록하다) — 지름 1600 · 가이드 센서 거리 665: h 108.9, 차량 중심 반지름 2206.1,
    배율 2.758(예전 식 2.894). 표면 200 mm 에 차량이 551.5 mm 를 달린다(예전 식으로는 578.8 — 27 mm 더 갔다)."""
    window = _window(qtbot)
    window.main_screen.orbit_view.set_target_dimensions(1.6, 6.0)
    vehicle = _set(window, body=665, gap=806)
    vehicle.set_target_diameter(1600)

    root = math.sqrt(800 ** 2 - 403 ** 2)
    assert vehicle.sensor_sag_mm() == pytest.approx(800 - root)
    assert vehicle.sensor_sag_mm() == pytest.approx(108.9, abs=0.05)
    assert vehicle.center_distance_mm() == pytest.approx(850 + 665 - (800 - root))
    scale = (root + 850 + 665) / 800
    assert scale == pytest.approx(2.7576, abs=1e-4)
    assert vehicle.travel_scale() == pytest.approx(scale)
    assert window._travel_scale() == pytest.approx(scale)
    assert window._vehicle_x(200) == pytest.approx(200 * scale)
    assert 200 * (2315 / 800) - window._vehicle_x(200) == pytest.approx(27.2, abs=0.1)
    assert f"× {scale:.3f}" in vehicle.scale_label.text() and "센서 간격" in vehicle.scale_label.text()
    assert "센서 처짐 108.9" in vehicle.center_label.text()

    # 저장하면 다시 띄워도 남는다.
    assert vehicle.values()[vehicle.SENSOR_GAP_FIELD] == 806
    window.close()


def test_sensor_gap_wider_than_the_plate_is_refused(qtbot, monkeypatch) -> None:
    """지름 ≤ 센서 간격이면 두 센서가 모재를 함께 못 본다 — 화면에 알리고 「검사 시작」 · 「정렬 시작」을 거절한다."""
    window = _window(qtbot)
    vehicle = _set(window, gap=806)
    assert vehicle.sensors_miss(1600) == ""
    assert "806" in vehicle.sensors_miss(800)
    vehicle.set_target_diameter(800)
    assert vehicle.scale_label.text().startswith("⚠")

    window.main_screen.orbit_view.set_target_dimensions(0.8, 6.0)
    window._vehicle_mode = lambda: "vehicle"
    window._system_mode_blocker = lambda: ""
    monkeypatch.setattr(type(window.vehicle), "available", property(lambda self: True))
    monkeypatch.setattr(type(window.vehicle), "online", property(lambda self: True))
    window.erut_session.low_battery = lambda: None
    assert "센서 간격" in window._vehicle_start_blocker()
    window.main_screen.orbit_view.set_target_dimensions(1.6, 6.0)
    assert window._vehicle_start_blocker() == ""
    window.close()


def test_travel_distance_follows_the_plate_size_from_the_main_screen_and_erut(qtbot) -> None:
    """주행 거리는 메인 화면에 넣은 모재 지름 · ERUT 로 받은 지름(geometry.diameter)으로 계산한다 — 모재 거리
    목표 거리 850 · 센서 간격 806 · 가이드 센서 거리(2026-12-09 · 12-11)."""
    window = _window(qtbot)
    vehicle = _set(window, body=665, gap=806)

    def expected(diameter_mm: float) -> float:
        r = diameter_mm / 2.0
        return (math.sqrt(r * r - 403 ** 2) + 850 + 665) / r

    window.main_screen.target_dimensions_changed.emit(2.0, 6.0)      # 메인 화면 입력
    window.main_screen.orbit_view.set_target_dimensions(2.0, 6.0)
    assert window._travel_scale() == pytest.approx(expected(2000))
    assert "2,000" in vehicle.scale_label.text()

    window._set_target_geometry({"shape": "cylinder", "diameter": 1600, "height": 6000})   # ERUT calibrate
    assert window._travel_scale() == pytest.approx(expected(1600))
    assert window._vehicle_x(200) == pytest.approx(200 * expected(1600))
    assert "1,600" in vehicle.scale_label.text()
    assert vehicle.standoff_mm() == 850
    window.close()


def test_travel_center_is_the_guide_sensor_distance(qtbot) -> None:
    """주행 환산의 차량 중심은 센서 면에서 가이드 센서 거리(AGV 중심 → 가이드 센서)만큼 바깥이다(2026-12-11) —
    센서가 모재까지 850 을 재고, 두 센서 간격과 모재 둘레로 가운데 쪽은 볼록해 h 만큼 더 붙는다.
    지름 2500 · 기본값(850 · 600 · 806): R_v = √(1250² − 403²) + 850 + 600."""
    window = _window(qtbot)
    window.main_screen.orbit_view.set_target_dimensions(2.5, 6.0)
    vehicle = window.screens["vehicle"]
    vehicle.set_target_diameter(2500)
    root = math.sqrt(1250 ** 2 - 403 ** 2)
    assert vehicle.center_distance_mm() == pytest.approx(850 + 600 - (1250 - root))
    assert window._travel_scale() == pytest.approx((root + 850 + 600) / 1250)
    assert "가이드 센서 거리 600" in vehicle.center_label.text()
    _set(window, body=650, standoff=900)
    assert window._travel_scale() == pytest.approx((root + 900 + 650) / 1250), "입력하면 바로 바뀐다"
    window.close()
