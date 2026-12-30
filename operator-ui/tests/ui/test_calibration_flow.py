"""ERUT req/calibrate = 차량(AGV) 캘리브레이션 — QR 정렬 + 아웃트리거 고정 (2026-11-24).

한 바퀴는 작업자가 수동으로 돈다. calibrate 가 오면 차량은 QR 마커에 맞춰 정렬만 하고(measure_lap ALIGN),
RCS 가 HOLD(아웃트리거 고정)한 뒤 완료를 낸다 — 그다음 prepare 를 받는다. 로봇의 3점 측정은 구간 검사(start)
안에서 한다. 여기서는 더미 차량(놓인 자리를 원점으로)으로 순서를 본다.
"""

import math

import pytest

from smr_operator_ui.app import OperatorWindow
from smr_operator_ui.services import calibration


def _window(qtbot):
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window._work_area_extra = {"eoat_w_mm": 0.0, "eoat_h_mm": 0.0, "eoat_type": 0.0}
    # 모재 목표 거리 850 · 가이드 센서 거리 600 이 처음 값이다. 이 파일은 구역 배치만 보므로 셋 다 0(배율 1)
    # 으로 둔다 — 실제 환산은 test_vehicle_settings 가 본다.
    vehicle = window.screens["vehicle"]
    vehicle.field(vehicle.STANDOFF_FIELD).setValue(0)
    vehicle.field(vehicle.BODY_OFFSET_FIELD).setValue(0)
    vehicle.field(vehicle.SENSOR_GAP_FIELD).setValue(0)
    return window


def _arc_poses(radius_mm):
    """반지름 위의 세 접촉점을 레지스터 한 벌로."""
    values = [0] * calibration.POSE_LENGTH
    for base, angle in zip((calibration.CENTER, calibration.RIGHT, calibration.ORIGIN),
                           (90, 66, 114)):
        rad = math.radians(angle)
        values[base:base + 6] = [round(radius_mm * math.cos(rad) * 10),
                                 round(radius_mm * math.sin(rad) * 10), 0, 0, 0, 0]
    return values


def _scan_state(state, zero_ok=1, probe_error=0):
    values = [0] * 10
    values[0] = state
    values[4] = zero_ok
    values[9] = probe_error
    return values


def _tap(window):
    events: list[tuple] = []
    window.erut.publish_event = lambda name, req, action, status_code=200, error=None, **kw: (
        events.append((name, action, {"status_code": status_code,
                                      **({"error": error} if error else {}), **kw})) or True)
    window.erut.publish_res = lambda *a, **kw: True
    window._push_work_area_to_robot = lambda *values: None
    return events


def test_calibration_aligns_at_the_qr_without_fixing_the_outriggers(qtbot):
    window = _window(qtbot)
    events = _tap(window)
    robot: list[str] = []
    window._start_robot_scan = lambda: robot.append("play")
    sent: list[list] = []
    window._push_work_area_to_robot = lambda *values: sent.append(list(values))
    moves: list[float] = []
    window.amr.arrived.connect(lambda: moves.append(window.amr.position))
    window.outrigger.reset(1)                  # 고정돼 있던 차량

    window.erut_session.handle_request(
        "calibrate", {"req_id": "cal-1", "geometry": {"shape": "cylinder", "diameter": 1690, "height": 6000}})
    assert events == [], "정렬이 끝나기 전에는 완료를 내지 않는다"

    qtbot.waitUntil(lambda: bool(events), timeout=10000)
    name, action, payload = events[-1]
    assert (name, action) == ("complete", "calibrate")
    assert payload["origin"] == {"x": 0, "y": 0}
    # 잰 둘레가 없다(한 바퀴는 작업자가 돈다) — 싣지 않는다(if-0.14 Q-57).
    assert "total_length_mm" not in payload
    assert payload["calibration_error_mm"] == 0
    # 모재 지름의 절반이 벽 반지름으로 내려간다(로봇이 start 에서 쓴다).
    assert sent and sent[0][4] == 845.0
    # 차량은 한 바퀴 돌지 않는다. 정렬 뒤 아웃트리거는 고정하지 않는다(2026-12-01) — 다음 start 에서
    # 차량이 구역 가운데로 옮겨 가 그 자리에서 고정한다.
    assert moves == [] and window.outrigger.position == 0
    assert robot == []
    assert window.amr.position == 0.0, "QR 자리가 원점"
    window.close()


def _park_on_rest(window) -> None:
    """주행 전 거치(2026-11-26 — 로봇이 있으면 언제나) — 노드가 받침대 태스크를 돌린 것처럼 360 = 2 로 만든다."""
    from PyQt6.QtCore import QTimer

    def done() -> None:
        window._on_robot_task_state(1)
        window._on_robot_at_home(False)
        window._on_arm_park(1)
        window._on_arm_park(2)
        window._on_robot_task_state(3)

    def call(name: str) -> bool:
        if name == "rest":
            QTimer.singleShot(0, done)
        return True

    window.ros_status.call_command = call


def test_calibration_waits_for_the_robot_to_be_home(qtbot):
    """차량이 움직이므로 로봇이 홈이 아니면 먼저 홈으로 보낸다(if-0.5)."""
    window = _window(qtbot)
    _tap(window)
    homes: list[int] = []
    window._send_home = lambda: homes.append(1)
    _park_on_rest(window)
    window.outrigger.reset(0)
    window._on_robot_task_state(3)
    window._on_robot_at_home(True)
    window._on_robot_at_home(False)            # 팔이 나와 있다

    window.erut_session.handle_request(
        "calibrate", {"req_id": "cal-2", "geometry": {"shape": "cylinder", "diameter": 1690, "height": 6000}})

    assert homes == [1]
    events = _tap(window)
    qtbot.wait(1300)
    assert events == [], "홈에 닿기 전엔 정렬하지 않는다"
    window._on_robot_at_home(True)
    # 홈에 닿으면 받침대에 올린 뒤(주행 전 거치) 정렬한다.
    qtbot.waitUntil(lambda: any(e[1] == "calibrate" for e in events), timeout=5000)
    assert window._arm_park == 2, "정렬(차량 주행) 전에 팔을 받침대에 올렸다"
    window.close()


def test_pause_during_the_alignment_redoes_it_on_resume(qtbot):
    """정렬 중 일시정지 — 결과를 내지 않고, 재개하면 정렬부터 다시 해 결과를 한 번만 낸다(고정은 없다)."""
    window = _window(qtbot)
    events = _tap(window)
    window.outrigger.reset(0)
    window.erut_session.handle_request(
        "calibrate", {"req_id": "cal-3", "geometry": {"shape": "cylinder", "diameter": 1000, "height": 6000}})
    window.erut_session.handle_request("pause", {"req_id": "pz"})
    qtbot.waitUntil(lambda: window.erut_session.activity_state() == "paused", timeout=10000)
    qtbot.wait(1300)
    assert [e for e in events if e[1] == "calibrate"] == [], "일시정지 중에는 결과를 내지 않는다"

    window.erut_session.handle_request("resume", {"req_id": "rz"})
    qtbot.waitUntil(lambda: any(e[1] == "calibrate" for e in events), timeout=5000)
    qtbot.wait(300)
    completes = [e for e in events if e[1] == "calibrate"]
    assert len(completes) == 1 and completes[0][0] == "complete"
    assert "total_length_mm" not in completes[0][2], "잰 둘레가 없으면 싣지 않는다(if-0.14 Q-57)"
    assert window.outrigger.position == 0, "정렬 뒤 아웃트리거를 고정하지 않는다"
    window.close()


def test_pause_before_the_hold_redoes_the_alignment_on_resume(qtbot):
    """정렬 전(로봇이 홈으로 가는 중)에 멈추면 재개 때 정렬부터 다시 한다."""
    window = _window(qtbot)
    events = _tap(window)
    window._send_home = lambda: None
    _park_on_rest(window)
    window.outrigger.reset(0)
    window._on_robot_task_state(3)
    window._on_robot_at_home(True)
    window._on_robot_at_home(False)
    window.erut_session.handle_request(
        "calibrate", {"req_id": "cal-4", "geometry": {"shape": "cylinder", "diameter": 1000, "height": 6000}})
    window.erut_session.handle_request("pause", {"req_id": "pz"})
    qtbot.waitUntil(lambda: window.erut_session.activity_state() == "paused", timeout=5000)
    window._on_robot_at_home(True)
    qtbot.wait(1300)
    assert [e for e in events if e[1] == "calibrate"] == [], "멈춘 동안에는 정렬하지 않는다"
    window.erut_session.handle_request("resume", {"req_id": "rz"})
    qtbot.waitUntil(lambda: any(e[1] == "calibrate" for e in events), timeout=10000)
    assert [e[0] for e in events if e[1] == "calibrate"] == ["complete"]
    assert window.outrigger.position == 0
    window.close()


def test_abort_during_the_lap_sends_no_complete(qtbot):
    window = _window(qtbot)
    events = _tap(window)
    window.outrigger.reset(0)
    window.erut_session.handle_request(
        "calibrate", {"req_id": "cal-4", "geometry": {"shape": "cylinder", "diameter": 1000, "height": 6000}})
    window.erut_session.handle_request("abort", {"req_id": "ab"})

    qtbot.wait(1500)
    assert [e for e in events if e[1] == "calibrate"] == []
    window.close()


def test_three_point_fit_is_logged_when_the_robot_reaches_the_start(qtbot):
    """로봇 3점 측정은 start 안에서 한다 — 시작점에 서면 잰 벽을 알림에 남긴다."""
    window = _window(qtbot)
    _tap(window)
    # 벽 바깥 반지름 855 = 바깥 지름 1.71 m 의 절반(두께는 쓰지 않는다).
    window.main_screen.orbit_view.set_target_dimensions(1.71, 6.0)
    window._work_area_extra = {"eoat_w_mm": 0.0, "eoat_h_mm": 0.0, "eoat_type": 0.0}
    said: list[str] = []
    window.main_screen.activity_shown.connect(said.append)
    window.erut_session._start_req_id = "s1"
    window._nosensor = True

    window.ros_status.probe_poses_changed.emit(_arc_poses(855.0))
    window.ros_status.probe_result_changed.emit([0, 0, 0, 0, 3, 0])
    window.ros_status.scan_state_changed.emit(_scan_state(7))

    assert any(text.startswith("3점 측정 — 잰 벽 반지름") for text in said), said
    window.close()


def test_prepared_area_is_placed_on_the_whole_circumference(qtbot):
    """ERUT area 는 좌표 그대로 — 차량은 구역 가운데로 간다(2026-10-13).

    차량 위치는 로봇 중심의 x 라, 1160~1760 구역이면 1460 에 서야 로봇이 좌우로
    300 씩 훑어 구역을 덮는다. 겹침은 ERUT 가 좌표에 넣어 보낸다(구역 시작
    0 · 580 · 1160 …). 원주 표시는 (가로 - 겹침) 간격으로 센 구간 번호로 그린다.
    """
    window = _window(qtbot)
    _tap(window)
    window.erut_session._calibrated = True
    window.main_screen.orbit_view.set_target_dimensions(1.69, 6.0)
    targets: list[float] = []
    window.amr.move_to = lambda distance, unit="", label=None: targets.append(distance)

    window.erut_session.handle_request("start", {
        "req_id": "prep-3", "job_id": "jb-3", "surface": "outer",
        "area": {"start": {"x": 1160, "y": 0}, "end": {"x": 1760, "y": 800}},
        "scan": {"pitch_left": 200, "pitch_right": 200, "speed": 100, "overlap": 20}})

    assert targets == [1460.0], "구역 가운데(start.x + 가로/2)"
    view = window.main_screen.orbit_view
    # π × 1690 = 5309 mm 를 580 mm 간격으로 덮으려면 10 구간.
    assert view.section_count() == 10
    assert view._sections[3] == 2              # 지금 3번 구간(0 부터 2)
    assert window.main_screen.segment_label.text() == "03"
    window.close()


def test_vehicle_goes_to_the_same_angle_on_its_own_track(qtbot):
    """차량은 모재에서 떨어진 바깥 궤적을 돈다 — x 에 주행 배율을 곱한다(2026-11-09).

    ERUT 의 x 는 검사면 둘레(π × 지름) 위 거리다. 배율 = (R + 모재 목표 거리 + 가이드 센서 거리) ÷ R
    — 지름 1680(R 840)에 가이드 센서 거리 84 · 목표 거리 0 이면 1.1 배라, 구역 1000~1600 의 가운데 1300 은
    차량 1430 mm 다.
    """
    window = _window(qtbot)
    _tap(window)
    window.erut_session._calibrated = True
    window.main_screen.orbit_view.set_target_dimensions(1.68, 6.0)
    vehicle = window.screens["vehicle"]
    vehicle.field(vehicle.BODY_OFFSET_FIELD).setValue(84)
    targets: list[float] = []
    window.amr.move_to = lambda distance, unit="", label=None: targets.append(distance)

    window.erut_session.handle_request("start", {
        "req_id": "prep-scale", "job_id": "jb-s", "surface": "outer",
        "area": {"start": {"x": 1000, "y": 0}, "end": {"x": 1600, "y": 800}},
        "scan": {"pitch_left": 200, "pitch_right": 200, "speed": 100, "overlap": 20}})

    assert targets == [pytest.approx(1430.0)]
    window.close()


def test_vehicle_puts_the_robot_centre_on_the_section_centre(qtbot):
    """QR 영점에서 0~150 구역이면 차량은 75 — 로봇이 중심에서 좌우로 75 씩 훑는다.

    이음매를 넘어 가운데가 둘레 밖이면(5250~5450, 둘레 약 5309) 감긴 자리로 간다 —
    한 바퀴를 더 돌지 않는다.
    """
    window = _window(qtbot)
    _tap(window)
    window.erut_session._calibrated = True
    window.main_screen.orbit_view.set_target_dimensions(1.69, 6.0)
    targets: list[float] = []
    window.amr.move_to = lambda distance, unit="", label=None: targets.append(distance)

    window.erut_session.handle_request("start", {
        "req_id": "p-150", "job_id": "jb-150", "surface": "outer",
        "area": {"start": {"x": 0, "y": 0}, "end": {"x": 150, "y": 140}},
        "scan": {"pitch_left": 200, "pitch_right": 200, "speed": 100, "overlap": 20}})
    assert targets == [75.0]

    window.sequencer.stop()
    window.erut_session._forget_work()
    window.erut_session.handle_request("start", {
        "req_id": "p-seam", "job_id": "jb-seam", "surface": "outer",
        "area": {"start": {"x": 5250, "y": 0}, "end": {"x": 5450, "y": 140}},
        "scan": {"pitch_left": 200, "pitch_right": 200, "speed": 100, "overlap": 20}})
    assert targets[-1] == pytest.approx(5350.0 - 3.141592653589793 * 1690.0)
    window.close()


def test_max_area_width_follows_the_700mm_chord(qtbot):
    """지름 1690 (반지름 845) 이면 현 700 mm 가 되는 호는 약 721 mm."""
    window = _window(qtbot)
    window.main_screen.orbit_view.set_target_dimensions(1.69, 6.0)

    assert 715 <= window._max_area_width() <= 725
    # EOAT 를 안 골라도 자른다 — 한계는 팔이 갈 수 있는 거리다.
    assert window._clamp_work_width(1000.0, 845.0, 0.0) <= 725
    window.close()


def _record_moves(window) -> list[tuple]:
    """차량·리프트·아웃트리거에 내린 이동을 순서대로 적는다(더미는 그대로 움직인다)."""
    moves: list[tuple] = []
    for name in ("amr", "lift", "outrigger"):
        motion = getattr(window, name)
        original = motion.move_to

        def wrapped(target, unit="", label=None, _name=name, _orig=original):
            moves.append((_name, float(target)))
            return _orig(target, unit, label=label) if label is not None else _orig(target, unit)
        motion.move_to = wrapped
    return moves


def _start_area(window, req_id, x0, y0):
    """ERUT start — 차량 이동 → 아웃트리거 고정 → 리프트 → 로봇(prepare 는 값만 본다)."""
    window.erut_session.handle_request("start", {
        "req_id": req_id, "job_id": req_id, "surface": "outer",
        "area": {"start": {"x": x0, "y": y0}, "end": {"x": x0 + 600, "y": y0 + 800}},
        "scan": {"pitch_left": 200, "pitch_right": 200, "speed": 100, "overlap": 20}})


def test_next_column_lowers_the_lift_and_frees_the_outrigger_before_driving(qtbot):
    """옆 세로 줄로: 리프트 0 → 아웃트리거 해제 → 주행 → 고정 → 리프트 그 높이."""
    window = _window(qtbot)
    _tap(window)
    window.erut_session._calibrated = True
    window.main_screen.orbit_view.set_target_dimensions(1.69, 6.0)
    window.lift.reset(780.0)                  # 위 구간을 끝내고 리프트가 올라가 있다
    window.outrigger.reset(1)
    window.amr.reset(0.0)
    moves = _record_moves(window)

    _start_area(window, "s-next-col", 580, 0)
    qtbot.waitUntil(lambda: window.sequencer.state.name == "SCANNING", timeout=10000)

    assert moves == [("lift", 0.0), ("outrigger", 0.0), ("amr", 880.0),
                     ("outrigger", 1.0), ("lift", 0.0)]
    window.close()


def test_next_band_up_in_the_same_column_raises_the_arm_not_the_lift(qtbot):
    """같은 세로 줄의 위 구간(y 780~1580): 로봇 세로 작업 범위(1600) 안이라 리프트는 0 그대로,
    로봇이 팔을 780 mm 들어 스캔한다(2026-11-09 — 예전에는 리프트를 780 으로 올렸다). v6 태스크."""
    window = _window(qtbot)
    qtbot.waitUntil(lambda: not window._initial_scopes, timeout=5000)   # 켤 때 불러오기가 판을 덮지 않게
    window._task_version = "dusan_v6"
    vehicle = window.screens["vehicle"]
    vehicle.field(vehicle.REACH_FIELD).setValue(1600)
    _tap(window)
    window.erut_session._calibrated = True
    window.main_screen.orbit_view.set_target_dimensions(1.69, 6.0)
    window.lift.reset(0.0)
    window.outrigger.reset(1)
    window.amr.reset(300.0)                   # 아래 구간(0~600)을 끝내고 가운데에 서 있다
    moves = _record_moves(window)

    offsets: list[int] = []
    window._send_scan_z_offset = lambda mm: offsets.append(int(round(mm)))
    _start_area(window, "s-next-band", 0, 780)
    qtbot.waitUntil(lambda: window.sequencer.state.name == "SCANNING", timeout=10000)

    assert ("outrigger", 0.0) not in moves
    assert moves[-1] == ("lift", 0.0)
    assert offsets == [780]
    window.close()


def test_section_taller_than_1200mm_is_refused_and_area_limit_carries_it(qtbot):
    """한 구간 세로 최대 1200 mm — 400 + E6003 AREA_HEIGHT, 자기소개에도 싣는다."""
    window = _window(qtbot)
    events = _tap(window)
    responses: list[dict] = []
    window.erut_session.client.publish_res = lambda req, action, status, error=None, **kw: (
        responses.append({"status_code": status, "error": error, **kw}) or True)
    infos: list[dict] = []
    window.erut_session.client.publish_info = lambda content: infos.append(content) or True
    window.erut_session._calibrated = True
    window.main_screen.orbit_view.set_target_dimensions(1.69, 6.0)

    window.erut_session.handle_request("prepare", {
        "req_id": "p-tall", "job_id": "jb-tall", "surface": "outer",
        "area": {"start": {"x": 0, "y": 0}, "end": {"x": 600, "y": 1300}},
        "scan": {"pitch_left": 200, "pitch_right": 200, "speed": 100, "overlap": 20}})

    assert responses[-1]["status_code"] == 400
    assert (responses[-1]["error"]["code"], responses[-1]["error"]["max_height"]) == (
        "E6003", 1200)
    window.erut_session.publish_info()
    assert infos[-1]["area_limit"]["max_height"] == 1200
    assert infos[-1]["area_limit"]["diameter"] == 1690
    assert events == []
    window.close()


def test_vehicle_drives_at_0_1_m_per_s(qtbot):
    """차량 주행 속도 기본 0.1 m/s (2026-11-12)."""
    window = _window(qtbot)
    assert window.VEHICLE_SPEED_MPS == 0.1
    window.close()


def test_home_within_ms_follows_the_speed_ratio(qtbot):
    """접는 시간은 속도 비율을 따른다 — 100 % 20초, 40 % 50초. 바뀌면 evt/info 를 다시 낸다."""
    window = _window(qtbot)
    infos: list[dict] = []
    window.erut_session.client.publish_info = lambda content: infos.append(content) or True

    assert window._home_within_ms() == 20_000
    window._show_speed_scale(40)

    assert window._home_within_ms() == 50_000
    assert infos[-1]["timings"]["home_within_ms"] == 50_000
    window.close()


def test_scan_rise_limit_is_not_a_setting_any_more(qtbot):
    """스캔 상승 높이 제한은 설정에서 뺐다(2026-11-06) — ERUT 가 줄 간격을 보내 준다.

    RCS 단독 작업은 장착 홀더의 기본 유효 높이(5축 30 · 8축 167.5)로 나눈다.
    """
    from smr_operator_ui.services import GridPlan

    window = _window(qtbot)
    cobot = window.screens["cobot"]
    assert not any("스캔 상승" in key for key in cobot.values())
    window._work_area_extra = {"eoat_w_mm": 75.0, "eoat_h_mm": 120.0, "eoat_type": 8.0}

    plan = window._fill_from_local_setup(GridPlan(column_count=1, row_count=1,
                                                  cell_width=600.0, cell_height=800.0))

    assert plan.eoat_probes == 8 and plan.eoat_size[1] == 167.5
    assert window._scan_band_mm(plan) == 167.5             # 로봇 258 · 263 으로 가는 값
    window.close()


def test_old_saved_rise_limit_falls_back_to_the_holder_default(qtbot):
    """예전 설정으로 줄여 저장된 유효 높이(예: 5축 20)는 불러올 때 기본값(30)으로 되돌린다."""
    window = _window(qtbot)
    pushed: list[tuple] = []
    window._push_work_area_to_robot = lambda *values: pushed.append(values)

    window._apply_stored_settings("work_area", {
        "width_mm": 200.0, "height_mm": 100.0, "scan_h_mm": 20.0, "overlap_mm": 0.0,
        "eoat_w_mm": 30.0, "eoat_h_mm": 20.0, "eoat_type": 5.0})

    # (가로, 세로, 스캐너 밴드, 겹침, 바깥 반지름, eoat_w, eoat_h, eoat_type)
    assert pushed[-1][2] == 30.0 and pushed[-1][6] == 30.0 and pushed[-1][7] == 5.0
    assert window.main_screen.rect_view.work_area()[2] == 30.0
    window.close()


def test_eoat_choice_in_cobot_settings_reaches_the_robot(qtbot):
    """장착 EOAT(5축 · 8축)는 Cobot 설정에서 고른다 — ERUT 규격에는 칸이 없다.

    고르면 바로 로봇 264 와 유효 커버(262 · 263)·스캐너 밴드(258)로 가고, 다음 작업도
    그 값으로 채운다(_fill_from_local_setup).
    """
    from smr_operator_ui.services import GridPlan

    window = _window(qtbot)
    pushed: list[tuple] = []
    window._push_work_area_to_robot = lambda *values: pushed.append(values)
    cobot = window.screens["cobot"]
    assert cobot.eoat_type() == 0

    cobot.eoat_combo.setCurrentIndex(2)
    cobot.eoat_combo.activated.emit(2)                     # 8축 홀더

    assert window._work_area_extra["eoat_type"] == 8.0
    # (가로, 세로, 스캐너 밴드, 겹침, 바깥 반지름, eoat_w, eoat_h, eoat_type)
    assert pushed and pushed[-1][7] == 8.0
    assert pushed[-1][5] == 75.0 and pushed[-1][6] == 167.5 and pushed[-1][2] == 167.5
    plan = window._fill_from_local_setup(GridPlan(column_count=1, row_count=1,
                                                  cell_width=600.0, cell_height=800.0))
    assert plan.eoat_probes == 8

    cobot.eoat_combo.setCurrentIndex(1)
    cobot.eoat_combo.activated.emit(1)                     # 5축 홀더 — 유효 높이 30
    assert pushed[-1][7] == 5.0 and pushed[-1][6] == 30.0
    window.close()


def test_eoat_choice_is_refused_while_a_job_runs(qtbot):
    window = _window(qtbot)
    pushed: list[tuple] = []
    window._push_work_area_to_robot = lambda *values: pushed.append(values)
    window._job_running = lambda: True
    cobot = window.screens["cobot"]

    cobot.eoat_combo.setCurrentIndex(1)
    cobot.eoat_combo.activated.emit(1)

    assert not pushed and window._work_area_extra["eoat_type"] == 0.0
    assert cobot.eoat_type() == 0, "받지 않았으면 목록도 되돌린다"
    window.close()


def test_saved_eoat_type_shows_in_cobot_settings(qtbot):
    window = _window(qtbot)
    window._push_work_area_to_robot = lambda *values: None
    window._send_work_area(600.0, 800.0, 30.0, 20.0, radius_mm=845.0,
                           eoat_w_mm=30.0, eoat_h_mm=30.0, eoat_type=5.0)
    assert window.screens["cobot"].eoat_type() == 5
    window.close()


def test_prepare_moves_nothing_and_start_runs_vehicle_outrigger_lift_robot(qtbot):
    """2026-10-14: 캘리브레이션 뒤 prepare 는 값만 확인한다 — 차량 · 아웃트리거 ·
    리프트 · 로봇 모두 그대로다. start 를 받으면 그때 차량 이동 → 아웃트리거 고정
    → 리프트 → 로봇 순으로 간다.
    """
    window = _window(qtbot)
    events = _tap(window)
    window.erut_session._calibrated = True
    window.main_screen.orbit_view.set_target_dimensions(1.69, 6.0)
    window.lift.reset(0.0)
    window.outrigger.reset(0)                 # 캘리브레이션 뒤 영점 — 아웃트리거는 풀려 있다
    window.amr.reset(0.0)
    moves = _record_moves(window)

    window.erut_session.handle_request("prepare", {
        "req_id": "p-150", "job_id": "jb-150", "surface": "outer",
        "area": {"start": {"x": 0, "y": 0}, "end": {"x": 150, "y": 140}},
        "scan": {"pitch_left": 200, "pitch_right": 200, "speed": 100, "overlap": 20}})
    qtbot.wait(300)

    assert moves == [], "prepare 에서 장비가 움직였다"
    assert window.sequencer.state.name == "IDLE", "prepare 에서 순회를 시작했다"
    assert [e[0] for e in events] == ["ready"]
    assert window.erut_session.activity_state() == "ready"

    window.erut_session.handle_request("start", {
        "req_id": "s-150", "job_id": "jb-150", "surface": "outer",
        "area": {"start": {"x": 0, "y": 0}, "end": {"x": 150, "y": 140}},
        "scan": {"pitch_left": 200, "pitch_right": 200, "speed": 100, "overlap": 20}})
    # 로봇 단계(스캔)까지 간다.
    qtbot.waitUntil(lambda: window.sequencer.state.name == "SCANNING", timeout=10000)

    assert moves == [("amr", 75.0), ("outrigger", 1.0), ("lift", 0.0)]
    window.close()


def test_side_pitch_reaches_the_robot_and_does_not_cap_the_rise(qtbot):
    """ERUT 좌·우 끝 이동높이(if-0.12)는 356 · 357 로 그대로 간다 — 상승 제한(263)으로 줄이지 않는다.

    예전 scan.pitch 는 줄 간격의 최대값이라 탐촉자 유효 높이와 견줘 작은 쪽을 263 에
    실었다. 이제 줄 높이는 두 값이 정하므로 263 은 장착 EOAT 의 상승 제한 그대로다.
    """
    from smr_operator_ui.services import GridPlan

    window = _window(qtbot)
    sent: list[tuple[str, list]] = []
    window.ros_status.send_pose = lambda name, values: sent.append((name, list(values))) or True
    window.ros_status.writable = lambda name: True
    window._work_area_extra = {"eoat_w_mm": 30.0, "eoat_h_mm": 30.0, "eoat_type": 5.0}
    plan = window._fill_from_local_setup(GridPlan(
        column_count=1, row_count=1, cell_width=140.0, cell_height=200.0,
        pitch_left=0.0, pitch_right=40.0))
    assert plan.eoat_size[1] == 30.0 and window._scan_band_mm(plan) == 30.0

    window._robot_task_state = 3
    window._robot_link_up = True
    window._send_work_area(140.0, 200.0, 30.0, 0.0, 845.0, 30.0, 30.0, 5.0, 0.0, 40.0)
    names = [name for name, _values in sent]
    assert names.index("scan_pitch") < names.index("work_area"), "같이 읽히게 먼저 보낸다"
    assert sent[names.index("scan_pitch")][1] == [0, 400]          # 0.1 mm
    assert window._robot_row_heights == [0.0, 40.0, 40.0, 80.0, 80.0, 120.0, 120.0,
                                         160.0, 160.0, 200.0, 200.0]
    assert window.main_screen.rect_view._row_heights == window._robot_row_heights

    # 값을 안 주면 마지막 계획(ERUT 에서 받은 값)을 그대로 잇는다(2026-11-12) — RCS 「검사
    # 시작」도 같은 줄 높이로 돈다.
    sent.clear()
    window._send_work_area(140.0, 200.0, 30.0, 0.0, 845.0, 30.0, 30.0, 5.0)
    assert ("scan_pitch", [0, 400]) in sent
    # 「자동」(음수)이면 0 · 0 — 로봇은 예전처럼 고르게 나눈다.
    sent.clear()
    window._send_work_area(140.0, 200.0, 30.0, 0.0, 845.0, 30.0, 30.0, 5.0, -1.0, -1.0)
    assert ("scan_pitch", [0, 0]) in sent and window._robot_row_heights is None
    window.close()


def test_scan_errors_use_the_standard_probe_codes() -> None:
    """스캔 중 접촉을 잃음 E3002 · 마킹 자리 접촉 실패 E3003 (if-0.10 Q-33)."""
    messages = OperatorWindow._PROBE_ERROR_MESSAGES
    assert messages[5][:2] == ("E3003", "MARKER_CONTACT_FAILED")
    assert messages[6][:2] == ("E3002", "PROBE_CONTACT_LOST")
    assert messages[5][3]["probe"] == messages[6][3]["probe"] == "center"


def test_rcs_does_not_time_the_press_sensor_the_robot_task_reports_it(qtbot):
    """스캔 중 눌림 센서(288 = 2)가 떨어져 있어도 RCS 는 시간을 재 멈추지 않는다(2026-12-16 사용자) — 로봇 태스크가
    접촉을 못 잡으면 스스로 멈추고 팝업 · 299 = 6 으로 알린다. 그때만 E3002 PROBE_CONTACT_LOST 다."""
    window = _window(qtbot)
    raised: list[dict] = []
    window.erut_session.raise_error = lambda fields: raised.append(dict(fields))
    window.ros_status.scan_arc_changed.emit([100, 0, 2, 0])      # 떨어짐
    qtbot.wait(1500)
    assert raised == [], "RCS 는 시간으로 멈추지 않는다"
    window._handle_probe_error([0, 0, 0, 0, 0, 0, 0, 0, 0, 6])  # 로봇 태스크가 멈췄다(299 = 6)
    error = raised[-1]
    assert (error["code"], error["name"], error["level"]) == ("E3002", "PROBE_CONTACT_LOST", "stop")
    window.close()


def test_align_rejected_while_outriggers_rise_is_resent(qtbot):
    """FINISH 직후 「requires stationary automatic STOP and released outriggers」 — 잠시 뒤 새 job_id 로 다시 보낸다."""
    window = _window(qtbot)
    window.ALIGN_RETRY_MS = 10
    sent = []
    window.vehicle.measure_lap = lambda job_id, *a, **k: sent.append(job_id) or True
    lap = {"limit_s": 120}
    window._calibration_lap = lap
    window._start_measured_lap(lap)
    window._on_measure_lap_result("measure_lap", False,
                                  "ALIGN requires stationary automatic STOP and released outriggers")
    qtbot.waitUntil(lambda: len(sent) == 2, timeout=2000)
    assert sent[0] != sent[1], "다시 보낼 때는 새 job_id"
    assert window._calibration_lap is lap
    window.close()


def test_align_timeout_cancels_the_align_on_the_vehicle(qtbot):
    """받아들인 정렬이 시간 안에 안 끝나면 차량에서도 지운다 — 남으면 다음 FINISH 가 거절된다(2026-11-27)."""
    window = _window(qtbot)
    controls = []
    window.vehicle.measure_lap = lambda *a, **k: True
    window.vehicle.control = lambda state="", reset=False, job_cancel=False: controls.append((state, job_cancel))
    lap = {"limit_s": 120}
    window._calibration_lap = lap
    window._start_measured_lap(lap)
    window._on_measure_lap_result("measure_lap", True, "accepted")
    window._measured_lap_timeout()
    assert controls == [("STOP", True)]
    window.close()


def test_align_waits_for_a_fresh_marker(qtbot):
    """마커가 아직 안 잡혀 거절되면(AGV 2026-11-30 판) 잠시 뒤 다시 보낸다."""
    window = _window(qtbot)
    window.ALIGN_RETRY_MS = 10
    sent = []
    window.vehicle.measure_lap = lambda job_id, *a, **k: sent.append(job_id) or True
    lap = {"limit_s": 120}
    window._calibration_lap = lap
    window._start_measured_lap(lap)
    window._on_measure_lap_result("measure_lap", False, "ALIGN requires a fresh filtered marker observation")
    qtbot.waitUntil(lambda: len(sent) == 2, timeout=2000)
    window.close()


@pytest.mark.parametrize("already_stowed", [False, True])
def test_initialize_puts_the_shown_vehicle_back_at_the_origin(qtbot, already_stowed):
    """ERUT initialize 로 원점을 비우면 화면의 차량 위치도 0 — 마지막 구역에 남아 있었다(2026-12-30 사용자)."""
    window = _window(qtbot)
    events = _tap(window)
    window._robot_at_home = True
    window.erut_session._calibrated = True
    window.erut_session.at_initial_position = lambda: already_stowed
    window.erut_session.initialize_requested.disconnect()
    moved: list = []
    window.amr.move_to = lambda *a, **k: moved.append(a)
    window.amr.reset(2400.0)

    window.erut_session.handle_request("initialize", {"req_id": "i-1"})
    if not already_stowed:
        assert window.amr.position == 2400.0, "거두는 동안은 그대로 둔다 — 실패하면 원점이 아직 맞다"
        window.erut_session.finish_initialize(False, "리프트 실패")
        assert window.amr.position == 2400.0 and window.erut_session._calibrated
        window.erut_session._errors.clear()
        window.erut_session.handle_request("initialize", {"req_id": "i-2"})
        window.erut_session.finish_initialize(True)
    assert window.amr.position == 0.0 and not window.erut_session._calibrated, events
    assert all(b.position == 0.0 for b in window.amr._backends.values())
    assert not moved, "실제 차량은 움직이지 않는다"
    window.close()
