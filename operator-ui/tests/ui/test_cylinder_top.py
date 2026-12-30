"""원통 상단면(ERUT cylinder_top)을 받아 dusan_v8_top 태스크로 검사한다(2026-12-30).

사용자 예시: 지름 1867 · 받침대 410 · 높이 2700 → 윗면 3110, 3점 측정 3060, 스캔 2960(플랜지, 바닥 기준).
"""

import math

import pytest

from smr_operator_ui.app import OperatorWindow

SIDE = {"shape": "cylinder", "diameter": 1867, "height": 2700, "mount_height": 410}
TOP = {**SIDE, "shape": "cylinder_top", "thickness": 150}
SCALE = 1867 / 1717
LAP = math.pi * 1717


def rect(x0, y0, x1, y1):
    return {"start": {"x": x0, "y": y0}, "end": {"x": x1, "y": y1}}


@pytest.fixture
def window(qtbot):
    w = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(w)
    qtbot.waitUntil(lambda: not w._initial_scopes, timeout=5000)
    w.res, w.sent, w.paths = [], [], []
    w.erut.publish_event = lambda *a, **k: True
    w.erut.publish_res = lambda _r, action, status, error=None, **k: w.res.append((action, status, error)) or True
    w.ros_status.call_command = lambda name: True
    w.ros_status.writable = lambda name: True
    w.ros_status.lacks_write = lambda name: False
    w.ros_status.send_value = w.ros_status.send_pose = lambda name, v: w.sent.append((name, v)) or True
    w.ros_status.set_task_paths = lambda scan, *_a: w.paths.append(scan) or True
    w._work_area_extra = {"eoat_w_mm": 30.0, "eoat_h_mm": 30.0, "eoat_type": 5.0}
    w._start_robot_scan = lambda: None
    w._robot_at_home = w._robot_link_up = True
    w._on_robot_task_state(3)
    w._set_task_version("dusan_v8")
    yield w
    w.close()


def ask(w, action, number=1, geometry=TOP, area=None, surface="top", **scan):
    base = {"pitch_left": 30, "pitch_right": 30, "overlap": 0, "speed_mm_s": 40}
    content = {"req_id": f"{action}{number}", "geometry": dict(geometry)}
    if action in ("prepare", "start"):
        content.update(job_id=f"jb{number}", surface=surface, area=area or rect(0, 0, 600, 150),
                       scan={**base, **scan} if "lines" not in scan else {"overlap": 0, "speed_mm_s": 40, **scan})
    w.erut_session.handle_request(action, content)
    return w.res[-1]


def calibrated(w, geometry=TOP):
    """원점을 잡은 뒤의 상태 — 차량 정렬은 돌리지 않는다."""
    w._run_calibration = lambda _g: None
    w._set_target_geometry(geometry)
    w.erut_session._calibrated = True
    w.erut_session._calibrated_geometry = dict(geometry)


def last(w, name):
    return [v for n, v in w.sent if n == name][-1]


def test_only_v8_takes_the_top_face(window):
    assert "cylinder_top" in window.erut_session._info_content()["shapes"]
    window._set_task_version("dusan_v7")
    assert window.erut_session._info_content()["shapes"] == ["cylinder", "curved_plate"]
    action, status, error = ask(window, "calibrate")
    assert (status, error["code"]) == (501, "E6501") and "dusan_v8" in error["detail"]


def test_the_zone_runs_with_the_top_task_and_heights(window, qtbot):
    calibrated(window)
    assert ask(window, "start", area=rect(1200, 0, 1800, 150))[1] == 202
    qtbot.waitUntil(lambda: any(n == "work_area" for n, _ in window.sent), timeout=5000)
    assert window.paths[-1] == "Dusan/dusan_v8/dusan_v8_top.task"
    window._move_lift_for_cell(0.0)
    assert window.lift.target == 1270                    # 3060 − 960 − 840 + 여유 10
    assert last(window, "start_z") == 8300 and last(window, "top_probe_drop") == 1000
    area = last(window, "work_area")
    assert area[0] == round(600 * SCALE), "로봇 호는 바깥면 — 같은 각도"
    assert last(window, "scan_pitch") == [0, 0] and window._robot_row_heights == [0.0]
    assert last(window, "scan_probe_speed") == round(400 * SCALE)
    assert window._vehicle_x(1500) == pytest.approx(1500 * SCALE * window._travel_scale())
    assert window._is_last_height_zone()
    window._contact_armed, window._scan_arc = True, [round(3000 * SCALE), 0, 0]
    assert window._erut_position()["arc_mm"] == pytest.approx(300, abs=0.1)


def test_nosensor_and_side_paths(window):
    window._set_nosensor(True)
    window._set_target_geometry(TOP)
    assert window._task_paths() == ("Dusan/dusan_v8/dusan_v8_top_nosensor.task",
                                    "Dusan/dusan_v8/dusan_v8_nosensor_mark.task")
    window._set_target_geometry(SIDE)
    assert window._task_paths()[0] == "Dusan/dusan_v8/dusan_v8_nosensor.task"
    assert window._surface_scale() == 1.0


@pytest.mark.parametrize("change, status, code", [
    ({"area": rect(0, 0, 600, 151)}, 400, "E6001"),              # y 가 벽 두께를 넘는다
    ({"area": rect(LAP + 1, 0, LAP + 500, 150)}, 400, "E6001"),  # x 는 벽 두께 한가운데 원의 둘레 안에서 시작한다
    ({"surface": "outer"}, 400, "E6001"),
    ({"lines": [rect(0, 0, 600, 0), rect(600, 150, 0, 150)]}, 501, "E6501"),
    ({"geometry": SIDE, "surface": "outer"}, 412, "E6104"),
    ({"geometry": {**TOP, "thickness": 160}}, 412, "E6104"),
    ({"geometry": {**TOP, "height": 6000}}, 400, "E6003"),       # 윗면이 로봇이 닿는 높이보다 위다
])
def test_refusals(window, change, status, code):
    calibrated(window)
    answer = ask(window, "prepare", **change)
    assert answer[2]["code"] == code, answer
    assert answer[1] in (status, 409)


def test_the_seam_and_the_mark(window):
    calibrated(window)
    assert window.erut_session._circumference() == pytest.approx(LAP)
    assert ask(window, "prepare", area=rect(LAP - 300, 0, LAP + 300, 150))[1] == 202
    window.erut_session.handle_request("mark", {"req_id": "m1", "marker": "erut", "points": [{"id": "a", "x": 1, "y": 1}]})
    assert window.res[-1][1] == 501


def test_heights_come_from_the_scan_setup(window):
    setup = window.screens["scan_setup"]
    assert (setup.top_probe_mm(), setup.top_scan_mm()) == (-50, -150)
    assert not hasattr(setup, "summary_label"), "계산 설명은 뺐다"
    window._set_target_geometry(TOP)
    window._apply_erut_mount_height(410)
    setup.field(setup.TOP_PROBE_FIELD).setValue(0)
    setup.field(setup.TOP_SCAN_FIELD).setValue(-120)
    assert window._face_heights(0, 150)[0] == 3110
    window._send_top_drop()
    assert last(window, "top_probe_drop") == 1200
    setup.field(setup.TOP_SCAN_FIELD).setValue(10)
    setup.save_requested.emit(setup.settings_scope, setup.values())
    assert "낮아야" in window._top_face_blocker()
    assert "cylinder_top" not in window.erut_session._info_content()["shapes"]
    window._start_inspection()
    assert not window._job_running()


def test_the_target_is_kept_with_its_thickness(window):
    window._set_target_geometry(TOP)
    assert window._target_geometry() == {"shape": "cylinder_top", "diameter": 1867.0, "height": 2700.0,
                                         "thickness": 150.0}
    window._apply_stored_settings("inspection_target", {"diameter_m": 1.867, "height_m": 2.7,
                                                        "shape": "cylinder_top", "thickness_m": 0.15})
    assert window._top_face() and window._face_height_mm() == pytest.approx(150)
    view = window.main_screen.orbit_view
    view.resize(420, 440)
    assert not view.grab().isNull()


def test_the_area_limit_is_in_top_coordinates(window):
    window._set_target_geometry(SIDE)
    side = window._max_area_width()
    window._set_target_geometry(TOP)
    assert window._max_area_width() == pytest.approx(side / SCALE)
