"""3D 시험판이 RCS 값을 제대로 읽어 장면으로 만드는가(그림 없이 — OpenGL 이 없는 곳에서도 돈다)."""

import math

import numpy as np
import pytest

from smr_operator_ui import app as rcs
from smr_operator_ui.services.job_sequencer import SequencerState
from smr_operator_ui_opengl import robot
from smr_operator_ui_opengl.app import SceneOperatorWindow
from smr_operator_ui_opengl.state import CURRENT, DONE, PENDING
from smr_operator_ui_opengl.wall import TopFace, Wall

GEOMETRY = {"shape": "cylinder", "diameter": 1690, "height": 2000, "thickness": 120, "mount_height": 410}


def rect(x0, y0, x1, y1):
    return {"start": {"x": x0, "y": y0}, "end": {"x": x1, "y": y1}}


def zones():
    out = []
    for r, (y0, y1) in enumerate([(0, 400), (380, 780), (760, 900)]):
        for c in range(10):
            box = rect(c * 580, y0, c * 580 + (89 if c == 9 else 600), y1)
            out.append({"zone_id": f"{'ABC'[r]}-{c + 1}", "outline": box, "area": box})
    return out


@pytest.fixture
def window(qtbot):
    original = rcs.MainScreen
    w = SceneOperatorWindow(start_ros=False, start_erut=False)
    assert rcs.MainScreen is original, "원본 모듈은 되돌려 놓는다"
    w._scene_timer.stop()
    qtbot.addWidget(w)
    w.erut.publish_event = w.erut.publish_res = lambda *a, **k: True
    w.ros_status.call_command = lambda name: True
    w.ros_status.send_value = w.ros_status.send_pose = lambda *a: True
    w.erut_session._calibrated = True
    w.erut_session._calibrated_geometry = {"shape": "cylinder", "diameter": 1690.0, "height": 2000.0}
    w._start_robot_scan = lambda: None
    w._robot_at_home = True
    w._on_robot_task_state(3)
    yield w
    w.close()


def send_plan(w, geometry=GEOMETRY):
    w.erut_session.handle_request("plan_info", {"req_id": "pi", "plan_id": "pl", "surface": "outer",
                                                "geometry": dict(geometry), "zones": zones()})


def start(w, qtbot, zone_id, area):
    w.erut_session.handle_request("start", {
        "req_id": f"s-{zone_id}", "job_id": f"jb-{zone_id}", "surface": "outer", "geometry": dict(GEOMETRY),
        "area": area, "scan": {"pitch_left": 100, "pitch_right": 100, "overlap": 20, "speed_pct": 50},
        **({"zone_id": zone_id} if zone_id else {})})
    qtbot.waitUntil(lambda: w._erut_layout() is not None and w._job_running(), timeout=5000)


def heroes(w):
    m = w.main_screen
    return m.segment_label.text(), m.segment_total.text(), m.row_label.text(), m.row_total.text()


def test_section_and_row_come_from_erut_only(window, qtbot):
    assert heroes(window) == ("–", "/ –", "–", "/ –"), "ERUT 값이 없으면 12 · 6 같은 자리 숫자를 보이지 않는다"
    window._set_target_geometry({"shape": "cylinder", "diameter": 1690, "height": 2000})
    send_plan(window)
    assert heroes(window)[1::2] == ("/ 10", "/ 3")
    start(window, qtbot, "B-3", rect(1160, 380, 1760, 780))
    window._show_sequencer_state("")
    assert heroes(window) == ("03", "/ 10", "02", "/ 3")


def test_the_scene_holds_the_workpiece_and_the_zones(window, qtbot):
    start(window, qtbot, "B-3", rect(1160, 380, 1760, 780))
    send_plan(window)
    window._erut_done_zones = {"A-1", "A-2"}
    s = window.collector.collect()
    assert (s.shape, s.diameter, s.height, s.mount) == ("cylinder", 1690, 2000, 410)
    assert (s.thickness, s.thickness_known) == (120, True)
    assert len(s.zones) == 30 and s.zones_from_erut
    status = dict(zip((z[0] for z in s.zones), s.zone_status))
    assert (status["B-3"], status["A-1"], status["A-2"], status["C-1"]) == (CURRENT, DONE, DONE, PENDING)
    assert s.area == (1160, 380, 600, 400) and s.area_name == "B-3" and not s.preview
    assert [v for _h, v in s.path][::2][:3] == [0, 100, 200], "ERUT 이동높이대로 오른다"


def test_without_the_zone_list_the_grid_is_cut_from_the_area(window, qtbot):
    start(window, qtbot, "", rect(580, 0, 1180, 400))
    s = window.collector.collect()
    assert not s.zones_from_erut and s.zone_status.count(CURRENT) == 1
    x0, y0, _x1, _y1 = s.zones[s.zone_status.index(CURRENT)][1:]
    assert (x0, y0) == (580, 0)


def test_thickness_of_another_workpiece_is_not_used(window):
    send_plan(window)
    assert window.target_thickness_mm() is None, "아직 검사 대상이 그 모재가 아니다"
    window._set_target_geometry({"shape": "cylinder", "diameter": 1690, "height": 2000})
    assert window.target_thickness_mm() == 120
    window._set_target_geometry({"shape": "cylinder", "diameter": 3000, "height": 2000})
    s = window.collector.collect()
    assert not s.thickness_known, "다른 모재 — 가정값이라고 알린다"


def test_a_refused_request_does_not_change_the_thickness(window):
    send_plan(window)
    send_plan(window, {**GEOMETRY, "thickness": -5})
    assert window._thickness[1] == 120


def test_vehicle_lift_and_joints_are_read(window):
    window._set_target_geometry({"shape": "cylinder", "diameter": 3000, "height": 2000})
    window.amr.reset(1000.0 * window._travel_scale())
    window.lift.reset(750.0)
    window.outrigger.reset(1)
    s = window.collector.collect()
    assert s.vehicle_x == pytest.approx(1000) and s.lift == 750 and s.outrigger
    assert s.joints == robot.HOME_JOINTS and not s.joints_live
    window.ros_status._connected_last = True
    window._remember_joint([-2949, -1648, -2664, -1950, -1378, -1])
    s = window.collector.collect()
    assert s.joints_live and s.joints == pytest.approx(robot.HOME_JOINTS)


def test_the_trail_follows_the_scan_and_restarts_with_the_scan(window, qtbot):
    start(window, qtbot, "", rect(0, 0, 600, 400))
    collector, view = window.collector, window.main_screen.rect_view
    scanning = type("S", (), {"name": "SCANNING"})
    real = window.sequencer._state
    window.sequencer._state = scanning
    try:
        for x in (0, 50, 51, 100):
            view.set_position(x, 0.0, along_arc=True)
            s = collector.collect()
        assert s.scanning and s.spot == (100, 0) and [p[0] for p in s.trail] == [0, 50, 100]
        view.set_position(600, 100, along_arc=True)
        assert len(collector.collect().trail) == 4
        view.set_position(0, 0, along_arc=True)
        assert collector.collect().trail == ((0, 0),), "같은 구역을 처음부터 다시 훑는다"
    finally:
        window.sequencer._state = real


@pytest.mark.parametrize("wall", [Wall(1.5, 0.15, 0.41, 6.0), Wall(2.0, 0.08, 0.5, 2.0, 2.5), Wall(0.0, 0.08, 0.5, 2.0, 2.5)])
def test_wall_shapes(wall):
    body = wall.body()
    assert np.isfinite(body).all()
    assert (body[:, 2].min(), body[:, 2].max()) == pytest.approx((wall.bottom, wall.top))
    # x 는 벽을 마주 보고 오른쪽이 + — 차량(벽을 봄)의 왼쪽(y)과 반대다.
    m = wall.vehicle_matrix(0.5, 1.45)
    assert float(wall.right(0.5) @ m[:3, 1]) == pytest.approx(-1)
    assert np.linalg.norm(m[:3, 3] - wall.point(0.5, 0.0)) == pytest.approx(1.45)
    line = wall.line([(0, 1), (0.6, 1), (0.6, 1.2)], out=0.0)
    assert np.isfinite(line).all() and len(line) % 6 == 0
    if wall.radius > 0:
        # 곡면 경로는 벽 안으로 파고들지 않는다(현과 호의 차이 1 mm 안).
        middle = (line[0::6, :3] + line[1::6, :3]) / 2
        assert (wall.radius - np.hypot(middle[:, 0], middle[:, 1])).max() < 0.001


def test_kinematics_match_the_taught_poses():
    """현장에서 저장한 홈 관절값 ↔ 플랜지 위치(펜던트 Home_pose)."""
    flange = robot.frames(robot.HOME_JOINTS)[-1]
    assert np.allclose(flange[:3, 3], [-0.41518, 0.12034, 0.15412], atol=0.002)
    target = flange.copy()
    target[2, 3] += 0.05
    q = robot.solve(target, robot.HOME_JOINTS)
    assert q is not None and math.dist(robot.frames(q)[-1][:3, 3], target[:3, 3]) < 1e-3


def test_the_top_face_is_drawn_on_the_rim(window):
    top = {**GEOMETRY, "shape": "cylinder_top"}
    window._task_version = "dusan_v8"
    window._set_target_geometry(top)
    s = window.collector.collect()
    assert (s.shape, s.thickness, s.thickness_known) == ("cylinder_top", 120, True)
    face = TopFace(0.845, 0.12, 0.41, 2.0)
    lap = math.pi * (1.690 - 0.120)
    assert face.point(0.0, 0.0) == pytest.approx([0.845, 0, 2.41]), "y 0 = 바깥 가장자리"
    assert face.point(lap / 4, 0.12) == pytest.approx([0, 0.725, 2.41], abs=1e-9), "y = 두께 → 안쪽 가장자리"
    assert face.patches([[0, 0, 0.6, 0.12]])[:, 2] == pytest.approx(2.412)
    assert len(face.line([(0, 0), (0.6, 0.12)]))


def test_between_zones_no_path_is_drawn_at_the_bottom(window, qtbot):
    """구역을 끝내고 홈으로 돌아오는 동안 맨 아래 칸에 경로가 그려졌다(2026-12-30)."""
    send_plan(window)
    window._set_target_geometry({"shape": "cylinder", "diameter": 1690, "height": 2000})
    s = window.collector.collect()
    assert not s.area_shown, "배치만 받고 시작 전 — 무엇을 할지 아직 모른다"
    start(window, qtbot, "B-3", rect(1160, 380, 1760, 780))
    s = window.collector.collect()
    assert s.area_shown and s.area[1] == 380 and s.zone_status[12] == CURRENT
    window._finish_job()
    window.sequencer._state = SequencerState.DONE
    s = window.collector.collect()
    assert not s.area_shown and s.spot is None
    assert s.area == (1160, 380, 600, 400), "시점이 맨 아래로 내려가지 않게 끝낸 구역에 머문다"
    assert s.zone_status[12] == DONE and CURRENT not in s.zone_status


def test_the_preview_comes_back_when_the_operator_changes_the_area(window, qtbot):
    assert window.collector.collect().area_shown, "아무 작업도 없으면 차량 앞 미리보기"
    start(window, qtbot, "", rect(580, 380, 1180, 780))
    window.sequencer._state = SequencerState.DONE
    assert not window.collector.collect().area_shown
    window._forget_erut_work()
    assert not window.collector.collect().area_shown
    window.main_screen.set_work_area(500, 300, 60, 20)
    s = window.collector.collect()
    assert s.area_shown and s.preview and s.area[2:] == (500, 300)
