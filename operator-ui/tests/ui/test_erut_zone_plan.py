"""ERUT 구역 배치(plan_info, if-0.21 Q-92)를 메인 화면에 그린다 — 작은 끝 구역에서 전체 수가 바뀌지 않는다(2026-12-29)."""

import pytest

from smr_operator_ui.app import OperatorWindow

GEOMETRY = {"shape": "cylinder", "diameter": 1690, "height": 2000}
LAST_X = 5220                                            # 지름 1690 — 가로 600 · 겹침 20 의 열 번째 열(가로 89)


def rect(x0, y0, x1, y1):
    return {"start": {"x": x0, "y": y0}, "end": {"x": x1, "y": y1}}


def zones():
    out = []
    for r, (y0, y1) in enumerate([(0, 400), (380, 780), (760, 900)]):
        for c in range(10):
            x0 = c * 580
            box = rect(x0, y0, x0 + (89 if c == 9 else 600), y1)
            out.append({"zone_id": f"{'ABC'[r]}-{c + 1}", "outline": box, "area": box})
    return out


@pytest.fixture
def window(qtbot):
    w = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(w)
    w.erut.publish_event = w.erut.publish_res = lambda *a, **k: True
    w.ros_status.call_command = lambda name: True
    w.ros_status.send_value = w.ros_status.send_pose = lambda *a: True
    w.erut_session._calibrated = True
    w.erut_session._calibrated_geometry = {k: float(v) if k != "shape" else v for k, v in GEOMETRY.items()}
    w._start_robot_scan = lambda: None
    w._robot_at_home = True
    w._on_robot_task_state(3)
    yield w
    w.close()


def plan(w, number=1, items=None, geometry=GEOMETRY):
    items = zones() if items is None else items
    w.erut_session.handle_request("plan_info", {"req_id": f"pi-{number}", "plan_id": f"pl-{number}",
                                                "surface": "outer", "geometry": dict(geometry), "zones": items})


def start(w, qtbot, zone_id, area):
    w.erut_session.handle_request("start", {
        "req_id": f"s-{zone_id}", "job_id": f"jb-{zone_id}", "surface": "outer", "geometry": dict(GEOMETRY),
        "area": area, "scan": {"pitch_left": 30, "pitch_right": 30, "overlap": 20, "speed_pct": 50},
        **({"zone_id": zone_id} if zone_id else {})})
    qtbot.waitUntil(lambda: w._erut_layout() is not None and w.sequencer.plan is not None, timeout=5000)
    w._show_sequencer_state("")


def heroes(w):
    m = w.main_screen
    return m.segment_label.text(), m.segment_total.text(), m.row_label.text(), m.row_total.text()


def test_the_small_last_zone_keeps_the_total(window, qtbot):
    plan(window)
    start(window, qtbot, "C-10", rect(LAST_X, 760, LAST_X + 89, 900))
    assert heroes(window) == ("10", "/ 10", "03", "/ 3")
    view = window.main_screen.orbit_view
    assert view.section_label() == "10/10"
    assert window._erut_cell_name() == "C-10"
    assert window.main_screen.rect_view._cell_label == "C-10 (구간 10/10 · 층 3/3)"
    window._finish_job()
    assert window._erut_layout()[4] == {9}, "끝낸 구역을 표시한다"
    view.resize(420, 440)
    assert not view.grab().isNull()


def test_without_the_list_it_is_still_counted_from_the_area(window, qtbot):
    start(window, qtbot, "", rect(0, 0, 600, 400))
    assert heroes(window)[:2] == ("01", "/ 10")


def test_the_list_alone_shows_the_layout_and_the_empty_list_clears_it(window):
    before = window._target_geometry()
    plan(window)
    assert window._target_geometry() == before, "검사 대상은 바꾸지 않는다 — 화면 표시용이다"
    view = window.main_screen.orbit_view
    assert view._sections is None, "다른 모재의 배치는 그 모재로 바뀐 뒤에 그린다"
    window._set_target_geometry(GEOMETRY)
    assert heroes(window) == ("00", "/ 10", "00", "/ 3") and view.section_label() == ""
    assert len(view._segments()) == 10
    plan(window, 2, items=[z for z in zones() if z["zone_id"] != "A-4"])
    assert len(view._segments()) == 9, "검사에서 뺀 구역은 그리지 않는다"
    plan(window, 3, items=[])
    assert view._sections is None and heroes(window)[1] == "/ 0"
    view.resize(420, 440)
    assert not view.grab().isNull()


def test_an_unknown_zone_is_not_highlighted(window, qtbot):
    plan(window)
    start(window, qtbot, "Z-9", rect(0, 0, 600, 400))
    view = window.main_screen.orbit_view
    assert view._sections[3] == -1 and view.section_label() == ""
    assert heroes(window)[:2] == ("00", "/ 10")
    assert window._erut_cell_name() == "Z-9"


def test_done_zones_follow_the_place_not_only_the_name(window):
    window._set_target_geometry(GEOMETRY)
    plan(window)
    window._erut_done_zones = {"A-1", "A-2"}
    moved = zones()
    moved[1]["outline"] = rect(590, 0, 1190, 400)
    plan(window, 2, items=moved)
    assert window._erut_done_zones == {"A-1"}
