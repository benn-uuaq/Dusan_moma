"""ERUT 스캔 줄 목록(if-0.21 scan.lines)이 로봇까지 그대로 가는가 (2026-12-29)."""

import pytest
from test_calibration_flow import _window

from smr_operator_ui.services import GridPlan

HEIGHTS = (0.0, 17.0, 33.0, 200.0)


@pytest.fixture
def window(qtbot):
    w = _window(qtbot)
    w._task_version = "dusan_v7"
    w.sent = []
    w.ros_status.send_pose = lambda name, values: w.sent.append((name, list(values))) or True
    w.ros_status.writable = lambda name: True
    w._work_area_extra = {"eoat_w_mm": 30.0, "eoat_h_mm": 30.0, "eoat_type": 5.0}
    w._robot_task_state, w._robot_link_up = 3, True
    yield w
    w.close()


def _start(w, heights=HEIGHTS, **pitch):
    plan = GridPlan(column_count=1, row_count=1, cell_width=500.0, cell_height=200.0, radius=845.0,
                    eoat_probes=5, line_heights=heights, **pitch)
    w.sent.clear()
    w.sequencer.start(plan, 30.0, move_first=True)
    return [name for name, _v in w.sent]


def test_the_lines_go_before_the_work_area_and_draw_the_path(window):
    names = _start(window)
    assert names.index("scan_lines") < names.index("work_area")
    assert ("scan_lines", [0, 170, 330, 2000]) in window.sent and ("scan_pitch", [0, 0]) in window.sent
    assert window._robot_row_heights == list(HEIGHTS)
    assert window.main_screen.rect_view._row_heights == list(HEIGHTS)
    # 줄 바꿈의 남은 거리(evt/motion remain_mm)는 다음 줄까지 실제로 오르는 높이다.
    window._last_scan_state = [6, 3, 4, 0, 1, 0, 30, 0, 75, 0]
    assert window._segment_remain_mm(2) == 167.0


def test_a_resend_during_the_job_keeps_the_list_and_the_next_zone_clears_it(window):
    _start(window)
    window.sent.clear()
    window._send_work_area(500.0, 200.0, 30.0, 0.0, 845.0, 30.0, 30.0, 5.0)
    assert ("scan_lines", [0, 170, 330, 2000]) in window.sent, "작업 중 다시 보내도 경로가 안 바뀐다"
    window.sequencer.stop()
    _start(window, heights=None, pitch_left=0.0, pitch_right=40.0)
    assert ("scan_lines", []) in window.sent and ("scan_pitch", [0, 400]) in window.sent
    assert window._robot_row_heights[:3] == [0.0, 40.0, 40.0]
    window.sequencer.stop()
    window.sent.clear()
    window._send_work_area(500.0, 200.0, 30.0, 0.0, 845.0, 30.0, 30.0, 5.0)
    assert ("scan_lines", []) in window.sent


def _probing(w, rows, rise, times):
    w._robot_task_state = w._TASK_STATE_RUNNING
    for _ in range(times):
        w._check_scan_lines_taken([2, 0, rows, 0, 0, 0, rise, 0, 0, 0])


def test_an_old_robot_task_that_ignores_the_list_is_stopped_before_the_scan(window):
    raised = []
    window.erut_session.raise_error = raised.append
    _start(window)
    _probing(window, rows=4, rise=1670, times=20)
    assert not raised, "받은 줄 수 · 가장 큰 상승이 맞으면 그대로 간다"
    # 옛 태스크 — 200 mm 를 30 mm 이하로 고르게 나눈다(8줄, 28.6 mm).
    _probing(window, rows=8, rise=286, times=window.SCAN_LINES_MISMATCH_LIMIT - 1)
    assert not raised, "방금 튼 태스크가 지난 값을 지우기 전이면 봐준다"
    _probing(window, rows=8, rise=286, times=10)
    assert [e["code"] for e in raised] == ["E9211"] and raised[0]["level"] == "stop"


def test_the_same_line_count_with_another_spacing_is_also_caught(window):
    raised = []
    window.erut_session.raise_error = raised.append
    _start(window)
    _probing(window, rows=4, rise=667, times=10)
    assert len(raised) == 1


def test_jobs_without_a_list_are_not_checked(window):
    raised = []
    window.erut_session.raise_error = raised.append
    _start(window, heights=None, pitch_left=0.0, pitch_right=40.0)
    _probing(window, rows=99, rise=1, times=20)
    assert not raised


def test_only_the_v7_task_and_a_new_node_take_lists(window):
    session = window.erut_session
    assert "scan_lines" in session._info_content()["capabilities"]
    window._task_version = "dusan_v6"
    assert "dusan_v7" in window._scan_lines_blocker()
    assert "scan_lines" not in session._info_content()["capabilities"]
    window._task_version = "dusan_v7"
    window.ros_status.lacks_write = lambda name: name == "scan_lines"
    assert "colcon build" in window._scan_lines_blocker()
