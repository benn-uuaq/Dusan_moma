"""ERUT 구역 이름 — 시퀀서의 1A 가 아니라 ERUT location.cell 과 같은 셀 이름(4B) (2026-12-01).

ERUT 는 구역을 하나씩 보내 시퀀서 안에서는 늘 1A 다 — 알림이 계속 「1A」로 나왔다.
"""

from smr_operator_ui.app import OperatorWindow

GEOMETRY = {"shape": "cylinder", "diameter": 4000, "height": 2552}


def test_erut_messages_use_the_erut_cell_name(qtbot) -> None:
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    replies: list = []
    window.erut.publish_event = lambda *a, **k: replies.append(("evt", a, k)) or True
    window.erut.publish_res = lambda *a, **k: replies.append(("res", a, k)) or True
    window.ros_status.call_command = lambda name: True
    window.ros_status.send_value = lambda *a: True
    window.ros_status.send_pose = lambda *a: True
    window.erut_session._calibrated = True
    window.erut_session._calibrated_geometry = {"shape": "cylinder", "diameter": 4000.0, "height": 2552.0}
    window._start_robot_scan = lambda: None
    window._robot_at_home = True              # 로봇이 홈 · 태스크 정지 — 작업을 미루지 않는다
    window._on_robot_task_state(3)
    shown: list[str] = []
    window.main_screen.activity_shown.connect(shown.append)
    window.erut_session.handle_request("start", {
        "req_id": "s-4b", "job_id": "jb00000042", "surface": "outer", "geometry": dict(GEOMETRY),
        "area": {"start": {"x": 1140, "y": 422}, "end": {"x": 1540, "y": 864}},
        "scan": {"pitch_left": 30, "pitch_right": 30, "overlap": 20, "speed_pct": 100}})
    assert window.erut_session.has_work(), replies
    qtbot.waitUntil(lambda: bool(window._erut_cell_name()), timeout=5000)
    name = window._erut_cell_name()
    assert name == "4B"
    assert window.sequencer.current_cell() == name
    assert not any(text.startswith("1A") or text.startswith("1구역") for text in shown), shown
    window._show_erut_layout()
    label = window.main_screen.rect_view._cell_label
    assert label.startswith("4B (구간 4/") and "· 층 2/" in label, label
    window.close()
