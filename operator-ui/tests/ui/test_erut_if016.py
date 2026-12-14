"""ERUT if-0.16 — 비접촉 모드(Q-60 contact_mode) · 거치 높이(Q-61 geometry.mount_height), 2026-12-14.

  · Cobot 설정 「논센서 태스크」 = 비접촉(허공 시험): start 의 res 202 에 contact_mode none, 그 구역의
    evt/contact 는 로봇이 스캔해도 늘 detached(물을 켜지 않는다). 센서판은 칸을 뺀다.
  · geometry.mount_height(바닥 → 지그 윗면) = RCS 「스캔 시작 높이」(받침대 높이 = ERUT y 0). 받아들일 때
    넣는다 — geometry 에 칸이 없으면 0, geometry 가 통째로 없으면 마지막 값. 음수 · 수가 아니면 400 E6001. 이 값만
    바뀌어도 원점을 다시 잡지 않는다. RCS 화면 · 운전 모드에서는 바꾸지 않는다 — 보기만 한다(2026-12-14).
"""

import pytest

from smr_operator_ui.app import OperatorWindow

GEOM = {"shape": "cylinder", "diameter": 2000, "height": 3000}


def _window(qtbot):
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    responses: list[dict] = []
    contacts: list[tuple] = []
    window.erut.publish_res = lambda req_id, action, status_code=200, error=None, **kw: (
        responses.append({"req_id": req_id, "action": action, "status_code": status_code,
                          "error": error, **kw}) or True)
    window.erut.publish_event = lambda *a, **k: True
    window.erut.publish_contact = lambda state, job_id: contacts.append((state, job_id)) or True
    window.ros_status.call_command = lambda name: True
    window.ros_status.send_value = lambda *a: True
    window.ros_status.send_pose = lambda *a: True
    window._start_robot_scan = lambda: None
    window._robot_at_home = True
    window._on_robot_task_state(3)
    window.erut_session._calibrated = True
    window.erut_session._calibrated_geometry = dict(GEOM)
    return window, responses, contacts


def _start(window, req: str, **geometry) -> None:
    window.erut_session.handle_request("start", {
        "req_id": req, "job_id": f"jb-{req}", "surface": "outer", "geometry": {**GEOM, **geometry},
        "area": {"start": {"x": 0, "y": 0}, "end": {"x": 600, "y": 300}},
        "scan": {"pitch_left": 50, "pitch_right": 50, "overlap": 0, "speed_pct": 50}})


def _answer(responses, req: str) -> dict:
    return [r for r in responses if r["req_id"] == req][-1]


# ---- Q-60 비접촉 모드 ---------------------------------------------------------------
def test_nosensor_task_answers_start_with_contact_mode_none(qtbot) -> None:
    window, responses, contacts = _window(qtbot)
    window._nosensor = True
    _start(window, "s-none")
    answer = _answer(responses, "s-none")
    assert answer["status_code"] == 202 and answer["contact_mode"] == "none"
    # 로봇이 스캔해도(RCS 가 붙었다고 셈해도) 비접촉 구역은 늘 detached — 물을 켜지 않는다.
    window.erut_session.set_contact(True)
    assert contacts and contacts[-1] == ("detached", "jb-s-none")
    assert not any(state == "attached" for state, _job in contacts)
    # 구역 도중에 센서판으로 바꿔도 이 구역은 비접촉 그대로(한 구역 안에서 바꾸지 않는다).
    window._nosensor = False
    window.erut_session.set_contact(True)
    assert not any(state == "attached" for state, _job in contacts)
    assert window.erut_session.contact_mode_now() == "none"
    window.close()


def test_sensor_task_leaves_contact_mode_out(qtbot) -> None:
    window, responses, contacts = _window(qtbot)
    window._nosensor = False
    _start(window, "s-contact")
    answer = _answer(responses, "s-contact")
    assert answer["status_code"] == 202 and "contact_mode" not in answer
    window.erut_session.set_contact(True)
    assert contacts[-1] == ("attached", "jb-s-contact")
    window.close()


# ---- Q-61 거치 높이 -----------------------------------------------------------------
def test_mount_height_becomes_the_scan_start_height(qtbot) -> None:
    window, responses, _contacts = _window(qtbot)
    setup = window.screens["scan_setup"]
    setup.set_start_height(1000)
    window.erut_session._calibrated = False
    events: list[tuple] = []
    window.erut.publish_event = lambda name, req, action, status_code=200, error=None, **kw: (
        events.append((name, req, status_code)) or True)
    window.erut_session.handle_request("calibrate", {"req_id": "cal-m", "geometry": {**GEOM, "mount_height": 300}})
    assert setup.start_height_mm() == 300
    qtbot.waitUntil(lambda: any(e[1] == "cal-m" for e in events), timeout=10000)
    assert window.main_screen.rect_view._start_height_mm == pytest.approx(300)
    # 원점을 잡은 뒤 거치 높이만 바뀐 start — 원점을 다시 잡지 않고 받아 그 값을 넣는다.
    _start(window, "s-410", mount_height=410)
    assert _answer(responses, "s-410")["status_code"] == 202
    assert setup.start_height_mm() == 410
    # 구역 첫 줄 높이 = 시작 높이 + 구역 y.
    assert window._zone_floor_mm(0) == pytest.approx(410)
    window.close()


def test_missing_mount_height_is_zero(qtbot) -> None:
    """geometry 에 칸이 없으면 0(규격) — geometry 가 통째로 없는 요청은 마지막으로 받은 값 그대로."""
    window, responses, _contacts = _window(qtbot)
    setup = window.screens["scan_setup"]
    setup.set_start_height(410)
    _start(window, "s-none-given")
    assert _answer(responses, "s-none-given")["status_code"] == 202
    assert setup.start_height_mm() == 0
    window.erut_session.handle_request("abort", {"req_id": "ab"})
    qtbot.waitUntil(lambda: window.erut_session.activity_state() in ("idle", "ready"), timeout=10000)
    setup.set_start_height(300)
    window.erut_session.handle_request("start", {
        "req_id": "s-no-geometry", "job_id": "jb-ng", "surface": "outer",
        "area": {"start": {"x": 0, "y": 0}, "end": {"x": 600, "y": 300}},
        "scan": {"pitch_left": 50, "pitch_right": 50, "overlap": 0, "speed_pct": 50}})
    assert _answer(responses, "s-no-geometry")["status_code"] == 202
    assert setup.start_height_mm() == 300
    window.close()


def test_start_height_is_shown_only(qtbot) -> None:
    """스캔 작업 설정 칸은 보기만 한다(눌러도 키패드가 안 뜬다) — 메인 화면에도 바꾸는 신호가 없다."""
    window, _responses, _contacts = _window(qtbot)
    box = window.screens["scan_setup"].field(window.screens["scan_setup"].START_FIELD)
    assert box.isReadOnly()
    opened: list = []
    import smr_operator_ui.keypad as keypad
    original = keypad.NumericKeypadDialog
    keypad.NumericKeypadDialog = lambda *a, **k: opened.append(a) or original(*a, **k)
    try:
        box._open_keypad()
    finally:
        keypad.NumericKeypadDialog = original
    assert opened == []
    assert not hasattr(window.main_screen, "scan_start_changed")
    window.close()


@pytest.mark.parametrize("bad", [-1, "300", True])
def test_bad_mount_height_is_refused_without_moving(qtbot, bad) -> None:
    window, responses, _contacts = _window(qtbot)
    setup = window.screens["scan_setup"]
    setup.set_start_height(410)
    jobs: list = []
    window.erut_session.job_requested.connect(lambda *a: jobs.append(a))
    _start(window, "s-bad", mount_height=bad)
    answer = _answer(responses, "s-bad")
    assert answer["status_code"] == 400 and answer["error"]["code"] == "E6001"
    assert "mount_height" in answer["error"]["detail"]
    assert setup.start_height_mm() == 410 and jobs == []
    window.close()


def test_reach_check_uses_the_mount_height_before_taking_it(qtbot) -> None:
    """받으면 시작 높이가 될 거치 높이로 닿는지 본다 — 닿지 않아 거절하면 시작 높이는 그대로."""
    window, responses, _contacts = _window(qtbot)
    setup = window.screens["scan_setup"]
    setup.set_start_height(410)
    _start(window, "s-high", mount_height=15000)
    answer = _answer(responses, "s-high")
    assert answer["status_code"] == 400 and answer["error"]["code"] == "E6003"
    assert setup.start_height_mm() == 410
    window.close()
