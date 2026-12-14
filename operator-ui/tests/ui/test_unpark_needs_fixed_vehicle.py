"""받침대 되돌리기는 차량이 고정돼야 튼다 · 「정지」는 작업이 없어도 로봇 태스크를 세운다(2026-12-14 현장).

현장: PLC 「코봇 수동」(0)에서 아웃트리거를 내리지 않은 채 「로봇 홈」을 눌렀다. 팔이 받침대 위라 RCS 가 되돌리기
태스크를 틀었는데, 태스크는 움직이기 전에 차량 고정 확인(309)을 기다린다 — 수동 모드라 RCS 가 고정할 수 없고 309 는
0 이라 태스크만 돌며 서 있었고, 화면은 「로봇이 동작 중」뿐이었다. 「정지」를 눌러도 작업(계획)이 없어 시퀀서 정지가
로봇까지 내려가지 않았다. 이제
  · 고정할 수 없으면 태스크를 틀지 않고 「아웃트리거 해제 상태입니다」로 거절한다(자동 모드는 예전처럼 먼저 고정).
  · ERUT 홈 요청이면 120 초를 기다리지 않고 그 까닭으로 바로 실패를 낸다.
  · 360 을 몰라 노드가 관절값으로 되돌리기를 틀었으면(움직이기 전) 바로 멈추고 같은 까닭을 낸다.
  · 「정지」는 홈 · 받침대 태스크만 돌아도 로봇을 세우고, 홈 도착 대기를 풀어 늦은 E2002 를 내지 않는다.
"""

import pytest

from smr_operator_ui.app import OperatorWindow
from smr_operator_ui.services import vehicle_client

PARKED, UNPARKING = 2, 3


@pytest.fixture
def window(qtbot):
    w = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(w)
    qtbot.waitUntil(lambda: not w._initial_scopes, timeout=5000)
    for motion in (w.amr, w.lift, w.outrigger):
        motion.select("vehicle")
    w.jobs = []
    w.vehicle.set_job = lambda job_id, dist, speed, standoff=0.0, radius=0.0: w.jobs.append(dist) or True
    w.commands = []
    w.ros_status.call_command = lambda name, *args, **kwargs: w.commands.append(name) or True
    w.ros_status.send_value = lambda name, value: True
    yield w
    w.close()


def _mode(monkeypatch, mode: int) -> None:
    monkeypatch.setattr(vehicle_client.VehicleClient, "plc_mode", property(lambda self: mode))


def _status(w, **values) -> None:
    base = {"state": "STOP", "hold": "RELEASE", "error_code": 0, "lift_h": 0.0}
    base.update(values)
    w.vehicle._online = True
    w.vehicle._last = base


def _parked(w) -> None:
    w._on_robot_task_state(3)
    w._on_robot_at_home(True)
    w._on_robot_at_home(False)
    w._on_arm_park(PARKED)


def test_cobot_manual_home_on_the_rest_with_outriggers_up_is_refused(window, monkeypatch) -> None:
    _mode(monkeypatch, 0)
    _status(window, state="STOP", hold="RELEASE")
    _parked(window)
    window._request_home()
    assert "home" not in window.commands, "309 를 못 받을 되돌리기 태스크는 틀지 않는다"
    assert window.jobs == [], "코봇 수동 모드에서는 RCS 가 고정하지 않는다(자동 명령이 거절된다)"
    title, text = window._last_popup
    assert title == "로봇 홈 거절"
    assert "아웃트리거 해제 상태입니다" in text and "「전체 내리기 (고정)」" in text
    assert "로봇 태스크는 틀지 않았습니다" in text
    assert not window._unpark_sent and not getattr(window, "_home_move_pending", False)
    assert "E2002" not in window.erut_session.error_codes()


def test_cobot_manual_home_on_the_rest_with_outriggers_down_unparks(window, monkeypatch) -> None:
    _mode(monkeypatch, 0)
    _status(window, state="STOP", hold="SET")
    _parked(window)
    window._request_home()
    assert window.commands == ["home"] and window._unpark_sent


def test_auto_mode_still_fixes_the_vehicle_first(window) -> None:
    _status(window, state="FINISH", hold="RELEASE")
    _parked(window)
    window._request_home()
    assert window.jobs == [0.0] and "home" not in window.commands


def test_erut_home_refused_answers_at_once(window, monkeypatch) -> None:
    _mode(monkeypatch, 0)
    _status(window, state="STOP", hold="RELEASE")
    window._on_robot_task_state(3)
    window._on_robot_at_home(True)
    window._on_robot_at_home(False)
    window._on_arm_park(UNPARKING)          # 되돌리다 멈춤 — 받침대 위(파킹)가 아니라 ERUT 홈은 되돌리기를 보낸다
    sent: list[tuple] = []
    window.erut_session.client.publish_event = lambda *args, **kwargs: sent.append((args, kwargs)) or True
    window.erut_session._home_req_id = "h-1"
    window._send_home_for_erut()
    assert "home" not in window.commands
    assert window.erut_session._home_req_id == ""
    (args, kwargs), = sent
    assert args[:4] == ("complete", "h-1", "home", 500)
    assert "아웃트리거 해제 상태입니다" in args[4]["detail"]


def test_cobot_manual_home_with_outriggers_up_is_refused_before_any_task(window, monkeypatch) -> None:
    """360 을 몰라도 — 아웃트리거가 올라가 있으면 로봇은 세이프가드로 서 있어 어떤 태스크도 틀지 않는다(2026-12-14)."""
    _mode(monkeypatch, 0)
    _status(window, state="STOP", hold="RELEASE")
    window._on_robot_task_state(3)
    window._on_robot_at_home(False)          # 360 모름(0) — RCS 는 받침대 길인지 미리 모른다
    window._send_home()
    assert window.commands == []
    title, text = window._last_popup
    assert title == "로봇 홈 거절" and "아웃트리거가 고정됐을 때만" in text and "「전체 내리기 (고정)」" in text


def test_unpark_found_by_joints_on_an_unfixed_vehicle_is_stopped(window, monkeypatch) -> None:
    _mode(monkeypatch, 0)
    _status(window, state="STOP", hold="SET", error_code=301)     # 아웃트리거는 고정 — 차량 오류로 309 가 없다
    window._on_robot_task_state(3)
    window._on_robot_at_home(False)          # 360 모름(0) — RCS 는 받침대 길인지 미리 모른다
    window._send_home()
    assert window.commands == ["home"]
    window._note_unpark_reply("home", True, "[move_home] 받침대 되돌리기 — 팔을 받침대에서 들어 홈으로")
    assert window.commands[1:] == ["remote_control_on", "stop"], "309 를 기다리는 태스크를 바로 멈춘다"
    assert not window._unpark_sent and not window._home_move_pending
    assert "차량 오류 301" in window._last_popup[1]


def test_stop_without_a_job_stops_the_unpark_task(window, monkeypatch) -> None:
    _mode(monkeypatch, 0)
    _status(window, state="STOP", hold="SET")
    _parked(window)
    window._request_home()
    window._on_robot_task_state(1)            # 되돌리기 태스크가 돈다
    assert window._robot_busy()
    window.commands.clear()
    window._stop_inspection()
    assert window.commands == ["remote_control_on", "stop"], "작업이 없어도 로봇 태스크를 세운다"
    assert not window._unpark_sent and not window._home_move_pending
    assert not window._home_watch_timer.isActive(), "정지한 홈 이동으로 늦게 E2002 를 내지 않는다"
    window._on_robot_task_state(3)
    window.commands.clear()
    window._request_home()                    # 멈춘 뒤 다시 누르면 다시 되돌린다
    assert window.commands == ["home"]


def test_home_busy_says_the_unpark_waits_for_309(window, monkeypatch) -> None:
    _mode(monkeypatch, 0)
    _status(window, state="STOP", hold="SET")
    _parked(window)
    window._request_home()
    window._on_robot_task_state(1)
    _status(window, state="STOP", hold="RELEASE")      # 그 사이 조작반에서 아웃트리거를 올렸다
    window._request_home()
    text = window.main_screen.activity_label.text()
    assert "차량 고정 확인(309)을 기다리는 중" in text and "아웃트리거 해제 상태입니다" in text


def test_unpark_that_stopped_short_reports_its_own_cause(window, monkeypatch, qtbot) -> None:
    """태스크가 309 를 끝내 못 받고 멈추면(펜던트 「VEHICLE NOT FIXED」) 그 까닭으로 E2002 — 한도가 지난 뒤
    「N초 안에 홈으로 거두지 못했습니다」를 따로 내지 않는다."""
    _mode(monkeypatch, 0)
    _status(window, state="STOP", hold="SET")
    _parked(window)
    said: list[str] = []
    window.main_screen.activity_shown.connect(said.append)
    window._request_home()
    window._on_robot_task_state(1)
    _status(window, state="STOP", hold="RELEASE")
    window._on_robot_task_state(3)                    # 태스크가 홈에 닿기 전에 멈췄다
    qtbot.waitUntil(lambda: "E2002" in window.erut_session.error_codes(), timeout=10000)
    assert not window._home_move_pending and not window._home_watch_timer.isActive()
    failed = [text for text in said if text.startswith("E2002 HOME_FAILED")]
    assert failed and "차량 고정 확인(309)이 없었습니다(아웃트리거 해제 상태입니다" in failed[0], said
    assert not any("초 안에" in text for text in said), "한도 넘김 E2002 를 따로 내지 않는다"
