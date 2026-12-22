"""파킹 · 되돌리기 도중 멈춘 뒤 「로봇 홈」 · 「로봇 파킹」이 이어 간다 (2026-12-22)."""

import pytest
from test_arm_park_interlock import _fixed, window  # noqa: F401 — 같은 창 준비를 쓴다

PARKING, PARKED, UNPARKING, READY = 1, 2, 3, 4
RUNNING, PAUSED, STOPPED = 1, 2, 3


def _midway(w, task: int, arm: int = PARKING) -> None:  # noqa: F811
    w._on_robot_task_state(STOPPED)
    w._on_robot_at_home(True)
    _fixed(w)
    w._on_robot_task_state(RUNNING)
    w._on_robot_at_home(False)
    w._on_arm_park(arm)
    w._on_robot_task_state(task)
    w.PARK_STOP_POLL_MS = 10
    w.commands.clear()


@pytest.mark.parametrize("press, command", [("_request_home", "home"), ("_request_rest", "rest")])
@pytest.mark.parametrize("arm", [PARKING, UNPARKING])
def test_paused_park_is_stopped_then_continued(window, qtbot, press, command, arm) -> None:  # noqa: F811
    _midway(window, PAUSED, arm)
    getattr(window, press)()
    assert window.commands == ["remote_control_on", "stop"], "정지가 확인되기 전에는 보내지 않는다"
    qtbot.wait(50)
    assert command not in window.commands
    window._on_robot_task_state(STOPPED)
    qtbot.waitUntil(lambda: command in window.commands, timeout=2000)
    assert window.commands.count(command) == 1


@pytest.mark.parametrize("press, command", [("_request_home", "home"), ("_request_rest", "rest")])
def test_home_and_park_after_a_stop_are_sent_at_once(window, press, command) -> None:  # noqa: F811
    _midway(window, STOPPED)
    getattr(window, press)()
    assert command in window.commands


def test_stop_cancels_the_waiting_home(window, qtbot) -> None:  # noqa: F811
    _midway(window, PAUSED)
    window._request_home()
    window._stop_inspection()
    window._on_robot_task_state(STOPPED)
    qtbot.wait(80)
    assert "home" not in window.commands


def test_a_pause_that_never_stops_is_reported(window, qtbot) -> None:  # noqa: F811
    _midway(window, PAUSED)
    window.PARK_STOP_WAIT_MS = 50
    popups: list = []
    window._popup_refusal = lambda title, text: popups.append((title, text))
    window._request_home()
    qtbot.waitUntil(lambda: bool(popups), timeout=2000)
    assert "정지되지 않았습니다" in popups[0][1] and "home" not in window.commands


def test_running_or_other_paused_tasks_are_still_refused(window) -> None:  # noqa: F811
    _midway(window, RUNNING)
    window._request_home()
    assert window.commands == [], "움직이는 중이면 예전처럼 거절한다"
    _midway(window, PAUSED, arm=READY)             # 받침대 길이 아닌 태스크(스캔 등)
    window._request_home()
    assert window.commands == []


def test_a_paused_job_is_only_continued_by_resume(window, monkeypatch) -> None:  # noqa: F811
    _midway(window, PAUSED)
    monkeypatch.setattr(window, "_job_running", lambda: True)
    window._request_home()
    window._request_rest()
    assert window.commands == []


def test_off_path_refusal_is_shown_as_a_popup(window) -> None:  # noqa: F811
    _midway(window, STOPPED)
    popups: list = []
    window._popup_refusal = lambda title, text: popups.append(title)
    text = "[move_home] 팔이 파킹 경로에서 벗어나 있어 움직이지 않습니다. 펜던트 조그로 「들기」 자세에 옮긴 뒤 다시 누르세요"
    window._request_home()
    window._clear_home_pending_on_failure("home", False, text)
    window._on_rest_command_result("rest", False, text)
    assert popups == ["로봇 홈 거절", "로봇 파킹 거절"]


def test_stop_on_the_park_path_says_how_to_continue(window) -> None:  # noqa: F811
    _midway(window, RUNNING)
    said: list[str] = []
    window.main_screen.activity_shown.connect(said.append)
    window._stop_inspection()
    assert any("멈춘 자리에서 이어 갑니다" in text for text in said)


def test_unpark_stopped_midway_can_be_parked_again(window) -> None:  # noqa: F811
    """홈으로 되돌리다 정지 → 파킹, 다시 정지 → 홈 — 몇 번을 바꿔도 명령이 나간다."""
    _midway(window, STOPPED, UNPARKING)
    for press, command, arm in (("_request_rest", "rest", PARKING), ("_request_home", "home", UNPARKING)) * 2:
        window.commands.clear()
        getattr(window, press)()
        assert command in window.commands
        window._on_robot_task_state(RUNNING)
        window._on_arm_park(arm)
        window._stop_inspection()
        window._on_robot_task_state(STOPPED)


def test_park_is_sent_when_the_arm_stopped_just_above_the_rest(window) -> None:  # noqa: F811
    """3 도 안이라 받침대 위(2)로 보여도 명령은 노드로 간다 — 덜 내려놓았는지는 노드가 가린다."""
    _midway(window, STOPPED, PARKED)
    window._request_rest()
    assert "rest" in window.commands
    window._on_rest_command_result("rest", True, "[move_rest] 팔이 이미 받침대 위에 있습니다.")
    assert not window._rest_sent, "이미 다 내려놓았으면 기다리지 않는다"


@pytest.mark.parametrize("stopped_on_the_way", [False, True])
def test_park_away_from_home_goes_home_first_then_parks(window, qtbot, stopped_on_the_way) -> None:  # noqa: F811
    """스캔 자세(홈으로 오다 멈춘 자리 포함)에서 파킹 — 홈에 선 뒤에만 받침대로 간다."""
    _midway(window, STOPPED, READY)
    if stopped_on_the_way:
        window._request_home()
        window._stop_inspection()
        window._on_robot_task_state(STOPPED)
        window.commands.clear()
    window._request_rest()
    assert window.commands == ["home"]
    qtbot.wait(50)
    assert window.commands == ["home"], "홈에 닿기 전에는 받침대로 가지 않는다"
    window._on_robot_task_state(RUNNING)
    window._on_robot_at_home(True)
    qtbot.wait(50)
    assert window.commands == ["home"], "아직 움직이는 중이면 기다린다"
    window._on_robot_task_state(STOPPED)
    qtbot.waitUntil(lambda: "rest" in window.commands, timeout=2000)
    assert window.commands == ["home", "rest"]


@pytest.mark.parametrize("cancel", [
    lambda w: w._stop_inspection(), lambda w: w._request_home(), lambda w: w._refuse_home("시험"),
    lambda w: w._raise_home_failed("시험"), lambda w: w._robot_command_sent("start_scan_task")])
def test_the_park_after_home_is_dropped(window, qtbot, cancel) -> None:  # noqa: F811
    """정지 · 홈만 다시 누름 · 홈 거절 · 홈 실패 · 다른 동작 — 홈에 닿아도 파킹하지 않는다."""
    _midway(window, STOPPED, READY)
    window._request_rest()
    cancel(window)
    window._on_robot_at_home(True)
    qtbot.wait(80)
    assert "rest" not in window.commands


def test_park_away_from_home_with_the_lift_up_does_not_move(window) -> None:  # noqa: F811
    _midway(window, STOPPED, READY)
    window._lift_at_zero = lambda: False
    window._request_rest()
    assert window.commands == [] and "리프트 0 mm" in window.main_screen.activity_label.text()


def test_the_last_button_pressed_while_paused_wins(window, qtbot) -> None:  # noqa: F811
    _midway(window, PAUSED)
    window._request_home()
    window._request_rest()
    window._on_robot_task_state(STOPPED)
    qtbot.waitUntil(lambda: "rest" in window.commands, timeout=2000)
    qtbot.wait(50)
    assert "home" not in window.commands
