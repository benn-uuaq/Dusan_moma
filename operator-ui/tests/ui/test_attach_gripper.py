"""「그리퍼 부착」 (2026-12-24) — 홈일 때만 모재로 보내고, 센서가 닿은 결과를 알린다."""

import pytest
from test_arm_park_interlock import PARKED, window  # noqa: F401 — 같은 창 준비를 쓴다

STOPPED, RUNNING = 3, 1


@pytest.fixture
def ready(window):  # noqa: F811
    """붙일 수 있는 상태 — 로봇 연결 · 홈 · 8축 홀더 · 센서판 · 더미 차량이 서 있음."""
    w = window
    w._robot_link_up = True
    w._on_robot_task_state(STOPPED)
    w._on_robot_at_home(True)
    w._work_area_extra["eoat_type"] = 8.0
    w._nosensor = False
    w.popups = []
    w._popup_refusal = lambda title, text: w.popups.append((title, text))
    w.commands.clear()
    return w


def _press(w) -> None:
    w.cobot_manual_screen.program_buttons["attach_gripper"].click()


@pytest.mark.parametrize("holder", [5, 8])
def test_from_home_the_chosen_holder_is_sent(ready, holder) -> None:
    ready._work_area_extra["eoat_type"] = float(holder)
    _press(ready)
    assert ready.commands == [f"attach_gripper_{holder}"] and ready.popups == []


def test_away_from_home_is_refused_with_a_popup(ready) -> None:
    ready._on_robot_at_home(False)
    _press(ready)
    assert ready.commands == []
    assert ready.popups[0][0] == "그리퍼 부착 거절" and "먼저 「로봇 홈」" in ready.popups[0][1]


def test_on_the_rest_or_on_the_way_home_is_not_home(ready) -> None:
    ready._home_move_pending = True
    _press(ready)
    ready._home_move_pending = False
    ready._on_robot_at_home(False)
    ready._on_arm_park(PARKED)
    _press(ready)
    assert ready.commands == [] and all("먼저 「로봇 홈」" in text for _t, text in ready.popups)
    assert len(ready.popups) == 2


@pytest.mark.parametrize("setup, said", [
    (lambda w: setattr(w, "_robot_link_up", False), "연결"),
    (lambda w: w._on_robot_task_state(RUNNING), "도는 중"),
    (lambda w: setattr(w, "_nosensor", True), "논센서"),
    (lambda w: w._work_area_extra.update(eoat_type=0.0), "노그리퍼"),
    (lambda w: w.lift.move_to(500.0, " mm"), "움직이는 중"),
    (lambda w: w._on_robot_safety_mode(12), "세이프가드"),
])
def test_other_refusals_say_why(ready, setup, said) -> None:
    setup(ready)
    ready.commands.clear()
    _press(ready)
    assert ready.commands == [] and said in ready.popups[-1][1]


def test_real_vehicle_must_be_fixed(ready, monkeypatch) -> None:
    monkeypatch.setattr(type(ready.amr), "active", "vehicle", raising=False)
    monkeypatch.setattr(ready, "_vehicle_unsecured_reason", lambda: "아웃트리거 해제 상태입니다")
    _press(ready)
    assert ready.commands == [] and "아웃트리거" in ready.popups[0][1]


def test_contact_is_told_once_and_old_values_are_ignored(ready) -> None:
    said: list[str] = []
    ready.main_screen.activity_shown.connect(said.append)
    ready._on_attach_state(2)                       # 연결 때 들어온 지난 결과
    assert not any("부착 완료" in text for text in said)
    _press(ready)
    ready._on_attach_state(1)
    ready._on_attach_state(2)
    ready._on_attach_state(2)
    assert sum("부착 완료" in text for text in said) == 1 and ready.popups == []
    assert "로봇 홈" in ready.cobot_manual_screen.activity_label.text()


@pytest.mark.parametrize("state, said", [(3, "닿지 않아"), (4, "출발하기 전부터")])
def test_no_contact_and_a_stuck_sensor_are_popups(ready, state, said) -> None:
    _press(ready)
    ready._on_attach_state(state)
    assert ready.popups[0][0] == "그리퍼 부착 실패" and said in ready.popups[0][1]


def test_node_refusal_is_a_popup(ready) -> None:
    _press(ready)
    ready.ros_status.command_result.emit("attach_gripper_8", False, "[attach_gripper] 로봇이 홈에 있지 않습니다")
    assert ready.popups == [("그리퍼 부착 거절", "[attach_gripper] 로봇이 홈에 있지 않습니다")]
    assert not ready._attach_pending


def test_main_stop_stops_the_robot_while_attaching(ready) -> None:
    _press(ready)
    ready.commands.clear()
    ready._stop_inspection()
    assert "stop" in ready.commands


def test_stop_or_home_drops_the_waiting_result(ready) -> None:
    for name in ("stop", "home"):
        _press(ready)
        ready._robot_command_sent(name)
        assert not ready._attach_pending


def test_locked_in_vehicle_auto_mode(ready) -> None:
    ready.cobot_manual_screen.set_auto_lock(True)
    assert not ready.cobot_manual_screen.program_buttons["attach_gripper"].isEnabled()
    assert ready.cobot_manual_screen.program_buttons["stop"].isEnabled()
