"""v7 파킹 · 되돌리기 — 도중에 멈춰도 그 자리에서 길을 따라 이어 간다 (2026-12-22).

자세는 펜던트에 저장된 값(2026-12 덤프)이다. 길: 홈 -movej- 뻗기 -movej- 들기 -movel- 받침대.
"""

import pathlib

import pytest
from test_v6_park_scripts import FakeRobot, Halt

SCRIPTS = pathlib.Path(__file__).resolve().parents[3] / "robot_task" / "dusan_task_v7" / "scripts"
HOME = [-2.949, -1.648, -2.664, -1.95, -1.378, -0.001]
TURN = [-2.94904, -1.64798, -2.66401, -1.95001, -1.37799, -0.00099]
REACH = [-3.11771, -1.59139, -2.1866, -2.48416, -3.15644, 0.00678]
LIFT = [-1.90118, -2.16288, -2.10466, -1.9922, -1.92738, 0.01091]
REST = [-1.77256, -2.22469, -2.17828, -1.85658, -1.79914, 0.00732]
TO_REST = [("movej", REACH), ("movej", LIFT), ("movel", REST)]
TO_HOME = [("movel", LIFT), ("movej", REACH), ("movej", HOME)]


def _mid(a, b, t):
    return [x + t * (y - x) for x, y in zip(a, b)]


def _run(name, at, regs=None):
    robot = FakeRobot(at, regs=regs)
    text = (SCRIPTS / f"dus7_{name}.script").read_text(encoding="utf-8")
    code = "\n".join(line for line in text.splitlines() if line.strip() != "end")
    env = robot.env(Home_joint=list(HOME), Park_turn_joint=list(TURN), Park_reach_joint=list(REACH),
                    Park_lift_joint=list(LIFT), Park_rest_joint=list(REST))
    # 가짜 FK 는 관절값을 그대로 내므로 자리 비교(mm)가 관절 비교를 덮지 않게 자리는 늘 멀다고 둔다.
    env["get_actual_tool_flange_pose"] = lambda: [9.0] * 6
    try:
        exec(compile(code, name, "exec"), env)
    except Halt:
        return robot, True
    return robot, False


def _path(robot):
    return [(kind, target) for kind, target, _v in robot.moves]


def test_the_normal_sequence_is_unchanged() -> None:
    robot, halted = _run("park", HOME)
    assert not halted and _path(robot) == TO_REST and robot.reg(360) == [1, 2] and robot.moves[-1][2] == 0.02
    robot, halted = _run("unpark", REST)
    assert not halted and _path(robot) == TO_HOME and robot.reg(360) == [3, 4] and robot.reg(276) == [0, 1]
    assert _run("park", REST)[0].moves == [] and _run("unpark", HOME)[0].moves == []


@pytest.mark.parametrize("t", [0.1, 0.3, 0.5, 0.7, 0.9])
@pytest.mark.parametrize("a, b, park_left, home_left", [
    (HOME, REACH, 3, 1), (REACH, LIFT, 2, 2), (LIFT, REST, 1, 3)])
def test_a_stop_between_poses_continues_along_the_same_segment(a, b, park_left, home_left, t) -> None:
    """첫 동작은 늘 서 있던 구간의 끝 자세다 — 자세를 건너뛰거나 지름길로 가지 않는다."""
    at = _mid(a, b, t)
    robot, halted = _run("park", at)
    assert not halted and robot.reg(360) == [1, 2]
    robot_home, halted = _run("unpark", at)
    assert not halted and robot_home.reg(360) == [3, 4]
    if (a, t) == (LIFT, 0.1):                      # 들기에서 1° 안 — 이미 들기에 선 것으로 본다
        home_left = 2
    assert _path(robot) == TO_REST[-park_left:]
    assert _path(robot_home) == TO_HOME[-home_left:]


def test_a_stop_on_a_pose_does_not_skip_the_next_pose() -> None:
    """뻗기에서 파킹하면 들기를 거치고, 들기에서 홈으로 가면 뻗기를 거친다(예전에는 건너뛰었다)."""
    assert _path(_run("park", REACH)[0]) == TO_REST[1:]
    assert _path(_run("park", LIFT)[0]) == TO_REST[2:]
    assert _path(_run("unpark", LIFT)[0]) == TO_HOME[1:]
    assert _path(_run("unpark", REACH)[0]) == TO_HOME[2:]


def test_a_stop_just_above_the_rest_is_lowered_the_rest_of_the_way() -> None:
    robot, _halted = _run("park", _mid(LIFT, REST, 0.95))
    assert _path(robot) == [("movel", REST)] and robot.reg(360) == [1, 2]


@pytest.mark.parametrize("name", ["park", "unpark"])
def test_an_arm_off_the_path_does_not_move(name) -> None:
    for a, b in ((HOME, REACH), (REACH, LIFT), (LIFT, REST)):
        at = _mid(a, b, 0.5)
        at[1] += 0.08                              # J2 를 4.6° 옮겼다
        robot, halted = _run(name, at)
        assert halted and robot.moves == [] and robot.reg(360) == [] and "OFF THE PARK PATH" in robot.popups[0]


def test_unpark_from_between_poses_still_waits_for_the_vehicle() -> None:
    robot, halted = _run("unpark", _mid(REACH, LIFT, 0.5), regs={266: 1})
    assert not halted and robot.moves
    robot = FakeRobot(_mid(REACH, LIFT, 0.5), regs={266: 1}, fixed_after=10 ** 9)
    text = (SCRIPTS / "dus7_unpark.script").read_text(encoding="utf-8")
    env = robot.env(Home_joint=HOME, Park_turn_joint=TURN, Park_reach_joint=REACH, Park_lift_joint=LIFT,
                    Park_rest_joint=REST, veh_wait_cyc=30)
    with pytest.raises(Halt):
        exec("\n".join(line for line in text.splitlines() if line.strip() != "end"), env)
    assert robot.moves == []


def test_every_point_of_the_path_accepts_both_commands() -> None:
    """홈 ~ 받침대를 1 % 간격으로 — 어디서 멈춰도 파킹 · 홈이 모두 끝까지 가고, 다시 반대로 눌러도 된다."""
    for a, b in ((HOME, REACH), (REACH, LIFT), (LIFT, REST)):
        for step in range(101):
            at = _mid(a, b, step / 100)
            for name, last in (("park", 2), ("unpark", 4)):
                robot, halted = _run(name, at)
                assert not halted and robot.reg(360)[-1:] in ([last], []), (name, a, step, robot.popups)


@pytest.mark.parametrize("stopped", ["park", "unpark"])
@pytest.mark.parametrize("pressed", ["park", "unpark"])
def test_a_stopped_task_accepts_either_command(stopped, pressed) -> None:
    """홈 → 파킹 도중 · 파킹 → 홈 도중에 멈춘 뒤, 파킹은 받침대까지 · 홈은 홈까지 간다(네 경우)."""
    start, goal = (HOME, REST) if stopped == "park" else (REST, HOME)
    points = [start] + [target for _kind, target in _path(_run(stopped, start)[0])]
    assert points[-1] == goal
    for a, b in zip(points, points[1:]):
        for t in (0.02, 0.25, 0.5, 0.75, 0.98):
            robot, halted = _run(pressed, _mid(a, b, t))
            assert not halted, robot.popups
            assert robot.q == pytest.approx(REST if pressed == "park" else HOME, abs=0.02), (a, b, t)
            # 지나는 자세는 정해 둔 순서의 뒷부분이다 — 건너뛰지 않는다.
            order = TO_REST if pressed == "park" else TO_HOME
            assert _path(robot) == order[len(order) - len(robot.moves):]
