"""원통 상단면 태스크가 윗면에 얹힌 채 멈췄으면 「로봇 홈」은 먼저 들어 올린다(2026-12-30)."""

import pytest
from test_arm_park import _node, WALL
from test_home_watch import FakeResponse, HOME

TOP = 'Dusan/dusan_v8/dusan_v8_top.task'
SIDE = 'Dusan/dusan_v8/dusan_v8.task'
LIFT = "movel(pose_trans(get_actual_tool_flange_pose(), [0, {}, 0, 0, 0, 0])"


def _home(joints=WALL, path=TOP, over=None, zero=0, done=0, cleared=False, rise=None):
    node = _node(joints)
    node._last_scan_path, node._top_cleared = path, cleared
    node.robot_modbus.registers[294] = [zero, done]
    if over is not None:
        node.robot_dash.variables['top_over'] = over
    if rise is not None:
        node.robot_dash.variables['top_probe_rise'] = rise
    assert node.cb_move_home(None, FakeResponse()).success
    return node, node.robot_primary.scripts[0]


@pytest.mark.parametrize('state', [
    {'over': 1}, {'over': True}, {'zero': 1}, {'over': 0, 'zero': 1}])
def test_lifts_before_backing_off(state):
    _n, script = _home(**state)
    assert script.index(LIFT.format(0.1)) < script.index('movel(pose_trans(mh_cur')


def test_lift_follows_the_task_drop():
    assert LIFT.format(0.12) in _home(over=1, rise=120)[1]


@pytest.mark.parametrize('state', [
    {'over': 0}, {'over': 0, 'zero': 1, 'done': 1},          # 아직 안 내려갔다 · 스캔을 마쳤다
    {'path': SIDE, 'over': 1, 'zero': 1},                    # 옆면 스캔 — 벽에 붙은 채 올리지 않는다
    {'over': 1, 'cleared': True}])                           # 홈에 갔다가 조그로 나온 자리
def test_no_lift_when_not_resting(state):
    assert '[0, 0.1, 0' not in _home(**state)[1]


def test_leaving_home_outside_the_task_clears_the_mark():
    node, _script = _home(over=1)
    assert not node._top_cleared
    node._last_joint_mrad = [round(q * 1000) for q in HOME]
    node._leaving_home()
    assert node._top_cleared
