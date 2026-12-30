"""v7 · v8 — 스캔하러 나갈 때 대기 위치의 높이만 이번 구역 시작 높이에 맞춘다 (2026-12-30).

Rig 는 관절 자리에 플랜지 pose 를 그대로 쓰므로 역기구학 · 관절 경로의 모양은 흉내만 낸다.
"""

import pytest
from test_v7_tilted_wall import Rig
from test_v7_tool_y_height import TASK as V7, _local, _pose_inv, _python, pose_trans

TASKS = {7: V7, 8: V7.parent / "dusan_task_v8"}


def _rig(v, rise, *, zone=True, home=True):
    rig = Rig(V7, "scripts", pitch=3, roll=2)
    s = rig.scope
    s.update(start_z_set=zone, home_tol_j=0.02, start_pose=pose_trans(s["gripper_target_pose"], [0, rise, 0, 0, 0, 0]))
    if home:
        rig.at = list(s["Home_joint"])
    rig.joints = []
    movej = s["movej"]
    s["movej"] = lambda q, a, v: (rig.joints.append(list(q)), movej(q, a, v))
    rig.version = v
    return rig


def _leave(rig):
    v = rig.version
    path = TASKS[v] / "scripts" / f"dus{v}_leave_home.script"
    kept = {k: list(rig.scope[k]) for k in ("gripper_target_pose", "Standby_joint", "Home_joint", "start_pose")}
    exec(compile(_python(path.read_text(encoding="utf-8")), "leave_home", "exec"), rig.scope)
    assert {k: rig.scope[k] for k in kept} == kept, "펜던트 변수는 읽기만 한다"


def _in_gripper(rig, pose):
    return pose_trans(_pose_inv(rig.scope["gripper_target_pose"]), pose)


def _expected(rig):
    ref = _in_gripper(rig, rig.scope["Standby_joint"])
    y = _in_gripper(rig, rig.scope["start_pose"])[1]
    return pose_trans(rig.scope["gripper_target_pose"], [ref[0], y, *ref[2:]])


@pytest.mark.parametrize("v", [7, 8])
@pytest.mark.parametrize("rise", [-0.3, -0.05, 0.4, 0.65])
def test_goes_straight_to_the_standby_at_the_zone_height(v, rise):
    rig = _rig(v, rise)
    _leave(rig)
    assert len(rig.moves) == 1 and rig.joints == [rig.at], "홈 → 한 번의 movej"
    assert rig.at == pytest.approx(_expected(rig), abs=1e-6)


@pytest.mark.parametrize("v", [7, 8])
def test_uses_the_taught_standby_without_register_361(v):
    rig = _rig(v, 0.4, zone=False)
    _leave(rig)
    assert rig.joints == [rig.scope["Standby_joint"]]


@pytest.mark.parametrize("v", [7, 8])
@pytest.mark.parametrize("why", ["no_solution", "arm_flipped", "path_into_wall"])
def test_falls_back_to_the_taught_standby(v, why):
    rig = _rig(v, 0.4)
    if why == "no_solution":
        rig.scope["get_inverse_kin_has_solution"] = lambda pose, qnear=None: False
    elif why == "arm_flipped":
        rig.scope["get_inverse_kin"] = lambda pose, qnear=None: [*pose[:4], pose[4] + 2.6, pose[5]]
    else:
        rig.scope["get_forward_kin"] = lambda q: pose_trans(q, [0, 0, 1.0, 0, 0, 0]) \
            if q != rig.scope["Standby_joint"] else list(q)
    _leave(rig)
    assert rig.joints == [rig.scope["Standby_joint"]]
    assert rig.at == pytest.approx(rig.scope["Standby_joint"], abs=1e-9)


@pytest.mark.parametrize("v", [7, 8])
def test_a_path_that_bulges_toward_the_wall_stops_short_and_enters_straight(v):
    rig = _rig(v, 0.4)
    goal = _expected(rig)
    lo, hi = (_in_gripper(rig, p)[1] for p in (rig.scope["Home_joint"], goal))

    asked = []

    def inverse(pose, qnear=None):
        asked.append(list(pose))
        return list(pose)

    def bulging(q):
        """관절 경로 가운데가 도착 깊이보다 4 cm 벽 쪽으로 불룩하다."""
        at = _in_gripper(rig, q)
        if not min(lo, hi) + 1e-4 < at[1] < max(lo, hi) - 1e-4:
            return list(q)
        deeper = _in_gripper(rig, asked[-1])[2] + 0.04
        return pose_trans(rig.scope["gripper_target_pose"], [at[0], at[1], deeper, *at[3:]])

    rig.scope["get_inverse_kin"], rig.scope["get_forward_kin"] = inverse, lambda q: bulging(q) if asked else list(q)
    _leave(rig)
    assert _local(rig.joints[0], goal) == pytest.approx([0, 0, 60], abs=0.01), "6 cm 뒤에서"
    assert len(rig.moves) == 2 and rig.at == pytest.approx(goal, abs=1e-6), "곧게 들어간다"


@pytest.mark.parametrize("v", [7, 8])
def test_restart_away_from_home_aligns_at_the_zone_height(v):
    rig = _rig(v, 0.4, home=False)
    rig.at = pose_trans(rig.wall, [0.1, -0.1, -0.33, 0, 0, 0])
    goal = _expected(rig)
    _leave(rig)
    assert rig.at == pytest.approx(goal, abs=1e-6)
    heights = [_in_gripper(rig, m)[1] for m in rig.moves[-2:]]
    assert heights == pytest.approx([_in_gripper(rig, goal)[1]] * 2, abs=1e-6), "티칭 높이를 들르지 않는다"


@pytest.mark.parametrize("task", ["dusan_task_v7/dusan_v7", "dusan_task_v8/dusan_v8", "dusan_task_v8/dusan_v8_top"])
def test_task_files_carry_the_new_script(task):
    assert "def lh_go_zone" in (V7.parent / f"{task}.task").read_text(encoding="utf-8")
