"""팔 받침대(레지스터 360) — 홈 명령은 받침대 길에서 되돌리기 태스크로 간다 (2026-11-26).

받침대 위(③)나 그 길(① 뻗기 · ② 들기)에서 스캔 대기 위치를 거치는 홈 이동을 하면 받침대를
끌고 간다. 그래서 받침대 태스크를 거꾸로 돌리는 dusan_v6_unpark.task 를 불러와 튼다.
회전 자세(Park_turn_joint)는 펜던트에 저장만 해 두고 쓰지 않는다(2026-12-01).
"""

from test_home_watch import FakeParam, FakePrimary, FakeResponse
from test_pose_publishing import make_node

HOME = [0.1, -1.2, 1.5, -0.3, 1.57, 0.0]
TURN = [-1.47, -1.2, 1.5, -0.3, 1.57, 0.0]          # 펜던트에 남은 회전 자세 — 쓰지 않는다
LIFT = [-1.47, -1.4, 1.3, -0.3, 1.57, 0.0]
REACH = [-1.47, -1.0, 1.0, -0.5, 1.57, 0.0]
REST = [-1.47, -0.9, 1.1, -0.6, 1.57, 0.0]
WALL = [0.8, -1.5, -2.7, 1.1, 0.8, -3.1]
UNPARK = "Dusan/dusan_v6/dusan_v6_unpark.task"


class FakeDash:
    """29999 — 변수 읽기와 stop · task -p · play 를 적어 둔다.

    play 를 받으면 태스크 상태(500)를 실행 중(1)으로, stop 이면 멈춤(3)으로 바꾼다(2026-12-03 실행 확인).
    plays_ignored 번째까지의 play 는 받았다고만 하고 태스크를 안 돌린다(현장 — 노드는 처리됨, 로봇은 안 돎).
    """

    def __init__(self, variables, refuse=(), modbus=None, plays_ignored=0,
                 task_status="Task is stopped"):
        self.variables = variables
        self.refuse = refuse
        self.sent = []
        self.last_error = ""
        self.modbus = modbus
        self.plays_ignored = plays_ignored
        self.task_status = task_status

    def get_variable(self, name):
        return self.variables.get(name, "NOT_FOUND")

    def _reply(self, command):
        self.sent.append(command)
        if command in self.refuse:
            return f"Failed to execute: {command}"
        if command == "task -s":
            return self.task_status
        if self.modbus is not None and command == "stop":
            self.modbus.registers[500] = [3]
        if self.modbus is not None and command == "play":
            if self.plays_ignored > 0:
                self.plays_ignored -= 1
            else:
                self.modbus.registers[500] = [1]
        return "OK"

    def robot_remote_control_on(self):
        return self._reply("remoteControl -on")

    def robot_stop(self):
        return self._reply("stop")

    def robot_play(self):
        return self._reply("play")

    def send_command_29999(self, command):
        return self._reply(command)


def _node(joints, arm_park=0, park_poses=True, refuse=()):
    regs = {276: [0], 308: [0], 328: [0], 360: [arm_park], 500: [3]}
    node = make_node(regs, {
        'scale': {'position_per_count': 0.1, 'rotation_per_count': 1.0},
        'read': {'home_flag': {'address': 276, 'count': 1},
                 'arm_park': {'address': 360, 'count': 1},
                 'task_state': {'address': 500, 'count': 1}},
        'write': {'home_flag': {'address': 276, 'count': 1},
                  'arm_park': {'address': 360, 'count': 1},
                  'pose_src': {'address': 308, 'count': 1},
                  'standby_joint': {'address': 310, 'count': 6, 'kind': 'angle'},
                  'home_joint': {'address': 322, 'count': 6, 'kind': 'angle'},
                  'home_src': {'address': 328, 'count': 1}},
    })
    variables = {"Home_joint": HOME, "Standby_joint": WALL, "probe_dist": 100.0,
                 "gripper_target_pose": [-0.7, 0.1, -0.6, 1.5, 0.0, -1.5]}
    if park_poses:
        variables.update({"Park_turn_joint": TURN, "Park_lift_joint": LIFT,
                          "Park_reach_joint": REACH, "Park_rest_joint": REST})
    node.robot_dash = FakeDash(variables, refuse, modbus=node.robot_modbus)
    node.robot_primary = FakePrimary()
    params = {'home_tol_j': 0.02, 'home_leave_tol_j': 0.05, 'home_refresh_s': 60.0,
              'home_near_tol_deg': 3.0, 'unpark_task_path': UNPARK}
    node.get_parameter = lambda name: FakeParam(params[name])
    node._param_str = lambda name, default='': str(params.get(name, default))
    node._last_codes = {'task_state': 3, 'arm_park': arm_park}
    node._last_joint_mrad = [round(q * 1000) for q in joints]
    node._joint_variables = {}
    node.connected = True
    node._HOME_AFTER_STOP_S = 0
    return node


def test_home_on_the_rest_runs_the_unpark_task_instead_of_the_standby_path():
    node = _node(REST, arm_park=2)
    res = node.cb_move_home(None, FakeResponse())
    assert res.success and node.UNPARK_MARK in res.message
    assert node.robot_primary.scripts == [], "스캔 대기 위치를 거치는 30001 홈 프로그램은 안 보낸다"
    assert node.robot_dash.sent == ["remoteControl -on", "stop", f"task -p {UNPARK}", "task -s",
                                    "play"]
    assert node.robot_modbus.writes[0] == (276, 0)


def test_power_cycle_lost_register_still_finds_the_rest_by_joints():
    """360 은 전원을 내리면 0 이 된다 — 관절값이 받침대 자세면 되돌리기로 간다."""
    node = _node(REST, arm_park=0)
    res = node.cb_move_home(None, FakeResponse())
    assert res.success and f"task -p {UNPARK}" in node.robot_dash.sent


def _mid(a, b, t=0.5, off=0.0):
    """두 자세를 잇는 관절 직선 위의 점 — off [rad] 만큼 J2 를 벗어나게 할 수 있다."""
    q = [x + t * (y - x) for x, y in zip(a, b)]
    q[1] += off
    return q


def test_stopped_between_park_poses_resumes_with_the_park_tasks():
    """자세 사이에서 정지했다(2026-12-22) — 길 위면 홈은 되돌리기, 파킹은 파킹 태스크로 이어 간다."""
    for a, b in ((HOME, REACH), (REACH, LIFT), (LIFT, REST)):
        for state in (1, 3, 0):
            node = _node(_mid(a, b), arm_park=state)
            res = node.cb_move_home(None, FakeResponse())
            assert res.success and f"task -p {UNPARK}" in node.robot_dash.sent, res.message
            assert node.robot_primary.scripts == [], "스캔 대기 위치 길로 가지 않는다"
            node = _rest_node(_mid(a, b), arm_park=state)
            res = node.cb_move_rest(None, FakeResponse())
            assert res.success and f"task -p {PARK}" in node.robot_dash.sent, res.message


def test_an_arm_jogged_off_the_park_path_is_refused_with_the_nearest_pose():
    """길에서 벗어났으면 태스크를 틀지 않고 어디로 옮길지 알린다."""
    joints = _mid(HOME, REACH, 0.9, off=-0.2)
    for make, call in ((_node, "cb_move_home"), (_rest_node, "cb_move_rest")):
        node = make(joints, arm_park=1)
        res = getattr(node, call)(None, FakeResponse())
        assert not res.success and node.OFF_PATH_MARK in res.message
        assert "「뻗기」" in res.message and "J2 " in res.message
        assert node.robot_dash.sent == [] and node.robot_primary.scripts == []


#: 실제 저장값처럼 받침대에서 8 도쯤 떨어진 들기 자세 — 받침대 위 판정(3 도)보다 멀다.
LIFT_8DEG = [q + d for q, d in zip(REST, (-0.13, 0.06, 0.07, -0.136, -0.128, 0.0))]


def test_on_the_rest_is_still_judged_within_three_degrees():
    node = _node(_mid(LIFT_8DEG, REST, 0.7), arm_park=1)            # 2.3 도 떠 있다
    node._settle_arm_rest()
    assert node._last_codes['arm_park'] == 2
    node = _node(_mid(LIFT_8DEG, REST, 0.5), arm_park=1)            # 3.9 도
    node._settle_arm_rest()
    assert node._last_codes['arm_park'] == 1


def test_park_lowers_an_arm_that_stopped_just_above_the_rest():
    """3 도 안이라 받침대 위(2)로 보여도, 덜 내려놓았으면 파킹 명령을 받아 마저 내린다. 홈 명령도 된다."""
    joints = _mid(LIFT_8DEG, REST, 0.7)
    node = _rest_node(joints, arm_park=2)
    node.robot_dash.variables["Park_lift_joint"] = LIFT_8DEG
    res = node.cb_move_rest(None, FakeResponse())
    assert res.success and "이미" not in res.message, res.message
    assert f"task -p {PARK}" in node.robot_dash.sent
    node = _node(joints, arm_park=2)
    node.robot_dash.variables["Park_lift_joint"] = LIFT_8DEG
    res = node.cb_move_home(None, FakeResponse())
    assert res.success and f"task -p {UNPARK}" in node.robot_dash.sent


def test_an_arm_that_left_the_rest_is_no_longer_parked():
    node = _node(LIFT_8DEG, arm_park=2)
    node._settle_arm_rest()
    assert node._last_codes['arm_park'] == 3 and (360, 3) in node.robot_modbus.writes


def test_power_lost_between_poses_is_marked_as_on_the_park_path():
    node = _node(_mid(REACH, LIFT), arm_park=0)
    node._settle_arm_rest()
    assert node._last_codes['arm_park'] == 3
    node = _node(WALL, arm_park=0)
    node._settle_arm_rest()
    assert node._last_codes['arm_park'] == 0


def test_home_from_the_wall_keeps_the_standby_path():
    node = _node(WALL, arm_park=4)
    res = node.cb_move_home(None, FakeResponse())
    assert res.success and node.UNPARK_MARK not in res.message
    assert len(node.robot_primary.scripts) == 1 and "movej(mh_sb" in node.robot_primary.scripts[0]
    assert f"task -p {UNPARK}" not in node.robot_dash.sent


def test_untaught_park_poses_do_not_divert_the_home_command():
    node = _node(WALL, arm_park=9, park_poses=False)
    node.cb_move_home(None, FakeResponse())
    assert len(node.robot_primary.scripts) == 1


def test_at_home_a_stale_parked_state_does_not_divert():
    node = _node(HOME, arm_park=2)
    node.cb_move_home(None, FakeResponse())
    assert len(node.robot_primary.scripts) == 1 and "play" not in node.robot_dash.sent


def test_refused_task_load_is_reported():
    node = _node(REST, arm_park=2, refuse=(f"task -p {UNPARK}",))
    res = node.cb_move_home(None, FakeResponse())
    assert not res.success and "task -p" in res.message and "play" not in node.robot_dash.sent


def test_standby_and_gripper_moves_are_refused_on_the_park_path():
    for call in ("cb_move_standby", "cb_move_gripper"):
        node = _node(REST, arm_park=2)
        res = getattr(node, call)(None, FakeResponse())
        assert not res.success and "받침대" in res.message
        assert node.robot_primary.scripts == []


def test_back_home_outside_the_task_settles_the_state_to_ready():
    """펜던트 조그 등으로 홈에 돌아왔다 — 360 을 4(ready)로 맞춘다(홈 명령이 계속 되돌리기로 가지 않게)."""
    node = _node(HOME, arm_park=2)
    node._watch_home()
    assert (360, 4) in node.robot_modbus.writes


def test_ready_or_away_from_home_leaves_the_state_alone():
    node = _node(HOME, arm_park=4)
    node._watch_home()
    assert (360, 4) not in node.robot_modbus.writes
    node = _node(REST, arm_park=2)
    node._watch_home()
    assert not any(addr == 360 for addr, _v in node.robot_modbus.writes)


def test_lost_register_on_the_rest_settles_back_to_parked():
    """컨트롤러를 껐다 켜 360 이 0 — 팔이 받침대 위(Park_rest)에 쉬면 2 로 맞춘다(2026-12-01)."""
    node = _node(REST, arm_park=0)
    node._settle_arm_rest()
    assert (360, 2) in node.robot_modbus.writes and node._last_codes['arm_park'] == 2


def test_settle_to_parked_only_on_the_rest_and_with_the_task_stopped():
    for joints, state, task in ((WALL, 0, 3), (HOME, 4, 3), (REST, 2, 3), (REST, 0, 1)):
        node = _node(joints, arm_park=state)
        node._last_codes['task_state'] = task
        node._settle_arm_rest()
        assert not any(addr == 360 for addr, _v in node.robot_modbus.writes), (joints, state, task)


def test_shipped_map_has_the_arm_park_register():
    from elite_robot_controller import register_map
    registers = register_map.load()
    assert registers.read_entry("arm_park").address == 360
    assert registers.write_entry("arm_park").address == 360


# ---- 받침대 거치(move_rest) — RCS 가 주행 전에 부른다 (2026-11-26) ----------------------
PARK = "Dusan/dusan_v6/dusan_v6_park.task"


def _rest_node(joints, arm_park=4, task_state=3):
    node = _node(joints, arm_park=arm_park)
    params = {'home_tol_j': 0.02, 'home_leave_tol_j': 0.05, 'home_refresh_s': 60.0,
              'home_near_tol_deg': 3.0, 'unpark_task_path': UNPARK, 'park_task_path': PARK}
    node.get_parameter = lambda name: FakeParam(params[name])
    node._param_str = lambda name, default='': str(params.get(name, default))
    node._last_codes['task_state'] = task_state
    return node


def test_rest_from_home_runs_the_park_task():
    node = _rest_node(HOME)
    res = node.cb_move_rest(None, FakeResponse())
    assert res.success and node.PARK_MARK in res.message
    assert node.robot_dash.sent == ["remoteControl -on", "stop", f"task -p {PARK}", "task -s",
                                    "play"]


def test_rest_when_already_on_the_rest_does_nothing():
    node = _rest_node(REST, arm_park=2)
    res = node.cb_move_rest(None, FakeResponse())
    assert res.success and "이미" in res.message and node.robot_dash.sent == []


def test_rest_from_the_wall_or_while_a_task_runs_is_refused():
    node = _rest_node(WALL)
    res = node.cb_move_rest(None, FakeResponse())
    assert not res.success and "홈에서만" in res.message and node.robot_dash.sent == []
    node = _rest_node(HOME, task_state=1)
    res = node.cb_move_rest(None, FakeResponse())
    assert not res.success and node.robot_dash.sent == []


def test_rest_continues_from_a_park_pose():
    node = _rest_node(REACH, arm_park=1)
    res = node.cb_move_rest(None, FakeResponse())
    assert res.success and f"task -p {PARK}" in node.robot_dash.sent


def test_the_unused_turn_pose_is_not_the_park_path():
    """펜던트에 Park_turn_joint 가 남아 있어도 받침대 길로 보지 않는다 — 홈은 대기 위치 길로 간다."""
    node = _node(TURN, arm_park=4)
    res = node.cb_move_home(None, FakeResponse())
    assert res.success and node.UNPARK_MARK not in res.message
    assert f"task -p {UNPARK}" not in node.robot_dash.sent


# ---- 태스크 불러와 틀기 방어 (2026-12-03) ---------------------------------------------
def _fast(node):
    node.TASK_START_DEADLINE_S = 2.0
    node.TASK_RUN_WAIT_S = 0.2
    node.TASK_POLL_S = 0.0
    node._HOME_AFTER_STOP_S = 0
    return node


def test_play_that_does_not_run_is_loaded_and_played_again():
    """노드는 「처리됨」인데 로봇이 안 돈 경우 — 500 이 1 이 안 되면 stop 부터 다시 불러와 튼다."""
    node = _fast(_rest_node(HOME))
    node.robot_dash.plays_ignored = 1
    res = node.cb_move_rest(None, FakeResponse())
    assert res.success and "2번째에 실행 확인" in res.message, res.message
    sent = node.robot_dash.sent
    assert sent.count(f"task -p {PARK}") == 2 and sent.count("play") == 2


def test_a_different_task_reported_by_task_status_is_loaded_again():
    node = _fast(_rest_node(HOME))
    node.robot_dash.task_status = "Task: Dusan/dusan_v6/dusan_v6.task is stopped"
    res = node.cb_move_rest(None, FakeResponse())
    assert not res.success and "dusan_v6_park 가 아닙니다" in res.message
    assert "play" not in node.robot_dash.sent, "다른 태스크가 불려 있으면 play 하지 않는다"
    node = _fast(_rest_node(HOME))
    node.robot_dash.task_status = "Task: Dusan/dusan_v6/dusan_v6_park.task is stopped"
    assert node.cb_move_rest(None, FakeResponse()).success


def test_a_task_that_never_runs_fails_within_the_limit():
    node = _fast(_rest_node(HOME))
    node.robot_dash.plays_ignored = 99
    res = node.cb_move_rest(None, FakeResponse())
    assert not res.success and "태스크가 돌지 않았습니다" in res.message
    assert node.robot_dash.sent.count("play") <= node.TASK_START_TRIES


def test_start_scan_task_loads_plays_and_confirms():
    node = _fast(_rest_node(HOME))
    params = {'scan_task_path': "Dusan/dusan_v6/dusan_v6.task"}
    node._param_str = lambda name, default='': str(params.get(name, default))
    res = node.cb_start_scan_task(None, FakeResponse())
    assert res.success and "실행 확인" in res.message
    assert node.robot_dash.sent == ["remoteControl -on", "stop",
                                    "task -p Dusan/dusan_v6/dusan_v6.task", "task -s", "play"]
