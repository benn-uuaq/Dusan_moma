"""레지스터 맵 적용, 자세 발행, 쓰기 거부 동작을 검증한다.

로봇 없이 실행할 수 있도록 Modbus 클라이언트와 퍼블리셔를 대체한다.
RobotControlNode.__init__은 세 채널 연결을 요구하므로 우회한다.
"""

import threading
from unittest.mock import patch

from elite_robot_controller import register_map
from elite_robot_controller.robot.robot_control_node import RobotControlNode


class FakeModbus:
    """지정한 시작 주소에만 응답하는 Modbus 대역."""

    def __init__(self, registers=None):
        self.registers = registers or {}
        self.reads = []
        self.writes = []
        self.write_result = True

    def get_all_registers(self, start_address, count):
        self.reads.append((start_address, count))
        return self.registers.get(start_address, [])

    def get_register(self, address):
        self.reads.append((address, 1))
        values = self.registers.get(address)
        return values[0] if values else None

    def set_register(self, address, value):
        self.writes.append((address, value))
        return self.write_result


class FakePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(list(msg.data) if hasattr(msg.data, "__len__") else msg.data)


class FakeLogger:
    def __init__(self):
        self.warnings = []
        self.infos = []

    def warn(self, message):
        self.warnings.append(message)

    def info(self, message):
        self.infos.append(message)

    def error(self, message):
        self.warnings.append(message)


class FakeResponse:
    success = False
    message = ""


def make_node(registers=None, map_data=None):
    node = RobotControlNode.__new__(RobotControlNode)
    node.robot_modbus = FakeModbus(registers)
    node.registers = register_map.RegisterMap(map_data or _default_map())
    node._logger = FakeLogger()
    node.get_logger = lambda: node._logger
    # __init__ 을 건너뛰므로 연결 감시 상태를 직접 채운다.
    node._connect_lock = threading.Lock()
    node._want_connected = True
    node._link_fails = 0
    node._links = dict.fromkeys(RobotControlNode.LINK_NAMES, False)
    node._last_dash_check = 0.0
    node._last_partial_retry = 0.0
    node.pub_link_detail = FakePublisher()
    return node


def _default_map():
    return {
        "scale": {"position_per_count": 0.1, "rotation_per_count": 1.0},
        "read": {
            "robot_mode": {"address": 66, "count": 1},
            "tcp_absolute": {"address": 384, "count": 6},
            "tcp_zero_relative": {"address": 280, "count": 6},
            "joint_position": {"address": None, "count": 6},
        },
        "write": {
            "linear_speed": {"address": 300, "count": 1},
            "save_home_pose": {"address": None, "count": 1},
        },
    }


def test_shipped_register_map_matches_known_addresses():
    """패키지에 담긴 설정 파일이 확인된 주소를 그대로 갖고 있어야 한다."""
    registers = register_map.load()

    assert registers.read_entry("tcp_absolute").address == 384
    assert registers.read_entry("tcp_absolute").count == 6
    assert registers.read_entry("tcp_zero_relative").address == 280
    assert registers.read_entry("robot_mode").address == 66
    assert registers.read_entry("control_method").address == 71
    assert registers.read_entry("operation_mode").address == 72
    assert registers.read_entry("joint_position").address == 73
    # 쓰기 주소는 로봇 태스크가 읽는 범용 레지스터 대역에 있어야 한다.
    for name in ("linear_speed", "speed_ratio", "home_joint", "standby_joint",
                 "start_pose", "home_src", "pose_src"):
        entry = registers.write_entry(name)
        assert entry.available, f"{name} 주소가 비어 있습니다"
        assert 256 <= entry.address <= 383, f"{name}이 범용 대역 밖입니다"
    # 2026-10-16: 310~315 는 스캔 대기 위치(예전의 홈), 홈은 322~327 + 328.
    assert registers.write_entry("standby_joint").address == 310
    assert registers.write_entry("home_joint").address == 322
    assert registers.write_entry("home_src").address == 328
    for name in ("home_joint", "standby_joint"):
        assert registers.write_entry(name).count == 6
        assert registers.write_entry(name).kind == "angle"


def test_joint_angles_use_rotation_scale_for_every_axis():
    """관절 각도는 6축 모두 mrad이므로 위치 환산을 적용하면 안 된다."""
    registers = register_map.load()
    entry = registers.read_entry("joint_position")

    assert entry.kind == "angle"
    assert registers.scales_for(entry) == [1.0] * 6
    # 자세는 앞 3개만 위치 환산을 받는다.
    pose = registers.read_entry("tcp_absolute")
    assert registers.scales_for(pose) == [0.1, 0.1, 0.1, 1.0, 1.0, 1.0]


def test_angle_entry_is_published_without_position_scaling():
    node = make_node(
        {73: [207, -1466, -1875, -1371, 1570, 207]},
        {
            "scale": {"position_per_count": 0.1, "rotation_per_count": 1.0},
            "read": {"joint_position": {"address": 73, "count": 6, "kind": "angle"}},
            "write": {},
        },
    )
    publisher = FakePublisher()

    node.publish_pose("joint_position", publisher)

    assert publisher.messages[0] == [207.0, -1466.0, -1875.0, -1371.0, 1570.0, 207.0]


def test_pose_uses_addresses_from_map():
    node = make_node({384: [0] * 6, 280: [0] * 6})
    absolute, zero = FakePublisher(), FakePublisher()

    node.publish_pose("tcp_absolute", absolute)
    node.publish_pose("tcp_zero_relative", zero)

    assert node.robot_modbus.reads == [(384, 6), (280, 6)]
    assert len(absolute.messages) == 1
    assert len(zero.messages) == 1


def test_position_and_rotation_scaling():
    """위치는 0.1 mm 단위, 회전은 1 mrad 단위로 환산한다."""
    node = make_node({384: [1205, -3400, 5000, 1571, 0, -3141]})
    publisher = FakePublisher()

    node.publish_pose("tcp_absolute", publisher)

    assert publisher.messages[0] == [120.5, -340.0, 500.0, 1571.0, 0.0, -3141.0]


def test_short_or_missing_response_is_not_published():
    """레지스터를 다 읽지 못하면 잘못된 자세를 발행하지 않는다."""
    node = make_node({384: [1, 2, 3]})
    publisher = FakePublisher()

    node.publish_pose("tcp_absolute", publisher)
    node.publish_pose("tcp_zero_relative", publisher)

    assert publisher.messages == []


def test_entry_without_address_is_never_read():
    """주소가 없는 항목은 Modbus 요청 자체를 하지 않는다."""
    node = make_node()
    publisher = FakePublisher()

    node.publish_pose("joint_position", publisher)

    assert node.robot_modbus.reads == []
    assert publisher.messages == []


def test_write_is_rejected_when_address_is_unset():
    """주소 미정 항목은 쓰기를 시도하지 않는다. 엉뚱한 레지스터를 건드리면 위험하다."""
    node = make_node()

    success, message = node.write_register("save_home_pose", 1)

    assert success is False
    assert "주소가 설정되지 않았습니다" in message
    assert node.robot_modbus.writes == []


def test_write_uses_address_from_map():
    node = make_node()

    success, message = node.write_register("linear_speed", 150)

    assert success is True
    assert node.robot_modbus.writes == [(300, 150)]
    assert "300" in message


def test_write_failure_is_reported():
    node = make_node()
    node.robot_modbus.write_result = False

    success, _ = node.write_register("linear_speed", 150)

    assert success is False


def test_pose_write_fills_every_register():
    """자세 저장은 6개 레지스터를 한 번에 채운다."""
    node = make_node(map_data={
        "scale": {"position_per_count": 0.1, "rotation_per_count": 1.0},
        "read": {},
        "write": {
            "home_joint": {"address": 310, "count": 6, "kind": "angle"},
            "pose_src": {"address": 308, "count": 1},
        },
    })

    success, _ = node.write_pose("home_joint", [207.0, -1466.0, -1875.0, -1371.0, 1570.0, 207.0])

    assert success is True
    assert node.robot_modbus.writes == [
        (310, 207), (311, -1466), (312, -1875), (313, -1371), (314, 1570), (315, 207)
    ]


def test_pose_write_rejects_wrong_length():
    """성분이 모자라면 절반만 쓰지 않는다."""
    node = make_node()
    node.registers = register_map.RegisterMap({
        "scale": {}, "read": {},
        "write": {"home_joint": {"address": 310, "count": 6, "kind": "angle"}},
    })

    success, message = node.write_pose("home_joint", [1.0, 2.0])

    assert success is False
    assert "6개가 아닙니다" in message
    assert node.robot_modbus.writes == []


def test_jog_code_maps_axis_and_direction():
    """부호가 방향, 절댓값이 축 번호다. 범위를 벗어나면 움직이지 않는다."""
    node = make_node()

    assert node._jog_vector(1) == [1.0, 0, 0, 0, 0, 0]
    assert node._jog_vector(-6) == [0, 0, 0, 0, 0, -1.0]
    assert node._jog_vector(7) is None
    assert node._jog_vector(0) is None


class FakeChannel:
    """연결/해제만 흉내 내는 통신 채널."""

    def __init__(self, ok=True):
        self.ok = ok
        self.opened = 0
        self.closed = 0
        self.last_error = ""

    def connect(self):
        self.opened += 1
        return self.ok

    def disconnect(self):
        self.closed += 1

    # 채널 감시(2026-11-24) — 붙어 있으면 살아 있다.
    @property
    def alive(self):
        return self.ok

    def check_alive(self):
        return self.ok

    def reconnect(self):
        return self.connect()


def make_connectable_node(dash_ok=True, primary_ok=True, modbus_ok=True):
    node = make_node()
    node.robot_ip = "10.0.0.9"
    node.robot_dash = FakeChannel(dash_ok)
    node.robot_primary = FakeChannel(primary_ok)
    node.robot_modbus_channel = FakeChannel(modbus_ok)
    node.robot_dash.connect_29999 = node.robot_dash.connect
    node.robot_dash.disconnect_29999 = node.robot_dash.disconnect
    node.robot_primary.connect_30001 = node.robot_primary.connect
    node.robot_primary.disconnect_30001 = node.robot_primary.disconnect
    modbus = node.robot_modbus
    modbus.connect = node.robot_modbus_channel.connect
    modbus.disconnect = node.robot_modbus_channel.disconnect
    node.connected = False
    node.pub_connected = FakePublisher()
    return node


def test_connect_requires_all_three_channels():
    """한 채널이라도 실패하면 연결로 보지 않는다."""
    node = make_connectable_node(modbus_ok=False)

    assert node.connect_all_servers() is False
    assert node.connected is False

    node = make_connectable_node()
    assert node.connect_all_servers() is True
    assert node.connected is True


def test_connect_service_reports_result():
    node = make_connectable_node(dash_ok=False)
    response = node.cb_connect(None, FakeResponse())

    assert response.success is False
    assert "10.0.0.9" in response.message


def test_disconnect_closes_every_channel():
    """한 채널 정리에 실패해도 나머지는 정리한다."""
    node = make_connectable_node()
    node.connect_all_servers()

    def boom():
        raise RuntimeError("소켓 오류")

    node.robot_dash.disconnect_29999 = boom
    node.cb_disconnect(None, FakeResponse())

    assert node.connected is False
    assert node.robot_primary.closed == 1
    assert node.robot_modbus_channel.closed == 1


def test_loop_does_not_touch_modbus_before_connect():
    """연결 전에 소켓을 건드리면 예외가 난다. 읽기를 건너뛰어야 한다."""
    node = make_connectable_node()
    node.pub_robot_mode = FakePublisher()

    node.update_robot_loop()

    assert node.robot_modbus.reads == []
    assert node.pub_connected.messages == [False]


class FakeParameter:
    def __init__(self, value):
        self.value = value


def make_jog_node(ratio=100):
    node = make_connectable_node()
    node.connected = True
    node.speed_ratio = ratio
    params = {
        'jog_joint_speed_max': 0.50,
        'jog_tcp_speed_max': 0.10,
        'jog_tcp_rot_speed_max': 0.50,
        'jog_accel_max': 1.00,
        'jog_tcp_accel_max': 0.40,
        'jog_hold_time': 0.5,
    }
    node.get_parameter = lambda name: FakeParameter(params[name])
    node.sent = []
    node.robot_primary.send_script = lambda s: node.sent.append(s) or True
    node.robot_dash.robot_stop = lambda: node.sent.append("STOP")
    return node


def test_jog_speed_follows_speed_ratio():
    """조그 속도는 레지스터 307 의 비율만큼 줄어든다."""
    full = make_jog_node(100)
    full.cb_jog_joint(FakeMessageInt(1))
    assert "speedj" in full.sent[0]
    assert "0.5" in full.sent[0]

    slow = make_jog_node(20)
    slow.cb_jog_joint(FakeMessageInt(1))
    # 20 % 이면 0.5 rad/s 의 1/5, 가속도도 같은 비율로 줄어든다.
    assert slow.sent[0] == "speedj([0.1, 0.0, 0.0, 0.0, 0.0, 0.0], 0.2, 0.5)"


def test_jog_command_carries_hold_time():
    """유지 시간(t)을 짧게 주어 명령이 끊기면 로봇이 스스로 서게 한다."""
    node = make_jog_node()
    node.cb_jog_joint(FakeMessageInt(1))

    # 마지막 인자가 jog_hold_time 이다. 길게 주면 정지 명령이 실패했을 때
    # 그 시간만큼 계속 움직인다.
    assert node.sent[0].endswith(", 0.5)")


def test_jog_values_have_no_float_noise():
    """스크립트 문자열로 나가므로 부동소수 잡음이 없어야 한다."""
    node = make_jog_node(20)
    node.cb_jog_tcp(FakeMessageInt(3))

    assert node.sent[0] == "speedl([0.0, 0.0, 0.02, 0.0, 0.0, 0.0], 0.08, 0.5)"


def test_jog_tcp_uses_separate_linear_and_angular_speeds():
    """직선과 회전은 단위가 다르므로 따로 곱한다."""
    node = make_jog_node(50)
    node.cb_jog_tcp(FakeMessageInt(1))     # X+
    node.cb_jog_tcp(FakeMessageInt(4))     # RX+

    assert node.sent[0] == "speedl([0.05, 0.0, 0.0, 0.0, 0.0, 0.0], 0.2, 0.5)"
    assert node.sent[1] == "speedl([0.0, 0.0, 0.0, 0.25, 0.0, 0.0], 0.2, 0.5)"


def test_jog_stop_uses_dashboard_stop():
    """멈출 때는 감속 없이 서도록 29999 stop 을 쓴다."""
    node = make_jog_node()
    node.cb_jog_joint(FakeMessageInt(0))
    node.cb_jog_tcp(FakeMessageInt(0))

    assert node.sent == ["STOP", "STOP"]


class FakeMessageInt:
    def __init__(self, data):
        self.data = data


def test_connected_status_is_republished_every_cycle():
    """상태가 바뀌지 않아도 매 주기 발행해야 늦게 구독해도 값을 받는다."""
    node = make_connectable_node()
    node.connect_all_servers()
    node.pub_robot_mode = FakePublisher()
    node.pub_control_method = FakePublisher()
    node.pub_op_mode = FakePublisher()
    node.pub_tcp_pose = FakePublisher()
    node.pub_tcp_pose_zero = FakePublisher()
    node.pub_joint_position = FakePublisher()
    node.pub_scan_state = FakePublisher()
    node.pub_task_state = FakePublisher()
    node.pub_home_flag = FakePublisher()
    node.pub_speed_scale = FakePublisher()
    node.pub_digital_in = FakePublisher()
    node.pub_digital_out = FakePublisher()
    node.pub_probe_result = FakePublisher()
    node.pub_probe_poses = FakePublisher()
    node.pub_scan_arc = FakePublisher()
    node.pub_alarm = FakePublisher()
    node.alarm_mgr = type("M", (), {"process": lambda self, a: False})()
    node.robot_primary.get_data = lambda: None
    node.robot_primary.alarm_queue = type("Q", (), {"empty": lambda self: True})()

    node.update_robot_loop()
    node.update_robot_loop()

    assert node.pub_connected.messages == [True, True, True]  # connect() 1회 + loop 2회


def test_work_area_register_is_raw_mm():
    """work_area는 0.1mm 아니라 정수 mm 그대로 저장된다."""
    registers = register_map.load()
    entry = registers.write_entry("work_area")

    assert entry.address == 256
    # 256~264: 호 길이, 높이, 스캐너 높이, 겹침, 반지름, 두께, EOAT 가로/세로, EOAT 종류.
    assert entry.count == 9
    assert entry.kind == "raw"
    assert registers.scales_for(entry) == [1.0] * 9
    assert registers.write_entry("param_src").address == 266


def test_work_area_write_sets_param_src_flag():
    """작업 영역을 쓰면 256~259와 param_src(266)=1이 함께 나가야 한다."""
    node = make_node(map_data={
        "scale": {"position_per_count": 0.1, "rotation_per_count": 1.0},
        "read": {},
        "write": {
            "work_area": {"address": 256, "count": 4, "kind": "raw"},
            "param_src": {"address": 266, "count": 1},
        },
    })

    node._write_pose_topic(
        "work_area", FakeMessageList([600.0, 800.0, 150.0, 20.0]), flag_name="param_src"
    )

    assert node.robot_modbus.writes == [
        (256, 600), (257, 800), (258, 150), (259, 20), (266, 1),
    ]


def test_work_area_write_skipped_without_param_src_address():
    """주소 없는 플래그 레지스터는 값만 쓰고 플래그는 세우지 않는다."""
    node = make_node(map_data={
        "scale": {"position_per_count": 0.1, "rotation_per_count": 1.0},
        "read": {},
        "write": {"work_area": {"address": 256, "count": 4, "kind": "raw"}},
    })

    node._write_pose_topic(
        "work_area", FakeMessageList([600.0, 800.0, 150.0, 20.0]), flag_name="param_src"
    )

    assert node.robot_modbus.writes == [(256, 600), (257, 800), (258, 150), (259, 20)]
    assert node.get_logger().warnings


class FakeMessageList:
    def __init__(self, data):
        self.data = data


def test_connect_rebuilds_channels_when_ip_changes():
    """운영 UI가 robot_ip 파라미터를 바꾸면 그 주소로 다시 붙어야 한다.

    예전에는 노드를 띄울 때 읽은 주소로 만든 소켓을 계속 써서, UI에서
    IP를 아무리 고쳐도 옛 주소로만 붙었다(화면 표시와 실제 연결이 어긋남).
    """
    node = make_connectable_node()
    node.robot_ip = "10.0.0.9"
    built = []

    class _Chan:
        def __init__(self, *args):
            built.append(args)

        def connect(self):
            return True

        connect_29999 = connect_30001 = connect

        def disconnect(self):
            return True

        disconnect_29999 = disconnect_30001 = disconnect

    with patch.multiple(
        "elite_robot_controller.robot.robot_control_node",
        Robot_29999=_Chan, Robot_30001=_Chan, Robot_modbus=_Chan,
    ):
        node.connect_all_servers("192.168.1.101")

    assert node.robot_ip == "192.168.1.101"
    assert built, "새 주소로 채널을 다시 만들지 않았다"
    assert all(args[0] == "192.168.1.101" for args in built)


def test_connect_keeps_channels_when_ip_is_unchanged():
    """같은 주소면 굳이 소켓을 새로 만들지 않는다(불필요한 끊김 방지)."""
    node = make_connectable_node()
    node.robot_ip = "10.0.0.9"
    dash_before = node.robot_dash

    assert node.connect_all_servers("10.0.0.9") is True
    assert node.robot_dash is dash_before


# ---- 연결 감시: 끊김 감지와 자동 재연결 ---------------------------------------------
def _linked_node(fail_reads):
    """연결된 노드. fail_reads 가 True 면 Modbus 읽기가 None 을 돌려준다(로봇 응답 없음)."""
    node = make_connectable_node()
    assert node.connect_all_servers() is True
    for name in ("pub_robot_mode", "pub_control_method", "pub_op_mode", "pub_tcp_pose",
                 "pub_tcp_pose_zero", "pub_joint_position", "pub_scan_state", "pub_task_state",
                 "pub_home_flag", "pub_arm_park", "pub_attach_state", "pub_speed_scale",
                 "pub_digital_in",
                 "pub_safety_stop", "pub_safety_mode", "pub_config_digital_in",
                 "pub_digital_out", "pub_probe_result", "pub_probe_poses",
                 "pub_scan_arc", "pub_scan_segment", "pub_alarm"):
        setattr(node, name, FakePublisher())
    node.alarm_mgr = type("M", (), {"process": lambda self, a: False})()
    node.robot_primary.get_data = lambda: None
    node.robot_primary.alarm_queue = type("Q", (), {"empty": lambda self: True})()
    node.robot_modbus.get_register = (lambda address: None) if fail_reads else (lambda address: 5)
    return node


def test_link_is_dropped_after_consecutive_read_failures():
    """로봇이 응답을 안 하면 '연결됨'을 계속 내보내지 않고 끊김으로 바꾼다."""
    node = _linked_node(fail_reads=True)
    for _ in range(node.LINK_FAIL_LIMIT - 1):
        node.update_robot_loop()
    assert node.connected is True, "한두 번 실패로는 끊지 않는다"
    node.update_robot_loop()
    assert node.connected is False
    assert node.pub_connected.messages[-1] is False
    assert node._want_connected is True, "운영자가 끊은 게 아니므로 다시 붙는다"


def test_a_good_read_resets_the_failure_count():
    node = _linked_node(fail_reads=True)
    node.update_robot_loop()
    node.update_robot_loop()
    node.robot_modbus.get_register = lambda address: 5
    node.update_robot_loop()
    assert node._link_fails == 0 and node.connected is True


def test_auto_reconnect_only_when_the_operator_wants_it():
    node = _linked_node(fail_reads=True)
    for _ in range(node.LINK_FAIL_LIMIT):
        node.update_robot_loop()
    assert node.connected is False
    assert node._try_reconnect() is True and node.connected is True

    res = type("R", (), {})()
    node.cb_disconnect(None, res)
    assert node._want_connected is False and node.connected is False
    assert node._try_reconnect() is False and node.connected is False, "연결 해제 뒤에는 안 붙는다"
    node.cb_connect(None, res)
    assert node._want_connected is True and node.connected is True


def test_controller_speed_ratio_does_not_overwrite_the_scan_ratio():
    """전체 속도 비율은 29999 로만 — 307(스캔 속도)은 쓰지 않는다(2026-11-11).

    예전에는 307 도 같이 써서 ERUT 스캔 속도가 속도 바 · 재연결 복원에 덮였다.
    """
    node = _linked_node(fail_reads=False)
    writes, dash = [], []
    node.write_register = lambda name, value: writes.append((name, value)) or (True, "")
    node.robot_dash.robot_set_speed = lambda percent: dash.append(percent) or "ok"
    msg = type("M", (), {"data": 70})()

    node.cb_speed_ratio(msg)

    assert dash == [70] and node.speed_ratio == 70
    assert writes == []


def test_scan_speed_ratio_writes_307_without_touching_the_controller_ratio():
    """ERUT 스캔 속도는 307 에만 — 29999 speed -v(전체 비율)는 보내지 않는다(2026-11-04)."""
    node = _linked_node(fail_reads=False)
    writes, dash = [], []
    node.write_register = lambda name, value: writes.append((name, value)) or (True, "")
    node.robot_dash.robot_set_speed = lambda percent: dash.append(percent)
    msg = type("M", (), {"data": 150})()

    node.cb_scan_speed_ratio(msg)

    assert writes == [("scan_speed_ratio", 100)] and dash == []
    # 주소는 소스의 주소표로 본다 — 노드는 설치본(colcon build 산출물)을 읽는다.
    import os
    from elite_robot_controller import register_map
    source = os.path.join(os.path.dirname(__file__), "..", "config", "modbus_registers.json")
    assert register_map.load(source).write_entry("scan_speed_ratio").address == 307


def test_scan_pitch_goes_to_356_and_357_as_tenths_of_a_mm():
    """ERUT 좌·우 끝 이동높이(if-0.12) — 0.1 mm 두 개를 356 · 357 에. 플래그는 work_area 가."""
    import os
    source = os.path.join(os.path.dirname(__file__), "..", "config", "modbus_registers.json")
    entry = register_map.load(source).write_entry("scan_pitch")
    assert (entry.address, entry.count, entry.kind) == (356, 2, "raw")

    node = make_node(map_data={
        "scale": {"position_per_count": 0.1, "rotation_per_count": 1.0},
        "read": {},
        "write": {"scan_pitch": {"address": 356, "count": 2, "kind": "raw"},
                  "param_src": {"address": 266, "count": 1}},
    })
    node.cb_scan_pitch(FakeMessageList([0.0, 400.0]))
    assert node.robot_modbus.writes == [(356, 0), (357, 400)]


def test_scan_lines_go_to_367_and_the_count_is_written_last():
    """ERUT 스캔 줄 목록(if-0.21) — 366 을 0 으로 지우고 높이 15 칸, 마지막에 줄 수. 빈 목록은 0 만."""
    import os
    source = os.path.join(os.path.dirname(__file__), "..", "config", "modbus_registers.json")
    registers = register_map.load(source)
    count, heights = registers.write_entry("scan_line_count"), registers.write_entry("scan_lines")
    assert (count.address, heights.address, heights.count, heights.kind) == (366, 367, 15, "raw")

    node = make_node(map_data={
        "scale": {"position_per_count": 0.1, "rotation_per_count": 1.0},
        "read": {},
        "write": {"scan_line_count": {"address": 366, "count": 1},
                  "scan_lines": {"address": 367, "count": 15, "kind": "raw"}},
    })
    node.cb_scan_lines(FakeMessageList([0.0, 170.0, 333.0]))
    assert node.robot_modbus.writes == (
        [(366, 0), (367, 0), (368, 170), (369, 333)]
        + [(a, 0) for a in range(370, 382)] + [(366, 3)])

    node.robot_modbus.writes.clear()
    node.cb_scan_lines(FakeMessageList([]))
    assert node.robot_modbus.writes == [(366, 0)]

    failed = []
    node._write_failed = failed.append
    node.robot_modbus.writes.clear()
    node.cb_scan_lines(FakeMessageList([float(k) for k in range(16)]))
    assert node.robot_modbus.writes == [(366, 0)] and "15" in failed[0], "자리보다 길면 쓰지 않는다"


def test_scan_z_offset_goes_to_358_in_mm_and_never_below_zero():
    """리프트 대신 팔을 들어 스캔할 높이(2026-11-09) — mm 그대로 358 에. 음수는 0."""
    import os
    source = os.path.join(os.path.dirname(__file__), "..", "config", "modbus_registers.json")
    assert register_map.load(source).write_entry("scan_z_offset").address == 358

    node = make_node(map_data={
        "scale": {"position_per_count": 0.1, "rotation_per_count": 1.0},
        "read": {},
        "write": {"scan_z_offset": {"address": 358, "count": 1}},
    })
    Msg = type("Int32", (), {"__init__": lambda self, data=0: setattr(self, "data", data)})
    node.cb_scan_z_offset(Msg(800))
    node.cb_scan_z_offset(Msg(-5))
    assert node.robot_modbus.writes == [(358, 800), (358, 0)]


def test_scan_y_base_goes_to_359_in_mm_and_is_clamped():
    """이번 구역 아래 끝 높이(모재 아래 끝에서, 2026-11-23) — mm 그대로 359 에. 음수 0, 위 32000."""
    import os
    source = os.path.join(os.path.dirname(__file__), "..", "config", "modbus_registers.json")
    assert register_map.load(source).write_entry("scan_y_base").address == 359

    node = make_node(map_data={
        "scale": {"position_per_count": 0.1, "rotation_per_count": 1.0},
        "read": {},
        "write": {"scan_y_base": {"address": 359, "count": 1}},
    })
    Msg = type("Int32", (), {"__init__": lambda self, data=0: setattr(self, "data", data)})
    node.cb_scan_y_base(Msg(1100))
    node.cb_scan_y_base(Msg(-5))
    node.cb_scan_y_base(Msg(99999))
    assert node.robot_modbus.writes == [(359, 1100), (359, 0), (359, 32000)]


def test_start_z_goes_to_361_signed_with_the_use_flag_on_362():
    """v7 접근 시작 높이(툴 플랜지 Z, 0.1 mm, 음수 가능) → 361, 362 = 1. 범위 밖은 쓰지 않는다(2026-12-08)."""
    import os
    source = os.path.join(os.path.dirname(__file__), "..", "config", "modbus_registers.json")
    entry = register_map.load(source).write_entry("start_z")
    assert (entry.address, entry.count) == (361, 2)

    node = make_node(map_data={
        "scale": {"position_per_count": 0.1, "rotation_per_count": 1.0},
        "read": {},
        "write": {"start_z": {"address": 361, "count": 2, "kind": "raw"}},
    })
    Msg = type("Int32", (), {"__init__": lambda self, data=0: setattr(self, "data", data)})
    node.cb_start_z(Msg(-1500))
    node.cb_start_z(Msg(40000))
    assert node.robot_modbus.writes == [(361, -1500), (362, 1)]


# ---- 쓰기 실패와 「아직 안 읽힘」을 가른다 (2026-12-22) ----------------------------

AREA_MAP = {
    "scale": {"position_per_count": 0.1, "rotation_per_count": 1.0},
    "read": {},
    "write": {
        "work_area": {"address": 256, "count": 3, "kind": "raw"},
        "param_src": {"address": 266, "count": 1},
        "scan_go": {"address": 267, "count": 1},
    },
}


class LateModbus(FakeModbus):
    """쓰기는 받지만 태스크가 돌기 전에는 되읽기에 옛 값이 보이는 로봇."""

    confirmed = False

    def set_register(self, address, value):
        self.writes.append((address, value))
        return True


class Area:
    data = [400.0, 600.0, 30.0]


def _late_node():
    node = make_node(map_data=AREA_MAP)
    node.robot_modbus = LateModbus()
    node._links["modbus"] = True
    node.pub_write_fault = FakePublisher()
    return node


def test_an_unread_value_does_not_stop_the_rest_of_the_block():
    node = _late_node()
    node.cb_work_area(Area)
    assert node.robot_modbus.writes == [(256, 400), (257, 600), (258, 30), (266, 1)]
    assert node._logger.warnings == [] and node.pub_write_fault.messages == []


def _run_task(node, registers):
    node.robot_modbus.registers = registers
    node._last_codes = {"task_state": 1}
    with patch("elite_robot_controller.robot.robot_control_node.time") as clock:
        clock.monotonic.return_value = 100.0
        node._check_unconfirmed()
        assert node.pub_write_fault.messages == []
        clock.monotonic.return_value = 103.0
        node._check_unconfirmed()
        node._check_unconfirmed()


def test_values_seen_once_the_task_runs_are_fine():
    node = _late_node()
    node.cb_work_area(Area)
    _run_task(node, {256: [400], 257: [600], 258: [30], 266: [1]})
    assert node.pub_write_fault.messages == [] and node._unconfirmed == {}


def test_a_value_still_wrong_while_the_task_runs_is_reported_once():
    node = _late_node()
    node.cb_work_area(Area)
    _run_task(node, {256: [1110], 257: [600], 258: [30], 266: [1]})
    assert len(node.pub_write_fault.messages) == 1
    text = "".join(node.pub_write_fault.messages[0])
    assert "256(work_area) 보낸 값 400 · 로봇 값 1110" in text


def test_registers_the_task_clears_itself_are_not_checked():
    node = _late_node()
    node.write_register("scan_go", 1)
    assert node._unconfirmed == {}


def test_a_refused_write_is_reported_only_while_connected():
    node = make_node(map_data=AREA_MAP)
    node.pub_write_fault = FakePublisher()
    node._logger.debug = node._logger.info
    node.robot_modbus.write_result = False
    node.cb_work_area(Area)
    assert node.pub_write_fault.messages == [] and node._logger.warnings == []
    node._links["modbus"] = True
    node.robot_modbus.get_register = lambda address: None
    node.cb_work_area(Area)
    assert node.pub_write_fault.messages == [], "막 끊긴 순간 — 읽기도 안 된다"
    node.robot_modbus.get_register = lambda address: 3
    node.cb_work_area(Area)
    assert len(node.pub_write_fault.messages) == 1
    assert node.robot_modbus.writes == [(256, 400)] * 3, "거절되면 플래그를 세우지 않는다"


def test_the_alive_signal_is_passed_on_without_alarms():
    node = make_node(map_data={"scale": AREA_MAP["scale"], "read": {},
                               "write": {"rcs_alive": {"address": 364, "count": 1}}})
    node.pub_write_fault = FakePublisher()
    node._links["modbus"] = True
    node.cb_rcs_alive(type("Msg", (), {"data": 7}))
    node.robot_modbus.write_result = False
    node.cb_rcs_alive(type("Msg", (), {"data": 8}))
    assert node.robot_modbus.writes == [(364, 7), (364, 8)]
    assert node.pub_write_fault.messages == [] and node._logger.warnings == []


class FakeClient:
    def __init__(self, accept, shown):
        self.accept, self.shown, self.calls = accept, shown, 0

    def write_single_register(self, address, value):
        self.calls += 1
        return self.accept

    def read_holding_registers(self, address, count):
        return [self.shown]


def test_driver_tells_acceptance_from_read_back():
    from elite_robot_controller.robot.robot_driver import Robot_modbus

    modbus = Robot_modbus("127.0.0.1", 502)
    assert modbus.set_register(256, 5) is False, "연결 전 — 소켓을 건드리지 않는다"
    modbus.is_running = True
    cases = ((True, 5, 5, (True, True)), (True, 0, 5, (True, False)),
             (False, 5, 5, (False, False)), (True, 65535, -1, (True, True)))
    for accept, shown, value, answer in cases:
        modbus.client = FakeClient(accept, shown)
        assert (modbus.set_register(256, value), modbus.confirmed) == answer
