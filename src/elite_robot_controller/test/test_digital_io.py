"""디지털 출력 한 비트 켜고 끄기.

컨트롤러는 디지털 IO 를 레지스터 하나에 16비트로 모아 둔다(사용 설명서
15.2: 0 표준 입력 / 2 표준 출력). 그래서 출력 하나만 바꾸려면 지금 값을
읽어 그 비트만 뒤집어 다시 써야 한다. 값을 못 읽었을 때 **쓰지 않는 것**이
중요하다 — 나머지 출력이 한꺼번에 0 으로 꺼진다.
"""

from elite_robot_controller import register_map
from test_pose_publishing import FakePublisher, make_node


def _io_map():
    return {
        'scale': {'position_per_count': 0.1, 'rotation_per_count': 1.0},
        'read': {'digital_out': {'address': 2, 'count': 1, 'kind': 'raw'},
                 'digital_in': {'address': 0, 'count': 1, 'kind': 'raw'}},
        'write': {'digital_out': {'address': 2, 'count': 1, 'kind': 'raw'}},
    }


def _node(value=0b0000_0101):
    node = make_node({2: [value], 0: [0b0000_0010]}, _io_map())
    node.connected = True
    node.pub_digital_out = FakePublisher()
    return node


def test_shipped_map_has_the_documented_io_addresses():
    registers = register_map.load()
    assert registers.read_entry('digital_in').address == 0
    assert registers.read_entry('digital_out').address == 2
    assert registers.write_entry('digital_out').address == 2


def test_turning_one_output_on_keeps_the_others():
    node = _node(0b0000_0101)

    ok, message = node.set_digital_out(1, True)

    assert ok, message
    assert node.robot_modbus.writes == [(2, 0b0000_0111)]
    assert node.pub_digital_out.messages == [0b0000_0111]


def test_turning_one_output_off_keeps_the_others():
    node = _node(0b0000_0101)

    assert node.set_digital_out(0, False)[0]

    assert node.robot_modbus.writes == [(2, 0b0000_0100)]


def test_high_bit_is_written_as_a_signed_value():
    """드라이버가 쓴 값을 부호 있는 16비트로 읽어 확인하므로 맞춰 보낸다."""
    node = _node(0)

    assert node.set_digital_out(15, True)[0]

    assert node.robot_modbus.writes == [(2, -32768)]


def test_nothing_is_written_when_the_current_value_is_unknown():
    node = _node()
    node.robot_modbus.registers[2] = []

    ok, message = node.set_digital_out(3, True)

    assert not ok
    assert node.robot_modbus.writes == []
    assert '읽지 못해' in message


def test_out_of_range_and_disconnected_are_refused():
    node = _node()
    assert not node.set_digital_out(16, True)[0]
    assert not node.set_digital_out(-1, True)[0]
    node.connected = False
    assert not node.set_digital_out(0, True)[0]
    assert node.robot_modbus.writes == []


def test_topic_carries_index_and_value():
    node = _node(0)

    class Msg:
        data = [2, 1]

    node.cb_digital_out(Msg())

    assert node.robot_modbus.writes == [(2, 0b0000_0100)]

    class Short:
        data = [2]

    node.cb_digital_out(Short())
    assert node.robot_modbus.writes == [(2, 0b0000_0100)]
    assert node.get_logger().warnings


def test_mark_go_is_written_to_its_register():
    """마킹 끝 신호(278) — 로봇은 마킹 자리에서 이 값이 1 이 될 때까지 선다."""
    node = make_node({}, {
        'scale': {'position_per_count': 0.1, 'rotation_per_count': 1.0},
        'read': {},
        'write': {'mark_go': {'address': 278, 'count': 1}},
    })

    class Msg:
        data = 1

    node.cb_mark_go(Msg())

    assert node.robot_modbus.writes == [(278, 1)]
    assert register_map.load().write_entry('mark_go').address == 278
    assert register_map.load().read_entry('scan_arc').address == 286
    # 288/289(눌림 상태 · 보정량)까지 같이 읽는다(2026-10-19).
    assert register_map.load().read_entry('scan_arc').count == 4


def test_config_and_tool_inputs_are_one_register():
    """레지스터 1 = Config 입력 + 툴 입력(xxxxTTTTCCCCCCCC) — 그대로 robot/status/config_digital_in."""
    node = make_node({1: [0b0000_0101_0000_0011]}, {
        'scale': {'position_per_count': 0.1, 'rotation_per_count': 1.0},
        'read': {'config_digital_in': {'address': 1, 'count': 1, 'kind': 'raw'}},
        'write': {}})
    pub = FakePublisher()
    assert node.publish_code('config_digital_in', pub)
    assert pub.messages[-1] == 0b0000_0101_0000_0011       # CI0 · CI1 + 툴 T0 · T2
    import os
    source = os.path.join(os.path.dirname(__file__), "..", "config", "modbus_registers.json")
    loaded = register_map.load(source)
    assert loaded.read_entry("config_digital_in").address == 1
    assert not loaded.read_entry("tool_digital_in").available


def test_safety_stop_comes_from_the_primary_state():
    """로봇 안전정지(보호 정지 · 안전 IO) — 30001 상태로 판단해 robot/status/safety_stop 에 낸다."""
    node = make_node({}, {'scale': {'position_per_count': 0.1, 'rotation_per_count': 1.0},
                          'read': {}, 'write': {}})
    node.pub_safety_stop = FakePublisher()
    node.pub_safety_mode = FakePublisher()
    node.pub_primary_robot_mode = FakePublisher()
    data = type("D", (), {"is_robot_protective_stopped": 0, "safety_mode": 1, "robot_mode": 7})()
    node._publish_safety_stop(data)
    data.safety_mode = 5                       # SAFEGUARD_STOP — PLC 가 안전 IO 로 건 정지
    node._publish_safety_stop(data)
    data.safety_mode, data.is_robot_protective_stopped = 1, 1
    node._publish_safety_stop(data)
    assert node.pub_safety_stop.messages == [0, 1, 1]
    # 원값도 낸다(2026-12-01) — RCS 알람 복구가 보호정지(3) · 팔 꺼진 오류(8 · 9)를 가른다.
    assert node.pub_safety_mode.messages == [1, 5, 1]
    # 30001 robot_mode 도 낸다(2026-12-18) — RCS 가 레지스터 66 과 맞대어 본다.
    assert node.pub_primary_robot_mode.messages == [7, 7, 7]
    node._publish_safety_stop(type("D", (), {})())
    assert node.pub_safety_mode.messages[-1] == -1, "모르면 -1"
    assert node.pub_primary_robot_mode.messages[-1] == -1


def test_recovery_dashboard_commands():
    """알람 복구 명령(2026-12-01) — 29999 closeSafetyDialog · unlockProtectiveStop · safety -r."""
    from elite_robot_controller.robot.robot_driver import Robot_29999
    sent = []
    dash = Robot_29999.__new__(Robot_29999)
    dash.send_command_29999 = lambda command: sent.append(command) or "OK"
    dash.robot_close_safety_dialog()
    dash.robot_unlock_protective_stop()
    dash.robot_safety_reset()
    assert sent == ["closeSafetyDialog", "unlockProtectiveStop", "safety -r"]


def test_estop_comes_from_the_primary_state():
    """로봇 컨트롤러 비상정지 — 30001 is_emergency_stopped 를 robot/status/estop 에 낸다(안전정지와 따로)."""
    node = make_node({}, {'scale': {'position_per_count': 0.1, 'rotation_per_count': 1.0},
                          'read': {}, 'write': {}})
    node.pub_estop = FakePublisher()
    data = type("D", (), {"is_emergency_stopped": 0, "safety_mode": 1})()
    node._publish_estop(data)
    data.is_emergency_stopped = 1
    node._publish_estop(data)
    data.is_emergency_stopped = 0
    node._publish_estop(data)
    assert node.pub_estop.messages == [0, 1, 0]


def test_an_output_that_does_not_read_back_is_not_announced():
    """RCS 는 이 값으로 DO4 가 정말 바뀌었는지 본다 — 확인 안 된 값을 알리면 다시 보내지 않는다."""
    node = _node(0)
    node.robot_modbus.confirmed = False
    assert node.set_digital_out(4, True)[0]
    assert node.robot_modbus.writes == [(2, 1 << 4)]
    assert node.pub_digital_out.messages == []


def test_buttons_are_sampled_inside_a_slow_cycle(monkeypatch):
    """로봇 응답이 느리면 한 주기 안에서도 버튼 입력을 다시 읽는다 — 짧게 누른 버튼을 놓치지 않게(2026-12-22)."""
    from elite_robot_controller.robot import robot_control_node as module
    node = _node()
    node.pub_digital_in = FakePublisher()
    now = [100.0]
    monkeypatch.setattr(module.time, 'monotonic', lambda: now[0])
    node._sample_buttons(force=True)
    now[0] += node.BUTTON_SAMPLE_S / 2
    node._sample_buttons()
    assert len(node.pub_digital_in.messages) == 1, "응답이 빠르면 더 읽지 않는다"
    now[0] += node.BUTTON_SAMPLE_S
    node._sample_buttons()
    assert len(node.pub_digital_in.messages) == 2
