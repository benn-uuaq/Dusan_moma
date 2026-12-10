"""30001 상태 · 로봇 메시지 읽기 — 컨트롤러 v2.16.1 (2026-12-10).

v2.16.1 은 상태 메시지 끝에 '버튼 동작' 하위 묶음(종류 14, 17 바이트)을 붙여 전체가 1174 바이트다.
예전에는 메시지 전체를 고정 형식(1157) 하나로 풀어 늘 None 이었다 — 안전정지 · 비상정지 ·
safety_mode 가 로봇 노드에서 한 번도 나가지 않았다. 이제는 하위 묶음을 길이로 잘라 종류별로 읽는다.
"""

import struct

from elite_robot_controller.robot import robot_driver as rd


def _sub(sub_type, fmt, values):
    """하위 묶음 하나 — 앞의 (길이, 종류) 를 채운다."""
    size = struct.calcsize('>' + fmt)
    return struct.pack('>' + fmt, size, sub_type, *values)


def _zeros(fmt):
    return list(struct.unpack('>' + fmt, bytes(struct.calcsize('>' + fmt))))[2:]


def _state(estop=False, protective=False, safety_mode=1, buttons=True, extra=b''):
    mode = _zeros(rd.FMT_ROBOT_MODE)
    mode[3], mode[4] = True, estop             # is_robot_power_on, is_emergency_stopped
    mode[5] = protective                       # is_robot_protective_stopped
    mode[8] = 7                                # robot_mode Running
    joint = struct.pack('>' + rd.FMT_JOINT_DATA, 0.1, 0.1, 0.0, 0, 0, 0, 1.0, 48.0, 30.0, 0.5,
                        253, 0)
    joints = struct.pack('>IB', 5 + 6 * len(joint), rd.SUB_JOINT) + joint * 6
    cart = _zeros(rd.FMT_CARTESIAN)
    cart[0] = 0.5                              # tcp_x [m]
    master = _zeros(rd.FMT_MASTERBOARD)
    master[0] = 0b101                          # digital_input_bits
    master[18] = safety_mode
    body = (_sub(rd.SUB_ROBOT_MODE, rd.FMT_ROBOT_MODE, mode) + joints
            + _sub(rd.SUB_CARTESIAN, rd.FMT_CARTESIAN, cart)
            + _sub(rd.SUB_CONFIGURATION, rd.FMT_CONFIG, _zeros(rd.FMT_CONFIG))
            + _sub(rd.SUB_MASTERBOARD, rd.FMT_MASTERBOARD, master)
            + _sub(rd.SUB_ADDITIONAL, rd.FMT_ADDITIONAL, _zeros(rd.FMT_ADDITIONAL))
            + _sub(rd.SUB_TOOL, rd.FMT_TOOL, _zeros(rd.FMT_TOOL))
            + _sub(rd.SUB_SAFETY, rd.FMT_SAFETY, _zeros(rd.FMT_SAFETY))
            + _sub(rd.SUB_TOOL_COMM, rd.FMT_TOOL_COMM, _zeros(rd.FMT_TOOL_COMM)))
    if buttons:
        body += _sub(rd.SUB_BUTTON_ACTION, rd.FMT_BUTTON_ACTION, [0] * 12)
    body += extra
    return struct.pack('>IB', 5 + len(body), rd.MESSAGE_TYPE_ROBOT_STATE) + body


def test_v2_16_1_state_message_is_read():
    buf = _state(estop=True, protective=True, safety_mode=3)
    assert len(buf) == 1174
    data = rd.RobotData.unpack(buf, rd.RobotDataConfig())
    assert data is not None and data.complete
    assert data.is_emergency_stopped is True and data.is_robot_protective_stopped is True
    assert data.safety_mode == 3 and data.robot_mode == 7
    assert data.tcp_x == 0.5 and data.digital_input_bits == 0b101
    assert len(data.actual_joint) == 6 and data.mode == [253] * 6
    assert data.unknown_subs == [] and data.short_subs == []


def test_older_message_without_buttons_and_unknown_subs_still_read():
    old = _state(buttons=False)
    assert len(old) == 1157
    data = rd.RobotData.unpack(old, rd.RobotDataConfig())
    assert data is not None and not data.complete, "버튼 묶음이 없다 — 아는 묶음은 읽는다"
    assert data.safety_mode == 1 and data.is_emergency_stopped is False
    assert data.tool_button_1_pressed is None, "받지 못한 묶음의 속성은 None"
    newer = _state(extra=struct.pack('>IB', 9, 99) + b'\x00' * 4)
    data = rd.RobotData.unpack(newer, rd.RobotDataConfig())
    assert data.complete and data.unknown_subs == [(99, 9)], "모르는 종류는 건너뛴다"


def test_broken_sub_length_stops_but_keeps_what_was_read():
    buf = bytearray(_state(safety_mode=5))
    # 카르테시안 묶음(로봇 모드 53 + 관절 347 뒤) 길이를 메시지 밖으로 깬다
    struct.pack_into('>I', buf, 5 + 53 + 347, 60000)
    data = rd.RobotData.unpack(bytes(buf), rd.RobotDataConfig())
    assert data is not None and data.is_robot_power_on is True
    assert data.safety_mode is None and data.short_subs, "깨진 뒤로는 읽지 않는다"
    assert rd.RobotData.unpack(b'\x00\x00\x00\x05\x14', rd.RobotDataConfig()) is None


def test_robot_messages_become_alarms():
    head = struct.pack('>IBQB', 0, rd.MESSAGE_TYPE_ROBOT_MESSAGE, 0, 104)
    code = (head + struct.pack('>BiiiI', rd.ROBOT_MESSAGE_ERROR_CODE, 1234, 5, 2, 5)
            + b'IK fail\x00')
    code = struct.pack('>I', len(code)) + code[4:]
    alarm = rd.ReadAlarm.unpack(code)
    assert (alarm.code, alarm.sub, alarm.level, alarm.source) == (1234, 5, 2, 104)
    assert alarm.data == 'IK fail'
    script = (head + struct.pack('>Bii', rd.ROBOT_MESSAGE_RUNTIME_EXCEPTION, 12, 3)
              + b'bad move\x00')
    script = struct.pack('>I', len(script)) + script[4:]
    alarm = rd.ReadAlarm.unpack(script)
    assert alarm.msg == 'bad move' and (alarm.script_line, alarm.script_column) == (12, 3)


def test_recovery_commands_from_2026_12_01_are_still_there():
    """v2.16.1 판이 11-26 판을 바탕으로 해 12-01 알람 복구 명령이 빠졌었다 — 노드 서비스가 쓴다."""
    sent = []
    dash = rd.Robot_29999.__new__(rd.Robot_29999)
    dash.send_command_29999 = sent.append
    dash.robot_close_safety_dialog()
    dash.robot_unlock_protective_stop()
    dash.robot_safety_reset()
    assert sent == ['closeSafetyDialog', 'unlockProtectiveStop', 'safety -r']
