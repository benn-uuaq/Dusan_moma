"""Elite CS 로봇 통신 — 30001(Primary) 상태·알람 수신, 29999 대시보드, 모드버스.

30001 상태 메시지 형식: CS_UserManual_Robot_State_Message.xlsx 의 'Package(>=v2.16.1)'
(= RobotStateMessage.xlsx 의 'v2.16.1' 시트).

2026-11-26 — 컨트롤러 2.16.1 부터 상태 메시지 끝에 '버튼 동작' 하위 묶음(종류 14, 17 바이트)이
붙는다. 예전에는 메시지 전체를 고정 형식 하나로 struct.unpack 해서 크기가 1174 ≠ 1157 로 맞지
않아 get_data() 가 항상 None 이었다. 이제는 하위 묶음을 길이로 하나씩 잘라 종류별로 읽는다:
  - 모르는 종류는 건너뛴다 (RobotData.unknown_subs 에 남김)
  - 새 펌웨어가 묶음 끝에 필드를 덧붙여도 아는 앞부분은 읽는다
  - 받지 못한 묶음의 속성은 None (AttributeError 대신)
"""
import struct
import socket
import select
import time
import queue
import threading
from pyModbusTCP.client import ModbusClient

DEFAULT_TIMEOUT = 10.0
MESSAGE_TYPE_ROBOT_STATE = 16
MESSAGE_TYPE_ROBOT_MESSAGE = 20

# 상태 메시지(16)의 하위 묶음 종류 — ROBOT_STATE_PACKAGE_TYPE_*
SUB_ROBOT_MODE = 0
SUB_JOINT = 1
SUB_TOOL = 2
SUB_MASTERBOARD = 3
SUB_CARTESIAN = 4
SUB_CONFIGURATION = 6
SUB_ADDITIONAL = 8
SUB_SAFETY = 10
SUB_TOOL_COMM = 11
SUB_BUTTON_ACTION = 14          # v2.16.1 에서 추가

# 로봇 메시지(20)의 세부 종류 — ROBOT_MESSAGE_TYPE_*
ROBOT_MESSAGE_ERROR_CODE = 6
ROBOT_MESSAGE_RUNTIME_EXCEPTION = 10

# 하위 묶음 형식 (빅 엔디언, 앞의 'IB' = 묶음 길이 · 종류). 괄호 안은 v2.16.1 바이트 수.
FMT_HEADER = 'IB'
FMT_ROBOT_MODE = 'IBQ???????BBdddB??I'                                   # (53)
FMT_JOINT_HEADER = 'IB'
FMT_JOINT_DATA = 'dddiiiffffBI'                                          # 관절 하나 57, x6 + 5 = (347)
FMT_CARTESIAN = 'IBdddddddddddd'                                         # (101)
FMT_CONFIG = 'IB'+'dd'*6+'dd'*6+'ddddd'+'d'*6+'d'*6+'d'*6+'d'*6+'IIIBBBB'   # (445)
FMT_MASTERBOARD = 'IBIIBBBdddBBBdddffffB???B'                            # (88)
FMT_ADDITIONAL = 'IB????B'                                               # (10)
FMT_TOOL = 'IBBBddfBffB'                                                 # (37)
FMT_SAFETY = 'IBIbBdddd'                                                 # (43)
FMT_TOOL_COMM = 'IB?III?Bff'                                             # (28)
FMT_BUTTON_ACTION = 'IB' + 'B' * 12                                      # (17) v2.16.1

# 값 설명표 (엑셀의 같은 이름 시트)
ROBOT_MODE = {0: "No connect", 1: "Confirm the safety", 2: "Initialize", 3: "Power off",
              4: "Power on", 5: "Leisure", 6: "Back driver", 7: "Running",
              8: "Updating firmware", 9: "Waiting calibration"}
ROBOT_CONTROL_MODE = {0: "Position", 1: "Torque", 2: "Admittance (Axis Lock)"}
ROBOT_SPEED_MODE = {0: "Unrestricted", 1: "Manual high speed", 2: "Manual reduced speed"}
SAFETY_MODE = {1: "Normal", 2: "Reduce", 3: "Protective stop", 4: "Recovery", 5: "Safety stop",
               6: "System emergency stop", 7: "Robot emergency stop", 8: "Safety violation",
               9: "Safety error", 12: "Automatic mode safeguard stop",
               13: "Three-position switch enabling stop",
               14: "Teach pendant three-position enable switch enabling stop"}
SAFETY_OPERATIONAL_MODE = {-1: "None", 0: "Automatic", 1: "Manual"}
JOINT_AND_TOOL_MODE = {235: "Reset", 236: "Close", 238: "Back drive", 239: "Power off",
                       240: "Power off", 245: "Not responding", 246: "Motor initialization",
                       247: "Be launching", 249: "BootLoader", 251: "Violation state",
                       252: "Error", 253: "Running", 255: "Idle"}
BUTTON_ACTION = {0: "None", 1: "Freedrive hold", 2: "Freedrive toggle",
                 3: "Unlock protective stop"}
ROBOT_TYPE = {6203: "CS63", 6206: "CS66", 6212: "CS612"}
ROBOT_STRUCTURE_TYPE = {52: "CSH Series", 51: "CSR Series", 61: "CS High-Speed Series",
                        62: "CS Standard Series"}
CONTROL_BOX_TYPE = {1: "CS Standard Control Box", 2: "CS B1 Control Box", 3: "CS MINI Control Box"}
EXCEPTION_SOURCE = {99: "SAFETY", 103: "GUI", 104: "CONTROLLER", 105: "RTSI", 120: "JOINT",
                    121: "TOOL", 122: "TP", 200: "JOINT_FPGA", 201: "TOOL_FPGA"}
EXCEPTION_LEVEL = {0: "INFO", 1: "WARNING", 2: "ERROR", 3: "SEGMENT_FAULT"}

# 하위 묶음별 속성 이름 (형식의 필드 순서와 같다)
_MODE_NAMES = [
    'mode_sub_len', 'mode_sub_type', 'timestamp', 'reserved_1', 'reserved_2',
    'is_robot_power_on', 'is_emergency_stopped', 'is_robot_protective_stopped',
    'is_task_running', 'is_task_paused', 'robot_mode', 'robot_control_mode',
    'target_speed_fraction', 'speed_scaling', 'target_speed_fraction_limit',
    'get_robot_speed_mode', 'reserved_3', 'is_in_package_mode', 'reserved_4',
]
_JOINT_HEADER_NAMES = ['joint_sub_len', 'joint_sub_type']
_JOINT_NAMES = [
    'actual_joint', 'target_joint', 'actual_velocity',
    'joint_reserved_1', 'joint_reserved_2', 'joint_reserved_3',
    'current', 'voltage', 'temperature', 'torques', 'mode', 'joint_reserved_4',
]
_CARTESIAN_NAMES = [
    'cartesial_sub_len', 'cartesial_sub_type',
    'tcp_x', 'tcp_y', 'tcp_z', 'rot_x', 'rot_y', 'rot_z',
    'offset_px', 'offset_py', 'offset_pz', 'offset_rotx', 'offset_roty', 'offset_rotz',
]
_CONFIG_NAMES = (
    ['configuration_sub_len', 'configuration_sub_type']
    + [f'limit_{m}_joint_{i}' for i in range(6) for m in ('min', 'max')]
    + [f'max_{m}_joint_{i}' for i in range(6) for m in ('velocity', 'acc')]
    + ['default_velocity_joint', 'default_acc_joint', 'default_tool_velocity',
       'default_tool_acc', 'internal_use']
    + [f'dh_a_joint_{i}' for i in range(6)]
    + [f'dh_d_joint_{i}' for i in range(6)]
    + [f'dh_alpha_joint_{i}' for i in range(6)]
    # 엑셀에서는 'reserved'. 예전 이름 그대로 둔다.
    + [f'dh_theta_joint_{i}' for i in range(6)]
    + ['masterboard_version', 'control_box_type', 'robot_type', 'robot_structure',
       'tool_io_type', 'reserved_cfg2', 'reserved_cfg3']
)
_MASTERBOARD_NAMES = [
    'masterboard_sub_len', 'masterboard_sub_type',
    'digital_input_bits', 'digital_output_bits',
    # 공구 아날로그 값은 공구 묶음(종류 2)에도 같은 이름으로 온다 — 예전에는 그쪽 값이 덮어썼다.
    # 그 동작을 그대로 두고, 마스터보드 쪽 값은 masterboard_ 를 붙여 따로 남긴다.
    'standard_analog_input_domain0', 'standard_analog_input_domain1',
    'masterboard_tool_analog_input_domain',
    'standard_analog_input_value0', 'standard_analog_input_value1',
    'masterboard_tool_analog_input_value',
    'standard_analog_output_domain0', 'standard_analog_output_domain1',
    'masterboard_tool_analog_output_domain',
    'standard_analog_output_value0', 'standard_analog_output_value1',
    'masterboard_tool_analog_output_value',
    'masterrbord_temperature', 'robot_voltage', 'robot_current', 'io_current',
    'safety_mode', 'is_robot_in_reduced_mode', 'operational_mode_selector_input',
    'threeposition_enabling_device_input', 'internal_use_mb',
]
_ADDITIONAL_NAMES = [
    'additional_sub_len', 'additional_sub_type',
    'is_freedrive_button_pressed', 'reserved_add', 'is_freedrive_io_enabled',
    'is_dynamic_collision_detect_enabled', 'reserved_add2',
]
_TOOL_NAMES = [
    'tool_sub_len', 'tool_sub_type',
    'tool_analog_output_domain', 'tool_analog_input_domain',
    'tool_analog_output_value', 'tool_analog_input_value',
    'tool_voltage', 'tool_output_voltage', 'tool_current', 'tool_temperature', 'tool_mode',
]
_SAFETY_NAMES = [
    'safe_sub_len', 'safe_sub_type',
    'safety_crc_num', 'safety_operational_mode', 'reserved_safe',
    'current_elbow_position_x', 'current_elbow_position_y', 'current_elbow_position_z',
    'elbow_radius',
]
_TOOL_COMM_NAMES = [
    'tool_comm_sub_len', 'tool_comm_sub_type',
    'is_enable', 'baudrate', 'parity', 'stopbits', 'tci_modbus_status',
    'tci_usage', 'reserved_tc1', 'reserved_tc2',
]
_BUTTON_ACTION_NAMES = [
    'button_action_sub_len', 'button_action_sub_type',
    'tool_button_1_pressed', 'tool_button_1_freedrive_request_active',
    'tool_button_1_press_action', 'tool_button_1_double_action',
    'tool_button_2_pressed', 'tool_button_2_freedrive_request_active',
    'tool_button_2_press_action', 'tool_button_2_double_action',
    'tp_freedrive_button_pressed', 'tp_freedrive_button_freedrive_request_active',
    'tp_freedrive_button_press_action', 'tp_freedrive_button_double_action',
]

#: 종류 -> (형식, 이름). 관절 묶음(종류 1)은 관절마다 되풀이되어 따로 읽는다.
SUB_LAYOUTS = {
    SUB_ROBOT_MODE: (FMT_ROBOT_MODE, _MODE_NAMES),
    SUB_CARTESIAN: (FMT_CARTESIAN, _CARTESIAN_NAMES),
    SUB_CONFIGURATION: (FMT_CONFIG, _CONFIG_NAMES),
    SUB_MASTERBOARD: (FMT_MASTERBOARD, _MASTERBOARD_NAMES),
    SUB_ADDITIONAL: (FMT_ADDITIONAL, _ADDITIONAL_NAMES),
    SUB_TOOL: (FMT_TOOL, _TOOL_NAMES),
    SUB_SAFETY: (FMT_SAFETY, _SAFETY_NAMES),
    SUB_TOOL_COMM: (FMT_TOOL_COMM, _TOOL_COMM_NAMES),
    SUB_BUTTON_ACTION: (FMT_BUTTON_ACTION, _BUTTON_ACTION_NAMES),
}
for _t, (_fmt, _names) in SUB_LAYOUTS.items():           # 형식과 이름 수가 어긋나면 바로 알 수 있게
    assert len(struct.unpack('>' + _fmt, bytes(struct.calcsize('>' + _fmt)))) == len(_names), _t
assert len(struct.unpack('>' + FMT_JOINT_DATA, bytes(57))) == len(_JOINT_NAMES)

#: v2.16.1 이 보내는 하위 묶음 (RobotData.complete 확인용)
SUBS_V2_16_1 = (SUB_ROBOT_MODE, SUB_JOINT, SUB_CARTESIAN, SUB_CONFIGURATION, SUB_MASTERBOARD,
                SUB_ADDITIONAL, SUB_TOOL, SUB_SAFETY, SUB_TOOL_COMM, SUB_BUTTON_ACTION)


class RobotDataConfig():
    """30001 상태 메시지(v2.16.1) 형식."""

    def __init__(self):
        self.layouts = SUB_LAYOUTS
        self.joint_count = 6
        # 예전과 같은 이름 목록 (RobotData 속성 이름)
        self.names_pre = (['total_message_len', 'total_message_type']
                          + _MODE_NAMES + _JOINT_HEADER_NAMES)
        self.names_joint = list(_JOINT_NAMES)
        self.names_post = (_CARTESIAN_NAMES + _CONFIG_NAMES + _MASTERBOARD_NAMES
                           + _ADDITIONAL_NAMES + _TOOL_NAMES + _SAFETY_NAMES
                           + _TOOL_COMM_NAMES + _BUTTON_ACTION_NAMES)
        # 참고: v2.16.1 메시지 전체를 받는 순서대로 이은 형식 (1174 바이트). 읽을 때는 쓰지 않는다.
        self.fmt = (
            '>' +
            FMT_HEADER + FMT_ROBOT_MODE +
            FMT_JOINT_HEADER + (FMT_JOINT_DATA * 6) +
            FMT_CARTESIAN + FMT_CONFIG + FMT_MASTERBOARD +
            FMT_ADDITIONAL + FMT_TOOL + FMT_SAFETY + FMT_TOOL_COMM + FMT_BUTTON_ACTION
        )


class RobotHeader():
    __slots__ = ['type', 'size']

    @staticmethod
    def unpack(buf):
        rmd = RobotHeader()
        (rmd.size, rmd.type) = struct.unpack_from('>iB', buf)
        return rmd


class RobotData():
    """상태 메시지(종류 16) 하나.

    속성 이름은 RobotDataConfig 의 이름 그대로(관절 값은 관절 6개 목록). 받지 못한 하위 묶음의
    속성은 None.

    sub_types    읽은 하위 묶음 종류 (받은 순서)
    unknown_subs 모르는 종류 [(종류, 길이)] — 건너뛰었다
    short_subs   길이가 모자라 읽지 못한 묶음 [(종류, 길이)]
    """

    @staticmethod
    def unpack(buf, config):
        if len(buf) < 5:
            return None
        total_len, total_type = struct.unpack_from('>IB', buf, 0)
        if total_type != MESSAGE_TYPE_ROBOT_STATE or total_len > len(buf):
            return None
        data = RobotData()
        for name in config.names_pre + config.names_joint + config.names_post:
            setattr(data, name, None)
        data.total_message_len, data.total_message_type = total_len, total_type
        data.sub_types, data.unknown_subs, data.short_subs = [], [], []
        p = 5
        while p + 5 <= total_len:
            sub_len, sub_type = struct.unpack_from('>IB', buf, p)
            if sub_len < 5 or p + sub_len > total_len:
                data.short_subs.append((sub_type, sub_len))     # 길이가 깨졌다 — 더 읽지 않는다
                break
            body = buf[p:p + sub_len]
            if sub_type == SUB_JOINT:
                ok = RobotData._unpack_joints(data, body, config)
            elif sub_type in config.layouts:
                fmt, names = config.layouts[sub_type]
                ok = RobotData._unpack_fields(data, body, '>' + fmt, names)
            else:
                data.unknown_subs.append((sub_type, sub_len))
                ok = None
            if ok:
                data.sub_types.append(sub_type)
            elif ok is False:
                data.short_subs.append((sub_type, sub_len))
            p += sub_len
        return data if data.sub_types else None

    @staticmethod
    def _unpack_fields(data, body, fmt, names):
        if len(body) < struct.calcsize(fmt):
            return False
        for name, value in zip(names, struct.unpack_from(fmt, body)):
            setattr(data, name, value)
        return True

    @staticmethod
    def _unpack_joints(data, body, config):
        fmt = '>' + FMT_JOINT_DATA
        size = struct.calcsize(fmt)
        if len(body) < 5 + config.joint_count * size:
            return False
        data.joint_sub_len, data.joint_sub_type = struct.unpack_from('>IB', body, 0)
        for name in config.names_joint:
            setattr(data, name, [])
        for i in range(config.joint_count):
            values = struct.unpack_from(fmt, body, 5 + i * size)
            for name, value in zip(config.names_joint, values):
                getattr(data, name).append(value)
        return True

    @property
    def complete(self):
        """v2.16.1 이 보내는 하위 묶음을 모두 읽었는가."""
        return all(t in self.sub_types for t in SUBS_V2_16_1)


class AlarmData:
    """로봇 메시지 하나.

    에러 코드(세부 6): code, sub, level, source, data_type, data
    스크립트 실행 오류(세부 10): msg, script_line, script_column
    """

    def __init__(self, code=None, sub=None, level=None, msg=None, source=None,
                 script_line=None, script_column=None, data_type=None, data=None):
        self.code = code
        self.sub = sub
        self.level = level
        self.msg = msg
        self.source = source
        self.script_line = script_line
        self.script_column = script_column
        self.data_type = data_type
        self.data = data
        self.timestamp = time.time()
        self.active = True


class ReadAlarm():
    """로봇 메시지(종류 20) -> AlarmData.

    엑셀 'Runtime Exception Package' / 'Robot Exception Package' 형식:
      [0:4] 길이  [4] 20  [5:13] timestamp  [13] source(에러) / 예약(실행 오류)  [14] 세부 종류
      세부 10: [15:19] script_line  [19:23] script_column  [23:] 글
      세부 6 : [15:19] error_code  [19:23] sub_error_code  [23:27] level  [27:31] data_type
               [31:] data
    """

    _DATA_FMT = {1: ">I", 2: ">i", 3: ">f", 4: ">I", 6: ">i"}   # ExceptionDataType

    @staticmethod
    def unpack(buf):
        data_length = struct.unpack(">i", buf[0:4])[0]
        data = buf[0:data_length]
        if len(data) < 15:
            return None
        msg_type = data[14]
        if msg_type == ROBOT_MESSAGE_RUNTIME_EXCEPTION:
            line = column = None
            if len(data) >= 23:
                line, column = struct.unpack_from(">ii", data, 15)
            # 끝의 NUL 은 버린다 (예전에는 마지막 한 바이트를 무조건 잘랐다)
            text = bytes(data[23:]).decode("utf-8", errors="replace").strip("\x00").strip()
            return AlarmData(msg=text, script_line=line, script_column=column)
        if msg_type == ROBOT_MESSAGE_ERROR_CODE and len(data) >= 27:
            error_code, sub_error_code, level = struct.unpack_from(">iii", data, 15)
            data_type = value = None
            if len(data) >= 31:
                data_type = struct.unpack_from(">I", data, 27)[0]
                value = ReadAlarm._exception_data(data_type, bytes(data[31:]))
            return AlarmData(code=error_code, sub=sub_error_code, level=level, source=data[13],
                             data_type=data_type, data=value)
        return None

    @staticmethod
    def _exception_data(data_type, raw):
        fmt = ReadAlarm._DATA_FMT.get(data_type)
        if fmt is not None and len(raw) >= 4:
            value = struct.unpack_from(fmt, raw)[0]
            return hex(value) if data_type == 4 else value
        if data_type == 5:
            return raw.decode("utf-8", errors="replace").strip("\x00").strip()
        return None


class Robot_30001():
    def __init__(self, ip, port2) -> None:
        self.__data_config = RobotDataConfig()
        self.ip = ip
        self.port2 = port2
        self.alarm_queue = queue.Queue()
        self.__sock = None
        self.__buf = b""
        #: 마지막으로 끊긴 · 못 붙은 까닭(2026-11-24). 붙으면 비운다.
        self.last_error = ""

    @property
    def alive(self):
        """30001 소켓이 살아 있는가. 로봇이 닫은 것(EOF) · 전송 실패를 보면 False 가 된다(2026-11-24).

        예전에는 로봇이 30001 을 닫아도 수신에서 예외를 삼켜 몰랐다 — 끊긴 소켓을 쥔 채 홈 · 조그 스크립트를
        보내다 「Broken pipe」로 계속 실패했다.
        """
        return self.__sock is not None

    def _drop(self, reason):
        """끊긴 소켓을 버린다(다시 붙는 것은 노드가 한다)."""
        sock, self.__sock = self.__sock, None
        if sock is not None:
            try:
                sock.close()
            except Exception:
                pass
            print(f"[ERROR][Robot Primary] {reason}")
        self.__buf = b""
        self.last_error = reason

    def connect_30001(self):
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.settimeout(0.5)
            sock.connect((self.ip, self.port2))
            sock.settimeout(10.0)
            old, self.__sock = self.__sock, sock
            if old is not None:
                try:
                    old.close()
                except Exception:
                    pass
            print(f"[DEBUG][Robot Primary] Connected to {self.ip} on port {self.port2}")
            self.__buf = b""
            self.last_error = ""
            return self.__sock
        except Exception as e:
            print(f"[ERROR][Robot Primary] Connecting to {self.ip} on port {self.port2}: {e}")
            self.__sock = None
            self.last_error = f"{self.port2} 연결 실패: {e}"
            return None

    def disconnect_30001(self):
        if self.__sock:
            self.__sock.close()
            self.__sock = None
            print("[Robot Primary] Disconnect")

    def send_script(self, script):
        """스크립트 본문을 30001로 보낸다. 응답은 없다.

        조그(speedl/speedj)와 홈 이동처럼 태스크 밖에서 로봇을 움직일 때 쓴다.
        여러 줄이면 그대로 이어 보내고 마지막에 줄바꿈을 붙인다.
        """
        if self.__sock is None:
            return False
        try:
            body = script if script.endswith("\n") else script + "\n"
            self.__sock.sendall(body.encode("utf-8"))
            return True
        except Exception as e:
            self._drop(f"{self.port2} 스크립트 전송 실패: {e}")
            return False

    def get_data(self):
        return self.__recv()

    def __recv(self):
        try:
            self.__read_socket_no_wait()
        except Exception:
            return None
        last_valid_data = None
        while len(self.__buf) >= 5:
            try:
                head = RobotHeader.unpack(self.__buf)
            except Exception:       # 헤더가 깨졌다 — 버퍼를 버리고 다시 맞춘다
                self.__buf = b""
                break
            if head.size < 5 or head.size > (1 << 20):
                # 길이가 말이 안 된다 — 그대로 두면 같은 자리에서 영원히 돈다. 버리고 다시 맞춘다.
                self.__buf = b""
                break
            if len(self.__buf) < head.size:
                break
            payload = self.__buf[:head.size]
            self.__buf = self.__buf[head.size:]
            if head.type == MESSAGE_TYPE_ROBOT_MESSAGE:
                try:
                    alarm = ReadAlarm.unpack(payload)
                    if alarm:
                        self.alarm_queue.put(alarm)
                except Exception:   # 알람 한 건이 깨져도 수신은 계속한다
                    pass
                continue
            if head.type == MESSAGE_TYPE_ROBOT_STATE:
                try:
                    last_valid_data = RobotData.unpack(payload, self.__data_config)
                except Exception:   # 상태 한 묶음이 깨져도 수신은 계속한다
                    pass
        return last_valid_data

    def __read_socket_no_wait(self):
        while self.__sock is not None:
            try:
                readable, _, _ = select.select([self.__sock], [], [], 0)
            except (OSError, ValueError) as e:
                self._drop(f"{self.port2} 소켓 오류: {e}")
                break
            if not readable:
                break
            try:
                more = self.__sock.recv(4096)
            except BlockingIOError:
                break
            except OSError as e:
                self._drop(f"{self.port2} 수신 실패: {e}")
                break
            if not more:
                # 로봇이 연결을 닫았다 — 예전에는 이 예외를 삼켜 끊긴 줄 몰랐다.
                self._drop(f"로봇이 {self.port2} 연결을 닫았습니다")
                break
            self.__buf += more


class AlarmManager:
    """같은 알람을 짧은 시간 안에 중복으로만 걸러내고, 다시 발생하면 다시 알린다.

    예전에는 (code, sub, msg) 키가 한 번이라도 나오면 영원히 dict 에 남아 있어서,
    같은 알람이 나중에 또 발생해도(예: 같은 원인으로 반복되는 역기구학 실패)
    프로세스가 떠 있는 동안은 다시는 안 알려졌다 — RCS 운영자가 재발을 놓치는
    문제였다. 이제는 최근 본 시각만 기억해 두고, 그 시각으로부터
    `dedup_window` 초가 지나면 같은 알람도 새로 온 것으로 다시 알린다.
    (같은 물리적 이벤트가 한 번에 패킷 여러 개로 쪼개져 들어오는 것만 눌러 준다.)
    """

    def __init__(self, dedup_window=2.0):
        self.dedup_window = dedup_window
        self._last_seen = {}

    def process(self, alarm):
        key = (alarm.code, alarm.sub, alarm.msg)
        now = time.monotonic()          # 시스템 시각이 뒤로 가도 재발한 알람을 거르지 않게
        last = self._last_seen.get(key)
        if last is not None and (now - last) < self.dedup_window:
            return False
        self._last_seen[key] = now
        print("================================")
        print("[ALARM TRIGGERED]")
        if alarm.msg:
            where = (f" (script line {alarm.script_line}, column {alarm.script_column})"
                     if alarm.script_line is not None else "")
            print(f"[ALARM MSG] {alarm.msg}{where}")
        else:
            source = EXCEPTION_SOURCE.get(alarm.source, alarm.source)
            level = EXCEPTION_LEVEL.get(alarm.level, alarm.level)
            data = f", data={alarm.data}" if alarm.data is not None else ""
            print(f"[ALARM CODE] E{alarm.code} S{alarm.sub} "
                  f"(level={level}, source={source}{data})")
        print("================================")
        return True


class Robot_29999():
    """로봇 대시보드(29999) 클라이언트.

    **끊긴 소켓을 다시 붙인다.** 예전에는 명령 하나가 예외로 실패하면
    망가진 소켓을 그대로 들고 있어서, 그 뒤 모든 명령이 영원히 None 을
    돌려줬다(`[play] Result: None`). 컨트롤러는 펜던트에서 태스크를 다시
    불러오거나 전원을 껐다 켜면 이 연결을 끊는데, 그걸 다시 잇는 코드가
    없었다. 이제는 실패하면 소켓을 버리고 새로 붙여 **한 번 더** 보낸다.

    실패 사유는 `last_error` 에 남긴다 — None 만 돌려주면 받는 쪽이
    "Result: None" 말고는 보여줄 게 없다.
    """

    #: 명령 하나의 응답을 기다리는 시간 [s]. 대시보드는 보통 즉시 답한다.
    #: 너무 길면 노드(단일 스레드 실행기)가 그동안 Modbus 폴링까지 멈춘다.
    RECV_TIMEOUT_S = 3.0
    #: 붙을 때 기다리는 시간 [s].
    CONNECT_TIMEOUT_S = 2.0

    def __init__(self, ip, port1):
        self.sock = None
        self.ip = ip
        self.port1 = port1
        self.last_error = ""
        # 명령·응답 한 쌍이 다른 명령과 섞이지 않게 한다. 하나의 소켓을
        # 속도 변경·play·stop 이 같이 쓴다.
        self._lock = threading.Lock()

    def connect_29999(self):
        # 이미 붙어 있던 소켓은 닫고 새로 붙는다(새는 소켓이 없게).
        self._close_quietly()
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.settimeout(self.CONNECT_TIMEOUT_S)
            sock.connect((self.ip, self.port1))
            sock.settimeout(self.RECV_TIMEOUT_S)
            print(f"[DEBUG][Robot Dashboard] Connected to {self.ip} on port {self.port1}")
            # 접속 인사말을 먼저 비워 둔다. 안 비우면 첫 명령이 인사말을
            # 자기 응답으로 읽는다.
            try:
                sock.recv(4096)
            except Exception:
                pass
            self.sock = sock
            self.last_error = ""
            return self.sock
        except Exception as e:
            self.last_error = f"대시보드({self.ip}:{self.port1}) 연결 실패: {e}"
            print(f"[ERROR][Robot Dashboard] {self.last_error}")
            self.sock = None
            return None

    def send_command_29999(self, command):
        """명령을 보내고 응답 한 줄을 돌려준다. 실패하면 None.

        실패하면 소켓을 버리고 다시 붙여 한 번 더 시도한다. 그래도 안 되면
        None 을 돌려주고 사유를 `last_error` 에 남긴다.
        """
        with self._lock:
            for attempt in (1, 2):
                if self.sock is None and self.connect_29999() is None:
                    return None
                try:
                    self._drain()
                    self.sock.sendall(f"{command}\n".encode("utf-8"))
                    raw = self.sock.recv(4096)
                    if not raw:
                        # 컨트롤러가 연결을 닫았다. 다시 붙어 한 번 더.
                        raise ConnectionError("대시보드가 연결을 닫았습니다")
                    self.last_error = ""
                    return raw.decode("utf-8", errors="replace").strip()
                except Exception as e:
                    self.last_error = f"'{command}' 전송 실패: {e}"
                    print(f"[ERROR][Robot Dashboard] {self.last_error} "
                          f"(시도 {attempt}/2)")
                    self._close_quietly()
            return None

    def _drain(self):
        """지난 명령의 늦은 응답이 남아 있으면 버린다.

        남겨 두면 이번 명령이 그걸 자기 응답으로 읽어, 이후 응답이 한 칸씩
        밀린다(stop 의 응답을 play 가 읽는 식).
        """
        if self.sock is None:
            return
        try:
            self.sock.setblocking(False)
            while True:
                if not self.sock.recv(4096):
                    break
        except (BlockingIOError, InterruptedError):
            pass
        except OSError:
            pass
        finally:
            if self.sock is not None:
                self.sock.settimeout(self.RECV_TIMEOUT_S)

    def check_alive(self):
        """대시보드 소켓이 살아 있는가 — 로봇이 닫았으면(EOF) 소켓을 버리고 False (2026-11-24).

        명령 중(잠금)이면 기다리지 않고 지금 상태로 답한다.
        """
        if not self._lock.acquire(blocking=False):
            return self.sock is not None
        try:
            if self.sock is None:
                return False
            try:
                readable, _, _ = select.select([self.sock], [], [], 0)
                if readable and not self.sock.recv(4096, socket.MSG_PEEK):
                    self.last_error = "로봇이 29999 연결을 닫았습니다"
                    self._close_quietly()
                    return False
            except (BlockingIOError, socket.timeout):
                pass
            except (OSError, ValueError) as e:
                self.last_error = f"29999 소켓 오류: {e}"
                self._close_quietly()
                return False
            return True
        finally:
            self._lock.release()

    def reconnect(self):
        """대시보드만 다시 붙는다(명령 중이면 건너뛴다). 붙었으면 True."""
        if not self._lock.acquire(blocking=False):
            return self.sock is not None
        try:
            return self.connect_29999() is not None
        finally:
            self._lock.release()

    def _close_quietly(self):
        if self.sock is not None:
            try:
                self.sock.close()
            except Exception:
                pass
            self.sock = None

    def disconnect_29999(self):
        with self._lock:
            if self.sock:
                self._close_quietly()
                print("[Robot Dashboard] Disconnect")

    def robot_mode(self): return self.send_command_29999("robotMode")
    def robot_status(self): return self.send_command_29999("status")
    def robot_power_on(self): return self.send_command_29999("robotControl -on")
    def robot_power_off(self): return self.send_command_29999("robotControl -off")
    def robot_brakeRelease(self): return self.send_command_29999("brakeRelease")
    # 알람 복구(2026-12-01) — 셋 다 로컬 제어 모드에서는 막힌다(대시보드 표 1-3) — 먼저 remoteControl -on.
    # (2026-12-10 v2.16.1 판으로 바꿀 때 11-26 판을 바탕으로 해 빠졌던 것을 되살림 — 노드 복구 서비스가 쓴다.)
    #: 펜던트에 떠 있는 안전 알람 창을 닫는다.
    def robot_close_safety_dialog(self): return self.send_command_29999("closeSafetyDialog")
    #: 보호정지만 푼다 — 켜져 있던 팔은 그대로 켜져 있다.
    def robot_unlock_protective_stop(self): return self.send_command_29999("unlockProtectiveStop")
    #: 안전 시스템 재시작 — 켜져 있던 팔도 꺼진다. 팔 전원이 꺼진 오류(위반 · 고장)에만 쓴다.
    def robot_safety_reset(self): return self.send_command_29999("safety -r")
    # play/stop 은 원격 제어 모드에서만 받는다. 로컬 제어 모드면 컨트롤러가
    # "not supported in local control mode" 로 거부하므로 먼저 켜 줘야 한다.
    def robot_remote_control_on(self): return self.send_command_29999("remoteControl -on")
    def robot_remote_control_off(self): return self.send_command_29999("remoteControl -off")

    def robot_set_speed(self, percent):
        """로봇 전체 동작 속도 비율[%]을 실시간으로 바꾼다. 2~100.

        대시보드 명령표(robot_task/29999 대쉬보드 command.png)의 형식은
        `speed -v 50` 이다("Set the robot speed to 50% (Range: 2%~100%)").
        예전에는 표에 없는 `speed -set N` 을 보내서 컨트롤러가 비율을
        제대로 받지 못했다. 레지스터 17에 직접 써도 같은 값이 되지만,
        제어 경로를 29999 한 곳으로 모아 둔다. 읽기는 레지스터 17을 쓴다.
        """
        percent = max(2, min(100, int(percent)))
        return self.send_command_29999(f"speed -v {percent}")

    def robot_play(self): return self.send_command_29999("play")
    def robot_pause(self): return self.send_command_29999("pause")
    def robot_stop(self): return self.send_command_29999("stop")

    def robot_task_status(self):
        """지금 로봇에 올라가 있는 태스크 상태를 29999로 물어본다.

        태스크는 펜던트/로봇 쪽에서 고정이라 운영 UI가 고르지 않는다 —
        이 응답을 그대로 보여주기만 한다. 응답 형식은 컨트롤러가 주는
        그대로다(예: "Task is running"); 잘라서 가공하지 않는다 — 잘못
        파싱해 정보를 지우는 것보다 원문 그대로 보여주는 쪽이 안전하다.
        """
        return self.send_command_29999("task -s")

    def set_variable(self, name, value):
        """로봇 쪽 전역 변수를 29999로 설정한다."""
        return self.send_command_29999(f"variable -set {name} {value}")

    def get_variable(self, var_name):
        """로봇 쪽 전역 변수 값을 29999로 읽어 파이썬 타입으로 돌려준다.

        - 리스트("[1.1, 2.2]") -> list[float]
        - 불리언("True"/"False") -> bool
        - 숫자 -> int/float
        - 그 외 -> str
        값이 없거나 오류면 None, 변수를 못 찾으면 "NOT_FOUND"를 돌려준다.
        """
        try:
            response = self.send_command_29999(f"variable -get {var_name}")
            if response is None:
                return None
            if "Error" in response or "undefined" in response or "Can not find" in response:
                return "NOT_FOUND"

            if "[" in response and "]" in response:
                content = response[response.find("[") + 1:response.find("]")]
                result = []
                for item in content.split(","):
                    item = item.strip()
                    if not item:
                        continue
                    try:
                        result.append(float(item))
                    except ValueError:
                        result.append(item)
                return result

            raw = response.split(",")[-1].strip() if "," in response else response.strip()
            if raw.lower() == "true":
                return True
            if raw.lower() == "false":
                return False
            try:
                return int(raw)
            except ValueError:
                pass
            try:
                return float(raw)
            except ValueError:
                pass
            if (raw.startswith('"') and raw.endswith('"')) or \
               (raw.startswith("'") and raw.endswith("'")):
                return raw[1:-1]
            return raw
        except Exception as e:
            print(f"[ERROR][Robot Dashboard] variable -get {var_name}: {e}")
            return None


class Robot_modbus():
    def __init__(self, host, port):
        self.host = host
        self.port = port
        self.client = None
        self.is_running = False
        #: 마지막 쓰기를 되읽어 같은 값을 봤는가 — 쓰기 성공 여부(set_register 의 답)와 다르다.
        self.confirmed = True

    def connect(self):
        self.client = ModbusClient(host=self.host, port=self.port, unit_id=255, timeout=1.0)

        if self.client.is_open:
            self.client.close()

        is_open = self.client.open()
        if is_open:
            self.is_running = True
            print(f"[DEBUG][Robot Modbus] Connected to {self.host} on port {self.port}")
            return True
        else:
            print("[ERROR][Robot Modbus] Connecting to "
                  f"{self.host} on port {self.port}: timed out")
            return False

    def disconnect(self):
        if self.client:
            self.client.close()
        self.is_running = False
        print("[Robot Modbus] Disconnect")

    def set_register(self, address, value):
        """레지스터 한 칸을 쓴다. 컨트롤러가 받아들였으면 True.

        되읽은 값이 다른 것은 실패가 아니다(2026-12-22) — 로봇 태스크가 돌기 전에는 쓴 값이 되읽기에 안 보일 수
        있다. 예전에는 그것도 실패로 돌려줘 뒤 칸과 플래그를 쓰지 않았다. 되읽어 봤는지는 confirmed 에 남긴다.
        연결 전이면 소켓을 건드리지 않고 바로 False 다(시간 초과 1 초씩 노드가 멈추지 않게).
        """
        self.confirmed = False
        if self.client is None or not self.is_running:
            return False
        try:
            write_data = int(float(value))
        except ValueError:
            write_data = 1 if str(value).strip().lower() in ['true', '1'] else 0
        modbus_write_val = write_data & 0xFFFF
        is_success = self.client.write_single_register(address, modbus_write_val)
        if not is_success:
            return False
        import time
        time.sleep(0.05)

        self.confirmed = self.get_register(address) == write_data
        return True

    def get_all_registers(self, start_address, count) -> list:
        regs = self.client.read_holding_registers(start_address, count)
        if regs is None:
            regs = self.client.read_input_registers(start_address, count)
        if regs:
            return [val - 65536 if val > 32767 else val for val in regs]
        return []

    def get_register(self, address) -> int:
        result = self.client.read_holding_registers(address, 1)
        if result is None:
            result = self.client.read_input_registers(address, 1)
        if result and len(result) > 0:
            val = result[0]
            return val - 65536 if val > 32767 else val
        return None
