"""ROS 2 상태 토픽을 구독해 화면에 전달하는 Qt 서비스.

`elite_robot_controller`의 `robot_control_node`가 발행하는 자세 토픽을 받는다.
구독 콜백은 ROS 실행기 스레드에서 호출되므로 값은 Qt 시그널로만 내보낸다.
시그널은 큐 연결로 GUI 스레드에서 처리된다.

ROS가 없는 환경에서도 UI가 실행되어야 하므로 rclpy는 선택 의존성으로 다룬다.
"""

from __future__ import annotations

import threading
import time

from PyQt6.QtCore import QObject, QTimer, pyqtSignal

try:  # ROS가 설치되지 않은 환경에서도 화면은 그대로 동작해야 한다.
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from std_msgs.msg import (
        Bool, Float32MultiArray, Int32, Int32MultiArray, String,
    )
    from std_srvs.srv import Trigger
    from rcl_interfaces.srv import SetParameters
    from rcl_interfaces.msg import Parameter, ParameterValue, ParameterType

    ROS_AVAILABLE = True
except ImportError:  # pragma: no cover - ROS 미설치 환경에서만 실행된다.
    ROS_AVAILABLE = False

try:
    # 레지스터 맵은 ROS 패키지가 갖고 있다. 워크스페이스를 소싱하면
    # 그대로 가져다 쓸 수 있어 주소 정의를 UI에 복제하지 않는다.
    from elite_robot_controller import register_map

    REGISTER_MAP_AVAILABLE = True
except ImportError:  # pragma: no cover - ROS 워크스페이스 미소싱 환경.
    REGISTER_MAP_AVAILABLE = False


class RosTopics:
    """robot_control_node가 발행하는 Topic 이름."""

    ROBOT_MODE = "robot/status/robot_mode"
    CONTROL_METHOD = "robot/status/control_method"
    OPERATION_MODE = "robot/status/operation_mode"
    TCP_POSE = "robot/status/tcp_pose"
    TCP_POSE_ZERO = "robot/status/tcp_pose_zero"
    JOINT_POSITION = "robot/status/joint_position"
    ALARMS = "robot/status/alarms"
    CONNECTED = "robot/status/connected"
    #: 어느 포트(29999 · 30001 · 502)가 끊겼는지 · 다시 붙었는지(2026-11-24, 로봇 노드).
    LINK_DETAIL = "robot/status/link_detail"
    SCAN_STATE = "robot/status/scan_state"
    # 스캔 중 호 위 위치(286/287) — ERUT 에 실제 검사 좌표를 실을 때 쓴다.
    SCAN_ARC = "robot/status/scan_arc"
    # 스캔 구간(277) — 다음 움직임의 방향(ERUT evt/motion).
    SCAN_SEGMENT = "robot/status/scan_segment"
    TASK_STATE = "robot/status/task_state"
    # 로봇이 홈에 있는지(레지스터 276). 홈을 벗어나면 0 이 된다.
    AT_HOME = "robot/status/at_home"
    # 팔 받침대 상태(레지스터 360, 2026-11-26): 1 올리는 중 · 2 받침대 위 · 3 홈으로 · 4 ready · 9 미저장.
    ARM_PARK = "robot/status/arm_park"
    ATTACH_STATE = "robot/status/attach_state"
    SPEED_SCALE = "robot/status/speed_scale"
    # 디지털 입출력 비트묶음(레지스터 0 = 표준 DI, 2 = 표준 DO).
    DIGITAL_IN = "robot/status/digital_in"
    SAFETY_STOP = "robot/status/safety_stop"
    # 30001 safety_mode 원값(2026-12-01): 1 정상 · 3 보호정지 · 5 · 12 안전보호정지 · 6 · 7 비상정지 · 8 위반 · 9 고장.
    SAFETY_MODE = "robot/status/safety_mode"
    # 30001 robot_mode 원값(2026-12-18) — 레지스터 66(ROBOT_MODE)과 맞대어 본다. -1 모름.
    PRIMARY_ROBOT_MODE = "robot/status/primary_robot_mode"
    ESTOP = "robot/status/estop"
    CONFIG_DIGITAL_IN = "robot/status/config_digital_in"
    DIGITAL_OUT = "robot/status/digital_out"
    # 3점 측정 결과(300~305)와 접촉 자세(330~355).
    PROBE_RESULT = "robot/status/probe_result"
    PROBE_POSES = "robot/status/probe_poses"

    DASHBOARD = "robot/dashboard"

    LINEAR_SPEED = "robot/command/linear_speed"
    SPEED_RATIO = "robot/command/speed_ratio"
    # ㄹ자 스캔 속도 비율만(레지스터 307) — 컨트롤러 전체 비율은 그대로 둔다.
    SCAN_SPEED_RATIO = "robot/command/scan_speed_ratio"
    #: 탐촉자 중심 스캔 속도 [0.1 mm/s] — 레지스터 363, 0 = 307 을 쓴다(2026-12-15).
    SCAN_PROBE_SPEED = "robot/command/scan_probe_speed"
    HOME_JOINT = "robot/command/home_joint"
    # 스캔 대기 위치(레지스터 310~315, 예전의 홈 자리). 홈은 322~327 이다.
    STANDBY_JOINT = "robot/command/standby_joint"
    START_POSE = "robot/command/start_pose"
    WORK_AREA = "robot/command/work_area"
    # ERUT 좌·우 끝 이동높이 [0.1 mm] (레지스터 356 · 357, if-0.12). work_area 와
    # 함께 보내고, 로봇은 266 = 1 일 때 같이 읽는다.
    SCAN_PITCH = "robot/command/scan_pitch"
    # ERUT 스캔 줄 목록 [0.1 mm, 첫 줄 기준] (레지스터 366 · 367~381, if-0.21). 빈 목록 = 없음.
    SCAN_LINES = "robot/command/scan_lines"
    # 리프트 대신 로봇 팔을 들어 스캔할 높이 [mm] (레지스터 358, 2026-11-09). 0 = 예전과 같다.
    SCAN_Z_OFFSET = "robot/command/scan_z_offset"
    # 이번 구역 아래 끝 높이 — 모재 아래 끝에서 [mm] (레지스터 359, 2026-11-23). 로봇이 바닥 근처
    # 줄 바꿈에서 벽에서 물러섰다 오르는 데 쓴다.
    SCAN_Y_BASE = "robot/command/scan_y_base"
    # v7 그리퍼 부착 위치의 높이 = 플랜지 Z [0.1 mm, 부호 있음] (레지스터 361, 362 = 1 이면 씀 — 2026-12-08).
    # RCS 가 스캔 시작 높이 − 로봇 베이스 높이 − 리프트로 계산한다(services/scan_height). 로봇은 티칭한
    # 높이와의 차이만큼 툴 +Y 로 옮긴다(2026-12-10 — 베이스 Z 로 옮기면 기운 만큼 벽과의 거리가 바뀐다).
    START_Z = "robot/command/start_z"
    #: 원통 상단면 — 3점 측정 높이에서 스캔 높이까지 내려가는 거리 [0.1 mm] (레지스터 382, 2026-12-30).
    TOP_PROBE_DROP = "robot/command/top_probe_drop"
    JOG_JOINT = "robot/command/jog_joint"
    # 스캔 시작 허가(레지스터 267). 로봇이 원점에서 기다리는 것을 푼다.
    SCAN_GO = "robot/command/scan_go"
    # 마킹 자리 [u, v] mm (레지스터 268~269).
    MARK_TARGET = "robot/command/mark_target"
    # 마킹 끝(레지스터 278). 로봇은 마킹 자리에서 이게 1 이 될 때까지 선다.
    MARK_GO = "robot/command/mark_go"
    # 차량 고정 확인(레지스터 309). 차량 정지·아웃트리거 고정·리프트 정지를
    # RCS 가 확인해 1 을 쓴다. 로봇은 1 이어야 움직인다.
    VEHICLE_READY = "robot/command/vehicle_ready"
    # RCS 생존 신호(레지스터 364) — v7 태스크는 이 값이 멈추면 스스로 선다(2026-12-22).
    RCS_ALIVE = "robot/command/rcs_alive"
    WRITE_FAULT = "robot/status/write_fault"
    JOG_TCP = "robot/command/jog_tcp"
    # 디지털 출력 하나 켜고 끄기: [번호, 값].
    DIGITAL_OUT_CMD = "robot/command/digital_out"

    MOVE_HOME = "robot/command/move_home"
    # 홈 → 받침대 거치(2026-11-26) — 노드가 받침대 태스크(dusan_v6_park)를 튼다.
    MOVE_REST = "robot/command/move_rest"


# 레지스터 원값을 운영자가 읽을 수 있는 문구로 바꾼다. 값 구분은
# ws_elt의 robot_gui_dashboard가 쓰던 것을 그대로 따르되, 콘솔 폭이
# 1280 px로 고정되어 있어 상태 행에서 잘리지 않도록 문구를 줄였다.
#: 태스크 상태(레지스터 500). 로봇 컨트롤러가 그대로 준다.
TASK_STATE_NAMES = {1: "실행 중", 2: "일시 중지", 3: "중지됨"}

ROBOT_MODE_NAMES = {
    0: "DISCONNECTED", 1: "CONFIRM_SAFETY", 2: "BOOTING", 3: "POWER_OFF",
    4: "POWER_ON", 5: "IDLE", 6: "BACKDRIVE", 7: "RUNNING",
    8: "UPDATING_FW", 9: "WAIT_CALIB",
}
CONTROL_METHOD_NAMES = {
    0: "원격 미개방", 1: "로컬 제어", 2: "원격 제어",
}
OPERATION_MODE_NAMES = {
    -1: "지정 안 됨", 0: "자동", 1: "수동",
}

# 로봇 컨트롤러가 받는 속도 비율 범위. 이 밖의 값(특히 0)은 "값 없음"으로 본다.
SPEED_SCALE_MIN, SPEED_SCALE_MAX = 2, 100


class RosStatusClient(QObject):
    """자세 토픽을 구독하고 수신값을 Qt 시그널로 전달한다."""

    # [X, Y, Z, Rx, Ry, Rz] 순서의 6개 값을 그대로 전달한다.
    tcp_pose_changed = pyqtSignal(list)
    tcp_pose_zero_changed = pyqtSignal(list)
    joint_position_changed = pyqtSignal(list)
    # 상태는 (원값, 표시 문구)로 함께 전달해 화면이 다시 해석하지 않게 한다.
    robot_mode_changed = pyqtSignal(int, str)
    control_method_changed = pyqtSignal(int, str)
    operation_mode_changed = pyqtSignal(int, str)
    alarm_received = pyqtSignal(str)
    #: 로봇 레지스터에 쓰지 못했다 — 연결된 채 거절됐거나 태스크가 도는데도 보낸 값이 안 보인다(2026-12-22).
    write_fault = pyqtSignal(str)
    connected_changed = pyqtSignal(bool)
    #: 「끊김 30001(Primary): 까닭」 · 「다시 연결됨 30001(Primary)」 · 「연결됨」(2026-11-24).
    link_detail_changed = pyqtSignal(str)
    command_result = pyqtSignal(str, bool, str)
    #: 명령을 보내기 시작했다(이름) — 앱이 「RCS 가 새로 시킨 동작」을 안다(2026-12-16, 정지 뒤 이어 돌기 막기).
    command_sent = pyqtSignal(str)
    error_occurred = pyqtSignal(str)
    # 로봇 태스크의 스캔 진행 상태(레지스터 290~299)를 정수 그대로 전달한다.
    # (state, row_idx, rows, alive, zero_ok, finished, pitch, ..., probe_error)
    # 순서다. probe_error(마지막 값)는 app.py `_handle_probe_error`가 본다.
    scan_state_changed = pyqtSignal(list)
    # 로봇 컨트롤러가 주는 태스크 상태(레지스터 500). 1 = 실행 중.
    task_state_changed = pyqtSignal(int)
    # 로봇이 홈에 있는지(레지스터 276). 값이 바뀔 때만 나간다.
    at_home_changed = pyqtSignal(bool)
    # 팔 받침대 상태(레지스터 360). 값이 바뀔 때만 나간다.
    arm_park_changed = pyqtSignal(int)
    #: 그리퍼 부착 결과(365) — 1 가는 중 · 2 닿아 멈춤 · 3 안 닿음 · 4 출발 전부터 센서 켜짐. 바뀔 때만.
    attach_state_changed = pyqtSignal(int)
    # 로봇이 실제로 쓰고 있는 속도 비율[%]. 펜던트에서 바꿔도 여기로 온다.
    speed_scale_changed = pyqtSignal(int)
    # 디지털 입출력 비트묶음. (묶음값) 그대로 주고 화면이 비트를 푼다.
    # 10 Hz 로 오므로 바뀔 때만 나간다.
    digital_in_changed = pyqtSignal(int)
    #: 로봇 안전정지(PLC 가 차량 이동 중에 거는 정지 등 — 비상정지 아님). 바뀔 때만.
    safety_stop_changed = pyqtSignal(bool)
    #: 30001 safety_mode 원값(-1 모름). 바뀔 때만 — 알람 복구(RobotRecovery)가 리셋 방법을 고른다.
    safety_mode_changed = pyqtSignal(int)
    #: 30001 robot_mode 원값(-1 모름). 바뀔 때만 — 레지스터 66 로봇 모드와 맞대어 본다(2026-12-18).
    primary_robot_mode_changed = pyqtSignal(int)
    #: 로봇 컨트롤러 비상정지(펜던트 · 컨트롤러 버튼 · 외부 비상정지 입력, 2026-11-18). 바뀔 때만.
    estop_changed = pyqtSignal(bool)
    #: 레지스터 1 비트(xxxxTTTTCCCCCCCC) — 비트 0~7 Config 입력(CI0 · CI1 자동 모드 세이프가드 정지 B접점,
    #: CI4 · CI5 세이프가드 재설정 — 2026-12-14),
    #: 비트 8~11 툴 입력(T0 5축 홀더 밀착 · T1 8축 홀더 밀착 · T2 밀착 리미트). 바뀔 때만.
    config_digital_in_changed = pyqtSignal(int)
    digital_out_changed = pyqtSignal(int)
    # 3점 측정 값. 정수 그대로 준다(위치 0.1mm, 회전 mrad).
    probe_result_changed = pyqtSignal(list)
    probe_poses_changed = pyqtSignal(list)
    # 호 위 위치 [이번 줄 0.1mm, 누적 mm]. 바뀔 때만 나간다.
    scan_arc_changed = pyqtSignal(list)
    # 스캔 구간(277: 0 없음 / 1 전진 / 2 줄 바꿈 / 3 후진). 바뀔 때만 나간다.
    scan_segment_changed = pyqtSignal(int)

    POSE_LENGTH = 6
    # 290~298 중 격자 순회에 필요한 항목의 위치.
    SCAN_STATE_INDEX = 0
    SCAN_FINISHED_INDEX = 5
    # 한 셀의 ㄹ자 스캔이 끝났을 때 로봇이 쓰는 상태 값(dus_finish.script).
    SCAN_STATE_DONE = 5

    # 한 번짜리 명령: (서비스 이름, 필요한 쓰기 레지스터).
    # 레지스터가 None이면 Modbus를 쓰지 않는 명령이라 주소 확인이 필요 없다.
    # 대시보드 명령은 29999 소켓으로 나가므로 여기에 해당한다.
    # 로봇 제어 노드 이름. 파라미터 서비스 주소를 만드는 데 쓴다.
    ROBOT_NODE_NAME = "/robot_control_node"

    COMMAND_SERVICES = {
        "connect": (f"{RosTopics.DASHBOARD}/connect", None),
        "disconnect": (f"{RosTopics.DASHBOARD}/disconnect", None),
        "power_on": (f"{RosTopics.DASHBOARD}/power_on", None),
        "power_off": (f"{RosTopics.DASHBOARD}/power_off", None),
        "brake_release": (f"{RosTopics.DASHBOARD}/brake_release", None),
        # 알람 복구(2026-12-01) — 셋 다 원격 모드에서만 먹는다.
        "close_safety_dialog": (f"{RosTopics.DASHBOARD}/close_safety_dialog", None),
        "unlock_protective_stop": (f"{RosTopics.DASHBOARD}/unlock_protective_stop", None),
        "safety_reset": (f"{RosTopics.DASHBOARD}/safety_reset", None),
        "play": (f"{RosTopics.DASHBOARD}/play", None),
        # play/stop 은 원격 제어 모드에서만 먹는다.
        "remote_control_on": (f"{RosTopics.DASHBOARD}/remote_control_on", None),
        "pause": (f"{RosTopics.DASHBOARD}/pause", None),
        "stop": (f"{RosTopics.DASHBOARD}/stop", None),
        "home": (RosTopics.MOVE_HOME, None),
        "rest": (RosTopics.MOVE_REST, None),
        # Cobot 조그 화면 위치 카드의 「이동」(2026-11-12).
        "move_standby": ("robot/command/move_standby", None),
        "move_gripper": ("robot/command/move_gripper", None),
        # 「그리퍼 부착」 — 홀더마다 밀착 센서 번호가 달라 고른 홀더로 부른다(2026-12-24).
        "attach_gripper_5": ("robot/command/attach_gripper_5", None),
        "attach_gripper_8": ("robot/command/attach_gripper_8", None),
        # 시작 포즈를 저장하기 전에 로봇 TCP 를 툴 플랜지로 맞춘다(2026-11-09).
        "flange_tcp": ("robot/command/flange_tcp", None),
        # 태스크는 펜던트/로봇 쪽에서 고정이라 여기서 고르지 않는다 —
        # 지금 뭐가 올라가 있는지만 29999 "task -s"로 물어 보여준다.
        "task_status": (f"{RosTopics.DASHBOARD}/task_status", None),
        # 마킹은 스캔과 다른 태스크다. 29999 `task -p` 로 바꿔 끼운다.
        "load_mark_task": (f"{RosTopics.DASHBOARD}/load_mark_task", None),
        "load_scan_task": (f"{RosTopics.DASHBOARD}/load_scan_task", None),
        # 불러와 틀고 실제로 도는 것까지 확인(안 되면 노드가 다시 불러와 튼다, 2026-12-03).
        "start_scan_task": (f"{RosTopics.DASHBOARD}/start_scan_task", None),
        "start_mark_task": (f"{RosTopics.DASHBOARD}/start_mark_task", None),
    }

    def __init__(self, node_name: str = "smr_operator_ui", parent: QObject | None = None) -> None:
        super().__init__(parent)
        self._node_name = node_name
        self._node = None
        self._executor = None
        self._thread: threading.Thread | None = None
        self._owns_context = False
        self._publishers: dict[str, object] = {}
        self._pose_publishers: dict[str, object] = {}
        self._clients: dict[str, object] = {}
        self._registers = None
        # 연결 상태는 10 Hz 로 계속 오므로 바뀔 때만 알리려고 직전 값을 둔다.
        self._connected_last: bool | None = None
        # 노드가 멈추거나 죽으면 상태 토픽 자체가 끊긴다. 그러면 마지막 값
        # ('연결됨')이 그대로 남으므로, CONNECTED_STALE_S 동안 아무것도 안 오면
        # 끊긴 것으로 본다.
        self._connected_seen = 0.0
        self._stale_timer = QTimer(self)
        self._stale_timer.setInterval(500)
        self._stale_timer.timeout.connect(self._check_connected_stale)
        # ROS 를 실제로 시작했을 때만 돈다(start/stop).
        # 속도 비율도 같은 이유로 직전 값을 들고 있는다.
        self._speed_scale_last: int | None = None
        # 홈 위치 플래그(276)와 차량 고정 확인(309)도 바뀔 때만 오간다.
        self._at_home_last: bool | None = None
        self._arm_park_last: int | None = None
        self._attach_state_last: int | None = None
        self._vehicle_ready_last: bool | None = None
        # 디지털 입출력도 10 Hz 로 오므로 바뀔 때만 내보낸다.
        self._digital_in_last: int | None = None
        self._safety_stop_last: bool | None = None
        self._estop_last: bool | None = None
        self._config_digital_in_last: int | None = None
        self._digital_out_last: int | None = None
        self._probe_result_last: list[int] | None = None
        self._probe_poses_last: list[int] | None = None
        self._scan_arc_last: list[int] | None = None
        self._scan_segment_last: int | None = None
        # 같은 노드에 붙는 확장(차량 클라이언트 등). 노드가 생기면 부른다.
        self._extensions: list = []
        if REGISTER_MAP_AVAILABLE:
            try:
                self._registers = register_map.load()
            except Exception:  # pragma: no cover - 설정 파일이 없을 때만 발생한다.
                self._registers = None

    def writable(self, name: str) -> bool:
        """레지스터 주소가 정해져 실제로 보낼 수 있는 명령인지 알려준다.

        주소를 모르면 UI에서 버튼을 잠가 엉뚱한 레지스터에 쓰지 않게 한다.
        """
        if self._registers is None:
            return False
        return self._registers.write_entry(name).available

    def lacks_write(self, name: str) -> bool:
        """레지스터 지도를 읽었는데 그 칸이 없으면 True — 제어 노드가 옛 판이다.

        지도를 아직 못 읽었으면(ROS 미기동) 모르는 것이라 False 다.
        """
        if self._registers is None:
            return False
        return not self._registers.write_entry(name).available

    @property
    def available(self) -> bool:
        """rclpy를 불러올 수 있는지 알려준다."""
        return ROS_AVAILABLE

    def add_extension(self, attach) -> None:
        """이 노드에 구독·서비스를 더 붙일 함수(attach(node))를 등록한다.

        노드가 이미 있으면 바로 부르고, 아니면 start() 에서 노드를 만든 뒤
        부른다. 차량 클라이언트가 로봇과 같은 노드·실행기를 쓰게 하려고 둔다.
        """
        self._extensions.append(attach)
        if self._node is not None:
            attach(self._node)

    def start(self) -> None:
        """ROS 노드를 만들고 별도 스레드에서 구독을 시작한다."""
        if not ROS_AVAILABLE:
            self.error_occurred.emit(
                "ROS 2를 사용할 수 없어 로봇 자세를 수신하지 않습니다."
            )
            return
        if self._node is not None:
            return

        try:
            if not rclpy.ok():
                rclpy.init(args=None)
                self._owns_context = True
            self._node = Node(self._node_name)
            self._node.create_subscription(
                Float32MultiArray, RosTopics.TCP_POSE, self._on_tcp_pose, 10
            )
            self._node.create_subscription(
                Float32MultiArray, RosTopics.TCP_POSE_ZERO, self._on_tcp_pose_zero, 10
            )
            self._node.create_subscription(
                Float32MultiArray, RosTopics.JOINT_POSITION, self._on_joint_position, 10
            )
            self._node.create_subscription(
                Int32, RosTopics.ROBOT_MODE, self._on_robot_mode, 10
            )
            self._node.create_subscription(
                Int32, RosTopics.CONTROL_METHOD, self._on_control_method, 10
            )
            self._node.create_subscription(
                Int32, RosTopics.OPERATION_MODE, self._on_operation_mode, 10
            )
            self._node.create_subscription(
                String, RosTopics.ALARMS, self._on_alarm, 10
            )
            self._node.create_subscription(
                Bool, RosTopics.CONNECTED, self._on_connected, 10
            )
            self._node.create_subscription(
                String, RosTopics.LINK_DETAIL, lambda msg: self.link_detail_changed.emit(str(msg.data)), 10
            )
            self._node.create_subscription(
                String, RosTopics.WRITE_FAULT, lambda msg: self.write_fault.emit(str(msg.data)), 10
            )
            self._node.create_subscription(
                Int32MultiArray, RosTopics.SCAN_STATE, self._on_scan_state, 10
            )
            self._node.create_subscription(
                Int32MultiArray, RosTopics.SCAN_ARC, self._on_scan_arc, 10
            )
            self._node.create_subscription(
                Int32MultiArray, RosTopics.SCAN_SEGMENT, self._on_scan_segment, 10
            )
            self._node.create_subscription(
                Int32, RosTopics.SPEED_SCALE, self._on_speed_scale, 10
            )
            self._node.create_subscription(
                Int32, RosTopics.TASK_STATE, self._on_task_state, 10
            )
            self._node.create_subscription(
                Int32, RosTopics.AT_HOME, self._on_at_home, 10
            )
            self._node.create_subscription(
                Int32, RosTopics.ARM_PARK, self._on_arm_park, 10
            )
            self._node.create_subscription(
                Int32, RosTopics.ATTACH_STATE, self._on_attach_state, 10
            )
            self._node.create_subscription(
                Int32, RosTopics.DIGITAL_IN, self._on_digital_in, 10
            )
            self._node.create_subscription(
                Int32, RosTopics.DIGITAL_OUT, self._on_digital_out, 10
            )
            self._node.create_subscription(
                Int32, RosTopics.SAFETY_STOP, self._on_safety_stop, 10
            )
            self._node.create_subscription(
                Int32, RosTopics.ESTOP, self._on_estop, 10
            )
            self._node.create_subscription(
                Int32, RosTopics.SAFETY_MODE, self._on_safety_mode, 10
            )
            self._node.create_subscription(
                Int32, RosTopics.PRIMARY_ROBOT_MODE, self._on_primary_robot_mode, 10
            )
            self._node.create_subscription(
                Int32, RosTopics.CONFIG_DIGITAL_IN, self._on_config_digital_in, 10
            )
            self._node.create_subscription(
                Int32MultiArray, RosTopics.PROBE_RESULT, self._on_probe_result, 10
            )
            self._node.create_subscription(
                Int32MultiArray, RosTopics.PROBE_POSES, self._on_probe_poses, 10
            )
            self._publishers = {
                "linear_speed": self._node.create_publisher(Int32, RosTopics.LINEAR_SPEED, 10),
                "speed_ratio": self._node.create_publisher(Int32, RosTopics.SPEED_RATIO, 10),
                "scan_speed_ratio": self._node.create_publisher(
                    Int32, RosTopics.SCAN_SPEED_RATIO, 10),
                "scan_probe_speed": self._node.create_publisher(
                    Int32, RosTopics.SCAN_PROBE_SPEED, 10),
                "jog_joint": self._node.create_publisher(Int32, RosTopics.JOG_JOINT, 10),
                "jog_tcp": self._node.create_publisher(Int32, RosTopics.JOG_TCP, 10),
                "scan_go": self._node.create_publisher(Int32, RosTopics.SCAN_GO, 10),
                "scan_z_offset": self._node.create_publisher(
                    Int32, RosTopics.SCAN_Z_OFFSET, 10),
                "scan_y_base": self._node.create_publisher(
                    Int32, RosTopics.SCAN_Y_BASE, 10),
                "start_z": self._node.create_publisher(Int32, RosTopics.START_Z, 10),
                "top_probe_drop": self._node.create_publisher(Int32, RosTopics.TOP_PROBE_DROP, 10),
                "mark_go": self._node.create_publisher(Int32, RosTopics.MARK_GO, 10),
                "vehicle_ready": self._node.create_publisher(
                    Int32, RosTopics.VEHICLE_READY, 10),
                "rcs_alive": self._node.create_publisher(Int32, RosTopics.RCS_ALIVE, 1),
                "digital_out": self._node.create_publisher(
                    Int32MultiArray, RosTopics.DIGITAL_OUT_CMD, 10),
            }
            self._pose_publishers = {
                "home_joint": self._node.create_publisher(
                    Float32MultiArray, RosTopics.HOME_JOINT, 10),
                "standby_joint": self._node.create_publisher(
                    Float32MultiArray, RosTopics.STANDBY_JOINT, 10),
                "start_pose": self._node.create_publisher(
                    Float32MultiArray, RosTopics.START_POSE, 10),
                "work_area": self._node.create_publisher(
                    Float32MultiArray, RosTopics.WORK_AREA, 10),
                "scan_pitch": self._node.create_publisher(
                    Float32MultiArray, RosTopics.SCAN_PITCH, 10),
                "scan_lines": self._node.create_publisher(
                    Float32MultiArray, RosTopics.SCAN_LINES, 10),
                "mark_target": self._node.create_publisher(
                    Float32MultiArray, RosTopics.MARK_TARGET, 10),
            }
            self._clients = {
                key: self._node.create_client(Trigger, service)
                for key, (service, _) in self.COMMAND_SERVICES.items()
            }
            # 로봇 주소는 UI가 정한다 — 연결 직전에 제어 노드의 robot_ip
            # 파라미터를 이 값으로 바꾼 뒤 connect 를 부른다. 표준 파라미터
            # 서비스라 메시지를 새로 정의할 필요가 없다.
            self._param_client = self._node.create_client(
                SetParameters, f"{self.ROBOT_NODE_NAME}/set_parameters")
            for attach in self._extensions:
                attach(self._node)
            self._connected_seen = time.monotonic()
            self._stale_timer.start()
            self._executor = SingleThreadedExecutor()
            self._executor.add_node(self._node)
            self._thread = threading.Thread(target=self._spin, daemon=True)
            self._thread.start()
        except Exception as exc:
            self._teardown()
            self.error_occurred.emit(f"ROS 2 연결 시작 실패: {exc}")

    def stop(self) -> None:
        """구독을 끝내고 실행기와 노드를 정리한다."""
        self._stale_timer.stop()
        self._vehicle_ready_last = None
        self._at_home_last = None
        self._arm_park_last = None
        self._attach_state_last = None
        executor, self._executor = self._executor, None
        if executor is not None:
            executor.shutdown()
        thread, self._thread = self._thread, None
        if thread is not None and thread.is_alive():
            # 실행기를 내린 뒤에도 spin이 남아 있으면 창이 닫히지 않는다.
            thread.join(timeout=2.0)
        self._teardown()

    def _teardown(self) -> None:
        """노드와 컨텍스트를 정리한다. 우리가 만든 컨텍스트만 종료한다."""
        node, self._node = self._node, None
        if node is not None:
            try:
                node.destroy_node()
            except Exception:  # pragma: no cover - 종료 중 오류는 무시한다.
                pass
        if self._owns_context:
            self._owns_context = False
            try:
                rclpy.shutdown()
            except Exception:  # pragma: no cover - 이미 종료된 경우가 있다.
                pass

    def _spin(self) -> None:
        """ROS 실행기를 돌린다. 종료 시 발생하는 예외는 알리지 않는다."""
        executor = self._executor
        try:
            if executor is not None:
                executor.spin()
        except Exception:  # pragma: no cover - stop() 중 실행기 해제로 발생한다.
            pass

    def send_value(self, name: str, value: int) -> bool:
        """작업 속도나 조그처럼 값이 있는 명령을 토픽으로 보낸다."""
        publisher = self._publishers.get(name)
        if publisher is None:
            self.command_result.emit(name, False, "ROS 2에 연결되어 있지 않습니다.")
            return False
        if not self.writable(name):
            self.command_result.emit(name, False, "Modbus 주소가 설정되지 않았습니다.")
            return False
        publisher.publish(Int32(data=int(value)))
        self.command_result.emit(name, True, f"{name} 전송: {value}")
        return True

    def send_vehicle_ready(self, ready: bool, force: bool = False) -> bool:
        """차량 고정 확인(309)을 로봇에 알린다. 값이 바뀔 때만 보낸다.

        `send_value` 와 달리 결과를 통신 기록에 남기지 않는다 — 작업 내내
        오가는 인터락 신호라 기록이 이것만으로 가득 찬다.

        `force` 는 값이 그대로여도 다시 보낸다. 로봇 노드가 다시 뜨면
        레지스터가 0 으로 돌아가 있을 수 있어 가끔 되풀이해 준다.
        """
        ready = bool(ready)
        publisher = self._publishers.get("vehicle_ready")
        if publisher is None or not self.writable("vehicle_ready"):
            self._vehicle_ready_last = None
            return False
        if ready == self._vehicle_ready_last and not force:
            return True
        self._vehicle_ready_last = ready
        publisher.publish(Int32(data=1 if ready else 0))
        return True

    def send_rcs_alive(self) -> bool:
        """RCS 생존 신호를 한 번 보낸다(1~30000 을 돈다). 1 초마다 부른다 — 통신 기록에는 남기지 않는다.

        제어 노드가 이 칸을 모르면(옛 노드) 보내지 않는다 — 로봇 태스크는 바뀌는 것을 못 보면 감시하지 않는다.
        """
        publisher = self._publishers.get("rcs_alive")
        if publisher is None or not self.writable("rcs_alive"):
            return False
        self._rcs_alive = getattr(self, "_rcs_alive", 0) % 30000 + 1
        publisher.publish(Int32(data=self._rcs_alive))
        return True

    def send_digital_out(self, index: int, on: bool) -> bool:
        """디지털 출력 한 개를 켜고 끈다. 노드가 그 비트만 바꿔 쓴다."""
        publisher = self._publishers.get("digital_out")
        if publisher is None:
            self.command_result.emit(
                "digital_out", False, "ROS 2에 연결되어 있지 않습니다.")
            return False
        if not self.writable("digital_out"):
            self.command_result.emit(
                "digital_out", False, "Modbus 주소가 설정되지 않았습니다.")
            return False
        publisher.publish(Int32MultiArray(data=[int(index), 1 if on else 0]))
        self.command_result.emit(
            "digital_out", True, f"DO{int(index)} {'ON' if on else 'OFF'} 전송")
        return True

    def send_pose(self, name: str, values: list) -> bool:
        """기준 위치 6개 성분을 로봇 레지스터에 쓰도록 보낸다."""
        publisher = self._pose_publishers.get(name)
        if publisher is None:
            self.command_result.emit(name, False, "ROS 2에 연결되어 있지 않습니다.")
            return False
        if not self.writable(name):
            self.command_result.emit(name, False, "Modbus 주소가 설정되지 않았습니다.")
            return False
        publisher.publish(Float32MultiArray(data=[float(v) for v in values]))
        self.command_result.emit(name, True, f"{name} 전송 완료")
        return True

    def send_jog(self, kind: str, axis: int, direction: int) -> bool:
        """조그 명령을 보낸다. 부호가 방향, 절댓값이 축 번호(1~6)다.

        0은 정지를 뜻하며 노드가 29999 stop으로 즉시 멈춘다.
        """
        code = 0 if direction == 0 else (axis + 1) * (1 if direction > 0 else -1)
        publisher = self._publishers.get(f"jog_{kind}")
        if publisher is None:
            return False
        publisher.publish(Int32(data=code))
        return True

    def node_is_running(self) -> bool:
        """로봇 제어 노드가 이미 떠 있는지 본다.

        노드가 제공하는 서비스가 잡히면 살아 있는 것이다. UI 가 노드를
        또 띄우지 않도록(같은 로봇에 두 노드가 붙으면 Modbus 소켓을 서로
        뺏는다) 이 값으로 판단한다.
        """
        client = self._clients.get("connect")
        if client is None:
            return False
        try:
            return bool(client.service_is_ready())
        except Exception:      # pragma: no cover - 통신 예외 경로.
            return False

    def robot_params_ready(self) -> bool:
        """로봇 제어 노드의 파라미터 서비스가 잡히는가(주소를 넘길 수 있는가)."""
        client = getattr(self, "_param_client", None)
        try:
            return client is not None and bool(client.service_is_ready())
        except Exception:      # pragma: no cover - 통신 예외 경로.
            return False

    def set_robot_endpoint(self, ip: str, port: int | None = None) -> bool:
        """제어 노드가 붙을 로봇 주소를 바꾼다.

        노드는 connect 할 때마다 이 파라미터를 다시 읽으므로, 이걸 부른 뒤
        `call_command("connect")` 를 하면 새 주소로 붙는다. 응답을 기다리지
        않는 것은 다른 명령과 같은 이유다(GUI 스레드를 막지 않는다).
        """
        client = getattr(self, "_param_client", None)
        if client is None or not client.service_is_ready():
            return False
        parameters = [Parameter(
            name="robot_ip",
            value=ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=str(ip)),
        )]
        if port:
            parameters.append(Parameter(
                name="modbus_port",
                value=ParameterValue(
                    type=ParameterType.PARAMETER_INTEGER, integer_value=int(port)),
            ))
        request = SetParameters.Request()
        request.parameters = parameters
        client.call_async(request)
        return True

    def set_task_paths(self, scan_path: str, mark_path: str,
                       park_path: str = "", unpark_path: str = "") -> bool:
        """노드가 29999 `task -p` 로 불러올 스캔·마킹 태스크 경로를 바꾼다.

        노드는 load_scan_task / load_mark_task 를 받을 때마다 이 파라미터를
        다시 읽는다. 센서판·논센서판을 RCS 체크박스 하나로 고르기 위해서다.
        받침대 거치 · 되돌리기 태스크(park · unpark)도 버전마다 폴더가 달라 함께 넘긴다(2026-12-08,
        빈 문자열이면 그 파라미터는 그대로 둔다).
        """
        client = getattr(self, "_param_client", None)
        if client is None or not client.service_is_ready():
            return False
        request = SetParameters.Request()
        request.parameters = [
            Parameter(name=name, value=ParameterValue(
                type=ParameterType.PARAMETER_STRING, string_value=str(value)))
            for name, value in (("scan_task_path", scan_path),
                                ("mark_task_path", mark_path),
                                ("park_task_path", park_path),
                                ("unpark_task_path", unpark_path))
            if value
        ]
        client.call_async(request)
        return True

    def call_command(self, name: str) -> bool:
        """위치 저장이나 홈 이동처럼 값이 없는 명령을 서비스로 호출한다.

        응답은 기다리지 않고 콜백에서 `command_result`로 전달한다. GUI
        스레드를 막지 않기 위해서다.
        """
        self.command_sent.emit(name)
        entry = self.COMMAND_SERVICES.get(name)
        client = self._clients.get(name)
        if entry is None or client is None:
            self.command_result.emit(name, False, "ROS 2에 연결되어 있지 않습니다.")
            return False
        register = entry[1]
        if register is not None and not self.writable(register):
            self.command_result.emit(name, False, "Modbus 주소가 설정되지 않았습니다.")
            return False
        if not client.service_is_ready():
            self.command_result.emit(name, False, "로봇 제어 노드가 응답하지 않습니다.")
            return False

        future = client.call_async(Trigger.Request())
        future.add_done_callback(lambda done: self._on_command_done(name, done))
        return True

    def _on_command_done(self, name: str, future) -> None:
        """서비스 응답을 화면이 쓸 수 있는 형태로 전달한다."""
        try:
            response = future.result()
        except Exception as exc:  # pragma: no cover - 통신 예외 경로.
            self.command_result.emit(name, False, f"명령 실패: {exc}")
            return
        self.command_result.emit(name, bool(response.success), str(response.message))

    def _on_tcp_pose(self, msg) -> None:
        self._emit_pose(msg, self.tcp_pose_changed)

    def _on_tcp_pose_zero(self, msg) -> None:
        self._emit_pose(msg, self.tcp_pose_zero_changed)

    def _on_joint_position(self, msg) -> None:
        self._emit_pose(msg, self.joint_position_changed)

    def _on_robot_mode(self, msg) -> None:
        self._emit_code(msg, ROBOT_MODE_NAMES, self.robot_mode_changed)

    def _on_control_method(self, msg) -> None:
        self._emit_code(msg, CONTROL_METHOD_NAMES, self.control_method_changed)

    def _on_operation_mode(self, msg) -> None:
        self._emit_code(msg, OPERATION_MODE_NAMES, self.operation_mode_changed)

    def _on_connected(self, msg) -> None:
        """연결 상태가 **바뀔 때만** 알린다.

        노드는 늦게 구독한 쪽도 값을 받도록 이 토픽을 10 Hz 로 계속 발행한다.
        그대로 흘려보내면 `_restore_robot_settings()` 같은 구독자가 초당 열 번
        저장값을 다시 밀어 넣어, 운영자가 방금 바꾼 속도를 곧바로 덮어쓴다.
        첫 수신은 이전 값이 없으므로 그대로 알린다.
        """
        self._connected_seen = time.monotonic()
        connected = bool(msg.data)
        if connected == self._connected_last:
            return
        self._connected_last = connected
        if not connected:
            self._forget_digital_in()
        self.connected_changed.emit(connected)

    def _forget_digital_in(self) -> None:
        """끊기면 직전 디지털 입력을 잊는다 — 다시 붙은 뒤 첫 값은 전과 같아도 내보낸다(2026-12-22).

        안 그러면 화면은 끊길 때 값을 잊었는데 0 이 그대로라 다시 안 와서, 그 뒤 첫 물리 버튼 누름을
        「처음 받은 값」으로 보고 버렸다.
        """
        self._digital_in_last = None

    #: 이 시간 동안 연결 상태 토픽이 안 오면 끊긴 것으로 본다 [s].
    #: 노드는 연결 직후 저장값(기준 위치·작업 영역·속도)을 레지스터에 쓰느라
    #: 몇 초씩 토픽을 못 내보낼 수 있다 — 너무 짧으면 끊김/연결이 깜빡인다.
    #: 로봇 쪽 끊김은 노드가 따로 1 초 안쪽으로 알린다(LINK_FAIL_LIMIT).
    CONNECTED_STALE_S = 10.0

    def _check_connected_stale(self) -> None:
        if not self._connected_last:
            return
        if time.monotonic() - self._connected_seen > self.CONNECTED_STALE_S:
            self._connected_last = False
            self._forget_digital_in()
            self.connected_changed.emit(False)

    def _on_alarm(self, msg) -> None:
        text = str(msg.data).strip()
        if text:
            self.alarm_received.emit(text)

    def _on_speed_scale(self, msg) -> None:
        """로봇 속도 비율을 전달한다. **범위 밖이면 버리고, 바뀔 때만 알린다.**

        노드는 이 값을 매 주기(10 Hz) 발행하므로 그대로 흘려보내면 같은 값이
        초당 수십 번 화면을 때린다. 그리고 로봇이 아직 값을 못 준 상태에서는
        `0` 이 오는데(파이썬 시뮬레이터가 그렇다), 0 을 그대로 쓰면 화면이
        하한인 2 % 로 눌려 "2 % ↔ 100 %" 를 오가는 것처럼 보인다.
        0 은 "속도가 2 %" 가 아니라 **값 없음**이므로 버리는 게 맞다.
        """
        percent = int(msg.data)
        if not SPEED_SCALE_MIN <= percent <= SPEED_SCALE_MAX:
            return
        if percent == self._speed_scale_last:
            return
        self._speed_scale_last = percent
        self.speed_scale_changed.emit(percent)

    def _on_task_state(self, msg) -> None:
        self.task_state_changed.emit(int(msg.data))

    def _on_digital_in(self, msg) -> None:
        """표준 디지털 입력 비트묶음. 바뀔 때만 내보낸다."""
        bits = int(msg.data) & 0xFFFF
        if bits == self._digital_in_last:
            return
        self._digital_in_last = bits
        self.digital_in_changed.emit(bits)

    def _on_config_digital_in(self, msg) -> None:
        bits = int(msg.data) & 0xFFFF
        if bits == self._config_digital_in_last:
            return
        self._config_digital_in_last = bits
        self.config_digital_in_changed.emit(bits)

    def _on_safety_stop(self, msg) -> None:
        stopped = bool(int(msg.data))
        if stopped == self._safety_stop_last:
            return
        self._safety_stop_last = stopped
        self.safety_stop_changed.emit(stopped)

    def _on_safety_mode(self, msg) -> None:
        mode = int(msg.data)
        if mode == getattr(self, "_safety_mode_last", None):
            return
        self._safety_mode_last = mode
        self.safety_mode_changed.emit(mode)

    def _on_primary_robot_mode(self, msg) -> None:
        mode = int(msg.data)
        if mode == getattr(self, "_primary_robot_mode_last", None):
            return
        self._primary_robot_mode_last = mode
        self.primary_robot_mode_changed.emit(mode)

    def _on_estop(self, msg) -> None:
        pressed = bool(int(msg.data))
        if pressed == self._estop_last:
            return
        self._estop_last = pressed
        self.estop_changed.emit(pressed)

    def _on_digital_out(self, msg) -> None:
        """표준 디지털 출력 비트묶음. 바뀔 때만 내보낸다."""
        bits = int(msg.data) & 0xFFFF
        if bits == self._digital_out_last:
            return
        self._digital_out_last = bits
        self.digital_out_changed.emit(bits)

    def _on_scan_arc(self, msg) -> None:
        """호 위 위치(286/287). 바뀔 때만 내보낸다."""
        values = [int(v) for v in msg.data]
        if values == self._scan_arc_last:
            return
        self._scan_arc_last = values
        self.scan_arc_changed.emit(values)

    def _on_scan_segment(self, msg) -> None:
        """스캔 구간(277). 10 Hz 로 오므로 바뀔 때만 내보낸다."""
        if not msg.data:
            return
        segment = int(msg.data[0])
        if segment == self._scan_segment_last:
            return
        self._scan_segment_last = segment
        self.scan_segment_changed.emit(segment)

    def _on_probe_result(self, msg) -> None:
        """3점 측정 결과(300~305). 바뀔 때만 내보낸다."""
        values = [int(v) for v in msg.data]
        if values == self._probe_result_last:
            return
        self._probe_result_last = values
        self.probe_result_changed.emit(values)

    def _on_probe_poses(self, msg) -> None:
        """접촉 자세(330~355). 바뀔 때만 내보낸다."""
        values = [int(v) for v in msg.data]
        if values == self._probe_poses_last:
            return
        self._probe_poses_last = values
        self.probe_poses_changed.emit(values)

    def _on_at_home(self, msg) -> None:
        """홈 위치 플래그(276). 10 Hz 로 오므로 바뀔 때만 내보낸다."""
        at_home = bool(int(msg.data))
        if at_home == self._at_home_last:
            return
        self._at_home_last = at_home
        self.at_home_changed.emit(at_home)

    def _on_arm_park(self, msg) -> None:
        """팔 받침대 상태(360). 10 Hz 로 오므로 바뀔 때만 내보낸다."""
        state = int(msg.data)
        if state == self._arm_park_last:
            return
        self._arm_park_last = state
        self.arm_park_changed.emit(state)

    def _on_attach_state(self, msg) -> None:
        """그리퍼 부착 결과(365). 10 Hz 로 오므로 바뀔 때만 내보낸다."""
        state = int(msg.data)
        if state == self._attach_state_last:
            return
        self._attach_state_last = state
        self.attach_state_changed.emit(state)

    def _on_scan_state(self, msg) -> None:
        """스캔 진행 상태를 정수 목록 그대로 전달한다.

        길이는 검사하지 않는다. 뒤쪽 항목(진행률 등)은 아직 쓰지 않으므로,
        레지스터 개수가 달라져도 앞쪽 상태만 읽으면 순회는 계속 동작한다.
        """
        self.scan_state_changed.emit([int(value) for value in msg.data])

    @staticmethod
    def _emit_code(msg, names: dict[int, str], signal) -> None:
        """레지스터 값과 그에 대응하는 문구를 함께 전달한다.

        정의에 없는 값도 버리지 않는다. 운영자가 원값을 보고 판단할 수
        있어야 하므로 알 수 없음으로 표시한다.
        """
        code = int(msg.data)
        signal.emit(code, names.get(code, f"알 수 없음 ({code})"))

    def _emit_pose(self, msg, signal) -> None:
        """길이가 맞는 자세만 전달해 화면에 일부 값만 반영되는 일을 막는다."""
        values = [float(value) for value in msg.data]
        if len(values) != self.POSE_LENGTH:
            self.error_occurred.emit(
                f"자세 값 개수가 {self.POSE_LENGTH}개가 아닙니다: {len(values)}개"
            )
            return
        signal.emit(values)
