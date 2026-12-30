"""차량(AMR·리프트·아웃트리거) 제어 노드 모의기.

AGV 담당이 만든 실제 제어 노드(src/agv_controller/steer_agv — QUAD_STEER_AGV_CONTROLLER, 2026-12-11 판)와
**같은 규칙**으로 돈다. RCS 는 이 모의기와 AGV 제어 노드 + 테스트 PLC 어느 쪽에 붙어도 똑같이 움직여야 한다.
인터페이스는 vehicle_interfaces 를 그대로 쓴다.

  발행   <ns>/robot_status    RobotStatus   (rate_hz, 기본 10 Hz)
         <ns>/start_request   std_msgs/Bool  PLC 자동 운전 준비(DM031) 지금 값 — 상태 주기로 낸다(2026-12-11 판).
                                            true 자동 운전 대기 · false 외부 정지(자동 운전 불가). auto_ready 파라미터,
                                            시험용 <ns>/sim/press_start(true) · <ns>/sim/press_stop(false)
         <ns>/robot_estop     std_msgs/Bool  PLC(차량) 비상정지 상태 — AGV 가 내고 RCS 가 본다
  서비스 <ns>/robot_control   RobotControl   state "" · STOP · RUNNING · PAUSE · FINISH, reset, job_cancel
         <ns>/set_job         SetJob
         <ns>/manual_command  ManualCommand  (수동 모드에서만 — 조그 · 아웃트리거 · 수동 리프트)
         <ns>/lift_control    SetMvLift      (리프트 — 자동 모드는 set_speed, 수동 모드는 PLC 속도)
         <ns>/measure_lap     MeasureLap     (캘리브레이션 — AGV 노드는 아직 거절한다: lap_supported 로 흉내)
         <ns>/reset_odometry  ResetOdometry
         <ns>/parameters      SetParms       형상값 body_offset · standoff · radius [m] — 서 있고 작업이 없을 때만
  (<ns> 기본값 "vehicle" — AGV 노드는 /vehicle 로 고정)

동작 규칙 (AGV 노드 job_manager · agv_controller_node 와 같다)

  운전 모드  mode 파라미터 = PLC DM001. 0 코봇 수동 · 1 주행 수동 · 2 자동(기본). 자동 명령(set_job · RUNNING ·
             FINISH)은 2 에서만, 수동 명령(manual_command)은 0 · 1 에서만, 수동 주행 조그는 1 에서만 받는다.
  1. set_job  등록만 한다(출발하지 않는다). 받는 상태: STOP · HOLD · FINISH. 앞 작업이 끝나지 않았거나(도착 ·
              취소 전) job_id 가 비었거나 **이 노드가 켜진 뒤 한 번이라도 쓴 job_id** 면 거절한다. radius > 0,
              0 ≤ set_speed ≤ 0.98, standoff ≥ 0. FINISH 에서 받으면 곧 STOP 으로 바뀐다.
  2. RUNNING  등록한 작업을 출발 · PAUSE 에서 재개한다. 상태가 STOP · PAUSE 이고 아웃트리거가 풀려 있어야 한다.
  3. 도착     set_dist 만큼 가서 서면 STOP 에서 거리 센서 둘로 정렬(guide_s 초)한 뒤 스스로 HOLD — 아웃트리거를
              내려 고정하고 state HOLD · hold SET(2026-12-23). 거리 0 작업은 정렬 없이 바로 HOLD
              (차를 움직이지 않고 고정할 때 RCS 가 쓴다).
  4. PAUSE    작업을 그대로 두고 선다(state PAUSE) — RUNNING 으로 잇는다. STOP 도 작업을 두고 선다(state STOP).
              job_cancel = 1 이면 작업을 버린다. FINISH 상태에서는 STOP · PAUSE 를 거절한다(새 작업 · 취소만).
  5. FINISH   그 자리 일이 끝났다 — 홀딩을 풀고 아웃트리거를 올려 state FINISH · hold RELEASE. 자동 모드에서
              서 있고 리프트가 쉬고 있을 때만 받는다(STOP · HOLD · PAUSE · FINISH).
  6. 리프트   lift_control: 아웃트리거 고정 · STOP/HOLD 에서만 — **자동 모드는 HOLD 에서만**(AGV set_lift 의
              「lift requires PLC HOLD (DM002=2)」, 2026-12-09: 예전 모의기는 자동 모드 STOP 에서도 받아 현장의 거절을
              못 잡았다). HOLD 에서 STOP · PAUSE 를 받으면 STOP 이 되고 아웃트리거는 내려간 채라 리프트도 출발도 거절된다.
              높이 0 ~ lift_max, 자동 모드 속도 0 < v ≤ max_lift_speed. 리프트가 움직이는 동안 status.job_id 는 리프트 job_id 다.
              status.lift_state(STOP · RUNNING · PAUSE · FINISH, 2026-11-24): 받으면 RUNNING → 닿으면 FINISH(다음
              명령까지) · PAUSE 면 PAUSE · STOP · 오류면 STOP. lift_stop_error [m] 를 주면 그만큼 모자라게 서고 FINISH 를 낸다.
  7. 수동     manual_command: 수동 모드 · STOP/HOLD 에서만(외부 정지 DM031 0 이어도 받는다 — AGV 판 2026-12-14).
              조그는 주행 수동(1) · 아웃트리거 해제에서만. 아웃트리거 · 수동 리프트는 COBOT 수동(0)에서만, 해제(1)는
              리프트가 0 mm 이하에 서 있을 때만. cmd_init 은 따로 보낼 때만 받는다. **자동 모드(2)는 cmd_init 하나만**
              받는다(AGV 판 2026-12-15): STOP · HOLD 에서 바퀴 · 리프트가 서 있고 걸린 주행이 없을 때. 받으면 PLC
              초기화를 흉내 낸다 — state INITIALIZE(DM002 = 16) 로 init_s 초 있다가 STOP. 들어갈 때 걸린 작업(HOLD 의
              거리 0 작업 포함)을 버린다. 리프트 높이 · 아웃트리거는 그대로 둔다.
              조그는 deadman_s 동안 다시 오지 않으면 선다.
  8. 오류     fault_code(PLC 오류) · PLC 끊김(701)은 걸어 둔다(latched) — 원인이 없어진 뒤 reset = 1 로 푼다.
              원인이 남아 있으면 reset 은 "reset cause still active" 로 거절. PLC 는 끊기면 plc_retry_s 마다
              스스로 다시 붙어 본다(plc_connect_s 걸림).
  9. 비상정지 estop 파라미터 = PLC 비상정지(DM030). 서고, 움직이는 명령을 거절하고, robot_estop 으로 낸다.
     외부 정지 auto_ready 파라미터 = PLC 자동 운전 준비(DM031, 2026-12-11 판). false 면 서고(작업은 둔다)
              "external STOP active (DM031=0)" 로 움직이는 명령을 거절한다. 형상값(SetParms)은 서 있으면 받는다
              (AGV 노드 2026-12-11 수정 — 거리 · 반경 설정은 DM031 과 따로 낸다).
 10. measure_lap  lap_supported 가 false 면 AGV 노드처럼 거절한다. true(기본)면 LAP: expected_dist 만큼 돌고,
              ALIGN: align_s 동안 정렬만 한 뒤 DONE · lap_origin_ok 로 STOP 에 선다 — 스스로 HOLD 하지 않는다.
              RCS 가 이어서 HOLD(거리 0 작업 → 도착 HOLD)로 아웃트리거를 고정한다(2026-11-24 캘리브레이션 =
              ALIGN → HOLD → prepare). RCS 는 LAP 을 더 쓰지 않는다(한 바퀴는 작업자가 수동으로 돈다).
              PAUSE → lap_state PAUSED · RUNNING 으로 잇고, STOP → FAILED.

진단     /diagnostics 에 AGV 노드와 같은 이름(steer_agv: PLC feedback)으로 mode(DM001)를 10 Hz 로 낸다 — RCS 가
         자동 모드 규칙(HOLD 확인)을 쓰는지 여기서 본다. state(DM002) · auto_ready(DM031) · busy(DM003, 초기화 동안 1) ·
         estop · outrig · 배터리 등 나머지 칸도 같은 이름으로 싣는다. PLC 가 끊기면(plc_fail) 뺀다.
PLC 포트 127.0.0.1:8501 에서 PLC 처럼 읽기에 답한다(plc_port.py, 0 이면 안 엶) — RCS 「PLC 포트 확인」 시험용.
         plc_fail 이면 닫는다.
ROS 환경  실행 파일은 RCS 와 같은 Fast DDS 설정으로 뜬다(rcs_env.py) — 안 걸면 WSL 에서 RCS 가 모의기를 못 본다.

화면판: ros2 run vehicle_sim vehicle_sim_ui (모드 바꾸기 · 오류 · 비상정지 버튼)
시험용 파라미터: ros2 param set /vehicle_sim fault_code 21 · plc_fail true · estop true · obstacle_stop true · mode 1
"""

from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from vehicle_interfaces.msg import RobotStatus

try:  # AGV 노드와 같은 진단(PLC 모드) — diagnostic_msgs 가 없으면 내지 않는다
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
except ImportError:  # pragma: no cover
    DiagnosticArray = None
from vehicle_sim.plc_port import PORT as PLC_PORT, WORDS as PLC_WORDS, PlcPort
from vehicle_sim.rcs_env import apply_rcs_environment
from vehicle_interfaces.srv import ManualCommand, MeasureLap, ResetOdometry, RobotControl, SetJob, SetMvLift

try:  # 2026-12-11 AGV 판 — 형상값 서비스. 옛 vehicle_interfaces 빌드에는 없다.
    from vehicle_interfaces.srv import SetParms
except ImportError:  # pragma: no cover
    SetParms = None

AUTO, DRIVE_MANUAL, COBOT_MANUAL = 2, 1, 0
#: AGV 노드 PLC 진단 이름 — RCS(vehicle_client.PLC_FEEDBACK_NAME)가 이 이름의 mode 를 읽는다.
PLC_FEEDBACK_NAME = "steer_agv: PLC feedback"
#: 차량 상태 → PLC 상태 워드(DM002).
STATE_CODES = {"STOP": 0, "RUNNING": 1, "HOLD": 2, "PAUSE": 4, "ERROR": 8, "INITIALIZE": 16, "FINISH": 32}
MODE_NAMES = {COBOT_MANUAL: "코봇 수동", DRIVE_MANUAL: "주행 수동", AUTO: "자동"}


class VehicleSim(Node):
    def __init__(self, plc_port: int = 0, **node_kwargs) -> None:
        # node_kwargs: 시험에서 parameter_overrides 등을 넘긴다. plc_port 는 파라미터 plc_port 의 처음 값 —
        # 실행 파일은 8501, 시험(한 PC 에 여럿)은 0(안 엶).
        super().__init__("vehicle_sim", **node_kwargs)
        p = self.declare_parameter
        ns = p("namespace", "vehicle").value.strip("/")
        self.rate_hz = float(p("rate_hz", 10.0).value)
        self.default_speed = float(p("drive_speed", 0.2).value)     # m/s
        self.obstacle_slow_speed = float(p("obstacle_slow_speed", 0.05).value)  # m/s — 감속 장애물이 있을 때
        self.jog_speed = float(p("jog_speed", 0.1).value)           # m/s
        self.turn_rate = float(p("turn_rate", 0.2).value)           # rad/s
        self.lift_speed = float(p("lift_speed", 0.05).value)        # m/s — 수동(PLC) 리프트 속도
        self.lift_max = float(p("lift_max", 4.4).value)             # m — 실제 리프트 상승 한계(4400 mm)
        self.max_lift_speed = float(p("max_lift_speed", 0.2).value)  # m/s — 자동 리프트 속도 상한
        # PLC 가 리프트를 목표에서 이만큼 [m] 모자라게 세우고 FINISH 를 내는 것을 흉내(시험용, 2026-11-24). 0 = 정확히.
        p("lift_stop_error", 0.0)
        self.outrigger_s = float(p("outrigger_s", 1.5).value)       # 고정/해제 걸리는 시간
        self.deadman_s = float(p("deadman_s", 0.4).value)           # AGV 노드 manual_timeout
        self.align_s = float(p("align_s", 3.0).value)               # 곡판 QR 정렬 걸리는 시간
        self.init_s = float(p("init_s", 2.0).value)                 # PLC 초기화(INITIALIZE) 걸리는 시간
        p("mode", AUTO)                                             # PLC 운전 모드(DM001)
        p("lap_supported", True)                                    # false = AGV 노드처럼 measure_lap 거절
        p("fault_code", 0)                                          # 시험용 PLC 오류 주입
        p("battery_pct", 90)
        p("charging", False)
        p("estop", False)
        p("auto_ready", True)                                       # PLC 자동 운전 준비(DM031) — false = 외부 정지
        p("obstacle_stop", False)
        p("obstacle_slow", False)
        p("plc_fail", False)                                        # true = PLC 응답 없음 → 701
        self.plc_connect_s = float(p("plc_connect_s", 1.0).value)  # 다시 붙는 데 걸리는 시간
        self.plc_retry_s = float(p("plc_retry_s", 1.0).value)      # 끊긴 뒤 다시 붙어 보는 간격(AGV retry 1 s)

        self.state = "STOP"
        self.hold = "RELEASE"
        self.error_code = 0
        self.error_msg = ""
        self.job = None            # SetJob.Request (캘리브레이션 주행도 이 꼴로 둔다)
        self.job_done = False      # 작업이 도착했거나 FINISH 로 끝났다 — 새 작업을 받는다
        self.used_ids: set[str] = set()
        self.set_dist = 0.0
        self.mv_dist = 0.0
        self.speed = 0.0
        self.odometer = 0.0        # 누적 주행 거리 [m] (position.x 로 낸다)
        self.pos_y = 0.0           # position.y — ResetOdometry 로만 바뀐다
        self.yaw = 0.0
        self.radius = 0.0          # 마지막 SetJob.radius [m] (모재 반지름)
        self.lift_h = 0.0
        self.lift_target = None
        self.lift_job_id = ""
        self.lift_rate = self.lift_speed
        # 리프트 상태(RobotStatus.lift_state, 2026-11-24 AGV 측과 정함): STOP · RUNNING · PAUSE · FINISH.
        # 명령을 받으면 RUNNING, 목표에 닿으면 FINISH(다음 명령까지), 일시정지 PAUSE, 정지 · 오류 STOP.
        self.lift_state = "STOP"
        self.outrigger_timer = 0.0
        self.outrigger_goal = None  # "SET" / "RELEASE" 로 가는 중
        self.after_outrigger = None  # 아웃트리거가 다 움직이면 바꿀 state ("HOLD" 도착 · "FINISH" 작업 끝)
        self.leave_finish = False   # FINISH 에서 새 작업을 받았다 — 다음 주기에 STOP
        # 아웃트리거 다리 3개의 내림 정도 (0 = 올림/해제, 1 = 내려 접지). 화면(vehicle_sim_ui)이 그대로 그린다.
        self.legs = [0.0, 0.0, 0.0]
        self.jog = (0.0, 0.0)       # (전후 속도, 회전 속도)
        self.jog_age = 0.0
        self.standoff = -1.0        # 마지막으로 받은 거리 유지 [m]
        # 형상값(SetParms) — AGV 노드 기본값(controller.yaml)으로 시작한다.
        self.parms = {"body_offset": 0.6, "standoff": 1.0, "radius": 1.25}
        self.lap_state = "IDLE"     # MeasureLap 진행
        self.lap_origin_ok = False
        self.lap_error = ""
        self.guide_s = float(p("guide_s", 1.0).value)      # 도착 뒤 거리 센서 정렬(DM130 → DM035) 시간
        self.guide_done = False
        self.guide_left = 0.0       # 도착 뒤 정렬 남은 시간 [s] — 끝나야 아웃트리거를 내린다
        self.align_left = 0.0       # ALIGN(곡판 QR 정렬) 남은 시간 [s]
        self.init_left = 0.0        # PLC 초기화(INITIALIZE) 남은 시간 [s]
        # PLC 연결(모의기 안쪽 값 — 밖으로는 701 로만 낸다).
        self.plc_state = "CONNECTED"
        self.plc_error = ""
        self.plc_retries = 0
        self.plc_timer = 0.0        # CONNECTING 남은 시간
        self.plc_retry_left = 0.0   # FAILED 에서 다음 재시도까지
        if bool(self.get_parameter("plc_fail").value):
            self._plc_lost("모의 PLC 응답 없음")

        self.pub = self.create_publisher(RobotStatus, f"{ns}/robot_status", 10)
        self.create_service(RobotControl, f"{ns}/robot_control", self.on_control)
        self.create_service(SetJob, f"{ns}/set_job", self.on_set_job)
        self.create_service(ManualCommand, f"{ns}/manual_command", self.on_manual)
        self.create_service(SetMvLift, f"{ns}/lift_control", self.on_lift)
        self.create_service(MeasureLap, f"{ns}/measure_lap", self.on_measure_lap)
        self.create_service(ResetOdometry, f"{ns}/reset_odometry", self.on_reset_odometry)
        if SetParms is not None:
            self.create_service(SetParms, f"{ns}/parameters", self.on_parameters)
        self.start_pub = self.create_publisher(Bool, f"{ns}/start_request", 10)
        self.estop_pub = self.create_publisher(Bool, f"{ns}/robot_estop", 10)
        self.create_service(Trigger, f"{ns}/sim/press_start", self.on_press_start)
        self.create_service(Trigger, f"{ns}/sim/press_stop", self.on_press_stop)
        self.dt = 1.0 / self.rate_hz
        self.create_timer(self.dt, self.tick)
        self.life = 0               # PLC LIFE(DM000)
        self.plc_port = PlcPort(int(p("plc_port", int(plc_port)).value), self.dm_words)
        self.plc_port_wanted = self.plc_port.port > 0
        if self.plc_port_wanted and not self.param("plc_fail"):
            if self.plc_port.start():
                self.get_logger().info(f"PLC 포트 127.0.0.1:{self.plc_port.port} 를 열었습니다(읽기만)")
            else:
                self.get_logger().warning(f"PLC 포트 {self.plc_port.port} 를 못 열었습니다 — {self.plc_port.error}")
        self.diag_pub = None
        if DiagnosticArray is not None:
            self.diag_pub = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
            self.create_timer(0.1, self.publish_diagnostics)
        self.get_logger().info(f"차량 모의기 시작 — {ns}/robot_status, {ns}/robot_control, {ns}/set_job, "
                               f"{ns}/manual_command, {ns}/lift_control, {ns}/measure_lap, {ns}/reset_odometry")

    def publish_diagnostics(self) -> None:
        """AGV 노드처럼 PLC 피드백 진단에 mode(DM001)를 싣는다 — PLC 가 끊기면 mode 를 뺀다."""
        if self.diag_pub is None:
            return
        status = DiagnosticStatus(name=PLC_FEEDBACK_NAME, hardware_id="vehicle_sim")
        status.values = [KeyValue(key="connection_generation", value="1")]
        if not bool(self.param("plc_fail")):
            feedback = {
                "life": self.life, "mode": self.mode, "state": STATE_CODES.get(self.state, 0),
                "busy": self.state == "INITIALIZE",                       # AGV_BUSY(DM003)
                "error_code": self.error_code, "estop": self.estop_now, "outrig": self.hold == "SET",
                "auto_ready": self.auto_ready, "feedback_speed_mmps": round(self.speed * 1000),
                "obstacle_stop": bool(self.param("obstacle_stop")), "obstacle_slow": bool(self.param("obstacle_slow")),
                "battery_soc_percent": float(self.param("battery_pct")), "charging": bool(self.param("charging")),
            }
            status.values.extend(KeyValue(key=key, value=str(value)) for key, value in feedback.items())
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.status = [status]
        self.diag_pub.publish(msg)

    def dm_words(self) -> list[int]:
        """지금 상태를 PLC DM000~130 워드로 — PLC 포트가 읽기에 답하는 값(AGV 노드 decode_* 와 같은 단위)."""
        words = [0] * PLC_WORDS

        def dint(address: int, value: float) -> None:
            raw = round(value) & 0xFFFFFFFF
            words[address:address + 2] = [raw & 0xFFFF, raw >> 16]

        words[0:5] = [self.life, self.mode, STATE_CODES.get(self.state, 0), int(self.state in ("RUNNING", "INITIALIZE")),
                      self.error_code]
        for i in range(4):
            dint(5 + 2 * i, self.odometer * 1000)
            dint(13 + 2 * i, self.speed * 1000)
        words[25] = int(self.hold == "SET")
        dint(26, self.lift_h * 1000)
        words[30], words[31] = int(self.estop_now), int(self.auto_ready)
        words[32], words[33] = round(self.speed * 1000) & 0xFFFF, int(self.lift_moving)
        words[50] = int(bool(self.param("obstacle_stop"))) | 2 * int(bool(self.param("obstacle_slow")))
        words[60], words[62] = round(float(self.param("battery_pct")) * 10), int(bool(self.param("charging")))
        return words

    def _follow_plc_port(self) -> None:
        """PLC 끊김(plc_fail)이면 포트도 닫고, 풀리면 다시 연다 — RCS 「PLC 포트 확인」도 함께 실패 · 성공한다."""
        if not self.plc_port_wanted:
            return
        if bool(self.param("plc_fail")):
            self.plc_port.stop()
        elif not self.plc_port.listening and not self.plc_port.error:
            self.plc_port.start()

    def destroy_node(self) -> bool:
        self.plc_port.stop()
        return super().destroy_node()

    # ------------------------------------------------------------ 공통 판정
    def param(self, name: str):
        return self.get_parameter(name).value

    @property
    def mode(self) -> int:
        return int(self.param("mode"))

    @property
    def estop_now(self) -> bool:
        """PLC(차량) 비상정지 — estop 파라미터."""
        return bool(self.param("estop"))

    @property
    def auto_ready(self) -> bool:
        """PLC 자동 운전 준비(DM031) — false 면 외부 정지(자동 운전 불가)."""
        return bool(self.param("auto_ready"))

    @property
    def moving(self) -> bool:
        return self.state == "RUNNING" or self.guide_left > 0 or any(self.jog)

    @property
    def lift_moving(self) -> bool:
        return self.lift_target is not None and abs(self.lift_target - self.lift_h) > 1e-6

    @property
    def job_pending(self) -> bool:
        """등록했지만 아직 도착 · 끝 · 취소되지 않은 작업이 있다."""
        return self.job is not None and not self.job_done

    def _blocked(self, manual: bool = False) -> str:
        """움직이는 명령을 받을 수 없는 까닭(AGV 노드 permit · check_motion 과 같은 글) — 없으면 빈 글자.

        수동 명령(manual_command)은 외부 정지(DM031 0)를 보지 않는다(AGV 판 2026-12-14 require_auto_ready=False).
        """
        if self.error_code:
            return f"vehicle fault {self.error_code}"
        if self.estop_now or bool(self.param("obstacle_stop")):
            return "motion blocked by E-STOP, obstacle or initialization"
        if not manual and not self.auto_ready:
            return "external STOP active (DM031=0)"
        return ""

    def _cause_active(self) -> bool:
        """리셋해도 풀 수 없는 원인이 남아 있다."""
        return (self.plc_state != "CONNECTED" or bool(int(self.param("fault_code")))
                or self.estop_now or bool(self.param("obstacle_stop")))

    # ------------------------------------------------------------ 서비스
    def on_set_job(self, req, res):
        res.success, res.message = False, self._blocked()
        if res.message:
            return res
        if (self.mode != AUTO or self.state not in ("STOP", "HOLD", "FINISH") or self.moving
                or self.lift_moving):
            res.message = "set_job requires idle automatic mode"
        elif self.job_pending or not req.job_id.strip() or req.job_id in self.used_ids:
            res.message = "busy, missing or duplicate job_id"
        elif not (0 <= req.set_speed <= 0.98 and req.radius > 0 and req.standoff >= 0):
            res.message = "invalid speed, radius or standoff"
        else:
            self.used_ids.add(req.job_id)
            self.job, self.job_done = req, False
            self.set_dist, self.mv_dist = float(req.set_dist), 0.0
            self.standoff = float(req.standoff)
            self.radius = float(req.radius)
            self.lap_state = "IDLE"
            if self.state == "FINISH":
                self.leave_finish = True
            res.success, res.message = True, "accepted"
        return res

    def on_measure_lap(self, req, res):
        """캘리브레이션 주행 — LAP 은 expected_dist 만큼 바로 출발, ALIGN 은 align_s 동안 정렬만 한다."""
        res.success = False
        mode = (getattr(req, "mode", "") or "LAP").strip().upper()
        if mode not in ("LAP", "ALIGN"):
            res.message = "unknown calibration mode"
            return res
        if not bool(self.param("lap_supported")):
            res.message = "QR origin and alignment completion feedback unavailable"
            return res
        res.message = self._blocked()
        if res.message:
            return res
        if (self.mode != AUTO or self.state not in ("STOP", "FINISH") or self.hold != "RELEASE"
                or self.job_pending or self.moving or self.lift_moving):
            res.message = "measure_lap requires idle automatic mode with released outriggers"
            return res
        if mode == "LAP" and float(req.expected_dist) <= 0:
            res.message = "expected_dist must be positive for LAP"
            return res
        dist = float(req.expected_dist) if mode == "LAP" else 0.0
        self.job = SetJob.Request(job_id=req.job_id, set_dist=dist, set_speed=float(req.speed),
                                  standoff=float(req.standoff), radius=max(self.radius, 0.0))
        self.job_done = False
        self.set_dist, self.mv_dist = dist, 0.0
        self.standoff = float(req.standoff)
        self.lap_state, self.lap_origin_ok, self.lap_error = "RUNNING", False, ""
        self.align_left = max(self.align_s, self.dt) if mode == "ALIGN" else 0.0
        self.leave_finish = False
        self.state = "RUNNING"
        res.success, res.message = True, "accepted"
        return res

    def on_control(self, req, res):
        res.success, res.message = False, ""
        state = req.state or ""
        if state not in ("", "STOP", "RUNNING", "PAUSE", "FINISH") or req.reset > 1 or req.job_cancel > 1:
            res.message = "invalid robot_control request"
            return res
        if (req.reset or req.job_cancel) and state in ("RUNNING", "FINISH"):
            res.message = f"{state} conflicts with reset or cancel"
            return res
        if state == "FINISH":
            return self._finish(res)
        if not req.job_cancel and self.state == "FINISH" and state in ("STOP", "PAUSE"):
            res.message = "FINISH waits for a new job or job_cancel"
            return res
        if req.job_cancel or state in ("STOP", "PAUSE"):
            self._stop(pause=state == "PAUSE" and not req.job_cancel, discard=bool(req.job_cancel))
        if req.reset:
            if self._cause_active():
                res.message = "reset cause still active"
                return res
            if self.moving or self.lift_moving or self.state not in ("STOP", "HOLD", "PAUSE", "ERROR"):
                res.message = "reset requires stationary state"
                return res
            self.error_code, self.error_msg = 0, ""
            if self.state == "ERROR":
                self.state = "HOLD" if self.hold == "SET" and self.job_done else "STOP"
        if state == "RUNNING":
            blocked = self._blocked()
            if blocked:
                res.message = blocked
                return res
            if self.guide_left > 0:
                res.message = "guide alignment after arrival is active"
                return res
            if self.mode != AUTO or self.job is None or self.job_done or self.lift_moving:
                res.message = "no resumable automatic drive job"
                return res
            if self.job.set_dist != 0 and self.job.set_speed == 0:
                res.message = "a nonzero drive distance requires positive speed"
                return res
            if self.state not in ("STOP", "PAUSE") or self.hold == "SET" or self.outrigger_goal:
                res.message = "release outriggers and stop or pause before RUNNING"
                return res
            self.state = "RUNNING"
            if self.lap_state == "PAUSED":
                self.lap_state = "RUNNING"
        res.success, res.message = True, "accepted"
        return res

    def _stop(self, pause: bool, discard: bool) -> None:
        """STOP · PAUSE · job_cancel — 움직임을 멈춘다. 작업은 discard 일 때만 버린다."""
        was_running = self.state == "RUNNING" or self.guide_left > 0
        self.guide_left = 0.0       # 정렬을 접는다 — 재개(RUNNING)하면 도착 판정 뒤 다시 정렬한다
        self.speed = 0.0
        self.jog = (0.0, 0.0)
        if self.lift_target is not None:
            self.lift_state = "PAUSE" if pause else "STOP"
        self.lift_target = None
        if self.lap_state in ("RUNNING", "PAUSED"):
            if pause:
                self.lap_state = "PAUSED"
            else:
                self.lap_state, self.lap_error = "FAILED", "stopped"
                discard = True
        if discard:
            self.job, self.job_done = None, False
            self.set_dist = self.mv_dist = 0.0
            self.align_left = 0.0
        if self.state in ("RUNNING", "PAUSE", "FINISH", "HOLD", "STOP"):
            if pause and (was_running or self.state == "PAUSE"):
                self.state = "PAUSE"
            elif self.state != "ERROR":
                self.state = "STOP"

    def _finish(self, res):
        res.message = self._blocked()
        if res.message:
            return res
        if (self.mode != AUTO or self.state not in ("STOP", "HOLD", "PAUSE", "FINISH")
                or self.moving or self.lift_moving or abs(self.speed) > 1e-6):
            res.message = "FINISH requires stationary automatic mode and idle lift"
            return res
        if self.job is not None:
            self.job_done = True
        if self.lap_state in ("RUNNING", "PAUSED"):
            self.lap_state, self.lap_error = "FAILED", "finished"
        self.leave_finish = False
        if self.hold == "SET" or self.outrigger_goal == "SET":
            self._start_outrigger("RELEASE")
            self.after_outrigger = "FINISH"
        else:
            self.state = "FINISH"
        res.success, res.message = True, "accepted"
        return res

    def _lift_goal(self, height: float) -> float:
        """리프트가 실제로 설 높이 — lift_stop_error 만큼 모자라게(PLC 가 목표 옆에 세우는 것 흉내)."""
        error = float(self.param("lift_stop_error"))
        if error <= 0 or abs(height - self.lift_h) <= error:
            return height
        return height - math.copysign(error, height - self.lift_h)

    def _lift_refusal(self, height: float, speed: float, manual: bool) -> str:
        """리프트를 못 움직이는 까닭(없으면 빈 글자) — AGV 노드 set_lift 와 같다."""
        blocked = self._blocked(manual=manual)
        if blocked:
            return blocked
        if self.mode == AUTO and self.state != "HOLD":
            return "lift requires PLC HOLD (DM002=2)"
        if self.hold != "SET":
            return "lift requires secured outriggers (DM025)"
        if self.state not in ("STOP", "HOLD") or self.moving:
            return "lift requires stopped and secured vehicle"
        if any(self.jog):
            return "manual switches are active"
        if not (math.isfinite(height) and 0.0 <= height <= self.lift_max):
            return "lift height out of range"
        if not manual and self.mode == AUTO and not (0.0 < speed <= self.max_lift_speed):
            return "automatic lift speed out of range"
        return ""

    def on_lift(self, req, res):
        """lift_control(SetMvLift) — 자동 모드는 set_speed, 수동 모드는 PLC 속도(lift_speed)."""
        height, speed = float(req.set_height), float(req.set_speed)
        refusal = "lift requires stopped and secured vehicle" if not req.job_id else ""
        refusal = refusal or self._lift_refusal(height, speed, manual=False)
        if refusal:
            res.success, res.message = False, refusal
            return res
        self.lift_rate = speed if self.mode == AUTO else self.lift_speed
        self.lift_target = self._lift_goal(height)
        self.lift_job_id = req.job_id
        self.lift_state = "RUNNING"
        res.success, res.message = True, "accepted"
        return res

    def on_reset_odometry(self, req, res):
        """위치(position x · y · yaw)를 받은 값으로 다시 맞춘다 — 서 있고 끝나지 않은 작업이 없을 때만."""
        res.success = False
        if (self.error_code or self.state not in ("STOP", "HOLD") or self.job_pending
                or self.moving or self.lift_moving):
            res.message = "odometry reset requires a stationary vehicle without a pending drive"
            return res
        if not all(map(math.isfinite, (req.x, req.y, req.yaw))):
            res.message = "nonfinite pose"
            return res
        self.odometer, self.pos_y, self.yaw = float(req.x), float(req.y), float(req.yaw)
        res.success, res.message = True, "accepted"
        return res

    def on_manual(self, req, res):
        """AGV 노드 set_manual(2026-12-14 판)과 같은 순서로 거절한다."""
        res.success, res.message = False, self._blocked(manual=True)
        if res.message:
            return res
        if self.mode == AUTO:
            # AGV 판 2026-12-15 — 자동 모드의 manual_command 는 초기화 하나만, 차량 · 리프트가 서 있을 때만.
            if req.cmd_init != 1:
                res.message = "AUTO only accepts cmd_init=1 through manual_command"
                return res
            if self.state not in ("STOP", "HOLD") or self.moving or self.lift_moving:
                res.message = "AUTO initialization requires stationary STOP or HOLD and idle lift"
                return res
        elif (self.mode not in (COBOT_MANUAL, DRIVE_MANUAL)
                or (not req.cmd_mv_lift and self.state not in ("STOP", "HOLD"))):
            res.message = "manual mode required"
            return res
        if self.mode == DRIVE_MANUAL and (req.cmd_outrg_set or req.cmd_mv_lift):
            res.message = "outrigger and manual lift require COBOT Manual mode"
            return res
        if req.cmd_init not in (0, 1) or req.cmd_outrg_set not in (0, 1, 2) or req.cmd_mv_lift not in (0, 1):
            res.message = "invalid manual selector"
            return res
        if (req.cmd_mv_fwd and req.cmd_mv_rear) or (req.cmd_trn_left and req.cmd_trn_right):
            res.message = "opposing manual commands"
            return res
        travel = any((req.cmd_mv_fwd, req.cmd_mv_rear, req.cmd_trn_left, req.cmd_trn_right))
        if travel and (self.mode != DRIVE_MANUAL or self.hold == "SET" or req.cmd_outrg_set
                       or req.cmd_mv_lift or self.lift_moving):
            res.message = "drive requires DRIVE Manual mode and released outriggers"
            return res
        if req.cmd_init and (travel or req.cmd_outrg_set or req.cmd_mv_lift or self.lift_moving):
            res.message = "initialization requires a separate request and idle lift"
            return res
        if req.cmd_init and self.init_left > 0:
            res.message = "initialization write pending"
            return res
        if req.cmd_outrg_set == 1 and (self.lift_moving or self.lift_h > 0.0):
            # 리프트가 0 mm 이하에 서 있어야 푼다(AGV lift_parked, 2026-12-23 — 처진 음수 포함).
            res.message = "outrigger release requires lift height 0 mm or below (DM026~027) and idle lift (DM033=0)"
            return res
        if req.cmd_outrg_set and (req.cmd_mv_lift or abs(self.speed) > 1e-6):
            res.message = "outrigger requires stationary wheels and no simultaneous lift request"
            return res
        if req.cmd_outrg_set and self.lift_moving and not (req.cmd_outrg_set == 2 and self.hold == "SET"):
            res.message = "outrigger blocked: lift target is still active"
            return res
        if req.cmd_mv_lift:
            refusal = self._lift_refusal(float(req.lift_height), 0.0, manual=True)
            if refusal:
                res.message = refusal
                return res
            self.lift_rate = self.lift_speed          # 수동 속도는 PLC 가 정한다
            self.lift_target = self._lift_goal(float(req.lift_height))
            self.lift_job_id = "manual"
            self.lift_state = "RUNNING"
        fwd = (1.0 if req.cmd_mv_fwd else 0.0) - (1.0 if req.cmd_mv_rear else 0.0)
        turn = (1.0 if req.cmd_trn_left else 0.0) - (1.0 if req.cmd_trn_right else 0.0)
        self.jog = (fwd * self.jog_speed, turn * self.turn_rate)
        self.jog_age = 0.0
        if req.cmd_outrg_set == 2:
            self._start_outrigger("SET")
        elif req.cmd_outrg_set == 1:
            self._start_outrigger("RELEASE")
        if req.cmd_init:
            self._begin_initialize()
        res.success, res.message = True, "accepted"
        return res

    def _begin_initialize(self) -> None:
        """PLC 초기화(DM105 → DM002 = 16) 흉내 — AGV 노드처럼 걸린 작업을 버리고 init_s 동안 INITIALIZE."""
        self.job, self.job_done = None, False
        self.set_dist = self.mv_dist = 0.0
        self.align_left = 0.0
        self.jog = (0.0, 0.0)
        self.lift_state = "STOP"
        self.state = "INITIALIZE"
        self.init_left = max(self.init_s, self.dt)

    def on_press_start(self, _req, res):
        """시험용 — 차량 「스타트」: 자동 운전 대기(DM031 = 1). start_request 는 상태 주기로 true 가 된다."""
        self.set_parameters([Parameter("auto_ready", value=True)])
        res.success, res.message = True, "auto_ready true"
        return res

    def on_press_stop(self, _req, res):
        """시험용 — 차량 「스톱」(외부 정지): DM031 = 0. 차량이 서고 자동 명령을 거절한다."""
        self.set_parameters([Parameter("auto_ready", value=False)])
        res.success, res.message = True, "auto_ready false"
        return res

    def _parms_blocked(self) -> str:
        """형상값을 받을 수 없는 까닭(AGV 노드 set_geometry_parameters 와 같은 글) — 외부 정지(DM031 0)는 막지 않는다."""
        if self.error_code:
            return f"vehicle fault {self.error_code}"
        if self.estop_now or bool(self.param("obstacle_stop")):
            return "parameters blocked by E-STOP, obstacle or initialization"
        return ""

    def on_parameters(self, req, res):
        """형상값(SetParms) — AGV 노드 set_geometry_parameters 와 같은 조건으로 받는다(DM031 0 이어도 서 있으면 받는다)."""
        res.success, res.message = False, self._parms_blocked()
        if res.message:
            return res
        values = {"body_offset": float(req.body_offset), "standoff": float(req.standoff),
                  "radius": float(req.radius)}
        if (self.job_pending or self.moving or self.lift_moving or self.align_left > 0
                or self.state not in ("STOP", "HOLD", "FINISH")):
            res.message = "parameters require a stationary vehicle without an active job"
            return res
        for name, value in values.items():
            if not math.isfinite(value) or value < 0 or (value == 0 and name == "radius"):
                res.message = f"{name} has an invalid value"
                return res
        self.parms = values
        res.success, res.message = True, "parameters accepted; PLC target write queued"
        return res

    # ------------------------------------------------------------ PLC 연결 · 오류
    def _plc_begin(self) -> None:
        self.plc_state = "CONNECTING"
        self.plc_retries += 1
        self.plc_timer = self.plc_connect_s

    def _plc_lost(self, why: str) -> None:
        """PLC 가 끊겼다 — 세우고 701 PLC_COMM_LOST 를 건다(다시 붙어도 reset 전까지 남는다)."""
        self.plc_state, self.plc_error = "FAILED", why
        self.plc_retry_left = self.plc_retry_s
        self._latch(701, f"701 PLC_COMM_LOST — {why}")

    def _plc_tick(self, dt: float) -> None:
        fail = bool(self.param("plc_fail"))
        if self.plc_state == "CONNECTED" and fail:
            self._plc_lost("모의 PLC 응답 없음")
        elif self.plc_state == "CONNECTING":
            self.plc_timer -= dt
            if self.plc_timer <= 0:
                if fail:
                    self._plc_lost(f"모의 PLC 응답 없음 (다시 시도 {self.plc_retries}회)")
                else:
                    self.plc_state, self.plc_error, self.plc_retries = "CONNECTED", "", 0
        elif self.plc_state == "FAILED" and self.plc_retry_s > 0:
            self.plc_retry_left -= dt
            if self.plc_retry_left <= 0:
                self._plc_begin()

    def _latch(self, code: int, text: str) -> None:
        if self.error_code == code:
            return
        self._stop(pause=False, discard=False)
        self.init_left = 0.0
        self.state, self.error_code, self.error_msg = "ERROR", code, text

    # ------------------------------------------------------------ 동작
    def _halt(self) -> None:
        """화면판 「정지」 — STOP 과 같다(작업은 둔다)."""
        self._stop(pause=False, discard=False)

    def _start_outrigger(self, goal: str) -> None:
        if self.hold == goal and self.outrigger_goal is None:
            return
        self.outrigger_goal = goal
        self.outrigger_timer = self.outrigger_s

    def _arrived(self) -> None:
        """작업이 끝까지 가서 섰다 — 거리가 있는 주행이면 STOP 에서 거리 센서 정렬부터 하고, 스스로 HOLD(아웃트리거 고정)."""
        self.speed = 0.0
        if self.set_dist != 0 and self.lap_state != "RUNNING" and not self.guide_done:
            self.state, self.guide_left = "STOP", max(self.guide_s, self.dt)
            return
        self.guide_done = False
        self.job_done = True
        if self.lap_state == "RUNNING":
            self.lap_state, self.lap_origin_ok = "DONE", True
        self.state = "STOP"
        if self.hold == "SET":
            self.state = "HOLD"
        else:
            self._start_outrigger("SET")
            self.after_outrigger = "HOLD"

    def _aligned(self) -> None:
        """QR 정렬(ALIGN)이 끝났다 — STOP 에 선다. 아웃트리거 고정(HOLD)은 RCS 가 이어서 시킨다."""
        self.speed = 0.0
        self.job_done = True
        self.lap_state, self.lap_origin_ok = "DONE", True
        self.state = "STOP"

    @property
    def outrigger_ratio(self) -> float:
        """아웃트리거 전체 내림 정도 0~1 (다리 3개 평균) — 화면이 쓴다."""
        return sum(self.legs) / len(self.legs)

    def snapshot(self) -> dict:
        """화면(vehicle_sim_ui)이 그릴 값 한 벌."""
        return {
            "state": self.state, "hold": self.hold, "mode": self.mode,
            "error_code": self.error_code, "error_msg": self.error_msg,
            "job_id": self.job.job_id if self.job is not None else "", "job_done": self.job_done,
            "set_dist": self.set_dist, "mv_dist": self.mv_dist, "speed": self.speed,
            "odometer": self.odometer, "y": self.pos_y, "yaw": self.yaw, "radius": self.radius,
            "lift_h": self.lift_h, "lift_max": self.lift_max,
            "lift_moving": self.lift_moving,
            "legs": list(self.legs), "outrigger_moving": self.outrigger_goal is not None,
            "jog": self.jog, "estop": self.estop_now, "auto_ready": self.auto_ready, "parms": dict(self.parms),
            "battery": float(self.param("battery_pct")), "obstacle_stop": bool(self.param("obstacle_stop")),
            "obstacle_slow": bool(self.param("obstacle_slow")), "plc_fail": bool(self.param("plc_fail")),
            "plc_port": self.plc_port.port if self.plc_port.listening else 0, "plc_port_error": self.plc_port.error,
            "plc_state": self.plc_state, "plc_error": self.plc_error, "plc_retries": self.plc_retries,
        }

    def tick(self) -> None:
        dt = self.dt
        self.life = (self.life + round(dt * 1000)) & 0xFFFF
        self._follow_plc_port()
        self._plc_tick(dt)
        fault = int(self.param("fault_code"))
        if fault and self.error_code != fault and self.error_code != 701:
            self._latch(fault, f"{fault} 모의 PLC 오류 {fault}")
        if (self.estop_now or bool(self.param("obstacle_stop")) or not self.auto_ready) and (
                self.moving or self.lift_target is not None):
            self._stop(pause=False, discard=False)
        if self.leave_finish and self.state == "FINISH":
            self.state = "STOP"
        self.leave_finish = False

        # 아웃트리거 다리: 전체 명령(고정 · 해제)의 목표로 함께 움직인다.
        leg_step = dt / max(self.outrigger_s, 1e-6)
        if self.outrigger_goal is not None:
            goal = 1.0 if self.outrigger_goal == "SET" else 0.0
            self.legs = [min(1.0, max(0.0, v + math.copysign(leg_step, goal - v)))
                         if abs(goal - v) > 1e-9 else goal for v in self.legs]
            self.outrigger_timer -= dt
            if self.outrigger_timer <= 0:
                self.hold = self.outrigger_goal
                self.outrigger_goal = None
                if self.after_outrigger and self.state != "ERROR":
                    self.state = self.after_outrigger
                self.after_outrigger = None

        if self.state == "INITIALIZE":
            self.init_left -= dt
            if self.init_left <= 1e-9:
                self.init_left = 0.0
                self.state = "STOP"
        elif self.guide_left > 0:
            self.guide_left -= dt
            if self.guide_left <= 1e-9:
                self.guide_left, self.guide_done = 0.0, True
                self._arrived()
        elif self.state == "RUNNING" and self.align_left > 0:
            # 곡판 QR 정렬 — 제자리에서 맞추기만 한다(주행 거리 0).
            self.speed = 0.0
            self.align_left -= dt
            if self.align_left <= 1e-9:
                self.align_left = 0.0
                self._aligned()
        elif self.state == "RUNNING" and self.job is not None:
            target_speed = float(self.job.set_speed) or self.default_speed
            if bool(self.param("obstacle_slow")):
                target_speed = min(target_speed, self.obstacle_slow_speed)
            remain = self.set_dist - self.mv_dist
            step = math.copysign(min(abs(remain), abs(target_speed) * dt), remain)
            self.mv_dist += step
            self.odometer += step
            self.speed = abs(step) / dt
            if abs(self.set_dist - self.mv_dist) < 1e-6:
                self.mv_dist = self.set_dist
                self._arrived()

        if self.state in ("STOP", "HOLD") and any(self.jog):
            self.jog_age += dt
            if self.jog_age > self.deadman_s:
                self.jog = (0.0, 0.0)
            v, w = self.jog
            self.odometer += v * dt
            self.yaw += w * dt
            self.speed = abs(v)
        elif self.state != "RUNNING":
            self.speed = 0.0

        if self.lift_target is not None and self.hold == "SET" and self.state != "ERROR":
            remain = self.lift_target - self.lift_h
            self.lift_h += math.copysign(min(abs(remain), self.lift_rate * dt), remain)
            if abs(self.lift_target - self.lift_h) < 1e-6:
                self.lift_h = self.lift_target
                self.lift_target = None
                self.lift_state = "FINISH"
        if self.state == "ERROR" and self.lift_state in ("RUNNING", "PAUSE"):
            self.lift_state = "STOP"               # 오류로 섰다 — 차량 state ERROR 가 까닭을 알린다

        self.estop_pub.publish(Bool(data=self.estop_now))
        if self.plc_state == "CONNECTED":
            # AGV 노드처럼 PLC 값이 있을 때만 DM031 지금 값을 낸다(701 이면 내지 않는다).
            self.start_pub.publish(Bool(data=self.auto_ready))
        msg = RobotStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "odom"
        msg.state = self.state
        msg.hold = self.hold
        msg.error_code = self.error_code
        msg.error_msg = self.error_msg
        msg.job_id = self.job.job_id if self.job is not None else ""
        if self.lift_target is not None and self.lift_job_id:
            msg.job_id = self.lift_job_id
        msg.set_dist = self.set_dist
        msg.mv_dist = self.mv_dist
        msg.speed = self.speed
        msg.sen1_dist = 0.5
        msg.sen2_dist = 0.5
        msg.position.x = self.odometer
        msg.position.y = self.pos_y
        msg.position.yaw = self.yaw
        msg.lift_h = self.lift_h
        if hasattr(msg, "lift_state"):             # 옛 vehicle_interfaces 빌드에는 없다
            msg.lift_state = self.lift_state
        msg.battery_pct = int(self.param("battery_pct"))
        msg.charging = bool(self.param("charging"))
        msg.estop = self.estop_now
        msg.obstacle_stop = bool(self.param("obstacle_stop"))
        # 수평은 아웃트리거가 고정돼 있을 때만 맞는다(AGV 노드는 아직 -1 모름으로 낸다).
        msg.level_state = 1 if self.hold == "SET" else 0
        msg.standoff_meas = self.standoff
        msg.lap_state = self.lap_state
        msg.lap_path_m = self.mv_dist if self.lap_state != "IDLE" else 0.0
        msg.lap_origin_ok = self.lap_origin_ok
        msg.lap_error = self.lap_error
        self.pub.publish(msg)


def main() -> None:
    notes = apply_rcs_environment()
    rclpy.init()
    node = VehicleSim(plc_port=PLC_PORT)
    for note in notes:
        node.get_logger().warning(note)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
