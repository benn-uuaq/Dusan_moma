import math
import os
import threading
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from std_msgs.msg import Bool, String, Int32, Int32MultiArray, Float32MultiArray
from std_srvs.srv import Trigger

from elite_robot_controller import register_map
# 방금 만든 robot.py 내부 모듈 정상 참조 조치
from elite_robot_controller.robot.robot_driver import (
    AlarmManager, Robot_29999, Robot_30001, Robot_modbus,
)


def _indent(text, levels):
    """스크립트 줄마다 두 칸씩 levels 번 들여쓴다."""
    pad = "  " * levels
    return "".join(pad + line + "\n" for line in text.splitlines())


def _max_joint_gap(name, target):
    """mh_q 와 target 관절값의 가장 큰 차이 [rad] 를 name 에 담는 스크립트."""
    return (
        f"{name} = 0\n"
        "mh_i = 0\n"
        "while (mh_i < 6):\n"
        f"  mh_d = mh_q[mh_i] - {target}[mh_i]\n"
        "  if (mh_d < 0):\n"
        "    mh_d = -mh_d\n"
        "  end\n"
        f"  if (mh_d > {name}):\n"
        f"    {name} = mh_d\n"
        "  end\n"
        "  mh_i = mh_i + 1\n"
        "end\n"
    )


class RobotControlNode(Node):
    # 레지스터 주소는 config/modbus_registers.json에서만 관리한다.
    # 주소가 아직 없는 항목은 요청을 거부해 엉뚱한 레지스터에 쓰지 않는다.

    def __init__(self):
        super().__init__('robot_control_node')

        self.declare_parameter('robot_ip', '192.168.227.134')
        self.declare_parameter('register_map', '')
        # 502는 리눅스에서 권한이 필요해 시뮬레이터 시험용으로 바꿀 수 있게 뺐다.
        self.declare_parameter('modbus_port', 502)
        # 조그 속도는 레지스터 307(속도 비율 %)을 그대로 쓴다. 단위가 달라서
        # 아래 값을 100 % 기준으로 두고 비율만큼 줄인다.
        #   speedj  qd [rad/s], a [rad/s^2]   (스크립트 매뉴얼 3.1.26)
        #   speedl  xd [m/s],   a [m/s^2]     (스크립트 매뉴얼 3.1.27)
        self.declare_parameter('jog_joint_speed_max', 0.50)    # rad/s
        self.declare_parameter('jog_tcp_speed_max', 0.10)      # m/s
        self.declare_parameter('jog_tcp_rot_speed_max', 0.50)  # rad/s
        self.declare_parameter('jog_accel_max', 1.00)          # speedj rad/s^2
        # TCP 조그(speedl) 가속도 [m/s^2]. 직선 동작 운영 기준 400 mm/s^2.
        self.declare_parameter('jog_tcp_accel_max', 0.40)
        # speedj/speedl 의 t. 이 시간이 지나면 로봇이 스스로 멈춘다.
        # UI는 버튼을 누른 순간 딱 한 번만 명령을 보낸다(2026-08-31 이전에는
        # held 동안 짧은 간격으로 되풀이했는데, 그때마다 로봇이 새 스크립트를
        # 실행하느라 STOPPED→RUNNING을 반복해 움직임이 덜컹거렸다). 실제
        # 정지는 손을 뗄 때 나가는 29999 stop이 맡으므로, 이 값은 "혹시 그
        # stop 신호가 아예 안 왔을 때"의 안전 타임아웃일 뿐이다 — 평소 조그
        # 조작을 방해하지 않을 만큼 넉넉하게 잡는다.
        self.declare_parameter('jog_hold_time', 3.0)
        # 홈 판정 허용 오차 [rad]. 태스크의 home_tol_j 와 같은 값이다.
        self.declare_parameter('home_tol_j', 0.02)
        # 이미 홈으로 본 뒤 **홈에서 벗어났다**고 볼 허용 오차 [rad] (2026-10-19).
        # 차량 · 리프트가 움직이는 동안 팔이 조금 흔들려도 홈을 지키게, 들어올 때
        # (home_tol_j)보다 넉넉하게 둔다 — 관절마다 약 3도. 이보다 크게 움직이면
        # 펴진 것으로 보고 276 을 내린다(RCS 가 이동을 멈추고 E2003 을 낸다).
        self.declare_parameter('home_leave_tol_j', 0.05)
        # 홈으로 보는 관절 오차 [도] (2026-11-12). RCS 에 저장한 홈과 펜던트 홈이 조금
        # 다르면(같은 자리를 따로 티칭 · 관절값 반올림) 펜던트로 홈에 둔 팔을 홈이 아니라고
        # 봐 홈 이동 · 차량 이동이 막혔다. 관절마다 이 안쪽이면 홈이다 — home_tol_j 보다
        # 작으면 home_tol_j 를 쓴다.
        self.declare_parameter('home_near_tol_deg', 3.0)
        # 로봇의 Home_joint 를 29999 로 다시 읽어 오는 간격 [s].
        self.declare_parameter('home_refresh_s', 60.0)
        robot_ip = self.get_parameter('robot_ip').get_parameter_value().string_value
        map_path = self.get_parameter('register_map').get_parameter_value().string_value
        self.registers = register_map.load(map_path or None)

        self.robot_ip = robot_ip
        self.robot_dash = Robot_29999(robot_ip, 29999)
        self.robot_primary = Robot_30001(robot_ip, 30001)
        modbus_port = self.get_parameter('modbus_port').get_parameter_value().integer_value
        self.robot_modbus = Robot_modbus(robot_ip, modbus_port)
        self.alarm_mgr = AlarmManager()
        self.connected = False
        # 연결 감시. 로봇 쪽 Modbus 읽기가 LINK_FAIL_LIMIT 주기 연속으로 실패하면
        # 끊긴 것으로 보고 connected 를 내린다. 운영자가 '연결 해제'를 누르지
        # 않았다면(_want_connected) 배경 스레드가 RECONNECT_S 마다 다시 붙는다.
        self._want_connected = True
        self._link_fails = 0
        self._connect_lock = threading.Lock()
        # 채널별 연결 상태(2026-11-24). 하나라도 끊기면 connected 를 내리고 어느 포트인지 알린다
        # (robot/status/link_detail). 30001 · 29999 만 끊겼으면 Modbus 감시는 계속하고 그 채널만 다시 붙인다.
        self._links = dict.fromkeys(self.LINK_NAMES, False)
        self._last_dash_check = 0.0
        self._last_partial_retry = 0.0
        # 로봇 자체 속도 비율 [%]. 조그 속도도 이 값을 따른다.
        self.speed_ratio = 100
        # 마지막으로 읽은 레지스터 값(publish_code) · 관절값 [mrad].
        self._last_codes = {}
        self._last_joint_mrad = None
        # 29999 로 읽어 둔 로봇 변수(Home_joint · Standby_joint)와 읽은 때.
        # 태스크가 안 돌 때 276 을 직접 판정하고, 홈 이동 경로를 정한다.
        self._joint_variables = {}

        # 발행할 토픽 정의
        self.pub_robot_mode = self.create_publisher(Int32, 'robot/status/robot_mode', 10)
        self.pub_control_method = self.create_publisher(Int32, 'robot/status/control_method', 10)
        self.pub_op_mode = self.create_publisher(Int32, 'robot/status/operation_mode', 10)
        self.pub_tcp_pose = self.create_publisher(Float32MultiArray, 'robot/status/tcp_pose', 10)
        self.pub_tcp_pose_zero = self.create_publisher(
            Float32MultiArray, 'robot/status/tcp_pose_zero', 10)
        self.pub_joint_position = self.create_publisher(
            Float32MultiArray, 'robot/status/joint_position', 10)
        self.pub_alarm = self.create_publisher(String, 'robot/status/alarms', 10)
        # 로봇 안전정지(보호 정지 · 안전 IO 정지 — 비상정지와 다르다, 2026-11-17). 차량이 움직이는
        # 동안 PLC 가 걸고, 차량이 서면 안전재설정으로 푼다. 1 = 안전정지 중. 바뀔 때 · 주기마다 낸다.
        self.pub_safety_stop = self.create_publisher(Int32, 'robot/status/safety_stop', 10)
        # 30001 safety_mode 원값(2026-12-01) — RCS 알람 복구가 보호정지 · 팔 꺼진 오류를 가른다. 모르면 -1.
        self.pub_safety_mode = self.create_publisher(Int32, 'robot/status/safety_mode', 10)
        # 30001 robot_mode 원값(2026-12-18) — 레지스터 66(robot/status/robot_mode)과 맞대어 본다. 세이프가드가 풀린
        # 뒤 66 만 보고 브레이크 잠김(IDLE)으로 판단해 태스크를 안 보낸 일이 있었다. 모르면 -1.
        self.pub_primary_robot_mode = self.create_publisher(
            Int32, 'robot/status/primary_robot_mode', 10)
        # 로봇 컨트롤러 비상정지(티치 펜던트 · 컨트롤러 비상정지 버튼 · 외부 비상정지 입력, 2026-11-18).
        self.pub_estop = self.create_publisher(Int32, 'robot/status/estop', 10)
        self.pub_connected = self.create_publisher(Bool, 'robot/status/connected', 10)
        # 어느 포트가 끊겼는지 · 다시 붙었는지(2026-11-24) — 「끊김 30001(Primary): 까닭」 · 「다시 연결됨 …」.
        self.pub_link_detail = self.create_publisher(String, 'robot/status/link_detail', 10)
        # 레지스터에 쓰지 못했거나, 태스크가 도는데도 보낸 값이 안 보일 때만 낸다(2026-12-22).
        self.pub_write_fault = self.create_publisher(String, 'robot/status/write_fault', 10)
        # 로봇 태스크가 쓰는 스캔 진행 상태(290~298). 운영 UI의 격자 순회가
        # 이 값으로 한 셀의 완료(state==5 && finished==1)를 판정한다.
        self.pub_scan_state = self.create_publisher(Int32MultiArray, 'robot/status/scan_state', 10)
        # 스캔 중 호 위 위치(286/287). ERUT 에 실제 검사 좌표를 알리는 데 쓴다.
        self.pub_scan_arc = self.create_publisher(
            Int32MultiArray, 'robot/status/scan_arc', 10)
        # 스캔 구간(277: 0 없음 / 1 전진 / 2 줄 바꿈 / 3 후진). 태스크가 움직이기 전에
        # 쓴다 — RCS 가 ERUT 에 이동 방향(evt/motion)을 미리 알리는 데 쓴다.
        self.pub_scan_segment = self.create_publisher(
            Int32MultiArray, 'robot/status/scan_segment', 10)
        # 로봇 컨트롤러가 주는 태스크 상태(1 실행 중, 2 일시 중지, 3 중지됨).
        # 29999로 물으면 매번 명령을 던져야 하므로 Modbus로 상시 읽는다.
        self.pub_task_state = self.create_publisher(Int32, 'robot/status/task_state', 10)
        # 로봇이 홈에 있는지(레지스터 276). 태스크가 제어주기마다 쓰고,
        # 태스크가 안 돌 때는 이 노드가 대신 관리한다(조그 0 / 홈 도착 1).
        # RCS 는 이 값과 태스크 상태를 같이 보고 차량·리프트를 움직인다.
        self.pub_home_flag = self.create_publisher(Int32, 'robot/status/at_home', 10)
        # 팔 받침대 상태(레지스터 360, 2026-11-26) — 받침대 태스크(dus6_park / dus6_unpark)가 쓴다.
        # 1 올리는 중 · 2 받침대 위 · 3 홈으로 가는 중 · 4 홈 복귀(ready) · 9 위치 미저장 · 0 모름.
        # RCS 는 2 면 차량 주행만 허가하고(리프트 · 로봇 작업은 홈에서만), 홈 명령은 되돌리기로 간다.
        self.pub_arm_park = self.create_publisher(Int32, 'robot/status/arm_park', 10)
        self.pub_attach_state = self.create_publisher(Int32, 'robot/status/attach_state', 10)
        # 로봇이 실제로 쓰고 있는 속도 비율[%]. 펜던트에서 바꿔도 여기로 나온다.
        self.pub_speed_scale = self.create_publisher(Int32, 'robot/status/speed_scale', 10)
        # 디지털 입출력 비트묶음(레지스터 0 = 표준 DI, 2 = 표준 DO).
        # 한 레지스터가 16비트고 비트 0 부터 IO 번호에 대응한다.
        self.pub_digital_in = self.create_publisher(Int32, 'robot/status/digital_in', 10)
        # 레지스터 1 = Config 입력 + 툴 입력(xxxxTTTTCCCCCCCC). CI0 · CI1 자동 모드 세이프가드 정지(B접점) ·
        # CI4 · CI5 세이프가드 재설정(2026-12-14), 비트 8~10 툴 입력 T0 5축 홀더 밀착 · T1 8축 홀더 밀착 · T2 밀착 리미트.
        self.pub_config_digital_in = self.create_publisher(
            Int32, 'robot/status/config_digital_in', 10)
        self.pub_digital_out = self.create_publisher(Int32, 'robot/status/digital_out', 10)
        # 3점 측정 결과(300~305)와 접촉 자세(330~355). ERUT 캘리브레이션이
        # 이 값으로 실제 벽 반지름을 재 오차를 계산한다.
        self.pub_probe_result = self.create_publisher(
            Int32MultiArray, 'robot/status/probe_result', 10)
        self.pub_probe_poses = self.create_publisher(
            Int32MultiArray, 'robot/status/probe_poses', 10)

        # 연결과 해제도 서비스로 노출해 운영 UI에서 다룰 수 있게 한다.
        self.create_service(Trigger, 'robot/dashboard/connect', self.cb_connect)
        self.create_service(Trigger, 'robot/dashboard/disconnect', self.cb_disconnect)

        # 대시보드 명령 서비스 매핑
        self.create_service(Trigger, 'robot/dashboard/robot_mode', self.cb_dash_mode)
        self.create_service(Trigger, 'robot/dashboard/status', self.cb_dash_status)
        self.create_service(Trigger, 'robot/dashboard/power_on', self.cb_dash_power_on)
        self.create_service(Trigger, 'robot/dashboard/power_off', self.cb_dash_power_off)
        self.create_service(Trigger, 'robot/dashboard/brake_release', self.cb_dash_brake)
        # 알람 복구(2026-12-01) — RCS 리셋(ERUT reset · 알람 리셋)이 로봇 상태를 보고 고른다.
        self.create_service(Trigger, 'robot/dashboard/close_safety_dialog',
                            self.cb_dash_close_safety_dialog)
        self.create_service(Trigger, 'robot/dashboard/unlock_protective_stop',
                            self.cb_dash_unlock_protective_stop)
        self.create_service(Trigger, 'robot/dashboard/safety_reset', self.cb_dash_safety_reset)
        self.create_service(Trigger, 'robot/dashboard/play', self.cb_dash_play)
        # 태스크를 불러와 틀되, 불러왔는지 · 실제로 도는지 확인하고 안 되면 다시 한다(2026-12-03).
        self.create_service(Trigger, 'robot/dashboard/start_scan_task', self.cb_start_scan_task)
        self.create_service(Trigger, 'robot/dashboard/start_mark_task', self.cb_start_mark_task)
        self.create_service(Trigger, 'robot/dashboard/remote_control_on',
                            self.cb_dash_remote_on)
        self.create_service(Trigger, 'robot/dashboard/pause', self.cb_dash_pause)
        self.create_service(Trigger, 'robot/dashboard/stop', self.cb_dash_stop)
        # 태스크는 펜던트/로봇 쪽에서 고정이라 운영 UI가 고르지 않는다 —
        # 지금 뭐가 올라가 있는지만 29999 "task -s"로 물어 보여준다.
        self.create_service(Trigger, 'robot/dashboard/task_status', self.cb_dash_task_status)

        # 홈 이동은 값이 없는 한 번짜리 명령이므로 Trigger를 쓴다. 기준 위치
        # 저장은 UI가 값을 보내므로 아래 토픽으로 받는다.
        self.create_service(Trigger, 'robot/command/move_home', self.cb_move_home)
        # Cobot 조그 화면의 위치별 「이동」(2026-11-12): 스캔 대기 위치 · 그리퍼 접촉 위치 앞.
        self.create_service(Trigger, 'robot/command/move_standby', self.cb_move_standby)
        # 홈 → 받침대 거치(2026-11-26) — 받침대 태스크(dusan_v6_park)를 불러와 튼다. RCS 가 주행 전에 부른다.
        self.create_service(Trigger, 'robot/command/move_rest', self.cb_move_rest)
        self.create_service(Trigger, 'robot/command/move_gripper', self.cb_move_gripper)
        # 그리퍼 부착(프로브 확인용) — 홀더마다 밀착 센서 번호가 달라 서비스를 나눈다(2026-12-24).
        self.create_service(Trigger, 'robot/command/attach_gripper_5',
                            lambda req, res: self.cb_attach_gripper(res, 5))
        self.create_service(Trigger, 'robot/command/attach_gripper_8',
                            lambda req, res: self.cb_attach_gripper(res, 8))
        # 로봇 TCP 를 툴 플랜지 [0, 0, 0, 0, 0, 0] 로 — RCS 가 시작 포즈를 저장하기 전에 부른다
        # (저장하는 위치는 모두 플랜지 기준이다, 2026-11-09).
        self.create_service(Trigger, 'robot/command/flange_tcp', self.cb_flange_tcp)

        # 값이 있는 명령은 토픽으로 받는다.
        # 작업 속도는 mm/s, 속도 비율은 2~100 [%]이며 레지스터에 쓴다.
        self.create_subscription(Int32, 'robot/command/linear_speed', self.cb_linear_speed, 10)
        self.create_subscription(Int32, 'robot/command/speed_ratio', self.cb_speed_ratio, 10)
        self.create_subscription(
            Int32, 'robot/command/scan_speed_ratio', self.cb_scan_speed_ratio, 10)
        # 363 = 탐촉자 중심 스캔 속도 [0.1 mm/s] — v7 스캔 줄이 플랜지 속도로 바꾼다(2026-12-15).
        self.create_subscription(
            Int32, 'robot/command/scan_probe_speed', self.cb_scan_probe_speed, 10)
        # 조그는 레지스터가 아니라 30001 스크립트로 처리한다.
        # 값의 부호가 방향, 절댓값이 축 번호(1~6)이며 0은 정지다.
        self.create_subscription(Int32, 'robot/command/jog_joint', self.cb_jog_joint, 10)
        self.create_subscription(Int32, 'robot/command/jog_tcp', self.cb_jog_tcp, 10)

        # 기준 위치는 6개 레지스터에 한 번에 쓴다. 홈(322~327)과 스캔 대기
        # 위치(310~315, 예전의 홈)는 따로 저장한다(2026-10-16).
        self.create_subscription(
            Float32MultiArray, 'robot/command/home_joint', self.cb_home_joint, 10)
        self.create_subscription(
            Float32MultiArray, 'robot/command/standby_joint', self.cb_standby_joint, 10)
        self.create_subscription(
            Float32MultiArray, 'robot/command/start_pose', self.cb_start_pose, 10)

        # 작업 영역: [너비, 높이, 스캐너높이, 겹침] mm. MQTT job_cmd의 grid
        # 블록이 UI를 거쳐 여기로 온다. 256~259에 쓰고 266(param_src)을
        # 1로 세워야 태스크가 이 값을 읽는다.
        self.create_subscription(
            Float32MultiArray, 'robot/command/work_area', self.cb_work_area, 10)
        # ERUT 좌·우 끝 이동높이 [0.1 mm] -> 356 · 357 (if-0.12). RCS 가 work_area 바로
        # 앞에 보내고, 태스크는 266 = 1 일 때 work_area 와 같이 읽는다.
        self.create_subscription(
            Float32MultiArray, 'robot/command/scan_pitch', self.cb_scan_pitch, 10)
        # ERUT 스캔 줄 목록 [0.1 mm, 첫 줄 기준] -> 366(줄 수) · 367~381 (if-0.21, 2026-12-29). 빈 목록 = 없음.
        self.create_subscription(
            Float32MultiArray, 'robot/command/scan_lines', self.cb_scan_lines, 10)
        # 리프트 대신 팔을 들어 스캔할 높이 [mm] -> 358 (2026-11-09). 플래그는 work_area 가 세운다.
        self.create_subscription(
            Int32, 'robot/command/scan_z_offset', self.cb_scan_z_offset, 10)
        # 이번 구역 아래 끝 높이(모재 아래 끝에서) [mm] -> 359 (2026-11-23). 태스크가 바닥 근처
        # 줄 바꿈에서 벽에서 물러섰다 오르는 데 쓴다.
        self.create_subscription(
            Int32, 'robot/command/scan_y_base', self.cb_scan_y_base, 10)
        # 접근 시작 높이 = 툴 플랜지 Z [0.1 mm, 베이스 기준, 음수 가능] -> 361, 362 = 1 (v7, 2026-12-08).
        self.create_subscription(
            Int32, 'robot/command/start_z', self.cb_start_z, 10)
        # 원통 상단면 — 측정 높이에서 스캔 높이까지 내려가는 거리 [0.1 mm] -> 382 (v8, 2026-12-30).
        self.create_subscription(
            Int32, 'robot/command/top_probe_drop', self.cb_top_probe_drop, 10)
        # 스캔 시작 허가(267). 로봇이 원점에서 멈춰 기다리는 것을 풀어 준다.
        self.create_subscription(Int32, 'robot/command/scan_go', self.cb_scan_go, 10)
        # 차량 고정 확인(309). 차량이 서고 아웃트리거가 고정되고 리프트가
        # 멈췄다고 RCS 가 확인해 주면 1, 하나라도 움직이면 0 이다. 로봇
        # 태스크는 이 값이 1 이어야 움직인다(dus5_init / dus5_goto_zero).
        self.create_subscription(
            Int32, 'robot/command/vehicle_ready', self.cb_vehicle_ready, 10)
        # RCS 생존 신호(364) — RCS 가 1 초마다 값을 바꿔 보낸다. 밀린 옛 값은 필요 없어 한 개만 든다.
        self.create_subscription(Int32, 'robot/command/rcs_alive', self.cb_rcs_alive, 1)
        # 마킹 자리 [u, v] mm (268~269). 마킹 태스크를 틀기 전에 쓴다.
        self.create_subscription(
            Float32MultiArray, 'robot/command/mark_target', self.cb_mark_target, 10)
        # 마킹 끝(278). 로봇은 마킹 자리(290 = 11)에서 이 값이 1 이 될 때까지 선다.
        self.create_subscription(Int32, 'robot/command/mark_go', self.cb_mark_go, 10)
        # 디지털 출력 한 개 켜고 끄기: [번호, 값]. 번호는 표준 DO 0~15,
        # 값은 0 또는 1 이다. 로봇 출력에 붙는 장치를 화면에서 손으로
        # 확인할 때 쓴다(물 분사 · 마킹기는 ERUT 장비라 여기 붙지 않는다).
        self.create_subscription(
            Int32MultiArray, 'robot/command/digital_out', self.cb_digital_out, 10)
        # 태스크 바꿔 끼우기. 마킹은 스캔과 다른 태스크라 29999 로 불러온다.
        # 경로는 컨트롤러 안의 실제 위치라 현장에서 한 번 확인해야 한다.
        # 기준 판은 v7 이다(v6 + 바닥 기준 접근 시작 높이 361 · 362, 2026-12-08). RCS 가 고른 판으로
        # 바로 덮어쓴다.
        self.declare_parameter('mark_task_path', 'Dusan/dusan_v7/dusan_v7_mark.task')
        self.declare_parameter('scan_task_path', 'Dusan/dusan_v7/dusan_v7.task')
        # 받침대 → 홈 되돌리기 태스크(2026-11-26). 팔이 받침대 길에 있을 때 「로봇 홈」이 이걸 돌린다.
        # 받침대 태스크도 스캔 태스크와 같은 설치(변수)를 쓰도록 버전마다 있다 — RCS 가 고른 버전으로 덮는다.
        self.declare_parameter('unpark_task_path', 'Dusan/dusan_v7/dusan_v7_unpark.task')
        self.declare_parameter('park_task_path', 'Dusan/dusan_v7/dusan_v7_park.task')
        self.create_service(Trigger, 'robot/dashboard/load_mark_task', self.cb_load_mark_task)
        self.create_service(Trigger, 'robot/dashboard/load_scan_task', self.cb_load_scan_task)

        # 10Hz 주기로 모드버스 데이터 갱신 및 30001 알람 수집
        # 기본 타이머는 시스템 시계라 시각이 뒤로 가면 그만큼 폴링이 멈춘다 — 단조 시계로 돌린다(2026-12-23).
        self.timer = self.create_timer(0.1, self.update_robot_loop,
                                       clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info("[DEBUG]] ELITE Robot 제어 ROS2 노드가 활성화되었습니다.")

        # 기동 시 한 번 붙어 본다. 실패해도 노드는 살아 있어야 운영 UI에서
        # 연결 버튼을 쓸 수 있다.
        if not self.connect_all_servers(robot_ip):
            self.get_logger().warn(
                f"[WARN] 로봇에 연결하지 못했습니다 — {self.RECONNECT_S:g}초마다 다시 시도합니다."
            )
        self._reconnect_thread = threading.Thread(
            target=self._reconnect_loop, name="robot-reconnect", daemon=True)
        self._reconnect_thread.start()

    #: Modbus 읽기가 이만큼 연속 실패하면 끊긴 것으로 본다(주기 0.1 s + 읽기 대기).
    LINK_FAIL_LIMIT = 3
    #: 끊긴 뒤 다시 붙어 보는 간격 [s].
    RECONNECT_S = 2.0

    def _reconnect_loop(self):
        """끊겨 있고 운영자가 연결을 원하면 주기적으로 다시 붙는다.

        타이머 콜백(update_robot_loop)에서 붙으면 연결 시도 동안(소켓마다
        수 초) 노드의 다른 서비스·토픽이 모두 멈춘다. 그래서 따로 돈다.
        """
        while rclpy.ok():
            time.sleep(self.RECONNECT_S)
            self._try_reconnect()

    def _try_reconnect(self):
        """끊겨 있고 연결을 원하면 한 번 붙어 본다. 붙으면 True."""
        if self.connected or not self._want_connected or self._links["modbus"]:
            return False            # Modbus 가 살아 있으면 끊긴 채널만 루프가 다시 붙인다
        if not self._connect_lock.acquire(blocking=False):
            return False            # 운영자가 누른 connect 가 이미 붙는 중
        try:
            if self.connected or not self._want_connected or self._links["modbus"]:
                return False
            self.disconnect_all_servers(quiet=True)
            if self._connect_unlocked():
                self.get_logger().info(f"[connect] {self.robot_ip} 다시 연결됨")
                return True
            return False
        finally:
            self._connect_lock.release()

    def _param_str(self, name, fallback):
        """파라미터를 못 읽어도 연결 자체는 진행한다(기존 주소를 그대로 쓴다)."""
        try:
            return self.get_parameter(name).get_parameter_value().string_value or fallback
        except Exception:
            return fallback

    def _param_int(self, name, fallback):
        try:
            return self.get_parameter(name).get_parameter_value().integer_value or fallback
        except Exception:
            return fallback

    def connect_all_servers(self, robot_ip=None):
        with self._connect_lock:
            return self._connect_unlocked(robot_ip)

    def _connect_unlocked(self, robot_ip=None):
        """세 채널을 모두 연결한다. 하나라도 실패하면 연결로 보지 않는다.

        연결할 때마다 `robot_ip` 파라미터를 다시 읽는다 — 운영 UI가 화면에서
        주소를 고친 뒤 이 파라미터를 바꾸고 connect 를 부르면 **그 주소로**
        붙게 하기 위해서다. 예전에는 노드를 띄울 때 읽은 주소로 소켓을
        만들어 두고 인자도 무시해서, UI에서 IP를 아무리 바꿔도 노드는 계속
        옛 주소로 붙었다(화면 표시와 실제 연결이 어긋나던 원인).
        """
        if robot_ip is None:
            robot_ip = self._param_str('robot_ip', self.robot_ip)
        if robot_ip and robot_ip != self.robot_ip:
            self.get_logger().info(f"[connect] 주소 변경: {self.robot_ip} -> {robot_ip}")
            self.disconnect_all_servers()
            modbus_port = self._param_int('modbus_port', 502)
            self.robot_ip = robot_ip
            self.robot_dash = Robot_29999(robot_ip, 29999)
            self.robot_primary = Robot_30001(robot_ip, 30001)
            self.robot_modbus = Robot_modbus(robot_ip, modbus_port)
        try:
            d_ok = self.robot_dash.connect_29999()
            p_ok = self.robot_primary.connect_30001()
            m_ok = self.robot_modbus.connect()
            self._links.update(dashboard=bool(d_ok), primary=bool(p_ok), modbus=bool(m_ok))
            self.connected = bool(d_ok and p_ok and m_ok)
            self._link_fails = 0
            failed = [self.LINK_NAMES[k] for k, ok in self._links.items() if not ok]
            self._publish_link_detail(f"끊김 {' · '.join(failed)}: 연결 실패" if failed else "연결됨")
        except Exception as e:
            self.get_logger().error(f"[ERROR] 소켓 연결 중 예외 발생: {e}")
            self.connected = False
        self.publish_connected()
        return self.connected

    def disconnect_all_servers(self, quiet=False):
        """세 채널을 정리한다. 개별 실패는 남은 채널 정리를 막지 않는다."""
        for close in (self.robot_dash.disconnect_29999,
                      self.robot_primary.disconnect_30001,
                      self.robot_modbus.disconnect):
            try:
                close()
            except Exception as e:
                if not quiet:
                    self.get_logger().warn(f"[WARN] 연결 해제 중 예외: {e}")
        self._links = dict.fromkeys(self.LINK_NAMES, False)
        self.connected = False
        self.publish_connected()
        return True

    def publish_connected(self):
        """세 채널 연결 여부를 알린다. 운영 UI가 이 값으로 상태를 표시한다."""
        self.pub_connected.publish(Bool(data=self.connected))

    def cb_connect(self, req, res):
        # 운영자가 연결을 원한다 — 지금 실패해도 배경에서 계속 다시 붙는다.
        self._want_connected = True
        ok = self.connect_all_servers()
        res.success = ok
        res.message = (
            f"[connect] {self.robot_ip} 연결됨" if ok
            else f"[connect] {self.robot_ip} 연결 실패"
        )
        if not ok:
            self.get_logger().warn(res.message)
        return res

    def cb_disconnect(self, req, res):
        # 운영자가 끊었다 — 자동으로 다시 붙지 않는다.
        self._want_connected = False
        self.disconnect_all_servers()
        res.success = True
        res.message = "[disconnect] 연결을 해제했습니다."
        return res

    def update_robot_loop(self):
        # 매 주기 발행한다. 상태가 바뀔 때만 보내면 UI가 나중에 구독했을 때
        # (또는 재시작했을 때) 이미 지나간 값을 영영 받지 못한다.
        self.publish_connected()
        # 연결 전에 소켓을 건드리면 예외가 난다. Modbus 만 살아 있어도(30001 · 29999 가 끊겨 다시 붙는 중)
        # 상태 감시는 계속한다(2026-11-24).
        if not self._links["modbus"]:
            return
        self._watch_links()

        # 첫 읽기를 생존 확인으로 쓴다. 실패하면 이번 주기의 나머지 읽기는
        # 건너뛴다 — 끊긴 채로 열 번을 다 읽으면 번마다 타임아웃(1 s)을 기다려
        # 노드가 몇 초씩 멈추고, 그 사이 '연결됨'을 계속 내보내게 된다.
        if not self.publish_code('robot_mode', self.pub_robot_mode):
            self._link_fails += 1
            if self._link_fails >= self.LINK_FAIL_LIMIT:
                self._link_lost()
            return
        self._link_fails = 0
        self.publish_code('control_method', self.pub_control_method)
        self.publish_code('operation_mode', self.pub_op_mode)
        self._sample_buttons()
        self.publish_pose('tcp_absolute', self.pub_tcp_pose)
        self.publish_pose('tcp_zero_relative', self.pub_tcp_pose_zero)
        self._sample_buttons()
        self.publish_pose('joint_position', self.pub_joint_position)
        self.publish_raw('scan_state', self.pub_scan_state)
        self._sample_buttons()
        self.publish_raw('scan_arc', self.pub_scan_arc)
        self.publish_raw('scan_segment', self.pub_scan_segment)
        self._sample_buttons()
        self.publish_code('task_state', self.pub_task_state)
        self._check_unconfirmed()
        self._sample_buttons()
        self.publish_code('arm_park', self.pub_arm_park)
        self.publish_code('attach_state', self.pub_attach_state)
        self._watch_home()
        self._settle_arm_rest()
        self._sample_buttons()
        self.publish_code('home_flag', self.pub_home_flag)
        self.publish_code('speed_scale', self.pub_speed_scale)
        self._sample_buttons(force=True)
        self.publish_code('config_digital_in', self.pub_config_digital_in)
        self.publish_code('digital_out', self.pub_digital_out)
        self._sample_buttons()
        self.publish_raw('probe_result', self.pub_probe_result)
        self.publish_raw('probe_poses', self.pub_probe_poses)

        # 30001 포트 비동기 백그라운드 실시간 알람 스트림 처리. 상태 묶음이 오면 안전정지 · 비상정지를 본다.
        data = self.robot_primary.get_data()
        if data is not None:
            self._publish_safety_stop(data)
            self._publish_estop(data)
        while not self.robot_primary.alarm_queue.empty():
            alarm = self.robot_primary.alarm_queue.get()
            if self.alarm_mgr.process(alarm):
                alarm_msg = String()
                alarm_msg.data = (f"[ALARM] {alarm.msg}" if alarm.msg
                                  else f"[ALARM CODE] E{alarm.code} S{alarm.sub}")
                self.pub_alarm.publish(alarm_msg)

    #: 30001 safety_mode 에서 안전정지로 보는 값 — 3 PROTECTIVE_STOP · 5 SAFEGUARD_STOP ·
    #: 12 AUTOMATIC_MODE_SAFEGUARD_STOP (Elite safety_mode 표로 확인, 2026-11-17).
    SAFETY_STOP_MODES = (3, 5, 12)

    def _publish_safety_stop(self, data):
        """로봇이 안전정지 중인가(보호 정지 플래그 또는 safety_mode) — robot/status/safety_stop."""
        protective = bool(getattr(data, 'is_robot_protective_stopped', False))
        mode = getattr(data, 'safety_mode', None)
        stopped = protective or (mode in self.SAFETY_STOP_MODES)
        self._safety_stop = stopped
        self.pub_safety_stop.publish(Int32(data=1 if stopped else 0))
        self.pub_safety_mode.publish(Int32(data=int(mode) if mode is not None else -1))
        arm = getattr(data, 'robot_mode', None)
        publisher = getattr(self, 'pub_primary_robot_mode', None)
        if publisher is not None:
            publisher.publish(Int32(data=int(arm) if arm is not None else -1))

    def _publish_estop(self, data):
        """로봇 컨트롤러가 비상정지 중인가(30001 is_emergency_stopped) — robot/status/estop (1 = 비상정지).

        안전정지(safety_stop)와 다르다. RCS 는 이 값으로 차량에도 비상정지를 요청하고(<ns>/robot_estop)
        ERUT 에 E1002 를 낸다. 실제 차량 · 로봇의 동시 정지는 안전 회로(직결)가 맡는다 — 이 값은 알림이다.
        """
        stopped = bool(getattr(data, 'is_emergency_stopped', False))
        self._estop = stopped
        self.pub_estop.publish(Int32(data=1 if stopped else 0))

    def _link_lost(self):
        """로봇 응답이 끊겼다. 연결 끊김을 알리고 소켓을 정리한다(재연결은 배경 스레드)."""
        self.get_logger().warn(
            f"[connect] {self.robot_ip} 응답 없음({self._link_fails}회 연속) — 연결 끊김. "
            f"{self.RECONNECT_S:g}초마다 다시 연결합니다.")
        self._link_fails = 0
        self.disconnect_all_servers(quiet=True)
        self._publish_link_detail(f"끊김 {self.LINK_NAMES['modbus']}: 응답 없음 — 세 채널을 다시 붙입니다")

    # ---- 채널별 연결 감시 (2026-11-24) ---------------------------------------------
    #: 채널 → 표시 이름(포트).
    LINK_NAMES = {"dashboard": "29999(Dashboard)", "primary": "30001(Primary)",
                  "modbus": "502(Modbus)"}
    #: 대시보드 소켓이 살아 있는지 보는 간격 [s].
    DASH_CHECK_S = 1.0

    def _publish_link_detail(self, text):
        self.pub_link_detail.publish(String(data=text))

    def _channel_lost(self, name, reason):
        """한 채널이 끊겼다 — connected 를 내리고 어느 포트인지 알린다. 다시 붙는 것은 _watch_links."""
        if not self._links.get(name):
            return
        self._links[name] = False
        self.connected = False
        self._last_partial_retry = time.monotonic()     # 첫 재연결은 RECONNECT_S 뒤에
        text = f"끊김 {self.LINK_NAMES[name]}: {reason or '연결이 끊겼습니다'}"
        self.get_logger().warn(
            f"[connect] {self.robot_ip} {text} — {self.RECONNECT_S:g}초마다 다시 붙습니다.")
        self._publish_link_detail(text)
        self.publish_connected()

    def _channel_restored(self, name):
        if self._links.get(name):
            return
        self._links[name] = True
        self.connected = all(self._links.values())
        text = f"다시 연결됨 {self.LINK_NAMES[name]}"
        self.get_logger().info(f"[connect] {self.robot_ip} {text}")
        self._publish_link_detail(text)
        self.publish_connected()

    def _watch_links(self):
        self._flush_pose_variables()            # 태스크가 멈추면 미뤄 둔 펜던트 변수를 쓴다
        self._watch_channels()

    def _watch_channels(self):
        """30001 · 29999 가 끊겼는지 보고, 끊겼으면 RECONNECT_S 마다 그 채널만 다시 붙인다(Modbus 는 그대로)."""
        if self._links["primary"] and not self.robot_primary.alive:
            self._channel_lost("primary", self.robot_primary.last_error)
        now = time.monotonic()
        if now - self._last_dash_check >= self.DASH_CHECK_S:
            self._last_dash_check = now
            alive = self.robot_dash.check_alive()
            if self._links["dashboard"] and not alive:
                self._channel_lost("dashboard", self.robot_dash.last_error)
            elif not self._links["dashboard"] and alive:
                self._channel_restored("dashboard")      # 명령이 스스로 다시 붙었다
        if not self._want_connected or all(self._links.values()):
            return
        if now - self._last_partial_retry < self.RECONNECT_S:
            return
        self._last_partial_retry = now
        if not self._links["primary"] and self.robot_primary.connect_30001():
            self._channel_restored("primary")
        if not self._links["dashboard"] and self.robot_dash.reconnect():
            self._channel_restored("dashboard")

    def _send_script(self, script):
        """30001 로 스크립트를 보낸다. 끊겨 있으면 한 번 다시 붙어 다시 보낸다(2026-11-24 — 홈 「Broken pipe」)."""
        if self.robot_primary.send_script(script):
            return True
        reason = self.robot_primary.last_error
        if self.robot_primary.connect_30001() and self.robot_primary.send_script(script):
            self.get_logger().warn(f"[connect] 30001 을 다시 붙여 스크립트를 보냈습니다 ({reason})")
            if not self._links["primary"]:
                self._channel_restored("primary")
            return True
        self._channel_lost("primary", self.robot_primary.last_error or reason)
        return False

    #: 물리 버튼(DI14 정지 · DI15 알람 리셋)을 이 간격보다 뜸하게 읽지 않는다 [s].
    BUTTON_SAMPLE_S = 0.05

    def _sample_buttons(self, force=False):
        """디지털 입력을 읽어 발행한다 — 한 주기 안에서도 BUTTON_SAMPLE_S 가 지났으면 다시 읽는다(2026-12-22).

        한 주기에 레지스터를 스무 번쯤 읽어, 로봇 응답이 느리면 주기가 0.3초를 넘고 짧게 누른 버튼을 놓쳤다.
        응답이 빠르면 주기에 한 번(force)만 읽는다.
        """
        now = time.monotonic()
        if not force and now - getattr(self, '_buttons_read', 0.0) < self.BUTTON_SAMPLE_S:
            return
        self._buttons_read = now
        self.publish_code('digital_in', self.pub_digital_in)

    def publish_code(self, name, publisher):
        """레지스터 한 개를 읽어 그대로 발행한다. 읽었으면 True."""
        entry = self.registers.read_entry(name)
        if not entry.available:
            return True
        try:
            value = self.robot_modbus.get_register(entry.address)
        except Exception:
            value = None
        if value is None:
            return False
        self.__dict__.setdefault('_last_codes', {})[name] = value
        publisher.publish(Int32(data=value))
        return True

    def publish_pose(self, name, publisher):
        """자세 레지스터 6개를 읽어 [X, Y, Z, Rx, Ry, Rz]로 발행한다.

        get_all_registers가 부호 있는 16비트로 변환해 주므로 여기서는
        단위 환산만 한다. X, Y, Z는 mm, Rx, Ry, Rz는 mrad이다.
        """
        entry = self.registers.read_entry(name)
        if not entry.available:
            return

        regs = self.robot_modbus.get_all_registers(entry.address, entry.count)
        if not regs or len(regs) != entry.count:
            return

        if name == 'joint_position':
            self._last_joint_mrad = list(regs)
        scales = self.registers.scales_for(entry)
        pose_msg = Float32MultiArray()
        pose_msg.data = [value * scale for value, scale in zip(regs, scales)]
        publisher.publish(pose_msg)

    def publish_raw(self, name, publisher):
        """레지스터 여러 개를 환산 없이 정수 그대로 발행한다.

        스캔 진행 상태처럼 단위가 없는 값(상태 코드, 개수, 플래그)에 쓴다.
        환산을 거치면 부동소수 오차로 == 비교가 어긋날 수 있다.
        """
        entry = self.registers.read_entry(name)
        if not entry.available:
            return

        regs = self.robot_modbus.get_all_registers(entry.address, entry.count)
        if not regs or len(regs) != entry.count:
            return

        publisher.publish(Int32MultiArray(data=[int(value) for value in regs]))

    def write_register(self, name, value):
        """쓰기 레지스터에 값을 넣는다. (성공여부, 안내문구)를 돌려준다.

        주소가 정해지지 않은 항목은 시도하지 않는다. 엉뚱한 레지스터에
        쓰면 로봇이 예기치 않게 움직일 수 있다.
        """
        entry = self.registers.write_entry(name)
        if not entry.available:
            return False, f"[{name}] Modbus 주소가 설정되지 않았습니다."
        try:
            ok = self.robot_modbus.set_register(entry.address, value)
        except Exception as exc:
            return False, f"[{name}] 레지스터 쓰기 실패: {exc}"
        if not ok:
            return False, f"[{name}] 레지스터 {entry.address} 쓰기 실패 — 로봇이 받지 않았습니다."
        self._note_unconfirmed(name, entry.address, value)
        return True, f"[{name}] 레지스터 {entry.address} <- {value}"

    # ---- 쓴 값 확인 (2026-12-22) ---------------------------------------------------
    #: RCS 만 쓰고 태스크는 읽기만 하는 값 — 태스크가 돈 뒤 다시 읽어 본다.
    #: 태스크도 쓰는 칸(267 · 276 · 278 · 360 등)은 값이 달라지는 것이 정상이라 보지 않는다.
    CONFIRM_LATER = frozenset({
        'linear_speed', 'speed_ratio', 'scan_speed_ratio', 'scan_probe_speed',
        'home_joint', 'home_src', 'standby_joint', 'start_pose', 'pose_src',
        'work_area', 'param_src', 'scan_pitch', 'scan_z_offset', 'scan_y_base',
        'scan_line_count', 'scan_lines', 'start_z', 'mark_target',
        'top_probe_drop'})
    #: 태스크가 실행 중으로 이만큼 이어진 뒤에 본다 [s].
    CONFIRM_AFTER_S = 2.0

    def _note_unconfirmed(self, name, address, value):
        """쓰기는 받아들여졌는데 되읽은 값이 다르다 — 실패가 아니라 「태스크가 돌면 확인」으로 적어 둔다."""
        waiting = self.__dict__.setdefault('_unconfirmed', {})
        if getattr(self.robot_modbus, 'confirmed', True) or name not in self.CONFIRM_LATER:
            waiting.pop(address, None)
        else:
            waiting[address] = (name, int(value))

    def _check_unconfirmed(self):
        """태스크가 돌기 시작했으면 적어 둔 칸을 한 번 다시 읽는다. 그래도 다르면 그때만 알린다.

        다시 쓰지는 않는다 — 태스크가 도는 중에 작업 영역을 바꾸면 다음 줄부터 다른 값으로 간다.
        """
        waiting = self.__dict__.setdefault('_unconfirmed', {})
        if self.__dict__.get('_last_codes', {}).get('task_state') != self._TASK_RUNNING:
            self._task_running_since = None
            return
        now = time.monotonic()
        if getattr(self, '_task_running_since', None) is None:
            self._task_running_since = now
        if not waiting or now - self._task_running_since < self.CONFIRM_AFTER_S:
            return
        wrong = []
        for address, (name, value) in list(waiting.items()):
            read = self.robot_modbus.get_register(address)
            if read is None:
                return                              # 통신이 끊겼다 — 다음에 다시
            del waiting[address]
            if read != value:
                wrong.append(f"{address}({name}) 보낸 값 {value} · 로봇 값 {read}")
        if wrong:
            self._report_write_fault("로봇 태스크가 도는데도 보낸 값이 적용되지 않았습니다 — " + ", ".join(wrong))

    def _report_write_fault(self, text):
        """진짜 쓰기 실패만 RCS 에 올린다. 연결 전 · 끊긴 동안에는 연결 표시가 이미 말해 준다."""
        self.get_logger().warn(text)
        publisher = getattr(self, 'pub_write_fault', None)
        if publisher is not None:
            publisher.publish(String(data=text))

    def _write_failed(self, message):
        """토픽으로 받은 쓰기가 실패했다. 연결돼 있지 않으면 알리지 않는다 — 붙으면 RCS 가 다시 보낸다.

        막 끊긴 순간에는 연결 표시가 아직 「연결됨」이다 — 읽기도 안 되면 끊긴 것으로 본다(연결 감시가 알린다).
        """
        if self._links["modbus"] and self.robot_modbus.get_register(500) is not None:
            self._report_write_fault(message)
        else:
            self.get_logger().debug(message)

    def _write_service(self, name, value, response):
        """Trigger 서비스 응답에 쓰기 결과를 채운다."""
        success, message = self.write_register(name, value)
        if not success:
            self.get_logger().warn(message)
        response.success = success
        response.message = message
        return response

    def _write_topic(self, name, msg):
        """토픽으로 받은 값을 레지스터에 쓰고 실패만 기록한다."""
        success, message = self.write_register(name, int(msg.data))
        if not success:
            self._write_failed(message)

    def cb_linear_speed(self, msg):
        self._write_topic('linear_speed', msg)

    def cb_speed_ratio(self, msg):
        """로봇 전체 동작 속도 비율[%]을 바꾼다. 2~100.

        29999로 실시간 반영한다. 조그 속도도 이 값을 그대로 곱해 줄인다.
        레지스터 307(ㄹ자 스캔 속도 비율)은 **쓰지 않는다**(2026-11-11) — 307 은
        scan_speed_ratio 한 곳에서만 쓴다. 예전에는 여기서도 307 을 같이 써서, ERUT 가
        준 스캔 속도가 RCS 속도 바 · 설정 저장 · 재연결 복원에 소리 없이 덮였다. 스캔
        속도는 RCS 가 정해(ERUT 작업 중이면 ERUT 값, 아니면 속도 바 값) 따로 보낸다.
        """
        self.speed_ratio = max(2, min(100, int(msg.data)))
        # 실시간 반영: 돌고 있는 동작에도 바로 먹는다.
        result = self.robot_dash.robot_set_speed(self.speed_ratio)
        if result is None:
            self.get_logger().warn(
                f"[speed] 속도 비율 {self.speed_ratio} % 전송 실패")
        elif any(word in str(result).lower() for word in self._DASH_REFUSALS):
            # 답은 왔는데 거절한 경우(명령 형식이 틀렸거나 로컬 모드 등).
            self.get_logger().warn(
                f"[speed] 컨트롤러가 속도 비율 {self.speed_ratio} % 를 거절했습니다: {result}")

    def cb_scan_speed_ratio(self, msg):
        """ㄹ자 스캔 속도 비율[%]만 바꾼다 — 레지스터 307. 2~100.

        컨트롤러 전체 속도 비율(29999)은 건드리지 않는다. ERUT 가 보낸 스캔 속도는
        스캔 줄 · 줄 바꿈에만 걸리고(태스크가 307 을 읽는다), 스캔 밖 이동은 제 속도로
        간다(v6, 2026-11-04). 조그 속도도 바뀌지 않는다.
        """
        self._write_topic('scan_speed_ratio', Int32(data=max(2, min(100, int(msg.data)))))

    def cb_scan_probe_speed(self, msg):
        """탐촉자(프로브) 중심 스캔 속도 [0.1 mm/s] — 레지스터 363 (2026-12-15). 0 = 쓰지 않음(307 을 쓴다).

        v7 스캔 줄이 이 줄의 곡률 중심에서 잰 반지름으로 플랜지 속도를 계산해, 프로브 중심이 받은 속도로
        벽 위를 지나게 한다(프로브 150 mm/s · 플랜지 240 mm/s 에서 자른다). 0.1 mm/s 단위라 307(정수 %)의
        반올림 오차가 없다.
        """
        self._write_topic('scan_probe_speed', Int32(data=max(0, min(1500, int(msg.data)))))

    def _jog_scale(self):
        """속도 비율(2~100 %)을 배율로 바꾼다."""
        return self.speed_ratio / 100.0

    @staticmethod
    def _round6(values):
        """부동소수 잡음을 없앤다. 스크립트 문자열로 나가기 때문이다."""
        return [round(float(v), 6) for v in values]

    def write_pose(self, name, values):
        """자세 6개를 연속 레지스터에 쓴다. 단위 환산은 읽기와 반대로 한다."""
        entry = self.registers.write_entry(name)
        if not entry.available:
            return False, f"[{name}] Modbus 주소가 설정되지 않았습니다."
        if len(values) != entry.count:
            return False, f"[{name}] 값이 {entry.count}개가 아닙니다: {len(values)}개"

        scales = self.registers.scales_for(entry)
        for offset, (value, scale) in enumerate(zip(values, scales)):
            raw = int(round(float(value) / scale))
            ok = self.robot_modbus.set_register(entry.address + offset, raw)
            if not ok:
                return False, f"[{name}] 레지스터 {entry.address + offset} 쓰기 실패 — 로봇이 받지 않았습니다."
            self._note_unconfirmed(name, entry.address + offset, raw)
        return True, f"[{name}] 레지스터 {entry.address}~{entry.address + entry.count - 1} 갱신"

    def _write_pose_topic(self, name, msg, flag_name='pose_src'):
        """값 N개를 레지스터에 쓰고, 태스크가 읽도록 플래그 레지스터를 1로 세운다.

        standby_joint/start_pose는 pose_src(308)를, home_joint는 home_src(328)를,
        work_area는 param_src(266)를 쓴다. 플래그 이름이 다를 뿐 동작은 같다.
        """
        success, message = self.write_pose(name, list(msg.data))
        if not success:
            self._write_failed(message)
            return
        flag_entry = self.registers.write_entry(flag_name)
        if flag_entry.available:
            success, message = self.write_register(flag_name, 1)
            if not success:
                self._write_failed(message)
        else:
            self.get_logger().warn(f"[{name}] {flag_name} 주소가 설정되지 않았습니다.")

    def cb_home_joint(self, msg):
        """홈 관절값 -> 322~327, home_src(328) = 1. 태스크가 Home_joint 로 읽는다. 펜던트 변수에도 쓴다."""
        self._write_pose_topic('home_joint', msg, flag_name='home_src')
        self._write_pose_variable('home_joint', list(msg.data))

    def cb_standby_joint(self, msg):
        """스캔 대기 위치 관절값 -> 310~315, pose_src(308) = 1 (예전의 홈 자리). 펜던트 변수에도 쓴다."""
        self._write_pose_topic('standby_joint', msg)
        self._write_pose_variable('standby_joint', list(msg.data))

    def cb_start_pose(self, msg):
        self._write_pose_topic('start_pose', msg)
        self._write_pose_variable('start_pose', list(msg.data))

    # ---- 기준 위치 → 펜던트 변수 (2026-11-25) ------------------------------------------
    #: RCS 기준 위치 → 로봇(펜던트) 전역 변수.
    POSE_VARIABLES = {"home_joint": "Home_joint", "standby_joint": "Standby_joint",
                      "start_pose": "gripper_target_pose"}

    @staticmethod
    def pose_variable_text(values):
        """RCS 값(위치 mm · 관절 · 회전 mrad) → 펜던트 변수 글([m · rad] 6개, 빈칸 없이)."""
        return "[" + ",".join(f"{float(v) / 1000.0:.6f}" for v in values) + "]"

    def _write_pose_variable(self, name, values):
        """RCS 가 보낸 기준 위치를 펜던트 변수에도 쓴다(29999 variable -set, 2026-11-25).

        운전 모드(모재마다 받침대 높이가 달라 그리퍼 접촉 위치가 다르다)를 불러오면 레지스터만이 아니라
        펜던트 값도 그 모재 값이어야 한다 — 펜던트에서 보는 값 · RCS 에 값이 없을 때의 「이동」 목표가 같아진다.
        전부 0(RCS 에서 지웠다)이면 펜던트 값을 그대로 둔다. 태스크가 도는 중이면 멈춘 뒤 쓴다(_flush_pose_variables).
        """
        var = self.POSE_VARIABLES.get(name)
        if var is None or len(values) != 6 or not any(values):
            return
        pending = getattr(self, '_pending_variables', None)
        if pending is None:
            pending = self._pending_variables = {}
        pending[var] = self.pose_variable_text(values)
        self._flush_pose_variables()

    def _flush_pose_variables(self):
        """미뤄 둔 펜던트 변수 쓰기 — 연결돼 있고 태스크가 안 돌 때만."""
        pending = getattr(self, '_pending_variables', None)
        if not pending or not self.connected:
            return
        if getattr(self, '_last_codes', {}).get('task_state') == self._TASK_RUNNING:
            return
        for var, text in list(pending.items()):
            reply = self.robot_dash.set_variable(var, text)
            failed = ("Error", "error", "undefined", "Can not find")
            if reply is None or any(word in str(reply) for word in failed):
                self.get_logger().warn(f"[{var}] 펜던트 변수 쓰기 실패: {reply}")
                if reply is None:
                    return                       # 대시보드가 안 된다 — 다음 주기에 다시
                pending.pop(var, None)
                continue
            pending.pop(var, None)
            self.get_logger().info(f"[{var}] 펜던트 변수를 RCS 기준 위치로 맞췄습니다: {text}")
            cache = getattr(self, '_joint_variables', None)
            if cache is not None:
                cache.pop(var, None)            # 다음에 다시 읽는다

    def cb_work_area(self, msg):
        # [너비, 높이, 스캐너높이, 겹침] mm -> 256~259, 성공하면 266=1.
        self._write_pose_topic('work_area', msg, flag_name='param_src')

    def cb_scan_pitch(self, msg):
        """좌·우 끝 이동높이 [0.1 mm] 두 개를 356 · 357 에 쓴다(플래그는 work_area 가 세운다)."""
        success, message = self.write_pose('scan_pitch', list(msg.data))
        if not success:
            self._write_failed(message)

    def cb_scan_lines(self, msg):
        """스캔 줄 높이 목록 [0.1 mm] 을 367~381 에, 줄 수를 366 에 쓴다(v7 태스크, if-0.21 scan.lines).

        줄 수를 먼저 0 으로 지우고 높이를 다 쓴 뒤 마지막에 쓴다 — 도중에 실패하면 줄 목록이 없는 것이 되고,
        반쯤 쓰인 목록으로 훑지 않는다. 자리보다 긴 목록은 쓰지 않는다. 남는 자리는 0 이다.
        """
        heights = list(msg.data)
        if not heights and not self.registers.write_entry('scan_line_count').available:
            return
        success, message = self.write_register('scan_line_count', 0)
        if success and heights:
            room = self.registers.write_entry('scan_lines').count
            if len(heights) > room:
                success, message = False, f"[scan_lines] 줄이 {len(heights)}개입니다 — {room}개까지 됩니다"
            else:
                success, message = self.write_pose(
                    'scan_lines', heights + [0.0] * (room - len(heights)))
            if success:
                success, message = self.write_register('scan_line_count', len(heights))
        if not success:
            self._write_failed(message)

    def cb_scan_z_offset(self, msg):
        """팔을 들어 스캔할 높이 [mm] 를 358 에 쓴다. 음수는 0 으로."""
        self._write_topic('scan_z_offset', type(msg)(data=max(int(msg.data), 0)))

    def cb_scan_y_base(self, msg):
        """이번 구역 아래 끝 높이(모재 아래 끝에서) [mm] 를 359 에 쓴다. 음수는 0, 위는 32000 까지."""
        self._write_topic('scan_y_base', type(msg)(data=min(max(int(msg.data), 0), 32000)))

    #: 361 에 담을 수 있는 범위 [0.1 mm] — 16 bit 부호 있는 값(±3.2 m).
    START_Z_LIMIT = 32000

    def cb_start_z(self, msg):
        """접근 시작 높이(툴 플랜지 Z, 0.1 mm)를 361 에, 쓰라는 표시 1 을 362 에 쓴다(v7).

        v7 태스크는 266 = 1 · 362 = 1 일 때 접근 시작 자세의 Z 를 이 값으로 바꾼다. 범위 밖은 자르지 않고
        버린다 — 잘린 높이로 팔이 엉뚱한 곳에 가는 것보다 티칭 Z 그대로가 낫다.
        """
        value = int(msg.data)
        if abs(value) > self.START_Z_LIMIT:
            self.get_logger().warn(f"[start_z] {value} (0.1 mm) 는 범위 밖이라 쓰지 않습니다")
            return
        success, message = self.write_pose('start_z', [value, 1])
        if not success:
            self._write_failed(message)

    def cb_top_probe_drop(self, msg):
        """원통 상단면 — 3점 측정 높이에서 스캔 높이까지 내려가는 거리(0.1 mm)를 382 에 쓴다."""
        self._write_topic('top_probe_drop', Int32(data=max(0, min(32000, int(msg.data)))))

    def cb_mark_target(self, msg):
        """마킹 자리 [u, v] (mm)를 268~269 에 쓴다."""
        success, message = self.write_pose('mark_target', list(msg.data))
        if not success:
            self._write_failed(message)

    def _load_task(self, param_name, response):
        """29999 `task -p <경로>` 로 태스크를 불러온다.

        경로는 파라미터(mark_task_path / scan_task_path)다. 센서가 없을 때는
        scan_task_path 를 dusan_v7_nosensor.task, mark_task_path 를
        dusan_v7_nosensor_mark.task 로 바꿔 띄운다.
        """
        path = self._param_str(param_name, '')
        if not path:
            response.success = False
            response.message = f"[task -p] {param_name} 파라미터가 비어 있습니다."
            return response
        return self._execute_dash_cmd(
            lambda: self.robot_dash.send_command_29999(f"task -p {path}"),
            f"task -p {path}", response)

    def cb_load_mark_task(self, req, res):
        return self._load_task('mark_task_path', res)

    def cb_load_scan_task(self, req, res):
        return self._load_task('scan_task_path', res)

    def cb_scan_go(self, msg):
        """스캔 시작 허가(267)를 쓴다.

        로봇은 원점에 도착하면 state(290)를 7 로 두고 이 값이 1 이 될
        때까지 멈춰 선다. 통과하면서 로봇이 스스로 0 으로 되돌리므로
        여기서 지울 필요는 없다.
        """
        self._write_topic('scan_go', msg)

    # ------------------------------------------------------------ 디지털 출력
    #: 디지털 출력 레지스터 하나가 담는 비트 수(설명서 15.2 레지스터 매핑).
    DIGITAL_OUT_BITS = 16

    def cb_digital_out(self, msg):
        """[번호, 값] 으로 디지털 출력 한 개를 켜고 끈다."""
        data = list(msg.data)
        if len(data) < 2:
            self.get_logger().warn(f"[digital_out] [번호, 값] 두 개가 필요합니다: {data}")
            return
        ok, message = self.set_digital_out(int(data[0]), bool(data[1]))
        if not ok:
            self.get_logger().warn(message)

    def set_digital_out(self, index, on):
        """표준 디지털 출력 한 비트만 바꾼다. (성공여부, 안내문구).

        출력은 레지스터 하나(기본 2번)에 16비트로 모여 있어 한 개만
        건드릴 수 없다. 그래서 지금 값을 읽어 해당 비트만 바꾸고 다시
        쓴다 — 읽지 못하면 나머지 출력을 0 으로 밀어 버릴 수 있으므로
        쓰지 않는다.
        """
        if not 0 <= int(index) < self.DIGITAL_OUT_BITS:
            return False, f"[digital_out] 출력 번호가 범위를 벗어났습니다: {index}"
        if not self.connected:
            return False, "[digital_out] 로봇에 연결되어 있지 않습니다."
        entry = self.registers.read_entry('digital_out')
        if not entry.available:
            return False, "[digital_out] Modbus 주소가 설정되지 않았습니다."
        try:
            current = self.robot_modbus.get_register(entry.address)
        except Exception as exc:
            current = None
            self.get_logger().debug(f"[digital_out] 읽기 실패: {exc}")
        if current is None:
            return False, "[digital_out] 지금 출력 값을 읽지 못해 쓰지 않았습니다."
        mask = int(current) & 0xFFFF
        bit = 1 << int(index)
        mask = (mask | bit) if on else (mask & ~bit)
        # 드라이버는 쓴 값을 부호 있는 16비트로 다시 읽어 확인한다.
        value = mask - 0x10000 if mask > 0x7FFF else mask
        ok, message = self.write_register('digital_out', value)
        if ok:
            # 되읽어 확인된 값만 바로 알린다 — RCS 는 이것으로 DO4 가 정말 켜졌는지 · 꺼졌는지 본다.
            if getattr(self.robot_modbus, 'confirmed', True):
                self.pub_digital_out.publish(Int32(data=value))
            message = f"[digital_out] DO{int(index)} <- {'ON' if on else 'OFF'}"
        return ok, message

    # ---------------------------------------------------------------- 조그
    def _jog_vector(self, code, count=6):
        """부호는 방향, 절댓값은 축 번호(1~6)인 코드를 속도 벡터로 바꾼다."""
        axis = abs(int(code)) - 1
        if axis < 0 or axis >= count:
            return None
        vector = [0.0] * count
        vector[axis] = 1.0 if code > 0 else -1.0
        return vector

    def _jog_stop(self):
        """29999 stop으로 즉시 멈춘다. 조그는 눌린 동안만 움직여야 한다."""
        self.robot_dash.robot_stop()

    def cb_mark_go(self, msg):
        """마킹 끝 신호(278)를 쓴다. 로봇이 통과하며 스스로 0 으로 지운다."""
        self._write_topic('mark_go', msg)

    def cb_rcs_alive(self, msg):
        """RCS 생존 신호(1 씩 도는 수)를 364 에 그대로 쓴다 — 스캔 태스크가 이 값이 멈추면 선다(v7, 2026-12-22)."""
        # 못 써도 알리지 않는다 — 1 초 뒤 또 온다. 계속 못 쓰면 로봇이 스스로 서고, 끊김은 연결 감시가 알린다.
        self.write_register('rcs_alive', int(msg.data))

    def cb_vehicle_ready(self, msg):
        """차량 고정 확인을 레지스터 309 에 그대로 전한다(1 고정 / 0 아님)."""
        self._write_topic('vehicle_ready', Int32(data=1 if int(msg.data) else 0))

    # ---------------------------------------------------------------- 홈 판정
    #: 태스크 상태(500) 중 태스크가 직접 276 을 쓰는 값(실행 중).
    _TASK_RUNNING = 1

    def _saved_joints(self, flag_name, entry_name):
        """플래그가 1 이고 값이 들어 있으면 저장한 관절값 [rad]. 아니면 None.

        레지스터가 전부 0 이면 저장한 적이 없는 것이다 — 그대로 쓰면
        movej([0, 0, 0, 0, 0, 0]) 처럼 엉뚱한 자세로 간다.
        """
        flag = self.registers.read_entry(flag_name)
        if not flag.available:
            flag = self.registers.write_entry(flag_name)
        entry = self.registers.write_entry(entry_name)
        if not flag.available or not entry.available:
            return None
        if self.robot_modbus.get_register(flag.address) != 1:
            return None
        regs = self.robot_modbus.get_all_registers(entry.address, entry.count)
        if regs and len(regs) == 6 and any(regs):
            return [v / 1000.0 for v in regs]
        return None

    def _robot_joint_variable(self, name):
        """로봇 변수(펜던트 값)를 home_refresh_s 마다 다시 읽어 둔다. 모르면 None."""
        cache = getattr(self, '_joint_variables', None)
        if cache is None:
            cache = self._joint_variables = {}
        now = time.monotonic()
        refresh = self.get_parameter('home_refresh_s').value
        value, read_at = cache.get(name, (None, None))
        if read_at is None or now - read_at > refresh:
            fresh = self.robot_dash.get_variable(name)
            if isinstance(fresh, list) and len(fresh) == 6:
                value = [float(v) for v in fresh]
            cache[name] = (value, now)
        return value

    def _home_joint_target(self):
        """홈 관절값 [rad]. 328 이 1 이면 322~327, 아니면 로봇의 Home_joint.

        태스크(dus5_init)와 같은 규칙이다(2026-10-16 부터 310~315 는 홈이 아니라
        스캔 대기 위치다). 29999 로 읽는 값은 home_refresh_s 마다 다시 읽는다.
        """
        saved = self._saved_joints('home_src', 'home_joint')
        if saved is not None:
            return saved
        return self._robot_joint_variable('Home_joint')

    def _standby_joint_target(self):
        """스캔 대기 위치 관절값 [rad]. 308 이 1 이면 310~315, 아니면 Standby_joint.

        로봇에 Standby_joint 변수가 아직 없으면(태스크를 안 올렸으면) None.
        """
        saved = self._saved_joints('pose_src', 'standby_joint')
        if saved is not None:
            return saved
        return self._robot_joint_variable('Standby_joint')

    def _watch_home(self):
        """태스크가 안 도는 동안 홈 플래그(276)를 실제 관절값으로 판정해 쓴다.

        태스크가 돌 때는 태스크의 발행 스레드가 제어주기마다 276 을 쓴다.
        안 돌 때는 아무도 안 써서, RCS 를 막 켰을 때(레지스터 0)나 펜던트로
        손으로 옮긴 뒤에는 값이 실제와 달랐다 — 로봇이 홈에 있는데도 ERUT 에
        deployed 로 나가 캘리브레이션을 못 받는다(if-0.5 evt/home). 관절값을
        홈 관절과 비교해(태스크와 같은 허용 오차) 값이 다를 때만 고쳐 쓴다.
        홈 관절을 모르면 건드리지 않는다.
        """
        if getattr(self, '_last_codes', {}).get('task_state') == self._TASK_RUNNING:
            return
        joints = getattr(self, '_last_joint_mrad', None)
        if not joints or len(joints) != 6:
            return
        target = self._home_joint_target()
        if not target:
            return
        entry = self.registers.read_entry('home_flag')
        if not entry.available:
            return
        current = self.robot_modbus.get_register(entry.address)
        # 들어올 때는 홈 근처 오차(_home_near_tol), 이미 홈이면 home_leave_tol_j 까지 홈으로
        # 본다 — 이동 중 흔들림으로 플래그가 깜박이지 않게(히스테리시스).
        tol = self._home_near_tol()
        if current == 1:
            tol = max(tol, float(self.get_parameter('home_leave_tol_j').value))
        at_home = all(abs(q / 1000.0 - h) <= tol for q, h in zip(joints, target))
        if current is not None and bool(current) != at_home:
            self.write_register('home_flag', 1 if at_home else 0)
        if at_home:
            self._settle_arm_park()

    # ---- 팔 받침대 (레지스터 360, 2026-11-26) -------------------------------------------
    #: 받침대 태스크가 360 에 쓰는 값 — dus6_park.script 머리말과 같다.
    ARM_PARKING, ARM_PARKED, ARM_UNPARKING, ARM_READY, ARM_UNTAUGHT = 1, 2, 3, 4, 9
    #: 받침대 길의 세 자세(펜던트 전역 변수, 관절 rad) — ① 뻗기 ② 들기(받침대 쪽으로 돌며) ③ 받침대 위.
    #: 회전 자세 Park_turn_joint 는 펜던트에 남아 있어도 쓰지 않는다(2026-12-01 — 홈과 같은 값이다).
    PARK_VARIABLES = ("Park_reach_joint", "Park_lift_joint", "Park_rest_joint")
    #: 받침대 길(홈 · 뻗기 · 들기 · 받침대를 잇는 관절 직선)로 보는 오차 [도] — dus7_park / unpark 의
    #: pk_path_tol · uk_path_tol 과 같다. 정지로 자세 사이에 멈춘 팔은 이 길 위에 있다(2026-12-22).
    PARK_PATH_TOL_DEG = 2.0
    PARK_PATH_NAMES = ("홈", "뻗기", "들기", "받침대")
    #: 받침대 위(360 = 2) 판정은 홈 근처 오차(home_near_tol_deg, 3 도)다. 2 로 본 뒤에는 이만큼 더 벗어나야 떠난
    #: 것으로 본다 [도] — 경계에서 오락가락하지 않게.
    REST_LEAVE_MARGIN_DEG = 0.5
    #: 다 내려놓은 것으로 보는 오차 [도] — 받침대 위 판정(3 도) 안이라도 이보다 떠 있으면 파킹 명령을 받아 마저
    #: 내린다(들기 → 받침대가 8 도쯤이라, 내려놓다 멈춘 팔이 「이미 받침대 위」로 거절되지 않게, 2026-12-22).
    REST_DOWN_DEG = 0.3
    #: 길에서 벗어나 거절했다는 표시 — RCS 가 응답에서 이 말을 찾아 팝업으로 안내한다.
    OFF_PATH_MARK = "파킹 경로에서 벗어나"

    def _settle_arm_park(self):
        """홈에 있으면(태스크가 안 돌 때) 받침대 상태를 4(ready)로 맞춘다.

        펜던트 조그 등 받침대 태스크 밖에서 홈으로 돌아온 경우 360 이 1 · 2 · 3 으로 남아,
        홈 명령이 계속 되돌리기로 가거나 RCS 가 받침대 위로 알았다.
        """
        if not self.registers.write_entry('arm_park').available:
            return
        state = getattr(self, '_last_codes', {}).get('arm_park')
        if state in (self.ARM_PARKING, self.ARM_PARKED, self.ARM_UNPARKING, self.ARM_UNTAUGHT):
            self.write_register('arm_park', self.ARM_READY)
            self._last_codes['arm_park'] = self.ARM_READY

    def _settle_arm_rest(self):
        """받침대 위(Park_rest_joint)에 쉬고 있으면 360 을 2(받침대 위)로 맞춘다(2026-12-01).

        360 은 로봇 컨트롤러를 껐다 켜면(안전 리셋 · 재부팅) 0 이 된다 — 팔은 받침대 위인데 RCS 가
        「받침대로 오가는 중」으로 보고, 차량을 움직이기 전에 받침대에서 홈으로 되돌리려다(차량 고정을
        기다리는 되돌리기) 멈췄다. 홈에서 4 로 맞추는 _settle_arm_park 와 짝이다. 태스크가 돌 때는 두지
        않는다(받침대 태스크가 직접 쓴다).

        받침대를 떠난 팔(조그 등)이 2 로 남아 있거나, 자세 사이에서 멈춘 채 360 이 지워졌으면(0) 3 으로 맞춘다
        (2026-12-22) — RCS 가 받침대 길에 있는 줄 알고 차량 · 리프트를 막고, 홈 · 파킹을 이어 보낸다.
        """
        if getattr(self, '_last_codes', {}).get('task_state') in (1, 2):
            return
        if not self.registers.write_entry('arm_park').available:
            return
        joints = getattr(self, '_last_joint_mrad', None)
        if not joints or len(joints) != 6:
            return
        target = self._robot_joint_variable('Park_rest_joint')
        if not target or not any(target):
            return
        state = getattr(self, '_last_codes', {}).get('arm_park')
        off_deg = math.degrees(max(abs(q / 1000.0 - t) for q, t in zip(joints, target)))
        tol_deg = math.degrees(self._home_near_tol())
        new = state
        if off_deg <= tol_deg:
            new = self.ARM_PARKED
        elif state == self.ARM_PARKED and off_deg > tol_deg + self.REST_LEAVE_MARGIN_DEG:
            new = self.ARM_UNPARKING
        elif state == 0 and not self._at_home_now():
            place = self._park_path_place()
            if place is not None and place[0] <= self.PARK_PATH_TOL_DEG:
                new = self.ARM_UNPARKING
        if new != state:
            self.write_register('arm_park', new)
            self._last_codes['arm_park'] = new

    def _rest_fully_down(self):
        """받침대에 다 내려놓았는가(REST_DOWN_DEG). 관절값 · 저장 자세를 모르면 그렇다고 본다(움직이지 않는다)."""
        joints = getattr(self, '_last_joint_mrad', None)
        target = self._robot_joint_variable('Park_rest_joint')
        if not joints or len(joints) != 6 or not target or not any(target):
            return True
        off = max(abs(q / 1000.0 - t) for q, t in zip(joints, target))
        return math.degrees(off) <= self.REST_DOWN_DEG

    def _park_path_place(self):
        """
        지금 팔이 받침대 길에서 어디쯤인가 — (벗어난 정도 [도], 가장 가까운 자세 이름, 그 자세까지 축별 차이 [도]).

        길은 홈 · 뻗기 · 들기 · 받침대를 차례로 잇는 관절 직선이다. 하나라도 모르면 None.
        """
        joints = getattr(self, '_last_joint_mrad', None)
        if not joints or len(joints) != 6:
            return None
        poses = [self._home_joint_target()]
        poses += [self._robot_joint_variable(name) for name in self.PARK_VARIABLES]
        if not all(pose and any(pose) for pose in poses):
            return None
        q = [value / 1000.0 for value in joints]
        off = min(self._off_segment(q, a, b) for a, b in zip(poses, poses[1:]))
        gaps = [[math.degrees(t - v) for v, t in zip(q, pose)] for pose in poses]
        near = min(range(len(poses)), key=lambda i: max(abs(g) for g in gaps[i]))
        return math.degrees(off), self.PARK_PATH_NAMES[near], gaps[near]

    @staticmethod
    def _off_segment(q, a, b):
        """관절값 q 가 a → b 관절 직선에서 가장 많이 벗어난 축의 값 [rad]."""
        ab = [y - x for x, y in zip(a, b)]
        length = sum(d * d for d in ab)
        t = sum((v - x) * d for v, x, d in zip(q, a, ab)) / length if length > 1e-6 else 0.0
        t = max(0.0, min(1.0, t))
        return max(abs(v - x - t * d) for v, x, d in zip(q, a, ab))

    def _off_park_path_reason(self):
        """팔이 받침대 길에서 벗어났으면 거절 문구, 길 위이거나 모르면 빈 문자열(태스크가 다시 본다)."""
        place = self._park_path_place()
        if place is None or place[0] <= self.PARK_PATH_TOL_DEG:
            return ""
        _off, name, gap = place
        moves = " · ".join(f"J{i + 1} {g:+.1f}°" for i, g in enumerate(gap) if abs(g) >= 0.5)
        return (f"팔이 {self.OFF_PATH_MARK} 있어 움직이지 않습니다. 펜던트 조그로 「{name}」 자세에 옮긴 뒤 "
                f"다시 누르세요(남은 차이 {moves}).")

    def _near_park_pose(self):
        """지금 관절값이 받침대 길의 세 자세 중 하나 안쪽인가(홈 근처 오차). 모르면 False.

        레지스터 360 은 전원을 내리면 0 이 된다 — 팔이 받침대 위에 있어도 그렇다. 그래서
        관절값으로도 본다. 펜던트에 변수가 없거나(태스크를 안 올림) 비어 있으면(전부 0) 안 본다.
        """
        joints = getattr(self, '_last_joint_mrad', None)
        if not joints or len(joints) != 6:
            return False
        tol = self._home_near_tol()
        for name in self.PARK_VARIABLES:
            target = self._robot_joint_variable(name)
            if target and any(target) and all(
                    abs(q / 1000.0 - t) <= tol for q, t in zip(joints, target)):
                return True
        return False

    def _on_park_path(self):
        """팔이 받침대 길(① 뻗기 ~ ③ 받침대 위)에 있는가 — 홈 명령을 되돌리기 태스크로 보낼지.

        홈이면 아니다. 360 이 1 · 2 · 3(올리는 중 · 받침대 위 · 되돌리는 중, 멈췄으면 그 사이)이거나
        관절값이 세 자세 중 하나 또는 그 사이(자세를 잇는 길 위)면 받침대 길이다 — 자세 사이에서 멈춘 채
        전원이 꺼져 360 이 지워져도 스캔 대기 위치 길로 가지 않는다(2026-12-22). 9(위치 미저장)는 팔을
        움직이지 않은 것이라 아니다.
        """
        if self._at_home_now():
            return False
        state = getattr(self, '_last_codes', {}).get('arm_park')
        if state in (self.ARM_PARKING, self.ARM_PARKED, self.ARM_UNPARKING):
            return True
        if self._near_park_pose():
            return True
        place = self._park_path_place()
        return place is not None and place[0] <= self.PARK_PATH_TOL_DEG

    def _start_unpark(self, name, res):
        """받침대 → 홈 되돌리기 태스크를 불러와 튼다(29999 stop → task -p → play).

        30001 프로그램은 펜던트 변수(Park_*_joint)를 못 보고, 길도 펜던트 스크립트와 하나로 둔다 —
        dus7_unpark.script 가 멈춘 자리에서 이어 가고 차량 고정(309)도 기다린다. 길에서 벗어났으면 틀지 않는다 —
        태스크가 거절하면 펜던트 알림창에만 까닭이 남고 창을 누를 때까지 태스크가 도는 중으로 보인다.
        끝나면 스캔 태스크가 아니라 이 태스크가 올라가 있다 — 스캔을 틀 때 start_scan_task 가 다시 불러온다.
        """
        off = self._off_park_path_reason()
        if off:
            res.success = False
            res.message = f"[{name}] {off}"
            self.get_logger().warn(res.message)
            return res
        return self._run_park_task(name, 'unpark_task_path', self.UNPARK_MARK,
                                   "팔을 받침대에서 들어 홈으로 되돌립니다", res)

    def _run_park_task(self, name, param, mark, what, res):
        """받침대 태스크(거치 · 되돌리기)를 불러와 튼다 — remoteControl -on → stop → task -p → play."""
        path = self._param_str(param, '')
        if not path:
            res.success = False
            res.message = f"[{name}] 받침대 태스크 경로({param})가 비어 있습니다."
            return res
        # 단계마다 걸린 시간을 남긴다(2026-12-02 — 현장에서 파킹이 안 나갈 때 어디서 막혔는지 가리려고).
        started = time.monotonic()
        steps = []
        self.get_logger().info(f"[{name}] 받침대 태스크 시작 — {path}")
        self._dash_step(name, steps, "remoteControl -on", self.robot_dash.robot_remote_control_on)
        stop_reply = self._dash_step(name, steps, "stop", self.robot_dash.robot_stop)
        if stop_reply is None:
            self.get_logger().warn(f"[{name}] 태스크 정지 응답 없음 — {self.robot_dash.last_error}")
        time.sleep(self._HOME_AFTER_STOP_S)
        self._leaving_home()
        # 받침대 태스크는 시작하자마자 360 을 바꾼다(1 올리는 중 · 3 되돌리는 중) — 금방 끝나도 돈 것으로 안다.
        before = self._read_code('arm_park')
        ok, how = self._load_and_play(
            name, path, steps,
            evidence=lambda: self._read_code('arm_park') not in (None, before))
        if not ok:
            res.success = False
            res.message = f"[{name}] 받침대 태스크 실패 — {how} ({', '.join(steps)})"
            self.get_logger().warn(res.message)
            return res
        res.success = True
        res.message = (f"[{name}] {mark} — {what}({path}). "
                       f"노드 처리 {time.monotonic() - started:.1f}s · {how}")
        self.get_logger().info(f"{res.message} [{', '.join(steps)}]")
        return res

    # ---- 태스크 불러와 틀기 방어 (2026-12-03) ---------------------------------------
    # 노드는 「처리됨」이라 답했는데 로봇은 태스크를 안 불렀거나 안 튼 일이 있었다(현장). 그래서
    # task -p 뒤 task -s 로 불려 있는지 보고, play 뒤 태스크 상태(500)가 실제로 도는지(1) 본다.
    # 안 되면 stop 부터 다시 한다 — 한도 안에서 되풀이한다.
    #: 불러오기 · play · 실행 확인을 되풀이하는 한도 [s] — RCS 스캔 시작 확인(20 s) 안에 끝나게.
    TASK_START_DEADLINE_S = 12.0
    #: 한 번의 play 뒤 태스크가 도는지 기다리는 시간 [s].
    TASK_RUN_WAIT_S = 3.0
    #: 되풀이 횟수 한도.
    TASK_START_TRIES = 4
    TASK_POLL_S = 0.1

    def _dash_step(self, name, steps, label, call):
        """대시보드 명령 하나 — 응답과 걸린 시간을 남긴다."""
        t0 = time.monotonic()
        reply = call()
        steps.append(f"{label} {time.monotonic() - t0:.1f}s")
        self.get_logger().info(f"[{name}] {label} -> {reply!r} ({time.monotonic() - t0:.1f}s)")
        return reply

    def _dash_refused(self, reply):
        return reply is None or any(word in reply.lower() for word in self._DASH_REFUSALS)

    def _dash_why(self, reply):
        if reply is not None:
            return reply
        return getattr(self.robot_dash, "last_error", "") or "응답 없음"

    @staticmethod
    def _task_name(path):
        return os.path.splitext(os.path.basename(str(path)))[0]

    def _task_loaded(self, path):
        """29999 task -s 로 path 가 불려 있는지 — (True · False · None, 응답).

        응답에 태스크 이름이 있으면 그 이름으로 가린다. 다른 태스크(.task)가 보이면 False. 이름이 안
        나오는 형식(예: "Task is stopped")이면 None — 이때는 task -p 응답과 실행 확인(500)으로 본다.
        """
        reply = self.robot_dash.send_command_29999("task -s")
        if reply is None:
            return None, None
        low = reply.lower()
        if self._task_name(path).lower() in low:
            return True, reply
        if ".task" in low:
            return False, reply
        return None, reply

    def _read_code(self, name):
        """레지스터 하나를 바로 읽는다(서비스 안 — 10 Hz 발행이 멈춘 동안). 못 읽으면 None."""
        entry = self.registers.read_entry(name)
        if not entry.available:
            return None
        try:
            value = self.robot_modbus.get_register(entry.address)
        except Exception:
            return None
        if value is not None:
            self.__dict__.setdefault('_last_codes', {})[name] = value
        return value

    def _keep_alive(self, task_state=None):
        """확인하며 기다리는 동안에도 연결 · 태스크 상태를 내보낸다 — RCS 는 10 s 조용하면 끊김으로 본다."""
        if getattr(self, 'pub_connected', None) is not None:
            self.publish_connected()
        if task_state is not None and getattr(self, 'pub_task_state', None) is not None:
            self.pub_task_state.publish(Int32(data=int(task_state)))

    def _wait_task_running(self, timeout, evidence=None):
        """Play 뒤 태스크가 실제로 돌았는가 — 500 이 1 · 2, 또는 evidence() 가 참이면 True.

        끝내 아니면 False. 500 을 한 번도 못 읽었고 evidence 도 없으면 None(확인할 수 없음).
        """
        end = time.monotonic() + max(0.0, timeout)
        read_any = False
        while True:
            state = self._read_code('task_state')
            if state is not None:
                read_any = True
                if state in (1, 2):
                    self._keep_alive(state)
                    return True
            if evidence is not None and evidence():
                return True
            if time.monotonic() >= end:
                return False if (read_any or evidence is not None) else None
            self._keep_alive(state)
            time.sleep(self.TASK_POLL_S)

    def _load_and_play(self, name, path, steps, evidence=None):
        """Task -p → task -s 확인 → play → 실행 확인. 안 되면 stop 부터 다시(한도 안). (성공, 설명)."""
        deadline = time.monotonic() + self.TASK_START_DEADLINE_S
        load = f"task -p {path}"
        why = ""
        attempt = 0
        while attempt < self.TASK_START_TRIES and (attempt == 0 or time.monotonic() < deadline):
            attempt += 1
            if attempt > 1:
                self.get_logger().warn(f"[{name}] 다시 불러와 틉니다({attempt}번째) — {why}")
                self._dash_step(name, steps, "remoteControl -on",
                                self.robot_dash.robot_remote_control_on)
                self._dash_step(name, steps, "stop", self.robot_dash.robot_stop)
                time.sleep(self._HOME_AFTER_STOP_S)
            self._keep_alive()
            reply = self._dash_step(name, steps, load,
                                    lambda: self.robot_dash.send_command_29999(load))
            if self._dash_refused(reply):
                why = f"{load} 실패 — {self._dash_why(reply)}"
                continue
            time.sleep(self._HOME_AFTER_STOP_S)
            loaded, status = self._task_loaded(path)
            steps.append(f"task -s {status!r}")
            if loaded is False:
                why = f"불러온 태스크가 {self._task_name(path)} 가 아닙니다 — task -s {status!r}"
                continue
            reply = self._dash_step(name, steps, "play", self.robot_dash.robot_play)
            if self._dash_refused(reply):
                why = f"play 실패 — {self._dash_why(reply)}"
                continue
            wait = min(self.TASK_RUN_WAIT_S, max(0.5, deadline - time.monotonic()))
            ran = self._wait_task_running(wait, evidence)
            if ran is None:
                # 태스크 상태(500)를 못 읽는 구성 — 예전처럼 play 응답으로 믿는다.
                return True, f"{attempt}번째에 틀었음(실행 확인 못 함 — 500 을 못 읽음)"
            if ran:
                return True, f"{attempt}번째에 실행 확인"
            why = "play 는 받았다고 했지만 태스크가 돌지 않았습니다(500)"
        return False, f"{why} — {attempt}번 시도"

    def _start_task(self, name, param, res):
        """스캔 · 마킹 태스크를 불러와 틀고 실제로 도는 것까지 확인한다(2026-12-03)."""
        if not self.connected:
            res.success = False
            res.message = f"[{name}] 로봇에 연결되어 있지 않습니다."
            return res
        path = self._param_str(param, '')
        if not path:
            res.success = False
            res.message = f"[{name}] {param} 파라미터가 비어 있습니다."
            return res
        started = time.monotonic()
        steps = []
        self._dash_step(name, steps, "remoteControl -on", self.robot_dash.robot_remote_control_on)
        self._dash_step(name, steps, "stop", self.robot_dash.robot_stop)
        time.sleep(self._HOME_AFTER_STOP_S)
        ok, how = self._load_and_play(name, path, steps)
        res.success = ok
        res.message = (f"[{name}] {'실행 확인' if ok else '실패'} — {path} · {how} · "
                       f"노드 처리 {time.monotonic() - started:.1f}s")
        if ok:
            self.get_logger().info(f"{res.message} [{', '.join(steps)}]")
        else:
            self.get_logger().warn(f"{res.message} [{', '.join(steps)}]")
        return res

    def cb_start_scan_task(self, req, res):
        self._last_scan_path = self._param_str('scan_task_path', '')
        self._top_cleared = False
        return self._start_task('start_scan_task', 'scan_task_path', res)

    def cb_start_mark_task(self, req, res):
        return self._start_task('start_mark_task', 'mark_task_path', res)

    #: 거치 명령이 받침대 태스크로 갔다는 표시.
    PARK_MARK = "받침대 파킹"

    def cb_move_rest(self, req, res):
        """홈에서 받침대 위로 팔을 올린다(dusan_v6_park, 2026-11-26).

        홈이거나 받침대 길(멈춘 자리에서 이어 간다)에서만 받는다 — 벽 앞에서 곧장 가면 길을 장담할
        수 없다. 이미 다 내려놓았으면 아무것도 안 한다(내려놓다 멈췄으면 마저 내린다). 태스크가 도는 중이면 거절한다.
        """
        if not self.connected:
            res.success = False
            res.message = "[move_rest] 로봇에 연결되어 있지 않습니다."
            return res
        self.get_logger().info(
            f"[move_rest] 받음 — 태스크 {getattr(self, '_last_codes', {}).get('task_state')} · "
            f"360 {getattr(self, '_last_codes', {}).get('arm_park')} · 홈 {self._at_home_now()}")
        if getattr(self, '_last_codes', {}).get('task_state') in (1, 2):
            res.success = False
            res.message = "[move_rest] 로봇 태스크가 도는 중이라 받침대로 보내지 않습니다."
            return res
        state = getattr(self, '_last_codes', {}).get('arm_park')
        if state == self.ARM_PARKED and not self._at_home_now() and self._rest_fully_down():
            res.success = True
            res.message = "[move_rest] 팔이 이미 받침대 위에 있습니다."
            return res
        if not self._at_home_now() and not self._on_park_path():
            res.success = False
            res.message = "[move_rest] 홈에서만 받침대로 갈 수 있습니다 — 먼저 「로봇 홈」으로 보내세요."
            return res
        off = self._off_park_path_reason()
        if off:
            res.success = False
            res.message = f"[move_rest] {off}"
            self.get_logger().warn(res.message)
            return res
        return self._run_park_task("move_rest", 'park_task_path', self.PARK_MARK,
                                   "팔을 홈에서 받침대 위로 올립니다(파킹)", res)

    #: 홈 명령이 되돌리기 태스크로 갔다는 표시 — RCS 가 응답에서 이 말을 찾는다(끝나면 스캔 태스크를 다시 불러 둔다).
    UNPARK_MARK = "받침대 되돌리기"

    def _park_path_refusal(self, name):
        """받침대 길에서는 스캔 대기 위치 · 그리퍼 쪽으로 곧장 가지 않는다 — 받침대를 끌고 간다."""
        if self._on_park_path():
            return (f"[{name}] 팔이 받침대 쪽에 있습니다 — 먼저 「로봇 홈」으로 받침대에서 되돌린 뒤 "
                    "다시 하세요.")
        return ""

    def _leaving_home(self):
        """로봇을 홈 밖으로 움직이기 직전에 홈 플래그를 내린다.

        태스크가 돌 때는 태스크의 발행 스레드가 제어주기마다 276 을
        갱신하지만, 조그·홈 이동은 태스크 **밖**에서 30001 스크립트로
        돌기 때문에 그동안은 아무도 값을 갱신하지 않는다. 그대로 두면
        홈에서 조그로 빠져나가도 플래그가 1 로 남아, RCS 가 로봇이 홈에
        있는 줄 알고 차량을 움직인다.
        """
        if self.connected:
            if '_top' in (getattr(self, '_last_scan_path', None) or '') and self._at_home_now():
                self._top_cleared = True        # 태스크 밖에서 홈을 떠난다 — 윗면에 얹혀 있지 않다
            self.write_register('home_flag', 0)

    def cb_jog_joint(self, msg):
        if not self.connected:
            return
        if int(msg.data) == 0:
            self._jog_stop()
            return
        unit = self._jog_vector(msg.data)
        if unit is None:
            self.get_logger().warn(f"[jog_joint] 축 번호가 범위를 벗어났습니다: {msg.data}")
            return
        scale = self._jog_scale()
        speed = self.get_parameter('jog_joint_speed_max').value * scale
        accel = self.get_parameter('jog_accel_max').value * scale
        qd = self._round6([value * speed for value in unit])
        hold = self.get_parameter('jog_hold_time').value
        self._leaving_home()
        self._send_script(f"speedj({qd}, {round(accel, 6)}, {hold})")

    def cb_jog_tcp(self, msg):
        if not self.connected:
            return
        if int(msg.data) == 0:
            self._jog_stop()
            return
        unit = self._jog_vector(msg.data)
        if unit is None:
            self.get_logger().warn(f"[jog_tcp] 축 번호가 범위를 벗어났습니다: {msg.data}")
            return
        # 앞 3개는 직선 속도, 뒤 3개는 회전 속도라 단위가 다르다.
        scale = self._jog_scale()
        linear = self.get_parameter('jog_tcp_speed_max').value * scale
        angular = self.get_parameter('jog_tcp_rot_speed_max').value * scale
        accel = self.get_parameter('jog_tcp_accel_max').value * scale
        xd = self._round6([
            value * (linear if index < 3 else angular)
            for index, value in enumerate(unit)
        ])
        hold = self.get_parameter('jog_hold_time').value
        self._leaving_home()
        self._send_script(f"speedl({xd}, {round(accel, 6)}, {hold})")

    # get_variable이 실패했을 때만 쓰는 마지막 안전망. 정상 경로에서는
    # 항상 레지스터나 로봇에서 29999로 직접 읽은 값을 쓴다. (2026-10-16 전의
    # 홈 = 지금의 스캔 대기 위치 값이다.)
    _HOME_JOINT_FALLBACK = [0.79941, -1.55029, -2.70026, 1.10839, 0.81203, -3.14139]

    def cb_move_home(self, req, res):
        """스캔 대기 위치를 거쳐 홈으로 간다(2026-10-16, 로봇 태스크와 같은 순서).

            벽에서 물러남(대기 위치보다 뒤로는 안 감) -> 대기 위치 선상에 맞춤
            (남은 만큼 대기 위치 X 까지 뒤로, 높이는 올리거나 내림)
            -> movej 스캔 대기 위치 -> movej 홈

        이미 홈에 있으면 movej 홈만 한다.

        30001 소켓(실시간 명령 채널)에 if/else 를 최상위(top-level)로
        그냥 보내면 한 줄씩 별개 명령으로 읽혀 실패한다("No 'if' command").
        def 이름(): ... end 로 감싼 하나의 프로그램으로 보내야 하고,
        보내고 나면 파싱이 끝나는 대로 바로 실행되므로 따로 호출하면
        안 된다("move_home_now 정의 안 됨"). 이 프로그램은 태스크
        preamble 밖에서 독립적으로 도는 별개 컨텍스트라 태스크 전역(Home_joint
        등)이 안 보인다. 그래서 홈 · 대기 위치를 여기서 정해 값으로 박아 넣는다:
          홈        = 328 이 1 이면 322~327(RCS 「홈 위치 저장」), 아니면 Home_joint
          대기 위치 = 308 이 1 이면 310~315(RCS 「스캔 대기 위치 저장」),
                      아니면 Standby_joint. 둘 다 모르면 홈을 대기 위치로 쓴다.
        레지스터가 비어 있으면(전부 0) 저장한 적이 없는 것으로 본다 — 예전에
        308 만 보고 310~315 를 읽어 movej([0,0,0,0,0,0]) 로 간 일이 있다.

        물러나는 거리는 툴 -Z 로, probe_dist 와 「대기 위치까지 남은 거리」 중
        작은 쪽이다. 벽 방향은 고정값이 아니라 **대기 위치의 툴 Z(수평 성분)**
        로 정한다(2026-11-05) — v5 는 벽이 베이스 +X, v6 는 로봇을 반대로 달아
        벽이 -X 다. 툴이 벽 쪽을 보고 있지 않으면 물러나지 않고, 대기 위치의
        툴이 수평이 아니어서 벽 방향을 모르면 물러나기·맞추기를 건너뛴다.
        자리는 플랜지로 본다(TCP 를 0 으로 돌린 뒤) — EOAT 끝점 TCP 가 남아
        있어도 거리가 틀리지 않는다.
        """
        if not self.connected:
            res.success = False
            res.message = "[move_home] 로봇에 연결되어 있지 않습니다."
            return res
        # 팔이 받침대 길에 있으면 스캔 대기 위치를 거치는 길로 가면 안 된다 — 받침대를 끌고 간다.
        # 받침대 태스크를 거꾸로 돌려(③ 받침대 위 → ② 들기 → ① 뻗기 → 홈) 홈으로 간다(2026-11-26).
        if self._on_park_path():
            return self._start_unpark("move_home", res)

        home = self._home_joint_target()
        if not home:
            self.get_logger().warn(
                "[move_home] 홈 관절값을 로봇에서 못 읽었습니다. 고정값으로 대신합니다.")
            home = list(self._HOME_JOINT_FALLBACK)
        standby = self._standby_joint_target()
        if not standby:
            self.get_logger().warn(
                "[move_home] 스캔 대기 위치(Standby_joint)를 모릅니다 — 홈을 대기 위치로 씁니다.")
            standby = list(home)
        retreat_m = self._retreat_m()
        # 홈 근처(관절마다 home_near_tol_deg 안)면 대기 위치를 거치지 않고 movej 홈만 한다 —
        # 펜던트 홈과 RCS 홈이 조금 다를 때 홈에서 홈으로 가며 크게 돌지 않게(2026-11-12).
        tol = self._home_near_tol()
        home = [round(float(v), 5) for v in home]
        standby = [round(float(v), 5) for v in standby]
        a, v = self._MOVEJ_A, self._MOVEJ_V

        # 대기 위치를 거쳐 홈으로 — 벽에서 물러나고(대기 위치보다 뒤로는 안
        # 감) 대기 위치 선상·높이에 맞춘 뒤 movej 대기 위치.
        body = self._via_standby_script(retreat_m)

        # p, j 는 pose/joint 리터럴(p[..], j[..])에 쓰는 내장 이름과
        # 충돌한다. 겹치지 않는 mh_ 접두 이름을 쓴다.
        script = (
            "def move_home_now():\n"
            f"  mh_home = {home}\n"
            f"  mh_sb = {standby}\n"
            "  set_tcp([0, 0, 0, 0, 0, 0])\n"
            "  mh_q = get_actual_joint_positions()\n"
            + _indent(_max_joint_gap("mh_far", "mh_home"), 1)
            + f"  if (mh_far > {tol}):\n"
            + _indent(body, 2)
            + "  end\n"
            f"  movej(mh_home, a={a}, v={v})\n"
            # 홈에 닿았다 — 레지스터 276 을 세운다. 태스크가 돌지 않는
            # 동안에는 이 스크립트 말고 아무도 이 값을 갱신하지 않는다.
            "  write_port_register(276, 1)\n"
            "end"
        )
        # 돌고 있는 태스크(스캔·마킹)를 **먼저 세운다.** 태스크가 도는 채로
        # 30001 로 스크립트를 보내면 컨트롤러가 거부하거나 태스크와 뒤섞인다.
        # 홈 이동은 언제 불러도(ERUT·RCS) 따로 돌아야 한다.
        stop_reply = self.robot_dash.robot_stop()
        if stop_reply is None:
            self.get_logger().warn(
                f"[move_home] 태스크 정지 응답 없음 — {self.robot_dash.last_error}")
        time.sleep(self._HOME_AFTER_STOP_S)
        # 홈으로 가는 **동안**은 홈이 아니다. 태스크를 세운 뒤에 내린다 —
        # 먼저 내리면 아직 도는 태스크의 발행 스레드가 다시 덮어쓴다.
        self._leaving_home()
        ok = self._send_script(script)
        res.success = bool(ok)
        res.message = "[move_home] 홈 이동을 요청했습니다." if ok else "[move_home] 스크립트 전송 실패"
        return res

    #: probe_dist 를 로봇에서 못 읽었을 때 쓰는 후퇴 한도 [mm].
    _HOME_RETREAT_FALLBACK_MM = 100.0

    def _retreat_m(self):
        """벽에서 먼저 물러날 거리 [m]. 태스크가 쓰는 probe_dist(mm)와 같다."""
        probe_dist = self.robot_dash.get_variable("probe_dist")
        if not isinstance(probe_dist, (int, float)) or probe_dist <= 0:
            probe_dist = self._HOME_RETREAT_FALLBACK_MM
        return round(float(probe_dist) / 1000.0, 4)

    #: 상단면에서 들어 올릴 거리를 모를 때 [mm].
    _TOP_LIFT_FALLBACK_MM = 100.0

    def _top_lift_m(self):
        """ㄱ자 홀더가 모재 윗면에 얹혀 있으면 먼저 들어 올릴 거리 [m], 아니면 0 (2026-12-30).

        상단면 태스크(<버전>_top)가 윗면을 누른 채 멈추면, 그대로 벽에서 물러날 때 홀더가 윗면을 긁으며 끌려 나온다.
        마지막으로 튼 스캔 태스크가 상단면이고, 태스크 변수 top_over 가 1 이거나 294(원점 도착) = 1 인데
        295(스캔 끝)가 아직이면 얹혀 있다.
        """
        path = getattr(self, '_last_scan_path', None) or self._param_str('scan_task_path', '')
        if '_top' not in self._task_name(path) or getattr(self, '_top_cleared', False):
            return 0.0
        if self.robot_dash.get_variable('top_over') != 1:
            regs = self.robot_modbus.get_all_registers(294, 2)
            if not regs or len(regs) != 2 or regs[0] != 1 or regs[1] == 1:
                return 0.0
        entry = self.registers.write_entry('top_probe_drop')
        drop = self.robot_modbus.get_register(entry.address) if entry.available else None
        mm = drop / 10.0 if drop else self.robot_dash.get_variable('top_probe_rise')
        if not isinstance(mm, (int, float)) or mm <= 0:
            mm = self._TOP_LIFT_FALLBACK_MM
        self.get_logger().info(f"[top] 홀더가 윗면에 얹혀 있어 먼저 {mm:g} mm 들어 올립니다.")
        return round(float(mm) / 1000.0, 4)

    def _via_standby_script(self, retreat_m):
        """지금 자리에서 스캔 대기 위치(mh_sb)까지 가는 스크립트 줄.

        벽에서 물러나 대기 위치 선상 · 높이에 맞춘 뒤 movej 대기 위치. 홈 이동 · 대기 위치
        이동 · 그리퍼 위치 이동이 같이 쓴다. 벽 방향은 **대기 위치의 툴 Z(수평 성분)** 로 정한다(cb_move_home 참고).
        원통 상단면에 얹힌 채 멈췄으면 툴 +Y 로 먼저 들어 올린다.
        """
        a, v = self._MOVEJ_A, self._MOVEJ_V
        lift = self._top_lift_m()
        up = (f"movel(pose_trans(get_actual_tool_flange_pose(), [0, {lift}, 0, 0, 0, 0]),"
              " a=0.2, v=0.03)\n") if lift > 0 else ""
        return up + (
            "mh_ref = get_forward_kin(mh_sb)\n"
            # 벽 방향 n = 대기 위치 툴 Z 의 수평 성분(단위 벡터).
            "mh_rz = pose_trans(mh_ref, [0, 0, 1, 0, 0, 0])\n"
            "mh_nx = mh_rz[0] - mh_ref[0]\n"
            "mh_ny = mh_rz[1] - mh_ref[1]\n"
            "mh_nl = sqrt(mh_nx * mh_nx + mh_ny * mh_ny)\n"
            "if (mh_nl > 0.5):\n"
            "  mh_nx = mh_nx / mh_nl\n"
            "  mh_ny = mh_ny / mh_nl\n"
            "  mh_cur = get_actual_tool_flange_pose()\n"
            "  mh_cp = pose_trans(mh_cur, [0, 0, 1, 0, 0, 0])\n"
            # 툴 Z 가 벽 쪽을 얼마나 보는가(cos).
            "  mh_cz = (mh_cp[0] - mh_cur[0]) * mh_nx + (mh_cp[1] - mh_cur[1]) * mh_ny\n"
            "  mh_back = 0\n"
            "  if (mh_cz > 0.2):\n"
            "    mh_back = ((mh_cur[0] - mh_ref[0]) * mh_nx"
            " + (mh_cur[1] - mh_ref[1]) * mh_ny) / mh_cz\n"
            f"    if (mh_back > {retreat_m}):\n"
            f"      mh_back = {retreat_m}\n"
            "    end\n"
            "  end\n"
            "  if (mh_back > 0.001):\n"
            "    movel(pose_trans(mh_cur, [0, 0, -mh_back, 0, 0, 0]), a=0.4, v=0.1)\n"
            "  end\n"
            # 아직 대기 위치보다 벽 쪽이면 남은 만큼 n 반대로 곧게 물러난다.
            "  mh_up = get_actual_tool_flange_pose()\n"
            "  mh_dn = (mh_up[0] - mh_ref[0]) * mh_nx + (mh_up[1] - mh_ref[1]) * mh_ny\n"
            "  if (mh_dn > 0.001):\n"
            "    mh_up[0] = mh_up[0] - mh_dn * mh_nx\n"
            "    mh_up[1] = mh_up[1] - mh_dn * mh_ny\n"
            "    movel(mh_up, a=0.4, v=0.1)\n"
            "  end\n"
            "end\n"
            # 높이는 대기 위치 높이로 올리거나 내린다.
            "mh_up = get_actual_tool_flange_pose()\n"
            "if (mh_up[2] < mh_ref[2] - 0.001 or mh_up[2] > mh_ref[2] + 0.001):\n"
            "  mh_up[2] = mh_ref[2]\n"
            "  movel(mh_up, a=0.4, v=0.1)\n"
            "end\n"
            f"movej(mh_sb, a={a}, v={v})\n"
        )

    def _to_standby_program(self, name):
        """(프로그램 앞부분, 오류) — 지금 자리에서 스캔 대기 위치까지 가는 스크립트 줄들.

        홈 근처면 movej 대기 위치(태스크 dus6_leave_home 과 같다), 그 밖(벽 앞 · 조그로 옮긴
        자리)이면 벽에서 물러나 대기 위치로.
        """
        home = self._home_joint_target()
        standby = self._standby_joint_target()
        if not standby:
            return None, f"[{name}] 스캔 대기 위치를 모릅니다 — RCS 나 펜던트에서 먼저 저장하세요."
        if not home:
            home = list(standby)
        home = [round(float(v), 5) for v in home]
        standby = [round(float(v), 5) for v in standby]
        tol = self._home_near_tol()
        a, v = self._MOVEJ_A, self._MOVEJ_V
        far = self._via_standby_script(self._retreat_m())
        lines = (
            f"  mh_home = {home}\n"
            f"  mh_sb = {standby}\n"
            "  set_tcp([0, 0, 0, 0, 0, 0])\n"
            "  mh_q = get_actual_joint_positions()\n"
            + _indent(_max_joint_gap("mh_far", "mh_home"), 1)
            + f"  if (mh_far <= {tol}):\n"
            + f"    movej(mh_sb, a={a}, v={v})\n"
            + "  else:\n"
            + _indent(far, 2)
            + "  end\n"
        )
        return lines, ""

    def _gripper_contact_target(self):
        """그리퍼 접촉 위치(플랜지 pose) [m, rad]. 모르면 None.

        308 이 1 이고 316~321 이 차 있으면 그 값, 아니면 로봇의 gripper_target_pose.
        """
        flag = self.registers.write_entry('pose_src')
        entry = self.registers.write_entry('start_pose')
        if (flag.available and entry.available
                and self.robot_modbus.get_register(flag.address) == 1):
            regs = self.robot_modbus.get_all_registers(entry.address, entry.count)
            if regs and len(regs) == 6 and any(regs):
                scales = self.registers.scales_for(entry)
                # 위치 0.1 mm · 회전 mrad → m · rad
                return [round(r * sc / 1000.0, 6) for r, sc in zip(regs, scales)]
        return self._robot_joint_variable('gripper_target_pose')

    def _send_motion_program(self, name, program):
        """돌던 태스크를 세우고 홈 플래그를 내린 뒤 30001 로 프로그램을 보낸다."""
        stop_reply = self.robot_dash.robot_stop()
        if stop_reply is None:
            self.get_logger().warn(f"[{name}] 태스크 정지 응답 없음 — {self.robot_dash.last_error}")
        time.sleep(self._HOME_AFTER_STOP_S)
        self._leaving_home()
        return self._send_script(program)

    def cb_move_standby(self, req, res):
        """스캔 대기 위치로 간다(2026-11-12, Cobot 조그 화면 「이동」).

        홈에서는 movej 한 번(태스크와 같다), 벽 앞이면 홈 이동처럼 먼저 물러나 대기 위치
        선상 · 높이에 맞춘 뒤 movej.
        """
        if not self.connected:
            res.success = False
            res.message = "[move_standby] 로봇에 연결되어 있지 않습니다."
            return res
        refusal = self._park_path_refusal("move_standby")
        if refusal:
            res.success = False
            res.message = refusal
            return res
        lines, error = self._to_standby_program("move_standby")
        if error:
            res.success = False
            res.message = error
            return res
        ok = self._send_motion_program("move_standby", "def move_standby_now():\n" + lines + "end")
        res.success = bool(ok)
        res.message = ("[move_standby] 스캔 대기 위치 이동을 요청했습니다." if ok
                       else "[move_standby] 스크립트 전송 실패")
        return res

    def cb_move_gripper(self, req, res):
        """그리퍼 접촉 위치 **앞**(probe_dist 만큼 물러난 자리)으로 간다(2026-11-12).

        태스크와 같은 길이다: 스캔 대기 위치를 거쳐(dus6_leave_home) 높이를 먼저 맞추고
        직선으로 시작 자리에 선다(dus6_move_start, 툴 플랜지 TCP). 접촉 위치 자체로는 가지
        않는다 — 태스크도 거기서부터는 센서로 찾아 들어가고, 차량이 티칭 때보다 벽에 가까우면
        그대로 밀고 들어가 벽을 친다. 마지막 거리는 조그로 확인한다.
        """
        if not self.connected:
            res.success = False
            res.message = "[move_gripper] 로봇에 연결되어 있지 않습니다."
            return res
        refusal = self._park_path_refusal("move_gripper")
        if refusal:
            res.success = False
            res.message = refusal
            return res
        contact = self._gripper_contact_target()
        if not contact:
            res.success = False
            res.message = "[move_gripper] 그리퍼 접촉 위치를 모릅니다 — 먼저 저장하세요."
            return res
        lines, error = self._to_standby_program("move_gripper")
        if error:
            res.success = False
            res.message = error
            return res
        retreat_m = self._retreat_m()
        contact = [round(float(c), 6) for c in contact]
        program = (
            "def move_gripper_now():\n"
            + f"  mg_c = {contact}\n"
            + f"  mg_t = pose_trans(mg_c, [0, 0, -{retreat_m}, 0, 0, 0])\n"
            + lines
            + "  mg_up = get_actual_tool_flange_pose()\n"
            + "  if (mg_up[2] < mg_t[2] - 0.001):\n"
            + "    mg_up[2] = mg_t[2]\n"
            + "    movel(mg_up, a=0.4, v=0.1)\n"
            + "  end\n"
            + "  movel(mg_t, a=0.4, v=0.1)\n"
            + "end"
        )
        ok = self._send_motion_program("move_gripper", program)
        res.success = bool(ok)
        res.message = (f"[move_gripper] 그리퍼 접촉 위치 {retreat_m * 1000:.0f} mm 앞으로 이동을 요청했습니다."
                       if ok else "[move_gripper] 스크립트 전송 실패")
        return res

    # ---- 그리퍼 부착 (2026-12-24, RCS 「그리퍼 부착」) ---------------------------------------
    #: 밀착 감지 툴 DI — 5축 홀더 0 · 8축 홀더 1, 밀착 리미트 2(태스크 dus7_init 과 같다).
    ATTACH_TOUCH_DI = {5: 0, 8: 1}
    ATTACH_LIMIT_DI = 2
    #: 레지스터 365 — 1 가는 중 · 2 센서가 닿아 멈춤 · 3 끝까지 가도 안 닿음 · 4 출발 전부터 센서가 켜져 있음.
    ATTACH_MOVING, ATTACH_TOUCHED, ATTACH_NOT_FOUND, ATTACH_SENSOR_ON = 1, 2, 3, 4
    #: 센서를 보며 전진하는 속도 [m/s] · 가속도 [m/s^2] — 태스크의 접촉 탐색(v_l / 3)과 같다.
    _ATTACH_SEEK_V = 0.033
    _ATTACH_SEEK_A = 0.4
    #: seek_limit(접근 자세에서 전진하는 한도)를 로봇에서 못 읽었을 때 [mm].
    _ATTACH_SEEK_FALLBACK_MM = 100.0
    #: 리미트가 켜졌을 때 물러나는 한 걸음 [m] · 최대 횟수.
    _ATTACH_BACK_M = 0.002
    _ATTACH_BACK_TRIES = 10

    def cb_attach_gripper(self, res, holder):
        """홈에서 그리퍼 부착 위치로 가, 툴 +Z 로 천천히 전진하다 밀착 센서가 닿으면 선다.

        모재에 붙여 놓고 프로브 상태를 보려는 것이다. 태스크의 중앙 접촉(dus7_leave_home → dus7_move_start →
        dus7_probe_c)과 같은 길이다: 홈 → movej 스캔 대기 위치 → 부착 자세의 툴 Y(높이)부터 맞춤 → 부착 자세
        probe_dist 앞 → 거기서부터 센서를 보며 전진. 앞에서부터 보는 것은 차량이 티칭 때보다 벽에 가까워도
        그대로 밀지 않게다. seek_limit 까지 안 닿으면 선다. 벽에서 떼는 것은 홈 이동(move_home)이 한다.

        전진은 펜던트 「방향 + Until」 노드가 만드는 것과 같은 모양이다 — movel 을 스레드로 띄우고 센서가 켜지면
        stop_thread · stopl(태스크 pc_press 와 같다).
        결과는 레지스터 365 에 쓴다(robot/status/attach_state).
        """
        name = "attach_gripper"
        why = ""
        contact = None
        if not self.connected:
            why = "로봇에 연결되어 있지 않습니다."
        elif getattr(self, '_last_codes', {}).get('task_state') in (1, 2):
            why = "로봇 태스크가 도는 중입니다 — 먼저 정지하세요."
        elif not self._at_home_now():
            why = "로봇이 홈에 있지 않습니다 — 먼저 로봇을 홈으로 보내세요."
        else:
            contact = self._gripper_contact_target()
            if not contact or not any(contact):
                why = "그리퍼 부착 위치를 모릅니다 — 펜던트에서 먼저 티칭하세요."
        lines = ""
        if not why:
            lines, why = self._to_standby_program(name)
        if why:
            res.success = False
            res.message = why if why.startswith("[") else f"[{name}] {why}"
            return res
        seek_mm = self.robot_dash.get_variable("seek_limit")
        if not isinstance(seek_mm, (int, float)) or seek_mm <= 0:
            seek_mm = self._ATTACH_SEEK_FALLBACK_MM
        program = self._attach_program(
            [round(float(c), 6) for c in contact], self._retreat_m(),
            round(float(seek_mm) / 1000.0, 4), self.ATTACH_TOUCH_DI[holder], lines)
        self.write_register('attach_state', self.ATTACH_MOVING)
        ok = self._send_motion_program(name, program)
        if not ok:
            self.write_register('attach_state', 0)
        res.success = bool(ok)
        res.message = (f"[{name}] {holder}축 홀더 부착을 시작했습니다 — 센서가 닿으면 멈춥니다." if ok
                       else f"[{name}] 스크립트 전송 실패")
        return res

    def _attach_program(self, contact, retreat_m, seek_m, touch_di, to_standby):
        """그리퍼 부착 스크립트. 365 = 1 은 노드가 미리 쓴다 — 첫 sleep 은 RCS 가 그 값을 볼 시간이다."""
        touch, limit = f"get_tool_digital({touch_di})", f"get_tool_digital({self.ATTACH_LIMIT_DI})"
        v, a = self._ATTACH_SEEK_V, self._ATTACH_SEEK_A
        go = (
            to_standby
            # 높이(부착 자세의 툴 Y)를 먼저 맞추고 그 높이에서 벽 쪽으로 간다(dus7_move_start 와 같다).
            + "  ag_p = pose_trans(pose_inv(ag_t), get_actual_tool_flange_pose())\n"
            "  if (ag_p[1] < -0.001 or ag_p[1] > 0.001):\n"
            "    ag_p = [ag_p[0], 0, ag_p[2], ag_p[3], ag_p[4], ag_p[5]]\n"
            "    movel(pose_trans(ag_t, ag_p), a=0.4, v=0.1)\n"
            "  end\n"
            "  movel(ag_t, a=0.4, v=0.1)\n"
            # 툴 +Z 로 한도까지 가는 movel 을 띄워 놓고, 센서가 켜지는 순간 세운다.
            f"  ag_far = pose_trans(ag_t, [0, 0, {round(retreat_m + seek_m, 4)}, 0, 0, 0])\n"
            "  ag_r = 0\n"
            "  ag_h = start_thread(ag_rush, (ag_far,), detach_mode = False)\n"
            "  while (ag_r == 0):\n"
            f"    if ({touch} or {limit}):\n"
            f"      ag_r = {self.ATTACH_TOUCHED}\n"
            "    elif (pose_dist(get_actual_tool_flange_pose(), ag_far) < 0.0005):\n"
            f"      ag_r = {self.ATTACH_NOT_FOUND}\n"
            "    else:\n"
            "      sync()\n"
            "    end\n"
            "  end\n"
            "  stop_thread(ag_h)\n"
            "  stopl(1.2)\n"
            # 너무 눌렸으면(리미트) 꺼질 때까지 조금씩 뺀다 — 태스크의 접촉 탐색과 같다.
            "  ag_n = 0\n"
            f"  while ({limit} and ag_n < {self._ATTACH_BACK_TRIES}):\n"
            "    ag_n = ag_n + 1\n"
            "    movel(pose_trans(get_actual_tool_flange_pose(), "
            f"[0, 0, -{self._ATTACH_BACK_M}, 0, 0, 0]), a={a}, v={v})\n"
            "  end\n"
            "  write_port_register(365, ag_r)\n")
        return (
            "def attach_gripper_now():\n"
            "  def ag_rush(ag_to):\n"
            f"    movel(ag_to, a={a}, v={v})\n"
            "  end\n"
            f"  ag_c = {contact}\n"
            f"  ag_t = pose_trans(ag_c, [0, 0, -{retreat_m}, 0, 0, 0])\n"
            "  sleep(1.0)\n"
            # 출발 전부터 켜져 있으면 센서를 믿을 수 없다(고장 · 눌림) — 움직이지 않는다.
            f"  if ({touch} or {limit}):\n"
            f"    write_port_register(365, {self.ATTACH_SENSOR_ON})\n"
            "  else:\n"
            + _indent(go, 1)
            + "  end\n"
            "end")

    #: 태스크를 세운 뒤 스크립트를 보내기까지 기다리는 시간 [s].
    #: 정지가 끝나기 전에 보내면 컨트롤러가 "실행 중"으로 거부한다.
    _HOME_AFTER_STOP_S = 0.5

    #: 홈 · 대기 위치로 가는 movej 가속도 [rad/s^2] · 속도 [rad/s].
    _MOVEJ_A = 1.4
    _MOVEJ_V = 0.5

    def _at_home_now(self):
        """지금 관절값이 홈 관절값 안쪽인가(home_tol_j, 이미 홈이면 home_leave_tol_j)."""
        joints = getattr(self, '_last_joint_mrad', None)
        home = self._home_joint_target()
        if not joints or len(joints) != 6 or not home:
            return False
        tol = max(self._home_near_tol(),
                  float(self.get_parameter('home_leave_tol_j').value))
        return all(abs(q / 1000.0 - h) <= tol for q, h in zip(joints, home))

    def _home_near_tol(self):
        """홈으로 보는 관절 오차 [rad] — home_near_tol_deg 와 home_tol_j 중 큰 값."""
        near = math.radians(float(self.get_parameter('home_near_tol_deg').value))
        return max(float(self.get_parameter('home_tol_j').value), near)

    def cb_flange_tcp(self, req, res):
        """로봇 TCP 를 툴 플랜지로 되돌린다(2026-11-09).

        저장하는 위치(홈 · 스캔 대기 위치 · 그리퍼 접촉 위치)는 모두 툴 플랜지 기준이다.
        태스크가 홀더 끝점 TCP 로 움직이다 멈추면 그 TCP 가 남아, 그때 읽은 TCP 좌표(384~389)는
        플랜지가 아니다. RCS 는 시작 포즈를 저장하기 전에 이걸 부르고 잠시 뒤 값을 읽는다.
        태스크가 도는 중이면 보내지 않는다 — 30001 프로그램이 태스크를 끊는다.
        """
        if not self.connected:
            res.success = False
            res.message = "[flange_tcp] 로봇에 연결되어 있지 않습니다."
            return res
        if getattr(self, '_last_codes', {}).get('task_state') in (1, 2):
            res.success = False
            res.message = "[flange_tcp] 로봇 태스크가 도는 중이라 TCP 를 바꾸지 않습니다."
            return res
        ok = self._send_script("set_tcp([0, 0, 0, 0, 0, 0])")
        res.success = bool(ok)
        res.message = "[flange_tcp] TCP 를 툴 플랜지로 맞췄습니다." if ok else "[flange_tcp] 스크립트 전송 실패"
        return res

    #: 대시보드가 **답은 했지만 거절한** 응답에 들어가는 말들.
    #: 예) "Failed to execute: play", "... not supported in local control mode"
    _DASH_REFUSALS = ("fail", "not supported", "error", "not allowed", "can not", "cannot")

    def _execute_dash_cmd(self, func, name, response):
        """대시보드 명령을 보내고 결과를 서비스 응답에 담는다.

        예전에는 응답이 **오기만 하면** 성공으로 쳤다 — 컨트롤러가
        "Failed to execute: play" 로 거절해도 RCS 는 성공으로 받았다.
        그리고 연결이 끊겨 None 이 오면 "Result: None" 만 남아 원인을
        알 수 없었다. 이제 거절 문구면 실패로, None 이면 끊긴 사유를
        함께 돌려준다.
        """
        res_str = func()
        if res_str is None:
            reason = getattr(self.robot_dash, "last_error", "") or "응답 없음"
            response.success = False
            response.message = f"[{name}] 대시보드 응답 없음 — {reason}"
            self.get_logger().warn(response.message)
            return response
        refused = any(word in res_str.lower() for word in self._DASH_REFUSALS)
        response.success = not refused
        response.message = f"[{name}] Result: {res_str}"
        if refused:
            self.get_logger().warn(f"[{name}] 컨트롤러가 거절: {res_str}")
        return response

    def cb_dash_mode(self, req, res):
        return self._execute_dash_cmd(self.robot_dash.robot_mode, "robotMode", res)

    def cb_dash_status(self, req, res):
        return self._execute_dash_cmd(self.robot_dash.robot_status, "status", res)

    def cb_dash_power_on(self, req, res):
        return self._execute_dash_cmd(self.robot_dash.robot_power_on, "robotControl -on", res)

    def cb_dash_power_off(self, req, res):
        return self._execute_dash_cmd(self.robot_dash.robot_power_off, "robotControl -off", res)

    def cb_dash_brake(self, req, res):
        return self._execute_dash_cmd(self.robot_dash.robot_brakeRelease, "brakeRelease", res)

    def cb_dash_close_safety_dialog(self, req, res):
        return self._execute_dash_cmd(
            self.robot_dash.robot_close_safety_dialog, "closeSafetyDialog", res)

    def cb_dash_unlock_protective_stop(self, req, res):
        return self._execute_dash_cmd(
            self.robot_dash.robot_unlock_protective_stop, "unlockProtectiveStop", res)

    def cb_dash_safety_reset(self, req, res):
        return self._execute_dash_cmd(self.robot_dash.robot_safety_reset, "safety -r", res)

    def cb_dash_play(self, req, res):
        return self._execute_dash_cmd(self.robot_dash.robot_play, "play", res)

    def cb_dash_remote_on(self, req, res):
        """원격 제어 모드를 켠다. 이걸 켜야 play/stop 이 먹는다."""
        return self._execute_dash_cmd(
            self.robot_dash.robot_remote_control_on, "remoteControl -on", res)

    def cb_dash_pause(self, req, res):
        return self._execute_dash_cmd(self.robot_dash.robot_pause, "pause", res)

    def cb_dash_stop(self, req, res):
        return self._execute_dash_cmd(self.robot_dash.robot_stop, "stop", res)

    def cb_dash_task_status(self, req, res):
        return self._execute_dash_cmd(self.robot_dash.robot_task_status, "task -s", res)

    def destroy_node(self):
        self.robot_dash.disconnect_29999()
        self.robot_primary.disconnect_30001()
        self.robot_modbus.disconnect()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    try:
        node = RobotControlNode()
        rclpy.spin(node)
    except SystemExit:
        pass
    except KeyboardInterrupt:
        pass
    finally:
        if 'node' in locals():
            node.destroy_node()
        # Ctrl+C 면 rclpy 가 신호 처리에서 이미 shutdown 했다 — 두 번 부르면 RCLError 가 난다.
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
