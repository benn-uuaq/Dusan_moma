"""Exercise ROS services, actual TCP framing and PLC feedback on loopback."""
import csv
import socketserver
import struct
import threading
from time import monotonic
from types import SimpleNamespace

import pytest
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PointStamped, PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from rclpy.clock import Clock, ClockType
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from vehicle_interfaces.msg import RobotStatus
from vehicle_interfaces.srv import ManualCommand, MeasureLap, ResetOdometry, RobotControl, SetJob, SetMvLift, SetParms

from steer_agv_controller_py.agv_controller_node import AgvControllerNode


class MockPlc(socketserver.StreamRequestHandler):
    def handle(self):
        registers = self.server.registers
        distance = 0.0
        last = monotonic()
        while True:
            data = bytearray()
            while not data.endswith(b"\r"):
                ch = self.rfile.read(1)
                if not ch:
                    return
                data.extend(ch)
            op, device, *args = data.decode().strip().split()
            address = int(device.split(".")[0][2:])
            now = monotonic()
            speed = registers.get(106, 0)
            if speed > 32767:
                speed -= 65536
            if registers.get(103, 0) != 1:
                speed = 0
            distance += speed * (now-last)
            distance += self.server.coast_mm
            self.server.coast_mm = 0
            last = now
            if op == "RDS":
                if self.server.drop_reads:
                    return
                words = [0]*int(args[0])
                if address == 0:
                    state = registers.get(103, 0)
                    if self.server.hold_finish_feedback and state == 0:
                        state = 32
                    if not self.server.auto_ready:
                        state, speed = 0, 0
                    words[:3] = [int(now*1000) % 65536, self.server.mode, state]
                    words[25] = int(state == 2 if self.server.mode == 2 else self.server.manual_outrig)
                    if getattr(self.server, "auto_outrig", None) is not None:
                        words[25] = int(self.server.auto_outrig)
                    if getattr(self.server, "initializing", False):
                        words[2], words[3] = 16, 1  # 초기화 동안 INITIALIZE · AGV_BUSY
                    words[30] = int(self.server.estop)
                    words[31] = int(self.server.auto_ready)
                    words[21] = self.server.fl_steer_centideg & 0xffff
                    words[32] = speed & 0xffff
                    words[33] = int(self.server.lift_busy)
                    words[35] = self.server.guide_done
                    height = self.server.lift_feedback_mm
                    if height is None:
                        height = (registers.get(108, 0) if self.server.mode == 2
                                  else self.server.manual_height_mm)
                    words[26:28] = struct.unpack("<HH", struct.pack("<i", height))
                    for i in range(4):
                        words[5+2*i:7+2*i] = struct.unpack("<HH", struct.pack("<i", round(distance)))
                        wheel_speed = (self.server.wheel_speed_override if self.server.wheel_speed_override is not None
                                       else speed)
                        words[13+2*i:15+2*i] = struct.unpack("<HH", struct.pack("<i", wheel_speed))
                else:
                    words[0] = self.server.obstacle
                answer = " ".join(map(str, words))
            else:
                values = list(map(int, args if op == "WR" else args[1:]))
                if address == 104 and self.server.reject_reset:
                    self.server.reset_failures += 1
                    self.wfile.write(b"E1\r\n")
                    continue
                for i, value in enumerate(values):
                    registers[address+i] = value
                    self.server.writes.append((address+i, value))
                    if address+i in (105, 126, 127):
                        registers[address+i] = 0  # 초기화와 아웃트리거 기동 신호는 PLC가 소비한다.
                    if (address+i == 108 and self.server.mode == 2) or (address+i == 124 and value == 1):
                        self.server.lift_busy = True
                    if address+i == 124 and value == 1 and self.server.lift_feedback_mm is None:
                        self.server.manual_height_mm = registers[108]
                        registers[124] = 0  # PLC가 수동 이동을 완료한 뒤 직접 클리어한다.
                answer = "OK"
            self.wfile.write((answer+"\r\n").encode())


def test_reverse_job_hold_lift_and_repeated_reset_via_ros(monkeypatch, tmp_path):
    monkeypatch.setattr("steer_agv_controller_py.plc_client.read_cpu_temperature_word", lambda: 527)
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", "163")
    server = socketserver.ThreadingTCPServer(("127.0.0.1", 0), MockPlc)
    server.registers = {}
    server.writes = []
    server.mode, server.obstacle = 2, 0
    server.estop = False
    server.hold_finish_feedback = False
    server.auto_ready, server.coast_mm = True, 0
    server.wheel_speed_override = None
    server.fl_steer_centideg = 0
    server.guide_done = 1  # 이전 ALIGN 완료 피드백이 남은 상황
    server.manual_outrig = False
    server.drop_reads = False
    server.lift_feedback_mm = None
    server.lift_busy = False
    server.manual_height_mm = 350  # 수동 모드의 첫 200 mm 요청은 하강이다.
    server.reject_reset, server.reset_failures = False, 0
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    rclpy.init(args=["--ros-args", "-p", "plc_enabled:=true", "-p", "plc_writes_enabled:=true",
                     "-p", "plc_host:=127.0.0.1", "-p", f"plc_port:={server.server_address[1]}",
                     "-p", f"debug_log_dir:={tmp_path}"])
    controller = AgvControllerNode()
    peer = Node("steer_agv_test_peer")
    executor = SingleThreadedExecutor()
    executor.add_node(controller)
    executor.add_node(peer)
    tf_buffer = Buffer()
    listener = TransformListener(tf_buffer, peer)
    statuses, odom, start_requests = [], [], []
    peer.create_subscription(RobotStatus, "/vehicle/robot_status", statuses.append, 10)
    peer.create_subscription(Odometry, "/odom", odom.append, 10)
    peer.create_subscription(Bool, "/vehicle/start_request", start_requests.append, 10)

    def until(check, timeout=6):
        deadline = monotonic() + timeout
        while not check():
            assert monotonic() < deadline, (statuses[-1:] or server.registers)
            executor.spin_once(timeout_sec=0.02)

    def call(kind, name, **fields):
        client = peer.create_client(kind, "/vehicle/"+name)
        until(client.service_is_ready)
        future = client.call_async(kind.Request(**fields))
        until(future.done)
        return future.result()

    def initialize():
        count = server.writes.count((105, 1))
        assert call(ManualCommand, "manual_command", cmd_init=1).success
        until(lambda: server.writes.count((105, 1)) == count + 1 and controller.jobs.init_request.done())

    try:
        until(lambda: statuses and statuses[-1].state == "STOP" and odom and start_requests)
        assert statuses[-1].lift_state == "STOP"
        assert start_requests[-1].data is True
        # DM031이 계속 0인 동안 실제 PLC에 거리·반경을 쓰고 이동 출력은 중립으로 유지한다.
        assert controller.get_parameter("standoff").value == pytest.approx(0.85)
        until(lambda: server.registers.get(110) == 850 and server.registers.get(111) == 1250)
        server.auto_ready = False
        until(lambda: controller.sample().fast.auto_ready is False)
        # AUTO에서는 DM031=0이어도 초기화만 허용한다. 다른 스위치와 섞으면 전체를 거부한다.
        for switch in (dict(cmd_mv_fwd=True), dict(cmd_trn_right=True),
                       dict(cmd_outrg_set=2), dict(cmd_mv_lift=1, lift_height=0.1)):
            assert not call(ManualCommand, "manual_command", **switch).success
            assert not call(ManualCommand, "manual_command", cmd_init=1, **switch).success
        server.wheel_speed_override = 20
        until(lambda: controller.sample().fast.wheels[0].speed_mps == 0.02)
        assert not call(ManualCommand, "manual_command", cmd_init=1).success
        server.wheel_speed_override = None
        server.lift_busy = True
        until(lambda: controller.sample().fast.lift_busy)
        assert not call(ManualCommand, "manual_command", cmd_init=1).success
        server.lift_busy = False
        until(lambda: not controller.sample().fast.lift_busy)
        initialize()
        until(lambda: controller.jobs.init_request is None)
        assert server.writes.count((105, 1)) == 1
        result = call(SetParms, "parameters", body_offset=0.8, standoff=0.8, radius=1.2)
        assert result.success
        until(lambda: server.registers.get(110) == 800 and server.registers.get(111) == 1200)
        assert all(server.registers[dm] == 0 for dm in (103, 106, 120, 121, 122, 123))
        server.auto_ready = True
        until(lambda: controller.sample().fast.auto_ready)
        assert controller.get_parameter("body_offset").value == pytest.approx(0.8)
        assert server.registers[103] == 0 and server.registers[106] == 0
        assert not call(SetParms, "parameters", body_offset=0.8, standoff=0.9, radius=0.0).success
        assert controller.get_parameter("radius").value == pytest.approx(1.2)
        assert call(SetParms, "parameters", body_offset=0.6, standoff=1.0, radius=1.25).success
        until(lambda: server.registers.get(110) == 1000 and server.registers.get(111) == 1250)
        # 실제 서비스, ROS 동기화, PLC TCP 쓰기 순서와 odom/TF 초기화까지 확인한다.
        optical = peer.create_publisher(PointStamped, "/sensor/qr", 1)
        ground = peer.create_publisher(PoseStamped, "/vehicle/marker_pose", 1)
        error_x = -0.0034  # 카메라에서 중앙으로 보이더라도 차체는 중앙을 벗어날 수 있다.
        base_y = -0.080

        def marker():
            point, pose = PointStamped(), PoseStamped()
            point.header.frame_id, pose.header.frame_id = "cam_optical_frame", "marker_ground"
            point.header.stamp = pose.header.stamp = peer.get_clock().now().to_msg()
            point.point.x, point.point.z = error_x, 0.9
            pose.pose.position.x, pose.pose.position.y = 1.35, base_y
            pose.pose.orientation.z, pose.pose.orientation.w = 0.6, 0.8
            optical.publish(point)
            ground.publish(pose)

        camera = peer.create_timer(0.05, marker, clock=Clock(clock_type=ClockType.STEADY_TIME))
        until(lambda: controller.fresh_marker())
        def start_align(job_id):
            return call(MeasureLap, "measure_lap", job_id=job_id, mode="ALIGN", speed=0.03, standoff=0.9)
        assert call(RobotControl, "robot_control", state="FINISH").success
        until(lambda: statuses[-1].state == "FINISH")
        server.hold_finish_feedback = True
        # 잘못된 작업은 FINISH를 해제하지 않는다.
        assert not start_align("").success
        for speed in (0., .0099):
            result = call(MeasureLap, "measure_lap", job_id="too-slow", mode="ALIGN", speed=speed)
            assert not result.success and "minimum" in result.message
            result = call(SetJob, "set_job", job_id="too-slow", set_dist=0.1, set_speed=speed, radius=1.0)
            assert not result.success and "minimum" in result.message
        assert server.registers[103] == 32
        assert start_align("plate-1").success
        until(lambda: server.registers[103] == 0 and statuses[-1].job_id == "plate-1")
        assert statuses[-1].state == "FINISH" and controller.jobs.align.waiting_for_stop
        assert server.registers[106] == 0 and (130, 1) not in server.writes
        assert (103, 1) not in server.writes
        server.hold_finish_feedback = False
        until(lambda: server.registers[106] == 30 and controller.jobs.align.path >= .003)
        assert call(RobotControl, "robot_control", state="PAUSE").success
        until(lambda: controller.previous.fast.state == 4 and statuses[-1].lap_state == "PAUSED")
        base_y = 0.04
        until(lambda: controller.fresh_marker() and controller.fresh_marker().pose[1] == base_y)
        assert call(RobotControl, "robot_control", state="RUNNING").success
        until(lambda: server.registers[106] == 65536-30)
        base_y = 0.006
        until(lambda: server.registers[106] == 65536-10)
        assert all(addr != 130 for addr, _ in server.writes)
        base_y = 0.003
        until(lambda: (130, 1) in server.writes)
        guide_start = server.writes.index((130, 1))
        reverse = server.writes.index((106, 65536-30))
        assert (106, 0) in server.writes[reverse+1:guide_start]
        assert (103, 0) in server.writes[reverse+1:guide_start]
        assert server.writes.index((110, 900)) < guide_start
        assert controller.jobs.align.state == "RUNNING"
        # 이전 DM035=1은 무시한다. 가이드 후에는 QR X가 달라져도 휠 정지만 확인한다.
        error_x = 0.02
        base_y = -0.45
        until(lambda: controller.fresh_marker() and controller.fresh_marker().error_x == error_x)
        server.guide_done = 0
        until(lambda: not controller.previous.fast.guide_done)
        server.wheel_speed_override = 20  # DM035가 먼저 켜져도 휠이 움직이면 완료하지 않는다.
        server.guide_done = 1
        until(lambda: controller.previous.fast.guide_done
              and all(w.speed_mps == 0.02 for w in controller.previous.fast.wheels))
        assert controller.jobs.align.state == "RUNNING"
        assert (server.registers[103], server.registers[106]) == (0, 0)
        server.wheel_speed_override = 0
        until(lambda: statuses[-1].lap_state == "DONE")
        server.wheel_speed_override = None
        for _ in range(15):
            executor.spin_once(timeout_sec=0.01)
        assert controller.get_parameter("standoff").value == pytest.approx(1.0)
        assert controller.jobs.target_standoff_word == 900
        assert server.registers[110] == 900  # ALIGN 후 마지막 거리 목표를 유지한다.
        error_x = 0.003
        base_y = 0.003
        until(lambda: controller.fresh_marker() and controller.fresh_marker().pose[1] == base_y)
        assert statuses[-1].lap_origin_ok and statuses[-1].lap_path_m > 0
        assert (server.registers[103], server.registers[106]) == (0, 0)
        until(lambda: tf_buffer.can_transform("marker_ground", "base_footprint", Time()))
        tf = tf_buffer.lookup_transform("marker_ground", "base_footprint", Time()).transform
        assert (tf.translation.x, tf.translation.y, tf.rotation.z) == pytest.approx((1.35, -0.45, .6))
        assert [v for a, v in server.writes if a == 130] == [1]
        assert start_align("plate-2").success
        until(lambda: server.writes.count((130, 1)) == 2)
        camera.cancel()
        until(lambda: statuses[-1].lap_state == "FAILED")
        assert not statuses[-1].lap_origin_ok and "stale" in statuses[-1].lap_error
        assert statuses[-1].error_code == 402 and controller.previous.fast.error_code == 0
        # DM104는 PLC로 전달하되 마커 미복구 또는 비상정지 중에는 402를 유지한다.
        result = call(RobotControl, "robot_control", reset=1)
        assert not result.success and "402" in result.message
        server.estop = True
        camera.reset()
        until(lambda: statuses[-1].estop and controller.fresh_marker())
        assert not call(RobotControl, "robot_control", reset=1).success
        assert statuses[-1].error_code == 402
        server.estop = False
        until(lambda: not statuses[-1].estop)
        assert call(RobotControl, "robot_control", reset=1).success
        until(lambda: statuses[-1].lap_state == "IDLE" and statuses[-1].error_code == 0)
        assert not statuses[-1].lap_error and not statuses[-1].job_id
        assert server.writes.count((104, 1)) == 3
        assert (server.registers[103], server.registers[106]) == (0, 0)
        assert [v for a, v in server.writes if a == 130] == [1, 1]
        # 초기 오차와 조향각에 관계없이 현재 차체 Y에 따라 정렬한다.
        base_y = 0.38
        server.fl_steer_centideg = 1100
        until(lambda: controller.fresh_marker().pose[1] == base_y
              and controller.sample().fast.wheels[0].angle_rad > 0.18)
        assert start_align("plate-steer").success
        until(lambda: server.registers[106] == 65536-30)
        server.fl_steer_centideg = 2900
        base_y = 0.02
        until(lambda: controller.sample().fast.wheels[0].angle_rad > 0.5 and server.registers[106] == 65536-20)
        assert controller.jobs.align.state == "RUNNING"
        base_y = 0.003
        until(lambda: server.registers[103] == server.registers[106] == 0)
        base_y = -0.01
        until(lambda: server.registers[106] == 10)
        assert controller.jobs.align.state == "RUNNING" and controller.safety.latched == 0
        assert server.writes.count((130, 1)) == 2
        assert call(RobotControl, "robot_control", state="STOP", job_cancel=1).success
        server.fl_steer_centideg = 0
        until(lambda: controller.sample().fast.wheels[0].angle_rad == 0 and controller.sample().fast.state == 0)
        base_y = 0.003
        until(lambda: controller.fresh_marker().pose[1] == base_y)
        # 실패한 작업은 마커가 보이지 않는 상태에서도 명시적으로 폐기할 수 있다.
        assert start_align("plate-cancel").success
        camera.cancel()
        until(lambda: statuses[-1].error_code == 402)
        assert call(RobotControl, "robot_control", job_cancel=1).success
        until(lambda: statuses[-1].lap_state == "IDLE" and statuses[-1].error_code == 0)
        assert not statuses[-1].lap_error and not statuses[-1].job_id
        assert not start_align("no-marker").success
        assert call(ResetOdometry, "reset_odometry", x=1.0).success
        assert not call(MeasureLap, "measure_lap", mode="LAP").success
        assert call(SetJob, "set_job", job_id="reverse", set_dist=-0.04,
                    set_speed=0.1, standoff=1.0, radius=1.25).success
        rejected = call(SetParms, "parameters", body_offset=0.7, standoff=0.8, radius=1.3)
        assert not rejected.success and "active job" in rejected.message
        assert controller.get_parameter("body_offset").value == pytest.approx(0.6)
        # RUN 요청 전에도 새 작업의 DM110·DM111을 쓰고, 이동 출력은 0을 유지한다.
        until(lambda: server.registers.get(110) == 1000 and server.registers.get(111) == 1250)
        assert server.registers[106] == 0
        until(lambda: statuses[-1].job_id == "reverse")
        assert controller.jobs.circle_center is None
        assert not tf_buffer.can_transform("odom", "path_circle_center", Time())
        assert server.registers[103] == 0
        assert call(RobotControl, "robot_control", state="RUNNING").success
        until(lambda: tf_buffer.can_transform("odom", "path_circle_center", Time()))
        center = tf_buffer.lookup_transform("odom", "path_circle_center", Time()).transform
        assert (center.translation.x, center.translation.y, center.translation.z) == pytest.approx((1., 2.85, 0.))
        assert center.rotation.w == 1.
        # 도착하면 HOLD(아웃트리거)보다 가이드 정렬(DM130 → DM035)을 먼저 한다.
        until(lambda: server.writes.count((130, 1)) == 3)
        until(lambda: statuses[-1].state == "STOP")
        assert statuses[-1].hold == "RELEASE" and (103, 2) not in server.writes
        arrived = statuses[-1].mv_dist
        assert abs(arrived + 0.04) < 0.006
        server.guide_done = 0
        server.coast_mm = 20  # 정렬하며 바퀴가 움직인다 — 주행 거리에는 넣지 않고 odom에만 넣는다.
        until(lambda: abs(odom[-1].pose.pose.position.x - 0.98) < 0.006 and not controller.previous.fast.guide_done)
        for state in ("RUNNING", "FINISH"):
            assert not call(RobotControl, "robot_control", state=state).success
        assert not call(ManualCommand, "manual_command", cmd_init=1).success
        assert not call(RobotControl, "robot_control", reset=1).success
        assert (103, 2) not in server.writes and server.registers[103] == 0
        server.guide_done = 1
        until(lambda: statuses[-1].state == "HOLD")
        assert server.writes.index((103, 2)) > max(i for i, w in enumerate(server.writes) if w == (130, 1))
        assert server.writes.count((130, 1)) == 3
        assert statuses[-1].mv_dist == arrived
        assert tf_buffer.lookup_transform("odom", "path_circle_center", Time()).transform == center
        assert server.registers[107] == 65536-40
        assert call(SetMvLift, "lift_control", job_id="lift", set_height=0.15, set_speed=0.05).success
        until(lambda: server.registers.get(108) == 150)
        assert server.registers[112] == 50
        until(lambda: statuses[-1].lift_h == 0.15 and statuses[-1].lift_state == "RUNNING")
        assert not call(ManualCommand, "manual_command", cmd_init=1).success
        server.lift_busy = False
        until(lambda: statuses[-1].lift_state == "FINISH")
        assert (124, 1) not in server.writes
        reset_start = len(server.writes)
        for _ in range(2):
            assert call(RobotControl, "robot_control", reset=1).success
        assert [v for a,v in server.writes[reset_start:] if a == 104] == [1, 1]
        assert not any(a == 102 for a, v in server.writes)
        assert server.writes.count((105, 1)) == 1
        initialize()
        assert server.registers[103] == 2
        assert server.registers[101] == 527
        for invalid in ("8", "ERROR"):
            assert not call(RobotControl, "robot_control", state=invalid).success
        assert (103, 8) not in server.writes
        assert call(RobotControl, "robot_control", state="FINISH").success
        until(lambda: statuses[-1].state == "FINISH" and statuses[-1].hold == "RELEASE")
        assert call(SetJob, "set_job", job_id="after_finish", set_dist=0.1,
                    set_speed=0.1, standoff=1., radius=1.).success
        until(lambda: statuses[-1].state == "STOP" and statuses[-1].job_id == "after_finish")
        assert call(RobotControl, "robot_control", state="FINISH").success
        until(lambda: statuses[-1].state == "FINISH")
        assert server.registers[111] == 1000  # SetJob 반경도 완료 뒤 시작 기본값 1250으로 돌아가지 않는다.
        assert call(RobotControl, "robot_control", state="STOP", job_cancel=1).success
        until(lambda: statuses[-1].state == "STOP")
        assert call(SetJob, "set_job", job_id="obstacle", set_dist=0.3,
                    set_speed=0.15, standoff=1.0, radius=1.25).success
        assert controller.jobs.circle_center is None
        start_x = controller.odom.pose[0]
        assert call(RobotControl, "robot_control", state="RUNNING").success
        until(lambda: statuses[-1].mv_dist > 0.01)
        assert not call(ManualCommand, "manual_command", cmd_init=1).success
        def published_center():
            return tf_buffer.lookup_transform("odom", "path_circle_center", Time()).transform

        until(lambda: abs(published_center().translation.x - start_x) < 1e-6)
        second_center = published_center()
        assert second_center != center
        assert call(RobotControl, "robot_control", state="PAUSE").success
        until(lambda: statuses[-1].state == "PAUSE")
        assert controller.odom.pose[0] > start_x + 0.01
        assert call(RobotControl, "robot_control", state="RUNNING").success
        until(lambda: statuses[-1].state == "RUNNING" and 0 < server.registers[106] < 32768)
        assert controller.jobs.circle_center == (second_center.translation.x, second_center.translation.y)
        assert published_center() == second_center
        # DM031=0이면 PLC가 자체 감속하고 PC는 정지 출력을 보내되 JOB과 이동량을 보존한다.
        server.hold_finish_feedback = False
        progress_before_stop = controller.jobs.progress
        server.coast_mm = 6
        server.auto_ready = False
        until(lambda: controller.sample().fast.auto_ready is False and server.registers[103] == 0
              and server.registers[106] == 0 and controller.jobs.progress >= progress_before_stop + 0.004)
        until(lambda: start_requests and start_requests[-1].data is False)
        stopped_progress = controller.jobs.progress
        assert controller.jobs.job.job_id == "obstacle" and controller.jobs.started
        assert not call(RobotControl, "robot_control", state="RUNNING").success
        rejected_job = call(SetJob, "set_job", job_id="blocked", set_dist=0.1,
                            set_speed=0.1, standoff=1.0, radius=1.25)
        assert not rejected_job.success and "DM031=0" in rejected_job.message
        assert not call(ManualCommand, "manual_command").success
        server.auto_ready = True
        until(lambda: controller.sample().fast.auto_ready and controller.sample().fast.state == 0
              and start_requests[-1].data is True)
        assert server.registers[103] == 0 and server.registers[106] == 0
        # true 발행은 RCS에 준비 상태를 알리며, PLC RUN 지령은 별도 요청 전까지 없다.
        assert call(RobotControl, "robot_control", state="RUNNING").success
        until(lambda: server.registers[103] == 1)
        assert controller.jobs.progress >= stopped_progress
        server.obstacle = 3
        until(lambda: server.registers[103] == 0 and server.registers[106] == 0 and statuses[-1].obstacle_stop)
        assert not call(RobotControl, "robot_control", state="RUNNING").success
        server.obstacle = 0
        until(lambda: not statuses[-1].obstacle_stop)
        assert server.registers[103] == 0
        server.mode = 0
        until(lambda: controller.sample().fast.mode == 0)
        server.manual_outrig = True
        until(lambda: controller.sample().fast.outrig and controller.sample().fast.state == 0)
        assert call(SetMvLift, "lift_control", job_id="manual_lift", set_height=0.2).success
        until(lambda: server.registers.get(108) == 200 and statuses[-1].lift_state == "RUNNING")
        server.lift_busy = False
        until(lambda: controller.jobs.lift is None)
        assert server.registers[124] == 0
        server.auto_ready = False
        until(lambda: not controller.sample().fast.auto_ready)
        assert not call(SetMvLift, "lift_control", job_id="blocked", set_height=0.2).success
        assert not call(ManualCommand, "manual_command", cmd_trn_left=True).success
        initialize()
        # 실기 로그처럼 피드백을 -1 mm로 유지해 같은 높이의 두 요청을 구분한다.
        server.lift_feedback_mm = -1
        until(lambda: controller.sample().fast.lift_height_m == -0.001)
        for count in (1, 2):
            assert call(ManualCommand, "manual_command", cmd_mv_lift=1, lift_height=0.1).success
            until(lambda: server.writes.count((108, 100)) == count)
            until(lambda: server.writes.count((124, 1)) == count + 1)
            assert server.registers[124] == 1
        until(lambda: statuses[-1].lift_state == "RUNNING")
        assert server.registers[103] == 0
        assert call(ManualCommand, "manual_command", cmd_outrg_set=2).success
        assert call(ManualCommand, "manual_command", cmd_outrg_set=2).success
        assert call(ManualCommand, "manual_command", cmd_outrg_set=0).success
        until(lambda: server.writes.count((126, 1)) == 2)
        assert not call(ManualCommand, "manual_command", cmd_outrg_set=1).success
        until(lambda: not controller.jobs.manual)
        assert server.registers[126] == 0
        server.lift_busy = False
        server.lift_feedback_mm = 97  # 100 mm 목표의 도달 허용 오차 경계
        server.registers[124] = 0  # 이 이동도 PLC에서 완료 처리
        until(lambda: statuses[-1].lift_h == 0.097 and statuses[-1].lift_state == "FINISH")
        assert call(ManualCommand, "manual_command", cmd_mv_lift=1, lift_height=0.1).success
        assert controller.jobs.lift is None
        for height_mm in (97, 1):
            server.lift_feedback_mm = height_mm
            until(lambda: controller.sample().fast.lift_height_m == height_mm / 1000)
            result = call(ManualCommand, "manual_command", cmd_outrg_set=1)
            assert not result.success and "DM026~027" in result.message
        server.lift_feedback_mm = -1
        server.lift_busy = True
        until(lambda: controller.sample().fast.lift_height_m == -0.001 and controller.sample().fast.lift_busy)
        assert not call(ManualCommand, "manual_command", cmd_outrg_set=1).success
        assert (127, 1) not in server.writes
        server.lift_busy = False
        for count, height_mm in enumerate((-1, 0), start=1):
            server.lift_feedback_mm = height_mm
            until(lambda: controller.sample().fast.lift_height_m == height_mm / 1000
                  and not controller.sample().fast.lift_busy)
            assert call(ManualCommand, "manual_command", cmd_outrg_set=1).success
            until(lambda: server.writes.count((127, 1)) == count)
        assert server.registers[127] == 0
        server.manual_outrig = False
        until(lambda: not controller.sample().fast.outrig)
        server.mode = 1
        until(lambda: controller.previous.fast.mode == 1)
        assert not call(ManualCommand, "manual_command", cmd_outrg_set=2).success
        assert not call(ManualCommand, "manual_command", cmd_mv_lift=1, lift_height=0.1).success
        initialize()
        initialize()
        assert server.writes.count((105, 1)) == 5
        assert call(ManualCommand, "manual_command", cmd_trn_left=True).success
        until(lambda: server.registers[122] == 1)
        assert call(ManualCommand, "manual_command", cmd_trn_left=False).success
        until(lambda: server.registers[122] == 0)
        assert call(ManualCommand, "manual_command", cmd_mv_fwd=True).success
        until(lambda: server.registers[120] == 1)
        until(lambda: server.registers[120] == 0)
        assert not call(SetMvLift, "lift_control", job_id="unsecured", set_height=0.2).success
        assert (105, 0) not in server.writes
        server.auto_ready = True
        until(lambda: controller.sample().fast.auto_ready)
        server.reject_reset = True
        assert not call(RobotControl, "robot_control", reset=1).success
        until(lambda: controller.sample().connected and controller.sample().generation > 1)
        assert server.reset_failures == 1
        assert [(a, v) for a, v in server.writes if a in (126, 127)] == [
            (126, 1), (126, 1), (127, 1), (127, 1)]
        assert server.writes.count((108, 100)) == 2
        assert [item for item in server.writes if item[0] in (108, 124)] == [
            (108, 150), (108, 200), (124, 1), (108, 100), (124, 1), (108, 100), (124, 1)]
        server.reject_reset = False
        assert call(RobotControl, "robot_control", reset=1).success
        server.obstacle = 1
        until(lambda: controller.sample().slow.obstacle_stop)
        resets_before = server.writes.count((104, 1))
        result = call(RobotControl, "robot_control", reset=1)
        assert not result.success and "fault is still active" in result.message
        assert server.writes.count((104, 1)) == resets_before + 1
        server.obstacle = 0
        until(lambda: not controller.sample().slow.obstacle_stop)
        assert call(RobotControl, "robot_control", reset=1).success
        server.manual_outrig = True
        until(lambda: controller.sample().fast.outrig)
        assert call(SetMvLift, "lift_control", job_id="disconnect", set_height=0.3).success
        until(lambda: statuses[-1].lift_state == "RUNNING")
        server.drop_reads = True
        until(lambda: statuses[-1].lift_state == "STOP" and statuses[-1].error_code == 701)
    finally:
        controller.close()
        listener.unregister()
        executor.shutdown()
        peer.destroy_node()
        controller.destroy_node()
        rclpy.shutdown()
        server.shutdown()
        server.server_close()
        thread.join()

    rcs = "".join(p.read_text() for p in sorted(tmp_path.glob("rcs_*.txt")))
    plc = "".join(p.read_text() for p in sorted(tmp_path.glob("plc_*.txt")))
    assert "SERVICE RX /vehicle/set_job" in rcs and "SERVICE TX /vehicle/set_job" in rcs
    assert "CONNECTED " in plc and "TX b'RDS " in plc and "RX b'OK" in plc
    assert "TX b'WRS DM100.U 2 1 527" in plc
    alignment = "".join(p.read_text() for p in tmp_path.glob("align_*.txt"))
    assert "qr_x_mm=-3.40" in alignment and "base_y_mm=-80.00" in alignment
    assert "steer_deg=29.00" in alignment
    assert "job=plate-steer state=RUNNING" in alignment and "code=105" not in alignment

    with (tmp_path / "drive_profile.csv").open(newline="") as stream:
        reverse = [r for r in csv.DictReader(stream) if r["job_id"] == "reverse"]
    assert any(int(r["requested_DM106_mmps"]) < 0 and float(r["FL_speed_mps"]) < 0 for r in reverse)
    assert any(r["encoder_path_mps"] and float(r["encoder_path_mps"]) < 0 for r in reverse)
    assert any(int(r["feedback_DM032_mmps"]) < 0
               and int(r["DM032_raw"]) == 65536 + int(r["feedback_DM032_mmps"])
               and r["feedback_minus_last_tx_mmps"] == "0" for r in reverse)
    assert any(r["last_tx_DM106_ack"] == "OK" and float(r["RR_distance_m"]) < 0 for r in reverse)
    assert any(r["requested_DM103"] == "2" and abs(float(r["remaining_m"])) <= 0.005 for r in reverse)
    assert reverse[-1]["phase"] == "end"


def test_auto_initialization_after_a_hold_job_then_finish(monkeypatch, tmp_path):
    """작업 끝 정리: HOLD → 리프트 0 → 초기화(AGV_BUSY 1→0, 리프트 ±50 mm) → STOP·고정 유지 → FINISH로 해제."""
    monkeypatch.setattr("steer_agv_controller_py.plc_client.read_cpu_temperature_word", lambda: 527)
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", "163")
    server = socketserver.ThreadingTCPServer(("127.0.0.1", 0), MockPlc)
    for name, value in dict(registers={}, writes=[], mode=2, obstacle=0, hold_finish_feedback=False, auto_ready=True,
                            coast_mm=0, wheel_speed_override=None, guide_done=0, manual_outrig=False, drop_reads=False,
                            lift_feedback_mm=-12, lift_busy=False, manual_height_mm=0, reject_reset=False,
                            reset_failures=0, auto_outrig=None, initializing=False, estop=False,
                            fl_steer_centideg=0).items():
        setattr(server, name, value)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    rclpy.init(args=["--ros-args", "-p", "plc_enabled:=true", "-p", "plc_writes_enabled:=true",
                     "-p", "plc_host:=127.0.0.1", "-p", f"plc_port:={server.server_address[1]}",
                     "-p", f"debug_log_dir:={tmp_path}"])
    controller = AgvControllerNode()
    peer = Node("steer_agv_init_peer")
    executor = SingleThreadedExecutor()
    executor.add_node(controller)
    executor.add_node(peer)
    statuses, busy = [], []
    peer.create_subscription(RobotStatus, "/vehicle/robot_status", statuses.append, 10)
    peer.create_subscription(DiagnosticArray, "/diagnostics", lambda m: busy.extend(
        v.value for item in m.status for v in item.values if v.key == "busy"), 10)

    def until(check, timeout=6):
        deadline = monotonic() + timeout
        while not check():
            assert monotonic() < deadline, (statuses[-1:] or server.registers)
            executor.spin_once(timeout_sec=0.02)

    def call(kind, name, **fields):
        client = peer.create_client(kind, "/vehicle/"+name)
        until(client.service_is_ready)
        future = client.call_async(kind.Request(**fields))
        until(future.done)
        return future.result()

    try:
        until(lambda: statuses and statuses[-1].state == "STOP" and busy)
        # 시스템 시계가 뒤로 가도 제어·상태 주기가 멈추지 않아야 한다.
        assert [t.clock.clock_type for t in controller.timers
                if t.timer_period_ns in (10_000_000, 100_000_000)] == [ClockType.STEADY_TIME] * 2
        # 처진 리프트(-12 mm)로도 거리 0 작업으로 고정한다.
        assert call(SetJob, "set_job", job_id="hold", set_dist=0.0, set_speed=0.0, radius=1.0, standoff=1.0).success
        until(lambda: call(RobotControl, "robot_control", state="RUNNING").success)
        until(lambda: statuses[-1].state == "HOLD" and statuses[-1].hold == "SET")
        assert (130, 1) not in server.writes  # 제자리 고정은 차체를 움직이지 않는다.
        assert call(SetMvLift, "lift_control", job_id="zero", set_height=0.0, set_speed=0.1).success
        until(lambda: statuses[-1].lift_state == "RUNNING")
        server.lift_feedback_mm, server.lift_busy = 0, False
        until(lambda: statuses[-1].lift_state == "FINISH")

        assert call(ManualCommand, "manual_command", cmd_init=1).success
        until(lambda: (105, 1) in server.writes)
        server.auto_outrig, server.initializing, server.lift_busy = True, True, True
        until(lambda: statuses[-1].state == "INITIALIZE" and busy[-1] == "True")
        first = len(server.writes)
        for height_mm in (50, -50, 0):
            server.lift_feedback_mm = height_mm
            until(lambda: statuses[-1].lift_h == height_mm / 1000)
            assert statuses[-1].error_code == 0, "초기화 동안의 음수 높이는 오류가 아니다"
        assert not call(SetMvLift, "lift_control", job_id="busy", set_height=0.1, set_speed=0.1).success
        assert not call(SetJob, "set_job", job_id="busy", set_dist=0.1, set_speed=0.1, radius=1.0).success
        assert not call(RobotControl, "robot_control", state="FINISH").success
        server.initializing = server.lift_busy = False
        until(lambda: statuses[-1].state == "STOP" and busy[-1] == "False")
        assert statuses[-1].hold == "SET" and statuses[-1].error_code == 0, "고정은 그대로 — 로봇이 파킹할 수 있다"
        moves = [w for w in server.writes[first:] if w[0] in (105, 108, 124, 126, 127) or w[0] in (103, 106) and w[1]]
        assert moves == [], "초기화 중에는 리프트·주행·아웃트리거를 건드리지 않는다"

        assert call(RobotControl, "robot_control", state="FINISH").success
        until(lambda: server.registers[103] == 32)
        server.auto_outrig = False
        until(lambda: statuses[-1].state == "FINISH" and statuses[-1].hold == "RELEASE")
        assert statuses[-1].error_code == 0
    finally:
        controller.close()
        executor.shutdown()
        peer.destroy_node()
        controller.destroy_node()
        rclpy.shutdown()
        server.shutdown()
        server.server_close()


def test_marker_observations_survive_a_system_clock_step():
    """시스템 시계가 뒤로 가도 새 관측을 받고, 역순·중복·오래된 관측은 그대로 거른다."""
    clock = {"now": 100.0}
    node = SimpleNamespace(
        observation=None, marker_stamp=None,
        config=dict(optical_frame="cam", marker_frame="tag", align_marker_timeout=0.3),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=round(clock["now"] * 1e9))))

    def see(stamp, x):
        point, pose = PointStamped(), PoseStamped()
        point.header.frame_id, pose.header.frame_id = "cam", "tag"
        point.header.stamp = Time(nanoseconds=round(stamp * 1e9)).to_msg()
        point.point.x, point.point.z, pose.pose.orientation.w = x, 0.9, 1.0
        AgvControllerNode.marker_observed(node, point, pose)
        fresh = AgvControllerNode.fresh_marker(node)
        return fresh and fresh.error_x

    assert see(99.95, 0.01) == 0.01
    assert see(99.95, 0.02) == 0.01 and see(99.90, 0.03) == 0.01, "중복·역순은 버린다"
    clock["now"] = 98.3                       # 시계가 1.7초 뒤로 갔다
    assert see(100.01, 0.04) == 0.01, "바뀌기 전에 찍힌 미래 시각은 쓰지 않는다"
    assert see(98.25, 0.05) == 0.05, "바뀐 시계의 새 관측을 바로 받는다"
    clock["now"] = 99.0
    assert see(98.5, 0.06) is None, "찍은 지 0.3초 넘은 관측은 쓰지 않는다"
