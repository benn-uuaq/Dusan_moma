"""실제 ROS 서비스 응답과 RCS가 구독하는 완료 상태를 함께 검사한다."""
from time import monotonic

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from vehicle_interfaces.msg import RobotStatus
from vehicle_interfaces.srv import MeasureLap, RobotControl

from steer_agv_controller_py.agv_controller_node import AgvControllerNode


@pytest.mark.parametrize("demo", [False, True])
def test_measure_lap_without_qr(demo, tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    monkeypatch.setenv("ROS_DOMAIN_ID", "167")
    args = ["--ros-args", "-p", f"debug_log_dir:={tmp_path}", "-p", "startup_grace:=0.001"]
    if demo:
        args.extend(["-p", "demo_lap_align:=true"])
    rclpy.init(args=args)
    node = AgvControllerNode()
    peer = Node("lap_demo_test")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(peer)
    statuses = []
    peer.create_subscription(RobotStatus, "/vehicle/robot_status", statuses.append, 10)
    measure = peer.create_client(MeasureLap, "/vehicle/measure_lap")
    control = peer.create_client(RobotControl, "/vehicle/robot_control")

    def until(check):
        deadline = monotonic() + 5
        while not check():
            assert monotonic() < deadline
            executor.spin_once(timeout_sec=0.05)

    try:
        until(lambda: statuses and measure.service_is_ready() and control.service_is_ready())
        assert statuses[-1].lap_state == "IDLE"
        for mode, job_id in [("LAP", "lap-1"), ("ALIGN", "align-2"), ("", "lap-3"), ("OTHER", "bad")]:
            future = measure.call_async(MeasureLap.Request(mode=mode, job_id=job_id, speed=0.01, expected_dist=4.5))
            until(future.done)
            assert future.result().success == (demo and mode != "OTHER")
            if future.result().success:
                assert "DEMO" in future.result().message
                until(lambda: statuses[-1].job_id == job_id)
                report = statuses[-1]
                assert report.lap_state == "DONE" and report.lap_origin_ok and not report.lap_error
                assert report.lap_path_m == (0.0 if mode == "ALIGN" else 4.5)
                assert report.error_code == 701  # PLC 미연결 진단도 그대로 보고한다.
        assert not node.jobs.job and not node.jobs.lift and node.jobs.command is None
        if demo:
            stop = control.call_async(RobotControl.Request(state="STOP"))
            until(stop.done)
            assert stop.result().success
            until(lambda: statuses[-1].lap_state == "IDLE")
        assert not statuses[-1].lap_origin_ok
    finally:
        executor.shutdown()
        node.close()
        peer.destroy_node()
        node.destroy_node()
        rclpy.shutdown()
