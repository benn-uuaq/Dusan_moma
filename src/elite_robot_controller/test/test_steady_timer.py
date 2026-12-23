"""시스템 시각이 뒤로 가도 로봇 폴링(10 Hz)이 멈추지 않게 타이머가 단조 시계를 쓴다(2026-12-23)."""

from elite_robot_controller.robot.robot_control_node import RobotControlNode
import rclpy
from rclpy.clock import ClockType


def test_polling_timer_uses_the_steady_clock(monkeypatch):
    monkeypatch.setattr(RobotControlNode, "connect_all_servers", lambda self, robot_ip=None: False)
    context = rclpy.context.Context()
    rclpy.init(context=context)
    original = rclpy.node.get_default_context
    monkeypatch.setattr(rclpy.node, "get_default_context", lambda: context)
    try:
        node = RobotControlNode()
        assert node.timer.clock.clock_type == ClockType.STEADY_TIME
        assert node.timer.timer_period_ns == 100_000_000
        node.destroy_node()
    finally:
        monkeypatch.setattr(rclpy.node, "get_default_context", original)
        rclpy.shutdown(context=context)
