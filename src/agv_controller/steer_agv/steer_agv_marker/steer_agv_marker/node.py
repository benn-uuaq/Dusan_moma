"""20 Hz로 카메라 마커를 처리하고 필터링된 AGV 자세를 발행한다."""

from math import cos, isfinite, sin
from time import monotonic

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

if __package__:
    from .capture import Camera
    from .filtering import SampleFilter
    from .geometry import Detector, read_calibration, transform, world_from_tag
else:
    # python3 node.py로 실행하면 같은 폴더의 모듈을 직접 불러온다.
    from capture import Camera
    from filtering import SampleFilter
    from geometry import Detector, read_calibration, transform, world_from_tag


def tf_matrix(tf):
    """ROS Transform 메시지를 목적지_from_원본 4x4 행렬로 변환한다."""
    q = tf.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    rotation = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
    p = tf.translation
    return transform(rotation, [p.x, p.y, p.z])


class MarkerLocalizer(Node):
    """카메라·TF·마커 검출·Kalman 필터를 연결하는 ROS 2 노드."""
    def __init__(self):
        super().__init__("steer_agv_marker_localizer")
        defaults = dict(device="/dev/video2", baudrate=921600, calibration_file="",
                        image_topic="/vehicle/marker_camera/image_raw",
                        axes_image_topic="/vehicle/marker_camera/image_axes",
                        qr_topic="/sensor/qr", pose_topic="/vehicle/marker_pose",
                        marker_id=0, frame_id="marker_ground", marker_x=0., marker_y=0., marker_yaw=0.,
                        base_frame="base_link", optical_frame="cam_optical_frame",
                        position_sigma=0.025, angle_sigma=0.035, innovation_gate=16.27,
                        max_reprojection_px=2.0)
        cfg = {k: self.declare_parameter(k, v).value for k, v in defaults.items()}
        if not cfg["calibration_file"]:
            raise ValueError("카메라 보정 YAML 경로를 지정하세요. "
                             "실행 인자: --ros-args -p calibration_file:=/path/to/camera.yaml")
        if any(not isfinite(cfg[k]) or cfg[k] <= 0 for k in
               ("position_sigma", "angle_sigma", "innovation_gate", "max_reprojection_px", "baudrate")):
            raise ValueError("noise, gate, pixel error and baudrate must be positive")
        if not all(isfinite(cfg[k]) for k in ("marker_x", "marker_y", "marker_yaw")):
            raise ValueError("invalid marker world pose")
        k, dist, self.size = read_calibration(cfg["calibration_file"])
        self.detector = Detector(cfg["marker_id"], k, dist, world_from_tag(
            cfg["marker_x"], cfg["marker_y"], cfg["marker_yaw"]), cfg["max_reprojection_px"])
        self.filter = SampleFilter(cfg["position_sigma"], cfg["angle_sigma"], cfg["innovation_gate"])
        self.frame, self.base, self.optical = cfg["frame_id"], cfg["base_frame"], cfg["optical_frame"]
        self.tf = Buffer()
        # URDF의 cam joint를 포함한 optical_frame <- base_frame 변환을 TF에서 얻는다.
        self.listener = TransformListener(self.tf, self)
        self.image_pub = self.create_publisher(Image, cfg["image_topic"], 1)
        self.axes_pub = self.create_publisher(Image, cfg["axes_image_topic"], 1)
        self.pose_pub = self.create_publisher(PoseStamped, cfg["pose_topic"], 1)
        self.qr_pub = self.create_publisher(PointStamped, cfg["qr_topic"], 1)
        self.camera_status_pub = self.create_publisher(Bool, "/vehicle/marker_camera/available", 1)
        self.camera = Camera(cfg["device"], cfg["baudrate"], self.size, self.get_clock(), self.get_logger())
        # 시스템 시계가 뒤로 가도 카메라 신호가 끊기지 않게 단조 시계로 돌린다.
        self.create_timer(1/20, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.camera.thread.start()

    def publish_image(self, publisher, image, stamp):
        """촬영 시각과 광학 프레임을 보존해 웹캠 컬러 영상 또는 직렬 흑백 영상을 보낸다."""
        pixels = np.ascontiguousarray(image)
        msg = Image()
        msg.header.frame_id, msg.header.stamp = self.optical, stamp
        msg.height, msg.width = pixels.shape[:2]
        msg.encoding = "mono8" if pixels.ndim == 2 else "bgr8"
        msg.step = pixels.strides[0]
        msg.data.frombytes(memoryview(pixels).cast("B"))
        publisher.publish(msg)

    def tick(self):
        """새 영상을 전달하고 유효한 마커 샘플 10개가 모이면 위치를 발행한다."""
        self.camera_status_pub.publish(Bool(data=self.camera.available()))
        latest = self.camera.take()
        if latest is None:
            return
        acquired, stamp, image = latest
        # 마커나 TF가 없어도 구독자는 촬영된 영상을 볼 수 있다.
        if self.image_pub.get_subscription_count() > 0:
            self.publish_image(self.image_pub, image, stamp)
        show_axes = self.axes_pub.get_subscription_count() > 0
        camera_pose = measurement = None
        if monotonic()-acquired > 0.2 or image.shape[:2][::-1] != self.size:
            self.get_logger().warning("stale frame or image size differs from calibration", throttle_duration_sec=5)
        else:
            optical_from_base = None
            try:
                extrinsic = self.tf.lookup_transform(self.optical, self.base, Time())
                optical_from_base = tf_matrix(extrinsic.transform)
            except TransformException as exc:
                # TF를 기다리는 중에도 카메라 기준 마커 자세는 구할 수 있다.
                self.get_logger().warning(str(exc), throttle_duration_sec=5)
            if show_axes or optical_from_base is not None:
                try:
                    camera_pose, measurement = self.detector.estimate(image, optical_from_base)
                except (cv2.error, np.linalg.LinAlgError) as exc:
                    self.get_logger().warning(str(exc), throttle_duration_sec=5)
        if show_axes:
            self.publish_image(self.axes_pub, self.detector.draw_axes(image, camera_pose), stamp)
        result = self.filter.observe(acquired, measurement)
        if result is None:
            # 미검출, 이상치, 또는 아직 10개가 모이지 않은 경우 topic을 발행하지 않는다.
            return
        x, y, yaw = result
        msg = PoseStamped()
        msg.header.frame_id, msg.header.stamp = self.frame, stamp
        msg.pose.position.x, msg.pose.position.y = float(x), float(y)
        msg.pose.orientation.z, msg.pose.orientation.w = sin(yaw/2), cos(yaw/2)
        self.pose_pub.publish(msg)
        # 같은 촬영 시각의 관측만 ALIGN에 사용하도록 광학 좌표와 필터 자세를 짝지어 보낸다.
        # 카메라 장착 TF가 달라서 광학 X가 전진 방향과 맞지 않으면 자동 전후진을 막는다.
        if optical_from_base[0, 0] < 0.70710678:
            self.get_logger().warning("ALIGN requires a left-facing camera TF", throttle_duration_sec=5)
            return
        point = PointStamped()
        point.header.frame_id, point.header.stamp = self.optical, stamp
        point.point.x, point.point.y, point.point.z = map(float, camera_pose[1].ravel())
        self.qr_pub.publish(point)


def main(args=None):
    """마커 위치추정 노드를 실행하고 카메라 스레드를 안전하게 종료한다."""
    rclpy.init(args=args)
    node = None
    try:
        node = MarkerLocalizer()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node:
            node.camera.close()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
