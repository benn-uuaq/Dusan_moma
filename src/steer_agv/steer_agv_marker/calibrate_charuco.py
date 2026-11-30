"""ROS Humble 보정 GUI에 2차원 ChArUco 관측만 전달한다."""
import cv2
import numpy as np
import rclpy
from camera_calibration.calibrator import ChessboardInfo, MonoCalibrator, Patterns
from camera_calibration.camera_calibrator import OpenCVCalibrationNode


class CharucoCalibrator(MonoCalibrator):
    def get_corners(self, image, refine=True):
        ok, corners, ids, board = super().get_corners(image, refine)
        if ok:
            # 일부만 보이면 검출점이 한 줄에 몰릴 수 있다. 보드 평면에서
            # 영상으로의 사영 변환을 구할 수 있는 샘플만 GUI 수집에 사용한다.
            grid = np.column_stack(np.divmod(ids.ravel(), board.n_cols - 1)).astype(np.float32)
            pixels = corners.reshape(-1, 2)
            if cv2.contourArea(cv2.convexHull(grid)) > 0 and np.isfinite(pixels).all():
                homography, _ = cv2.findHomography(grid, pixels, method=0)
                if homography is not None and np.isfinite(homography).all() and np.linalg.matrix_rank(homography) == 3:
                    return ok, corners, ids, board
        return False, None, None, None


def main():
    rclpy.init()
    boards = [ChessboardInfo("charuco", 10, 7, 0.025, 0.0175, "5x5_250")]
    node = OpenCVCalibrationNode("steer_charuco_calibrator", boards, service_check=False,
                                 pattern=Patterns.ChArUco, camera_name="alcorlink_usb")
    node.c = CharucoCalibrator(boards, pattern=Patterns.ChArUco, name="alcorlink_usb")
    cv2.setWindowTitle("display", "Steer AGV - ChArUco calibration")
    try:
        node.spin()
    finally:
        rclpy.try_shutdown()
        node.destroy_node()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
