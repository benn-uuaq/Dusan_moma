# 마커 기반 AGV 위치 측정

`marker_localizer`는 20 Hz로 새 프레임을 확인하고 지정한 ArUco 4x4_50 ID가 보일 때 AGV의 평면 위치를 `/vehicle/marker_pose`에 발행한다. 메시지는 `geometry_msgs/msg/PoseStamped`이며 x, y는 m, theta는 Z축 회전(rad)을 담은 quaternion이다. 기본 frame_id는 marker_ground로, 원점은 마커 중앙의 바닥 투영점이고 +X는 인쇄면에서 바깥쪽, +Y는 인쇄면의 오른쪽, +Z는 위쪽이다. PDF의 TOP이 위를 향하도록 수직면에 부착한다. 지도 좌표가 필요하면 노드의 frame_id와 marker_x, marker_y, marker_yaw를 마커의 실측 지도 좌표로 지정한다.

## 실행

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src/new_codex_projects/steer_agv/steer_agv_marker --ignore-src -y
colcon build --packages-up-to steer_agv_bringup --symlink-install
source install/setup.bash
ros2 launch steer_agv_bringup controller.launch.py marker_camera:=true calibration_file:=/absolute/path/to/camera.yaml
```

camera.yaml에는 해당 카메라·렌즈·해상도에서 측정한 ROS 보정값(image_width, image_height, camera_matrix, distortion_model, distortion_coefficients)이 필요하다. 입력 영상은 보정 전 원본으로 받는다. V4L2 USB 웹캠이면 launch 인자 `device:=/dev/video0` 또는 `/dev/v4l/by-id/...`를 지정한다. 기본 `/dev/ttyUSB0`는 카메라가 연속 JPEG 바이트를 보내는 시리얼 방식이며 기본 921600 baud, 8N1이다. 실제 전송 속도와 펌웨어 프로토콜을 확인한다. 처리 주기는 20 Hz이고 발행률은 새 영상 수와 검출 상태에 따른다.

카메라 광학 중심은 ROS `base_link` 기준 (0.0, 0.65, 0.25) m로, 차체 왼쪽에 장착된다. `base_link`가 바닥에서 0.125 m 높이에 있으므로 `base_footprint → cam_optical_frame`의 위치는 (0.0, 0.65, 0.375) m이다. 기본 광축은 guide_sensor와 같은 차체 왼쪽이다. 기본 `cam_mount_rpy`는 라디안으로 `0 0 1.5707963267948966`이다. 노드는 URDF에서 발행한 base_link와 cam_optical_frame 사이의 고정 TF를 사용한다.

## 샘플과 발행

`/vehicle/marker_camera/image_raw`는 촬영한 원본 영상(`sensor_msgs/msg/Image`)을 전달한다. 마커가 보이지 않거나 TF를 기다리는 동안에도 영상을 볼 수 있다. `rviz2`에서 **Add → Image**를 추가하고 **Topic**에 이 토픽을 선택한다. 토픽 이름은 노드의 `image_topic` 파라미터로 지정한다.

RViz의 **Image → Topic**을 `/vehicle/marker_camera/image_axes`로 선택하면 140 mm ArUco 마커 중심에서 시작하는 70 mm 좌표축이 보인다. 인쇄면 기준 오른쪽이 +X(빨강), 위쪽이 +Y(초록), 인쇄면 바깥쪽이 +Z(파랑)다. 화면 왼쪽 위 X·Y·Z는 카메라 광학 좌표계(오른쪽·아래·전방)에서 본 마커 중심 위치(m)다. THETA는 마커 +X축이 영상 평면에서 카메라 쪽으로 기운 각도(°)다. AGV의 지도상 방향은 `/vehicle/marker_pose`의 yaw로 확인한다.

좌표축 영상은 TF나 필터 샘플 10개를 기다리지 않고 현재 프레임의 검출 결과를 표시한다. 유효한 마커가 없으면 축이 사라지고 수치는 N/A로 표시된다. 영상 토픽 이름은 `axes_image_topic`으로 지정한다. ChArUco 보정에는 `image_raw`를 사용한다.

ALIGN용 `/sensor/qr`는 `geometry_msgs/msg/PointStamped`이며 광학 좌표의 마커 중심(m)을 보낸다. 위치 필터를 통과하고 광학 X축이 차체 전진 방향과 45° 이내일 때만 발행하며 `/vehicle/marker_pose`와 촬영 시각이 같다.

검출된 네 모서리로 optical_from_tag를 구하고, world_from_tag × inverse(optical_from_tag) × optical_from_base로 AGV 위치를 계산한다. 동일 ID가 중복되거나 재투영 오차가 큰 해는 제외한다. 일정 속도 Kalman 모델로 x, y, yaw를 추정하며 각도차는 ±π 경계에서 감싼다. 예측과의 마할라노비스 거리가 임계치를 넘으면 해당 프레임을 버린다. 최근 유효 샘플 10개가 모이면 현재 프레임부터 움직이는 창으로 발행한다. 마커를 잃으면 즉시 창을 비우고, 유효 샘플 간격이 0.5초를 넘으면 다시 수집한다. 카메라 입력이 없거나 현재 관측이 거부된 주기에는 발행하지 않는다.

## 마커 인쇄

```bash
ros2 run steer_agv_marker generate_marker --id 0 --output marker_0_140mm.pdf
```

동봉한 marker_0_140mm.pdf도 같은 생성기가 만든 A4 파일이다. 인쇄 배율을 100%(실제 크기)로 두고 검은 테두리 바깥 한 변이 140 mm인지 확인한다. ID를 바꾸면 launch의 marker_id도 맞춘다.

## ChArUco 외장 웹캠 보정 (1152×864)

카메라의 초점거리, 주점, 렌즈 왜곡은 [ChArUco 보정판 PDF](charuco_10x7_25mm_A4.pdf)로 측정한다. 보정 후에는 기존 140 mm ArUco 마커로 AGV 위치를 측정한다.

1. **인쇄** — PDF를 A4 가로, 실제 크기(100%)로 인쇄해 평평한 판에 붙인다. 하단 눈금 양 끝이 100 mm이고 한 칸의 가로·세로가 각각 25 mm인지 자로 확인한다. 보정기에는 실제 칸 수 **10×7**을 입력한다. 내부 교차점은 54개이며, 흰 칸 안의 ArUco 마커는 한 변 17.5 mm, 사전은 `5x5_250`이다.

2. **영상 준비** — 실사용할 초점과 줌을 유지한다. 이미 `/vehicle/marker_camera/image_raw`가 발행 중이면 그대로 사용한다. 처음 시작할 때는 다음과 같이 실행한다. 보정기는 웹캠 노드가 발행하는 원본 영상을 구독한다.

   ```bash
   source ~/ros2_ws/install/setup.bash
   cd ~/ros2_ws/src/new_codex_projects/steer_agv/steer_agv_marker/steer_agv_marker
   python3 node.py --ros-args -p calibration_file:=../config/camera_preview.yaml
   ```

3. **보정기 실행** — 같은 ROS 도메인의 새 터미널에서 아래 명령을 실행한다. `camera_calibration`이 설치되어 있지 않으면 먼저 `sudo apt install ros-humble-camera-calibration`을 실행한다. 프로젝트 실행기는 ROS 보정 GUI를 열고 보드 교차점이 한 줄에 몰려 자세를 계산할 수 없는 관측을 수집 전에 제외한다. Camera type은 `0: pinhole`로 둔다.

   ```bash
   source ~/ros2_ws/install/setup.bash
   bash ~/ros2_ws/src/new_codex_projects/steer_agv/steer_agv_marker/camera_command.txt
   ```

4. **촬영** — 먼저 ChArUco 보드 전체와 흰 여백이 보이게 한다. 중앙에서 교차점에 색 점이 표시되는지 확인한 뒤 좌우·상하 가장자리로 옮긴다. 가까이·멀리 놓고, 좌우·상하로 기울여 각 자세에서 잠시 멈춘다. 화면의 **X, Y, Size, Skew**가 골고루 채워지고 **CALIBRATE**가 활성화되면 누른다. 계산이 끝나면 **SAVE**를 눌러 이번 촬영 영상과 보정 결과를 `/tmp/calibrationdata.tar.gz`에 저장한다. [ROS 보정 도구 설명](https://github.com/ros-perception/image_pipeline/blob/rolling/camera_calibration/doc/tutorial_mono.rst)

5. **결과 적용** — 보정 창을 닫고 기존 마커 노드를 `Ctrl+C`로 종료한다. 아래 명령은 저장한 `ost.yaml`을 프로젝트의 실측 설정 파일로 복사한다. 출력된 해상도가 `1152`, `864`인지 확인한 뒤 마지막 줄로 노드를 실행한다.

   ```bash
   cd ~/ros2_ws/src/new_codex_projects/steer_agv/steer_agv_marker/steer_agv_marker
   tar -tzf /tmp/calibrationdata.tar.gz ost.yaml && \
     tar -xOzf /tmp/calibrationdata.tar.gz ost.yaml > ../config/camera_1152x864.yaml
   grep -E '^image_(width|height):' ../config/camera_1152x864.yaml
   python3 node.py --ros-args -p calibration_file:=../config/camera_1152x864.yaml
   ```

6. **확인** — AGV와 140 mm 마커를 실측한 위치에 놓고, 카메라 TF가 제공되는 상태에서 `/vehicle/marker_pose`를 확인한다. 마커가 화면 중앙에 있을 때와 가장자리에 있을 때 모두 실측한 위치와 비교한다.
