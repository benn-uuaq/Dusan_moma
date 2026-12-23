# steer_agv_controller_py

ROS 2 Humble의 QUAD_STEER_AGV_CONTROLLER가 10 ms 주기로 제어한다. PLC 접속을 켜면 TCP 워커 한 개가 읽기와 쓰기를 직렬 처리한다. ROS 좌표는 X 전방, Y 좌측이고 거리·속도·각도는 m, m/s, rad 단위다.

## 빌드와 실행

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-up-to steer_agv_bringup --symlink-install
source install/setup.bash
ros2 launch steer_agv_bringup controller.launch.py
```

기본 실행은 PLC 접속을 끈 상태로 제어기와 robot_state_publisher를 시작한다. 피드백만 읽을 때는 launch 인자 `plc_enabled:=true`를 사용한다. PLC 명령과 PC LIFE까지 쓸 때는 `plc_enabled:=true plc_writes_enabled:=true`를 함께 지정한다. 기본 대상은 192.168.11.10:8501이고 공통 설정은 steer_agv_bringup/config/controller.yaml에 있다.

RViz2에서 Fixed Frame을 odom으로 설정하고 RobotModel, TF, Path(/vehicle/path)를 추가한다. 휠·리프트 조인트, odom과 경로는 실제 PLC 피드백이 들어올 때 갱신된다.

## RCS 동작

- `/vehicle/set_job`은 Auto에서 작업을 등록한다. `/vehicle/robot_control`의 RUNNING이 출발 또는 재개를 요청한다. 주행 중 PAUSE는 감속 후 정지 피드백을 확인하고 DM103=4를 보낸다. STOP·PAUSE는 작업을 보존하며 job_cancel=1은 폐기한다. 도달은 차량 중심의 odom 이동 거리와 정지 유지시간으로 판정한다. HOLD 상태는 PLC 피드백으로 보고한다.
- `/vehicle/manual_command`의 명령은 DM031과 독립적이다. COBOT Manual은 아웃트리거·목표 높이 리프트를, DRIVE Manual은 주행·회전을 허용한다. AUTO에서는 STOP 또는 HOLD에서 휠과 리프트가 정지했을 때 `cmd_init=1` 단독 요청만 허용한다. 세 모드 모두 승인된 초기화 요청마다 DM105=1을 한 번 쓰고 PLC가 클리어한다. 주행 출력은 기본 0.4초 동안 갱신이 없으면 해제한다. 감속 비트가 켜지면 수동 조그 출력을 해제한다. Auto 주행의 감속 목표는 obstacle_slow_speed로 설정한다.
- `cmd_outrg_set`은 고정(2) 요청마다 DM126=1, 해제(1) 요청마다 DM127=1을 한 번 쓰고 PLC가 직접 클리어한다. 0은 쓰기 요청이 없다. 실제 상태는 DM025로 확인한다.
- `/vehicle/lift_control`은 아웃트리거 고정(DM025)을 확인하고 목표 높이를 보낸다. Auto에서는 HOLD(DM002=2)도 확인하고 속도를 먼저 쓴다. 수동 높이 요청은 PLC 속도를 사용한다. 협동로봇 safety reset 확인은 호출 측 RCS가 담당한다.
- `/vehicle/reset_odometry`는 정지 상태에서 x, y, yaw를 받아 pose와 엔코더 기준을 재설정한다. `/vehicle/robot_status`, `/vehicle/start_request`(`std_msgs/Bool`), `/vehicle/robot_estop`, `/odom`, `/joint_states`, `/vehicle/path`, TF, `/diagnostics`를 발행한다.
- DM031=0은 외부 STOP이며 `/vehicle/start_request=false`, DM031=1은 시작 요청·새 명령 접수 준비이며 `/vehicle/start_request=true`로 발행한다. 유효한 PLC 피드백이 있을 때 상태 주기(10 Hz)로 발행한다. PLC의 자체 감속 중 PC는 정지값을 보내고 기존 주행 JOB과 엔코더 진행 거리를 보존한다. DM031=1로 복귀해도 자동 출발하지 않으며, PLC와 휠 정지 확인 후 RCS의 새 `RUNNING` 요청으로 재개한다.
- RESET은 유효 요청마다 DM104=1을 한 번 보내고 PLC OK를 기다린다. 응답 대기 중에도 제어 타이머가 동작한다. 응답을 잃은 RESET은 자동 재전송하지 않는다. PLC 오류 코드가 남아 있으면 원인 제거 후 요청해야 한다.

## 시운전 기준

차체 왼쪽(+Y)의 레이저 가이드 센서 방향에 원 중심을 두므로 `turn_sign` 기본값은 +1이다. 전진 시 ROS 기준 반시계 방향이고, 후진 시 같은 원을 시계 방향으로 따라간다. 각 휠의 PLC 조향 피드백은 전방 0, 반시계 방향 양수로 가정한다. 정지 허용 오차, 수동 만료시간, 장애물 감속 속도 및 리프트 높이·속도 상한은 시운전 설정값이다. 실제 기계 한계, 조향 부호, 정지·리프트 취소 반응, PLC 측 PC LIFE timeout과 10 ms 주기 달성 여부는 장비에서 확인해야 한다.

실제 원통 LAP은 원점 복귀 제어가 구현되기 전까지 접수를 거절한다. PLC STATE=16 진입은 내부 작업과 휠 기준을 초기화하고 외부에는 INITIALIZE로 보고한다. C++ 실행 파일은 후속 버전이다.

## 곡판 ALIGN

`/vehicle/measure_lap`에 `mode="ALIGN"`, 새 `job_id`, 양의 `speed`(m/s), `standoff`(m)를 보낸다. 기본값인 `demo_lap_align:=false`에서 동작한다. PLC 자동 모드·휠 정지·아웃트리거 해제 및 마커 노드의 최신 관측이 필요하다. FINISH에서 유효한 새 ALIGN을 받으면 컨트롤러가 DM103=0(STOP)을 요청한다. 같은 작업에서 DM002=0과 휠 정지를 확인한 뒤 거리 정렬을 시작하므로 별도 STOP이나 job_cancel 요청은 필요 없다.

1. 요청의 standoff를 DM110(mm)에 반영하고 `/vehicle/marker_pose`의 차체 중심 Y를 0에 맞춘다. 기본 `marker_ground`의 원점은 마커 중앙의 바닥 투영점이며 +Y는 인쇄면 오른쪽이다. Y가 음수이면 전진, 양수이면 후진한다. 광학 X는 차체 회전에도 달라지므로 진단용으로만 기록한다. 동기화된 `/sensor/qr` 관측은 계속 필요하다. 일반 주행과 ALIGN의 이동 지령은 최소 10 mm/s이며 이보다 낮은 RCS 이동 속도 요청은 거절한다. DM106은 RCS의 speed와 `align_max_speed`(기본 0.05 m/s) 중 작은 값으로 제한한다.
   수락한 standoff는 마지막 PLC 거리 목표로 보관한다. ALIGN이 끝나도 프로그램 시작 기본값으로 되돌리지 않는다.
2. `|Y| ≤ align_x_tolerance`(기본 0.005 m)에서 STOP을 요청한다. 기존 파라미터 이름은 유지한다. PLC STOP과 휠 정지 상태에서 차체 중심이 `arrival_hold_time`(기본 0.2초) 동안 허용 범위에 있으면 **DM130=1을 한 번** 보낸다. PLC가 DM130을 클리어하고 가이드 센서로 방향을 맞춘다.
3. 가이드 동작 중 DM106은 0이다. 이번 기동 이후 DM035가 0에서 1로 바뀌고 휠이 정지하면, 마커 기준 AGV x·y·yaw로 odom을 한 번 초기화한다. QR X 오차는 이 단계에서 다시 검사하지 않는다. TF에서 `marker_ground → base_footprint`로 자세를 확인할 수 있다.
4. 결과는 `/vehicle/robot_status`의 `lap_state=DONE`, `lap_origin_ok=true`, `lap_path_m`(정렬 중 실제 이동량)으로 보고한다. 이후 스캔을 위한 차체 이동은 지시하지 않는다. PAUSE/RUNNING으로 일시정지·재개하며 STOP/취소, 인터록, 마커 관측 만료(기본 1초)는 FAILED로 보고한다. 주행 테스트 중에는 전체 정렬 시간 제한(`align_timeout`, 기본 30초)을 해제한다.

### 거리 보정과 기록

기본 마커 위치와 방향(`marker_x=marker_y=marker_yaw=0`)을 사용한다. 거리 오차는 마커 기준 차체 중심의 −Y다. STOP을 요청한 뒤에는 PLC STOP과 휠 정지를 확인하고, 오차가 허용 범위를 벗어났으면 현재 부호에 맞춰 다시 보정한다. 중앙을 지나면 반대 방향으로 보정할 수 있다. 이동거리는 `lap_path_m`으로 보고한다. ALIGN에는 누적 이동거리 제한이나 일반 주행의 `drive_progress_timeout`이 적용되지 않는다.

날짜별 `~/.ros/steer_agv/debug/align_YYYY-MM-DD.txt`에서 촬영 시각, 광학 X·Z, 차체 X·Y·yaw, 거리 오차, 누적 이동거리, 조향각(FL, FR, RL, RR), DM103·106 지령, DM032·035 피드백과 실패 사유를 확인한다. `debug_log_dir`을 지정하면 해당 폴더에 저장하며 UI가 꺼져도 한 달간 보관한다. 실제 쓰기와 응답은 같은 날짜의 PLC 로그에서 확인한다.

## QR 없는 LAP·ALIGN 데모

기존 실행 명령에 `demo_lap_align:=true`를 추가한다. 같은 ROS 도메인에서 컨트롤러는 한 개만 실행한다.

```bash
ros2 launch steer_agv_bringup controller.launch.py demo_lap_align:=true
```

`/vehicle/measure_lap`의 LAP·ALIGN 요청은 즉시 성공하며 빈 모드는 LAP로 처리한다. 다음 `/vehicle/robot_status`부터 요청의 `job_id`, `lap_state=DONE`, `lap_origin_ok=true`를 보고한다. LAP의 `lap_path_m`은 요청의 양수 `expected_dist`를 복사한 모의 거리이고 ALIGN은 0 m다. 데모 요청 자체는 차량 이동을 지시하지 않는다. 일반 동작으로 복원하려면 데모 실행을 종료하고 기존 명령으로 재실행한다.

## 모의 PLC 검증

```bash
source ~/ros2_ws/install/setup.bash
cd ~/ros2_ws
colcon test --packages-select steer_agv_controller_py
colcon test-result --verbose --test-result-base build/steer_agv_controller_py
```

통합 테스트는 localhost TCP 모의 PLC와 별도 ROS 클라이언트로 작업 등록, 후진, HOLD, 리프트, 반복 RESET, 장애물 정지, 수동 만료와 ACK 실패를 검증한다.

작업 결과 토픽은 시작 시 `job_feedback_topic`으로 설정한다. 기본값은 `/vehicle/last_job_request`이며 독립 UI에도 같은 파라미터를 전달한다.
