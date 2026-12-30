# AGV 가상 차량(가상 PLC + AGV 노드) 사용법

**실제 AGV 노드**와 **테스트 PLC**를 PC 한 대에서 띄워, RCS 를 실제 차량에 붙이듯이 시험하는 방법이다.
AGV 노드(`src/agv_controller/steer_agv`)와 인터페이스(`vehicle_interfaces`)는 2026-12-23 부터 우리가 고친다.
PLC 프로그램만 PLC 담당이 따로 관리한다.

**AGV 시뮬레이터**(`vehicle_sim`)도 같은 규칙으로 맞춰 두었다. 둘의 쓰임새는 이렇게 나눈다.

| | AGV 가상 차량 (이 문서) | AGV 시뮬레이터 (`vehicle_sim`) |
|---|---|---|
| 무엇 | 실제 AGV 노드 + 가짜 PLC | AGV 노드까지 대신하는 흉내 노드 |
| 쓰임 | 실제 차량 프로그램과 RCS 를 맞춰 볼 때 | RCS 화면 · 순서 시험, 자동 시험(pytest) |
| 주행 | 직진 · 제자리 회전, 창의 버튼이나 PLC 값으로 장애 흉내 | 원주 주행 거리, 화면에 차 · 다리 · 리프트 그림 |
| 리프트 | 움직인다(2026-12-30 부터 가상 PLC 안에 있다) | 움직인다 |
| PLC 포트 | 127.0.0.1:8501 — 읽기 · 쓰기 | 127.0.0.1:8501 — 읽기만(쓰기는 E4 로 거절) |
| 원점 정렬(ALIGN) | 아래 실행 스크립트는 카메라 없이 끝난 것으로 답한다(`demo_lap_align`) | 카메라 없이 된다 |

**둘을 같이 띄우지 않는다.** 둘 다 `/vehicle/*` 토픽 · 서비스를 연다(RCS 는 차량 모의기가 이미 보이면 AGV 노드를
띄우지 않는다).

---

## 1. 들어 있는 것

| 패키지 (`src/agv_controller/steer_agv/…`) | 하는 일 |
|---|---|
| `steer_agv_controller_py` | **AGV 제어 노드** `QUAD_STEER_AGV_CONTROLLER` — `/vehicle/*` 서비스 · 상태를 열고 PLC 와 TCP(Keyence 상위 링크)로 10 ms 마다 주고받는다 |
| `steer_agv_bringup` | 실행 파일(`controller.launch.py`)과 설정(`config/controller.yaml` — 기본 PLC 192.168.11.10:**8501**(실제 PLC 포트 — `src/agv_controller/steer_agv/command` 도 8501). RCS 가 띄울 때 연결 설정 값으로 덮어 넘긴다) |
| `steer_agv_test_plc` | **테스트 PLC** — 127.0.0.1:8501 에서 PLC 대신 답한다. 시스템 모드 · 스타트/스톱 등은 버튼으로, DM 값은 표에서 바꾼다 |
| `steer_agv_operator_ui` | 제어 노드의 조작 패널만 따로 띄우기(`ros2 run steer_agv_operator_ui operator_ui`) |
| `urdf` (패키지 이름 `steer_agv_description`) | 차량 모델 — RViz2 에서 이동 경로를 본다 |
| `steer_agv_marker` | ArUco 마커로 차량 위치 재기(카메라 필요, 선택) |
| `steer_agv_sim_test` | Gazebo 주행 시험(Gazebo · `four_steer_amr_plugin` 필요 — 이 PC 에는 없다) |
| `1.Documets/` | AGV 문서 — 시나리오 · PLC 통신방식(DM 주소표) · 오류 코드 |

인터페이스는 `src/agv_controller/vehicle_interfaces` 를 같이 쓴다. 빌드:
`colcon build --packages-select steer_agv_description steer_agv_bringup steer_agv_controller_py steer_agv_marker steer_agv_operator_ui steer_agv_sim_test steer_agv_test_plc`
(소스 폴더는 바뀌지 않는다). AGV 노드의 일별 PLC · 주행 기록 폴더(`debug_log_dir`)는 기본값이 AGV 개발자 PC
경로(`/home/rnd08/…`)라, RCS 는 띄울 때 `~/.ros/log/steer_agv_debug` 로 바꿔 넘긴다.

차량 규칙의 근거는 `1.Documets/시나리오` 와 AGV 노드 코드다. 우리가 정리한 표는
[RCS_AGV_인터페이스.xlsx](RCS_AGV_인터페이스.xlsx) 에 있다. 규칙을 바꾸면 `vehicle_sim` 과 표도 함께 고친다.

## 2. 빌드

```bash
cd ~/dusan_ws
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

필요한 것: PyQt5(`python3-pyqt5`), `ros-humble-xacro`, `ros-humble-robot-state-publisher`. 마커 PDF 를 새로 만들 때만
`python3-reportlab` 가 더 필요하다.

## 3. 띄우기 — AGV 제어 노드는 RCS 가 띄운다 (2026-11-24)

RCS 연결 설정 「차량」 칸:

| 칸 | 값 | 뜻 |
|---|---|---|
| 차량 제어 | **ROS 차량 노드 고정** | 이때만 RCS 가 AGV 제어 노드를 띄운다(자동 · 더미면 안 띄운다) |
| 받는 노드 위치 (AGV 제어 노드) | **RCS 내부 프로그램 (이 PC)** · 외부 PC (그 PC 에서 실행) | RCS 명령(/vehicle/*)을 받는 노드가 어디인가. 내부 = RCS 의 자식 프로세스(같은 ROS 도메인, RCS 가 꺼지면 같이 꺼짐). 외부 PC = 그 PC 에서 띄운 노드에 같은 ROS 도메인으로 붙음 |
| 외부 PC 주소 · 「외부 PC 확인」 | 예: 192.168.11.13 | 외부 PC 일 때만. ping 으로 길을 보고, ROS 로 그 PC 의 노드(차량 상태)가 보이는지 함께 알린다 — 안 보이면 볼 곳(도메인 · LOCALHOST_ONLY · WSL 방화벽 · fastdds 설정)을 적어 준다. ROS 는 주소가 아니라 도메인으로 붙는다 — 이 주소는 확인용 |
| PLC 주소 · 포트 | **192.168.11.10 · 8501**(실제 PLC) / 127.0.0.1 · 8501(테스트 PLC) | 내부 프로그램이 붙을 PLC |
| 「PLC 포트 확인」 | (버튼) | 노드와 따로, 이 PC 에서 PLC 주소:포트로 **TCP 접속만** 해 보고 끊는다(아무것도 안 보냄). 열림(ms) · 닫힘(PLC 는 답했지만 포트 거절) · 응답 없음 · 경로 없음. 내부 · 외부 어느 쪽이든 쓴다 |
| PLC 명령 쓰기 | 켬 | 내부 프로그램만. 끄면 읽기만 한다 — 움직이는 명령을 모두 거절한다("PLC writes disabled") |
| AGV 조작 패널 | 끔 · 켬 | 내부 프로그램만. 켜면 AGV 담당 조작 패널 창이 같이 뜬다(5장) |
| 받는 노드 | (표시, 3 초마다) | 지금 실제로 받는 노드 — 「RCS 내부 프로그램 (pid, PLC) — 차량 상태 수신 중」 · 「외부 PC … — 수신 중」 · 「… 노드가 안 보입니다」. 고른 위치와 다르면(내부로 골랐는데 외부 PC 노드가 받음 · 외부로 골랐는데 이 PC 의 노드가 받음) 노란 글로, 같은 도메인에 차량 노드가 둘 이상이면(명령이 모두에게 감) 그것도 알린다 |
| PLC (노드 보고) | (표시) | 받는 노드가 차량 상태로 알린 PLC 연결(오류 701 이면 연결 실패) — 「PLC 포트 확인」과 별개 |
| ROS 도메인 ID | 비움 · 0~232 | **RCS 를 다시 켜야 적용**. 비우면 셸 환경(`ROS_DOMAIN_ID`) 그대로. 외부 PC 는 같은 값이어야 한다 |

저장하면 바로 적용된다(PLC 주소를 바꾸면 노드를 다시 띄운다 — 작업 중이면 멈춘 뒤). 이미 이 PC 에서
agv_controller 가 돌거나 다른 PC 의 노드 · 차량 모의기가 vehicle/robot_status 를 내고 있으면 RCS 는 하나 더
띄우지 않는다. 노드 출력은 `~/.ros/log/smr_agv_controller.log` 에 남는다.

**실제 PLC(192.168.11.10:8501)** — 이 PC(또는 RCS 리눅스 PC)에 PLC 망 주소가 있어야 닿는다(2026-11-24 이 PC 는
이더넷 192.168.11.25 — 「PLC 포트 확인」으로 8500 · 8501 열림, 8504 는 닫힘을 확인했다). PLC 에 꽂은 랜 어댑터에 192.168.11.x 주소(예: 192.168.11.100/24)를
더한다 — Windows: 제어판 › 네트워크 연결 › 이더넷 › IPv4 › 고급 › IP 주소 추가, 우분투: 설정 › 네트워크 › 유선 ›
IPv4 수동(또는 `nmcli connection modify <연결> +ipv4.addresses 192.168.11.100/24`).

**PC ↔ PLC 주고받기 보기 — 바탕화면 「AGV 테스트 PLC」(2026-12-10)** — AGV 담당 실행 명령 그대로 실제 PLC
(controller.yaml 192.168.11.10:8501)에 AGV 제어 노드 · 마커 카메라 · 조작 패널(`debug_ui:=true`)을 띄운다.
덧붙이는 것은 `debug_log_dir:=~/.ros/log/steer_agv_debug`(PLC · 주행 기록)와 RCS 의 ROS 도메인뿐이다.

```bash
ros2 launch steer_agv_bringup controller.launch.py marker_camera:=true device:=/dev/camera_qr calibration_file:="$HOME/dusan_ws/src/agv_controller/steer_agv/steer_agv_marker/config/camera_1152x864.yaml" marker_id:=0 plc_enabled:=true plc_writes_enabled:=true demo_lap_align:=false debug_ui:=true
```

PLC 연결과 마커 카메라는 한 프로그램만 쥘 수 있어, RCS 가 노드를 띄워 두었으면(「RCS 에서 실행」) **연결권을 넘겨받는다**.
아이콘이 `~/.ros/smr_agv_handover` 에 자기 프로세스 번호를 적으면 RCS 가 1 초 안에 자기 노드 · 마커 노드를 내려놓는다
(작업 중 · 차량이 움직이는 중이면 끝날 때까지 미루고, 창에 그 까닭이 나온다). RCS 는 차량 명령 · 상태를 같은 `/vehicle/*`
로 그 노드와 그대로 주고받는다(연결 설정 「받는 노드」에 「연결권을 넘김」). 창을 닫으면 RCS 가 다시 띄워 돌려받는다.
RCS 밖(터미널)에서 띄운 노드가 이미 돌면 아이콘은 띄우지 않고 멈춘다.
RCS 는 그 번호의 프로세스가 **살아 있고 명령줄에 `run_agv_test_plc` 가 있을 때만** 넘긴다 — 창을 연 채 PC 를 끄면
요청 파일이 남는데, 다시 켠 뒤 그 번호를 다른 프로그램이 받아도 넘기지 않는다(2026-12-10 고침 — 예전에는 아이콘을
실행하지도 않았는데 「연결권을 넘김」이 떴다).
**끄기** — 조작 패널 창을 닫거나 터미널 창을 닫거나 Ctrl+C 면 AGV 제어 노드 · 마커 노드(카메라) · robot_state_publisher 를
모두 내리고 RCS 에 연결권을 돌려준다(2026-12-10). AGV 노드는 원래 패널을 닫아도 차량 제어를 계속하므로, 실행 스크립트가
패널 노드(`steer_agv_operator_ui`)가 사라지는 것을 보고 내린다. 다시 켤 때 예전 「AGV 테스트 PLC」가 남긴 노드가 PLC ·
카메라를 쥐고 있으면 먼저 내린다(RCS 가 띄운 노드 · 터미널에서 손으로 띄운 노드는 건드리지 않는다).

**가상 PLC 로 시험** — 가상 PLC 창과 AGV 제어 노드를 함께 띄운다. ROS 도메인은 RCS 연결 설정 값을 쓴다. 가상 PLC 창을
닫으면 AGV 노드도 내려간다.

```bash
bash ~/dusan_ws/tools/linux_launchers/run_agv_sim_plc.sh
```

RCS 가 「RCS 내부 프로그램」이면 위 명령 대신 `ros2 run steer_agv_test_plc test_plc_ui` 만 띄우고, 연결 설정에서
**「차량 모의기로 임시 연결」**을 누른다. RCS 가 AGV 노드를 127.0.0.1:8501 로 다시 띄운다.

**「차량 모의기로 임시 연결」(2026-12-30)** — 「PLC 포트 확인」 아래 버튼. PLC 주소를 이 PC 의 모의기(차량 모의기 · 가상 PLC)로
잠깐 돌린다.

- 저장하지 않는다. 「임시 연결 끝내기」를 누르거나 RCS 를 다시 켜면 원래 PLC 주소로 돌아간다.
- 모의기가 답할 때만 바뀐다. 작업 중이거나 외부 PC 의 실제 차량 노드가 보이면 거절한다.
- 그동안 상단 PLC 는 「모의기」로 보인다. 실제 차량 노드가 나타나면 자동 명령을 막는다.

**외부 PC 에서 붙어 시험** — RCS 안의 AGV 노드는 RCS 와 같은 ROS 도메인으로 네트워크에 열린다(ROS_LOCALHOST_ONLY 가
1 이 아니면 — 연결 설정 「ROS 도메인」 줄에 보인다). 같은 망의 다른 PC 에서 도메인만 맞추면 된다.

```bash
export ROS_DOMAIN_ID=77          # RCS 연결 설정의 ROS 도메인과 같게
ros2 topic echo /vehicle/robot_status
```

```bash
ros2 run steer_agv_operator_ui operator_ui     # AGV 담당 조작 패널만 따로
```

거꾸로 AGV 노드를 다른 PC(AGV PC)에서 띄우면 RCS 연결 설정 「AGV 제어 노드」를 **외부**로 두고 그 PC 와 RCS 의
ROS 도메인을 맞춘다. 방화벽이 DDS(UDP 7400~)를 막으면 서로 안 보인다.

**주의 — ROS 도메인이 다르면 서로 안 보인다.** 2026-11-24 현장: 테스트 PLC · AGV 노드는 `export ROS_DOMAIN_ID=77`
터미널에서, RCS 는 다른 터미널(도메인 0)에서 띄워 RCS 가 「차량 상태가 들어오지 않습니다」 → 검사 시작 뒤
「차량 서비스가 없습니다: vehicle/set_job」로 멈췄다. 지금은 AGV 노드를 RCS 가 띄우므로 그럴 일이 없고, 차량이
안 보이면 RCS 가 「검사 시작」 · 「정렬 시작」을 거절하며 RCS 의 ROS 도메인을 알려 준다.

RViz2 로 움직임을 보려면 `rviz2` → Fixed Frame `odom`, TF · Path(`/vehicle/path`) 추가(차량 모델은 AGV 담당
`ros2 launch steer_agv_bringup controller.launch.py` 의 robot_state_publisher 가 있어야 보인다 — RCS 내장 실행은
제어 노드만 띄운다).

## 4. 테스트 PLC 창 다루기

자주 쓰는 것은 위쪽 「차량 조작반」 버튼으로 바꾼다(시스템 모드 · 스타트/스톱 · 비상정지 · 장애물 · 오류 · 배터리). 나머지는 표의
DM 칸에 값을 넣고 **Enter** 를 누르면 다음 읽기부터 반영된다(0~65535 원시 값). 자주 쓰는 주소:

| DM | 뜻 | 값 | 시험할 때 |
|---|---|---|---|
| DM001 | 운전 모드 | 0 코봇 수동 · 1 주행 수동 · **2 자동**(처음 값) | RCS 수동 제어 화면은 0 · 1 에서만, 자동 작업은 2 에서만 된다 |
| DM002 | PLC 상태 | 0 STOP · 1 RUNNING · 2 HOLD · 4 PAUSE · 8 ERROR · 16 INITIALIZE · 32 FINISH | 「자동 주행 모의」가 켜져 있으면 저절로 바뀐다 |
| DM004 | PLC 오류 코드 | 0 정상, 그 외 번호 | 넣으면 RCS 에 차량 오류(E2001) — 0 으로 되돌린 뒤 RCS 「오류 리셋」 |
| DM025 | 아웃트리거 고정 | 0 · 1 | HOLD 면 1, FINISH 면 0 이 된다 |
| DM026 · 027 | 리프트 높이(DINT mm) | — | 저절로 바뀐다 |
| DM030 | 비상정지 | 0 · 1 | 1 → RCS E1002 · 작업 정지 |
| DM031 | 자동 운전 준비(차량 「스타트」 · 「스톱」) | **1**(처음 값) · 0 | 노드가 `/vehicle/start_request`(std_msgs/Bool)로 늘 낸다. 1 자동 운전 대기, 0 외부 정지(노드가 출발 · 리프트를 거절). RCS 는 바뀐 것을 알리고 맨 아래 「운전 준비」 칸에 보인다. 이 신호로 작업이 시작되지는 않는다 |
| DM035 | 가이드 정렬 끝 | 0 → 1 | 노드가 정렬을 시작하면(DM130) 0 으로 지우고 1.5 초 뒤 저절로 1 이 된다. 「가이드 정렬 자동 완료」를 끄면 직접 넣어야 하고, 30 초 안에 안 넣으면 오류 105 로 선다 |
| DM050 · 051 | 앞 · 뒤 장애물 | bit0(1) 정지 · bit1(2) 감속 | 1 → RCS 가 작업을 일시정지 |
| DM060 | 배터리 잔량 | 0.1 % 단위 (750 = 75 %) | 상단 배터리 |
| DM062 | 충전 중 | 0 · 1 | |
| DM000 | PLC LIFE | 자동 증가 | 「DM000 LIFE 자동 증가」를 끄면 3 초 뒤 PLC 끊김(701) |

**PLC 끊김(701) 시험**: LIFE 자동 증가를 끈다 → 3 초 뒤 RCS 상단 PLC 「연결 실패」 · 알람. 다시 켠다 →
제어 노드는 붙지만 701 은 **걸어 둔다** → RCS 연결 설정 「PLC 다시 연결」(= 리셋)을 누르면 풀린다. 아직 안 붙었을 때
누르면 "PLC 가 아직 붙지 않았습니다" 로 거절된다.

명령 탭(DM100~127)에는 제어 노드가 쓴 값이 보인다 — DM103 명령(1 RUN · 2 HOLD · 4 PAUSE · 32 FINISH), DM106 속도,
DM107 목표 거리, DM108 리프트 목표 높이, DM112 리프트 속도.

## 5. AGV 제어 노드 조작 패널

`debug_ui:=true` 로 띄우면 창이 하나 더 뜬다. RCS 없이 차량만 시험할 때 쓴다 — 작업 등록 · RUN · PAUSE · STOP ·
FINISH · 작업 취소 · RESET · 수동 조그 · 아웃트리거 · 리프트 버튼, PLC 수신 값, 전체 DM, RCS 서비스 요청 · 응답 로그.
RCS 가 무엇을 보냈고 왜 거절됐는지는 이 창의 **RCS 토픽·서비스 로그**에서 본다.

**「PLC 전체 DM」의 PC > PLC 송신 칸은 이 제어 노드가 쓴 값만 보인다** — PLC 를 되읽지 않는다(DM100 이후는 읽지
않음).

**RCS 는 PLC 에 값을 직접 쓰지 않는다.** 주행 속도(DM106 TARGET SPEED) · 거리 유지(DM110
GUIDE_OFFSET_DIST)는 RCS 차량 설정 「차량 주행 속도」 · 「모재 거리 유지」 값을 주행 작업(SetJob 의 set_speed ·
standoff)과 QR 정렬(MeasureLap 의 speed · standoff)에 실어 **제어 노드로** 보내고, 노드가 그 작업 동안 PLC 에 쓴다.
노드는 PLC 에 붙을 때 · 멈출 때 DM106 을 0 으로 쓴다.

## 6. RCS 가 차량과 주고받는 순서 (AGV 제어 노드 규칙)

`vehicle_sim` 도 같다. 작업마다의 전체 순서는 [RCS_AGV_인터페이스.xlsx](RCS_AGV_인터페이스.xlsx) 「5.작업별 순서」에 있다.

| 무엇 | RCS 가 보냄 | 차량 |
|---|---|---|
| 구역 이동 | 리프트 0 → `robot_control FINISH` → `set_job`(새 job_id) → 차량이 STOP 이 되면 `robot_control RUNNING` | 다 가면 거리 센서 둘로 모재와 나란히 맞춘 뒤(DM130 → DM035, 30 초) **스스로 HOLD**(아웃트리거 고정) |
| 같은 자리에서 고정만 | 거리 0 `set_job` → `RUNNING` | 바로 HOLD |
| 리프트 | `lift_control`(목표 m, 속도 m/s) | 아웃트리거 고정 · 서 있을 때만 |
| 일시정지 · 재개 | `PAUSE` → `RUNNING` (작업 · 간 거리를 그대로 잇는다) | |
| 정지 | `STOP` + `job_cancel = 1` (작업을 버린다) | |
| 작업 끝 | `robot_control FINISH` | 홀딩 해제 · 아웃트리거 올림 · state FINISH |
| 오류 리셋 · PLC 다시 연결 | `robot_control reset = 1` | 원인이 없어졌을 때만 받는다 |
| 위치 다시 맞추기 | `reset_odometry` | STOP · HOLD 이고 끝나지 않은 주행이 없을 때만 |

- **job_id** 는 제어 노드가 켜진 동안 한 번만 받는다. RCS 는 `RCS-<켠 날 · 시각>-0001` 처럼 번호를 매긴다.
- **비상정지 토픽** `/vehicle/robot_estop` 은 차량이 PLC 비상정지를 **내는** 토픽이다. RCS 는 거기에 내지 않는다
  (로봇 컨트롤러 비상정지와 차량이 같이 서는 것은 안전 회로가 맡는다).
- **속도 상한**: RCS 차량 설정 「차량 주행 속도」 최대 980 mm/s, 「리프트 속도」 최대 200 mm/s(제어 노드가 받는 값).

## 7. 아직 안 되는 것 · 주의

| 항목 | 내용 |
|---|---|
| 원점 정렬(`measure_lap` ALIGN) | 마커 카메라 노드가 QR 을 1 초 안에 본 때만 받는다. 한 바퀴(LAP)는 거절한다 — 작업자가 수동으로 돈다. 끝난 뒤 아웃트리거는 내리지 않는다. 한도는 RCS 차량 설정 「정렬 최대 시간」이다. **AGV 노드 안의 ALIGN 전체 시간 제한은 주행 시험 때문에 꺼져 있다**(`alignment.py`) — 시험이 끝나면 되살린다 |
| 리프트 상태(`lift_state`) | AGV 노드가 STOP · RUNNING · PAUSE · FINISH 를 채운다. RCS 는 FINISH 를 받고 높이가 목표 ±5 mm 인지 본다. 가상 PLC 의 리프트는 아웃트리거가 고정됐을 때만 움직인다 |
| 리프트 높이 상한 | `controller.yaml` 의 `max_lift_height` 는 4.5 m 다. RCS 가 노드를 띄울 때는 차량 설정 「리프트 한계 높이」(처음 값 4400 mm)를 넘긴다. 바꿔 저장하면 노드를 다시 띄운다. 외부 PC 에서 띄우는 노드는 실행 명령에 직접 붙여야 한다 |
| 수동 제어 화면 | 자동 모드(DM001 = 2)에서는 버튼이 잠긴다. 조그는 주행 수동(1) · 아웃트리거 해제에서만, 아웃트리거 · 리프트 · 리프트 초기화는 코봇 수동(0)에서만 된다. 아웃트리거 해제는 리프트가 **0 mm 이하로 멈춰 있을 때만**(음수도 된다), 수동 리프트는 아웃트리거 고정 뒤에만 된다. RCS 가 이 조건을 먼저 보고 거절한다 |
| 수평(level_state) | 제어 노드는 늘 -1(모름)로 낸다 — RCS 는 조건에서 뺀다 |
| 테스트 PLC 주행 | 자동 주행은 직진만 흉내 낸다(바퀴 조향각 0). 원주 궤적은 모의를 끄고 값을 직접 넣어야 한다 |
| 실제 PLC | 192.168.11.10:8501 — RCS 연결 설정 PLC 주소 · 포트(3장) |
