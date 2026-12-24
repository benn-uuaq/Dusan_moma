# SMR 비파괴 검사 자동화 프로젝트

단조품(소형 원자로 설비)의 초음파 비파괴 검사(UT)를 자동으로 하는 로봇 시스템의 작업 공간이다.
차량(AGV)이 모재 둘레를 돌고, 리프트가 높이를 맞추고, 협동로봇이 탐촉자로 훑는다. 운영 화면은 RCS 다.

> 현장 PC 를 새 버전으로 올릴 때는 [docs/rcs_update_guide.md](docs/rcs_update_guide.md) 를 따른다.

## 문서

| 문서 | 내용 |
| --- | --- |
| [시스템 설명](docs/system_overview.md) | 구성, 검사 흐름, 인터락, 좌표, 기록 |
| [요구사항](docs/requirements.md) | 구매사양서 요구와 구현 상태, 안전 기준, 산출물 |
| [남은 일](docs/todo.md) | 아직 끝나지 않은 것 |
| [실행 가이드](docs/run_guide.md) | 개발 PC 에서 장비 없이 전체 띄우기 |
| [업데이트](docs/rcs_update_guide.md) | 이미 설치한 PC 를 새 버전으로 |
| [AGV 테스트 PLC](docs/agv_test_plc_guide.md) | 실제 AGV 노드와 테스트 PLC 로 시험 |
| [RCS ↔ AGV 인터페이스](docs/RCS_AGV_인터페이스.xlsx) | 토픽 · 서비스 · 순서 · PLC 주소 · 차량 오류 번호 |
| [RCS ↔ 로봇 Modbus](docs/3S-Elite_Modbus_인터페이스.xlsx) | 로봇 레지스터와 TPAC 연결 주소 |
| [RCS 알람 목록](docs/RCS_알람_목록.xlsx) | 알람 번호, 원인, 조치 |
| [설치 · 백업 · 복구 도구](tools/site_install/README.md) | 현장 PC 용 USB |
| [이로운솔루션 요청사항](docs/erounsolution_requests/README.md) | 주관사 요청과 원문 |

엑셀 세 개는 손으로 고치지 않는다. 코드를 고친 뒤 다시 만든다.

```bash
python3 tools/build_rcs_agv_interface_xlsx.py && python3 tools/build_modbus_interface_xlsx.py && python3 tools/build_alarm_list_xlsx.py
```

## 저장소 구성

| 경로 | 내용 |
| --- | --- |
| `docs/` | 프로젝트 문서 및 발주처 요청자료 |
| `operator-ui/` | RCS 운영 화면 (PyQt6 데스크톱 앱). colcon 빌드 대상이 아니다 |
| `src/` | ROS 2 패키지 — 로봇 노드, AGV 노드, 차량 모의기 |
| `robot_task/` | 로봇 컨트롤러에 올리는 태스크 (지금 v7) |
| `mqtt_test/` | ERUT 시뮬레이터와 MQTT 규격 |
| `tools/`, `work/` | 문서 생성 스크립트 및 산출물 |

## 개발 환경 준비

Ubuntu 22.04 + ROS 2 Humble 환경을 전제로 한다. 이 저장소는 colcon 워크스페이스 루트이므로, 클론한 디렉터리가 곧 워크스페이스가 된다.

### 1. 가상환경 생성

**`--system-site-packages`가 반드시 필요하다.** 이 옵션이 없으면 가상환경 안에서 `rclpy`와 `colcon`이 보이지 않아 빌드와 실행이 모두 실패한다.

```bash
python3 -m venv --system-site-packages .venv
```

### 2. Python 의존성 설치

```bash
.venv/bin/pip install pyModbusTCP
```

### 3. 환경 자동 활성화 (direnv)

저장소에 `.envrc`가 포함되어 있다. ROS 소싱 → 워크스페이스 소싱 → 가상환경 활성화를 디렉터리 진입 시 자동으로 수행한다.

```bash
sudo apt install direnv           # 최초 1회
echo 'eval "$(direnv hook bash)"' >> ~/.bashrc
direnv allow
```

direnv를 쓰지 않는다면 매번 아래를 수동으로 실행한다.

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash && source .venv/bin/activate
```

### 4. 빌드

```bash
colcon build --symlink-install
```

빌드 후 `direnv reload`(또는 `source install/setup.bash`)로 워크스페이스를 다시 소싱한다.

### 5. 동작 확인

```bash
ros2 launch elite_robot_controller elite_cs612.launch.py robot_ip:=192.168.227.134
```

로봇이 연결되어 있지 않아도 노드는 계속 실행된다. 경고만 남기고 대기하며, 운영 UI의 `연결` 버튼이나 `robot/dashboard/connect` 서비스로 다시 시도할 수 있다.

### 운영자 UI 실행

`operator-ui/`는 ROS 2와 별개로 동작하는 PyQt6 앱이다. 실행 방법은 [operator-ui/README.md](operator-ui/README.md)를 참고한다.

### 전체를 한꺼번에 띄우기

브로커·로봇 노드·UI·MQTT 시뮬레이터를 터미널별로 정리한 실행 순서는 [`docs/run_guide.md`](docs/run_guide.md)에 있다.

### 실제 로봇 없이 전체 흐름 시험

로봇이 물리적으로 연결되어 있지 않으면 `robot_ip`(기본 `192.168.227.134`)로는 당연히 연결되지 않는다. 로봇 없이 UI까지 함께 시험하려면 [`src/elite_robot_controller/tools/elite_robot_simulator.py`](src/elite_robot_controller/tools/elite_robot_simulator.py)를 쓴다. 절차는 [패키지 README](src/elite_robot_controller/README.md#로봇-없이-시험-시뮬레이터)를 참고한다.

## 진행 원칙

- 검사 신뢰도와 재현성을 우선한다.
- 장비 동작, 검사 조건, 데이터 파일을 서로 추적할 수 있게 한다.
- 로봇이 검사하는 동안에는 차량 주행과 아웃트리거 해제를 막는다.
- 명령을 보낸 것과 장비가 끝낸 것을 구분한다. 완료는 장비 상태로 판단한다.
