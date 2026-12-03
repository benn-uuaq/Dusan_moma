# screens

운영자가 실제로 이동하며 사용하는 페이지 단위 `QWidget`을 관리하는 폴더다. 각 화면은 레이아웃과 표시 상태를 담당하고 장비 제어 및 DB 작업은 시그널을 통해 상위 애플리케이션이나 서비스 계층에 요청한다.

## 포함 파일

- `main_screen.py`
  - 검사 진행 상황, 원주 검사 화면, 사각형 작업 모델, 주요 제어 버튼을 제공한다.
  - 검사 시작, 일시정지, 수동 제어, 설정 이동, 검사 대상 변경, 작업 영역 변경을 시그널로 요청한다.
  - 작업 공간(workspace) 행에 두 시각화를 나란히 둔다. 왼쪽 `OrbitView`는 원통 검사 대상(지름/높이)을, 오른쪽 `RectWorkView`는 벽면 ㄹ자 스캔 작업 영역(너비/높이/스캐너 높이/겹침)을 보여준다. 둘 다 클릭하면 값 입력 대화상자가 뜬다.
  - `apply_wall_position(가로_mm, 세로_mm)`으로 사각형 작업 모델의 현재 위치 점을 갱신한다. 값은 `robot/status/tcp_pose_zero`(레지스터 280~285, 원점 기준 상대좌표)에서 온다. 로봇 태스크가 베이스 좌표계로 `cur - zero`를 내므로, 가로 = `rel_y`, 세로 = `rel_z`(위 +)로 변환한다. (dusan_v3부터 원점이 Y+→Y-로 바뀌어 부호를 뒤집지 않는다 — `dus_probe_l.script` 참고.) 가로가 화면에서 어느 쪽으로 그려지는지는 `RectWorkView.to_px()`가 정하며, 지금은 원점이 오른쪽 끝에 오도록 뒤집어 그린다.
  - `set_work_cell_label(text)`으로 현재 스캔 중인 격자 이름(예: `"A0 (1/9)"`)을 표시한다. 원통이 너무 커서 AMR이 원주를 구역(segment)으로 나눠 이동하고, 각 구역 안에서 Cobot이 세로 격자를 하나씩 스캔하기 때문이다. MQTT `job_cmd`(전체 작업 시작)의 `job_info`/`scan` 값으로 격자 수를 계산해 구역 1·격자 0부터 표시하며(`docs/mqtt_topic_form.md` 참고), 그 뒤 구역/격자를 넘어가는 자동 진행은 Operator UI/로봇 쪽 책임이다.
  - 화면 오른쪽 끝에 `SpeedBar`(세로 슬라이더)를 두어 로봇 동작 속도 비율(2~100 %)을 조절한다. 작업 중에도 자주 만지는 값이라 메뉴 안이 아니라 바깥에 둔다. **끄는 동안에는 숫자만 따라오고 놓을 때 한 번 `speed_changed` 를 보낸다** — 매 픽셀마다 명령을 보내면 29999가 밀린다.
  - 로봇이 실제로 쓰고 있는 값은 `set_speed_scale()` 로 되돌려 받아 바와 `로봇 속도` 행에 함께 표시한다. 펜던트나 외부 MQTT로 바뀐 값도 여기로 들어온다. 이때는 슬라이더 시그널을 막아 되먹임을 끊는다.
- `all_screens.py`
  - 수동 제어, Cobot 수동 제어, 검사 실행, 설정 메뉴, I/O 상태, 연결 설정, 시스템·UT·Cobot 설정, 오류 로그, 로그 파일, 운전 모드 화면을 정의한다.
  - `BaseScreen`에서 제목과 이전 버튼을 공통으로 제공한다.
  - `FormScreen`에서 설정값 수집, 적용, 취소, 저장 요청을 공통 처리한다.
  - `ConnectionSettingsScreen`은 협동로봇, 차량용 PLC, MQTT Broker의 유선 연결 정보를 한 화면에서 관리한다.
  - `CobotJogScreen`은 관절·TCP 조그와 기준 위치 저장을 담당한다. 조그는 누르는 동안 움직이므로 `jog_pressed`와 `jog_released`를 모두 보낸다.
    - 현재 관절값과 TCP값은 별도 카드가 아니라 **각 축 이름 옆, 조그 버튼 사이**에 둔다. 움직이는 축의 값을 바로 볼 수 있어야 하기 때문이다. `apply_joint_position()`과 `apply_position()`으로 갱신한다.
    - 위치 카드는 스캔 대기 위치와 그리퍼 접촉 위치(시작 포즈) 둘이다(2026-12-03, 홈은 로봇 변수 `Home_joint`). 카드에는 저장되어 있는 값을 함께 보여준다(`set_saved_pose()`). 값은 `robot_task/config/reference_poses.json`에서 읽으며, 로봇에 연결될 때마다 `OperatorWindow`가 레지스터에 다시 쓴다.
    - **조그 버튼은 누른 순간 `jog_pressed`를 딱 한 번만 보낸다.** held 동안 되풀이해 다시 보내면 로봇이 매번 새 speedj/speedl 스크립트를 실행하느라 STOPPED→RUNNING을 반복해 움직임이 덜컹거린다(2026-08-31 확인). 계속 움직이는 건 로봇 노드의 `jog_hold_time`(안전 타임아웃, 충분히 길게 잡음)이 맡고, 실제 정지는 뗄 때 나가는 `jog_released` → 29999 `stop` 하나로만 이뤄진다.
    - 조그는 로봇을 실제로 움직이므로 로봇 연결 여부로 `set_enabled_commands()`가 잠그거나 연다(`OperatorWindow._update_jog_enabled`). Modbus 레지스터가 아니라 30001 소켓을 쓰므로 레지스터 주소 유무와는 무관하다.
  - `IOStatusScreen`은 왼쪽에 조회용 목록, 오른쪽에 `출력 제어` 버튼 모음을 둔다. 버튼을 표 칸 안에 넣으면 행 높이가 커져 화면이 답답해진다.
    - **신호 목록은 `config/plc_io.json`에서 읽는다.** 신호가 늘어나도 파일만 고치면 되고 화면 코드는 그대로 둔다. `group`이 있으면 머리글로 묶고, 개수가 늘어날 것에 대비해 버튼 모음은 스크롤된다.
    - 출력(OUT) 신호에만 버튼을 만든다. 입력은 PLC가 정하는 값이라 조작 대상이 아니다.
    - `set_value()`는 목록과 출력 제어의 현재 값을 함께 갱신한다.
  - `CobotManualScreen`은 엘리트 협동로봇의 연결, 전원·브레이크, 프로그램 제어, 홈 이동과 상태 표시를 담당한다.
    - 버튼은 `command_requested`로 명령 키만 보내고, `OperatorWindow`가 `robot/dashboard/*` 서비스로 전달한다. 명령 키를 서비스 이름과 같게 맞춰 두었다.
    - 연결 상태는 직접 판단하지 않고 `robot/status/connected` 값을 `set_connected()`로 받아 표시한다.
    - 화면 아래쪽 영역은 TCP 자세 표시에 사용한다. `TCP 현재값`과 `제로점 기준`을 나누어 각각 6개 성분을 개별 행으로 보여준다. 위치 성분 X, Y, Z는 mm, 회전 성분 RX, RY, RZ는 mrad 단위이며, 성분과 단위의 대응은 `_POSE_AXES` 한 곳에서만 정의한다.
    - 값 갱신은 `apply_tcp()`와 `apply_zero_point()`를 사용하며, 키는 `x`, `y`, `z`, `rx`, `ry`, `rz`이다. 전달하지 않은 성분은 이전 값을 유지한다. 값에는 단위를 붙이지 않는다. 단위는 항목명에 이미 표시된다.
    - 두 자세 값은 `services/ros_status_client.py`가 `robot/status/tcp_pose`와 `robot/status/tcp_pose_zero` 토픽에서 받아 `OperatorWindow`를 거쳐 전달한다. 원본은 `robot_control_node`가 읽는 Modbus 레지스터 384~389와 280~285이다.
    - 로봇 모드·제어 방식·운전 모드는 `apply_status()`로, 알람은 `add_alarm()`으로 받는다. 알람은 최신 항목이 위에 오도록 쌓이며 `MAX_ALARMS`개를 넘으면 오래된 것부터 지운다. 전체를 교체할 때는 `set_alarms()`를 쓴다.
    - 상태 값은 `MetricRow`가 아니라 `StatusBlock`으로 표시한다. `MetricRow`는 항목명과 값을 한 줄에 두어 값이 길면 항목명을 덮기 때문이다.
- `info_screen.py`
  - 제목과 설명만 필요한 간단한 보조 화면을 제공한다.
- `__init__.py`
  - `OperatorWindow`에서 사용할 화면 클래스를 공개한다.

## 화면 전환

모든 화면은 애플리케이션 시작 시 한 번 생성되어 `QStackedWidget`에 추가된다. 화면을 이동해도 위젯은 삭제되지 않으므로 입력값과 선택 상태가 유지된다. 메인 화면에 도착하면 이전 화면 탐색 기록은 초기화된다.

## 작성 규칙

- 화면은 서비스나 장비 드라이버를 직접 호출하지 않는다.
- 사용자 동작은 `pyqtSignal`로 상위 계층에 전달한다.
- 공통 UI는 `components` 폴더의 위젯을 재사용한다.
- 숫자와 텍스트 입력에는 `keypad.py`의 터치 입력 위젯을 사용한다.
- 화면별 인라인 스타일을 반복하지 않고 `styles/app.qss`를 사용한다.
- 메인 이외의 화면에는 공통 `이전` 동작을 제공한다.
- 화면 높이는 720 px로 고정되어 있다. 항목이 많으면 세로로 쌓지 말고 열로 나눈다. `FormScreen`은 `columns` 인자로, 그 밖의 화면은 `QHBoxLayout`으로 처리한다.
- **QSS가 `QPushButton`의 `min-height`를 64 px로 잡는다.** 여러 줄 문구를 넣은 버튼은 이 높이에 갇혀 글자가 잘리므로 세로 크기 정책을 `Expanding`으로 바꾸거나 담는 행의 높이를 직접 키운다.

## 설정 항목명 규칙

`FormScreen`은 **항목명을 그대로 PostgreSQL의 항목 키로 사용한다.** 한 화면 안에서 항목명이 겹치면 나중 위젯이 앞선 위젯을 덮어써 값이 사라진다. 여러 장비를 한 화면에 모을 때는 `PLC IP`, `MQTT 포트`처럼 장비 이름을 접두어로 붙여 항목명을 구분한다.

