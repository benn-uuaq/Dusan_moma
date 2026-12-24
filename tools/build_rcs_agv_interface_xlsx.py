"""RCS ↔ AGV 노드 인터페이스 — 토픽 · 서비스 · 상태 값 · 순서 · PLC 주소 · 오류 번호를 한 파일로 모은다.

  1.한눈에        노드 사이에 오가는 것 전부와 접속 조건
  2.목록          토픽 · 서비스 이름 · 타입 · 언제 쓰나 · 받는 조건
  3.필드          메시지 · 서비스 필드 하나씩
  4.상태 · 명령   상태 값과, 어느 상태에서 어떤 명령을 받는지
  5.작업별 순서   정렬 · 구역 이동 · 마무리 · 수동 · 오류 · 비상정지
  6.거리 환산     모재 표면 거리 → 차량 주행 거리
  7.PLC 주소      AGV 노드 ↔ PLC (DM) — RCS 는 직접 쓰지 않는다
  8.오류 번호     robot_status.error_code
  9.확인 명령     ros2 명령으로 하나씩 해 보기
  10.원문         vehicle_interfaces .msg · .srv 그대로

원천은 코드다 — src/agv_controller/{steer_agv, vehicle_interfaces}, operator-ui services/vehicle_client.py ·
vehicle_adapters.py · vehicle_parms.py. 7.PLC 주소의 이름 · 10.원문은 코드에서 바로 읽어 넣는다. 코드를 고치면 여기도
맞추고 다시 만든다.

실행:  python3 tools/build_rcs_agv_interface_xlsx.py
"""

import runpy
import sys
from pathlib import Path

from openpyxl import Workbook
from openpyxl.styles import Alignment, Font, PatternFill
from openpyxl.utils import get_column_letter

sys.path.insert(0, str(Path(__file__).resolve().parent))
from build_modbus_interface_xlsx import (  # noqa: E402
    BODY_FONT, BOLD_BODY, BORDER, CENTER, FONT, HEAD_FILL, HEAD_FONT, LEFT, NOTE_FONT, SECT_FILL, SECT_FONT,
    TITLE_FONT)

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "docs" / "RCS_AGV_인터페이스.xlsx"
AGV = ROOT / "src" / "agv_controller"
IFACE = AGV / "vehicle_interfaces"
DM_LABELS = AGV / "steer_agv" / "steer_agv_controller_py" / "steer_agv_controller_py" / "dm_labels.py"
NS = "/vehicle"
DATE = "2026-12-24"

CODE_FONT = Font(name="Consolas", size=9)
CODE_BOLD = Font(name="Consolas", size=10, bold=True)
SUB_FILL = PatternFill("solid", fgColor="FFF2F2F2")
TOPIC_FILL = PatternFill("solid", fgColor="FFE2EFDA")      # 토픽
SERVICE_FILL = PatternFill("solid", fgColor="FFDDEBF7")    # 서비스
OK_FONT = Font(name=FONT, size=9, bold=True, color="FF375623")
NO_FONT = Font(name=FONT, size=9, bold=True, color="FFC00000")


# ================================================================= 1. 한눈에
#: (방향, 이름, 무엇). ◀ = AGV → RCS, ▶ = RCS → AGV
DIAGRAM = [
    ("sub", "토픽 — AGV 노드가 계속 낸다"),
    ("topic", "◀", f"{NS}/robot_status", "차량 상태 전부 (RobotStatus, 10 Hz)"),
    ("topic", "◀", f"{NS}/start_request", "PLC 자동 운전 준비 DM031 의 지금 값 (std_msgs/Bool, 10 Hz)"),
    ("topic", "◀", f"{NS}/robot_estop", "PLC 비상정지 DM030 (std_msgs/Bool, PLC 를 읽을 때마다)"),
    ("topic", "◀", "/diagnostics", "PLC 모드 · 상태 (diagnostic_msgs/DiagnosticArray, 10 Hz)"),
    ("sub", "서비스 — RCS 가 부르면 AGV 노드가 바로 「받음 / 거절(까닭)」으로 답한다"),
    ("service", "▶", f"{NS}/set_job", "주행 한 번 등록 (SetJob)"),
    ("service", "▶", f"{NS}/robot_control", "출발 · 일시정지 · 정지 · 작업 끝 · 리셋 · 취소 (RobotControl)"),
    ("service", "▶", f"{NS}/lift_control", "리프트 높이 — 자동 작업 (SetMvLift)"),
    ("service", "▶", f"{NS}/measure_lap", "원점 QR 정렬 (MeasureLap, mode ALIGN)"),
    ("service", "▶", f"{NS}/manual_command", "수동 주행 · 아웃트리거 · 리프트 · 초기화 (ManualCommand)"),
    ("service", "▶", f"{NS}/parameters", "차량 형상값 (SetParms)"),
    ("service", "▶", f"{NS}/reset_odometry", "차량 위치 다시 맞추기 (ResetOdometry)"),
]

SETUP = [
    ("노드", "RCS = /smr_operator_ui · AGV = QUAD_STEER_AGV_CONTROLLER (패키지 steer_agv_controller_py). "
           "AGV 노드는 RCS 가 띄운다(연결 설정 「AGV 노드」). 마커 카메라 노드도 함께 띄운다"),
    ("ROS 2", "Humble · 같은 ROS_DOMAIN_ID · QoS 는 기본값(reliable, keep last 10)"),
    ("인터페이스", "vehicle_interfaces — src/agv_controller/vehicle_interfaces. 고치면 양쪽을 같이 다시 빌드한다"),
    ("이름공간", f"{NS} 고정. RCS 는 SMR_VEHICLE_NS 로 바꿀 수 있지만 AGV 노드는 바뀌지 않는다"),
    ("단위", "거리 m · 속도 m/s · 각도 rad · 배터리 %"),
    ("PLC", "Keyence 192.168.11.10:8501 (상위 링크). PLC 는 AGV 노드만 읽고 쓴다 — RCS 는 PLC 에 직접 쓰지 않는다"),
    ("끊김 판정", "RCS: robot_status 가 2 초 없으면 「차량 끊김」. AGV 노드: PLC 생존 신호(DM000)가 3 초 멈추면 오류 701"),
    ("모의기", "vehicle_sim — 같은 이름 · 같은 규칙으로 도는 연습용 노드 (ros2 launch vehicle_sim vehicle_sim.launch.py)"),
]

# ================================================================= 2. 목록
LIST_HEAD = ["번호", "종류", "이름", "타입", "언제", "무엇", "받는 조건 · 지킬 것"]
LIST = [
    ("section", "AGV 노드가 발행 → RCS 가 구독"),
    ("1", "토픽", f"{NS}/robot_status", "vehicle_interfaces/msg/RobotStatus", "10 Hz",
     "상태 · 이동 거리 · 리프트 · 아웃트리거 · 오류 · 배터리 · 정렬 결과", "도착 · 고정 · 리프트 끝은 모두 이 토픽으로 판정한다"),
    ("2", "토픽", f"{NS}/start_request", "std_msgs/msg/Bool", "10 Hz",
     "PLC 자동 운전 준비(DM031) 지금 값 — 1 자동 운전 대기 · 0 외부 정지",
     "RCS 는 0 → 1 을 「자동 운전 준비」로 알리기만 한다. 이것으로 작업이 시작되지는 않는다"),
    ("3", "토픽", f"{NS}/robot_estop", "std_msgs/msg/Bool", "PLC 를 읽을 때마다", "PLC 비상정지(DM030)",
     "RCS 는 robot_status.estop 으로 본다. RCS 가 내는 토픽이 아니다"),
    ("4", "토픽", "/diagnostics", "diagnostic_msgs/msg/DiagnosticArray", "10 Hz",
     "이름 「steer_agv: PLC feedback」 — mode(DM001) · state(DM002) · auto_ready(DM031) · estop · busy 등",
     "RCS 는 여기서 차량 모드(자동 · 코봇 수동 · 주행 수동)를 읽는다"),
    ("section", "AGV 노드가 서비스 서버 ← RCS 가 호출"),
    ("5", "서비스", f"{NS}/set_job", "vehicle_interfaces/srv/SetJob", "주행 전 · 제자리 고정(거리 0)",
     "이번에 갈 거리 · 속도 · 모재 거리 · 모재 반지름을 등록한다. 출발은 robot_control RUNNING",
     "자동 모드 · STOP / HOLD / FINISH · 끝나지 않은 작업 없음. job_id 는 노드가 켜져 있는 동안 한 번만 쓴다. "
     "속도 0.01 ~ 0.98 m/s · radius > 0"),
    ("6", "서비스", f"{NS}/robot_control", "vehicle_interfaces/srv/RobotControl", "출발 · 정지 · 재개 · 작업 끝 · 리셋",
     "state = RUNNING · PAUSE · STOP · FINISH, reset = 1, job_cancel = 1",
     "reset · job_cancel 은 RUNNING · FINISH 와 함께 못 보낸다. 자세한 조건은 4.상태 · 명령"),
    ("7", "서비스", f"{NS}/lift_control", "vehicle_interfaces/srv/SetMvLift", "구역 높이 · 이동 전 0",
     "자동 작업의 리프트 이동 — 목표 높이 · 속도",
     "아웃트리거 고정(DM025). 자동 모드는 HOLD 에서만. 0 ≤ 높이 ≤ max_lift_height, 속도 ≤ 0.2 m/s"),
    ("8", "서비스", f"{NS}/measure_lap", "vehicle_interfaces/srv/MeasureLap", "정렬(원점 잡기)마다",
     "mode ALIGN — 원점 QR 앞에 맞춰 선다. 원통 · 곡판 같다",
     "자동 모드 · STOP / FINISH · 바퀴 정지 · 아웃트리거 해제 · 1 초 안의 마커 관측. mode LAP 은 거절한다"
     "(한 바퀴 돌기는 작업자가 미리 수동으로 한다)"),
    ("9", "서비스", f"{NS}/manual_command", "vehicle_interfaces/srv/ManualCommand", "수동 제어 화면",
     "수동 주행 · 아웃트리거 · 리프트 · 초기화",
     "코봇 수동(DM001 = 0): 아웃트리거 · 리프트 · 초기화. 주행 수동(1): 주행만, 아웃트리거 해제일 때. "
     "자동(2): cmd_init 하나만, 서 있을 때"),
    ("10", "서비스", f"{NS}/parameters", "vehicle_interfaces/srv/SetParms", "RCS 시작 · 차량 설정 「저장」",
     "차량 중심 → 가이드 센서 거리(노드가 회전 반지름 계산에 쓴다) · 모재 목표 거리(DM110) · 모재 반지름(DM111)",
     "서 있고 작업이 없을 때만. RCS 는 이 두 때만 보내고 다시 보내지 않는다"),
    ("11", "서비스", f"{NS}/reset_odometry", "vehicle_interfaces/srv/ResetOdometry", "수동 화면 「위치 다시 맞추기」",
     "차량 위치를 받은 x · y · yaw 로 바꾼다", "STOP / HOLD 이고 남은 주행이 없을 때"),
    ("section", "AGV 노드가 더 내는 것 — RCS 는 쓰지 않는다 (시험 · 점검용)"),
    ("-", "토픽", f"{NS}/plc_dm", "diagnostic_msgs/msg/DiagnosticArray", "구독자가 있을 때", "PLC DM 원시 값", "디버그 화면용"),
    ("-", "토픽", f"{NS}/last_job_request", "diagnostic_msgs/msg/DiagnosticStatus", "작업 요청 때", "마지막으로 받은 작업", ""),
    ("-", "토픽", "/odom · /joint_states · /tf · " + f"{NS}/path", "nav_msgs · sensor_msgs · tf2_msgs", "계속",
     "차량 위치 · 바퀴 각도 · 지나온 길", "RViz 확인용"),
]

# ================================================================= 3. 필드
FIELD_HEAD = ["필드", "타입", "단위", "기본값", "값 · 뜻", "예", "RCS 가 쓰는 곳"]
FIELDS = [
    ("section", f"{NS}/robot_status — RobotStatus"),
    ("state", "string", "-", "\"\"", "STOP · RUNNING · HOLD · PAUSE · ERROR · INITIALIZE · FINISH (4.상태 · 명령)", "\"RUNNING\"",
     "모든 판정"),
    ("hold", "string", "-", "\"\"", "아웃트리거 — SET(고정) · RELEASE(해제)", "\"SET\"", "고정 · 해제 끝, 로봇 출발 허가(309)"),
    ("error_code", "int32", "-", "0", "0 정상 · 그 외 8.오류 번호. 리셋 전까지 남는다", "304", "알람 E2001 · 작업 정지"),
    ("error_msg", "string", "-", "\"\"", "「번호 이름」", "\"304 OUTRIGGER_LOST\"", "알람 글"),
    ("job_id", "string", "-", "\"\"", "지금 작업(주행 · 정렬 · 리프트)의 job_id", "\"RCS-…-0007\"", "이번 명령의 상태인지 가린다"),
    ("set_dist", "float64", "m", "0", "받은 목표 거리", "0.350", "화면"),
    ("mv_dist", "float64", "m", "0", "이번 이동에서 차량 중심이 간 거리(부호 = 방향)", "0.348", "도착 판정 — 목표와 6 mm 안"),
    ("speed", "float64", "m/s", "0", "지금 속도", "0.100", "화면 · 정지 확인"),
    ("sen1_dist · sen2_dist", "float64", "m", "0", "가이드(거리) 센서 1 · 2 — 모재까지 거리", "0.851", "화면"),
    ("position", "Position6D", "m · rad", "0", "x · y · yaw (z · roll · pitch 는 0)", "x: 1.2", "수동 화면"),
    ("lift_h", "float64", "m", "0", "리프트 높이. 0 아래(음수)로도 읽힐 수 있다 — 오류가 아니다", "1.200", "도착 판정 — 목표 ±5 mm"),
    ("lift_state", "string", "-", "\"\"", "STOP · RUNNING · PAUSE · FINISH", "\"FINISH\"", "RUNNING 뒤 FINISH 면 높이를 비교한다"),
    ("battery_pct", "uint8", "%", "255", "잔량. 255 = 모름", "76", "상단 배터리 · 「배터리 최소」 판정(E5001) · ERUT 상태"),
    ("charging", "bool", "-", "false", "충전 중", "false", "상단 배터리 · ERUT 상태"),
    ("estop", "bool", "-", "false", "PLC 비상정지", "false", "E1002"),
    ("obstacle_stop", "bool", "-", "false", "접근 감지로 섰다", "false", "작업 일시정지 · E9305"),
    ("lap_state", "string", "-", "\"IDLE\"", "정렬 진행 — IDLE · RUNNING · PAUSED · DONE · FAILED", "\"DONE\"", "정렬 끝 판정"),
    ("lap_path_m", "float64", "m", "0", "정렬하며 움직인 거리", "0.032", "참고"),
    ("lap_origin_ok", "bool", "-", "false", "QR 에 맞춰 섰다", "true", "DONE 이어도 false 면 실패"),
    ("lap_error", "string", "-", "\"\"", "FAILED 까닭", "\"marker lost\"", "알람 글"),
    ("level_state", "int8", "-", "-1", "수평. AGV 노드가 채우지 않아 늘 -1(모름)", "-1", "0 일 때만 로봇 출발을 막는다"),
    ("standoff_meas", "float64", "m", "-1", "AGV 노드가 채우지 않아 늘 -1(모름)", "-1", "쓰지 않음"),
    ("section", f"{NS}/set_job — SetJob"),
    ("job_id", "string", "-", "-", "주행마다 새 번호 — RCS-<켠 시각>-0001 …", "\"RCS-…-0007\"", ""),
    ("set_dist", "float64", "m", "-", "이번에 차량 중심이 갈 거리. 부호 = 방향. 0 = 제자리에서 고정만", "0.350", "표면 거리 × 배율(6.거리 환산)"),
    ("set_speed", "float64", "m/s", "-", "목표 속도", "0.100", "차량 설정 「차량 주행 속도」"),
    ("standoff", "float64", "m", "-", "모재 목표 거리 — 가이드 센서 ↔ 모재 표면", "0.850", "차량 설정 「모재 목표 거리」"),
    ("radius", "float64", "m", "-", "모재 바깥 반지름", "1.250", "검사 대상 지름 / 2 (ERUT 값 우선)"),
    ("section", f"{NS}/robot_control — RobotControl"),
    ("state", "string", "-", "\"\"", "RUNNING 출발 · 재개 / PAUSE 일시정지(작업 유지) / STOP 정지(작업 유지) / FINISH 작업 끝 — "
     "홀딩 해제 · 아웃트리거 올림 / 빈 글자 = 그대로", "\"RUNNING\"", ""),
    ("reset", "uint8", "-", "0", "1 = 오류 리셋. 원인이 남아 있으면 거절한다", "1", "RCS 알람 리셋 · ERUT reset"),
    ("job_cancel", "uint8", "-", "0", "1 = 등록한 작업을 버린다. STOP 과 함께 보낸다", "1", "RCS 정지 · ERUT abort"),
    ("section", f"{NS}/lift_control — SetMvLift"),
    ("job_id", "string", "-", "-", "명령마다 새 번호", "\"RCS-L0001\"", ""),
    ("set_height", "float64", "m", "-", "목표 높이(맨 아래 0)", "1.200", "구역 높이 · 이동 전 0"),
    ("set_speed", "float64", "m/s", "-", "자동 모드 속도. 수동 모드는 PLC 가 정한다", "0.050", "차량 설정 「리프트 속도」"),
    ("section", f"{NS}/measure_lap — MeasureLap"),
    ("job_id", "string", "-", "-", "정렬마다 새 번호 — ALN-…", "\"ALN-…-0001\"", ""),
    ("mode", "string", "-", "\"\"", "ALIGN 만 쓴다. LAP · 빈 글자는 거절", "\"ALIGN\"", ""),
    ("speed", "float64", "m/s", "-", "정렬 속도 상한. AGV 노드가 0.05 m/s 로 자른다", "0.050", ""),
    ("standoff", "float64", "m", "-", "모재 목표 거리", "0.850", "차량 설정"),
    ("expected_dist", "float64", "m", "-", "ALIGN 은 0", "0", ""),
    ("section", f"{NS}/manual_command — ManualCommand (안 쓰는 필드는 0 / false)"),
    ("cmd_mv_fwd · cmd_mv_rear", "bool", "-", "false", "전진 · 후진", "true", "누르는 동안 200 ms 마다 다시. 0.4 초 끊기면 차량이 선다"),
    ("cmd_trn_left · cmd_trn_right", "bool", "-", "false", "좌회전 · 우회전", "true", "위와 같다"),
    ("cmd_outrg_set", "uint8", "-", "0", "1 해제(올림) · 2 고정(내림) · 0 그대로. 해제는 리프트가 0 mm 이하로 서 있을 때만", "2", "아웃트리거 버튼"),
    ("cmd_mv_lift · lift_height", "uint8 · float64", "- · m", "0", "1 = lift_height 로 이동. 아웃트리거 고정에서만", "1 · 0.8", "수동 리프트"),
    ("cmd_init", "uint8", "-", "0", "1 = PLC 초기화(리프트 초기화). 이것만 따로 보낸다", "1", "코봇 수동 모드에서만 버튼이 켜진다"),
    ("section", f"{NS}/parameters — SetParms"),
    ("body_offset", "float64", "m", "-", "AGV 중심 → 가이드 센서 거리", "0.600", "차량 설정 「가이드 센서 거리」"),
    ("standoff", "float64", "m", "-", "가이드 센서 ↔ 모재 표면 목표 거리", "0.850", "차량 설정 「모재 목표 거리」"),
    ("radius", "float64", "m", "-", "모재 바깥 반지름", "1.250", "검사 대상 지름 / 2"),
    ("section", f"{NS}/reset_odometry — ResetOdometry"),
    ("x · y · yaw", "float64", "m · m · rad", "-", "차량 위치를 이 값으로", "0 · 0 · 0", "수동 화면(yaw 는 ° 로 넣는다)"),
    ("section", "서비스 응답 — 모두 같다"),
    ("success", "bool", "-", "-", "받았으면 true. 일이 끝났다는 뜻이 아니다", "true", "false 면 그 동작 실패"),
    ("message", "string", "-", "-", "거절 까닭(영문)", "\"lift requires PLC HOLD (DM002=2)\"", "알람 글"),
]

# ================================================================= 4. 상태 · 명령
STATE_HEAD = ["state", "DM002", "뜻", "언제"]
STATES = [
    ("STOP", "0", "서 있다", "정지 · 도착 직후 · 초기화 뒤. 등록한 작업은 남아 있을 수 있다"),
    ("RUNNING", "1", "주행 중", "RUNNING 을 받은 뒤 · 정렬 중"),
    ("HOLD", "2", "아웃트리거를 내려 고정했다", "도착 → 가이드 정렬 → 스스로 HOLD. 자동 리프트는 여기서만"),
    ("PAUSE", "4", "일시정지 — 작업을 쥐고 있다", "PAUSE 를 받았거나 PLC 외부 정지"),
    ("ERROR", "8", "오류", "error_code 를 본다. 원인을 없애고 reset"),
    ("INITIALIZE", "16", "PLC 초기화 중", "cmd_init 을 받은 뒤"),
    ("FINISH", "32", "홀딩을 풀고 아웃트리거를 올렸다", "FINISH 를 받은 뒤. 새 작업이나 정렬을 기다린다"),
]
MODES = [
    ("DM001 = 2", "자동", "ERUT · RCS 작업은 모두 이 모드에서"),
    ("DM001 = 0", "코봇 수동 (COBOT Manual)", "아웃트리거 · 리프트 · 리프트 초기화"),
    ("DM001 = 1", "주행 수동 (DRIVE Manual)", "주행만. 아웃트리거가 풀려 있어야 한다"),
    ("DM031 = 0", "외부 정지", "차량 조작반 정지. 자동 주행 명령을 거절하고, 달리던 차량은 작업을 쥔 채 선다"),
]
ACCEPT_HEAD = ["명령", "STOP", "RUNNING", "HOLD", "PAUSE", "ERROR", "FINISH", "그 밖의 조건"]
ACCEPT = [
    ("set_job", "O", "X", "O", "X", "X", "O", "자동 모드 · DM031 = 1 · 끝나지 않은 작업 없음 · 새 job_id"),
    ("RUNNING", "O", "X", "X", "O", "X", "X", "등록한 작업 · 아웃트리거 해제 · 바퀴 정지"),
    ("PAUSE", "O", "O", "O", "O", "O", "X", "작업을 쥔 채 선다"),
    ("STOP", "O", "O", "O", "O", "O", "X", "HOLD 에서 보내면 HOLD 가 풀려 자동 리프트를 받지 않는다. job_cancel = 1 을 함께 보내면 FINISH 에서도 받고 작업을 버린다"),
    ("FINISH", "O", "X", "O", "O", "X", "O", "자동 모드 · 바퀴 정지 · 리프트 멈춤"),
    ("reset", "O", "X", "O", "O", "O", "X", "바퀴 정지 · 원인이 없어졌을 때. 402 는 마커가 다시 보여야 풀린다"),
    ("lift_control (자동)", "X", "X", "O", "X", "X", "X", "아웃트리거 고정"),
    ("measure_lap ALIGN", "O", "X", "X", "X", "X", "O", "자동 모드 · 아웃트리거 해제 · 마커 보임"),
    ("manual_command", "O", "X", "O", "X", "X", "X", "수동 모드. 자동 모드는 cmd_init 만. DM031 은 보지 않는다"),
    ("parameters", "O", "X", "O", "X", "X", "O", "작업 · 정렬 · 리프트 없음"),
    ("reset_odometry", "O", "X", "O", "X", "X", "X", "남은 주행 없음"),
]
TIMES = [
    ("주행", "120 초 + 거리 ÷ 속도 × 1.5", "HOLD 이고 mv_dist 가 목표 ±6 mm. 5 초 동안 거리가 안 늘면 AGV 노드가 103"),
    ("도착 뒤 가이드 정렬", "30 초 (AGV 노드)", "거리 센서 둘로 맞춘다 — DM130 시작 → DM035 끝. 못 맞추면 105"),
    ("아웃트리거 고정 · 해제", "30 초", "고정: 거리 0 작업 → HOLD. 해제: FINISH → state FINISH · hold RELEASE"),
    ("리프트", "180 초", "RUNNING 을 본 뒤 FINISH 이고 높이가 목표 ±5 mm"),
    ("원점 QR 정렬", "차량 설정 「정렬 최대 시간」(처음 값 120 초)", "lap_state DONE · lap_origin_ok. 끝난 뒤 아웃트리거는 고정하지 않는다"),
]

# ================================================================= 5. 작업별 순서
FLOW_HEAD = ["순서", "방향", "무엇", "내용", "다음으로 넘어가는 조건"]
FLOWS = [
    ("section", "A. 원점 정렬 — ERUT calibrate · RCS 「정렬 시작」 (원통 · 곡판 같다. 작업자가 차량을 원점 QR 앞에 미리 세워 둔다)"),
    ("1", "RCS → AGV", "lift_control", "리프트가 0 이 아니면 0 으로", "lift_h 0 ±5 mm"),
    ("2", "RCS 안", "로봇", "로봇을 받침대에 거치한다(이미 받침대 위면 건너뛴다)", "받침대 위(레지스터 360 = 2)"),
    ("3", "RCS → AGV", "robot_control", "FINISH — 아웃트리거를 올린다", "state FINISH · hold RELEASE"),
    ("4", "RCS → AGV", "measure_lap", "mode ALIGN", "lap_state DONE · lap_origin_ok true"),
    ("5", "RCS 안", "원점", "지금 자리를 x = 0 으로 둔다. 아웃트리거는 고정하지 않는다 — 고정은 구역에 선 뒤에 한다", "원점이 잡혔다"),
    ("일시정지", "RCS → AGV", "robot_control", "PAUSE → 재개 RUNNING", "재개 때 마커가 보여야 한다"),
    ("section", "B. 구역 이동과 검사 — ERUT start"),
    ("1", "RCS → AGV", "lift_control", "리프트가 0 이 아니면 0 으로", "lift_h 0 ±5 mm"),
    ("2", "RCS 안", "로봇", "받침대 위인지 확인한다. 아니면 거치한다", "360 = 2"),
    ("3", "RCS → AGV", "robot_control", "FINISH — 아웃트리거를 올린다", "state FINISH · hold RELEASE"),
    ("4", "RCS → AGV", "set_job", "set_dist = 표면 거리 × 배율", "success"),
    ("5", "RCS → AGV", "robot_control", "RUNNING", "state RUNNING"),
    ("6", "AGV 안", "도착", "STOP → 거리 센서 둘로 정렬(DM130 → DM035) → 아웃트리거를 내리고 HOLD", "state HOLD · hold SET"),
    ("7", "RCS 안", "로봇", "세이프가드가 풀린 것을 확인하고 받침대에서 홈으로 되돌린다", "홈 플래그(276) = 1"),
    ("8", "RCS → AGV", "lift_control", "구역 높이로. 로봇이 홈일 때만 움직인다", "lift_state FINISH · 목표 ±5 mm"),
    ("9", "RCS 안", "로봇", "3점 측정 뒤 스캔하고 홈으로 돌아온다", "로봇 완료(290 = 5 · 295 = 1)"),
    ("같은 자리", "-", "-", "다음 구역의 차량 자리가 같으면 1 ~ 6 을 건너뛴다. 로봇이 이미 홈이면 8 부터 한다", "-"),
    ("section", "C. 마무리 — ERUT initialize"),
    ("1", "RCS 안", "아웃트리거 확인", "고정돼 있지 않으면 거리 0 작업으로 고정한다", "hold SET"),
    ("2", "RCS 안", "로봇", "홈으로", "홈 플래그(276) = 1"),
    ("3", "RCS → AGV", "lift_control", "리프트 0. 음수로 서 있어도 0 으로 맞춘다", "lift_h 0 근처에서 정지"),
    ("4", "RCS 안", "로봇", "받침대에 거치", "360 = 2"),
    ("5", "RCS → AGV", "robot_control", "FINISH — 아웃트리거를 올린다", "state FINISH · hold RELEASE"),
    ("6", "RCS 안", "원점", "원점을 비운다 — 다음 작업은 calibrate 부터", "-"),
    ("section", "D. 일시정지 · 정지"),
    ("일시정지", "RCS → AGV", "robot_control", "주행 중이면 PAUSE. 작업을 쥔 채 선다", "state PAUSE → 재개 RUNNING 으로 남은 거리를 간다"),
    ("일시정지", "PLC", "주행용 컨트롤러 빨간 버튼", "PLC 가 차량을 세운다", "ERUT · RCS 재개로 이어 간다"),
    ("정지", "RCS → AGV", "robot_control", "STOP + job_cancel = 1 — 작업을 버린다", "주행 중에 섰으면 원점을 잃는다(E1003)"),
    ("section", "E. 수동 — RCS 수동 제어 화면. 자동 모드에서는 버튼이 잠긴다"),
    ("주행", "RCS → AGV", "manual_command", "누르는 동안 200 ms 마다 보낸다", "떼면 모두 0 / false"),
    ("아웃트리거", "RCS → AGV", "manual_command", "cmd_outrg_set 2 고정 · 1 해제", "hold"),
    ("리프트", "RCS → AGV", "manual_command", "cmd_mv_lift = 1 · lift_height", "lift_state FINISH"),
    ("리프트 초기화", "RCS → AGV", "manual_command", "cmd_init = 1 — 코봇 수동 모드에서만", "state INITIALIZE → STOP"),
    ("section", "F. 오류 · 비상정지 · 끊김"),
    ("차량 오류", "AGV → RCS", "robot_status", "error_code ≠ 0 · state ERROR", "작업 중이면 E2001 로 작업을 세운다. 쉬는 중이면 알람 목록에만"),
    ("리셋", "RCS → AGV", "robot_control", "reset = 1 — RCS 알람 리셋 · ERUT reset", "원인이 없어졌으면 error_code 0"),
    ("비상정지", "AGV → RCS", "robot_status.estop", "비상정지 버튼(HMI 1 · 차체 2)", "E1002 — 로봇 · 차량 · 작업을 모두 세운다"),
    ("접근 감지", "AGV → RCS", "robot_status.obstacle_stop", "장애물로 섰다", "작업을 일시정지하고 E9305. 재개는 사람이"),
    ("PLC 끊김", "AGV → RCS", "robot_status", "error_code 701", "PLC 가 다시 붙은 뒤 reset 해야 풀린다"),
    ("차량 노드 끊김", "RCS 안", "robot_status 없음", "2 초 넘게 상태가 없다", "작업 중 15 초를 넘기면 E9311 로 작업을 세운다"),
    ("section", "G. 로봇 세이프가드 — PLC 와 로봇 컨트롤러가 직접 잇는다(RCS 를 거치지 않는다)"),
    ("정지", "PLC → 로봇", "CI0 · CI1 (B접점)", "아웃트리거가 풀려 있거나 비상정지면 끊는다", "로봇이 선다"),
    ("재설정", "PLC → 로봇", "CI4 · CI5", "아웃트리거가 고정되면 재설정한다", "로봇 정상(NORMAL)"),
    ("요청", "RCS → 로봇 → PLC", "로봇 출력 DO4", "아웃트리거가 고정될 때마다 RCS 가 켜고, 로봇이 정상이 되면 끈다", "정상이 된 뒤에만 로봇을 출발시킨다"),
]

# ================================================================= 6. 거리 환산
DISTANCE = [
    ("식", "차량 주행 거리 = 모재 표면 거리 × 배율"),
    ("배율", "( √(R² − (G / 2)²) + D + B ) ÷ R"),
    ("R", "모재 바깥 반지름 — 검사 대상 지름 / 2. ERUT geometry 가 오면 그 값을 쓴다"),
    ("G", "거리 센서 간격 — 거리 센서 두 개 사이 (차량 설정, 처음 값 806 mm)"),
    ("D", "모재 목표 거리 — 가이드 센서 ↔ 모재 표면 (차량 설정, 처음 값 850 mm)"),
    ("B", "가이드 센서 거리 — AGV 중심 → 가이드 센서 (차량 설정, 처음 값 600 mm)"),
    ("왜 G 가 드나", "둥근 모재에서는 센서 둘이 맨 앞이 아니라 옆을 잰다. 두 센서가 D 를 가리킬 때 차량은 그만큼 더 붙어 있다"),
    ("AGV 노드", "받은 거리만큼 차량 중심을 움직인다. 구역 · 격자는 모른다 — RCS 가 환산해서 보낸다"),
]
EXAMPLE_DIAMETERS = (2000, 2500, 3000, 4000, 5000)

# ================================================================= 7. PLC 주소
DM_NOTES = {
    0: "바뀌지 않은 채 3 초가 지나면 701", 1: "0 코봇 수동 · 1 주행 수동 · 2 자동", 2: "4.상태 · 명령 의 state",
    4: "8.오류 번호 의 error_code", 25: "1 고정 · 0 해제", 26: "음수로도 읽힌다", 30: "1 = 눌림",
    31: "1 자동 운전 대기 · 0 외부 정지", 33: "lift_state 의 원천", 35: "도착 뒤 정렬 · ALIGN 의 끝",
    50: "bit 0 정지 · bit 1 감속", 51: "bit 0 정지 · bit 1 감속", 52: "sen1_dist", 53: "sen2_dist", 60: "battery_pct",
    62: "charging", 103: "0 STOP · 1 RUN · 2 HOLD · 4 PAUSE · 16 INITIALIZE · 32 FINISH", 104: "PLC 의 OK 응답을 기다린다",
    108: "lift_control · 수동 리프트", 110: "standoff(모재 목표 거리)", 111: "radius", 112: "자동 리프트 속도",
    124: "완료하면 PLC 가 0 으로", 126: "cmd_outrg_set = 2", 127: "cmd_outrg_set = 1", 130: "PLC 가 0 으로 지운다",
}

# ================================================================= 8. 오류 번호
ERROR_HEAD = ["번호", "이름", "뜻", "내는 곳", "풀기"]
CAUSE, RST = "원인을 없앤 뒤 리셋", "리셋"
ERRORS = [
    ("101", "DRIVE_MOTOR_FAULT", "주행 모터 · 드라이버 알람", "PLC", CAUSE),
    ("102", "DRIVE_ENCODER_FAULT", "바퀴 거리 · 속도 값 이상", "AGV 노드 · PLC", CAUSE),
    ("103", "DRIVE_TARGET_NOT_REACHED", "출발했는데 5 초 동안 거리가 늘지 않았다", "AGV 노드 · PLC", RST),
    ("104", "STANDOFF_LOST", "모재와의 거리를 못 지켰다", "PLC", RST),
    ("105", "ALIGN_FAILED", "도착 뒤 거리 센서 정렬을 30 초 안에 못 맞췄다", "AGV 노드 · PLC", RST),
    ("201", "LIFT_MOTOR_FAULT", "리프트 모터 · 드라이버 알람", "PLC", CAUSE),
    ("202", "LIFT_LIMIT", "리프트 상한 · 하한", "PLC", CAUSE),
    ("203", "LIFT_POSITION_ERROR", "리프트 높이 값 이상 · 목표와 다름", "AGV 노드 · PLC", RST),
    ("204", "LIFT_BRAKE_FAULT", "리프트 브레이크 이상", "PLC", CAUSE),
    ("301", "OUTRIGGER_SET_FAILED", "아웃트리거 고정 실패", "PLC", RST),
    ("302", "OUTRIGGER_RELEASE_FAILED", "아웃트리거 해제 실패", "PLC", RST),
    ("303", "LEVEL_FAILED", "수평 맞추기 실패", "PLC", RST),
    ("304", "OUTRIGGER_LOST", "고정 중에 접지가 풀렸다", "PLC", CAUSE),
    ("401", "DISTANCE_SENSOR_FAULT", "거리 센서 이상", "PLC", CAUSE),
    ("402", "QR_NOT_FOUND", "정렬 중 마커(QR)가 보이지 않는다", "AGV 노드", "마커가 보이는 상태에서 리셋 · 또는 작업 취소"),
    ("403", "IMU_FAULT", "기울기 센서 이상", "PLC", CAUSE),
    ("501", "BATTERY_CRITICAL", "배터리 위험 수준. RCS 「배터리 최소」(E5001)와는 다른 PLC 기준", "PLC", "충전한 뒤 리셋"),
    ("502", "CHARGER_FAULT", "충전 이상", "PLC", CAUSE),
    ("601", "SAFETY_SCANNER_FAULT", "안전 스캐너 고장", "PLC", CAUSE),
    ("602", "SAFETY_CIRCUIT_FAULT", "안전 회로 이상", "PLC", CAUSE),
    ("701", "PLC_COMM_LOST", "PLC 통신 끊김 · 생존 신호 3 초 멈춤", "AGV 노드", "PLC 가 다시 붙은 뒤 리셋"),
    ("702", "DRIVER_COMM_LOST", "모터 드라이버 통신 끊김", "PLC", CAUSE),
    ("703", "CAMERA_VIDEO_LOST", "마커 카메라 영상이 끊겼다", "AGV 노드",
     "카메라 확인 뒤 리셋. RCS 가 노드를 띄운 직후 60 초 안이면 RCS 가 스스로 리셋한다"),
    ("901", "NODE_INTERNAL", "AGV 노드 내부 오류", "AGV 노드", "리셋 · 안 되면 노드 다시 시작"),
]

# ================================================================= 9. 확인 명령
CMD_HEAD = ["무엇을", "명령", "이렇게 나오면 맞다"]
_CALL = "ros2 service call"
COMMANDS = [
    ("section", "보기 — 차량을 움직이지 않는다"),
    ("노드 · 이름", "ros2 node info /QUAD_STEER_AGV_CONTROLLER", "2.목록 의 이름이 모두 보인다"),
    ("상태", f"ros2 topic echo {NS}/robot_status --once", "state · hold · lift_h 가 실제와 같다"),
    ("주기", f"ros2 topic hz {NS}/robot_status", "10 Hz 쯤"),
    ("PLC 모드", "ros2 topic echo /diagnostics --once", "mode · state · auto_ready"),
    ("section", "움직인다 — 모의기에서만 한다. 실제 차량에서는 RCS 화면을 쓴다"),
    ("모의기 띄우기", "ros2 launch vehicle_sim vehicle_sim.launch.py", "창이 뜨고 robot_status 가 나온다"),
    ("주행 등록", f"{_CALL} {NS}/set_job vehicle_interfaces/srv/SetJob "
     "\"{job_id: T-1, set_dist: 0.3, set_speed: 0.1, standoff: 0.85, radius: 1.25}\"", "success=True"),
    ("출발", f"{_CALL} {NS}/robot_control vehicle_interfaces/srv/RobotControl \"{{state: RUNNING}}\"", "RUNNING → HOLD · hold SET"),
    ("리프트", f"{_CALL} {NS}/lift_control vehicle_interfaces/srv/SetMvLift "
     "\"{job_id: L-1, set_height: 0.5, set_speed: 0.05}\"", "lift_state RUNNING → FINISH"),
    ("작업 끝", f"{_CALL} {NS}/robot_control vehicle_interfaces/srv/RobotControl \"{{state: FINISH}}\"",
     "리프트를 0 으로 내린 뒤. state FINISH · hold RELEASE"),
    ("QR 정렬", f"{_CALL} {NS}/measure_lap vehicle_interfaces/srv/MeasureLap "
     "\"{job_id: A-1, mode: ALIGN, speed: 0.05, standoff: 0.85, expected_dist: 0.0}\"", "lap_state RUNNING → DONE"),
    ("리셋", f"{_CALL} {NS}/robot_control vehicle_interfaces/srv/RobotControl \"{{reset: 1}}\"", "error_code 0"),
    ("모의기 오류 넣기", "ros2 param set /vehicle_sim fault_code 304", "error_code 304 · state ERROR. 0 으로 돌린 뒤 리셋"),
]


# ================================================================= 쓰기
def _units(text: str) -> float:
    """글자 너비(엑셀 칸 너비 단위). 한글 · 기호는 넓다."""
    return sum(1.75 if ord(ch) > 0x2E80 else (1.3 if ord(ch) > 0x2000 else 0.95) for ch in text)


def _setup(ws, title, note, widths, first_col=1):
    for col, width in enumerate(widths, start=1):
        ws.column_dimensions[get_column_letter(col)].width = width
    ws.cell(row=1, column=first_col, value=title).font = TITLE_FONT
    c = ws.cell(row=2, column=first_col, value=note)
    c.font, c.alignment = NOTE_FONT, LEFT
    ws.merge_cells(start_row=2, start_column=first_col, end_row=2, end_column=len(widths))
    ws.sheet_view.zoomScale = 90
    ws.sheet_view.showGridLines = False
    # 인쇄 · PDF — 가로, 폭을 한 장에 맞춘다
    ws.page_setup.orientation = "landscape"
    ws.page_setup.paperSize = ws.PAPERSIZE_A4
    ws.sheet_properties.pageSetUpPr.fitToPage = True
    ws.page_setup.fitToWidth = 1
    ws.page_setup.fitToHeight = 0


def _header(ws, r, headers, first_col=1, groups=None):
    groups = groups or [(first_col + i, first_col + i) for i in range(len(headers))]
    for head, (c1, c2) in zip(headers, groups):
        for col in range(c1, c2 + 1):
            c = ws.cell(row=r, column=col)
            c.fill, c.border = HEAD_FILL, BORDER
        c = ws.cell(row=r, column=c1, value=head)
        c.font, c.alignment = HEAD_FONT, CENTER
        if c2 > c1:
            ws.merge_cells(start_row=r, start_column=c1, end_row=r, end_column=c2)
    ws.row_dimensions[r].height = 22
    return r + 1


def _band(ws, r, text, c1, c2, kind):
    """구역 제목(section) · 작은 제목(sub) · 메모(note) — 가로로 합친 한 줄."""
    for col in range(c1, c2 + 1):
        c = ws.cell(row=r, column=col)
        c.border = BORDER
        if kind == "section":
            c.fill = SECT_FILL
        elif kind == "sub":
            c.fill = SUB_FILL
    c = ws.cell(row=r, column=c1, value=text)
    c.font = {"section": SECT_FONT, "sub": BOLD_BODY, "note": NOTE_FONT}[kind]
    c.alignment = LEFT
    ws.merge_cells(start_row=r, start_column=c1, end_row=r, end_column=c2)


def _table(ws, r, data, ncols, first_col=1, groups=None, code=(), center=(), bold=(), fills=None):
    """data 를 쓴다. 튜플의 i 번째 값 → groups[i] 칸(합침). code · center · bold 는 값 번호(0 부터)."""
    groups = groups or [(first_col + i, first_col + i) for i in range(ncols)]
    last = groups[-1][1]
    for item in data:
        if item and item[0] in ("section", "sub", "note"):
            _band(ws, r, item[1], first_col, last, item[0])
            r += 1
            continue
        fill = fills(item) if fills else None
        for i, (value, (c1, c2)) in enumerate(zip(item, groups)):
            for col in range(c1, c2 + 1):
                c = ws.cell(row=r, column=col)
                c.border = BORDER
                if fill:
                    c.fill = fill
            c = ws.cell(row=r, column=c1, value=value if value != "" else None)
            c.font = CODE_FONT if i in code else (BOLD_BODY if i in bold else BODY_FONT)
            c.alignment = CENTER if i in center else LEFT
            if c2 > c1:
                ws.merge_cells(start_row=r, start_column=c1, end_row=r, end_column=c2)
        r += 1
    return r


def _fit(ws, widths, start=3, skip=()):
    """줄바꿈된 글이 잘리지 않게 줄 높이를 글 길이로 맞춘다(가로로 합친 칸은 합친 너비로)."""
    spans = {}
    for rng in ws.merged_cells.ranges:
        if rng.min_row == rng.max_row:
            spans[(rng.min_row, rng.min_col)] = sum(widths[rng.min_col - 1:rng.max_col])
    for r in range(start, ws.max_row + 1):
        if r in skip:
            continue
        lines = 1
        for col in range(1, len(widths) + 1):
            text = ws.cell(row=r, column=col).value
            if not isinstance(text, str) or not text:
                continue
            room = max(spans.get((r, col), widths[col - 1]) - 1.5, 3)
            lines = max(lines, sum(max(1, -(-int(_units(part)) // int(room))) for part in text.split("\n")))
        ws.row_dimensions[r].height = max(20, 13 * lines + 7)


def _sheet_overview(wb):
    widths = [8, 34, 76]
    ws = wb.create_sheet("1.한눈에")
    _setup(ws, f"RCS ↔ AGV 노드 인터페이스 ({DATE})",
           "RCS 가 AGV 노드에 명령하고, AGV 노드가 PLC 를 움직인다. ◀ AGV → RCS · ▶ RCS → AGV", widths)
    r = _header(ws, 4, ["방향", "이름", "무엇"])
    for item in DIAGRAM:
        if item[0] == "sub":
            _band(ws, r, item[1], 1, 3, "section")
        else:
            _table(ws, r, [item[1:]], 3, code=(1,), center=(0,),
                   fills=lambda _i, k=item[0]: TOPIC_FILL if k == "topic" else SERVICE_FILL)
        r += 1
    r += 1
    _band(ws, r, "접속 · 공통", 1, 3, "section")
    _table(ws, r + 1, SETUP, 2, groups=[(1, 1), (2, 3)], center=(0,), bold=(0,))
    ws.column_dimensions["A"].width = widths[0] = 14
    _fit(ws, widths, start=5)


def _sheet_list(wb):
    widths = [6, 8, 28, 38, 26, 48, 58]
    ws = wb.create_sheet("2.목록")
    _setup(ws, "토픽 · 서비스 목록", "모든 서비스는 바로 「받음 / 거절」만 답한다. 끝났는지는 robot_status 로 본다.", widths)
    r = _header(ws, 4, LIST_HEAD)
    _table(ws, r, LIST, len(widths), code=(2, 3), center=(0, 1),
           fills=lambda item: TOPIC_FILL if item[1] == "토픽" else SERVICE_FILL)
    ws.freeze_panes = "A5"
    _fit(ws, widths, start=5)


def _sheet_fields(wb):
    widths = [27, 16, 12, 9, 62, 20, 42]
    ws = wb.create_sheet("3.필드")
    _setup(ws, "메시지 · 서비스 필드", "타입은 vehicle_interfaces 그대로(10.원문). header 는 모두 표준이라 뺐다.", widths)
    r = _header(ws, 4, FIELD_HEAD)
    _table(ws, r, FIELDS, len(widths), code=(0, 1, 3, 5), center=(2, 3))
    ws.freeze_panes = "A5"
    _fit(ws, widths, start=5)


def _sheet_values(wb):
    widths = [24, 11, 11, 11, 11, 11, 11, 62]
    n = len(widths)
    ws = wb.create_sheet("4.상태·명령")
    _setup(ws, "상태 값과 받는 명령", "O 받는다 · X 거절한다(success = false 와 까닭).", widths)
    r = 4
    _band(ws, r, "1) robot_status.state", 1, n, "section")
    groups = [(1, 1), (2, 2), (3, 5), (6, 8)]
    r = _header(ws, r + 1, STATE_HEAD, groups=groups)
    r = _table(ws, r, STATES, 4, groups=groups, code=(0, 1), center=(0, 1)) + 1
    _band(ws, r, "2) 차량 모드 — PLC 가 정한다. RCS 는 바꾸지 못한다", 1, n, "section")
    groups = [(1, 1), (2, 4), (5, 8)]
    r = _header(ws, r + 1, ["PLC 값", "이름", "할 수 있는 것"], groups=groups)
    r = _table(ws, r, MODES, 3, groups=groups, code=(0,), center=(0,)) + 1
    _band(ws, r, "3) 상태별로 받는 명령", 1, n, "section")
    r = first = _header(ws, r + 1, ACCEPT_HEAD)
    r = _table(ws, r, ACCEPT, n, code=(0,), center=range(1, 7))
    for rr in range(first, r):
        for col in range(2, 8):
            c = ws.cell(row=rr, column=col)
            c.font = OK_FONT if c.value == "O" else NO_FONT
    r += 1
    _band(ws, r, "4) 끝 판정과 제한 시간 (RCS)", 1, n, "section")
    groups = [(1, 1), (2, 5), (6, 8)]
    r = _header(ws, r + 1, ["동작", "제한", "끝 판정"], groups=groups)
    _table(ws, r, TIMES, 3, groups=groups, bold=(0,))
    _fit(ws, widths, start=4)


def _sheet_flows(wb):
    widths = [14, 18, 28, 62, 58]
    ws = wb.create_sheet("5.작업별 순서")
    _setup(ws, "작업별로 주고받는 순서", "위에서 아래로. 다음 조건이 맞아야 넘어간다.", widths)
    r = _header(ws, 4, FLOW_HEAD)
    _table(ws, r, FLOWS, len(widths), code=(2,), center=(0, 1), bold=(0,))
    ws.freeze_panes = "A5"
    _fit(ws, widths, start=5)


def _sheet_distance(wb):
    widths = [24, 26, 26, 50]
    ws = wb.create_sheet("6.거리 환산")
    _setup(ws, "모재 표면 거리 → 차량 주행 거리",
           "차량은 모재 바깥을 돌므로 표면에서 1 m 옮기려면 그보다 더 달려야 한다. RCS 가 셈해서 set_dist 로 보낸다.", widths)
    r = _table(ws, 4, DISTANCE, 2, groups=[(1, 1), (2, 4)], center=(0,), bold=(0,)) + 1
    _band(ws, r, "처음 값(G 806 · D 850 · B 600 mm)으로 셈한 예 — 노란 칸을 바꾸면 다시 셈한다", 1, 4, "section")
    yellow = PatternFill("solid", fgColor="FFFFF2CC")
    r += 1
    refs = {}
    for name, value in (("G", 806), ("D", 850), ("B", 600)):
        _table(ws, r, [(f"{name} [mm]", value)], 2, center=(0, 1), bold=(0,), fills=lambda _i: yellow)
        refs[name] = f"$B${r}"
        r += 1
    r = _header(ws, r + 1, ["모재 지름 [mm]", "배율", "표면 350 mm 의 주행 [mm]"])
    for dia in EXAMPLE_DIAMETERS:
        ratio = f"=(SQRT((A{r}/2)^2-({refs['G']}/2)^2)+{refs['D']}+{refs['B']})/(A{r}/2)"
        _table(ws, r, [(dia, ratio, f"=350*B{r}")], 3, center=(0, 1, 2), fills=lambda _i: None)
        ws.cell(row=r, column=1).fill = yellow
        ws.cell(row=r, column=2).number_format = "0.0000"
        ws.cell(row=r, column=3).number_format = "0.0"
        r += 1
    _fit(ws, widths, start=4)


def _sheet_plc(wb):
    labels = runpy.run_path(str(DM_LABELS))["LABELS"]
    widths = [10, 62, 62]
    ws = wb.create_sheet("7.PLC 주소")
    _setup(ws, "AGV 노드 ↔ PLC 주소 (DM)",
           "이름은 AGV 노드의 dm_labels.py 그대로다. 두 칸짜리(_L · _H)는 32 비트 값이다. PLC 프로그램은 PLC 담당이 고친다.", widths)
    r = _header(ws, 4, ["DM", "이름 (타입 · 단위)", "뜻 · 쓰는 곳"])
    for title, keys in (("PLC → AGV 노드 (읽기)", [k for k in sorted(labels) if k < 100]),
                        ("AGV 노드 → PLC (쓰기)", [k for k in sorted(labels) if k >= 100])):
        _band(ws, r, title, 1, 3, "section")
        r = _table(ws, r + 1, [(f"DM{k:03d}", labels[k], DM_NOTES.get(k, "")) for k in keys], 3, code=(0,), center=(0,))
    ws.freeze_panes = "A5"
    _fit(ws, widths, start=5)


def _sheet_errors(wb):
    widths = [8, 30, 62, 18, 58]
    ws = wb.create_sheet("8.오류 번호")
    _setup(ws, "차량 오류 번호 — robot_status.error_code",
           "작업 중이면 RCS 알람 · ERUT 모두 E2001 이고, 이 번호와 이름을 글에 싣는다. 리셋 전까지 남는다.", widths)
    r = _header(ws, 4, ERROR_HEAD)
    _table(ws, r, ERRORS, len(widths), code=(0, 1), center=(0, 3))
    ws.freeze_panes = "A5"
    _fit(ws, widths, start=5)


def _sheet_commands(wb):
    widths = [20, 100, 48]
    ws = wb.create_sheet("9.확인 명령")
    _setup(ws, "ros2 명령으로 확인하기", "터미널에서 source /opt/ros/humble/setup.bash 와 source install/setup.bash 를 먼저 한다.", widths)
    r = _header(ws, 4, CMD_HEAD)
    _table(ws, r, COMMANDS, len(widths), code=(1,), bold=(0,))
    _fit(ws, widths, start=5)


def _sheet_source(wb):
    widths = [3, 120]
    ws = wb.create_sheet("10.원문")
    _setup(ws, "vehicle_interfaces 원문", "src/agv_controller/vehicle_interfaces 의 파일을 그대로 넣었다. 주석은 처음 만들 때 것이라 "
           "3.필드 와 다르면 3.필드 가 맞다.", widths)
    r = 4
    files = sorted((IFACE / "msg").glob("*.msg"), reverse=True) + sorted((IFACE / "srv").glob("*.srv"))
    for path in files:
        _band(ws, r, f"{path.parent.name}/{path.name}", 1, 2, "section")
        r += 1
        for line in path.read_text(encoding="utf-8").expandtabs(4).splitlines():
            c = ws.cell(row=r, column=2, value=line or None)
            c.font = CODE_FONT if not line.lstrip().startswith("#") else Font(name="Consolas", size=9, color="FF6A8759")
            c.alignment = Alignment(vertical="center", horizontal="left")
            r += 1
        r += 1


def main() -> None:
    wb = Workbook()
    wb.remove(wb.active)
    for build in (_sheet_overview, _sheet_list, _sheet_fields, _sheet_values, _sheet_flows, _sheet_distance, _sheet_plc,
                  _sheet_errors, _sheet_commands, _sheet_source):
        build(wb)
    OUT.parent.mkdir(parents=True, exist_ok=True)
    wb.save(OUT)
    print(f"만들었습니다: {OUT.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
