"""Elite 협동로봇(CS612) <-> RCS 모드버스 인터페이스 표를 만든다.

모드버스만 정리한다(29999 대시보드·30001 스크립트는 여기 넣지 않는다).

  1. 전송속도     로봇 쪽 / 브리지 쪽 주기·지연·실시간 적합성
  2. 로봇 레지스터 Elite 주소별 표
  3. 브리지 레지스터 브리지가 TPAC 에 내주는 자리 (좌표 · 상태 · 동기 신호)

출처: src/elite_robot_controller/config/modbus_registers.json,
      robot_task/dusan_task_v7/scripts/*.script,
      operator-ui/.../services/tpac_bridge/{bridge_core,robot_map}.py

실행:  python3 tools/build_modbus_interface_xlsx.py
"""

from pathlib import Path

from openpyxl import Workbook
from openpyxl.styles import Alignment, Border, Font, PatternFill, Side
from openpyxl.utils import get_column_letter

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "docs" / "3S-Elite_Modbus_인터페이스.xlsx"

FONT = "맑은 고딕"
HEAD_FILL = PatternFill("solid", fgColor="FF2F5496")
SECT_FILL = PatternFill("solid", fgColor="FFD6E4F0")
NEW_FILL = PatternFill("solid", fgColor="FFFFF2CC")      # 새로 만든 주소
HEAD_FONT = Font(name=FONT, size=10, bold=True, color="FFFFFFFF")
SECT_FONT = Font(name=FONT, size=10, bold=True, color="FF1F3864")
BODY_FONT = Font(name=FONT, size=9)
BOLD_BODY = Font(name=FONT, size=9, bold=True)
TITLE_FONT = Font(name=FONT, size=13, bold=True, color="FF1F3864")
NOTE_FONT = Font(name=FONT, size=9, color="FF595959")
EDGE = Side(style="thin", color="FFBFBFBF")
BORDER = Border(left=EDGE, right=EDGE, top=EDGE, bottom=EDGE)
LEFT = Alignment(wrap_text=True, vertical="center", horizontal="left")
CENTER = Alignment(wrap_text=True, vertical="center", horizontal="center")


def sheet(wb, name, title, note, headers, widths):
    ws = wb.create_sheet(name)
    ws.cell(row=1, column=1, value=title).font = TITLE_FONT
    cell = ws.cell(row=2, column=1, value=note)
    cell.font, cell.alignment = NOTE_FONT, LEFT
    ws.merge_cells(start_row=2, start_column=1, end_row=2, end_column=len(headers))
    ws.row_dimensions[2].height = 28
    for col, (head, width) in enumerate(zip(headers, widths), start=1):
        c = ws.cell(row=4, column=col, value=head)
        c.font, c.fill, c.alignment, c.border = HEAD_FONT, HEAD_FILL, CENTER, BORDER
        ws.column_dimensions[get_column_letter(col)].width = width
    ws.row_dimensions[4].height = 26
    ws.freeze_panes = ws.cell(row=5, column=1)
    return ws


def rows(ws, data, ncols, start=5, left_from=3):
    """("section", 제목) / ("fill", 색, 값들...) / (값들...)"""
    r = start
    for item in data:
        fill = None
        if item and item[0] == "section":
            for col in range(1, ncols + 1):
                c = ws.cell(row=r, column=col)
                c.fill, c.border = SECT_FILL, BORDER
            c = ws.cell(row=r, column=1, value=item[1])
            c.font, c.alignment = SECT_FONT, LEFT
            ws.merge_cells(start_row=r, start_column=1, end_row=r, end_column=ncols)
            ws.row_dimensions[r].height = 20
            r += 1
            continue
        if item and item[0] == "fill":
            fill, item = item[1], item[2:]
        for col in range(1, ncols + 1):
            c = ws.cell(row=r, column=col,
                        value=item[col - 1] if col - 1 < len(item) else None)
            c.font, c.border = BODY_FONT, BORDER
            c.alignment = LEFT if col >= left_from else CENTER
            if fill is not None:
                c.fill = fill
        ws.row_dimensions[r].height = 22
        r += 1
    return r


def merge_first(ws, groups, start=5):
    """첫 칸을 그룹 단위로 병합한다(참고 이미지의 Robot Brand 칸처럼)."""
    r = start
    for label, count in groups:
        ws.merge_cells(start_row=r, start_column=1, end_row=r + count - 1, end_column=1)
        c = ws.cell(row=r, column=1, value=label)
        c.font, c.alignment, c.border = BOLD_BODY, CENTER, BORDER
        r += count


# ================================================================= 1. 전송속도
SPEED_GROUPS = [("Elite CS612 (로봇)", 3), ("RCS 브리지", 2)]
SPEED = [
    (None, "Modbus TCP — RCS 로봇 제어 노드가 읽기/쓰기", "10 Hz (100 ms 주기)",
     "≤ 100 ms (폴링 주기)", "상태 감시·설정에 적합 / 실시간 제어에는 부적합"),
    (None, "Modbus TCP — RCS 브리지가 읽기", "10 Hz (기본 100 ms, 화면에서 조정)",
     "≤ 100 ms", "TPAC 좌표 공급에 적합"),
    (None, "로봇 태스크가 자기 레지스터에 쓰기", "제어주기마다 (약 125 Hz)",
     "-", "좌표·상태 갱신의 원천"),
    (None, "Modbus TCP 서버 — TPAC 이 읽어 감", "TPAC 이 요청하는 주기",
     "요청당 수 ms", "요청 즉시 응답 (FC3 · FC4 모두)"),
    (None, "내주는 값의 신선도", "10 Hz (로봇 폴링 주기)",
     "≤ 100 ms + TPAC 요청 간격", "C-scan 좌표로 충분"),
]

# ============================================================ 2. 로봇 레지스터
REGISTERS = [
    ("section", "컨트롤러 기본 제공 — 로봇이 스스로 채운다"),
    ("0", "표준 디지털 입력 DI0 ~ DI15", "R", "비트", ""),
    ("1", "설정 입력 CI0 ~ CI7 · 툴 입력", "R", "비트",
     "bit 0~7 = CI0~CI7, bit 8~11 = 툴 입력 T0~T3. CI0·CI1 = 세이프가드 정지(B접점, 꺼짐 = 정지), CI4·CI5 = 재설정. "
     "T0 = 5축 밀착, T1 = 8축 밀착, T2 = 리미트"),
    ("2", "표준 디지털 출력 DO0 ~ DO15", "R/W", "비트",
     "DO4 = PLC 에 세이프가드 재설정 요청. 아웃트리거가 고정될 때마다 RCS 가 켜고 로봇이 정상이 되면 끈다"),
    ("17", "로봇 속도 비율", "R", "%", "2 ~ 100"),
    ("63 ~ 65", "컨트롤러 버전", "R", "-", "major / minor / bugfix"),
    ("66", "robot_mode", "R", "코드", "3 POWER_OFF / 4 POWER_ON / 5 IDLE / 7 RUNNING"),
    ("67 / 68 / 69", "전원 / 보호 정지 / 비상 정지", "R", "0 · 1", "1 = 켜짐 · 정지 중"),
    ("70", "감속 모드", "R", "0 · 1", "1 = 안전 감속 구간"),
    ("71", "제어 방식", "R", "코드", "0 원격 미개방 / 1 로컬 / 2 원격"),
    ("72", "운전 모드", "R", "코드", "-1 없음 / 0 자동 / 1 수동"),
    ("73 ~ 78", "관절 각도", "R", "mRad", "Base · Shoulder · Elbow · Wrist1 · 2 · 3"),
    ("84 ~ 89", "관절 속도", "R", "mRad/s", ""),
    ("95 ~ 100", "관절 전류", "R", "mA", ""),
    ("105 ~ 110", "관절 온도", "R", "℃", ""),
    ("384 ~ 389", "TCP pose (베이스 기준)", "R", "0.1 mm / mRad", "실제 TCP. 태스크가 안 돌아도 갱신된다"),
    ("400 ~ 405", "TCP 속도", "R", "mm/s · mRad/s", "환산 없이 실제 단위"),
    ("500", "태스크 상태", "R", "코드", "1 실행 중 / 2 일시 중지 / 3 중지됨"),

    ("section", "RCS → 로봇 — 작업 지시·설정 (태스크가 읽는다)"),
    ("256 / 257", "호 길이 / 격자 높이", "W", "mm", "로봇이 실제로 지나는 호 길이(현 아님)"),
    ("258 / 259", "스캐너 세로 커버 / 격자간 겹침", "W", "0.1 mm / mm", ""),
    ("260 / 261", "바깥 반지름 (나머지 / m 자리)", "W", "0.1 mm / m",
     "반지름 = 261 x 1000 + 260 x 0.1 mm — 검사 대상 바깥 지름 / 2, 260 은 0~9999. 지름 100 m 까지 담긴다. "
     "0 = 평면(태스크가 1 km 호로 훑는다). 261 은 예전 두께 칸(2026-12-04)"),
    ("262 / 263", "프로브 가로·세로 커버", "W", "0.1 mm", "태스크는 읽기만 한다"),
    ("264", "EOAT 종류", "W", "코드", "0 노그리퍼 / 5 5축 홀더 / 8 8축 홀더"),
    ("266", "param_src", "W", "0 · 1", "1 이어야 256~264 를 읽는다"),
    ("267", "스캔 시작 허가", "W", "0 · 1", "원점에서 선 로봇을 푼다 (로봇이 스스로 0 으로 지움)"),
    ("268 / 269", "마킹 자리 u / v", "W", "mm", "원점에서 호를 따라 / 위로"),
    ("306 / 307", "작업 속도 / 속도 비율", "W", "mm/s · %",
     "306 상한 100 mm/s. 307 은 스캔 줄(servoj 호)에만 태스크가 곱한다. 나머지 동작은 컨트롤러 속도 비율을 따른다"),
    ("308", "pose_src", "W", "0 · 1", "1 이어야 310~321 을 읽는다"),
    ("fill", NEW_FILL, "309", "차량 고정 확인", "W", "0 · 1",
     "1 = 차량 정지 + 아웃트리거 고정 + 리프트 정지. 로봇은 1 이어야 움직인다"),
    ("310 ~ 315", "스캔 대기 위치 관절값", "W", "mRad", "예전의 홈 자리. 홈과 작업 자리 사이에 거친다"),
    ("316 ~ 321", "그리퍼 접촉 pose", "W", "0.1 mm / mRad", "작업면에 붙였을 때의 플랜지 자리(TCP 0 기준)"),
    ("322 ~ 327", "홈 관절값", "W", "mRad", "홈 플래그(276) 판정 기준. v7 은 로봇의 Home_joint 를 쓴다"),
    ("328", "home_src", "W", "0 · 1", "1 이어야 322~327 을 읽는다"),
    ("278", "마킹 진행 허가", "W", "0 · 1", "마킹 자리에서 선 로봇을 다음으로 보낸다(로봇이 스스로 0 으로 지움)"),
    ("356 / 357", "좌 끝 / 우 끝 이동높이", "W", "0.1 mm", "줄을 바꿀 때 끝마다 오르는 높이. 0 = 자동(커버 − 겹침)"),
    ("358", "스캔 시작 높이 보정", "W", "mm", "v6 전용 — v7 은 361 · 362 를 쓴다"),
    ("359", "구역 바닥 높이", "W", "mm", "이번 구역 아래 끝이 바닥에서 얼마나 위인지. 바닥 근처에서 줄을 바꿀 때 물러설지 정한다"),
    ("361 / 362", "시작 높이 Z / 사용", "W", "0.1 mm / 0 · 1", "362 = 1 일 때만 361 을 쓴다"),
    ("363", "탐촉자 중심 스캔 속도", "W", "0.1 mm/s", "0 이면 306 · 307 로 돈다. 탐촉자 150 · 플랜지 240 mm/s 를 넘지 않게 자른다"),
    ("fill", NEW_FILL, "366", "스캔 줄 수", "W", "줄", "ERUT 스캔 줄 목록(scan.lines)의 줄 수, 최대 15. 0 이면 356 · 357 로 돈다. 목록을 다 쓴 뒤 마지막에 쓴다"),
    ("fill", NEW_FILL, "367 ~ 381", "스캔 줄 높이 15칸", "W", "0.1 mm", "첫 줄을 0 으로 잰 줄마다의 높이. 태스크가 받은 그대로 훑는다(v7)"),
    ("364", "RCS 생존 신호", "W", "-", "RCS 가 1 초마다 바꾼다. 15 초 그대로면 로봇이 스스로 서고 299 = 10"),

    ("section", "로봇 → RCS — 태스크가 발행 (좌표·진행 상태)"),
    ("270 ~ 275", "원점 pose", "R", "0.1 mm / mRad", "원점 확정 시 한 번 (350~355 와 같은 값)"),
    ("fill", NEW_FILL, "276", "홈 위치 플래그", "R", "0 · 1", "1 홈 / 0 홈 밖 (제어주기마다 갱신)"),
    ("fill", NEW_FILL, "277", "스캔 구간 (TPAC 동기 신호)", "R", "코드",
     "0 없음 / 1 전진 스캔 / 2 줄 바꿈 상승 / 3 후진 스캔. 줄 시작·끝에서 바꾸고 sig_hold(0.25 s) 기다린 뒤 움직인다. "
     "로봇 노드도 읽어 RCS 가 ERUT 에 이동 방향(evt/motion)을 미리 알린다"),
    ("280 ~ 285", "원점 기준 상대좌표", "R", "0.1 mm / mRad",
     "스캔 좌표. EOAT 중심 오프셋(펜던트 eoat5_offset / eoat8_offset)을 반영한 프로브 중심 기준"),
    ("286 / 287", "호 위 거리 / 누적 호 길이", "R", "0.1 mm / mm", "TPAC 스캔 축"),
    ("288 / 289", "눌림 상태 / 눌림 보정량", "R", "코드 · 0.01 mm",
     "0 감시 안 함 / 1 적정 / 2 덜 눌림 / 3 너무 눌림 / 4 줄 바꿈으로 물러섬(물 끔)"),
    ("290", "진행 상태", "R", "코드",
     "0 대기 · 2 3점측정 · 3 원점복귀 · 4·6 스캔 · 5 완료 · 7 원점대기 · 8 적심 · 9 오류 · "
     "10~13 마킹 · 14 차량 고정 대기"),
    ("291 / 292", "완료 줄 수 / 전체 줄 수", "R", "개", ""),
    ("293", "alive 워치독", "R", "-", "제어주기마다 +1 (멈추면 발행이 끊긴 것)"),
    ("294 / 295", "원점 확정 / 격자 완료", "R", "0 · 1", "290 = 5 와 295 = 1 이 셀 완료"),
    ("296 / 297 / 298", "줄 간격 / 누적 이동 / 진행률", "R", "mm · cm · %", "누적 이동은 16bit 때문에 cm"),
    ("299", "정지 사유", "R", "코드",
     "0 정상 · 1~3 프로브 접촉 실패 · 4 호 없음 · 5 마킹 실패 · 6 눌림 유지 실패 · "
     "7 역기구학 해 없음 · 8 차량 고정 확인 시간 초과 · 9 줄 수 초과 · 줄 목록 틀림 · 10 RCS 신호 끊김"),
    ("300 ~ 302", "3점 측정 X (중앙 / 좌 / 우)", "R", "0.1 mm", "벽면 2차식의 세 점"),
    ("303", "적정 눌림 보정량", "R", "0.1 mm", "중앙에서 센서로 잰 값"),
    ("304 / 305", "측정 점 수 / 검출 점 수", "R", "개", "검출 < 3 이면 보정값을 믿지 않는다"),
    ("330 ~ 335", "중앙 접점 pose", "R", "0.1 mm / mRad", "곡률 중심 계산용"),
    ("340 ~ 345", "우측 접점 pose", "R", "0.1 mm / mRad", ""),
    ("346", "호 방향", "R", "코드", "3점 측정으로 정한 값"),
    ("347 ~ 349", "홀더 중심 오프셋", "R", "0.1 mm", "플랜지 → 홀더 중심"),
    ("350 ~ 355", "원점 pose", "R", "0.1 mm / mRad", "270~275 와 같은 값"),
    ("fill", NEW_FILL, "360", "팔 받침대 상태", "R", "코드",
     "1 올리는 중 / 2 받침대 위 / 3 홈으로 되돌리는 중 / 4 되돌리기 끝 / 9 못 함 / 0 모름. 2 여야 차량이 움직인다"),
    ("365", "그리퍼 부착 결과", "R", "코드",
     "1 가는 중 / 2 센서가 닿아 멈춤 / 3 끝까지 가도 안 닿음 / 4 출발 전부터 센서가 켜져 있음. RCS 「그리퍼 부착」이 쓴다"),
]

# ========================================================= 3. 브리지 레지스터
BRIDGE = [
    ("section", "TPAC 엔코더 보드 동기 신호 — 두 매핑 공통"),
    ("fill", NEW_FILL, "Coil 16 / Reg 1 bit 0", "DO[0] 스캔 방향", "277 = 1 전진 → 1, 3 후진 → 0",
     "0 → 1 = 라인 리셋. FC1 과 FC3 에 같은 값"),
    ("fill", NEW_FILL, "Coil 17 / Reg 1 bit 1", "DO[1] 스캔 플래그", "277 = 1 · 3 이고 290 = 6 → 1",
     "1 = 유효 검사 구간, 0 = 동결(줄 바꿈 · 줄 끝 · 일시정지)"),
    ("fill", NEW_FILL, "Coil 18 / Reg 1 bit 2", "DO[2] 초기화", "290 = 0 · 2 · 3 · 5 · 10~13 → 1, 7 · 8 → 0",
     "1 = 전체 카운터 리셋, 0 = 준비 완료"),
    ("section", "UR 매핑 (처음 값) — UR 판 TPAC"),
    ("270 ~ 275", "관절 위치", "73 ~ 78", "mRad"),
    ("400 ~ 405", "포즈 — 원점 기준 스캔 좌표", "280 ~ 285", "0.1 mm / mRad"),
    ("410 ~ 415", "속도", "좌표 변화로 셈한 값", "mm/s · mRad/s"),
    ("420 ~ 425", "작업 평면(스캔) 위치", "280 ~ 285", "0.1 mm / mRad"),
    ("430", "누적 거리 Odometer", "287", "mm"),
    ("431", "C-scan 위치", "286", "0.1 mm"),
    ("1 · 256 ~ 258 · 260 ~ 265 · 450 ~ 451", "UR 상태 자리", "전원 · 정지 · 모드 · 전류 등", "UR 매뉴얼과 같다"),
    ("section", "ELITE 매핑 — ELITE 판 TPAC. 로봇과 같은 주소로 낸다"),
    ("384 ~ 389", "포즈 — 실제 TCP (베이스 기준)", "384 ~ 389", "0.1 mm / mRad"),
    ("400 ~ 405", "TCP 속도", "400 ~ 405", "mm/s · mRad/s"),
    ("280 ~ 285", "원점 기준 스캔 좌표", "280 ~ 285", "0.1 mm / mRad"),
    ("286 / 287", "C-scan 위치 / 누적 거리 Odometer", "286 / 287", "0.1 mm / mm"),
    ("63 ~ 78 · 84 ~ 89 · 95 ~ 100 · 105 ~ 110", "버전 · 상태 · 관절 위치 · 속도 · 전류 · 온도", "같은 주소", "로봇과 같다"),
    ("306 / 307 · 500", "작업 속도 / 비율 · 운전 상태", "같은 주소", "로봇과 같다"),
]


def main() -> None:
    wb = Workbook()
    wb.remove(wb.active)

    ws = sheet(
        wb, "1.전송속도",
        "모드버스 전송속도",
        "RCS 가 정한 주기다. 회선 자체의 왕복 시간은 현장 LAN 에서 따로 재야 한다.",
        ["장비", "구간", "주기", "지연", "실시간 적합성"],
        [24, 44, 30, 26, 44])
    rows(ws, SPEED, 5, left_from=2)
    merge_first(ws, SPEED_GROUPS)

    ws = sheet(
        wb, "2.로봇 레지스터",
        "Elite CS612 주소별 레지스터 (Modbus TCP 502 · 홀딩 FC3 / FC6)",
        "16bit 정수. 부호 있는 값은 signed 로 읽는다. 환산: mm = 값 ÷ 10, rad = 값 ÷ 1000. "
        "R = 로봇 → RCS, W = RCS → 로봇. 노랑은 차량 연동 · 동기 신호 주소. 로봇 태스크 v7 기준이다.",
        ["주소", "이름", "R/W", "단위", "값 · 비고"],
        [16, 34, 7, 18, 78])
    rows(ws, REGISTERS, 5, left_from=5)

    ws = sheet(
        wb, "3.브리지 레지스터",
        "RCS 브리지가 TPAC 에 내주는 자리 (포트 502)",
        "TPAC 연결 화면 「주소 매핑」에서 UR · ELITE 중 하나를 고른다. 포즈 · 속도 · 평면 · Odometer · C-scan 주소는 "
        "그 뒤에 바꿀 수 있다. 신호는 바뀔 때마다 50 ms 이상 유지한다. 정지 · 초기화 뒤에는 스캔 좌표를 0 으로 낸다.",
        ["TPAC 이 읽는 주소", "내용", "로봇 쪽 원본", "단위"],
        [40, 44, 44, 52])
    rows(ws, BRIDGE, 4, left_from=2)

    OUT.parent.mkdir(parents=True, exist_ok=True)
    wb.save(OUT)
    print(f"만들었습니다: {OUT.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
