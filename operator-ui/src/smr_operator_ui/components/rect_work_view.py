"""벽면 작업 영역(ㄹ자 스캔)을 사각형으로 그리는 위젯이다."""

from __future__ import annotations

from math import asin, ceil, floor, sin

from PyQt6.QtCore import QRectF, Qt, pyqtSignal
from PyQt6.QtGui import QColor, QFont, QPainter, QPainterPath, QPen
from PyQt6.QtWidgets import QWidget

from smr_operator_ui.styles.tokens import COLORS


# 로봇이 좌우로 실제 이동하는 **현(弦)** 길이의 한계 [mm]. 호를 길게 잡을수록
# 양 끝 사이 직선거리가 멀어지는데, 이 값을 넘으면 굽은 벽에서 닿는다.
# 현은 벽 **바깥면** 반지름(바깥 지름 / 2) 기준으로 잰다. 두께는 쓰지 않는다
# — 2026-10-19 부터 RCS 는 바깥 지름만 가지고 작업한다(ERUT 규격의 지름도 외경).
MAX_PROBE_CHORD_MM = 700.0



def probe_chord_mm(arc_run_mm: float, radius_mm: float) -> float:
    """TCP 가 호를 따라 arc_run 만큼 갔을 때 양 끝 사이의 실제 직선거리.

    프로브는 벽 **바깥면**을 타므로 바깥 반지름(radius_mm)으로 잰다. 반지름 0 은 평면이라
    호 길이가 곧 직선거리다(2026-12-04).
    """
    r = radius_mm
    if arc_run_mm <= 0:
        return 0.0
    if r <= 0:
        return float(arc_run_mm)
    return 2.0 * r * sin(arc_run_mm / (2.0 * r))


def max_safe_arc_mm(radius_mm: float, eoat_w_mm: float = 0.0) -> float:
    """현이 안전 한계를 넘지 않는 최대 호 길이(작업 영역 폭) [mm].

    chord = 2R·sin(arc_run / 2R) <= 한계  =>  arc_run <= 2R·asin(한계 / 2R).

    가운데 프로브 중심(= TCP)이 작업 영역 좌우 **끝까지** 가므로, 이동
    호 길이가 곧 작업 영역 폭이다. 예전에는 TCP 가 양 끝에서 EOAT 절반씩
    안쪽만 지난다고 보고 EOAT 폭을 더했지만 이제는 더하지 않는다
    (`eoat_w_mm` 은 옛 호출부 호환용으로 받기만 하고 쓰지 않는다).

    radius_mm 은 벽 바깥 반지름이다. 0 은 평면이라(2026-12-04 — 예전에는 「모름」으로 보고 한계를
    두지 않아 호 1000 mm 가 그대로 나갔다) 현 = 호 길이, 한계가 곧 현 한계다.
    """
    r = radius_mm
    if r <= 0:
        return float(floor(MAX_PROBE_CHORD_MM))
    ratio = MAX_PROBE_CHORD_MM / (2.0 * r)
    if ratio >= 1.0:
        return 0.0          # 반지름이 아주 작으면 호 전체가 한계 안이다
    # 작업 호 길이는 레지스터 256 에 **정수 mm** 로 나가므로 버림한다.
    return float(floor(2.0 * r * asin(ratio)))


def plan_dimensions(
    width_mm: float, height_mm: float, scan_h_mm: float, overlap_mm: float,
    eoat_w_mm: float = 0.0, radius_mm: float = 0.0,
) -> dict:
    """로봇 태스크(dus_init.script)와 같은 규칙으로 피치·행수를 계산한다.

    상승 피치는 밑면(0)과 윗면(height)을 균등 분할해서 나온다 — 십자
    프로브의 가운데 프로브가 두 면을 직접 훑어야 하기 때문이다.
    격자 **안**의 겹침은 그 결과로 나오고, `overlap_mm`(격자끼리의 겹침)은
    쓰지 않는다.
    이 값은 화면 미리보기 전용이며, 실제 계산은 로봇 태스크가 한다.

    `eoat_w_mm` 은 이제 경로에 쓰지 않는다 — 좌우 끝도 프로브 중심
    기준이라 TCP 가 격자 폭을 그대로 오간다. 옛 호출부 호환으로 받기만
    한다.
    """
    width = width_mm if width_mm > 0 else 500.0
    height = max(height_mm, 0.0)
    scan_h = scan_h_mm if scan_h_mm > 0 else 200.0
    # 십자(+) 프로브는 **가운데 프로브**가 검사면을 훑는다. 그래서 맨 아랫줄
    # 에서는 ㅗ 자세로 가운데 프로브가 밑면(v=0)을, 맨 윗줄에서는 ㅜ 자세로
    # 윗면(v=height)을 지나야 한다. 줄 위치가 0..height 를 균등 분할한
    # 자리로 먼저 정해지고, **겹침은 그 결과로 나온다** — 더 이상 밖에서
    # 받은 겹침으로 피치를 정하지 않는다.
    #
    # 피치는 프로브 유효 세로 커버(scan_h)를 넘을 수 없다 — 넘으면 줄
    # 사이에 검사 안 된 띠가 남는다.
    #   5축 십자 : scan_h 30    -> 500mm 면 17칸(18줄), 피치 29.4
    #   8축 직사 : scan_h 167.5 -> 500mm 면  3칸( 4줄), 피치 166.7
    #
    # **`overlap_mm` 은 여기에 안 쓴다.** 그 값은 격자 안 줄 겹침이 아니라
    # **격자끼리**의 겹침 허용도라, 리프트가 다음 격자로 올라갈 때 얼마를
    # 덜 올라가는지를 정한다(JobSequencer.lift_pitch). 로봇도 같은 규칙이다
    # (dus_init.script). 옛 호출부 호환으로 받기만 한다.
    max_pitch = scan_h
    if height <= 0:
        rows, pitch = 1, 0.0
    else:
        # 줄 사이 간격 수. 이만큼 나눠야 피치가 한계 아래로 내려온다.
        gaps = int(ceil(height / max_pitch))
        rows = gaps + 1
        pitch = height / gaps
    overlap = max(scan_h - pitch, 0.0) if rows > 1 else 0.0
    top = (rows - 1) * pitch
    # TCP(= 가운데 프로브 중심)가 작업 영역 좌우 **끝까지** 간다. 예전에는
    # 프로브가 EOAT 폭만큼 퍼져 있다고 보고 양 끝에서 절반씩 물러났지만,
    # 이제 좌우 끝도 프로브 중심 기준이라 여백이 없다.
    arc_run = width
    # 로봇이 내보내는 가로 좌표는 호 길이가 아니라 **현**(두 끝점 사이
    # 직선거리 = cur-zero 의 Y 변위)이다. 굽은 벽을 폈을 때의 길이가
    # 아니라서 호보다 짧다(721 -> 699.3).
    chord = probe_chord_mm(arc_run, radius_mm) or arc_run
    # 그림은 격자 폭을 꽉 채워 그린다. 로봇 좌표는 현 기준이므로 화면에
    # 얹을 때 width/chord 로 늘려 준다 — TPAC 이 호를 평면으로 펴서 보는
    # 것과 같은 그림이다. 값 계산·전달은 그대로 두고 그림만 맞춘다.
    draw_run = width
    return dict(width=width, height=height, scan_h=scan_h, overlap=overlap,
                pitch=pitch, rows=rows, top=top,
                covered=top + scan_h / 2.0,
                arc_run=arc_run, arc_margin=0.0,
                draw_run=draw_run, chord=chord)


def ideal_path(
    width_mm: float, height_mm: float, scan_h_mm: float, overlap_mm: float,
    eoat_w_mm: float = 0.0, radius_mm: float = 0.0,
    row_heights: list[float] | None = None,
):
    """원점(0,0) 기준 이상적인 ㄹ자 경로 [(가로 mm, 세로 mm), ...] 를 만든다.
    가로 값 자체는 원점(0)에서 잰 거리일 뿐이고, 화면에 그릴 때 어느 쪽이
    되는지는 RectWorkView.paintEvent()의 to_px()가 정한다(반시계 방향으로
    바꾼 뒤로는 원점이 **왼쪽 아래** 구석이다).
    세로 + = 위. dusan_map.py의 ideal_path()와 같은 규칙이다.

    가로는 격자 폭을 **끝에서 끝까지** 오간다 — 좌우 끝도 가운데 프로브
    중심 기준이라 TCP 가 직접 거기까지 간다.
    """
    p = plan_dimensions(width_mm, height_mm, scan_h_mm, overlap_mm, eoat_w_mm,
                        radius_mm)
    if row_heights:
        # ERUT 좌·우 끝 이동높이(if-0.12)로 줄 높이가 정해졌다 — 균등 분할 대신 그 높이.
        # 같은 높이가 이어지면(그 끝 상승 0) 위로 오르지 않고 되돌아 훑는다.
        gaps = [b - a for a, b in zip(row_heights, row_heights[1:])]
        p.update(rows=len(row_heights), pitch=max(gaps, default=0.0), overlap=0.0,
                 top=row_heights[-1], covered=row_heights[-1] + p["scan_h"] / 2.0,
                 row_heights=list(row_heights))
        pts = [(0.0, 0.0)]
        sign = 1
        for i, v in enumerate(row_heights):
            h = p["draw_run"] if sign > 0 else 0.0
            pts.append((h, v))
            sign = -sign
            if i < len(row_heights) - 1 and row_heights[i + 1] != v:
                pts.append((h, row_heights[i + 1]))
        return pts, p
    margin = p["arc_margin"]
    # 세로는 **가운데 프로브**가 지나는 높이다. 맨 아랫줄은 ㅗ 자세로
    # 밑면을 직접 훑으므로 바닥(0)에서 시작하고, 맨 윗줄은 ㅜ 자세로
    # 윗면(height)에서 끝난다. 밴드(scan_h)는 그 선에서 위아래로 퍼지며
    # 격자 밖으로 조금 넘어간다 — 프로브가 모서리를 물고 있는 상태다.
    base_v = 0.0
    pts = [(margin, base_v)]
    h, v, sign = margin, base_v, 1
    for i in range(p["rows"]):
        h = margin + p["draw_run"] if sign > 0 else margin
        pts.append((h, v))
        sign = -sign
        if i < p["rows"] - 1:
            v += p["pitch"]
            pts.append((h, v))
    return pts, p


class RectWorkView(QWidget):
    """작업 영역 사각형과 ㄹ자 이동 경로, 현재 위치를 표시한다."""

    target_clicked = pyqtSignal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        # 시험용 외벽 한 장을 격자 하나로 본다 (바깥 R834.6 / 호 978 / 높이 500).
        # 가로는 **호 길이**다 — 로봇이 movec 로 호를 따라가므로 실제 이동
        # 거리이기도 하다. 예전엔 1110(현 1031.8)이었는데 양 끝점이 너무
        # 벌어져 충돌 위험이 있어 줄였다 — 좌우 끝점 사이 실제 현이 700mm
        # 를 안 넘는 최대 정수 호 길이(721 -> 현 699.31mm). 좌우 끝도
        # 프로브 중심 기준이라 TCP 가 이 폭을 그대로 오간다.
        # 로봇 쪽 app_arc 샘플·MQTT 시뮬레이터 샘플과 같은 값이다.
        self._width_mm = 721.0
        self._height_mm = 500.0
        # 한 줄이 덮는 밴드 = 기본 EOAT(5축 십자형)의 **가운데 프로브 센서
        # 지름** 30mm. 이 값이 곧 up 동작의 최대 상승량이다.
        # EOAT 를 고르면 그 세로로 덮어쓴다 (app.py `_scan_band_mm`).
        self._scan_h_mm = 30.0
        self._overlap_mm = 0.0
        # 프로브 유효 가로 커버. 경로에는 쓰지 않고(좌우 끝도 프로브 중심
        # 기준이다) 값만 들고 있는다.
        self._eoat_w_mm = 30.0
        # 경로를 **현** 으로 그리는 데 쓴다(plan_dimensions 의 draw_run 참고).
        # 벽 바깥 반지름 = 바깥 지름 / 2.
        self._radius_mm = 834.6
        # ERUT 좌·우 끝 이동높이로 정한 줄 높이(없으면 균등 분할).
        self._row_heights: list[float] | None = None
        self._pos_h_mm = 0.0
        self._pos_v_mm = 0.0
        self._pos_along_arc = False
        self._has_position = False
        self._cell_label = ""
        # 스캔 시작 높이(받침대 높이 — 바닥 → 검사체 아래 끝) [mm] — 제목 줄에 보인다(2026-12-08). None 이면 안 보인다.
        self._start_height_mm: float | None = None
        # 최소 폭은 실제로 쓸 수 있는 공간에 맞춘다.
        # 메인 화면 기준은 1024x768 이다(2026-10-16). 우측 레일(272)·속도 바(90)·
        # 여백을 빼면 원통·작업영역 둘이 나눠 쓸 폭이 640 남짓이다 — 둘이 합쳐
        # 그보다 크면 창 밖으로 밀려 오른쪽이 잘린다(예전 1280 에서 겪은 일).
        self.setMinimumSize(290, 280)
        self.setCursor(Qt.CursorShape.PointingHandCursor)
        self.setToolTip("작업 영역을 클릭하여 크기를 설정하세요.")

    def set_work_area(
        self, width_mm: float, height_mm: float, scan_h_mm: float, overlap_mm: float,
        eoat_w_mm: float | None = None,
        radius_mm: float | None = None,
    ) -> None:
        """작업 영역 치수를 갱신한다. 단위는 mm이며 Modbus 256~259와 같다.

        `eoat_w_mm`을 주지 않으면(None) 이전 값을 그대로 유지한다 — 이
        위젯을 부르는 곳 중에는 아직 EOAT 폭을 모르는 경로(예: 설정 저장소
        복원)도 있어서, 매번 0으로 리셋되면 안 되기 때문이다.
        """
        self._width_mm = width_mm
        self._height_mm = height_mm
        self._scan_h_mm = scan_h_mm
        self._overlap_mm = overlap_mm
        if eoat_w_mm is not None:
            self._eoat_w_mm = eoat_w_mm
        if radius_mm is not None:
            self._radius_mm = radius_mm
        self.update()

    #: 줄 높이를 무엇이 정했나 — 치수 글에 적는다.
    _row_source = "ERUT 좌·우 이동높이"

    def set_row_heights(self, heights: list[float] | None, source: str = "ERUT 좌·우 이동높이") -> None:
        """ERUT 가 정한 줄 높이 [mm] — 좌·우 끝 이동높이(if-0.12) 또는 줄 목록(if-0.21). None 이면 균등 분할."""
        self._row_source = source
        self._row_heights = list(heights) if heights else None
        self.update()

    def coverage_reach(self) -> tuple[float, float]:
        """구역 밖으로 홀더가 더 덮는 (가로, 세로) [mm] — 홀더 폭 · 덮는 높이의 반.

        ㄹ자 경로는 홀더(그리퍼) 중심선이라 첫 · 끝 줄과 좌우 끝에서 홀더 절반이
        구역 밖으로 나간다. 노그리퍼는 폭이 0 이라 가로로는 나가지 않는다.
        """
        _pts, plan = ideal_path(self._width_mm, self._height_mm, self._scan_h_mm,
                                self._overlap_mm, self._eoat_w_mm, self._radius_mm)
        return (max(float(self._eoat_w_mm or 0.0), 0.0) / 2.0,
                max(plan["scan_h"], 0.0) / 2.0)

    def work_area(self) -> tuple[float, float, float, float]:
        """현재 너비/높이/스캐너 높이/겹침을 mm로 반환한다."""
        return self._width_mm, self._height_mm, self._scan_h_mm, self._overlap_mm

    def set_position(self, horizontal_mm: float, vertical_mm: float,
                     along_arc: bool = False) -> None:
        """원점 기준 현재 위치를 표시한다. 가로는 원점에서 잰 거리(화면상 어느
        쪽인지는 to_px()가 정한다), 세로 + = 위.

        `along_arc` 면 가로는 **호를 따라 간 거리**(로봇 286)라 경로와 같은 단위 그대로 쓴다.
        아니면 베이스 Y 변위(현)라 경로 폭에 맞춰 늘린다(2026-11-09 — 현은 호 위 거리에
        비례하지 않아 점이 경로를 벗어나 보였다).
        """
        self._pos_h_mm, self._pos_v_mm = horizontal_mm, vertical_mm
        self._pos_along_arc = bool(along_arc)
        self._has_position = True
        self.update()

    def position_on_path_mm(self, plan: dict | None = None) -> tuple[float, float]:
        """현재 위치를 ㄹ자 경로(ideal_path)와 같은 단위 (가로 mm, 세로 mm) 로 낸다.

        호 위 거리(along_arc)는 경로 폭이 곧 호 길이라 그대로, 현(베이스 Y 변위)은
        경로 폭 ÷ 현 만큼 늘린다.
        """
        h_mm, v_mm = self._pos_h_mm, self._pos_v_mm
        if not self._pos_along_arc:
            if plan is None:
                _pts, plan = ideal_path(self._width_mm, self._height_mm, self._scan_h_mm,
                                        self._overlap_mm, self._eoat_w_mm, self._radius_mm,
                                        self._row_heights)
            chord = plan["chord"]
            if chord > 0:
                h_mm = h_mm * plan["draw_run"] / chord
        return h_mm, v_mm

    def set_cell_label(self, text: str) -> None:
        """현재 스캔 중인 격자 이름을 표시한다. 예: "A0 (1/9)"."""
        self._cell_label = text
        self.update()

    def set_start_height(self, mm: float | None) -> None:
        """스캔 시작 높이(바닥 기준 mm)를 제목 줄에 보인다. None 이면 뺀다."""
        self._start_height_mm = None if mm is None else float(mm)
        self.update()

    def park_position(self) -> None:
        """대기 자리(ㄹ자 시작점)로 되돌린다.

        로봇이 좌표를 그만 보내면(태스크 중단·정지) 마지막 값이 화면에
        그대로 남아 지금도 거기 있는 것처럼 보인다. 멈춘 것을 알아챈 쪽이
        이걸 불러 준다(app.py 의 alive 감시). (0, 0) 은 "스캔 중이 아님"을
        뜻하고, 그리는 쪽이 그 값을 ㄹ자 시작점에 세운다.
        """
        self._pos_h_mm = 0.0
        self._pos_v_mm = 0.0
        self.update()

    def clear_position(self) -> None:
        """스캔 중이 아닐 때는 위치 표시를 지운다."""
        self._has_position = False
        self.update()

    def _plot_rect(self) -> QRectF:
        """작업 영역을 그릴 사각형. **주어진 칸을 그대로 채운다.**

        실제 치수 비율(예: 1110 × 500 = 2.2:1)을 그대로 지키면 격자 크기가
        바뀔 때마다 그림이 널뛰고, 가로로 긴 영역은 패널을 넘어가 잘린다.
        이 그림은 ㄹ자가 몇 줄인지·겹침이 어디인지 읽으라고 있는 것이지
        실제 형상을 재라고 있는 게 아니다. 그래서 가로세로를 **따로**
        늘려 칸을 채운다(축척이 서로 다르다 — 길이를 눈대중하면 안 된다).
        """
        top_margin, bottom_margin, side_margin = 74 + self._start_line_h(), 26, 20
        return QRectF(
            side_margin,
            top_margin,
            max(self.width() - side_margin * 2, 10),
            max(self.height() - top_margin - bottom_margin, 10),
        )

    #: 「시작 높이」 줄 높이 [px] — 제목 아래 따로 한 줄(2026-12-11).
    START_LINE_PX = 18

    def _start_line_h(self) -> int:
        return self.START_LINE_PX if self._start_height_mm is not None else 0

    def mousePressEvent(self, event) -> None:  # noqa: N802
        """빈 곳 어디를 눌러도 크기 입력 대화상자를 연다."""
        if event.button() == Qt.MouseButton.LeftButton:
            self.target_clicked.emit()
            event.accept()
            return
        super().mousePressEvent(event)

    def paintEvent(self, event) -> None:  # noqa: N802
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)

        _pts, plan = ideal_path(
            self._width_mm, self._height_mm, self._scan_h_mm, self._overlap_mm,
            self._eoat_w_mm, self._radius_mm, self._row_heights)
        rect = self._plot_rect()
        # ㄹ자 경로는 **홀더(그리퍼) 중심**이 지나는 선이고, 작업 영역(구역) 사각형은
        # 그 중심선이 닿는 범위다 — 5축 · 8축 홀더 · 노그리퍼 모두 같다(2026-11-05).
        # 첫 · 끝 줄에서 홀더는 구역 위아래로 덮는 높이의 반(scan_h/2)씩, 좌우 끝에서는
        # 홀더 폭의 반씩 더 덮는다. 그만큼을 빈 여백으로 남겨 구역을 그린다 — 띠는
        # 칠하지 않는다(2026-11-06). 여백 덕에 원점이 잘리지 않고 경로 위에 놓인다.
        # 가로세로 축척이 다르다. 칸을 꽉 채우려는 것이라 의도한 것이다.
        reach_h, reach_v = self.coverage_reach()
        extent_v = max(plan["height"] + 2 * reach_v, 1.0)
        extent_h = plan["width"] + 2 * reach_h
        scale_x = rect.width() / extent_h if extent_h else 1.0
        scale_y = rect.height() / extent_v

        def to_px(h_mm: float, v_mm: float) -> tuple[float, float]:
            # 세로는 위로 갈수록 값이 커지므로 화면 y와는 반대 방향이다.
            #
            # 가로는 **뒤집지 않는다.** 스캔을 반시계 방향으로 바꾸면서
            # 원점이 호의 반대쪽 끝(베이스 Y 가 큰 쪽)으로 옮겨 갔고
            # (dus_probe_l.script), 로봇도 거기서 반대 방향으로 훑는다.
            # 그래서 h_mm=0(원점)이 화면 **왼쪽 아래** 구석이고 ㄹ자는
            # 왼쪽에서 오른쪽으로 뻗어 나간다. 여기 하나만 두면 원점
            # 표시·경로·실시간 위치 점이 모두 같은 기준으로 그려진다.
            x = rect.left() + (h_mm + reach_h) * scale_x
            y = rect.bottom() - (v_mm + reach_v) * scale_y
            return x, y

        # 제목 + 계산값. 제목은 굵게 크게, 수치는 폭이 좁아도 잘리지 않도록
        # 작은 글꼴에 줄바꿈을 허용해 따로 그린다.
        text_area = QRectF(6, 8, max(self.width() - 12, 10), 60)
        painter.setPen(QColor(COLORS["text"]))
        painter.setFont(QFont("Malgun Gothic", 11, 600))
        title = f"작업 영역  {self._cell_label}" if self._cell_label else "작업 영역"
        painter.drawText(
            QRectF(text_area.x(), text_area.y(), text_area.width(), 20),
            Qt.AlignmentFlag.AlignHCenter | Qt.AlignmentFlag.AlignTop, title,
        )
        # 시작 높이는 제목 아래 따로 한 줄 — 제목 줄에 이어 붙이면 메인 화면 폭(300 px 남짓)에서 양 끝이
        # 잘려 「410 mm」가 안 보였다(2026-12-11).
        start_line = self._start_line_h()
        if start_line:
            painter.setFont(QFont("Malgun Gothic", 9, 600))
            painter.drawText(
                QRectF(text_area.x(), text_area.y() + 21, text_area.width(), start_line),
                Qt.AlignmentFlag.AlignHCenter | Qt.AlignmentFlag.AlignTop,
                f"시작 높이 {self._start_height_mm:,.0f} mm",
            )
        painter.setFont(QFont("Malgun Gothic", 8))
        painter.drawText(
            QRectF(text_area.x(), text_area.y() + 22 + start_line, text_area.width(), 40),
            Qt.AlignmentFlag.AlignHCenter | Qt.AlignmentFlag.AlignTop | Qt.TextFlag.TextWordWrap,
            f"{plan['width']:.0f} × {plan['height']:.0f} mm  "
            + (f"({self._row_source})\n최대 상승 {plan['pitch']:.1f} mm  {plan['rows']} 행"
               if self._row_heights else
               f"(덮는 높이 {plan['scan_h']:.0f} / 겹침 {plan['overlap']:.1f} mm 자동)\n"
               f"피치 {plan['pitch']:.1f} mm  {plan['rows']} 행"),
        )

        # 작업 영역(구역) 사각형 = 홀더 중심선이 닿는 범위
        ax0, ay0 = to_px(0, 0)
        ax1, ay1 = to_px(plan["width"], plan["height"])
        painter.setPen(QPen(QColor("#AAB3BC"), 1.5))
        painter.setBrush(QColor("#E4E7EA"))
        painter.drawRect(QRectF(min(ax0, ax1), min(ay0, ay1), abs(ax1 - ax0), abs(ay1 - ay0)))

        # 겹침 구간 음영: 인접한 두 패스의 스캐너 밴드가 겹치는 부분
        if plan["overlap"] > 0:
            painter.setPen(Qt.PenStyle.NoPen)
            painter.setBrush(QColor(COLORS["pending"]))
            half = plan["scan_h"] / 2.0
            for row in range(1, plan["rows"]):
                # 아래 줄 밴드의 위 끝과 위 줄 밴드의 아래 끝이 겹치는 구간.
                band_bottom = row * plan["pitch"] - half
                band_top = (row - 1) * plan["pitch"] + half
                band_bottom = max(band_bottom, 0.0)
                band_top = min(band_top, plan["height"])
                if band_top <= band_bottom:
                    continue
                x0, y0 = to_px(0, band_top)
                x1, y1 = to_px(plan["width"], band_bottom)
                painter.drawRect(QRectF(min(x0, x1), min(y0, y1), abs(x1 - x0), abs(y1 - y0)))

        # 이상적인 ㄹ자 경로
        path = QPainterPath()
        for index, (h_mm, v_mm) in enumerate(_pts):
            x, y = to_px(h_mm, v_mm)
            path.moveTo(x, y) if index == 0 else path.lineTo(x, y)
        pen = QPen(QColor(COLORS["primary"]), 3, Qt.PenStyle.SolidLine)
        pen.setCapStyle(Qt.PenCapStyle.RoundCap)
        pen.setJoinStyle(Qt.PenJoinStyle.RoundJoin)
        painter.setPen(pen)
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawPath(path)

        def robot_to_px() -> tuple[float, float]:
            """로봇이 알려 주는 원점 기준 좌표를 화면 좌표로 바꾼다.

            가로: ㄹ자 스캔 중에는 로봇이 낸 **호 위 거리**(286)라 경로 폭과 같은 단위
            그대로 얹는다. 그 밖에는 제로점 기준 Y 변위, 즉 **현**(두 끝점 사이 직선
            거리)이라 width/chord 만큼 늘려 얹는다(position_on_path_mm). 현은 호 위
            거리에 비례하지 않아, 스캔 중에도 현으로 그리던 때는 줄 가운데서 점이
            경로 선을 앞서거나 처져 보였다(2026-11-09).

            세로: 로봇의 0 은 첫 줄(ㅗ 자세로 밑면을 훑는 줄)의 스캔선
            이고, 그림에서도 그 줄이 바닥(0)이다. 그대로 쓴다.

            스캔이 아닐 때 로봇은 (0, 0) 을 보내는데, 그 자리가 곧 ㄹ자가
            시작하는 자리(오른쪽 아래 구석)라 따로 손댈 것이 없다.
            """
            return to_px(*self.position_on_path_mm(plan))

        # 원점 표시. 로봇이 알려 주는 좌표가 아니라 **작업 영역 자체의
        # 기준점**이라 그림 좌표 (0, 0) 을 그대로 쓴다 — 화면에서는
        # 왼쪽 아래 구석이고, ㄹ자 경로가 시작하는 점이다(홀더 중심이 여기서 출발).
        # 예전에는 구석에서 반지름만큼 안쪽으로 밀어 그려 경로 위에 있지 않았다.
        ox, oy = to_px(0, 0)
        radius = 4.5
        painter.setPen(QPen(QColor(COLORS["text"]), 1.5))
        painter.setBrush(QColor("#FFFFFF"))
        painter.drawEllipse(QRectF(ox - radius, oy - radius, radius * 2, radius * 2))

        # 현재 위치
        if self._has_position:
            px, py = robot_to_px()
            # 치수가 바뀐 직후 등 옛 좌표가 범위를 벗어나면 그림 밖(제목
            # 위)까지 그려진다. 점이 통째로 보이도록 반지름만큼 안쪽으로
            # 눌러 둔다.
            mark_r = 8.0
            px = min(max(px, rect.left() + mark_r), rect.right() - mark_r)
            py = min(max(py, rect.top() + mark_r), rect.bottom() - mark_r)
            painter.setPen(QPen(QColor("#FFFFFF"), 2))
            painter.setBrush(QColor(COLORS["warning"]))
            painter.drawEllipse(QRectF(px - 8, py - 8, 16, 16))

        # 범례
        legend_y = self.height() - 22
        painter.setFont(QFont("Malgun Gothic", 8))
        painter.setPen(QColor(COLORS["primary"]))
        painter.drawText(QRectF(18, legend_y - 3, 84, 18), Qt.AlignmentFlag.AlignLeft,
                         "─ 경로(중심)")
        painter.setPen(QColor(COLORS["text"]))
        painter.drawText(QRectF(104, legend_y - 3, 50, 18), Qt.AlignmentFlag.AlignLeft, "○ 원점")
        if self._has_position:
            painter.setPen(QColor(COLORS["warning"]))
            painter.drawText(QRectF(156, legend_y - 3, 90, 18), Qt.AlignmentFlag.AlignLeft,
                             "● 현재 위치")
