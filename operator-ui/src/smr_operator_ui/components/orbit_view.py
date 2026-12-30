"""검사 대상, 구간 링, 로봇 위치를 직접 그리는 위젯이다."""

from __future__ import annotations

import math
from importlib.resources import files

from PyQt6.QtCore import QPoint, QPointF, QRect, QRectF, Qt, pyqtSignal
from PyQt6.QtGui import QColor, QFont, QPainter, QPen, QPixmap
from PyQt6.QtWidgets import QWidget

from smr_operator_ui.state import CycleState
from smr_operator_ui.styles.tokens import COLORS


class OrbitView(QWidget):
    """진행 중인 검사를 12개 원주 구간으로 표시한다."""

    target_clicked = pyqtSignal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self._state = CycleState()
        # 검사 대상의 **바깥 지름**(외경)과 높이. 로봇이 훑는 면이 바깥면이라
        # 로봇 경로의 반지름도 이 지름의 절반이다 — 2026-10-19 부터 두께는 쓰지
        # 않는다(ERUT 규격의 diameter 도 외경이다, if-0.10 탭5 77행).
        self._target_diameter_m = 1.6692
        self._target_height_m = 0.5
        # 모재 모양(ERUT geometry.shape) — "cylinder" 원통 · "curved_plate" 곡판(2026-11-18).
        # 곡판은 판 가로(바깥면을 따라 잰 길이)만큼만 링에 구간을 그린다.
        self._target_shape = "cylinder"
        self._target_width_m = 0.0
        self._target_thickness_m = 0.0          # 벽 두께 — 원통 상단면(cylinder_top)에서만 쓴다
        # 지금 몇 번째 행(층)을 도는지. 열(구간)만으로는 알 수 없다.
        self._current_row = 1
        self._total_rows = 1
        # 원주 위 실제 구간 배치(ERUT). None 이면 열 수로 똑같이 나눈다(RCS '검사 시작').
        #   (둘레, 구간 가로, 구간 간격, 지금 구간 번호(0부터), 끝낸 구간 번호들)
        self._sections: tuple[float, float, float, int, frozenset[int]] | None = None
        # 이 층에 구역이 없는 열(ERUT 구역 배치 — 검사에서 뺀 구역) — 그리지 않는다.
        self._absent_sections: frozenset[int] = frozenset()
        source = QPixmap(str(files("smr_operator_ui.resources").joinpath("amr-cobot2.png")))
        if source.isNull():
            self._robot_pixmap = source
        else:
            # 원본 이미지의 불필요한 여백을 잘라낸다. 이렇게 해야 이미지를
            # 확대·축소하여 원주 위에 배치할 때 로봇이 중앙에 맞는다.
            crop = QRect(
                int(source.width() * 0.15),
                int(source.height() * 0.05),
                int(source.width() * 0.70),
                int(source.height() * 0.85),
            )
            self._robot_pixmap = source.copy(crop)
        # 최소 폭은 실제로 쓸 수 있는 공간에 맞춘다.
        # 메인 화면 기준은 1024x768 이다(2026-10-16). 우측 레일(272)·속도 바(90)·
        # 여백을 빼면 원통·작업영역 둘이 나눠 쓸 폭이 640 남짓이다 — 둘이 합쳐
        # 그보다 크면 창 밖으로 밀려 오른쪽이 잘린다(예전 1280 에서 겪은 일).
        self.setMinimumSize(290, 280)
        self.setCursor(Qt.CursorShape.PointingHandCursor)
        self.setToolTip("검사 대상을 클릭하여 크기를 설정하세요.")

    def set_state(self, state: CycleState) -> None:
        """표시할 검사 상태를 교체하고 다시 그리도록 요청한다."""
        self._state = state
        self.update()

    def set_target_dimensions(self, diameter_m: float, height_m: float) -> None:
        """중앙에 표시되는 검사 대상의 지름과 높이를 갱신한다."""
        self._target_diameter_m = diameter_m
        self._target_height_m = height_m
        self.update()

    def set_target_shape(self, shape: str, width_m: float = 0.0, thickness_m: float = 0.0) -> None:
        """모재 모양과 곡판 가로 · 상단면 두께 [m] 를 바꾼다(다른 모양이면 0). 두께 없는 상단면은 원통으로 본다."""
        top = shape == "cylinder_top" and thickness_m > 0
        self._target_shape = shape if shape == "curved_plate" or top else "cylinder"
        self._target_thickness_m = float(thickness_m) if top else 0.0
        self._target_width_m = max(float(width_m), 0.0) if self._target_shape == "curved_plate" else 0.0
        self.update()

    def target_shape(self) -> tuple[str, float]:
        """(모양, 곡판 가로 m). 원통이면 가로는 0."""
        return self._target_shape, self._target_width_m

    def target_thickness(self) -> float:
        """원통 상단면의 벽 두께 [m]. 다른 모양이면 0."""
        return self._target_thickness_m

    def _ring_span_deg(self) -> float:
        """구간을 그릴 링의 각도 — 원통 360°, 곡판은 판 가로가 차지하는 몫."""
        if self._target_shape != "curved_plate":
            return 360.0
        circumference = math.pi * self._target_diameter_m
        if circumference <= 0 or self._target_width_m <= 0:
            return 360.0
        return max(1.0, min(360.0, 360.0 * self._target_width_m / circumference))

    def set_row_position(self, row: int, rows: int) -> None:
        """지금 몇 번째 행(층)을 도는지 갱신한다. 열(구간) 진행만으로는

        AMR이 원주를 몇 바퀴째 도는지(=리프트가 몇 층에 있는지) 알 수
        없어서("총 구간별 행의 표시가 전혀 없어서 몇층인지 알 수가 없음")
        따로 표시한다.
        """
        self._current_row = row
        self._total_rows = rows
        self.update()

    def set_sections(self, circumference_mm: float, width_mm: float, step_mm: float,
                     current: int, done: set[int] | frozenset[int] = frozenset()) -> None:
        """원주를 ERUT 구간 수만큼 나눠 그린다.

        구간 수 = 둘레(π × 모재 지름) ÷ 차량이 구간마다 가는 거리(`step_mm`
        = 가로 - 겹침), 올림. 원을 그 수로 **똑같이** 나눠 조각마다 한 구간이다
        — 겹침(20 mm 등)이나 마지막 구간의 자투리는 따로 그리지 않는다(작은
        회색 조각이 지금 구간 옆에 붙어 보여 헷갈렸다, 2026-10-06).
        `current` 는 0 부터 센 지금 구간, `done` 은 끝낸 구간들이다.
        """
        self._absent_sections = frozenset()
        if circumference_mm <= 0 or width_mm <= 0 or step_mm <= 0:
            self._sections = None
        else:
            self._sections = (float(circumference_mm), float(width_mm), float(step_mm),
                              int(current), frozenset(done))
        self.update()

    def set_zone_columns(self, columns: int, current: int, done: set[int] | frozenset[int] = frozenset(),
                         absent: set[int] | frozenset[int] = frozenset()) -> None:
        """ERUT 구역 배치(plan_info, if-0.21)의 열 수로 나눠 그린다 — 구역 크기로 세지 않는다.

        칸은 set_sections 처럼 똑같이 나눈다. `current` 가 -1 이면 아직 어느 구역도 아니다. `absent` 는 이 층에
        구역이 없는 열이라 비워 둔다.
        """
        columns = max(1, int(columns))
        self._sections = (float(columns), 1.0, 1.0, int(current), frozenset(done))
        self._absent_sections = frozenset(absent)
        self.update()

    def clear_sections(self) -> None:
        """구간 배치를 지우고 열 수로 똑같이 나누는 표시로 돌아간다."""
        self._absent_sections = frozenset()
        self._sections = None
        self.update()

    def section_count(self) -> int:
        """둘레를 다 덮는 구간 수. 구간 배치가 없으면 0."""
        if self._sections is None:
            return 0
        circumference, _width, step, _current, _done = self._sections
        return max(1, math.ceil(circumference / step - 1e-6))

    def section_position(self) -> tuple[int, int]:
        """(지금 구간 번호(1 부터), 전체 구간 수). 구간이 없으면 (0, 0)."""
        if self._sections is not None:
            return self._sections[3] + 1, self.section_count()
        total = int(self._state.total_segments or 0)
        if total <= 0:
            return 0, 0
        return max(0, int(self._state.current_segment)), total          # 0 = 아직 어느 구간도 아니다

    def section_label(self) -> str:
        """차량 구간 위에 적는 유일한 구간 번호 「현재/전체」. 구간이 없으면 ""."""
        current, total = self.section_position()
        return f"{current}/{total}" if total > 0 and current > 0 else ""

    def _segments(self) -> list[tuple[float, float, str]]:
        """그릴 조각들 — (12시 기준 반시계 중심각, 폭[도], 색). 그리는 순서대로.

        구간 배치가 있으면 실제 길이 비율로, 없으면 열 수로 똑같이 나눈다.
        지금 구간은 겹친 이웃에 가리지 않게 맨 뒤에 그린다.
        """
        if self._sections is not None:
            _circumference, _width, _step, current, done = self._sections
            count = self.section_count()
            # 곡판은 판 몫(판 가로 ÷ 곡률 둘레)만 나눈다 — 판 밖에는 구간이 없다.
            span = self._ring_span_deg() / count
            pending, finished, now = [], [], []
            for index in range(count):
                if index in self._absent_sections:
                    continue
                center = index * span
                if index == current:
                    now.append((center, span, COLORS["warning"]))
                elif index in done:
                    finished.append((center, span, COLORS["success"]))
                else:
                    pending.append((center, span, COLORS["pending"]))
            return pending + finished + now
        total = max(1, self._state.total_segments)
        step_deg = 360.0 / total
        out = []
        for index in range(total):
            if index < self._state.completed_segments:
                color = COLORS["success"]
            elif index + 1 == self._state.current_segment:
                color = COLORS["warning"]
            else:
                color = COLORS["pending"]
            out.append((index * step_deg, step_deg, color))
        return out

    def _robot_angle_deg(self) -> float:
        """로봇을 놓을 자리 — 12시 기준 반시계 각도."""
        if self._sections is not None:
            current = max(self._sections[3], 0)
            return current * self._ring_span_deg() / self.section_count()
        total = max(1, self._state.total_segments)
        return max(self._state.current_segment - 1, 0) * 360.0 / total

    def target_dimensions(self) -> tuple[float, float]:
        """현재 검사 대상의 지름과 높이를 미터 단위로 반환한다."""
        return self._target_diameter_m, self._target_height_m

    def _geometry(self) -> tuple[QPointF, float]:
        """원주 중심과 반지름. 구간 번호(반지름 x 1.28, 폭 34)가 양옆에서 안 잘리게 잡는다.

        예전에는 중심이 폭의 0.44 자리라 왼쪽 끝 번호("04")가 위젯 밖으로 잘렸다.
        """
        w, h = self.width(), self.height()
        center = QPointF(w * 0.5, h * 0.48)
        radius = min(w * 0.34, h * 0.36, max((w * 0.5 - 20) / 1.28, 1.0))
        return center, radius

    def _target_rect(self) -> QRectF:
        """현재 위젯 크기를 기준으로 클릭 가능한 중앙 원 영역을 계산한다."""
        center, radius = self._geometry()
        target_diameter = radius * 1.24
        return QRectF(
            center.x() - target_diameter * 0.5,
            center.y() - target_diameter * 0.5,
            target_diameter,
            target_diameter,
        )

    def mousePressEvent(self, event) -> None:  # noqa: N802
        """중앙 검사 대상 원을 직접 눌렀을 때만 클릭 시그널을 발생시킨다."""
        if event.button() == Qt.MouseButton.LeftButton and self._target_rect().contains(event.position()):
            self.target_clicked.emit()
            event.accept()
            return
        super().mousePressEvent(event)

    def paintEvent(self, event) -> None:  # noqa: N802
        """검사 대상, 진행 구간, 번호, 로봇, 범례를 그린다."""
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        w, h = self.width(), self.height()
        center, radius = self._geometry()

        target = self._target_rect()
        # 지름은 바깥 지름(외경)이다. 행(층)은 열(구간) 진행만으로는 알 수
        # 없는 정보라 같이 보여준다("몇층인지 알 수가 없음" 대응).
        if self._target_shape == "curved_plate" and self._target_diameter_m <= 0:
            # 지름 0 = 평면(2026-12-04) — 로봇이 직선으로 훑는다.
            target_text = (
                "검사 대상 · 평판\n"
                f"가로 {self._target_width_m:.2f} m (평면)\n"
                f"H {self._target_height_m:.2f} m\n"
                f"{self._current_row} / {self._total_rows} 층"
            )
        elif self._target_shape == "curved_plate":
            target_text = (
                "검사 대상 · 곡판\n"
                f"Ø {self._target_diameter_m:.3f} · 가로 {self._target_width_m:.2f} m\n"
                f"H {self._target_height_m:.2f} m\n"
                f"{self._current_row} / {self._total_rows} 층"
            )
        elif self._target_shape == "cylinder_top":
            target_text = (
                "검사 대상 · 상단면\n"
                f"Ø {self._target_diameter_m:.3f} m\n"
                f"두께 {self._target_thickness_m * 1000:,.0f} mm\n"
                f"H {self._target_height_m:.2f} m"
            )
        else:
            target_text = (
                "검사 대상\n"
                + (f"Ø {self._target_diameter_m:.3f} m\n" if self._target_diameter_m > 0
                   else "지름 0 (평면)\n") +
                f"H {self._target_height_m:.2f} m\n"
                f"{self._current_row} / {self._total_rows} 층"
            )
        painter.setPen(QPen(QColor("#AAB3BC"), 1.5))
        painter.setBrush(QColor("#E4E7EA"))
        painter.drawEllipse(target)
        painter.setPen(QColor(COLORS["text"]))
        painter.setFont(QFont("Malgun Gothic", 11, 600))
        painter.drawText(target, Qt.AlignmentFlag.AlignCenter, target_text)

        orbit = QRectF(center.x() - radius, center.y() - radius, radius * 2, radius * 2)
        pen = QPen(QColor(COLORS["secondary"]), 2, Qt.PenStyle.DashLine)
        painter.setPen(pen)
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawEllipse(orbit)

        # Qt의 drawPie는 1/16도 단위를 쓰고, 각도는 3시 방향이 0 이며
        # **반시계**가 + 다. 차량이 반시계로 도니 조각도 그쪽으로 돌린다
        # (예전에는 `90 - index*30` 이라 조각만 시계 방향이었다 — 숫자와
        #  로봇은 반시계인데 조각만 반대로 가서 어긋나 보였다).
        #
        # 조각 수·간격은 **실제 열 수**를 따른다. 12 로 못박아 두면 3 열
        # 짜리 작업에서 12 칸 중 3 칸만 칠해져 나머지가 비어 보인다.
        #
        # ERUT 구간은 실제 길이 비율로 그린다(set_sections) — area 가로만큼
        # 잘라, 겹침만큼 덜 떨어뜨려 놓는다.
        segments = self._segments()
        for center_deg, span_deg, color in segments:
            # 조각 사이 간격 [도]. 칸이 많아지면 간격도 같이 줄여야 조각이
            # 사라지지 않는다.
            gap_deg = min(4.0, span_deg * 0.2)
            drawn = span_deg - gap_deg
            painter.setPen(QPen(QColor("#FFFFFF"), 2))
            painter.setBrush(QColor(color))
            painter.drawPie(
                QRectF(center.x() - radius * 1.16, center.y() - radius * 1.16, radius * 2.32, radius * 2.32),
                int((90 + center_deg - drawn / 2.0) * 16),
                int(drawn * 16),
            )

        # 채워진 부채꼴의 안쪽을 배경색 원으로 가려 검사 대상 주변에
        # 고리 모양의 진행 표시만 남긴다.
        painter.setBrush(QColor(COLORS["background"]))
        painter.setPen(Qt.PenStyle.NoPen)
        painter.drawEllipse(QRectF(center.x() - radius * 1.03, center.y() - radius * 1.03, radius * 2.06, radius * 2.06))
        painter.setBrush(QColor("#E4E7EA"))
        painter.setPen(QPen(QColor("#AAB3BC"), 1.5))
        painter.drawEllipse(target)
        painter.setPen(QColor(COLORS["text"]))
        painter.drawText(target, Qt.AlignmentFlag.AlignCenter, target_text)

        # 구간 번호는 차량이 있는 구간에만 「현재/전체」로 적는다(2026-11-09). 예전에는 모든
        # 구간에 번호를 적었는데, ERUT 가 원주를 아주 잘게 나누면(129 구간 등) 번호가 서로
        # 겹쳐 읽을 수 없었다. 몇 번째 구간인지는 작업 영역 제목에도 나온다.
        label = self.section_label()
        if label:
            # 화면 Y 가 아래로 커지므로 각도를 **빼야** 반시계 방향이다.
            # 차량은 원통을 반시계로 돈다 (1번이 12시, 2번이 그 왼쪽 …).
            angle = math.radians(-90 - self._robot_angle_deg())
            ring = radius * 1.30
            x = center.x() + math.cos(angle) * ring
            y = center.y() + math.sin(angle) * ring
            painter.setFont(QFont("Malgun Gothic", 10, 700))
            painter.setPen(QColor(COLORS["text"]))
            painter.drawText(QRectF(x - 36, y - 12, 72, 24), Qt.AlignmentFlag.AlignCenter,
                             label)

        # 1번 구간은 12시 방향에서 시작하며 이후 구간은 **반시계 방향**으로
        # 30도씩 동일하게 이동한다.
        robot_angle = math.radians(-90 - self._robot_angle_deg())
        rx = center.x() + math.cos(robot_angle) * radius*0.9
        ry = center.y() + math.sin(robot_angle) * radius*0.9
        if not self._robot_pixmap.isNull():
            # 로봇 그림 — 1024x768 에 맞춰 조금 줄였다(2026-10-16, 예전 0.6).
            size = int(radius * 0.48)
            robot = self._robot_pixmap.scaled(
                size,
                size,
                Qt.AspectRatioMode.KeepAspectRatio,
                Qt.TransformationMode.SmoothTransformation,
            )
            painter.drawPixmap(QPoint(int(rx - robot.width() * 0.5), int(ry - robot.height() * 0.52)), robot)

        legend_y = h - 24
        items = ((COLORS["success"], "완료"), (COLORS["warning"], "현재"), (COLORS["pending"], "대기"))
        x = 18
        painter.setFont(QFont("Malgun Gothic", 8))
        for color, label in items:
            painter.fillRect(QRectF(x, legend_y, 16, 12), QColor(color))
            painter.setPen(QColor(COLORS["text"]))
            painter.drawText(QRectF(x + 22, legend_y - 3, 50, 18), Qt.AlignmentFlag.AlignLeft, label)
            x += 76
