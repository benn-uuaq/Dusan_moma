"""3D 화면에 그릴 값 — RCS 창에서 **읽기만** 해서 한 묶음으로 만든다. 장비에는 아무것도 보내지 않는다."""

from __future__ import annotations

import math
from dataclasses import dataclass

from smr_operator_ui.components.rect_work_view import ideal_path

from smr_operator_ui_opengl.robot import HOME_JOINTS

PENDING, CURRENT, DONE = 0, 1, 2
#: ERUT 가 두께를 안 줬을 때 그리는 두께 [mm] — 화면에 「가정」이라고 적는다.
ASSUMED_THICKNESS_MM = 150.0


@dataclass(frozen=True)
class SceneState:
    """그리는 데 드는 값 전부. 길이 mm, 각 rad."""

    # 모재
    shape: str = "cylinder"
    diameter: float = 1669.2
    height: float = 500.0
    width: float = 0.0                       # 곡판 · 평판 가로
    thickness: float = ASSUMED_THICKNESS_MM
    thickness_known: bool = False
    mount: float = 0.0                       # 거치 높이(바닥 → 모재 아래 끝)
    # 모재 전체의 구역 — (이름, x0, y0, x1, y1), 상태는 같은 순서
    zones: tuple[tuple[str, float, float, float, float], ...] = ()
    zone_status: tuple[int, ...] = ()
    zones_from_erut: bool = False            # 구역 배치(plan_info)로 받은 것인가
    # 지금 작업 영역과 ㄹ자 경로(영역 왼쪽 아래 기준)
    area: tuple[float, float, float, float] = (0.0, 0.0, 600.0, 400.0)     # x0, y0, 가로, 세로
    area_name: str = ""
    preview: bool = True                     # 도는 작업이 없어 차량 앞에 미리 그린 것
    area_shown: bool = True                  # 구역과 구역 사이에는 작업 영역 · 경로를 그리지 않는다
    path: tuple[tuple[float, float], ...] = ()
    path_note: str = ""
    row: int = 0
    rows: int = 0
    scanning: bool = False
    spot: tuple[float, float] | None = None  # 지금 홀더 중심
    trail: tuple[tuple[float, float], ...] = ()
    # 장비
    vehicle_x: float = 0.0                   # 검사면 x 로 바꾼 차량 자리
    vehicle_distance: float = 1450.0         # 벽 ↔ 차량 중심
    lift: float = 0.0
    base: float = 960.0                      # 리프트 0 의 로봇 베이스 높이
    outrigger: bool = False
    joints: tuple[float, ...] = HOME_JOINTS
    joints_live: bool = False
    holder: int = 0                          # 5 · 8 · 0(노그리퍼)


class SceneCollector:
    """창 → SceneState. 지나온 자취(trail)만 기억한다."""

    #: 이만큼 움직여야 자취에 점을 더한다 [mm]
    TRAIL_STEP_MM = 3.0
    #: 이만큼 내려오면 다시 시작한 것으로 본다 [mm]
    RESTART_MM = 10.0

    def __init__(self, window) -> None:
        self._window = window
        self._trail: list[tuple[float, float]] = []
        self._trail_key: tuple | None = None

    def collect(self) -> SceneState:
        w = self._window
        main = w.main_screen
        diameter_m, height_m = main.orbit_view.target_dimensions()
        shape, width_m = main.orbit_view.target_shape()
        diameter = max(diameter_m * 1000.0, 0.0)
        thickness = w.target_thickness_mm()
        plate_width = width_m * 1000.0 if shape == "curved_plate" else (1000.0 if diameter <= 0 else 0.0)
        vehicle_x = self._vehicle_x(diameter, plate_width)
        zones, status, from_erut = self._zones()
        area, name, preview, shown = self._area(vehicle_x)
        path, note = self._path()
        scanning = w.sequencer.state.name == "SCANNING"
        spot = self._spot(shown and not preview, scanning)
        joints, live = self._joints()
        vehicle = w.screens["vehicle"]
        return SceneState(
            shape=shape, diameter=diameter, height=height_m * 1000.0, width=plate_width,
            thickness=thickness or ASSUMED_THICKNESS_MM, thickness_known=thickness is not None,
            mount=main.scan_start_mm(), zones=zones, zone_status=status, zones_from_erut=from_erut,
            area=area, area_name=name, preview=preview, area_shown=shown, path=path, path_note=note,
            row=main.shown_row, rows=main.shown_rows,
            scanning=scanning, spot=spot, trail=self._follow(area, path, spot, scanning),
            vehicle_x=vehicle_x, vehicle_distance=vehicle.center_distance_mm(diameter),
            lift=float(w.lift.position), base=float(w.screens["scan_setup"].base_height_mm()),
            outrigger=float(w.outrigger.position) >= 1, joints=joints, joints_live=live,
            holder=int(float(w._work_area_extra.get("eoat_type", 0) or 0)))

    def _vehicle_x(self, diameter: float, plate_width: float) -> float:
        """차량 주행 거리 → 모재 위 x. 원통은 한 바퀴 안으로 접는다."""
        w = self._window
        scale = w._travel_scale()
        x = float(w.amr.position) / (scale if scale > 0 else 1.0)
        lap = math.pi * diameter
        return x % lap if plate_width <= 0 and lap > 0 else x

    def _zones(self):
        """ERUT 구역 배치(plan_info)가 있으면 그것, 없으면 도는 ERUT 구역 크기로 나눈 격자."""
        w = self._window
        if w._zone_plan_layout() is not None:
            plan, now = w.erut_session.zone_plan, w._layout_zone_id
            zones = tuple((z.zone_id, *z.outline) for z in plan.zones)
            status = tuple(self._status(z[0] == now, z[0] in w._erut_done_zones) for z in zones)
            return zones, status, True
        layout, plan = w._erut_layout(), w.sequencer.plan
        if layout is None or plan is None:
            return (), (), False
        columns, rows, column, row, _done = layout
        length, height = w._target_length_mm(), w._face_height_mm()
        done = getattr(w, "_erut_done_sections", set())
        zones, status = [], []
        for r in range(rows):
            for c in range(columns):
                x0, y0 = c * plan.column_pitch, r * plan.lift_pitch
                zones.append(("", x0, y0, min(x0 + plan.cell_width, length), min(y0 + plan.cell_height, height)))
                status.append(self._status((c, r) == (column, row), (c, r) in done))
        return tuple(zones), tuple(status), False

    def _status(self, now: bool, done: bool) -> int:
        """끝낸 구역은 다음 구역이 시작되기 전에도 완료로 보인다. 다시 훑는 중이면 현재다."""
        if done and not (now and self._window._job_running()):
            return DONE
        return CURRENT if now else PENDING

    def _area(self, vehicle_x: float):
        """작업 영역 (자리, 이름, 미리보기인가, 그리는가).

        도는 작업이 있으면 그 구역이다. 구역을 끝내고 다음을 기다리는 동안(홈으로 돌아올 때 등)은 그 자리를 지키고
        그리지 않는다 — 예전에는 차량 앞 맨 아래에 다음 경로처럼 그려졌다(2026-12-30). 차량 앞 미리보기는 ERUT
        구역 배치도 끝낸 작업도 없거나, 작업 뒤 작업자가 영역 크기를 바꿨을 때만 보인다.
        """
        w = self._window
        plan = w.sequencer.plan
        running = w._job_running()
        size = w.main_screen.rect_view.work_area()[:2]
        between = not running and (
            w._zone_plan_layout() is not None or w._erut_layout() is not None
            or plan is not None and max(abs(plan.cell_width - size[0]), abs(plan.cell_height - size[1])) < 0.5)
        if plan is not None and (running or between):
            x0 = plan.origin_x + w.sequencer._column * plan.column_pitch
            y0 = plan.origin_y + w.sequencer._row * plan.lift_pitch
            return (x0, y0, plan.cell_width, plan.cell_height), w._erut_cell_name() or w.sequencer.current_cell(), \
                False, running
        width, height = size
        return (vehicle_x / w._surface_scale() - width / 2.0, 0.0, width, height), "", True, not between

    def _path(self):
        """2D 작업 영역 그림과 같은 ㄹ자 경로와 그 설명."""
        v = self._window.main_screen.rect_view
        points, plan = ideal_path(v._width_mm, v._height_mm, v._scan_h_mm, v._overlap_mm, v._eoat_w_mm,
                                  v._radius_mm, v._row_heights)
        source = v._row_source if v._row_heights else "자동"
        return tuple(points), f"{plan['rows']} 줄 · 간격 {plan['pitch']:.1f} mm ({source})"

    def _spot(self, working: bool, scanning: bool):
        """홀더 중심 — 로봇은 스캔이 아닐 때 (0, 0) 을 보내므로 그때는 그리지 않는다."""
        view = self._window.main_screen.rect_view
        if not working or not view._has_position:
            return None
        spot = view.position_on_path_mm()
        return spot if scanning or max(map(abs, spot)) > 0.5 else None

    def _follow(self, area, path, spot, scanning):
        key = (area, path)
        if key != self._trail_key:
            self._trail_key, self._trail = key, []
        if scanning and spot is not None:
            if self._trail and spot[1] < self._trail[-1][1] - self.RESTART_MM:
                self._trail = []                 # 줄은 위로만 오른다 — 내려왔으면 처음부터 다시 훑는 것이다
            if not self._trail or math.dist(self._trail[-1], spot) >= self.TRAIL_STEP_MM:
                self._trail.append(spot)
        return tuple(self._trail)

    def _joints(self):
        """로봇이 보내는 관절값(1/1000 rad). 연결이 없으면 홈 자세."""
        w = self._window
        values = getattr(w, "_last_joint", None)
        if w.ros_status._connected_last and values and len(values) == 6:
            return tuple(float(v) / 1000.0 for v in values), True
        return HOME_JOINTS, False
