"""시연 — 장비 없이 3D 화면이 움직이는 모습을 본다.

모재와 구역 배치는 ERUT 요청(plan_info · calibrate 의 geometry)과 같은 꼴로 RCS 에 넣고, 차량 · 리프트 · 로봇 값은 여기서
지어낸다. 로봇 태스크 · 시퀀서는 돌지 않는다.
"""

from __future__ import annotations

import dataclasses
import math

import numpy as np
from PyQt6.QtCore import QObject, QTimer

from smr_operator_ui.components.rect_work_view import ideal_path
from smr_operator_ui.services.scan_height import HeightLimits, plan_start_height
from smr_operator_ui.state import CyclePhase

from smr_operator_ui_opengl import robot
from smr_operator_ui_opengl.state import CURRENT, DONE, PENDING
from smr_operator_ui_opengl.wall import Wall

GEOMETRY = {"shape": "cylinder", "diameter": 3000, "height": 2400, "thickness": 150, "mount_height": 410}
WIDTH, HEIGHT, OVERLAP, PITCH = 600.0, 400.0, 20.0, 80.0
HOLDER = 8


def zone_list() -> list[dict]:
    """구역 배치 — 둘레를 가로 600(겹침 20)으로, 높이를 400 으로 나눈다."""
    out, lap = [], math.pi * GEOMETRY["diameter"]
    columns, rows = math.ceil(lap / (WIDTH - OVERLAP)), math.ceil(GEOMETRY["height"] / (HEIGHT - OVERLAP))
    for r in range(rows):
        for c in range(columns):
            x, y = c * (WIDTH - OVERLAP), r * (HEIGHT - OVERLAP)
            box = {"start": {"x": x, "y": y},
                   "end": {"x": min(x + WIDTH, lap), "y": min(y + HEIGHT, float(GEOMETRY["height"]))}}
            out.append({"zone_id": f"{chr(65 + r)}-{c + 1}", "outline": box, "area": box})
    return out


class Demo(QObject):
    """구역을 차례로 — 차량 이동 → 리프트 → 팔 뻗기 → ㄹ자 → 홈."""

    TICK_MS = 40

    def __init__(self, window) -> None:
        super().__init__(window)
        self._window = window
        window._scene_timer.stop()
        window.erut.publish_res = window.erut.publish_event = lambda *a, **k: True
        window.ros_status.call_command = lambda *a, **k: True
        window.ros_status.send_value = window.ros_status.send_pose = lambda *a, **k: True
        content = {"req_id": "demo", "plan_id": "demo", "surface": "outer", "geometry": dict(GEOMETRY), "zones": zone_list()}
        geometry, _code, _reason = window.erut_session._read_geometry(content, required=True)
        window.main_screen.set_work_area(WIDTH, HEIGHT, 167.5, 0.0)
        window._set_target_geometry(geometry)
        window.main_screen.set_scan_start(GEOMETRY["mount_height"])
        window.erut_session._do_plan_info("demo", content)
        self.plan = window.erut_session.zone_plan
        self.base_state = window.collector.collect()
        self.wall = Wall(GEOMETRY["diameter"] / 2000, GEOMETRY["thickness"] / 1000, GEOMETRY["mount_height"] / 1000,
                         GEOMETRY["height"] / 1000)
        # 두 층씩 세 열만 돈다.
        self.order = [z for c in range(3) for z in (f"A-{c + 1}", f"B-{c + 1}")]
        self._steps = self._run()
        self._timer = QTimer(self)
        self._timer.setInterval(self.TICK_MS)
        self._timer.timeout.connect(self.step)
        window.main_screen.clear_activity()
        window.main_screen.show_activity("시연 — 실제 장비가 아닙니다. 차량 · 리프트 · 로봇 값은 지어낸 것입니다.")

    def start(self) -> None:
        self._timer.start()

    def step(self) -> None:
        self._window.main_screen.show_scene(next(self._steps))

    def _run(self):
        """SceneState 를 끝없이 낸다."""
        while True:
            now = dataclasses.replace(self.base_state, joints=robot.HOME_JOINTS, joints_live=True, holder=HOLDER)
            done: set[str] = set()
            for name in self.order:
                now = yield from self._zone(now, name, done)
                done.add(name)

    def _zone(self, now, name: str, done: set[str]):
        x0, y0, x1, y1 = self.plan.outline(name)
        column, row = self.plan.cell(name)
        w, h = x1 - x0, y1 - y0
        points, info = ideal_path(w, h, 167.5, 0.0, 0.0, GEOMETRY["diameter"] / 2, list(np.arange(0.0, h + 1, PITCH)))
        self._window.main_screen.set_grid_position(column + 1, self.plan.columns, row + 1, self.plan.rows)
        status = tuple(CURRENT if z.zone_id == name else DONE if z.zone_id in done else PENDING for z in self.plan.zones)
        now = dataclasses.replace(
            now, zone_status=status, area=(x0, y0, w, h), area_name=name, preview=False, area_shown=True,
            path=tuple(points),
            path_note=f"{info['rows']} 줄 · 간격 {info['pitch']:.1f} mm (시연)", trail=(), spot=None,
            row=row + 1, rows=self.plan.rows)
        finished = len([z for z in done if self.plan.cell(z)[1] == row])

        def phase(value) -> None:
            self._window.simulator.apply_external_state(value, column + 1, finished, self.plan.columns)

        phase(CyclePhase.MOVING)
        now = yield from self._slide(now, 45, outrigger=False, lift=0.0)
        now = yield from self._slide(now, 60, vehicle_x=x0 + w / 2)
        phase(CyclePhase.SECURING)
        now = dataclasses.replace(now, outrigger=True)
        limits = HeightLimits(base_mm=now.base, lift_max_mm=4400.0, z_max_mm=840.0, holder_drop_mm=140.0)
        lift = plan_start_height(now.mount + y0, h, limits).lift_mm
        now = yield from self._slide(now, 25, lift=lift)
        reach = self._pose(now, *points[0], back=0.10, near=self._seed(now, points[0]))
        now = yield from self._joints(now, reach, 25)
        phase(CyclePhase.INSPECTING)
        now = dataclasses.replace(now, scanning=True)
        trail = []
        for spot in self._along(points, 9.0):
            q = self._pose(now, *spot, back=0.0, near=now.joints)
            trail.append(spot)
            now = dataclasses.replace(now, joints=q or now.joints, spot=spot, trail=tuple(trail))
            yield now
        phase(CyclePhase.RETRACTING)
        now = dataclasses.replace(now, scanning=False, spot=None)
        return (yield from self._joints(now, robot.HOME_JOINTS, 25))

    @staticmethod
    def _along(points, step: float):
        for (ax, ay), (bx, by) in zip(points, points[1:]):
            n = max(1, math.ceil(math.dist((ax, ay), (bx, by)) / step))
            for k in range(1, n + 1):
                yield ax + (bx - ax) * k / n, ay + (by - ay) * k / n

    @staticmethod
    def _slide(now, count: int, **target):
        """값을 부드럽게 옮긴다."""
        begin = {k: getattr(now, k) for k in target}
        if begin == target:
            return now
        for k in range(1, count + 1):
            t = (1 - math.cos(math.pi * k / count)) / 2
            now = dataclasses.replace(now, **{
                key: value if isinstance(value, bool) else begin[key] + (value - begin[key]) * t
                for key, value in target.items()})
            yield now
        return now

    @staticmethod
    def _joints(now, target, count: int):
        if target is None:
            return now
        a, b = np.array(now.joints), np.array(target)
        for k in range(1, count + 1):
            t = (1 - math.cos(math.pi * k / count)) / 2
            now = dataclasses.replace(now, joints=tuple((a + (b - a) * t).tolist()))
            yield now
        return now

    #: 벽을 마주 보고 티칭한 부착 자세 근처의 관절값 — 역기구학의 출발점.
    SEED = (-2.82253, -2.54098, -2.03927, -1.66387, -1.2873, 0.00366)

    def _seed(self, now, spot):
        """티칭 자세에서 조금씩 옮겨 첫 점의 해를 찾는다."""
        q = self.SEED
        middle = (now.area[2] / 2, now.area[3] / 2)
        for t in np.linspace(0, 1, 6):
            at = middle[0] + (spot[0] - middle[0]) * t, middle[1] + (spot[1] - middle[1]) * t
            q = self._pose(now, *at, back=0.10, near=q) or q
        return q

    def _pose(self, now, h_mm: float, v_mm: float, back: float, near):
        """홀더 중심이 그 점에 닿는 관절값(벽에서 back [m] 물러난 자리)."""
        x, z = (now.area[0] + h_mm) / 1000, self.wall.bottom + (now.area[1] + v_mm) / 1000
        n = self.wall.normal(x)
        world = np.eye(4)
        world[:3, 1], world[:3, 2] = (0, 0, 1), -n                    # 툴 Y = 위, 툴 Z = 벽
        world[:3, 0] = np.cross(world[:3, 1], world[:3, 2])
        world[:3, 3] = self.wall.point(x, z + 0.140, robot.HOLDER_FACE[HOLDER] + back)
        vehicle = self.wall.vehicle_matrix(now.vehicle_x / 1000, now.vehicle_distance / 1000)
        base = (vehicle @ robot.translate(0.2552, 0.0, (now.base + now.lift) / 1000) @ np.diag([-1.0, -1.0, 1.0, 1.0]))
        return robot.solve(np.linalg.inv(base) @ world, near)
