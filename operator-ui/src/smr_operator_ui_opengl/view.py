"""3D 화면 — PyQt6 에 든 OpenGL 2.1 함수만 쓴다(따로 설치할 것이 없다). 월드 [m], z 위."""

from __future__ import annotations

import math
import os
import time
from dataclasses import replace
from functools import lru_cache

import numpy as np
from PyQt6.QtCore import QPointF, QRectF, Qt, QTimer, pyqtSignal
from PyQt6.QtGui import (
    QColor, QFont, QMatrix4x4, QOffscreenSurface, QOpenGLContext, QPainter, QPen, QSurfaceFormat, QVector3D,
)
from PyQt6.QtOpenGL import (
    QOpenGLBuffer, QOpenGLShader, QOpenGLShaderProgram, QOpenGLVersionFunctionsFactory, QOpenGLVersionProfile,
)
from PyQt6.QtOpenGLWidgets import QOpenGLWidget
from PyQt6.QtWidgets import QWidget

from smr_operator_ui.styles.tokens import COLORS

from smr_operator_ui_opengl import robot
from smr_operator_ui_opengl.state import CURRENT, DONE, PENDING, SceneState
from smr_operator_ui_opengl.wall import EMPTY, TopFace, Wall, box, cylinder, floor, sphere
from smr_operator_ui_opengl.watch import Pace, guarded, log

GL_TRIANGLES, GL_FLOAT = 0x0004, 0x1406
GL_COLOR, GL_DEPTH = 0x4000, 0x0100
GL_DEPTH_TEST, GL_BLEND, GL_CULL_FACE, GL_SCISSOR_TEST = 0x0B71, 0x0BE2, 0x0B44, 0x0C11
GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA = 0x0302, 0x0303
GL_POLYGON_OFFSET_FILL = 0x8037
GL_LEQUAL, GL_ALWAYS = 0x0203, 0x0207
GL_RENDERER = 0x1F01

VERTEX = """
#version 120
attribute vec3 place;
attribute vec3 way;          // 면 = 법선, 선 = 굵기 방향
uniform mat4 view;
uniform mat4 model;
uniform float grow;          // 선 굵기의 반 [m], 면이면 0
varying vec3 normal;
varying vec3 spot;
void main() {
    normal = mat3(model[0].xyz, model[1].xyz, model[2].xyz) * way;
    vec4 world = model * vec4(place + way * grow, 1.0);
    spot = world.xyz;
    gl_Position = view * world;
}
"""
FRAGMENT = """
#version 120
uniform vec4 tint;
uniform float lit;           // 1 = 빛을 받는다, 0 = 색 그대로
uniform vec3 eye;
varying vec3 normal;
varying vec3 spot;
void main() {
    vec3 n = normalize(normal + vec3(1e-6));
    if (dot(n, eye - spot) < 0.0) n = -n;       // 조립도 면은 앞뒤가 섞여 있다 — 늘 보는 쪽으로
    float power = 0.60 + 0.38 * max(dot(n, vec3(0.42, 0.30, 0.86)), 0.0)
                       + 0.22 * max(dot(n, vec3(-0.75, -0.55, 0.36)), 0.0);
    gl_FragColor = vec4(tint.rgb * mix(1.0, power, lit), tint.a);
}
"""

BODY = {"static": "#8D99A6", "outrigger": "#F5B71F", "stage1": "#4E5A68", "stage2": "#647181", "carriage": "#434E5B",
        "base": "#3A4149", "link1": "#EEF1F4", "link2": "#EEF1F4", "link3": "#EEF1F4", "link4": "#EEF1F4",
        "link5": "#EEF1F4", "link6": "#EEF1F4", "eoat": "#A3ABB4", "holder5": "#E8743B", "holder8": "#E8743B"}
ZONE = {PENDING: "#C3CCD6", CURRENT: COLORS["warning"], DONE: COLORS["success"]}
STEEL, PEDESTAL, QR_STAND, GRID, TRAIL = "#A9B6C4", "#8B7B66", "#F4F6F8", "#D3DBE3", "#12B76A"
PEDESTAL_RADIUS = 0.125                      # 받침대 지름은 받은 값이 없다 — 250 mm 로 그린다
#: QR 원점 = 모재에 붙이지 않고 그 아래 바닥에 따로 세우는 스탠드(2026-12-30 사용자). 플레이트 높이 272 mm 는
#: 사용자 매뉴얼 값, 폭 · 두께 · 발판은 받은 값이 없어 임의다. 앞면을 모재 바깥면에 맞춘다.
QR_STAND_HEIGHT = 0.272
QR_PLATE_WIDTH, QR_PLATE_DEPTH, QR_MARK = 0.20, 0.012, 0.15
#: 모재 아래 끝과 떼는 틈 [m] — 거치 높이가 낮거나 모르면 스탠드가 모재를 뚫지 않게 앞으로 내놓는다.
QR_GAP = 0.02
VIEWS = ("자동", "전체", "작업 구역", "위")
#: 끌기가 하는 일 — 단추로 고른다. 현장은 터치 모니터뿐이라 마우스 단추로 나누지 않는다.
TURN, SHIFT = "회전", "이동"


def _functions(context):
    profile = QOpenGLVersionProfile()
    profile.setVersion(2, 1)
    try:
        f = QOpenGLVersionFunctionsFactory.get(profile, context)
    except Exception:                        # noqa: BLE001 — 이 판을 못 주는 드라이버
        return None
    return f if f is not None and f.initializeOpenGLFunctions() is not False else None


def opengl_problem() -> str:
    """이 PC 에서 3D 를 못 그리는 까닭. 그릴 수 있으면 ""."""
    context = QOpenGLContext()
    if not context.create():
        return "OpenGL 을 시작할 수 없습니다"
    surface = QOffscreenSurface()
    surface.create()
    if not context.makeCurrent(surface):
        return "OpenGL 화면을 열 수 없습니다"
    try:
        return "" if _functions(context) is not None else "그래픽 드라이버가 OpenGL 2.1 을 지원하지 않습니다"
    finally:
        context.doneCurrent()


@lru_cache(maxsize=1)
def drawn_by_cpu() -> bool:
    """GPU 없이 CPU 가 그리는 PC 인가(Mesa llvmpipe 등). SMR_3D_LIGHT=1 · 0 으로 정해 줄 수도 있다."""
    forced = os.environ.get("SMR_3D_LIGHT", "")
    if forced in ("0", "1"):
        return forced == "1"
    context, surface = QOpenGLContext(), QOffscreenSurface()
    surface.create()
    if not context.create() or not context.makeCurrent(surface):
        return False
    try:
        gl = _functions(context)
        name = str(gl.glGetString(GL_RENDERER) or "").lower() if gl is not None else ""
        return any(word in name for word in ("llvmpipe", "softpipe", "swrast", "software"))
    finally:
        context.doneCurrent()


def _qmatrix(m: np.ndarray) -> QMatrix4x4:
    return QMatrix4x4(*np.asarray(m, float).ravel().tolist())


class _Mesh:
    """그래픽 카드에 올린 도형 하나."""

    def __init__(self, vertices: np.ndarray) -> None:
        self.count = len(vertices)
        self.buffer = QOpenGLBuffer(QOpenGLBuffer.Type.VertexBuffer)
        self.buffer.create()
        self.buffer.bind()
        data = np.ascontiguousarray(vertices, np.float32).tobytes()
        self.buffer.allocate(data, len(data))
        self.buffer.release()


class _Labels(QWidget):
    """3D 위에 얹는 이름표 — 끌기 · 누르기는 아래 3D 화면이 받는다."""

    def __init__(self, view: "SceneView") -> None:
        super().__init__(view)
        self._view = view
        self.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents)

    def paintEvent(self, _event) -> None:  # noqa: N802
        painter = QPainter(self)
        self._view.draw_labels(painter)
        painter.end()


class SceneView(QOpenGLWidget):
    """모재 · 차량 · 로봇 · 구역 · ㄹ자 경로를 한 장면에 그린다."""

    #: 작업 구역 시점의 방위 [deg] — 벽 정면에서 이만큼 옆으로. 차량의 제어함이 없는 쪽이다.
    WORK_TURN = -58.0
    WHOLE_TURN = -46.0
    #: 움직이는 동안 그리는 간격 [ms]. CPU 가 그리는 PC 는 로봇 · 차량 노드 몫을 남기게 성기게 그린다.
    FRAME_MS, CPU_FRAME_MS = 33, 66
    #: 시점이 미끄러지는 빠르기 [s] — 이 시간에 남은 거리의 63 % 를 간다.
    GLIDE_S = 0.19
    #: 값이 오는 사이(0.1 초)를 이어 그릴 것과, 한 번에 이보다 많이 바뀌면 이어 그리지 않고 바로 옮기는 한도.
    EASED = {"vehicle_x": 400.0, "vehicle_distance": 300.0, "lift": 300.0, "joints": 0.35, "spot": 150.0}
    failed = pyqtSignal(str)
    view_changed = pyqtSignal(str)
    drag_changed = pyqtSignal(str)

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        fmt = QSurfaceFormat()
        fmt.setDepthBufferSize(24)
        self.broken = False                           # 그리다 오류가 났다 — 더 그리지 않는다
        self.renderer = ""
        self.pace = Pace(0.1)
        self.light = drawn_by_cpu()
        fmt.setSamples(0 if self.light else 4)         # CPU 로 그리면 계단 현상 보정이 시간의 대부분이다
        self.setFormat(fmt)
        self.setMinimumSize(420, 280)
        self.state = SceneState()                     # 지금 그리는 값
        self._target = self.state                     # 마지막으로 받은 값
        self._ease_from: dict = {}
        self._ease_at = self._changed_at = self._stepped_at = 0.0
        self._ease_s = 0.1
        self._gliding = False
        self.wall = self._wall_of(self.state)
        self.face, self.face_y0 = self._face_of(self.wall, self.state)
        self._model, self._info = robot.load_model()
        self._gl = None
        self._program: QOpenGLShaderProgram | None = None
        self._meshes: dict[str, _Mesh] = {}
        self._stale = {"wall", "zones", "path", "trail"}
        self._matrix = QMatrix4x4()
        self._mode = VIEWS[0]
        self._camera = self._wanted_camera()          # 방위 · 올려본 각 [deg], 거리 · 바라보는 점 [m]
        self._hand = False                            # 손으로 돌려 놓은 시점
        self._last = None
        self._drag = ""                               # TURN · SHIFT, "" 이면 끌어도 안 움직인다
        self._glide = QTimer(self)
        self._glide.setInterval(self.CPU_FRAME_MS if self.light else self.FRAME_MS)
        self._glide.timeout.connect(self._step)
        self._rest = QTimer(self)                     # CPU 가 그릴 때 — 다음 그림까지 쉬는 시간
        self._rest.setSingleShot(True)
        self._rest.setInterval(self.CPU_FRAME_MS)
        self._rest.timeout.connect(self._draw_owed)
        self._owed = False
        self._labels = _Labels(self)

    @guarded
    def _draw_owed(self) -> None:
        if self._owed:
            self._redraw()

    def _redraw(self) -> None:
        if self.light:
            self._owed = self._rest.isActive()
            if self._owed:
                return
            self._rest.start()
        self.update()
        self._labels.update()

    @guarded
    def resizeEvent(self, event) -> None:  # noqa: N802
        super().resizeEvent(event)
        self._labels.setGeometry(self.rect())
        if not self._hand:
            self._camera = self._wanted_camera()

    # ---- 값 ---------------------------------------------------------------------
    @staticmethod
    def _wall_of(s: SceneState) -> Wall:
        return Wall(s.diameter / 2000.0, s.thickness / 1000.0, s.mount / 1000.0, max(s.height, 1.0) / 1000.0,
                    s.width / 1000.0)

    @staticmethod
    def _face_of(wall: Wall, s: SceneState) -> tuple[Wall, float]:
        """(검사면, 검사면 y 0 의 자리 [m]) — 옆면은 벽 그대로(모재 아래 끝), 상단면은 윗면의 바깥 가장자리."""
        if s.shape == "cylinder_top" and 0 < wall.thickness < wall.radius:
            return TopFace(wall.radius, wall.thickness, wall.bottom, wall.height), 0.0
        return wall, wall.bottom

    @guarded
    def set_state(self, state: SceneState) -> None:
        """새 값을 받는다. 값은 0.1 초마다 오므로 움직이는 것은 지금 그린 자리에서 새 자리까지 이어 그린다."""
        if state == self._target:
            return
        shown, now = self.state, time.monotonic()
        self._ease_from = {}
        if self.isVisible() and not self.light:
            for name, limit in self.EASED.items():
                old, new = getattr(shown, name), getattr(state, name)
                if old is None or new is None or old == new or (name == "spot" and shown.area != state.area):
                    continue
                if np.abs(np.subtract(new, old)).max() <= limit:
                    self._ease_from[name] = old
        # 앞 값이 온 뒤 걸린 만큼에 걸쳐 옮긴다 — 조금 길게 잡아 값이 늦게 와도 멈칫하지 않게.
        self._ease_s = min(max(now - self._changed_at, 0.1), 0.3) * 1.2
        self._target, self._ease_at, self._changed_at = state, now, now
        self._show(replace(state, **self._ease_from) if self._ease_from else state)
        if self._ease_from:
            self._run()

    def _ease(self, now: float) -> None:
        k = (now - self._ease_at) / self._ease_s
        if k >= 1.0:
            self._ease_from = {}
            self._show(self._target)
            return
        between = {}
        for name, old in self._ease_from.items():
            new = getattr(self._target, name)
            between[name] = (tuple(a + (b - a) * k for a, b in zip(old, new)) if isinstance(new, tuple)
                             else old + (new - old) * k)
        self._show(replace(self._target, **between))

    def _show(self, state: SceneState) -> None:
        old, self.state = self.state, state
        if state == old:
            return
        wall = self._wall_of(state)
        face = self._face_of(wall, state)
        if (wall, face) != (self.wall, (self.face, self.face_y0)):
            self.wall, (self.face, self.face_y0) = wall, face
            self._stale |= {"wall", "zones", "path", "trail"}
        if (state.zones, state.zone_status) != (old.zones, old.zone_status):
            self._stale.add("zones")
        if (state.area, state.path) != (old.area, old.path):
            self._stale |= {"path", "trail"}
        if state.trail != old.trail:
            self._stale.add("trail")
        if not self._hand:
            self._start_glide()
        self._redraw()

    # ---- 시점 -------------------------------------------------------------------
    @guarded
    def set_view(self, name: str) -> None:
        self._mode, self._hand = name, False
        self.set_drag("")
        self._start_glide()
        self.view_changed.emit(name)

    def set_drag(self, name: str) -> None:
        """끌기가 할 일을 정한다 — TURN · SHIFT · ""(잠금)."""
        self._drag, self._last = name, None
        self.setCursor(Qt.CursorShape.OpenHandCursor if name else Qt.CursorShape.ArrowCursor)
        self.drag_changed.emit(name)

    @guarded
    def snap_view(self) -> None:
        """미끄러지지 않고 바로 그 시점으로."""
        self._glide.stop()
        self._gliding, self._ease_from = False, {}
        self._show(self._target)
        self._camera = self._wanted_camera()
        self._redraw()

    def _wanted_camera(self) -> np.ndarray:
        """(방위 cos, 방위 sin, 올려본 각, 거리, 바라보는 점 x y z) — 각은 이음매에서 안 튀게 cos · sin 으로."""
        s, wall = self.state, self.wall
        mode = self._mode
        if mode == "자동":
            mode = "작업 구역" if s.scanning else "전체"
        vx = s.vehicle_x / 1000.0
        aspect = min(max(self.width(), 1) / max(self.height(), 1), 1.6)
        fit = 1.6 / max(aspect, 0.6)
        if mode == "작업 구역":
            x0, y0, w, h = (v / 1000.0 for v in s.area)
            x = x0 + w / 2
            distance = max(1.7, 2.1 * w, 2.5 * h) * fit
            if self.face is not wall:                 # 상단면 — 바깥에서 내려다본다
                out, turn, tilt = -self.face.up(x), self.WORK_TURN, 42.0
                target = self.face.point(x, y0 + h / 2)
            else:
                out, turn, tilt = wall.normal(x), self.WORK_TURN, 20.0
                target = wall.point(x, wall.bottom + y0 + h / 2, 0.16)
        elif mode == "위":
            out, turn, tilt = wall.normal(0.0 if wall.width <= 0 else wall.span / 2), 0.0, 88.0
            reach = (wall.radius if wall.width <= 0 else wall.span / 2) + s.vehicle_distance / 1000.0 + 1.0
            distance = reach * 2.9 + wall.top
            target = np.array([0, 0, 0.0]) if wall.width <= 0 else wall.point(wall.span / 2, 0.0, 0.0)
        else:
            out, turn, tilt = wall.normal(vx), self.WHOLE_TURN, 24.0
            # 차량 뒤끝부터 모재 가운데(큰 모재는 앞 1.8 m)까지를 담는다.
            top = max(wall.top, 2.9 + s.lift / 1000.0)
            behind = s.vehicle_distance / 1000.0 + 0.7
            depth = min(1.8, wall.radius * 1.6 if wall.radius > 0 else 0.6)
            distance = math.hypot((behind + depth) / 2, top / 2) / math.sin(math.radians(18.0)) * 0.9 * fit
            target = wall.point(vx, top * 0.47, (behind - depth) / 2)
        a = math.atan2(out[1], out[0]) + math.radians(turn)
        return np.array([math.cos(a), math.sin(a), tilt, distance, *target], float)

    def _start_glide(self) -> None:
        if not self._gliding and np.abs(self._wanted_camera() - self._camera).max() > 1e-3:
            self._gliding = True
            self._run()

    def _run(self) -> None:
        if not self._glide.isActive():
            self._stepped_at = time.monotonic()
            self._glide.start()

    @guarded
    def _step(self) -> None:
        """움직이는 동안의 한 장 — 장비 자리를 이어 옮기고 시점을 미끄러뜨린다. 둘 다 끝나면 멈춘다."""
        now = time.monotonic()
        passed, self._stepped_at = min(now - self._stepped_at, 0.2), now
        if not self.isVisible():
            self._ease_from = {}
            self._show(self._target)
            self._gliding = False
        if self._ease_from:
            self._ease(now)
        if self._gliding:
            gap = self._wanted_camera() - self._camera
            self._gliding = bool(np.abs(gap).max() >= 2e-3)
            self._camera = self._camera + gap * (1.0 - math.exp(-passed / self.GLIDE_S))
            self._redraw()
        if not (self._gliding or self._ease_from):
            self._glide.stop()

    def mousePressEvent(self, e) -> None:  # noqa: N802
        self._last = e.position() if self._drag else None

    @guarded
    def mouseMoveEvent(self, e) -> None:  # noqa: N802
        if self._last is None:
            return
        d = e.position() - self._last
        self._last = e.position()
        cam = self._camera
        a = math.atan2(cam[1], cam[0])
        if self._drag == TURN:
            a -= math.radians(d.x() * 0.4)
            cam[0], cam[1] = math.cos(a), math.sin(a)
            cam[2] = max(-5.0, min(89.0, cam[2] + d.y() * 0.4))
        else:
            step = cam[3] * 0.0014
            cam[4:7] += np.array([math.sin(a), -math.cos(a), 0.0]) * d.x() * step + [0, 0, d.y() * step]
        self._by_hand()

    def mouseReleaseEvent(self, _e) -> None:  # noqa: N802
        self._last = None

    def wheelEvent(self, e) -> None:  # noqa: N802
        self.zoom(0.999 ** e.angleDelta().y())

    @guarded
    def zoom(self, factor: float) -> None:
        self._camera[3] = max(0.6, min(80.0, self._camera[3] * factor))
        self._by_hand()

    def _by_hand(self) -> None:
        self._gliding = False
        if not self._hand:
            self._hand = True
            self.view_changed.emit("")
        self._redraw()

    # ---- OpenGL -----------------------------------------------------------------
    @guarded
    def initializeGL(self) -> None:  # noqa: N802
        self._meshes.clear()
        self._stale = {"wall", "zones", "path", "trail"}
        self._program = None
        self._gl = _functions(self.context())
        if self._gl is None:
            self.failed.emit("그래픽 드라이버가 OpenGL 2.1 을 지원하지 않습니다")
            return
        self.context().aboutToBeDestroyed.connect(self._release)
        self.renderer = str(self._gl.glGetString(GL_RENDERER) or "")
        log.info("3D 시작 · %s · %s", self.renderer, "CPU 가 그림(가볍게)" if self.light else "GPU 가 그림")
        program = QOpenGLShaderProgram()
        ok = (program.addShaderFromSourceCode(QOpenGLShader.ShaderTypeBit.Vertex, VERTEX)
              and program.addShaderFromSourceCode(QOpenGLShader.ShaderTypeBit.Fragment, FRAGMENT)
              and program.link())
        if not ok:
            self.failed.emit(f"3D 화면을 준비하지 못했습니다 — {program.log().strip()[:200]}")
            return
        self._program = program
        for name, vertices in self._model.items():
            self._meshes[name] = _Mesh(vertices)
        self._meshes["ball"] = _Mesh(sphere())
        self._meshes["floor"] = _Mesh(floor(12.0, 1.0))
        plate = box((QR_PLATE_DEPTH, QR_PLATE_WIDTH, QR_STAND_HEIGHT), (-QR_PLATE_DEPTH / 2, 0, QR_STAND_HEIGHT / 2))
        foot = box((0.16, QR_PLATE_WIDTH, 0.012), (-QR_PLATE_DEPTH / 2, 0, 0.006))
        self._meshes["qr_stand"] = _Mesh(np.concatenate([plate, foot]))
        self._meshes["qr_mark"] = _Mesh(box((0.002, QR_MARK, QR_MARK), (0.002, 0, QR_STAND_HEIGHT - 0.02 - QR_MARK / 2)))

    def _release(self) -> None:
        self.makeCurrent()
        for mesh in self._meshes.values():
            mesh.buffer.destroy()
        self._meshes.clear()
        self._program = None
        self.doneCurrent()

    def _put(self, name: str, vertices: np.ndarray) -> None:
        old = self._meshes.pop(name, None)
        if old is not None:
            old.buffer.destroy()
        if len(vertices):
            self._meshes[name] = _Mesh(vertices)

    def _refresh_meshes(self) -> None:
        s, wall, face, stale = self.state, self.wall, self.face, self._stale
        if "wall" in stale:
            self._put("wall", wall.body())
            self._put("pedestal", cylinder(PEDESTAL_RADIUS, wall.bottom) if wall.bottom > 0.01 else EMPTY)
        if "zones" in stale:
            gap = 0.004
            boxes = np.array([z[1:] for z in s.zones], float).reshape(-1, 4) / 1000.0
            boxes[:, 1::2] += self.face_y0
            status = np.array(s.zone_status, int)
            # 구역은 서로 겹친다(겹침 20 mm 등) — 겹친 곳에서 번쩍이지 않게 상태마다 다른 깊이에 둔다.
            for kind, out in ((PENDING, 0.002), (DONE, 0.004), (CURRENT, 0.006)):
                inner = boxes[status == kind] + [gap, gap, -gap, -gap]
                inner = inner[(inner[:, 2] > inner[:, 0]) & (inner[:, 3] > inner[:, 1])]
                self._put(f"zone{kind}", face.patches(inner, out))
            # 테두리 윗면에는 지금 층의 진행을 — 위에서 봐도 어디까지 했는지 보이게(예전 원주 그림 몫).
            now = boxes[status == CURRENT]
            level = (now[0, 1] if len(now) else boxes[:, 1].min()) if len(boxes) else 0.0
            here = np.abs(boxes[:, 1] - level) < 0.002
            for kind in ZONE:
                self._put(f"rim{kind}", wall.rim(boxes[here & (status == kind)][:, [0, 2]] + [gap, -gap])
                          if face is wall else EMPTY)
            lines = [face.line([(b[0], b[1]), (b[2], b[1]), (b[2], b[3]), (b[0], b[3])], 0.007, closed=True)
                     for b in boxes]
            self._put("zone_lines", np.concatenate(lines) if lines else EMPTY)
        x0, y0, w, h = (v / 1000.0 for v in s.area)
        y0 += self.face_y0
        if "path" in stale:
            self._put("area", face.patches([[x0, y0, x0 + w, y0 + h]], 0.008))
            self._put("area_line", face.line([(x0, y0), (x0 + w, y0), (x0 + w, y0 + h), (x0, y0 + h)], 0.010, True))
            self._put("path", face.line([(x0 + a / 1000.0, y0 + b / 1000.0) for a, b in s.path], 0.012))
        if "trail" in stale:
            self._put("trail", face.line([(x0 + a / 1000.0, y0 + b / 1000.0) for a, b in s.trail], 0.014))
        stale.clear()

    def _draw(self, name: str, color: str, model=None, *, alpha=1.0, lit=True, grow=0.0) -> None:
        mesh = self._meshes.get(name)
        if mesh is None:
            return
        p, c = self._program, QColor(color)
        p.setUniformValue(p.uniformLocation("model"), _qmatrix(model) if model is not None else QMatrix4x4())
        p.setUniformValue(p.uniformLocation("tint"), c.redF(), c.greenF(), c.blueF(), float(alpha))
        self._set_float("lit", 1.0 if lit else 0.0)
        self._set_float("grow", grow)
        mesh.buffer.bind()
        for location, offset in ((self._place, 0), (self._way, 12)):
            p.enableAttributeArray(location)
            p.setAttributeBuffer(location, GL_FLOAT, offset, 3, 24)
        self._gl.glDrawArrays(GL_TRIANGLES, 0, mesh.count)
        mesh.buffer.release()

    def _set_float(self, name: str, value: float) -> None:
        self._gl.glUniform1f(self._program.uniformLocation(name), float(value))

    def eye(self) -> np.ndarray:
        c, s, tilt, distance = self._camera[:4]
        size = math.hypot(c, s) or 1.0
        e = math.radians(tilt)
        return self._camera[4:7] + distance * np.array([math.cos(e) * c / size, math.cos(e) * s / size, math.sin(e)])

    def _view_matrix(self) -> QMatrix4x4:
        m = QMatrix4x4()
        m.perspective(36.0, max(self.width(), 1) / max(self.height(), 1), 0.08, 150.0)
        m.lookAt(QVector3D(*self.eye().tolist()), QVector3D(*self._camera[4:7].tolist()), QVector3D(0, 0, 1))
        return m

    @guarded
    def paintGL(self) -> None:  # noqa: N802
        gl, p = self._gl, self._program
        if gl is None or p is None:
            return
        self.pace.frame()
        self._refresh_meshes()
        s = self.state
        back = QColor(COLORS["background"])
        gl.glDisable(GL_SCISSOR_TEST)
        gl.glDisable(GL_CULL_FACE)
        gl.glDepthMask(True)
        gl.glDepthFunc(GL_LEQUAL)
        gl.glEnable(GL_DEPTH_TEST)
        gl.glEnable(GL_BLEND)
        gl.glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA)
        gl.glClearColor(back.redF(), back.greenF(), back.blueF(), 1.0)
        gl.glClear(GL_COLOR | GL_DEPTH)
        gl.glColorMask(True, True, True, False)        # 화면의 불투명도는 1 로 둔다 — 창에 얹힐 때 색이 깨지지 않게
        p.bind()
        p.setUniformValue(p.uniformLocation("eye"), QVector3D(*self.eye().tolist()))
        self._place, self._way = p.attributeLocation("place"), p.attributeLocation("way")
        self._matrix = self._view_matrix()
        p.setUniformValue(p.uniformLocation("view"), self._matrix)
        thin = self._camera[3] * 0.0009                # 선 굵기는 멀리서도 가까이서도 비슷하게 보이게
        self._draw("floor", GRID, lit=False, grow=thin)
        # 모재는 살짝 뒤로 민다 — 벽에 붙인 구역 · 경로가 파묻히지 않게.
        gl.glEnable(GL_POLYGON_OFFSET_FILL)
        gl.glPolygonOffset(1.0, 2.0)
        self._draw("wall", STEEL)
        gl.glDisable(GL_POLYGON_OFFSET_FILL)
        self._draw_pedestals()
        for kind, color in ZONE.items():
            self._draw(f"zone{kind}", color, alpha=0.92)
            self._draw(f"rim{kind}", color)
        self._draw("zone_lines", "#FFFFFF", lit=False, grow=thin * 0.7)
        stand = self._qr_stand_matrix()
        self._draw("qr_stand", QR_STAND, stand)
        self._draw("qr_mark", COLORS["text"], stand, lit=False)
        if s.area_shown:
            self._draw("area", "#FFFFFF", lit=False, alpha=0.55 if s.preview else 0.80)
        self._draw_robot()
        if s.area_shown:
            self._draw_scan(thin)
        for location in (self._place, self._way):
            p.disableAttributeArray(location)
        p.release()
        gl.glColorMask(True, True, True, True)
        gl.glDisable(GL_DEPTH_TEST)

    def _qr_stand_matrix(self) -> np.ndarray:
        """QR 스탠드 자리 — 검사면 x 0, 모재 아래 바닥. +x 가 차량 쪽이다."""
        wall = self.wall
        out = 0.0 if wall.bottom >= QR_STAND_HEIGHT + QR_GAP else 0.10
        m = np.eye(4)
        m[:3, 0], m[:3, 1], m[:3, 3] = wall.normal(0.0), wall.right(0.0), wall.point(0.0, 0.0, out)
        return m

    def _draw_pedestals(self) -> None:
        wall = self.wall
        if "pedestal" not in self._meshes:
            return
        inset = -wall.thickness / 2
        spots = ((np.arange(4) + 0.5) / 4 if wall.width <= 0 else np.array([0.15, 0.85])) * wall.span
        for x in spots:
            self._draw("pedestal", PEDESTAL, robot.translate(*wall.point(float(x), 0.0, inset)))

    def _draw_robot(self) -> None:
        s = self.state
        vehicle = self.wall.vehicle_matrix(s.vehicle_x / 1000.0, s.vehicle_distance / 1000.0)
        shift = s.base / 1000.0 - self._info["cad_base_height"]       # 조립도의 리프트 0 ↔ RCS 의 베이스 높이
        lift = s.lift / 1000.0
        self._draw("static", BODY["static"], vehicle)
        self._draw("outrigger", BODY["outrigger"], vehicle @ robot.translate(0, 0, -0.095 if s.outrigger else 0.0))
        for name, share in robot.LIFT_SHARE.items():
            self._draw(name, BODY[name], vehicle @ robot.translate(0, 0, (lift + shift) * share))
        base = (vehicle @ robot.translate(self._info["robot_base_in_vehicle"][0], 0.0, s.base / 1000.0 + lift)
                @ np.diag([-1.0, -1.0, 1.0, 1.0]))
        self._draw("base", BODY["base"], base)
        frames = robot.frames(s.joints)
        for k, frame in enumerate(frames, 1):
            self._draw(f"link{k}", BODY[f"link{k}"], base @ frame)
        self._draw("eoat", BODY["eoat"], base @ frames[-1])
        if s.holder in (5, 8):
            self._draw(f"holder{s.holder}", BODY[f"holder{s.holder}"], base @ frames[-1])

    def _draw_scan(self, thin: float) -> None:
        """작업 영역 · 경로 · 지나온 줄 · 현재 위치. 로봇에 가린 곳도 흐리게 비친다."""
        s, gl = self.state, self._gl
        parts = [("area_line", COLORS["primary_dark"], thin), ("path", COLORS["primary"], thin * 1.5),
                 ("trail", TRAIL, thin * 2.4)]
        for depth, alpha in ((GL_ALWAYS, 0.28), (GL_LEQUAL, 0.5 if s.preview else 1.0)):
            if depth == GL_ALWAYS and not self._area_faces_camera():
                continue
            gl.glDepthFunc(depth)
            gl.glDepthMask(depth != GL_ALWAYS)
            for name, color, width in parts:
                self._draw(name, color, lit=False, alpha=alpha, grow=width)
        if s.spot is not None:
            gl.glDepthFunc(GL_ALWAYS)
            place = robot.translate(*self._area_point(*s.spot, out=0.02))
            for color, scale in (("#FFFFFF", 0.0088), (COLORS["warning"], 0.0066)):
                self._draw("ball", color, place @ np.diag([*[self._camera[3] * scale] * 3, 1.0]), lit=False)
        gl.glDepthFunc(GL_LEQUAL)
        gl.glDepthMask(True)

    def _area_point(self, h_mm: float, v_mm: float, out: float = 0.0) -> np.ndarray:
        x0, y0, _w, _h = self.state.area
        return self.face.point((x0 + h_mm) / 1000.0, self.face_y0 + (y0 + v_mm) / 1000.0, out)

    def _area_faces_camera(self) -> bool:
        """작업 영역이 카메라를 향하는가 — 모재 뒤쪽이면 비쳐 보이지 않게 한다."""
        _x0, _y0, w, h = self.state.area
        middle = self._area_point(w / 2, h / 2)
        normal = self.face.normal((self.state.area[0] + w / 2) / 1000.0)
        return float((self.eye() - middle) @ normal) > 0

    # ---- 글자 -------------------------------------------------------------------
    def on_screen(self, point) -> QPointF | None:
        """월드 점 → 화면 자리. 카메라 뒤면 None."""
        v = self._matrix.map(QVector3D(*map(float, point)))
        toward = np.asarray(point, float) - self.eye()
        if float(toward @ (self._camera[4:7] - self.eye())) <= 0:
            return None
        return QPointF((v.x() + 1) / 2 * self.width(), (1 - v.y()) / 2 * self.height())

    @guarded
    def draw_labels(self, painter: QPainter) -> None:
        s = self.state
        self._matrix = self._view_matrix()
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.setFont(QFont("Malgun Gothic", 9, 700))
        _x0, _y0, w, h = s.area
        if s.area_shown and s.area_name and self._area_faces_camera():
            self._tag(painter, self._area_point(w / 2, h, 0.02), s.area_name, COLORS["warning"])

    def _tag(self, painter: QPainter, point, text: str, color: str) -> None:
        at = self.on_screen(point)
        if at is None:
            return
        size = painter.fontMetrics().size(0, text)
        box = QRectF(at.x() - size.width() / 2 - 7, at.y() - size.height() - 12,
                     size.width() + 14, size.height() + 6)
        painter.setPen(QPen(QColor(color), 1.5))
        painter.setBrush(QColor(255, 255, 255, 235))
        painter.drawRoundedRect(box, 5, 5)
        painter.setPen(QColor(COLORS["text"]))
        painter.drawText(box, Qt.AlignmentFlag.AlignCenter, text)
