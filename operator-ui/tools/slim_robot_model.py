"""3D 시험판의 로봇 · 차량 메시를 가볍게 한다 — GPU 가 없는 PC 에서도 그리게(2026-12-30).

    python3 operator-ui/tools/slim_robot_model.py simulation/data/model.npz \
        operator-ui/src/smr_operator_ui_opengl/data/robot_model.npz

차례대로
  1. 로봇팔의 호스 밴드(UR.BAND)를 뺀다 — 호스는 그리지 않아 밴드만 떠 보인다.
  2. CELL 보다 가까운 꼭짓점을 하나로 모은다 — 나사 · 모따기가 없어진다.
  3. 묶음을 사방에서 그려 보고 한 번도 안 보인 삼각형(제어함 속 · 겹친 면)을 뺀다.
  4. 평평한 곳의 삼각형을 합친다 — 면이 BEND 보다 어긋나지 않는 데까지.
  5. 차량을 조립한 채 리프트를 바꿔 가며 그려 보고, 틈으로 어쩌다 보이는 것(마스트 속)을 뺀다.
화면(DISPLAY)과 OpenGL 이 있어야 한다. 1분쯤 걸린다.
"""

from __future__ import annotations

import heapq
import sys
from collections import defaultdict
from multiprocessing import Pool

import numpy as np
from PyQt6.QtCore import QSize
from PyQt6.QtGui import QGuiApplication, QImage, QMatrix4x4, QOffscreenSurface, QOpenGLContext
from PyQt6.QtOpenGL import (
    QOpenGLBuffer, QOpenGLFramebufferObject, QOpenGLShader, QOpenGLShaderProgram, QOpenGLVersionFunctionsFactory,
    QOpenGLVersionProfile,
)

#: 꼭짓점을 모으는 칸 [m]
CELL = {"static": 0.006, "stage1": 0.005, "stage2": 0.005, "carriage": 0.005}
CELL_ELSE = 0.003
#: 차량 · 마스트는 아래에서 올려다볼 일이 없다(시점은 −5° 까지).
FROM_ABOVE = {"static", "stage1", "stage2", "carriage"}
PIXELS, DIRECTIONS = 2048, 90
#: 합친 면이 원래 면에서 어긋나도 되는 거리 [m]
BEND = {"static": 0.004, "stage1": 0.004, "stage2": 0.004, "carriage": 0.004, "eoat": 0.0015, "holder5": 0.0015,
        "holder8": 0.0015}
BEND_ELSE = 0.002
#: 호스 밴드가 붙은 마디 — 가장 큰 덩어리(팔)만 남긴다.
BANDED = {"link2", "link3"}
#: 조립한 채 볼 때의 리프트 [m] 와, 이 비율보다 적은 방향에서만 보이면 빼는 한도.
LIFTS = (0.08, 1.4, 4.4)
SHARE = {"static": 0.0, "stage1": 1 / 3, "stage2": 2 / 3, "carriage": 1.0}
RARELY = 0.04

VERTEX = """
#version 120
attribute vec3 place;
attribute vec3 mark;
uniform mat4 view;
varying vec3 tint;
void main() { tint = mark; gl_Position = view * vec4(place, 1.0); }
"""
FRAGMENT = """
#version 120
varying vec3 tint;
void main() { gl_FragColor = vec4(tint, 1.0); }
"""


def weld(v: np.ndarray, t: np.ndarray, cell: float) -> tuple[np.ndarray, np.ndarray]:
    """칸마다 꼭짓점 하나(그 칸 꼭짓점의 평균)로 모으고, 납작해진 · 똑같은 삼각형을 뺀다."""
    _key, where = np.unique(np.round(v / cell).astype(np.int64), axis=0, return_inverse=True)
    where = where.ravel()
    count = np.bincount(where)
    v = np.stack([np.bincount(where, v[:, k]) / count for k in range(3)], axis=1)
    t = where[t]
    t = t[(t[:, 0] != t[:, 1]) & (t[:, 1] != t[:, 2]) & (t[:, 0] != t[:, 2])]
    _same, first = np.unique(np.sort(t, axis=1), axis=0, return_index=True)
    return v, t[np.sort(first)]


def biggest_piece(v: np.ndarray, t: np.ndarray) -> np.ndarray:
    """이어진 덩어리 가운데 가장 긴 것의 삼각형만."""
    _key, where = np.unique(np.round(v / 0.0005).astype(np.int64), axis=0, return_inverse=True)
    joined = where.ravel()[t]
    label = np.arange(joined.max() + 1)
    while True:
        low = label[joined].min(axis=1)
        new = label.copy()
        for k in range(3):
            np.minimum.at(new, joined[:, k], low)
        new = new[new]
        if (new == label).all():
            break
        label = new
    piece = label[joined[:, 0]]
    names = np.unique(piece)
    size = [np.linalg.norm(np.ptp(v[t[piece == n]].reshape(-1, 3), axis=0)) for n in names]
    return t[piece == names[int(np.argmax(size))]]


def flatten(job) -> tuple[np.ndarray, np.ndarray]:
    """모서리를 접어 삼각형을 줄인다(Garland-Heckbert) — 접은 점이 둘레 면들에서 bend 보다 멀어지면 접지 않는다."""
    v, t, bend = job
    place = [tuple(p) for p in v.tolist()]
    faces = [list(f) for f in t.tolist()]
    around = defaultdict(set)
    edges = defaultdict(int)
    cost = [[0.0] * 10 for _ in place]

    def cross(a, b):
        return a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]

    def minus(a, b):
        return a[0] - b[0], a[1] - b[1], a[2] - b[2]

    def normal(a, b, c):
        n = cross(minus(b, a), minus(c, a))
        size = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]) ** 0.5
        return None if size < 1e-12 else (n[0] / size, n[1] / size, n[2] / size)

    def add_plane(corners, n, at):
        d = -(n[0] * at[0] + n[1] * at[1] + n[2] * at[2])
        x, y, z = n
        plane = (x * x, x * y, x * z, x * d, y * y, y * z, y * d, z * z, z * d, d * d)
        for c in corners:
            q = cost[c]
            for i in range(10):
                q[i] += plane[i]

    def price(q, p):
        x, y, z = p
        return (q[0] * x * x + 2 * q[1] * x * y + 2 * q[2] * x * z + 2 * q[3] * x + q[4] * y * y + 2 * q[5] * y * z
                + 2 * q[6] * y + q[7] * z * z + 2 * q[8] * z + q[9])

    normals = {}
    for i, f in enumerate(faces):
        n = normals[i] = normal(*(place[c] for c in f))
        for c in f:
            around[c].add(i)
        for a, b in ((f[0], f[1]), (f[1], f[2]), (f[2], f[0])):
            edges[min(a, b), max(a, b)] += 1
        if n:
            add_plane(f, n, place[f[0]])
    for i, f in enumerate(faces):                     # 열린 가장자리는 제자리에 둔다
        for a, b in ((f[0], f[1]), (f[1], f[2]), (f[2], f[0])):
            if edges[min(a, b), max(a, b)] == 1 and normals[i]:
                n = cross(minus(place[b], place[a]), normals[i])
                size = (n[0] ** 2 + n[1] ** 2 + n[2] ** 2) ** 0.5
                if size > 1e-9:
                    add_plane((a, b), (n[0] / size, n[1] / size, n[2] / size), place[a])

    stamp = [0] * len(place)
    heap, limit = [], bend * bend

    def offer(a, b):
        q = [x + y for x, y in zip(cost[a], cost[b])]
        pa, pb = place[a], place[b]
        middle = ((pa[0] + pb[0]) / 2, (pa[1] + pb[1]) / 2, (pa[2] + pb[2]) / 2)
        worth, where = min((price(q, p), p) for p in (pa, pb, middle))
        if worth <= limit:
            heapq.heappush(heap, (worth, a, b, stamp[a], stamp[b], where))

    for a, b in edges:
        offer(a, b)
    while heap:
        _worth, a, b, sa, sb, where = heapq.heappop(heap)
        if stamp[a] != sa or stamp[b] != sb:
            continue
        shared = around[a] & around[b]
        turned = False
        for i in (around[a] | around[b]) - shared:    # 뒤집히거나 바늘이 되는 면이 생기면 접지 않는다
            old = normals[i]
            new = normal(*(where if c in (a, b) else place[c] for c in faces[i]))
            if old and (new is None or old[0] * new[0] + old[1] * new[1] + old[2] * new[2] < 0.5):
                turned = True
                break
        if turned:
            continue
        place[a] = where
        cost[a] = [x + y for x, y in zip(cost[a], cost[b])]
        stamp[a] += 1
        stamp[b] = -1
        for i in shared:
            for c in faces[i]:
                around[c].discard(i)
            faces[i] = None
        for i in around.pop(b, ()):
            faces[i] = [a if c == b else c for c in faces[i]]
            around[a].add(i)
        near = set()
        for i in around[a]:
            normals[i] = normal(*(place[c] for c in faces[i]))
            near.update(faces[i])
        near.discard(a)
        for c in near:
            offer(a, c)
    return np.array(place), np.array([f for f in faces if f is not None], int).reshape(-1, 3)


def directions(above: bool) -> np.ndarray:
    k = np.arange(DIRECTIONS) + 0.5
    z = 1 - 2 * k / DIRECTIONS
    if above:
        z = 1 - 1.12 * k / DIRECTIONS
    a = np.pi * (1 + 5 ** 0.5) * k
    r = np.sqrt(np.maximum(0, 1 - z * z))
    return np.stack([r * np.cos(a), r * np.sin(a), z], axis=1)


class Looker:
    def __init__(self) -> None:
        self.context = QOpenGLContext()
        self.surface = QOffscreenSurface()
        self.surface.create()
        if not self.context.create() or not self.context.makeCurrent(self.surface):
            raise SystemExit("OpenGL 을 시작할 수 없습니다")
        profile = QOpenGLVersionProfile()
        profile.setVersion(2, 1)
        self.gl = QOpenGLVersionFunctionsFactory.get(profile, self.context)
        self.target = QOpenGLFramebufferObject(QSize(PIXELS, PIXELS), QOpenGLFramebufferObject.Attachment.Depth)
        self.program = QOpenGLShaderProgram()
        self.program.addShaderFromSourceCode(QOpenGLShader.ShaderTypeBit.Vertex, VERTEX)
        self.program.addShaderFromSourceCode(QOpenGLShader.ShaderTypeBit.Fragment, FRAGMENT)
        assert self.program.link(), self.program.log()

    def seen(self, tri: np.ndarray, above: bool) -> np.ndarray:
        """삼각형마다 보인 방향의 수."""
        gl, p = self.gl, self.program
        number = np.arange(1, len(tri) + 1)
        mark = np.stack([number & 255, number >> 8 & 255, number >> 16], axis=1) / 255.0
        data = np.concatenate([tri.reshape(-1, 3), np.repeat(mark, 3, axis=0)], axis=1).astype(np.float32).tobytes()
        buffer = QOpenGLBuffer(QOpenGLBuffer.Type.VertexBuffer)
        buffer.create()
        buffer.bind()
        buffer.allocate(data, len(data))
        self.target.bind()
        p.bind()
        for name, offset in (("place", 0), ("mark", 12)):
            p.enableAttributeArray(name)
            p.setAttributeBuffer(name, 0x1406, offset, 3, 24)
        low, high = tri.reshape(-1, 3).min(0), tri.reshape(-1, 3).max(0)
        middle, reach = (low + high) / 2, float(np.linalg.norm(high - low)) / 2 * 1.01
        out = np.zeros(len(tri) + 1, int)
        for d in directions(above):
            side = np.cross([0, 0, 1.0] if abs(d[2]) < 0.9 else [1.0, 0, 0], d)
            side /= np.linalg.norm(side)
            m = np.eye(4)
            m[:3, :3] = np.stack([side, np.cross(d, side), -d]) / reach
            m[:3, 3] = -m[:3, :3] @ middle
            gl.glViewport(0, 0, PIXELS, PIXELS)
            gl.glDisable(0x0BE2)
            gl.glDisable(0x0BD0)
            gl.glEnable(0x0B71)
            gl.glClearColor(0.0, 0.0, 0.0, 1.0)
            gl.glClear(0x4100)
            p.setUniformValue(p.uniformLocation("view"), QMatrix4x4(*m.ravel().tolist()))
            gl.glDrawArrays(0x0004, 0, len(tri) * 3)
            image = self.target.toImage().convertToFormat(QImage.Format.Format_RGBX8888)
            bits = image.constBits()
            bits.setsize(image.sizeInBytes())
            pixels = np.frombuffer(bits, np.uint32) & 0xFFFFFF
            here = np.zeros(len(out), bool)
            here[pixels] = True
            out += here
        self.target.release()
        buffer.destroy()
        return out[1:]


def main() -> None:
    source, result = sys.argv[1:3]
    app = QGuiApplication(sys.argv[:1])
    looker = Looker()
    with np.load(source) as f:
        data = {k: f[k] for k in f.files}
    names = [k[:-2] for k in data if k.endswith("_t")]
    before = {n: len(data[f"{n}_t"]) for n in names}
    mesh = {}
    for name in names:
        v, t = data[f"{name}_v"].astype(float), data[f"{name}_t"]
        if name in BANDED:
            t = biggest_piece(v, t)
        v, t = weld(v, t, CELL.get(name, CELL_ELSE))
        mesh[name] = v, t[looker.seen(v[t], name in FROM_ABOVE) > 0]
    with Pool(4) as pool:
        done = pool.map(flatten, [(*mesh[n], BEND.get(n, BEND_ELSE)) for n in names], chunksize=1)
    mesh = dict(zip(names, done))
    body = [n for n in names if n in SHARE]
    times = 0
    for lift in LIFTS:
        times = times + looker.seen(np.concatenate([mesh[n][0][mesh[n][1]] + [0, 0, lift * SHARE[n]] for n in body]), True)
    keep = np.split(times >= RARELY * DIRECTIONS * len(LIFTS), np.cumsum([len(mesh[n][1]) for n in body])[:-1])
    for name, rows in zip(body, keep):
        mesh[name] = mesh[name][0], mesh[name][1][rows]
    for name, (v, t) in mesh.items():
        used, where = np.unique(t, return_inverse=True)
        data[f"{name}_v"], data[f"{name}_t"] = v[used].astype(np.float32), where.reshape(-1, 3).astype(np.int32)
        print(f"{name:10} {before[name]:7} → {len(t):6}")
    after = sum(len(t) for _v, t in mesh.values())
    np.savez_compressed(result, **data)
    print(f"{'모두':10} {sum(before.values()):7} → {after:6}")
    looker.context.doneCurrent()
    del looker, app


if __name__ == "__main__":
    main()
