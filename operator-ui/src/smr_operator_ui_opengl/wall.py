"""모재 벽 — 검사면 좌표(x 둘레 방향 · y 높이 [mm])와 3D 좌표 [m] 사이의 셈, 그리고 그릴 도형.

월드: z 위(바닥 0). 원통 · 곡판은 원통 축이 원점, 지름 0(평면)은 벽이 x = 0 평면이다. 검사면 x 는 밖에서 벽을
마주 보고 왼쪽 → 오른쪽(위에서 보면 반시계)이 + 다 — ERUT x, 차량이 도는 방향과 같다.
도형은 (N, 6) float32 — 자리 3 + 법선 3. 선은 법선 자리에 「굵기 방향」이 들어가고 굵기는 그릴 때 정한다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

#: 곡면을 나누는 각도 [rad]
STEP = math.radians(2.5)
EMPTY = np.zeros((0, 6), np.float32)


@dataclass(frozen=True)
class Wall:
    radius: float          # 바깥 반지름 [m], 0 = 평면
    thickness: float       # [m]
    bottom: float          # 아래 끝 바닥 높이 [m] = 거치 높이
    height: float          # [m]
    width: float = 0.0     # 곡판 · 평판 가로 [m], 0 = 한 바퀴

    @property
    def top(self) -> float:
        return self.bottom + self.height

    @property
    def span(self) -> float:
        """검사면 x 의 길이 [m]."""
        return self.width if self.width > 0 else 2 * math.pi * self.radius

    def normal(self, x) -> np.ndarray:
        """x [m] 자리의 바깥 방향."""
        x = np.asarray(x, float)
        if self.radius <= 0:
            return np.stack([np.ones_like(x), np.zeros_like(x), np.zeros_like(x)], axis=-1)
        a = x / self.radius
        return np.stack([np.cos(a), np.sin(a), np.zeros_like(a)], axis=-1)

    def right(self, x) -> np.ndarray:
        """x 가 커지는 방향."""
        n = self.normal(x)
        return np.stack([-n[..., 1], n[..., 0], n[..., 2]], axis=-1)

    def up(self, x) -> np.ndarray:
        """y 가 커지는 방향."""
        return np.broadcast_to(np.array([0.0, 0.0, 1.0]), self.normal(x).shape)

    def point(self, x, z, out=0.0) -> np.ndarray:
        """검사면 (x [m], 바닥 높이 z [m]) 에서 밖으로 out [m] 떨어진 점."""
        x, z = np.broadcast_arrays(np.asarray(x, float), np.asarray(z, float))
        p = self.normal(x) * (self.radius + out)
        if self.radius <= 0:
            p = p + np.stack([np.zeros_like(x), x, np.zeros_like(x)], axis=-1)
        p[..., 2] = z
        return p

    def steps(self, length: float) -> int:
        return 1 if self.radius <= 0 else max(1, math.ceil(length / self.radius / STEP))

    # ---- 도형 -------------------------------------------------------------------
    def body(self) -> np.ndarray:
        """모재 — 바깥면 · 안쪽면 · 위아래 테두리(두께) · 곡판이면 양 옆."""
        x = np.linspace(0.0, self.span, self.steps(self.span) + 1)
        n = self.normal(x)
        inner = -min(self.thickness, self.radius if self.radius > 0 else self.thickness)
        parts = [_strip(self.point(x, self.bottom), self.point(x, self.top), n),
                 _strip(self.point(x, self.bottom, inner), self.point(x, self.top, inner), -n)]
        up = np.tile([0.0, 0.0, 1.0], (len(x), 1))
        for z, d in ((self.top, up), (self.bottom, -up)):
            parts.append(_strip(self.point(x, z, inner), self.point(x, z), d))
        if self.width > 0:
            for edge, sign in ((0.0, -1.0), (self.span, 1.0)):
                depth = np.array([inner, 0.0])
                low = np.stack([self.point(edge, self.bottom, o) for o in depth])
                high = np.stack([self.point(edge, self.top, o) for o in depth])
                parts.append(_strip(low, high, np.tile(self.right(edge) * sign, (2, 1))))
        return np.concatenate(parts)

    def patches(self, boxes: np.ndarray, out: float = 0.002) -> np.ndarray:
        """사각형들 (M, 4) [x0, z0, x1, z1] [m] 을 벽에 붙인 면으로."""
        boxes = np.asarray(boxes, float).reshape(-1, 4)
        if not len(boxes):
            return EMPTY
        k = self.steps(float((boxes[:, 2] - boxes[:, 0]).max()))
        t = np.arange(k) / k
        x0 = (boxes[:, 0:1] + (boxes[:, 2:3] - boxes[:, 0:1]) * t).ravel()
        x1 = (boxes[:, 0:1] + (boxes[:, 2:3] - boxes[:, 0:1]) * (t + 1 / k)).ravel()
        z0, z1 = np.repeat(boxes[:, 1], k), np.repeat(boxes[:, 3], k)
        corner = [(x0, z0), (x1, z0), (x1, z1), (x0, z0), (x1, z1), (x0, z1)]
        p = np.stack([self.point(x, z, out) for x, z in corner], axis=1)
        n = np.stack([self.normal(x) for x, _z in corner], axis=1)
        return np.concatenate([p, n], axis=-1).reshape(-1, 6).astype(np.float32)

    def rim(self, spans: np.ndarray, lift: float = 0.004) -> np.ndarray:
        """윗면 테두리의 조각들 (M, 2) [x0, x1] [m]."""
        inner = -min(self.thickness, self.radius if self.radius > 0 else self.thickness)
        parts = [EMPTY]
        for x0, x1 in np.asarray(spans, float).reshape(-1, 2):
            if x1 > x0:
                x = np.linspace(x0, x1, self.steps(x1 - x0) + 1)
                up = np.tile([0.0, 0.0, 1.0], (len(x), 1))
                parts.append(_strip(self.point(x, self.top + lift, inner), self.point(x, self.top + lift), up))
        return np.concatenate(parts)

    def line(self, points, out: float = 0.004, closed: bool = False) -> np.ndarray:
        """꺾은선 [(x, z) [m], …] 을 벽에 붙인 띠로."""
        pts = [tuple(map(float, p)) for p in points]
        if closed and pts:
            pts.append(pts[0])
        a, b = [], []
        for (x0, z0), (x1, z1) in zip(pts, pts[1:]):
            if x0 == x1 and z0 == z1:
                continue
            k = self.steps(abs(x1 - x0))
            t = np.linspace(0.0, 1.0, k + 1)
            xs, zs = x0 + (x1 - x0) * t, z0 + (z1 - z0) * t
            a += list(zip(xs[:-1], zs[:-1]))
            b += list(zip(xs[1:], zs[1:]))
        if not a:
            return EMPTY
        a, b = np.array(a), np.array(b)
        d = (b - a) / np.linalg.norm(b - a, axis=1, keepdims=True)
        side = np.stack([-d[:, 1], d[:, 0]], axis=1)
        corner = ((a, -d - side), (b, d - side), (b, d + side), (a, -d - side), (b, d + side), (a, -d + side))
        rows = []
        for p, grow in corner:
            vector = self.right(p[:, 0]) * grow[:, 0:1] + self.up(p[:, 0]) * grow[:, 1:2]
            rows.append(np.concatenate([self.point(p[:, 0], p[:, 1], out), vector], axis=1))
        return np.stack(rows, axis=1).reshape(-1, 6).astype(np.float32)

    def vehicle_matrix(self, x: float, distance: float) -> np.ndarray:
        """검사면 x [m] 앞에 벽을 보고 선 차량(중심이 벽에서 distance [m]) → 월드."""
        forward = -self.normal(x)
        m = np.eye(4)
        m[:3, 0], m[:3, 1], m[:3, 2] = forward, np.cross([0, 0, 1.0], forward), (0, 0, 1)
        m[:3, 3] = self.point(x, 0.0, distance)
        return m


@dataclass(frozen=True)
class TopFace(Wall):
    """원통 상단면 — x 는 벽 두께 한가운데 원을 따라, y 는 바깥 가장자리 0 → 안쪽(ERUT cylinder_top). 구역 · 경로만 그린다."""

    @property
    def middle(self) -> float:
        """벽 두께 한가운데 원의 반지름 [m]."""
        return self.radius - self.thickness / 2

    def _outward(self, x) -> np.ndarray:
        a = np.asarray(x, float) / self.middle
        return np.stack([np.cos(a), np.sin(a), np.zeros_like(a)], axis=-1)

    def normal(self, x) -> np.ndarray:
        return np.broadcast_to(np.array([0.0, 0.0, 1.0]), self._outward(x).shape)

    def right(self, x) -> np.ndarray:
        n = self._outward(x)
        return np.stack([-n[..., 1], n[..., 0], n[..., 2]], axis=-1)

    def up(self, x) -> np.ndarray:
        return -self._outward(x)

    def point(self, x, y, out=0.0) -> np.ndarray:
        x, y = np.broadcast_arrays(np.asarray(x, float), np.asarray(y, float))
        p = self._outward(x) * (self.radius - y)[..., None]
        p[..., 2] = self.top + out
        return p

    def steps(self, length: float) -> int:
        return max(1, math.ceil(length / self.middle / STEP))


def _strip(low: np.ndarray, high: np.ndarray, normal: np.ndarray) -> np.ndarray:
    """아래 · 위 점줄 사이를 삼각형으로."""
    p = np.stack([low[:-1], low[1:], high[1:], low[:-1], high[1:], high[:-1]], axis=1)
    n = np.stack([normal[:-1], normal[1:], normal[1:], normal[:-1], normal[1:], normal[:-1]], axis=1)
    return np.concatenate([p, n], axis=-1).reshape(-1, 6).astype(np.float32)


def cylinder(radius: float, height: float, steps: int = 24) -> np.ndarray:
    """바닥에 선 원기둥(윗면 포함) — 받침대."""
    a = np.linspace(0, 2 * math.pi, steps + 1)
    n = np.stack([np.cos(a), np.sin(a), np.zeros_like(a)], axis=1)
    low, high = n * radius, n * radius + [0, 0, height]
    up = np.tile([0.0, 0.0, 1.0], (len(a), 1))
    return np.concatenate([_strip(low, high, n), _strip(np.tile([0, 0, height], (len(a), 1)), high, up)])


def box(size, center) -> np.ndarray:
    """축에 나란한 상자 — QR 스탠드."""
    half, center = np.asarray(size, float) / 2, np.asarray(center, float)
    parts = []
    for axis in range(3):
        u, v = np.eye(3)[(axis + 1) % 3], np.eye(3)[(axis + 2) % 3]
        for sign in (-1.0, 1.0):
            n = np.eye(3)[axis] * sign
            low = np.stack([(n - u - v) * half, (n + u - v) * half]) + center
            high = np.stack([(n - u + v) * half, (n + u + v) * half]) + center
            parts.append(_strip(low, high, np.tile(n, (2, 1))))
    return np.concatenate(parts)


def sphere(steps: int = 12) -> np.ndarray:
    """반지름 1 인 공 — 현재 위치."""
    lat = np.linspace(-math.pi / 2, math.pi / 2, steps + 1)
    lon = np.linspace(0, 2 * math.pi, steps * 2 + 1)
    ring = [np.stack([np.cos(b) * np.cos(lon), np.cos(b) * np.sin(lon), np.full_like(lon, np.sin(b))], axis=1)
            for b in lat]
    parts = [_strip(a, b, b) for a, b in zip(ring, ring[1:])]
    out = np.concatenate(parts)
    out[:, 3:] = out[:, :3]
    return out


def floor(size: float, cell: float) -> np.ndarray:
    """바닥 격자선(띠)."""
    n = int(size / cell)
    rows = []
    for i in range(-n, n + 1):
        for axis in (0, 1):
            a, b = np.zeros(3), np.zeros(3)
            a[axis] = b[axis] = i * cell
            a[1 - axis], b[1 - axis] = -n * cell, n * cell
            w = np.zeros(3)
            w[axis] = 1.0
            for p, s in ((a, -1), (b, -1), (b, 1), (a, -1), (b, 1), (a, 1)):
                rows.append(np.concatenate([p, w * s]))
    return np.array(rows, np.float32)
