"""로봇 · 차량 메시와 CS612 정 · 역기구학. 시뮬레이터(dusan_ws/simulation)의 값과 메시를 가져왔다.

길이 m, 각 rad. 메시 좌표: 차량 묶음은 차량 좌표(x 벽 쪽 · y 벽을 보고 왼쪽 · z 위, 원점 = 차량 중심 바닥),
로봇 묶음은 각 관절 틀. DH 는 설명서 값에 현장 관절값 ↔ pose 11쌍으로 맞춘 보정을 더했다(1.1 mm 안).
"""

from __future__ import annotations

import json
import math
from importlib.resources import files

import numpy as np

_H = math.pi / 2
#: (alpha, a, d)
DH = ((0.0, 0.0, 0.193 - 0.00606), (_H, 0.0008, 0.0), (0.0, -0.615 + 0.00115, 0.0),
      (0.0, -0.571 - 0.00305, 0.1775 - 0.00058), (_H, 0.00051, 0.118 + 0.00043),
      (-_H, 0.00036, 0.1103 + 0.00095))
#: 펜던트 Home_joint(v7) — 로봇에서 관절값을 못 받을 때 그리는 자세.
HOME_JOINTS = (-2.949, -1.648, -2.664, -1.95, -1.378, -0.001)
#: 플랜지 → 홀더 앞면 [m] (EOAT 종류별, 태스크 값)
HOLDER_FACE = {8: 0.265, 5: 0.245}
#: 리프트를 따라 오르는 비율(마스트 3단)
LIFT_SHARE = {"stage1": 1 / 3, "stage2": 2 / 3, "carriage": 1.0}


def translate(x: float, y: float, z: float) -> np.ndarray:
    m = np.eye(4)
    m[:3, 3] = x, y, z
    return m


def frames(q) -> list[np.ndarray]:
    """베이스 → 관절 틀 6개. 마지막이 플랜지."""
    out, m = [], np.eye(4)
    for (alpha, a, d), th in zip(DH, q):
        ca, sa, c, s = math.cos(alpha), math.sin(alpha), math.cos(th), math.sin(th)
        m = m @ np.array([[c, -s, 0, a], [ca * s, ca * c, -sa, -sa * d], [sa * s, sa * c, ca, ca * d], [0, 0, 0, 1.0]])
        out.append(m)
    return out


def solve(target: np.ndarray, near) -> tuple[float, ...] | None:
    """near 에서 가장 가까운 역기구학 해(시연용). 못 찾으면 None."""
    q = np.array(near, float)
    for _ in range(60):
        fr = frames(q)
        end = fr[-1]
        rot = target[:3, :3] @ end[:3, :3].T
        w = np.array([rot[2, 1] - rot[1, 2], rot[0, 2] - rot[2, 0], rot[1, 0] - rot[0, 1]]) / 2
        err = np.concatenate([target[:3, 3] - end[:3, 3], w])
        if np.abs(err).max() < 1e-4:
            return tuple(float(v) for v in q)
        jac = np.zeros((6, 6))
        for i, f in enumerate(fr):
            jac[:3, i] = np.cross(f[:3, 2], end[:3, 3] - f[:3, 3])
            jac[3:, i] = f[:3, 2]
        step = np.linalg.solve(jac.T @ jac + 1e-4 * np.eye(6), jac.T @ err)
        q = q + step * min(1.0, 0.4 / max(np.abs(step).max(), 1e-9))
    return None


def load_model() -> tuple[dict[str, np.ndarray], dict]:
    """{이름: (N, 6) float32 — 삼각형 꼭짓점과 면 법선}, info."""
    with files("smr_operator_ui_opengl.data").joinpath("robot_model.npz").open("rb") as f:
        data = np.load(f)
        info = json.loads(str(data["info"]))
        raw = {k[:-2]: (data[k], data[k[:-2] + "_t"]) for k in data.files if k.endswith("_v")}
    out = {}
    for name, (v, t) in raw.items():
        tri = v[t]
        normal = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        normal /= np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-12)
        out[name] = np.concatenate([tri.reshape(-1, 3), np.repeat(normal, 3, axis=0)], axis=1).astype(np.float32)
    return out, info
