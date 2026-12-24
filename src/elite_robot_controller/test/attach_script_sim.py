"""그리퍼 부착 스크립트를 파이썬으로 옮겨 한 번 돌려 보는 작은 로봇 — 플랜지 자세와 센서만 흉내 낸다."""

import numpy as np


def _rot(rv):
    """로봇 자세의 회전 [rx, ry, rz] — Elite 는 RPY(Rz·Ry·Rx)다."""
    (cx, sx), (cy, sy), (cz, sz) = ((np.cos(a), np.sin(a)) for a in rv)
    return (np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
            @ np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
            @ np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]]))


def _mat(p):
    m = np.eye(4)
    m[:3, :3], m[:3, 3] = _rot(p[3:]), p[:3]
    return m


def _pose(m):
    r = m[:3, :3]
    return [*m[:3, 3], np.arctan2(r[2, 1], r[2, 2]), np.arcsin(-r[2, 0]),
            np.arctan2(r[1, 0], r[0, 0])]


def to_python(script):
    """스크립트에서 end 줄만 뺀다 — 들여쓰기는 이미 파이썬과 같다."""
    return "\n".join(line for line in script.splitlines() if line.strip() != "end")


def run_attach(script, home, contact, wall, touch_di, limit_at=None):
    """(365 값, 전진을 시작한 자리에서 툴 +Z 로 간 거리 [m]) 를 돌려준다.

    wall 은 센서가 켜지는 거리다 — None 이면 벽이 없고, -1 이면 늘 켜져 있다.
    """
    state = {"pose": [-0.4, 0.0, 0.1, *contact[3:]], "q": list(home),
             "seek_from": None, "out": None,
             "threading": False, "goal": None, "v": 0.0}

    def depth():
        start = state["seek_from"]
        if start is None:
            return None
        return float((np.linalg.inv(_mat(start)) @ _mat(state["pose"]))[2, 3])

    def sensor(n):
        if wall == -1.0:
            return n == touch_di
        d = depth()
        if d is None:
            return False
        if n == touch_di:
            return wall is not None and d >= wall
        return limit_at is not None and n == 2 and d >= limit_at

    def movel(p, a, v):
        if state["threading"]:                  # 스레드가 띄운 movel — sync() 마다 조금씩 간다
            state["seek_from"], state["goal"], state["v"] = list(state["pose"]), list(p), v
        else:
            state["pose"] = list(p)

    def movej(q, a, v):
        state["q"] = list(q)

    def start_thread(function, args, detach_mode):
        state["threading"] = True
        function(*args)
        state["threading"] = False
        return 1

    def stop_thread(handle):
        state["goal"] = None

    def sync():
        if state["goal"] is None:
            return
        gap = np.array(state["goal"][:3]) - np.array(state["pose"][:3])
        step = min(state["v"] * 0.008, float(np.linalg.norm(gap)))
        if step > 0:
            way = gap / np.linalg.norm(gap) * step
            state["pose"][:3] = list(np.array(state["pose"][:3]) + way)

    env = {
        "get_tool_digital": sensor, "movel": movel, "movej": movej, "sync": sync,
        "start_thread": start_thread, "stop_thread": stop_thread,
        "stopl": lambda a: None, "sleep": lambda t: None, "set_tcp": lambda p: None,
        "sqrt": np.sqrt, "get_actual_joint_positions": lambda: list(state["q"]),
        "get_actual_tool_flange_pose": lambda: list(state["pose"]),
        "get_forward_kin": lambda q: list(state["pose"]),
        "pose_trans": lambda a, b: _pose(_mat(a) @ _mat(b)),
        "pose_inv": lambda a: _pose(np.linalg.inv(_mat(a))),
        "pose_dist": lambda a, b: float(np.linalg.norm(np.array(a[:3]) - np.array(b[:3]))),
        "write_port_register": lambda n, v: state.update(out=v) if n == 365 else None,
    }
    exec(to_python(script) + "\nattach_gripper_now()\n", env)
    return state["out"], depth()
