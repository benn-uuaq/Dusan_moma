"""v7 은 홈을 떠난 뒤 툴(TCP) 좌표계로 움직인다 (2026-12-22).

로봇 베이스는 차량 위에 있어 모재(원통)에 대해 기울 수 있다. 벽에 맞춰 티칭한 그리퍼 부착 자세의 툴 축
(Z = 벽, Y = 원통 축, X = 좌우)이 기준이면 기울어도 벽을 그대로 따라가야 한다. 스크립트 파일을 그대로 파이썬으로
바꿔 **기운 원통 벽** 앞에서 접근 → 3점 측정 → 스캔 두 줄 → 복귀까지 돌리고, 프로브가 지난 자리를 벽 좌표로 잰다.
"""

import math
import pathlib

import pytest
from test_v7_tool_y_height import TASK, _pose_inv, _python, pose_trans

EOAT = [0.0, 0.0, 0.265, 0, 0, 0]
SENSOR, NOSENSOR = "scripts", "scripts_nosensor"
#: 벽을 마주 본 툴 자세(툴 Z = 베이스 -X, 툴 Y = 위) — 여기서 앞뒤 · 옆으로 기울인다.
UPRIGHT = [0, 0, 0, math.pi / 2, 0, -math.pi / 2]


class Rig:
    """Elite 스크립트 함수를 흉내 낸 로봇 한 대. 관절 자리에는 플랜지 pose 를 그대로 쓴다."""

    def __init__(self, root: pathlib.Path, folder: str, *, pitch=0.0, roll=0.0, yaw=0.0, radius=1.711, drawing=None,
                 arc_mm=1000.0, standoff=0.08) -> None:
        self.root, self.folder = root, folder
        self.radius = radius
        # 벽 틀: 원점 = 가운데 접점, Z = 벽 안쪽(곡률 중심), Y = 원통 축, X = 왼쪽.
        self.wall = pose_trans([-1.0, 0.05, -0.3, 0, 0, 0], pose_trans(
            UPRIGHT, [0, 0, 0, math.radians(pitch), 0, math.radians(roll)]))
        self.wall_inv = _pose_inv(self.wall)
        attach = pose_trans(pose_trans(self.wall, [0, 0, 0, 0, math.radians(yaw), 0]), _pose_inv(EOAT))
        taught = pose_trans(attach, [0, 0, -standoff, 0, 0, 0]) if folder == SENSOR else attach
        start = taught if folder == SENSOR else pose_trans(attach, [0, 0, -0.05, 0, 0, 0])
        standby = pose_trans(taught, [0.03, 0.25, -0.30, 0, 0, 0])      # 뒤 · 위에 있는 스캔 대기 위치
        self.at, self.tcp = list(standby), [0.0] * 6
        self.regs = {267: 1, 278: 1, 307: 100}
        self.row, self.rows, self.moves, self.clock = None, [], [], 0.0
        drawing = (drawing or radius) * 1000.0
        self.scope = {
            "pose_trans": pose_trans, "pose_inv": _pose_inv, "sqrt": math.sqrt, "atan2": math.atan2,
            "floor": math.floor, "ceil": math.ceil, "sync": lambda: None, "sleep": lambda _s: None,
            "set_tcp": self.set_tcp, "get_tcp_offset": lambda: list(self.tcp),
            "get_actual_tcp_pose": lambda: pose_trans(self.at, self.tcp),
            "get_actual_tool_flange_pose": lambda: list(self.at), "get_actual_joint_positions": lambda: list(self.at),
            "get_forward_kin": list, "get_inverse_kin": lambda pose, qnear=None: list(pose),
            "get_inverse_kin_has_solution": lambda pose, qnear=None: True,
            "movel": self.movel, "movej": lambda q, a, v: self.movel(pose_trans(q, self.tcp), a, v),
            "servoj": self.servoj, "stopj": lambda a: None, "stopl": lambda a: None,
            "start_thread": self.start_thread, "stop_thread": lambda h: None,
            "pose_dist": lambda p, q: math.dist(p[:3], q[:3]),
            "get_tool_digital": lambda port: self.depth_mm() >= (-0.02 if port == 0 else 1.5),
            "controller_timestamp": self.tick, "popup": self.fail, "halt": self.fail,
            "read_port_register": lambda a, signed=True: self.regs.get(a, 0),
            "write_port_register": lambda a, v: self.regs.__setitem__(a, 1 if a in (267, 278) else v),
            "di_touch": 0, "di_limit": 1, "eoat_ofs": list(EOAT), "push_offset": 0.0,
            "gripper_target_pose": list(taught), "start_pose": list(start), "Standby_joint": list(standby),
            "Home_joint": pose_trans(standby, [0, 0, -0.2, 0, 0, 0]),
            "probe_dist": 50.0, "back_off": 50.0, "seek_limit": 400.0, "seek_step": 0.5, "seek_tries": 80,
            "scan_radius": drawing, "arc_half": arc_mm / (2 * drawing), "arc_ok": False, "zero_ok": False,
            "arc_ox": 0.0, "arc_oy": 0.0, "row_y": 0.0, "row_idx": 0, "rows": 2, "dir_sign": 1, "pitch_lr": 0,
            "pitch": 167.5, "pitch_l": 0, "pitch_r": 0, "app_height": 167.5, "up_clear_d": 20.0, "up_clear_h": 200.0,
            "scan_y_base": 0.0, "path_len": 0.0, "n_probe": 0, "n_hit": 0, "arc_mode": 1, "wet_amp": 10.0,
            "wet_cycles": 1, "sig_hold": 0.0, "veh_wait_cyc": 10, "r_l": 0.35, "a_l": 1.0, "v_l": 0.1, "a_j": 1.0,
            "v_j": 1.0, "a_move": 1.0, "v_move": 0.2, "a_move_j": 1.0, "v_move_j": 1.0, "a_scan": 0.5, "v_scan": 0.1,
            "sv_dt": 0.02, "sv_look": 0.04, "sv_gain": 300, "press_rate": 15.0, "press_max": 5.0,
        }

    def fail(self, *_a, s="halt", **_k):
        raise AssertionError(s)

    def tick(self):
        self.clock += 0.02
        return self.clock

    def set_tcp(self, tcp):
        self.tcp = list(tcp)

    def movel(self, pose, a, v, r=0):
        self.at = pose_trans(pose, _pose_inv(self.tcp))
        self.moves.append(list(self.at))

    def servoj(self, q, t, lookahead_time, gain):
        self.at = list(q)
        self.row.append(self.on_wall())

    def start_thread(self, fn, args, detach_mode=False):
        """벽을 향해 0.5 mm 씩 가다가 눌림 센서가 켜지면 선다."""
        begin, target = list(self.at), args[0]
        steps = int(math.dist(begin[:3], target[:3]) / 0.0005)
        for k in range(1, steps + 1):
            self.at = pose_trans(begin, [0, 0, k * 0.0005, 0, 0, 0])
            if self.depth_mm() >= -0.02:
                break
        return 1

    def on_wall(self) -> dict:
        """프로브 중심을 벽 좌표로: 눌림(+ 가 파고듦) · 축 높이 · 왼쪽 방위각, 툴의 법선 · 축 어긋남 [도]."""
        p = pose_trans(self.wall_inv, pose_trans(self.at, EOAT))
        x, z = p[0], p[2] - self.radius
        fwd, up = pose_trans(p, [0, 0, 1, 0, 0, 0]), pose_trans(p, [0, 1, 0, 0, 0, 0])
        n = math.hypot(x, z)
        face = -((fwd[0] - p[0]) * x + (fwd[2] - p[2]) * z) / n
        return {"depth": (self.radius - n) * 1000, "height": p[1] * 1000, "arc": math.atan2(x, -z) * self.radius * 1000,
                "face": math.degrees(math.acos(min(1.0, face))),
                "lean": math.degrees(math.acos(min(1.0, up[1] - p[1])))}

    def depth_mm(self) -> float:
        return self.on_wall()["depth"]

    def run(self, name: str) -> None:
        folder = self.folder if (self.root / self.folder / f"dus7_{name}.script").exists() else SENSOR
        text = (self.root / folder / f"dus7_{name}.script").read_text(encoding="utf-8")
        if name.startswith("pass"):
            self.row = []
            self.rows.append(self.row)
        exec(compile(_python(text), name, "exec"), self.scope)

    def scan(self) -> "Rig":
        for name in ("move_start", "probe_c", "move_start", "probe_r", "move_start_waypoint", "probe_l", "goto_zero",
                     "pass_r", "up", "pass_l"):
            self.run(name)
        return self


TILTS = [(0, 0), (3, 0), (-3, 0), (0, 2), (3, -2), (-2, 1.5)]


@pytest.mark.parametrize("folder", [SENSOR, NOSENSOR])
@pytest.mark.parametrize("pitch, roll", TILTS)
def test_scan_rows_follow_a_wall_tilted_against_the_robot_base(folder, pitch, roll):
    """베이스가 앞뒤(pitch) · 옆(roll)으로 기울어도 줄은 원통 축에 수직이고 프로브는 벽을 똑바로 본다."""
    rig = Rig(TASK, folder, pitch=pitch, roll=roll).scan()
    first, second = rig.rows
    for row, height in ((first, 0.0), (second, 167.5)):
        assert len(row) > 100
        assert all(abs(p["height"] - height) < 0.5 for p in row), "줄 높이가 벽을 따라 일정하다"
        assert all(abs(p["depth"]) < 0.8 for p in row), "벽까지 거리가 일정하다"
        assert all(p["face"] < 0.1 and p["lean"] < 0.1 for p in row), "홀더가 벽에 똑바로 붙는다"
    assert first[0]["arc"] == pytest.approx(500, abs=2) and first[-1]["arc"] == pytest.approx(-500, abs=2), \
        "왼쪽(원점)에서 오른쪽으로 1000 mm"
    assert second[-1]["arc"] == pytest.approx(500, abs=2), "둘째 줄은 원점 쪽으로 돌아온다"


def test_real_radius_and_a_turned_teaching_are_corrected_on_a_tilted_wall():
    """도면 반지름이 틀리고(1650) 티칭이 1° 돌아가 있어도 실측 3점이 바로잡는다 — 기운 벽에서도."""
    rig = Rig(TASK, SENSOR, pitch=3, roll=2, yaw=1.0, drawing=1.65).scan()
    assert rig.scope["scan_radius"] == pytest.approx(1711, abs=8)
    # 가운데 자세가 1° 돌아가 있으면 축 방향은 그대로라 줄 높이도 그대로다.
    assert all(abs(p["height"]) < 0.5 and abs(p["depth"]) < 1.6 and p["face"] < 0.15 for p in rig.rows[0])


@pytest.mark.parametrize("folder", [SENSOR, NOSENSOR])
def test_published_coordinates_stay_on_the_wall_axes(folder):
    """280~282(원점 기준) · 286(호 위 거리)도 벽을 따라 잰다 — 기울어도 같은 줄에서 높이가 변하지 않는다."""
    rig = Rig(TASK, folder, pitch=3, roll=2).scan()
    text = (TASK / folder / "dus7_init.script").read_text(encoding="utf-8")
    i = text.index("def pub_rel():")
    rig.scope.update(ini_w1=lambda a, v: rig.regs.__setitem__(a, v), alive=0, cur_pose=[0] * 6, rel_pose=[0] * 6,
                     ini_w6=lambda a, p: rig.regs.update({a + k: v for k, v in enumerate(p)}),
                     hm_flag=lambda: None, arc_s=0.0)
    exec(_python(text[i:text.index("\n\n\n", i)]), rig.scope)
    rig.regs[290] = 6
    centre, zero = rig.scope["p_c_pose"], rig.scope["zero_pose"]
    rig.at = list(zero)
    rig.scope["pub_rel"]()
    assert [rig.regs[a] for a in (280, 281, 282, 286)] == pytest.approx([0, 0, 0, 0], abs=1e-6)
    half = rig.scope["arc_half"]
    for rise in (0.0, 0.1675):                         # 가운데 자리, 첫 줄과 둘째 줄
        rig.at = pose_trans(centre, [0, rise, 0, 0, 0, 0])
        rig.scope["pub_rel"]()
        assert rig.regs[282] == pytest.approx(rise, abs=5e-4), "높이 = 원통 축을 따라 오른 만큼"
        assert rig.regs[281] == pytest.approx(1.711 * math.sin(half), abs=2e-3), "가로는 훑는 쪽으로 +"
        assert rig.regs[280] == pytest.approx(1.711 * (1 - math.cos(half)), abs=2e-3), "벽에서 멀어지는 쪽이 +"
        assert rig.regs[286] == pytest.approx(5000, abs=15)


@pytest.mark.parametrize("folder", [SENSOR, NOSENSOR])
def test_approach_and_return_move_parallel_to_the_wall(folder):
    """접근 전 높이 맞춤과 복귀 정렬은 벽(원통 축)과 나란히 움직인다 — 기운 벽에 가까워지지 않는다."""
    rig = Rig(TASK, folder, pitch=3, roll=2)
    taught_inv = _pose_inv(rig.scope["gripper_target_pose"])

    def local(pose):
        return pose_trans(taught_inv, pose)[:3]

    before = local(rig.at)
    rig.run("move_start")
    first, last = local(rig.moves[0]), rig.moves[-1]
    assert first[0] == pytest.approx(before[0], abs=1e-6) and first[2] == pytest.approx(before[2], abs=1e-6)
    assert last == pytest.approx(rig.scope["start_pose"], abs=1e-6)

    rig.at = pose_trans(rig.wall, pose_trans([0.2, 0.9, 0, 0, 0, 0], _pose_inv(EOAT)))      # 위쪽 벽에 붙은 자리
    rig.moves.clear()
    rig.run("finish")
    rig.run("go_home")
    path = [local(m) for m in rig.moves]
    standby = local(rig.scope["Standby_joint"])
    assert path[1][2] == pytest.approx(standby[2], abs=1e-6), "툴 -Z 로 대기 위치 깊이까지"
    assert path[2] == pytest.approx([path[1][0], standby[1], standby[2]], abs=1e-6), "그 깊이에서 높이만"
    assert rig.moves[-1] == pytest.approx(rig.scope["Home_joint"], abs=1e-6)


@pytest.mark.parametrize("folder", [SENSOR, NOSENSOR])
@pytest.mark.parametrize("u_mm, v_mm", [(0, 0), (300, 150), (1000, 400)])
def test_mark_points_land_on_the_tilted_wall(folder, u_mm, v_mm):
    rig = Rig(TASK, folder, pitch=3, roll=2)
    for name in ("move_start", "probe_c", "move_start", "probe_r", "move_start_waypoint", "probe_l",
                 "move_start_waypoint"):
        rig.run(name)
    rig.regs.update({268: u_mm, 269: v_mm})
    spots = []
    hold = rig.scope["write_port_register"]
    rig.scope["write_port_register"] = lambda a, v: (spots.append(rig.on_wall()) if (a, v) == (290, 11) else None,
                                                     hold(a, v))
    rig.run("mark_point")
    spot = spots[0]
    assert spot["arc"] == pytest.approx(500 - u_mm, abs=2.5) and spot["height"] == pytest.approx(v_mm, abs=0.6)
    assert abs(spot["depth"]) < 0.8 and spot["face"] < 0.15
