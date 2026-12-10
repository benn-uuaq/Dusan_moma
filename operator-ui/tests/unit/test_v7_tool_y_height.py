"""v7 높이는 툴 +Y, 부착은 툴 +Z (2026-12-10).

현장 — 그리퍼 부착 위치가 높이마다 앞뒤로 바뀌었다(논센서판). 원인은 둘이었다.
  1) 높이(RCS 361 · 줄 바꿈 · 마킹)를 베이스 Z(수직)로 옮겼다. 티칭 자세의 툴이 수평에서 기운 만큼
     (12-10 덤프 1.9°) 벽과의 거리(툴 Z)가 높이 1 m 에 33 mm 바뀌었다 — 센서판은 눌러 메우지만 논센서판은 못 메운다.
  2) 논센서판이 티칭값(그리퍼 부착 위치)에서 probe_dist 만큼 더 전진한 자리를 부착 위치로 썼다.
스크립트 조각을 파이썬으로 돌려 본다 — pose_trans 는 Elite 의 RPY(Rz·Ry·Rx) 그대로 계산한다.
"""

import math
import pathlib

import pytest

TASK = pathlib.Path(__file__).resolve().parents[3] / "robot_task" / "dusan_task_v7"
FOLDERS = ("scripts", "scripts_nosensor")
#: 2026-12-10 로봇 덤프의 gripper_target_pose — 툴 Z 가 수평에서 1.9° 기울었다.
TAUGHT = [-0.73543, -0.05434, -0.27397, 1.53801, -0.00977, -1.53327]


def _python(script: str) -> str:
    """Elite 스크립트 → 파이썬(end 는 pass)."""
    return "\n".join(line[:len(line) - len(line.lstrip())] + "pass"
                     if line.strip() == "end" else line for line in script.splitlines())


def _rot(rx, ry, rz):
    cx, sx, cy, sy, cz, sz = math.cos(rx), math.sin(rx), math.cos(ry), math.sin(ry), math.cos(rz), math.sin(rz)
    return [[cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx],
            [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx],
            [-sy, cy * sx, cy * cx]]


def _rpy(m):
    ry = math.asin(-m[2][0])
    return [math.atan2(m[2][1], m[2][2]), ry, math.atan2(m[1][0], m[0][0])]


def pose_trans(p, q):
    a, b = _rot(*p[3:]), _rot(*q[3:])
    pos = [p[i] + sum(a[i][k] * q[k] for k in range(3)) for i in range(3)]
    m = [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    return pos + _rpy(m)


def _local(base, pose):
    """pose 위치를 base 의 툴 좌표(x, y, z) [mm] 로."""
    r = _rot(*base[3:])
    d = [pose[i] - base[i] for i in range(3)]
    return [round(sum(r[k][j] * d[k] for k in range(3)) * 1000, 3) for j in range(3)]


def _axis(pose, j):
    r = _rot(*pose[3:])
    return [r[i][j] for i in range(3)]


def _block(path: pathlib.Path, start: str, end: str) -> str:
    text = path.read_text(encoding="utf-8")
    i = text.index(start)
    return text[i:text.index(end, i)]


def test_the_taught_tool_is_tilted_so_vertical_moves_change_the_wall_distance():
    z_tool = _axis(TAUGHT, 2)
    assert math.degrees(math.asin(z_tool[2])) == pytest.approx(1.88, abs=0.02)
    assert 1000 * z_tool[2] == pytest.approx(32.8, abs=0.2), "베이스 Z 로 1 m 오르면 툴 Z 로 33 mm"


@pytest.mark.parametrize("folder", FOLDERS)
def test_start_height_moves_along_tool_y_and_keeps_the_taught_depth(folder):
    code = _block(TASK / folder / "dus7_init.script", "gripper_touch_flange = [gripper_target_pose[0]",
                  "\n\n")
    taught = list(TAUGHT)
    scope = {"gripper_target_pose": taught, "start_z_set": True, "start_z": TAUGHT[2] + 0.8,
             "probe_dist": 100, "pose_trans": pose_trans}
    exec(_python(code), scope)
    assert taught == TAUGHT, "펜던트 변수 gripper_target_pose 는 그대로다"
    attach = scope["gripper_touch_flange"]
    assert _local(TAUGHT, attach) == pytest.approx([0, 800, 0], abs=0.01), "툴 +Y 로 800 mm — 깊이(툴 Z) 그대로"
    assert attach[3:] == pytest.approx(TAUGHT[3:], abs=1e-9)
    start = scope["start_pose"]
    if folder == "scripts":
        assert start == pytest.approx(attach), "센서판 — 티칭값이 접근 시작 자세(센서가 잡을 때까지 +Z)"
    else:
        assert _local(TAUGHT, start) == pytest.approx([0, 800, -100], abs=0.01), \
            "논센서판 — 부착 위치에서 probe_dist 물러난 자리에서 접근한다"
        # dus7_probe_c(논센서) 는 probe_dist 만큼 전진한다 — 정확히 티칭한 부착 위치(프로브 센터)에 선다.
        assert pose_trans(start, [0, 0, 0.1, 0, 0, 0]) == pytest.approx(attach, abs=1e-9)


@pytest.mark.parametrize("folder", FOLDERS)
def test_without_rcs_height_the_taught_pose_is_used_as_is(folder):
    code = _block(TASK / folder / "dus7_init.script", "gripper_touch_flange = [gripper_target_pose[0]",
                  "\n\n")
    scope = {"gripper_target_pose": list(TAUGHT), "start_z_set": False, "start_z": 0, "probe_dist": 100,
             "pose_trans": pose_trans}
    exec(_python(code), scope)
    assert scope["gripper_touch_flange"] == pytest.approx(TAUGHT)


def _run_up(folder, up_rise_mm, clear=False):
    moves = []
    current = list(TAUGHT)

    def movel(pose, a, v):
        moves.append(list(pose))
        current[:] = list(pose)

    scope = {"pitch_lr": 1, "dir_sign": 1, "pitch_l": up_rise_mm, "pitch_r": up_rise_mm, "app_height": 5000,
             "row_y": 0.0, "row_idx": 0, "pitch": up_rise_mm, "p_c_pose": list(TAUGHT), "zero_pose": list(TAUGHT),
             "up_clear_d": 20.0 if clear else 0.0, "up_clear_h": 200.0 if clear else 0.0, "scan_y_base": 0.0,
             "a_scan": 1.0, "v_scan": 0.1, "a_l": 1.0, "v_l": 0.1, "path_len": 0.0, "floor": math.floor,
             "pose_trans": pose_trans, "get_actual_tcp_pose": lambda: list(current), "movel": movel,
             "write_port_register": lambda a, v: None, "read_port_register": lambda a, signed=True: 100}
    exec(_python((TASK / folder / "dus7_up.script").read_text(encoding="utf-8")), scope)
    return moves, scope


@pytest.mark.parametrize("folder", FOLDERS)
def test_row_rise_goes_along_tool_y(folder):
    moves, scope = _run_up(folder, 167.5)
    assert len(moves) == 1 and scope["row_y"] == pytest.approx(167.5)
    assert _local(TAUGHT, moves[0]) == pytest.approx([0, 167.5, 0], abs=0.01), "벽까지 거리(툴 Z) 그대로 오른다"


@pytest.mark.parametrize("folder", FOLDERS)
def test_row_rise_near_the_floor_backs_off_rises_along_tool_y_and_comes_back(folder):
    moves, _scope = _run_up(folder, 167.5, clear=True)
    assert [_local(TAUGHT, m) for m in moves] == [pytest.approx([0, 0, -20], abs=0.01),
                                                  pytest.approx([0, 167.5, -20], abs=0.01),
                                                  pytest.approx([0, 167.5, 0], abs=0.01)]


def _arc_center(p_c, radius_m):
    """dus7_probe_l 의 원점 줄 호 중심(프로브 중심에서 전진 방향의 수평 성분으로 R)."""
    fwd = pose_trans(p_c, [0, 0, 1.0, 0, 0, 0])
    dx, dy = fwd[0] - p_c[0], fwd[1] - p_c[1]
    n = math.hypot(dx, dy)
    return p_c[0] + dx / n * radius_m, p_c[1] + dy / n * radius_m


@pytest.mark.parametrize("folder, pre, name", [("scripts", "sl", "dus7_pass_l"), ("scripts", "sr", "dus7_pass_r"),
                                               ("scripts_nosensor", "nl", "dus7_pass_l"),
                                               ("scripts_nosensor", "nr", "dus7_pass_r")])
def test_upper_row_arc_is_centred_on_the_shifted_axis(folder, pre, name):
    """위 줄은 툴 +Y 로 올라와 있다 — 호 중심도 축을 따라 옮겨야 반지름(벽까지 거리)이 원점 줄과 같다."""
    code = _block(TASK / folder / f"{name}.script", f"  {pre}_ax = pose_trans(p_c_pose", f"  dphi = ")
    code = "\n".join(line[2:] for line in code.splitlines())
    ox, oy = _arc_center(TAUGHT, 0.845)
    r0 = math.hypot(TAUGHT[0] - ox, TAUGHT[1] - oy)
    up = _axis(TAUGHT, 1)
    p0 = [TAUGHT[i] + up[i] * 1.0 for i in range(3)] + TAUGHT[3:]       # 원점 줄에서 툴 +Y 로 1 m
    scope = {"p_c_pose": list(TAUGHT), "arc_ox": ox, "arc_oy": oy, "row_y": 1000.0, "p0": p0,
             "pose_trans": pose_trans, "pose_inv": lambda p: p, "sqrt": math.sqrt}
    exec(code, scope)
    assert math.hypot(scope["rx"], scope["ry"]) == pytest.approx(r0, abs=1e-6)
    assert abs(math.hypot(p0[0] - ox, p0[1] - oy) - r0) > 0.02, "원점 줄 중심으로 돌리면 30 mm 넘게 어긋난다"


@pytest.mark.parametrize("folder", FOLDERS)
def test_mark_height_goes_along_tool_y(folder):
    code = _block(TASK / folder / "dus7_mark_point.script", "mk_ax = pose_trans(p_c_pose", "\n\n")
    scope = {"p_c_pose": list(TAUGHT), "mk_tgt": list(TAUGHT), "mk_v": 450, "pose_trans": pose_trans}
    exec(_python(code), scope)
    assert _local(TAUGHT, scope["mk_tgt"]) == pytest.approx([0, 450, 0], abs=0.01)


@pytest.mark.parametrize("folder", FOLDERS)
def test_published_arc_position_uses_the_row_centre(folder):
    """발행 스레드(286 · 287) — 위 줄도 호 위 거리를 원점 줄과 같은 중심 기준으로 잰다."""
    code = _block(TASK / folder / "dus7_init.script", "      pub_ax = pose_trans(p_c_pose", "      # 원점 방위각")
    code = "\n".join(line[6:] for line in code.splitlines())
    ox, oy = _arc_center(TAUGHT, 0.845)
    up = _axis(TAUGHT, 1)
    scan = [TAUGHT[i] + up[i] * 0.6 for i in range(3)] + TAUGHT[3:]
    scope = {"p_c_pose": list(TAUGHT), "arc_ox": ox, "arc_oy": oy, "row_y": 600.0, "scan_pose": scan,
             "pose_trans": pose_trans}
    exec(code, scope)
    # 원점 줄의 같은 자리와 방위가 같다(위로만 옮겼다).
    assert math.atan2(scope["ady"], scope["adx"]) == pytest.approx(math.atan2(TAUGHT[1] - oy, TAUGHT[0] - ox),
                                                                   abs=1e-9)


@pytest.mark.parametrize("folder", FOLDERS)
def test_no_script_sets_a_scan_height_on_base_z_any_more(folder):
    for name in ("dus7_init", "dus7_up", "dus7_mark_point"):
        text = (TASK / folder / f"{name}.script").read_text(encoding="utf-8")
        code = "\n".join(line.split("#")[0] for line in text.splitlines())
        assert "gripper_touch_flange[2] = start_z" not in code
        assert "zero_pose[2] + row_y" not in code and "zero_pose[2] + mk_v" not in code


def test_both_v7_copies_carry_the_same_scripts():
    """robot_task/dusan_v7(로봇에서 받은 판)이 있으면 스크립트가 저장소 판과 같아야 한다."""
    pulled = TASK.parent / "dusan_v7"
    if not pulled.is_dir():
        pytest.skip("로봇에서 받은 dusan_v7 폴더 없음")
    for folder in FOLDERS:
        for path in sorted((TASK / folder).glob("*.script")):
            other = pulled / folder / path.name
            assert other.read_text(encoding="utf-8") == path.read_text(encoding="utf-8"), path.name
