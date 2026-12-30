"""v8 원통 상단면 태스크(ㄱ자 홀더) — 툴 자세는 옆면 그대로, 3점은 위에서 · 스캔은 100 mm 아래에서.

예시: 지름 1867 · 받침대 410 · 높이 2700 → 윗면 3110, 3점 3060, 스캔 2960.
"""

import xml.etree.ElementTree as ET

import pytest
from test_v7_tilted_wall import Rig
from test_v7_tool_y_height import TASK as V7, _local, _python, pose_trans

V8 = V7.parent / "dusan_task_v8"
S, N = "scripts", "scripts_nosensor"


def _rig(folder, rcs):
    rig = Rig(V7, folder, radius=0.9335, arc_mm=600.0, pitch=2, roll=1)
    taught = rig.scope["gripper_target_pose"]
    rig.scope.update(top_over=0, top_probe_rise=100.0, home_tol_j=0.02, start_z_set=rcs, rows=1,
                     top_gripper_pose=[0, 0, taught[2] + 0.1, 0, 0, 0])
    if rcs:                                              # dus8_init 이 361(측정 높이)로 옮겨 둔 상태
        rig.scope["start_pose"] = pose_trans(rig.scope["start_pose"], [0, 0.2, 0, 0, 0, 0])
    return rig


def _run(rig, folder, name):
    path = V8 / folder / f"dus8_{name}.script"
    if name.startswith("pass"):
        rig.row = []
        rig.rows.append(rig.row)
    exec(compile(_python(path.read_text(encoding="utf-8")), name, "exec"), rig.scope)


@pytest.mark.parametrize("folder", [S, N])
@pytest.mark.parametrize("rcs", [True, False])
def test_probe_high_then_scan_100_lower_with_the_same_tool_pose(folder, rcs):
    rig = _rig(folder, rcs)
    _run(rig, S, "top_set")
    for name in ("move_start", "probe_c", "move_start", "probe_r", "move_start_waypoint", "probe_l"):
        _run(rig, folder, name)
    measured = 200.0                                     # 티칭 높이에서 측정 높이까지 [mm]
    assert rig.on_wall()["height"] == pytest.approx(measured, abs=0.6)
    rig.moves.clear()
    _run(rig, S, "top_goto_zero")
    steps = [_local(a, b) for a, b in zip(rig.moves, rig.moves[1:])]
    assert any(s == pytest.approx([0, -100, 0], abs=0.01) for s in steps), "붙은 뒤 곧장 아래로"
    assert rig.regs[290] == 6
    _run(rig, N, "pass_r")
    assert len(rig.rows[0]) > 100
    for p in rig.rows[0]:
        assert p["height"] == pytest.approx(measured - 100, abs=0.6)
        assert p["face"] < 0.15 and p["lean"] < 0.15, "툴 Z 는 늘 옆면(축)을 본다"
        assert abs(p["depth"]) < 3
    last = list(rig.at)
    rig.moves.clear()
    _run(rig, S, "top_finish")
    assert _local(last, rig.moves[0]) == pytest.approx([0, 100, 0], abs=0.01), "먼저 들어 올린다"
    _run(rig, S, "go_home")
    assert rig.at == pytest.approx(rig.scope["Home_joint"], abs=1e-6) and rig.scope["top_over"] == 0


def test_restart_while_resting_on_the_top_lifts_first():
    rig = _rig(S, True)
    rig.scope["top_over"] = 1
    begin = list(rig.at)
    _run(rig, S, "top_set")
    assert _local(begin, rig.moves[0]) == pytest.approx([0, 100, 0], abs=0.01) and rig.scope["top_over"] == 0


def test_restart_from_home_does_not_move_first():
    """RCS 「로봇 홈」으로 빠져나온 뒤 — 표시(top_over)만 남아 있다."""
    rig = _rig(S, True)
    rig.scope["top_over"], rig.regs[276] = 1, 1
    rig.moves.clear()
    _run(rig, S, "top_set")
    assert not rig.moves and rig.scope["top_over"] == 0


def test_the_drop_comes_from_the_rcs():
    rig = _rig(S, True)
    rig.regs[266], rig.regs[382] = 1, 1200
    _run(rig, S, "top_set")
    assert rig.scope["top_probe_rise"] == 120


def test_tasks_carry_the_scripts_on_disk():
    for task in ("dusan_v8_top", "dusan_v8_top_nosensor"):
        nodes = list(ET.parse(V8 / f"{task}.task").getroot().iter("ScriptNode"))
        paths = [n.find("scriptFile") for n in nodes]
        assert any(p is not None and p.get("path").endswith("dus8_top_goto_zero.script") for p in paths)
        for node, src in zip(nodes, paths):
            if src is not None:
                text = (V8 / src.get("path").replace("Dusan/dusan_v8/", "")).read_text(encoding="utf-8")
                assert node.findtext("cachedFileContents") == text
