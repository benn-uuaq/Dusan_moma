"""v7 로봇 태스크가 ERUT 스캔 줄 목록(if-0.21 scan.lines)을 받은 그대로 훑는가 (2026-12-29).

레지스터 366(줄 수) · 367~381(줄 높이 0.1 mm)을 dus7_init 이 확인하고 dus7_up 이 상승마다 읽는다.
스크립트를 파이썬으로 바꿔 그대로 돌린다 — 센서판 · 논센서판 둘 다 본다.
"""

import math

import pytest
from test_v7_tilted_wall import NOSENSOR, SENSOR, Rig
from test_v7_tool_y_height import FOLDERS, TASK, _block, _python

#: ERUT 규격 예시(「2.브릿지·장비 토픽」 줄 목록 예) — 15줄, 「조금, 조금, 크게」.
SPEC = [0, 17, 33, 200, 217, 233, 400, 417, 433, 600, 617, 633, 800, 817, 833]


def _registers(heights, use=1, side=(0, 0)):
    regs = {266: use, 356: side[0], 357: side[1], 366: len(heights)}
    regs.update({367 + k: round(h * 10) for k, h in enumerate(heights)})
    return regs


class Halt(Exception):
    pass


def _plan(folder, regs, height=833, scan_h=30.0, pitch=(0, 0)):
    """dus7_init 의 줄 수 계산만 돌린다."""
    code = _block(TASK / folder / "dus7_init.script", "if (pitch_l < 0):", "row_idx = 0\ndir_sign = 1")
    written = {}

    def halt():
        raise Halt

    scope = {"app_height": height, "scan_h": scan_h, "pitch_l": pitch[0], "pitch_r": pitch[1], "ceil": math.ceil,
             "read_port_register": lambda a, signed=True: regs.get(a, 0),
             "write_port_register": written.__setitem__, "popup": lambda **_k: None, "halt": halt}
    try:
        exec(_python(code), scope)
    except Halt:
        scope["halted"] = True
    return scope, written


@pytest.mark.parametrize("folder", FOLDERS)
def test_init_takes_the_line_count_and_the_largest_rise(folder):
    scope, _written = _plan(folder, _registers(SPEC))
    assert (scope["pitch_lr"], scope["rows"]) == (2, 15) and scope["pitch"] == pytest.approx(167)
    # 두 값(356 · 357)이 남아 있어도 줄 목록이 먼저다.
    scope, _written = _plan(folder, _registers([0, 12.5, 40]), pitch=(5, 5))
    assert (scope["pitch_lr"], scope["rows"]) == (2, 3) and scope["pitch"] == pytest.approx(27.5)


@pytest.mark.parametrize("folder", FOLDERS)
def test_without_a_list_or_on_the_pendant_the_old_rules_stay(folder):
    scope, _written = _plan(folder, _registers([]), height=140)
    assert (scope["pitch_lr"], scope["rows"]) == (0, 6)
    scope, _written = _plan(folder, _registers([]), height=200, pitch=(0, 40))
    assert (scope["pitch_lr"], scope["rows"]) == (1, 11)
    scope, _written = _plan(folder, _registers(SPEC, use=0), height=140)      # 펜던트 단독 실행
    assert (scope["pitch_lr"], scope["rows"]) == (0, 6)


@pytest.mark.parametrize("folder", FOLDERS)
@pytest.mark.parametrize("heights", [[0], list(range(16)), [5, 10], [0, 30, 20]])
def test_a_broken_list_stops_before_moving(folder, heights):
    scope, written = _plan(folder, _registers(heights))
    assert scope.get("halted") and written == {299: 9, 290: 9}


@pytest.mark.parametrize("folder", [SENSOR, NOSENSOR])
@pytest.mark.parametrize("heights", [SPEC, [0, 0, 12.5, 40.1, 40.1, 95]])
def test_every_line_runs_at_the_given_height_left_to_right_and_back(folder, heights):
    """기운 벽에서 3점 측정부터 끝 줄까지 돌려, 줄마다 높이 · 방향 · 양 끝을 벽 좌표로 잰다."""
    rig = Rig(TASK, folder, pitch=2, roll=1)
    rig.regs.update({**_registers(heights), 309: 1})      # 309 = 차량 고정 확인
    rig.scope.update(rows=len(heights), pitch_lr=2, app_height=heights[-1])
    for name in ("move_start", "probe_c", "move_start", "probe_r", "move_start_waypoint", "probe_l", "goto_zero"):
        rig.run(name)
    rises = []
    while rig.scope["row_idx"] < rig.scope["rows"]:
        rig.run("pass_r" if rig.scope["dir_sign"] == 1 else "pass_l")
        if rig.scope["row_idx"] < rig.scope["rows"]:
            rig.run("up")
            rises.append(rig.regs[296])
    assert len(rig.rows) == len(heights)
    for k, (row, height) in enumerate(zip(rig.rows, heights)):
        assert all(abs(p["height"] - height) < 0.5 for p in row), f"{k + 1}번째 줄 높이"
        ends = (row[0]["arc"], row[-1]["arc"])
        assert ends == pytest.approx((500, -500) if k % 2 == 0 else (-500, 500), abs=3), f"{k + 1}번째 줄 방향"
    assert rises == [round((b - a) * 10) for a, b in zip(heights, heights[1:])], "296 = 이번 상승"
    assert rig.scope["row_y"] == pytest.approx(heights[-1])
