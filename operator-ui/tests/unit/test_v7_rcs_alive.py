"""v7 태스크 — RCS 생존 신호(364)가 멈추면 로봇이 스스로 선다(2026-12-22). 발행 스레드를 파이썬으로 돌려 본다."""

import pathlib

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[3] / "robot_task" / "dusan_task_v7"
CYCLE_S = 0.008


class Halt(Exception):
    pass


class Done(Exception):
    pass


def _run(folder, alive, seconds, state=6, jump_at=None):
    """alive(t) = 364 의 값. 멈춘 시각과 레지스터를 돌려준다(안 멈췄으면 None)."""
    text = (ROOT / folder / "dus7_init.script").read_text(encoding="utf-8")
    start = text.index("def pub_thread():")
    body = text[start:text.index("\nend\n", start)]
    code = "\n".join(line for line in body.splitlines() if line.strip() != "end")
    regs, clock = {290: state}, {"t": 0.0, "skew": 0.0}

    def sync():
        clock["t"] += CYCLE_S
        if jump_at is not None and clock["skew"] == 0.0 and clock["t"] >= jump_at:
            clock["skew"] = 3600.0
        if clock["t"] > seconds:
            raise Done

    def halt():
        raise Halt

    env = {"read_port_register": lambda a, _out: alive(clock["t"]) if a == 364 else regs.get(a, 0),
           "write_port_register": lambda a, v: regs.__setitem__(a, v),
           "controller_timestamp": lambda: 1.0e9 + clock["t"] + clock["skew"],
           "pub_rel": lambda: None, "sync": sync, "halt": halt}
    exec(compile(code, folder, "exec"), env)
    try:
        env["pub_thread"]()
    except Halt:
        return clock["t"], regs
    except Done:
        return None, regs


@pytest.fixture(params=["scripts", "scripts_nosensor"])
def folder(request):
    return request.param


def test_a_living_rcs_never_stops_the_robot(folder) -> None:
    assert _run(folder, lambda t: int(t) + 1, 60)[0] is None


def test_the_robot_stops_15_seconds_after_the_last_signal(folder) -> None:
    at, regs = _run(folder, lambda t: min(int(t), 5) + 1, 60)
    assert 19.9 < at < 20.2 and regs[299] == 10 and regs[290] == 9


def test_without_any_signal_the_task_runs_as_before(folder) -> None:
    """옛 RCS · 펜던트 단독 — 364 가 0 이거나 지난번 값 그대로다."""
    assert _run(folder, lambda t: 0, 60)[0] is None
    assert _run(folder, lambda t: 1234, 60)[0] is None


@pytest.mark.parametrize("state", [5, 9, 12, 13])
def test_folding_home_or_an_earlier_fault_is_not_interrupted(folder, state) -> None:
    at, regs = _run(folder, lambda t: min(int(t), 5) + 1, 60, state=state)
    assert at is None and regs[290] == state and 299 not in regs


def test_a_clock_jump_is_not_counted(folder) -> None:
    """일시정지했다 이었거나 컨트롤러 시계가 바뀌었다."""
    assert _run(folder, lambda t: int(t) + 1, 30, jump_at=10.0)[0] is None


def test_waiting_at_the_origin_is_covered(folder) -> None:
    """267 을 기다리는 원점(290 = 7)에서도 멈춘다 — 예전에는 끝없이 기다렸다."""
    at, _regs = _run(folder, lambda t: min(int(t), 2) + 1, 60, state=7)
    assert at is not None
