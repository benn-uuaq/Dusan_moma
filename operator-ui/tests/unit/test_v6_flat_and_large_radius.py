"""큰 모재 반지름(260 · 261)과 평면(반지름 0) — RCS 인코딩과 v6 태스크 (2026-12-04).

16bit 한 칸(0.1 mm)으로는 반지름 3276.7 mm(지름 6.55 m)까지라 큰 모재를 못 받았다. RCS 는 261 에 m 자리,
260 에 나머지 0.1 mm 를 쓰고 태스크가 261 x 1000 + 260 x 0.1 로 합친다. 반지름 0 은 평면 — 태스크가
1 km 반지름의 호(사실상 직선)로 훑는다(예전에는 "ARC IS ZERO" 로 멈췄다).
"""

import html
import pathlib
import re

import pytest

from smr_operator_ui.app import MAX_ROBOT_RADIUS_MM, radius_registers

TASK = pathlib.Path(__file__).resolve().parents[3] / "robot_task" / "dusan_task_v6"
INIT_SCRIPTS = ("scripts/dus6_init.script", "scripts_nosensor/dus6_init.script")
#: 반지름을 읽는 스캔 · 마킹 태스크. park · unpark 는 로봇에서 고친 판이 기준이라 건드리지 않는다.
TASKS = ("dusan_v6.task", "dusan_v6_mark.task", "dusan_v6_nosensor.task",
         "dusan_v6_nosensor_loop.task", "dusan_v6_nosensor_mark.task", "dusan_v6_nosensor_seq.task")
DECODE = "app_radius = (read_port_register(261, True) * 10000 + read_port_register(260, True)) * 0.1"
FLAT = "scan_radius = 1000000.0"


def task_decode(lo: int, hi: int) -> float:
    """dus6_init 이 합치는 식 그대로 [mm]."""
    return (hi * 10000 + lo) * 0.1


@pytest.mark.parametrize("radius", [0.0, 834.6, 2000.0, 3276.7, 3276.8, 6553.6, 50_000.0, 99_999.9])
def test_radius_round_trips_through_260_and_261(radius) -> None:
    lo, hi = radius_registers(radius)
    assert 0 <= lo <= 9999 and 0 <= hi <= 32767, "둘 다 16bit 부호 있는 칸에 담겨야 한다"
    assert task_decode(lo, hi) == pytest.approx(radius, abs=0.05)


def test_small_radius_keeps_the_old_single_register_meaning() -> None:
    """1 m 아래는 260 하나 그대로 — 261 은 0 이다(옛 판과 같은 값)."""
    assert radius_registers(834.6) == (8346, 0)
    # 새 태스크는 옛 RCS 가 260 하나에 쓴 값(3276.7 mm 까지)도 그대로 읽는다.
    assert task_decode(20000, 0) == pytest.approx(2000.0)


def test_zero_or_negative_radius_is_flat_and_too_large_is_clamped() -> None:
    assert radius_registers(0.0) == (0, 0)
    assert radius_registers(-5.0) == (0, 0)
    lo, hi = radius_registers(MAX_ROBOT_RADIUS_MM * 10)
    assert task_decode(lo, hi) == pytest.approx(MAX_ROBOT_RADIUS_MM)


@pytest.mark.parametrize("script", INIT_SCRIPTS)
def test_init_scripts_decode_the_split_radius_and_scan_flat_at_zero(script) -> None:
    text = (TASK / script).read_text(encoding="utf-8")
    assert DECODE in text
    assert "app_thick = 0" in text, "261 은 이제 반지름 m 자리 — 외부 제어에서 두께는 0"
    assert FLAT in text
    assert "read_port_register(261, True) * 0.1" not in text, "261 을 두께로 읽으면 안 된다"


def _cached_init(task: str) -> list[str]:
    body = (TASK / task).read_text(encoding="utf-8")
    caches = re.findall(r"<cachedFileContents>(.*?)</cachedFileContents>\s*<scriptFile [^>]*path=\"([^\"]+)\"",
                        body, re.S)
    return [html.unescape(text) for text, path in caches if path.endswith("dus6_init.script")]


@pytest.mark.parametrize("task", TASKS)
def test_task_caches_carry_the_new_init(task) -> None:
    """펜던트는 .task 안의 캐시로 돈다 — 스크립트만 고치고 캐시를 안 바꾸면 옛 본문으로 돈다."""
    inits = _cached_init(task)
    assert inits, f"{task} 에 dus6_init 캐시가 없다"
    for text in inits:
        assert DECODE in text and FLAT in text
