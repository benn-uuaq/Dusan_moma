"""작업 끝 정리(ERUT initialize) — 아웃트리거 확인 → 로봇 홈 → 리프트 0 → 파킹 → 아웃트리거 올림.

리프트 초기화는 하지 않는다(2026-12-23 사용자) — 코봇 수동 모드의 수동 제어 화면에서만 한다."""

from __future__ import annotations

from types import SimpleNamespace

import pytest
from PyQt6.QtCore import QObject, pyqtSignal

from smr_operator_ui.services.wrapup_sequence import WrapUpSequence


class FakeMotion(QObject):
    arrived = pyqtSignal()
    problem = pyqtSignal(str)

    def __init__(self, position: float = 0.0) -> None:
        super().__init__()
        self.position = position
        self.moving = False
        self.calls: list = []

    def move_to(self, target, unit="", label=""):
        self.calls.append(target)
        self.moving = True

    def cancel(self):
        self.calls.append("cancel")
        self.moving = False

    def land(self, position: float) -> None:
        self.position = position
        self.moving = False
        self.arrived.emit()


@pytest.fixture
def rig(qtbot):
    robot = {"home": True, "rest": False, "down": True}
    log: list = []
    lift = FakeMotion(1200.0)
    outrigger = FakeMotion(1.0)
    hooks = SimpleNamespace(
        outriggers_down=lambda: robot["down"],
        robot_at_home=lambda: robot["home"],
        arm_on_rest=lambda: robot["rest"],
        send_home=lambda: log.append("home"),
        send_rest=lambda: log.append("rest"),
        rest_timeout_ms=lambda: 60_000,
        lift=lift, outrigger=outrigger,
    )
    seq = WrapUpSequence(hooks)
    seq.POLL_MS = 20
    seq._timer.setInterval(20)
    done: list = []
    seq.finished.connect(lambda ok, why: done.append((ok, why)))
    return SimpleNamespace(seq=seq, robot=robot, log=log, lift=lift, outrigger=outrigger, done=done)


def test_runs_every_step_in_order_and_reports_success(qtbot, rig) -> None:
    steps: list = []
    rig.seq.step_changed.connect(lambda key, _text: steps.append(key))
    assert rig.seq.start()
    # 1 → 3: 아웃트리거는 내려가 있고 이미 홈이라 홈은 건너뛰고 리프트를 0 으로 내린다.
    qtbot.waitUntil(lambda: rig.lift.calls == [0.0], timeout=1000)
    assert rig.log == [], "이미 홈이면 홈 명령을 보내지 않는다"
    rig.lift.land(0.0)
    # 4: 파킹.
    qtbot.waitUntil(lambda: rig.log == ["rest"], timeout=1000)
    rig.robot.update(home=False, rest=True)
    # 5: 아웃트리거 올림.
    qtbot.waitUntil(lambda: rig.outrigger.calls == [0], timeout=1000)
    rig.outrigger.land(0.0)
    qtbot.waitUntil(lambda: bool(rig.done), timeout=1000)
    assert rig.done == [(True, "")]
    assert steps == ["secure", "home", "lift_zero", "park", "outrigger"]
    assert not rig.seq.active


def test_sends_the_robot_home_first_when_it_is_not_home(qtbot, rig) -> None:
    rig.robot["home"] = False
    rig.seq.start()
    qtbot.waitUntil(lambda: rig.log == ["home"], timeout=1000)
    qtbot.wait(80)
    assert rig.log == ["home"] and rig.lift.calls == [], "홈에 닿기 전에는 리프트를 움직이지 않는다"
    rig.robot["home"] = True
    qtbot.waitUntil(lambda: rig.lift.calls == [0.0], timeout=1000)


def test_lift_problem_and_app_failures_end_the_sequence(qtbot, rig) -> None:
    rig.seq.start()
    qtbot.waitUntil(lambda: rig.lift.calls == [0.0], timeout=1000)
    rig.lift.problem.emit("리프트 거절")
    qtbot.waitUntil(lambda: bool(rig.done), timeout=1000)
    assert rig.done == [(False, "리프트 0 mm 단계에서 멈췄습니다 — 리프트 거절")]
    # 파킹 거절은 앱이 fail() 로 알린다.
    rig.done.clear()
    rig.lift.position, rig.lift.moving = 0.0, False      # 실제 어댑터는 problem 과 함께 멈춘다
    rig.seq.start()
    qtbot.waitUntil(lambda: rig.log == ["rest"], timeout=1000)
    rig.seq.fail("로봇 파킹 거절 — 안전 모드")
    assert rig.done == [(False, "로봇 파킹 단계에서 멈췄습니다 — 로봇 파킹 거절 — 안전 모드")]
    assert rig.seq.failed_step == "park"


def test_cancel_stops_the_lift_it_was_moving(qtbot, rig) -> None:
    rig.seq.start()
    qtbot.waitUntil(lambda: rig.lift.calls == [0.0], timeout=1000)
    assert rig.seq.cancel() == "lift_zero"
    assert rig.lift.calls == [0.0, "cancel"] and not rig.seq.active and rig.done == []


def test_pause_stops_the_lift_and_resume_sends_it_again(qtbot, rig) -> None:
    rig.seq.start()
    qtbot.waitUntil(lambda: rig.lift.calls == [0.0], timeout=1000)
    assert rig.seq.pause() == "lift_zero"
    assert rig.lift.calls == [0.0, "cancel"] and rig.seq.paused
    qtbot.wait(80)
    assert rig.lift.calls == [0.0, "cancel"], "일시정지 중에는 다시 보내지 않는다"
    assert rig.seq.resume() == "lift_zero"
    qtbot.waitUntil(lambda: rig.lift.calls == [0.0, "cancel", 0.0], timeout=1000)
    rig.lift.land(0.0)
    qtbot.waitUntil(lambda: rig.log == ["rest"], timeout=1000)


def test_raised_outriggers_are_lowered_before_anything_moves(qtbot, rig) -> None:
    rig.robot.update(home=False, down=False)
    rig.seq.start()
    qtbot.waitUntil(lambda: rig.outrigger.calls == [1], timeout=1000)
    qtbot.wait(60)
    assert rig.log == [] and rig.lift.calls == [], "고정되기 전에는 로봇 · 리프트를 움직이지 않는다"
    rig.robot["down"] = True
    rig.outrigger.land(1.0)
    qtbot.waitUntil(lambda: rig.log == ["home"], timeout=1000)
    assert rig.done == []


def test_cancel_stops_the_outriggers_it_was_lowering(qtbot, rig) -> None:
    rig.robot["down"] = False
    rig.seq.start()
    qtbot.waitUntil(lambda: rig.outrigger.calls == [1], timeout=1000)
    assert rig.seq.cancel() == "secure" and rig.outrigger.calls == [1, "cancel"]


def test_outriggers_done_during_a_pause_finish_after_resume(qtbot, rig) -> None:
    rig.lift.position = 0.0
    rig.seq.start()
    qtbot.waitUntil(lambda: rig.log == ["rest"], timeout=1000)
    rig.robot.update(home=False, rest=True)
    qtbot.waitUntil(lambda: rig.outrigger.calls == [0], timeout=1000)
    rig.seq.pause()
    rig.outrigger.land(0.0)
    qtbot.wait(60)
    assert rig.done == []
    rig.seq.resume()
    qtbot.waitUntil(lambda: bool(rig.done), timeout=1000)
    assert rig.done == [(True, "")]
