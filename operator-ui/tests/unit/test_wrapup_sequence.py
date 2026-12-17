"""작업 끝 정리(ERUT initialize, 2026-12-16) — 로봇 홈 → 리프트 0 → 리프트 초기화 → 파킹 → 아웃트리거 올림."""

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


class FakeVehicle(QObject):
    command_result = pyqtSignal(str, bool, str)

    def __init__(self) -> None:
        super().__init__()
        self.last_status = {"state": "HOLD", "hold": "SET", "lift_h": 1.2}
        self.plc_state = -1
        self.sent: list = []

    def manual(self, **fields) -> bool:
        self.sent.append(fields)
        return True


@pytest.fixture
def rig(qtbot):
    robot = {"home": True, "rest": False}
    log: list = []
    vehicle = FakeVehicle()
    lift = FakeMotion(1200.0)
    outrigger = FakeMotion(1.0)
    hooks = SimpleNamespace(
        robot_at_home=lambda: robot["home"],
        arm_on_rest=lambda: robot["rest"],
        send_home=lambda: log.append("home"),
        send_rest=lambda: log.append("rest"),
        rest_timeout_ms=lambda: 60_000,
        vehicle_real=lambda: True,
        lift=lift, outrigger=outrigger, vehicle=vehicle,
        explain=lambda message: f"안내({message})",
    )
    seq = WrapUpSequence(hooks)
    seq.POLL_MS = 20
    seq._timer.setInterval(20)
    done: list = []
    seq.finished.connect(lambda ok, why: done.append((ok, why)))
    return SimpleNamespace(seq=seq, robot=robot, log=log, vehicle=vehicle, lift=lift, outrigger=outrigger,
                           done=done)


def test_runs_every_step_in_order_and_reports_success(qtbot, rig) -> None:
    steps: list = []
    rig.seq.step_changed.connect(lambda key, _text: steps.append(key))
    assert rig.seq.start()
    # 1 → 2: 이미 홈이라 홈은 건너뛰고 리프트를 0 으로 내린다.
    qtbot.waitUntil(lambda: rig.lift.calls == [0.0], timeout=1000)
    assert rig.log == [], "이미 홈이면 홈 명령을 보내지 않는다"
    rig.lift.land(0.0)
    # 3: 초기화 — 받아들여지고 INITIALIZE 에 들어갔다 나와야 다음으로 간다.
    qtbot.waitUntil(lambda: rig.vehicle.sent == [{"cmd_init": 1}], timeout=1000)
    rig.vehicle.command_result.emit("manual_command", True, "accepted")
    rig.vehicle.last_status = {"state": "INITIALIZE", "hold": "SET", "lift_h": 0.0}
    qtbot.wait(80)
    assert rig.seq.step == "lift_init", "INITIALIZE 중에는 기다린다"
    rig.vehicle.last_status = {"state": "STOP", "hold": "SET", "lift_h": 0.0}
    # 4: 파킹.
    qtbot.waitUntil(lambda: rig.log == ["rest"], timeout=1000)
    rig.robot.update(home=False, rest=True)
    # 5: 아웃트리거 올림.
    qtbot.waitUntil(lambda: rig.outrigger.calls == [0], timeout=1000)
    rig.outrigger.land(0.0)
    qtbot.waitUntil(lambda: bool(rig.done), timeout=1000)
    assert rig.done == [(True, "")]
    assert steps == ["home", "lift_zero", "lift_init", "park", "outrigger"]
    assert not rig.seq.active


def test_sends_the_robot_home_first_when_it_is_not_home(qtbot, rig) -> None:
    rig.robot["home"] = False
    rig.seq.start()
    qtbot.waitUntil(lambda: rig.log == ["home"], timeout=1000)
    qtbot.wait(80)
    assert rig.log == ["home"] and rig.lift.calls == [], "홈에 닿기 전에는 리프트를 움직이지 않는다"
    rig.robot["home"] = True
    qtbot.waitUntil(lambda: rig.lift.calls == [0.0], timeout=1000)


def test_init_waits_for_stop_or_hold_before_sending(qtbot, rig) -> None:
    rig.lift.position = 0.0
    rig.vehicle.last_status = {"state": "RUNNING", "hold": "SET", "lift_h": 0.0}
    rig.seq.start()
    qtbot.wait(100)
    assert rig.seq.step == "lift_init" and rig.vehicle.sent == [], "STOP · HOLD 가 아니면 보내지 않는다"
    rig.vehicle.last_status = {"state": "HOLD", "hold": "SET", "lift_h": 0.0}
    qtbot.waitUntil(lambda: rig.vehicle.sent == [{"cmd_init": 1}], timeout=1000)


def test_init_rejection_fails_the_sequence_with_the_reason(qtbot, rig) -> None:
    rig.lift.position = 0.0
    rig.seq.start()
    qtbot.waitUntil(lambda: bool(rig.vehicle.sent), timeout=1000)
    rig.vehicle.command_result.emit("manual_command", False, "AUTO initialization requires stationary STOP")
    qtbot.waitUntil(lambda: bool(rig.done), timeout=1000)
    ok, why = rig.done[0]
    assert not ok and "리프트 초기화" in why and "안내(AUTO initialization" in why
    assert rig.seq.failed_step == "lift_init" and rig.log == [], "실패하면 파킹으로 넘어가지 않는다"


def test_init_must_be_seen_within_the_limit(qtbot, rig) -> None:
    rig.lift.position = 0.0
    rig.seq.INIT_ENTER_MS = 100
    rig.seq.start()
    qtbot.waitUntil(lambda: bool(rig.vehicle.sent), timeout=1000)
    rig.vehicle.command_result.emit("manual_command", True, "accepted")
    qtbot.waitUntil(lambda: bool(rig.done), timeout=2000)
    assert not rig.done[0][0] and "시작되지 않았습니다" in rig.done[0][1]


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
    qtbot.waitUntil(lambda: bool(rig.vehicle.sent), timeout=1000)
    rig.vehicle.command_result.emit("manual_command", True, "accepted")
    rig.vehicle.last_status = {"state": "INITIALIZE"}
    qtbot.wait(60)
    rig.vehicle.last_status = {"state": "STOP", "hold": "SET"}
    qtbot.waitUntil(lambda: rig.log == ["rest"], timeout=1000)
    rig.seq.fail("로봇 파킹 거절 — 안전 모드")
    assert rig.done == [(False, "로봇 파킹 단계에서 멈췄습니다 — 로봇 파킹 거절 — 안전 모드")]
    assert rig.seq.failed_step == "park"


def test_cancel_stops_the_lift_it_was_moving(qtbot, rig) -> None:
    rig.seq.start()
    qtbot.waitUntil(lambda: rig.lift.calls == [0.0], timeout=1000)
    assert rig.seq.cancel() == "lift_zero"
    assert rig.lift.calls == [0.0, "cancel"] and not rig.seq.active and rig.done == []


def test_dummy_vehicle_skips_the_initialization(qtbot, rig) -> None:
    rig.lift.position = 0.0
    rig.seq.hooks.vehicle_real = lambda: False
    rig.seq.start()
    qtbot.waitUntil(lambda: rig.log == ["rest"], timeout=1000)
    assert rig.vehicle.sent == []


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
    qtbot.waitUntil(lambda: rig.seq.step == "lift_init", timeout=1000)


def test_initialization_finished_during_a_pause_moves_on_after_resume(qtbot, rig) -> None:
    rig.lift.position = 0.0
    rig.seq.start()
    qtbot.waitUntil(lambda: bool(rig.vehicle.sent), timeout=1000)
    rig.seq.pause()
    rig.vehicle.command_result.emit("manual_command", True, "accepted")
    rig.vehicle.last_status = {"state": "INITIALIZE", "hold": "SET"}
    qtbot.wait(80)
    rig.vehicle.last_status = {"state": "STOP", "hold": "SET"}
    qtbot.wait(80)
    assert rig.seq.step == "lift_init" and rig.log == [], "일시정지 중에는 파킹으로 넘어가지 않는다"
    rig.seq.resume()
    qtbot.waitUntil(lambda: rig.log == ["rest"], timeout=1000)


def test_outriggers_done_during_a_pause_finish_after_resume(qtbot, rig) -> None:
    rig.lift.position = 0.0
    rig.seq.hooks.vehicle_real = lambda: False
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
