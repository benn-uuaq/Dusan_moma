"""작업 끝 정리(ERUT initialize) — 아웃트리거 확인 → 로봇 홈 → 리프트 0 → 리프트 초기화 → 파킹 → 아웃트리거 올림.

리프트 초기화는 12-21 에 뺐다가 12-23 에 다시 넣었다 — AGV_BUSY(DM003)가 1 이 됐다 0 이 되면 끝이다."""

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
    status_changed = pyqtSignal(dict)
    busy_changed = pyqtSignal(int)

    def __init__(self) -> None:
        super().__init__()
        self.last_status = {"state": "HOLD", "hold": "SET"}
        self.busy = 0
        self.sent: list = []

    def manual(self, **fields) -> bool:
        self.sent.append(fields)
        return True

    def report(self, state: str) -> None:
        self.last_status = {"state": state, "hold": "SET"}
        self.status_changed.emit(self.last_status)

    def set_busy(self, busy: int) -> None:
        self.busy = busy
        self.busy_changed.emit(busy)

    def initialize(self) -> None:
        self.set_busy(1)
        self.set_busy(0)


@pytest.fixture
def rig(qtbot):
    robot = {"home": True, "rest": False, "down": True}
    vehicle = FakeVehicle()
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
        vehicle_real=lambda: True, explain=lambda message: f"안내({message})",
        lift=lift, outrigger=outrigger, vehicle=vehicle,
    )
    seq = WrapUpSequence(hooks)
    seq.POLL_MS = 20
    seq._timer.setInterval(20)
    done: list = []
    seq.finished.connect(lambda ok, why: done.append((ok, why)))
    return SimpleNamespace(seq=seq, robot=robot, log=log, lift=lift, outrigger=outrigger,
                           vehicle=vehicle, done=done)


def _pass_init(qtbot, rig) -> None:
    qtbot.waitUntil(lambda: bool(rig.vehicle.sent), timeout=1000)
    rig.vehicle.initialize()


def test_runs_every_step_in_order_and_reports_success(qtbot, rig) -> None:
    steps: list = []
    rig.seq.step_changed.connect(lambda key, _text: steps.append(key))
    assert rig.seq.start()
    # 1 → 3: 아웃트리거는 내려가 있고 이미 홈이라 홈은 건너뛰고 리프트를 0 으로 내린다.
    qtbot.waitUntil(lambda: rig.lift.calls == [0.0], timeout=1000)
    assert rig.log == [], "이미 홈이면 홈 명령을 보내지 않는다"
    rig.lift.land(0.0)
    # 4: 리프트 초기화 — AGV_BUSY 가 1 이 됐다 0 이 돼야 다음으로 간다(차량 상태는 내내 HOLD 여도).
    qtbot.waitUntil(lambda: rig.vehicle.sent == [{"cmd_init": 1}], timeout=1000)
    qtbot.wait(60)
    assert rig.seq.step == "lift_init", "아직 BUSY 0 — 끝난 것이 아니다"
    rig.vehicle.set_busy(1)
    qtbot.wait(60)
    rig.vehicle.set_busy(-1)
    qtbot.wait(60)
    assert rig.seq.step == "lift_init" and rig.log == [], "진단이 잠깐 끊긴 것은 끝이 아니다"
    rig.vehicle.set_busy(1)
    rig.vehicle.set_busy(0)
    # 5: 파킹.
    qtbot.waitUntil(lambda: rig.log == ["rest"], timeout=1000)
    rig.robot.update(home=False, rest=True)
    # 6: 아웃트리거 올림.
    qtbot.waitUntil(lambda: rig.outrigger.calls == [0], timeout=1000)
    rig.outrigger.land(0.0)
    qtbot.waitUntil(lambda: bool(rig.done), timeout=1000)
    assert rig.done == [(True, "")]
    assert steps == ["secure", "home", "lift_zero", "lift_init", "park", "outrigger"]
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
    _pass_init(qtbot, rig)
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
    _pass_init(qtbot, rig)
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


def test_the_lift_is_not_initialized_unless_the_arm_is_home(qtbot, rig) -> None:
    """초기화 중 리프트가 거의 10 cm 움직인다 — 보내기 직전에 팔이 홈인지 다시 본다."""
    rig.seq.start()
    qtbot.waitUntil(lambda: rig.lift.calls == [0.0], timeout=1000)
    rig.robot["home"] = False
    rig.lift.land(0.0)
    qtbot.waitUntil(lambda: bool(rig.done), timeout=1000)
    assert rig.vehicle.sent == [] and rig.seq.failed_step == "lift_init" and "홈이 아니라" in rig.done[0][1]


def test_an_old_agv_node_without_busy_is_followed_by_its_state(qtbot, rig) -> None:
    rig.lift.position, rig.vehicle.busy = 0.0, -1
    rig.seq.start()
    qtbot.waitUntil(lambda: bool(rig.vehicle.sent), timeout=1000)
    rig.vehicle.report("INITIALIZE")
    qtbot.wait(60)
    assert rig.seq.step == "lift_init"
    rig.vehicle.report("STOP")
    qtbot.waitUntil(lambda: rig.log == ["rest"], timeout=1000)


def test_parking_waits_for_the_vehicle_to_stand_after_the_initialization(qtbot, rig) -> None:
    rig.lift.position = 0.0
    rig.seq.start()
    qtbot.waitUntil(lambda: bool(rig.vehicle.sent), timeout=1000)
    rig.vehicle.report("INITIALIZE")
    rig.vehicle.initialize()
    qtbot.wait(80)
    assert rig.log == [], "BUSY 는 0 이지만 차량 상태가 아직 INITIALIZE 다"
    rig.vehicle.report("STOP")
    qtbot.waitUntil(lambda: rig.log == ["rest"], timeout=1000)


def test_a_refused_unstarted_or_faulty_initialization_fails_the_sequence(qtbot, rig) -> None:
    rig.lift.position = 0.0

    def run(act) -> str:
        rig.vehicle.sent.clear()
        rig.done.clear()
        rig.seq.start()
        qtbot.waitUntil(lambda: bool(rig.vehicle.sent), timeout=1000)
        act()
        qtbot.waitUntil(lambda: bool(rig.done), timeout=1000)
        assert not rig.done[0][0] and rig.seq.failed_step == "lift_init" and rig.log == []
        return rig.done[0][1]

    assert "안내(no)" in run(lambda: rig.vehicle.command_result.emit("manual_command", False, "no"))
    assert not rig.seq.lift_initializing
    rig.seq._init.ENTER_MS = 80
    assert "시작되지 않았습니다" in run(lambda: None)

    def fault() -> None:
        rig.vehicle.last_status = {"state": "ERROR", "hold": "SET", "error_code": 201}
    assert "201" in run(fault)


def test_initialization_that_ends_during_a_pause_moves_on_after_resume(qtbot, rig) -> None:
    rig.lift.position = 0.0
    rig.seq.start()
    qtbot.waitUntil(lambda: bool(rig.vehicle.sent), timeout=1000)
    assert rig.seq.pause() == "lift_init" and rig.seq.lift_initializing, "PLC 는 마저 한다 — 아직 선 것이 아니다"
    rig.vehicle.initialize()
    assert not rig.seq.lift_initializing
    qtbot.wait(80)
    assert rig.seq.step == "lift_init" and rig.log == [], "일시정지 중에는 파킹으로 넘어가지 않는다"
    rig.seq.resume()
    qtbot.waitUntil(lambda: rig.log == ["rest"], timeout=1000)


def test_a_cancelled_sequence_still_reports_the_running_initialization(qtbot, rig) -> None:
    rig.lift.position = 0.0
    rig.seq.start()
    qtbot.waitUntil(lambda: bool(rig.vehicle.sent), timeout=1000)
    rig.vehicle.set_busy(1)
    rig.seq.cancel()
    assert not rig.seq.active and rig.seq.lift_initializing
    rig.vehicle.set_busy(0)
    assert not rig.seq.lift_initializing and rig.log == [] and rig.done == []


def test_a_dummy_vehicle_skips_the_initialization(qtbot, rig) -> None:
    rig.lift.position = 0.0
    rig.seq.hooks.vehicle_real = lambda: False
    rig.seq.start()
    qtbot.waitUntil(lambda: rig.log == ["rest"], timeout=1000)
    assert rig.vehicle.sent == []


def test_outriggers_done_during_a_pause_finish_after_resume(qtbot, rig) -> None:
    rig.lift.position = 0.0
    rig.seq.start()
    _pass_init(qtbot, rig)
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
