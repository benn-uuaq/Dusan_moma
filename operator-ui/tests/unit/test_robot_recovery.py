"""RCS 리셋 때 로봇 알람 복구 (2026-12-01, robot_boot.RobotRecovery).

팔 전원이 꺼진 오류냐 아니냐로 리셋을 가른다:
  보호정지(팔 켜짐) → unlockProtectiveStop  (safety -r 은 켜진 팔도 끈다)
  위반 · 고장(팔 꺼짐) → safety -r → 전원 ON → 브레이크 해제 → RUNNING · 정상
  처음 · 끝에 closeSafetyDialog. 원격 모드부터 맞춘다(로컬 제어 모드에서 막히는 명령들).
  정상이 SETTLE_S 동안 이어져야 끝낸다 — 충돌 정지는 풀린 뒤 브레이크가 잠겨 IDLE 로 떨어진다(2026-12-17).
"""

import pytest

from smr_operator_ui import robot_boot

from smr_operator_ui.robot_boot import (
    CONTROL_REMOTE, MODE_IDLE, MODE_POWER_OFF, MODE_POWER_ON, MODE_RUNNING, OPERATION_AUTOMATIC,
    OPERATION_MANUAL, RobotRecovery,
)


class _Clock:
    def __init__(self) -> None:
        self.now = 1000.0

    def __call__(self) -> float:
        return self.now


@pytest.fixture
def clock(monkeypatch):
    c = _Clock()
    monkeypatch.setattr(robot_boot.time, "monotonic", c)
    return c


def _settle(r, clock) -> None:
    """정상이 SETTLE_S 동안 이어졌다(1 초 타이머 한 번)."""
    clock.now += r.SETTLE_S
    r._step()


def _recovery(qtbot, mode, safety, control=CONTROL_REMOTE):
    sent, events = [], []
    r = RobotRecovery(sent.append)
    r.activity.connect(events.append)
    r.finished.connect(lambda ok, why: events.append(("finished", ok, why)))
    r.on_connected(True)
    r.on_control_method(control)
    r.on_operation_mode(OPERATION_AUTOMATIC)
    r.on_mode(mode)
    r.on_safety_mode(safety)
    return r, sent, events


def test_healthy_robot_only_closes_the_alarm_dialog(qtbot) -> None:
    r, sent, _events = _recovery(qtbot, MODE_RUNNING, 1)
    assert r.start() is False and sent == ["close_safety_dialog"] and not r.active


def test_protective_stop_with_the_arm_on_only_unlocks(qtbot, clock) -> None:
    r, sent, events = _recovery(qtbot, MODE_RUNNING, 3)
    assert r.start() is True
    assert sent == ["close_safety_dialog", "unlock_protective_stop"]
    assert "safety_reset" not in sent, "safety -r 은 켜진 팔을 끈다 — 보호정지에는 안 쓴다"
    r.on_safety_mode(1)
    assert r.active, "정상이 보이자마자 끝내지 않는다 — 브레이크가 뒤늦게 잠길 수 있다"
    _settle(r, clock)
    assert not r.active and events[-1] == ("finished", True, "")
    assert sent[-1] == "close_safety_dialog", "끝에 알람 창을 한 번 더 닫는다"


def test_collision_stop_releases_the_brakes_after_the_unlock(qtbot, clock) -> None:
    """충돌 정지 — 팔 전원은 켜진 채 보호정지(3). 보호정지를 풀면 안전 모드는 정상이 되지만 브레이크가 잠겨
    IDLE 로 떨어진다 — 리셋이 브레이크 해제까지 해서 RUNNING 으로 되살려야 작업을 잇는다."""
    r, sent, events = _recovery(qtbot, MODE_RUNNING, 3)
    r.start()
    assert sent[-1] == "unlock_protective_stop"
    r.on_safety_mode(1)                       # 풀렸다 — 로봇 모드는 아직 RUNNING 으로 보인다
    clock.now += 0.5
    r.on_mode(MODE_IDLE)                      # 브레이크가 잠겼다
    assert r.active and sent[-1] == "brake_release" and "power_on" not in sent
    r.on_mode(MODE_RUNNING)
    assert r.active
    _settle(r, clock)
    assert not r.active and events[-1] == ("finished", True, "")


def test_collision_stop_tells_the_app_once_before_the_brakes_are_released(qtbot, clock) -> None:
    """켜져 있던 팔의 브레이크를 풀어야 하면(충돌 정지) brakes_locked 를 한 번 — 앱이 작업을 정지한다."""
    r, sent, _events = _recovery(qtbot, MODE_RUNNING, 3)
    seen = []
    r.brakes_locked.connect(lambda: seen.append(list(sent)))
    r.start()
    r.on_safety_mode(1)
    r.on_mode(MODE_IDLE)
    assert seen and "brake_release" not in seen[0], "브레이크를 풀기 전에 알린다"
    clock.now += r.RETRY_S + 1
    r._step()
    assert len(seen) == 1 and r.brake_lock_seen


def test_power_fault_recovery_is_not_a_collision_stop(qtbot, clock) -> None:
    r, sent, _events = _recovery(qtbot, MODE_POWER_OFF, 9)
    seen = []
    r.brakes_locked.connect(lambda: seen.append(True))
    r.start()
    r.on_safety_mode(1)
    r.on_mode(MODE_IDLE)
    assert sent[-1] == "brake_release" and seen == [] and not r.brake_lock_seen


def test_collision_stop_already_idle_releases_the_brakes(qtbot, clock) -> None:
    """리셋 때 이미 IDLE(안전 정상 · 브레이크 잠김)이면 바로 브레이크 해제."""
    r, sent, _events = _recovery(qtbot, MODE_IDLE, 1)
    assert r.start() is True
    assert sent == ["close_safety_dialog", "brake_release"]


def test_power_fault_resets_safety_then_powers_on_and_releases_brakes(qtbot, clock) -> None:
    r, sent, events = _recovery(qtbot, MODE_POWER_OFF, 9)
    r.start()
    assert sent == ["close_safety_dialog", "safety_reset"]
    r.on_safety_mode(1)                       # 안전 시스템이 다시 떴다 — 팔은 꺼진 채
    assert sent[-1] == "power_on"
    r.on_mode(MODE_POWER_ON)
    r.on_mode(MODE_IDLE)
    assert sent[-1] == "brake_release"
    r.on_mode(MODE_RUNNING)
    _settle(r, clock)
    assert events[-1] == ("finished", True, "") and "unlock_protective_stop" not in sent


def test_arm_simply_off_is_powered_on(qtbot) -> None:
    r, sent, _events = _recovery(qtbot, MODE_POWER_OFF, 1)
    r.start()
    assert sent == ["close_safety_dialog", "power_on"] and "safety_reset" not in sent


def test_local_control_switches_to_remote_first(qtbot) -> None:
    r, sent, _events = _recovery(qtbot, MODE_RUNNING, 3, control=1)
    r.start()
    assert sent == ["close_safety_dialog", "remote_control_on"]
    r.on_control_method(CONTROL_REMOTE)
    r._step()
    assert sent[-1] == "unlock_protective_stop"


def test_estop_and_manual_mode_wait_without_commands(qtbot) -> None:
    r, sent, events = _recovery(qtbot, MODE_POWER_OFF, 7)
    r.start()
    assert sent == ["close_safety_dialog"] and any("비상정지" in str(e) for e in events)
    r.on_operation_mode(OPERATION_MANUAL)
    r.on_safety_mode(1)                       # 비상정지는 풀렸지만 수동 모드
    assert sent == ["close_safety_dialog"] and any("수동 모드" in str(e) for e in events)


def test_gives_up_after_the_limit(qtbot) -> None:
    r, sent, events = _recovery(qtbot, MODE_POWER_OFF, 9)
    r.LIMIT_S = 0.0
    r.start()
    assert not r.active and events[-1][0] == "finished" and events[-1][1] is False


def test_without_a_link_nothing_is_sent(qtbot) -> None:
    sent = []
    r = RobotRecovery(sent.append)
    assert r.start() is False and sent == []


# ---- 레지스터 66 · 30001 robot_mode 맞대기 (2026-12-18 현장) -------------------------------------------
def test_arm_mode_is_trusted_only_when_both_sources_agree() -> None:
    assert robot_boot.arm_mode(MODE_IDLE, None) == MODE_IDLE, "30001 을 모르면 66"
    assert robot_boot.arm_mode(MODE_IDLE, MODE_IDLE) == MODE_IDLE
    assert robot_boot.arm_mode(MODE_IDLE, MODE_RUNNING) is None
    assert "IDLE(5)" in robot_boot.arm_modes_text(MODE_IDLE, MODE_RUNNING)
    assert "RUNNING(7)" in robot_boot.arm_modes_text(MODE_IDLE, MODE_RUNNING)


def test_reset_does_not_release_brakes_when_the_two_modes_differ(qtbot, clock) -> None:
    """세이프가드가 풀린 뒤 66 은 IDLE 인데 30001 은 RUNNING — 브레이크 해제 · 전원 ON 을 보내지 않는다."""
    r, sent, events = _recovery(qtbot, MODE_IDLE, 1)
    r.on_primary_mode(MODE_RUNNING)
    assert r.start() is True
    assert "brake_release" not in sent and "power_on" not in sent
    assert any("서로 다릅니다" in str(e) and "IDLE(5)" in str(e) for e in events)
    r.on_mode(MODE_RUNNING)                               # 같아졌다 — 정상
    _settle(r, clock)
    assert not r.active and events[-1] == ("finished", True, "")
    assert "brake_release" not in sent


def test_reset_releases_brakes_when_both_say_idle_and_logs_both(qtbot, clock) -> None:
    r, sent, events = _recovery(qtbot, MODE_IDLE, 1)
    r.on_primary_mode(MODE_IDLE)
    assert r.start() is True
    assert "brake_release" in sent
    assert any("브레이크를 풉니다" in str(e) and "30001 IDLE(5)" in str(e) for e in events)
