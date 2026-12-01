"""RCS 리셋 때 로봇 알람 복구 (2026-12-01, robot_boot.RobotRecovery).

팔 전원이 꺼진 오류냐 아니냐로 리셋을 가른다:
  보호정지(팔 켜짐) → unlockProtectiveStop  (safety -r 은 켜진 팔도 끈다)
  위반 · 고장(팔 꺼짐) → safety -r → 전원 ON → 브레이크 해제 → RUNNING · 정상
  처음 · 끝에 closeSafetyDialog. 원격 모드부터 맞춘다(로컬 제어 모드에서 막히는 명령들).
"""

from smr_operator_ui.robot_boot import (
    CONTROL_REMOTE, MODE_IDLE, MODE_POWER_OFF, MODE_POWER_ON, MODE_RUNNING, OPERATION_AUTOMATIC,
    OPERATION_MANUAL, RobotRecovery,
)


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


def test_protective_stop_with_the_arm_on_only_unlocks(qtbot) -> None:
    r, sent, events = _recovery(qtbot, MODE_RUNNING, 3)
    assert r.start() is True
    assert sent == ["close_safety_dialog", "unlock_protective_stop"]
    assert "safety_reset" not in sent, "safety -r 은 켜진 팔을 끈다 — 보호정지에는 안 쓴다"
    r.on_safety_mode(1)
    assert not r.active and events[-1] == ("finished", True, "")
    assert sent[-1] == "close_safety_dialog", "끝에 알람 창을 한 번 더 닫는다"


def test_power_fault_resets_safety_then_powers_on_and_releases_brakes(qtbot) -> None:
    r, sent, events = _recovery(qtbot, MODE_POWER_OFF, 9)
    r.start()
    assert sent == ["close_safety_dialog", "safety_reset"]
    r.on_safety_mode(1)                       # 안전 시스템이 다시 떴다 — 팔은 꺼진 채
    assert sent[-1] == "power_on"
    r.on_mode(MODE_POWER_ON)
    r.on_mode(MODE_IDLE)
    assert sent[-1] == "brake_release"
    r.on_mode(MODE_RUNNING)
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
