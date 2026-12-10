"""「AGV 테스트 PLC」 연결권 넘기기 (2026-12-10).

바탕화면 「AGV 테스트 PLC」는 AGV 담당 실행 명령(ros2 launch … debug_ui:=true)으로 AGV 제어 노드를 띄워 PC ↔ PLC
주고받기를 본다. PLC 연결 · 마커 카메라는 하나만 쥘 수 있어 RCS 가 자기 노드를 내려놓고(작업 중이면 미룸), 차량 명령 ·
상태는 그 노드와 그대로 주고받는다. 창을 닫으면 RCS 가 돌려받는다.
"""

import os
import subprocess

import pytest

from smr_operator_ui.app import OperatorWindow
from smr_operator_ui.services.agv_node_supervisor import AgvNodeSupervisor


@pytest.fixture
def window(qtbot, tmp_path, monkeypatch):
    w = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(w)
    qtbot.waitUntil(lambda: not w._initial_scopes, timeout=5000)
    w._agv_handover_timer.stop()                      # 시험에서는 손으로 돌린다
    w._ros_started = True
    w._vehicle_mode = lambda: "vehicle"
    screen = w.screens["connection"]
    monkeypatch.setattr(type(screen), "agv_node_mode", lambda self: "internal")
    node = w.agv_node
    node.handover_path = tmp_path / "handover"
    node.reply_path = tmp_path / "reply"
    state = {"running": True}
    monkeypatch.setattr(type(node), "running", property(lambda self: state["running"]))
    calls: list[str] = []
    node.stop = lambda timeout=5.0: calls.append("stop") or state.update(running=False)

    def fake_start():
        if node.handover_pid() is not None:
            node._set_state("「AGV 테스트 PLC」에 연결권을 넘김")
            return False
        calls.append("start")
        state["running"] = True
        return True
    node.start = fake_start
    node.restart = lambda: calls.append("restart") or True
    monkeypatch.setattr(AgvNodeSupervisor, "local_pids", staticmethod(lambda exclude=None: []))
    w._test_calls = calls
    w._test_state = state
    # 바탕화면 아이콘처럼 `bash …/run_agv_test_plc.sh` 로 뜬 실행 스크립트 대역 — 요청 파일엔 이 번호를 쓴다.
    script = tmp_path / "launchers" / "run_agv_test_plc.sh"
    script.parent.mkdir()
    script.write_text("sleep 60\ntrue\n")
    launcher = subprocess.Popen(["bash", str(script)])
    w._test_launcher = launcher.pid
    yield w
    w.close()
    launcher.kill()
    launcher.wait()


def _request(window) -> None:
    window.agv_node.handover_path.write_text(str(window._test_launcher))


def _reply(window) -> str:
    try:
        return window.agv_node.reply_path.read_text(encoding="utf-8").strip()
    except OSError:
        return ""


def test_hands_over_and_takes_back(window, monkeypatch) -> None:
    _request(window)
    window._check_agv_handover()
    assert window._test_calls == ["stop"] and _reply(window) == "released"
    assert window._agv_handed_over
    assert "연결권을 넘겼습니다" in window.main_screen.activity_label.text()

    # 넘긴 동안 연결 설정을 저장해도 다시 띄우지 않는다.
    window._apply_agv_node()
    assert window._test_calls == ["stop"]

    # 창을 닫았다 — 요청 파일이 없어지고 넘겨준 노드의 차량 상태가 끊기면 돌려받는다.
    window.agv_node.handover_path.unlink()
    monkeypatch.setattr(type(window.vehicle), "online", property(lambda self: False))
    window._check_agv_handover()
    assert window._test_calls == ["stop", "start"] and not window._agv_handed_over
    assert _reply(window) == "", "답 파일을 지운다"
    assert "돌려받아" in window.main_screen.activity_label.text()


def test_take_back_waits_for_the_external_node_to_go(window, monkeypatch) -> None:
    _request(window)
    window._check_agv_handover()
    window.agv_node.handover_path.unlink()
    monkeypatch.setattr(AgvNodeSupervisor, "local_pids", staticmethod(lambda exclude=None: [4242]))
    window._check_agv_handover()
    assert window._test_calls == ["stop"], "넘겨준 노드가 아직 내려가는 중이다"
    monkeypatch.setattr(AgvNodeSupervisor, "local_pids", staticmethod(lambda exclude=None: []))
    monkeypatch.setattr(type(window.vehicle), "online", property(lambda self: True))
    window._check_agv_handover()
    assert window._test_calls == ["stop"], "그 노드의 차량 상태가 끊기기를 잠깐 기다린다"
    window._agv_take_back_since -= window.AGV_TAKE_BACK_WAIT_S + 1
    window._check_agv_handover()
    assert window._test_calls == ["stop", "start"], "한도가 지나면 그냥 띄워 본다"


def test_handover_waits_while_a_job_runs(window) -> None:
    window._agv_busy = lambda: True
    _request(window)
    window._check_agv_handover()
    assert window._test_calls == [] and _reply(window).startswith("wait")
    assert "작업" in _reply(window)
    window._agv_busy = lambda: False
    window._check_agv_handover()
    assert window._test_calls == ["stop"] and _reply(window) == "released"


def test_stale_request_from_a_dead_launcher_is_ignored(window) -> None:
    window.agv_node.handover_path.write_text("999999999")
    window._check_agv_handover()
    assert window._test_calls == [] and not window._agv_handed_over


def test_stale_request_whose_pid_now_belongs_to_another_program_is_ignored(window) -> None:
    """현장(2026-12-10) — 「AGV 테스트 PLC」를 실행하지도 않았는데 늘 「넘김」. 창을 연 채 PC 를 끄면 요청 파일이 남고,
    켠 뒤 그 번호를 다른 프로세스가 받아 살아 있는 것으로 보였다."""
    window.agv_node.handover_path.write_text(str(os.getpid()))
    window._check_agv_handover()
    window._apply_agv_node()
    assert not window._agv_handed_over and "stop" not in window._test_calls
    assert "연결권을 넘김" not in window._receiver_status()[0]


def test_receiver_shows_the_handover_and_vehicle_link_stays(window, monkeypatch) -> None:
    monkeypatch.setattr(AgvNodeSupervisor, "local_vehicle_nodes",
                        classmethod(lambda cls, exclude=None: [(4242, "agv_controller")]))
    monkeypatch.setattr(type(window.vehicle), "online", property(lambda self: True))
    window.vehicle.status_publishers = lambda: ["QUAD_STEER_AGV_CONTROLLER"]
    _request(window)
    window._check_agv_handover()
    text, kind = window._receiver_status()
    assert "연결권을 넘김" in text and "agv_controller pid 4242" in text and kind == "StatusGood"
    sent: list = []
    window.vehicle.control = lambda command, **kw: sent.append(command) or True
    window.screens["manual"].set_available(True)
    window.screens["manual"].stop_button.click()
    assert sent == ["STOP"] and window._agv_handed_over, "차량 명령은 넘긴 동안에도 같은 /vehicle/* 로 그 노드에 간다"


def test_without_ros_nothing_is_touched(window) -> None:
    window._ros_started = False
    _request(window)
    window._check_agv_handover()
    assert window._test_calls == [] and _reply(window) == ""


# ---- 차량 PLC 미리 쓰기 — 거리 유지 DM110 · 주행 속도 DM106 (2026-12-10) ------------------------------
def _preset_spy(window, monkeypatch):
    sent: list = []
    window._plc_preset.send = lambda host, port, standoff, speed, wait=False: sent.append(
        (host, port, standoff, speed)) or True
    monkeypatch.setattr(type(window.vehicle), "online", property(lambda self: True))
    return sent


def test_connecting_writes_the_saved_standoff_and_speed(window, monkeypatch) -> None:
    sent = _preset_spy(window, monkeypatch)
    window.vehicle.online_changed.emit(True)
    host, port = window.screens["connection"].plc_endpoint()
    vehicle = window.screens["vehicle"]
    assert sent == [(host, port, 850.0, vehicle.speed_mm_s())]


def test_preset_is_skipped_without_plc_writes_or_while_busy(window, monkeypatch) -> None:
    sent = _preset_spy(window, monkeypatch)
    window._agv_busy = lambda: True
    assert not window._preset_vehicle_plc("연결")
    window._agv_busy = lambda: False
    monkeypatch.setattr(type(window.screens["connection"]), "plc_writes", lambda self: False)
    assert not window._preset_vehicle_plc("연결")
    assert sent == []


def test_preset_is_written_again_after_a_drive(window, monkeypatch) -> None:
    sent = _preset_spy(window, monkeypatch)
    busy = {"v": True}
    window._agv_busy = lambda: busy["v"]
    window._preset_after_drive()
    assert sent == []
    busy["v"] = False
    window._preset_after_drive()
    assert len(sent) == 1, "AGV 노드가 멈추며 DM106 을 0 으로 썼다 — 다시 쓴다"
    window._preset_after_drive()
    assert len(sent) == 1


def test_preset_result_is_shown(window) -> None:
    window._plc_preset_why = "연결"
    window._on_plc_preset_done(True, "거리 유지 850 mm(DM110) · 주행 속도 100 mm/s(DM106)")
    assert "미리 썼습니다" in window.main_screen.activity_label.text()
    window._on_plc_preset_done(False, "PLC 192.168.11.10:8501 — timed out")
    assert "미리 쓰기 실패" in window.main_screen.activity_label.text()
