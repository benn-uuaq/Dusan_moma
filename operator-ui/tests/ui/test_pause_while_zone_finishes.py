"""구역 마감 중 일시정지(ERUT 문의 Q-62, 2026-12-16).

12-15 현장: 구역이 거의 끝날 때 ERUT 가 pause 를 보냈다. 스캔은 이미 끝나(시퀀서 DONE) 로봇이 스캔 태스크 끝부분에서
홈으로 접는 중이었고, RCS 는 홈에 닿으면 완료를 내려고 기다리던 참이었다. pause 를 받는 곳에 이 구간이 없어 200 만
답하고 아무것도 세우지 않았다 — 로봇은 그대로 접었고 약 7초 뒤 완료(200)가 나갔다. 브릿지는 「일시정지가 닿지
않았다(E7203)」로 알렸다. 이제 로봇 태스크를 29999 pause 로 그 자리에 세우고(paused), resume 이면 play 로 잇고
홈에 닿은 뒤에야 완료를 낸다.
"""

import pytest

from smr_operator_ui.app import OperatorWindow
from smr_operator_ui.services import SequencerState


@pytest.fixture
def window(qtbot):
    w = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(w)
    qtbot.waitUntil(lambda: not w._initial_scopes, timeout=5000)
    w.commands = []
    w.ros_status.call_command = lambda name, *args, **kwargs: w.commands.append(name) or True
    w.ros_status.send_value = lambda name, value: True
    w.events = []
    w.erut_session.client.publish_event = (
        lambda name, req_id, action, status_code=200, error=None, **extra:
        w.events.append((name, action, status_code)) or True)
    w.erut_session.client.publish_res = lambda *args, **kwargs: True
    yield w
    w.close()


def _finishing(w) -> None:
    """스캔은 끝났고 로봇이 스캔 태스크 끝부분에서 홈으로 접는 중 — 완료는 홈에 닿은 뒤에 낸다."""
    w._on_robot_at_home(True)
    w._on_robot_at_home(False)
    w._on_robot_task_state(w._TASK_STATE_RUNNING)
    session = w.erut_session
    session._start_req_id, session._job_id = "s1", "jb1"
    w.sequencer._set_state(SequencerState.DONE)
    w._on_zone_complete()
    assert w.events == [] and session.activity_state() == "running"


def test_pause_while_folding_home_holds_the_robot_and_resume_completes(window) -> None:
    _finishing(window)
    session = window.erut_session
    session.handle_request("pause", {"req_id": "pa1"})
    assert window.commands[-1] == "pause", "로봇 태스크를 그 자리에 세운다(29999 pause)"
    window._on_robot_task_state(window._TASK_STATE_PAUSED)
    assert session.activity_state() == "paused"
    window._run_pending_motions(timed_out=True)
    assert window.events == [], "일시정지 중에는 완료를 내지 않는다(기다림 한도가 지나도)"

    session.handle_request("resume", {"req_id": "re1"})
    assert window.commands[-1] == "play"
    window._on_robot_task_state(window._TASK_STATE_RUNNING)
    assert session.activity_state() == "running"
    window._on_robot_task_state(3)                     # 태스크가 홈에서 끝났다
    window._on_robot_at_home(True)
    assert window.events == [("complete", "start", 200)]


def test_abort_while_paused_in_the_finish_drops_the_completion(window) -> None:
    _finishing(window)
    session = window.erut_session
    session.handle_request("pause", {"req_id": "pa1"})
    window._on_robot_task_state(window._TASK_STATE_PAUSED)
    session.handle_request("abort", {"req_id": "ab1"})
    window._on_robot_task_state(3)
    window._on_robot_at_home(True)
    assert window.events == [], "abort 된 구역은 완료를 내지 않는다"
