"""정지한 작업이 리셋 뒤 이어서 돌지 않는다(2026-12-16 현장 버그).

로봇 작업 중(또는 RCS 버튼으로 시킨 동작 중) 정지를 눌렀는데 그 순간 세이프가드 · 보호정지로 정지(29999 stop)가
먹지 않으면 태스크가 일시정지로 남는다. 리셋으로 풀리면 컨트롤러가 그 태스크를 이어서 돌렸다. RCS 는 정지됨(3)을 볼
때까지 지켜보고, RCS 가 새로 시키지 않은 실행(1)이면 다시 세운다.
"""

import pytest

from smr_operator_ui.app import OperatorWindow


@pytest.fixture
def window(qtbot):
    w = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(w)
    qtbot.waitUntil(lambda: not w._initial_scopes, timeout=5000)
    w.commands = []
    real = w.ros_status.call_command

    def call(name, *args, **kwargs):
        w.ros_status.command_sent.emit(name)
        w.commands.append(name)
        return True
    w.ros_status.call_command = call
    w._real_call = real
    yield w
    w.close()


def test_a_task_that_resumes_after_a_reset_is_stopped_again(window) -> None:
    window._on_robot_task_state(window._TASK_STATE_RUNNING)
    window._stop_robot_scan()
    assert window.commands[-1] == "stop"
    window._on_robot_task_state(window._TASK_STATE_PAUSED)      # 세이프가드 — 정지가 안 먹고 일시정지로 남았다
    window.commands.clear()
    window._on_robot_task_state(window._TASK_STATE_RUNNING)     # 리셋 — 이어서 돈다
    assert window.commands[-1] == "stop", "다시 세운다"


def test_once_stopped_or_newly_commanded_it_is_left_alone(window) -> None:
    window._on_robot_task_state(window._TASK_STATE_RUNNING)
    window._stop_robot_scan()
    window._on_robot_task_state(window._TASK_STATE_STOPPED)     # 정지가 먹었다
    window.commands.clear()
    window._on_robot_task_state(window._TASK_STATE_RUNNING)
    assert window.commands == [], "정지된 뒤 새로 돈 것은 건드리지 않는다"

    window._stop_robot_scan()
    window._on_robot_task_state(window._TASK_STATE_PAUSED)
    window.ros_status.call_command("home")                       # RCS 가 새로 시켰다
    window.commands.clear()
    window._on_robot_task_state(window._TASK_STATE_RUNNING)
    assert window.commands == [], "RCS 가 시킨 새 동작은 세우지 않는다"
