"""RCS 가 띄운 AGV 노드의 시작 직후 카메라 703 (2026-12-02).

AGV 노드는 camera_required 면 뜬 뒤 3 초 안에 마커 카메라 영상 신호가 없으면 703 을 걸고 리셋 전까지 둔다 —
카메라를 여는 데 더 걸려 RCS 가 띄우자마자 703 이 남아 캘리브레이션이 멈췄다. 시작 직후면 RCS 가 리셋한다.
"""

import time

from smr_operator_ui.app import OperatorWindow


def _window(qtbot):
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    sent: list[dict] = []
    window.vehicle.control = lambda state="", reset=False, job_cancel=False: sent.append(
        {"state": state, "reset": reset}) or True
    return window, sent


def _status(code: int) -> dict:
    return {"state": "ERROR" if code else "STOP", "hold": "RELEASE", "error_code": code,
            "error_msg": "703 CAMERA_VIDEO_LOST" if code else "", "lift_h": 0.0}


def test_camera_fault_right_after_rcs_started_the_agv_node_is_reset(qtbot) -> None:
    window, sent = _window(qtbot)
    window.agv_node.started_at = time.monotonic()
    window._reset_startup_camera_fault(_status(703))
    assert sent == [{"state": "", "reset": True}]
    window._reset_startup_camera_fault(_status(703))
    assert len(sent) == 1, "몇 초에 한 번만 다시 보낸다"
    window._camera_reset_at -= window.CAMERA_RESET_RETRY_S + 0.1
    window._reset_startup_camera_fault(_status(703))
    assert len(sent) == 2, "카메라가 아직 켜지는 중이면 다시 보낸다"
    window.close()


def test_camera_fault_long_after_start_is_left_and_explained(qtbot) -> None:
    window, sent = _window(qtbot)
    said: list[str] = []
    window.main_screen.activity_shown.connect(said.append)
    window.agv_node.started_at = time.monotonic()
    window._reset_startup_camera_fault(_status(703))
    window.agv_node.started_at = time.monotonic() - window.STARTUP_CAMERA_RESET_S - 1
    window._reset_startup_camera_fault(_status(703))
    window._reset_startup_camera_fault(_status(703))
    assert len(sent) == 1, "운전 중 703 은 진짜 카메라 끊김 — 리셋하지 않는다"
    assert sum("카메라 영상이 들어오지 않습니다" in t for t in said) == 1, "한 번만 알린다"
    window.close()


def test_external_agv_node_camera_fault_is_not_touched(qtbot) -> None:
    window, sent = _window(qtbot)
    window.agv_node.started_at = None                 # RCS 가 띄운 노드가 아니다
    window._reset_startup_camera_fault(_status(703))
    window._reset_startup_camera_fault(_status(0))
    assert sent == []
    window.close()
