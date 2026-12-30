"""AGV 제어 노드를 RCS 가 띄우고 거두는지 (2026-11-24) — 가짜 실행 파일로 본다."""

import os
import stat
import subprocess

import pytest

from smr_operator_ui.services import agv_node_supervisor as agv


def _install(tmp_path, body: str):
    """AMENT_PREFIX_PATH 아래에 가짜 agv_controller 와 controller.yaml 을 둔다."""
    exe = tmp_path / "lib" / "steer_agv_controller_py" / "agv_controller"
    exe.parent.mkdir(parents=True)
    exe.write_text("#!/bin/sh\n" + body + "\n")
    exe.chmod(exe.stat().st_mode | stat.S_IXUSR)
    params = tmp_path / "share" / "steer_agv_bringup" / "config" / "controller.yaml"
    params.parent.mkdir(parents=True)
    params.write_text("QUAD_STEER_AGV_CONTROLLER:\n  ros__parameters:\n    plc_port: 8501\n")
    return exe, params


@pytest.fixture
def supervisor(qtbot, tmp_path, monkeypatch):
    monkeypatch.setattr(agv, "LOG_PATH", tmp_path / "agv.log")
    node = agv.AgvNodeSupervisor()
    said: list[str] = []
    node.activity.connect(said.append)
    yield node, said
    node.stop()


def test_command_passes_the_plc_endpoint_after_the_params_file(supervisor, tmp_path, monkeypatch):
    node, _said = supervisor
    exe, params = _install(tmp_path, "sleep 30")
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))
    command = node.command()
    assert command[:4] == [str(exe), "--ros-args", "--params-file", str(params)]
    pairs = [command[i + 1] for i, arg in enumerate(command) if arg == "-p"]
    assert pairs[:5] == ["plc_enabled:=true", "plc_host:=192.168.11.10", "plc_port:=8501",
                         "plc_writes_enabled:=true", "debug_ui:=false"], "연결 설정 값을 yaml 위에 덮는다"
    # AGV 노드 기본 기록 폴더는 AGV 개발자 PC 경로(/home/rnd08/…) — 이 PC 경로로 바꿔 넘긴다.
    assert pairs[5].startswith("debug_log_dir:=") and pairs[5].endswith("steer_agv_debug")
    assert not any(p.startswith("max_lift_height") for p in pairs), "모르면 노드 기본값"
    # 마커 노드를 못 띄우는 구성(여기서는 마커 실행 파일이 없다) — 카메라 감시를 켜지 않는다(켜면 703).
    assert "camera_required:=false" in pairs
    node.max_lift_m = 5
    assert node.command()[-2:] == ["-p", "max_lift_height:=5.000"], "실수로 — 노드가 float 로 선언했다"
    assert not any("_timeout:=" in p for p in pairs), "실제 PLC 는 노드 기본 대기 한도를 쓴다"
    node.plc_host = "127.0.0.1"
    assert "plc_response_timeout:=2.0" in node.command() and "plc_feedback_timeout:=3.0" in node.command()
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path / "없음"))
    assert node.command() is None


def test_start_stop_and_state(supervisor, tmp_path, monkeypatch):
    node, said = supervisor
    _install(tmp_path, "sleep 30")
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))
    monkeypatch.setattr(node, "local_pids", lambda exclude=None: [])
    states: list[str] = []
    node.state_changed.connect(states.append)
    node.plc_host, node.plc_port = "127.0.0.1", 8501
    assert node.start() and node.running
    assert "127.0.0.1:8501" in node.state and any("AGV 제어 노드를 시작했습니다" in t for t in said)
    # 마커 노드를 못 띄우면(보정 파일 없음) 컨트롤러는 그대로 돌고 곡판 ALIGN 이 안 된다고 알린다.
    assert "마커 노드 꺼짐" in node.state and "곡판 ALIGN 준비 못 함" in said[-1]
    assert not node.start(), "이미 돌면 또 띄우지 않는다"
    assert node.started_at is not None, "앱이 시작 직후 카메라 703 을 가리는 데 쓴다"
    node.stop()
    assert not node.running and node.state == "꺼짐" and states[-1] == "꺼짐"
    assert node.started_at is None


def test_does_not_start_when_another_vehicle_node_is_there(supervisor, tmp_path, monkeypatch):
    node, said = supervisor
    _install(tmp_path, "sleep 30")
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))
    monkeypatch.setattr(node, "local_pids", lambda exclude=None: [])
    node.external_present = lambda: True
    assert not node.start() and not node.running
    assert "외부 차량 노드" in node.state
    node.external_present = lambda: False
    monkeypatch.setattr(node, "local_pids", lambda exclude=None: [4242])
    assert not node.start() and "4242" in node.state


def test_a_node_that_dies_at_once_is_reported_with_its_log(supervisor, tmp_path, monkeypatch, qtbot):
    node, said = supervisor
    _install(tmp_path, 'echo "ValueError: invalid PLC endpoint"; exit 3')
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))
    monkeypatch.setattr(node, "local_pids", lambda exclude=None: [])
    node._watch.setInterval(100)
    assert node.start()
    qtbot.waitUntil(lambda: not node.running and "종료 코드 3" in node.state, timeout=3000)
    assert "invalid PLC endpoint" in said[-1]


def test_finds_running_controllers_by_executable_name():
    """우리 자신(pytest)은 agv_controller 가 아니다 — 셀 것이 없다."""
    assert os.getpid() not in agv.AgvNodeSupervisor.local_pids()


# ---- 마커 노드 · 카메라 TF (곡판 ALIGN, 2026-11-30) ------------------------------------
def test_marker_and_camera_tf_commands(tmp_path, monkeypatch) -> None:
    """곡판 ALIGN 은 마커 노드 관측이 있어야 받는다 — 컨트롤러와 함께 마커 노드 · robot_state_publisher 를 띄운다."""
    from smr_operator_ui.services import agv_node_supervisor as mod

    ws = tmp_path / "ws"
    marker_prefix = ws / "install" / "steer_agv_marker"
    (marker_prefix / "lib" / "steer_agv_marker").mkdir(parents=True)
    exe = marker_prefix / "lib" / "steer_agv_marker" / "marker_localizer"
    exe.write_text("#!/bin/sh\n")
    calibration = (ws / "src" / "agv_controller" / "steer_agv" / "steer_agv_marker" / "config"
                   / "camera_1152x864.yaml")
    calibration.parent.mkdir(parents=True)
    calibration.write_text("image_width: 1152\n")
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(marker_prefix))
    node = mod.AgvNodeSupervisor()
    assert node.marker_calibration_path() == calibration, "보정 파일을 비우면 워크스페이스에서 찾는다"
    command = node.marker_command()
    assert command[0] == str(exe)
    assert "device:=/dev/camera_qr" in command and f"calibration_file:={calibration}" in command
    assert "marker_id:=0" in command
    # 마커 노드를 함께 띄우면 컨트롤러에 camera_required:=true — 런치 marker_camera:=true 와 같다(2026-12-02).
    controller = marker_prefix / "lib" / "steer_agv_controller_py" / "agv_controller"
    controller.parent.mkdir(parents=True)
    controller.write_text("#!/bin/sh\n")
    controller.chmod(0o755)
    assert "camera_required:=true" in node.command()
    node.marker_enabled = False
    assert "camera_required:=false" in node.command(), "마커 노드를 끄면 카메라 감시도 끈다"
    node.marker_enabled = True
    node.marker_calibration = str(tmp_path / "없는.yaml")
    assert node.marker_command() is None, "보정 파일이 없으면 띄우지 않는다"
    assert "camera_required:=false" in node.command(), "마커 노드를 못 띄우면 카메라 감시도 끈다"


def test_connection_screen_marker_fields_reach_the_supervisor(qtbot) -> None:
    from smr_operator_ui.app import OperatorWindow

    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    screen = window.screens["connection"]
    screen.field("마커 카메라").setText("/dev/video4")
    screen.field("마커 보정 파일").setText("/tmp/cam.yaml")
    window._apply_agv_node()
    assert (window.agv_node.marker_device, window.agv_node.marker_calibration) == ("/dev/video4", "/tmp/cam.yaml")
    window.close()


def test_old_default_camera_device_follows_the_udev_name(tmp_path, monkeypatch) -> None:
    """예전 기본값(/dev/video2)이 저장돼 있어도 /dev/camera_qr 가 있으면 그쪽을 연다(2026-12-02 현장 703).
    일부러 다른 장치를 적었으면 그대로 쓴다."""
    from smr_operator_ui.services import agv_node_supervisor as mod

    qr = tmp_path / "camera_qr"
    monkeypatch.setattr(mod, "MARKER_DEVICE", str(qr))
    node = mod.AgvNodeSupervisor()
    node.marker_device = "/dev/video2"
    assert node.camera_device() == "/dev/video2", "고정 이름이 없는 PC 는 적힌 그대로"
    qr.write_text("")
    assert node.camera_device() == str(qr)
    node.marker_device = "/dev/video4"
    assert node.camera_device() == "/dev/video4"
    node.marker_device = ""
    assert node.camera_device() == str(qr)


# ---- 「AGV 테스트 PLC」 연결권 넘기기 (2026-12-10) ------------------------------------------------
@pytest.fixture
def launcher(tmp_path):
    """바탕화면 아이콘처럼 `bash -i …/run_agv_test_plc.sh` 로 뜬 실행 스크립트 대역(잠만 잔다)."""
    folder = tmp_path / "launchers"
    folder.mkdir()
    script = folder / "run_agv_test_plc.sh"
    script.write_text("sleep 60\ntrue\n")
    proc = subprocess.Popen(["bash", str(script)])
    yield proc.pid
    proc.kill()
    proc.wait()


def test_handover_request_needs_the_live_launcher(supervisor, tmp_path, launcher):
    node, _said = supervisor
    node.handover_path = tmp_path / "handover"
    assert node.handover_pid() is None, "요청 파일이 없다"
    node.handover_path.write_text(f"{launcher}\n")
    assert node.handover_pid() == launcher
    node.handover_path.write_text("999999999\n")
    assert node.handover_pid() is None, "그 프로세스가 죽었으면(창을 강제로 닫음) 낡은 요청이다"
    node.handover_path.write_text("abc")
    assert node.handover_pid() is None


def test_stale_request_whose_pid_was_reused_is_ignored(supervisor, tmp_path):
    """현장(2026-12-10) — 창을 연 채 PC 를 끄면 요청 파일이 남고, 켠 뒤 그 번호를 다른 프로세스가 받는다."""
    node, _said = supervisor
    node.handover_path = tmp_path / "handover"
    node.handover_path.write_text(f"{os.getpid()}\n")      # 살아 있지만 실행 스크립트가 아니다
    assert node.handover_pid() is None
    node.handover_path.write_text("1\n")
    assert node.handover_pid() is None


def test_start_is_refused_while_handed_over(supervisor, tmp_path, monkeypatch, launcher):
    node, _said = supervisor
    _install(tmp_path, "sleep 30")
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path))
    node.handover_path = tmp_path / "handover"
    node.handover_path.write_text(str(launcher))
    assert node.start() is False and not node.running
    assert "AGV 테스트 PLC" in node.state


def test_handover_reply_is_written_only_on_change_and_cleared(supervisor, tmp_path):
    node, _said = supervisor
    node.reply_path = tmp_path / "reply"
    node.answer_handover("wait RCS 작업 중")
    assert node.reply_path.read_text(encoding="utf-8") == "wait RCS 작업 중\n"
    node.reply_path.write_text("x")
    node.answer_handover("wait RCS 작업 중")
    assert node.reply_path.read_text() == "x", "같은 답은 다시 쓰지 않는다"
    node.answer_handover("released")
    assert node.reply_path.read_text() == "released\n"
    node.answer_handover("")
    assert not node.reply_path.exists()
