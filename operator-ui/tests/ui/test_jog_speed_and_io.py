from PyQt6.QtCore import Qt
from PyQt6.QtWidgets import QPushButton, QTableWidget

from smr_operator_ui.app import OperatorWindow
from smr_operator_ui.screens import CobotSettingsScreen


def test_mode_slot_buttons_are_not_clipped(qtbot) -> None:
    """세 줄짜리 슬롯 문구가 잘리지 않아야 한다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.resize(1280, 720)
    window.navigate("modes")
    window.show()
    qtbot.waitExposed(window)

    clipped = [
        b.text().replace("\n", " ")
        for b in window.screens["modes"].findChildren(QPushButton)
        if b.text().startswith("슬롯") and b.height() < b.minimumSizeHint().height()
    ]
    assert clipped == []
    window.close()


def test_io_screen_is_monitoring_only(qtbot) -> None:
    """I/O 화면은 조회만 한다 — 조작 버튼 · 출력 제어가 없다(2026-11-12, 수동 제어 화면에 있다)."""
    from PyQt6.QtWidgets import QPushButton
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    screen = window.screens["io"]
    table = screen.findChild(QTableWidget)

    assert table.columnCount() == 5
    # DO4(로봇 켜짐 알림)는 RCS 가 스스로 켜고 끈다 — 화면에는 값만 보인다(2026-12-22).
    assert [s["address"] for s in screen.signals if s["direction"] != "IN"] == ["DO4"]
    buttons = [b.text() for b in screen.findChildren(QPushButton)]
    assert "ON" not in buttons and "OFF" not in buttons
    assert not hasattr(screen, "output_requested")
    window.close()


def test_io_list_keeps_only_holder_sensors_and_vehicle_state(qtbot) -> None:
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    screen = window.screens["io"]
    addresses = [s["address"] for s in screen.signals]
    assert addresses == ["DI14", "DI15", "DO4", "TDI0", "TDI1", "TDI2", "CI0", "CI1", "CI4", "CI5", "SAFETY",
                         "R_ESTOP", "ESTOP", "SCAN", "HOLD", "LIFT", "LEVEL", "BATT", "STANDOFF", "STATE"]
    window.close()


def test_vehicle_status_reaches_the_io_list(qtbot) -> None:
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    screen = window.screens["io"]
    window.vehicle.status_changed.emit({
        "state": "HOLD", "hold": "SET", "error_code": 0, "lift_h": 1.2,
        "roll": 0.0, "pitch": 0.01745, "estop": False})
    value = lambda a: screen.value_items[a].text()        # noqa: E731
    state = lambda a: screen.status_items[a].text()       # noqa: E731
    assert value("HOLD") == "고정" and value("LIFT") == "1,200 mm"
    assert value("ESTOP") == "OFF" and state("ESTOP") == "정상"
    assert "pitch 1.00°" in value("LEVEL")
    assert value("SCAN") == "-" and state("SCAN") == "모름"     # 차량이 아직 모르는 값
    window.vehicle.status_changed.emit({"state": "ERROR", "error_code": 21, "estop": True})
    assert value("STATE") == "ERROR · 오류 21" and state("STATE") == "오류"
    assert state("ESTOP") == "정지"
    window.vehicle.online_changed.emit(False)              # 차량 상태가 끊겼다
    assert value("HOLD") == "-" and state("HOLD") == "수신 없음"
    window.close()


def test_cobot_settings_has_linear_speed(qtbot) -> None:
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    screen = window.screens["cobot"]

    assert CobotSettingsScreen.SPEED_FIELD in screen.values()
    assert screen.linear_speed() == 100
    window.close()


def test_cobot_settings_has_no_task_picker(qtbot) -> None:
    """태스크는 로봇 쪽에서 고정이라 여기서 고르는 목록이 없어야 한다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    screen = window.screens["cobot"]

    assert "선택 작업" not in screen.values()
    assert screen.task_status_label.text() == "확인 전"
    window.close()


def test_task_status_refresh_reaches_the_service_and_back(qtbot) -> None:
    """새로고침 버튼 → 29999 task_status 서비스 호출 → 응답이 라벨에 반영된다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    screen = window.screens["cobot"]
    calls: list[str] = []
    window.ros_status.call_command = lambda name: calls.append(name) or True

    refresh_button = next(b for b in screen.findChildren(QPushButton) if b.text() == "새로고침")
    qtbot.mouseClick(refresh_button, Qt.MouseButton.LeftButton)
    assert "task_status" in calls

    window._show_command_result("task_status", True, "[task -s] Result: Task is running")
    assert screen.task_status_label.text() == "Task is running"

    # 불러온 응답은 명령 · 앞 경로 없이 「Dusan/…」 부터만 보인다(2026-12-30 — 너무 길었다).
    path = "Dusan/dusan_v8/dusan_v8_nosensor.task"
    window._show_command_result("load_scan_task", True, f"[task -p {path}] Result: Loaded task: "
                                                        f"/home/elite/ELISIM/EliRobot/program/{path}")
    assert screen.task_status_label.text() == path
    window._show_command_result("load_scan_task", True, f"[task -p {path}] Result: File not found: /home/x/{path}")
    assert screen.task_status_label.text() == f"File not found: {path}", "못 찾았으면 까닭은 남긴다"

    window._show_command_result("task_status", False, "ROS 2에 연결되어 있지 않습니다.")
    assert "실패" in screen.task_status_label.text()
    window.close()


def test_speed_ratio_is_limited_to_robot_range(qtbot) -> None:
    """로봇 자체 속도 비율은 2~100 %만 허용한다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    screen = window.screens["cobot"]

    assert CobotSettingsScreen.RATIO_FIELD in screen.values()
    assert screen.speed_ratio() == 100
    widget = screen._fields[CobotSettingsScreen.RATIO_FIELD]
    assert widget.minimum() == 2
    assert widget.maximum() == 100
    window.close()


def test_reconnect_rewrites_volatile_registers(qtbot, tmp_path, monkeypatch) -> None:
    """레지스터는 전원을 내리면 사라지므로 연결될 때 속도를 다시 쓴다. 기준 위치 칸(스캔 대기 · 그리퍼
    부착 · 홈)은 RCS 가 더는 저장하지 않으므로(2026-12-08 — 조그 / 위치 저장 화면을 없앴다) 늘 0 으로 비워
    펜던트 값을 쓰게 한다 — 예전 기준 위치 파일이 남아 있어도 보내지 않는다."""
    import json

    monkeypatch.setenv("SMR_ROBOT_CONFIG_DIR", str(tmp_path))
    (tmp_path / "reference_poses.json").write_text(
        json.dumps({
            "standby_joint": {"values": [1.0, 2.0, 3.0, 4.0, 5.0, 6.0], "saved_at": "x"},
            "start_pose": {"values": [10.0, 20.0, 30.0, 0.0, 0.0, 0.0], "saved_at": "x"},
        }),
        encoding="utf-8",
    )

    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    poses: list[tuple[str, list]] = []
    values: list[tuple[str, int]] = []
    window.ros_status.send_pose = lambda name, v: poses.append((name, list(v))) or True
    window.ros_status.send_value = lambda name, v: values.append((name, v)) or True

    # 끊긴 상태에서는 아무것도 보내지 않는다.
    window.ros_status.connected_changed.emit(False)
    assert poses == [] and values == []

    window.ros_status.connected_changed.emit(True)

    assert sorted(poses) == sorted([("standby_joint", [0] * 6), ("start_pose", [0] * 6),
                                    ("home_joint", [0] * 6)])
    # 속도 설정도 같은 이유로 다시 올린다.
    assert ("linear_speed", 100) in values
    assert ("speed_ratio", 100) in values
    window.close()


def test_jog_page_is_replaced_by_scan_setup(qtbot) -> None:
    """설정 메뉴의 「Cobot 조그 / 위치 저장」 자리에 「스캔 작업 설정」이 있다(2026-12-08)."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    assert "cobot_jog" not in window.screens and not hasattr(window, "cobot_jog_screen")
    setup = window.screens["scan_setup"]
    assert setup.base_height_mm() == 960
    assert setup.holder_drop_mm(5) == 140 and setup.holder_drop_mm(8) == 140 and setup.holder_drop_mm(0) == 0, \
        "EOAT 중심거리 한 칸 — 5축 · 8축 같은 값, 노그리퍼 0"
    texts = [b.text() for b in window.screens["settings"].findChildren(QPushButton)]
    assert not any("조그" in t for t in texts)
    assert any("스캔 작업 설정" in t for t in texts), texts
    window.close()


