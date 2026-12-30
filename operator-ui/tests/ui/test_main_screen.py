import pytest

from PyQt6.QtCore import Qt
from PyQt6.QtWidgets import QApplication, QMessageBox

from smr_operator_ui.services.erut_session import HOME_BUSY_TEXT
from smr_operator_ui.app import OperatorWindow, _scale_stylesheet
from smr_operator_ui.services import GridPlan, SequencerState
from smr_operator_ui.state import CyclePhase


def test_start_and_pause_cycle(qtbot) -> None:
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.show()
    qtbot.mouseClick(window.main_screen.start_button, Qt.MouseButton.LeftButton)
    assert window.simulator.snapshot.cycle.running is True
    assert window.simulator.snapshot.cycle.phase is CyclePhase.SECURING
    qtbot.mouseClick(window.main_screen.pause_button, Qt.MouseButton.LeftButton)
    assert window.simulator.snapshot.cycle.paused is True
    assert window.simulator.snapshot.cycle.phase is CyclePhase.PAUSED
    window.close()


def test_manual_navigation(qtbot) -> None:
    """'수동 제어'는 주요 제어에서 뺐다 — 설정/로그 메뉴를 통해서만 간다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.show()
    window.navigate("manual")
    assert window.stack.currentWidget() is window.screens["manual"]
    window.screens["manual"].back_requested.emit()
    assert window.stack.currentWidget() is window.main_screen
    window.close()


def test_probe_error_reaches_alarm_and_erut(qtbot) -> None:
    """센서판이 halt() 전에 남기는 probe_error(레지스터 299, scan_state의

    10번째 값)를 알람 목록 + ERUT evt/error(erut_session.raise_error)로
    내보내야 한다. 같은 코드가 반복되면 다시 안 나가고, 0으로 돌아오면
    같은 code 에 cleared=true 로 해제를 한 번 내보낸다(if-0.3 부터).
    탐촉자 접촉 실패는 공통 번호 E3001 에 어느 탐촉자인지(probe)를 싣는다
    (if-0.9 탭11 Q-26 — 예전 3S 코드 E9101~E9103).
    """
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    raised: list[dict] = []
    window.erut_session.raise_error = lambda fields: raised.append(fields)

    base = [4, 1, 3, 0, 1, 0, 237, 0, 0]  # state, row_idx, rows, ... (9 값)
    window.ros_status.scan_state_changed.emit(base + [2])  # probe_l 접촉 실패

    assert len(raised) == 1
    assert raised[0]["code"] == "E3001"
    assert raised[0]["name"] == "PROBE_CONTACT_FAILED"
    assert raised[0]["probe"] == "left"
    assert raised[0]["level"] == "stop"
    alarms = [window.cobot_manual_screen.alarm_list.item(i).text()
              for i in range(window.cobot_manual_screen.alarm_list.count())]
    assert any("좌측" in text for text in alarms)

    # 같은 코드가 반복 수신돼도 중복으로 나가면 안 된다.
    window.ros_status.scan_state_changed.emit(base + [2])
    assert len(raised) == 1

    # 0으로 되돌아오면(dus_init 재실행) 해제 통보를 한 번 내보낸다.
    window.ros_status.scan_state_changed.emit(base + [0])
    assert len(raised) == 2
    assert raised[-1]["code"] == "E3001"
    assert raised[-1]["cleared"] is True
    window.close()


def test_robot_alarm_reaches_alarm_list_and_erut(qtbot) -> None:
    """로봇(30001 포트) 실시간 알람 스트림도 알람 목록 + ERUT evt/error 로

    나가야 한다. probe_error 와 달리 상태가 아니라 이벤트라서 중복
    억제/CLEAR 는 ROS 쪽(AlarmManager)이 이미 처리하고 넘어오므로,
    여기서는 받은 그대로 매번 내보내면 된다.
    """
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    raised: list[dict] = []
    window.erut_session.raise_error = lambda fields: raised.append(fields)

    window.ros_status.alarm_received.emit("[ALARM MSG] PROBE_R: NO IK SOLUTION")

    assert len(raised) == 1
    assert raised[0]["code"] == "E9201"
    assert raised[0]["name"] == "ROBOT_ALARM"
    assert raised[0]["detail"] == "[ALARM MSG] PROBE_R: NO IK SOLUTION"
    alarms = [window.cobot_manual_screen.alarm_list.item(i).text()
              for i in range(window.cobot_manual_screen.alarm_list.count())]
    assert any("PROBE_R" in text for text in alarms)

    # 같은 문구가 다시 와도(ROS 쪽에서 창이 지나 다시 보낸 경우) 여기서는
    # 그대로 다시 내보낸다 — 중복 억제는 ROS 쪽 책임이다.
    window.ros_status.alarm_received.emit("[ALARM MSG] PROBE_R: NO IK SOLUTION")
    assert len(raised) == 2
    window.close()


def test_stop_button_stops_simulator_and_sequencer(qtbot) -> None:
    """'정지' 버튼이 화면 시뮬레이터와 순회(→ 로봇)를 모두 멈춘다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.show()
    qtbot.mouseClick(window.main_screen.start_button, Qt.MouseButton.LeftButton)
    assert window.simulator.snapshot.cycle.running is True
    qtbot.mouseClick(window.main_screen.stop_button, Qt.MouseButton.LeftButton)
    assert window.simulator.snapshot.cycle.running is False
    assert window.simulator.snapshot.cycle.phase is CyclePhase.IDLE
    window.close()


def test_back_returns_to_previous_screen(qtbot) -> None:
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.show()
    window.navigate("settings")
    window.navigate("system")
    window.screens["system"].back_requested.emit()
    assert window.stack.currentWidget() is window.screens["settings"]
    window.screens["settings"].back_requested.emit()
    assert window.stack.currentWidget() is window.main_screen
    assert list(window._navigation_history) == []
    window.close()


def test_direct_main_navigation_clears_history(qtbot) -> None:
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.show()
    window.navigate("settings")
    window.navigate("system")

    window.navigate("main")

    assert window.stack.currentWidget() is window.main_screen
    assert list(window._navigation_history) == []
    window.close()


def _robot_ready(window) -> None:
    """작업 영역을 로봇에 보낼 수 있는 상태로 만든다.

    Modbus 가 붙어 있고 태스크가 안 도는 동안에만 보내므로, 전송을 확인하는
    테스트는 그 상태를 먼저 만들어야 한다.

    시그널을 쏘지 않고 상태만 세운다 — `connected_changed` 는 TPAC 폴러까지
    함께 켜서 이 테스트와 상관없는 소켓·스레드가 뜬다. 시그널 배선 자체는
    `test_work_area_is_held_back_while_the_robot_task_runs` 가 따로 본다.
    """
    window._robot_link_up = True
    window._robot_task_state = 0


def _start_rcs_job(window) -> None:
    """RCS '검사 시작'으로 실제 순회를 띄운다(로봇 명령은 가로챈다)."""
    _task_spy(window)
    window.main_screen.rect_view.set_work_area(721.0, 500.0, 30.0, 20.0)
    window.main_screen.orbit_view.set_target_dimensions(1.6692, 2.0)
    window._start_inspection()
    assert window.sequencer.plan is not None, "순회가 시작되지 않았다"


def test_robot_restart_stops_before_play(qtbot, monkeypatch) -> None:
    """셀마다 로봇을 stop 한 뒤 play 해야 한다.

    로봇 태스크는 한 셀을 끝낸 뒤에도 RUNNING 으로 남아 있어서 play 만
    보내면 컨트롤러가 거부한다. 게다가 dus_init 은 태스크가 시작될 때만
    작업 영역(256~259)을 읽으므로, 멈췄다 켜지 않으면 이전 셀 치수로
    계속 돈다(원통 전체 높이로 46행을 긁던 문제).
    """
    from smr_operator_ui.app import ROBOT_RESTART_DELAY_MS

    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    calls: list[str] = []
    monkeypatch.setattr(
        window.ros_status, "call_command",
        lambda name: calls.append(name) or True,
    )

    window._start_robot_scan()
    # 원격 제어를 먼저 켜야 play/stop 이 먹는다.
    assert calls == ["remote_control_on", "stop"]

    # 출발은 컨트롤러가 태스크를 정리할 시간을 두고 뒤따른다 — 노드가 스캔 태스크를 불러와 틀고
    # 실제로 도는지까지 본다(start_scan_task, 2026-12-03).
    qtbot.waitUntil(lambda: calls == ["remote_control_on", "stop", "start_scan_task"],
                    timeout=ROBOT_RESTART_DELAY_MS + 2000)
    window.close()


def test_sequencer_drives_cycle_display_not_a_timer(qtbot) -> None:
    """진행 표시는 시퀀서를 따라가야 한다. 자체 타이머로 앞서 나가면 안 된다.

    예전에는 InspectionSimulator 가 1.2초마다 단계를 넘겨서, 로봇이 아직
    첫 셀에 있는데도 화면만 마지막 구간까지 가버렸다.
    """
    from smr_operator_ui.services import SequencerState
    from smr_operator_ui.state import CyclePhase

    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    _start_rcs_job(window)

    # 첫 셀에서는 구간도 1이어야 한다.
    assert window.simulator.snapshot.cycle.current_segment == 1
    assert window.simulator.snapshot.cycle.total_segments == window.sequencer.plan.column_count

    # 데모 타이머가 살아 있으면 시간이 지나며 구간이 저절로 올라간다.
    qtbot.wait(400)
    assert window.simulator.snapshot.cycle.current_segment == 1, "화면이 혼자 앞서 나갔다"

    # 스캔 중에는 3번 단계(Cobot 검사)가 켜져야 한다.
    window.sequencer._set_state(SequencerState.SCANNING)
    assert window.simulator.snapshot.cycle.phase is CyclePhase.INSPECTING
    window.close()


def test_step_display_advances_in_order(qtbot) -> None:
    """안전 순서 5단계가 1 → 2 → 3 → 4 → 5 로만 흘러야 한다.

    5단계는 구간(열)마다 반복된다. 한 열 안에서 리프트로 셀을 옮기는 것은
    3단계(Cobot 검사) 안이라 표시가 2단계로 되돌아가면 안 된다.
    """
    from smr_operator_ui.services import SequencerState

    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    order = window.main_screen._phase_order

    def active_step() -> int:
        phase = window.simulator.snapshot.cycle.phase
        return order.index(phase) + 1 if phase in order else 0

    _start_rcs_job(window)

    # 차량은 이미 1구역에 있으므로 1단계(정지·고정)부터 시작한다.
    seen = [active_step()]
    for state in (
        SequencerState.LEVELING,       # 2 수평 보정
        SequencerState.SCANNING,       # 3 검사
        SequencerState.MOVING_LIFT,    # 3 유지 (셀 사이 리프트 이동)
        SequencerState.SCANNING,       # 3 유지
        SequencerState.RETRACTING,     # 4 안전 위치
        SequencerState.MOVING_AMR,     # 5 다음 구간 이동
    ):
        window.sequencer._set_state(state)
        seen.append(active_step())

    assert seen == [1, 2, 3, 3, 3, 4, 5]
    # 5단계가 모두 화면에 있어야 한다.
    assert len(window.main_screen.steps) == 5
    window.close()


def test_linear_speed_is_capped_at_safety_limit(qtbot, monkeypatch) -> None:
    """작업 속도(스캔 외 이동)는 로봇 안전 설정의 TCP 한계 250 mm/s 를 넘겨 보낼 수 없다."""
    from smr_operator_ui.app import MAX_LINEAR_SPEED_MM_S
    from smr_operator_ui.screens import CobotSettingsScreen

    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    sent: list[tuple[str, int]] = []
    monkeypatch.setattr(
        window.ros_status, "send_value",
        lambda name, value: sent.append((name, value)) or True,
    )
    monkeypatch.setattr(window.ros_status, "writable", lambda name: True)

    window._send_linear_speed("cobot", {
        CobotSettingsScreen.SPEED_FIELD: 400,
        CobotSettingsScreen.RATIO_FIELD: 100,
    })

    assert ("linear_speed", MAX_LINEAR_SPEED_MM_S) in sent
    assert MAX_LINEAR_SPEED_MM_S == 250
    window.close()


def test_erut_scan_speed_only_sets_the_scan_ratio(qtbot, monkeypatch) -> None:
    """ERUT 스캔 속도는 ㄹ자 스캔에만(307) — 로봇 전체 속도 비율은 바꾸지 않는다(2026-11-04)."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    sent: list[tuple[str, int]] = []
    monkeypatch.setattr(window.ros_status, "send_value",
                        lambda name, value: sent.append((name, value)) or True)

    window.erut_session.speed_requested.emit(40)

    # 363 = 탐촉자 중심 속도 — 비율로만 온 속도라 0(로봇은 307 을 쓴다, 2026-12-15)
    assert sent == [("scan_speed_ratio", 40), ("scan_probe_speed", 0)]
    window.close()


def test_erut_scan_speed_shows_in_cobot_settings_and_survives_a_save(qtbot, monkeypatch) -> None:
    """ERUT 스캔 속도가 Cobot 설정 「스캔 속도」에 보이고, 설정 저장이 그 값을 전체 비율로 덮지 않는다(2026-12-03)."""
    from smr_operator_ui.screens import CobotSettingsScreen

    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    sent: list[tuple[str, int]] = []
    monkeypatch.setattr(window.ros_status, "send_value",
                        lambda name, value: sent.append((name, value)) or True)
    monkeypatch.setattr(window.ros_status, "writable", lambda name: True)
    cobot = window.screens["cobot"]

    window.erut_session.speed_requested.emit(40)
    assert cobot.scan_ratio() == 40
    # mm/s 는 홀더 중심 기준(if-0.15) — 100 % = window._scan_speed_max()
    holder_mm_s = round(window._scan_speed_max() * 0.4, 1)
    assert f"{holder_mm_s:g} mm/s" in cobot.scan_source_label.text() and "ERUT" in cobot.scan_source_label.text()

    # 작업 속도만 바꿔 저장 — 전체 비율은 나가도 스캔 줄은 ERUT 값 그대로.
    sent.clear()
    window._send_linear_speed("cobot", {CobotSettingsScreen.SPEED_FIELD: 120,
                                        CobotSettingsScreen.RATIO_FIELD: 100})
    assert ("speed_ratio", 100) in sent
    assert ("scan_speed_ratio", 40) in sent and ("scan_speed_ratio", 100) not in sent
    assert window._scan_ratio_now()[0] == 40 and cobot.scan_ratio() == 40

    # 손으로 바꿔 저장하면 다음 스캔 줄부터 그 값.
    sent.clear()
    cobot.scan_ratio_spin.setValue(70)
    assert cobot.scan_ratio_edited()
    window._send_linear_speed("cobot", {CobotSettingsScreen.RATIO_FIELD: 100})
    assert ("scan_speed_ratio", 70) in sent
    assert window._scan_ratio_now() == (70, "설정")
    assert not cobot.scan_ratio_edited() and "설정" in cobot.scan_source_label.text()

    # 「변경 취소」는 칸을 보이던 값으로 되돌린다.
    cobot.scan_ratio_spin.setValue(20)
    cobot.restore_saved_values()
    assert cobot.scan_ratio() == 70
    window.close()


def test_robot_speed_scale_is_shown(qtbot) -> None:
    """로봇이 실제로 쓰는 속도 비율이 화면에 나와야 한다.

    펜던트에서 직접 바꿔도 Modbus 레지스터 17을 통해 여기로 들어온다.
    """
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)

    window.ros_status.speed_scale_changed.emit(35)

    # "사이클 요약"을 뺀 뒤로는 속도 바가 실제 비율을 보여 주는 자리다.
    assert "35" in window.main_screen.speed_bar.value_label.text()
    window.close()


def test_speed_bar_sends_ratio_to_robot(qtbot, monkeypatch) -> None:
    """세로 속도 바를 놓으면 로봇으로 속도 비율이 나가야 한다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    sent: list[tuple[str, int]] = []
    monkeypatch.setattr(
        window.ros_status, "send_value",
        lambda name, value: sent.append((name, value)) or True,
    )

    bar = window.main_screen.speed_bar
    bar.slider.setValue(45)
    assert sent == [], "끄는 동안에는 보내지 않는다"
    bar.slider.sliderReleased.emit()

    # 전체 비율(29999)과, ERUT 작업이 없으니 스캔 줄(307)도 같은 값으로 따로 간다(2026-11-11).
    assert sent == [("speed_ratio", 45), ("scan_speed_ratio", 45), ("scan_probe_speed", 0)]
    window.close()


def test_speed_bar_follows_robot_without_feedback_loop(qtbot, monkeypatch) -> None:
    """로봇이 알려 온 값으로 바를 맞출 때 다시 명령이 나가면 안 된다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    sent: list[tuple[str, int]] = []
    monkeypatch.setattr(
        window.ros_status, "send_value",
        lambda name, value: sent.append((name, value)) or True,
    )

    window.ros_status.speed_scale_changed.emit(30)

    assert window.main_screen.speed_bar.value() == 30
    assert sent == [], "표시를 갱신하다가 명령이 되돌아 나갔다"
    window.close()


def test_grid_cell_updates_total_cells_and_row_floor(qtbot) -> None:
    """"총 구간 수"는 MQTT(ERUT)가 준 열 수 × 행 수를 따라가야 하고

    (예전엔 생성자 기본값 "12"에서 한 번도 안 바뀌었다), 지금 몇 번째
    행(층)인지도 별도로 보여야 한다("총 구간별 행의 표시가 전혀 없어서
    지금 몇층인지 알 수가 없음").
    """
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    plan = GridPlan(
        column_count=8, row_count=6, cell_width=1110.0, cell_height=500.0,
        scan_overlap=20.0, pitch_x=20.0, pitch_y=20.0,
        radius=834.6, eoat_probes=5,
    )
    window.sequencer.start(plan, 257.0)

    window._show_sequencer_cell(2, 3, "C3", 15)

    # 전체 구간 수는 "현재 구간" 타일의 "/ 전체" 자리에 나온다.
    assert window.main_screen.segment_total.text() == "/ 48"  # 8 x 6
    # 값과 "/ 전체"가 각각 별도 라벨이다(네 타일의 슬래시 모양을 맞추려고).
    assert window.main_screen.row_label.text() == "04"
    assert window.main_screen.row_total.text() == "/ 6"
    orbit = window.main_screen.orbit_view
    assert (orbit._current_row, orbit._total_rows) == (4, 6)
    window.close()


def test_outer_diameter_alone_sets_the_robot_radius(qtbot) -> None:
    """RCS 는 바깥 지름만 가지고 작업한다 — 두께는 쓰지 않는다(2026-10-19).

    로봇 반지름(260) = 검사 대상 바깥 지름 / 2, 두께(261) = 0. 화면에서 바깥
    지름을 고치면 로봇 반지름도 다시 보낸다.
    """
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    pushed: list[tuple] = []
    window._push_work_area_to_robot = lambda *values: pushed.append(values)
    assert not hasattr(window.main_screen.orbit_view, "_target_thickness_mm")

    window.main_screen.orbit_view.set_target_dimensions(1.69, 0.5)
    window.main_screen.target_dimensions_changed.emit(1.69, 0.5)

    assert window._outer_radius_mm() == pytest.approx(845.0)
    # (가로, 세로, 스캐너 밴드, 겹침, 바깥 반지름, eoat_w, eoat_h, eoat_type)
    assert pushed and pushed[-1][4] == pytest.approx(845.0)
    window.close()


def test_robot_gets_zero_thickness(qtbot) -> None:
    """두께 레지스터(261)에는 늘 0 — 로봇은 받은 바깥 반지름 그대로 훑는다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    _robot_ready(window)
    sent: list[list] = []
    window.ros_status.send_pose = lambda name, values: sent.append(list(values)) or True
    window._send_work_area(721.0, 500.0, 30.0, 0.0, radius_mm=845.0)
    assert sent[-1][4] == 8450 and sent[-1][5] == 0
    window.close()


def test_rect_view_gets_eoat_width_for_tcp_path_inset(qtbot) -> None:
    """프로브 유효 가로 커버가 RectWorkView까지 전달돼야 한다.

    경로 자체는 좌우 끝까지 그리지만(끝도 프로브 중심 기준), 그림이
    값을 들고 있어야 나중에 표시에 쓸 수 있다.
    """
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window._send_work_area(
        721.0, 500.0, 30.0, 20.0, radius_mm=834.6,
        eoat_w_mm=30.0, eoat_h_mm=30.0,
    )
    assert window.main_screen.rect_view._eoat_w_mm == 30.0
    window.close()


def test_scale_stylesheet_scales_every_px_value_uniformly() -> None:
    """전체화면 등으로 창이 커지면 폰트만이 아니라 여백·버튼 높이까지

    같은 비율로 커져야 "화면 비율이 유지"된 것처럼 보인다. 음수 px(예:
    마진)도 부호가 뒤집히면 안 된다.
    """
    qss = "QLabel#Brand { font-size: 20px; } .x { margin: 0 -10px; }"
    scaled = _scale_stylesheet(qss, 1.5)
    assert "font-size: 30px" in scaled
    assert "-15px" in scaled


def test_window_scales_whole_ui_and_topbar_with_window_size(qtbot) -> None:
    """창이 1024x768(기준)보다 커지면(예: 전체화면) 전체 QSS 배율과

    창이 커지면 글자·버튼도 커지되, **창 배수를 그대로 따라가면 전체화면에서
    너무 커진다**("전체화면하면 글씨나 이런게 너무 많이 커져"). 창 배수보다
    완만하게 커지고, 기준 크기로 돌아오면 기준 배율(UI_BASE_SCALE)로 복귀해야
    한다. 기준 크기에서는 글자가 1280x720 시절보다 작다(2026-10-16, 4:3 화면).
    """
    from smr_operator_ui.app import UI_BASE_SCALE

    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.show()
    # 최소 크기는 1024x768 모니터에서 제목 표시줄 · 작업 표시줄을 빼고도 들어가게
    # 그보다 작다(2026-11-03) — 기준 크기 1024x768 에서는 기준 배율 그대로다.
    assert (window.minimumSize().width(), window.minimumSize().height()) == (1008, 640)
    assert window._current_ui_scale == UI_BASE_SCALE < 1.0
    assert window.top_bar._global_scale == UI_BASE_SCALE

    window.resize(1920, 1080)          # 창 배수 1.4 (높이 기준)
    scale = window._current_ui_scale
    assert UI_BASE_SCALE < scale < 1.4 * UI_BASE_SCALE, "커지긴 하되 창 배수보다는 완만해야 한다"
    assert window.top_bar._global_scale == scale
    assert f"font-size: {round(20 * scale)}px" in QApplication.instance().styleSheet()

    window.resize(3840, 2160)          # 아무리 커도 상한을 넘지 않는다
    assert window._current_ui_scale == OperatorWindow._UI_SCALE_MAX * UI_BASE_SCALE

    window.resize(1024, 768)
    assert window._current_ui_scale == UI_BASE_SCALE
    assert window.top_bar._global_scale == UI_BASE_SCALE
    window.close()


def test_position_marker_parks_at_origin_instead_of_disappearing(qtbot) -> None:
    """현재 위치는 항상 보이고, 스캔이 아닐 때는 영점에 서 있어야 한다.

    예전에는 스캔이 아니면 점을 지웠는데, 좌표(0)와 상태가 따로 도착해
    **영점으로 튀었다가 사라지기**를 반복했다. 생겼다 없어졌다 하는 것보다
    영점에 가만히 있는 편이 읽기 쉽고, 같은 값을 받는 TPAC 과도 어긋나지
    않는다.
    """
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    rect = window.main_screen.rect_view

    scanning = [6, 1, 3, 0, 1, 0, 237, 0, 0, 0]
    idle = [4, 1, 3, 0, 1, 0, 237, 0, 0, 0]

    window.ros_status.scan_state_changed.emit(scanning)
    window.ros_status.tcp_pose_zero_changed.emit([0.0, 400.0, 0.0, 0.0, 0.0, 0.0])
    assert rect._has_position is True
    assert rect._pos_h_mm == 400.0

    # 스캔이 끝나면 로봇이 0 을 보낸다 — 점은 사라지지 않고 영점에 선다.
    window.ros_status.scan_state_changed.emit(idle)
    window.ros_status.tcp_pose_zero_changed.emit([0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    assert rect._has_position is True
    assert (rect._pos_h_mm, rect._pos_v_mm) == (0.0, 0.0)
    window.close()


def test_position_marker_never_blinks(qtbot) -> None:
    """상태·좌표 토픽이 번갈아 들어와도 표시가 꺼지면 안 된다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    rect = window.main_screen.rect_view

    seen = []
    for state in (6, 6, 4, 6, 4, 4):
        window.ros_status.scan_state_changed.emit(
            [state, 1, 3, 0, 1, 0, 237, 0, 0, 0])
        seen.append(rect._has_position)
        window.ros_status.tcp_pose_zero_changed.emit([0.0, 400.0, 0.0, 0.0, 0.0, 0.0])
        seen.append(rect._has_position)

    assert seen[1:] == [True] * len(seen[1:]), f"표시가 깜빡인다: {seen}"
    window.close()


def test_oversized_work_length_is_clamped_and_alarmed(qtbot) -> None:
    """안전 한계보다 긴 작업 길이가 오면 잘라 쓰고 알린다.

    로봇은 자기 안전 한계 안에서만 움직이므로, 긴 값을 그대로 그리면
    **로봇이 따라올 수 없는 경로를 화면에만 그리게 된다**(현재 위치 점이
    경로 왼쪽 끝에 못 닿는다).
    """
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    _robot_ready(window)
    raised: list[dict] = []
    notes: list[tuple] = []
    window.erut_session.raise_error = lambda fields: raised.append(fields)
    window.erut_session.notify = lambda code, msg, text, **kw: notes.append((code, msg, text))

    # 벽 바깥 반지름 844.6 이면 현 700 mm 가 되는 최대 호가 721 mm 다.
    window._send_work_area(1110.0, 500.0, 30.0, 20.0,
                           radius_mm=844.6, eoat_w_mm=30.0)

    assert window.main_screen.rect_view.work_area()[0] == 721.0
    # 줄여서 진행하는 것은 장애가 아니다 — evt/error 로 내지 않는다. ERUT 가
    # 시킨 일이 아니면(RCS 단독 작업) ERUT 알림도 안 낸다.
    assert raised == []
    assert notes == []
    window.erut_session._prepare_req_id = "p1"
    window._send_work_area(1110.0, 500.0, 30.0, 20.0,
                           radius_mm=844.6, eoat_w_mm=30.0)
    assert [n[0] for n in notes] == ["M2001"]
    assert "721" in notes[0][2]
    alarms = [window.cobot_manual_screen.alarm_list.item(i).text()
              for i in range(window.cobot_manual_screen.alarm_list.count())]
    assert any("최대 작업 길이" in text for text in alarms)
    # 실제로 가능한 길이를 함께 알려 줘야 조치할 수 있다.
    assert any("721" in text for text in alarms)
    window.close()


def test_safe_work_length_passes_through_without_alarm(qtbot) -> None:
    """한계 안의 값은 그대로 쓰고 알람도 내지 않는다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    _robot_ready(window)
    raised: list[dict] = []
    window.erut_session.raise_error = lambda fields: raised.append(fields)

    # 좌우 끝도 프로브 중심 기준이라 정수 한계는 721 이다 — 그대로 통과한다.
    window._send_work_area(721.0, 500.0, 30.0, 20.0,
                           radius_mm=834.6, eoat_w_mm=30.0)

    assert window.main_screen.rect_view.work_area()[0] == 721.0
    assert raised == []
    window.close()


def test_alarm_reset_button_clears_notice_and_errors(qtbot) -> None:
    """장애가 뜬 뒤 화면에서 직접 지울 수 있어야 한다.

    예전에는 알림 문구를 지울 방법이 없어 통보가 계속 남아 있었고,
    해제하려면 ERUT 가 `req/reset` 을 보내 주기를 기다려야 했다.
    """
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)

    window.erut_session.raise_error({
        "code": "E9201", "message": "ROBOT_ALARM",
        "level": "warning", "detail": "thread over max size",
    })
    window.cobot_manual_screen.add_alarm("[ALARM] thread_is_over_max_size:20")
    assert window.erut_session.error_codes() == ["E9201"]

    qtbot.mouseClick(window.main_screen.notice_clear_button, Qt.MouseButton.LeftButton)

    assert window.erut_session.error_codes() == []
    assert "E9201" in window.main_screen.activity_label.text()  # 해제 안내
    alarms = [window.cobot_manual_screen.alarm_list.item(i).text()
              for i in range(window.cobot_manual_screen.alarm_list.count())]
    assert alarms == ["활성 알람 없음"]
    window.close()


def test_position_returns_to_standby_when_the_robot_stops_sending(qtbot) -> None:
    """중간에 태스크를 끊으면 마지막 좌표가 남아 있으면 안 된다.

    로봇의 발행 스레드는 주기마다 생존 카운터(레지스터 293)를 올린다.
    태스크가 멈추면 그 값이 굳으므로, 한동안 안 바뀌면 현재 위치를 대기
    자리로 되돌린다 — 그러지 않으면 마지막 자리에 점이 계속 떠 있어 지금도
    거기 있는 것처럼 보인다.
    """
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    rect = window.main_screen.rect_view

    def scan_state(alive: int) -> list:
        return [6, 1, 3, alive, 1, 0, 257, 0, 0, 0]

    window.ros_status.scan_state_changed.emit(scan_state(1))
    window.ros_status.tcp_pose_zero_changed.emit([0.0, 849.5, 128.0, 0.0, 0.0, 0.0])
    assert (rect._pos_h_mm, rect._pos_v_mm) == (849.5, 128.0)

    # 카운터가 계속 오르는 동안(정상 동작)은 좌표를 그대로 둔다.
    for alive in range(2, 2 + OperatorWindow._ALIVE_STALL_LIMIT + 2):
        window.ros_status.scan_state_changed.emit(scan_state(alive))
    assert (rect._pos_h_mm, rect._pos_v_mm) == (849.5, 128.0)

    # 카운터가 멈추면 대기 자리(0, 0 = ㄹ자 시작점)로 되돌린다.
    for _ in range(OperatorWindow._ALIVE_STALL_LIMIT + 1):
        window.ros_status.scan_state_changed.emit(scan_state(99))
    assert (rect._pos_h_mm, rect._pos_v_mm) == (0.0, 0.0)
    assert rect._has_position is True   # 사라지지는 않는다
    window.close()


def test_stored_work_area_is_pushed_to_the_robot_on_load(qtbot) -> None:
    """저장된 작업 영역은 화면뿐 아니라 로봇 레지스터에도 실려야 한다.

    예전에는 불러올 때 화면만 맞춰서, 겹침을 바꿔도 로봇은 예전 레지스터
    값(옛 행 수)으로 계속 돌았다.
    """
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    _robot_ready(window)
    sent: list[tuple] = []
    window.ros_status.send_pose = lambda name, values: sent.append(
        (name, list(values))) or True

    # 좌우 끝도 프로브 중심 기준이라 안전 최대 작업 호는 721 이다.
    window._apply_stored_settings("work_area", {
        "width_mm": 721.0, "height_mm": 500.0, "scan_h_mm": 30.0,
        "overlap_mm": 0.0, "eoat_w_mm": 30.0, "eoat_h_mm": 30.0,
    })

    assert sent, "로봇으로 보내지 않았다"
    name, values = sent[-1]
    assert name == "work_area"
    assert values[:4] == [721.0, 500.0, 300, 0.0]   # 258 은 0.1mm
    window.close()


def test_work_area_is_held_back_while_the_robot_task_runs(qtbot) -> None:
    """작업 영역은 태스크가 안 돌고 Modbus 가 붙어 있을 때만 보낸다.

    도는 중에 작업 계획을 바꾸면 진행 중인 검사가 중간에 다른 격자로
    바뀐다. 못 보낼 때는 사유(와 로봇이 보고한 상태값)를 알리고, 조건이
    풀리면 자동으로 다시 보낸다.
    """
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    sent: list[list] = []
    raised: list[dict] = []
    notes: list[tuple] = []
    # 작업 영역만 본다 — 연결되면 기준 위치(저장 안 한 칸은 0)도 다시 나간다.
    window.ros_status.send_pose = lambda name, values: (
        sent.append(list(values)) if name == "work_area" else None) or True
    window.erut_session.raise_error = lambda fields: raised.append(fields)
    window.erut_session.notify = lambda code, msg, text, **kw: notes.append((code, msg, text))

    def rcs_alarms() -> list[str]:
        lst = window.cobot_manual_screen.alarm_list
        return [lst.item(i).text() for i in range(lst.count())]

    area = dict(radius_mm=834.6,
                eoat_w_mm=244.5, eoat_h_mm=244.5, eoat_type=5.0)

    # 연결이 없으면 못 보낸다 — 사유를 알린다.
    window._send_work_area(978.0, 500.0, 257.0, 0.0, **area)
    assert sent == []
    # ERUT 가 시킨 일이 없으면(프로그램을 막 켰을 때 등) ERUT 에는 안 알린다.
    assert notes == []
    window.erut_session._prepare_req_id = "p1"
    window._send_work_area(978.0, 500.0, 257.0, 0.0, **area)
    # ERUT 에는 알림(M2002)만 — 내부 통신 사정은 RCS 알람에만 남긴다.
    assert notes[-1][0] == "M2002"
    assert "연결" not in notes[-1][2]
    assert any("연결" in a for a in rcs_alarms())

    # 연결되면 보류분이 자동으로 나간다.
    window.ros_status.connected_changed.emit(True)
    assert len(sent) == 1
    assert len(sent[0]) == 9

    # 태스크가 도는 중이면 보류하고, 로봇이 보고한 값을 함께 알린다.
    window.ros_status.task_state_changed.emit(1)
    notes.clear()
    window._send_work_area(600.0, 500.0, 257.0, 20.0, **area)
    assert len(sent) == 1, "태스크 실행 중에는 보내면 안 된다"
    assert notes[-1][0] == "M2002"
    assert any("실행 중" in a and "태스크 상태 = 1" in a for a in rcs_alarms())
    assert raised == [], "보류는 장애가 아니다"

    # 멈추면 보류해 둔 값이 나간다.
    window.ros_status.task_state_changed.emit(3)
    assert len(sent) == 2
    assert sent[-1][0] == 600.0
    window.close()


def test_ui_launches_the_robot_node_unless_one_is_running(qtbot) -> None:
    """프로그램 하나만 켜면 로봇 제어 노드도 같이 떠야 한다.

    다만 이미 떠 있으면 다시 띄우지 않는다 — 같은 로봇에 두 노드가 붙으면
    Modbus 소켓을 서로 뺏는다.
    """
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    supervisor = window.robot_node

    assert supervisor.start(already_running=True) is False
    assert supervisor.owns_process is False
    window.close()


def test_work_area_edited_on_screen_reaches_the_robot(qtbot) -> None:
    """화면에서 고친 값도 바로 로봇으로 가야 한다.

    예전에는 저장만 해서, 겹침을 20 으로 바꿔도 로봇은 0 그대로였다.
    게다가 다이얼로그가 묻는 네 항목만 저장해 반지름·두께·EOAT 가 통째로
    지워졌고, 다음에 불러올 때 반지름 0(=평면)이 로봇에 내려갔다.
    """
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    _robot_ready(window)
    sent: list[list] = []
    saved: list[tuple] = []
    window.ros_status.send_pose = lambda name, values: sent.append(list(values)) or True
    window.settings_service.save = lambda scope, values: saved.append(
        (scope, dict(values)))

    # 작업 영역 설정이 먼저 호 정보와 EOAT 를 준 상태.
    window._send_work_area(721.0, 500.0, 30.0, 0.0, radius_mm=834.6,
                           eoat_w_mm=30.0,
                           eoat_h_mm=30.0, eoat_type=5.0)
    assert sent[-1][3] == 0.0

    # 화면 다이얼로그에서 겹침만 20 으로 바꾼다.
    # 좌·우 끝 상승은 0 · 0 = 자동(2026-11-12 부터 대화상자에 함께 있다).
    window.main_screen.work_area_changed.emit(721.0, 500.0, 30.0, 20.0, 0.0, 0.0)

    assert sent[-1][3] == 20.0, "겹침이 로봇까지 가지 않았다"
    # 다이얼로그가 안 묻는 값은 지워지지 않고 그대로 이어져야 한다. 반지름은
    # 검사 대상 바깥 지름(기본 1.6692 m)의 절반, 두께(261)는 0 이다.
    assert sent[-1][4] == 8346          # 바깥 반지름 834.6 (0.1mm 단위)
    assert sent[-1][5] == 0             # 두께는 쓰지 않는다
    assert sent[-1][6:] == [300, 300, 5.0]   # 262/263 은 0.1mm (30.0mm)
    assert "thickness_mm" not in saved[-1][1] and "radius_mm" not in saved[-1][1]
    window.close()


def test_zero_arc_probe_error_is_reported(qtbot) -> None:
    """호가 0 이면(호 길이 0 — 반지름 0 은 평면이라 멈추지 않는다) 로봇이 남기는 코드 4 를 알려야 한다.

    그 상태로 진행하면 movec 이 "Target pose ... coincident with auxiliary
    pose" 로 죽는데, 그 문구만으로는 원인을 알 수 없다.
    """
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    raised: list[dict] = []
    window.erut_session.raise_error = lambda fields: raised.append(fields)

    base = [4, 1, 3, 0, 1, 0, 257, 0, 0]
    window.ros_status.scan_state_changed.emit(base + [4])

    assert raised[-1]["code"] == "E9104"
    alarms = [window.cobot_manual_screen.alarm_list.item(i).text()
              for i in range(window.cobot_manual_screen.alarm_list.count())]
    assert any("호 길이" in text for text in alarms)
    window.close()


def test_tpac_pose_source_defaults_to_scan_value(qtbot) -> None:
    """TPAC 은 훑는 동안의 이동 거리를 받아 평면으로 펴는 장치다.

    그러니 400 자리에 실을 값의 기본은 베이스 좌표가 아니라 제로점 기준
    스캔 값이어야 한다.
    """
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    combo = window.screens["tpac_bridge"].srv_pose_source
    assert combo.currentData() == "scan"
    assert combo.currentText() == "제로점 기준 스캔 값"
    window.close()


def test_tpac_screen_serves_scan_sync_signals(qtbot) -> None:
    """TPAC 동기 신호(Coil 16~18 / Reg 1)가 기본으로 켜지고 화면에 보인다."""
    import socket

    from smr_operator_ui.services.tpac_bridge.robot_map import RobotData

    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    screen = window.screens["tpac_bridge"]
    assert screen.srv_signals.isChecked() and screen.srv_latch_ms.value() == 50
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    screen.srv_bind_ip.setText("127.0.0.1")
    screen.srv_port.setValue(port)
    screen._start_server()
    try:
        assert screen.server.signals is not None
        for state, segment in ((7, 0), (6, 1)):
            screen._on_data(RobotData.from_registers({277: segment, 290: state, 500: 1}))
        qtbot.waitUntil(lambda: screen.server.signals.current.bits == [1, 1, 0], timeout=2000)
        qtbot.waitUntil(lambda: "스캔 유효" in screen.do_status.text(), timeout=2000)
        screen._on_data(RobotData.from_registers({277: 1, 290: 6, 500: 1}))
        rows = {screen.serve_table.item(r, 0).text(): screen.serve_table.item(r, 2).text()
                for r in range(screen.serve_table.rowCount())}
        assert rows["Coil 16"] == "Forward" and rows["Coil 17"] == "유효"
        assert rows["Coil 18"] == "준비 완료" and rows["Reg 1"].startswith("3 ")
        assert screen.server.covers(16, 3, fc=1) == "TPAC DO 신호"
    finally:
        screen._stop_server()
    window.close()


# ---------------------------------------------------------------------------
# 원점 도착 -> ERUT 확인 -> 적심 -> 스캔
# ---------------------------------------------------------------------------
def _scanning(window) -> None:
    """스캔 구간이 도는 중으로 세운다. 원점 대기는 이때만 뜻이 있다."""
    from smr_operator_ui.services import SequencerState
    window.sequencer._state = SequencerState.SCANNING


def _scan_state(state: int) -> list[int]:
    """레지스터 290~299 를 흉내 낸다. 앞자리만 의미 있는 시험용."""
    values = [0] * 10
    values[0] = state
    return values


def test_robot_waiting_at_origin_is_announced_once(qtbot) -> None:
    """로봇이 원점에서 멈춰 서면(290 = 7) ERUT 에 한 번만 알린다.

    상태는 10Hz 로 계속 들어오므로, 값이 **바뀔 때만** 알려야 도착 통보가
    초당 열 번씩 쌓이지 않는다.
    """
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    _scanning(window)
    window.erut_session.has_work = lambda: True      # ERUT 가 시킨 작업
    told: list[int] = []
    window.erut_session.notify_at_origin = lambda: told.append(1)

    for _ in range(5):
        window._handle_origin_wait(_scan_state(7))

    assert told == [1], "도착 통보가 한 번이 아니다"
    window.close()


def test_leaving_the_origin_arms_the_next_arrival(qtbot) -> None:
    """대기가 풀리면 다음 도착 때 다시 알려야 한다(루프판)."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    _scanning(window)
    window.erut_session.has_work = lambda: True      # ERUT 가 시킨 작업
    told: list[int] = []
    window.erut_session.notify_at_origin = lambda: told.append(1)
    window.erut_session.clear_at_origin = lambda: None

    window._handle_origin_wait(_scan_state(7))
    window._handle_origin_wait(_scan_state(8))   # 적심 구간
    window._handle_origin_wait(_scan_state(6))   # 스캔
    window._handle_origin_wait(_scan_state(7))   # 다음 셀에서 다시 도착

    assert told == [1, 1]
    window.close()


def test_erut_start_while_waiting_releases_the_robot(qtbot) -> None:
    """원점에서 기다리는 중에 온 ERUT start 는 새 작업이 아니라 **해제**다.

    순회는 이미 돌고 있으므로 BUSY 로 되돌리면 로봇이 영영 못 움직인다.
    해제는 레지스터 267 에 1 을 쓰는 것으로 나간다.
    """
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    sent: list[tuple] = []
    window.ros_status.send_value = lambda name, value: sent.append(
        (name, value)) or True

    window._handle_origin_wait(_scan_state(7))
    window.erut_session.scan_go_requested.emit()

    assert sent == [("scan_go", 1)]
    window.close()


def test_failed_release_is_alarmed(qtbot) -> None:
    """허가를 못 보냈으면 조용히 넘어가지 말고 알린다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.ros_status.send_value = lambda name, value: False

    assert window._release_scan_gate() is False
    alarms = [window.cobot_manual_screen.alarm_list.item(i).text()
              for i in range(window.cobot_manual_screen.alarm_list.count())]
    assert any("스캔 시작 허가" in text for text in alarms)
    window.close()


def test_local_job_releases_itself_after_the_contact_lead(qtbot) -> None:
    """ERUT 없이 RCS '검사 시작'으로 돌린 작업은 원점에서 스스로 풀린다.

    ERUT 작업이면 접촉을 알리고 ERUT 의 물 뿌리기(→ start)를 기다리지만,
    RCS 단독 작업은 기다려 줄 쪽이 없다 — 접촉 뒤 CONTACT_LEAD_MS 가 지나면
    직접 scan_go 를 쓴다(예전 사내 MC probe_ack 자리).
    """
    from smr_operator_ui.services.erut_session import CONTACT_LEAD_MS

    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    _scanning(window)
    sent: list[tuple] = []
    told: list[int] = []
    window.ros_status.send_value = lambda name, value: sent.append(
        (name, value)) or True
    window.erut_session.notify_at_origin = lambda: told.append(1)

    window._handle_origin_wait(_scan_state(7))
    assert sent == [], "접촉 직후 바로 풀었다"
    qtbot.waitUntil(lambda: sent == [("scan_go", 1)], timeout=CONTACT_LEAD_MS + 2000)
    assert told == [], "ERUT 작업이 아닌데 ERUT 에 접촉을 알렸다"
    window.close()


def test_local_release_is_dropped_once_the_wait_ends(qtbot) -> None:
    """기다리는 사이 정지·이탈로 대기가 끝났으면 늦게라도 풀지 않는다."""
    from smr_operator_ui.services.erut_session import CONTACT_LEAD_MS

    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    _scanning(window)
    sent: list[tuple] = []
    window.ros_status.send_value = lambda name, value: sent.append(
        (name, value)) or True
    window.erut_session.clear_at_origin = lambda: None

    window._handle_origin_wait(_scan_state(7))
    window._handle_origin_wait(_scan_state(0))
    qtbot.wait(CONTACT_LEAD_MS + 300)

    assert sent == []
    window.close()


def test_multi_cell_job_moves_the_vehicle_and_lift(qtbot) -> None:
    """여러 격자를 받으면 차량과 리프트가 실제로 자리를 옮겨야 한다.

    격자가 1x1 이면 둘 다 제자리라 순회가 도는지 확인할 수 없다.
    이동량은 겹침만큼 줄어든다 (격자끼리 겹치게).
    """
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    _robot_ready(window)
    _task_spy(window)

    window._begin_grid_job(GridPlan(column_count=3, row_count=4,
                                    cell_width=721.0, cell_height=500.0,
                                    pitch_x=20.0, pitch_y=20.0), 500.0)
    plan = window.sequencer.plan
    assert plan is not None and plan.total_cells == 12

    # 3열이면 차량이 두 번 옮겨 간다(1 -> 2 -> 3). 다음 열로 가는 단계에서,
    # 리프트를 내리고 아웃트리거를 푼 뒤에 달린다.
    window.sequencer._set_state(SequencerState.MOVING_AMR)
    window._move_amr_to_column(3)
    qtbot.waitUntil(lambda: window.amr.target == 2 * (721.0 - 20.0), timeout=5000)
    assert window.outrigger.position == 0
    # 리프트는 행마다 (셀 세로 - 겹침) 만큼 오른다.
    assert plan.lift_pitch == 500.0 - 20.0
    window.close()


def test_hero_values_shrink_instead_of_being_clipped(qtbot) -> None:
    """폭이 모자라면 요약 칸 글자가 먼저 줄어야 한다.

    글자 크기가 고정이면 칸 넷이 들어갈 폭이 안 나와 칸이 통째로 창 밖으로
    밀려 잘렸다 — 전체화면에서만 멀쩡했던 이유다.
    """
    from PyQt6.QtGui import QFontMetrics

    from smr_operator_ui.components import FitLabel

    label = FitLabel("구간 검사 중", base_px=34, min_px=15)
    qtbot.addWidget(label)
    label.show()

    label.resize(90, 40)          # 34px 로는 도저히 안 들어가는 폭
    assert label.font().pixelSize() < 34
    assert QFontMetrics(label.font()).horizontalAdvance(label.text()) <= 90

    label.resize(400, 40)         # 넉넉하면 원래 크기로 돌아온다
    assert label.font().pixelSize() == 34


def test_hero_values_never_shrink_below_the_floor(qtbot) -> None:
    """아무리 좁아도 하한 아래로는 안 줄인다 — 읽을 수 없으면 소용없다."""
    from smr_operator_ui.components import FitLabel

    label = FitLabel("구간 검사 중", base_px=34, min_px=15)
    qtbot.addWidget(label)
    label.show()
    label.resize(10, 40)

    assert label.font().pixelSize() == 15


def test_hero_values_follow_the_window_scale(qtbot) -> None:
    """전체화면에서는 기준 크기도 같이 커져야 나머지 글자와 어울린다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    label = window.main_screen.phase_label

    window.main_screen.set_global_scale(1.3)
    assert label.font().pixelSize() == round(34 * 1.3)
    window.main_screen.set_global_scale(1.0)
    assert label.font().pixelSize() == 34
    window.close()


def test_robot_start_failure_is_shown_on_the_main_screen(qtbot) -> None:
    """로봇을 못 띄우면 그 이유가 작업 화면에 보여야 한다.

    예전에는 play/stop 실패가 코봇 수동 화면에만 남아서, 메인 화면에는
    "로봇 스캔을 시작합니다" 만 뜨고 로봇은 가만히 있는데 이유를 알 수
    없었다.
    """
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)

    window._show_command_result("play", False, "로봇 제어 노드가 응답하지 않습니다.")

    notice = window.main_screen.activity_label.text()
    assert "play" in notice and "응답하지 않습니다" in notice
    alarms = [window.cobot_manual_screen.alarm_list.item(i).text()
              for i in range(window.cobot_manual_screen.alarm_list.count())]
    assert any("play" in text for text in alarms)
    window.close()


def test_successful_robot_command_does_not_shout(qtbot) -> None:
    """성공한 명령까지 메인 화면에 쏟아내면 정작 볼 것이 묻힌다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.main_screen.show_activity("1A: 로봇 스캔을 시작합니다.")

    window._show_command_result("play", True, "play 전송 완료")

    assert window.main_screen.activity_label.text() == "1A: 로봇 스캔을 시작합니다."
    window.close()


def test_erut_job_keeps_the_local_arc_and_probe_setup(qtbot) -> None:
    """ERUT 요청에는 반지름·EOAT 가 없다 — RCS 설정으로 채운다(반지름 = 바깥 지름 / 2).

    그대로 두면 0 이 되어 로봇이 굽은 벽을 평면으로 훑고, 그 0 이 설정에
    저장까지 되어 다음 작업에도 남았다.
    """
    from smr_operator_ui.services import GridPlan

    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window._work_area_extra = {"eoat_w_mm": 30.0, "eoat_h_mm": 30.0,
                               "eoat_type": 5.0}
    bare = GridPlan(column_count=1, row_count=1,
                    cell_width=721.0, cell_height=500.0)

    filled = window._fill_from_local_setup(bare)

    assert (filled.radius, filled.eoat_probes) == (pytest.approx(834.6), 5)
    assert not hasattr(filled, "thickness")
    window.close()


def test_values_sent_by_erut_win_over_the_local_setup(qtbot) -> None:
    """ERUT 가 값을 주면 그 값을 쓴다 — 로컬 설정은 빈자리만 채운다."""
    from smr_operator_ui.services import GridPlan

    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window._work_area_extra = {"eoat_type": 5.0}
    given = GridPlan(column_count=1, row_count=1, cell_width=721.0,
                     cell_height=500.0, radius=1200.0, eoat_probes=8)

    filled = window._fill_from_local_setup(given)

    assert (filled.radius, filled.eoat_probes) == (1200.0, 8)
    window.close()


def test_abort_backs_off_and_goes_home(qtbot) -> None:
    """ERUT abort: 걸려 있던 play 를 취소하고, 잠시 뒤 홈 이동을 보낸다.

    홈 이동은 노드에서 TCP -Z 로 먼저 물러난 뒤 올라가므로 곡면을 긁지 않는다.
    """
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    calls: list[str] = []
    window.ros_status.call_command = lambda name: calls.append(name) or True

    window._start_robot_scan()            # play 가 1.2초 뒤로 걸려 있다
    window._abort_job()
    qtbot.wait(1500)

    assert "home" in calls
    assert "play" not in calls, "abort 뒤에 play 가 날아가 로봇이 다시 출발했다"
    window.close()


def test_origin_wait_is_ignored_when_no_section_is_running(qtbot) -> None:
    """스캔 구간이 안 도는데 290 == 7 이 남아 있어도 대기로 잡지 않는다.

    로봇은 멈춰도 7 을 들고 있어서, 안 거르면 abort 뒤 evt/ready 가 또 나간다.
    """
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    told: list[int] = []
    window.erut_session.notify_at_origin = lambda: told.append(1)

    window._handle_origin_wait(_scan_state(7))

    assert told == []
    window.close()


def _task_spy(window):
    """태스크 경로 설정·명령 호출을 가로챈다."""
    pushed: list[tuple] = []
    calls: list[str] = []
    parks = window._pushed_parks = []
    window.ros_status.set_task_paths = lambda scan, mark, *park: pushed.append(
        (scan, mark)) or parks.append(park) or True
    window.ros_status.call_command = lambda name: calls.append(name) or True
    return pushed, calls


def test_sensor_tasks_are_the_default(qtbot) -> None:
    """기본은 센서판이다 — 체크 해제 상태로 뜬다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)

    assert window.screens["cobot"].nosensor_check.isChecked() is False
    scan, mark = window._task_paths()
    assert scan.endswith("/dusan_v7.task") and mark.endswith("/dusan_v7_mark.task")
    window.close()


def test_checking_nosensor_switches_and_loads_the_scan_task(qtbot) -> None:
    """체크하면 논센서 경로를 노드에 넘기고, 한가하면 바로 불러온다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    pushed, calls = _task_spy(window)
    saved: list[tuple] = []
    window.settings_service.save = lambda scope, values: saved.append((scope, dict(values)))

    window.screens["cobot"].nosensor_check.setChecked(True)

    assert pushed[-1] == ("Dusan/dusan_v7/dusan_v7_nosensor.task",
                          "Dusan/dusan_v7/dusan_v7_nosensor_mark.task")
    assert calls[-1] == "load_scan_task"
    # 판과 버전을 늘 함께 저장한다 — 파일 저장소는 범위를 통째로 바꿔 쓴다.
    assert ("robot_task", {"nosensor": True, "task_version": "dusan_v7"}) in saved
    window.close()


def test_switching_mid_job_waits_for_the_next_job(qtbot) -> None:
    """작업 중에 바꾸면 지금 구간을 흔들지 않는다 — 불러오지 않는다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    pushed, calls = _task_spy(window)
    _scanning(window)

    window.screens["cobot"].nosensor_check.setChecked(True)

    assert pushed, "경로는 넘겨 둬야 다음 작업에 쓴다"
    assert "load_scan_task" not in calls
    window.close()


def test_stored_nosensor_choice_is_restored(qtbot) -> None:
    """저장해 둔 판이 다시 켤 때 그대로 돌아온다(신호 없이)."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    pushed, calls = _task_spy(window)

    window._apply_stored_settings("robot_task", {"nosensor": True})

    assert window.screens["cobot"].nosensor_check.isChecked() is True
    assert pushed[-1][0].endswith("dusan_v7_nosensor.task")
    assert "load_scan_task" not in calls, "불러오기만으로 로봇을 건드리면 안 된다"
    window.close()


def test_erut_job_passes_the_chosen_scan_task_without_loading_it(qtbot) -> None:
    """ERUT 구간 작업은 체크한 판의 경로만 넘긴다 — 불러오기는 스캔을 틀 때 노드(start_scan_task)가 한다.

    시작에 불러오면(stop · load_scan_task) 바로 뒤의 주행 전 파킹(rest)과 노드에서 순서가 뒤바뀌어 막 튼
    받침대 태스크를 스캔 태스크가 덮었다(2026-12-04 현장).
    """
    from smr_operator_ui.services import GridPlan

    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    pushed, calls = _task_spy(window)
    window._nosensor = True

    window._start_erut_job(GridPlan(column_count=1, row_count=1,
                                    cell_width=721.0, cell_height=500.0))

    assert pushed[-1][0].endswith("dusan_v7_nosensor.task")
    assert "load_scan_task" not in calls and "stop" not in calls
    window.close()


def test_task_choice_does_not_load_over_a_running_park_task(qtbot) -> None:
    """받침대 태스크가 도는 중에 판을 바꿔도 불러오지 않는다 — 불러오면 파킹을 멈추고 덮는다(2026-12-04)."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    pushed, calls = _task_spy(window)
    window._rest_sent = True
    window._robot_task_state = 1

    window.screens["cobot"].nosensor_check.setChecked(True)

    assert pushed[-1][0].endswith("dusan_v7_nosensor.task"), "경로는 넘겨 둔다"
    assert "load_scan_task" not in calls and "stop" not in calls
    window.close()


def test_rcs_start_runs_the_real_job(qtbot) -> None:
    """RCS '검사 시작'도 ERUT 작업처럼 실제 순회를 시작한다.

    예전에는 데모 사이클에만 이어져 안전 순서 표시만 돌고 차량·리프트·
    로봇은 움직이지 않았다.
    """
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    pushed, calls = _task_spy(window)
    window.main_screen.rect_view.set_work_area(721.0, 500.0, 30.0, 20.0)
    window.main_screen.orbit_view.set_target_dimensions(1.6692, 2.0)

    window.main_screen.start_button.click()

    plan = window.sequencer.plan
    assert plan is not None, "순회가 시작되지 않았다"
    # 지금 자리 한 구역만 — 차량은 주행하지 않는다(2026-12-10). 예전에는 원주 / 열 간격으로 8 열 x 5 행을 돌았다.
    assert (plan.column_count, plan.row_count) == (1, 1)
    assert (plan.pitch_x, plan.pitch_y) == (20.0, 20.0)
    assert "load_scan_task" not in calls, "불러오기는 스캔을 틀 때 노드가 한다"
    window.close()


def test_rcs_start_on_a_flat_plate_scans_one_zone_with_radius_zero(qtbot) -> None:
    """지름 0(평면) 곡판 — 반지름 0 은 그대로 로봇에 간다, 태스크가 평면으로 훑는다(2026-12-04).
    검사 시작은 판 가로와 상관없이 지금 자리 한 구역이다(2026-12-10)."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    _task_spy(window)
    window.main_screen.rect_view.set_work_area(600.0, 500.0, 30.0, 20.0)
    window.main_screen.orbit_view.set_target_shape("curved_plate", 3.0)
    window.main_screen.orbit_view.set_target_dimensions(0.0, 2.0)

    window.main_screen.start_button.click()

    plan = window.sequencer.plan
    assert plan is not None, "지름 0 이어도 시작한다"
    assert (plan.column_count, plan.row_count) == (1, 1)
    assert plan.radius == 0.0
    window.close()


def test_rcs_start_is_refused_while_a_job_runs(qtbot) -> None:
    """돌고 있는 작업을 버튼 한 번에 갈아엎지 않는다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    _task_spy(window)
    _scanning(window)
    before = window.sequencer.plan

    window._start_inspection()

    assert window.sequencer.plan is before
    assert "이미 작업 중" in window.main_screen.activity_label.text()
    window.close()


def test_rcs_pause_pauses_and_resumes_the_real_job(qtbot) -> None:
    """RCS '일시정지'는 실제 순회를 멈추고, 다시 누르면 이어간다."""
    from smr_operator_ui.services import SequencerState

    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    _task_spy(window)
    window._start_inspection()
    assert window.sequencer.state not in (SequencerState.IDLE, SequencerState.PAUSED)

    window._toggle_pause()
    assert window.sequencer.state is SequencerState.PAUSED
    window._toggle_pause()
    assert window.sequencer.state is not SequencerState.PAUSED
    window.close()


def test_home_button_sends_home_when_idle(qtbot) -> None:
    """메인 화면 '로봇 홈' — 작업이 없으면 바로 홈 명령을 보낸다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    _pushed, calls = _task_spy(window)

    window.main_screen.home_button.click()

    assert calls == ["home"]
    window.close()


def test_home_is_refused_while_a_job_runs(qtbot) -> None:
    """작업 중(스캔·프로브·마킹 등)에는 홈 명령을 보내지 않고 로그에만 남긴다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    _pushed, calls = _task_spy(window)
    window._start_inspection()
    calls.clear()

    window.main_screen.home_button.click()
    # 알림 문구는 바로 본다 — 기다리면 더미 장비 알림이 덮어쓴다.
    assert HOME_BUSY_TEXT in window.main_screen.activity_label.text()
    qtbot.wait(700)

    assert "home" not in calls, "동작 중인데 홈 명령이 나갔다"
    assert window.findChildren(QMessageBox) == [], "팝업은 띄우지 않는다"
    window.close()


def test_home_is_refused_while_the_robot_task_runs(qtbot) -> None:
    """RCS 작업이 없어도 로봇 태스크가 돌면(펜던트에서 튼 경우) 거절한다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    _pushed, calls = _task_spy(window)

    window._on_robot_task_state(1)          # 레지스터 500: 실행 중
    window._request_home()
    assert calls == []

    window._on_robot_task_state(3)          # 중지됨
    window._request_home()
    assert calls == ["home"]
    window.close()


def test_manual_screen_home_follows_the_same_rule(qtbot) -> None:
    """Cobot 수동 제어의 '홈 이동'도 로봇이 동작 중이면 거절하고 사유를 남긴다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    _pushed, calls = _task_spy(window)
    window._on_robot_task_state(1)

    window._handle_cobot_command("home")

    assert calls == []
    assert window.cobot_manual_screen.activity_label.text() == HOME_BUSY_TEXT
    window.close()


def test_home_parks_the_position_at_the_origin(qtbot) -> None:
    """정지 후 홈으로 보내면 현재 위치를 영점으로 되돌린다.

    태스크가 멈추면 로봇은 좌표를 더 쓰지 않아 레지스터에 마지막 스캔
    좌표가 굳어 남는다. 그 값이 계속 들어와도 다시 그리지 않고, 로봇이
    다시 좌표를 내기 시작하면(생존 카운터가 움직이면) 그때부터 그린다.
    """
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    _task_spy(window)
    rect = window.main_screen.rect_view
    stale = [0.0, 600.0, 300.0, 0.0, 0.0, 0.0]

    def scan_state(alive: int) -> list:
        return [6, 1, 3, alive, 1, 0, 257, 0, 0, 0]

    window.ros_status.scan_state_changed.emit(scan_state(1))
    window.ros_status.tcp_pose_zero_changed.emit(stale)
    assert (rect._pos_h_mm, rect._pos_v_mm) == (600.0, 300.0)

    window._request_home()
    assert (rect._pos_h_mm, rect._pos_v_mm) == (0.0, 0.0)
    # 굳은 좌표가 계속 들어와도 영점에 머문다.
    window.ros_status.scan_state_changed.emit(scan_state(1))
    window.ros_status.tcp_pose_zero_changed.emit(stale)
    assert (rect._pos_h_mm, rect._pos_v_mm) == (0.0, 0.0)

    # 다음 작업에서 로봇이 다시 좌표를 내면 그대로 그린다.
    window.ros_status.scan_state_changed.emit(scan_state(2))
    window.ros_status.tcp_pose_zero_changed.emit([0.0, 50.0, 0.0, 0.0, 0.0, 0.0])
    assert rect._pos_h_mm == 50.0
    window.close()


def test_hero_totals_show_counts_only(qtbot) -> None:
    """현재 구간/행 칸에는 전체 수만 — mm 값은 칸이 좁아 안 붙인다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.main_screen.set_motion_values(960.0, 1234.0)
    assert "mm" not in window.main_screen.segment_total.text()
    assert "mm" not in window.main_screen.row_total.text()
    window.close()


def test_operation_records_follow_a_real_cell(qtbot, tmp_path, monkeypatch) -> None:
    """구간 하나를 돌면 작업기록·스캔좌표·알람이벤트·통신 파일이 남는다."""
    from openpyxl import load_workbook
    from smr_operator_ui.services import data_recorder as dr
    monkeypatch.setenv("SMR_DATA_DIR", str(tmp_path))
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    _task_spy(window)
    assert window.data_recorder.root == tmp_path

    window._start_inspection()                          # RCS 검사 시작
    window.sequencer.cell_status_changed.emit("1A", "executing")
    window.ros_status.scan_state_changed.emit([6, 1, 3, 1, 1, 0, 257, 0, 0, 0])
    window.ros_status.tcp_pose_zero_changed.emit([0.0, 40.0, 0.0, 0.0, 0.0, 180.0])
    window.ros_status.tcp_pose_zero_changed.emit([0.0, 80.0, 0.0, 0.0, 0.0, 180.0])
    window.sequencer.cell_status_changed.emit("1A", "completed")
    window.erut._note_traffic("수신", "doosan/robot/req/query", b'{"content":{"req_id":"q1"}}')
    window._stop_inspection()

    (book,) = (tmp_path / dr.JOBS).rglob("*.xlsx")
    rows = list(load_workbook(book).active.iter_rows(min_row=2, values_only=True))
    assert rows[0][4] == "RCS" and rows[0][6] == "1A" and rows[0][7] == "완료"
    assert rows[0][15] == 2, "스캔 중 좌표 2개"   # 두께 열을 뺐다(2026-10-19)
    (scan,) = (tmp_path / dr.SCAN).rglob("*.txt")
    assert len(scan.read_text(encoding="utf-8").splitlines()) == 3 + 2
    events = next((tmp_path / dr.EVENTS).rglob("*.txt")).read_text(encoding="utf-8")
    assert "검사 시작: 지금 자리" in events and "작업을 정지했습니다" in events
    comms = next((tmp_path / dr.COMMS).rglob("*.txt")).read_text(encoding="utf-8")
    assert "doosan/robot/req/query" in comms
    window.close()


def test_saving_system_settings_moves_the_record_folder(qtbot, tmp_path, monkeypatch) -> None:
    window = OperatorWindow(start_ros=False, start_erut=False)   # 시험용 임시 폴더로 뜬다
    qtbot.addWidget(window)
    # 환경변수 고정을 풀어야 설정값이 먹는다 — 창을 만든 뒤에 풀어서
    # 기본값(D:/SMR/Data)으로는 한 번도 쓰지 않게 한다.
    monkeypatch.delenv("SMR_DATA_DIR", raising=False)
    target = tmp_path / "records"
    window._apply_system_settings("system", {"데이터 저장 위치": str(target),
                                             "로그 보존 기간": 30})
    assert window.data_recorder.root == target
    assert window.data_recorder._retention_days == 30
    assert str(target) in window.screens["system"].field("데이터 저장 위치").toolTip()
    window.close()


# ---- 태스크 선택 (dusan_v7 기준 / v8) ------------------------------
def test_task_selector_lists_versions_with_v7_default(qtbot) -> None:
    """v7 이 기준이고 v8 을 고를 수 있다 — v4 ~ v6 은 뺐다(2026-12-30)."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    cobot = window.screens["cobot"]
    combo = cobot.task_version_combo
    assert [combo.itemText(i) for i in range(combo.count())] == ["dusan_v7", "dusan_v8"]
    assert cobot.task_version() == "dusan_v7"
    assert window._task_paths() == ("Dusan/dusan_v7/dusan_v7.task",
                                    "Dusan/dusan_v7/dusan_v7_mark.task")
    # 폼 필드가 아니다 — Cobot '저장' 때 cobot 설정에 따로 들어가지 않는다.
    assert "태스크 선택" not in cobot.values()
    window.close()


def test_choosing_v8_switches_paths_saves_and_loads(qtbot) -> None:
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    pushed, calls = _task_spy(window)
    saved: list[tuple] = []
    window.settings_service.save = lambda scope, values: saved.append((scope, dict(values)))
    combo = window.screens["cobot"].task_version_combo

    combo.setCurrentIndex(1)
    combo.activated.emit(1)                     # 사용자가 목록에서 고른 것(dusan_v8)

    assert pushed[-1] == ("Dusan/dusan_v8/dusan_v8.task", "Dusan/dusan_v8/dusan_v8_mark.task")
    assert calls[-1] == "load_scan_task"
    assert saved[-1] == ("robot_task", {"nosensor": False, "task_version": "dusan_v8"})

    # 태스크 판(논센서)과 함께 쓴다.
    window.screens["cobot"].nosensor_check.setChecked(True)
    assert pushed[-1] == ("Dusan/dusan_v8/dusan_v8_nosensor.task",
                          "Dusan/dusan_v8/dusan_v8_nosensor_mark.task")
    assert saved[-1] == ("robot_task", {"nosensor": True, "task_version": "dusan_v8"})
    # v7 과 같은 옆면 검사다 — 줄 목록 · 좌우 이동높이 · 시작 높이를 그대로 쓴다.
    assert window._uses_start_z() and not window._can_raise_arm()
    assert "로 바꿔야 합니다" not in window._scan_lines_blocker() + window._side_pitch_blocker()
    window.close()


def test_stored_task_version_is_restored_without_loading(qtbot) -> None:
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    pushed, calls = _task_spy(window)

    window._apply_stored_settings("robot_task", {"nosensor": False, "task_version": "dusan_v8"})
    assert window.screens["cobot"].task_version() == "dusan_v8"
    assert pushed[-1][0] == "Dusan/dusan_v8/dusan_v8.task"
    assert "load_scan_task" not in calls, "불러오기만으로 로봇을 건드리면 안 된다"

    # 예전 설정(버전 없음)이나 목록에 없는 값이면 기본 v7 으로 둔다.
    window._apply_stored_settings("robot_task", {"nosensor": False})
    assert window.screens["cobot"].task_version() == "dusan_v7"
    said: list[str] = []
    window.main_screen.show_activity = said.append
    for old in ("dusan_v4", "dusan_v5", "dusan_v6", "dusan_v9"):       # 뺀 판(2026-12-30) · 모르는 판
        window._apply_stored_settings("robot_task", {"task_version": old})
        assert window.screens["cobot"].task_version() == window._task_version == "dusan_v7"
        assert old in said[-1] and "dusan_v7 로 씁니다" in said[-1], "말없이 다른 태스크로 바꾸지 않는다"
    assert window._task_paths()[0] == "Dusan/dusan_v7/dusan_v7.task"
    window.close()

def test_clock_does_not_put_korean_into_strftime(qtbot, monkeypatch) -> None:
    """Windows strftime 은 형식을 시스템 로캘 코드페이지로 바꾼다 — 한국어가 아닌 PC 에서
    「날짜」가 들어간 형식으로 RCS 가 켜지지 않았다(UnicodeEncodeError, 2026-10-27)."""
    from datetime import datetime

    import smr_operator_ui.app as app_module

    class NonKoreanLocaleDatetime(datetime):
        def strftime(self, fmt):
            fmt.encode("ascii")          # 한글이 들어오면 그 PC 처럼 실패한다
            return super().strftime(fmt)

        @classmethod
        def now(cls, tz=None):
            return cls(2026, 10, 27, 14, 10, 5)

    monkeypatch.setattr(app_module, "datetime", NonKoreanLocaleDatetime)
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.bottom_bar._update_clock()
    assert window.bottom_bar.clock.text() == "날짜  2026-10-27 (Tue)     시간  14:10:05"
    window.close()


# ---- 화면에 맞춰 띄우기 — 제목 표시줄 · 작업 표시줄까지 (2026-11-03) ---------------------
class _FakeScreen:
    def __init__(self, width, height):
        from PyQt6.QtCore import QRect
        self._area = QRect(0, 0, width, height)

    def availableGeometry(self):
        return self._area


def test_small_screen_opens_maximized_so_the_bottom_is_not_cut(qtbot, monkeypatch) -> None:
    """1024x768 모니터(작업 표시줄 40px)는 1024x768 안쪽 + 제목 표시줄을 못 담는다."""
    from PyQt6.QtCore import Qt

    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    monkeypatch.setattr(window, "screen", lambda: _FakeScreen(1024, 728))

    window.show_fitted()

    assert window.windowState() & Qt.WindowState.WindowMaximized
    assert window.minimumWidth() <= 1024 and window.minimumHeight() <= 690
    window.close()


def test_large_screen_keeps_1024x768_centred(qtbot, monkeypatch) -> None:
    from PyQt6.QtCore import Qt

    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    monkeypatch.setattr(window, "screen", lambda: _FakeScreen(1920, 1040))

    window.show_fitted()

    assert not window.windowState() & Qt.WindowState.WindowMaximized
    assert (window.width(), window.height()) == (1024, 768)
    assert window.x() == (1920 - 1024 - 16) // 2
    window.close()


def test_short_window_shrinks_the_ui_instead_of_cutting_it(qtbot) -> None:
    """안쪽이 768 보다 낮으면 그 비율만큼 글자 · 여백을 줄인다(키우는 쪽만 완만하게)."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.show()

    window.resize(1024, 689)

    assert abs(window._current_ui_scale - 0.8 * 689 / 768) < 0.01
    assert window.centralWidget().minimumSizeHint().height() <= window.height()
    window.close()


def test_park_task_paths_follow_the_version(qtbot) -> None:
    """받침대 거치 · 되돌리기 태스크도 고른 버전의 폴더 것으로 넘긴다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    _task_spy(window)
    window._push_task_paths()
    assert window._pushed_parks[-1] == ("Dusan/dusan_v7/dusan_v7_park.task",
                                        "Dusan/dusan_v7/dusan_v7_unpark.task")
    window._apply_stored_settings("robot_task", {"nosensor": False, "task_version": "dusan_v8"})
    assert window._pushed_parks[-1] == ("Dusan/dusan_v8/dusan_v8_park.task",
                                        "Dusan/dusan_v8/dusan_v8_unpark.task")
    window.close()


def test_rcs_start_scans_one_zone_in_place_without_driving(qtbot) -> None:
    """RCS 검사 시작 = 아웃트리거 고정 → 리프트 → 스캔 태스크 play 만(2026-12-10 사용자). 차량은 주행하지
    않는다 — 차량 정렬(곡판 ALIGN)은 「정렬 시작」이 따로 한다."""
    from smr_operator_ui.services import SequencerState

    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    _task_spy(window)
    steps = []
    window.sequencer.secure_requested.connect(lambda: steps.append("고정"))
    window.sequencer.lift_target_requested.connect(lambda mm: steps.append("리프트"))
    window.sequencer.amr_move_requested.connect(lambda column: steps.append(f"주행 {column}"))
    window.sequencer.robot_start_requested.connect(lambda: steps.append("스캔"))
    window.main_screen.rect_view.set_work_area(721.0, 500.0, 30.0, 20.0)
    window.main_screen.orbit_view.set_target_dimensions(1.6692, 2.0)

    said = []
    show = window.main_screen.show_activity
    window.main_screen.show_activity = lambda text, *a, **k: said.append(text) or show(text, *a, **k)

    window.main_screen.start_button.click()
    assert steps == ["고정"] and window.sequencer.state is SequencerState.SECURING
    assert any("지금 자리 · 1층" in text and "차량은 주행하지 않습니다" in text for text in said)
    window.sequencer.secured()
    assert steps == ["고정", "리프트"]
    window.sequencer.lift_arrived()
    assert steps[-1] == "스캔" and not any(step.startswith("주행") for step in steps)
    window.close()


def test_only_the_current_step_lamp_blinks_slowly(qtbot) -> None:
    """진행 중인 단계의 램프만 깜빡이고(2026-12-30), 같은 상태가 또 와도 깜빡임이 처음으로 돌아가지 않는다."""
    from smr_operator_ui.services import SequencerState

    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.show()
    steps = window.main_screen.steps
    _start_rcs_job(window)
    window.sequencer._set_state(SequencerState.SCANNING)
    assert [s.lamp.active for s in steps] == [False, False, True, False, False]
    lamp = steps[2].lamp
    assert lamp.lit
    qtbot.waitUntil(lambda: not lamp.lit, timeout=3000)
    window.main_screen.update_snapshot(window.simulator.snapshot)
    assert not lamp.lit and lamp._blink.isActive()
    qtbot.waitUntil(lambda: lamp.lit, timeout=3000)
    window.sequencer._set_state(SequencerState.RETRACTING)
    assert [s.lamp.active for s in steps] == [False, False, False, True, False]
    assert not lamp.lit and not lamp._blink.isActive()
    assert steps[0].height() < 40
    window.close()


def test_speed_handle_is_not_cut_at_the_sides(qtbot) -> None:
    """전체 속도 손잡이(동그라미)가 슬라이더 폭 안에 다 들어온다(2026-12-30 — 양옆이 잘렸다)."""
    from smr_operator_ui.app import create_application

    before = QApplication.instance().styleSheet()
    create_application()                                 # 실제 RCS 와 같은 스타일 — 손잡이 크기가 거기 있다
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.show()
    for size in ((1024, 768), (1280, 900), (1500, 950), (1920, 1040)):
        window.resize(*size)
        qtbot.wait(100)
        slider = window.main_screen.speed_bar.slider
        handle = slider.handle_rect()
        assert handle.left() >= 0 and handle.right() <= slider.width()
        assert handle.top() >= 0 and handle.width() == handle.height() >= 24
        assert abs(handle.center().x() - slider.width() / 2) <= 1
    window.close()
    QApplication.instance().setStyleSheet(before)
