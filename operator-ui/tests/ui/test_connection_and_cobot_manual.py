from PyQt6.QtCore import Qt
from PyQt6.QtWidgets import QApplication, QPushButton

from smr_operator_ui.app import OperatorWindow


def test_settings_menu_opens_connection_screen(qtbot) -> None:
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.show()
    window.navigate("settings")
    window.screens["settings"].navigate.emit("connection")
    assert window.stack.currentWidget() is window.screens["connection"]
    window.screens["connection"].back_requested.emit()
    assert window.stack.currentWidget() is window.screens["settings"]
    window.close()


def test_connection_screen_collects_all_device_addresses(qtbot) -> None:
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    values = window.screens["connection"].values()
    # 협동로봇, 차량 제어, ERUT 브로커가 한 화면에 모여 있어야 한다.
    for key in (
        "협동로봇 IP",
        "Dashboard 포트",
        "Primary 포트",
        "Modbus 포트",
        "차량 제어",
        "ERUT Broker 주소",
        "ERUT 포트",
    ):
        assert key in values
    # PLC 통신은 AGV 제어 노드가 맡는다 — RCS 가 그 노드를 띄울 때 넘길 PLC 주소 · 포트(2026-11-24).
    screen = window.screens["connection"]
    assert screen.plc_endpoint() == ("192.168.11.10", 8501)
    assert screen.agv_node_mode() == "internal" and screen.plc_writes() and not screen.agv_panel()
    assert screen.ros_domain_setting() == ""
    assert window.screens["connection"].settings_scope == "connection"
    window.close()


def test_cobot_settings_no_longer_duplicates_address(qtbot) -> None:
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    # 주소 항목은 연결 설정 화면으로 옮겼으므로 여기에 남아 있으면 안 된다.
    assert "IP 주소" not in window.screens["cobot"].values()
    window.close()


def test_cobot_endpoint_follows_connection_settings(qtbot) -> None:
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window._apply_stored_settings("connection", {"협동로봇 IP": "10.0.0.7"})
    assert "10.0.0.7" in window.cobot_manual_screen.endpoint_label.text()
    window.close()


def test_cobot_manual_buttons_emit_dashboard_commands(qtbot) -> None:
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.show()
    screen = window.cobot_manual_screen
    received: list[str] = []
    screen.command_requested.connect(received.append)

    by_text = {b.text(): b for b in screen.findChildren(QPushButton)}
    # "연결"/"연결 해제"는 이 화면에서 빠졌다 — 연결 설정 화면이 맡는다.
    assert "연결" not in by_text
    for label, command in (
        ("전원 ON", "power_on"),
        ("브레이크 해제", "brake_release"),
        ("정지", "stop"),
    ):
        qtbot.mouseClick(by_text[label], Qt.MouseButton.LeftButton)
        assert received[-1] == command
    # 홈 이동은 메인 화면에만 있다(2026-11-05). 조립 위치 이동은 없앴다(2026-12-03).
    assert "홈 이동" not in by_text
    assert "조립 위치 이동" not in by_text
    window.close()


def test_cobot_manual_status_updates(qtbot) -> None:
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    screen = window.cobot_manual_screen
    screen.set_connected(True)
    assert "연결됨" in screen.connection_state.text()
    screen.apply_status({"robot_mode": "RUNNING"})
    assert screen.metrics["robot_mode"].value_label.text() == "RUNNING"
    screen.set_alarms(["ER112 Response timeout"])
    assert screen.alarm_list.count() == 1
    screen.set_alarms([])
    assert screen.alarm_list.item(0).text() == "활성 알람 없음"
    window.close()


def test_cobot_badge_reflects_real_connection_state(qtbot) -> None:
    """PLC는 아직 자리표시자라 항상 "연결됨"이지만, Cobot은

    실제 장비라 TPAC처럼 처음엔 "연결 안 됨"에서 시작해 ros_status의
    connected_changed로만 초록으로 바뀌어야 한다(예전엔 자리표시자들과
    똑같이 항상 "연결됨"으로 고정돼 있었다).
    """
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    cobot_badge = window.top_bar.badges["Cobot"]
    assert "연결 안 됨" in cobot_badge.state_label.text()

    window.ros_status.connected_changed.emit(True)
    assert "연결됨" in cobot_badge.state_label.text()
    assert "안 됨" not in cobot_badge.state_label.text()

    window.ros_status.connected_changed.emit(False)
    assert "연결 안 됨" in cobot_badge.state_label.text()
    window.close()


def test_top_bar_shrinks_font_to_fit_narrow_width(qtbot) -> None:
    """상단바 내용(브랜드+날짜/시간+배지 5개+배터리)을 기본 글자

    크기 그대로 늘어놓으면 좁은 창에서는 다 안 들어가 잘렸다("상단부
    글자와 날짜 잘리는 문제"). 개별 라벨을 눌러 찌그러뜨리는 대신,
    필요한 폭이 실제 폭보다 크면 전체 글자 크기를 비례해서 줄여
    무엇 하나 잘리지 않게 해야 한다.
    """
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    top_bar = window.top_bar

    # 넉넉한 폭에서는 기본(등록해 둔) 글자 크기 x 기준 배율 그대로 유지돼야 한다
    # (1024x768 기준에서는 20px x 0.8 = 16px).
    top_bar.resize(3000, top_bar.height())
    top_bar._rescale_to_fit()
    base_px = top_bar.battery_label.font().pixelSize()
    assert base_px == round(20 * window._current_ui_scale)

    # 배지 다섯 개가 다 못 들어가는 폭에서는 잘리는 대신 전체 글자 크기가
    # 줄어야 하고, 그 결과 필요한 폭이 지금 폭 안에 들어와야 한다.
    # (배포 최소 폭 1024 px 에서도 줄이지 않고 들어간다 — 기준 배율로 이미 작다.)
    narrow = top_bar.layout().sizeHint().width() - 120
    top_bar.resize(narrow, top_bar.height())
    top_bar._rescale_to_fit()
    narrow_px = top_bar.battery_label.font().pixelSize()
    assert narrow_px < base_px
    assert top_bar.layout().sizeHint().width() <= top_bar.width()

    # 다시 넉넉해지면 원래 크기로 돌아와야 한다.
    top_bar.resize(3000, top_bar.height())
    top_bar._rescale_to_fit()
    assert top_bar.battery_label.font().pixelSize() == base_px
    window.close()


def test_connection_badges_all_have_the_same_width(qtbot) -> None:
    """연결 상태 배지는 문구가 달라도 크기가 같아야 한다(들쭉날쭉 금지)."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    badges = window.top_bar.badges
    badges["Cobot"].set_connected(True)          # "연결됨"
    badges["AMR"].set_connected(False)           # "연결 안 됨"
    widths = {name: badge.width() for name, badge in badges.items()}
    assert len(set(widths.values())) == 1, widths
    window.close()


def test_cobot_manual_shows_six_pose_components(qtbot) -> None:
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    screen = window.cobot_manual_screen
    axes = ("x", "y", "z", "rx", "ry", "rz")
    assert tuple(screen.tcp_rows) == axes
    assert tuple(screen.zero_rows) == axes

    # 현재값과 제로점 기준은 서로 독립적으로 갱신되어야 한다.
    screen.apply_tcp({"x": "120.5", "rz": "-3.20"})
    assert screen.tcp_rows["x"].value_label.text() == "120.5"
    assert screen.tcp_rows["rz"].value_label.text() == "-3.20"
    assert screen.zero_rows["x"].value_label.text() == "-"

    screen.apply_zero_point({"x": "0.0"})
    assert screen.zero_rows["x"].value_label.text() == "0.0"
    assert screen.tcp_rows["x"].value_label.text() == "120.5"

    # 전달하지 않은 성분은 이전 값을 유지한다.
    screen.apply_tcp({"y": "10.0"})
    assert screen.tcp_rows["x"].value_label.text() == "120.5"
    window.close()


def test_cobot_manual_layout_fits_fixed_console_height(qtbot) -> None:
    """1280x720 고정 콘솔에서 카드나 버튼이 잘리지 않아야 한다."""
    from PyQt6.QtWidgets import QFrame

    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.resize(1280, 720)
    window.navigate("cobot_manual")
    window.show()
    qtbot.waitExposed(window)
    screen = window.cobot_manual_screen

    undersized = [
        card.findChild(type(screen.endpoint_label)).text()
        for card in screen.findChildren(QFrame)
        if card.objectName() == "Surface"
        and (
            card.height() < card.minimumSizeHint().height()
            or card.width() < card.minimumSizeHint().width()
        )
    ]
    assert undersized == []
    clipped = [
        b.text()
        for b in screen.findChildren(QPushButton)
        if b.width() < b.minimumSizeHint().width()
    ]
    assert clipped == []
    window.close()


def test_robot_ip_propagates_without_database_save(qtbot) -> None:
    """로봇 IP는 "연결 설정" 한 곳에서만 입력하고 즉시 다른 화면에 퍼져야 한다.

    예전에는 PostgreSQL 저장에 성공했을 때만 반영해서, DB가 없는 환경
    (SMR_DATABASE_URL 미설정)에서는 주소를 고쳐도 TPAC 설정·Cobot 수동
    제어가 옛 주소를 그대로 들고 있었다.
    """
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    conn = window.screens["connection"]

    conn.field(conn.ROBOT_IP_FIELD).setText("192.168.1.101")
    conn.field(conn.ROBOT_PORT_FIELD).setValue(1502)

    tpac = window.screens["tpac_bridge"]
    assert tpac.robot_ip.text() == "192.168.1.101"
    assert tpac.robot_port.value() == 1502
    assert "192.168.1.101" in window.cobot_manual_screen.endpoint_label.text()
    # 다른 화면에서는 고칠 수 없어야 한 곳 관리가 지켜진다.
    assert tpac.robot_ip.isEnabled() is False
    window.close()


def test_connection_screen_owns_connect_buttons(qtbot) -> None:
    """연결/연결 해제는 "연결 설정" 화면에만 있고, 다른 화면은 그리로 보낸다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    conn = window.screens["connection"]

    assert hasattr(conn, "connect_btn") and hasattr(conn, "disconnect_btn")
    # 연결 전에는 해제가 잠겨 있고, 연결되면 뒤바뀐다.
    conn.set_link_state(False)
    assert conn.connect_btn.isEnabled() and not conn.disconnect_btn.isEnabled()
    conn.set_link_state(True)
    assert not conn.connect_btn.isEnabled() and conn.disconnect_btn.isEnabled()

    # 예전에 연결 버튼을 갖고 있던 화면들에는 더 이상 없어야 한다.
    assert not hasattr(window.screens["tpac_bridge"], "robot_connect_btn")
    window.close()


def test_cobot_manual_links_to_connection_screen(qtbot) -> None:
    """연결 버튼 대신 "연결 설정" 버튼이 그 화면으로 보내야 한다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.show()
    screen = window.cobot_manual_screen
    goto = {b.text(): b for b in screen.findChildren(QPushButton)}["연결 설정"]
    qtbot.mouseClick(goto, Qt.MouseButton.LeftButton)
    assert window.stack.currentWidget() is window.screens["connection"]
    window.close()


def test_settings_fields_never_overlap_at_any_scale(qtbot) -> None:
    """배율이 커져도 입력칸끼리 겹치면 안 된다.

    입력칸 min-height 가 배율에 따라 같이 커지는데 세로가 모자라면 예전에는
    위젯이 서로 겹쳐 글자가 반씩 잘려 보였다. 이제는 모자라면 스크롤된다.
    """
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    conn = window.screens["connection"]
    names = ["협동로봇 IP", "Dashboard 포트", "Primary 포트", "Modbus 포트"]

    for size in ((1280, 720), (1920, 1080), (2000, 1057)):
        window.resize(*size)
        window.show()
        window.navigate("connection")
        # 배율을 바꾸면 높이가 먼저 바뀌고 자리는 레이아웃 이벤트에서 다시 잡힌다 —
        # 화면에 그려지는 때(이벤트 처리 뒤)의 모습을 본다.
        for _ in range(3):
            QApplication.processEvents()
        spans = []
        for name in names:
            widget = conn.field(name)
            top = widget.mapTo(conn, widget.rect().topLeft()).y()
            spans.append((top, top + widget.height()))
        for (_top_a, bottom_a), (top_b, _bottom_b) in zip(spans, spans[1:]):
            assert top_b >= bottom_a, f"{size}에서 입력칸이 겹친다"
    window.close()


def test_task_state_is_shown_on_the_status_card(qtbot) -> None:
    """로봇이 보고하는 태스크 상태가 화면에 보여야 한다.

    작업 영역 전송이 "태스크 실행 중"이면 막히는데, 값이 안 보이면
    "실행 중이 아닌데 왜 안 나가냐"를 가려낼 수가 없다.
    """
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.show()
    window.navigate("cobot_manual")
    block = window.cobot_manual_screen.metrics["task_state"]

    for state, label in ((1, "실행 중"), (2, "일시 중지"), (3, "중지됨")):
        window.ros_status.task_state_changed.emit(state)
        assert block.value_label.text() == label
    # 모르는 값도 숨기지 않고 그대로 보여 준다.
    window.ros_status.task_state_changed.emit(7)
    assert "7" in block.value_label.text()
    assert block.isVisible(), "항목이 레이아웃에서 빠졌다"
    window.close()


def test_brake_release_waits_for_idle_and_guides_each_step(qtbot) -> None:
    """전원 ON 뒤 IDLE 이 될 때까지 브레이크 해제를 막고, 지금 할 일을 보여 준다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    screen = window.cobot_manual_screen
    brake = screen.power_buttons["brake_release"]
    emit = window.ros_status.robot_mode_changed.emit

    emit(3, "POWER_OFF")
    assert not brake.isEnabled() and "[전원 ON]" in screen.power_guide.text()
    emit(4, "POWER_ON")
    assert not brake.isEnabled() and "켜는 중" in screen.power_guide.text()
    emit(5, "IDLE")
    assert brake.isEnabled() and "[브레이크 해제]" in screen.power_guide.text()
    assert screen.power_guide.objectName() == "StatusGood"
    emit(7, "RUNNING")
    assert not brake.isEnabled() and "준비 완료" in screen.power_guide.text()

    # 연결이 끊기면 모드를 모른다 — 막지 않고 알리기만 한다.
    window.ros_status.connected_changed.emit(True)
    window.ros_status.connected_changed.emit(False)
    assert brake.isEnabled() and "모릅니다" in screen.power_guide.text()
    window.close()


def test_tpac_server_explains_port_in_use(qtbot) -> None:
    """502 를 다른 프로그램(WSL 포트프록시 등)이 잡고 있으면 '시작 실패'만 보이지 않고 이유를 알린다."""
    import socket

    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    tpac = window.screens["tpac_bridge"]
    holder = socket.socket()
    holder.bind(("127.0.0.1", 0))
    holder.listen(1)
    try:
        tpac.srv_bind_ip.setText("127.0.0.1")
        tpac.srv_port.setValue(holder.getsockname()[1])
        tpac._start_server()
        assert tpac.server.running is False
        assert "사용 중" in tpac.srv_status.text()
        logs = [tpac.log_list.item(i).text() for i in range(tpac.log_list.count())]
        assert any(line.startswith("[안내] 포트") for line in logs)
    finally:
        holder.close()
        window.close()


def test_robot_vnc_button_sits_under_modbus_and_uses_the_ip_field(qtbot) -> None:
    """「로봇 VNC 열기」 — 펜던트가 없는 로봇의 화면을 연다(2026-11-05)."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.show()
    screen = window.screens["connection"]
    opened: list[str] = []
    window._vnc_opener = lambda ip: (opened.append(ip) or True, f"열었음 {ip}")

    button = screen.vnc_btn
    assert button.text() == "로봇 VNC 열기"
    form = screen._section_forms["협동로봇"]
    modbus_row, _role = form.getWidgetPosition(screen.field("Modbus 포트"))
    button_row, _role = form.getWidgetPosition(button)
    assert button_row == modbus_row + 1, "Modbus 칸 바로 아래"

    screen.field("협동로봇 IP").setText("192.168.1.101")
    qtbot.mouseClick(button, Qt.MouseButton.LeftButton)
    assert opened == ["192.168.1.101"]
    assert "열었음 192.168.1.101" in screen.link_message.text()
    window.close()


def test_robot_link_controls_sit_in_the_cobot_column_and_stop_a_connect(qtbot) -> None:
    """협동로봇 칸 안의 [연결] [연결 해제] — 연결 시도 중에도 해제로 멈춘다(2026-11-26)."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    conn = window.screens["connection"]
    form = conn._section_forms["협동로봇"]
    assert form.indexOf(conn.connect_btn.parentWidget()) >= 0, "협동로봇 칸 안에 있다"
    assert conn._action_row.indexOf(conn.connect_btn) < 0, "저장 버튼 줄에는 없다"
    commands = []
    window.ros_status.set_robot_endpoint = lambda ip, port: True
    window.ros_status.call_command = lambda name: commands.append(name) or True
    window._robot_link_up = False
    conn.connect_btn.click()
    assert conn.link_state.text() == "● 연결 중"
    assert conn.disconnect_btn.isEnabled() and not conn.connect_btn.isEnabled()
    conn.disconnect_btn.click()
    assert "시도를 멈췄습니다" in conn.link_message.text()
    assert conn.connect_btn.isEnabled() and window._robot_manual_disconnect
    window.close()


def test_erut_connect_and_disconnect_buttons(qtbot) -> None:
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    conn = window.screens["connection"]
    assert conn._section_forms["ERUT 접속"].indexOf(conn.erut_connect_btn.parentWidget()) >= 0
    calls = []
    window.erut.start = lambda: (calls.append("start"), setattr(window.erut, "_enabled", True))
    window.erut.stop = lambda announce_offline=True: (calls.append("stop"),
                                                      setattr(window.erut, "_enabled", False))
    window._erut_start_pending = False
    conn.erut_connect_btn.click()
    assert calls == ["start"] and conn.erut_state.text() == "● 접속 중"
    assert conn.erut_disconnect_btn.isEnabled() and not conn.erut_connect_btn.isEnabled()
    conn.erut_disconnect_btn.click()
    assert calls == ["start", "stop"] and conn.erut_state.text() == "● 연결 안 됨"
    assert conn.erut_connect_btn.isEnabled()
    window.close()


def test_settings_columns_fold_to_fit_instead_of_being_cut(qtbot) -> None:
    """연결 설정 3열(≈1380 px)이 창보다 넓으면 오른쪽이 잘렸다 — 들어가는 만큼 열을 줄인다(2026-12-03)."""
    from smr_operator_ui.screens.all_screens import ConnectionSettingsScreen

    screen = ConnectionSettingsScreen()
    qtbot.addWidget(screen)
    screen.resize(3000, 1600)
    screen.show()
    scroll = screen._fields_scroll
    qtbot.waitUntil(lambda: scroll.width() > 0)
    bar = scroll.verticalScrollBar().sizeHint().width()

    def shown_at(width: int) -> int:
        screen.resize(width, 1600)
        qtbot.wait(20)
        screen._reflow_columns()
        available = scroll.width() - bar
        fits = [n for n in (3, 2) if screen._columns_width(n) <= available]
        assert screen._shown_columns == (fits[0] if fits else 1), f"{width} px: 들어가는 가장 많은 열"
        placed = sum(len(column) for column in screen._assign_groups(screen._shown_columns))
        assert placed == len(screen._group_boxes) == 3, "구역은 하나도 빠지지 않는다"
        return screen._shown_columns

    assert shown_at(3000) == 3, "넓으면 예전 3열 그대로"
    seen = {shown_at(width) for width in range(2000, 600, -50)}
    assert 1 in seen, "좁으면 한 줄로 — 아래로 스크롤"
    # 짧은 열부터 채운다 — 2열이면 협동로봇 · ERUT 가 한 열, 긴 차량 구역이 다른 열.
    assert [len(column) for column in screen._assign_groups(2)] in ([2, 1], [1, 2])
    assert scroll.horizontalScrollBarPolicy() == Qt.ScrollBarPolicy.ScrollBarAsNeeded, "한 열도 넘치면 가로 스크롤"


def test_every_settings_screen_scrolls_both_ways_instead_of_cutting(qtbot) -> None:
    """설정 · 진단 화면은 모두 화면 전체가 좌우 · 상하로 스크롤된다(2026-12-03) — 창이 작거나 비율이 달라도
    잘리지 않고, 어느 화면도 창을 모니터보다 크게 밀어내지 않는다."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.show()
    for key, screen in window.screens.items():
        if key == "main":
            continue
        scroll = screen.page_scroll
        assert scroll.widget() is screen.page and screen.body.parentWidget() is screen.page, key
        assert scroll.horizontalScrollBarPolicy() == Qt.ScrollBarPolicy.ScrollBarAsNeeded, key
        assert scroll.verticalScrollBarPolicy() == Qt.ScrollBarPolicy.ScrollBarAsNeeded, key
        assert screen.minimumSizeHint().width() < 200, f"{key}: 화면이 창 최소 폭을 밀어 올리지 않는다"
    # 내용보다 작게 줄이면 막대가 생긴다 — 연결 설정(구역이 가장 많다).
    jog = window.screens["connection"]
    window.navigate("connection")
    need = jog.page.minimumSizeHint()
    jog.page_scroll.resize(need.width() // 2, need.height() // 2)
    qtbot.wait(20)
    assert jog.page_scroll.horizontalScrollBar().maximum() > 0
    assert jog.page_scroll.verticalScrollBar().maximum() > 0
    window.close()


def test_only_the_badges_with_a_problem_blink(qtbot) -> None:
    """문제가 있는 배지만 동그라미가 빨갛게 깜빡인다(2026-12-30) — 정상은 흰색, 확인 중은 주황으로 가만히."""
    window = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(window)
    window.show()
    badges = window.top_bar.badges

    def fill(name):
        label = badges[name].state_label
        return label.grab().toImage().pixelColor(label.dot_rect().center().toPoint()).name()

    seen = {name: set() for name in ("AMR", "PLC", "Cobot")}
    lit = set()
    for _ in range(2):
        before = window.top_bar._blink_lit
        qtbot.waitUntil(lambda: window.top_bar._blink_lit != before, timeout=3000)
        badges["AMR"].set_connected(True)            # 차량이 없어 창이 스스로 끊김으로 되돌린다 — 볼 때마다 정한다
        badges["PLC"].set_state("모름")
        badges["Cobot"].set_connected(False)
        badges["TPAC"].set_connected(False)
        for name, colors in seen.items():
            colors.add(fill(name))
        lit.add(badges["Cobot"].state_label.lit)
        assert badges["Cobot"].state_label.lit == badges["TPAC"].state_label.lit, "같은 박자"
    assert lit == {True, False}
    assert seen["AMR"] == {"#ffffff"} and seen["PLC"] == {"#ffb020"}
    assert len(seen["Cobot"]) == 2 and "#ff2d2d" in seen["Cobot"]
    badges["Cobot"].set_connected(True)
    assert fill("Cobot") == "#ffffff"
    window.close()
