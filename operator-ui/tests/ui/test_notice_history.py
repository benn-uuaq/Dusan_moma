"""메인 화면 알림 상자 — 직전 알림 몇 줄과 풀리지 않은 장애를 함께 보인다(2026-12-17 사용자).

장애로 멈추면 맨 위에는 마지막 「정지」 문구만 남아 까닭을 알기 어려웠다.
"""

import pytest

from smr_operator_ui.app import OperatorWindow
from smr_operator_ui.services.access_control import AccessStore


@pytest.fixture
def window(qtbot, tmp_path):
    w = OperatorWindow(start_ros=False, start_erut=False, access_store=AccessStore(tmp_path / "a.json"))
    qtbot.addWidget(w)
    yield w
    w.close()


def _history(window) -> str:
    return window.main_screen.notice_history.text()


def test_only_the_latest_notice_and_open_errors_are_shown(window) -> None:
    """직전 알림(회색)은 보이지 않는다 — 위 글과 겹쳤다(2026-12-18). 기록에는 모두 남는다."""
    main = window.main_screen
    logged: list[str] = []
    main.activity_shown.connect(logged.append)
    for text in ("하나", "둘", "셋"):
        main.show_activity(text)
    assert main.activity_label.text() == "셋" and _history(window) == ""
    assert logged == ["하나", "둘", "셋"]


def test_error_lines_are_in_korean(window) -> None:
    window.erut_session.raise_error({"code": "E3002", "name": "PROBE_CONTACT_LOST", "level": "warning"})
    window.main_screen.show_activity("정지했습니다")
    assert "스캔 중 접촉을 놓쳤습니다" in _history(window) and "PROBE_CONTACT_LOST" not in _history(window)


def test_the_latest_line_is_not_repeated_in_red(window) -> None:
    window.erut_session.raise_error({"code": "E3002", "name": "PROBE_CONTACT_LOST", "level": "warning"})
    assert "스캔 중 접촉을 놓쳤습니다" in window.main_screen.activity_label.text()
    assert _history(window) == ""


def test_an_error_stays_until_it_is_cleared(window) -> None:
    main = window.main_screen
    window.erut_session.raise_error({"code": "E3002", "name": "PROBE_CONTACT_LOST", "level": "warning",
                                     "detail": "스캔 중 접촉을 놓쳤습니다"})
    for text in ("정지했습니다", "a", "b", "c", "d"):
        main.show_activity(text)
    assert "E3002" in _history(window) and "스캔 중 접촉을 놓쳤습니다" in _history(window)
    window.erut_session.clear_error("E3002")
    assert "E3002" not in _history(window)


def test_alarm_reset_clears_the_list(window) -> None:
    main = window.main_screen
    window._add_alarm("E9209", "스캔 시작 허가를 보내지 못했습니다")
    main.show_activity("앞")
    assert "E9209" in _history(window)
    window._reset_alarms()
    assert "E9209" not in _history(window)
    assert main.notice_error_codes() == []


def test_erut_reset_clears_the_alarm_lines(window) -> None:
    window._add_alarm("E9209", "스캔 시작 허가를 보내지 못했습니다")
    window.erut_session.reset_requested.emit()
    assert window.main_screen.notice_error_codes() == []
