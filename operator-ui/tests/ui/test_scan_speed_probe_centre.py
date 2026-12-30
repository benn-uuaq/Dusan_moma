"""ERUT 스캔 속도는 탐촉자(홀더) 중심이 모재 표면을 지나는 속도다 — 그 지름에서 탐촉자가 받은 속도로 돌아야 한다
(2026-12-15 현장: speed_pct 51 로 받았는데 탐촉자가 38.8 mm/s 로 돌았다).

로봇은 307 비율을 툴 플랜지가 도는 호에 곱한다(플랜지 100 mm/s = 100 %). 바깥면에서 탐촉자는 R ÷ (R + 홀더 거리)
배로 느리므로 RCS 가 플랜지 비율 = 탐촉자 mm/s × (R + 홀더 거리) ÷ R 로 바꿔 건다.
  · speed_mm_s 가 있으면 그 값을 맞춘다(비율과 어긋나면 알리고 mm/s 를 따른다).
  · speed_pct 만 오면 그 지름의 탐촉자 최고 속도(evt/info scan_speed_max_mm_s)에 대한 비율이다.
  · 환산은 요청에 실린 지름으로 한다(같은 요청에서 지름이 바뀌어도).
"""

import pytest

from smr_operator_ui.app import OperatorWindow


@pytest.fixture
def window(qtbot):
    w = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(w)
    w._work_area_extra = {"eoat_w_mm": 0.0, "eoat_h_mm": 0.0, "eoat_type": 8.0}
    poses = [0] * 26
    poses[19] = 2650                                  # 349 = 265.0 mm (8축 홀더)
    w._on_probe_poses(poses)
    w.main_screen.orbit_view.set_target_dimensions(1.669, 2.0)
    w.said = []
    w.erut_session.activity.connect(w.said.append)
    yield w
    w.close()


def _flange_pct(window, scan: dict, diameter: float | None = None) -> int:
    content = {"scan": scan}
    if diameter:
        content["geometry"] = {"shape": "cylinder", "diameter": diameter, "height": 2000}
    percent, reason, _ = window.erut_session._read_speed(scan, window.erut_session._request_diameter(content))
    assert not reason, reason
    return percent


def _probe_mm_s(flange_pct: int, diameter: float, reach: float = 265.0) -> float:
    r = diameter / 2
    return flange_pct * r / (r + reach)


def test_speed_mm_s_is_matched_at_the_probe_centre(window) -> None:
    pct = _flange_pct(window, {"speed_pct": 51, "speed_mm_s": 51})
    assert pct == 67                                  # 51 × 1099.5 / 834.5 = 67.2
    assert abs(_probe_mm_s(pct, 1669) - 51) < 0.5, "탐촉자가 51 mm/s 로 돈다(예전 51 % → 38.8 mm/s)"


def test_speed_pct_is_the_overall_speed_bar_not_the_scan(window, qtbot) -> None:
    """speed_pct = 메인 화면 오른쪽 전체 속도(스캔 밖 이동) — 스캔 줄 속도에 쓰지 않는다(2026-12-15)."""
    sent: list[tuple] = []
    window.ros_status.send_value = lambda name, value: sent.append((name, value)) or True
    scans: list[int] = []
    window.erut_session.speed_requested.connect(scans.append)
    window.erut_session._apply_speed({"scan": {"speed_pct": 30, "speed_mm_s": 40},
                                      "geometry": {"shape": "cylinder", "diameter": 1669, "height": 2000}})
    assert ("speed_ratio", 30) in sent, "speed_pct 는 전체 속도(29999 speed -v)로"
    assert window.main_screen.speed_bar.value() == 30
    assert scans == [round(40 * 1099.5 / 834.5)], "스캔 줄은 speed_mm_s(탐촉자 40 mm/s)로"


def test_speed_pct_alone_leaves_the_scan_speed(window) -> None:
    percent, reason, _ = window.erut_session._read_speed({"speed_pct": 51}, 1669.0)
    assert percent is None and not reason


def test_the_request_diameter_is_used(window) -> None:
    """지금 화면 지름(1,669)과 다른 지름이 실린 요청 — 그 지름으로 환산한다."""
    pct = _flange_pct(window, {"speed_mm_s": 40}, diameter=3000)
    assert pct == round(40 * (1500 + 265) / 1500)    # 47
    assert abs(_probe_mm_s(pct, 3000) - 40) < 0.5


def test_too_fast_for_the_probe_is_refused(window) -> None:
    """탐촉자 상한 150 mm/s(로봇 태스크, 2026-12-15) — 넘으면 거절하고 max_speed_mm_s 를 싣는다."""
    _percent, reason, fields = window.erut_session._read_speed({"speed_mm_s": 160}, 1669.0)
    assert reason and fields["max_speed_mm_s"] == 150


def test_probe_speed_goes_to_363_in_tenths(window) -> None:
    """363 = 탐촉자 중심 속도 0.1 mm/s — 로봇이 그 줄의 반지름으로 플랜지 속도를 셈한다(정수 % 반올림 없음)."""
    sent: list[tuple] = []
    window.ros_status.send_value = lambda name, value: sent.append((name, value)) or True
    window.erut_session._apply_speed({"scan": {"speed_mm_s": 38.8, "speed_pct": 100},
                                      "geometry": {"shape": "cylinder", "diameter": 1669, "height": 2000}})
    assert ("scan_probe_speed", 388) in sent
    assert ("scan_speed_ratio", 51) in sent           # 옛 태스크용 307 — 38.8 × 1099.5 / 834.5 = 51.1
    sent.clear()
    window.erut_session._apply_speed({"scan": {"speed_mm_s": 120}, "geometry": {"shape": "cylinder",
                                                                                "diameter": 1669, "height": 2000}})
    assert ("scan_probe_speed", 1200) in sent
    assert ("scan_speed_ratio", 100) in sent, "플랜지 100 % 를 넘으면 307 은 100 % 에서 자른다(363 이 맞춘다)"


def test_local_scan_speed_clears_363(window) -> None:
    """RCS 작업(ERUT 아님)의 스캔 속도는 307 비율 — 363 은 0 이라 로봇이 307 을 쓴다."""
    sent: list[tuple] = []
    window.ros_status.send_value = lambda name, value: sent.append((name, value)) or True
    window._set_erut_probe_speed(51.0)
    window._send_scan_ratio(60, "설정")
    assert ("scan_probe_speed", 0) in sent and ("scan_speed_ratio", 60) in sent


def test_erut_150_is_shown_and_survives_a_restart(window, qtbot, isolated_settings_per_test) -> None:
    """ERUT 150 mm/s — 설정 화면도 150 으로 보이고(76 으로 보였다), RCS 를 다시 켜도 363 에 150 을 쓴다(2026-12-30)."""
    window.ros_status.send_value = lambda name, value: True
    window.erut_session._apply_speed({"scan": {"speed_mm_s": 150, "speed_pct": 100},
                                      "geometry": {"shape": "cylinder", "diameter": 1669, "height": 2000}})
    assert "= 150 mm/s" in window.screens["cobot"].scan_source_label.text()

    path = isolated_settings_per_test                 # 저장 · 불러오기는 뒤에서 돈다 — 끝나기를 기다린다
    qtbot.waitUntil(lambda: path.exists() and '"mm_s": 150' in path.read_text(encoding="utf-8"), timeout=5000)
    again = OperatorWindow(start_ros=False, start_erut=False)
    qtbot.addWidget(again)
    sent: list[tuple] = []
    again.ros_status.send_value = lambda name, value: sent.append((name, value)) or True
    label = again.screens["cobot"].scan_source_label
    qtbot.waitUntil(lambda: "= 150 mm/s" in label.text(), timeout=5000)
    again._sync_scan_ratio()
    assert ("scan_probe_speed", 1500) in sent
    again._set_scan_ratio_by_hand(50)                 # 사람이 바꾸면 그 비율로 — ERUT 값은 물러난다
    assert sent[-1] == ("scan_probe_speed", 0)
    assert "= 150 mm/s" not in label.text()
    again.close()
