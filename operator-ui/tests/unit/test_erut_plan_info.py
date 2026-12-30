"""ERUT if-0.21 — 구역 배치(req/plan_info)· 스캔 줄 목록(scan.lines)과 아직 못 하는 모양의 거절 번호(2026-12-29)."""

import pytest
from test_erut_session import AREA, SCAN, session  # noqa: F401 — session 은 픽스처

GEOMETRY = {"shape": "cylinder", "diameter": 1690, "height": 2000}


def rect(x0, y0, x1, y1):
    return {"start": {"x": x0, "y": y0}, "end": {"x": x1, "y": y1}}


def zone(zone_id, *outline):
    return {"zone_id": zone_id, "outline": rect(*outline), "area": rect(*outline)}


ZONES = [zone("A-1", 0, 0, 600, 600), zone("A-2", 580, 0, 1180, 600.5), zone("A-3", 1160, 0, 1249, 600),
         zone("B-1", 0.4, 580, 600, 700), zone("B-3", 1160, 580, 1249, 700)]


def send(s, client, **content):
    base = {"req_id": "pi-1", "plan_id": "pl-1", "surface": "outer", "geometry": dict(GEOMETRY), "zones": ZONES}
    s.handle_request("plan_info", {k: v for k, v in {**base, **content}.items() if v is not None})
    return client.res[-1]


def test_zones_are_counted_from_the_list(session):  # noqa: F811
    s, client, _seq = session
    assert "plan_info" in s._info_content()["capabilities"]
    answer = send(s, client)
    assert (answer["status_code"], answer["action"]) == (200, "plan_info")
    assert not client.events, "evt/complete 는 없다"
    plan = s.zone_plan
    assert (plan.columns, plan.rows) == (3, 2), "작은 끝 구역이 있어도 열 · 층 수는 목록 그대로다"
    assert plan.cell("B-3") == (2, 1) and plan.cell("Z-9") is None
    assert plan.columns_in_row(1) == {0, 2}, "검사에서 뺀 구역은 목록에 없다"


def test_it_is_taken_at_any_time_and_the_empty_list_clears_it(session):  # noqa: F811
    s, client, _seq = session
    changed = []
    s.zone_plan_changed.connect(lambda: changed.append(1))
    s.system_mode_blocker = lambda: "차량이 자동 모드가 아닙니다"
    s.activity_state = lambda: "running"
    assert send(s, client)["status_code"] == 200
    assert send(s, client, req_id="pi-2")["status_code"] == 200
    assert len(changed) == 1, "같은 배치를 다시 받으면 다시 그리지 않는다"
    assert send(s, client, req_id="pi-3", zones=[], geometry=None, surface=None)["status_code"] == 200
    assert s.zone_plan is None and len(changed) == 2
    assert not s._handled, "90 KB 내용을 재전송 확인용으로 들고 있지 않는다"


@pytest.mark.parametrize("content", [
    {"plan_id": None}, {"zones": None}, {"surface": None}, {"geometry": None},
    {"zones": [zone("A-1", 0, 0, 600, 600)] * 2}, {"zones": [zone("", 0, 0, 600, 600)]},
    {"zones": [zone("A-1", 600, 0, 600, 600)]}, {"zones": [{"zone_id": "A-1", "area": rect(0, 0, 1, 1)}]},
    {"zones": ["A-1"]}, {"geometry": {"shape": "cylinder", "height": 2000}},
])
def test_a_wrong_list_is_400_and_the_old_one_stays(session, content):  # noqa: F811
    s, client, _seq = session
    send(s, client)
    before = s.zone_plan
    answer = send(s, client, req_id="pi-2", **content)
    assert (answer["status_code"], answer["error"]["code"]) == (400, "E6001")
    assert s.zone_plan is before


def test_six_hundred_zones(session):  # noqa: F811
    s, client, _seq = session
    zones = [zone(f"{r}-{c}", c * 100, r * 100, c * 100 + 120, r * 100 + 120) for r in range(20) for c in range(30)]
    assert send(s, client, zones=zones)["status_code"] == 200
    assert (s.zone_plan.columns, s.zone_plan.rows) == (30, 20)


def test_the_zone_id_never_refuses_a_zone(session):  # noqa: F811
    s, client, _seq = session
    for number, (value, kept) in enumerate([("A-1", "A-1"), (7, ""), (None, ""), ("Z-9", "Z-9")]):
        s.handle_request("prepare", {"req_id": f"p{number}", "job_id": f"jb{number}", "surface": "outer",
                                     "area": AREA, "scan": SCAN, "zone_id": value})
        assert client.res[-1]["status_code"] == 202, client.res[-1]
        assert s.zone_id == kept


STANDING = {"shape": "flat_plate", "height": 1200, "width": 2000, "mount_type": "standing"}
TOP = {"shape": "cylinder_top", "diameter": 1690, "height": 2000, "thickness": 200}


@pytest.mark.parametrize("extra, status", [
    ({"geometry": STANDING}, 501),
    ({"geometry": {**STANDING, "mount_type": "lying"}}, 501),
    ({"geometry": {**STANDING, "diameter": 0}}, 501),      # 평판의 지름은 보지 않는다
    ({"geometry": TOP, "surface": "top", "area": {"start": {"x": 0, "y": 0}, "end": {"x": 600, "y": 200}}}, 501),
    ({"geometry": TOP, "surface": "top"}, 400),            # y 가 벽 두께를 넘는다 — 400 이 먼저다
    ({"geometry": TOP, "surface": "outer"}, 400),          # 상단면은 top 과 짝이다
    ({"geometry": GEOMETRY, "surface": "top"}, 400),
])
def test_what_the_device_cannot_do_yet(session, extra, status):  # noqa: F811
    s, client, _seq = session
    for action in ("prepare", "start"):
        s.handle_request(action, {"req_id": "r1", "job_id": "jb1", "surface": "outer", "area": AREA, "scan": SCAN,
                                  **extra})
        assert client.res[-1]["status_code"] == status, client.res[-1]
        assert client.res[-1]["error"]["code"] == {400: "E6001", 501: "E6501"}[status]
    if status == 501 and "geometry" in extra:
        s.handle_request("calibrate", {"req_id": "c1", "geometry": extra["geometry"]})
        assert client.res[-1]["status_code"] == 501


LINES = {"overlap": 20, "speed_mm_s": 40,
         "lines": [rect(0, 0, 600, 0), rect(600, 17, 0, 17), rect(0, 200, 600, 200)]}
LINES_AREA = rect(0, 0, 600, 200)


def ask(s, client, action="prepare", scan=LINES, req_id="p1", **extra):
    s.handle_request(action, {"req_id": req_id, "job_id": "jb1", "surface": "outer", "area": LINES_AREA,
                              "scan": scan, **extra})
    return client.res[-1]


def test_scan_lines_are_taken_as_sent(session):  # noqa: F811
    s, client, seq = session
    info = s._info_content()
    assert "scan_lines" in info["capabilities"] and info["scan_lines_max"] == 15
    assert ask(s, client)["status_code"] == 202
    assert s._plan.line_heights == (0.0, 17.0, 200.0) and not s._plan.has_side_pitch
    assert s._plan.row_heights() == [0.0, 17.0, 200.0]


def test_scan_lines_refusals(session):  # noqa: F811
    s, client, _seq = session
    both = ask(s, client, scan={**LINES, "pitch_left": 0, "pitch_right": 17}, req_id="p1")
    assert (both["status_code"], both["error"]["code"]) == (400, "E6001")
    many = {**LINES, "lines": LINES["lines"] * 6}
    answer = ask(s, client, scan=many, req_id="p2")
    assert answer["status_code"] == 400 and answer["error"]["max_lines"] == 15
    right_first = {**LINES, "lines": [rect(600, 0, 0, 0), rect(0, 200, 600, 200)]}
    assert ask(s, client, scan=right_first, req_id="p3")["status_code"] == 501
    # 400 을 다 본 뒤 501 이다 — 속도가 틀렸으면 그 답이 먼저다.
    assert ask(s, client, scan={**right_first, "speed_mm_s": -1}, req_id="p4")["status_code"] == 400


def test_a_robot_task_without_the_list_refuses_it_and_does_not_announce_it(session):  # noqa: F811
    s, client, _seq = session
    s.scan_lines_blocker = lambda: "로봇 태스크 dusan_v6 는 못 씁니다"
    info = s._info_content()
    assert "scan_lines" not in info["capabilities"] and "scan_lines_max" not in info
    answer = ask(s, client)
    assert (answer["status_code"], answer["error"]["code"]) == (501, "E6501")
