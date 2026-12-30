"""ERUT 시뮬레이터(mqtt_test/erut_sim.py)가 만드는 요청을 RCS 가 그대로 받는지 (if-0.13, 2026-11-24 · 0.21).

시뮬레이터는 RCS 코드에 기대지 않는 단독 도구라, 여기서 그 요청을 RCS 의 ErutSession 에 넣어 본다 —
원통 · 곡판 모두 calibrate 202, prepare 202(evt/ready) 여야 한다.
"""

import importlib.util
import math
import pathlib
import re
import sys
import types

import pytest

from smr_operator_ui.services import JobSequencer
from smr_operator_ui.services.erut_session import ErutSession

WS = pathlib.Path(__file__).resolve().parents[3]


def _load(name: str, path: pathlib.Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module                      # dataclass 가 모듈을 찾는다
    spec.loader.exec_module(module)
    return module


sim = _load("erut_sim_under_test", WS / "mqtt_test" / "erut_sim.py")
FakeClient = _load("erut_session_fakes", pathlib.Path(__file__).with_name("test_erut_session.py")).FakeClient


@pytest.fixture
def session(qtbot):
    client = FakeClient()
    return ErutSession(client, JobSequencer()), client


def _send(session, action, content):
    s, client = session
    s.handle_request(action, content)
    return [r for r in client.res if r["req_id"] == content["req_id"]][-1]


def test_cylinder_grid_goes_column_first_bottom_up_with_overlap():
    plan = sim.Plan()                                    # 원통 2500 × 6000, 2 × 2, 600 × 800, 겹침 20
    sections = plan.sections()
    assert [(s.label, s.x0, s.y0, s.x1, s.y1) for s in sections] == [
        ("A-01", 0, 0, 600, 800), ("A-02", 0, 780, 600, 1580),
        ("B-01", 580, 0, 1180, 800), ("B-02", 580, 780, 1180, 1580)]
    assert [plan.job_id(s.index) for s in sections] == [
        "jb00000001", "jb00000002", "jb00000003", "jb00000004"]
    assert plan.surface_width() == pytest.approx(math.pi * 2500)
    assert plan.problems() == []


def test_plate_sections_start_at_the_qr_zero_like_a_cylinder():
    """2026-11-30 Q-55 — 곡판도 QR 이 영점(x 0), 차량이 구역 가운데로 옮겨 간다. 열은 시작 x 부터 나눈다."""
    plan = sim.Plan(shape="curved_plate", width=1500, columns=3, start_x=0)
    sections = plan.sections()
    assert {s.column for s in sections} == {0, 1, 2}
    assert sections[0].x0 == 0
    assert plan.geometry() == {"shape": "curved_plate", "diameter": 2500, "height": 6000, "width": 1500,
                               "mount_height": 0}


def test_problems_are_shown_before_sending():
    plan = sim.Plan(height=1000, pitch_left=0, pitch_right=0, speed_pct=1, channels="0")
    text = " ".join(plan.problems())
    assert "모재 높이" in text and "이동높이" in text and "속도" in text and "채널" in text


@pytest.mark.parametrize("shape", ["cylinder", "curved_plate"])
def test_rcs_accepts_the_simulator_requests(session, shape):
    plan = sim.Plan(shape=shape)
    requests = sim.Requests()
    first = plan.sections()[0]
    calibrate = requests.content("calibrate", plan, first)
    assert calibrate["geometry"]["shape"] == shape
    assert _send(session, "calibrate", calibrate)["status_code"] == 202

    s, client = session
    s._calibrate_req_id = ""                 # 차량 한 바퀴 없이 원점이 잡혔다고 친다
    s._calibrated = True
    s._calibrated_geometry = dict(plan.geometry())
    prepare = requests.content("prepare", plan, first)
    assert prepare["scan"] == {"pitch_left": 30, "pitch_right": 30, "overlap": 20,
                               "speed_pct": 100, "speed_mm_s": 100.0}
    assert prepare["holder"] == {"channel_count": 5} and prepare["surface"] == "outer"
    answer = _send(session, "prepare", prepare)
    assert answer["status_code"] == 202, answer
    assert [e for e in client.events if e[0] == "ready"][-1][1]["status_code"] == 200


def test_job_id_carries_the_inspection_start_time_and_differs_per_inspection():
    """if-0.15(Q-59) — job_id 는 검사마다 다르다. 구역 job_id 뒤에 검사 시작 시각(UTC) t…Z 를 붙인다."""
    plan = sim.Plan()
    now = [1765344605.0]                                 # 2025-12-10 05:30:05 UTC
    requests = sim.Requests(clock=lambda: now[0])
    first = plan.sections()[0]
    prepare = requests.content("prepare", plan, first)["job_id"]
    assert prepare == "jb00000001-t251210053005Z"
    assert re.fullmatch(r"[A-Za-z0-9_#-]{1,64}", prepare), "규격 글자 · 길이"
    assert requests.content("start", plan, first)["job_id"] == prepare, "이어지는 start 는 prepare 의 값"
    again = requests.content("start", plan, first)["job_id"]
    assert again != prepare and again.startswith("jb00000001-t"), "같은 구역 다시 검사 — 같은 초여도 새 값"
    second = plan.sections()[1]
    assert requests.content("start", plan, second)["job_id"].startswith("jb00000002-t"), "prepare 없는 start"
    now[0] += 60
    assert requests.content("prepare", plan, first)["job_id"] == "jb00000001-t251210053105Z"


def test_stop_resume_and_marks_carry_the_section():
    plan = sim.Plan()
    requests = sim.Requests()
    second = plan.sections()[1]
    assert "job_id" not in requests.content("pause", plan, second), "검사한 적 없는 구역은 job_id 를 싣지 않는다"
    job = requests.content("start", plan, second)["job_id"]
    pause = requests.content("pause", plan, second)
    assert pause["job_id"] == job and pause["reason"] == "operator"
    assert requests.content("resume", plan, second)["job_id"] == job
    assert requests.content("abort", plan, second)["job_id"] == job
    mark = requests.content("mark", plan, second)
    assert all(second.x0 <= p["x"] <= second.x1 and second.y0 <= p["y"] <= second.y1 for p in mark["points"])
    ids = {requests.content("query", plan, None)["req_id"] for _ in range(3)}
    assert len(ids) == 3, "req_id 는 보낼 때마다 새 번호"
    channels_off = requests.content("start", sim.Plan(channels=""), second)
    assert "holder" not in channels_off


def test_current_values_are_saved_privately_and_loaded_back(tmp_path):
    """「현재 값 저장」(2026-11-24) — 저장소 밖 파일에 본인만 읽게(브로커 계정 · 비밀번호가 들어갈 수 있다)."""
    path = tmp_path / "sim" / "settings.json"
    values = {"host": "127.0.0.1", "port": "5532", "password": "pw", "height": "1400", "cell_h": "480",
              "rows": "3", "auto_marker": False, "section": 8}
    assert sim.save_settings(values, path) == path
    assert (path.stat().st_mode & 0o777) == 0o600
    assert sim.load_settings(path) == values
    assert sim.load_settings(tmp_path / "없음.json") == {}
    path.write_text("{깨짐", encoding="utf-8")
    assert sim.load_settings(path) == {}
    assert str(sim.SETTINGS_PATH).startswith(str(pathlib.Path.home())) or "ERUT_SIM_SETTINGS" in __import__("os").environ


def test_sim_follows_the_rcs_device_id() -> None:
    """장치 ID 가 다르면 RCS 답(erut/<장치>/res)을 못 받아 자동 진행이 「query 응답 시간 초과」로 멈췄다
    (2026-12-01 — 시뮬레이터 robot1 · RCS 3S). 모든 장치를 받아 보다가 실시간 메시지의 장치로 맞춘다."""

    assert sim.SUBSCRIBE_TOPIC == "erut/+/#" and sim.DEVICE_DEFAULT == "3S"
    assert sim.topic_device("erut/3S/res") == "3S" and sim.topic_device("erut/status") == ""

    class Var:
        def __init__(self, value=""):
            self.value = value

        def get(self):
            return self.value

        def set(self, value):
            self.value = value

    logs, matched = [], []
    app = types.SimpleNamespace(
        link=types.SimpleNamespace(device="robot1"), conn_text=Var(),
        v={"device": Var("robot1"), "host": Var("127.0.0.1"), "port": Var("5532")},
        _log=lambda tag, text: logs.append((tag, text)), _result=lambda *a: None,
        _see_activity=lambda activity: None, _match_wait=lambda *a: matched.append(a))
    app._adopt_device = lambda device: sim.ErutSimApp._adopt_device(app, device)
    res = {"status_code": 200, "content": {"req_id": "r1", "action": "query"}}
    sim.ErutSimApp._on_message(app, "erut/old/res", res, True)
    assert app.link.device == "robot1" and not matched, "예전 장치가 남긴 retained 는 무시한다"
    sim.ErutSimApp._on_message(app, "erut/3S/res", res, False)
    assert app.link.device == "3S" and app.v["device"].get() == "3S"
    assert matched and matched[-1][:2] == ("res", "query"), "맞춘 뒤 그 답으로 자동 진행을 잇는다"
    assert any("'3S'" in text for tag, text in logs if tag == "error")
    sim.ErutSimApp._on_message(app, "erut/status", {"state": "online"}, False)
    assert len(matched) == 1, "우리 생존 신호는 보지 않는다"


def test_sim_checks_home_before_moving_commands_like_the_bridge() -> None:
    """if-0.14 — 이동을 시키는 명령(calibrate · prepare) 직전에 query 로 home 을 보고, deployed 면 evt/home 이
    home 이 되기를 기다린다. home 기능이 없는 장비는 확인하지 않는다."""

    class Var:
        def __init__(self, value=""):
            self.value = value

        def get(self):
            return self.value

        def set(self, value):
            self.value = value

    sent, advanced, logs = [], [], []
    app = types.SimpleNamespace(
        link=types.SimpleNamespace(device="3S"), _wait=None, home_feature=False, home_within_s=30.0,
        status_vars={k: Var() for k in ("auto", "home")}, conn_text=Var(),
        root=types.SimpleNamespace(after=lambda *a: None),
        send=lambda action: sent.append(action) or f"r{len(sent)}",
        _auto_next=lambda: advanced.append(True), _log=lambda tag, text: logs.append(text),
        _result=lambda *a: None, _auto_stop=lambda why: logs.append(why), _check_deadline=lambda: None,
        _see_activity=lambda activity: None, _schedule_redraw=lambda: None, requests=sim.Requests())
    for name in ("_auto_home_check", "_home_gate", "_expect", "_match_wait", "_on_message"):
        setattr(app, name, getattr(sim.ErutSimApp, name).__get__(app))

    app._auto_home_check("calibrate")
    assert sent == [] and advanced == [True], "home 기능이 없는 장비는 바로 보낸다"

    app._on_message("erut/3S/evt/info", {"content": {"capabilities": ["home"],
                                                     "timings": {"home_within_ms": 110000}}})
    assert app.home_feature and app.home_within_s == 110.0
    app._auto_home_check("prepare")
    assert sent == ["query"] and app._wait["gate"] == "prepare"
    app._on_message("erut/3S/res", {"status_code": 200, "content": {"req_id": "r1", "action": "query",
                                                                     "home": "deployed"}})
    assert app._wait and app._wait.get("home_wait") == "prepare" and len(advanced) == 1, "deployed — 기다린다"
    app._on_message("erut/3S/evt/home", {"content": {"state": "home"}})
    assert app._wait is None and len(advanced) == 2, "home 이 되면 prepare 를 보낸다"


def test_sim_always_sends_mount_height_and_rcs_takes_it(session):
    """거치 높이(= RCS 스캔 시작 높이) — ERUT 는 calibrate · prepare · start 에 늘 싣는다(0 도, Q-61 ERUT 후속).
    비우면(None) 「칸 없음」 시험이고 화면에 알린다. 구역의 바닥 기준 높이 = 거치 높이 + y."""
    assert sim.Plan().geometry()["mount_height"] == 0
    blank = sim.Plan(mount_height=None)
    assert "mount_height" not in blank.geometry() and "비어" in " ".join(blank.problems())
    plan = sim.Plan(mount_height=410)
    assert plan.geometry()["mount_height"] == 410 and plan.problems() == []
    assert plan.floor_mm(plan.sections()[1].y0) == 410 + 780
    assert "거치 높이" in " ".join(sim.Plan(mount_height=-1).problems())
    s, _client = session
    taken: list[float] = []
    s.mount_height_reported.connect(taken.append)
    requests = sim.Requests()
    calibrate = requests.content("calibrate", plan, plan.sections()[0])
    assert _send(session, "calibrate", calibrate)["status_code"] == 202
    s._calibrate_req_id, s._calibrated = "", True        # 원점을 잡았다고 치고
    start = requests.content("start", plan, plan.sections()[1])
    assert start["geometry"]["mount_height"] == 410
    res = _send(session, "start", start)
    assert res["status_code"] == 202, res
    assert taken[:2] == [410.0, 410.0], "calibrate · start 모두 스캔 시작 높이로 받는다"


def test_sim_initialize_is_taken_by_rcs(session):
    """if-0.17 req/initialize — 시뮬레이터 요청(content 는 req_id 뿐)을 RCS 가 202 로 받는다."""
    s, _client = session
    content = sim.Requests().content("initialize", sim.Plan(), None)
    assert set(content) == {"req_id"}
    assert _send(session, "initialize", content)["status_code"] == 202
    assert s.activity_state() == "initializing"


def test_sim_is_if_0_21_and_compares_versions_field_by_field():
    assert sim.INTERFACE_VERSION == "0.21"
    assert sim.version_tuple("0.10") > sim.version_tuple("0.9") and sim.version_tuple("x") == ()


def test_scan_speed_and_travel_ratio_are_sent_as_two_separate_values():
    """if-0.20(Q-84) — speed_mm_s 는 스캔 줄, speed_pct 는 그 밖의 동작. 서로 계산하지 않고 비운 칸은 싣지 않는다."""
    def scan(**values):
        plan = sim.Plan(**values)
        return sim.Requests().content("start", plan, plan.sections()[0])["scan"]
    both = scan(speed_mm_s=40, speed_pct=50)
    assert (both["speed_mm_s"], both["speed_pct"]) == (40, 50)
    assert "speed_pct" not in scan(speed_mm_s=40, speed_pct=None)
    assert "speed_mm_s" not in scan(speed_mm_s=None, speed_pct=50)
    assert "하나는" in " ".join(sim.Plan(speed_mm_s=None, speed_pct=None).problems())
    assert sim.Plan(speed_mm_s=150).problems(150) == []
    assert "최고 150" in " ".join(sim.Plan(speed_mm_s=151).problems(150))


def test_old_saved_speed_keeps_the_same_scan_speed():
    assert sim.split_old_speed({"speed_pct": "20"}) == {"speed_pct": "20", "speed_mm_s": "30"}
    new = {"speed_pct": "20", "speed_mm_s": ""}
    assert sim.split_old_speed(new) == new and sim.split_old_speed({"host": "x"}) == {"host": "x"}


def test_rcs_answers_the_new_speed_and_top_face_like_the_spec(session):
    """if-0.20 — 최고 속도 초과는 400 E6001, 원통 상단면은 shapes 에 없어 501 E6501."""
    s, _client = session
    top = sim.Plan(shape="cylinder_top", thickness=50, cell_h=50, rows=1)
    assert top.problems() == [] and top.surface_width() == pytest.approx(math.pi * 2450)
    calibrate = sim.Requests().content("calibrate", top, None)
    assert calibrate["geometry"] == {"shape": "cylinder_top", "diameter": 2500, "height": 6000, "thickness": 50,
                                     "mount_height": 0}
    answer = _send(session, "calibrate", calibrate)
    assert (answer["status_code"], answer["error"]["code"]) == (501, "E6501")
    assert sim.Requests().content("start", top, top.sections()[0])["surface"] == "top"
    assert "벽 두께" in " ".join(sim.Plan(shape="cylinder_top", thickness=2000).problems())

    fast = sim.Plan(speed_mm_s=1000)
    s._calibrated, s._calibrated_geometry = True, dict(fast.geometry())
    answer = _send(session, "start", sim.Requests().content("start", fast, fast.sections()[0]))
    assert (answer["status_code"], answer["error"]["code"]) == (400, "E6001")


def test_area_is_whole_mm_and_compared_with_the_device_limit():
    plan = sim.Plan(start_x=0.4, cell_w=600.3)
    area = sim.Requests().content("start", plan, plan.sections()[0])["area"]
    assert all(isinstance(v, int) for point in area.values() for v in point.values())
    limit = {"diameter": 2500, "max_width": 500, "max_height": 900}
    assert "구역 가로" in " ".join(sim.Plan().problems(area_limit=limit))
    assert sim.Plan().problems(area_limit={**limit, "diameter": 1690}) == [], "다른 지름의 한계는 보지 않는다"


def test_sim_reports_a_stop_that_never_happens(monkeypatch):
    """if-0.19 — pause · abort 의 2xx 는 「받았다」뿐이다. 정지 시간이 지나면 query 로 한 번 묻고 E7203 감을 알린다."""

    now, sent, logs = [100.0], [], []
    monkeypatch.setattr(sim.time, "time", lambda: now[0])
    app = types.SimpleNamespace(
        last_status={"activity": "running"}, stop_latency_s=10.0, initialize_stop_latency_s=120.0, _stop_watch=None,
        root=types.SimpleNamespace(after=lambda *a: None), send=sent.append, _log=lambda tag, text: logs.append(text))
    for name in ("_watch_stop", "_see_activity", "_check_stop_watch"):
        setattr(app, name, getattr(sim.ErutSimApp, name).__get__(app))
    app._watch_stop("pause")
    now[0] += 11
    app._check_stop_watch()
    assert sent == ["query"] and logs == []
    now[0] += 11
    app._check_stop_watch()
    assert "E7203" in logs[-1] and app._stop_watch is None

    app._watch_stop("pause")
    app._see_activity("paused")
    assert app._stop_watch is None, "섰다"
    app.last_status = {"activity": "initializing"}
    app._watch_stop("abort")
    now[0] += 60
    app._check_stop_watch()
    assert app._stop_watch and sent == ["query"], "초기화 중에는 initialize_stop_latency_ms 까지 기다린다"


# ------------------------------------------------------------------ if-0.21
RISES_15 = "17, 16, 167"            # 규격 예시 — 5채널 홀더가 200 mm 를 세 줄로 나눠 훑는다
SPEC_YS = [75, 92, 108, 275, 292, 308, 475, 492, 508, 675, 692, 708, 875, 892, 908]


def _lined(**values):
    base = {"start_x": 100, "start_y": 75, "cell_w": 500, "cell_h": 840, "columns": 1, "rows": 1,
            "line_rises": RISES_15}
    return sim.Plan(**{**base, **values})


def test_line_list_repeats_the_rises_and_zigzags_from_the_left():
    """scan.lines(Q-91) — 규격의 15줄 예시와 같은 높이, area 는 줄을 감싸는 사각형, pitch 두 칸은 뺀다."""
    plan = _lined()
    content = sim.Requests().content("start", plan, plan.sections()[0])
    lines = content["scan"]["lines"]
    assert [line["start"]["y"] for line in lines] == SPEC_YS
    assert all(line["start"]["y"] == line["end"]["y"] for line in lines)
    assert [(line["start"]["x"], line["end"]["x"]) for line in lines[:3]] == [(100, 600), (600, 100), (100, 600)]
    assert content["area"] == {"start": {"x": 100, "y": 75}, "end": {"x": 600, "y": 908}}
    assert "pitch_left" not in content["scan"] and "pitch_right" not in content["scan"]
    assert plan.problems(lines_max=15) == []
    assert "한도 10줄" in " ".join(plan.problems(lines_max=10))


def test_line_list_takes_tenths_and_reports_a_bad_entry():
    ys = _lined(line_rises="16.7", cell_h=51).line_ys(_lined(cell_h=51).sections()[0])
    assert ys == [75, 91.7, 108.4, 125.1]
    plan = _lined(line_rises="16.7", cell_h=51)
    assert plan.area(plan.sections()[0])["end"]["y"] == 126, "area 는 정수 — 끝 줄을 감싼다"
    for bad in ("17, 가", "0, 0", "-3, 20"):
        wrong = _lined(line_rises=bad)
        assert "줄마다 오르는 높이" in " ".join(wrong.problems())
        assert "pitch_left" in sim.Requests().content("start", wrong, wrong.sections()[0])["scan"]
    assert "1줄뿐" in " ".join(_lined(line_rises="2000").problems())
    assert "lines" not in sim.Requests().content("start", sim.Plan(), sim.Plan().sections()[0])["scan"]


@pytest.mark.parametrize("rises", [RISES_15, "16.7, 16.7, 166.6"])
def test_rcs_takes_the_simulator_line_list(session, rises):
    s, _client = session
    s.scan_lines_blocker = lambda: ""                 # 로봇 태스크 · 노드가 줄 목록을 아는 것으로 친다
    plan = _lined(line_rises=rises)
    s._calibrated, s._calibrated_geometry = True, dict(plan.geometry())
    answer = _send(session, "start", sim.Requests().content("start", plan, plan.sections()[0]))
    assert answer["status_code"] == 202, answer


def test_rcs_refuses_more_lines_than_it_announced(session):
    s, _client = session
    s.scan_lines_blocker = lambda: ""
    plan = _lined(line_rises="20")                      # 43줄
    s._calibrated, s._calibrated_geometry = True, dict(plan.geometry())
    answer = _send(session, "start", sim.Requests().content("start", plan, plan.sections()[0]))
    assert (answer["status_code"], answer["error"]["code"], answer["error"]["max_lines"]) == (400, "E6001", 15)


def test_plan_info_lists_every_zone_and_clears_with_an_empty_list(session):
    """req/plan_info(Q-92) — 구역 이름 · outline · area. 값이 바뀌면 새 plan_id, 지울 때는 zones 가 빈 목록."""
    plan, requests = sim.Plan(), sim.Requests()
    sent = requests.content("plan_info", plan, None)
    assert [z["zone_id"] for z in sent["zones"]] == ["A-01", "A-02", "B-01", "B-02"]
    assert sent["zones"][1]["outline"] == {"start": {"x": 0, "y": 780}, "end": {"x": 600, "y": 1580}}
    assert sent["zones"][1]["area"] == requests.content("start", plan, plan.sections()[1])["area"]
    assert sent["surface"] == "outer" and sent["geometry"] == plan.geometry()
    assert _send(session, "plan_info", sent)["status_code"] == 200
    assert requests.content("plan_info", plan, None)["plan_id"] == sent["plan_id"], "같은 배치는 같은 번호"
    changed = requests.content("plan_info", sim.Plan(rows=3), None)
    assert changed["plan_id"] != sent["plan_id"]
    clear = requests.content("plan_clear", plan, None)
    assert set(clear) == {"req_id", "plan_id", "zones"} and clear["zones"] == []
    assert clear["plan_id"] == changed["plan_id"]
    assert _send(session, "plan_info", clear)["status_code"] == 200


def test_zone_id_goes_only_to_a_device_that_announced_plan_info():
    plan, requests = sim.Plan(), sim.Requests()
    second = plan.sections()[1]
    assert "zone_id" not in requests.content("prepare", plan, second)
    requests.with_zone_id = True
    assert requests.content("prepare", plan, second)["zone_id"] == "A-02"
    assert requests.content("start", plan, second)["zone_id"] == "A-02"
    assert "zone_id" not in requests.content("pause", plan, second)


@pytest.mark.parametrize("mount_type", ["standing", "lying"])
def test_flat_plate_has_no_diameter_and_rcs_answers_501(session, mount_type):
    plan = sim.Plan(shape="flat_plate", mount_type=mount_type, width=2000, height=1200, rows=1)
    assert plan.geometry() == {"shape": "flat_plate", "height": 1200, "width": 2000, "mount_type": mount_type,
                               "mount_height": 0}
    assert plan.problems() == [] and plan.surface == "outer" and plan.surface_width() == 2000
    answer = _send(session, "calibrate", sim.Requests().content("calibrate", plan, None))
    assert (answer["status_code"], answer["error"]["code"]) == (501, "E6501")


def test_auto_run_sends_the_layout_only_when_announced():

    sent, advanced = [], []
    app = types.SimpleNamespace(capabilities=[], send=sent.append, _auto_next=lambda: advanced.append(True))
    sim.ErutSimApp._auto_plan_info(app, "plan_info")
    assert sent == [] and advanced == [True]
    app.capabilities = ["plan_info"]
    sim.ErutSimApp._auto_plan_info(app, "plan_info")
    assert sent == ["plan_info"] and len(advanced) == 2, "답을 기다리지 않는다"


# ---------------------------------------------------------------- 벽 두께 · 구역 직접 입력 (2026-12-30)
@pytest.mark.parametrize("shape", ["cylinder", "curved_plate"])
def test_wall_thickness_goes_with_any_shape_and_rcs_takes_it(session, shape):
    plan = sim.Plan(shape=shape, thickness=80)
    calibrate = sim.Requests().content("calibrate", plan, None)
    assert calibrate["geometry"]["thickness"] == 80
    assert _send(session, "calibrate", calibrate)["status_code"] == 202
    assert "thickness" not in sim.Plan(shape=shape).geometry(), "비우면 싣지 않는다"
    assert "벽 두께" in " ".join(sim.Plan(shape=shape, thickness=0).problems())
    assert "벽 두께" in " ".join(sim.Plan(shape="cylinder_top").problems()), "상단면은 필수"


def _zones(*rows, **values):
    return sim.Plan(zone_rows=[sim.ZoneRow(*row) for row in rows], **values)


def test_typed_zones_replace_the_grid_and_keep_their_order(session):
    """크기가 제각각인 구역 · 뺀 구역 — 표의 차례가 검사 차례이고 이름이 그대로 zone_id 로 간다."""
    s, _client = session
    plan = _zones(("B-01", 580, 0, 1180, 800), ("A-01", 0, 0, 600, 500, "0\n17\n33\n200"))
    requests = sim.Requests()
    requests.with_zone_id = True
    assert plan.problems() == []
    layout = requests.content("plan_info", plan, None)
    assert [z["zone_id"] for z in layout["zones"]] == ["B-01", "A-01"]
    assert layout["zones"][1]["outline"]["end"] == {"x": 600, "y": 500}
    assert layout["zones"][1]["area"]["end"] == {"x": 600, "y": 200}, "area 는 그 구역의 줄을 감싼다"
    assert _send(session, "plan_info", layout)["status_code"] == 200

    s.scan_lines_blocker = lambda: ""
    s._calibrated, s._calibrated_geometry = True, dict(plan.geometry())
    common, own = (requests.content("start", plan, section) for section in plan.sections())
    assert common["zone_id"] == "B-01" and common["scan"]["pitch_left"] == 30 and "lines" not in common["scan"]
    assert own["zone_id"] == "A-01" and "pitch_left" not in own["scan"]
    assert [(li["start"]["x"], li["end"]["x"], li["start"]["y"]) for li in own["scan"]["lines"]] == [
        (0, 600, 0), (600, 0, 17), (0, 600, 33), (600, 0, 200)]
    answer = _send(session, "start", own)
    assert answer["status_code"] == 202, answer


def test_holder_margin_makes_the_area_smaller_than_the_outline(session):
    """규격 예시(req/plan_info) — outline 0~600, 여백 65 · 147 이면 area 65~535 · 147~453."""
    plan = _zones(("A-1", 0, 0, 600, 600), margin_x=65, margin_y=147, diameter=1200, height=2400)
    zone = plan.zones()[0]
    assert zone["outline"] == {"start": {"x": 0, "y": 0}, "end": {"x": 600, "y": 600}}
    assert zone["area"] == {"start": {"x": 65, "y": 147}, "end": {"x": 535, "y": 453}}
    assert sim.Requests().content("start", plan, plan.sections()[0])["area"] == zone["area"]
    assert "0 보다 커야" in " ".join(_zones(("A-1", 0, 0, 600, 200), margin_y=147).problems())


@pytest.mark.parametrize("path, words, code", [
    ("0, 600, 0\n600, 0, 30", "", 202),
    ("600, 0, 0\n0, 600, 30", "오른쪽 끝", 501),
    ("0, 600, 0\n600, 300, 30", "짧은 줄", 501),
    ("0, 600, 0\n0, 600, 30", "앞 줄이 끝난", 400),
    ("0, 600, 30\n600, 0, 10", "낮습니다", 400),
    ("0, 600, 0", "2줄 이상", 400),
    ("0, 600, 0\n600, 0, 0", "서로 다른 높이", 400),
])
def test_path_warnings_agree_with_the_rcs_answer(session, path, words, code):
    """편집 창의 경고가 RCS 의 답과 맞는다 — 어긋난 경로도 적은 그대로 보낸다."""
    s, _client = session
    s.scan_lines_blocker = lambda: ""
    plan = _zones(("A-01", 0, 0, 600, 800, path))
    section = plan.sections()[0]
    assert words in plan.path_problem(section) and bool(words) == bool(plan.path_problem(section))
    s._calibrated, s._calibrated_geometry = True, dict(plan.geometry())
    assert _send(session, "start", sim.Requests().content("start", plan, section))["status_code"] == code


def test_a_path_that_cannot_be_read_falls_back_to_the_common_values():
    plan = _zones(("A-01", 0, 0, 600, 800, "0, 600"))
    assert "공통 값" in " ".join(plan.problems())
    assert "pitch_left" in sim.Requests().content("start", plan, plan.sections()[0])["scan"]


def test_typed_zone_names_are_checked():
    text = " ".join(_zones(("A-01", 0, 0, 600, 800), ("A-01", 580, 0, 1180, 800), ("가 1", 0, 780, 600, 1580)).problems())
    assert "겹칩니다" in text and "영문" in text
    assert "구역이 없습니다" in " ".join(sim.Plan(zone_rows=[]).problems())


@pytest.mark.parametrize("left, right", [(30, 30), (0, 40), (40, 0), (0, 30), (16.7, 33.3)])
def test_the_previewed_path_is_the_path_the_robot_takes(left, right):
    from smr_operator_ui.services.job_sequencer import scan_row_heights

    assert sim.pitch_heights(200, left, right) == pytest.approx(scan_row_heights(200, left, right))
    plan = sim.Plan(pitch_left=left, pitch_right=right, cell_h=200)
    path = plan.path(plan.sections()[1])
    assert path[0] == (0, 600, 180) and path[-1][2] == 380
    assert all(a[1] == b[0] for a, b in zip(path, path[1:])), "앞 줄이 끝난 쪽에서 이어진다"


def test_many_columns_do_not_repeat_a_zone_name():
    labels = [s.label for s in sim.Plan(columns=60, rows=1).sections()]
    assert labels[25:28] == ["Z-01", "AA-01", "AB-01"] and len(set(labels)) == 60


def test_moving_a_zone_keeps_its_job():
    first, second = ("A-01", 0, 0, 600, 800), ("A-02", 0, 780, 600, 1580)
    requests = sim.Requests()
    plan = _zones(first, second)
    job = requests.content("start", plan, plan.sections()[0])["job_id"]
    moved = _zones(second, first)
    assert requests.content("pause", moved, moved.sections()[1])["job_id"] == job
    assert "job_id" not in requests.content("pause", moved, moved.sections()[0])


def test_saved_zones_are_read_back_and_broken_ones_are_dropped():
    from dataclasses import asdict

    row = sim.ZoneRow("A-01", 0.0, 0.0, 600.5, 800.0, "0\n30")
    assert sim.read_zone_rows([asdict(row), {"zone_id": "B"}, "x", None]) == [row]
    assert sim.read_zone_rows(None) == []


def test_auto_run_stops_when_the_zones_changed_under_it():

    plan = _zones(("A-01", 0, 0, 600, 800), ("A-02", 0, 780, 600, 1580))
    stopped = []
    app = types.SimpleNamespace(section=0, _auto_stop=stopped.append, current=lambda: plan.sections()[app.section])
    second = plan.sections()[1]
    assert sim.ErutSimApp._auto_select(app, second) is True and stopped == []
    plan = _zones(("A-01", 0, 0, 600, 800), ("C-01", 0, 780, 600, 1580))
    assert sim.ErutSimApp._auto_select(app, second) is False and "A-02" in stopped[0]


# ---- 모양마다 따로 두는 값 · 마킹 점(2026-12-30 사용자) ------------------------------------------------------
@pytest.fixture
def sim_app(monkeypatch):
    """화면까지 띄운 시뮬레이터 — 실제 저장 파일은 읽지도 쓰지도 않는다. 화면이 없는 곳에서는 건너뛴다."""
    tk = pytest.importorskip("tkinter")
    try:
        root = tk.Tk()
    except tk.TclError:
        pytest.skip("화면이 없습니다")
    root.withdraw()
    kept: dict = {}
    monkeypatch.setattr(sim, "load_settings", lambda *a: dict(kept))
    monkeypatch.setattr(sim, "save_settings", lambda values, *a: kept.update(values) or pathlib.Path("시험"))
    app = sim.ErutSimApp(root)
    app.kept = kept
    app.sent = []
    app.link = types.SimpleNamespace(connected=True, device="3S", disconnect=lambda: None,
                                     publish=lambda topic, payload, **_k: app.sent.append((topic, payload["content"])))
    app._heartbeat = lambda: None
    yield app
    root.destroy()


def test_each_shape_keeps_its_own_zones_scan_and_marks(sim_app):
    v = sim_app.v
    for key, value in {"diameter": "1687", "thickness": "50", "cell_w": "459", "cell_h": "496", "rows": "5",
                       "line_rises": "250, 246", "mark_text": "d1, 350, 1200"}.items():
        v[key].set(value)
    sim_app.section = 3

    v["shape"].set("cylinder_top")
    top = sim_app.plan()
    assert top.line_rises == "" and top.mark_text == "" and sim_app.section == 0
    assert (top.cell_h, top.rows, top.start_y) == (50, 1, 0), "처음에는 폭(벽 두께) 전체 한 줄"
    around = math.pi * (1687 - 50)
    assert around <= max(s.x1 for s in top.sections()) < around + 2 * top.overlap, "한 바퀴를 덮는다"
    assert not [p for p in top.problems() if "이음매" not in p]
    v["pitch_left"].set("25")
    v["mark_text"].set("t1, 100, 20")

    v["shape"].set("cylinder")
    side = sim_app.plan()
    assert (side.cell_w, side.cell_h, side.rows, side.line_rises) == (459, 496, 5, "250, 246")
    assert side.mark_text == "d1, 350, 1200" and sim_app.section == 3
    v["shape"].set("cylinder_top")
    assert (sim_app.plan().pitch_left, sim_app.plan().mark_text) == (25, "t1, 100, 20")
    assert v["diameter"].get() == "1687", "모재 치수는 같은 몸체라 함께 쓴다"

    # 저장 파일 하나에 모든 모양이 남고, 불러오면 그대로 돌아온다.
    sim_app._save_values()
    v["pitch_left"].set("1")
    v["shape"].set("cylinder")
    v["cell_w"].set("1")
    sim_app._load_values()
    assert sim_app.plan().top and sim_app.plan().pitch_left == 25
    v["shape"].set("cylinder")
    assert sim_app.plan().cell_w == 459 and sim_app.plan().mark_text == "d1, 350, 1200"


def test_an_old_settings_file_belongs_to_its_shape(sim_app):
    sim_app.kept.update({"shape": "cylinder", "cell_w": "333", "rows": "4"})
    sim_app._load_values()
    assert sim_app.plan().cell_w == 333
    sim_app.v["shape"].set("cylinder_top")
    assert sim_app.plan().cell_w != 333


def test_same_zone_name_on_the_side_and_the_top_are_different_jobs():
    requests = sim.Requests()
    side, top = sim.Plan(), sim.Plan(shape="cylinder_top", cell_h=50, rows=1)
    job = requests.content("start", side, side.sections()[0])["job_id"]
    assert requests.job_of(side, side.sections()[0]) == job
    assert requests.job_of(top, top.sections()[0]) == ""


def test_mark_points_are_sent_as_typed():
    """규격 탭2 req/mark — method · marker · points[{id, x, y}] 뿐이다."""
    plan = sim.Plan(mark_text="d1, 350, 1200\n780 1350\n", mark_method="spray", mark_marker="device")
    content = sim.Requests().content("mark", plan, None)
    content.pop("req_id")
    assert content == {"method": "spray", "marker": "device",
                       "points": [{"id": "d1", "x": 350, "y": 1200}, {"id": "p2", "x": 780, "y": 1350}]}
    assert sim.read_marks("d1, 가, 3") is None and sim.read_marks("d1, 1, 2, 3") is None and sim.read_marks("5") is None


def test_mark_point_mistakes_are_told():
    def notes(text, **values):
        return " / ".join(sim.Plan(mark_text=text, **values).mark_problems())

    assert notes("") == "" and notes("a, 10, 20") == ""
    assert "겹칩니다" in notes("a, 1, 1\na, 2, 2")
    assert "정수" in notes("a, 1.5, 1")
    assert "밖" in notes("a, 1, 6001") and "밖" in notes("a, -1, 1")
    assert "밖" in notes("a, 100, 60", shape="cylinder_top", thickness=50) and not notes(
        "a, 100, 50", shape="cylinder_top", thickness=50)
    assert "501" in notes("a, 1, 1", mark_marker="device")


def test_mark_is_held_back_when_unreadable_or_on_the_top(sim_app):
    """못 읽는 점은 보내지 않는다. mark 에는 검사면 칸이 없어 상단면이면 먼저 묻는다."""
    sim_app.v["mark_text"].set("d1, 여기, 3")
    assert sim_app.send("mark") == "" and sim_app.sent == []
    sim_app.v["mark_text"].set("d1, 350, 1200")
    assert sim_app.send("mark") and sim_app.sent[-1][1]["points"] == [{"id": "d1", "x": 350, "y": 1200}]
    asked = []
    sim_app._confirm = lambda text: asked.append(text) or False
    sim_app.v["shape"].set("cylinder_top")
    assert sim_app.send("mark") == "" and asked and len(sim_app.sent) == 1


def test_mark_editor_follows_the_shape(sim_app):
    sim_app.v["mark_text"].set("d1, 350, 1200")
    sim_app._edit_marks()
    editor = sim_app.mark_editor
    assert editor.text.get("1.0", "end-1c") == "d1, 350, 1200"
    editor.add_from_zone()
    assert sim_app.v["mark_text"].get().splitlines() == ["d1, 350, 1200", "p1, 180, 400", "p2, 420, 400"]
    sim_app.v["shape"].set("cylinder_top")
    assert editor.text.get("1.0", "end-1c") == "" and "안쪽" in editor.guide.get()
    sim_app.v["shape"].set("cylinder")
    assert editor.text.get("1.0", "end-1c").startswith("d1")
