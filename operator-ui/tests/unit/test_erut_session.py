"""ERUT 표준 인터페이스(if-0.5) — 검사로봇 쪽 처리.

브로커 없이 돌리기 위해 `ErutClient` 자리에 발행 내용을 모으는 대역을 넣는다.
규격은 `mqtt_test/ERUT_검사로봇_MQTT_표준인터페이스_if-0.5.xlsx` 탭1~5·8~10.
"""

import pytest

from smr_operator_ui.services import JobSequencer, SequencerState
from smr_operator_ui.services.erut_session import (
    CAPABILITIES, INTERFACE_VERSION, ErutSession, holder_scan_speed_max,
)


class FakeClient:
    """발행한 것을 모아 두는 ErutClient 대역."""

    def __init__(self) -> None:
        self.res: list[dict] = []
        self.events: list[tuple[str, dict]] = []
        self.progress: list[dict] = []
        self.status: list[dict] = []
        self.errors: list[dict] = []
        self.messages: list[dict] = []
        self.contact: list[dict] = []
        self.info: list[dict] = []
        self.home: list[str] = []
        self.motion: list[dict] = []
        self.is_connected = True

    class _Sig:
        def connect(self, _slot): pass
    request_received = _Sig()
    erut_online_changed = _Sig()
    connected_changed = _Sig()
    test_error_injected = _Sig()

    def publish_res(self, req_id, action, status_code, error=None, **extra):
        self.res.append({"req_id": req_id, "action": action,
                         "status_code": status_code,
                         **({"error": error} if error else {}), **extra})
        return True

    def publish_event(self, name, req_id, action, status_code=200, error=None, **extra):
        self.events.append((name, {"req_id": req_id, "action": action,
                                   "status_code": status_code,
                                   **({"error": error} if error else {}), **extra}))
        return True

    def publish_progress(self, req_id, action, **extra):
        self.progress.append({"req_id": req_id, "action": action, **extra})
        return True

    def publish_status(self, state="online", **fields):
        self.status.append({"state": state,
                            **{k: v for k, v in fields.items() if v is not None}})
        return True

    def publish_contact(self, state, job_id):
        # 실제 클라이언트처럼 job_id 가 없으면 칸을 뺀다(빈 글자 금지 — Q-41).
        entry = {"state": state}
        if job_id:
            entry["job_id"] = job_id
        self.contact.append(entry)
        return True

    def publish_info(self, content):
        self.info.append(dict(content))
        return True

    def publish_home(self, state):
        self.home.append(state)
        return True

    def publish_motion(self, job_id, direction, seq, remain_mm=None):
        self.motion.append({"job_id": job_id, "dir": direction, "seq": seq,
                            **({"remain_mm": remain_mm} if remain_mm is not None else {})})
        return True

    def publish_message(self, code, name, text, **extra):
        self.messages.append({"code": code, "name": name, "text": text, **extra})
        return True

    def publish_error(self, error, job_id=""):
        self.errors.append({**error, **({"job_id": job_id} if job_id else {})})
        return True


@pytest.fixture
def session(qtbot):
    """캘리브레이션이 끝난 상태의 세션 (탭3 ② 를 지난 뒤가 기본 전제)."""
    client = FakeClient()
    seq = JobSequencer()
    s = ErutSession(client, seq)
    s._calibrated = True
    return s, client, seq


def _req(action, **content):
    """요청 하나. diameter · height(· shape · width) 를 넘기면 geometry 묶음으로 싣는다(if-0.13)."""
    content.setdefault("req_id", f"req-{action}-1")
    if any(key in content for key in ("diameter", "height", "shape", "width", "thickness")):
        geometry = {"shape": content.pop("shape", "cylinder")}
        for key in ("diameter", "height", "width", "thickness"):
            if key in content:
                geometry[key] = content.pop(key)
        geometry.setdefault("height", 6000)
        content["geometry"] = geometry
    return action, content


AREA = {"start": {"x": 0, "y": 0}, "end": {"x": 600, "y": 800}}
SCAN = {"pitch_left": 200, "pitch_right": 200, "speed_mm_s": 100, "speed_pct": 100, "overlap": 20}


def _prepare(s, req_id="p1", job_id="jb1", area=AREA, scan=SCAN, surface="outer", **extra):
    s.handle_request(*_req("prepare", req_id=req_id, job_id=job_id,
                           surface=surface, area=area, scan=scan, **extra))


def _start(s, req_id="s1", job_id="jb1", area=AREA, scan=SCAN, **extra):
    s.handle_request(*_req("start", req_id=req_id, job_id=job_id,
                           surface="outer", area=area, scan=scan, **extra))


def _codes(client, action):
    return [r["status_code"] for r in client.res if r["action"] == action]


# ---- query (탭5 61~73행) ------------------------------------------------------
def test_query_answers_with_activity_not_state(session):
    """8/12 판의 state 칸은 activity 로 이름이 바뀌었다."""
    s, client, _seq = session
    s.handle_request(*_req("query"))

    r = client.res[0]
    assert (r["status_code"], r["action"]) == (200, "query")
    assert r["activity"] == "idle"
    assert "state" not in r
    assert r["calibrated"] is True
    assert r["resumable"] is False


def test_query_has_no_battery_until_the_vehicle_gives_it(session):
    """배터리가 없는 장비는 칸을 빼야 한다 — 0 으로 채우면 시작을 영영 못 한다."""
    s, client, _seq = session
    s.handle_request(*_req("query"))

    assert "battery" not in client.res[0]
    assert "charging" not in client.res[0]


def test_query_lists_active_errors_as_objects(session):
    s, client, _seq = session
    s.raise_error({"code": "E2001", "name": "DRIVE_ERROR",
                   "level": "stop", "recovery": "manual"})
    s.handle_request(*_req("query"))

    r = client.res[-1]
    assert r["activity"] == "error"
    assert r["errors"] == [{"code": "E2001", "name": "DRIVE_ERROR", "level": "stop",
                            "recovery": "manual"}]


def test_query_reports_the_last_job(session):
    """완료를 놓쳤을 때 짐작하지 않도록 마지막 작업 결과를 싣는다."""
    s, client, _seq = session
    _start(s, job_id="jb9")
    s.on_job_complete()
    s.handle_request(*_req("query", req_id="q9"))

    last = client.res[-1]["last_job"]
    assert (last["job_id"], last["action"], last["status_code"]) == ("jb9", "start", 200)
    assert last["progress"] == 100


def test_query_reports_job_and_integer_progress_while_working(session):
    s, client, seq = session
    s.position_state = lambda: {"progress": 45.7}
    _start(s)
    seq._set_state(SequencerState.SCANNING)
    s._publish_progress()
    s.handle_request(*_req("query", req_id="q1"))

    r = client.res[-1]
    assert r["job_id"] == "jb1"
    assert r["progress"] == 45 and isinstance(r["progress"], int)


# ---- 모르는 것 · 모자란 것 (탭2 6행 · 탭10 8번) ---------------------------------
def test_unknown_action_is_501(session):
    s, client, _seq = session
    s.handle_request("teleport", {"req_id": "x1"})

    assert (client.res[-1]["status_code"], client.res[-1]["error"]["code"]) == (501, "E6501")


def test_request_without_req_id_is_400(session):
    s, client, _seq = session
    s.handle_request("query", {})

    assert client.res[-1]["status_code"] == 400


def test_unknown_surface_is_400(session):
    """짐작으로 다른 면을 검사하면 보고서에는 요청한 면으로 적힌다."""
    s, client, seq = session
    _prepare(s, surface="inner")

    assert client.res[-1]["status_code"] == 400
    assert seq.state is SequencerState.IDLE


def test_zero_size_area_is_400(session):
    s, client, _seq = session
    _prepare(s, area={"start": {"x": 0, "y": 0}, "end": {"x": 0, "y": 800}})

    assert client.res[-1]["status_code"] == 400


def test_speed_above_the_robot_limit_is_refused(session):
    """낼 수 없는 속도는 분명히 거절한다(탭8 45 · 53행) — 상한과 단위를 함께 알린다."""
    s, client, _seq = session
    _start(s, scan={"pitch_left": 200, "pitch_right": 200, "speed_mm_s": 160, "speed_pct": 100, "overlap": 20})

    assert client.res[-1]["status_code"] == 400
    error = client.res[-1]["error"]
    assert error["max_speed_mm_s"] == 150 and "mm/s" in error["detail"]   # 로봇 태스크 탐촉자 상한(2026-12-15)


# ---- 스캔 속도 기준 = 홀더 중심 (if-0.15 · Q-58, 2026-12-08) ------------------------------
def test_holder_speed_max_follows_the_wall_radius():
    """플랜지 100 mm/s 일 때 바깥면 홀더 중심은 R / (R + 홀더 거리) 배 — 11/11 현장(지름 1066)."""
    assert holder_scan_speed_max(533.0, 245.0) == 68.5
    assert holder_scan_speed_max(845.0, 245.0) == 77.5
    # 평면(반지름 0) · 노그리퍼(거리 0)는 플랜지 속도 그대로
    assert holder_scan_speed_max(0.0, 245.0) == 100
    assert holder_scan_speed_max(845.0, 0.0) == 100
    # 30 % 요청이면 홀더 중심 약 20 mm/s — 현장 기록(19.98 ~ 20.21)과 같다
    assert 19.9 < holder_scan_speed_max(533.0, 245.0) * 0.30 < 20.7


def test_info_and_speed_use_the_holder_speed_max(session):
    s, client, _seq = session
    s.scan_speed_max = lambda: 68.5
    ratios = _ratios(s)
    s.publish_info()
    # 알리는 최고 = min(탐촉자 150, 플랜지 240 일 때 탐촉자 = 68.5 × 2.4 = 164.4) — 2026-12-15
    assert client.info[-1]["timings"]["scan_speed_max_mm_s"] == 150

    # mm/s 만 오면 홀더 중심 최고 속도를 100 % 로 바꾼다 — 34.25 / 68.5 = 50 %
    _prepare(s, scan={"pitch_left": 200, "pitch_right": 200, "overlap": 20, "speed_mm_s": 34.25})
    assert client.res[-1]["status_code"] == 202 and ratios == [50]


def test_speed_above_the_holder_speed_max_is_refused(session):
    s, client, _seq = session
    s.scan_speed_max = lambda: 68.5
    s.scan_speed_max = lambda *a, **k: 50.0           # 작은 지름 — 플랜지 240 일 때 탐촉자 120 mm/s
    _start(s, scan={"pitch_left": 200, "pitch_right": 200, "speed_mm_s": 130, "overlap": 20})

    assert client.res[-1]["status_code"] == 400
    assert client.res[-1]["error"]["max_speed_mm_s"] == 120


def test_job_id_with_a_start_time_is_echoed_as_is(session):
    """if-0.15: job_id 에 검사 시작 시각이 붙는다(Q-59) — 풀어 읽지 않고 그대로 되돌린다."""
    s, client, _seq = session
    job_id = "jb-A-01-t261206053005Z#2"
    _start(s, job_id=job_id)

    assert client.res[-1]["status_code"] == 202
    s.publish_status()
    assert client.status[-1]["job_id"] == job_id


# ---- 속도 두 칸 (if-0.11 탭8 73~79행 · 탭10 47~51 · 56번) --------------------------
def _ratios(s):
    ratios: list[int] = []
    s.speed_requested.connect(ratios.append)
    return ratios


def test_speed_mm_s_is_the_scan_and_speed_pct_the_overall_speed(session):
    """speed_mm_s = 스캔 속도(탐촉자 중심 mm/s → 307), speed_pct = 전체 속도(메인 화면 속도 막대) — 2026-12-15."""
    s, client, _seq = session
    ratios = _ratios(s)
    overall: list[int] = []
    s.global_speed_requested.connect(overall.append)

    _prepare(s, scan={"pitch_left": 200, "pitch_right": 200, "speed_mm_s": 40, "speed_pct": 70, "overlap": 20})

    assert client.res[-1]["status_code"] == 202 and ratios == [40] and overall == [70]


@pytest.mark.parametrize("scan, ratio, speed", [
    ({"speed_pct": 37.5}, None, 38),         # 전체 속도만 — 스캔 속도는 그대로, 막대는 반올림한 정수 %
    ({"speed_mm_s": 25}, 25, None),          # 스캔 속도만 — 100 mm/s(평면 · 노그리퍼) = 100 %
    ({"speed": 40}, 40, None),               # 0.10 브릿지의 옛 칸(mm/s)
    ({"speed_pct": 60, "speed": 10}, 10, 60),  # 옛 칸 mm/s 는 스캔, 비율은 전체 속도
    ({"speed_pct": 1}, None, 2),             # 전체 속도는 막대 최저 2 % 로
])
def test_one_speed_field_is_enough(session, scan, ratio, speed):
    s, client, _seq = session
    ratios = _ratios(s)
    overall: list[int] = []
    s.global_speed_requested.connect(overall.append)

    _prepare(s, scan={"pitch_left": 200, "pitch_right": 200, "overlap": 20, **scan})

    assert client.res[-1]["status_code"] == 202
    assert ratios == ([] if ratio is None else [ratio]) and overall == ([] if speed is None else [speed])


@pytest.mark.parametrize("scan", [
    {},                                                  # 속도 없음
    {"speed_pct": None}, {"speed_pct": ""}, {"speed_pct": 0}, {"speed_pct": -5},
    {"speed_pct": 120}, {"speed_pct": True},
    {"speed_mm_s": None}, {"speed_mm_s": "40"}, {"speed_mm_s": 0},
    {"speed_pct": 40, "speed_mm_s": 0},                  # 다른 칸이 멀쩡해도 잘못된 값은 400
    {"speed_mm_s": 1},                                   # 장비 최저(2 %) 보다 느리다
])
def test_missing_or_bad_speed_is_400(session, scan):
    s, client, _seq = session
    starts: list = []
    s.job_requested.connect(starts.append)

    _start(s, scan={"pitch_left": 200, "pitch_right": 200, "overlap": 20, **scan})

    assert client.res[-1]["status_code"] == 400
    assert client.res[-1]["error"]["code"] == "E6001"
    assert starts == []


# ---- 홀더 장착 채널 수 (if-0.11 탭5 160행 · 탭10 57~59번) ------------------------------
def test_holder_channel_count_is_passed_on_not_used_for_motion(session):
    s, client, _seq = session
    holders: list[int] = []
    s.holder_reported.connect(holders.append)

    _start(s, holder={"channel_count": 17})          # 5 · 8 로 막지 않는다

    assert client.res[-1]["status_code"] == 202 and holders == [17]


def test_request_without_holder_is_accepted(session):
    """holder 가 통째로 없는 옛 요청은 받는다 — 개수를 짐작하지 않는다."""
    s, client, _seq = session
    holders: list[int] = []
    s.holder_reported.connect(holders.append)

    _start(s)

    assert client.res[-1]["status_code"] == 202 and holders == []


@pytest.mark.parametrize("holder", [
    None, [], {}, {"channel_count": None}, {"channel_count": True},
    {"channel_count": "8"}, {"channel_count": 2.5}, {"channel_count": 0}, {"channel_count": -8},
])
def test_bad_holder_is_400(session, holder):
    s, client, _seq = session

    _start(s, holder=holder)

    assert client.res[-1]["status_code"] == 400
    assert client.res[-1]["error"]["code"] == "E6001"


def test_unknown_fields_are_ignored(session):
    s, client, _seq = session
    _prepare(s, extra_field={"anything": 1})

    assert client.res[-1]["status_code"] == 202


# ---- 같은 req_id (탭2 22행) -----------------------------------------------------
def test_same_req_id_is_not_run_twice(session):
    s, client, _seq = session
    jobs: list = []
    s.job_requested.connect(jobs.append)
    _start(s, req_id="dup")
    _start(s, req_id="dup")

    assert len(jobs) == 1
    assert _codes(client, "start") == [202, 202]


def _calibrate(s, req_id="cal-001", diameter=1690):
    s.handle_request(*_req("calibrate", req_id=req_id, diameter=diameter, height=6000))


def test_same_req_id_after_the_work_ended_runs_again(session, monkeypatch):
    """작업 정지 뒤 같은 req_id 로 다시 보낸 calibrate 는 새 요청이다(실기 2026-10-02).

    재전송 판정은 받은 지 얼마 안 됐거나(30초) 그 일이 아직 돌 때뿐이다.
    """
    s, client, _seq = session
    asked: list = []
    s.calibration_requested.connect(lambda g: asked.append(g["diameter"]))
    _calibrate(s)
    s.finish_calibration(True, 0.0, total_length_mm=5309)
    s.handle_request(*_req("abort", req_id="ab-001"))

    monkeypatch.setattr(type(s), "RETRANSMIT_WINDOW_S", 0.0)
    _calibrate(s)

    assert asked == [1690.0, 1690.0]
    assert _codes(client, "calibrate") == [202, 202]


def test_same_req_id_with_new_content_is_a_new_request(session):
    """값이 바뀌었으면 재전송이 아니다 — 다시 따진다(돌고 있으면 409)."""
    s, client, _seq = session
    asked: list = []
    s.calibration_requested.connect(lambda g: asked.append(g["diameter"]))
    _calibrate(s)
    _calibrate(s, diameter=1700)          # 앞 캘리브레이션이 아직 돈다

    assert asked == [1690.0]
    assert _codes(client, "calibrate") == [202, 409]

    s.finish_calibration(True, 0.0)
    _calibrate(s, diameter=1700)
    assert asked == [1690.0, 1700.0]


def test_a_refused_request_is_judged_again_when_resent(session):
    """캘리브레이션 전에 409 E6104 를 받은 prepare 를 캘리브레이션 뒤 그대로 다시 보내면 받는다."""
    s, client, _seq = session
    s._calibrated = False
    _prepare(s, req_id="prep-001")
    s._calibrated = True
    _prepare(s, req_id="prep-001")

    assert _codes(client, "prepare") == [409, 202]


def test_retransmission_while_the_work_runs_is_not_run_again(session, monkeypatch):
    """돌고 있는 일의 재전송은 시간이 지나도 다시 실행하지 않는다."""
    s, client, _seq = session
    asked: list = []
    s.calibration_requested.connect(lambda g: asked.append(g["diameter"]))
    _calibrate(s)
    monkeypatch.setattr(type(s), "RETRANSMIT_WINDOW_S", 0.0)
    _calibrate(s)

    assert asked == [1690.0]
    assert _codes(client, "calibrate") == [202, 202]


# ---- calibrate (탭3 ②) --------------------------------------------------------
def test_calibrate_accepts_then_completes(session):
    s, client, _seq = session
    s._calibrated = False
    asked: list[tuple] = []
    s.calibration_requested.connect(lambda g: asked.append((g["diameter"], g["height"])))
    s.handle_request(*_req("calibrate", diameter=2500, height=6000))

    assert client.res[0]["status_code"] == 202
    assert asked == [(2500.0, 6000.0)]
    assert client.events == []
    assert s.activity_state() == "calibrating"

    s.finish_calibration(True, 0.42, "잰 벽 반지름 1250.4 mm")

    name, evt = client.events[0]
    assert (name, evt["action"]) == ("complete", "calibrate")
    assert evt["origin"] == {"x": 0, "y": 0}
    assert evt["calibration_error_mm"] == 0.42
    # 총 둘레는 차량 자료가 올 때까지 싣지 않는다(선택 칸).
    assert "total_length_mm" not in evt
    s.handle_request(*_req("query", req_id="q2"))
    assert client.res[-1]["calibrated"] is True


def test_calibrate_carries_the_total_length_when_the_vehicle_gives_it(session):
    s, client, _seq = session
    s.total_length_mm = lambda: 7853.98
    s.handle_request(*_req("calibrate", diameter=2500, height=6000))
    s.finish_calibration(True, 0.3)

    assert client.events[-1][1]["total_length_mm"] == 7854


def test_calibrate_needs_the_target_size(session):
    s, client, _seq = session
    s.handle_request(*_req("calibrate", height=6000))

    assert client.res[-1]["status_code"] == 400


def test_failed_calibration_still_publishes_complete(session):
    s, client, _seq = session
    s.handle_request(*_req("calibrate", diameter=2500, height=6000))
    s.finish_calibration(False, 0.0, "벽 접촉이 2번뿐입니다")

    name, evt = client.events[-1]
    assert (name, evt["action"], evt["status_code"]) == ("complete", "calibrate", 500)
    s.handle_request(*_req("query", req_id="q3"))
    assert client.res[-1]["calibrated"] is False


def test_calibrate_is_refused_while_the_robot_works(session):
    s, client, _seq = session
    s.robot_busy = lambda: True
    s.handle_request(*_req("calibrate", diameter=2500, height=6000))

    assert client.res[-1]["status_code"] == 409


def test_pause_during_calibration_stops_the_lap_and_resume_continues_it(session):
    """캘리브레이션(차량 한 바퀴) 중에도 pause 를 받는다 — 그때도 차량이 움직인다."""
    s, client, _seq = session
    stops: list[int] = []
    resumes: list[int] = []
    s.calibration_stop_requested.connect(lambda: stops.append(1))
    s.calibration_resume_requested.connect(lambda: resumes.append(1))
    s.handle_request(*_req("calibrate", req_id="c1", diameter=2500, height=6000))

    s.handle_request(*_req("pause", req_id="pz"))
    assert client.res[-1]["status_code"] == 200
    assert stops == [1] and s.activity_state() == "paused"
    s.handle_request(*_req("query", req_id="q1"))
    assert client.res[-1]["resumable"] is True

    s.handle_request(*_req("resume", req_id="rz"))
    assert client.res[-1]["status_code"] == 202
    assert resumes == [1]
    assert s.activity_state() == "calibrating"
    # 완료는 처음 calibrate 의 번호로 나간다.
    s.finish_calibration(True, 0.2, total_length_mm=7853.9)
    evt = client.events[-1][1]
    assert evt["req_id"] == "c1" and evt["total_length_mm"] == 7854

def test_losing_the_frame_raises_calibration_lost(session):
    """좌표계가 무효가 되는 순간 E1003 을 낸다 — query 를 기다리지 않는다."""
    s, client, _seq = session
    s.invalidate_calibration("충전 복귀")

    err = client.errors[-1]
    assert (err["code"], err["level"], err["recovery"], err["cleared"]) == (
        "E1003", "stop", "reset_required", False)
    s.handle_request(*_req("reset", req_id="rs"))
    # 장애는 풀려도 좌표계는 다시 잡아야 한다.
    _prepare(s, req_id="p9")
    assert (client.res[-1]["status_code"], client.res[-1]["error"]["code"]) == (409, "E6104")


# ---- prepare · start (탭3 ③④) -------------------------------------------------
# prepare 는 작업 값만 확인해 두고 바로 evt/ready, start 가 차량 이동 → 아웃트리거
# 고정 → 리프트 → 로봇을 한 번에 한다(2026-10-14).
def test_prepare_only_checks_the_values_then_reports_ready(session):
    """prepare 는 아무것도 움직이지 않는다 — 값을 확인해 두고 바로 준비 완료."""
    s, client, _seq = session
    jobs: list = []
    s.job_requested.connect(lambda plan, prepare_only: jobs.append(plan))
    _prepare(s)

    assert client.res[-1]["status_code"] == 202
    assert jobs == [], "prepare 에서 차량·리프트를 움직였다"
    name, evt = client.events[-1]
    assert (name, evt["req_id"], evt["action"], evt["job_id"]) == (
        "ready", "p1", "prepare", "jb1")
    assert s.activity_state() == "ready"
    assert client.status[-1]["activity"] == "ready"


def test_ready_is_sent_once_per_prepare(session):
    """같은 prepare 가 다시 와도(재전송) ready 는 한 번만."""
    s, client, _seq = session
    _prepare(s)
    _prepare(s)

    assert len([e for e in client.events if e[0] == "ready"]) == 1


def test_start_for_the_prepared_job_runs_the_whole_sequence(session, qtbot):
    """준비된 구간의 start → 차량부터 로봇까지 한 번에 → 시작점에 붙으면 잠시 뒤 스캔."""
    s, client, seq = session
    jobs: list = []
    gates: list[int] = []
    s.job_requested.connect(lambda plan, prepare_only: jobs.append((plan, prepare_only)))
    s.scan_go_requested.connect(lambda: gates.append(1))
    _prepare(s)

    _start(s)

    assert client.res[-1]["status_code"] == 202
    assert len(jobs) == 1 and jobs[0][1] is False, "start 가 차량부터 돌리지 않았다"
    assert jobs[0][0].cell_width == 600
    assert s.job_id == "jb1"
    # 3점 측정을 마치고 시작점에 붙었다 — 물이 나올 틈을 두고 대기를 푼다.
    seq._set_state(SequencerState.SCANNING)
    s.notify_at_origin()
    assert gates == []
    qtbot.waitUntil(lambda: gates == [1], timeout=4000)

    s.on_job_complete()
    name, evt = client.events[-1]
    assert (name, evt["req_id"], evt["action"], evt["job_id"]) == (
        "complete", "s1", "start", "jb1")
    assert "scanned_distance_mm" in evt and "scanned_distance" not in evt
    assert "battery" not in evt
    assert s._prepared is False and s.job_id == "jb1"


def test_abort_before_the_contact_lead_keeps_the_robot_at_the_start(session, qtbot):
    """붙은 뒤 적심 전에 abort 가 오면 대기를 풀지 않는다."""
    s, _client, seq = session
    gates: list[int] = []
    s.scan_go_requested.connect(lambda: gates.append(1))
    _start(s)
    s.notify_at_origin()
    s.handle_request(*_req("abort", req_id="ab"))

    qtbot.wait(2500)
    assert gates == []

def test_start_for_another_job_drops_the_prepared_one(session):
    """앞 구역 완료를 못 받은 채 다음 구역이 오면 준비를 버리고 새로 돈다."""
    s, client, _seq = session
    drops: list[int] = []
    jobs: list = []
    s.job_dropped.connect(lambda: drops.append(1))
    s.job_requested.connect(lambda plan, prepare_only: jobs.append((plan, prepare_only)))
    _prepare(s)

    _start(s, req_id="s2", job_id="jb2",
           area={"start": {"x": 580, "y": 0}, "end": {"x": 1180, "y": 800}})

    assert client.res[-1]["status_code"] == 202
    assert drops == [1]
    assert jobs[-1][0].origin_x == 580 and jobs[-1][1] is False
    assert s.job_id == "jb2"

def test_start_without_prepare_goes_all_the_way(session, qtbot):
    """prepare 없이 온 start 는 차량 정렬부터 스캔까지 한 번에 간다."""
    s, client, _seq = session
    jobs: list[bool] = []
    gates: list[int] = []
    s.job_requested.connect(lambda plan, prepare_only: jobs.append(prepare_only))
    s.scan_go_requested.connect(lambda: gates.append(1))
    _start(s)
    assert jobs == [False]

    s.notify_at_origin()

    qtbot.waitUntil(lambda: gates == [1], timeout=4000)
    assert not [e for e in client.events if e[0] == "ready"]

def test_prepare_is_refused_while_a_section_is_running(session):
    s, client, seq = session
    _start(s, req_id="s1")
    seq._set_state(SequencerState.SCANNING)
    _prepare(s, req_id="p2", job_id="jb2")

    assert (client.res[-1]["status_code"], client.res[-1]["error"]["code"]) == (409, "E6101")


def test_prepare_in_ready_replaces_the_prepared_job(session):
    """ready 에서 새 prepare 가 오면 준비를 버리고 새로(탭9)."""
    s, client, seq = session
    drops: list[int] = []
    s.job_dropped.connect(lambda: drops.append(1))
    s.job_dropped.connect(lambda: seq._set_state(SequencerState.STOPPED))
    _prepare(s, req_id="p1")

    _prepare(s, req_id="p2", job_id="jb2")

    assert _codes(client, "prepare") == [202, 202]
    assert drops == [1]
    assert s.activity_state() == "ready" and s.job_id == "jb2"

def test_prepare_and_start_need_calibration(session):
    s, client, _seq = session
    s._calibrated = False
    _prepare(s)
    _start(s)

    assert _codes(client, "prepare") == [409]
    assert _codes(client, "start") == [409]
    assert {r["error"]["code"] for r in client.res} == {"E6104"}


def test_area_origin_and_overlap_make_the_grid_position(session):
    """scan.pitch 는 구역끼리의 겹침이다 — 차량·리프트 간격에 들어간다."""
    s, _client, _seq = session
    jobs: list = []
    s.job_requested.connect(jobs.append)
    _start(s, area={"start": {"x": 1160, "y": 780}, "end": {"x": 1760, "y": 1580}},
           scan={"pitch_left": 200, "pitch_right": 200, "speed": 100, "overlap": 20})

    plan = jobs[0]
    assert (plan.origin_x, plan.origin_y) == (1160, 780)
    assert (plan.cell_width, plan.cell_height) == (600, 800)
    assert (plan.pitch_x, plan.pitch_y) == (20, 20)
    assert plan.scan_overlap == 0
    # (600-20) 간격으로 두 칸 옆, (800-20) 간격으로 한 칸 위 → 3B
    assert s._cell_label() == "3B"


def test_old_plan_block_is_ignored(session):
    """plan 대신 area 를 쓴다 — 예전 판의 plan.cell_width 가 와도 area 가 이긴다."""
    s, _client, _seq = session
    jobs: list = []
    s.job_requested.connect(jobs.append)
    _start(s, plan={"cell_width": 999, "cell_height": 999, "columns": 12})

    assert (jobs[0].cell_width, jobs[0].cell_height) == (600, 800)
    assert (jobs[0].column_count, jobs[0].row_count) == (1, 1)


# ---- 진행률 · 위치 (탭2 9행 + 3S 확장) --------------------------------------------
def test_progress_is_an_integer_that_never_goes_back(session):
    s, client, seq = session
    values = iter([30.9, 20, 55])
    s.position_state = lambda: {"progress": next(values), "arc_mm": 100.0, "row_mm": 40.0}
    s.motion_state = lambda: {"moved": 1160.0, "lift_height": 780.0}
    _start(s)
    seq._set_state(SequencerState.SCANNING)
    for _ in range(3):
        s._publish_progress()

    assert [p["progress"] for p in client.progress] == [30, 30, 55]
    assert all(isinstance(p["progress"], int) for p in client.progress)


def test_progress_and_complete_carry_where_the_robot_is(session):
    """좌표만으로는 모자라다 — 구역 이름·차량·리프트·로봇 위치를 같이 싣는다."""
    s, client, seq = session
    s.position_state = lambda: {"progress": 50, "arc_mm": 123.4, "row_mm": 40.0,
                                "scanned_mm": 3600.0}
    s.motion_state = lambda: {"moved": 580.0, "lift_height": 0.0}
    _start(s, area={"start": {"x": 580, "y": 0}, "end": {"x": 1180, "y": 800}})
    seq._set_state(SequencerState.SCANNING)
    s._publish_progress()

    p = client.progress[-1]
    assert p["pos"] == {"x": 703, "y": 40}
    assert p["location"] == {"cell": "2A", "vehicle_mm": 580, "lift_mm": 0,
                             "robot": {"x": 123, "y": 40}}
    assert p["activity"] == "running" and p["job_id"] == "jb1"

    s.on_job_complete()
    evt = client.events[-1][1]
    assert evt["pos"] == {"x": 703, "y": 40}
    assert evt["location"]["cell"] == "2A"
    assert evt["scanned_distance_mm"] == 3600


def test_no_progress_outside_an_erut_section(session):
    s, client, _seq = session
    s._publish_progress()

    assert client.progress == []


# ---- evt/status · evt/info · evt/contact ----------------------------------------
def test_status_keeps_state_and_activity_apart(session):
    """state 는 유언이 쓰는 칸이라 online/offline 만 — 활동은 activity 로."""
    s, client, _seq = session
    s.publish_status()

    st = client.status[-1]
    assert st["state"] == "online"
    assert st["activity"] == "idle"
    assert st["calibrated"] is True
    assert "battery" not in st


def test_status_goes_out_at_once_when_activity_changes(session):
    s, client, _seq = session
    s.publish_status()
    before = len(client.status)
    _prepare(s)

    assert len(client.status) == before + 1
    assert client.status[-1]["activity"] == "ready"
    assert client.status[-1]["job_id"] == "jb1"


def test_status_is_not_repeated_when_nothing_changed(session):
    s, client, _seq = session
    s.publish_status()
    before = len(client.status)
    s.refresh_status()
    s.handle_request(*_req("query"))

    assert len(client.status) == before


# ---- 이동 안전 자세 (if-0.5 evt/home) --------------------------------------------
def test_home_goes_out_only_when_it_changes(session):
    """evt/home 은 붙을 때 + 바뀔 때만 — 주기 재전송이 없다(탭2 14행)."""
    s, client, _seq = session
    at_home = {"v": True}
    s.at_home = lambda: at_home["v"]
    s.publish_home()
    s.refresh_status()
    s.refresh_status()
    at_home["v"] = False
    s.refresh_status()
    at_home["v"] = True
    s.refresh_status()

    assert client.home == ["home", "deployed", "home"]


def test_unknown_home_flag_is_deployed(session):
    """모르면 위험한 쪽 — 홈 플래그를 아직 못 받았으면 deployed(탭5 130행)."""
    s, client, _seq = session
    s.at_home = lambda: None
    s.publish_home()

    assert client.home == ["deployed"]


def test_query_carries_home(session):
    """ERUT 는 이동 명령 직전에 query 의 home 으로 판단한다."""
    s, client, _seq = session
    s.at_home = lambda: True
    s.handle_request(*_req("query", req_id="q1"))
    assert client.res[-1]["home"] == "home"

    s.at_home = lambda: False
    s.handle_request(*_req("query", req_id="q2"))
    assert client.res[-1]["home"] == "deployed"


def test_status_no_longer_carries_at_home(session):
    """홈 자세는 evt/home 으로 옮겼다 — evt/status 에 같은 뜻을 두 번 싣지 않는다."""
    s, client, _seq = session
    s.at_home = lambda: True
    s.publish_status()

    assert "at_home" not in client.status[-1]


def test_info_introduces_the_device(session):
    s, client, _seq = session
    s.publish_info()

    info = client.info[-1]
    assert info["interface_version"] == INTERFACE_VERSION == "0.20"
    assert info["vendor"] == "3S" and info["device_type"] == "articulated_arm"
    # 받는 모재 모양(if-0.13 필수) — 없으면 브릿지가 [시작]을 막는다.
    assert info["shapes"] == ["cylinder", "curved_plate"]
    assert "probe_contact" in info["capabilities"]
    assert "mark_positioning" in info["capabilities"]
    assert "home" in info["capabilities"]
    assert "motion_direction" in info["capabilities"]
    # 100 % 일 때의 스캔 속도(mm/s) — 노트북이 speed_pct 를 계산하는 기준(탭8 53행).
    assert info["timings"]["scan_speed_max_mm_s"] == 150     # 탐촉자 상한(평면 · 노그리퍼면 플랜지 240 보다 작다)
    # 마커는 ERUT 것이고 배터리 자료는 아직 없다.
    assert "marking" not in CAPABILITIES
    assert "battery" not in CAPABILITIES and "charging" not in CAPABILITIES


def test_contact_goes_out_on_change_with_the_job_id(session):
    s, client, _seq = session
    _start(s)
    s.set_contact(False)
    s.set_contact(True)
    s.set_contact(True)
    s.set_contact(False)

    assert client.contact == [
        {"state": "detached", "job_id": "jb1"},
        {"state": "attached", "job_id": "jb1"},
        {"state": "detached", "job_id": "jb1"},
    ]
    # 2초마다 다시 보낸다.
    s._publish_contact()
    assert client.contact[-1] == {"state": "detached", "job_id": "jb1"}


def test_contact_carries_the_job_id_only_after_start(session):
    """if-0.13 A1 — job_id 는 그 구역의 req/start 를 받은 뒤에만. prepare 만 받은 때는 뺀다."""
    s, client, _seq = session
    _prepare(s, req_id="p1", job_id="jb1")
    s.set_contact(True)
    assert client.contact[-1] == {"state": "attached"}
    _start(s, req_id="s1", job_id="jb1")
    s._publish_contact()
    assert client.contact[-1] == {"state": "attached", "job_id": "jb1"}


def test_a_new_job_republishes_contact_even_if_unchanged(session):
    """retain 이라 앞 구역 것이 남는다 — 새 구역이면 새 job_id 로 다시 낸다."""
    s, client, _seq = session
    _start(s, req_id="s1", job_id="jb1")
    s.set_contact(False)
    s.handle_request(*_req("abort", req_id="ab"))
    _start(s, req_id="s2", job_id="jb2")
    s.set_contact(False)

    assert client.contact[-1] == {"state": "detached", "job_id": "jb2"}


# ---- pause · resume · abort -----------------------------------------------------
def test_stop_commands_are_always_accepted(session):
    """pause·abort·reset·query 는 바빠도 받는다 — 409 를 쓰지 않는다."""
    s, client, _seq = session
    _prepare(s)
    for action in ("pause", "reset", "query", "abort"):
        s.handle_request(*_req(action, req_id=f"{action}-x"))
    codes = [r["status_code"] for r in client.res if r["action"] != "prepare"]

    assert all(200 <= c < 300 for c in codes), codes


def test_pause_and_resume_of_a_running_section(session):
    s, client, seq = session
    s.pause_requested.connect(seq.pause)
    s.resume_requested.connect(seq.resume)
    _start(s)
    seq._plan = seq.plan or s._plan
    seq._set_state(SequencerState.SCANNING)

    s.handle_request(*_req("pause", req_id="pz"))
    assert s.activity_state() == "paused"
    s.handle_request(*_req("query", req_id="q"))
    assert client.res[-1]["resumable"] is True

    s.handle_request(*_req("resume", req_id="rz"))
    assert client.res[-1]["status_code"] == 202
    # 완료는 처음 start 의 req_id 로(resume 의 번호가 아니라).
    s.on_job_complete()
    assert client.events[-1][1]["req_id"] == "s1"


def _paused_section(s, seq):
    s.pause_requested.connect(seq.pause)
    s.resume_requested.connect(seq.resume)
    _start(s)
    seq._plan = seq.plan or s._plan
    seq._set_state(SequencerState.SCANNING)
    s.handle_request(*_req("pause", req_id="pz"))


def test_paused_is_reported_only_after_the_equipment_stopped(session):
    """if-0.6: 감속하는 동안은 아직 running — 선 뒤에야 paused."""
    s, client, seq = session
    settled = {"v": False}
    s.pause_settled = lambda: settled["v"]
    _paused_section(s, seq)

    assert s.activity_state() == "running"
    s.handle_request(*_req("query", req_id="q1"))
    assert client.res[-1]["resumable"] is False
    s.handle_request(*_req("resume", req_id="r1"))
    assert client.res[-1]["status_code"] == 409, "아직 서는 중이면 running 과 같다(탭9)"

    settled["v"] = True
    assert s.activity_state() == "paused"
    s.handle_request(*_req("query", req_id="q2"))
    assert client.res[-1]["resumable"] is True


def test_resume_after_losing_the_spot_is_412(session):
    """밀렸거나 태스크가 중지됐으면 resumable=false, resume 은 412 NOT_RESUMABLE."""
    s, client, seq = session
    resumed: list[int] = []
    s.pause_holds_position = lambda: False
    _paused_section(s, seq)
    s.resume_requested.connect(lambda: resumed.append(1))

    s.handle_request(*_req("query", req_id="q"))
    assert client.res[-1]["resumable"] is False
    s.handle_request(*_req("resume", req_id="r"))
    assert (client.res[-1]["status_code"], client.res[-1]["error"]["code"]) == (409, "E6102")
    assert resumed == []
    assert s.activity_state() == "paused"


def test_calibration_pause_reports_calibrating_until_the_vehicle_stops(session):
    s, _client, _seq = session
    settled = {"v": False}
    s.pause_settled = lambda: settled["v"]
    s.handle_request(*_req("calibrate", req_id="c1", diameter=1690, height=6000))
    s.handle_request(*_req("pause", req_id="pz"))

    assert s.activity_state() == "calibrating"
    settled["v"] = True
    assert s.activity_state() == "paused"


def test_resume_with_nothing_paused_is_409(session):
    s, client, _seq = session
    s.handle_request(*_req("resume"))

    assert client.res[-1]["status_code"] == 409


def test_abort_without_job_id_stops_whatever_is_running(session):
    s, client, _seq = session
    aborted: list[int] = []
    s.abort_requested.connect(lambda: aborted.append(1))
    s.handle_request(*_req("calibrate", req_id="c1", diameter=2500, height=6000))

    s.handle_request(*_req("abort", req_id="ab"))

    assert client.res[-1]["status_code"] == 200
    assert aborted == [1]
    assert s.activity_state() == "idle"
    # abort 된 일은 완료를 내지 않는다.
    assert client.events == []


def test_bridge_offline_pauses_the_section(session):
    s, _client, seq = session
    s.pause_requested.connect(seq.pause)
    _prepare(s)
    seq._set_state(SequencerState.SCANNING)

    s._on_erut_online(False)

    assert seq.state is SequencerState.PAUSED


# ---- 장애 (탭2 10행 · 탭4 B-2 · D-2) ---------------------------------------------
def test_error_is_published_with_cleared_false(session):
    s, client, _seq = session
    s.raise_error({"code": "E2001", "name": "DRIVE_ERROR",
                   "level": "warning", "recovery": "auto"})

    err = client.errors[-1]
    assert err["code"] == "E2001" and err["cleared"] is False


def test_clearing_uses_the_same_code_with_cleared_true(session):
    """code 끝에 -CLEAR 를 붙이지 않는다. level·recovery 는 발생 때 그대로."""
    s, client, _seq = session
    s.raise_error({"code": "E2001", "name": "DRIVE_ERROR",
                   "level": "stop", "recovery": "manual"})
    s.raise_error({"code": "E2001", "name": "DRIVE_ERROR", "cleared": True})

    err = client.errors[-1]
    assert (err["code"], err["cleared"], err["level"], err["recovery"]) == (
        "E2001", True, "stop", "manual")
    assert s.error_codes() == []


def test_legacy_clear_suffix_is_read_as_a_clear(session):
    s, client, _seq = session
    s.raise_error({"code": "E1002", "name": "E_STOP", "level": "estop",
                   "recovery": "reset_required"})
    s.raise_error({"code": "E1002-CLEAR", "message": "E_STOP_CLEARED"})

    assert client.errors[-1]["code"] == "E1002"
    assert client.errors[-1]["cleared"] is True


def test_warning_does_not_stop_the_work(session):
    s, client, _seq = session
    stops: list[int] = []
    s.robot_stop_requested.connect(lambda: stops.append(1))
    _prepare(s)
    s.raise_error({"code": "E9502", "name": "COUPLANT_LOW",
                   "level": "warning", "recovery": "auto"})

    assert stops == []
    assert s.activity_state() == "ready"


def test_stop_level_fault_fails_the_section_with_5xx(session):
    """장애로 하던 일이 실패하면 evt/error 와 따로 evt/complete 에 5xx(탭4 B-2)."""
    s, client, seq = session
    drops: list[int] = []
    stops: list[int] = []
    s.job_dropped.connect(lambda: drops.append(1))
    s.robot_stop_requested.connect(lambda: stops.append(1))
    _start(s)
    seq._set_state(SequencerState.SCANNING)

    s.raise_error({"code": "E2001", "name": "DRIVE_ERROR",
                   "level": "stop", "recovery": "manual"})

    assert client.errors[-1]["job_id"] == "jb1"
    name, evt = client.events[-1]
    assert (name, evt["action"], evt["status_code"], evt["job_id"]) == (
        "complete", "start", 500, "jb1")
    # 장애로 끝난 완료의 까닭은 그 장애의 번호 · 이름이다(if-0.9 Q-28 ②).
    assert evt["error"] == {"code": "E2001", "name": "DRIVE_ERROR"}
    assert stops and drops
    assert s.activity_state() == "error"
    s.handle_request(*_req("query", req_id="q"))
    assert client.res[-1]["resumable"] is False


def test_estop_ends_the_section_and_reset_returns_to_idle(session):
    """if-0.4: 비상정지 때 하던 구간은 끝난 것으로 보고 이어 가지 않는다."""
    s, client, _seq = session
    _start(s)
    s.raise_error({"code": "E1002", "name": "E_STOP", "level": "estop",
                   "recovery": "reset_required"})
    assert s.activity_state() == "estop"
    # 하던 구역은 실패로 끝낸다 — 까닭은 비상정지다.
    name, evt = client.events[-1]
    assert (name, evt["action"], evt["status_code"]) == ("complete", "start", 500)
    assert evt["error"]["code"] == "E1002"

    _prepare(s, req_id="p2")
    assert (client.res[-1]["status_code"], client.res[-1]["error"]["code"]) == (409, "E6103")

    s.handle_request(*_req("reset", req_id="rs"))
    assert client.res[-1]["status_code"] == 202
    assert client.errors[-1]["cleared"] is True
    assert s.activity_state() == "idle"


def test_reset_without_faults_is_200_and_does_nothing(session):
    s, client, _seq = session
    s.handle_request(*_req("reset"))

    assert client.res[-1]["status_code"] == 200
    assert client.errors == []


def test_operator_clear_tells_erut(session):
    """작업자가 화면에서 풀어도 cleared=true 를 낸다 — 조치 끝은 장치가 알린다."""
    s, client, _seq = session
    s.raise_error({"code": "E2001", "name": "DRIVE_ERROR",
                   "level": "warning", "recovery": "manual"})
    assert s.clear_error("E2001") is True

    assert client.errors[-1]["cleared"] is True
    assert s.clear_error("E2001") is False


# ---- 마킹 (마커는 ERUT 것 — mark_positioning) ------------------------------------
def test_mark_hands_the_points_over(session):
    s, client, _seq = session
    points: list = []
    s.mark_requested.connect(points.append)
    s.handle_request(*_req("mark", method="paint", marker="erut",
                           points=[{"id": "p1", "x": 350, "y": 1200}]))

    assert client.res[-1]["status_code"] == 202
    assert points == [[{"id": "p1", "x": 350.0, "y": 1200.0}]]
    # if-0.8: 마킹 중은 running 이 아니라 marking(구역 검사로 잘못 읽지 않게).
    assert s.activity_state() == "marking"


def test_mark_point_handshake(session):
    """자리에 붙으면 mark_ready, ERUT 가 찍고 mark_next 를 보내면 다음 점."""
    s, client, _seq = session
    nexts: list[tuple] = []
    s.mark_next_requested.connect(lambda pid, ok: nexts.append((pid, ok)))
    s.mark_waiting_point = lambda: "p1"
    s.handle_request(*_req("mark", req_id="m1", marker="erut",
                           points=[{"id": "p1", "x": 350, "y": 1200}]))

    s.mark_point_ready("p1")
    name, evt = client.events[-1]
    assert (name, evt["req_id"], evt["action"], evt["point_id"]) == ("mark_ready", "m1", "mark", "p1")

    s.handle_request("mark_next", {"req_id": "m1", "point_id": "p1", "marked": True})
    assert client.res[-1]["status_code"] == 200
    assert nexts == [("p1", True)]
    # 다시 보내도(같은 번호·같은 점) 두 번 움직이지 않는다.
    s.handle_request("mark_next", {"req_id": "m1", "point_id": "p1", "marked": True})
    assert nexts == [("p1", True)]


def test_mark_next_for_another_job_is_refused(session):
    s, client, _seq = session
    s.handle_request("mark_next", {"req_id": "zz", "point_id": "p1"})

    # 기다리는 점이 아니다 — 400 E6004 WRONG_POINT (if-0.9, 예전 409 NOT_AT_POINT).
    assert (client.res[-1]["status_code"], client.res[-1]["error"]["code"]) == (400, "E6004")


def test_mark_complete_is_200_even_with_some_failures(session):
    """일부가 실패해도 완료는 200 — 전부 실패했을 때만 5xx(탭3 19번)."""
    s, client, _seq = session
    s.handle_request(*_req("mark", req_id="m1", marker="erut", points=[
        {"id": "p1", "x": 1, "y": 1}, {"id": "p2", "x": 2, "y": 2}]))
    s.finish_mark(["p1"], ["p2"])

    evt = client.events[-1][1]
    assert (evt["status_code"], evt["marked"], evt["failed"]) == (200, ["p1"], ["p2"])

    s.handle_request(*_req("mark", req_id="m2", marker="erut",
                           points=[{"id": "p3", "x": 3, "y": 3}]))
    s.finish_mark([], ["p3"])
    assert client.events[-1][1]["status_code"] == 500


def test_mark_with_the_device_marker_is_not_implemented(session):
    s, client, _seq = session
    s.handle_request(*_req("mark", marker="device",
                           points=[{"id": "p1", "x": 1, "y": 1}]))

    assert client.res[-1]["status_code"] == 501


def test_mark_with_broken_points_is_400(session):
    s, client, _seq = session
    s.handle_request(*_req("mark", points=[{"id": "p1", "x": "far"}]))

    assert client.res[-1]["status_code"] == 400


def test_pause_during_marking_holds_in_place_and_resume_continues(session):
    """if-0.7 마킹 ② ⑥: 일시정지는 그 자리에 — 접지도, 완료를 내지도 않는다."""
    s, client, _seq = session
    stops: list[int] = []
    pauses: list[int] = []
    resumes: list[int] = []
    s.mark_stop_requested.connect(lambda: stops.append(1))
    s.mark_pause_requested.connect(lambda: pauses.append(1))
    s.mark_resume_requested.connect(lambda: resumes.append(1))
    s.mark_waiting_point = lambda: "p1"
    s.handle_request(*_req("mark", req_id="m1", marker="erut",
                           points=[{"id": "p1", "x": 1, "y": 1}]))

    s.handle_request(*_req("pause", req_id="pz"))
    assert (stops, pauses) == ([], [1])
    assert s.activity_state() == "paused"
    # 멈춘 동안의 mark_next 는 받지 않는다(재개해 mark_ready 를 다시 낸 뒤에).
    s.handle_request("mark_next", {"req_id": "m1", "point_id": "p1", "marked": True})
    assert client.res[-1]["status_code"] == 409

    s.handle_request(*_req("resume", req_id="rz"))
    assert client.res[-1]["status_code"] == 202
    assert resumes == [1]
    assert not [e for e in client.events if e[0] == "complete"]


def test_mark_without_marker_is_the_device_marker_and_not_implemented(session):
    """if-0.7 ①: marker 가 없으면 device — 3S 는 마커가 ERUT 것이라 501."""
    s, client, _seq = session
    s.handle_request(*_req("mark", points=[{"id": "p1", "x": 1, "y": 1}]))

    assert client.res[-1]["status_code"] == 501


def test_mark_next_for_a_point_not_waiting_is_400(session):
    """if-0.7 ④: 기다리는 점이 아닌 point_id 는 400 — 그 자리에 그대로 선다."""
    s, client, _seq = session
    nexts: list = []
    s.mark_next_requested.connect(lambda pid, ok: nexts.append(pid))
    s.mark_waiting_point = lambda: "p1"
    s.handle_request(*_req("mark", req_id="m1", marker="erut", points=[
        {"id": "p1", "x": 1, "y": 1}, {"id": "p2", "x": 2, "y": 2}]))

    s.handle_request("mark_next", {"req_id": "m1", "point_id": "p2", "marked": True})

    res = client.res[-1]
    assert (res["status_code"], res["action"], res["error"]["code"], res["error"]["waiting_point_id"]) == (
        400, "mark_next", "E6004", "p1")
    assert nexts == []


# ---- 우리 쪽에서 끊음 ------------------------------------------------------------
def test_local_stop_of_a_started_section_tells_erut(session):
    s, client, _seq = session
    _start(s)
    s.interrupt_active_job()

    name, evt = client.events[-1]
    assert (name, evt["action"], evt["status_code"]) == ("complete", "start", 500)


def test_local_stop_after_prepare_drops_the_values_quietly(session):
    """prepare 는 이미 evt/ready 로 끝났다 — RCS 에서 멈추면 값만 버리고 idle."""
    s, client, _seq = session
    _prepare(s)
    s.interrupt_active_job()

    assert [e[0] for e in client.events] == ["ready"]
    assert s.activity_state() == "idle"


def test_local_stop_without_an_erut_job_says_nothing(session):
    s, client, _seq = session
    s.interrupt_active_job()

    assert client.events == []


def test_no_ready_goes_out_for_a_job_erut_did_not_ask_for(session):
    s, client, _seq = session
    s.notify_at_origin()

    assert client.events == []


# ---- home (3S 확장 — 홈 확인 신호는 ERUT 가 다음 판에 넣는다) --------------------------
def test_home_is_accepted_and_completes_when_the_robot_arrives(session):
    s, client, _seq = session
    homes: list[int] = []
    s.home_requested.connect(lambda: homes.append(1))
    s.handle_request(*_req("home", req_id="h1"))

    assert client.res[-1]["status_code"] == 202
    assert homes == [1]
    assert s.activity_state() == "running"

    s.home_arrived()
    name, evt = client.events[-1]
    assert (name, evt["req_id"], evt["action"], evt["status_code"]) == ("complete", "h1", "home", 200)
    assert s.activity_state() == "idle"


def test_home_is_refused_while_the_robot_works(session):
    s, client, _seq = session
    s.robot_busy = lambda: True
    s.handle_request(*_req("home"))

    assert client.res[-1]["status_code"] == 409
    assert client.messages[-1]["code"] == "M1001"


def test_home_timeout_fails_in_complete(session):
    s, client, _seq = session
    s.handle_request(*_req("home", req_id="h1"))
    s.finish_home(False, "HOME_TIMEOUT")

    evt = client.events[-1][1]
    assert (evt["action"], evt["status_code"]) == ("home", 500)


# ---- initialize — 처음 자리로 거두기 (if-0.17 req/initialize · Q-63) -------------------------------------------
def test_initialize_is_accepted_and_completes_when_the_wrapup_ends(session):
    s, client, _seq = session
    started: list[int] = []
    s.initialize_requested.connect(lambda: started.append(1))
    s.handle_request(*_req("initialize", req_id="i1"))

    assert client.res[-1]["status_code"] == 202 and client.res[-1]["action"] == "initialize"
    assert started == [1] and s.initializing
    assert s.activity_state() == "initializing", "running 이 아니다 — 받는 쪽이 물을 켤 수 있다"

    assert s._calibrated, "거두는 동안은 원점이 남아 있다"
    seen: list = []
    client_publish = client.publish_event
    client.publish_event = lambda *a, **k: (seen.append(s._calibrated), client_publish(*a, **k))[1]
    s.finish_initialize(True)
    assert seen == [False], "원점을 비운 뒤에 완료를 낸다"
    name, evt = client.events[-1]
    assert (name, evt["req_id"], evt["action"], evt["status_code"]) == ("complete", "i1", "initialize", 200)
    assert s.activity_state() == "idle" and not s.initializing
    assert not s._calibrated, "다 거둔 뒤 원점을 비운다(2026-12-23) — 다음은 calibrate 부터"


def test_initialize_is_200_when_already_stowed(session):
    s, client, _seq = session
    started: list[int] = []
    s.initialize_requested.connect(lambda: started.append(1))
    s.at_initial_position = lambda: True
    s.handle_request(*_req("initialize", req_id="i1"))
    assert client.res[-1]["status_code"] == 200 and started == [] and not s.initializing


def test_initialize_failure_carries_the_error_in_complete(session):
    s, client, _seq = session
    s.handle_request(*_req("initialize", req_id="i1"))
    s.finish_initialize(False, "리프트 0 mm 단계에서 멈췄습니다", "E2001")

    evt = client.events[-1][1]
    assert (evt["action"], evt["status_code"], evt["error"]["code"]) == ("initialize", 500, "E2001")
    assert "리프트 0 mm" in evt["error"]["detail"]
    assert s._calibrated, "못 거뒀으면 원점은 남는다 — 차량은 그 자리다"


def test_initialize_that_fails_while_paused_does_not_stay_paused(session):
    s, client, _seq = session
    s.handle_request(*_req("initialize", req_id="i1"))
    s.handle_request(*_req("pause", req_id="pa1"))
    s.finish_initialize(False, "차량이 초기화를 거절했습니다")
    assert client.events[-1][1]["status_code"] == 500 and s.activity_state() == "idle"


def test_initialize_is_refused_while_working_or_with_a_fault(session):
    s, client, _seq = session
    s.robot_busy = lambda: True
    s.handle_request(*_req("initialize", req_id="i1"))
    assert client.res[-1]["status_code"] == 409 and client.res[-1]["error"]["code"] == "E6101"

    s.robot_busy = lambda: False
    s.handle_request(*_req("home", req_id="h1"))                 # 다른 일(홈)이 도는 중
    s.handle_request(*_req("initialize", req_id="i2"))
    assert client.res[-1]["error"]["code"] == "E6101" and not s.initializing
    s.finish_home(True)

    s.raise_error({"code": "E2001", "name": "DRIVE_ERROR", "level": "stop", "recovery": "manual", "detail": "x"})
    s.handle_request(*_req("initialize", req_id="i3"))
    assert client.res[-1]["status_code"] == 409 and client.res[-1]["error"]["code"] == "E6103"


def test_initialize_while_initializing_is_busy(session):
    s, client, _seq = session
    s.handle_request(*_req("initialize", req_id="i1"))
    s.handle_request(*_req("initialize", req_id="i2"))
    assert client.res[-1]["error"]["code"] == "E6101"
    s.handle_request(*_req("start", req_id="s1", job_id="jb1", surface="outer", area=AREA, scan=SCAN,
                           diameter=2500))
    assert client.res[-1]["status_code"] == 409, "거두는 중에는 구역을 받지 않는다"
    s.handle_request(*_req("reset", req_id="r1"))
    assert client.res[-1]["status_code"] == 200 and s.initializing, "reset 은 하던 일을 그대로 둔다"


def test_initialize_from_ready_drops_the_prepared_zone(session):
    s, client, _seq = session
    _prepare(s)
    s._prepared = True
    assert s.activity_state() == "ready"
    s.handle_request(*_req("initialize", req_id="i1"))
    assert client.res[-1]["status_code"] == 202 and s.activity_state() == "initializing"
    assert not s._prepared


def test_pause_holds_the_wrapup_and_resume_continues_it(session):
    """if-0.17 — 가는 동안 pause 면 그 자리에 서고(paused), resume 으로 잇는다. 완료는 그 뒤 한 번."""
    s, client, _seq = session
    calls: list[str] = []
    s.initialize_pause_requested.connect(lambda: calls.append("pause"))
    s.initialize_resume_requested.connect(lambda: calls.append("resume"))
    settled = {"v": False}
    s.pause_settled = lambda: settled["v"]
    s.handle_request(*_req("initialize", req_id="i1"))
    s.handle_request(*_req("pause", req_id="pa1"))

    assert calls == ["pause"] and s.initializing
    assert s.activity_state() == "initializing", "서는 중에는 아직 initializing"
    s.handle_request(*_req("resume", req_id="re1"))
    assert client.res[-1]["error"]["code"] == "E6101", "서기 전 resume 은 BUSY"
    settled["v"] = True
    assert s.activity_state() == "paused"
    s.handle_request(*_req("resume", req_id="re2"))
    assert client.res[-1]["status_code"] == 202 and calls == ["pause", "resume"]
    assert s.activity_state() == "initializing"
    assert [e for e in client.events if e[1]["action"] == "initialize"] == [], "일시정지는 완료를 내지 않는다"
    s.finish_initialize(True)
    assert client.events[-1][1]["status_code"] == 200


def test_abort_drops_the_wrapup_without_a_complete(session):
    s, client, _seq = session
    s.handle_request(*_req("initialize", req_id="i1"))
    s.handle_request(*_req("abort", req_id="ab1"))

    assert not s.initializing
    assert [e for e in client.events if e[1]["action"] == "initialize"] == [], "abort 는 완료를 내지 않는다"
    s.finish_initialize(True)
    assert s._calibrated, "abort 면 원점이 남는다 — 늦게 온 끝도 비우지 않는다"


# ---- 구역 마감 중 일시정지 (Q-62, 2026-12-16) -------------------------------------------------------------
def test_pause_while_the_zone_is_finishing_holds_and_resume_completes(session):
    """스캔은 끝났고(시퀀서 DONE) 로봇이 홈으로 접는 중 · 완료 전에 받은 pause — 예전에는 200 만 하고 아무것도
    세우지 않아 그대로 완료가 나갔다(12-15 현장). 이제 그 자리에 세우고(paused) resume 뒤에 완료를 낸다."""
    s, client, seq = session
    calls: list[str] = []
    s.finish_pause_requested.connect(lambda: calls.append("pause"))
    s.finish_resume_requested.connect(lambda: calls.append("resume"))
    s._start_req_id, s._job_id = "s1", "jb1"
    seq._set_state(SequencerState.DONE)
    assert s.activity_state() == "running"
    s.handle_request(*_req("pause", req_id="pa1"))
    assert client.res[-1]["status_code"] == 200 and calls == ["pause"]
    assert s.activity_state() == "paused"
    assert s._resumable()
    s.handle_request(*_req("resume", req_id="re1"))
    assert client.res[-1]["status_code"] == 202 and calls == ["pause", "resume"]
    assert s.activity_state() == "running"


def test_contact_outside_an_erut_section_goes_out_without_a_job_id(session):
    """if-0.13 — RCS 단독 작업 · 수동 조작에서도 닿음 · 떨어짐을 알린다. job_id 가 없어
    브릿지는 물을 켜지 않는다(빈 글자 job_id 는 쓰지 않는다 — Q-41)."""
    s, client, _seq = session
    s.set_contact(True)
    s.handle_request(*_req("calibrate", diameter=2500, height=6000))
    s.set_contact(False)

    assert client.contact == [{"state": "attached"}, {"state": "detached"}]


def test_area_wider_than_the_robot_can_reach_is_refused(session):
    """구간 가로 1000 mm 는 반지름 845 에서 현 942 mm — 로봇 한계(700)를 넘는다.

    줄여서 하면 구간 일부를 안 훑은 채 끝나므로 거절하고 최대값을 알려 준다
    (실기 2026-10-02: 호 1000 이 그대로 나가 probe_l 역기구학 오류).
    """
    s, client, _seq = session
    jobs: list = []
    s.job_requested.connect(lambda plan, prepare_only: jobs.append(plan))
    s.max_area_width = lambda: 721.0
    wide = {"start": {"x": 0, "y": 1000}, "end": {"x": 1000, "y": 1500}}

    _prepare(s, req_id="p-wide", area=wide)
    _start(s, req_id="s-wide", area=wide)

    assert jobs == []
    refused = [r for r in client.res if r["status_code"] == 400]
    assert [r["action"] for r in refused] == ["prepare", "start"]
    assert refused[0]["error"]["code"] == "E6002" and refused[0]["error"]["max_width"] == 721
    assert "reason" not in refused[0], "if-0.9 에서 거절 응답의 reason 칸은 없앴다"

    _start(s, req_id="s-ok")               # 600 mm 는 된다
    assert len(jobs) == 1


def test_moved_mm_is_the_distance_scanned_in_this_section(session):
    """moved_mm = 이 구간에서 지금까지 훑은 거리(끝나면 scanned_distance_mm).

    예전엔 차량 위치를 실어 첫 구간에서 늘 0 이었다. 왼쪽으로 가는 줄에서
    로봇 값이 잠깐 줄어도 뒤로 가지 않는다.
    """
    s, client, seq = session
    _start(s)
    seq._plan = seq.plan or s._plan
    seq._set_state(SequencerState.SCANNING)
    sent: list[dict] = []
    s.client.publish_progress = lambda req, action, **kw: sent.append(kw) or True
    for scanned in (650.0, 1240.0, 1100.0):
        s.position_state = lambda v=scanned: {"progress": 10, "scanned_mm": v}
        s._publish_progress()

    assert [m["moved_mm"] for m in sent] == [650, 1240, 1240]


# ---- if-0.7 한 구간 크기 한계 ----------------------------------------------------
def test_area_limit_goes_into_info_once_the_diameter_is_known(session):
    """evt/info 의 area_limit{diameter, max_width} — 캘리브레이션을 마치면 다시 낸다."""
    s, client, _seq = session
    infos: list[dict] = []
    s.client.publish_info = lambda content: infos.append(content) or True
    s._calibrated = False
    s.max_area_width = lambda: 721.7
    s.area_diameter = lambda: 1690.0
    s.publish_info()
    assert "area_limit" not in infos[-1]

    s.handle_request(*_req("calibrate", req_id="c1", diameter=1690, height=6000))
    s.finish_calibration(True, 0.0)

    assert infos[-1]["area_limit"] == {"diameter": 1690, "max_width": 721}
    assert infos[-1]["interface_version"] == "0.20"


def test_area_taller_than_the_limit_is_refused_with_area_height(session):
    s, client, _seq = session
    s.max_area_height = lambda: 600.0
    _prepare(s, req_id="p-tall")

    res = client.res[-1]
    assert (res["status_code"], res["error"]["code"], res["error"]["max_height"]) == (400, "E6003", 600)


# ---- if-0.9: status_code · error 객체 · 표준 번호 ------------------------------
def test_late_work_request_is_refused_as_expired(session):
    """보낸 지 10초 넘은 일 요청은 실행하지 않는다 — 400 E6005 (탭2 34행).

    세우는 명령은 늦어도 받는다. 보낸 시각이 없는 요청은 받는다(MQTT Explorer 시험).
    """
    import time as _time

    s, client, _seq = session
    jobs: list = []
    s.job_requested.connect(lambda plan, prepare_only: jobs.append(plan))
    old = (_time.time() - 30) * 1000
    action, content = _req("prepare", req_id="late", job_id="jb1", surface="outer",
                           area=AREA, scan=SCAN)
    s.handle_request(action, content, old)
    assert (client.res[-1]["status_code"], client.res[-1]["error"]["code"]) == (400, "E6005")
    assert jobs == []

    s.handle_request("pause", {"req_id": "pz"}, old)
    assert client.res[-1]["status_code"] == 200

    _prepare(s, req_id="no-time")                   # 시각 없음 — 받는다
    assert client.res[-1]["status_code"] == 202
    assert s.activity_state() == "ready"


def test_resume_without_paused_work_is_not_resumable(session):
    """idle 의 resume 은 409 E6102 — 예전에는 409 BUSY 였다(탭9)."""
    s, client, _seq = session
    s.handle_request(*_req("resume", job_id="jb1"))

    assert client.res[-1]["status_code"] == 409
    assert client.res[-1]["error"] == {"code": "E6102", "name": "NOT_RESUMABLE",
                                       "detail": "멈춘 작업이 없습니다"}


def test_unknown_action_and_device_marker_are_e6501(session):
    s, client, _seq = session
    s.handle_request(*_req("teleport"))
    s.handle_request(*_req("mark", points=[{"id": "p1", "x": 1, "y": 2}]))

    assert [(r["status_code"], r["error"]["code"]) for r in client.res] == [
        (501, "E6501"), (501, "E6501")]


def test_seam_crossing_area_is_accepted_and_reported_wrapped(session):
    """이음매를 넘는 구역(end.x > 둘레)은 거절하지 않는다 (if-0.8 탭5 77행 · Q-25).

    지름 1690 → 둘레 약 5309. 마지막 구역 5159~5359 를 받아 검사하고, 이음매를
    넘은 자리는 감긴 자리(x − 둘레)로 알린다.
    """
    s, client, _seq = session
    jobs: list = []
    s.job_requested.connect(lambda plan, prepare_only: jobs.append(plan))
    s.area_diameter = lambda: 1690.0
    seam = {"start": {"x": 5159, "y": 0}, "end": {"x": 5359, "y": 600}}

    _start(s, req_id="s-seam", job_id="jb-F25", area=seam)

    assert client.res[-1]["status_code"] == 202
    plan = jobs[-1]
    assert (plan.origin_x, plan.cell_width) == (5159.0, 200.0)
    s.position_state = lambda: {"arc_mm": 180.0, "row_mm": 0.0}
    pos, _location = s._position()
    assert pos["x"] == round((5159 + 180) - 3.141592653589793 * 1690)


def test_area_starting_past_the_seam_is_a_bad_request(session):
    """start.x 는 0 이상 둘레 미만이어야 한다 — 넘으면 400 E6001."""
    s, client, _seq = session
    s.area_diameter = lambda: 1690.0
    _prepare(s, req_id="p-out", area={"start": {"x": 5400, "y": 0},
                                      "end": {"x": 5600, "y": 600}})

    assert (client.res[-1]["status_code"], client.res[-1]["error"]["code"]) == (400, "E6001")


def test_operator_stop_ends_the_job_with_a_reason(session):
    """RCS 화면에서 멈춘 작업도 완료를 낸다 — 까닭은 E9401 STOPPED_BY_OPERATOR."""
    s, client, seq = session
    _start(s)
    seq._set_state(SequencerState.SCANNING)

    s.interrupt_active_job()

    name, evt = client.events[-1]
    assert (name, evt["status_code"], evt["error"]["code"]) == ("complete", 500, "E9401")
    s.handle_request(*_req("query", req_id="q-last"))
    assert client.res[-1]["last_job"]["status_code"] == 500


def test_info_tells_how_long_stopping_takes(session):
    """pause · abort 뒤 서기까지 가장 오래 걸리는 시간(Q-30 ②)."""
    s, client, _seq = session
    s.publish_info()

    assert client.info[-1]["timings"]["stop_latency_ms"] > 0


def test_error_extra_fields_ride_inside_the_error(session):
    """E3001 의 probe 처럼 번호에 딸린 칸은 error 안에 싣는다(Q-26)."""
    s, client, _seq = session
    s.raise_error({"code": "E3001", "name": "PROBE_CONTACT_FAILED", "probe": "center",
                   "level": "stop", "recovery": "manual", "detail": "센터 프로브"})

    assert client.errors[-1] == {"code": "E3001", "name": "PROBE_CONTACT_FAILED",
                                 "level": "stop", "recovery": "manual",
                                 "detail": "센터 프로브", "probe": "center",
                                 "cleared": False}
    s.handle_request(*_req("query", req_id="q-err"))
    assert client.res[-1]["errors"][0]["probe"] == "center"



# ---- if-0.10 (2026-10-13) — 탭11 Q-32 ~ Q-41 ------------------------------------
def test_overlap_is_required_and_side_pitch_is_kept_as_sent(session):
    """이웃 구역끼리의 겹침은 scan.overlap(필수), 줄 간격은 좌·우 끝 이동높이(if-0.12)."""
    s, client, _seq = session
    _prepare(s, req_id="p-no", scan={"pitch_left": 30, "pitch_right": 30, "speed": 100})
    refused = client.res[-1]
    assert refused["status_code"] == 400 and refused["error"]["code"] == "E6001"
    assert "overlap" in refused["error"]["detail"]

    _prepare(s, req_id="p-ok", scan={"pitch_left": 0, "pitch_right": 40, "speed": 100,
                                     "overlap": 15})
    assert client.res[-1]["status_code"] == 202
    assert s._plan.pitch_x == s._plan.pitch_y == 15        # 구역끼리 겹침
    assert (s._plan.pitch_left, s._plan.pitch_right) == (0, 40)   # 받은 그대로


@pytest.mark.parametrize("area", (
    {"start": {"x": 600, "y": 0}, "end": {"x": 0, "y": 800}},      # 거꾸로
    {"start": {"x": 0, "y": 0}, "end": {"x": 0, "y": 800}},        # 가로 0
    {"start": {"x": 0, "y": 800}, "end": {"x": 600, "y": 800}},    # 세로 0
))
def test_area_must_grow_from_start_to_end(session, area):
    """크기가 0 이하인 구역은 400 E6001 이다(Q-39 ③) — 예전에는 거꾸로 온 것도 받았다."""
    s, client, _seq = session
    _prepare(s, area=area)
    assert client.res[-1]["status_code"] == 400
    assert client.res[-1]["error"]["code"] == "E6001"


def _origin(diameter, height=6000.0, shape="cylinder", width=None):
    geometry = {"shape": shape, "diameter": float(diameter), "height": float(height)}
    if width is not None:
        geometry["width"] = float(width)
    return geometry


def test_calibrate_remembers_the_size_it_was_given(session):
    s, client, _seq = session
    s.handle_request(*_req("calibrate", req_id="c1", diameter=1669.2, height=1000))
    s.finish_calibration(True, 0.1)
    assert s._calibrated is True
    assert s._calibrated_geometry == _origin(1669.2, 1000)


def test_a_different_diameter_needs_a_new_origin(session):
    """원점을 잡을 때와 지름이 다르면 409 E6104 — 장비는 스스로 다시 잡지 않는다(Q-32)."""
    s, client, _seq = session
    s._calibrated_geometry = _origin(140, 140)
    _prepare(s, req_id="p1", diameter=1669.2, height=1000)
    r = client.res[-1]
    assert (r["status_code"], r["error"]["code"]) == (409, "E6104")
    assert "1669.2" in r["error"]["detail"] and "140" in r["error"]["detail"]

    # 허용 오차 안이면 받는다. 높이는 원점과 상관이 없어 견주지 않는다.
    s._calibrated_geometry = _origin(1669.2, 140)
    _prepare(s, req_id="p2", diameter=1669.6, height=1000)
    assert client.res[-1]["status_code"] == 202
    # geometry 가 없는 요청은 받는다 — 견주지 않는다(if-0.13). 원점을 잡을 때의 모재(높이 140)
    # 보다 높은 구역(y 0~800)도 받는다 — ERUT 계획이 먼저다(2026-11-26, 알림만).
    notes = []
    s.activity.connect(notes.append)
    _prepare(s, req_id="p3", job_id="jb2")
    assert client.res[-1]["status_code"] == 202
    assert any("모재 밖" in n and "ERUT 계획대로" in n for n in notes)


def test_origin_check_comes_before_the_circumference_check(session):
    """둘레 범위 같은 원점 기준 검사보다 E6104 가 먼저다(R-17)."""
    s, client, _seq = session
    s._calibrated_geometry = _origin(140, 140)
    s.area_diameter = lambda: 140.0                      # 둘레 440 — 아래 구역은 둘레 밖
    area = {"start": {"x": 1000, "y": 0}, "end": {"x": 1300, "y": 100}}
    _prepare(s, req_id="p1", area=area, diameter=1669.2, height=1000)
    assert client.res[-1]["error"]["code"] == "E6104"
    # 크기가 같으면 그때 둘레 검사로 거절된다.
    _prepare(s, req_id="p2", area=area, diameter=140, height=140)
    assert client.res[-1]["error"]["code"] == "E6001"


def test_start_with_a_different_diameter_is_refused_too(session):
    s, client, _seq = session
    s._calibrated_geometry = _origin(140, 140)
    _start(s, req_id="s1", diameter=1669.2, height=1000)
    assert client.res[-1]["status_code"] == 409
    assert client.res[-1]["error"]["code"] == "E6104"


def test_abort_reports_idle_only_after_everything_stopped(session):
    """idle 은 「다 섰다」는 신호다 — 서는 동안은 running(Q-35)."""
    s, client, _seq = session
    stopped = {"now": False}
    s.pause_settled = lambda: stopped["now"]
    s.handle_request(*_req("abort", req_id="a1"))
    assert _codes(client, "abort") == [200]
    assert s.stopping and s.activity_state() == "running"
    stopped["now"] = True
    assert s.activity_state() == "idle" and not s.stopping


def test_reset_while_working_or_paused_does_nothing(session):
    """일하는 중 · 일시정지해 둔 때 reset 은 200 으로 아무것도 하지 않는다(탭0 173행)."""
    s, client, _seq = session
    s.raise_error({"code": "E9201", "name": "ROBOT_ALARM", "level": "warning",
                   "recovery": "auto"})
    for activity in ("calibrating", "preparing", "running", "marking", "paused"):
        s.activity_state = lambda a=activity: a
        s.handle_request(*_req("reset", req_id=f"r-{activity}"))
        assert client.res[-1]["status_code"] == 200
        assert "E9201" in s._errors, f"{activity} 중에 장애를 풀었다"


def test_failed_calibration_uses_the_standard_code(session):
    """원점을 잡지 못함은 E1004 CALIBRATION_FAILED(Q-33, 예전 E9402)."""
    s, client, _seq = session
    s.handle_request(*_req("calibrate", req_id="c1", diameter=1669.2, height=1000))
    s.finish_calibration(False, detail="차량 한 바퀴 실패")
    name, complete = client.events[-1]
    assert (name, complete["action"], complete["status_code"]) == ("complete", "calibrate", 500)
    assert complete["error"]["code"] == "E1004"
    assert complete["error"]["name"] == "CALIBRATION_FAILED"


def test_calibrate_runs_again_for_every_new_request_even_when_calibrated(session):
    """calibrate 에는 job_id 가 없다 — 새 req_id 면 calibrated=true 여도 다시 잡는다.

    같은 req_id · 같은 내용이 30초 안에 다시 오면(브릿지 재전송) 다시 돌지 않고
    앞 답만 되풀이한다(멱등). (2026-10-19 확인)
    """
    s, client, _seq = session
    runs: list[tuple] = []
    s.calibration_requested.connect(lambda g: runs.append((g["diameter"], g["height"])))
    s.handle_request(*_req("calibrate", req_id="c1", diameter=1669.2, height=1000))
    s.finish_calibration(True, 0.1)
    s.handle_request(*_req("calibrate", req_id="c1", diameter=1669.2, height=1000))
    assert len(runs) == 1 and _codes(client, "calibrate") == [202, 202]   # 재전송

    s.handle_request(*_req("calibrate", req_id="c2", diameter=1669.2, height=1000))
    assert len(runs) == 2 and s._calibrated is False     # 새 요청 — 다시 잡는 중


@pytest.mark.parametrize("overlap, code", ((0, 202), (20, 202), (20.0, 202),
                                          (20.5, 400), (-1, 400), ("20", 400), (True, 400)))
def test_overlap_must_be_a_whole_number_of_mm(session, overlap, code):
    """scan.overlap 은 0 이상 정수 mm — 소수 · 음수 · 글자면 400 E6001(탭10 45번)."""
    s, client, _seq = session
    _prepare(s, scan={"pitch_left": 30, "pitch_right": 30, "speed": 100, "overlap": overlap})
    assert client.res[-1]["status_code"] == code


def test_completion_error_carries_the_probe(session):
    """complete 의 error 에도 어느 탐촉자인지(probe)를 싣는다(if-0.10 탭2 6 · 8행)."""
    s, _client, _seq = session
    s.raise_error({"code": "E3002", "name": "PROBE_CONTACT_LOST", "level": "stop",
                   "recovery": "manual", "probe": "center", "detail": "눌림 1초 넘게 떨어짐"})
    error = s._fault_error()
    assert error["code"] == "E3002" and error["probe"] == "center"


# ---- 이동 방향 알림 (if-0.11 evt/motion · 탭2 46~49행) ---------------------------------
def test_motion_follows_the_robot_scan_segment(session):
    """줄을 훑는 방향 · 줄 바꿈을 움직이기 전에, 바뀔 때만 알린다. seq 는 1 부터."""
    s, client, _seq = session
    _start(s)

    s.set_scan_segment(1, remain_mm=600)     # 전진(오른쪽)
    s.set_scan_segment(1, remain_mm=600)     # 그대로 — 다시 보내지 않는다
    s.set_scan_segment(0)                    # 줄 끝
    s.set_scan_segment(2, remain_mm=28.6)    # 줄 바꿈(위로)
    s.set_scan_segment(3, remain_mm=600)     # 후진(왼쪽)

    assert [(m["dir"], m["seq"]) for m in client.motion] == [
        ("+x", 1), ("none", 2), ("+y", 3), ("-x", 4)]
    assert all(m["job_id"] == "jb1" for m in client.motion)
    assert client.motion[0]["remain_mm"] == 600 and "remain_mm" not in client.motion[1]


def test_no_motion_outside_an_erut_section(session):
    """구역 검사(start)가 없으면 보내지 않는다 — 준비 · 원점 잡기 · RCS 단독 작업."""
    s, client, _seq = session
    s.set_scan_segment(1)
    _prepare(s)
    s.set_scan_segment(3)

    assert client.motion == []


def test_motion_none_on_pause_again_on_resume_and_none_at_the_end(session):
    s, client, seq = session
    s.pause_requested.connect(seq.pause)
    s.resume_requested.connect(seq.resume)
    _start(s)
    seq._plan = seq.plan or s._plan
    seq._set_state(SequencerState.SCANNING)
    s.set_scan_segment(1)

    s.handle_request(*_req("pause", req_id="pz"))
    s.set_scan_segment(1)                    # 멈춘 동안은 다시 보내지 않는다
    s.handle_request(*_req("resume", req_id="rz"))
    s.on_job_complete()

    assert [m["dir"] for m in client.motion] == ["+x", "none", "+x", "none"]
    assert [m["seq"] for m in client.motion] == [1, 2, 3, 4]


def test_motion_seq_keeps_growing_for_the_same_job_id(session):
    """같은 job_id 를 다시 받아도 seq 를 1 로 되돌리지 않는다 — ERUT 가 옛 알림으로 버린다."""
    s, client, _seq = session
    _start(s, req_id="s1")
    s.set_scan_segment(1)
    s.handle_request(*_req("abort", req_id="ab"))
    s._stopping = False
    _start(s, req_id="s2")
    s.set_scan_segment(1)

    assert [(m["dir"], m["seq"]) for m in client.motion] == [("+x", 1), ("none", 2), ("+x", 3)]



# ---- 좌·우 끝 이동높이 (if-0.12 탭5 161행 · 탭10 61·62번 · 탭11 Q-50) ----------------
def _side(left, right, **extra):
    return {"pitch_left": left, "pitch_right": right, "speed_pct": 40, "overlap": 0, **extra}


@pytest.mark.parametrize("left, right", ((0, 40), (40, 0), (15, 25), (12.5, 0.1)))
def test_side_pitch_is_taken_as_sent(session, left, right):
    """두 값 그대로 쓴다 — 평균 · 채널 수로 바꾸지 않는다(탭10 87번)."""
    s, client, _seq = session
    _prepare(s, scan=_side(left, right))
    assert client.res[-1]["status_code"] == 202
    assert (s._plan.pitch_left, s._plan.pitch_right) == (left, right)


@pytest.mark.parametrize("scan", (
    _side(-5, 20), _side(20, -5), _side(0, 0),                       # 탭10 61번
    {"pitch": 40, "speed_pct": 40, "overlap": 0},                     # 옛 칸만 — 채우지 않는다
    {"pitch_left": 40, "speed_pct": 40, "overlap": 0},                # 한쪽 누락
    {"pitch_right": 40, "pitch": 40, "speed_pct": 40, "overlap": 0},
    _side(None, 40), _side("20", 40), _side(True, 40),                # 탭10 62번
    _side(float("nan"), 40), _side(40, float("inf")), _side(1e308, 1e308),
    _side(0.01, 0.02),                                                 # 0.1 mm 아래는 0 이 된다
))
def test_bad_side_pitch_is_refused(session, scan):
    s, client, _seq = session
    _prepare(s, scan=scan)
    refused = client.res[-1]
    assert refused["status_code"] == 400 and refused["error"]["code"] == "E6001"
    assert refused["error"]["detail"]
    assert s._plan is None


def test_more_rows_than_the_robot_loop_is_refused_with_the_reason(session):
    """줄 수가 로봇 태스크 한도(200)를 넘으면 할 수 없는 요청이다 — 400 + detail(탭5 161행 끝)."""
    s, client, _seq = session
    tall = {"start": {"x": 0, "y": 0}, "end": {"x": 300, "y": 800}}
    _prepare(s, area=tall, scan=_side(0, 5))            # 0 · 5 · 5 · 10 · 10 … → 321 줄
    refused = client.res[-1]
    assert refused["status_code"] == 400 and "200" in refused["error"]["detail"]

    _prepare(s, req_id="p2", area=tall, scan=_side(0, 8))   # 201 줄 — 아직 넘는다
    assert client.res[-1]["status_code"] == 400
    _prepare(s, req_id="p3", area=tall, scan=_side(4, 4))   # 201 줄
    assert client.res[-1]["status_code"] == 400
    _prepare(s, req_id="p4", area=tall, scan=_side(4.1, 4))  # 199 줄
    assert client.res[-1]["status_code"] == 202


def test_task_that_cannot_use_side_pitch_refuses_with_the_reason(session):
    s, client, _seq = session
    s.side_pitch_blocker = lambda: "로봇 태스크 dusan_v5 는 좌·우 끝 이동높이를 쓰지 못합니다"
    _prepare(s, scan=_side(0, 40))
    refused = client.res[-1]
    assert refused["status_code"] == 400 and "dusan_v5" in refused["error"]["detail"]


def test_resume_sends_the_direction_with_what_is_left(session):
    """재개할 때 멈췄던 방향을 남은 거리와 함께 다시 낸다(if-0.12 탭11 Q-48 ①)."""
    s, client, seq = session
    s.pause_requested.connect(seq.pause)
    s.resume_requested.connect(seq.resume)
    s.motion_remain = lambda segment: {1: 212.5, 2: 40.0}.get(segment)
    _start(s)
    seq._plan = seq.plan or s._plan
    seq._set_state(SequencerState.SCANNING)
    s.set_scan_segment(1, remain_mm=300)

    s.handle_request(*_req("pause", req_id="pz"))
    s.handle_request(*_req("resume", req_id="rz"))

    assert [(m["dir"], m.get("remain_mm")) for m in client.motion] == [
        ("+x", 300), ("none", None), ("+x", 212.5)]


# ---- if-0.13 geometry · 곡판 · 검사 순서(R-17) ---------------------------------------
PLATE = {"shape": "curved_plate", "diameter": 3000, "height": 2000, "width": 1000}


def _error(client):
    r = client.res[-1]
    return r["status_code"], (r.get("error") or {}).get("code")


def test_calibrate_needs_the_geometry_object(session):
    """맨 바깥 diameter · height 는 없다(if-0.13) — geometry 가 없으면 400 E6001."""
    s, client, _seq = session
    s.handle_request("calibrate", {"req_id": "c-old", "diameter": 1690, "height": 6000})
    assert _error(client) == (400, "E6001")
    s.handle_request("calibrate", {"req_id": "c-bad", "geometry": {"shape": "cylinder", "diameter": 0,
                                                                   "height": 6000}})
    assert _error(client) == (400, "E6001")


def test_unknown_shape_is_501_after_the_400_checks(session):
    s, client, _seq = session
    s.handle_request("calibrate", {"req_id": "c1", "geometry": {"shape": "cone", "diameter": 1000,
                                                                "height": 1000}})
    assert _error(client) == (501, "E6501")
    # 값이 틀린 칸이 함께 있으면 400 이 먼저다.
    s.handle_request("calibrate", {"req_id": "c2", "geometry": {"shape": "cone", "diameter": -1,
                                                                "height": 1000}})
    assert _error(client) == (400, "E6001")


def test_plate_geometry_needs_a_width_shorter_than_the_circle(session):
    s, client, _seq = session
    s.handle_request("calibrate", {"req_id": "c1", "geometry": {"shape": "curved_plate",
                                                                "diameter": 1000, "height": 1000}})
    assert _error(client) == (400, "E6001")
    s.handle_request("calibrate", {"req_id": "c2", "geometry": {"shape": "curved_plate", "diameter": 1000,
                                                                "height": 1000, "width": 3200}})
    assert _error(client) == (400, "E6001")          # π × 1000 = 3142 이상


def test_plate_calibrate_asks_for_qr_alignment_and_reports_no_length(session):
    """곡판 원점 = QR 정렬만(한 바퀴 안 돈다) — total_length_mm 를 싣지 않는다(판 가로를 재지 않는다)."""
    s, client, _seq = session
    asked = []
    s.calibration_requested.connect(asked.append)
    s.handle_request("calibrate", {"req_id": "c1", "geometry": dict(PLATE)})
    assert client.res[-1]["status_code"] == 202
    assert asked == [{"shape": "curved_plate", "diameter": 3000.0, "height": 2000.0, "width": 1000.0}]
    s.finish_calibration(True, 0.0, total_length_mm=0.0)
    _topic, evt = client.events[-1]
    assert evt["action"] == "calibrate" and "total_length_mm" not in evt
    assert s._calibrated_geometry["shape"] == "curved_plate"


def test_outside_the_material_is_400_before_the_origin_check(session):
    """R-17 — 요청 자체 잘못(400)과 모르는 모양(501)은 원점 판정(409 E6104)보다 먼저다.

    모재 위 끝을 넘는 구역은 2026-11-26 부터 거절하지 않는다(ERUT 계획이 먼저) — 원점 판정으로 간다.
    모재 아래 끝보다 아래(y < 0)는 닿는지 알 수 없어 여전히 400 이다."""
    s, client, _seq = session
    s._calibrated = False
    tall = {"start": {"x": 0, "y": 5800}, "end": {"x": 600, "y": 6100}}
    _start(s, req_id="s1", area=tall, diameter=1690, height=6000)
    assert _error(client) == (409, "E6104"), "모재 밖이라고 거절하지 않는다"
    low = {"start": {"x": 0, "y": -100}, "end": {"x": 600, "y": 200}}
    _start(s, req_id="s1b", area=low, diameter=1690, height=6000)
    assert _error(client) == (400, "E6001")
    assert "아래 끝" in client.res[-1]["error"]["detail"]
    _start(s, req_id="s2", shape="cone", diameter=1690, height=6000)
    assert _error(client) == (501, "E6501")
    _start(s, req_id="s3", diameter=1690, height=6000)
    assert _error(client) == (409, "E6104")


def test_plate_area_off_the_plate_is_only_noticed(session):
    """곡판 x 는 0 ~ width, 감기지 않는다. 판 밖으로 나간 구역도 ERUT 계획대로 받고 알리기만 한다(2026-11-26)."""
    s, client, _seq = session
    s._calibrated_geometry = dict(PLATE)
    s.area_diameter = lambda: 3000.0
    notes = []
    s.activity.connect(notes.append)
    off = {"start": {"x": 800, "y": 0}, "end": {"x": 1100, "y": 400}}
    _prepare(s, req_id="p1", area=off, **PLATE)
    assert client.res[-1]["status_code"] == 202
    assert any("모재 밖" in n for n in notes)


def test_plate_zones_need_not_be_centred(session):
    """2026-11-30 Q-55 — 곡판도 QR 이 영점(x 0)이고 차량이 구역 가운데로 옮겨 간다. 판 가운데가 아닌 구역도 받는다."""
    s, client, _seq = session
    s._calibrated_geometry = dict(PLATE)
    s.area_diameter = lambda: 3000.0
    for i, area in enumerate(({"start": {"x": 0, "y": 0}, "end": {"x": 500, "y": 400}},
                              {"start": {"x": 500, "y": 0}, "end": {"x": 700, "y": 400}})):
        _prepare(s, req_id=f"p{i}", job_id=f"jb{i}", area=area, **PLATE)
        assert client.res[-1]["status_code"] == 202


def test_changing_the_shape_needs_a_new_origin(session):
    """원통으로 원점을 잡은 뒤 같은 지름의 곡판 → 409 E6104(적합성 C 「원통 → 곡판」)."""
    s, client, _seq = session
    s._calibrated_geometry = {"shape": "cylinder", "diameter": 3000.0, "height": 2000.0}
    _start(s, req_id="s1", area={"start": {"x": 350, "y": 0}, "end": {"x": 650, "y": 400}}, **PLATE)
    assert _error(client) == (409, "E6104")
    assert "곡판" in client.res[-1]["error"]["detail"]


def test_plate_x_is_not_wrapped_in_reported_positions(session):
    s, _client, _seq = session
    s._calibrated_geometry = dict(PLATE)
    s.area_diameter = lambda: 3000.0
    assert s._circumference() == 0.0
    s._calibrated_geometry = {"shape": "cylinder", "diameter": 3000.0, "height": 2000.0}
    assert s._circumference() > 9000


def test_start_reports_the_geometry_to_the_rcs(session):
    s, _client, _seq = session
    reported = []
    s.target_reported.connect(reported.append)
    s._calibrated_geometry = dict(PLATE)
    s.area_diameter = lambda: 3000.0
    _start(s, req_id="s1", area={"start": {"x": 350, "y": 0}, "end": {"x": 650, "y": 400}}, **PLATE)
    assert reported == [{"shape": "curved_plate", "diameter": 3000.0, "height": 2000.0, "width": 1000.0}]


def test_info_carries_the_if_0_14_estimate_timings(session):
    """if-0.14 — evt/info timings 에 예상 시간 계산값 3개(노트북 어림용 대표값)를 싣는다. 판 번호는 0.14."""
    s, client, _seq = session
    s.estimate_timings = lambda: {"line_shift_ms": 2000, "travel_speed_mm_s": 85.3, "area_approach_ms": 90000}
    content = s._info_content()
    assert content["interface_version"] == "0.20"
    timings = content["timings"]
    assert (timings["line_shift_ms"], timings["travel_speed_mm_s"], timings["area_approach_ms"]) == (2000, 85.3, 90000)
    s.estimate_timings = lambda: {}
    assert "line_shift_ms" not in s._info_content()["timings"]


# ---- 배터리 부족 E5001 (차량 설정 「배터리 최소」, 2026-12-03) ------------------------------
def test_low_battery_refuses_new_work_with_battery_and_required(session):
    """if-0.14 예시 그대로 — 409, content 에 battery · required, error E5001 LOW_BATTERY."""
    s, client, _seq = session
    s.battery_state = lambda: {"battery": 18, "charging": False}
    s.battery_min_pct = lambda: 30

    _start(s, req_id="s-low")
    r = client.res[-1]
    assert r["status_code"] == 409
    assert (r["error"]["code"], r["error"]["name"]) == ("E5001", "LOW_BATTERY")
    assert r["error"]["detail"] == "배터리 18% - 30% 이상 필요"
    assert (r["battery"], r["required"]) == (18, 30)
    _prepare(s, req_id="p-low")
    assert client.res[-1]["error"]["code"] == "E5001"
    s.handle_request(*_req("calibrate", req_id="c-low", diameter=2500, height=6000))
    assert client.res[-1]["error"]["code"] == "E5001"
    # 새 일만 막는다 — 상태 묻기는 그대로 답한다.
    s.handle_request(*_req("query", req_id="q-low"))
    assert client.res[-1]["status_code"] == 200


def test_battery_limit_is_skipped_when_off_unknown_or_reached(session):
    s, client, _seq = session
    s.battery_min_pct = lambda: 30
    s.battery_state = lambda: {"battery": 30, "charging": False}
    assert s.low_battery() is None, "기준과 같으면 받는다"
    s.battery_state = lambda: {}
    assert s.low_battery() is None, "차량이 배터리를 모르면(255) 거절하지 않는다"
    s.battery_state = lambda: {"battery": 5, "charging": True}
    s.battery_min_pct = lambda: 0
    assert s.low_battery() is None, "기준 0 = 안 본다"
    _prepare(s, req_id="p-ok")
    assert _codes(client, "prepare")[-1] == 202


# ---- 시스템 모드 — 자동이 아니면 query · 세우는 명령 말고 409 E6101 (2026-12-03 · 12-22) ------------------------------
MANUAL = "차량 PLC 시스템 모드가 「코봇」(수동)입니다 — 차량 조작반에서 자동으로 바꾼 뒤 다시 하세요"


def test_manual_or_unknown_system_mode_only_takes_query_and_stops(session):
    s, client, _seq = session
    s.system_mode_blocker = lambda: MANUAL

    _start(s, req_id="s-man")
    _prepare(s, req_id="p-man")
    s.handle_request(*_req("calibrate", req_id="c-man", diameter=2500, height=6000))
    for action in ("resume", "home", "reset"):
        s.handle_request(*_req(action, req_id=f"{action}-man"))
    refused = [r for r in client.res if r["action"] != "query"]
    assert len(refused) == 6
    for r in refused:
        assert r["status_code"] == 409, r["action"]
        assert (r["error"]["code"], r["error"]["name"]) == ("E6101", "BUSY"), r["action"]
        assert r["error"]["detail"] == MANUAL
    s.handle_request(*_req("query", req_id="q-man"))
    assert client.res[-1]["status_code"] == 200, "상태 묻기는 받는다"
    for action in ("pause", "abort"):
        s.handle_request(*_req(action, req_id=f"{action}-man"))
        assert client.res[-1]["status_code"] == 200, "세우는 명령은 언제나 받는다"


def test_a_malformed_request_is_still_400_before_the_mode_check(session):
    """요청 자체 검사(400)가 먼저다(R-17) — 모드 거절(409)보다 앞."""
    s, client, _seq = session
    s.system_mode_blocker = lambda: MANUAL
    s.handle_request(*_req("calibrate", req_id="c-bad", height=6000))       # 지름 없음
    assert client.res[-1]["status_code"] == 400


def test_automatic_mode_lets_work_through(session):
    s, client, _seq = session
    s.system_mode_blocker = lambda: ""
    _prepare(s, req_id="p-auto")
    assert _codes(client, "prepare")[-1] == 202


def test_initialize_forgets_the_calibration_and_the_last_job(session):
    """initialize 를 마치면 원점 · 캘리브레이션 모재 · 마지막 작업을 비운다(2026-12-23 사용자) — 장애 없이,
    calibrated=false 로 알리고 다음 작업은 calibrate 부터다. 이미 거둬 있어 200 으로 끝나도 같다."""
    s, client, _seq = session
    s._calibrated_geometry = {"shape": "cylinder", "diameter": 2500}
    s._last_job = {"job_id": "jb1", "action": "start", "status_code": 200, "progress": 100}
    forgot: list[int] = []
    s.work_forgotten.connect(lambda: forgot.append(1))
    s.at_initial_position = lambda: True
    s.handle_request(*_req("initialize", req_id="i1"))
    assert client.res[-1]["status_code"] == 200 and forgot == [1]
    assert not s._calibrated and s._calibrated_geometry == {} and s._last_job is None
    assert client.status[-1].get("calibrated") in (False, None)
    assert client.errors == [], "장애(E1003)는 내지 않는다"
    s.handle_request(*_req("query", req_id="q1"))
    q = client.res[-1]
    assert q["calibrated"] is False and "last_job" not in q
    s.handle_request(*_req("start", req_id="s1", job_id="jb2", surface="outer", area=AREA, scan=SCAN,
                           diameter=2500))
    assert client.res[-1]["status_code"] == 409 and client.res[-1]["error"]["code"] == "E6104", \
        "원점이 없어 calibrate 부터"


def test_calibration_errors_carry_a_cause(session):
    """if-0.18 error.cause — QR 앞이 아님 · 주행 중 섬은 away_from_origin, 외부 정지 · 모드는 motion_blocked."""
    from smr_operator_ui.services.erut_session import calibration_cause
    s, client, _seq = session
    assert calibration_cause("ALIGN requires a fresh filtered marker observation") == "away_from_origin"
    assert calibration_cause("external STOP active (DM031=0)") == "motion_blocked"
    assert calibration_cause("뭔가 다른 일") is None
    s.handle_request(*_req("calibrate", diameter=2500, height=6000, req_id="c1"))
    s.finish_calibration(False, detail="차량이 QR 정렬 명령을 거절했습니다 — external STOP active (DM031=0)")
    evt = client.events[-1][1]
    assert evt["error"]["code"] == "E1004" and evt["error"]["cause"] == "motion_blocked"
    s._calibrated = True
    s.invalidate_calibration("차량이 주행 중에 서서 위치를 잃었습니다")
    err = client.errors[-1]
    assert (err["code"], err["cause"], err["recovery"]) == ("E1003", "away_from_origin", "reset_required")


def test_progress_carries_the_vehicle_position_while_it_drives(session):
    """if-0.18 Q-68 — 구역 사이를 옮겨 가는 동안 evt/progress pos.x 는 차량 자리(모재 x)다."""
    s, _client, _seq = session
    s.vehicle_surface_x = lambda: 2875.4
    pos, _location = s._position({"arc_mm": 0.0, "row_mm": 0.0})
    assert pos["x"] == 2875
    s.vehicle_surface_x = lambda: None
    pos, _location = s._position({"arc_mm": 120.0, "row_mm": 0.0})
    assert pos["x"] == 120


# ---- 끝낸 job_id 다시 받지 않기 (2026-12-17 현장 — 같은 job_id 로 좌표가 여러 번 와 차량이 거듭 움직였다) ------
def test_a_finished_job_id_is_not_started_again(session):
    s, client, seq = session
    _start(s, req_id="s1", job_id="jb1")
    s.on_job_complete()
    jobs = []
    s.job_requested.connect(lambda plan, _p: jobs.append(plan))
    _start(s, req_id="s2", job_id="jb1")                                        # 같은 구역
    _start(s, req_id="s3", job_id="jb1", area={"start": {"x": 600, "y": 0}, "end": {"x": 1200, "y": 800}})
    _prepare(s, req_id="p4", job_id="jb1")
    assert jobs == [], "차량을 다시 움직이지 않는다"
    refused = [r for r in client.res if r["req_id"] in ("s2", "s3", "p4")]
    assert [(r["status_code"], r["error"]["code"]) for r in refused] == [(400, "E6001")] * 3
    _start(s, req_id="s5", job_id="jb2")                                        # 새 job_id 는 받는다
    assert len(jobs) == 1


def test_a_retransmitted_start_after_complete_gets_the_old_answer(session):
    """같은 req_id 재전송은 거절이 아니라 앞 답(202)을 되풀이한다 — 다시 실행하지 않는다."""
    s, client, _seq = session
    _start(s, req_id="s1", job_id="jb1")
    s.on_job_complete()
    _start(s, req_id="s1", job_id="jb1")
    assert _codes(client, "start") == [202, 202]


def test_a_failed_job_id_may_start_again(session):
    """실패 · 중단으로 끝난 job_id 는 기억하지 않는다 — 브릿지가 같은 job_id 로 처음부터 다시 할 수 있다."""
    s, client, _seq = session
    _start(s, req_id="s1", job_id="jb1")
    s.handle_request(*_req("abort", req_id="a1"))
    s.sequencer.stop()
    _start(s, req_id="s2", job_id="jb1")
    assert _codes(client, "start")[-1] == 202


def test_stop_latency_is_split_for_initialize(session):
    """if-0.19 Q-82 — 초기화 중 세울 수 없는 걸음(리프트 초기화 · 아웃트리거)의 시간은
    timings.initialize_stop_latency_ms 로 따로, stop_latency_ms 는 초기화 밖의 정지만(2026-12-18)."""
    s, client, _seq = session
    s.publish_info()
    timings = client.info[-1]["timings"]
    assert timings["stop_latency_ms"] == 10_000
    assert timings["initialize_stop_latency_ms"] == 120_000


@pytest.mark.parametrize("geometry, status", [
    ({"thickness": 50}, 202),                             # 측면에 실린 벽 두께 — 쓰지 않지만 받는다
    ({"thickness": 0}, 400), ({"thickness": -3}, 400), ({"thickness": "50"}, 400),
    ({"shape": "cylinder_top"}, 400),                     # 상단면인데 벽 두께 없음
    ({"shape": "cylinder_top", "thickness": 1300}, 400),  # diameter / 2 이상
    ({"shape": "cylinder_top", "thickness": 50}, 501),    # 값은 맞다 — 상단면은 아직 받지 않는다
])
def test_thickness_and_the_cylinder_top(session, geometry, status):
    """if-0.20 geometry.thickness · cylinder_top — 상단면 검사는 아직 개발하지 않았다(shapes 에 없다, 2026-12-21)."""
    s, client, _seq = session
    s.handle_request(*_req("calibrate", diameter=2500, height=6000, **geometry))
    res = client.res[-1]
    assert res["status_code"] == status
    if status == 400:
        assert res["error"]["code"] == "E6001"
    if status == 501:
        assert res["error"]["code"] == "E6501"
