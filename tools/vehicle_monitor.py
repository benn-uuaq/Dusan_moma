#!/usr/bin/env python3
"""차량 노드 통신 모니터 — 시험용, RCS 바깥에서 따로 띄운다 (2026-12-01).

RCS 와 AGV 제어 노드(src/agv_controller/steer_agv) 사이에 오가는 것을 같은 ROS 도메인에서 엿본다.
**구독만 한다** — 차량 · 로봇에 아무것도 보내지 않는다.

  토픽
    /<ns>/robot_status          RobotStatus       차량 상태 — 표로 보이고, 바뀐 칸을 기록에 남긴다
    /<ns>/last_job_request      DiagnosticStatus  AGV 노드가 내는 set_job · lift_control 요청 값과 결과(접수 · 거절)
    /<ns>/start_request         Bool              PLC 자동 운전 준비(DM031) — true 대기 · false 외부 정지(2026-12-11)
    /<ns>/robot_estop           Bool              AGV 가 내는 비상정지
    /robot/command/vehicle_ready Int32            RCS → 로봇 노드 「차량 고정 확인」(로봇 레지스터 309)
    /diagnostics                DiagnosticArray   「steer_agv: PLC feedback」 — PLC 연결 · 모드 · 상태
  AGV 노드 로그 파일 (rcs_YYYY-MM-DD.txt)
    robot_control · manual_command · measure_lap · reset_odometry 호출은 ROS 2 Humble 에서 밖에서 볼 수 없다.
    AGV 노드가 자기 로그 파일에 남기는 SERVICE RX(요청) / SERVICE TX(응답) 줄을 따라 읽는다 — AGV 노드가
    이 PC 에서 돌 때만 보인다(RCS 「AGV 제어 노드 = RCS 에서 실행」이면 ~/.ros/log/steer_agv_debug).
    AGV 노드가 외부 PC 에서 돌면 이 모니터를 그 PC 에서 띄우거나 --agv-log-dir 로 그 폴더를 준다.
  ROS 그래프
    /<ns>/* 서비스를 내는 노드(둘 이상이면 RCS 명령이 양쪽에 간다)와 부르는 노드(RCS 등).

  python3 tools/vehicle_monitor.py [--ns vehicle] [--domain 30] [--agv-log-dir ~/.ros/log/steer_agv_debug]

ROS 도메인은 --domain → ROS_DOMAIN_ID → RCS 설정 파일(연결 설정 「ROS 도메인 ID」, 읽기만) → 0 순서로 정한다.
"""

from __future__ import annotations

import argparse
import json
import os
import queue
import re
import sys
import threading
import time
from dataclasses import dataclass
from datetime import date, datetime
from pathlib import Path

WS = Path(__file__).resolve().parents[1]
FASTDDS_PROFILE = WS / "operator-ui" / "src" / "smr_operator_ui" / "config" / "fastdds_profile.xml"
RCS_SETTINGS = Path(os.environ.get("SMR_SETTINGS_FILE", "") or
                    Path.home() / ".config" / "smr-operator-ui" / "settings.json")
DEFAULT_AGV_LOG_DIR = "~/.ros/log/steer_agv_debug"

#: 상태에서 바뀌면 기록에 남기는 칸 — 위치 · 속도 · 거리 · 높이처럼 늘 바뀌는 값은 표에서만 본다.
WATCH_FIELDS = ("state", "hold", "error_code", "error_msg", "job_id", "lift_state", "estop",
                "obstacle_stop", "charging", "level_state", "lap_state", "lap_origin_ok", "lap_error")
#: 이만큼 상태가 안 오면 끊긴 것으로 본다 [s] — RCS VehicleClient.STALE_S 와 같다.
STALE_S = 2.0
#: /<ns> 아래에서 RCS 가 부르는 서비스.
SERVICES = ("robot_control", "set_job", "manual_command", "lift_control", "measure_lap", "reset_odometry")
MAX_ROWS = 5000


def resolve_domain(cli: int | None) -> tuple[int, str]:
    """(도메인, 어디서 정했는지)."""
    if cli is not None:
        return cli, "--domain"
    env = os.environ.get("ROS_DOMAIN_ID", "").strip()
    if env.isdigit():
        return int(env), "ROS_DOMAIN_ID"
    try:
        data = json.loads(RCS_SETTINGS.read_text(encoding="utf-8"))
        value = str((data.get("connection") or {}).get("ROS 도메인 ID", "")).strip()
        if value.isdigit():
            return int(value), "RCS 설정"
    except (OSError, ValueError):
        pass
    return 0, "기본값"


# ---------------------------------------------------------------- 기록 한 줄
@dataclass
class Event:
    when: datetime
    kind: str          # 상태 · 명령 · 로봇309 · AGV로그 · 연결 · PLC
    direction: str     # 차량→RCS · RCS→차량 · RCS→로봇 · 차량 · -
    channel: str
    text: str
    bad: bool = False  # 거절 · 오류 · 끊김 — 붉게


KINDS = ("상태", "명령", "로봇309", "AGV로그", "연결", "PLC")


def short(value) -> str:
    if isinstance(value, float):
        return f"{value:.3f}"
    if isinstance(value, str):
        return value if value and " " not in value else repr(value)
    return str(value)


def status_dict(msg) -> dict:
    """RobotStatus → 사전(position 은 position.x … 로 풀고 header 는 뺀다)."""
    out = {}
    for name in msg.get_fields_and_field_types():
        if name == "header":
            continue
        value = getattr(msg, name)
        if name == "position":
            for sub in value.get_fields_and_field_types():
                out[f"position.{sub}"] = getattr(value, sub)
            continue
        out[name] = value
    return out


def secured_checks(status: dict | None, online: bool, age_s: float | None) -> list[tuple[str, bool | None, str]]:
    """RCS 「차량 고정(309)」 판단 중 차량 상태로 보는 조건 — app.py _vehicle_secured 의 실제 차량 부분.

    (조건, 맞음/틀림/None=모름, 지금 값). RCS 는 여기에 더해 RCS 쪽 주행 · 리프트 · 아웃트리거 명령이
    진행 중이 아닌지도 본다(이 모니터에서는 안 보인다).
    """
    age = "-" if age_s is None else f"{age_s:.1f} s 전"
    checks: list[tuple[str, bool | None, str]] = [("차량 상태 수신(2 s 안)", bool(online), age)]
    if not status:
        return checks + [(name, None, "-") for name in (
            "hold = SET (아웃트리거 고정)", "state = STOP 또는 HOLD", "error_code = 0", "estop 아님",
            "수평(level_state) 0 아님")]
    code = int(status.get("error_code", 0) or 0)
    level = int(status.get("level_state", -1))
    return checks + [
        ("hold = SET (아웃트리거 고정)", status.get("hold") == "SET", short(status.get("hold", ""))),
        ("state = STOP 또는 HOLD", status.get("state") in ("STOP", "HOLD"), short(status.get("state", ""))),
        ("error_code = 0", code == 0, f"{code} {status.get('error_msg', '')}".strip()),
        ("estop 아님", not status.get("estop", False), str(bool(status.get("estop", False)))),
        ("수평(level_state) 0 아님", level != 0, {1: "1 맞음", 0: "0 안 맞음"}.get(level, f"{level} 모름")),
    ]


# ---------------------------------------------------------------- AGV 로그 파일 따라 읽기
LOG_LINE = re.compile(r"^(\d{4}-\d{2}-\d{2}) (\d{2}:\d{2}:\d{2}(?:\.\d+)?)\s+(SERVICE RX|SERVICE TX|TOPIC RX)\s+(\S+)\s+(.*)$")
MSG_REPR = re.compile(r"^[\w.]+\.(?:srv|msg)\.\w+?_(Request|Response)\((.*)\)$")


def parse_agv_log(line: str) -> Event | None:
    line = line.rstrip("\n")
    if not line.strip():
        return None
    m = LOG_LINE.match(line)
    if not m:
        return Event(datetime.now(), "AGV로그", "-", "rcs 로그", line.strip())
    day, clock, what, name, body = m.groups()
    try:
        when = datetime.fromisoformat(f"{day} {clock}")
    except ValueError:
        when = datetime.now()
    inner = MSG_REPR.match(body)
    if inner:
        body = inner.group(2)
    if what == "SERVICE RX":
        return Event(when, "AGV로그", "RCS→차량", name, f"요청 {body}")
    if what == "SERVICE TX":
        bad = "success=False" in body
        return Event(when, "AGV로그", "차량→RCS", name, f"{'거절' if bad else '응답'} {body}", bad=bad)
    return Event(when, "AGV로그", "→차량", name, body)


class AgvLogTail:
    """rcs_<오늘>.txt 를 따라 읽는다. 처음 열 때는 끝에서 몇 줄만 보여 준다."""

    BACKLOG = 30

    def __init__(self, directory: str) -> None:
        self.set_directory(directory)

    def set_directory(self, directory: str) -> None:
        self.directory = Path(os.path.expanduser(directory or DEFAULT_AGV_LOG_DIR))
        self.path: Path | None = None
        self.offset = 0

    def state(self) -> str:
        if not self.directory.is_dir():
            return f"폴더 없음 — {self.directory} (AGV 노드가 이 PC 에서 돌 때만 보인다)"
        path = self.directory / f"rcs_{date.today().isoformat()}.txt"
        return f"{path}" if path.exists() else f"오늘 파일 아직 없음 — {path}"

    def poll(self) -> list[Event]:
        path = self.directory / f"rcs_{date.today().isoformat()}.txt"
        if path != self.path:
            self.path, self.offset = path, -1
        if not path.exists():
            return []
        try:
            size = path.stat().st_size
            backlog = self.offset < 0 or size < self.offset
            start = 0 if backlog else self.offset
            if size == start:
                return []
            with path.open("rb") as handle:
                handle.seek(start)
                chunk = handle.read(size - start)
        except OSError:
            return []
        # 덜 써진 마지막 줄은 다음에 다시 읽는다.
        end = chunk.rfind(b"\n") + 1
        self.offset = start + end
        lines = chunk[:end].decode("utf-8", "replace").splitlines()
        if backlog:
            # 처음 열었다(또는 파일이 새로 만들어졌다) — 끝 쪽 몇 줄만.
            lines = lines[-self.BACKLOG:]
        return [e for e in (parse_agv_log(line) for line in lines) if e is not None]


# ---------------------------------------------------------------- ROS 쪽 (다른 스레드)
class RosSide:
    """구독한 값을 큐에 넣는다. Qt 쪽은 타이머로 꺼내 간다(스레드 사이에 위젯을 만지지 않는다)."""

    def __init__(self, namespace: str, domain: int) -> None:
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
        from std_msgs.msg import Bool, Int32
        from vehicle_interfaces.msg import RobotStatus

        self.queue: queue.Queue = queue.Queue()
        self.ns = namespace.strip("/")
        self._rclpy = rclpy
        rclpy.init(domain_id=domain)
        self.node = rclpy.create_node(f"vehicle_monitor_{os.getpid()}")
        n = self.node
        put = self.queue.put
        n.create_subscription(RobotStatus, self.topic("robot_status"),
                              lambda m: put(("status", status_dict(m), time.monotonic())), 10)
        job_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        n.create_subscription(DiagnosticStatus, self.topic("last_job_request"),
                              lambda m: put(("job", {"name": m.name, "level": int.from_bytes(m.level, "little")
                                                     if isinstance(m.level, bytes) else int(m.level),
                                                     "message": m.message,
                                                     "values": [(kv.key, kv.value) for kv in m.values]})), job_qos)
        n.create_subscription(Bool, self.topic("start_request"), lambda m: put(("start", bool(m.data))), 10)
        n.create_subscription(Bool, self.topic("robot_estop"), lambda m: put(("estop", bool(m.data))), 10)
        n.create_subscription(Int32, "/robot/command/vehicle_ready", lambda m: put(("ready", int(m.data))), 10)
        n.create_subscription(DiagnosticArray, "/diagnostics", self._on_diagnostics, 10)
        n.create_timer(2.0, self._graph)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(n)
        self.thread = threading.Thread(target=self._spin, daemon=True)
        self.thread.start()

    def topic(self, name: str) -> str:
        return f"/{self.ns}/{name}" if self.ns else f"/{name}"

    def _spin(self) -> None:
        try:
            self.executor.spin()
        except Exception:  # noqa: BLE001 — 끄는 중
            pass

    def _on_diagnostics(self, msg) -> None:
        for status in msg.status:
            if status.name == "steer_agv: PLC feedback":
                level = status.level
                level = int.from_bytes(level, "little") if isinstance(level, bytes) else int(level)
                self.queue.put(("plc", {"level": level, "message": status.message,
                                        "values": {kv.key: kv.value for kv in status.values}}))

    def _graph(self) -> None:
        """서비스를 내는 · 부르는 노드, robot_status 를 내는 · 받는 노드."""
        n = self.node
        me = n.get_name()
        prefix = self.topic("")
        servers: dict[str, list[str]] = {}
        clients: dict[str, list[str]] = {}
        try:
            nodes = n.get_node_names_and_namespaces()
        except Exception:  # noqa: BLE001
            return
        for name, namespace in nodes:
            if name == me:
                continue
            full = f"{namespace.rstrip('/')}/{name}"
            try:
                for service, _types in n.get_service_names_and_types_by_node(name, namespace):
                    if service.startswith(prefix):
                        servers.setdefault(service, []).append(full)
                for service, _types in n.get_client_names_and_types_by_node(name, namespace):
                    if service.startswith(prefix):
                        clients.setdefault(service, []).append(full)
            except Exception:  # noqa: BLE001 — 그 사이 사라진 노드
                continue
        status_topic = self.topic("robot_status")
        try:
            pubs = [f"{i.node_namespace.rstrip('/')}/{i.node_name}"
                    for i in n.get_publishers_info_by_topic(status_topic)]
            subs = [f"{i.node_namespace.rstrip('/')}/{i.node_name}"
                    for i in n.get_subscriptions_info_by_topic(status_topic) if i.node_name != me]
        except Exception:  # noqa: BLE001
            pubs, subs = [], []
        self.queue.put(("graph", {"servers": servers, "clients": clients,
                                  "status_pubs": pubs, "status_subs": subs}))

    def close(self) -> None:
        try:
            self.executor.shutdown()
            self.node.destroy_node()
            self._rclpy.try_shutdown()
        except Exception:  # noqa: BLE001
            pass


# ---------------------------------------------------------------- 화면
def build_window(ns: str, domain_text: str, agv_log_dir: str, ros: RosSide | None):
    from PyQt6.QtCore import Qt, QTimer
    from PyQt6.QtGui import QColor
    from PyQt6.QtWidgets import (
        QAbstractItemView, QCheckBox, QFileDialog, QHBoxLayout, QHeaderView, QLabel, QLineEdit, QMainWindow,
        QPushButton, QSplitter, QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget,
    )

    GOOD, BAD, UNKNOWN, CHANGED = QColor("#198754"), QColor("#D32F2F"), QColor("#607080"), QColor("#FFF1C2")

    def table(headers: list[str]) -> QTableWidget:
        t = QTableWidget(0, len(headers))
        t.setHorizontalHeaderLabels(headers)
        t.setEditTriggers(QAbstractItemView.EditTrigger.NoEditTriggers)
        t.setSelectionBehavior(QAbstractItemView.SelectionBehavior.SelectRows)
        t.verticalHeader().setVisible(False)
        t.verticalHeader().setDefaultSectionSize(22)
        t.horizontalHeader().setStretchLastSection(True)
        return t

    def cell(text: str, color: QColor | None = None) -> QTableWidgetItem:
        item = QTableWidgetItem(text)
        if color is not None:
            item.setForeground(color)
        return item

    class MonitorWindow(QMainWindow):
        def __init__(self) -> None:
            super().__init__()
            self.setWindowTitle(f"차량 통신 모니터 — /{ns} (시험용 · 구독만)")
            self.resize(1280, 860)
            self.ros = ros
            self.events: list[Event] = []
            self.status: dict | None = None
            self.status_at: float | None = None
            self.status_rate: list[float] = []
            self.online = False
            self.ready: int | None = None
            self.estop: bool | None = None
            self.plc: dict | None = None
            self.started = time.monotonic()
            self.changed_at: dict[str, float] = {}
            self.rows: dict[str, int] = {}
            self.tail = AgvLogTail(agv_log_dir)

            root = QWidget(); self.setCentralWidget(root)
            layout = QVBoxLayout(root); layout.setContentsMargins(10, 10, 10, 10); layout.setSpacing(6)
            self.head = QLabel(); self.head.setTextFormat(Qt.TextFormat.RichText)
            self.sub = QLabel(); self.sub.setStyleSheet("color:#607080"); self.sub.setWordWrap(True)
            layout.addWidget(self.head); layout.addWidget(self.sub)

            vsplit = QSplitter(Qt.Orientation.Vertical); layout.addWidget(vsplit, 1)
            hsplit = QSplitter(Qt.Orientation.Horizontal); vsplit.addWidget(hsplit)

            # 왼쪽: 차량 상태 전부
            left = QWidget(); lv = QVBoxLayout(left); lv.setContentsMargins(0, 0, 0, 0)
            lv.addWidget(QLabel("<b>차량 상태</b> (robot_status — 바뀐 칸은 2 초 동안 노랗게)"))
            self.status_table = table(["항목", "값"])
            self.status_table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
            lv.addWidget(self.status_table)
            hsplit.addWidget(left)

            # 오른쪽: 차량 고정 판단 · PLC · ROS 연결
            right = QWidget(); rv = QVBoxLayout(right); rv.setContentsMargins(0, 0, 0, 0)
            rv.addWidget(QLabel("<b>차량 고정(로봇 레지스터 309)</b> — RCS 판단 중 차량 상태로 보는 조건"))
            self.secured_table = table(["조건", "판정", "지금 값"])
            self.secured_table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
            rv.addWidget(self.secured_table, 3)
            self.ready_label = QLabel(); self.ready_label.setTextFormat(Qt.TextFormat.RichText)
            rv.addWidget(self.ready_label)
            note = QLabel("RCS 는 여기에 더해 자기가 보낸 주행 · 리프트 · 아웃트리거 명령이 진행 중이 아닌지도 봅니다"
                          "(이 모니터에서는 안 보임). 위 조건이 다 맞는데 309 가 0 이면 그쪽입니다.")
            note.setStyleSheet("color:#607080"); note.setWordWrap(True); rv.addWidget(note)
            self.plc_label = QLabel(); self.plc_label.setWordWrap(True); self.plc_label.setTextFormat(Qt.TextFormat.RichText)
            rv.addWidget(self.plc_label)
            rv.addWidget(QLabel("<b>ROS 연결</b> — 서비스를 내는 노드 · 부르는 노드"))
            self.graph_table = table(["이름", "내는 쪽", "부르는 쪽 · 받는 쪽"])
            self.graph_table.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
            rv.addWidget(self.graph_table, 4)
            hsplit.addWidget(right)
            hsplit.setSizes([520, 760])

            # 아래: 기록
            bottom = QWidget(); bv = QVBoxLayout(bottom); bv.setContentsMargins(0, 0, 0, 0)
            bar = QHBoxLayout(); bv.addLayout(bar)
            bar.addWidget(QLabel("<b>주고받은 기록</b>"))
            self.kind_boxes: dict[str, QCheckBox] = {}
            for kind in KINDS:
                box = QCheckBox(kind); box.setChecked(True); box.toggled.connect(self.refilter)
                self.kind_boxes[kind] = box; bar.addWidget(box)
            self.search = QLineEdit(); self.search.setPlaceholderText("찾기 (채널 · 내용)")
            self.search.textChanged.connect(self.refilter); bar.addWidget(self.search, 1)
            self.follow = QCheckBox("자동 스크롤"); self.follow.setChecked(True); bar.addWidget(self.follow)
            clear = QPushButton("지우기"); clear.clicked.connect(self.clear); bar.addWidget(clear)
            save = QPushButton("저장"); save.clicked.connect(self.save); bar.addWidget(save)
            self.log_table = table(["시각", "구분", "방향", "채널", "내용"])
            header = self.log_table.horizontalHeader()
            for col in range(4):
                header.setSectionResizeMode(col, QHeaderView.ResizeMode.ResizeToContents)
            bv.addWidget(self.log_table)
            logbar = QHBoxLayout(); bv.addLayout(logbar)
            logbar.addWidget(QLabel("AGV 노드 로그 폴더"))
            self.log_dir = QLineEdit(agv_log_dir); self.log_dir.editingFinished.connect(
                lambda: self.tail.set_directory(self.log_dir.text()))
            logbar.addWidget(self.log_dir, 1)
            self.log_state = QLabel(); self.log_state.setStyleSheet("color:#607080"); logbar.addWidget(self.log_state, 2)
            vsplit.addWidget(bottom)
            vsplit.setSizes([470, 390])

            self.domain_text = domain_text
            self.graph: dict = {}
            self.add(Event(datetime.now(), "연결", "-", "모니터",
                           f"시작 — {domain_text} · 네임스페이스 /{ns}" + ("" if ros else " · ROS 없음(화면만)")))
            self.timer = QTimer(self); self.timer.setInterval(100); self.timer.timeout.connect(self.tick)
            self.timer.start()
            self.slow = QTimer(self); self.slow.setInterval(500); self.slow.timeout.connect(self.slow_tick)
            self.slow.start()
            self.refresh_panels()

        # ---- 큐 → 화면 ------------------------------------------------------
        def tick(self) -> None:
            if self.ros is None:
                return
            for _ in range(500):
                try:
                    item = self.ros.queue.get_nowait()
                except queue.Empty:
                    break
                self.handle(item)

        def handle(self, item: tuple) -> None:
            kind = item[0]
            if kind == "status":
                self.on_status(item[1], item[2])
            elif kind == "job":
                self.on_job(item[1])
            elif kind == "start":
                # 상태 주기로 늘 오므로 바뀔 때만 남긴다(2026-12-11 Bool 판).
                if item[1] != getattr(self, "auto_ready", None):
                    self.add(Event(datetime.now(), "상태", "차량→RCS", self.topic("start_request"),
                                   "자동 운전 대기(DM031 1)" if item[1] else "외부 정지 — 자동 운전 불가(DM031 0)",
                                   bad=not item[1]))
                self.auto_ready = item[1]
            elif kind == "estop":
                if item[1] != self.estop:
                    self.add(Event(datetime.now(), "상태", "차량", self.topic("robot_estop"),
                                   f"비상정지 {'눌림' if item[1] else '풀림'}", bad=item[1]))
                self.estop = item[1]
            elif kind == "ready":
                if item[1] != self.ready:
                    reason = self.first_failure()
                    text = f"{self.ready if self.ready is not None else '?'} → {item[1]}"
                    if item[1] == 0 and reason:
                        text += f"   (차량 쪽에서 틀린 조건: {reason})"
                    self.add(Event(datetime.now(), "로봇309", "RCS→로봇", "/robot/command/vehicle_ready", text,
                                   bad=item[1] == 0))
                self.ready = item[1]
                self.refresh_panels()
            elif kind == "plc":
                old = self.plc
                self.plc = item[1]
                if old is None or (old["level"], old["message"]) != (item[1]["level"], item[1]["message"]):
                    self.add(Event(datetime.now(), "PLC", "차량", "/diagnostics",
                                   f"PLC {self.level_text(item[1]['level'])} — {item[1]['message']}",
                                   bad=item[1]["level"] >= 2))
                self.refresh_panels()
            elif kind == "graph":
                self.on_graph(item[1])

        def topic(self, name: str) -> str:
            return f"/{ns}/{name}" if ns else f"/{name}"

        @staticmethod
        def level_text(level: int) -> str:
            return {0: "OK", 1: "WARN", 2: "ERROR", 3: "STALE"}.get(level, str(level))

        def on_status(self, status: dict, at: float) -> None:
            first = self.status is None or not self.online
            old = self.status or {}
            self.status, self.status_at = status, at
            self.status_rate = [t for t in self.status_rate if at - t < 5.0] + [at]
            if not self.online:
                self.online = True
            if first:
                fields = " ".join(f"{k}={short(status.get(k, ''))}" for k in WATCH_FIELDS if k in status)
                self.add(Event(datetime.now(), "연결", "차량→RCS", self.topic("robot_status"), f"상태 받기 시작 — {fields}"))
            else:
                changes = [f"{k} {short(old.get(k, ''))}→{short(status.get(k, ''))}"
                           for k in WATCH_FIELDS if k in status and old.get(k) != status.get(k)]
                if changes:
                    bad = (int(status.get("error_code", 0) or 0) != 0 or status.get("state") == "ERROR"
                           or bool(status.get("estop")))
                    self.add(Event(datetime.now(), "상태", "차량→RCS", self.topic("robot_status"),
                                   " · ".join(changes), bad=bad))
            now = time.monotonic()
            for key, value in status.items():
                if key in old and old[key] != value:
                    self.changed_at[key] = now
            self.fill_status()

        def on_job(self, job: dict) -> None:
            values = " ".join(f"{k}={v}" for k, v in job["values"])
            ok = job["level"] == 0
            early = time.monotonic() - self.started < 3.0
            text = f"{'접수' if ok else '거절'} — {job['message']}   |  {values}"
            if early:
                text += "   (모니터를 켜기 전 마지막 요청일 수 있음)"
            self.add(Event(datetime.now(), "명령", "RCS→차량", job["name"] or self.topic("last_job_request"),
                           text, bad=not ok))

        def on_graph(self, graph: dict) -> None:
            self.graph = graph
            t = self.graph_table
            rows = [(f"topic {self.topic('robot_status')}", graph.get("status_pubs", []), graph.get("status_subs", []))]
            for name in SERVICES:
                full = self.topic(name)
                rows.append((f"srv {full}", graph["servers"].get(full, []), graph["clients"].get(full, [])))
            t.setRowCount(len(rows))
            for r, (name, servers, clients) in enumerate(rows):
                color = BAD if len(servers) != 1 else None
                t.setItem(r, 0, cell(name))
                t.setItem(r, 1, cell(", ".join(servers) or "없음", color))
                t.setItem(r, 2, cell(", ".join(clients) or "-"))
            self.refresh_header()

        # ---- 표 · 칸 --------------------------------------------------------
        def fill_status(self) -> None:
            status = self.status or {}
            t = self.status_table
            now = time.monotonic()
            for key, value in status.items():
                row = self.rows.get(key)
                if row is None:
                    row = self.rows[key] = t.rowCount()
                    t.insertRow(row)
                    t.setItem(row, 0, cell(key))
                item = cell(short(value))
                if now - self.changed_at.get(key, -99.0) < 2.0:
                    item.setBackground(CHANGED)
                t.setItem(row, 1, item)

        def first_failure(self) -> str:
            age = None if self.status_at is None else time.monotonic() - self.status_at
            for name, ok, value in secured_checks(self.status, self.online, age):
                if ok is False:
                    return f"{name} (지금 {value})"
            return ""

        def refresh_panels(self) -> None:
            age = None if self.status_at is None else time.monotonic() - self.status_at
            checks = secured_checks(self.status, self.online, age)
            t = self.secured_table
            t.setRowCount(len(checks))
            for r, (name, ok, value) in enumerate(checks):
                t.setItem(r, 0, cell(name))
                t.setItem(r, 1, cell({True: "맞음", False: "아님", None: "모름"}[ok],
                                     {True: GOOD, False: BAD, None: UNKNOWN}[ok]))
                t.setItem(r, 2, cell(value))
            vehicle_ok = all(ok for _n, ok, _v in checks)
            ready = "아직 못 받음 (RCS 가 안 떠 있거나 다른 도메인)" if self.ready is None else str(self.ready)
            color = "#607080" if self.ready is None else ("#198754" if self.ready == 1 else "#D32F2F")
            self.ready_label.setText(
                f"차량 쪽 조건: <b style='color:{'#198754' if vehicle_ok else '#D32F2F'}'>"
                f"{'다 맞음' if vehicle_ok else '안 맞음'}</b> &nbsp;·&nbsp; RCS → 로봇 vehicle_ready(309): "
                f"<b style='color:{color}'>{ready}</b>")
            if self.plc is None:
                self.plc_label.setText("<b>PLC</b> — /diagnostics 「steer_agv: PLC feedback」 아직 없음")
            else:
                v = self.plc["values"]
                keys = ("mode", "state", "outrig", "error_code", "estop", "auto_ready", "life")
                extra = " · ".join(f"{k} {v[k]}" for k in keys if k in v)
                color = "#198754" if self.plc["level"] == 0 else "#D32F2F"
                self.plc_label.setText(
                    f"<b>PLC</b> <span style='color:{color}'>{self.level_text(self.plc['level'])}</span> — "
                    f"{self.plc['message'] or '-'}<br><span style='color:#607080'>{extra}</span>")

        def refresh_header(self) -> None:
            if self.status_at is None:
                link = "<b style='color:#D32F2F'>● 차량 상태 안 옴</b>"
            else:
                age = time.monotonic() - self.status_at
                hz = max(0, len(self.status_rate) - 1) / 5.0
                color = "#198754" if self.online else "#D32F2F"
                link = (f"<b style='color:{color}'>● {'상태 수신 중' if self.online else '상태 끊김'}</b> "
                        f"({hz:.1f} Hz · 마지막 {age:.1f} s 전)")
            pubs = self.graph.get("status_pubs") or []
            self.head.setText(f"{link} &nbsp; robot_status 내는 노드: <b>{', '.join(pubs) or '없음'}</b>")
            warn = "  ※ 차량 노드가 둘 이상 — RCS 명령이 양쪽에 갑니다." if len(pubs) > 1 else ""
            self.sub.setText(f"{self.domain_text} · 네임스페이스 /{ns} · 구독만 합니다(아무것도 보내지 않음).{warn}")

        def slow_tick(self) -> None:
            if self.status_at is not None and self.online and time.monotonic() - self.status_at >= STALE_S:
                self.online = False
                self.add(Event(datetime.now(), "연결", "차량→RCS", self.topic("robot_status"),
                               f"상태가 {STALE_S:g} s 넘게 안 옵니다 — 차량 노드 · 네트워크 · 도메인 확인", bad=True))
            now = time.monotonic()
            if any(now - t < 2.6 for t in self.changed_at.values()):
                self.fill_status()           # 노란 칸 되돌리기
            self.refresh_panels()
            self.refresh_header()
            for event in self.tail.poll():
                self.add(event)
            self.log_state.setText(self.tail.state())

        # ---- 기록 -------------------------------------------------------------
        def visible(self, e: Event) -> bool:
            if not self.kind_boxes[e.kind].isChecked():
                return False
            needle = self.search.text().strip().lower()
            return not needle or needle in e.channel.lower() or needle in e.text.lower()

        def add(self, e: Event) -> None:
            self.events.append(e)
            if len(self.events) > MAX_ROWS:
                del self.events[: len(self.events) - MAX_ROWS]
            if hasattr(self, "log_table") and self.visible(e):
                self.append_row(e)
                if self.log_table.rowCount() > MAX_ROWS:
                    self.log_table.removeRow(0)
                if self.follow.isChecked():
                    self.log_table.scrollToBottom()

        def append_row(self, e: Event) -> None:
            t = self.log_table
            r = t.rowCount()
            t.insertRow(r)
            color = BAD if e.bad else None
            for c, text in enumerate((e.when.strftime("%H:%M:%S.%f")[:-3], e.kind, e.direction, e.channel, e.text)):
                t.setItem(r, c, cell(text, color))

        def refilter(self) -> None:
            self.log_table.setRowCount(0)
            for e in self.events:
                if self.visible(e):
                    self.append_row(e)
            if self.follow.isChecked():
                self.log_table.scrollToBottom()

        def clear(self) -> None:
            self.events.clear()
            self.log_table.setRowCount(0)

        def save(self) -> None:
            default = str(Path.home() / f"vehicle_monitor_{datetime.now():%Y%m%d_%H%M%S}.txt")
            path, _ = QFileDialog.getSaveFileName(self, "기록 저장", default, "텍스트 (*.txt)")
            if path:
                self.write(path)

        def write(self, path: str) -> None:
            with open(path, "w", encoding="utf-8") as handle:
                handle.write("시각\t구분\t방향\t채널\t내용\n")
                for e in self.events:
                    handle.write(f"{e.when:%Y-%m-%d %H:%M:%S.%f}"[:-3] +
                                 f"\t{e.kind}\t{e.direction}\t{e.channel}\t{e.text}\n")
            self.add(Event(datetime.now(), "연결", "-", "모니터", f"기록을 저장했습니다 — {path}"))

        def closeEvent(self, event) -> None:  # noqa: N802
            self.timer.stop(); self.slow.stop()
            if self.ros is not None:
                self.ros.close()
            super().closeEvent(event)

    return MonitorWindow()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="차량 노드 통신 모니터(시험용 · 구독만)")
    parser.add_argument("--ns", default=os.environ.get("SMR_VEHICLE_NS", "vehicle"),
                        help="차량 네임스페이스(기본 vehicle — AGV 노드는 /vehicle 고정)")
    parser.add_argument("--domain", type=int, default=None, help="ROS 도메인 ID(기본: 환경 → RCS 설정 → 0)")
    parser.add_argument("--agv-log-dir", default=DEFAULT_AGV_LOG_DIR,
                        help=f"AGV 노드 debug_log_dir — rcs_<날짜>.txt 를 따라 읽는다(기본 {DEFAULT_AGV_LOG_DIR})")
    args = parser.parse_args(argv)

    domain, source = resolve_domain(args.domain)
    # RCS 와 같은 Fast DDS 설정(WSL 미러 네트워크에서 같은 PC 노드끼리 통하게) — 이미 있으면 그대로.
    if not os.environ.get("FASTRTPS_DEFAULT_PROFILES_FILE") and FASTDDS_PROFILE.exists():
        os.environ["FASTRTPS_DEFAULT_PROFILES_FILE"] = str(FASTDDS_PROFILE)

    from PyQt6.QtWidgets import QApplication
    app = QApplication(sys.argv[:1])
    ros = None
    try:
        ros = RosSide(args.ns, domain)
    except ImportError as exc:
        print(f"[경고] ROS · vehicle_interfaces 를 불러오지 못했습니다 — 워크스페이스를 source 하세요: {exc}")
    window = build_window(args.ns.strip("/"), f"ROS 도메인 {domain}({source})", args.agv_log_dir, ros)
    window.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
