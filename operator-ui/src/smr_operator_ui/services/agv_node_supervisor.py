"""AGV 제어 노드(AGV 담당 steer_agv — QUAD_STEER_AGV_CONTROLLER)를 RCS 가 직접 띄우고 거둔다 (2026-11-24).

로봇 제어 노드(robot_node_supervisor)와 같은 방식이다 — RCS 의 자식 프로세스라 RCS 와 같은 ROS 도메인 ·
환경으로 뜨고(따로 띄울 때 ROS_DOMAIN_ID 가 달라 「차량 서비스가 없습니다」가 나던 일을 막는다), RCS 가
어떻게 죽든 같이 죽는다(PR_SET_PDEATHSIG).

  실행   <install>/lib/steer_agv_controller_py/agv_controller --ros-args
           --params-file <share>/steer_agv_bringup/config/controller.yaml
           -p plc_enabled:=true -p plc_host:=<PLC 주소> -p plc_port:=<포트>
           -p plc_writes_enabled:=<쓰기> -p debug_ui:=<조작 패널> -p debug_log_dir:=~/.ros/log/steer_agv_debug
           -p camera_required:=<마커 노드를 함께 띄우면 true>
           -p max_lift_height:=<차량 설정 「리프트 한계 높이」 m>
         AGV 담당 실행 커맨드(src/agv_controller/steer_agv/command — ros2 launch steer_agv_bringup controller.launch.py …)의
         agv_controller 와 같다. 런치가 같이 띄우는 robot_state_publisher(TF · RViz 용)는 RCS 에 필요 없어 안 띄운다.
  안 띄움 - 차량 제어가 「ROS 차량 노드 고정」이 아니거나 AGV 제어 노드가 「외부」일 때
         - 이 PC 에 agv_controller 가 이미 돌거나, 다른 노드(다른 PC 의 AGV 노드 · vehicle_sim)가
           vehicle/robot_status 를 이미 내고 있을 때 — /vehicle/* 를 둘이 열면 명령이 엇갈린다
  기록   ~/.ros/log/smr_agv_controller.log (띄울 때마다 새로). 바로 죽으면 마지막 줄을 알린다.
  마커   곡판 ALIGN 은 마커 노드의 관측이 있어야 받는다(AGV 2026-11-30 판). 그래서 컨트롤러와 함께
         robot_state_publisher(URDF robot_3.xacro — 카메라 장착 TF, cam_mount_rpy)와
         steer_agv_marker/marker_localizer(웹캠 · 보정 파일 · 마커 ID)도 띄운다 — 런치(controller.launch.py
         marker_camera:=true)가 띄우는 것과 같다. 둘이 못 떠도 컨트롤러는 그대로 돈다(ALIGN 만 안 된다).
         런치의 marker_camera:=true 는 컨트롤러에 camera_required:=true 도 넘긴다(AGV 12-01 판 — 마커 노드의
         /vehicle/marker_camera/available 가 camera_frame_timeout 넘게 안 오면 오류 703 CAMERA_VIDEO_LOST).
         RCS 도 마커 노드를 띄울 때 같이 넘긴다(2026-12-02 — 예전에는 빠져 카메라가 끊겨도 703 이 안 났다).
         기록은 ~/.ros/log/smr_agv_marker.log · smr_agv_rsp.log.

연결권 넘기기(2026-12-10): 바탕화면 「AGV 테스트 PLC」(tools/linux_launchers/run_agv_test_plc.sh)는 AGV 담당 실행
명령(ros2 launch steer_agv_bringup controller.launch.py … debug_ui:=true)으로 컨트롤러 · 마커 노드를 띄워 PC ↔ PLC
주고받기를 조작 패널로 본다. PLC 연결과 마커 카메라는 하나만 쥘 수 있어, 띄우기 전에 HANDOVER_PATH 에 자기
프로세스 번호를 적고 RCS 가 내려놓기를 기다린다. RCS 는 자기 노드 · 마커 노드를 거두고(작업 · 차량이 움직이는
중이면 끝날 때까지 미룬다) HANDOVER_REPLY_PATH 에 답한다. 차량 명령 · 상태는 같은 /vehicle/* 로 그 노드와 그대로
주고받는다. 창을 닫아 요청 파일이 없어지면(또는 그 프로세스가 죽으면) RCS 가 다시 띄워 돌려받는다.

외부 PC 에서 시험할 때: 이 노드는 RCS 와 같은 ROS_DOMAIN_ID 로 네트워크에 열린다(ROS_LOCALHOST_ONLY 가 1 이
아니면). 다른 PC 에서 같은 도메인으로 `ros2 topic echo /vehicle/robot_status` · AGV 담당 조작 패널
(`ros2 run steer_agv_operator_ui operator_ui`)로 붙어 본다.
"""

from __future__ import annotations

import os
import subprocess
import time
from pathlib import Path
from typing import Callable

from PyQt6.QtCore import QObject, QTimer, pyqtSignal

from smr_operator_ui.services.robot_node_supervisor import _die_with_parent

EXECUTABLE = "agv_controller"
PACKAGE = "steer_agv_controller_py"
BRINGUP = "steer_agv_bringup"
LOG_PATH = Path.home() / ".ros" / "log" / "smr_agv_controller.log"
#: 이 PC 의 가상 PLC 에 붙을 때만 늘리는 대기 한도 [s] — PC 가 바쁘면 응답이 0.2 초를 넘겨 701 이 났다(2026-12-30).
#: 실제 PLC 는 노드 기본값(응답 0.2 · 피드백 0.5 · LIFE 3 · 명령 0.25)을 그대로 쓴다.
LOOPBACK_HOSTS = ("127.0.0.1", "localhost")
SIM_TIMEOUTS = {"plc_response_timeout": 2.0, "plc_feedback_timeout": 3.0, "plc_life_timeout": 5.0,
                "command_timeout": 1.0}
#: AGV 노드의 일별 PLC · 주행 기록 폴더(debug_log_dir). 노드 기본값은 AGV 개발자 PC 경로
#: (/home/rnd08/…)라 이 PC 에서는 「로그 저장 실패 … Permission denied」가 쏟아진다 — 띄울 때 바꿔 준다.
DEBUG_LOG_DIR = Path.home() / ".ros" / "log" / "steer_agv_debug"

#: 마커 노드 · 카메라 TF (2026-11-30).
MARKER_PACKAGE, MARKER_EXECUTABLE = "steer_agv_marker", "marker_localizer"
DESCRIPTION = "steer_agv_description"
MARKER_LOG = Path.home() / ".ros" / "log" / "smr_agv_marker.log"
RSP_LOG = Path.home() / ".ros" / "log" / "smr_agv_rsp.log"
RSP_PARAMS = Path.home() / ".ros" / "smr_agv_rsp_params.yaml"
#: 카메라 장착 각도(rad, 차체 왼쪽을 본다) — controller.launch.py 기본값.
CAM_MOUNT_RPY = "0 0 1.5707963267948966"
#: 마커 카메라 장치 기본값 — 현장 PC 의 udev 고정 이름(AGV 담당 실행 명령 device:=/dev/camera_qr, 2026-12-02).
#: /dev/videoN 번호는 꽂는 순서로 바뀌어 다른 카메라를 열 수 있다.
MARKER_DEVICE = "/dev/camera_qr"
#: 예전 기본값 — 저장값이 이것이고 /dev/camera_qr 가 있으면 그쪽을 쓴다(예전 기본값이 남은 PC 에서 703).
OLD_MARKER_DEVICE = "/dev/video2"
#: 보정 파일을 비워 두면 찾는 자리 — AGV 담당이 ChArUco 로 잰 1152×864 웹캠 보정값(설치본에 안 들어간다).
MARKER_CALIBRATION = (Path("src") / "agv_controller" / "steer_agv" / "steer_agv_marker" / "config"
                      / "camera_1152x864.yaml")
#: 연결권 넘기기 요청(「AGV 테스트 PLC」 실행 스크립트의 프로세스 번호) · RCS 의 답(released / wait <까닭>).
HANDOVER_PATH = Path.home() / ".ros" / "smr_agv_handover"
HANDOVER_REPLY_PATH = Path.home() / ".ros" / "smr_agv_handover.reply"


class AgvNodeSupervisor(QObject):
    """AGV 제어 노드 프로세스를 켜고 끈다."""

    activity = pyqtSignal(str)
    #: 상태 글(연결 설정 화면에 보인다) — 바뀔 때마다.
    state_changed = pyqtSignal(str)

    #: 띄운 뒤 이만큼 안에 죽으면 「바로 죽었다」로 보고 기록 끝줄을 알린다 [ms].
    WATCH_MS = 2000

    def __init__(self, parent: QObject | None = None) -> None:
        super().__init__(parent)
        self._process: subprocess.Popen | None = None
        #: 우리가 컨트롤러를 띄운 시각(monotonic). 안 띄웠으면 None — 앱이 시작 직후 카메라 703 을 리셋하는 데 쓴다.
        self.started_at: float | None = None
        self._log = None
        self.plc_host = "192.168.11.10"
        self.plc_port = 8501
        self.writes = True
        self.panel = False
        #: 리프트 상한 [m] — AGV 노드 max_lift_height(기본 1.5 m, 읽기 전용이라 띄울 때만). RCS 차량 설정
        #: 「리프트 한계 높이」를 넘긴다(2026-11-24 — 실제 리프트는 5000 mm). None 이면 노드 기본값.
        self.max_lift_m: float | None = None
        #: 다른 노드가 이미 차량 상태를 내는가(앱이 넣는다 — vehicle/robot_status 발행자 수 · 수신).
        self.external_present: Callable[[], bool] = lambda: False
        #: 마커 노드(곡판 ALIGN) — 카메라 장치 · 보정 파일(비우면 워크스페이스에서 찾음) · 마커 ID.
        self.marker_enabled = True
        self.marker_device = MARKER_DEVICE
        self.marker_calibration = ""
        self.marker_id = 0
        #: 연결권 넘기기 요청 · 답 파일(시험에서 바꿔 끼운다).
        self.handover_path = HANDOVER_PATH
        self.reply_path = HANDOVER_REPLY_PATH
        self._reply = ""
        self._helpers: dict[str, tuple[subprocess.Popen, object, Path]] = {}
        self._helper_dead: set[str] = set()
        self._state = "꺼짐"
        self._watch = QTimer(self)
        self._watch.setInterval(self.WATCH_MS)
        self._watch.timeout.connect(self._check)

    # ------------------------------------------------------------------ 상태
    @property
    def running(self) -> bool:
        return self._process is not None and self._process.poll() is None

    @property
    def state(self) -> str:
        return self._state

    @property
    def pid(self) -> int | None:
        """우리가 띄운 노드의 프로세스 번호(안 돌면 None)."""
        process = self._process
        return process.pid if process is not None and process.poll() is None else None

    def _set_state(self, text: str) -> None:
        if text != self._state:
            self._state = text
            self.state_changed.emit(text)

    def endpoint(self) -> str:
        return f"{self.plc_host}:{self.plc_port}"

    @staticmethod
    def _find(relative: str) -> Path | None:
        for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
            if prefix:
                candidate = Path(prefix) / relative
                if candidate.is_file():
                    return candidate
        return None

    def command(self) -> list[str] | None:
        """띄울 명령. 실행 파일을 못 찾으면 None(워크스페이스를 소싱하지 않았거나 빌드 전)."""
        exe = self._find(f"lib/{PACKAGE}/{EXECUTABLE}")
        if exe is None or not os.access(exe, os.X_OK):
            return None
        args = [str(exe), "--ros-args"]
        params = self._find(f"share/{BRINGUP}/config/controller.yaml")
        if params is not None:
            args += ["--params-file", str(params)]

        def flag(value: bool) -> str:
            return "true" if value else "false"

        for name, value in (("plc_enabled", "true"), ("plc_host", self.plc_host),
                            ("plc_port", str(int(self.plc_port))),
                            ("plc_writes_enabled", flag(self.writes)), ("debug_ui", flag(self.panel)),
                            ("debug_log_dir", str(DEBUG_LOG_DIR))):
            args += ["-p", f"{name}:={value}"]
        if self.plc_host in LOOPBACK_HOSTS:
            for name, value in SIM_TIMEOUTS.items():
                args += ["-p", f"{name}:={value}"]
        # 마커 노드를 함께 띄우면 카메라 감시도 켠다 — 런치 marker_camera:=true 와 같다(2026-12-02).
        # 마커 노드를 못 띄우는 구성(보정 파일 없음 · 미설치 · 끔)이면 켜지 않는다 — 켜면 703 으로 차량이 선다.
        camera = self.marker_enabled and self.marker_command() is not None
        args += ["-p", f"camera_required:={flag(camera)}"]
        if self.max_lift_m is not None and self.max_lift_m > 0:
            # 실수로 넘겨야 한다 — 노드가 1.5(float)로 선언해 "5" 처럼 정수로 주면 타입이 달라 뜨지 않는다.
            args += ["-p", f"max_lift_height:={float(self.max_lift_m):.3f}"]
        return args

    # ------------------------------------------------------------------ 마커 · 카메라 TF
    def marker_calibration_path(self) -> Path | None:
        """마커 노드의 카메라 보정 파일. 칸이 비면 워크스페이스 src/agv_controller/steer_agv/…/camera_1152x864.yaml."""
        if self.marker_calibration.strip():
            path = Path(self.marker_calibration.strip()).expanduser()
            return path if path.is_file() else None
        for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
            prefix_path = Path(prefix)
            if prefix_path.name != MARKER_PACKAGE:
                continue
            candidate = prefix_path.parent.parent / MARKER_CALIBRATION      # <ws>/install/<pkg> → <ws>
            if candidate.is_file():
                return candidate
        return None

    def rsp_command(self) -> list[str] | None:
        """카메라 TF 를 내는 robot_state_publisher — URDF 는 xacro 로 만들어 파라미터 파일에 넣는다."""
        exe = self._find("lib/robot_state_publisher/robot_state_publisher")
        urdf = self._find(f"share/{DESCRIPTION}/urdf/robot_3.xacro")
        if exe is None or urdf is None:
            return None
        try:
            import xacro
            import yaml

            xml = xacro.process_file(str(urdf), mappings={"cam_mount_rpy": CAM_MOUNT_RPY}).toxml()
            RSP_PARAMS.parent.mkdir(parents=True, exist_ok=True)
            RSP_PARAMS.write_text(yaml.safe_dump(
                {"robot_state_publisher": {"ros__parameters": {"robot_description": xml}}},
                allow_unicode=True), encoding="utf-8")
        except Exception:  # noqa: BLE001 — xacro · yaml 이 없거나 URDF 가 깨졌다
            return None
        return [str(exe), "--ros-args", "--params-file", str(RSP_PARAMS)]

    def camera_device(self) -> str:
        """마커 노드에 넘길 카메라 장치. 예전 기본값(/dev/video2)이 남아 있고 /dev/camera_qr 가 있으면 그쪽.

        2026-12-02 현장 — AGV 담당 명령(device:=/dev/camera_qr)으로는 되고 RCS(/dev/video2)로는 카메라 영상이
        안 들어와 703 이 났다. 일부러 다른 장치를 적었으면 그대로 쓴다.
        """
        device = (self.marker_device or "").strip() or MARKER_DEVICE
        if device == OLD_MARKER_DEVICE and Path(MARKER_DEVICE).exists():
            return MARKER_DEVICE
        return device

    def marker_command(self) -> list[str] | None:
        exe = self._find(f"lib/{MARKER_PACKAGE}/{MARKER_EXECUTABLE}")
        calibration = self.marker_calibration_path()
        if exe is None or calibration is None:
            return None
        return [str(exe), "--ros-args", "-p", f"device:={self.camera_device()}",
                "-p", f"calibration_file:={calibration}", "-p", f"marker_id:={int(self.marker_id)}"]

    def _start_helpers(self) -> list[str]:
        """카메라 TF · 마커 노드를 띄운다. 못 띄운 것의 까닭 목록."""
        problems: list[str] = []
        self._helper_dead.clear()
        if not self.marker_enabled:
            return problems
        for name, command, log_path in (("카메라 TF", self.rsp_command(), RSP_LOG),
                                        ("마커 노드", self.marker_command(), MARKER_LOG)):
            if command is None:
                if name == "마커 노드" and self.marker_calibration_path() is None:
                    problems.append("마커 노드 — 카메라 보정 파일을 찾지 못했습니다(연결 설정 「마커 보정 파일」)")
                else:
                    problems.append(f"{name} — 실행 파일 · URDF 를 찾지 못했습니다")
                continue
            try:
                log = open(log_path, "w", encoding="utf-8")        # noqa: SIM115 — 자식이 쓰는 동안 연다
                process = subprocess.Popen(
                    command, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                    start_new_session=True, preexec_fn=_die_with_parent, env=os.environ.copy())
            except OSError as exc:
                problems.append(f"{name} — {exc}")
                continue
            self._helpers[name] = (process, log, log_path)
        return problems

    def _stop_helpers(self, timeout: float = 5.0) -> None:
        helpers, self._helpers = self._helpers, {}
        for process, log, _path in helpers.values():
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=timeout)
                except subprocess.TimeoutExpired:
                    process.kill()
            log.close()

    @property
    def marker_running(self) -> bool:
        helper = self._helpers.get("마커 노드")
        return helper is not None and helper[0].poll() is None

    @staticmethod
    def local_pids(exclude: int | None = None) -> list[int]:
        """이 PC 에서 도는 agv_controller 프로세스 번호(/proc). 우리 자식은 빼고 셀 수 있다."""
        pids: list[int] = []
        proc = Path("/proc")
        if not proc.is_dir():
            return pids
        for entry in proc.glob("[0-9]*"):
            try:
                pid = int(entry.name)
                if pid in (os.getpid(), exclude):
                    continue
                args = (entry / "cmdline").read_bytes().split(b"\0")
            except (OSError, ValueError):
                continue
            # 실행 파일은 파이썬 스크립트라 python3 …/agv_controller 로도 뜬다 — 앞 두 칸을 본다.
            if any(Path(a.decode("utf-8", "replace")).name == EXECUTABLE for a in args[:2] if a):
                pids.append(pid)
        return sorted(pids)

    #: 이 PC 에서 차량 상태를 낼 수 있는 실행 파일 — AGV 제어 노드 · 3S 차량 모의기.
    VEHICLE_EXECUTABLES = (EXECUTABLE, "vehicle_sim_node")

    @classmethod
    def local_vehicle_nodes(cls, exclude: int | None = None) -> list[tuple[int, str]]:
        """이 PC 에서 도는 차량 노드(프로세스 번호, 이름) — 받는 노드가 이 PC 인지 외부 PC 인지 가린다."""
        found: list[tuple[int, str]] = []
        proc = Path("/proc")
        if not proc.is_dir():
            return found
        for entry in proc.glob("[0-9]*"):
            try:
                pid = int(entry.name)
                if pid in (os.getpid(), exclude):
                    continue
                args = (entry / "cmdline").read_bytes().split(b"\0")
            except (OSError, ValueError):
                continue
            for arg in args[:2]:
                name = Path(arg.decode("utf-8", "replace")).name if arg else ""
                if name in cls.VEHICLE_EXECUTABLES:
                    found.append((pid, name))
                    break
        return sorted(found)

    # ------------------------------------------------------------------ 연결권 넘기기
    #: 연결권을 달라는 실행 스크립트(바탕화면 「AGV 테스트 PLC」) — 요청 파일의 프로세스가 정말 그것인지 본다.
    HANDOVER_SCRIPT = "run_agv_test_plc"

    def handover_pid(self) -> int | None:
        """「AGV 테스트 PLC」가 연결권을 달라고 했으면 그 프로세스 번호 — 요청이 없거나 그 창이 닫혔으면 None.

        프로세스가 살아 있는지만 보면 안 된다(2026-12-10 현장 — 실행하지도 않았는데 늘 「넘김」). 창이 열린 채로
        PC 를 끄거나 WSL 을 내리면 요청 파일이 남고, 다시 켠 뒤에는 그 번호를 **다른 프로세스**가 받는다(켠 직후의
        작은 번호는 거의 늘 다시 쓰인다). 그래서 그 번호의 명령줄에 실행 스크립트 이름이 있어야 요청으로 본다.
        """
        try:
            pid = int(self.handover_path.read_text(encoding="utf-8").strip())
        except (OSError, ValueError):
            return None
        if pid <= 0:
            return None
        try:
            cmdline = Path(f"/proc/{pid}/cmdline").read_bytes()
            state = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()[0]
        except (OSError, IndexError):
            return None                       # 그 프로세스가 없다 — 창을 강제로 닫았다
        if state == "Z" or self.HANDOVER_SCRIPT.encode() not in cmdline:
            return None                       # 낡은 요청 파일 — 그 번호를 다른 프로세스가 받았다
        return pid

    def answer_handover(self, text: str) -> None:
        """요청한 실행 스크립트에 답한다(바뀔 때만 쓴다) — "released" 또는 "wait <까닭>". 빈 글자는 답을 지운다."""
        if text == self._reply:
            return
        self._reply = text
        try:
            if text:
                self.reply_path.parent.mkdir(parents=True, exist_ok=True)
                self.reply_path.write_text(text + "\n", encoding="utf-8")
            else:
                self.reply_path.unlink(missing_ok=True)
        except OSError:
            pass

    # ------------------------------------------------------------------ 실행
    def start(self) -> bool:
        """띄운다. 이미 우리 것이 돌거나, 다른 AGV 노드가 있거나, 못 찾으면 안 띄우고 False."""
        if self.running:
            return False
        handover = self.handover_pid()
        if handover is not None:
            self._set_state(f"「AGV 테스트 PLC」에 연결권을 넘김 (pid {handover}) — 그 창을 닫으면 돌려받습니다")
            return False
        others = self.local_pids()
        if others:
            self._set_state(f"이 PC 의 다른 AGV 제어 노드 사용 중 (pid {', '.join(map(str, others))})")
            self.activity.emit("AGV 제어 노드가 이 PC 에서 이미 돌고 있습니다 — RCS 는 따로 띄우지 않고 그대로 씁니다.")
            return False
        if self.external_present():
            self._set_state("외부 차량 노드 사용 중 (vehicle/robot_status 가 이미 들어옴)")
            self.activity.emit("차량 상태가 이미 들어옵니다(다른 PC 의 AGV 노드 · 차량 모의기) — RCS 는 AGV 제어 "
                               "노드를 따로 띄우지 않습니다.")
            return False
        command = self.command()
        if command is None:
            self._set_state("못 띄움 — 실행 파일 없음")
            self.activity.emit("AGV 제어 노드(steer_agv_controller_py)를 찾지 못했습니다 — 워크스페이스를 빌드 · "
                               "소싱했는지 확인하세요(colcon build · source install/setup.bash).")
            return False
        # 마커 노드(카메라)를 먼저 띄운다(2026-12-02) — 컨트롤러는 camera_required 면 뜬 뒤 startup_grace(3 s)
        # 안에 카메라 영상 신호가 없으면 703 을 걸어 리셋 전까지 둔다. 카메라를 여는 데 몇 초 걸린다.
        problems = self._start_helpers()
        try:
            LOG_PATH.parent.mkdir(parents=True, exist_ok=True)
            DEBUG_LOG_DIR.mkdir(parents=True, exist_ok=True)
            self._log = open(LOG_PATH, "w", encoding="utf-8")      # noqa: SIM115 — 자식이 쓰는 동안 연다
            self._process = subprocess.Popen(
                command, stdout=self._log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                start_new_session=True, preexec_fn=_die_with_parent, env=os.environ.copy())
        except OSError as exc:
            self._process = None
            self._stop_helpers(2.0)
            self._set_state(f"못 띄움 — {exc}")
            self.activity.emit(f"AGV 제어 노드 실행 실패: {exc}")
            return False
        self.started_at = time.monotonic()
        writes = "읽기 · 쓰기" if self.writes else "읽기만"
        marker = (f" · 마커 카메라 {self.camera_device()}" if self.marker_running
                  else " · 마커 노드 꺼짐(ALIGN 불가)" if self.marker_enabled else "")
        self._set_state(f"RCS 가 실행 중 — PLC {self.endpoint()} ({writes}){marker}")
        self.activity.emit(f"AGV 제어 노드를 시작했습니다 — PLC {self.endpoint()} ({writes}), "
                           f"ROS 도메인 {os.environ.get('ROS_DOMAIN_ID', '0') or '0'}{marker}.")
        for problem in problems:
            self.activity.emit(f"곡판 ALIGN 준비 못 함: {problem} — 컨트롤러는 그대로 돕니다.")
        self._watch.start()
        return True

    def stop(self, timeout: float = 5.0) -> None:
        """우리가 띄운 노드만 거둔다(카메라 TF · 마커 노드 포함)."""
        self._watch.stop()
        self._stop_helpers(timeout)
        self.started_at = None
        process, self._process = self._process, None
        if process is not None and process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                process.kill()
                try:
                    process.wait(timeout=timeout)
                except subprocess.TimeoutExpired:
                    pass
        if self._log is not None:
            self._log.close()
            self._log = None
        if process is not None:
            self._set_state("꺼짐")

    def restart(self) -> bool:
        self.stop()
        return self.start()

    def _check(self) -> None:
        """우리 노드가 죽었으면 알린다(기록 끝줄과 함께). 카메라 TF · 마커 노드가 죽으면 한 번 알린다."""
        for name, (helper, _log, path) in list(self._helpers.items()):
            if helper.poll() is not None and name not in self._helper_dead:
                self._helper_dead.add(name)
                tail = self.log_tail(path=path)
                self.activity.emit(f"{name}가 멈췄습니다(종료 코드 {helper.returncode}) — 곡판 ALIGN 이 안 됩니다. "
                                   f"{tail or path}")
        process = self._process
        if process is None or process.poll() is None:
            return
        self._watch.stop()
        code = process.returncode
        self._process = None
        if self._log is not None:
            self._log.close()
            self._log = None
        tail = self.log_tail()
        self._stop_helpers()                  # 컨트롤러 없이 마커 노드만 남지 않게
        self._set_state(f"멈춤 (종료 코드 {code})")
        self.activity.emit(f"AGV 제어 노드가 멈췄습니다(종료 코드 {code}) — {tail or LOG_PATH}")

    @staticmethod
    def log_tail(lines: int = 2, path: Path | None = None) -> str:
        try:
            text = (path or LOG_PATH).read_text(encoding="utf-8", errors="replace").strip().splitlines()
        except OSError:
            return ""
        return " / ".join(line.strip() for line in text[-lines:] if line.strip())
