"""실제 차량으로 움직이는 이동 어댑터 (AMR·아웃트리거·리프트·작업 끝).

`DummyMotionAdapter` 와 **같은 모양**이다 — move_to / cancel / pause / reset,
position / target / moving, 시그널 arrived / activity / position_changed.
그래서 시퀀서와 마킹 순회는 고치지 않고 `SwitchableMotion` 으로 더미와
이것을 바꿔 끼운다.

규칙은 AGV 담당이 만든 제어 노드(src/agv_controller/steer_agv — QUAD_STEER_AGV_CONTROLLER)를 따른다.
vehicle_sim 도 같은 규칙으로 돈다.

  AMR     : SetJob(job_id 새 번호, set_dist = 이번 이동 거리 m, 부호 = 방향, radius = 모재 반지름 m)
            -> 차량이 STOP/PAUSE 가 되면 RobotControl("RUNNING") -> RUNNING 을 한 번 본 뒤 HOLD 이고
            mv_dist ≈ set_dist 면 도착. 차량은 목표 거리에 서면 STOP 에서 거리 센서 둘로 정렬한 뒤 스스로
            HOLD(아웃트리거 고정)한다(2026-12-23).
            일시정지 = PAUSE(작업을 둔다) → 재개 = RUNNING(같은 작업을 잇는다). 정지 = STOP + job_cancel.
  아웃트리거: 고정 = 거리 0 SetJob + RUNNING → 도착 HOLD(hold SET). 자동 모드에서는 아웃트리거를 따로 내릴
            명령이 없다 — 도착이 곧 고정이다. 해제 = RobotControl("FINISH") → hold RELEASE.
  리프트   : SetMvLift(set_height = 목표 m, set_speed) 서비스 lift_control -> lift_h ≈ 목표면 도착.
            아웃트리거 고정 · 서 있을 때만 움직인다.
  작업 끝  : RobotControl("FINISH") -> 받아들여지고 hold RELEASE · 서 있으면 끝. 차량이 홀딩을 풀고 아웃트리거를
            올려 이동할 수 있는 상태(state FINISH)가 된다 — 다음 주행 전에 보낸다.

차량이 ERROR 가 되거나, 명령이 거절되거나, 제한 시간을 넘기면 도착을 내지
않고 `problem` 으로 알린다 — 시퀀서는 거기서 기다린 채로 멈춘다(정지로 끝낸다).

자동 모드(PLC DM001 = 2)의 상태 규칙(AGV 노드 job_manager · plc작동조건.md, 2026-12-09 검토):
  · 리프트는 **HOLD(DM002 = 2) + 아웃트리거 고정**일 때만 움직인다. STOP · FINISH 에서는 거절된다.
  · HOLD 는 작업(주행 · 거리 0)이 도착해야만 된다 — RCS 가 거리 0 작업으로 스스로 만든다(외부를 기다리지 않는다).
  · 주행(RUNNING)은 STOP · PAUSE 이고 아웃트리거가 풀렸을 때만 — HOLD 에서는 FINISH 를 먼저 보낸다.
  · HOLD 에서 STOP · PAUSE 를 보내면 차량이 HOLD 를 벗어나 그 뒤 리프트가 모두 거절된다 — 리프트를 세울 때는
    STOP 대신 지금 높이를 목표로 다시 준다(AGV 노드가 리프트를 멈출 때 하는 것과 같다).
  · FINISH 상태에서는 STOP · PAUSE 를 받지 않는다(새 작업이나 job_cancel 만).
"""

from __future__ import annotations

import time

from PyQt6.QtCore import QObject, QTimer, pyqtSignal

from .vehicle_client import FINISH_RESULT

#: 차량이 서 있다고 볼 상태 — 이때만 RUNNING 을 보낸다(FINISH 에서 새 작업을 받으면 곧 STOP 이 된다).
READY_TO_RUN = ("STOP", "PAUSE")
#: PLC 시스템 모드 자동(DM001 = 2).
PLC_AUTO = 2
#: 리프트가 이 안 [mm] 이면 내려가 있다고 본다(아웃트리거를 풀어도 되는 높이).
LIFT_DOWN_MM = 5.0


def vehicle_auto(client) -> bool:
    """차량 PLC 가 자동 모드(2)인가 — 모르면(진단이 안 옴) 거짓."""
    return getattr(client, "plc_mode", -1) == PLC_AUTO


def vehicle_held(status: dict) -> bool:
    """자동 모드에서 리프트를 움직일 수 있는 고정 상태 — HOLD 이고 아웃트리거 고정(AGV set_lift 가 DM002 = 2 를 본다)."""
    return status.get("state") == "HOLD" and status.get("hold") == "SET"


def vehicle_fixed(status: dict) -> bool:
    """로봇이 일해도 되는 고정 상태 — 아웃트리거가 내려가 있고 차량이 서 있다(STOP · HOLD).

    자동 모드여도 HOLD 까지 요구하지 않는다(2026-12-15 현장): 아웃트리거가 내려가 있으면 차량은 출발할 수 없고
    (RUNNING 은 DM025 = 0 에서만), PLC 가 로봇 세이프가드를 재설정해 준다. HOLD 는 AGV 에 직접 거는 명령이 없어
    아웃트리거를 풀었다 거리 0 작업으로 다시 내려야만 생긴다 — 그 우회는 자동 리프트(HOLD 필요)에만 쓴다.
    """
    return status.get("hold") == "SET" and status.get("state") in ("STOP", "HOLD")


class _VehicleStep(QObject):
    """차량 명령 하나를 보내고 상태로 끝을 판정하는 공통 틀."""

    arrived = pyqtSignal()
    activity = pyqtSignal(str)
    position_changed = pyqtSignal(float)
    #: 도착을 못 낸 이유(오류·거절·시간 초과). 앱이 알람으로 올린다.
    problem = pyqtSignal(str)

    #: 명령 이름 — command_result 에서 내 것을 가려낸다.
    COMMAND = "manual_command"
    TIMEOUT_MS = 120_000

    def __init__(self, name: str, client, parent: QObject | None = None) -> None:
        super().__init__(parent)
        self._name = name
        self._client = client
        self._position = 0.0
        self._target = 0.0
        self._moving = False
        self._label = ""
        self._timer = QTimer(self)
        self._timer.setSingleShot(True)
        self._timer.timeout.connect(self._on_timeout)
        client.status_changed.connect(self._on_status)
        client.command_result.connect(self._on_command_result)

    @property
    def position(self) -> float:
        return self._position

    @property
    def target(self) -> float:
        return self._target

    @property
    def moving(self) -> bool:
        return self._moving

    def cancel(self) -> None:
        if self._moving:
            self._finish(False)
            self._client.control("STOP")

    def pause(self) -> None:
        """일시정지 — 기본은 정지와 같다(재개는 같은 목표로 move_to 를 다시 부른다)."""
        self.cancel()

    def reset(self, position: float = 0.0) -> None:
        self._finish(False)
        self._position = self._target = float(position)
        self.position_changed.emit(self._position)

    # ---- 공통 흐름 -----------------------------------------------------------
    def _begin(self, label: str, timeout_ms: int | None = None, detail: str = "") -> None:
        """`detail` 은 출발 알림에만 붙인다(도착 · 실패 문구는 label 만)."""
        self._moving = True
        self._label = label
        self._timeout_ms = int(timeout_ms or self.TIMEOUT_MS)
        self._timer.start(self._timeout_ms)
        self.activity.emit(f"[차량] {self._name} → {label}{detail}")

    def _finish(self, ok: bool) -> None:
        was = self._moving
        self._moving = False
        self._timer.stop()
        if ok and was:
            self.activity.emit(f"[차량] {self._name} {self._label} 도착")
            self.arrived.emit()

    def _fail(self, why: str) -> None:
        if not self._moving:
            return
        self._finish(False)
        message = f"{self._name} {self._label}: {why}"
        self.activity.emit(f"[차량] {message}")
        self.problem.emit(message)

    def _on_timeout(self) -> None:
        limit_ms = getattr(self, "_timeout_ms", self.TIMEOUT_MS)
        self._fail(f"{limit_ms // 1000}초 안에 끝나지 않았습니다")

    def _on_command_result(self, name: str, ok: bool, message: str) -> None:
        if self._moving and not ok and name in self._watched_commands():
            self._fail(f"명령이 거절됐습니다 — {message}")

    def _watched_commands(self) -> tuple[str, ...]:
        return (self.COMMAND,)

    def _on_status(self, status: dict) -> None:
        if self._moving and status.get("state") == "ERROR":
            self._fail(f"차량 오류 {status.get('error_code')} {status.get('error_msg', '')}".strip())
            return
        self._track(status)

    def _track(self, status: dict) -> None:  # pragma: no cover - 하위 클래스가 채운다
        raise NotImplementedError


class _JobStep(_VehicleStep):
    """SetJob → (차량이 STOP/PAUSE 가 되면) RUNNING 을 보내는 공통 틀. AMR 이동과 아웃트리거 고정이 쓴다."""

    def __init__(self, name: str, client, parent: QObject | None = None) -> None:
        super().__init__(name, client, parent)
        self._job_id = ""
        self._run_pending = False     # set_job 이 받아들여졌다 — 차량이 STOP/PAUSE 가 되면 RUNNING
        self._running_seen = False
        self._job_accepted = False    # 보낸 set_job 을 차량이 받아들였다(차량에 작업이 등록됐다)
        self._drop_when_accepted = False   # 답이 오기 전에 접었다 — 받아들여지면 바로 버린다
        self._answer_since: float | None = None   # 보낸 set_job 의 답을 기다리기 시작한 때(monotonic)
        #: 이동 작업 값(속도 m/s, 거리 유지 m, 모재 반지름 m)을 주는 함수. 앱이 넣는다.
        self.job_values = lambda: (0.1, 0.0, 0.0)

    def _watched_commands(self) -> tuple[str, ...]:
        return ("set_job", "robot_control")

    #: set_job 답을 이만큼 넘게 못 받으면 잃은 것으로 본다 [s].
    ANSWER_WAIT_S = 5.0

    def answer_pending(self) -> bool:
        """보낸 set_job 의 답을 아직 못 받았는가 — 그 사이 새 작업을 보내면 어느 답이 어느 작업 것인지 가릴 수 없다.

        답이 늦게 와 옛 작업이 받아들여지면 RCS 는 새 작업으로 알고 RUNNING 을 보내 옛 거리로 달렸다(2026-12-17 검토).
        """
        since = self._answer_since
        if since is None:
            return False
        if time.monotonic() - since > self.ANSWER_WAIT_S:
            self._answer_since = None
            return False
        return True

    def _send_job(self, set_dist_m: float) -> bool:
        speed, standoff, radius = self.job_values()
        self._job_id = self._client.new_job_id()
        self._run_pending = False
        self._running_seen = False
        self._job_accepted = False
        self._drop_when_accepted = False
        self._answer_since = time.monotonic()
        sent = bool(self._client.set_job(self._job_id, set_dist_m, speed,
                                         standoff=standoff, radius=max(float(radius), 0.0)))
        if not sent:
            self._answer_since = None
        return sent

    def _on_command_result(self, name: str, ok: bool, message: str) -> None:
        if name == "set_job":
            self._answer_since = None
        if name == "set_job" and self._job_id:
            if not ok:
                self._job_id = ""                     # 등록되지 않았다 — 버릴 것도 없다
                self._drop_when_accepted = False
            elif not self._job_accepted:
                self._job_accepted = True
                if self._drop_when_accepted:          # 그사이 접었다 — 남지 않게 바로 버린다
                    self._drop_when_accepted = False
                    self._drop_job()
                    return
        super()._on_command_result(name, ok, message)
        if self._moving and ok and name == "set_job" and self._job_id and not self._run_pending \
                and not self._running_seen:
            self._run_pending = True
            self._try_run(self._client.last_status)

    def _drop_job(self) -> None:
        """차량에 등록한 이번 작업을 버린다 — STOP + job_cancel (2026-11-24 검토).

        AGV 노드는 끝나지 않은 작업이 남아 있으면 다음 SetJob 을 「busy, missing or duplicate job_id」로
        거절하고, job_cancel 이 있어야 작업을 지운다. 그래서 RCS 가 작업을 접을 때(정지 · ERUT 정지 · 시간 초과 ·
        출발 거절) 남지 않게 한다.
          · set_job 답이 아직이면 받아들여지는 즉시 버린다.
          · 차량이 HOLD 면 보내지 않는다 — 도착해 끝난 작업이고, job_cancel 의 STOP 이 고정(HOLD)을 흔들 수
            있다. 다음 주행 전 작업 끝(FINISH)이 남은 작업도 끝낸다.
        """
        if not self._job_id:
            return
        if not self._job_accepted:
            self._drop_when_accepted = True
            return
        if self._client.last_status.get("state") != "HOLD":
            self._client.control("STOP", job_cancel=True)
        self._job_id = ""

    def _fail(self, why: str) -> None:
        """실패(시간 초과 · 출발 거절)하면 등록한 작업도 버린다 — 예전에는 그대로 두어 시간 초과 뒤에도 차량이
        계속 가거나, 남은 작업 때문에 다음 SetJob 이 거절될 수 있었다."""
        was_moving = self._moving
        super()._fail(why)
        if was_moving:
            self._run_pending = False
            self._drop_job()

    def _try_run(self, status: dict) -> None:
        """받아들여진 작업을 출발시킨다 — 차량이 STOP/PAUSE 일 때만(FINISH 에서 등록하면 곧 STOP 이 된다)."""
        if not self._run_pending:
            return
        state = status.get("state")
        if state in READY_TO_RUN:
            self._run_pending = False
            self._client.control("RUNNING")
        elif state == "HOLD" and status.get("hold") == "SET":
            self._fail("아웃트리거가 고정돼 있어 출발할 수 없습니다")


class VehicleAmrAdapter(_JobStep):
    """차량 주행. 목표는 작업 시작점부터의 거리 [mm](더미와 같은 단위)."""

    COMMAND = "set_job"
    #: 도착 허용 오차 [m] — AGV 노드는 5 mm 안에서 서면 도착으로 친다(distance_tolerance 0.005).
    TOLERANCE_M = 0.006
    #: 목표 거리에서 이 속도[m/s] 아래로 이만큼[s] 서 있으면 차량이 아웃트리거를 내리는 중으로 본다(2026-12-23).
    ARRIVED_SPEED_MPS = 0.005
    ARRIVED_SETTLE_S = 0.5

    #: 제한 시간 = TIMEOUT_MS + 달릴 시간 × 이 배수 — 주행 속도가 느리거나(기본 0.1 m/s) 한 바퀴
    #: (캘리브레이션)처럼 먼 이동이 고정 120 초에 걸려 실패하지 않게(2026-11-12).
    TRAVEL_MARGIN = 1.5

    def __init__(self, client, speed_mps: float = 0.1, parent: QObject | None = None) -> None:
        super().__init__("AMR", client, parent)
        self.speed_mps = float(speed_mps)
        #: 전체 속도 비율(메인 화면 속도 바, 0.02~1.0) — 보내는 주행 속도 = speed_mps × 이 값(2026-11-26).
        self.speed_scale = 1.0
        #: 차량이 모재를 돌며 지킬 거리 [m] — SetJob.standoff (RCS 차량 설정 「모재 목표 거리」).
        self.standoff_m = 0.0
        #: 목표 대상(모재) 반지름 [m]을 돌려주는 함수 — SetJob.radius. 보낼 때마다 묻는다. 없으면 0.
        self.radius_source = None
        self.job_values = self._job_values
        self._base = 0.0          # 이번 이동을 시작한 위치 [mm]
        self._set_dist = 0.0      # 이번 이동 거리 [m]
        self._paused = False      # PAUSE 로 세워 둔 작업이 있다 — 같은 목표로 move_to 하면 RUNNING 으로 잇는다
        #: 도착하지 않고 세운(정지 · 일시정지 · 실패) 주행의 job_id — 차량이 감속하며 더 간 거리도 위치에 넣는다.
        self._coast_job = ""
        #: 이번 move_to 로 차량에 보낸 작업(없으면 "") — 세울 때 이것만 따라간다(지난 이동의 작업은 아니다).
        self._live_job = ""
        self._stopped_since: float | None = None      # 목표 거리에 서기 시작한 때(monotonic)
        self._securing_told = False                   # 이번 이동에서 「아웃트리거 고정 중」을 알렸다

    #: AGV 노드가 받는 가장 느린 주행 속도 [m/s](agv_math.MIN_DRIVE_SPEED_MPS, 2026-11-30) — 더 느리면
    #: SetJob · ALIGN 을 거절한다. 전체 속도 비율을 낮춰도 이 아래로는 보내지 않는다.
    MIN_DRIVE_SPEED_MPS = 0.01

    @property
    def effective_speed_mps(self) -> float:
        """차량에 보내는 주행 속도 [m/s] — 차량 설정 속도 × 전체 속도 비율(최소 MIN_DRIVE_SPEED_MPS)."""
        speed = self.speed_mps * max(0.0, min(float(self.speed_scale), 1.0))
        return max(speed, self.MIN_DRIVE_SPEED_MPS) if self.speed_mps > 0 else 0.0

    def _job_values(self) -> tuple[float, float, float]:
        radius = float(self.radius_source()) if self.radius_source is not None else 0.0
        return self.effective_speed_mps, self.standoff_m, radius

    @property
    def paused(self) -> bool:
        """PAUSE 로 세워 둔 이동이 남아 있다(재개 전에는 FINISH 를 보내면 안 된다 — 작업이 끝나 버린다)."""
        return self._paused

    @property
    def may_have_moved(self) -> bool:
        """이번 이동에서 차량이 출발했을 수 있다 — 달리는 것(RUNNING)을 봤거나 간 거리가 있다.

        도착하지 못하고 접힌 주행이 이렇다면 RCS 가 든 위치(영점에서 간 거리)를 더는 믿을 수 없다 — AGV 는
        이동을 마칠 때마다 간 거리를 0 으로 되돌려(AGV 기준) 영점 기준 위치는 RCS 만 안다.
        """
        return self._running_seen or abs(self._position - self._base) > 0.5

    def move_to(self, target: float | int, unit: str = "", label: str = "",
                timeout_ms: int | None = None) -> None:
        """`timeout_ms` 를 주면 그 시간을 쓴다(캘리브레이션 한 바퀴 — 차량 설정의 최대 시간)."""
        target = float(target)
        if self._moving:
            # 가는 중에 또 이동 명령이 왔다(2026-12-17) — 같은 목표면 그대로 둔다. 다른 목표면 두 작업이 겹쳐 RCS 가
            # 든 위치가 어긋나므로 지금 주행도 세우고 알린다(앞서 걸린 주행 준비가 남은 경우 등).
            if abs(target - self._target) < 0.5:
                return
            previous = self._target
            self._fail(f"{previous:,.0f} mm 로 가는 중에 {target:,.0f} mm 이동이 또 와서 주행을 멈췄습니다")
            return
        if self.answer_pending():
            self._begin(label or f"{target:g}{unit}")
            self._fail("앞 이동 명령의 답을 아직 못 받아 새 이동을 보내지 않았습니다 — 잠시 뒤 다시 하세요")
            return
        if self._paused and abs(target - self._target) < 0.5:
            self._resume(label or f"{target:g}{unit}")
            return
        if self._paused:
            # 다른 곳으로 간다 — 세워 둔 작업은 버린다.
            self._paused = False
            self._client.control("STOP", job_cancel=True)
        self._target = target
        delta_mm = self._target - self._position
        if delta_mm < -0.5:
            # RCS 는 차량을 뒤로(−) 보내지 않는다(2026-12-16 사용자) — 뒤로 가는 것은 차량이 스스로 위치를 잡는
            # 동작(QR 정렬 등)뿐이다. 앞(반시계)으로 도는 목표는 앱이 만든다 — 여기까지 왔으면 계산 잘못이다.
            self._begin(label or f"{target:g}{unit}", detail=f" — 이번 이동 {delta_mm:+,.0f} mm")
            self._fail(f"뒤로 {-delta_mm:,.0f} mm 가는 이동이라 보내지 않았습니다(차량은 앞으로만 갑니다)")
            return
        speed = self.effective_speed_mps
        travel_ms = (abs(delta_mm) / 1000.0 / speed * 1000.0 * self.TRAVEL_MARGIN
                     if speed > 0 else 0.0)
        self._stopped_since, self._securing_told = None, False
        # 차량에 보내는 것은 지금 자리에서의 거리(set_dist)다 — 알림에도 그 값을 보인다(2026-12-10).
        self._begin(label or f"{target:g}{unit}",
                    int(timeout_ms) if timeout_ms else self.TIMEOUT_MS + int(travel_ms),
                    detail=f" — 이번 이동 {delta_mm:+,.0f} mm")
        if abs(delta_mm) < 0.5:
            QTimer.singleShot(0, lambda: self._finish(True))
            return
        self._base = self._position
        self._set_dist = delta_mm / 1000.0
        self._coast_job = self._live_job = ""
        if self._send_job(self._set_dist):
            self._live_job = self._job_id
        else:
            self._fail("차량에 이동 명령을 보내지 못했습니다")

    def pause(self) -> None:
        """일시정지 — 차량에 PAUSE. 작업(job_id · 간 거리)은 차량에 남는다. 재개는 같은 목표로 move_to."""
        if not self._moving or not self._job_id:
            self.cancel()
            return
        self._moving = False
        self._timer.stop()
        self._paused = True
        self._run_pending = False
        self._coast_job = self._live_job
        self._client.control("PAUSE")

    def _resume(self, label: str) -> None:
        self._paused = False
        remaining_mm = abs(self._target - self._position)
        speed = self.effective_speed_mps
        travel_ms = (remaining_mm / 1000.0 / speed * 1000.0 * self.TRAVEL_MARGIN
                     if speed > 0 else 0.0)
        self._begin(f"{label} (재개)", self.TIMEOUT_MS + int(travel_ms))
        self._stopped_since, self._securing_told = None, False
        self._running_seen = False
        self._run_pending = True
        self._try_run(self._client.last_status)

    def cancel(self) -> None:
        """정지 — 차량에 STOP + job_cancel(작업을 버린다). 세워 둔(PAUSE) 작업도 버린다.
        set_job 답이 아직이면 받아들여지는 즉시 버린다(_drop_job)."""
        if self._moving or self._paused:
            self._coast_job = self._live_job
            self._finish(False)
            self._paused = False
            self._run_pending = False
            self._drop_job()

    def reset(self, position: float = 0.0) -> None:
        self._paused = False
        self._coast_job = self._live_job = ""
        super().reset(position)

    def _fail(self, why: str) -> None:
        if self._moving:
            self._coast_job = self._live_job
        super()._fail(why)

    def _track(self, status: dict) -> None:
        if self._moving:
            self._try_run(status)
        if not self._moving:
            # 세운 주행 — 차량이 그 작업으로 감속하며 더 간 거리도 위치에 넣는다(2026-12-17). 예전에는 세우는 순간
            # 위치를 굳혀, 다음 이동이 더 간 만큼 또 갔다.
            if self._coast_job and status.get("job_id") == self._coast_job:
                position = self._base + float(status.get("mv_dist", 0.0)) * 1000.0
                if abs(position - self._position) > 0.05:
                    self._position = position
                    self.position_changed.emit(self._position)
            return
        if status.get("job_id") != self._job_id:
            return
        mv_m = float(status.get("mv_dist", 0.0))
        self._position = self._base + mv_m * 1000.0
        self.position_changed.emit(self._position)
        state = status.get("state")
        if state == "RUNNING":
            self._running_seen = True
            self._run_pending = False      # 이미 달린다 — RUNNING 을 또 보낼 일이 없다
        elif (self._running_seen and state == "HOLD"
              and abs(mv_m - self._set_dist) <= self.TOLERANCE_M):
            self._position = self._target
            self._coast_job = self._live_job = ""
            self.position_changed.emit(self._position)
            self._finish(True)
            return
        self._tell_securing(status, mv_m)

    def _tell_securing(self, status: dict, mv_m: float) -> None:
        """목표 거리에 섰는데 아직 HOLD 가 아니다 — 차량이 센서 정렬 · 아웃트리거 고정 중이라고 한 번 알린다(2026-12-23 사용자).

        PLC 는 아웃트리거가 고정된 뒤에야 HOLD 를 보고해, 그동안 알림이 「AMR → …」(차량 이동)에 머물렀다. 알리기만
        한다 — 도착 판정(HOLD)은 그대로다.
        """
        if self._securing_told or not self._running_seen:
            return
        if (abs(mv_m - self._set_dist) > self.TOLERANCE_M or status.get("hold") == "SET"
                or status.get("state") not in ("RUNNING", "STOP")
                or abs(float(status.get("speed", 0.0) or 0.0)) > self.ARRIVED_SPEED_MPS):
            self._stopped_since = None
            return
        now = time.monotonic()
        if self._stopped_since is None:
            self._stopped_since = now
        if now - self._stopped_since >= self.ARRIVED_SETTLE_S:
            self._securing_told = True
            self.activity.emit("[차량] 이동 완료 — 센서 정렬 · 아웃트리거 고정 중입니다.")


class VehicleOutriggerAdapter(_JobStep):
    """아웃트리거. move_to(1) = 고정, move_to(0) = 해제 (더미와 같이 1 이 고정).

    자동 모드에서는 아웃트리거만 내리는 명령이 없다 — 차량은 작업이 도착하면 스스로 HOLD 한다. 그래서
    고정은 **거리 0 작업**(SetJob 0 m + RUNNING → 도착 HOLD)으로, 해제는 작업 끝(FINISH)으로 한다.
    """

    TIMEOUT_MS = 30_000

    def __init__(self, client, parent: QObject | None = None) -> None:
        super().__init__("아웃트리거", client, parent)
        self._goal = "SET"
        self._release_first = False   # 자동 모드인데 HOLD 없이 아웃트리거만 내려가 있다 — FINISH 로 풀고 다시 고정
        #: 이번 고정이 HOLD 까지 필요한가 — 자동 리프트 앞에서만(VehicleLiftAdapter). 아니면 아웃트리거가 내려가
        #: 서 있는 것(STOP · HOLD)으로 고정이다(2026-12-15).
        self._hold_required = False

    def _watched_commands(self) -> tuple[str, ...]:
        return ("set_job", "robot_control", FINISH_RESULT)

    def _done(self, status: dict) -> bool:
        """목표 상태인가. 자동 모드의 고정은 아웃트리거가 내려가 서 있으면(STOP · HOLD) 된다 — 리프트 앞(hold_required)
        만 HOLD 까지 본다(STOP 에 아웃트리거만 내려가 있으면 자동 리프트가 거절된다, 2026-12-09). 수동 모드는
        아웃트리거만 본다(조작반 · 수동 화면에서 내린 것)."""
        if self._goal == "RELEASE":
            return status.get("hold") == "RELEASE"
        if vehicle_auto(self._client):
            return vehicle_held(status) if self._hold_required else vehicle_fixed(status)
        return status.get("hold") == "SET"

    def move_to(self, target: float | int, unit: str = "", label: str = "", hold_required: bool = False) -> None:
        """hold_required — 자동 모드에서 HOLD 까지 만든다(리프트 앞). 아니면 아웃트리거가 이미 내려가 서 있을 때 풀지
        않고 그대로 고정으로 끝낸다(2026-12-15 — 예전에는 늘 FINISH 로 풀었다 다시 고정했고, 현장에서 HOLD 까지
        가지 못해 로봇이 차량 고정 확인 309 를 못 받았다)."""
        self._target = float(target)
        self._goal = "SET" if self._target else "RELEASE"
        self._release_first = False
        self._hold_required = bool(hold_required) and self._goal == "SET"
        self._begin(label or ("고정" if self._goal == "SET" else "해제"))
        self._job_id = ""
        status = self._client.last_status
        if self._done(status):
            QTimer.singleShot(0, lambda: self._finish(True))
            return
        if self._goal == "SET" and status.get("state") == "HOLD":
            # 차량이 스스로 HOLD 하는 중이다(도착 · 정렬 끝) — 작업을 또 보내면 거절된다. 고정을 기다린다.
            return
        if self._goal == "SET" and status.get("hold") == "SET" and vehicle_auto(self._client):
            # 자동 모드인데 HOLD 가 아닌 채 아웃트리거만 내려가 있다(HOLD 에서 STOP 을 받았거나 수동으로 내린 뒤
            # 자동으로 바꿨다). 이대로는 출발(RUNNING)도 리프트도 거절된다 — FINISH 로 풀고 거리 0 작업으로 다시
            # HOLD 를 만든다. 리프트가 올라가 있으면 아웃트리거를 풀면 안 된다 — 멈추고 알린다.
            lift_mm = float(status.get("lift_h", 0.0) or 0.0) * 1000.0
            if lift_mm > LIFT_DOWN_MM:
                self._fail(f"리프트가 {lift_mm:,.0f} mm 올라가 있어 차량을 다시 고정할 수 없습니다 — 차량 조작반을 "
                           "수동으로 바꿔 리프트를 0 mm 로 내린 뒤 자동으로 돌리세요")
                return
            self._release_first = True
            self.activity.emit("[차량] 아웃트리거를 다시 고정합니다.")
            if not self._client.finish_job():
                self._fail("아웃트리거 해제 명령을 보내지 못했습니다")
            return
        if self._goal == "SET":
            if not self._send_job(0.0):
                self._fail("아웃트리거 고정 명령을 보내지 못했습니다")
        elif not self._client.finish_job():
            self._fail("아웃트리거 해제 명령을 보내지 못했습니다")

    def cancel(self) -> None:
        """고정(거리 0 작업) 중이면 그 작업을 버린다(STOP + job_cancel). 해제(FINISH)는 차량이 마저 한다 —
        보내지 않는다(FINISH 상태에 STOP 은 「FINISH waits for a new job or job_cancel」로 거절된다)."""
        if not self._moving:
            return
        goal = self._goal
        self._finish(False)
        self._run_pending = False
        if goal == "SET":
            self._drop_job()

    def _track(self, status: dict) -> None:
        hold = status.get("hold")
        self._position = 1.0 if hold == "SET" else 0.0
        if not self._moving:
            return
        if self._release_first:
            # FINISH 로 풀렸다 — 이제 거리 0 작업으로 HOLD 를 만든다.
            if status.get("state") == "FINISH" and hold == "RELEASE":
                self._release_first = False
                if not self._send_job(0.0):
                    self._fail("아웃트리거 고정 명령을 보내지 못했습니다")
            return
        if self._goal == "SET" and hold == "SET" and status.get("state") == "HOLD":
            # 이미 HOLD 다(보낼 때 본 상태가 늦었거나 차량이 스스로 고정했다) — 출발 거절로 보지 않고 끝낸다.
            # 등록만 된 거리 0 작업은 다음 주행 전 작업 끝(FINISH)이 지운다.
            self._run_pending = False
            self._finish(True)
            return
        if self._goal == "SET":
            self._try_run(status)
        if hold != self._goal:
            return
        if status.get("state") != ("HOLD" if self._goal == "SET" else "FINISH"):
            if not (self._goal == "SET" and not vehicle_auto(self._client) and self._done(status)):
                return
        self._finish(True)


class VehicleFinishAdapter(_VehicleStep):
    """그 자리 작업 끝 — RobotControl(state = "FINISH").

    차량은 작업이 도착하면 HOLD(아웃트리거 고정)하고 RCS 의 끝 신호를 기다린다. FINISH 를 받으면 홀딩을 풀고
    아웃트리거를 올려 이동할 수 있는 상태(state FINISH · hold RELEASE)가 된다. 그래서 받아들여진 뒤 차량이
    **state FINISH · hold RELEASE 를 보고하면** 끝이다 — 받아들였다는 답만으로 끝내면 RCS 가 들고 있던 옛 상태(STOP)로
    다음 작업을 바로 출발시켜 "release outriggers and stop or pause before RUNNING" 으로 거절된다.
    앱은 다음 주행 전 순서(리프트 0 → 이것 → 주행)에 쓴다.
    move_to 의 목표 값은 쓰지 않는다(다른 장비와 같은 모양으로 부르려고 받기만 한다).
    """

    COMMAND = FINISH_RESULT
    TIMEOUT_MS = 30_000          # 아웃트리거를 올리는 시간 포함

    def __init__(self, client, parent: QObject | None = None) -> None:
        super().__init__("작업 끝", client, parent)
        self._accepted = False

    def move_to(self, target: float | int = 0, unit: str = "", label: str = "") -> None:
        self._target = float(target)
        self._accepted = False
        self._align_cleared = False
        self._begin(label or "홀딩 해제 · 아웃트리거 올림")
        status = self._client.last_status
        if status.get("state") == "FINISH" and status.get("hold") == "RELEASE":
            # 이미 작업 끝 상태다 — 다시 보내면 「waiting for PLC STOP feedback」으로 거절될 수 있다(2026-12-09).
            QTimer.singleShot(0, lambda: self._finish(True))
            return
        if not self._client.finish_job():
            self._fail("아웃트리거 해제 명령을 보내지 못했습니다")

    def cancel(self) -> None:
        # 홀딩 해제 · 아웃트리거 올림은 차량이 마저 한다 — 기다리기만 그만둔다(STOP 을 보내지 않는다).
        self._finish(False)

    #: FINISH 가 「ALIGN is active」로 거절되면 남은 정렬을 지우고(STOP + job_cancel) 이만큼 뒤 한 번 더 보낸다.
    ALIGN_CLEAR_RETRY_MS = 1000

    def _on_command_result(self, name: str, ok: bool, message: str) -> None:
        if (self._moving and not ok and name == self.COMMAND and "align is active" in str(message).lower()
                and not getattr(self, "_align_cleared", False)):
            # 지난 캘리브레이션 정렬이 차량에 남았다(실패 · 시간 초과로 접혔는데 지우지 않았다, 2026-11-27 현장).
            self._align_cleared = True
            self.activity.emit("[차량] 남아 있던 QR 정렬을 지우고 아웃트리거 해제를 다시 보냅니다.")
            self._client.control("STOP", job_cancel=True)
            QTimer.singleShot(self.ALIGN_CLEAR_RETRY_MS, self._resend)
            return
        super()._on_command_result(name, ok, message)
        if self._moving and ok and name == self.COMMAND:
            self._accepted = True
            self._track(self._client.last_status)

    def _resend(self) -> None:
        if self._moving and not self._accepted and not self._client.finish_job():
            self._fail("아웃트리거 해제 명령을 보내지 못했습니다")

    def _track(self, status: dict) -> None:
        if (self._moving and self._accepted and status.get("hold") == "RELEASE"
                and status.get("state") == "FINISH"):
            self._finish(True)


class VehicleLiftAdapter(_VehicleStep):
    """리프트. 목표·위치는 mm (차량은 m 로 주고받는다).

    lift_control(SetMvLift)로 보낸다 — 자동 모드에서 set_speed 는 차량 설정 「리프트 속도」.
    수동 제어 화면은 앱이 ManualCommand(cmd_mv_lift · lift_height)로 따로 보낸다.

    도착 판정(2026-11-24): 차량이 RobotStatus.lift_state(STOP · RUNNING · PAUSE · FINISH — AGV 측과 정함)를
    채우면 **도착 신호(FINISH)를 받은 뒤 높이를 비교**한다
      · FINISH 이고 높이가 목표 ±TOLERANCE_MM 안 → 도착
      · 이번 명령의 RUNNING(PAUSE)을 본 뒤의 FINISH 인데 높이가 밖 → 실패(멈춘 높이 · 목표를 알린다)
      · RUNNING 을 보기 전의 FINISH 는 지난 명령의 것일 수 있다 — 높이가 밖이면 기다린다
      · RUNNING 을 본 뒤 STOP → 높이가 밖이면 목표 전에 멈췄다(실패), 안이면 도착(2026-12-01).
        차량 오류는 공통 처리(차량 state ERROR)가 알린다.
    이미 목표 높이면 명령을 보내지 않고 끝낸다 — 이때도 지난 명령에서 본 RUNNING 은 지운다(2026-12-01 현장:
    0 mm → 0 mm 가 끝나기 전에 온 lift_state STOP 을 「목표 전에 멈췄습니다」로 봐 E2001 이 났다).
    lift_state 가 비어 있으면(안 채우는 AGV · 옛 빌드) 예전처럼 높이만 본다.
    """

    COMMAND = "lift_control"
    #: 도착 허용 오차 [mm] — AGV 노드는 3 mm 안이면 리프트 작업을 끝낸다(lift_tolerance 0.003).
    TOLERANCE_MM = 5.0
    TIMEOUT_MS = 180_000

    def __init__(self, client, speed_mps: float = 0.05, parent: QObject | None = None) -> None:
        super().__init__("리프트", client, parent)
        self.speed_mps = float(speed_mps)    # SetMvLift.set_speed — 차량 설정 「리프트 속도」
        #: 전체 속도 비율(메인 화면 속도 바) — 보내는 리프트 속도 = speed_mps × 이 값(2026-11-26).
        self.speed_scale = 1.0
        self._count = 0
        #: 자동 모드에서 차량을 HOLD 로 만드는 어댑터(VehicleOutriggerAdapter) — 앱이 넣는다. 없으면 고정하지
        #: 않고 그대로 보낸다(차량이 거절하면 실패).
        self.holder = None
        self._waiting_hold = False

    def _speed(self) -> float:
        return self.speed_mps * max(0.0, min(float(self.speed_scale), 1.0))

    def move_to(self, target: float | int, unit: str = "", label: str = "") -> None:
        self._target = float(target)
        self._state_seen = False              # 이번 명령의 RUNNING · PAUSED 를 봤는가 — 지난 명령 것은 지운다
        self._waiting_hold = False
        self._begin(label or f"{target:g}{unit}")
        if abs(self._position - self._target) <= self.TOLERANCE_MM and self._client.last_status:
            QTimer.singleShot(0, lambda: self._finish(True))
            return
        status = self._client.last_status
        if self.holder is not None and vehicle_auto(self._client) and not vehicle_held(status):
            # 자동 모드의 리프트는 HOLD(아웃트리거 고정)에서만 움직인다 — RCS 가 거리 0 작업으로 먼저 고정한다
            # (2026-12-09 현장: STOP · FINISH 에서 리프트를 보내 거절됐다).
            self._waiting_hold = True
            self.activity.emit("[차량] 리프트를 움직이기 전에 차량을 고정합니다.")
            self._hook_holder()
            self.holder.move_to(1, " 고정", label="리프트 전 차량 고정", hold_required=True)
            return
        self._send()

    def _send(self) -> None:
        self._count += 1
        if not self._client.lift(f"RCS-L{self._count:04d}", self._target / 1000.0, self._speed()):
            self._fail("명령을 보내지 못했습니다")

    def _hook_holder(self) -> None:
        if getattr(self, "_holder_hooked", None) is self.holder:
            return
        self._holder_hooked = self.holder
        self.holder.arrived.connect(self._on_held)
        self.holder.problem.connect(self._on_hold_problem)

    def _on_held(self) -> None:
        if self._moving and self._waiting_hold:
            self._waiting_hold = False
            self._timer.start(getattr(self, "_timeout_ms", self.TIMEOUT_MS))
            self._send()

    def _on_hold_problem(self, _message: str) -> None:
        # 고정 어댑터가 이미 problem(E2001)을 냈다 — 여기서는 기다림만 접는다(알람을 두 번 내지 않는다).
        if self._moving and self._waiting_hold:
            self._waiting_hold = False
            self._finish(False)
            self.activity.emit(f"[차량] 리프트 {self._label}: 차량을 고정하지 못해 보내지 않았습니다.")

    def cancel(self) -> None:
        """멈춤 — STOP 을 보내지 않는다(2026-12-09). 자동 모드에서 STOP 은 차량을 HOLD 에서 빼 그 뒤 리프트가 모두
        거절됐다. 대신 지금 높이를 목표로 다시 줘 그 자리에 세운다(AGV 노드가 리프트를 멈출 때와 같다)."""
        if not self._moving:
            return
        waiting = self._waiting_hold
        self._waiting_hold = False
        self._finish(False)
        if waiting:
            if self.holder is not None and self.holder.moving:
                self.holder.cancel()
            return
        status = self._client.last_status
        if vehicle_auto(self._client) and not vehicle_held(status):
            return                             # HOLD 가 아니면 차량이 이미 리프트를 세웠다
        self._count += 1
        # 0 mm 아래(음수)는 차량이 거절한다(lift height out of range) — 0 mm 에 세운다(2026-12-23).
        self._client.lift(f"RCS-L{self._count:04d}", max(self._position, 0.0) / 1000.0, self._speed())

    def _track(self, status: dict) -> None:
        self._position = float(status.get("lift_h", 0.0)) * 1000.0
        self.position_changed.emit(self._position)
        if not self._moving:
            return
        error = abs(self._position - self._target)
        state = str(status.get("lift_state") or "")
        if not state:                         # 차량이 lift_state 를 안 채운다 — 높이로만
            if error <= self.TOLERANCE_MM:
                self._finish(True)
            return
        where = f"높이 {self._position:,.0f} mm · 목표 {self._target:,.0f} mm"
        if state in ("RUNNING", "PAUSE"):
            self._state_seen = True
        elif state == "FINISH":
            if error <= self.TOLERANCE_MM:
                self._finish(True)
            elif getattr(self, "_state_seen", False):
                self._fail(f"도착했다고 했지만 {where} — {error:,.0f} mm 다릅니다"
                           f"(허용 ±{self.TOLERANCE_MM:g} mm)")
        elif state == "STOP" and getattr(self, "_state_seen", False):
            if error <= self.TOLERANCE_MM:
                self._finish(True)            # 목표 높이에 섰다 — FINISH 대신 STOP 으로 왔어도 도착이다
            else:
                self._fail(f"목표 전에 멈췄습니다(lift_state STOP, {where})")
