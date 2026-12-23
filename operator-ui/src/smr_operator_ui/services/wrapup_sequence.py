"""처음 자리로 거두기 — ERUT `req/initialize`(if-0.17)를 받으면 장비를 거둬 차량이 떠날 수 있게 한다(2026-12-16).

모든 구역 스캔 · 마킹이 끝나면 로봇은 홈, 리프트는 작업하던 높이, 아웃트리거는 내려간 채로 쉰다. ERUT 가
작업 완료(initialize)를 보내면 이 순서로 거둔다(2026-12-23 사용자):

    1. 아웃트리거 확인 — 내려가 있으면 건너뛰고, 올라가 있으면 내린다. 로봇 · 리프트는 고정돼야 움직인다.
    2. 로봇 홈        — 이미 홈이면 건너뛴다(받침대 위면 홈으로 되돌린다 — 리프트가 움직이므로).
    3. 리프트 0 mm    — 이미 0 이면 건너뛴다. 자동 모드면 리프트 어댑터가 HOLD 를 먼저 만든다.
    4. 리프트 초기화  — ManualCommand(cmd_init = 1) → PLC DM105. 리프트가 위아래로 5 cm 씩 움직이므로 팔이 홈일
                         때만 보낸다. AGV_BUSY(DM003)가 1 이 됐다 0 이 되면 끝이다(그 값을 싣지 않는 옛 AGV 판은
                         INITIALIZE 상태로 본다). 더미 차량이면 건너뛴다.
    5. 파킹           — 팔을 받침대 위로(받침대 태스크). 아웃트리거가 고정돼 있어야 한다(로봇 세이프가드).
    6. 아웃트리거 올림 — 자동 모드는 작업 끝(FINISH), 수동 모드는 ManualCommand(어댑터가 고른다).

캘리브레이션 정보는 다 거둔 뒤 세션이 비운다(erut_session.finish_initialize). 리프트 초기화는 12-21 ~ 12-23 에
뺐다가 다시 넣었다.

일시정지(`pause`)면 지금 단계에서 서고(리프트는 세우고, 홈 · 파킹 로봇은 앱이 세운다 — 리프트 초기화 · 아웃트리거는
PLC 가 마저 한다), 재개(`resume`)면 그 단계부터 잇는다(if-0.17).
끝나면 `finished(True, "")`, 못 하면 `finished(False, 까닭)` 과 실패한 단계(`failed_step`)를 남긴다. 순서는
상태를 주기적으로 보고 나아간다(폴링) — 장비 신호가 늦거나 겹쳐 와도 한 단계씩만 간다.

이 모듈은 장비를 직접 부르지 않는다. 앱이 `hooks` 로 판단 · 동작을 넘긴다:

    outriggers_down() -> bool  아웃트리거가 내려가 차량이 서 있다(고정)
    robot_at_home()  -> bool   팔이 홈에 서 있다(받침대 길 아님 · 태스크 멈춤)
    arm_on_rest()    -> bool   팔이 받침대 위에 쉬고 있다
    send_home()                로봇 홈(받침대 위면 되돌리기) — 거절은 앱이 fail() 로 알린다
    send_rest()                파킹 — 거절 · 실패는 앱이 fail() 로 알린다
    rest_timeout_ms() -> int   파킹 · 홈 한도(속도에 따라 길어진다)
    lift                       리프트 어댑터(move_to · cancel · position · moving · arrived · problem)
    outrigger                  아웃트리거 어댑터(move_to · cancel · moving · arrived · problem)
    vehicle_real()   -> bool   ROS 차량 노드에 붙어 있다(더미면 리프트 초기화를 건너뛴다)
    vehicle                    차량 클라이언트(manual · last_status · busy · command_result · busy_changed · status_changed)
    explain(message) -> str    차량 거절 문구 → 작업자 안내
"""

from __future__ import annotations

import time
from typing import Any

from PyQt6.QtCore import QObject, QTimer, pyqtSignal

#: 단계 이름 → 화면 · 기록 문구.
STEP_TEXT = {
    "secure": "아웃트리거 고정 확인",
    "home": "로봇 홈",
    "lift_zero": "리프트 0 mm",
    "lift_init": "리프트 초기화",
    "park": "로봇 파킹",
    "outrigger": "아웃트리거 올림",
}
STEPS = tuple(STEP_TEXT)

#: 리프트를 0 으로 본다 [mm] — 거치(파킹) 허용과 같다(app.REST_LIFT_TOLERANCE_MM).
LIFT_ZERO_MM = 5.0
#: 초기화는 이 상태에서만 보낸다(AGV permits_initialization).
INIT_READY_STATES = ("STOP", "HOLD")


class LiftInitWatch:
    """보낸 리프트 초기화가 어디까지 갔는가 — "" 없음 · "sent" 보냄 · "running" 도는 중 · "done" 끝.

    PLC 가 한 번에 하는 동작이라 순서를 멈춰도(abort) 리프트는 끝까지 움직인다. 그래서 순서와 따로 센다 — 앱은
    `active` 가 풀릴 때까지 장비가 선 것으로 보지 않는다.
    """

    #: 받아들여진 뒤 이 안에 시작돼야 한다 [ms] / 시작한 뒤 이 안에 끝나야 한다 [ms].
    ENTER_MS = 15_000
    DONE_MS = 180_000

    def __init__(self, vehicle: Any) -> None:
        self._vehicle = vehicle
        self.phase = ""
        self._since = 0.0
        self._by_busy = False

    def begin(self) -> None:
        self.phase = "sent"
        self._since = time.monotonic()
        self._by_busy = False

    def clear(self) -> None:
        self.phase = ""

    @property
    def elapsed_ms(self) -> float:
        """지금 단계에 들어온 뒤 지난 시간."""
        return (time.monotonic() - self._since) * 1000.0

    @property
    def timed_out(self) -> bool:
        return (self.phase == "sent" and self.elapsed_ms > self.ENTER_MS
                or self.phase == "running" and self.elapsed_ms > self.DONE_MS)

    def update(self) -> str:
        """차량 값을 보고 단계를 옮긴다. 지금 단계를 돌려준다."""
        if self.phase not in ("sent", "running"):
            return self.phase
        busy = int(getattr(self._vehicle, "busy", -1))
        if busy >= 0:
            self._by_busy = True
        elif self._by_busy:
            return self.phase                      # 진단이 잠깐 끊겼다 — 끝난 것이 아니다
        state = str((self._vehicle.last_status or {}).get("state") or "")
        moving = busy == 1 if self._by_busy else state == "INITIALIZE"
        if self.phase == "sent" and moving:
            self.phase = "running"
            self._since = time.monotonic()
        elif self.phase == "running" and not moving:
            self.phase = "done"
            self._since = time.monotonic()
        return self.phase

    @property
    def active(self) -> bool:
        """초기화가 아직 돌고 있는가(보내고 시작을 기다리는 동안 포함). 한도를 넘기면 도는 것으로 보지 않는다."""
        return self.update() in ("sent", "running") and not self.timed_out


class WrapUpSequence(QObject):
    """아웃트리거 확인 → 로봇 홈 → 리프트 0 → 리프트 초기화 → 파킹 → 아웃트리거 올림."""

    #: 단계가 바뀌었다 (단계 이름, 화면 문구).
    step_changed = pyqtSignal(str, str)
    #: 진행 알림 한 줄.
    activity = pyqtSignal(str)
    #: 끝 (성공, 실패 까닭).
    finished = pyqtSignal(bool, str)

    POLL_MS = 300
    #: 홈 · 파킹 한도의 바닥 [ms] — 앱 rest_timeout_ms 가 더 길면 그걸 쓴다.
    ROBOT_STEP_MS = 120_000
    #: 리프트 0 · 아웃트리거는 어댑터가 자기 한도로 problem 을 낸다 — 여기서는 넉넉히 덧댄다.
    LIFT_STEP_MS = 240_000
    OUTRIGGER_STEP_MS = 90_000
    #: 초기화를 보내기 전 · 끝난 뒤에 차량이 STOP · HOLD 가 되기를 기다리는 한도 [ms].
    INIT_READY_MS = 20_000

    def __init__(self, hooks: Any, parent: QObject | None = None) -> None:
        super().__init__(parent)
        self.hooks = hooks
        self._step = ""
        self._step_started = 0.0
        self._sent = False
        self._failed_step = ""
        self._paused = False
        self._done_while_paused = False
        self._init = LiftInitWatch(hooks.vehicle)
        self._init_told = False
        self._timer = QTimer(self)
        self._timer.setInterval(self.POLL_MS)
        self._timer.timeout.connect(self._tick)
        hooks.lift.arrived.connect(lambda: self._on_motion_done("lift_zero"))
        hooks.lift.problem.connect(lambda text: self._on_motion_problem("lift_zero", text))
        hooks.outrigger.arrived.connect(lambda: self._on_motion_done("secure", "outrigger"))
        hooks.outrigger.problem.connect(lambda text: self._on_motion_problem("secure", text))
        hooks.outrigger.problem.connect(lambda text: self._on_motion_problem("outrigger", text))
        hooks.vehicle.command_result.connect(self._on_command_result)
        # 일시정지 · abort 로 타이머가 서 있어도 초기화의 시작 · 끝을 놓치지 않는다.
        hooks.vehicle.busy_changed.connect(lambda _busy: self._init.update())
        hooks.vehicle.status_changed.connect(lambda _status: self._init.update())

    # ---- 밖에서 보는 값 --------------------------------------------------------
    @property
    def active(self) -> bool:
        return bool(self._step)

    @property
    def step(self) -> str:
        return self._step

    @property
    def paused(self) -> bool:
        return self.active and self._paused

    @property
    def failed_step(self) -> str:
        """마지막으로 실패한 단계(성공 · 취소면 빈 글자)."""
        return self._failed_step

    @property
    def lift_initializing(self) -> bool:
        """보낸 리프트 초기화가 아직 돌고 있는가 — 순서를 멈춘(abort) 뒤에도 PLC 가 끝낼 때까지 참이다."""
        return self._init.active

    # ---- 시작 · 멈춤 ------------------------------------------------------------
    def start(self) -> bool:
        """처음부터 시작한다. 이미 돌고 있으면 False."""
        if self.active:
            return False
        self._failed_step = ""
        self.activity.emit("작업 끝 정리를 시작합니다 — 아웃트리거 확인 → 로봇 홈 → 리프트 0 → 리프트 초기화 → "
                           "파킹 → 아웃트리거 올림.")
        self._enter("secure")
        self._timer.start()
        QTimer.singleShot(0, self._tick)
        return True

    def cancel(self) -> str:
        """멈춘다(완료를 내지 않는다). 이 순서가 움직이던 리프트 · 아웃트리거는 세운다. 멈춘 단계를 돌려준다.
        로봇(홈 · 파킹)은 앱이 따로 세운다. 리프트 초기화는 PLC 가 마저 한다(lift_initializing)."""
        step = self._step
        if not step:
            return ""
        self._clear()
        if step == "lift_zero" and self.hooks.lift.moving:
            self.hooks.lift.cancel()
        elif step in ("secure", "outrigger") and self.hooks.outrigger.moving:
            self.hooks.outrigger.cancel()
        self.activity.emit(f"작업 끝 정리를 멈췄습니다({STEP_TEXT[step]} 단계).")
        return step

    def pause(self) -> str:
        """그 자리에 선다 — 지금 단계를 돌려준다(앱이 홈 · 파킹 로봇을 세운다). 리프트 0 은 세우고 재개 때 다시 보낸다.
        리프트 초기화 · 아웃트리거는 PLC 가 마저 하므로 기다리기만 멈춘다."""
        if not self.active or self._paused:
            return ""
        self._paused = True
        step = self._step
        self._timer.stop()
        if step == "lift_zero" and self._sent:
            if self.hooks.lift.moving:
                self.hooks.lift.cancel()
            self._sent = False
        elif step == "home":
            self._sent = False                 # 앱이 세운 홈 이동은 재개 때 다시 보낸다
        self.activity.emit(f"처음 자리로 거두기를 일시정지했습니다({STEP_TEXT[step]} 단계).")
        return step

    def resume(self) -> str:
        """멈춘 단계부터 잇는다. 그 단계를 돌려준다(파킹이면 앱이 로봇 태스크를 다시 튼다)."""
        if not self.active or not self._paused:
            return ""
        self._paused = False
        self._step_started = time.monotonic()
        step = self._step
        self.activity.emit(f"처음 자리로 거두기를 잇습니다({STEP_TEXT[step]} 단계부터).")
        self._timer.start()
        if self._done_while_paused:
            self._done_while_paused = False
            self._next()
        else:
            QTimer.singleShot(0, self._tick)
        return step

    def fail(self, reason: str) -> None:
        """앱이 알린 실패(홈 · 파킹 거절 등) — 지금 단계에서 멈추고 끝을 낸다."""
        if self.active:
            self._fail(reason)

    # ---- 진행 ---------------------------------------------------------------------
    def _enter(self, step: str) -> None:
        self._step = step
        self._step_started = time.monotonic()
        self._sent = False
        self.step_changed.emit(step, STEP_TEXT[step])

    def _next(self) -> None:
        index = STEPS.index(self._step) + 1
        if index >= len(STEPS):
            self._clear()
            self.activity.emit("작업 끝 정리를 마쳤습니다 — 팔은 받침대 위, 리프트 0 mm, 아웃트리거 올림.")
            self.finished.emit(True, "")
            return
        self._enter(STEPS[index])
        self._tick()

    def _clear(self) -> None:
        self._timer.stop()
        self._step = ""
        self._sent = False
        self._paused = False
        self._done_while_paused = False

    def _fail(self, reason: str) -> None:
        step = self._step
        self._clear()
        self._failed_step = step
        text = f"{STEP_TEXT.get(step, step)} 단계에서 멈췄습니다 — {reason}"
        self.activity.emit(f"작업 끝 정리 실패: {text}")
        self.finished.emit(False, text)

    def _elapsed_ms(self) -> float:
        return (time.monotonic() - self._step_started) * 1000.0

    def _robot_limit_ms(self) -> int:
        try:
            return max(self.ROBOT_STEP_MS, int(self.hooks.rest_timeout_ms()))
        except Exception:                      # noqa: BLE001 — 한도 계산이 실패해도 바닥값으로 간다
            return self.ROBOT_STEP_MS

    def _lift_mm(self) -> float:
        return float(self.hooks.lift.position)

    def _tick(self) -> None:
        step = self._step
        if not step:
            return
        if self._paused:
            return
        handler = getattr(self, f"_tick_{step}")
        handler()

    # 1. 아웃트리거 고정 확인
    def _tick_secure(self) -> None:
        if not self._sent:
            if self.hooks.outrigger.moving:
                if self._elapsed_ms() > self.OUTRIGGER_STEP_MS:
                    self._fail("움직이던 아웃트리거가 멈추지 않았습니다(시간 초과)")
                return
            if self.hooks.outriggers_down():
                self._next()
                return
            self._sent = True
            self.activity.emit("작업 끝 정리 — 아웃트리거를 내려 고정합니다.")
            self.hooks.outrigger.move_to(1, label="작업 끝 정리 전 고정")
            return
        if self._elapsed_ms() > self.OUTRIGGER_STEP_MS:
            self._fail("아웃트리거가 고정되지 않았습니다(시간 초과)")

    # 2. 로봇 홈
    def _tick_home(self) -> None:
        if self.hooks.robot_at_home():
            self._next()
            return
        if not self._sent:
            self._sent = True
            self.activity.emit("작업 끝 정리 — 로봇을 홈으로 보냅니다.")
            self.hooks.send_home()
            return
        if self._elapsed_ms() > self._robot_limit_ms():
            self._fail(f"{self._robot_limit_ms() // 1000}초 안에 로봇이 홈에 닿지 않았습니다")

    # 3. 리프트 0
    def _tick_lift_zero(self) -> None:
        if not self._sent:
            if abs(self._lift_mm()) <= LIFT_ZERO_MM and not self.hooks.lift.moving:
                self._next()
                return
            self._sent = True
            self.activity.emit(f"작업 끝 정리 — 리프트를 0 mm 로 보냅니다(지금 {self._lift_mm():,.0f} mm).")
            self.hooks.lift.move_to(0.0, " mm", label="작업 끝 정리 0 mm")
            return
        if self._elapsed_ms() > self.LIFT_STEP_MS:
            self._fail("리프트가 0 mm 에 닿지 않았습니다(시간 초과)")

    # 4. 리프트 초기화
    def _tick_lift_init(self) -> None:
        if not self.hooks.vehicle_real():
            self.activity.emit("작업 끝 정리 — 차량이 더미라 리프트 초기화를 건너뜁니다.")
            self._next()
            return
        status = dict(self.hooks.vehicle.last_status or {})
        state = str(status.get("state") or "")
        ready = state in INIT_READY_STATES and not self.hooks.lift.moving
        if not self._sent:
            if not self.hooks.robot_at_home():
                self._fail("로봇 팔이 홈이 아니라 리프트를 초기화하지 않았습니다(리프트가 위아래로 움직입니다)")
            elif ready:
                self._sent = True
                self._init.begin()
                self._init_told = False
                self.activity.emit("작업 끝 정리 — 리프트를 초기화합니다(위아래로 5 cm 쯤 움직입니다).")
                if not self.hooks.vehicle.manual(cmd_init=1) and self._step == "lift_init":
                    self._init.clear()
                    self._fail("리프트 초기화 명령을 보내지 못했습니다 — 차량 연결을 확인하세요")
            elif self._elapsed_ms() > self.INIT_READY_MS:
                self._fail(f"차량이 서 있지 않아 리프트 초기화를 못 했습니다(지금 {state or '?'})")
            return
        code = int(status.get("error_code", 0) or 0)
        if status.get("estop") or code or state == "ERROR":
            self._fail(f"초기화 중 차량 오류 · 비상정지({code or state})")
            return
        phase = self._init.update()
        if phase == "running" and not self._init_told:
            self._init_told = True
            self.activity.emit("작업 끝 정리 — 리프트 초기화 중입니다.")
        if phase == "done":
            if ready:
                self.activity.emit(f"작업 끝 정리 — 리프트 초기화가 끝났습니다(리프트 {self._lift_mm():,.0f} mm).")
                self._next()
            elif min(self._init.elapsed_ms, self._elapsed_ms()) > self.INIT_READY_MS:
                self._fail(f"리프트 초기화는 끝났지만 차량이 서 있는 상태가 아닙니다(지금 {state or '?'})")
            return
        if self._init.timed_out:
            limit = (self._init.ENTER_MS if phase == "sent" else self._init.DONE_MS) // 1000
            self._fail(f"리프트 초기화 명령을 보냈지만 {limit}초 안에 시작되지 않았습니다 — 차량 PLC 를 확인하세요"
                       if phase == "sent" else f"{limit}초가 지나도 리프트 초기화가 끝나지 않았습니다")

    def _on_command_result(self, name: str, ok: bool, message: str) -> None:
        """초기화를 차량이 거절했다 — 순서를 멈춘 뒤에 온 거절이면 기다림만 푼다."""
        if name != "manual_command" or ok or self._init.phase != "sent":
            return
        self._init.clear()
        if self._step == "lift_init" and self._sent:
            self._fail(f"차량이 초기화를 거절했습니다 — {self.hooks.explain(message)}")

    # 5. 파킹
    def _tick_park(self) -> None:
        if self.hooks.arm_on_rest():
            self._next()
            return
        if not self._sent:
            if abs(self._lift_mm()) > LIFT_ZERO_MM:
                self._fail(f"리프트가 {self._lift_mm():,.0f} mm 에 있어 팔을 받침대에 올릴 수 없습니다(0 mm 에서만)")
                return
            self._sent = True
            self.activity.emit("작업 끝 정리 — 로봇 팔을 받침대에 올립니다(파킹).")
            self.hooks.send_rest()
            return
        if self._elapsed_ms() > self._robot_limit_ms():
            self._fail(f"{self._robot_limit_ms() // 1000}초 안에 팔이 받침대 위(파킹)로 확인되지 않았습니다")

    # 6. 아웃트리거 올림
    def _tick_outrigger(self) -> None:
        if not self._sent:
            self._sent = True
            self.activity.emit("작업 끝 정리 — 아웃트리거를 올립니다.")
            self.hooks.outrigger.move_to(0, label="작업 끝 정리 해제")
            return
        if self._elapsed_ms() > self.OUTRIGGER_STEP_MS:
            self._fail("아웃트리거가 올라가지 않았습니다(시간 초과)")

    # ---- 어댑터 결과 ----------------------------------------------------------
    def _on_motion_done(self, *steps: str) -> None:
        if self._step in steps and self._sent:
            if self._paused:
                self._done_while_paused = True     # 일시정지 중에 PLC 가 마저 끝냈다 — 재개 때 다음 단계로
                return
            self._next()

    def _on_motion_problem(self, step: str, text: str) -> None:
        if self._step == step and self._sent:
            self._fail(text)
