"""처음 자리로 거두기 — ERUT `req/initialize`(if-0.17)를 받으면 장비를 거둬 차량이 떠날 수 있게 한다(2026-12-16).

모든 구역 스캔 · 마킹이 끝나면 로봇은 홈, 리프트는 작업하던 높이, 아웃트리거는 내려간 채로 쉰다. ERUT 가
작업 완료(initialize)를 보내면 이 순서로 거둔다(2026-12-23 사용자):

    1. 아웃트리거 확인 — 내려가 있으면 건너뛰고, 올라가 있으면 내린다. 로봇 · 리프트는 고정돼야 움직인다.
    2. 로봇 홈        — 이미 홈이면 건너뛴다(받침대 위면 홈으로 되돌린다 — 리프트가 움직이므로).
    3. 리프트 0 mm    — 이미 0 이면 건너뛴다. 자동 모드면 리프트 어댑터가 HOLD 를 먼저 만든다.
    4. 파킹           — 팔을 받침대 위로(받침대 태스크). 아웃트리거가 고정돼 있어야 한다(로봇 세이프가드).
    5. 아웃트리거 올림 — 자동 모드는 작업 끝(FINISH), 수동 모드는 ManualCommand(어댑터가 고른다).

캘리브레이션 정보는 다 거둔 뒤 세션이 비운다(erut_session.finish_initialize). 리프트 초기화(PLC DM105)는
하지 않는다(2026-12-23 사용자) — 0 mm 로 보내기만 한다. 초기화는 코봇 수동 모드의 수동 제어 화면에서만 한다.

일시정지(`pause`)면 지금 단계에서 서고(리프트는 세우고, 홈 · 파킹 로봇은 앱이 세운다 — 아웃트리거는 PLC 가
마저 한다), 재개(`resume`)면 그 단계부터 잇는다(if-0.17).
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
    "park": "로봇 파킹",
    "outrigger": "아웃트리거 올림",
}
STEPS = tuple(STEP_TEXT)

#: 리프트를 0 으로 본다 [mm] — 거치(파킹) 허용과 같다(app.REST_LIFT_TOLERANCE_MM).
LIFT_ZERO_MM = 5.0


class WrapUpSequence(QObject):
    """아웃트리거 확인 → 로봇 홈 → 리프트 0 → 파킹 → 아웃트리거 올림."""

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

    def __init__(self, hooks: Any, parent: QObject | None = None) -> None:
        super().__init__(parent)
        self.hooks = hooks
        self._step = ""
        self._step_started = 0.0
        self._sent = False
        self._failed_step = ""
        self._paused = False
        self._done_while_paused = False
        self._timer = QTimer(self)
        self._timer.setInterval(self.POLL_MS)
        self._timer.timeout.connect(self._tick)
        hooks.lift.arrived.connect(lambda: self._on_motion_done("lift_zero"))
        hooks.lift.problem.connect(lambda text: self._on_motion_problem("lift_zero", text))
        hooks.outrigger.arrived.connect(lambda: self._on_motion_done("secure", "outrigger"))
        hooks.outrigger.problem.connect(lambda text: self._on_motion_problem("secure", text))
        hooks.outrigger.problem.connect(lambda text: self._on_motion_problem("outrigger", text))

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

    # ---- 시작 · 멈춤 ------------------------------------------------------------
    def start(self) -> bool:
        """처음부터 시작한다. 이미 돌고 있으면 False."""
        if self.active:
            return False
        self._failed_step = ""
        self.activity.emit("작업 끝 정리를 시작합니다 — 아웃트리거 확인 → 로봇 홈 → 리프트 0 → 파킹 → "
                           "아웃트리거 올림.")
        self._enter("secure")
        self._timer.start()
        QTimer.singleShot(0, self._tick)
        return True

    def cancel(self) -> str:
        """멈춘다(완료를 내지 않는다). 이 순서가 움직이던 리프트 · 아웃트리거는 세운다. 멈춘 단계를 돌려준다.
        로봇(홈 · 파킹)은 앱이 따로 세운다."""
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
        아웃트리거는 PLC 가 마저 하므로 기다리기만 멈춘다."""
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

    # 4. 파킹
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

    # 5. 아웃트리거 올림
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
