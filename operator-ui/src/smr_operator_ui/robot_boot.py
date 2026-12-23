"""설비 전원을 켰을 때 로봇 컨트롤러 부팅을 기다렸다가 전원 ON · 브레이크 해제까지 한다(2026-11-27).

RCS · PLC 는 바로 켜지는데 로봇 컨트롤러는 부팅이 오래 걸린다. 켜자마자 「로봇 부팅 중」 창을 띄우고:

  1. 로봇 제어 노드가 로봇에 붙기를 기다린다(노드가 RECONNECT_S 마다 스스로 다시 붙는다)
  2. 전원 ON · 브레이크 해제 전에 **원격 모드 · 자동 모드**를 맞춘다(2026-11-27) — 원격 모드여야 30001 로
     보낸 스크립트를 받고, 자동 모드여야 안전정지(전원이 안 꺼지는 정지) · 안전 리셋이 먹는다.
       제어 방식(레지스터 71)이 Remote(2)가 아니면 29999 remoteControl -on 을 보내고 Remote 가 되기를 기다린다.
       작동 모드(레지스터 72)가 수동(1)이면 기다린다 — 29999 에 자동 모드로 바꾸는 명령이 없다(V2.15 대시보드
       명령표 · 사용 설명서). 펜던트에서 자동 모드로 바꾸거나 안전 IO 「작동 모드 입력」(SF09)으로 정한다.
  3. 로봇 모드(레지스터 66)를 보고
       POWER_OFF(3)  → 전원 ON(29999 robotControl -on)
       IDLE(5)       → 브레이크 해제(29999 brakeRelease)
       RUNNING(7)    → 끝 — 「로봇 부팅 완료」를 보이고 창을 스스로 닫는다
     BOOTING(2) · POWER_ON(4) 은 기다린다. CONFIRM_SAFETY(1) 는 펜던트에서 안전 설정을 확인해야
     한다 — 손대지 않고 알린다.
  3. 명령이 안 먹으면 RETRY_S 뒤 다시 보낸다.

창의 「닫기」를 누르면 자동 진행을 멈춘다(작업자가 손으로 하겠다는 뜻). 연결 설정에서 「연결 해제」를
눌러도 멈춘다.

**RCS 최초 시작 때만** 켠다(2026-11-27). 충돌 · 비상정지 · 에러로 로봇팔만 꺼진 경우(컨트롤러 · RCS 는 켜진
채)에는 RCS 가 켜면 안 된다 — RCS 는 비상정지로 꺼지지 않으므로, RCS 를 켤 때는 컨트롤러가 이미 떠 있어도
팔을 켠다(사용자 결정):
  * RCS 를 켠 뒤 한 번만 돈다 — 끝나거나 멈추면 다시는 안 돈다(이후 팔이 꺼져도 손대지 않는다).
  * 도는 중에 비상정지 · 안전정지가 들어오면 바로 멈춘다.
"""

from __future__ import annotations

import time
from typing import Callable

from PyQt6.QtCore import QObject, Qt, QTimer, pyqtSignal
from PyQt6.QtWidgets import QDialog, QLabel, QPushButton, QVBoxLayout, QWidget

MODE_CONFIRM_SAFETY, MODE_BOOTING, MODE_POWER_OFF, MODE_POWER_ON, MODE_IDLE, MODE_RUNNING = 1, 2, 3, 4, 5, 7
#: 로봇 모드 이름 — 알림에 원값과 함께 쓴다.
ARM_MODE_NAMES = {0: "DISCONNECTED", 1: "CONFIRM_SAFETY", 2: "BOOTING", 3: "POWER_OFF", 4: "POWER_ON", 5: "IDLE",
                  6: "BACKDRIVE", 7: "RUNNING", 8: "UPDATING_FW", 9: "WAIT_CALIB"}


def arm_mode(register: int | None, primary: int | None) -> int | None:
    """판단에 쓸 로봇 모드 — 레지스터 66 과 30001 robot_mode 가 같으면(또는 30001 을 모르면) 그 값, 다르면 None.

    세이프가드가 풀린 뒤 66 만 보고 브레이크 잠김(IDLE)으로 판단해 태스크를 안 보내고, 리셋에서 브레이크 해제까지
    한 일이 있었다(2026-12-18 현장 — 실제로는 브레이크가 안 걸렸다). 두 곳이 다르면 어느 쪽도 믿지 않는다.
    """
    if primary is None or register == primary:
        return register
    return None


def arm_modes_differ(register: int | None, primary: int | None) -> bool:
    return register is not None and primary is not None and register != primary


def arm_modes_text(register: int | None, primary: int | None) -> str:
    """「로봇 모드 레지스터 66 IDLE(5) · 30001 RUNNING(7)」 — 알림 · 기록용."""
    def one(code: int | None) -> str:
        return "모름" if code is None else f"{ARM_MODE_NAMES.get(code, '알 수 없음')}({code})"
    return f"로봇 모드 레지스터 66 {one(register)} · 30001 {one(primary)}"


#: 제어 방식(레지스터 71) Remote · 작동 모드(레지스터 72) 자동 · 수동.
CONTROL_REMOTE = 2
OPERATION_AUTOMATIC, OPERATION_MANUAL = 0, 1


class RobotBootDialog(QDialog):
    """「로봇 부팅 중」 창 — 모달이 아니다(그동안 다른 화면을 써도 된다)."""

    closed_by_user = pyqtSignal()

    def __init__(self, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("RobotBootDialog")
        self.setWindowTitle("로봇 부팅")
        self.setModal(False)
        # 글자가 잘리지 않게 넉넉히(2026-11-27 — 460 에서 「확인한 뒤 …」 줄이 잘렸다).
        self.setMinimumSize(640, 280)
        layout = QVBoxLayout(self)
        self.title = QLabel("로봇 부팅 중")
        self.title.setObjectName("SectionTitle")
        self.text = QLabel("")
        self.text.setWordWrap(True)
        self.text.setAlignment(Qt.AlignmentFlag.AlignLeft | Qt.AlignmentFlag.AlignTop)
        self.close_button = QPushButton("닫기 (자동 진행 멈춤)")
        self.close_button.clicked.connect(self._user_close)
        layout.addWidget(self.title)
        layout.addWidget(self.text, 1)
        layout.addWidget(self.close_button, 0, Qt.AlignmentFlag.AlignRight)
        self._closing_by_code = False

    def show_state(self, title: str, text: str) -> None:
        self.title.setText(title)
        self.text.setText(text)

    def finish(self) -> None:
        self._closing_by_code = True
        self.close()

    def _user_close(self) -> None:
        self.closed_by_user.emit()
        self.finish()

    def closeEvent(self, event) -> None:  # noqa: N802 — Qt 이름
        if not self._closing_by_code:
            self.closed_by_user.emit()      # 창의 X 로 닫아도 멈춘다
        super().closeEvent(event)


class RobotBootAssist(QObject):
    """부팅을 기다렸다가 전원 ON · 브레이크 해제. 명령은 `send(이름)` 으로 보낸다(RosStatusClient.call_command)."""

    #: 같은 명령을 다시 보내기까지 [s] — 전원 ON 은 POWER_ON(4) 을 지나 IDLE 이 되기까지 시간이 걸린다.
    RETRY_S = 20.0
    #: 이만큼 지나도 끝나지 않으면 창에 확인할 것을 적는다(자동 진행은 계속) [s].
    WARN_S = 600.0
    #: 「부팅 완료」를 보여 주고 창을 닫기까지 [ms].
    DONE_CLOSE_MS = 3000

    activity = pyqtSignal(str)
    finished = pyqtSignal(bool)        # True = RUNNING 까지 됨, False = 작업자가 멈춤

    def __init__(self, send: Callable[[str], object], parent: QWidget | None = None,
                 dialog: RobotBootDialog | None = None) -> None:
        super().__init__(parent)
        self._send = send
        self.dialog = dialog if dialog is not None else RobotBootDialog(parent)
        self.dialog.closed_by_user.connect(lambda: self.cancel("작업자가 닫았습니다"))
        self._active = False
        self._connected = False
        self._mode: int | None = None
        self._control: int | None = None       # 제어 방식(71)
        self._operation: int | None = None     # 작동 모드(72)
        self._sent: dict[str, float] = {}
        self._started = 0.0

        self._timer = QTimer(self)
        self._timer.setInterval(1000)
        self._timer.timeout.connect(self._tick)

    @property
    def active(self) -> bool:
        return self._active

    def start(self) -> None:
        if self._active:
            return
        self._active = True
        self._started = time.monotonic()
        self._sent.clear()
        self.dialog.show()
        self._timer.start()
        self._refresh()

    def cancel(self, why: str = "") -> None:
        if not self._active:
            return
        self._active = False
        self._timer.stop()
        self.dialog.finish()
        self.activity.emit(f"로봇 부팅 자동 진행을 멈췄습니다{' — ' + why if why else ''}. "
                           "전원 · 브레이크는 Cobot 수동 제어에서 하세요.")
        self.finished.emit(False)

    def on_connected(self, connected: bool) -> None:
        self._connected = bool(connected)
        if not connected:
            self._mode = None
        self._refresh()

    def on_mode(self, code: int, _name: str = "") -> None:
        self._mode = int(code)
        self._refresh()

    def on_control_method(self, code: int, _name: str = "") -> None:
        self._control = int(code)
        self._refresh()

    def on_operation_mode(self, code: int, _name: str = "") -> None:
        self._operation = int(code)
        self._refresh()

    def on_fault(self, active: bool) -> None:
        """비상정지 · 안전정지가 들어왔다 — 자동 진행을 바로 멈춘다(사고 뒤에는 RCS 가 켜지 않는다)."""
        if active:
            self.cancel("비상정지 · 안전정지가 들어왔습니다")

    def on_command_result(self, name: str, ok: bool, message: str) -> None:
        """전원 ON · 브레이크 해제가 거절됐다 — 창에 적고 RETRY_S 뒤 다시 보낸다."""
        if self._active and name in ("power_on", "brake_release") and not ok:
            self._failed = f"{'전원 ON' if name == 'power_on' else '브레이크 해제'} 거절 — {message}"
            self._refresh()

    # ------------------------------------------------------------------
    def _tick(self) -> None:
        self._refresh()

    def _elapsed(self) -> int:
        return int(time.monotonic() - self._started)

    def _send_once(self, name: str) -> bool:
        """name 을 보낸다 — 방금 보냈으면(RETRY_S 안) 건너뛴다. 보냈으면 True."""
        now = time.monotonic()
        if now - self._sent.get(name, -1e9) < self.RETRY_S:
            return False
        self._sent[name] = now
        self._failed = ""
        self._send(name)
        return True

    def _modes_ready(self, tail: str) -> bool:
        """전원 ON · 브레이크 해제 전에 원격 모드 · 자동 모드인가. 아니면 맞추거나 기다리고 False."""
        if self._control != CONTROL_REMOTE:
            if self._send_once("remote_control_on"):
                self.activity.emit("로봇 부팅 — 원격 모드를 켭니다(remoteControl -on).")
            self.dialog.show_state("로봇 부팅 중", "원격 모드로 바꾸는 중입니다 — 원격 모드여야 RCS 명령(30001)을 받습니다."
                                   + tail)
            return False
        if self._operation == OPERATION_MANUAL:
            self.dialog.show_state("로봇 부팅 중 — 자동 모드 필요",
                                   "로봇이 수동 모드입니다 — 펜던트에서 자동 모드로 바꾸세요(자동 모드여야 안전정지 · "
                                   "안전 리셋이 먹습니다). 바뀌면 이어서 전원 ON · 브레이크 해제를 합니다." + tail)
            return False
        return True

    def _refresh(self) -> None:
        if not self._active:
            return
        elapsed = self._elapsed()
        failed = getattr(self, "_failed", "")
        tail = f"\n\n⚠ {failed}" if failed else ""
        if elapsed > self.WARN_S:
            tail += (f"\n\n{int(self.WARN_S // 60)}분 넘게 걸리고 있습니다 — 로봇 컨트롤러 전원 · 랜 케이블 · "
                     "연결 설정의 로봇 IP 를 확인하세요.")
        if not self._connected:
            self.dialog.show_state("로봇 부팅 중", f"로봇 컨트롤러 부팅을 기다립니다 — {elapsed} 초 경과.\n"
                                   "부팅이 끝나 연결되면 전원 ON · 브레이크 해제까지 자동으로 합니다." + tail)
            return
        mode = self._mode
        if mode is None or mode in (0, MODE_BOOTING):
            self.dialog.show_state("로봇 부팅 중", f"연결됐습니다 — 컨트롤러가 준비되기를 기다립니다({elapsed} 초)." + tail)
        elif mode == MODE_CONFIRM_SAFETY:
            self.dialog.show_state("로봇 부팅 중", "안전 설정 확인이 필요합니다 — 펜던트에서 안전 설정을 확인하세요. "
                                   "확인되면 이어서 자동으로 진행합니다." + tail)
        elif mode in (MODE_POWER_OFF, MODE_IDLE) and not self._modes_ready(tail):
            return
        elif mode == MODE_POWER_OFF:
            if self._send_once("power_on"):
                self.activity.emit("로봇 부팅 — 전원 ON 을 보냈습니다.")
            self.dialog.show_state("로봇 부팅 중", "전원을 켜는 중입니다(전원 ON)." + tail)
        elif mode == MODE_POWER_ON:
            self.dialog.show_state("로봇 부팅 중", "전원이 들어오는 중입니다 — 끝나면 브레이크를 풉니다." + tail)
        elif mode == MODE_IDLE:
            if self._send_once("brake_release"):
                self.activity.emit("로봇 부팅 — 브레이크 해제를 보냈습니다.")
            self.dialog.show_state("로봇 부팅 중", "브레이크를 푸는 중입니다(브레이크 해제)." + tail)
        elif mode == MODE_RUNNING:
            self._done()
        else:
            self.dialog.show_state("로봇 부팅 중", f"로봇 모드 {mode} — 기다립니다." + tail)

    def _done(self) -> None:
        self._active = False
        self._timer.stop()
        self.dialog.show_state("로봇 부팅 완료", "로봇 부팅 완료 — 전원 ON · 브레이크 해제가 끝났습니다.")
        self.dialog.close_button.setEnabled(False)
        self.activity.emit("로봇 부팅 완료 — 전원 ON · 브레이크 해제가 끝났습니다.")
        QTimer.singleShot(self.DONE_CLOSE_MS, self.dialog.finish)
        self.finished.emit(True)


# ---------------------------------------------------------------- PLC 안전정지 넘겨주기 (2026-12-22)
class SafeguardHandover(QObject):
    """PLC 와 DO4 로 주고받는다(2026-12-22 사용자). DO4 는 PLC 의 답을 기다리는 동안만 켠다 — 그 밖에는 늘 끈다.

    1. 넘겨주기(RCS 를 켠 뒤 한 번) — PLC 는 켜진 뒤 처음에는 안전정지를 걸지 않고 DO4 를 기다린다(먼저 걸면 로봇이
       IDLE 에서 브레이크를 못 푼다):
         로봇 RUNNING · 정상 + 아웃트리거 해제(handover_ready) → DO4 켬 → 세이프가드 정지(5 · 12) → DO4 끔
       안 걸려도 HOLD_S 뒤에는 끈다 — 걸릴 때까지 켜 두지 않는다(2026-12-22 사용자). 켜 둔 채면 PLC 가 다음
       정지를 곧바로 재설정할 수 있다. 그때는 알리고, 아웃트리거가 다음에 풀릴 때 다시 한다.
    2. 재설정 요청(자동 · 코봇 모드에서 아웃트리거가 고정될 때마다) — PLC 는 안전을 위해 세이프가드 정지를 건 채
       두고, DO4 가 켜진 것을 읽어야 재설정을 준다:
         세이프가드 정지(5 · 12) + 아웃트리거 고정(reset_ready) → DO4 켬 → 로봇 정상(1 · 2) → DO4 끔

      * 아웃트리거가 이미 고정돼 있고 로봇이 정상이면 기다릴 답이 없다 — 켜지 않는다. 넘겨주기는 다음에 아웃트리거가
        풀릴 때 한다(예전에는 걸릴 때까지 켜 둬서, 내려간 채 켜면 DO4 가 계속 켜져 있었다).
      * 기다리던 조건이 사라지면(고정 ↔ 해제 · 비상정지 · 주행 수동 · 차량 상태 모름) 답이 오기 전이라도 끈다.
      * 재설정은 정상이 될 때까지 켜 둔다 — 안 되면 앱이 E9204 로 알린다.
      * 다시 켜기 전에 반드시 꺼진 것을 확인한다 — PLC 가 새 요청으로 알아보게.
      * RUNNING 인데 이미 세이프가드 정지면(RCS 만 다시 켬) PLC 가 걸고 있는 것이다 — 넘겨주기는 끝난 것으로 본다.
      * 비상정지 · 보호정지는 PLC 의 답이 아니다.
      * 출력 값(레지스터 2)을 다시 읽어 확인하고, 안 바뀌었으면 RETRY_S 마다 다시 보낸다.
    """

    DO_INDEX = 4
    SETTLE_S = 1.0
    RETRY_S = 3.0
    #: 넘겨주기에서 DO4 를 켜 두는 한도 [s] — 켜진 것이 읽힌 때부터. 켜진 것조차 안 읽히면 LIMIT_S 에 그만둔다.
    HOLD_S = 3.0
    LIMIT_S = 10.0
    #: 끄라고 보낸 뒤 이만큼 꺼진 채로 읽히면 꺼진 것으로 본다 [s] — 노드는 0.1 초마다 읽는다.
    OFF_CONFIRM_S = 1.0

    activity = pyqtSignal(str)
    #: DO4 를 켰는데 안전정지가 안 걸려 껐다 — 아웃트리거가 풀릴 때마다 많아야 한 번.
    not_engaged = pyqtSignal()

    def __init__(self, send: Callable[[int, bool], object], parent: QObject | None = None,
                 reset_ready: Callable[[], bool] = lambda: False,
                 handover_ready: Callable[[], bool] = lambda: True) -> None:
        super().__init__(parent)
        self._send = send
        self._reset_ready = reset_ready          # 지금 세이프가드를 풀어도 되는가(아웃트리거 고정 등 — 앱이 가린다)
        self._handover_ready = handover_ready    # 지금 DO4 를 켜면 PLC 가 안전정지를 걸 때인가(아웃트리거 해제)
        # "wait_running"(넘겨주기 전) · "done"(넘겨줌) 은 쉬는 상태 — DO4 꺼짐
        # "wait_stop"(안전정지를 기다림) · "reset"(재설정을 기다림) 은 DO4 켜짐 → "turn_off" → 쉬는 상태
        self.state = "wait_running"
        self._after_off = "wait_running"
        self._lit = False                        # 켜라고 보냈고 꺼진 것을 아직 확인하지 못했다
        self._off_sent = False
        self._off_seen = False
        self._connected = False
        self._mode: int | None = None
        self._primary: int | None = None
        self._safety: int | None = None
        self._output: bool | None = None
        self._ready_since: float | None = None
        self._sent_at = -1e9
        self._on_at = 0.0
        self._lit_at: float | None = None        # 켜진 것이 처음 읽힌 때
        self._tried = False                      # 이번에 풀린 동안 이미 해 봤다
        self._timer = QTimer(self)
        self._timer.setInterval(500)
        self._timer.timeout.connect(self._step)
        self._timer.start()

    def on_connected(self, connected: bool) -> None:
        # 마지막 값은 지우지 않는다 — RosStatusClient 는 바뀔 때만 알려, 지우면 다시 붙은 뒤 같은 값을 못 받는다.
        self._connected = bool(connected)
        self._step()

    def on_mode(self, code: int, _name: str = "") -> None:
        self._mode = None if int(code) < 0 else int(code)
        self._step()

    def on_primary_mode(self, code: int) -> None:
        self._primary = None if int(code) < 0 else int(code)
        self._step()

    def on_safety_mode(self, code: int) -> None:
        self._safety = None if int(code) < 0 else int(code)
        self._step()

    def on_digital_out(self, bits: int) -> None:
        self._output = bool(int(bits) >> self.DO_INDEX & 1)
        self._off_seen = self._off_sent and not self._output
        self._step()

    def check(self, *_args) -> None:
        """차량 상태가 바뀌었다 — 바로 다시 본다."""
        self._step()

    def _write(self, on: bool) -> None:
        now = time.monotonic()
        if self._output is on or now - self._sent_at < self.RETRY_S:
            return
        self._sent_at = now
        self._lit = self._lit or on
        self._send(self.DO_INDEX, on)

    def _turn_on(self, state: str) -> None:
        self.state = state
        self._sent_at = -1e9               # 새 값은 기다리지 않고 바로 보낸다
        self._lit = True

    def _turn_off(self, then: str) -> None:
        self.state, self._after_off = "turn_off", then
        self._sent_at = -1e9
        self._off_sent = self._off_seen = False

    def _step(self) -> None:
        if not self._connected:
            self._ready_since = None
            return
        now = time.monotonic()
        running = arm_mode(self._mode, self._primary) == MODE_RUNNING
        engaged = self._safety in SAFETY_INPUT_STOP_MODES
        normal = self._safety is None or self._safety in SAFETY_NORMAL_MODES
        to_reset = engaged and self._reset_ready()
        handover_ready = self._handover_ready()
        if not handover_ready:
            self._tried = False
        to_hand_over = running and handover_ready and not self._tried
        if not (to_hand_over or (running and engaged)):
            self._ready_since = None
        elif self._ready_since is None:
            self._ready_since = now
        settled = self._ready_since is not None and now - self._ready_since >= self.SETTLE_S

        if self.state in ("wait_running", "done"):
            if to_reset:
                # 넘겨주기 전이라도 이미 걸려 있으면 PLC 가 인터락을 쥔 것이다 — 넘겨주기는 필요 없다.
                self._turn_on("reset")
                self.activity.emit("아웃트리거가 고정돼 있습니다 — PLC 에 로봇 세이프가드 재설정을 요청합니다(DO4 켬).")
            elif self.state == "wait_running" and settled and engaged:
                self._turn_off("done")
            elif self.state == "wait_running" and settled and normal:
                self._turn_on("wait_stop")
                self._on_at, self._lit_at = now, None
                self.activity.emit("로봇이 켜졌습니다(RUNNING) — PLC 에 알립니다(DO4 켬). 안전정지가 걸리기를 기다립니다.")
            elif self._output:
                self._turn_off(self.state)            # 기다릴 답이 없는데 켜져 있다(예전 RCS 가 남긴 것 등)
        elif self.state == "wait_stop":
            if engaged:
                self._turn_off("done")
                self.activity.emit("PLC 가 안전정지를 걸었습니다 — DO4 를 끕니다. 아웃트리거를 고정하면 풉니다.")
            elif not handover_ready:
                self._turn_off("wait_running")
                self.activity.emit("아웃트리거가 고정됐거나 차량 상태를 알 수 없어 DO4 를 끕니다 — "
                                   "아웃트리거가 풀리면 PLC 에 다시 알립니다.")
            else:
                if self._output and self._lit_at is None:
                    self._lit_at = now
                if (self._lit_at is not None and now - self._lit_at >= self.HOLD_S
                        or now - self._on_at >= self.LIMIT_S):
                    self._tried = True
                    self._turn_off("wait_running")
                    self.not_engaged.emit()
        elif self.state == "reset" and not to_reset:
            self._turn_off("done")

        if self.state in ("wait_stop", "reset"):
            self._write(True)
        elif self.state == "turn_off":
            self._finish_off(now)

    def _finish_off(self, now: float) -> None:
        if self._lit and not self._off_sent:
            # 켜진 것을 읽기 전에 답이 왔을 수 있다 — 꺼져 보여도 한 번은 꼭 끈다.
            self._off_sent, self._sent_at = True, now
            self._send(self.DO_INDEX, False)
        else:
            self._write(False)
        if self._output is False and (not self._lit or self._off_seen
                                      or now - self._sent_at >= self.OFF_CONFIRM_S):
            self._lit = False
            self.state = self._after_off


# ---------------------------------------------------------------- 알람 복구 (2026-12-01)
#: 30001 safety_mode — 1 정상 · 2 감소 · 3 보호정지 · 4 복구(관절 한계 밖) · 5 안전보호정지 · 6 · 7 비상정지 ·
#: 8 위반 · 9 고장 · 12 자동 모드 안전보호정지 · 13 3위치 스위치 정지.
SAFETY_NORMAL_MODES = (1, 2)
SAFETY_PROTECTIVE_MODES = (3, 5, 12, 13)
#: 입력으로 건 세이프가드 정지 — 5 세이프가드 · 12 자동 모드 세이프가드(PLC 가 CI0 · CI1 B접점을 끊는다). 팔 전원은
#: 켜진 채다. 대시보드 명령으로는 풀리지 않고, safety -r 을 보내면 켜져 있던 팔까지 꺼져 전원 ON · 브레이크 해제를
#: 다시 해야 한다 — 보내지 않는다(2026-12-14).
SAFETY_INPUT_STOP_MODES = (5, 12)
SAFETY_RECOVERY = 4
SAFETY_ESTOP_MODES = (6, 7)
SAFETY_POWER_FAULT_MODES = (8, 9)


class RobotRecovery(QObject):
    """RCS 리셋(ERUT reset · 화면 알람 리셋) 때 로봇 알람을 풀고 RUNNING · 정상 모드까지 되살린다.

    팔 전원이 꺼진 오류냐 아니냐로 리셋을 가른다(사용자 지시 2026-12-01):
      · 보호정지 · 안전보호정지(safety_mode 3 · 5 · 12 · 13)이고 팔이 켜져 있다 → unlockProtectiveStop
        (에러만 푼다 — safety -r 은 켜져 있던 팔도 끈다)
      · 팔 전원이 꺼진 오류(위반 8 · 고장 9, 또는 전원 꺼짐에 정상이 아닌 안전 모드) → safety -r
      · 그다음 POWER_OFF → 전원 ON(robotControl -on), IDLE → 브레이크 해제, RUNNING · 정상 모드면 끝
      · 처음과 끝에 closeSafetyDialog — 펜던트에 떠 있는 알람 창을 닫는다
    위 명령은 로컬 제어 모드에서 막힌다(대시보드 표 1-3) — 원격 모드(레지스터 71 = 2)부터 맞춘다. 수동 모드 ·
    비상정지 눌림 · 복구 모드(4) · 안전 설정 확인(로봇 모드 1)은 손으로 해야 해서 알리고 기다린다.
    세이프가드 정지(5 · 12)는 PLC 몫이다 — 아웃트리거 해제(차량 이동) · 비상정지 동안 PLC 가 CI0 · CI1 을
    끊고, 고정되면 되살린 뒤 재설정(CI4 · CI5)으로 푼다. RCS 가 풀 수 없으니 알람 창만 닫고 PLC 에 넘긴다
    (held_by_plc — 실패가 아니다, 2026-12-14. 예전에는 unlockProtectiveStop 을 180 초 보내다 「리셋 실패」를 냈다).
    상태가 안 바뀌면 같은 명령을 RETRY_S 마다 다시 보내고, LIMIT_S 가 지나면 실패로 끝낸다.
    충돌 정지(보호정지 3)는 팔 전원은 켜 둔 채 브레이크를 잠근다 — 보호정지를 풀면 안전 모드가 먼저 정상으로
    돌아오고 로봇 모드는 그 뒤에 IDLE 로 떨어진다. 그래서 정상이 SETTLE_S 동안 이어져야 끝내고, 그 사이 IDLE 이
    되면 브레이크 해제까지 한다(2026-12-17 — 예전에는 정상이 보이자마자 끝내 팔이 IDLE 에 남았다).
    켜져 있던 팔의 브레이크를 풀어야 했으면(충돌 정지) 한 번 brakes_locked 를 낸다 — 사람이 끼었을 수 있으니
    앱은 하던 작업을 정지하고 이어 가지 않는다(2026-12-17 사용자 결정). 팔 전원이 꺼진 오류를 되살리며 거치는
    브레이크 해제(safety -r · 전원 ON 뒤)는 여기에 들지 않는다.
    """

    RETRY_S = 10.0
    LIMIT_S = 180.0
    #: 정상(RUNNING · 안전 정상)이 이만큼 이어져야 리셋 완료로 본다 [s].
    SETTLE_S = 3.0

    activity = pyqtSignal(str)
    #: (RUNNING · 정상까지 됐는가, 까닭)
    finished = pyqtSignal(bool, str)
    #: 세이프가드 정지(5 · 12)라 PLC 재설정에 넘기고 끝냈다 — finished 는 내지 않는다.
    held_by_plc = pyqtSignal()
    #: 켜져 있던 팔의 브레이크가 잠겨 있어 풀었다(충돌 정지) — 리셋마다 한 번.
    brakes_locked = pyqtSignal()

    def __init__(self, send: Callable[[str], object], parent: QObject | None = None) -> None:
        super().__init__(parent)
        self._send = send
        self._active = False
        self._connected = False
        self._mode: int | None = None
        self._primary: int | None = None       # 30001 robot_mode(2026-12-18) — 66 과 맞대어 본다
        self._safety: int | None = None
        self._safety_stop = False
        self._estop = False
        self._control: int | None = None
        self._operation: int | None = None
        self._sent: dict[str, float] = {}
        self._started = 0.0
        self._healthy_since: float | None = None
        self._brake_lock_seen = False
        self._idle_expected = False
        self._said = ""
        self._timer = QTimer(self)
        self._timer.setInterval(1000)
        self._timer.timeout.connect(self._step)

    @property
    def active(self) -> bool:
        return self._active

    # ---- 상태 (RosStatusClient 시그널) ------------------------------------
    def on_connected(self, connected: bool) -> None:
        self._connected = bool(connected)
        if not connected:
            self._mode = None
            self._primary = None
        self._step()

    def on_mode(self, code: int, _name: str = "") -> None:
        self._mode = int(code)
        self._step()

    def on_primary_mode(self, code: int) -> None:
        self._primary = None if int(code) < 0 else int(code)
        self._step()

    def _arm(self) -> int | None:
        return arm_mode(self._mode, self._primary)

    def _modes(self) -> str:
        return arm_modes_text(self._mode, self._primary)

    def on_safety_mode(self, code: int) -> None:
        self._safety = None if int(code) < 0 else int(code)
        self._step()

    def on_safety_stop(self, stopped: bool) -> None:
        self._safety_stop = bool(stopped)

    def on_estop(self, pressed: bool) -> None:
        self._estop = bool(pressed)

    def on_control_method(self, code: int, _name: str = "") -> None:
        self._control = int(code)

    def on_operation_mode(self, code: int, _name: str = "") -> None:
        self._operation = int(code)

    def on_command_result(self, name: str, ok: bool, message: str) -> None:
        if self._active and not ok and name in self.COMMAND_NAMES:
            self._say(f"로봇 리셋 — {self.COMMAND_NAMES[name]} 거절: {message} (다시 보냅니다)")

    @property
    def brake_lock_seen(self) -> bool:
        """이번 리셋에서 켜져 있던 팔의 브레이크를 풀었는가(충돌 정지)."""
        return self._brake_lock_seen

    COMMAND_NAMES = {"close_safety_dialog": "알람 창 닫기(closeSafetyDialog)",
                     "unlock_protective_stop": "보호정지 해제(unlockProtectiveStop)",
                     "safety_reset": "안전 리셋", "power_on": "전원 ON",
                     "brake_release": "브레이크 해제", "remote_control_on": "원격 모드 켜기"}

    # ---- 시작 · 끝 -------------------------------------------------------
    def healthy(self) -> bool:
        """RUNNING 이고 안전 모드가 정상이다(safety_mode 를 모르면 안전정지 표시로 본다)."""
        if self._arm() != MODE_RUNNING or self._estop:
            return False
        if self._safety is None:
            return not self._safety_stop
        return self._safety in SAFETY_NORMAL_MODES

    def start(self, idle_expected: bool = False) -> bool:
        """리셋 — 알람 창을 닫고, 정상이 아니면 되살리기 시작. 되살리는 중이면 True.

        `idle_expected` — 작업 준비 중 브레이크가 잠겨 있어(IDLE) RCS 가 스스로 건 리셋이다(2026-12-23). 충돌 정지가
        아니므로 brakes_locked 를 내지 않는다(작업을 이어 간다).
        """
        if self._active:
            return True
        if not self._connected:
            self.activity.emit("로봇 리셋 — 로봇과 연결이 없어 로봇 알람은 풀지 못했습니다.")
            return False
        self._send("close_safety_dialog")
        if self.healthy():
            return False
        self._active = True
        self._started = time.monotonic()
        self._sent = {"close_safety_dialog": self._started}
        self._healthy_since = None
        self._brake_lock_seen = False
        self._idle_expected = bool(idle_expected)
        self._said = ""
        self.activity.emit("로봇 리셋 — 로봇 알람을 풀고 RUNNING(정상)까지 되살립니다.")
        self._timer.start()
        self._step()
        return True

    def cancel(self, why: str = "") -> None:
        if self._active:
            self._end(False, why or "멈춤")

    def _end(self, ok: bool, why: str) -> None:
        self._active = False
        self._timer.stop()
        if ok:
            self._send("close_safety_dialog")
            self.activity.emit("로봇 리셋 완료 — RUNNING · 정상 모드입니다.")
        else:
            self.activity.emit(f"로봇 리셋 실패 — {why}")
        self.finished.emit(ok, why)

    # ---- 한 걸음 -----------------------------------------------------------
    def _say(self, text: str) -> None:
        if text != self._said:
            self._said = text
            self.activity.emit(text)

    def _send_once(self, name: str, text: str) -> None:
        now = time.monotonic()
        if now - self._sent.get(name, -1e9) < self.RETRY_S:
            return
        self._sent[name] = now
        self._send(name)
        self._say(f"로봇 리셋 — {text}")

    def _step(self) -> None:
        if not self._active:
            return
        if self.healthy():
            now = time.monotonic()
            if self._healthy_since is None:
                self._healthy_since = now
            if now - self._healthy_since >= self.SETTLE_S:
                self._end(True, "")
            return
        self._healthy_since = None
        if time.monotonic() - self._started > self.LIMIT_S:
            self._end(False, f"{int(self.LIMIT_S)}초 안에 RUNNING · 정상 모드가 되지 않았습니다 "
                             f"({self._modes()} · 안전 모드 {self._safety})")
            return
        if not self._connected:
            self._say("로봇 리셋 — 로봇 연결을 기다립니다.")
            return
        safety, mode = self._safety, self._arm()
        if self._estop or safety in SAFETY_ESTOP_MODES:
            self._say("로봇 리셋 — 비상정지가 눌려 있습니다. 비상정지 버튼을 풀면 이어서 합니다.")
            return
        if safety in SAFETY_INPUT_STOP_MODES:
            # PLC 가 건 세이프가드 — 풀 명령이 없다(safety -r 도 안 된다). 재설정은 PLC 가 한다.
            self._active = False
            self._timer.stop()
            self.held_by_plc.emit()
            return
        if self._control != CONTROL_REMOTE:
            self._send_once("remote_control_on", "원격 모드를 켭니다(알람 해제 명령은 원격 모드에서만 먹습니다).")
            return
        if self._operation == OPERATION_MANUAL:
            self._say("로봇 리셋 — 로봇이 수동 모드입니다. 펜던트에서 자동 모드로 바꾸면 이어서 합니다.")
            return
        powered = mode in (MODE_POWER_ON, MODE_IDLE, MODE_RUNNING)
        if safety in SAFETY_POWER_FAULT_MODES or (
                mode == MODE_POWER_OFF and safety is not None and safety not in SAFETY_NORMAL_MODES):
            # 팔 전원이 꺼진 오류 — 안전 시스템을 다시 띄운다(켜져 있던 팔도 꺼진다).
            self._send_once("safety_reset", f"팔 전원이 꺼진 오류(안전 모드 {safety}) — 안전 리셋을 보냅니다.")
        elif safety in SAFETY_PROTECTIVE_MODES or (safety is None and self._safety_stop and powered):
            # 팔은 켜진 채 — 에러만 푼다.
            self._send_once("unlock_protective_stop", f"보호정지(안전 모드 {safety}) — 보호정지 해제를 보냅니다.")
        elif safety == SAFETY_RECOVERY:
            self._say("로봇 리셋 — 관절이 한계를 벗어난 복구 모드입니다. 펜던트에서 관절을 한계 안으로 옮기세요.")
        elif arm_modes_differ(self._mode, self._primary):
            # 두 곳의 로봇 모드가 다르다 — 전원 ON · 브레이크 해제를 보내지 않고 같아지기를 기다린다(2026-12-18).
            self._say(f"로봇 리셋 — {self._modes()}로 서로 다릅니다. 같아지기를 기다립니다"
                      "(전원 ON · 브레이크 해제는 보내지 않습니다).")
        elif mode == MODE_CONFIRM_SAFETY:
            self._say("로봇 리셋 — 안전 설정 확인이 필요합니다. 펜던트에서 확인하면 이어서 합니다.")
        elif mode == MODE_POWER_OFF:
            self._send_once("power_on", f"팔 전원을 켭니다(전원 ON) — {self._modes()}.")
        elif mode == MODE_IDLE:
            if not self._idle_expected and not self._brake_lock_seen and not ({"power_on", "safety_reset"} & self._sent.keys()):
                # 켜져 있던 팔이 브레이크를 잠갔다 — 충돌 정지. 브레이크를 풀기 전에 작업부터 정지시킨다.
                self._brake_lock_seen = True
                self.brakes_locked.emit()
            self._send_once("brake_release", f"브레이크를 풉니다(브레이크 해제) — {self._modes()}.")
        else:
            self._say(f"로봇 리셋 — 기다립니다({self._modes()} · 안전 모드 {safety}).")
