"""RCS 형상값을 AGV 노드에 넣는다 — SetParms(<ns>/parameters, 2026-12-11 AGV 판).

  body_offset  AGV 중심 → 가이드 센서 거리 [m]      — 차량 설정 「가이드 센서 거리」(처음 600 mm)
  standoff     차량 안쪽 면 ↔ 모재 표면 목표 거리 [m] — 차량 설정 「모재 목표 거리」(처음 850 mm)
  radius       모재 반지름 [m]                        — RCS 검사 대상 바깥 지름 ÷ 2

보내는 때는 **둘뿐**이다(2026-12-11 사용자 결정): RCS 가 켜져 차량 노드와 이어졌을 때(노드가 다시 켜진 때
포함)와 차량 설정에서 「저장」을 눌렀을 때. 차량 동작을 위한 설정이라 ERUT 모재 정보 · 캘리브레이션 정렬
(ALIGN) · 구간 검사(start) · 그 뒤에는 보내지 않는다 — 예전에는 그때마다 보내고 거절되면 차량이 멈출 때마다
다시 보내, 정렬 · 주행과 겹쳐 노드가 거절했다. 이제는 한 번 보내고 결과만 알린다(저절로 다시 보내지 않는다).

노드는 차량이 서 있고(STOP · HOLD · FINISH) 작업 · 정렬 · 리프트가 없을 때만 받는다 — RCS 는 그때가 아니면
보내지 않고 알리기만 한다. RCS 는 PLC 에 직접 쓰지 않는다 — DM110 · DM111 은 노드가 이 값으로 쓴다.
"""

from __future__ import annotations

from typing import Callable

from PyQt6.QtCore import QObject, QTimer

from .vehicle_client import PARMS_RESULT

#: (body_offset, standoff, radius) [m]
Parms = tuple[float, float, float]


def describe(values: Parms) -> str:
    """사람이 읽는 형상값 — mm."""
    body, standoff, radius = values
    return (f"가이드 센서 거리 {body * 1000:,.0f} mm · 모재 목표 거리 {standoff * 1000:,.0f} mm · "
            f"모재 반지름 {radius * 1000:,.0f} mm")


class VehicleParmsSender(QObject):
    """형상값을 한 번 보내고 결과를 `done(ok, message)` 로 돌려준다. 다시 보내지 않는다."""

    #: 답이 이만큼 [ms] 안 오면 실패로 본다.
    REPLY_TIMEOUT_MS = 5000

    def __init__(self, vehicle, parent: QObject | None = None) -> None:
        super().__init__(parent)
        self.vehicle = vehicle
        self._values: Parms | None = None
        self._done: Callable[[bool, str], None] | None = None
        self._reply = QTimer(self)
        self._reply.setSingleShot(True)
        self._reply.timeout.connect(lambda: self._finish(False, "차량 노드가 형상값(SetParms)에 답하지 않았습니다"))
        #: 노드가 마지막으로 받은 값(확인용).
        self.sent: Parms | None = None
        vehicle.command_result.connect(self._on_result)

    @property
    def busy(self) -> bool:
        return self._done is not None

    def send(self, values: Parms, done: Callable[[bool, str], None]) -> None:
        """`values` 를 보낸다. 앞서 보낸 것의 답을 기다리던 중이면 그것은 버린다."""
        self.cancel()
        self._values, self._done = values, done
        self._reply.start(self.REPLY_TIMEOUT_MS)
        if not self.vehicle.set_parms(*values):
            self._finish(False, "형상값(SetParms)을 보내지 못했습니다 — 차량 노드 연결을 확인하세요")

    def cancel(self) -> None:
        self._reply.stop()
        self._values = self._done = None

    def _on_result(self, name: str, ok: bool, message: str) -> None:
        if name != PARMS_RESULT or self._done is None:
            return
        if ok:
            self.sent = self._values
        self._finish(ok, message if ok else (message or "까닭 없음"))

    def _finish(self, ok: bool, message: str) -> None:
        done = self._done
        self.cancel()
        if done is not None:
            done(ok, message)
