"""RCS 형상값을 AGV 노드에 넣어 둔다 — SetParms(<ns>/parameters, 2026-12-11 AGV 판).

  body_offset  AGV 중심 → 가이드 센서 거리 [m]      — 차량 설정 「가이드 센서 거리」(처음 600 mm)
  standoff     차량 안쪽 면 ↔ 모재 표면 목표 거리 [m] — 차량 설정 「모재 목표 거리」(처음 850 mm)
  radius       모재 반지름 [m]                        — RCS 검사 대상 바깥 지름 ÷ 2

보내는 때: 차량 노드와 이어질 때(RCS 시작 · 노드 다시 켬), 차량 설정을 저장해 값이 바뀔 때, 모재 지름이
바뀔 때, ERUT 가 모재 크기를 알려 올 때. 노드는 차량이 서 있고(STOP · HOLD · FINISH) 작업 · 정렬 · 리프트가
없을 때만 받는다 — 그 밖이면 보내지 않고 기다렸다가 차량이 멈추면 보낸다. 거절되면 RETRY_S 뒤 다시 본다.

모재 지름을 모르면(반지름 0) 노드가 받지 않으므로 보내지 않는다 — 지름이 들어오면 그때 보낸다.
RCS 는 PLC 에 직접 쓰지 않는다 — DM110 · DM111 은 노드가 이 값으로 쓴다.
"""

from __future__ import annotations

import time
from typing import Callable

from PyQt6.QtCore import QObject

from .vehicle_client import PARMS_RESULT, PARMS_SERVICE

#: (body_offset, standoff, radius) [m]
Parms = tuple[float, float, float]


def describe(values: Parms) -> str:
    """사람이 읽는 형상값 — mm."""
    body, standoff, radius = values
    return (f"가이드 센서 거리 {body * 1000:,.0f} mm · 모재 목표 거리 {standoff * 1000:,.0f} mm · "
            f"모재 반지름 {radius * 1000:,.0f} mm")


class VehicleParmsSync(QObject):
    """형상값을 AGV 노드와 맞춰 둔다. 값 · 바쁨 · 알림은 RCS 가 함수로 넘긴다."""

    #: 거절 · 보내기 실패 뒤 다시 보내 보기까지 [s].
    RETRY_S = 3.0
    #: 응답이 이만큼 [s] 안 오면 잃은 것으로 보고 다시 보낸다(노드가 꺼졌다 켜진 경우).
    REPLY_TIMEOUT_S = 5.0

    def __init__(self, vehicle, values: Callable[[], Parms | None], busy: Callable[[], str],
                 notify: Callable[[str], None], parent: QObject | None = None) -> None:
        super().__init__(parent)
        self.vehicle = vehicle
        self._values = values
        self._busy = busy
        self._notify = notify
        self._wanted: Parms | None = None      # 보내야 할 값(보낼 일이 없으면 None)
        self._reason = ""
        self._sent: Parms | None = None        # 노드가 마지막으로 받은 값
        self._inflight: Parms | None = None
        self._inflight_at = 0.0
        self._next_try = 0.0
        self._last_fail = ""
        vehicle.command_result.connect(self._on_result)
        vehicle.online_changed.connect(self._on_online)
        vehicle.status_changed.connect(self.poll)
        vehicle.auto_ready_changed.connect(self.poll)

    @property
    def pending(self) -> bool:
        """보내야 하는데 아직 못 보낸 값이 있는가."""
        return self._wanted is not None

    @property
    def sent(self) -> Parms | None:
        return self._sent

    def request(self, reason: str, force: bool = False) -> None:
        """지금 RCS 값을 노드에 넣는다. force 가 아니면 노드가 이미 가진 값과 같을 때 보내지 않는다."""
        values = self._values()
        if values is None:
            return
        if not force and values == self._sent and self._inflight is None:
            self._wanted = None
            return
        self._wanted, self._reason, self._next_try = values, reason, 0.0
        self.poll()

    def poll(self, *_args) -> None:
        """보낼 값이 있고 차량이 받을 수 있으면 보낸다 — 차량 상태가 올 때마다 불린다."""
        now = time.monotonic()
        if self._inflight is not None:
            if now - self._inflight_at < self.REPLY_TIMEOUT_S:
                return
            self._inflight = None                    # 응답을 잃었다 — 다시 보낸다
        if self._wanted is None or now < self._next_try:
            return
        if not self.vehicle.online or not self.vehicle.supports(PARMS_SERVICE):
            return                                   # 노드와 이어지면(online) 다시 불린다
        if self._busy():
            return                                   # 차량이 멈추면 상태 수신으로 다시 불린다
        values = self._wanted
        self._inflight, self._inflight_at = values, now
        if not self.vehicle.set_parms(*values):
            self._inflight = None
            self._next_try = now + self.RETRY_S

    def _on_online(self, online: bool) -> None:
        if not online:
            # 노드가 꺼졌을 수 있다 — 다시 켜지면 노드 기본값으로 뜬다. 이어지면 다시 넣는다.
            self._sent = None
            self._inflight = None
            return
        self.request("차량 노드 연결", force=True)

    def _on_result(self, name: str, ok: bool, message: str) -> None:
        if name != PARMS_RESULT or self._inflight is None:
            return
        values, self._inflight = self._inflight, None
        if ok:
            self._sent = values
            self._last_fail = ""
            if self._wanted == values:
                self._wanted = None
            self._notify(f"[차량] 형상값을 AGV 노드에 넣었습니다 — {describe(values)} ({self._reason})")
            self.poll()                              # 그사이 값이 또 바뀌었으면 이어서
            return
        self._next_try = time.monotonic() + self.RETRY_S
        if message != self._last_fail:
            self._last_fail = message
            self._notify(f"[차량] 형상값을 AGV 노드가 받지 않았습니다 — {message or '까닭 없음'}. "
                         "차량이 서 있고 작업이 없을 때 다시 보냅니다.")
