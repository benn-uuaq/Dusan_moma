"""실장비 없이 UI를 개발하기 위한 비동기 검사 시뮬레이터."""

from __future__ import annotations

from dataclasses import replace

from PyQt6.QtCore import QObject, QTimer, pyqtSignal

from smr_operator_ui.state import AppSnapshot, CyclePhase, initial_snapshot


class InspectionSimulator(QObject):
    """명확한 검사 생명주기를 가진 비동기 장비 시뮬레이터."""

    snapshot_changed = pyqtSignal(object)
    activity = pyqtSignal(str)

    # 장비 없이 화면을 돌려 보는 데모용 순서. 실제 진행은 `JobSequencer` 가
    # `apply_external_state()` 로 넣으므로 이 순서를 타지 않는다.
    _sequence = (
        CyclePhase.SECURING,
        CyclePhase.LEVELING,
        CyclePhase.INSPECTING,
        CyclePhase.RETRACTING,
        CyclePhase.MOVING,
    )

    def __init__(self, parent: QObject | None = None) -> None:
        super().__init__(parent)
        self.snapshot: AppSnapshot = initial_snapshot()
        self._phase_index = 0
        self._timer = QTimer(self)
        self._timer.setInterval(1200)
        self._timer.timeout.connect(self._advance)

    def start_cycle(self) -> None:
        """새 검사 사이클을 시작하거나 완료된 사이클을 다시 시작한다."""
        cycle = self.snapshot.cycle
        if cycle.running and not cycle.paused:
            return
        if cycle.phase is CyclePhase.COMPLETE:
            cycle = replace(cycle, current_segment=1, completed_segments=0)
        self._phase_index = 0
        cycle = replace(cycle, running=True, paused=False, phase=self._sequence[0], velocity_mps=0.0)
        self._publish(cycle, "원주 검사 사이클을 시작했습니다.")
        self._timer.start()

    def toggle_pause(self) -> None:
        """중단된 단계를 보존하면서 검사를 일시정지하거나 재개한다."""
        cycle = self.snapshot.cycle
        if not cycle.running:
            return
        if cycle.paused:
            cycle = replace(cycle, paused=False, phase=self._sequence[self._phase_index])
            self._timer.start()
            self._publish(cycle, "검사를 재개했습니다.")
            return
        self.pause_cycle()

    def pause_cycle(self) -> None:
        """실행 중인 검사를 일시정지하며 반복 요청은 상태를 바꾸지 않는다."""
        cycle = self.snapshot.cycle
        if not cycle.running or cycle.paused:
            return
        self._timer.stop()
        cycle = replace(
            cycle,
            paused=True,
            phase=CyclePhase.PAUSED,
            velocity_mps=0.0,
        )
        self._publish(cycle, "검사를 안전하게 일시정지했습니다.")

    def stop_cycle(self) -> None:
        """타이머 진행을 멈추고 안전한 대기 상태를 발행한다."""
        self._timer.stop()
        cycle = replace(self.snapshot.cycle, running=False, paused=False, phase=CyclePhase.IDLE, velocity_mps=0.0)
        self._publish(cycle, "사이클을 정지했습니다.")

    def begin_external(self, total_segments: int) -> None:
        """외부(`JobSequencer`)가 진행을 주도하는 사이클을 시작한다.

        **자체 타이머로 단계를 넘기지 않는다.** 실제 로봇이 도는 동안 화면이
        혼자 앞서 나가면 진행 상황이 거짓으로 보이기 때문이다. 단계와 구간은
        `apply_external_state()`로만 바뀐다.
        """
        self._timer.stop()
        self._phase_index = 0
        cycle = replace(
            self.snapshot.cycle,
            total_segments=max(1, total_segments),
            current_segment=1,
            completed_segments=0,
            running=True,
            paused=False,
            phase=self._sequence[0],
            velocity_mps=0.0,
        )
        self._publish(cycle, "작업을 시작했습니다.")

    def apply_external_state(
        self,
        phase: CyclePhase,
        current_segment: int,
        completed_segments: int,
        total_segments: int | None = None,
    ) -> None:
        """외부 진행 상태를 화면에 그대로 반영한다.

        `total_segments` 를 주면 전체 구간 수도 바꾼다(ERUT — 구간을 하나씩
        받지만 모재 전체 둘레에서의 번호로 보여 준다).
        """
        if total_segments is None:
            total = max(1, self.snapshot.cycle.total_segments)
        else:
            total = max(1, int(total_segments))
        cycle = replace(
            self.snapshot.cycle,
            total_segments=total,
            phase=phase,
            # 0 = 아직 어느 구간도 아니다(ERUT 구역 배치만 받은 때) — 전체 수를 준 때만.
            current_segment=max(0 if total_segments is not None else 1, min(current_segment, total)),
            completed_segments=max(0, min(completed_segments, total)),
            running=phase not in (CyclePhase.IDLE, CyclePhase.COMPLETE),
            paused=phase is CyclePhase.PAUSED,
            velocity_mps=0.15 if phase is CyclePhase.MOVING else 0.0,
        )
        self.snapshot = replace(self.snapshot, cycle=cycle)
        self.snapshot_changed.emit(self.snapshot)

    def set_segment_position(self, current_segment: int, total_segments: int) -> None:
        """AMR의 실제 원주 구역 위치를 반영한다.

        작업(ERUT 구간·RCS 격자)이 구역을 옮기면 여기로 반영한다. 구간 수 자체가
        바뀔 수 있어 total_segments도 함께 받는다. 진행 단계(안전 순서)는
        건드리지 않고 위치 표시만 바꾼다.
        """
        cycle = self.snapshot.cycle
        cycle = replace(
            cycle,
            total_segments=max(1, total_segments),
            current_segment=max(1, min(current_segment, max(1, total_segments))),
        )
        self._publish(cycle, f"AMR 위치: {cycle.current_segment:02d} / {cycle.total_segments} 구역")

    def _advance(self) -> None:
        """검사 단계를 한 번 진행하고 필요하면 다음 구간으로 이동한다."""
        cycle = self.snapshot.cycle
        if cycle.paused:
            return
        self._phase_index += 1
        if self._phase_index >= len(self._sequence):
            # 이동 단계가 끝나면 현재 구간이 완료된다. 다음 타이머 호출부터
            # 다음 원주 구간의 안전 순서를 처음부터 다시 수행한다.
            completed = cycle.completed_segments + 1
            if completed >= cycle.total_segments:
                self._timer.stop()
                cycle = replace(
                    cycle,
                    completed_segments=cycle.total_segments,
                    running=False,
                    phase=CyclePhase.COMPLETE,
                    velocity_mps=0.0,
                )
                self._publish(cycle, "SMR 원주 전체 검사를 완료했습니다.")
                return
            cycle = replace(cycle, completed_segments=completed, current_segment=completed + 1)
            self._phase_index = 0

        phase = self._sequence[self._phase_index]
        velocity = 0.15 if phase is CyclePhase.MOVING else 0.0
        cycle = replace(cycle, phase=phase, velocity_mps=velocity)
        self._publish(cycle, f"{cycle.current_segment:02d} 구간: {phase.value}")

    def _publish(self, cycle, message: str) -> None:
        """검사 상태를 한 번에 교체한 뒤 상태 및 활동 구독자에게 알린다."""
        self.snapshot = replace(self.snapshot, cycle=cycle)
        self.snapshot_changed.emit(self.snapshot)
        self.activity.emit(message)
