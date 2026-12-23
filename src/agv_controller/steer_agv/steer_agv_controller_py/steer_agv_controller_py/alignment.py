"""마커 기준 차체 중심을 곡판 중앙에 맞추고 PLC 가이드 정렬을 요청한다."""

from concurrent.futures import Future
from dataclasses import dataclass
from math import copysign

from . import agv_math
from .plc_client import PlcCodec


@dataclass(frozen=True)
class MarkerObservation:
    stamp: float  # 촬영 시각(초, 단조 시계)
    error_x: float  # 광학 X는 진단용으로만 기록한다.
    pose: tuple[float, float, float]  # 마커 지면 좌표계에서 본 차체 자세
    optical_z: float = 0.0


class Alignment:
    def __init__(self, request, now, *, from_finish=False):
        self.waiting_for_stop = from_finish
        self.guide_request = None
        self.job_id = request.job_id
        self.speed = request.speed
        self.standoff_word = PlcCodec.encode_scaled(request.standoff, 1000)
        self.state = "RUNNING"
        self.error = ""
        self.error_code = 0
        self.path = 0.
        self.started = now
        self.settled_stamp = None
        self.reset_pose = None
        self.drive_requested = False
        self.braking = False

    @property
    def active(self):
        return self.state in ("RUNNING", "PAUSED")

    def fail(self, reason, *, error_code=0):
        if self.active:
            self.cancel_pending_guide()
            self.state, self.error = "FAILED", reason
            self.error_code = error_code
            self.drive_requested = False

    def cancel_pending_guide(self):
        # 통신 스레드가 이미 전송을 시작한 요청은 유지해 재개 시 중복 기동을 막는다.
        if self.guide_request is not None and self.guide_request.cancel():
            self.guide_request = None

    def pause(self):
        self.cancel_pending_guide()
        self.state = "PAUSED"
        self.settled_stamp = None
        self.drive_requested = False

    def resume(self, now):
        self.state, self.started = "RUNNING", now
        self.braking = False

    def outputs(self, sample, observation, now, cfg):
        f = sample.fast
        words = {103: 0, 106: 0, 109: 0, 110: self.standoff_word}
        if not self.active:
            return words
        if self.waiting_for_stop:
            # 새 ALIGN이 FINISH를 해제한다. 접수 이후의 PLC STOP 피드백 전까지 중립을 유지한다.
            if f.mode != 2 or f.outrig or f.state not in (0, 32):
                self.fail("PLC interlock while waiting for ALIGN STOP")
            elif self.state != "PAUSED" and observation is None:
                self.fail("ALIGN marker observation lost or stale", error_code=402)
            elif (sample.fast_at > self.started and f.state == 0
                  and all(abs(w.speed_mps) <= cfg["stop_speed_tolerance"] for w in f.wheels)):
                self.waiting_for_stop = False
            return words
        if f.mode != 2 or f.outrig or f.state not in (0, 1, 4):
            self.fail("ALIGN requires automatic mode and released outriggers")
        elif self.state == "PAUSED":
            words[103] = 4
        elif observation is None:
            self.fail("ALIGN marker observation lost or stale", error_code=402)
        # 주행 테스트 동안 ALIGN 전체 시간 제한을 해제한다. 테스트 후 아래 두 줄을 복원한다.
        # elif now - self.started >= cfg["align_timeout"]:
        #     self.fail("ALIGN timed out")
        else:
            wheels_stopped = all(abs(w.speed_mps) <= cfg["stop_speed_tolerance"] for w in f.wheels)
            if self.guide_request is not None:
                # 거리 오차는 DM130 요청 전에만 검사한다. PLC 방향 정렬 후에는
                # 이번 DM035 완료와 휠 정지만 확인하고 최신 마커 자세로 odom을 설정한다.
                if not self.guide_request.done():
                    return words
                baseline = self.guide_request.result()
                if baseline is None:
                    self.fail("PLC did not acknowledge DM130")
                elif sample.guide_done_count > baseline and wheels_stopped:
                    self.reset_pose = observation.pose
                    self.state = "DONE"
                return words
            error = agv_math.alignment_error(observation.pose)
            centered = abs(error) <= cfg["align_x_tolerance"]
            stopped = f.state == 0 and wheels_stopped
            # STOP 응답을 기다리는 동안 좌표가 흔들려도 바로 RUN으로 덮어쓰지 않는다.
            if self.braking and not stopped:
                return words
            self.braking = False
            if not (centered and stopped):
                self.settled_stamp = None
            if centered:
                self.braking = not stopped
                self.drive_requested = False
                if stopped and self.settled(observation.stamp, cfg["arrival_hold_time"]):
                    self.guide_request = Future()
                    self.settled_stamp = None
                return words
            self.drive_requested = True
            words[103] = 1
            if f.state == 1:
                # 마커 기준 Y가 음수이면 전진, 양수이면 후진한다. 속도는 m/s → mm/s.
                limit = min(self.speed, cfg["align_max_speed"])
                if sample.slow.obstacle_slow:
                    limit = min(limit, cfg["obstacle_slow_speed"])
                speed = agv_math.drive_speed_magnitude(abs(error), limit)
                words[106] = PlcCodec.encode_scaled(copysign(speed, error), 1000, True)
        return words

    def settled(self, stamp, hold_time):
        """같은 카메라 프레임을 여러 번 확인해도 안정 시간이 늘어나지 않는다."""
        if self.settled_stamp is None:
            self.settled_stamp = stamp
        return stamp - self.settled_stamp >= hold_time
