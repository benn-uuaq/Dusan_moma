"""곡판 중앙 마커의 카메라 X 오차로 전후진하고 정지한 자세를 확정한다."""

from concurrent.futures import Future
from dataclasses import dataclass
from math import copysign

from . import agv_math
from .plc_client import PlcCodec


@dataclass(frozen=True)
class MarkerObservation:
    stamp: float  # ROS 촬영 시각(초)
    error_x: float
    pose: tuple[float, float, float]  # 마커 지면 좌표계에서 본 차체 자세


class Alignment:
    def __init__(self, request, now, *, from_finish=False):
        self.waiting_for_stop = from_finish
        self.guide_request = None
        self.job_id = request.job_id
        self.speed = request.speed
        self.standoff_word = PlcCodec.encode_scaled(request.standoff, 1000)
        self.state = "RUNNING"
        self.error = ""
        self.path = 0.
        self.started = now
        self.settled_stamp = None
        self.reset_pose = None
        self.drive_requested = False

    @property
    def active(self):
        return self.state in ("RUNNING", "PAUSED")

    def fail(self, reason):
        if self.active:
            self.cancel_pending_guide()
            self.state, self.error = "FAILED", reason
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

    def outputs(self, sample, observation, now, cfg):
        f = sample.fast
        words = {103: 0, 106: 0, 109: 0, 110: self.standoff_word}
        if self.waiting_for_stop:
            # 새 ALIGN이 FINISH를 해제한다. 접수 이후의 PLC STOP 피드백 전까지 중립을 유지한다.
            if f.mode != 2 or f.outrig or f.state not in (0, 32):
                self.fail("PLC interlock while waiting for ALIGN STOP")
            elif self.state != "PAUSED" and observation is None:
                self.fail("ALIGN marker observation lost or stale")
            elif (sample.fast_at > self.started and f.state == 0
                  and all(abs(w.speed_mps) <= cfg["stop_speed_tolerance"] for w in f.wheels)):
                self.waiting_for_stop = False
            return words
        if f.mode != 2 or f.outrig or f.state not in (0, 1, 4):
            self.fail("ALIGN requires automatic mode and released outriggers")
        elif self.state == "PAUSED":
            words[103] = 4
        elif observation is None:
            self.fail("ALIGN marker observation lost or stale")
        # 주행 테스트 동안 ALIGN 전체 시간 제한을 해제한다. 테스트 후 아래 두 줄을 복원한다.
        # elif now - self.started >= cfg["align_timeout"]:
        #     self.fail("ALIGN timed out")
        else:
            centered = abs(observation.error_x) <= cfg["align_x_tolerance"]
            stopped = f.state == 0 and all(abs(w.speed_mps) <= cfg["stop_speed_tolerance"] for w in f.wheels)
            if not (centered and stopped):
                self.settled_stamp = None
                self.cancel_pending_guide()
            if self.guide_request is not None:
                # 가이드가 차체 방향을 맞추는 동안 전후진 지령은 계속 0이다.
                if not self.guide_request.done():
                    return words
                baseline = self.guide_request.result()
                if baseline is None:
                    self.fail("PLC did not acknowledge DM130")
                elif (sample.guide_done_count > baseline and centered and stopped
                      and self.settled(observation.stamp, cfg["arrival_hold_time"])):
                    self.reset_pose = observation.pose
                    self.state = "DONE"
                return words
            if centered:
                self.drive_requested = False
                if stopped and self.settled(observation.stamp, cfg["arrival_hold_time"]):
                    self.guide_request = Future()
                    self.settled_stamp = None
                return words
            self.drive_requested = True
            words[103] = 1
            if f.state == 1:
                # 왼쪽을 보는 카메라의 오른쪽(+X)은 차체 전진이다. 속도는 m/s → mm/s.
                limit = min(self.speed, cfg["align_max_speed"])
                if sample.slow.obstacle_slow:
                    limit = min(limit, cfg["obstacle_slow_speed"])
                speed = agv_math.drive_speed_magnitude(abs(observation.error_x), limit)
                words[106] = PlcCodec.encode_scaled(copysign(speed, observation.error_x), 1000, True)
        return words

    def settled(self, stamp, hold_time):
        """같은 카메라 프레임을 여러 번 확인해도 안정 시간이 늘어나지 않는다."""
        if self.settled_stamp is None:
            self.settled_stamp = stamp
        return stamp - self.settled_stamp >= hold_time
