"""자동 주행, 수동 조작, 리프트 작업의 상태와 PLC 출력을 관리한다."""

from collections import deque
from concurrent.futures import Future
from dataclasses import dataclass
from math import isfinite

from . import agv_math
from .motion_controller import MotionController
from .plc_client import OutriggerRequest, PlcCodec, stopped_words


DEFAULT_STANDOFF_M = 0.85
MANUAL_DRIVE_DMS = {"cmd_mv_fwd": 120, "cmd_mv_rear": 121, "cmd_trn_left": 122, "cmd_trn_right": 123}


def manual_switch(value):
    """문자열 'false'도 해제로 해석하며 모르는 값은 주행 명령으로 쓰지 않는다."""
    if isinstance(value, str):
        text = value.strip().lower()
        if text in ("true", "1"):
            return True
        if text in ("false", "0"):
            return False
    elif isinstance(value, int) and value in (0, 1):
        return bool(value)
    raise ValueError("manual drive switch requires true, false, 1 or 0")


class GuideAlignError(ValueError):
    """도착 후 가이드 센서 정렬을 끝내지 못했다(오류 105)."""


class ArrivalAlign:
    """도착 후 아웃트리거를 내리기 전에 가이드 센서 1·2로 자세를 맞춘다(DM130 기동 → DM035 완료)."""
    def __init__(self, now):
        self.started = now
        self.request = None  # PLC 통신 스레드가 DM130을 쓰면 그때의 DM035 상승 횟수를 돌려준다.

    def finished(self, sample, now, cfg):
        """PLC STOP과 휠 정지를 확인해 한 번 기동하고, 이번 기동의 완료와 휠 정지에서 True."""
        f = sample.fast
        stopped = all(abs(w.speed_mps) <= cfg["stop_speed_tolerance"] for w in f.wheels)
        if self.request is None:
            if f.state == 0 and stopped:
                self.request = Future()
        elif self.request.done():
            baseline = self.request.result()
            if baseline is None:
                raise GuideAlignError("PLC did not acknowledge DM130 after arrival")
            if sample.guide_done_count > baseline and stopped:
                return True
        if now - self.started >= cfg["align_timeout"]:
            raise GuideAlignError("guide alignment after arrival timed out (DM035)")
        return False

    def cancel(self):
        if self.request is not None:
            self.request.cancel()


@dataclass
class LiftJob:
    job_id: str
    mode: int
    words: dict
    write_id: int | None  # 목표가 허용 오차 밖일 때만 PLC에 새 기동을 요청한다.
    from_manual_command: bool = False


class JobManager:
    """서로 충돌할 수 있는 작업을 중재하는 단일 상태 소유자."""
    def __init__(self, config):
        self.config = config
        self.motion = MotionController(config)
        # 시작 기본값은 한 번만 목표 워드로 복사한다. 이후에는 마지막 RCS 값을 유지한다.
        self.target_standoff_word = PlcCodec.encode_scaled(config.get("standoff", DEFAULT_STANDOFF_M), 1000)
        self.target_radius_word = PlcCodec.encode_scaled(config.get("radius", 1.25), 1000)
        self.align = None
        self.arrival = None  # 도착 후 가이드 정렬 중(ArrivalAlign)
        self.job = None
        self.circle_center = None
        self.command = None
        self.pausing = False
        self.progress = 0.0
        self.started = False
        self.completed = False
        self.init_request = None
        self.manual_mode = None
        self.manual = {}
        self.manual_until = 0.0
        self.outrigger_requests = deque()
        self.lift = None
        self.lift_state = "STOP"
        self.lift_wait_for_idle = False
        self.lift_request_id = 0
        self.halt_lift = False
        self.hold_height = None
        self.used_ids = set()
        self.best_progress = self.progress_at = 0.0

    def set_geometry_targets(self, *, standoff=None, radius=None):
        """PLC의 마지막 거리·반경 목표를 갱신하고 STOP 이후에도 보존한다."""
        standoff_word = (self.target_standoff_word if standoff is None else
                         PlcCodec.encode_scaled(standoff, 1000))
        radius_word = (self.target_radius_word if radius is None else
                       PlcCodec.encode_scaled(radius, 1000))
        self.target_standoff_word, self.target_radius_word = standoff_word, radius_word

    def stop(self, command=0, discard=False):
        """동작 출력을 중지하고 필요하면 등록된 주행 작업까지 폐기한다."""
        if self.align and self.align.active:
            self.align.fail("ALIGN interrupted by STOP or PLC interlock")
        if self.arrival is not None:
            # 작업은 남는다. RUNNING으로 재개하면 도착 판정 뒤 정렬부터 다시 한다.
            self.arrival.cancel()
            self.arrival = None
        self.pausing = False
        self.command = command
        self.clear_manual()
        self.abort_lift(paused=command == 4)
        self.motion.speed = self.motion.accel = 0.0
        self.motion.settled = None
        if discard or command == 32:
            self.circle_center = None
        if discard:
            self.job = None
            self.progress = 0.0
            self.started = self.completed = False

    def anchor_circle_center(self, pose):
        """현재 작업의 기준 원을 odom에 고정한다. 후진해도 원 중심은 같은 쪽이다."""
        radius = agv_math.calculate_center_radius(self.job.radius, self.job.standoff, self.config["body_offset"])
        self.circle_center = agv_math.circle_center_xy(pose, self.config["turn_sign"] * radius.value)

    def pause(self):
        """주행 중에는 속도 프로파일을 유지한 채 정지 목표로 전환한다."""
        if self.command == 1:
            self.pausing = True
        else:
            self.stop(command=4)

    def register(self, request, sample):
        """자동 주행 작업을 검증해 등록한다. 등록만으로 RUN을 시작하지 않는다."""
        if self.command == 32 and sample.fast.state != 32:
            raise ValueError("waiting for PLC FINISH feedback")
        if sample.fast.mode != 2 or sample.fast.state not in (0, 2, 32) or self.command == 1 or self.lift:
            raise ValueError("set_job requires idle automatic mode")
        if self.job and not self.completed or not request.job_id.strip() or request.job_id in self.used_ids:
            raise ValueError("busy, missing or duplicate job_id")
        if not (0 <= request.set_speed <= 0.98 and request.radius > 0 and request.standoff >= 0):
            raise ValueError("invalid speed, radius or standoff")
        if request.set_speed < agv_math.MIN_DRIVE_SPEED_MPS and (request.set_dist != 0 or request.set_speed != 0):
            raise ValueError(f"minimum drive speed is {agv_math.MIN_DRIVE_SPEED_MPS} m/s")
        PlcCodec.encode_scaled(request.set_dist, 1000, True)
        for value in (request.radius, request.standoff):
            PlcCodec.encode_scaled(value, 1000)
        # 작업 등록만으로 PLC가 보고한 HOLD 상태를 해제해서는 안 된다.
        self.stop(command=2 if sample.fast.state == 2 else 0, discard=True)
        self.used_ids.add(request.job_id)
        self.job = request
        self.set_geometry_targets(standoff=request.standoff, radius=request.radius)

    def run(self, sample, yaw, now):
        """등록된 작업을 시작하거나 PAUSE된 작업을 재개한다."""
        if not sample.fast.auto_ready:
            raise ValueError("external STOP active (DM031=0)")
        if self.arrival is not None:
            raise ValueError("guide alignment after arrival is active")
        if self.pausing or (self.command == 4 and sample.fast.state != 4):
            raise ValueError("waiting for PLC PAUSE feedback")
        if not self.job or self.completed or self.lift or sample.fast.mode != 2:
            raise ValueError("no resumable automatic drive job")
        if self.job.set_dist != 0 and self.job.set_speed == 0:
            raise ValueError("a nonzero drive distance requires positive speed")
        if sample.fast.state not in (0, 4) or sample.fast.outrig:
            raise ValueError("release outriggers and stop or pause before RUNNING")
        if any(abs(w.speed_mps) > self.config["stop_speed_tolerance"] for w in sample.fast.wheels):
            raise ValueError("wait for stationary wheels before RUNNING")
        if not self.started:
            self.motion.origin_heading = yaw
        self.started = True
        self.command = 1
        self.best_progress = self.progress * (1 if self.job.set_dist >= 0 else -1)
        self.progress_at = now

    def set_lift(self, job_id, height, speed, sample, *, from_manual_command=False):
        """리프트는 DM025 고정 피드백을 요구하고 자동 모드에서는 HOLD도 확인한다."""
        f = sample.fast
        if f.mode == 2 and f.state != 2:
            raise ValueError("lift requires PLC HOLD (DM002=2)")
        if not f.outrig:
            raise ValueError("lift requires secured outriggers (DM025)")
        if not job_id or self.command in (1, 32) or f.mode not in (0, 1, 2):
            raise ValueError("lift requires stopped and secured vehicle")
        if any(self.manual.values()) or self.outrigger_request or (self.init_request is not None and not self.init_request.done()):
            raise ValueError("manual switches are active")
        if not isfinite(height) or not 0 <= height <= self.config["max_lift_height"]:
            raise ValueError("lift height out of range")
        if f.mode == 2 and not (isfinite(speed) and 0 < speed <= self.config["max_lift_speed"]):
            raise ValueError("automatic lift speed out of range")
        words = {108: PlcCodec.encode_scaled(height, 1000)}
        if f.mode == 2:
            words[112] = PlcCodec.encode_scaled(speed, 1000)
        self.halt_lift = False
        self.hold_height = None
        # 이미 목표 높이에서 정지한 경우 목표 워드만 갱신하고 재기동하지 않는다.
        error_mm = abs(f.lift_height_m * 1000 - height * 1000)
        write_id = None
        if error_mm > self.config["lift_tolerance"] * 1000:
            self.lift_request_id += 1
            write_id = self.lift_request_id
        if self.lift is None:
            # 새 작업 전에 이미 올라온 DM033은 직전 동작의 피드백일 수 있다.
            self.lift_wait_for_idle = f.lift_busy
            if write_id is not None:
                self.lift_state = "STOP"
        self.lift = LiftJob(job_id, f.mode, words, write_id, from_manual_command)

    def abort_lift(self, paused=False):
        """리프트 중단 시 높이를 유지하고 일시정지와 일반 정지를 구분한다."""
        if self.lift is not None:
            self.halt_lift = True
            self.lift = None
            self.lift_state = "PAUSE" if paused else "STOP"
        elif not paused:
            self.lift_state = "STOP"

    def apply_lift_stop(self, words, sample):
        """리프트 중단 시 현재 높이를 목표값으로 고정해 낙하·추가 이동을 막는다."""
        if self.halt_lift:
            # DM108은 UINT라 음수를 쓸 수 없다. 0 아래로 처진 높이는 0 mm로 고정한다.
            self.hold_height = PlcCodec.encode_scaled(max(sample.fast.lift_height_m, 0.0), 1000)
            self.halt_lift = False
        if self.hold_height is not None:
            words[108] = self.hold_height

    @property
    def outrigger_request(self):
        while self.outrigger_requests and self.outrigger_requests[0].event.done():
            self.outrigger_requests.popleft()
        return self.outrigger_requests[0] if self.outrigger_requests else None

    def clear_manual(self):
        self.manual.clear()
        while self.outrigger_requests:
            self.outrigger_requests.popleft().event.cancel()
        self.manual_mode = None
        if self.init_request is not None:
            self.init_request.cancel()
            self.init_request = None

    def has_manual_command(self, mode):
        if mode == 2:
            # AUTO에서 DM031과 독립적으로 처리하는 수동 서비스 요청은 초기화뿐이다.
            return self.manual_mode == mode and self.init_request is not None
        if mode not in (0, 1):
            return False
        if self.lift is not None:
            return self.lift.from_manual_command and self.lift.mode == mode
        return self.manual_mode == mode

    def auto_init_allowed(self, feedback):
        """PLC 상태 전환이 늦어도 주행 지령이나 실제 움직임과 초기화가 겹치지 않게 한다."""
        return (self.command in (None, 0, 2) and not self.lift and self.arrival is None
                and feedback.permits_initialization(self.config["stop_speed_tolerance"]))

    def set_manual(self, r, sample, now):
        """수동 선택 스위치를 검증하고 제한 시간 동안만 유효하게 저장한다."""
        f = sample.fast
        if f.mode == 2:
            if r.cmd_init != 1:
                raise ValueError("AUTO only accepts cmd_init=1 through manual_command")
            if not self.auto_init_allowed(f):
                raise ValueError("AUTO initialization requires stationary STOP or HOLD and idle lift")
        elif f.mode not in (0, 1) or (not r.cmd_mv_lift and f.state not in (0, 2)):
            raise ValueError("manual mode required")
        if f.mode == 1 and (r.cmd_outrg_set or r.cmd_mv_lift):
            raise ValueError("outrigger and manual lift require COBOT Manual mode")
        if r.cmd_init not in (0, 1) or r.cmd_outrg_set not in (0, 1, 2) or r.cmd_mv_lift not in (0, 1):
            raise ValueError("invalid manual selector")
        drive = {addr: int(manual_switch(getattr(r, field))) for field, addr in MANUAL_DRIVE_DMS.items()}
        if r.cmd_init and (any(drive.values()) or r.cmd_outrg_set or r.cmd_mv_lift or self.lift or self.outrigger_request):
            raise ValueError("initialization requires a separate request and idle lift")
        if (drive[120] and drive[121]) or (drive[122] and drive[123]):
            raise ValueError("opposing manual commands")
        if any(drive.values()) and (f.mode != 1 or f.outrig or r.cmd_outrg_set or r.cmd_mv_lift or self.lift):
            raise ValueError("drive requires DRIVE Manual mode and released outriggers")
        if self.init_request is not None and not self.init_request.done():
            raise ValueError("initialization write pending")
        if r.cmd_outrg_set:
            if r.cmd_outrg_set == 1 and not f.lift_parked:
                raise ValueError("outrigger release requires lift height 0 mm or below (DM026~027) and idle lift (DM033=0)")
            if r.cmd_mv_lift or max(abs(w.speed_mps) for w in f.wheels) > self.config["stop_speed_tolerance"]:
                raise ValueError("outrigger requires stationary wheels and no simultaneous lift request")
            # 수동 디버깅: DM025가 이미 고정이면 리프트 완료 대기 중에도 고정을 다시 보낼 수 있다.
            repeat_clamp = r.cmd_outrg_set == 2 and f.outrig
            if self.lift and not repeat_clamp:
                raise ValueError("outrigger blocked: lift target is still active")
        if r.cmd_mv_lift:
            self.set_lift("manual", r.lift_height, 0, sample, from_manual_command=True)
        self.init_request = Future() if r.cmd_init else None
        if r.cmd_outrg_set:
            address = 126 if r.cmd_outrg_set == 2 else 127
            self.outrigger_requests.append(OutriggerRequest(address, sample.lift_departures))
        self.manual_mode = f.mode
        self.manual = drive
        self.manual_until = now + self.config["manual_timeout"]

    def outputs(self, sample, odom, now, dt):
        """현재 작업 상태를 안전한 PLC DM 출력 사전으로 합성한다."""
        words = stopped_words()
        if self.command == 1:
            if sample.fast.mode != 2 or sample.fast.outrig:
                self.stop()
                return words
            directed = self.progress * (1 if self.job.set_dist >= 0 else -1)
            if directed >= self.best_progress + 0.001:
                self.best_progress, self.progress_at = directed, now
            if now - self.progress_at >= self.config["drive_progress_timeout"]:
                # 명령 중인데 실제 이동량이 늘지 않으면 구동 이상으로 처리한다.
                raise ValueError("no drive progress")
            drive = self.motion.drive(self.job, self.progress, odom, dt, now,
                                      sample.slow.obstacle_slow, sample.fast.state == 1, self.pausing)
            words.update(drive)
            if drive[103] == 4:
                self.stop(command=4)
            elif drive[103] == 2:
                if self.job.set_dist == 0:
                    # 제자리 고정 작업은 차체를 움직이지 않고 바로 HOLD한다(로봇팔이 나와 있을 수 있다).
                    self.completed = True
                    self.command = 2
                else:
                    # 고정한 뒤에는 차체를 맞출 수 없다. STOP에서 가이드 정렬을 마치고 HOLD한다.
                    self.arrival = ArrivalAlign(now)
                    self.command = 0
                    words[103] = 0
        else:
            if self.arrival is not None:
                if sample.fast.mode != 2 or sample.fast.outrig:
                    self.stop()
                elif self.arrival.finished(sample, now, self.config):
                    self.arrival = None
                    self.completed = True
                    self.command = 2
            idle_command = sample.fast.state if sample.fast.state in (2, 32) else 0
            words[103] = self.command if self.command is not None else idle_command
            # 완료·취소·대기 중에도 마지막 목표를 유지한다. YAML 기본값을 다시 쓰지 않는다.
            words[110] = self.target_standoff_word
            words[111] = self.target_radius_word
        if self.manual_mode == 2 and not self.auto_init_allowed(sample.fast):
            self.clear_manual()
        if self.manual and now < self.manual_until and sample.fast.mode == self.manual_mode and sample.fast.state in (0, 2):
            # 해제 대기 중 높이가 양수가 되거나 리프트가 움직이면 새 요청이 필요하다.
            request = self.outrigger_request
            if request and request.address == 127 and not sample.permits_outrigger_release(request.lift_departures):
                request.event.cancel()
            words.update(self.manual)
            if sample.slow.obstacle_slow or sample.fast.outrig or sample.fast.mode != 1:
                # 감속 장애물은 수동 주행 스위치만 해제하고 기타 안전 출력은 유지한다.
                for address in range(120, 124):
                    words[address] = 0
        else:
            self.clear_manual()
        if self.lift:
            mode = self.lift.mode
            if not sample.fast.outrig or sample.fast.mode != mode:
                self.abort_lift()
            elif mode == 2 and sample.fast.state != 2:
                self.abort_lift(paused=sample.fast.state == 4)
            else:
                words.update(self.lift.words)
                if self.lift.write_id is None and self.lift_state != "RUNNING" and (
                        not sample.fast.lift_busy or self.lift_wait_for_idle):
                    self.lift = None
                    if self.lift_state != "FINISH":
                        self.lift_state = "STOP"
                elif self.lift_wait_for_idle:
                    self.lift_wait_for_idle = sample.fast.lift_busy
                elif sample.fast.lift_busy:
                    self.lift_state = "RUNNING"
                elif self.lift_state == "RUNNING":
                    # 이 작업에서 DM033이 한 번 올라왔다가 내려와야 완료다.
                    self.lift = None
                    self.lift_state = "FINISH"
        return words
