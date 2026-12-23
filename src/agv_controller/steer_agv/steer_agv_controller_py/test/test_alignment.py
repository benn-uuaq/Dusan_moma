"""PLC를 연결하지 않고 마커 기준 이동 방향과 정지 조건을 검증한다."""

from math import radians
from types import SimpleNamespace

import pytest

from steer_agv_controller_py.alignment import Alignment, MarkerObservation
from steer_agv_controller_py.plc_client import PlcCodec, PlcSnapshot


CFG = dict(align_x_tolerance=0.005, align_max_speed=0.05,
           stop_speed_tolerance=0.005, arrival_hold_time=0.2)


@pytest.fixture
def job():
    return Alignment(SimpleNamespace(job_id="plate", speed=0.08, standoff=0.85), 0.)


def tick(job, y, stamp=0., *, now=None, yaw=90., angles=(0, 0, 0, 0), state=1, done=0):
    words = [0] * 40
    words[1], words[2], words[31] = 2, state, 1
    words[21:25] = [round(deg*100) & 0xffff for deg in angles]
    sample = PlcSnapshot(1, True, PlcCodec.decode_fast_data(tuple(words)),
                         PlcCodec.decode_slow_data((0,) * 50), guide_done_count=done)
    obs = MarkerObservation(stamp, -0.0034, (1.35, y, radians(yaw)), 0.836)
    output = job.outputs(sample, obs, stamp if now is None else now, CFG)
    return output[103], PlcCodec.decode_int16(output[106]), output[109]


@pytest.mark.parametrize("y, speed", [(-.08, 50), (.08, -50), (-.006, 10), (.006, -10)])
def test_movement_uses_vehicle_center_even_when_optical_x_is_centered(job, y, speed):
    assert tick(job, y, yaw=75) == (1, speed, 0)


def test_distance_control_uses_only_marker_frame_y(job):
    assert tick(job, -.618, yaw=65.35, state=0) == (1, 0, 0)
    assert tick(job, -.618, .05, yaw=40.) == (1, 50, 0)
    assert tick(job, -.020, .10, yaw=140.) == (1, 20, 0)


@pytest.mark.parametrize("angles", [(11, 9, -11, -9), (-11, -9, 11, 9),
                                    (29, 18, -29, -18), (-45, -25, 45, 25)])
def test_wheel_angles_do_not_interrupt_distance_alignment(job, angles):
    assert tick(job, -.10625, angles=angles, state=0) == (1, 0, 0)
    assert tick(job, -.10273, .05, angles=angles) == (1, 50, 0)
    assert job.state == "RUNNING" and job.error_code == 0
    assert tick(job, -.003, .1, angles=angles) == (0, 0, 0)
    assert job.guide_request is None


def test_crossing_center_during_stop_allows_correction_without_reset(job):
    # 0043 작업의 차체 Y 변화. STOP 응답 전 부호가 바뀌어도 실패하지 않는다.
    assert tick(job, -.00514) == (1, 10, 0)
    assert tick(job, -.00019, .05) == (0, 0, 0)
    assert tick(job, .01248, .15) == (0, 0, 0)
    assert job.state == "RUNNING" and job.error_code == 0 and job.guide_request is None
    assert tick(job, .01248, .36, state=0) == (1, 0, 0)
    assert tick(job, .01248, .40) == (1, -12, 0)
    assert tick(job, .002, .55) == (0, 0, 0)
    assert tick(job, .002, .80, state=0) == (0, 0, 0)
    assert tick(job, .002, 1.05, state=0) == (0, 0, 0)
    assert job.guide_request is not None


def test_temporary_increase_in_marker_distance_does_not_interrupt_alignment(job):
    # 현장 촬영 순서대로 차체 Y 오차가 잠시 커졌다가 다시 줄어드는 구간을 재현한다.
    for stamp, y in [(0., -.11401), (.164, -.12914), (.332, -.14375), (.498, -.13264)]:
        assert tick(job, y, stamp) == (1, 50, 0)
    assert job.state == "RUNNING" and job.error_code == 0
    assert tick(job, -.030, 3.) == (1, 30, 0)


def test_cumulative_path_after_pause(job):
    assert tick(job, .03) == (1, -30, 0)
    job.path = .29
    job.pause()
    job.resume(10.)
    assert tick(job, .03, 10.) == (1, -30, 0)
    assert job.path == .29
    job.path += .01
    assert tick(job, .01, 10.05) == (1, -10, 0)
    assert job.path == pytest.approx(.30)


def test_alignment_does_not_use_drive_progress_timeout(job):
    assert tick(job, .03) == (1, -30, 0)
    assert tick(job, .03, 5.) == (1, -30, 0)
    assert job.state == "RUNNING" and job.error_code == 0


def test_distance_checks_end_when_guide_starts(job):
    assert tick(job, .004, state=0) == (0, 0, 0)
    assert tick(job, .004, state=0, now=.3) == (0, 0, 0)
    assert job.guide_request is None
    assert tick(job, .004, .35, state=0) == (0, 0, 0)
    job.guide_request.set_result(0)
    job.path = .32
    assert tick(job, .055, .4, angles=(35, 20, -35, -20), state=0, done=1) == (0, 0, 0)
    assert job.state == "DONE" and job.reset_pose[1] == .055
