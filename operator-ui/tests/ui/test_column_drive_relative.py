"""열을 옮길 때 차량에 보내는 거리는 지금 자리에서의 차이다(2026-12-10).

AGV 노드는 SetJob.set_dist 를 이번 작업에서 달릴 거리로 쓴다. RCS 는 영점에서의 목표 위치를 알고 지금 위치와의
차이를 보낸다 — 현장에서 알림 「→ 2구역 (1500 mm)」의 괄호 숫자를 보낸 거리로 읽었다. 이제 알림은 「영점에서
… mm — 이번 이동 +… mm」다. 모의기(vehicle_sim)로 열 세 번을 옮겨 본다.
"""

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("vehicle_interfaces")
pytest.importorskip("vehicle_sim.vehicle_sim_node")

from test_vehicle_ros import _start, _stop  # noqa: E402


@pytest.mark.real_plc_mode
def test_each_column_sends_the_distance_from_where_the_vehicle_is(qtbot, tmp_path, monkeypatch) -> None:
    window, sim, executor = _start(qtbot, tmp_path, monkeypatch, "cr")
    sent: list[float] = []
    said: list[str] = []
    real = window.vehicle.set_job
    window.vehicle.set_job = lambda job_id, dist, *a, **k: sent.append(round(dist, 4)) or real(job_id, dist, *a, **k)
    window.amr.activity.connect(said.append)
    try:
        for column, target in ((2, 750.0), (3, 1500.0), (4, 2250.0)):
            label = f"{column}구역 (영점에서 {target:,.0f} mm)"
            with qtbot.waitSignal(window.amr.arrived, timeout=20000):
                window._prepare_to_drive(lambda t=target, lb=label: window.amr.move_to(t, " mm", label=lb))
            assert window.amr.position == target
            assert sim.job.set_dist == pytest.approx(0.75), "모의기가 받은 거리 = 열 간격"
        assert [d for d in sent if d] == [0.75, 0.75, 0.75], "영점에서의 거리(0.75 · 1.5 · 2.25)가 아니다"
        assert "[차량] AMR → 3구역 (영점에서 1,500 mm) — 이번 이동 +750 mm" in said
    finally:
        _stop(window, sim, executor)
