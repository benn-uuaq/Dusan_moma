# vehicle_interfaces — RCS ↔ AGV 노드 메시지 · 서비스

RCS 와 AGV 노드(`steer_agv_controller_py`), 차량 모의기(`vehicle_sim`)가 함께 쓰는 ROS 2 인터페이스 패키지다.
2026-12-23 부터 우리가 고친다.

| 종류 | 이름 | 쓰는 곳 |
|---|---|---|
| msg | `RobotStatus` (+ `Position6D`) | 차량 상태 — 도착 · 고정 · 리프트 · 오류 · 배터리 · 정렬 결과 |
| srv | `SetJob` | 자동 주행 한 번 등록(이번에 갈 거리) |
| srv | `RobotControl` | `RUNNING` · `PAUSE` · `STOP` · `FINISH` · 리셋 · 작업 취소 |
| srv | `SetMvLift` | 자동 리프트(`lift_control`) |
| srv | `MeasureLap` | 원점 QR 정렬(`mode = "ALIGN"`). 한 바퀴(`LAP`)는 AGV 노드가 거절한다 |
| srv | `ManualCommand` | 수동 주행 · 아웃트리거 · 리프트 · 리프트 초기화 |
| srv | `SetParms` | 차량 형상값 — RCS 시작 때와 차량 설정 「저장」 때만 보낸다 |
| srv | `ResetOdometry` | 위치를 다시 맞춘다 |

토픽 · 서비스 이름, 필드마다의 단위와 값, 받는 조건, 작업별 순서, 오류 번호는
[docs/RCS_AGV_인터페이스.xlsx](../../../docs/RCS_AGV_인터페이스.xlsx) 에 있다. 이 파일은 여기의 `.msg` · `.srv` 를 읽어 만든다.

## 고칠 때

1. `.msg` · `.srv` 를 고친다. RCS · AGV 노드 · `vehicle_sim` 을 같은 판으로 맞춘다.
2. 셋 다 다시 빌드한다. 한쪽만 옛 정의면 서로 보이지 않는다.
3. `python3 tools/build_rcs_agv_interface_xlsx.py` 로 표를 다시 만든다.

```bash
colcon build --symlink-install --packages-select vehicle_interfaces vehicle_sim steer_agv_controller_py
```

차량 없이 보려면 `ros2 launch vehicle_sim vehicle_sim.launch.py` 로 모의기를 띄운다(화면 없이: `ui:=false`).
