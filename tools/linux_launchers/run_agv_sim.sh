#!/usr/bin/env bash
# 차량 모의기(PLC 포함) — ros2 launch vehicle_sim vehicle_sim.launch.py
# AGV 제어 노드와 PLC 를 한 창이 대신한다. RCS 연결 설정 「차량 모의기로 임시 연결」이 이 창의 PLC 포트를 쓴다.
# shellcheck source=common.sh
source "$(dirname "$(readlink -f "$0")")/common.sh"
trap hold_window EXIT
need_ws || exit 1
ros_env
cd "$WS" || exit 1
use_rcs_domain
echo "== 차량 모의기 실행"
ros2 launch vehicle_sim vehicle_sim.launch.py
