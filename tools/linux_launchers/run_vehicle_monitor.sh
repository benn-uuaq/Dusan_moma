#!/usr/bin/env bash
# 차량 통신 모니터(시험용) — RCS 와 AGV 제어 노드 사이 상태 · 명령 결과 · 309 값을 구독만 해서 본다.
# RCS 와 같은 ROS 도메인을 쓴다(RCS 설정 「ROS 도메인 ID」를 읽는다). 인자는 그대로 넘긴다:
#   --domain 30 · --ns vehicle · --agv-log-dir ~/.ros/log/steer_agv_debug
# shellcheck source=common.sh
source "$(dirname "$(readlink -f "$0")")/common.sh"
trap hold_window EXIT
need_ws || exit 1
ros_env
cd "$WS"
echo "== 차량 통신 모니터 (시험용 · 구독만)"
python3 tools/vehicle_monitor.py "$@"
