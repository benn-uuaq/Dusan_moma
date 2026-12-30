#!/usr/bin/env bash
# 가상 PLC(127.0.0.1:8501) + 실제 AGV 제어 노드 — 실제 차량 프로그램과 RCS 를 PC 한 대에서 맞춰 본다.
# 실제 PLC(192.168.11.10)에는 붙지 않는다. 가상 PLC 창을 닫으면 AGV 노드도 내린다. 설명: docs/agv_test_plc_guide.md
# shellcheck source=common.sh
source "$(dirname "$(readlink -f "$0")")/common.sh"
launch_pid=""
# 우리가 띄운 AGV 노드만 내린다. ros2 run 은 뒤에서 돌면 INT 를 놓칠 수 있어 TERM · KILL 까지 간다.
tree_pids() {
    local child
    echo "$1"
    for child in $(pgrep -P "$1"); do tree_pids "$child"; done
}
any_alive() {
    local p
    for p in "$@"; do kill -0 "$p" 2>/dev/null && return 0; done
    return 1
}
cleanup() {
    local rc=$? pids sig i
    if [ -n "$launch_pid" ]; then
        pids="$(tree_pids "$launch_pid")"
        launch_pid=""
        for sig in INT TERM KILL; do
            any_alive $pids || break
            kill "-$sig" $pids 2>/dev/null
            for i in $(seq 10); do any_alive $pids || break; sleep 0.3; done
        done
        echo "== AGV 제어 노드를 내렸습니다"
    fi
    (exit "$rc")
    hold_window
}
trap cleanup EXIT
trap 'exit 129' HUP
trap 'exit 130' INT
trap 'exit 143' TERM
need_ws || exit 1
ros_env
cd "$WS" || exit 1
use_rcs_domain
if pgrep -f '^([^ ]*python[0-9.]*( -[^ ]+)* )?[^ ]*/(agv_controller|vehicle_sim_node|vehicle_sim_ui)( |$)' >/dev/null; then
    echo "[중단] AGV 제어 노드나 차량 모의기가 이미 돌고 있습니다 — 하나만 켤 수 있습니다. 그것을 끄고 다시 실행하세요."
    exit 1
fi
LOG_DIR="$HOME/.ros/log/steer_agv_debug"
mkdir -p "$LOG_DIR"
echo "== 가상 PLC + AGV 제어 노드 실행"
# demo_lap_align: 카메라 · QR 이 없으므로 원점 정렬은 끝난 것으로 답한다.
# 대기 한도(…_timeout)는 모의에서만 늘린다 — PC 가 바쁘면 가상 PLC 가 0.2 초 넘게 늦어 701(PLC 끊김)이 났다(2026-12-30).
# RCS 가 띄울 때도 같은 값이다(agv_node_supervisor.SIM_TIMEOUTS).
ros2 run steer_agv_controller_py agv_controller --ros-args \
    --params-file "$(ros2 pkg prefix steer_agv_bringup)/share/steer_agv_bringup/config/controller.yaml" \
    -p plc_enabled:=true -p plc_writes_enabled:=true -p plc_host:=127.0.0.1 -p plc_port:=8501 \
    -p demo_lap_align:=true -p debug_log_dir:="$LOG_DIR" \
    -p plc_response_timeout:=2.0 -p plc_feedback_timeout:=3.0 -p plc_life_timeout:=5.0 -p command_timeout:=1.0 &
launch_pid=$!
ros2 run steer_agv_test_plc test_plc_ui
