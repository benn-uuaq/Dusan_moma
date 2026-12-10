#!/usr/bin/env bash
# AGV 테스트 PLC — AGV 담당 실행 명령 그대로 AGV 제어 노드(실제 PLC) · 마커 카메라를 띄우고, 조작 패널
# (debug_ui)로 PC ↔ PLC 주고받기를 본다(2026-12-10):
#   ros2 launch steer_agv_bringup controller.launch.py marker_camera:=true device:=/dev/camera_qr \
#     calibration_file:=$WS/src/steer_agv/steer_agv_marker/config/camera_1152x864.yaml marker_id:=0 \
#     plc_enabled:=true plc_writes_enabled:=true demo_lap_align:=false debug_ui:=true
# PLC 주소는 controller.yaml(192.168.11.10:8501). 덧붙이는 것은 둘이다 —
#   debug_log_dir : AGV 노드 기본값은 AGV 개발자 PC 경로라 이 PC 에서는 PLC · 주행 기록 저장이 실패한다
#   ROS 도메인    : RCS 연결 설정 「ROS 도메인 ID」 — 같아야 RCS 가 이 노드와 주고받는다
#
# 연결권 넘기기: PLC 연결 · 마커 카메라는 한 프로그램만 쥘 수 있다. RCS 가 AGV 제어 노드를 띄워 두었으면
# (연결 설정 「RCS 에서 실행」) 먼저 넘겨받는다 — 요청 파일(~/.ros/smr_agv_handover)에 이 창의 프로세스 번호를
# 적으면 RCS 가 자기 노드 · 마커 노드를 내려놓고(작업 중이면 끝날 때까지 미룬다) 이 노드와 차량 명령 · 상태를
# 그대로 주고받는다. 이 창을 닫으면 요청 파일을 지우고, RCS 가 다시 띄워 돌려받는다.
# 가상 PLC(127.0.0.1:8501) 시험은 docs/agv_test_plc_guide.md.
# shellcheck source=common.sh
source "$(dirname "$(readlink -f "$0")")/common.sh"
HANDOVER="$HOME/.ros/smr_agv_handover"
REPLY="$HOME/.ros/smr_agv_handover.reply"
DEBUG_LOG_DIR="$HOME/.ros/log/steer_agv_debug"

launched=0
launch_pid=""
# ros2 launch 와 그 아래 노드들(자식 · 손자) 번호.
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
# 창을 닫아도 노드가 남던 문제(2026-12-10) — ros2 launch 를 앞에서 돌리면 bash 는 그것이 끝날 때까지 HUP 정리를
# 미루고, ros2 launch 는 창이 닫혀도(행업) 내려가지 않아 AGV 제어 노드 · 마커 · robot_state_publisher 가 PLC ·
# 카메라를 쥔 채 남았다. 그래서 뒤에서 띄워 기다리고, 끝낼 때 직접 내린다: INT(정상 종료) → 10 초 → TERM → KILL.
stop_launch() {
    [ -n "$launch_pid" ] || return 0
    local pids i
    pids="$(tree_pids "$launch_pid" | tr '\n' ' ')"
    launch_pid=""
    any_alive $pids || return 0
    echo "== AGV 제어 노드 · 마커 노드를 내립니다 (pid $pids)"
    kill -INT $pids 2>/dev/null
    for i in $(seq 20); do any_alive $pids || return 0; sleep 0.5; done
    kill -TERM $pids 2>/dev/null
    for i in $(seq 6); do any_alive $pids || return 0; sleep 0.5; done
    kill -KILL $pids 2>/dev/null
}
release_handover() {
    if [ "$(cat "$HANDOVER" 2>/dev/null)" = "$$" ]; then
        rm -f "$HANDOVER"
        [ "$launched" = 1 ] && echo "== RCS 에 연결권을 돌려줍니다(RCS 가 AGV 제어 노드를 다시 띄웁니다)."
    fi
}
cleanup() {
    local rc=$?
    stop_launch
    release_handover
    (exit "$rc")
    hold_window
}
trap cleanup EXIT
# 창을 닫거나(HUP) 멈추면 EXIT 정리(요청 파일 지우기)가 돌게 한다.
trap 'exit 129' HUP
trap 'exit 130' INT
trap 'exit 143' TERM
need_ws || exit 1
ros_env
cd "$WS" || exit 1

# RCS 와 같은 ROS 도메인 — 저장된 연결 설정에서 읽는다(읽기만).
domain="$(python3 - <<'PY' 2>/dev/null
import json, os
from pathlib import Path
path = os.getenv("SMR_SETTINGS_FILE") or Path(os.getenv("XDG_CONFIG_HOME") or Path.home() / ".config") / "smr-operator-ui" / "settings.json"
try:
    print(str(json.load(open(path, encoding="utf-8")).get("connection", {}).get("ROS 도메인 ID", "") or "").strip())
except Exception:
    pass
PY
)"
if [[ "$domain" =~ ^[0-9]+$ ]] && [ "$domain" -le 232 ]; then
    export ROS_DOMAIN_ID="$domain"
fi
echo "== ROS 도메인 ${ROS_DOMAIN_ID:-0} (RCS 연결 설정 「ROS 도메인 ID」)"

# 이 PC 에서 도는 AGV 제어 노드 · 마커 노드 — 실행 파일이 첫째(또는 python 다음) 칸일 때만 센다(RCS 와 같은 규칙).
# 이름을 글로 담은 다른 명령(편집기 · grep 등)은 세지 않는다.
agv_pids() {
    pgrep -f '^([^ ]*python[0-9.]*( -[^ ]+)* )?[^ ]*/(agv_controller|marker_localizer)( |$)' | tr '\n' ' ' | sed 's/ $//'
}

echo "== 1/2 연결권 받기 — RCS 가 AGV 제어 노드 · 마커 카메라를 내려놓기를 기다립니다"
mkdir -p "$HOME/.ros" "$DEBUG_LOG_DIR"
echo "$$" > "$HANDOVER"
ticks=0
last=""
while pids="$(agv_pids)"; [ -n "$pids" ]; do
    reply="$(cat "$REPLY" 2>/dev/null)"
    if [ "$reply" != "$last" ]; then
        case "$reply" in
            wait*) echo "   RCS: ${reply#wait } (그만두려면 이 창을 닫으세요)" ;;
            released) echo "   RCS 가 넘겼습니다 — 노드가 내려가기를 기다립니다" ;;
        esac
        last="$reply"
        ticks=0
    fi
    # RCS 가 답하지 않거나, 넘겼는데도 노드가 남아 있다 — RCS 밖에서 띄운 노드다.
    if [[ "$reply" != wait* ]] && [ "$ticks" -ge 30 ]; then
        echo "[중단] 이 PC 에서 AGV 제어 노드 · 마커 노드(pid $pids)가 돌고 있습니다 — RCS 가 띄운 것이 아닙니다."
        echo "       터미널 등에서 따로 띄운 노드를 끄고 다시 실행하세요(PLC · 카메라는 하나만 쥘 수 있습니다)."
        exit 1
    fi
    sleep 0.5
    ticks=$((ticks + 1))
done

echo "== 2/2 AGV 제어 노드 + 조작 패널 (PLC 는 controller.yaml — 192.168.11.10:8501, 기록 $DEBUG_LOG_DIR)"
echo "   RCS 는 이 노드와 차량 명령 · 상태를 그대로 주고받습니다. 이 창을 닫으면 RCS 가 연결권을 돌려받습니다."
launched=1
ros2 launch steer_agv_bringup controller.launch.py \
    marker_camera:=true device:=/dev/camera_qr \
    calibration_file:="$WS/src/steer_agv/steer_agv_marker/config/camera_1152x864.yaml" \
    marker_id:=0 plc_enabled:=true plc_writes_enabled:=true demo_lap_align:=false debug_ui:=true \
    debug_log_dir:="$DEBUG_LOG_DIR" &
launch_pid=$!
# 뒤에서 기다려야 창 닫기(HUP) · Ctrl+C 에 바로 정리(stop_launch)가 돈다.
wait "$launch_pid"
rc=$?
exit "$rc"
