#!/usr/bin/env bash
# USB 복구 — 꽂힌 USB 의 백업과 이 PC 의 dusan_ws 판으로 지금 판에서 사라진 것만 되살린다(2026-12-15).
#   사라진 코드 파일 · RCS 설정(없거나 깨졌을 때) · 로봇 위치 파일 · 운영 기록(없는 파일만) · 빌드 · 파이썬 환경 · 아이콘.
#   있는 것은 덮어쓰지 않는다. 터치만 되는 PC 라 아무것도 묻지 않는다(이 PC 이름의 가장 최근 백업을 쓴다).
#   값을 백업으로 되돌리기(--settings · --poses) · 랜 IP 넣기(--network)는 터미널에서 restore_site_values.sh 로 한다.
# shellcheck source=common.sh
source "$(dirname "$(readlink -f "$0")")/common.sh"
trap hold_window EXIT
if [ ! -d "$WS" ]; then
    echo "[중단] dusan_ws 가 통째로 없습니다: $WS"
    echo "       설치 프로그램으로 다시 설치하세요(복구 절차서 3장 — 현장 값도 USB 백업에서 되살립니다)."
    exit 1
fi

# 복구 스크립트와 공용 함수가 같이 있는 곳: 이 PC 의 dusan_ws → 꽂힌 USB(dusan_ws 의 것이 지워졌어도 된다)
script=""
IFS=: read -r -a media_roots <<< "${DUSAN_MEDIA_ROOTS:-/media/$USER:/run/media/$USER}"
candidates=("$WS/tools/site_install")
for root in "${media_roots[@]}"; do
    for dir in "$root"/*/dusan_ws_update; do candidates+=("$dir"); done
done
for dir in "${candidates[@]}"; do
    if [ -f "$dir/restore_site_values.sh" ] && [ -f "$dir/site_values.sh" ]; then
        script="$dir/restore_site_values.sh"
        break
    fi
done
if [ -z "$script" ]; then
    echo "[중단] 복구 도구(restore_site_values.sh · site_values.sh)를 이 PC 의 dusan_ws 에도, USB 에도 찾지 못했습니다."
    echo "       최신 dusan_ws_update 가 든 USB 를 꽂고 다시 누르세요."
    exit 1
fi
SV_ASSUME_YES=1 bash "$script" --ws "$WS" "$@"
