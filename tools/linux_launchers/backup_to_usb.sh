#!/usr/bin/env bash
# 현장 값 백업(USB) — 꽂힌 USB 의 dusan_ws_update/site_backup/<시각>_<PC 이름>/ 에 이 PC 의 현장 값을 쌓는다(2026-12-15).
#   로봇 위치(robot_task/config/reference_poses.json) · RCS 설정(ERUT 비밀번호는 빈칸) · 유선 랜 IP · dusan_ws 판 ·
#   이 PC 에서 고친 파일 · 이 PC 에만 있는 커밋. 업데이트를 하지 않아도 언제든 누른다. 최근 10개만 남긴다.
#   PC 를 바꿔 새로 설치할 때(install_dusan_ws.sh) · 설정이 날아갔을 때(restore_site_values.sh) 이 백업에서 되살린다.
#
#   backup_to_usb.sh [--data] [--logs] [--usb <폴더>] [--yes]
#     --data  운영 기록(시스템 설정 「데이터 저장 위치」)도 담는다 — 클 수 있다
#     --logs  최근 7일 로그(~/.ros/log)도 담는다
#     --usb   USB 폴더를 직접 지정(시험용)   --yes  묻지 않고 진행
# shellcheck source=common.sh
source "$(dirname "$(readlink -f "$0")")/common.sh"
trap hold_window EXIT
need_ws || exit 1

USB_ARG=""
while [ "$#" -gt 0 ]; do
    case "$1" in
        --data) export SV_WITH_DATA=1 ;;
        --logs) export SV_WITH_LOGS=1 ;;
        --yes)  export SV_ASSUME_YES=1 ;;
        --usb)  shift; USB_ARG="${1:-}" ;;
        *) echo "[중단] 알 수 없는 옵션: $1"; exit 2 ;;
    esac
    shift
done

# 공용 함수: 이 PC 의 dusan_ws 판, 없으면(예전 판) USB 의 dusan_ws_update/ 에 있는 것(USB 이름에 빈칸이 있어도 된다).
LIB="$WS/tools/site_install/site_values.sh"
if [ ! -f "$LIB" ] && [ -n "$USB_ARG" ] && [ -f "$USB_ARG/dusan_ws_update/site_values.sh" ]; then
    LIB="$USB_ARG/dusan_ws_update/site_values.sh"
fi
if [ ! -f "$LIB" ]; then
    IFS=: read -r -a media_roots <<< "${DUSAN_MEDIA_ROOTS:-/media/$USER:/run/media/$USER}"
    for root in "${media_roots[@]}"; do
        for f in "$root"/*/dusan_ws_update/site_values.sh; do
            [ -f "$f" ] && LIB="$f" && break 2
        done
    done
fi
if [ ! -f "$LIB" ]; then
    echo "[중단] 꽂힌 USB 를 찾지 못했거나, 백업 도구(site_values.sh)가 이 PC 의 dusan_ws 에도 USB 의 dusan_ws_update 에도 없습니다."
    echo "       「dusan_ws 업데이트(USB)」로 최신 판을 받은 뒤 다시 누르세요."
    exit 1
fi
# shellcheck source=../site_install/site_values.sh
. "$LIB"

echo "== 현장 값 백업(USB)"
sv_choose_usb "$USB_ARG" || exit 1
UPD="$SV_USB/dusan_ws_update"
mkdir -p "$UPD" || { echo "[중단] USB 에 쓸 수 없습니다(읽기 전용?): $SV_USB"; exit 1; }

# 큰 것은 크기를 보이고, USB 에 자리가 모자라면 뺀다.
avail="$(df -Pm "$UPD" | awk 'NR==2 {print $4}')"
if [ "${SV_WITH_DATA:-0}" = "1" ]; then
    data_dir="$(sv_data_dir "$SV_SETTINGS")"
    data_mb="$(sv_mb "$data_dir")"
    echo "   운영 기록: $data_dir — ${data_mb:-0} MB(압축 전)"
    if [ "${data_mb:-0}" -ge "$avail" ]; then
        echo "   [경고] USB 에 자리가 모자라 운영 기록은 뺍니다(USB 남은 공간 ${avail} MB)."
        export SV_WITH_DATA=0
    fi
fi
if [ "${SV_WITH_LOGS:-0}" = "1" ]; then
    echo "   로그: $HOME/.ros/log — 최근 ${SV_LOG_DAYS}일 것만"
fi

echo "== 담는 중 → $UPD/site_backup/"
if ! sv_backup "$UPD" "$WS"; then
    echo "[중단] 백업하지 못했습니다(USB 가 읽기 전용이거나 자리가 모자랍니다)."
    exit 1
fi

echo
echo "== 백업을 담았습니다: $SV_LAST_BACKUP"
sed 's/^/   /' "$SV_LAST_BACKUP/info.txt"
echo "   USB 의 백업: $(sv_list_backups "$UPD" | wc -l) 개(최근 ${SV_KEEP_COUNT}개만 남습니다) · 이 백업 $(sv_mb "$SV_LAST_BACKUP") MB"
echo
echo "   ※ 설정에는 ERUT 주소 · 계정이 들어 있습니다(비밀번호는 뺌). USB 를 잃어버리지 마세요."
sync
echo "== 쓰기를 마쳤습니다. USB 를 빼도 됩니다."
