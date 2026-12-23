#!/usr/bin/env bash
# USB 복구 — 지금 판에서 사라진 것만 되살린다(2026-12-15). 바탕화면 「USB 복구」 아이콘이 부른다.
#
# 기본(옵션 없이) — 있는 것은 덮어쓰지 않는다:
#   ① 사라진 코드 파일   이 PC 의 dusan_ws 판(git) 그대로 되살린다. 이 PC 에서 고친 파일은 건드리지 않는다.
#   ② RCS 설정 · 관리자 비밀번호 · 로봇 위치 파일   없거나(설정은 깨져서 읽을 수 없어도) USB 백업에서 되살린다.
#   ③ 운영 기록   「현장 값 백업 + 운영 기록(USB)」 으로 만든 백업이 있으면 없는 파일만 풀어 넣는다.
#   ④ 유선 랜 IP   백업의 고정 IP 가 이 PC 에 있는지 보여 준다(넣는 것은 --network).
#   ⑤ ROS 빌드 · 파이썬 환경(.venv) · 바탕화면 아이콘   없거나 깨졌으면 다시 맞춘다.
# 백업은 이 PC 이름으로 만든 것 중 가장 최근 것(없으면 USB 에서 가장 최근 것)을 쓴다.
#
#   bash /media/$USER/<USB이름>/dusan_ws_update/restore_site_values.sh             # 기본
#   bash .../restore_site_values.sh --list                                         # 백업 목록만
#   bash .../restore_site_values.sh --backup 20261215_101500_PC이름                 # 고른 백업
#   bash .../restore_site_values.sh --settings                                     # RCS 설정을 백업 값으로 되돌림(잘못 바꿨을 때)
#   bash .../restore_site_values.sh --access                                       # 관리자 비밀번호를 백업 때 것으로
#   bash .../restore_site_values.sh --poses                                        # 로봇 위치 파일을 백업 값으로 되돌림
#   bash .../restore_site_values.sh --network                                      # 유선 랜 IP 넣기(키보드로 장치를 고른다)
#   옵션 더: --no-build(ROS 빌드 안 함) · --usb <USB 폴더> · --ws <dusan_ws> · --yes(묻지 않음)
#
# 되돌리는(--settings · --poses) 지금 파일은 지우지 않고 옆에 .bak-<시각> 으로 남긴다.
# RCS 를 닫은 뒤에 돌린다(켜져 있으면 닫을 때 설정을 다시 써서 덮어쓸 수 있다).
set -uo pipefail   # -e 는 쓰지 않는다 — 한 단계가 실패해도 다음 단계를 하고 끝에 모아 보인다.

HERE="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
WS="$HOME/dusan_ws"
WANT="" USB="" SETTINGS_BACK=0 ACCESS_BACK=0 POSES=0 NETWORK=0 LIST=0 BUILD=1
while [ "$#" -gt 0 ]; do
    case "$1" in
        --backup)   shift; WANT="${1:-}" ;;
        --usb)      shift; USB="${1:-}" ;;
        --ws)       shift; WS="${1:-}" ;;
        --settings) SETTINGS_BACK=1 ;;
        --access)   ACCESS_BACK=1 ;;
        --poses)    POSES=1 ;;
        --network)  NETWORK=1 ;;
        --no-build) BUILD=0 ;;
        --list)     LIST=1 ;;
        --yes)      export SV_ASSUME_YES=1 ;;
        -h | --help) sed -n '2,25p' "$0"; exit 0 ;;
        *) echo "[중단] 알 수 없는 옵션: $1"; exit 2 ;;
    esac
    shift
done

# 공용 함수: 이 스크립트 옆(USB) → 이 PC 의 dusan_ws → 꽂힌 USB
LIB=""
IFS=: read -r -a media_roots <<< "${DUSAN_MEDIA_ROOTS:-/media/$USER:/run/media/$USER}"
candidates=("$HERE/site_values.sh" "$WS/tools/site_install/site_values.sh")
[ -n "$USB" ] && candidates+=("$USB/dusan_ws_update/site_values.sh")
for root in "${media_roots[@]}"; do
    for f in "$root"/*/dusan_ws_update/site_values.sh; do candidates+=("$f"); done
done
for candidate in "${candidates[@]}"; do
    [ -f "$candidate" ] && LIB="$candidate" && break
done
[ -n "$LIB" ] || { echo "[중단] site_values.sh 를 찾지 못했습니다(USB 의 dusan_ws_update 에 있어야 합니다)."; exit 1; }
# shellcheck source=site_values.sh
. "$LIB"

WARNS=() DONE=()
warn() { echo "[경고] $*"; WARNS+=("$*"); }
did()  { DONE+=("$*"); }
step() { echo; echo "== $*"; }

# ---- 백업이 든 dusan_ws_update 폴더: --usb > 이 스크립트가 USB 에 있을 때 > 꽂힌 USB ----
UPD=""
if [ -n "$USB" ]; then
    UPD="$USB/dusan_ws_update"
elif [ -d "$HERE/site_backup" ]; then
    UPD="$HERE"
elif sv_choose_usb ""; then
    UPD="$SV_USB/dusan_ws_update"
fi
BACKUPS=()
[ -n "$UPD" ] && mapfile -t BACKUPS < <(sv_list_backups "$UPD")

if [ "$LIST" -eq 1 ]; then
    [ "${#BACKUPS[@]}" -gt 0 ] || { echo "[중단] 백업이 없습니다: ${UPD:-(USB 를 찾지 못함)}/site_backup"; exit 1; }
    echo "== 현장 값 백업 목록($UPD/site_backup) — 아래가 새것"
    for d in "${BACKUPS[@]}"; do
        extra=""
        [ -f "$d/data.tar.gz" ] && extra=" [운영 기록 있음]"
        echo "   $(basename "$d")$extra — $(head -n 1 "$d/info.txt" 2>/dev/null)"
    done
    exit 0
fi

if pgrep -u "$USER" -f '^[^ ]*python[0-9.]* -m smr_operator_ui' >/dev/null 2>&1; then
    echo "[중단] RCS 가 켜져 있습니다 — RCS 를 닫고 다시 하세요(닫을 때 설정을 다시 써서 덮어쓸 수 있습니다)."
    exit 1
fi

echo "== USB 복구 — 사라진 것만 되살립니다(있는 것은 덮어쓰지 않음)"
echo "   dusan_ws: $WS"

# ---- 쓸 백업 고르기 ----
BACKUP="" HOST="$(hostname)" BY_TIME=()
if [ -n "$WANT" ]; then
    [ -n "$UPD" ] || { echo "[중단] USB 를 찾지 못해 --backup 을 쓸 수 없습니다."; exit 1; }
    sv_pick_backup "$UPD" "$WANT" || exit 1
    BACKUP="$SV_PICKED"
elif [ "${#BACKUPS[@]}" -gt 0 ]; then
    # 가장 최근 = 폴더를 만든 시각(이름의 시각은 그 PC 의 시계 · 시간대라 어긋날 수 있다). 새것 → 오래된 것 순으로 본다.
    mapfile -t BY_TIME < <(ls -1dt -- "${BACKUPS[@]}")
    for d in "${BY_TIME[@]}"; do
        case "$(basename "$d")" in *_"$HOST") BACKUP="$d"; break ;; esac   # 이 PC 이름 중 가장 최근
    done
    if [ -z "$BACKUP" ]; then
        BACKUP="${BY_TIME[0]}"
        warn "이 PC($HOST) 이름의 백업이 없어 USB 에서 가장 최근 백업($(basename "$BACKUP"))을 씁니다 — 다른 PC 의 값일 수 있습니다."
    fi
fi
if [ -n "$BACKUP" ]; then
    echo "   백업: $BACKUP"
    sed 's/^/      /' "$BACKUP/info.txt" 2>/dev/null || true
elif [ -n "$UPD" ]; then
    warn "USB 에 현장 값 백업이 없습니다 — 코드 · 환경만 고칩니다."
else
    warn "꽂힌 USB 를 찾지 못했습니다 — 코드 · 환경만 고칩니다(설정 · 운영 기록은 USB 가 있어야 합니다)."
fi

if [ $((SETTINGS_BACK + ACCESS_BACK + POSES)) -gt 0 ] && sv_interactive; then
    what=""
    [ "$SETTINGS_BACK" -eq 1 ] && what="RCS 설정"
    [ "$ACCESS_BACK" -eq 1 ] && what="${what:+$what · }관리자 비밀번호"
    [ "$POSES" -eq 1 ] && what="${what:+$what · }로봇 위치 파일"
    read -r -p "   $what 을(를) 이 백업 값으로 되돌립니다(지금 것은 .bak 으로 남김). 진행할까요? [y/N] " answer || answer=""
    [[ "$answer" =~ ^[yY]$ ]] || { echo "   취소했습니다."; exit 0; }
fi

# ---- ① 사라진 코드 파일 ----
step "① 사라진 코드 파일(dusan_ws 판 그대로)"
RESTORED_SRC=0
if [ ! -d "$WS" ]; then
    echo "[중단] $WS 가 통째로 없습니다 — 설치 프로그램(install_dusan_ws.sh)으로 다시 설치하세요(현장 값도 되살립니다)."
    exit 1
elif ! git -C "$WS" rev-parse --git-dir >/dev/null 2>&1; then
    warn "$WS 의 git 정보(.git)가 망가져 코드 파일을 되살리지 못했습니다 — 3S 에 문의하거나 설치 프로그램으로 다시 설치하세요."
else
    deleted=() keep=()
    mapfile -d '' -t all_deleted < <(git -C "$WS" ls-files -z --deleted)
    for path in "${all_deleted[@]}"; do
        skip=0
        for k in "${SV_KEEP_LOCAL[@]}"; do [ "$path" = "$k" ] && skip=1; done
        if [ "$skip" -eq 1 ]; then keep+=("$path"); else deleted+=("$path"); fi
    done
    if [ "${#deleted[@]}" -eq 0 ]; then
        echo "   사라진 코드 파일 없음"
    elif git -C "$WS" checkout -- "${deleted[@]}"; then
        echo "   되살림 ${#deleted[@]} 개:"
        printf '      %s\n' "${deleted[@]:0:20}"
        [ "${#deleted[@]}" -gt 20 ] && echo "      … 외 $(( ${#deleted[@]} - 20 )) 개"
        did "코드 파일 ${#deleted[@]} 개"
        for path in "${deleted[@]}"; do case "$path" in src/*) RESTORED_SRC=1 ;; esac; done
    else
        warn "코드 파일을 되살리지 못했습니다(git checkout 실패)."
    fi
    changed="$(git -C "$WS" diff --name-only --diff-filter=M 2>/dev/null | grep -c . || true)"
    [ "${changed:-0}" -gt 0 ] && echo "   이 PC 에서 고친 파일 ${changed} 개는 그대로 둡니다(git -C $WS status 로 봅니다)."
fi

# ---- ② RCS 설정 · 로봇 위치 파일 ----
step "② RCS 설정 · 로봇 위치 파일"
settings_ok() {
    python3 -c 'import json, sys; json.load(open(sys.argv[1], encoding="utf-8"))' "$SV_SETTINGS" >/dev/null 2>&1
}
PASSWORD_NOTE=0
if [ -z "$BACKUP" ]; then
    echo "   백업이 없어 건너뜁니다."
    [ -f "$SV_SETTINGS" ] || warn "RCS 설정 파일이 없습니다 — RCS 연결 설정에 현장에서 받은 값을 넣고 저장하세요."
else
    if [ "$SETTINGS_BACK" -eq 1 ]; then
        sv_restore_settings "$BACKUP" overwrite && did "RCS 설정(백업 값으로 되돌림)"
        [ "${SV_PASSWORD_BLANK:-0}" -eq 1 ] && PASSWORD_NOTE=1
    elif [ ! -f "$SV_SETTINGS" ]; then
        sv_restore_settings "$BACKUP" keep && [ -f "$SV_SETTINGS" ] && did "RCS 설정(없던 것)"
        [ "${SV_PASSWORD_BLANK:-0}" -eq 1 ] && PASSWORD_NOTE=1
    elif ! settings_ok; then
        echo "   RCS 설정 파일이 깨져 읽을 수 없습니다 — 백업에서 되살립니다."
        sv_restore_settings "$BACKUP" overwrite && did "RCS 설정(깨진 것)"
        [ "${SV_PASSWORD_BLANK:-0}" -eq 1 ] && PASSWORD_NOTE=1
    else
        echo "   RCS 설정 있음 — 그대로 둡니다(값을 백업으로 되돌리려면 --settings)."
    fi
fi
if [ -n "$BACKUP" ]; then
    access_mode=keep
    [ "$ACCESS_BACK" -eq 1 ] && access_mode=overwrite
    if sv_restore_access "$BACKUP" "$access_mode"; then
        [ "${SV_ACCESS_RESTORED:-0}" -eq 1 ] && did "관리자 비밀번호"
    else
        warn "관리자 비밀번호를 되살리지 못했습니다."
    fi
fi
for path in "${SV_KEEP_LOCAL[@]}"; do
    if [ "$POSES" -eq 1 ] && [ -n "$BACKUP" ]; then
        sv_restore_files "$BACKUP" "$WS" overwrite && did "$path(백업 값으로 되돌림)"
    elif [ -f "$WS/$path" ]; then
        echo "   $path 있음 — 그대로 둡니다."
    elif [ -n "$BACKUP" ] && [ -f "$BACKUP/workspace/$path" ]; then
        mkdir -p "$WS/$(dirname "$path")" && cp "$BACKUP/workspace/$path" "$WS/$path" \
            && echo "   $path ← 백업" && did "$path(없던 것, 백업에서)"
    elif git -C "$WS" checkout -- "$path" 2>/dev/null; then
        echo "   $path ← dusan_ws 판(백업에 없어 처음 값)"; did "$path(없던 것, 처음 값)"
    else
        warn "$path 를 되살리지 못했습니다."
    fi
done

# ---- ③ 운영 기록 ----
step "③ 운영 기록(없는 파일만)"
DATA_TGZ=""
if [ -n "$BACKUP" ] && [ -f "$BACKUP/data.tar.gz" ]; then
    DATA_TGZ="$BACKUP/data.tar.gz"
elif [ -n "$BACKUP" ] && [ -z "$WANT" ]; then
    for d in "${BY_TIME[@]}"; do   # 이 PC 의 「+ 운영 기록」 백업 중 가장 최근
        case "$(basename "$d")" in *_"$HOST") [ -f "$d/data.tar.gz" ] && { DATA_TGZ="$d/data.tar.gz"; break; } ;; esac
    done
fi
if [ -z "$DATA_TGZ" ]; then
    echo "   운영 기록 백업이 없어 건너뜁니다(「현장 값 백업 + 운영 기록(USB)」 아이콘으로 만든 백업에만 있습니다)."
else
    DATA_DIR="$(sv_data_dir "$SV_SETTINGS")"
    echo "   $DATA_TGZ → $DATA_DIR"
    if mkdir -p "$DATA_DIR"; then
        before="$(find "$DATA_DIR" -type f | wc -l)"
        if tar -xzf "$DATA_TGZ" -C "$DATA_DIR" --strip-components=1 --skip-old-files; then
            added=$(( $(find "$DATA_DIR" -type f | wc -l) - before ))
            echo "   없던 파일 ${added} 개를 넣었습니다(있던 파일은 그대로)."
            [ "$added" -gt 0 ] && did "운영 기록 파일 ${added} 개"
        else
            warn "운영 기록을 풀지 못했습니다(디스크 공간?)."
        fi
    else
        warn "운영 기록 폴더를 만들지 못했습니다: $DATA_DIR"
    fi
fi

# ---- ④ 유선 랜 IP ----
step "④ 유선 랜 IP"
if [ -z "$BACKUP" ] || [ ! -s "$BACKUP/network.tsv" ]; then
    echo "   백업에 유선 랜 정보가 없습니다 — 건너뜁니다."
elif [ "$NETWORK" -eq 1 ]; then
    sv_restore_network "$BACKUP" || warn "유선 랜 IP 를 넣다가 실패했습니다 — 직접 넣으세요."
else
    now="$(ip -4 -o addr show 2>/dev/null | awk '{print $4}')"
    missing=0
    while IFS=$'\t' read -r name _ method addr _ _; do
        [ "$method" = "manual" ] || continue
        for a in ${addr//,/ }; do
            if grep -qx "$a" <<< "$now"; then
                echo "   $a (예전 연결 「$name」) 있음"
            else
                echo "   $a (예전 연결 「$name」) 이 PC 에 없음"
                missing=1
            fi
        done
    done < "$BACKUP/network.tsv"
    [ "$missing" -eq 1 ] && warn "백업의 고정 IP 가 이 PC 에 없습니다 — 랜선을 확인하고, 그래도 없으면 터미널에서 이 스크립트를 --network 로 돌려 넣으세요."
fi

# ---- ⑤ ROS 빌드 · 파이썬 환경 · 바탕화면 아이콘 ----
step "⑤ ROS 빌드 · 파이썬 환경 · 바탕화면 아이콘"
PKGS=(elite_robot_controller vehicle_interfaces vehicle_sim steer_agv_controller_py steer_agv_bringup steer_agv_marker)
ros_ok=1
if [ ! -f /opt/ros/humble/setup.bash ]; then
    warn "ROS 2(/opt/ros/humble)가 없습니다 — 설치 프로그램(install_dusan_ws.sh)을 다시 돌리세요(설치 USB 필요)."
    ros_ok=0
fi
need_build=0 why=""
[ -f "$WS/install/setup.bash" ] || { need_build=1; why="빌드 결과(install/)가 없음"; }
for p in "${PKGS[@]}"; do
    [ -d "$WS/install/$p" ] || { need_build=1; why="${why:-빌드된 패키지가 빠짐($p)}"; }
done
[ "$RESTORED_SRC" -eq 1 ] && { need_build=1; why="${why:-src/ 의 파일을 되살림}"; }
if [ "$need_build" -eq 0 ]; then
    echo "   ROS 빌드 정상 — 건너뜁니다."
elif [ "$BUILD" -eq 0 ]; then
    warn "ROS 빌드가 필요합니다($why) — --no-build 라 하지 않았습니다."
elif [ "$ros_ok" -eq 1 ]; then
    echo "   ROS 빌드($why) — colcon build --symlink-install, 몇 분 걸립니다."
    if ( set +u; source /opt/ros/humble/setup.bash && cd "$WS" && colcon build --symlink-install ); then
        did "ROS 빌드"
    else
        warn "ROS 빌드가 실패했습니다 — 위 메시지를 사진으로 찍어 3S 에 보내세요."
    fi
fi

venv_ok() {
    ( set +u
      [ -f /opt/ros/humble/setup.bash ] && source /opt/ros/humble/setup.bash
      [ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
      "$WS/.venv/bin/python" -c 'import smr_operator_ui, PyQt6.QtWidgets, paho.mqtt.client, psycopg, pyModbusTCP, openpyxl' ) >/dev/null 2>&1
}
if venv_ok; then
    echo "   파이썬 환경(.venv) 정상"
else
    OFFLINE=""
    [ -n "$UPD" ] && [ -d "$(dirname "$UPD")/dusan_ws_offline/wheels" ] && OFFLINE="$(dirname "$UPD")/dusan_ws_offline"
    if [ -z "$OFFLINE" ]; then
        warn "파이썬 환경(.venv)이 깨졌습니다 — 설치 USB(dusan_ws_offline)를 함께 꽂고 다시 하거나, 설치 프로그램을 다시 돌리세요."
    else
        echo "   파이썬 환경(.venv)이 깨져 설치 USB 에서 다시 깝니다: $OFFLINE"
        PIP_OFFLINE=(--no-index --find-links "$OFFLINE/wheels" --disable-pip-version-check)
        # 일부만 지워진 환경은 pip 가 「이미 있음」으로 보고 건너뛰므로 --force-reinstall 로 다시 깐다(휠은 USB 에 있다).
        pip_log="$(mktemp)"
        if { [ -x "$WS/.venv/bin/python" ] || python3 -m venv --system-site-packages "$WS/.venv"; } \
            && "$WS/.venv/bin/python" -m pip install "${PIP_OFFLINE[@]}" --force-reinstall -r "$OFFLINE/requirements-site.txt" >"$pip_log" 2>&1 \
            && "$WS/.venv/bin/python" -m pip install "${PIP_OFFLINE[@]}" --no-build-isolation -e "$WS/operator-ui" >>"$pip_log" 2>&1 \
            && venv_ok; then
            did "파이썬 환경(.venv)"
        else
            tail -n 8 "$pip_log" | sed 's/^/      /'
            warn "파이썬 환경(.venv)을 고치지 못했습니다 — 위 마지막 줄을 사진으로 찍고, 설치 프로그램을 다시 돌려 보세요."
        fi
        rm -f "$pip_log"
    fi
fi

if [ -f "$HOME/.local/share/applications/dusan-rcs.desktop" ] && [ -f "$HOME/.local/share/dusan_launchers/run_rcs.sh" ]; then
    echo "   바탕화면 아이콘 정상"
else
    launchers="$WS/tools/linux_launchers/install_launchers.sh"
    [ -f "$launchers" ] || launchers="${UPD:+$UPD/linux_launchers/install_launchers.sh}"
    if [ -n "$launchers" ] && [ -f "$launchers" ] && bash "$launchers" "$WS"; then
        did "바탕화면 아이콘"
    else
        warn "바탕화면 아이콘을 다시 만들지 못했습니다."
    fi
fi

# ---- 요약 ----
echo
echo "================================================================"
if [ "${#DONE[@]}" -eq 0 ]; then
    echo " 되살릴 것이 없었습니다(사라진 것 없음)."
else
    echo " 되살린 것:"
    printf '   - %s\n' "${DONE[@]}"
fi
if [ "${#WARNS[@]}" -gt 0 ]; then
    echo " 확인할 것 ${#WARNS[@]} 개:"
    printf '   - %s\n' "${WARNS[@]}"
fi
if [ "$PASSWORD_NOTE" -eq 1 ]; then
    echo " 남은 일: RCS 를 켜고 연결 설정 → 「ERUT 비밀번호」를 넣고 저장하세요(백업에는 비밀번호를 싣지 않습니다)."
fi
echo " RCS 를 켜서 연결 · 운전 모드를 확인하세요."
echo "================================================================"
[ "${#WARNS[@]}" -eq 0 ]
