#!/usr/bin/env bash
# 현장 값 백업 · 되살리기 공용 함수 (2026-12-15) — source 해서 쓴다. 직접 실행하지 않는다.
#
#   update_dusan_ws.sh            업데이트 때 sv_backup 으로 USB 에 쌓는다
#   backup_to_usb.sh (아이콘)       언제든 sv_backup 으로 USB 에 쌓는다
#   install_dusan_ws.sh           새 PC 에 sv_pick_backup · sv_restore_* 로 되살린다
#   restore_site_values.sh        설치 없이 설정만 되살린다
#
# 백업 구조(<USB>/dusan_ws_update/site_backup/<YYYYmmdd_HHMMSS>_<PC 이름>/) — 위 스크립트들이 같은 구조를 읽고 쓴다:
#   workspace/<SV_KEEP_LOCAL 경로>   현장 값 파일(로봇 위치)
#   settings.json                    RCS 설정(ERUT 비밀번호는 빈칸)
#   access.json                      관리자 비밀번호(글자가 아닌 해시 값 — 바꾼 적이 있을 때만 있다)
#   network.txt · network.tsv        유선 랜 IP(사람이 읽는 것 · 되살리는 것)
#   git/                             dusan_ws 판 · 이 PC 에서 고친 파일 · 이 PC 에만 있는 커밋
#   data.tar.gz · logs.tar.gz        (고른 경우) 운영 기록 · 최근 로그
#   info.txt                         한눈에 보는 요약
# 최근 SV_KEEP_COUNT(10)개만 남긴다. site_backup 폴더 자체는 어떤 경우에도 지우지 않는다.

SV_BRANCH="${SV_BRANCH:-feature/ros2-workspace-setup}"
SV_KEEP_COUNT="${SV_KEEP_COUNT:-10}"
SV_LOG_DAYS="${SV_LOG_DAYS:-7}"
SV_SETTINGS="${XDG_CONFIG_HOME:-$HOME/.config}/smr-operator-ui/settings.json"
if ! declare -p SV_KEEP_LOCAL >/dev/null 2>&1; then
    SV_KEEP_LOCAL=("robot_task/config/reference_poses.json")
fi
#: 백업 폴더 이름(시각_PC 이름)
SV_NAME_GLOB='20[0-9][0-9][0-9][0-9][0-9][0-9]_[0-9][0-9][0-9][0-9][0-9][0-9]_*'

sv_say() { echo "$*"; }
sv_warn() {
    if declare -F warn >/dev/null 2>&1; then warn "$*"; else echo "[경고] $*"; fi
}
sv_interactive() { [ "${SV_ASSUME_YES:-0}" != "1" ] && [ -t 0 ]; }
sv_mb() { du -sm "$1" 2>/dev/null | cut -f1; }

# ---- USB 찾기 -----------------------------------------------------------------------------------------
# 꽂힌 USB(마운트된 폴더)를 한 줄에 하나씩 쓴다. 쓸 수 없는(읽기 전용) 것은 뺀다.
# DUSAN_MEDIA_ROOTS(콜론으로 구분)로 바꿀 수 있다 — 시험용.
sv_usb_candidates() {
    local roots root d IFS=:
    roots="${DUSAN_MEDIA_ROOTS:-/media/$USER:/run/media/$USER}"
    for root in $roots; do
        for d in "$root"/*/; do
            d="${d%/}"
            [ -d "$d" ] && [ -w "$d" ] && echo "$d"
        done
    done
    if [ -z "${DUSAN_MEDIA_ROOTS:-}" ]; then
        for d in /media/*/; do
            d="${d%/}"
            [ "$d" = "/media/$USER" ] && continue
            [ -d "$d" ] && [ -w "$d" ] && echo "$d"
        done
    fi
}

# 쓸 USB 하나를 골라 SV_USB 에 둔다(dusan_ws_update 폴더가 있는 것을 먼저). 인자가 있으면 그 폴더를 쓴다.
# 한 개면 이름을 보이고 그대로 쓴다. 여러 개면 번호를 묻는다(키보드 필요).
sv_choose_usb() {
    SV_USB=""
    if [ -n "${1:-}" ]; then
        [ -d "$1" ] && [ -w "$1" ] || { echo "[중단] 쓸 수 없는 폴더입니다: $1"; return 1; }
        SV_USB="$(cd "$1" && pwd)"
        return 0
    fi
    local all=() preferred=() d
    mapfile -t all < <(sv_usb_candidates | awk '!seen[$0]++')
    if [ "${#all[@]}" -eq 0 ]; then
        echo "[중단] 꽂힌 USB 를 찾지 못했습니다. USB 를 꽂고(파일 앱에 보이는지 확인) 다시 누르세요."
        echo "       이미 꽂혀 있다면 읽기 전용이 아닌지 확인하세요."
        return 1
    fi
    for d in "${all[@]}"; do
        [ -d "$d/dusan_ws_update" ] && preferred+=("$d")
    done
    [ "${#preferred[@]}" -gt 0 ] && all=("${preferred[@]}")
    if [ "${#all[@]}" -eq 1 ]; then
        SV_USB="${all[0]}"
        echo "   USB: $SV_USB"
        return 0
    fi
    echo "   꽂힌 USB 가 ${#all[@]}개 있습니다:"
    local i=1
    for d in "${all[@]}"; do
        echo "      $i) $d  ($(df -Pm "$d" | awk 'NR==2 {print $4}') MB 남음)"
        i=$((i + 1))
    done
    if ! sv_interactive; then
        echo "[중단] 여러 개라 고를 수 없습니다 — USB 를 하나만 꽂거나 --usb <폴더> 를 주세요."
        return 1
    fi
    local choice=""
    read -r -p "   백업할 USB 번호: " choice || choice=""
    [[ "$choice" =~ ^[0-9]+$ ]] && [ "$choice" -ge 1 ] && [ "$choice" -le "${#all[@]}" ] \
        || { echo "[중단] 번호를 고르지 않았습니다."; return 1; }
    SV_USB="${all[$((choice - 1))]}"
}

# ---- 설정 파일 --------------------------------------------------------------------------------------
# 설정 JSON 을 복사하되 「ERUT 비밀번호」는 어디에 있든 빈칸으로 만든다.
sv_blank_password() {
    python3 - "$1" "$2" <<'PY'
import json, sys
data = json.load(open(sys.argv[1], encoding="utf-8"))
def blank(node):
    if isinstance(node, dict):
        for key, value in node.items():
            if key == "ERUT 비밀번호":
                node[key] = ""
            else:
                blank(value)
    elif isinstance(node, list):
        for value in node:
            blank(value)
blank(data)
with open(sys.argv[2], "w", encoding="utf-8") as out:
    json.dump(data, out, ensure_ascii=False, indent=2)
PY
}

# 설정 JSON 에서 「데이터 저장 위치」 값(리눅스 절대 경로일 때만)을 쓴다. 없으면 ~/SMR/Data.
sv_data_dir() {
    local value=""
    if [ -f "${1:-}" ]; then
        value="$(python3 - "$1" <<'PY' 2>/dev/null || true
import json, sys
def find(node):
    if isinstance(node, dict):
        for key, value in node.items():
            if key == "데이터 저장 위치" and isinstance(value, str):
                return value
            found = find(value)
            if found:
                return found
    elif isinstance(node, list):
        for value in node:
            found = find(value)
            if found:
                return found
    return ""
print(find(json.load(open(sys.argv[1], encoding="utf-8"))))
PY
)"
    fi
    case "$value" in
        /*) echo "$value" ;;
        *)  echo "$HOME/SMR/Data" ;;
    esac
}

# ---- 백업 ------------------------------------------------------------------------------------------
# sv_backup <dusan_ws_update 폴더> <dusan_ws 경로>
#   SV_WITH_DATA=1  운영 기록(데이터 저장 위치) 도 담는다   SV_WITH_LOGS=1  최근 로그도 담는다
# 끝나면 SV_LAST_BACKUP 에 만든 폴더를 둔다. 실패하면 1 을 돌려주고 반쯤 만든 폴더는 치운다.
sv_backup() {
    local upd="$1" ws="${2:-$HOME/dusan_ws}"
    local root="$upd/site_backup" stamp name tmp dir path
    [ -n "$upd" ] && [ -d "$upd" ] || { echo "[중단] 백업할 dusan_ws_update 폴더가 없습니다: ${upd:-(빈칸)}"; return 1; }
    stamp="${STAMP:-$(date +%Y%m%d_%H%M%S)}"
    name="${stamp}_$(hostname)"
    dir="$root/$name"
    tmp="$root/.partial_$name"
    SV_LAST_BACKUP=""
    mkdir -p "$root" || return 1
    [ -e "$dir" ] && { name="${name}_$$"; dir="$root/$name"; tmp="$root/.partial_$name"; }
    rm -rf -- "$tmp" 2>/dev/null || true
    mkdir -p "$tmp/git" || return 1
    if ! ( sv__backup_into "$tmp" "$ws" ); then   # 하위 셸 — 부르는 쪽의 현재 폴더 · 변수를 건드리지 않는다
        [ -n "$tmp" ] && [ "$(dirname "$tmp")" = "$root" ] && rm -rf -- "$tmp"
        return 1
    fi
    mv "$tmp" "$dir" || { rm -rf -- "$tmp"; return 1; }
    SV_LAST_BACKUP="$dir"
    # 오래된 것 정리 — 이름이 「시각_PC」 모양인 폴더만, 최근 SV_KEEP_COUNT 개를 남긴다(site_backup 자체는 그대로).
    # 이름(시각) 순이라 PC 시계가 틀리면 방금 만든 것이 가장 오래돼 보일 수 있다 — 방금 만든 것은 지우지 않는다.
    local old
    find "$root" -mindepth 1 -maxdepth 1 -type d -name "$SV_NAME_GLOB" | sort | head -n "-$SV_KEEP_COUNT" \
        | while IFS= read -r old; do
            [ "$old" = "$dir" ] && continue
            case "$old" in "$root"/20*) rm -rf -- "$old" ;; esac
        done
    sync 2>/dev/null || true
    return 0
}

sv__backup_into() {
    local out="$1" ws="$2" path name type device
    local summary=()
    # 1) 현장 값 파일
    for path in "${SV_KEEP_LOCAL[@]}"; do
        if [ -f "$ws/$path" ]; then
            mkdir -p "$out/workspace/$(dirname "$path")" && cp "$ws/$path" "$out/workspace/$path" || return 1
            summary+=("워크스페이스 파일: $path")
            echo "   $path"
        else
            echo "   $path — 이 PC 에 없어 건너뜁니다."
        fi
    done
    # 2) RCS 설정(ERUT 비밀번호는 빈칸)
    if [ -f "$SV_SETTINGS" ]; then
        sv_blank_password "$SV_SETTINGS" "$out/settings.json" || return 1
        chmod 600 "$out/settings.json" 2>/dev/null || true
        summary+=("RCS 설정(settings.json, ERUT 비밀번호 빈칸)")
        echo "   RCS 설정 (ERUT 비밀번호는 뺌)"
    else
        echo "   RCS 설정 파일이 없어 건너뜁니다: $SV_SETTINGS"
    fi
    # 2-2) 관리자 비밀번호(설정 파일 옆 access.json — 소금 친 해시 값)
    local access
    access="$(dirname "$SV_SETTINGS")/access.json"
    if [ -f "$access" ]; then
        cp "$access" "$out/access.json" || return 1
        chmod 600 "$out/access.json" 2>/dev/null || true
        summary+=("관리자 비밀번호(access.json)")
        echo "   관리자 비밀번호"
    fi
    # 3) 유선 랜 IP
    {
        echo "== 주소(ip -4 -br addr)"
        ip -4 -br addr 2>/dev/null || true
        echo "== 경로(ip route)"
        ip route 2>/dev/null || true
    } > "$out/network.txt"
    : > "$out/network.tsv"
    if command -v nmcli >/dev/null 2>&1; then
        nmcli -t -f NAME,TYPE,DEVICE connection show --active 2>/dev/null | while IFS=: read -r name type device; do
            [ "$type" = "802-3-ethernet" ] || continue
            mapfile -t values < <(nmcli -g ipv4.method,ipv4.addresses,ipv4.gateway,ipv4.dns connection show "$name" 2>/dev/null)
            printf '%s\t%s\t%s\t%s\t%s\t%s\n' "$name" "$device" "${values[0]:-}" "${values[1]:-}" "${values[2]:-}" "${values[3]:-}"
        done >> "$out/network.tsv"
    fi
    summary+=("유선 랜 IP($(wc -l < "$out/network.tsv") 개 연결)")
    echo "   유선 랜 IP"
    # 4) dusan_ws 판 · 이 PC 에서 고친 것
    local version="(git 저장소 아님)"
    if [ -d "$ws/.git" ]; then
        version="$(git -C "$ws" log --oneline -1 2>/dev/null || echo '?')"
        {
            echo "$version"
            echo "브랜치: $(git -C "$ws" rev-parse --abbrev-ref HEAD 2>/dev/null || echo '?')"
            echo "이 PC 의 backup/local-* 브랜치:"
            git -C "$ws" branch --list 'backup/local-*' 2>/dev/null | sed 's/^/  /'
        } > "$out/git/version.txt"
        git -C "$ws" status --short --untracked-files=no > "$out/git/status.txt" 2>/dev/null || true
        local pathspec=(.) p
        for p in "${SV_KEEP_LOCAL[@]}"; do pathspec+=(":(exclude)$p"); done
        git -C "$ws" diff HEAD -- "${pathspec[@]}" > "$out/git/local_changes.patch" 2>/dev/null || true
        [ -s "$out/git/local_changes.patch" ] || rm -f "$out/git/local_changes.patch"
        # 이 PC 에만 있는 커밋 = 어느 원격 참조(usb/… — 업데이트 때 번들에서 받은 것, origin/… — 설치 때 번들에서 받은 것)
        # 에도 없는 커밋. 지금 브랜치와 업데이트가 남긴 backup/local-* 브랜치를 다 본다.
        local count=0
        if [ -n "$(git -C "$ws" for-each-ref --count=1 refs/remotes 2>/dev/null)" ]; then
            count="$(git -C "$ws" rev-list --count HEAD --branches --not --remotes 2>/dev/null || echo 0)"
            if [ "$count" -gt 0 ]; then
                git -C "$ws" log --oneline HEAD --branches --not --remotes > "$out/git/local_commits.txt"
                git -C "$ws" bundle create "$out/git/local_commits.bundle" HEAD --branches --not --remotes >/dev/null 2>&1 \
                    || sv_warn "이 PC 에만 있는 커밋의 번들을 만들지 못했습니다(목록은 git/local_commits.txt)."
            fi
        else
            echo "   (원격 참조가 없어 이 PC 에만 있는 커밋은 세지 않습니다)"
        fi
        local changed
        changed="$(grep -c . "$out/git/status.txt" 2>/dev/null || true)"
        summary+=("dusan_ws 판: $version · 고친 파일 ${changed:-0} 개 · 이 PC 에만 있는 커밋 $count 개")
        echo "   dusan_ws 판 · 고친 파일 ${changed:-0} 개 · 이 PC 에만 있는 커밋 $count 개"
    else
        echo "   $ws 가 git 저장소가 아니어서 판 정보는 건너뜁니다."
    fi
    # 5) (고른 경우) 운영 기록 · 로그
    if [ "${SV_WITH_DATA:-0}" = "1" ]; then
        local dd
        dd="$(sv_data_dir "$SV_SETTINGS")"
        if [ -d "$dd" ]; then
            echo "   운영 기록 묶는 중: $dd"
            tar -C "$(dirname "$dd")" -czf "$out/data.tar.gz" "$(basename "$dd")" 2>/dev/null \
                || { sv_warn "운영 기록을 묶지 못했습니다(USB 공간?)."; rm -f "$out/data.tar.gz"; }
            [ -f "$out/data.tar.gz" ] && summary+=("운영 기록 $dd → data.tar.gz $(sv_mb "$out/data.tar.gz") MB")
        else
            echo "   운영 기록 폴더가 없어 건너뜁니다: $dd"
        fi
    fi
    if [ "${SV_WITH_LOGS:-0}" = "1" ]; then
        local ld="$HOME/.ros/log"
        if [ -d "$ld" ]; then
            echo "   최근 ${SV_LOG_DAYS}일 로그 묶는 중: $ld"
            ( cd "$ld" && find . -type f \( -name 'smr_*.log' -o -name 'rcs_*_error.log*' -o -path './steer_agv_debug/*' \) \
                -mtime "-$SV_LOG_DAYS" -print0 | tar --null -T - -czf "$out/logs.tar.gz" 2>/dev/null ) \
                || { sv_warn "로그를 묶지 못했습니다."; rm -f "$out/logs.tar.gz"; }
            [ -f "$out/logs.tar.gz" ] && summary+=("최근 ${SV_LOG_DAYS}일 로그 → logs.tar.gz $(sv_mb "$out/logs.tar.gz") MB")
        fi
    fi
    # 6) 요약
    {
        echo "백업 $(date '+%F %T') · PC $(hostname) · 사용자 $USER · $version"
        printf '  - %s\n' "${summary[@]}"
    } > "$out/info.txt"
    return 0
}

# 이 USB 에서 지금까지 쌓인 백업 폴더(오래된 것 → 새것 순). sv_list_backups <dusan_ws_update 폴더>
sv_list_backups() {
    local root="$1/site_backup"
    [ -d "$root" ] || return 0
    find "$root" -mindepth 1 -maxdepth 1 -type d -name "$SV_NAME_GLOB" | sort
}

# 되살릴 백업 하나를 골라 SV_PICKED 에 둔다. 이름(또는 경로)이 주어지면 그것, 아니면 가장 최근 것 —
# 여러 개고 키보드가 되면 번호를 묻는다(그냥 Enter = 가장 최근). 없으면 SV_PICKED 를 비우고 0.
sv_pick_backup() {
    local upd="$1" want="${2:-}" all=() d i choice
    SV_PICKED=""
    if [ -n "$want" ]; then
        if [ -d "$want" ]; then SV_PICKED="$(cd "$want" && pwd)"; return 0; fi
        if [ -d "$upd/site_backup/$want" ]; then SV_PICKED="$upd/site_backup/$want"; return 0; fi
        echo "[중단] 그런 백업이 없습니다: $want"; return 1
    fi
    mapfile -t all < <(sv_list_backups "$upd")
    [ "${#all[@]}" -gt 0 ] || return 0
    SV_PICKED="${all[-1]}"
    if [ "${#all[@]}" -gt 1 ] && sv_interactive; then
        echo "   현장 값 백업이 ${#all[@]}개 있습니다(번호가 클수록 새것):"
        i=1
        for d in "${all[@]}"; do
            echo "      $i) $(basename "$d") — $(head -n 1 "$d/info.txt" 2>/dev/null)"
            i=$((i + 1))
        done
        read -r -p "   되살릴 번호(그냥 Enter = ${#all[@]}, 가장 최근): " choice || choice=""
        if [[ "$choice" =~ ^[0-9]+$ ]] && [ "$choice" -ge 1 ] && [ "$choice" -le "${#all[@]}" ]; then
            SV_PICKED="${all[$((choice - 1))]}"
        fi
    fi
}

# ---- 되살리기 ---------------------------------------------------------------------------------------
# sv_restore_settings <백업 폴더> keep|overwrite
#   keep      이미 있으면 그대로 둔다(설치 스크립트)    overwrite  있으면 settings.json.bak-<시각> 으로 옮기고 덮어쓴다
# 끝나면 SV_PASSWORD_BLANK=1 이면 ERUT 비밀번호를 다시 넣어야 한다.
sv_restore_settings() {
    local backup="$1" mode="${2:-keep}" src="$1/settings.json"
    SV_PASSWORD_BLANK=0
    [ -f "$src" ] || { echo "   백업에 RCS 설정이 없습니다."; return 0; }
    if [ -f "$SV_SETTINGS" ]; then
        if [ "$mode" = "keep" ]; then
            echo "   RCS 설정이 이미 있어 그대로 둡니다: $SV_SETTINGS (백업: $src)"
            return 0
        fi
        local bak
        bak="$SV_SETTINGS.bak-$(date +%Y%m%d_%H%M%S)"
        cp -p "$SV_SETTINGS" "$bak" || { echo "[중단] 지금 설정을 따로 옮기지 못했습니다: $bak"; return 1; }
        echo "   지금 설정은 따로 보관: $bak"
    fi
    mkdir -p "$(dirname "$SV_SETTINGS")"
    install -m 600 "$src" "$SV_SETTINGS" || return 1
    echo "   RCS 설정 ← 백업: $SV_SETTINGS"
    python3 - "$SV_SETTINGS" <<'PY' && SV_PASSWORD_BLANK=0 || SV_PASSWORD_BLANK=1
import json, sys
data = json.load(open(sys.argv[1], encoding="utf-8"))
def password(node):
    if isinstance(node, dict):
        for key, value in node.items():
            if key == "ERUT 비밀번호" and value:
                return True
            if password(value):
                return True
    elif isinstance(node, list):
        return any(password(v) for v in node)
    return False
sys.exit(0 if password(data) else 1)
PY
    return 0
}

# access.json 이 RCS 가 읽을 수 있는 모양(salt · hash)인가
sv_access_ok() {
    python3 -c 'import json, sys
d = json.load(open(sys.argv[1], encoding="utf-8")); bytes.fromhex(d["salt"]); bytes.fromhex(d["hash"])' "$1" >/dev/null 2>&1
}

# sv_restore_access <백업 폴더> keep|overwrite — 관리자 비밀번호
#   keep      없거나 깨졌을 때만 넣는다    overwrite  백업 때의 비밀번호로 되돌린다
# 넣었으면 SV_ACCESS_RESTORED=1. 지금 파일은 access.json.bak-<시각> 으로 남긴다.
sv_restore_access() {
    local src="$1/access.json" mode="${2:-keep}" dest bak
    SV_ACCESS_RESTORED=0
    dest="$(dirname "$SV_SETTINGS")/access.json"
    if [ ! -f "$src" ]; then
        [ -f "$dest" ] || echo "   백업에 관리자 비밀번호가 없습니다 — RCS 기본 비밀번호를 씁니다."
        return 0
    fi
    if [ -f "$dest" ]; then
        if [ "$mode" = "keep" ] && sv_access_ok "$dest"; then
            echo "   관리자 비밀번호 있음 — 그대로 둡니다."
            return 0
        fi
        bak="$dest.bak-$(date +%Y%m%d_%H%M%S)"
        cp -p "$dest" "$bak" || return 1
        echo "   지금 관리자 비밀번호 파일은 따로 보관: $bak"
    fi
    mkdir -p "$(dirname "$dest")" && install -m 600 "$src" "$dest" || return 1
    SV_ACCESS_RESTORED=1
    echo "   관리자 비밀번호 ← 백업"
}

# sv_restore_files <백업 폴더> <dusan_ws> fresh|overwrite — 현장 값 파일(로봇 위치)
#   fresh      방금 새로 받은 dusan_ws 일 때만 넣는다   overwrite  지금 파일을 .bak-<시각> 으로 옮기고 넣는다
sv_restore_files() {
    local backup="$1" ws="$2" mode="${3:-fresh}" path src
    for path in "${SV_KEEP_LOCAL[@]}"; do
        src="$backup/workspace/$path"
        [ -f "$src" ] || continue
        if [ "$mode" = "fresh" ]; then
            mkdir -p "$ws/$(dirname "$path")" && cp "$src" "$ws/$path" && echo "   $path ← 백업(현장 로봇 위치)"
        elif [ -f "$ws/$path" ] && cmp -s "$src" "$ws/$path"; then
            echo "   $path — 백업과 같습니다."
        else
            [ -f "$ws/$path" ] && cp -p "$ws/$path" "$ws/$path.bak-$(date +%Y%m%d_%H%M%S)"
            mkdir -p "$ws/$(dirname "$path")" && cp "$src" "$ws/$path" && echo "   $path ← 백업"
        fi
    done
}

# sv_restore_network <백업 폴더> — 예전 PC 의 고정 IP 를 이 PC 의 유선 랜에 넣는다(키보드로 장치를 고른다).
sv_restore_network() {
    local backup="$1" tsv="$1/network.tsv"
    [ -f "$backup/network.txt" ] && { echo "   예전 PC 의 네트워크:"; sed 's/^/      /' "$backup/network.txt"; }
    [ -f "$tsv" ] || return 0
    local statics=() devs=() line name olddev method addr gw dns choice dev conn args
    mapfile -t statics < <(awk -F'\t' '$3 == "manual"' "$tsv")
    [ "${#statics[@]}" -gt 0 ] || { echo "   예전 PC 의 유선 랜은 자동(DHCP)이었습니다 — 설정할 것 없음."; return 0; }
    if ! command -v nmcli >/dev/null 2>&1; then
        sv_warn "nmcli 가 없어 유선 랜 IP 를 넣지 못했습니다 — 위 「예전 PC 의 네트워크」대로 직접 넣으세요."
        return 0
    fi
    mapfile -t devs < <(nmcli -t -f DEVICE,TYPE device status 2>/dev/null | awk -F: '$2 == "ethernet" {print $1}')
    if [ "${#devs[@]}" -eq 0 ]; then
        sv_warn "이 PC 에서 유선 랜 장치를 찾지 못했습니다 — 유선 랜 IP 는 직접 넣으세요."
        return 0
    fi
    # SV_AUTO=1(설치) 이면 묻지 않는다: 예전과 같은 이름의 장치, 없고 유선 랜이 하나뿐이면 그것에 넣는다.
    local auto="${SV_AUTO:-0}" used=" "
    if [ "$auto" != "1" ] && ! sv_interactive; then
        echo "   (묻지 못하는 실행이라 유선 랜 IP 는 건너뜁니다 — 직접 넣으세요.)"
        return 0
    fi
    for line in "${statics[@]}"; do
        IFS=$'\t' read -r name olddev method addr gw dns <<< "$line"
        echo
        echo "   예전 PC 유선 랜 「$name」(${olddev:-?}): IP $addr · 게이트웨이 ${gw:-없음} · DNS ${dns:-없음}"
        if [ "$auto" = "1" ]; then
            dev=""
            for choice in "${devs[@]}"; do [ "$choice" = "$olddev" ] && dev="$choice"; done
            [ -z "$dev" ] && [ "${#devs[@]}" -eq 1 ] && dev="${devs[0]}"
            if [ -z "$dev" ] || [[ "$used" == *" $dev "* ]]; then
                sv_warn "유선 랜 IP $addr 를 넣을 장치를 정하지 못했습니다(유선 랜 ${#devs[@]}개) — 설정 화면에서 직접 넣으세요."
                continue
            fi
            used+="$dev "
        else
            local i=1
            for dev in "${devs[@]}"; do
                echo "      $i) $dev — $(nmcli -t -f GENERAL.STATE,GENERAL.CONNECTION device show "$dev" 2>/dev/null | cut -d: -f2 | paste -sd' ')"
                i=$((i + 1))
            done
            read -r -p "   이 IP 를 넣을 유선 랜 번호(그냥 Enter = 건너뛰기): " choice || choice=""
            [[ "$choice" =~ ^[0-9]+$ ]] && [ "$choice" -ge 1 ] && [ "$choice" -le "${#devs[@]}" ] || { echo "   건너뜀"; continue; }
            dev="${devs[$((choice - 1))]}"
        fi
        conn="dusan-$dev"
        args=(ipv4.method manual ipv4.addresses "$addr")
        [ -n "$gw" ] && args+=(ipv4.gateway "$gw")
        [ -n "$dns" ] && args+=(ipv4.dns "$dns")
        if nmcli -t -f NAME connection show | grep -qx "$conn"; then
            sudo nmcli connection modify "$conn" connection.interface-name "$dev" "${args[@]}"
        else
            sudo nmcli connection add type ethernet ifname "$dev" con-name "$conn" connection.autoconnect yes "${args[@]}" >/dev/null
        fi
        echo "   $dev 에 $addr 넣음(연결 이름 $conn)"
        sudo nmcli connection up "$conn" >/dev/null 2>&1 \
            || echo "   (지금은 못 켰습니다 — 랜선을 꽂으면 켜집니다)"
    done
}
