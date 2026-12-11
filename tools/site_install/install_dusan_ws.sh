#!/usr/bin/env bash
# 새 리눅스 PC 에 dusan_ws 를 처음부터 설치한다 — 인터넷 없이, USB 하나로(PC 가 고장 나 바꿀 때).
#
#   bash /media/$USER/<USB이름>/dusan_ws_update/install_dusan_ws.sh            # ~/dusan_ws 에 설치
#   bash .../install_dusan_ws.sh /다른/경로/dusan_ws                            # 경로 지정
#
# 먼저: 새 PC 에 Ubuntu 22.04 데스크톱(64비트)을 설치하고, RCS 를 쓸 사용자로 로그인한다(그 사용자의 비밀번호를
# 한 번 묻는다). USB 맨 위에 폴더 두 개가 있어야 한다:
#   dusan_ws_update/    dusan_ws.bundle · 이 스크립트 · linux_launchers/ · site_backup/(현장 값 — 업데이트할 때 쌓인다)
#   dusan_ws_offline/   ROS 2 · 시스템 deb · 파이썬 휠 · MQTT Explorer (노트북에서 build_offline_packages.sh 로 만든다)
#
# 하는 일: ① apt 패키지(ROS 2 Humble 등)를 USB 에서 설치 ② dusan_ws 받기(번들) ③ 현장 값 되살리기(로봇 위치 ·
# RCS 설정 · 유선 랜 IP) ④ 파이썬 환경(.venv) ⑤ ROS 빌드 ⑥ authbind 502 · mosquitto · 장치 권한 ⑦ 바탕화면 아이콘
# ⑧ 확인. 다시 돌려도 된다 — 이미 된 것은 건너뛰고, 있는 dusan_ws · RCS 설정은 덮어쓰지 않는다.
# 기록은 ~/dusan_install_<시각>.log 에 남는다.
set -euo pipefail

HERE="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
WS="${1:-$HOME/dusan_ws}"
BRANCH="feature/ros2-workspace-setup"
ORIGIN="git@github.com:benn-uuaq/Dusan_moma.git"
BUNDLE="$HERE/dusan_ws.bundle"
SETTINGS="${XDG_CONFIG_HOME:-$HOME/.config}/smr-operator-ui/settings.json"
#: 현장 값 파일(update_dusan_ws.sh 의 KEEP_LOCAL 과 같다) — 새로 받은 dusan_ws 에 USB 백업을 되살린다.
KEEP_LOCAL=("robot_task/config/reference_poses.json")
STAMP="$(date +%Y%m%d_%H%M%S)"
LOG="$HOME/dusan_install_$STAMP.log"

OFFLINE="${DUSAN_OFFLINE:-}"
if [ -z "$OFFLINE" ]; then
    for dir in "$HERE/../dusan_ws_offline" "$HERE/dusan_ws_offline"; do
        [ -f "$dir/dusan_offline.txt" ] && OFFLINE="$(cd "$dir" && pwd)" && break
    done
fi

exec > >(tee -a "$LOG") 2>&1
FAILED=()
step() { echo; echo "======== $* ========"; }
warn() { echo "[경고] $*"; FAILED+=("$*"); }
stop() { echo "[중단] $*"; echo "기록: $LOG"; exit 1; }

# ---- 0. 확인 ----------------------------------------------------------------------------------------
step "0. 확인"
[ "$(id -u)" -ne 0 ] || stop "root 로 돌리지 마세요 — RCS 를 쓸 사용자로 로그인해 그냥 bash 로 돌립니다(sudo 는 스크립트가 묻습니다)."
# shellcheck disable=SC1091
. /etc/os-release
[ "${VERSION_ID:-}" = "22.04" ] || stop "Ubuntu 22.04 가 아닙니다(지금 ${PRETTY_NAME:-알 수 없음}). ROS 2 Humble 은 22.04 에서만 됩니다."
[ "$(uname -m)" = "x86_64" ] || stop "64비트 인텔/AMD(x86_64) PC 가 아닙니다(지금 $(uname -m))."
[ -f "$BUNDLE" ] || stop "$BUNDLE 이 없습니다 — USB 의 dusan_ws_update 폴더에서 돌리세요."
[ -n "$OFFLINE" ] || stop "설치 꾸러미(dusan_ws_offline 폴더)를 찾지 못했습니다 — USB 맨 위, dusan_ws_update 옆에 두세요."
for need in debs/Packages.gz debs/Release wheels apt-packages.txt requirements-site.txt; do
    [ -e "$OFFLINE/$need" ] || stop "설치 꾸러미에 $need 가 없습니다: $OFFLINE"
done
echo "   PC: $(hostname) · 사용자 $USER · ${PRETTY_NAME}"
echo "   설치 위치: $WS"
echo "   번들: $BUNDLE"
sed 's/^/   꾸러미: /' "$OFFLINE/dusan_offline.txt"
BACKUP=""
if [ -d "$HERE/site_backup" ]; then
    BACKUP="$(find "$HERE/site_backup" -mindepth 1 -maxdepth 1 -type d -name '20*' | sort | tail -n 1)"
fi
if [ -n "$BACKUP" ]; then
    echo "   현장 값 백업: $BACKUP"
    [ -f "$BACKUP/info.txt" ] && sed 's/^/      /' "$BACKUP/info.txt"
else
    echo "   현장 값 백업: 없음(로봇 위치 · RCS 설정은 새로 넣어야 합니다)"
fi

echo
echo "관리자(sudo) 비밀번호를 한 번 묻습니다 — 이 PC 에 로그인할 때 쓰는 비밀번호입니다."
# 비밀번호 없이 되는 sudo(NOPASSWD)면 묻지 않는다 — sudo -v 는 그때도 비밀번호를 물을 수 있다.
sudo -n true 2>/dev/null || sudo -v || stop "sudo 권한이 없습니다 — 이 사용자가 관리자여야 합니다."
( while kill -0 "$$" 2>/dev/null; do sudo -n true 2>/dev/null; sleep 50; done ) &
KEEPALIVE=$!
TMP="$(mktemp -d)"
cleanup() { kill "$KEEPALIVE" 2>/dev/null || true; rm -rf "$TMP"; }
trap cleanup EXIT

# ---- 1. apt 패키지(USB 의 deb 으로) -----------------------------------------------------------------
step "1. ROS 2 Humble · 시스템 패키지 설치(USB 에서 — 10~20분)"
mapfile -t PKGS < <(sed -e 's/#.*//' "$OFFLINE/apt-packages.txt" | tr -s ' \t' '\n' | sed '/^$/d')
# USB 경로에 빈칸이 있어도 되게 임시 폴더의 링크로 가리킨다. 이 PC 의 다른 apt 출처(인터넷)는 보지 않는다.
ln -s "$OFFLINE/debs" "$TMP/repo"
mkdir -p "$TMP/parts"
echo "deb [trusted=yes] file:$TMP/repo ./" > "$TMP/dusan.list"
APT_OPTS=(-o Dir::Etc::SourceList="$TMP/dusan.list" -o Dir::Etc::SourceParts="$TMP/parts"
          -o APT::Get::List-Cleanup=false -o APT::Sandbox::User=root -o DPkg::Lock::Timeout=600
          -o Dpkg::Options::=--force-confdef -o Dpkg::Options::=--force-confold)
sudo apt-get "${APT_OPTS[@]}" update -q
if ! sudo env DEBIAN_FRONTEND=noninteractive NEEDRESTART_MODE=a \
        apt-get "${APT_OPTS[@]}" install -y -q --no-install-recommends "${PKGS[@]}"; then
    stop "apt 설치가 실패했습니다 — 위 메시지를 3S 담당자에게 보내 주세요."
fi
[ -f /opt/ros/humble/setup.bash ] || stop "/opt/ros/humble 이 없습니다 — ROS 2 설치가 안 됐습니다."

# ---- 2. 장치 권한 · authbind 502 · mosquitto ----------------------------------------------------------
step "2. 장치 권한 · TPAC 포트 502(authbind) · MQTT 브로커"
sudo usermod -aG dialout,video "$USER" && echo "   $USER → dialout · video 그룹(시리얼 · 카메라 — 다시 로그인하면 적용)"
sudo touch /etc/authbind/byport/502
sudo chmod 500 /etc/authbind/byport/502
sudo chown "$USER" /etc/authbind/byport/502
echo "   /etc/authbind/byport/502 → $USER"
if sudo systemctl enable --now mosquitto >/dev/null 2>&1; then
    echo "   mosquitto 켜 둠(로컬 시험용 1883 — ERUT 시뮬레이터)"
else
    warn "mosquitto 를 켜지 못했습니다(다시 부팅하면 켜집니다)."
fi

# ---- 3. dusan_ws 받기 -----------------------------------------------------------------------------
step "3. dusan_ws 받기(USB 번들)"
# Ubuntu 22.04 의 git 2.34 는 저장소 밖에서 bundle verify 를 못 한다(「need a repository」) — 빈 임시 저장소에서 본다.
git init -q "$TMP/verify" && git -C "$TMP/verify" bundle verify "$BUNDLE" >/dev/null 2>&1 \
    || stop "번들이 깨졌습니다: $BUNDLE"
FRESH=0
if [ -d "$WS/.git" ]; then
    echo "   이미 있습니다 — 코드는 그대로 둡니다(최신으로 맞추려면 「dusan_ws 업데이트(USB)」)."
elif [ -e "$WS" ] && [ -n "$(ls -A "$WS" 2>/dev/null)" ]; then
    stop "$WS 가 있는데 git 저장소가 아닙니다 — 옮기거나 다른 경로를 주세요."
else
    git clone -q --branch "$BRANCH" "$BUNDLE" "$WS"
    git -C "$WS" remote set-url origin "$ORIGIN"
    FRESH=1
fi
git -C "$WS" log --oneline -1 | sed 's/^/   /'

# ---- 4. 현장 값 되살리기 ----------------------------------------------------------------------------
step "4. 현장 값 되살리기(USB site_backup)"
PASSWORD_BLANK=0
if [ -z "$BACKUP" ]; then
    echo "   백업이 없습니다 — 건너뜁니다."
else
    for path in "${KEEP_LOCAL[@]}"; do
        src="$BACKUP/workspace/$path"
        [ -f "$src" ] || continue
        if [ "$FRESH" -eq 1 ]; then
            cp "$src" "$WS/$path" && echo "   $path ← 백업(현장 로봇 위치)"
        else
            echo "   $path — dusan_ws 가 원래 있어 그대로 둡니다(백업: $src)"
        fi
    done
    if [ -f "$BACKUP/settings.json" ]; then
        if [ -f "$SETTINGS" ]; then
            echo "   RCS 설정이 이미 있어 그대로 둡니다: $SETTINGS (백업: $BACKUP/settings.json)"
        else
            mkdir -p "$(dirname "$SETTINGS")"
            install -m 600 "$BACKUP/settings.json" "$SETTINGS"
            echo "   RCS 설정 ← 백업: $SETTINGS"
            if python3 - "$SETTINGS" <<'PY'
import json, sys
data = json.load(open(sys.argv[1], encoding="utf-8"))
sys.exit(0 if (data.get("connection") or {}).get("ERUT 비밀번호") else 1)
PY
            then :; else PASSWORD_BLANK=1; fi
        fi
    fi
fi

restore_network() {
    local tsv="$BACKUP/network.tsv"
    [ -f "$BACKUP/network.txt" ] && { echo "   예전 PC 의 네트워크:"; sed 's/^/      /' "$BACKUP/network.txt"; }
    [ -f "$tsv" ] || return 0
    local statics=() devs=() line name olddev method addr gw dns choice dev conn args
    mapfile -t statics < <(awk -F'\t' '$3 == "manual"' "$tsv")
    [ "${#statics[@]}" -gt 0 ] || { echo "   예전 PC 의 유선 랜은 자동(DHCP)이었습니다 — 설정할 것 없음."; return 0; }
    if ! command -v nmcli >/dev/null 2>&1; then
        warn "nmcli 가 없어 유선 랜 IP 를 넣지 못했습니다 — 위 「예전 PC 의 네트워크」대로 직접 넣으세요."
        return 0
    fi
    mapfile -t devs < <(nmcli -t -f DEVICE,TYPE device status 2>/dev/null | awk -F: '$2 == "ethernet" {print $1}')
    if [ "${#devs[@]}" -eq 0 ]; then
        warn "이 PC 에서 유선 랜 장치를 찾지 못했습니다 — 유선 랜 IP 는 직접 넣으세요."
        return 0
    fi
    if [ ! -t 0 ]; then
        echo "   (묻지 못하는 실행이라 유선 랜 IP 는 건너뜁니다 — 직접 넣으세요.)"
        return 0
    fi
    for line in "${statics[@]}"; do
        IFS=$'\t' read -r name olddev method addr gw dns <<< "$line"
        echo
        echo "   예전 PC 유선 랜 「$name」(${olddev:-?}): IP $addr · 게이트웨이 ${gw:-없음} · DNS ${dns:-없음}"
        local i=1
        for dev in "${devs[@]}"; do
            echo "      $i) $dev — $(nmcli -t -f GENERAL.STATE,GENERAL.CONNECTION device show "$dev" 2>/dev/null | cut -d: -f2 | paste -sd' ')"
            i=$((i + 1))
        done
        read -r -p "   이 IP 를 넣을 유선 랜 번호(그냥 Enter = 건너뛰기): " choice || choice=""
        [[ "$choice" =~ ^[0-9]+$ ]] && [ "$choice" -ge 1 ] && [ "$choice" -le "${#devs[@]}" ] || { echo "   건너뜀"; continue; }
        dev="${devs[$((choice - 1))]}"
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
if [ -n "$BACKUP" ]; then
    restore_network || warn "유선 랜 IP 를 넣다가 실패했습니다 — 직접 넣으세요."
fi

# ---- 5. 파이썬 환경 ---------------------------------------------------------------------------------
step "5. 파이썬 환경(.venv · RCS)"
PIP_OFFLINE=(--no-index --find-links "$OFFLINE/wheels" --disable-pip-version-check)
if [ ! -x "$WS/.venv/bin/python" ]; then
    python3 -m venv --system-site-packages "$WS/.venv"
fi
"$WS/.venv/bin/python" -m pip install -q "${PIP_OFFLINE[@]}" -r "$OFFLINE/requirements-site.txt"
# 격리 빌드는 쓰지 않는다 — 22.04 의 pip 22.0 이 격리 환경에 시스템(apt)의 옛 setuptools · packaging 을 끌어와
# 「build_editable hook 없음」으로 실패했다. 위에서 venv 에 깐 setuptools 79 · packaging 26 으로 빌드한다.
"$WS/.venv/bin/python" -m pip install -q "${PIP_OFFLINE[@]}" --no-build-isolation -e "$WS/operator-ui"
# 로봇 제어 노드는 ROS 가 시스템 python3 로 띄운다 — Modbus 라이브러리를 사용자 영역에도 깐다.
modbus="$(grep -i '^pymodbustcp' "$OFFLINE/requirements-site.txt" | head -n 1)"
python3 -m pip install -q --user "${PIP_OFFLINE[@]}" "$modbus"
echo "   .venv: $("$WS/.venv/bin/python" -m pip list --disable-pip-version-check 2>/dev/null | grep -ciE '^(pyqt6|paho-mqtt|psycopg|pymodbustcp|openpyxl|smr-operator-ui) ') 개 확인"

# ---- 6. ROS 빌드 ------------------------------------------------------------------------------------
step "6. ROS 패키지 빌드(colcon — 몇 분)"
if ( set +u; source /opt/ros/humble/setup.bash && cd "$WS" && colcon build --symlink-install ); then
    echo "   빌드 완료"
else
    warn "colcon 빌드가 실패했습니다 — 위 메시지를 확인하세요."
fi

# ---- 7. 바탕화면 아이콘 · MQTT Explorer · 터미널 환경 --------------------------------------------------
step "7. 바탕화면 아이콘 · MQTT Explorer · 터미널 환경"
if [ -f "$OFFLINE/mqtt-explorer.AppImage" ]; then
    install -m 755 "$OFFLINE/mqtt-explorer.AppImage" "$HOME/mqtt-explorer.AppImage"
    echo "   ~/mqtt-explorer.AppImage"
fi
launchers="$HERE/linux_launchers/install_launchers.sh"
[ -f "$launchers" ] || launchers="$WS/tools/linux_launchers/install_launchers.sh"
bash "$launchers" "$WS" || warn "바탕화면 아이콘을 만들지 못했습니다."
if ! grep -q '# >>> dusan_ws >>>' "$HOME/.bashrc" 2>/dev/null; then
    cat >> "$HOME/.bashrc" <<EOF

# >>> dusan_ws >>> (install_dusan_ws.sh — 터미널에서 ros2 명령을 바로 쓰게)
[ -f /opt/ros/humble/setup.bash ] && source /opt/ros/humble/setup.bash
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
# <<< dusan_ws <<<
EOF
    echo "   ~/.bashrc 에 ROS 환경 줄 넣음"
fi

# ---- 8. 확인 ----------------------------------------------------------------------------------------
step "8. 확인"
check() {
    local label="$1"; shift
    if "$@" >/dev/null 2>&1; then echo "   [확인] $label"; else warn "확인 실패: $label"; fi
}
ros_python() { ( set +u; source /opt/ros/humble/setup.bash && source "$WS/install/setup.bash" && "$@" ); }
check "ROS 2 Humble" test -f /opt/ros/humble/setup.bash
check "우리 ROS 패키지(로봇 · 차량 · AGV 노드)" ros_python bash -c \
    'for p in elite_robot_controller vehicle_interfaces vehicle_sim steer_agv_controller_py steer_agv_bringup steer_agv_marker; do ros2 pkg prefix "$p" >/dev/null || exit 1; done'
check "차량 서비스 형식(SetParms)" ros_python python3 -c 'from vehicle_interfaces.srv import SetParms'
check "로봇 제어 노드 파이썬(pyModbusTCP)" ros_python python3 -c 'import pyModbusTCP, rclpy'
check "AGV 노드 파이썬(PyQt5 · OpenCV)" python3 -c 'import PyQt5.QtWidgets, cv2, serial, yaml'
check "RCS 파이썬(.venv)" ros_python "$WS/.venv/bin/python" -c \
    'import smr_operator_ui, PyQt6.QtWidgets, paho.mqtt.client, psycopg, pyModbusTCP, openpyxl'
check "TPAC 포트 502(authbind)" test -O /etc/authbind/byport/502
check "바탕화면 아이콘" test -f "$HOME/.local/share/applications/dusan-rcs.desktop"

echo
echo "================================================================"
if [ "${#FAILED[@]}" -eq 0 ]; then
    echo " 설치가 끝났습니다."
else
    echo " 설치는 끝났지만 확인할 것이 ${#FAILED[@]} 개 있습니다:"
    printf '   - %s\n' "${FAILED[@]}"
fi
echo
echo " 남은 일:"
echo "   1) 로그아웃 후 다시 로그인(또는 다시 부팅) — 시리얼 · 카메라 권한이 적용됩니다."
if [ "$PASSWORD_BLANK" -eq 1 ]; then
    echo "   2) RCS → 연결 설정 → 「ERUT 비밀번호」를 넣고 저장(백업에는 비밀번호를 싣지 않습니다)."
elif [ -z "$BACKUP" ] || [ ! -f "$BACKUP/settings.json" ]; then
    echo "   2) RCS → 연결 설정: 협동로봇 IP · PLC 주소 · ERUT 주소·포트·장치 ID·계정·비밀번호 · ROS 도메인 ID 를 넣고 저장."
fi
echo "   3) 바탕화면 아이콘이 「실행 허용 안 됨」이면 길게 눌러 「실행 허용」(처음 한 번)."
echo "   4) 「RCS」 아이콘으로 켜서 로봇 · 차량 · ERUT 연결을 확인합니다."
echo " 기록: $LOG"
echo "================================================================"
