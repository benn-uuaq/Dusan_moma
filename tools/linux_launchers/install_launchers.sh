#!/usr/bin/env bash
# 바탕화면 아이콘(두 번 터치로 실행)을 만든다 — 터치만 되는 리눅스 PC 용.
#
#   bash install_launchers.sh [dusan_ws 경로]      # 기본 ~/dusan_ws
#
# 이 폴더의 스크립트를 ~/.local/share/dusan_launchers 로 복사하고, 바탕화면과 프로그램
# 목록(~/.local/share/applications)에 .desktop 아이콘을 둔다. 다시 돌려도 된다(덮어쓴다).
set -euo pipefail

SRC="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
WS="$(readlink -f "${1:-$HOME/dusan_ws}")"
DEST="$HOME/.local/share/dusan_launchers"
APPS="$HOME/.local/share/applications"
DESKTOP="$(xdg-user-dir DESKTOP 2>/dev/null || true)"
if [ -z "$DESKTOP" ] || [ "$DESKTOP" = "$HOME" ] || [ ! -d "$DESKTOP" ]; then
    for d in "$HOME/바탕화면" "$HOME/Desktop"; do
        [ -d "$d" ] && DESKTOP="$d" && break
    done
fi

mkdir -p "$DEST" "$APPS"
cp "$SRC"/common.sh "$SRC"/run_*.sh "$SRC"/update_from_usb.sh "$SRC"/backup_to_usb*.sh "$SRC"/restore_from_usb.sh "$DEST"/
chmod +x "$DEST"/*.sh
echo "$WS" > "$DEST/ws_path"

# (파일 이름, 아이콘 이름, 터미널 창, 스크립트, 아이콘)
make_entry() {
    local file="$1" name="$2" terminal="$3" script="$4" icon="$5" comment="$6"
    local exec_line="bash -i \"$DEST/$script\""
    [ "$terminal" = "false" ] && exec_line="bash \"$DEST/$script\""
    cat > "$APPS/$file" <<DESKTOP_ENTRY
[Desktop Entry]
Type=Application
Version=1.0
Name=$name
Comment=$comment
Exec=$exec_line
Icon=$icon
Terminal=$terminal
Categories=Utility;
StartupNotify=true
DESKTOP_ENTRY
    chmod +x "$APPS/$file"
    if [ -n "$DESKTOP" ] && [ -d "$DESKTOP" ]; then
        cp "$APPS/$file" "$DESKTOP/$file"
        chmod +x "$DESKTOP/$file"
        # 우분투 바탕화면은 「실행 허용」된(trusted) 아이콘만 두 번 터치로 실행한다.
        gio set "$DESKTOP/$file" metadata::trusted true 2>/dev/null || true
    fi
    echo "   $name"
}

echo "== 아이콘 만들기 (dusan_ws: $WS)"
make_entry dusan-rcs.desktop "RCS" true run_rcs.sh \
    preferences-system "RCS 실행 — cd operator-ui && authbind --deep python3 -m smr_operator_ui"
make_entry dusan-rcs-3d.desktop "RCS 3D" true run_rcs_3d.sh \
    applications-graphics "RCS 3D 화면 — 메인 화면 그림만 3D 이고 나머지는 「RCS」 와 같다. 둘 중 하나만 켠다"
make_entry dusan-agv-test-plc.desktop "AGV 테스트 PLC" true run_agv_test_plc.sh \
    applications-engineering "AGV 담당 실행 명령으로 AGV 제어 노드 + 조작 패널(PC ↔ PLC 주고받기) — RCS 는 연결권을 넘기고 그 노드와 주고받는다"
make_entry dusan-update-usb.desktop "dusan_ws 업데이트(USB)" true update_from_usb.sh \
    system-software-update "USB 의 dusan_ws_update 로 최신으로 맞춘다"
make_entry dusan-backup-usb.desktop "현장 값 백업(USB)" true backup_to_usb.sh \
    media-floppy "꽂힌 USB 의 dusan_ws_update/site_backup 에 로봇 위치 · RCS 설정(ERUT 비밀번호 빼고) · 유선 랜 IP · dusan_ws 판을 쌓는다"
make_entry dusan-backup-usb-full.desktop "현장 값 백업 + 운영 기록(USB)" true backup_to_usb_full.sh \
    drive-removable-media "위 백업에 운영 기록(데이터 저장 위치)과 최근 7일 로그를 더해 담는다 — 크다"
make_entry dusan-restore-usb.desktop "USB 복구" true restore_from_usb.sh \
    document-revert "USB 백업과 이 PC 의 dusan_ws 판으로 사라진 코드 파일 · 설정 · 로봇 위치 · 운영 기록 · 빌드를 되살린다(있는 것은 덮어쓰지 않는다)"
# 현장 PC 에서 뺀 아이콘(2026-12-15) — 예전에 깔린 것을 이름을 하나씩 적어 지운다(와일드카드 · 빈 변수 없음).
# 실행 스크립트(run_agv_sim.sh 등)는 노트북 · 개발용으로 저장소에 남아 있다.
for old in dusan-agv-sim.desktop dusan-erut-sim.desktop dusan-tpac-encoder-sim.desktop \
           dusan-mqtt-explorer.desktop dusan-vehicle-monitor.desktop; do
    rm -f "$APPS/$old"
    if [ -n "$DESKTOP" ] && [ -d "$DESKTOP" ]; then
        rm -f "$DESKTOP/$old"
    fi
done
update-desktop-database "$APPS" >/dev/null 2>&1 || true
if [ -n "$DESKTOP" ]; then
    echo "   → 바탕화면: $DESKTOP"
fi
echo "아이콘이 「실행 허용 안 됨」으로 보이면 아이콘을 길게 눌러 「실행 허용」을 고르세요(처음 한 번)."
