#!/usr/bin/env bash
# 새 리눅스 PC 설치용 오프라인 꾸러미(dusan_ws_offline)를 만든다 — 인터넷 되는 Ubuntu 22.04 노트북에서.
#
#   bash tools/site_install/build_offline_packages.sh <출력 폴더>
#   예) bash tools/site_install/build_offline_packages.sh /mnt/c/Users/<사용자>/Desktop/dusan_ws_offline
#
# 만드는 것(<출력 폴더>/):
#   debs/                    Ubuntu 22.04 · ROS 2 Humble deb 과 apt 목록(Packages.gz · Release)
#                            — apt-packages.txt 를 빈 PC 기준 의존성까지 전부 + 데스크톱 최신판(apt-desktop-candidates.txt)
#   wheels/                  requirements-site.txt 휠(RCS 편집 설치용 setuptools · packaging · wheel 포함)
#   mqtt-explorer.AppImage   노트북의 ~/mqtt-explorer.AppImage (있으면)
#   apt-packages.txt · requirements-site.txt   설치 목록(install_dusan_ws.sh 가 여기서 읽는다)
#   dusan_offline.txt        만든 날 · 개수 · 크기
#
# 패키지 목록이 바뀔 때만 다시 만든다(코드 업데이트마다 만들 필요 없음 — 코드는 dusan_ws.bundle 로 간다).
# 이 PC 의 apt 상태는 건드리지 않는다(sudo 불필요). 내려받은 deb 은 ~/.cache/dusan_offline 에 두고 다시 쓴다.
set -euo pipefail

HERE="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
OUT_ARG="${1:-}"
if [ -z "$OUT_ARG" ]; then
    echo "사용법: bash $0 <출력 폴더>"
    exit 1
fi
CACHE="${XDG_CACHE_HOME:-$HOME/.cache}/dusan_offline"
APPIMAGE="${MQTT_EXPLORER_APPIMAGE:-$HOME/mqtt-explorer.AppImage}"

# shellcheck disable=SC1091
. /etc/os-release
if [ "${VERSION_ID:-}" != "22.04" ] || [ "$(dpkg --print-architecture)" != "amd64" ] \
        || ! python3 -c 'import sys; sys.exit(sys.version_info[:2] != (3, 10))'; then
    echo "[중단] Ubuntu 22.04 · amd64 · python 3.10 에서 만드세요(설치할 PC 와 같아야 합니다)."
    exit 1
fi

mkdir -p "$OUT_ARG"
OUT="$(cd "$OUT_ARG" && pwd)"
case "$OUT" in
    / | "$HOME" | "$HOME"/ | "$(dirname "$HERE")"* )
        echo "[중단] 출력 폴더로 쓸 수 없습니다: $OUT"; exit 1 ;;
esac
if [ -n "$(ls -A "$OUT")" ] && [ ! -f "$OUT/dusan_offline.txt" ]; then
    echo "[중단] $OUT 에 다른 파일이 있습니다 — 빈 폴더나 예전 꾸러미(dusan_offline.txt 가 있는) 폴더를 주세요."
    exit 1
fi

# 목록 파일 → 패키지 이름들(# 뒤 설명 · 빈 줄 뺌)
names() { sed -e 's/#.*//' "$1" | tr -s ' \t' '\n' | sed '/^$/d'; }
mapfile -t PKGS < <(names "$HERE/apt-packages.txt")
mapfile -t CANDIDATES < <(names "$HERE/apt-desktop-candidates.txt")

# ---- apt: 이 PC 와 따로 쓰는 목록 · 빈 상태(아무것도 안 깔린 PC 처럼 — 의존성을 전부 받는다) ----------
mkdir -p "$CACHE"/lists/partial "$CACHE"/archives/partial "$CACHE"/etc/sources.list.d "$CACHE"/etc/preferences.d
: > "$CACHE/status"
ROS_KEY=/usr/share/keyrings/ros-archive-keyring.gpg
if [ ! -f "$ROS_KEY" ]; then
    ROS_KEY="$CACHE/ros-archive-keyring.gpg"
    [ -f "$ROS_KEY" ] || curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o "$ROS_KEY"
fi
cat > "$CACHE/etc/sources.list" <<EOF
deb http://archive.ubuntu.com/ubuntu/ jammy main restricted universe multiverse
deb http://archive.ubuntu.com/ubuntu/ jammy-updates main restricted universe multiverse
deb http://security.ubuntu.com/ubuntu/ jammy-security main restricted universe multiverse
deb [arch=amd64 signed-by=$ROS_KEY] http://packages.ros.org/ros2/ubuntu jammy main
EOF
cat > "$CACHE/apt.conf" <<EOF
Dir::State::Lists "$CACHE/lists";
Dir::State::status "$CACHE/status";
Dir::Cache "$CACHE";
Dir::Cache::archives "$CACHE/archives";
Dir::Etc::SourceList "$CACHE/etc/sources.list";
Dir::Etc::SourceParts "$CACHE/etc/sources.list.d";
Dir::Etc::Preferences "$CACHE/etc/preferences";
Dir::Etc::PreferencesParts "$CACHE/etc/preferences.d";
Debug::NoLocking "true";
APT::Architecture "amd64";
APT::Architectures { "amd64"; };
EOF
export APT_CONFIG="$CACHE/apt.conf"

echo "== apt 목록 받기 (Ubuntu 22.04 · ROS 2 Humble)"
apt-get update -qq

# 설치 목록은 설치 때와 같게 추천 패키지 없이, 데스크톱 후보는 추천까지(실제 PC 에 깔려 있는 것들).
# --print-uris 는 이미 받아 둔 deb 를 빼고 알려 준다 — 빈 캐시 폴더를 보게 해 늘 전부 알려 받는다(다시 만들 때 0 개였다).
mkdir -p "$CACHE/no-archives/partial"
uris() {
    apt-get install -y --print-uris -o Dir::Cache::archives="$CACHE/no-archives/" "$@" \
        | sed -n "s/^'\([^']*\)' \([^ ]*\) \([0-9]*\) .*/\2 \3/p"
}
{ uris --no-install-recommends "${PKGS[@]}"; uris "${CANDIDATES[@]}"; } | sort -u > "$CACHE/wanted.txt"
total_mb="$(awk '{s+=$2} END{printf "%.0f", s/1e6}' "$CACHE/wanted.txt")"
echo "== deb $(wc -l < "$CACHE/wanted.txt") 개 · ${total_mb} MB 받기(받아 둔 것은 건너뜀)"
apt-get install -y -qq --download-only --no-install-recommends "${PKGS[@]}"
apt-get install -y -qq --download-only "${CANDIDATES[@]}"

# ---- 꾸러미 만들기(먼저 캐시 안에서 — 다 되면 출력 폴더로 복사) ---------------------------------------
STAGE="$CACHE/stage"
rm -rf "$STAGE"
mkdir -p "$STAGE/debs" "$STAGE/wheels"
missing=0
while read -r file _size; do
    if [ -f "$CACHE/archives/$file" ]; then
        ln "$CACHE/archives/$file" "$STAGE/debs/$file" 2>/dev/null || cp "$CACHE/archives/$file" "$STAGE/debs/$file"
    else
        echo "   [없음] $file"; missing=$((missing + 1))
    fi
done < "$CACHE/wanted.txt"
if [ "$missing" -gt 0 ]; then
    echo "[중단] deb $missing 개를 받지 못했습니다."
    exit 1
fi
echo "== apt 목록 만들기(Packages.gz · Release)"
( cd "$STAGE/debs" && apt-ftparchive packages . > Packages && gzip -9kf Packages \
    && apt-ftparchive -o APT::FTPArchive::Release::Origin=dusan_offline release . > Release )

# 만든 목록만으로 빈 PC 에 다 깔리는지 apt 로 미리 풀어 본다(실제로 깔지는 않는다).
CHECK="$CACHE/check"
rm -rf "$CHECK"
mkdir -p "$CHECK/lists/partial" "$CHECK/archives/partial" "$CHECK/parts"
: > "$CHECK/status"
: > "$CHECK/apt.conf"
echo "deb [trusted=yes] file:$STAGE/debs ./" > "$CHECK/sources.list"
check_apt() {
    APT_CONFIG="$CHECK/apt.conf" apt-get -q -o Dir::State::Lists="$CHECK/lists" -o Dir::State::status="$CHECK/status" \
        -o Dir::Cache="$CHECK" -o Dir::Cache::archives="$CHECK/archives" -o Dir::Etc::SourceList="$CHECK/sources.list" \
        -o Dir::Etc::SourceParts="$CHECK/parts" -o Debug::NoLocking=true -o APT::Sandbox::User="$(id -un)" "$@"
}
check_apt update >/dev/null
if ! check_apt -s install --no-install-recommends "${PKGS[@]}" > "$CHECK/simulate.txt"; then
    tail -20 "$CHECK/simulate.txt"
    echo "[중단] 꾸러미만으로는 설치가 풀리지 않습니다."
    exit 1
fi
echo "   빈 PC 기준 설치 확인: $(grep -c '^Inst ' "$CHECK/simulate.txt") 개 패키지"

echo "== 파이썬 휠 받기"
python3 -m pip download -q --only-binary=:all: -d "$STAGE/wheels" -r "$HERE/requirements-site.txt"
cp "$HERE/apt-packages.txt" "$HERE/requirements-site.txt" "$STAGE/"
if [ -f "$APPIMAGE" ]; then
    cp "$APPIMAGE" "$STAGE/mqtt-explorer.AppImage"
else
    echo "   [참고] $APPIMAGE 가 없어 MQTT Explorer 는 싣지 않습니다."
fi
{
    echo "dusan_ws 새 PC 설치 꾸러미 — install_dusan_ws.sh 가 읽는다"
    echo "만든 날: $(date '+%F %T') · 만든 PC: Ubuntu $VERSION_ID $(dpkg --print-architecture)"
    echo "deb: $(find "$STAGE/debs" -name '*.deb' | wc -l) 개 · 휠: $(find "$STAGE/wheels" -name '*.whl' | wc -l) 개"
    echo "크기: $(du -sh "$STAGE" | cut -f1)"
    # 설치 목록 3개(이 꾸러미 내용을 정하는 파일)를 마지막으로 바꾼 커밋 — 다른 스크립트만 바뀐 커밋은 세지 않는다.
    lists="$(git -C "$HERE" log -1 --format='%h %cs' -- apt-packages.txt apt-desktop-candidates.txt requirements-site.txt 2>/dev/null || true)"
    if [ -n "$(git -C "$HERE" status --short -- apt-packages.txt apt-desktop-candidates.txt requirements-site.txt 2>/dev/null)" ]; then
        lists="${lists:+$lists 이후 }고친 목록(커밋 전)"
    fi
    echo "설치 목록 커밋: ${lists:-커밋 전}"
} > "$STAGE/dusan_offline.txt"

# ---- 출력 폴더로 ---------------------------------------------------------------------------------------
echo "== $OUT 로 복사"
for part in debs wheels; do
    if [ -d "$OUT/$part" ]; then
        rm -rf "${OUT:?}/$part"
    fi
done
rm -f "$OUT/mqtt-explorer.AppImage"
cp -r "$STAGE/debs" "$STAGE/wheels" "$OUT/"
cp "$STAGE"/*.txt "$OUT/"
[ -f "$STAGE/mqtt-explorer.AppImage" ] && cp "$STAGE/mqtt-explorer.AppImage" "$OUT/"
rm -rf "$STAGE" "$CHECK"
echo
cat "$OUT/dusan_offline.txt"
echo "완료 — 이 폴더를 USB 맨 위에 dusan_ws_update 폴더와 나란히 두세요."
