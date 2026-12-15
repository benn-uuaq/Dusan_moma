#!/usr/bin/env bash
# USB 로 옮긴 dusan_ws.bundle 로 리눅스 PC 의 dusan_ws 를 최신으로 맞춘다(인터넷 없이).
#
#   bash /media/$USER/<USB이름>/dusan_ws_update/update_dusan_ws.sh          # ~/dusan_ws
#   bash .../update_dusan_ws.sh /다른/경로/dusan_ws                          # 경로 지정
#
# **언제나 USB 번들(노트북) 판으로 맞춘다**(2026-12-01). 빨리 감기(fast-forward)가 되면 그렇게 하고,
# 안 되면(이 PC 에만 있는 커밋 · 업데이트가 바꿀 파일을 이 PC 에서 고침) 강제로 맞춘다:
#   · 이 PC 에만 있던 커밋은 브랜치 backup/local-<시각> 으로 남긴다(지우지 않는다)
#   · 이 PC 에서 고친 파일은 ~/dusan_ws_update_backup/<시각>/ 에 복사해 둔다
#   · 현장 값 파일(KEEP_LOCAL — RCS 가 실제 로봇 위치를 저장한 reference_poses.json)은 맞춘 뒤 이 PC 값으로 되돌린다
# 그 밖에 이 PC 에서 고친 파일은 노트북 판으로 바뀐다(백업에서 되살릴 수 있다).
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
BUNDLE="$HERE/dusan_ws.bundle"
WS="${1:-$HOME/dusan_ws}"
BRANCH="feature/ros2-workspace-setup"
#: 강제로 맞춰도 이 PC 값을 지키는 현장 파일.
KEEP_LOCAL=("robot_task/config/reference_poses.json")
STAMP="$(date +%Y%m%d_%H%M%S)"

if [ ! -d "$WS/.git" ]; then
  echo "[중단] $WS 는 git 저장소가 아닙니다. 경로를 인자로 주세요: bash $0 /경로/dusan_ws"
  exit 1
fi
cd "$WS"
WS="$PWD"   # 상대 경로로 받아도 아래(백업 · 아이콘)는 절대 경로로

echo "== 번들 확인"
git bundle verify "$BUNDLE" >/dev/null
echo "   $BUNDLE OK"

CHANGED="$(git diff --name-only HEAD)"
if [ -n "$CHANGED" ]; then
  BACKUP="$HOME/dusan_ws_update_backup/$STAMP"
  echo "== 이 PC 에서 고친 파일 — 먼저 백업해 둔다: $BACKUP"
  while IFS= read -r path; do
    [ -f "$path" ] || continue
    mkdir -p "$BACKUP/$(dirname "$path")"
    cp -p "$path" "$BACKUP/$path"
    echo "   $path"
  done <<< "$CHANGED"
fi

echo "== 번들에서 가져오기"
git fetch "$BUNDLE" "$BRANCH:refs/remotes/usb/$BRANCH"

OLD_HEAD="$(git rev-parse HEAD)"
CURRENT="$(git rev-parse --abbrev-ref HEAD)"
echo "== 지금 브랜치 $CURRENT 를 최신($(git rev-parse --short "usb/$BRANCH"))으로"
if ! git merge --ff-only "usb/$BRANCH"; then
  echo
  echo "== 빨리 감기가 안 됩니다(이 PC 에만 있는 커밋, 또는 업데이트가 바꿀 파일을 이 PC 에서 고침)."
  echo "   노트북 판으로 강제로 맞춥니다 — 지우기 전에 남겨 둡니다."
  LOCAL_ONLY="$(git rev-list --count "usb/$BRANCH..HEAD")"
  if [ "$LOCAL_ONLY" -gt 0 ]; then
    git branch "backup/local-$STAMP" HEAD
    echo "   이 PC 에만 있던 커밋 $LOCAL_ONLY 개 → 브랜치 backup/local-$STAMP"
    git log --oneline "usb/$BRANCH..HEAD" | sed 's/^/     /'
  fi
  # 현장 값 파일은 맞추기 전 이 PC 값을 잡아 둔다.
  KEEP_DIR="$(mktemp -d)"
  for path in "${KEEP_LOCAL[@]}"; do
    if [ -f "$path" ]; then
      mkdir -p "$KEEP_DIR/$(dirname "$path")"
      cp -p "$path" "$KEEP_DIR/$path"
    fi
  done
  git reset --hard "usb/$BRANCH"
  for path in "${KEEP_LOCAL[@]}"; do
    if [ -f "$KEEP_DIR/$path" ]; then
      mkdir -p "$(dirname "$path")"
      cp -p "$KEEP_DIR/$path" "$path"
      echo "   현장 값 유지: $path"
    fi
  done
  rm -rf "$KEEP_DIR"
  if [ -n "$CHANGED" ]; then
    echo "   이 PC 에서 고쳤던 파일 백업: $BACKUP"
  fi
fi

echo
git log --oneline -1
if [ -n "$(git status --short --untracked-files=no)" ]; then
  echo "노트북 판과 다른 파일(이 PC 값으로 둔 것):"
  git status --short --untracked-files=no
fi

# ---- 현장 값을 USB 에 백업 — 이 PC 가 고장 나면 install_dusan_ws.sh 가 새 PC 에 되살린다(2026-12-11) ----
# 백업 코드는 site_values.sh 한 곳에 있다(2026-12-15 — 바탕화면 「현장 값 백업(USB)」 아이콘 · 설치 스크립트와 같이 쓴다).
# USB 의 dusan_ws_update/ 에 같이 두거나, 없으면 이 PC 의 dusan_ws(tools/site_install/)에 있는 것을 쓴다.
# site_backup/<시각>_<PC 이름>/ 에 로봇 위치(KEEP_LOCAL) · RCS 설정(ERUT 비밀번호는 빼고) · 유선 랜 IP · dusan_ws 판. 최근 10개만 남긴다.
SV_KEEP_LOCAL=("${KEEP_LOCAL[@]}")
backup_site_values() {
  local lib=""
  for candidate in "$HERE/site_values.sh" "$PWD/tools/site_install/site_values.sh"; do
    [ -f "$candidate" ] && lib="$candidate" && break
  done
  if [ -z "$lib" ]; then
    echo "[경고] site_values.sh 를 찾지 못했습니다(USB 의 dusan_ws_update/ 에도, $WS/tools/site_install/ 에도 없음)."
    return 1
  fi
  # shellcheck disable=SC1090
  . "$lib"
  # 지금 폴더 = dusan_ws(위에서 cd 했다 — 인자가 상대 경로여도 맞게 $PWD 를 넘긴다)
  STAMP="$STAMP" sv_backup "$HERE" "$PWD" || return 1
  echo "== 현장 값 USB 백업: $SV_LAST_BACKUP"
}
backup_site_values || echo "[경고] 현장 값을 USB 에 백업하지 못했습니다(USB 가 읽기 전용?) — 업데이트는 계속합니다."

# ---- ROS 패키지(src/)가 바뀌었으면 빌드 ----------------------------------------
if git diff --quiet "$OLD_HEAD" HEAD -- src; then
  echo "== ROS 패키지(src/) 변경 없음 — 빌드는 건너뜁니다."
elif [ ! -f /opt/ros/humble/setup.bash ]; then
  echo "[경고] /opt/ros/humble 이 없어 빌드하지 못했습니다."
else
  # 패키지 소스 자리가 바뀌면(2026-12-11 src/steer_agv · src/vehicle_interfaces → src/agv_controller/) 예전
  # 빌드 캐시가 옛 경로를 붙들어 빌드가 실패한다 — 소스가 없어진 패키지의 build/ · install/ 만 지운다(다시 만든다).
  for dir in build/*/; do
    [ -d "$dir" ] || continue
    pkg="$(basename "$dir")"
    src=""
    if [ -f "$dir/CMakeCache.txt" ]; then
      src="$(sed -n "s/^${pkg}_SOURCE_DIR:STATIC=//p" "$dir/CMakeCache.txt" | head -n1)"
    elif [ -L "$dir/package.xml" ]; then
      src="$(dirname "$(readlink "$dir/package.xml")")"
    fi
    if [ -n "$src" ] && [ ! -f "$src/package.xml" ]; then
      echo "   소스 자리가 바뀐 패키지 — 예전 빌드를 지웁니다: $pkg ($src)"
      rm -rf "build/$pkg" "install/$pkg"
    fi
  done
  echo "== ROS 패키지가 바뀌어 빌드합니다: colcon build --symlink-install"
  # ROS setup 스크립트는 정의 안 된 변수를 읽어 set -u 와 안 맞는다 — 하위 셸에서 끈다.
  if ( set +u; source /opt/ros/humble/setup.bash && colcon build --symlink-install ); then
    echo "== 빌드 완료"
  else
    echo "[경고] 빌드가 실패했습니다 — 위 메시지를 확인하세요(업데이트 자체는 끝났습니다)."
  fi
fi

# ---- 바탕화면 아이콘(두 번 터치로 실행) 새로 깔기 --------------------------------
if [ -f "$HERE/linux_launchers/install_launchers.sh" ]; then
  bash "$HERE/linux_launchers/install_launchers.sh" "$WS" || echo "[경고] 아이콘을 만들지 못했습니다."
fi
echo
echo "완료."
