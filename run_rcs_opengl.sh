#!/usr/bin/env bash
# RCS 3D 시험판 — 메인 화면 그림이 OpenGL 이다(operator-ui/src/smr_operator_ui_opengl/README.md).
#
#   ./run_rcs_opengl.sh --demo    장비 없이 시연
#   ./run_rcs_opengl.sh           실제 장비 · ERUT 에 붙는다(원본 RCS 를 먼저 끈다)

cd "$(dirname "$(readlink -f "$0")")" || exit 1

demo=0
for arg in "$@"; do [ "$arg" = "--demo" ] && demo=1; done

if [ "$demo" = 0 ] && pgrep -f -- "-m smr_operator_ui(_opengl)?( |$)" >/dev/null; then
    echo "[중단] RCS 가 이미 켜져 있습니다. 둘이 같이 뜨면 장비에 명령이 두 번 나갑니다 — 먼저 끄세요."
    exit 1
fi

if [ -f /opt/ros/humble/setup.bash ]; then
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash
fi
if [ -f install/setup.bash ]; then
    # shellcheck disable=SC1091
    source install/setup.bash
fi
if [ -f .venv/bin/activate ]; then
    # shellcheck disable=SC1091
    source .venv/bin/activate
fi
export PYTHONPATH="$PWD/operator-ui/src${PYTHONPATH:+:$PYTHONPATH}"

if [ "$demo" = 0 ] && command -v authbind >/dev/null 2>&1 && [ -x /etc/authbind/byport/502 ]; then
    exec authbind --deep python3 -m smr_operator_ui_opengl "$@"
fi
exec python3 -m smr_operator_ui_opengl "$@"
