#!/usr/bin/env bash
# RCS — cd operator-ui && authbind --deep python3 -m smr_operator_ui
# 「RCS 3D」 아이콘(run_rcs_3d.sh)은 RCS_MODULE=smr_operator_ui_opengl 로 이 스크립트를 부른다.
# shellcheck source=common.sh
source "$(dirname "$(readlink -f "$0")")/common.sh"
trap hold_window EXIT
need_ws || exit 1
MODULE="${RCS_MODULE:-smr_operator_ui}"
ros_env
cd "$WS/operator-ui"
# 패키지는 src 레이아웃이다 — venv 에 개발 설치(pip install -e)가 없는 PC 에서도 가져오도록 src 를 앞에 넣는다
# (2026-12-10 장비 PC — 「No module named smr_operator_ui」).
export PYTHONPATH="$WS/operator-ui/src${PYTHONPATH:+:$PYTHONPATH}"
# 먼저 불러와 본다 — 안 되면 원인(마지막 줄) · 쓰는 파이썬 · 불러온 RCS 위치 · dusan_ws 판을 보여 주고 파일로도 남긴다
# (2026-12-10 장비 PC 임포트 오류 — 화면만으로는 원인을 알 수 없었다).
ERR_LOG="$HOME/.ros/log/rcs_start_error.log"
mkdir -p "$(dirname "$ERR_LOG")"
if ! python3 -c "import $MODULE.app" > "$ERR_LOG" 2>&1; then
    {
        echo "--- 진단"
        echo "python : $(command -v python3) ($(python3 -V 2>&1)) VIRTUAL_ENV=${VIRTUAL_ENV:-없음}"
        echo "RCS    : $(python3 -c 'import importlib.util as u; s = u.find_spec("'"$MODULE"'"); print(s.origin if s else "못 찾음")' 2>&1)"
        echo "PYTHONPATH=$PYTHONPATH"
        echo "dusan_ws: $(git -C "$WS" log --oneline -1 2>&1)"
        echo "바뀐 파일:"; git -C "$WS" status --short -- operator-ui 2>&1 | head -20
    } >> "$ERR_LOG"
    echo "[중단] RCS 를 불러오지 못했습니다. 원인은 아래 Error 줄입니다 (전체: $ERR_LOG):"
    grep -E "Error|error:" "$ERR_LOG" | tail -n 3
    sed -n '/^--- 진단/,$p' "$ERR_LOG"
    exit 1
fi
# 「RCS」 와 「RCS 3D」 가 같이 켜지면 같은 장비에 명령이 두 번 나간다 — 하나라도 켜져 있으면 켜지 않는다.
if pgrep -f -- "-m smr_operator_ui(_opengl)?( |$)" >/dev/null; then
    echo "[중단] RCS 가 이미 켜져 있습니다. 「RCS」 와 「RCS 3D」 는 하나만 켤 수 있습니다."
    echo "       켜져 있는 RCS 창을 닫고 다시 켜세요. 창을 닫았는데도 이 말이 나오면 PC 를 다시 시작하세요."
    exit 1
fi
echo "== RCS 실행 ($WS/operator-ui · $MODULE)"
# 켜는 중 · 도는 중에 죽은 까닭도 파일로 남긴다(2026-12-14 장비 PC 「코드 1」 — 불러오기는 됐는데 창을 만들다 죽었다).
# 오류 출력(stderr)은 화면에도 그대로 나온다. 지난번 것은 .1 로 하나만 남긴다.
RUN_LOG="$HOME/.ros/log/rcs_run_error.log"
[ -f "$RUN_LOG" ] && mv -f "$RUN_LOG" "$RUN_LOG.1"
# 포트 502(TPAC 외부 제공 서버)는 authbind 로만 열 수 있다 — 없으면 그냥 켜고 알린다.
rc=0
if command -v authbind >/dev/null 2>&1 && [ -x /etc/authbind/byport/502 ]; then
    authbind --deep python3 -m "$MODULE" 2> >(tee "$RUN_LOG" >&2) || rc=$?
else
    echo "[경고] authbind 가 준비되지 않아 TPAC 서버(포트 502)를 열 수 없습니다 — docs/rcs_update_guide.md 「처음 한 번」"
    python3 -m "$MODULE" 2> >(tee "$RUN_LOG" >&2) || rc=$?
fi
if [ "$rc" -ne 0 ]; then
    sleep 0.3                                   # tee 가 마저 쓰도록
    echo "[중단] RCS 가 코드 $rc 로 끝났습니다. 원인은 아래 줄입니다 (전체: $RUN_LOG):"
    grep -E "Error|error:|Traceback" "$RUN_LOG" | tail -n 3
    echo "dusan_ws: $(git -C "$WS" log --oneline -1 2>&1)" >> "$RUN_LOG"
fi
exit "$rc"
