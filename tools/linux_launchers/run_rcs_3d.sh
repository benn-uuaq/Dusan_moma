#!/usr/bin/env bash
# RCS 3D — run_rcs.sh 와 같고 메인 화면 그림만 3D 다(smr_operator_ui_opengl). 설정 · 장비 연결은 「RCS」 와 같은 것을 쓴다.
RCS_MODULE=smr_operator_ui_opengl exec bash "$(dirname "$(readlink -f "$0")")/run_rcs.sh"
