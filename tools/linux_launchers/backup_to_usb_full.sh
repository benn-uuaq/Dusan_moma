#!/usr/bin/env bash
# 현장 값 백업 + 운영 기록 · 최근 로그(USB) — backup_to_usb.sh 에 운영 기록과 최근 7일 로그까지 담는다(크다).
exec bash "$(dirname "$(readlink -f "$0")")/backup_to_usb.sh" --data --logs "$@"
