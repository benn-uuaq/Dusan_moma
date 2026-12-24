# 현장 PC 설치 · 백업 · 되살리기 (tools/site_install)

인터넷이 없는 현장 리눅스 PC(Ubuntu 22.04)를 USB 하나로 설치 · 업데이트 · 백업 · 되살리는 도구 모음이다(2026-12-15).
사용자용 절차는 `docs/RCS_User_Manual/복구절차서/RCS_복구_절차서.md`, 업데이트 요약은 `docs/rcs_update_guide.md`.

## USB 맨 위 구성

```
<USB>/
  두산 설치.desktop                새 PC 설치 시작 — 바탕화면에 복사 → 「실행 허용」 → 두 번 터치   ← 이 폴더가 원본
  dusan_ws_update/                 코드 업데이트 · 현장 값 백업 폴더(노트북에서 만들어 USB 로 옮긴다)
    dusan_ws.bundle                dusan_ws 코드(git bundle)               ← 노트북에서 매번 새로 만든다
    update_dusan_ws.sh             번들로 dusan_ws 를 맞추고 현장 값을 백업          ← 이 폴더가 원본
    install_dusan_ws.sh            새 PC 에 처음부터 설치                          ← 이 폴더가 원본
    site_values.sh                 백업 · 되살리기 공용 함수(위 스크립트들이 source)    ← 이 폴더가 원본
    restore_site_values.sh         USB 복구(사라진 것만 되살리기)                    ← 이 폴더가 원본
    linux_launchers/               바탕화면 아이콘 스크립트(tools/linux_launchers 복사본)
    site_backup/                   현장 값 백업(현장에서 쌓인다 — 노트북에서 지우거나 덮어쓰지 말 것)
      <YYYYmmdd_HHMMSS>_<PC 이름>/
  dusan_ws_offline/                설치 꾸러미(1.6 GB) — 패키지 목록이 바뀔 때만 다시 만든다
    debs/ wheels/ mqtt-explorer.AppImage apt-packages.txt requirements-site.txt dusan_offline.txt
```

## 파일 역할

| 파일 | 역할 |
|---|---|
| `install_dusan_ws.sh` | 새 PC 설치: apt(USB 로컬 저장소) → 장치 권한 · authbind 502 · mosquitto → 번들로 dusan_ws → 현장 값 되살리기(묻지 않고 가장 최근 백업 · 고정 IP 는 같은 이름 또는 하나뿐인 유선 랜에. 다른 백업은 `DUSAN_BACKUP=<폴더 이름>`) → `.venv` → colcon 빌드 → 아이콘 → 확인. 다시 돌려도 된다. 기록 `~/dusan_install_<시각>.log` |
| `두산 설치.desktop` | 터미널 없이 설치를 시작하는 파일. 꽂힌 USB 에서 `dusan_ws_update/install_dusan_ws.sh` 를 찾아 터미널 창에서 돌린다. 명령 부분만 가짜 USB 폴더로 시험했다 — 실제 바탕화면의 「실행 허용」 · 두 번 터치는 현장 PC(Ubuntu 22.04)에서 확인해야 한다. |
| `sudo_password.txt`(USB 에만) | 첫 줄에 로그인 비밀번호를 적어 `dusan_ws_update/` 에 두면 설치할 때 자동 입력한다. 저장소에는 넣지 않는다. USB 를 가진 사람은 읽을 수 있다. |
| `update_dusan_ws.sh` | 번들로 dusan_ws 를 최신으로 맞춘다. 이 PC 에서 고친 파일은 `~/dusan_ws_update_backup/<시각>/`, 이 PC 에만 있는 커밋은 `backup/local-<시각>` 브랜치로 남기고, 맞춘 뒤 현장 값을 USB 에 백업하고(`site_values.sh` 의 `sv_backup`), 빌드 · 아이콘 설치까지 한다. |
| `site_values.sh` | 백업 · 되살리기 함수(`sv_backup` `sv_pick_backup` `sv_restore_settings` `sv_restore_files` `sv_restore_network` `sv_choose_usb`). 코드가 한 곳이라 USB 판과 저장소 판이 갈리지 않는다. |
| `restore_site_values.sh` | **USB 복구** — 지금 판에서 사라진 것만 되살린다(있는 것은 덮어쓰지 않음): ① 지워진 코드 파일(git 판 그대로, 이 PC 에서 고친 파일은 그대로) ② 설정 · 로봇 위치(없거나 깨졌을 때) ③ 운영 기록(없는 파일만) ④ 랜 IP 확인 ⑤ ROS 빌드 · `.venv`(설치 USB 의 휠로) · 아이콘. 옵션: `--list` `--backup <이름>` `--settings` `--access` `--poses` `--network` `--no-build` `--usb` `--ws` `--yes`. 되돌리는 파일은 `.bak-<시각>` 으로 남긴다. 한 단계가 실패해도 끝까지 하고 「되살린 것 · 확인할 것」을 모아 보인다. |
| `../linux_launchers/backup_to_usb.sh` | 바탕화면 「현장 값 백업(USB)」 — 꽂힌 USB 에 백업을 쌓는다(`--data` 운영 기록 · `--logs` 최근 7일 로그 · `--usb <폴더>` · `--yes`). |
| `../linux_launchers/backup_to_usb_full.sh` | 바탕화면 「현장 값 백업 + 운영 기록(USB)」 — 위에 `--data --logs`. |
| `../linux_launchers/restore_from_usb.sh` | 바탕화면 「USB 복구」 — 이 PC 의 `dusan_ws`(없으면 USB)의 `restore_site_values.sh` 를 묻지 않고 돌린다(터치 전용 PC). 이 PC 이름의 가장 최근 백업(폴더 수정 시각 기준)을 쓴다. |
| `build_offline_packages.sh` | (인터넷 되는 노트북에서) `dusan_ws_offline/` 을 만든다. `bash tools/site_install/build_offline_packages.sh <출력 폴더>` |
| `apt-packages.txt` · `apt-desktop-candidates.txt` · `requirements-site.txt` | 설치 목록. 파이썬 의존성이 `operator-ui/pyproject.toml` 과 맞는지 목록을 바꿀 때마다 확인한다. |

## 백업 폴더(site_backup/<시각>_<PC 이름>/)

| 항목 | 내용 |
|---|---|
| `workspace/robot_task/config/reference_poses.json` | 로봇 위치 파일(예전 방식 — 2026-12-08 부터 RCS 는 쓰지 않는다) |
| `access.json` | RCS 관리자 비밀번호(PBKDF2 해시, 바꾼 적이 있을 때만). 설치 · 복구는 없거나 깨졌을 때 넣고, `--access` 로 백업 때 것으로 되돌린다. 짧은 비밀번호는 해시로도 알아낼 수 있다. |
| `settings.json` | RCS 설정. **ERUT 비밀번호는 빈칸**(주소 · 계정은 들어 있다 — USB 를 함부로 두지 않는다) |
| `network.txt` · `network.tsv` | 유선 랜 IP(설치 때 새 PC 의 유선 랜 장치를 골라 넣는다) |
| `git/` | dusan_ws 판(`version.txt`) · 고친 파일(`status.txt` · `local_changes.patch`) · 이 PC 에만 있는 커밋(`local_commits.txt` · `local_commits.bundle` — 어느 원격 참조(`usb/…` · `origin/…`)에도 없는 커밋, `backup/local-*` 브랜치 포함) |
| `data.tar.gz` · `logs.tar.gz` | 운영 기록 · 최근 7일 로그(「+ 운영 기록」 아이콘으로 만든 백업에만) |
| `info.txt` | 요약(한 줄 요약 + 담긴 것) |

최근 10개만 남는다(`SV_KEEP_COUNT`, 폴더 이름 = 시각 순). 이름은 그 PC 의 시계라 시계가 틀린 PC 의 백업은 순서가 어긋날 수 있다 — 방금 만든 백업은 정리에서 빼고, 되살릴 때 목록에 PC 이름 · 판을 보인다. `site_backup` 폴더 자체를 지우는 코드는 없다.

## 배포 순서(노트북 → USB)

1. 코드를 커밋 · 번들(`dusan_ws.bundle`)로 만든다 — `tools/site_install/site_values.sh` · `tools/linux_launchers/backup_to_usb*.sh` 가 번들에 들어간다.
2. USB 의 `dusan_ws_update/` 에 `update_dusan_ws.sh` · `site_values.sh` · `restore_site_values.sh` · `linux_launchers/` 를 이 폴더(저장소) 판으로 넣는다.
   `install_dusan_ws.sh` 와 `dusan_ws_offline/` 은 납품(새 PC 설치) 때만 바꾼다. 둘을 넣을 때는 `site_values.sh` 도 같이 넣는다(설치 스크립트가 USB 폴더에서 먼저 찾는다).
3. 현장에서 「dusan_ws 업데이트(USB)」를 한 번 돌리면 아이콘 「현장 값 백업(USB)」이 생긴다. 그 아이콘은 `~/dusan_ws/tools/site_install/site_values.sh`(번들로 받은 것)를 쓴다.

`update_dusan_ws.sh` 는 `site_values.sh` 를 USB 폴더에서, 없으면 `~/dusan_ws/tools/site_install/` 에서 찾는다. 둘 다 없으면 백업만 건너뛰고 업데이트는 계속한다(경고를 보인다).

## 시험 방법(노트북의 실제 홈을 건드리지 않는다)

- 백업 · 되살리기: 임시 `HOME`, 가짜 USB 폴더(`DUSAN_MEDIA_ROOTS=<가짜 media 폴더>` 또는 `--usb <폴더>`)로 돌린다.
- 설치: 인터넷을 끊은 Ubuntu 22.04 chroot 에서 USB 와 같은 배치로 `install_dusan_ws.sh` 를 처음 · 두 번째 돌린다.
  `sudo unshare --net --mount --fork` 안에서 proc · sys · dev 를 마운트하고 `dusan_ws_offline` 을 읽기 전용으로 붙인 뒤
  `chroot <폴더> su - <사용자> -c 'bash /media/<사용자>/<USB>/dusan_ws_update/install_dusan_ws.sh'`. chroot 는
  `debootstrap --variant=minbase --include=sudo,python3,git,ca-certificates,iproute2,procps jammy` 로 만들고, 서비스가
  뜨지 않게 `/usr/sbin/policy-rc.d`(exit 101)를 둔다. 2026-12-15 시험 기록은 이 문서 끝.

## 시험 기록 (2026-12-15)

| 시험 | 결과 |
|---|---|
| 가짜 HOME · 가짜 USB(스크래치)에서 `backup_to_usb.sh` · `backup_to_usb_full.sh` | 담김: 로봇 위치 · settings.json(ERUT 비밀번호 — 겹친 곳까지 — 빈칸, 600) · 랜 · `git/`(고친 파일 2 · 이 PC 에만 있는 커밋 1, 번들) · data/logs(7일 넘은 로그 빠짐) |
| USB 찾기 | `--usb` · 자동(dusan_ws_update 있는 USB 를 먼저) · 이름에 빈칸 · USB 없음(중단 안내) |
| 정리 | 12개 + 새것 → 10개, 이름 모양이 다른 폴더 · 파일은 그대로, `.partial_*` 안 남음. 시계가 틀린 PC(이름이 가장 오래된 새 백업)도 방금 만든 것은 남음 |
| `update_dusan_ws.sh`(저장소 판) | 이 PC 커밋 · 고친 파일이 있는 dusan_ws 에서 번들 맞추기 → `site_values.sh`(USB) 로 백업 → 아이콘(백업 아이콘 둘 포함). 상대 경로 인자도 맞게 |
| `restore_site_values.sh` | `--list` · 기본(가장 최근) · `--backup <이름> --poses` · 없는 이름(중단). 지금 설정은 `.bak-<시각>` 으로 남음 |
| 오프라인 chroot(Ubuntu 22.04 minbase, `unshare --net`) 1회차 | 바탕화면 `dusan_ws.bundle`(4e18484) + 저장소 스크립트 + 꾸러미(2026-12-11, 읽기 전용). 8단계 확인 모두 통과, 경고 1(mosquitto — chroot 에 systemd 없음). 백업 5개 중 가장 최근 것을 되살림(로봇 위치 · 설정, 비밀번호 빈칸 → 「남은 일 2)」 안내) |
| 2회차(`DUSAN_BACKUP=<오래된 것>`) | 고른 백업을 보이고, 있는 dusan_ws · 설정은 그대로. 8단계 통과 |
| chroot 안 새 PC 에서 아이콘 백업 → 설정 망가뜨림 → `restore_site_values.sh` | 번들에 `site_values.sh` 가 없는 판이라 USB 의 것을 찾아 씀. 되살림 확인 |

### USB 복구 시험 (2026-12-15)

| 시험 | 결과 |
|---|---|
| 가짜 HOME: 코드 파일 3개 삭제 + 설정 · 로봇 위치 · 운영 기록 삭제 + README 고침 + 새 운영 기록 파일 | 코드 3개 · 설정 · 로봇 위치 · 운영 기록(없는 1개) 되살림. 고친 README · 새 운영 기록 파일은 그대로. 다시 돌리면 「사라진 것 없음」 |
| 깨진 설정(`{bad`) | 백업에서 되살리고 깨진 것은 `.bak-<시각>` |
| 오프라인 chroot: `src/` 파일 · `install/` 삭제 | 코드 파일 되살림 + colcon 빌드(10패키지) |
| 오프라인 chroot: `.venv` 의 PyQt6 · paho 폴더만 삭제 | pip 가 「이미 있음」으로 건너뛰는 문제를 `--force-reinstall` 로 해결, 설치 USB 의 휠로 다시 깔고 `import PyQt6` 확인 |
| 「RCS 켜짐」 확인 | `pgrep -f 'smr_operator_ui'` 는 명령줄에 그 글자가 든 아무 프로세스나 잡았다 → 사용자의 `python -m smr_operator_ui` 프로세스만 보게 바꿈 |
| 백업 고르기 | 폴더 이름 순은 시계 · 시간대가 어긋나면 틀린 백업을 골랐다 → 폴더 수정 시각 순으로 바꿈 |
