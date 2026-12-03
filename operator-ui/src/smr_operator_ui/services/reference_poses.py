"""기준 위치(스캔 대기 위치 관절값, 그리퍼 접촉 위치 = start_pose)를 로봇 쪽 설정 파일에 저장한다.

홈은 2026-12-03 부터 RCS 가 저장하지 않는다(로봇 변수 Home_joint) — 파일에 남은 `home_joint` 는 쓰지 않는다.

로봇 태스크는 Modbus 레지스터로 값을 받지만, 레지스터는 전원을 내리면
남지 않는다. 그래서 같은 값을 파일에도 남겨 다음에 다시 올릴 수 있게 한다.

저장 위치는 `SMR_ROBOT_CONFIG_DIR` 환경 변수로 바꿀 수 있다. 지정하지
않으면 워크스페이스의 `robot_task/config`를 쓴다.
"""

from __future__ import annotations

import json
import os
from datetime import datetime

FILENAME = "reference_poses.json"
ENV_VAR = "SMR_ROBOT_CONFIG_DIR"
#: 파일 형식 판. 2 부터 홈(home_joint)과 스캔 대기 위치(standby_joint)가 따로다.
LAYOUT_KEY = "_layout"
LAYOUT = 2


def config_dir() -> str:
    """기준 위치 파일을 둘 폴더 경로를 돌려준다."""
    override = os.environ.get(ENV_VAR)
    if override:
        return override
    # operator-ui/src/smr_operator_ui/services -> 워크스페이스 루트
    here = os.path.abspath(__file__)
    workspace = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
        os.path.dirname(here)))))
    return os.path.join(workspace, "robot_task", "config")


def config_path() -> str:
    return os.path.join(config_dir(), FILENAME)


def load_reference_poses() -> dict:
    """저장된 기준 위치를 읽는다. 파일이 없으면 빈 값을 돌려준다.

    형식 판이 없는 옛 파일(2026-10-16 전)의 `home_joint` 는 지금의 **스캔 대기
    위치**다(그때의 「홈」이 대기 위치가 되고, 홈은 따로 티칭한다). 그래서
    `standby_joint` 로 옮겨 다시 저장한다 — 로봇에도 예전처럼 310~315 로 간다.
    """
    try:
        with open(config_path(), encoding="utf-8") as handle:
            data = json.load(handle)
    except (OSError, ValueError):
        return {}
    if not isinstance(data, dict):
        return {}
    if data.get(LAYOUT_KEY) != LAYOUT:
        if "home_joint" in data and "standby_joint" not in data:
            data["standby_joint"] = data.pop("home_joint")
        data[LAYOUT_KEY] = LAYOUT
        _write(data)
    return data


def _write(data: dict) -> str | None:
    path = config_path()
    try:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w", encoding="utf-8") as handle:
            json.dump(data, handle, ensure_ascii=False, indent=2)
            handle.write("\n")
    except OSError:
        return None
    return path


def save_reference_poses(values: dict) -> str | None:
    """전달한 항목만 갱신해 저장한다. 저장한 경로를 돌려준다.

    쓰기에 실패해도 화면 동작을 막지 않도록 None을 돌려준다. 로봇에는
    이미 레지스터로 값이 전달되므로 파일은 다음 기동을 위한 기록이다.
    """
    data = load_reference_poses()
    stamp = datetime.now().isoformat(timespec="seconds")
    for name, pose in values.items():
        data[name] = {"values": [float(v) for v in pose], "saved_at": stamp}
    data[LAYOUT_KEY] = LAYOUT
    return _write(data)


def delete_reference_pose(name: str) -> str | None:
    """한 항목을 지워 저장한다(2026-11-12, 조그 화면 「삭제」). 저장한 경로를 돌려준다.

    지운 항목은 로봇이 펜던트에서 티칭한 값으로 돌아간다 — 앱이 레지스터를 0 으로 쓴다.
    """
    data = load_reference_poses()
    data.pop(name, None)
    data[LAYOUT_KEY] = LAYOUT
    return _write(data)


def restore_reference_poses(entries: dict) -> str | None:
    """운전 모드 슬롯의 기준 위치를 저장 시각 그대로 되살린다(2026-11-24). 넘긴 항목만 바꾼다.

    `entries` = {이름: {"values": [6 개], "saved_at": "..."}}. 슬롯에 없는 항목은 지우지 않는다 — 티칭값을
    잃지 않게. 저장한 경로를 돌려준다(못 쓰면 None).
    """
    data = load_reference_poses()
    for name, entry in entries.items():
        values = entry.get("values") if isinstance(entry, dict) else None
        if not values or len(values) != 6:
            continue
        data[name] = {"values": [float(v) for v in values],
                      "saved_at": str(entry.get("saved_at") or datetime.now().isoformat(timespec="seconds"))}
    data[LAYOUT_KEY] = LAYOUT
    return _write(data)
