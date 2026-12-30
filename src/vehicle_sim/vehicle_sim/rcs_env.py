"""RCS 와 같은 ROS 환경으로 뜨기 — 안 맞으면 RCS 가 모의기를 전혀 못 본다(2026-12-30).

  Fast DDS 설정  RCS 는 스스로 fastdds_profile.xml 을 건다(WSL 미러 네트워크에서 1.4 KB 넘는 UDP 가 사라진다). 터미널에서
                 그냥 띄운 모의기는 그 설정이 없어, 같은 도메인이어도 토픽이 하나도 안 보였다.
  ROS 도메인     셸에 ROS_DOMAIN_ID 가 없으면 RCS 연결 설정 「ROS 도메인 ID」를 쓴다.
"""

from __future__ import annotations

import json
import os
from pathlib import Path

PROFILE = Path("operator-ui/src/smr_operator_ui/config/fastdds_profile.xml")
PROFILE_ENV = "FASTRTPS_DEFAULT_PROFILES_FILE"


def find_profile() -> Path | None:
    """워크스페이스의 Fast DDS 설정 파일 — 이 파일의 위쪽 폴더 · 설치 폴더 위쪽에서 찾는다."""
    starts = [Path(__file__).resolve()]
    starts += [Path(p) for p in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep) if p]
    for start in starts:
        for folder in start.parents:
            if (folder / PROFILE).is_file():
                return folder / PROFILE
    return None


def rcs_domain() -> str:
    """RCS 연결 설정에 저장된 「ROS 도메인 ID」(없으면 빈 글자). 읽기만 한다."""
    base = Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config")
    path = Path(os.environ.get("SMR_SETTINGS_FILE") or base / "smr-operator-ui" / "settings.json")
    try:
        raw = json.loads(path.read_text(encoding="utf-8")).get("connection", {}).get("ROS 도메인 ID", "")
    except (OSError, ValueError, AttributeError):
        return ""
    text = str(raw or "").strip()
    return text if text.isdigit() and int(text) <= 232 else ""


def apply_rcs_environment() -> list[str]:
    """rclpy.init() 전에 부른다. 바꾼 것 · 알릴 것을 글로 돌려준다."""
    notes = []
    if not os.environ.get(PROFILE_ENV) and os.environ.get("RMW_IMPLEMENTATION", "") in ("", "rmw_fastrtps_cpp"):
        profile = find_profile()
        if profile is not None:
            os.environ[PROFILE_ENV] = str(profile)
        else:
            notes.append("Fast DDS 설정 파일을 찾지 못했습니다 — WSL 에서는 RCS 가 모의기를 못 볼 수 있습니다")
    wanted, now = rcs_domain(), os.environ.get("ROS_DOMAIN_ID", "")
    if wanted and not now:
        os.environ["ROS_DOMAIN_ID"] = now = wanted
    if wanted and now != wanted:
        notes.append(f"ROS 도메인이 다릅니다 — 모의기 {now} · RCS {wanted}. RCS 가 모의기를 못 봅니다")
    return notes
