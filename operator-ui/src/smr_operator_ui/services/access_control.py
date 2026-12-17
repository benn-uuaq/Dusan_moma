"""작업자 · 관리자 권한과 관리자 비밀번호 (2026-12-17).

RCS 는 늘 **작업자 모드**로 켠다. 메인 화면 왼쪽 위 로고를 연달아 다섯 번 누르면 비밀번호 창이 뜨고, 맞으면
권한(작업자 / 관리자)을 바꾸거나 비밀번호를 다시 정한다(screens/access_dialogs.py).

비밀번호는 글자 그대로 두지 않는다 — 소금(salt)을 친 PBKDF2-SHA256 값만 설정 파일 옆 `access.json` 에
둔다(SMR_SETTINGS_FILE 로 설정 파일을 옮기면 같이 옮겨 간다). 파일이 없으면 기본 비밀번호(DEFAULT_PASSWORD)다.
"""

from __future__ import annotations

import hashlib
import hmac
import json
import os
import secrets
import tempfile
from pathlib import Path

from smr_operator_ui.services.settings_repository_file import default_settings_path

OPERATOR = "operator"
ADMIN = "admin"
MODE_NAMES = {OPERATOR: "작업자", ADMIN: "관리자"}

#: access.json 이 없을 때의 비밀번호 — 처음 들어간 뒤 「비밀번호 재설정」으로 바꾼다.
DEFAULT_PASSWORD = "0000"
#: 새 비밀번호 최소 길이.
MIN_PASSWORD_LENGTH = 4
_ITERATIONS = 60_000


def default_access_path() -> Path:
    """권한 파일 위치 — 설정 파일(settings.json)과 같은 폴더의 access.json."""
    return default_settings_path().parent / "access.json"


def _digest(password: str, salt: bytes, iterations: int) -> bytes:
    return hashlib.pbkdf2_hmac("sha256", password.encode("utf-8"), salt, iterations)


class AccessStore:
    """관리자 비밀번호를 확인하고 바꾼다."""

    def __init__(self, path: Path | str | None = None) -> None:
        self._path = Path(path) if path is not None else default_access_path()

    @property
    def path(self) -> Path:
        return self._path

    def _read(self) -> dict | None:
        try:
            with self._path.open(encoding="utf-8") as handle:
                data = json.load(handle)
        except (OSError, ValueError):
            return None
        return data if isinstance(data, dict) else None

    def verify(self, password: str) -> bool:
        """비밀번호가 맞는가. 파일이 없거나 깨졌으면 기본 비밀번호와 견준다."""
        data = self._read()
        try:
            salt = bytes.fromhex(str(data["salt"]))
            stored = bytes.fromhex(str(data["hash"]))
            iterations = int(data.get("iterations", _ITERATIONS))
        except (TypeError, KeyError, ValueError):
            return hmac.compare_digest(str(password).encode("utf-8"), DEFAULT_PASSWORD.encode("utf-8"))
        return hmac.compare_digest(_digest(str(password), salt, iterations), stored)

    def change(self, current: str, new: str, again: str) -> tuple[bool, str]:
        """비밀번호를 바꾼다 → (됐는가, 안 됐으면 까닭)."""
        if not self.verify(current):
            return False, "현재 비밀번호가 맞지 않습니다."
        if len(new) < MIN_PASSWORD_LENGTH:
            return False, f"새 비밀번호는 {MIN_PASSWORD_LENGTH}자 이상이어야 합니다."
        if new != again:
            return False, "새 비밀번호와 다시 입력한 비밀번호가 다릅니다."
        salt = secrets.token_bytes(16)
        data = {"salt": salt.hex(), "hash": _digest(new, salt, _ITERATIONS).hex(), "iterations": _ITERATIONS}
        try:
            self._write(data)
        except OSError as exc:
            return False, f"비밀번호를 저장하지 못했습니다: {exc}"
        return True, ""

    def _write(self, data: dict) -> None:
        """도중에 꺼져도 파일이 반쯤 쓰이지 않게 임시 파일에 쓴 뒤 바꿔 끼운다. 본인만 읽는다(600)."""
        self._path.parent.mkdir(parents=True, exist_ok=True)
        fd, tmp = tempfile.mkstemp(prefix=".access-", dir=str(self._path.parent))
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as handle:
                json.dump(data, handle)
            os.chmod(tmp, 0o600)
            os.replace(tmp, self._path)
        except BaseException:
            try:
                os.unlink(tmp)
            except OSError:
                pass
            raise
