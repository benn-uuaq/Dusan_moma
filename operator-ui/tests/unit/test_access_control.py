"""관리자 비밀번호 — 기본값 · 바꾸기 · 해시로만 저장 (2026-12-17)."""

import json
import stat

from smr_operator_ui.services.access_control import DEFAULT_PASSWORD, AccessStore


def test_default_password_until_changed(tmp_path) -> None:
    store = AccessStore(tmp_path / "access.json")
    assert store.verify(DEFAULT_PASSWORD) and not store.verify("9999")


def test_change_checks_current_length_and_repeat(tmp_path) -> None:
    store = AccessStore(tmp_path / "access.json")
    assert store.change("1111", "abcd", "abcd") == (False, "현재 비밀번호가 맞지 않습니다.")
    ok, why = store.change(DEFAULT_PASSWORD, "abc", "abc")
    assert not ok and "4자 이상" in why
    ok, why = store.change(DEFAULT_PASSWORD, "abcd", "abce")
    assert not ok and "다릅니다" in why
    assert not (tmp_path / "access.json").exists(), "안 바뀌면 파일을 쓰지 않는다"


def test_changed_password_is_kept_as_a_hash_only(tmp_path) -> None:
    path = tmp_path / "access.json"
    store = AccessStore(path)
    assert store.change(DEFAULT_PASSWORD, "s3cret!", "s3cret!") == (True, "")
    assert "s3cret!" not in path.read_text(encoding="utf-8")
    assert set(json.loads(path.read_text(encoding="utf-8"))) == {"salt", "hash", "iterations"}
    assert stat.S_IMODE(path.stat().st_mode) == 0o600
    again = AccessStore(path)                      # 다시 켜도 그대로
    assert again.verify("s3cret!") and not again.verify(DEFAULT_PASSWORD)


def test_broken_file_falls_back_to_the_default(tmp_path) -> None:
    path = tmp_path / "access.json"
    path.write_text("{broken", encoding="utf-8")
    assert AccessStore(path).verify(DEFAULT_PASSWORD)
