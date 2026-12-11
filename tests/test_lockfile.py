from __future__ import annotations

from pathlib import Path
import subprocess

import pytest

from tools.verify_lock import (
    _module_checkout_errors,
    _module_entry_errors,
    interfaces_range_contains,
    verify,
)

HASH = "sha256:" + "a" * 64


def test_lockfile_matches_local_configs(root: Path) -> None:
    assert verify(root) == []


def test_lockfile_requires_evidence(root: Path) -> None:
    if (root / "e2e" / "reports" / "m3-mock.json").exists():
        pytest.skip("an e2e report is present; the missing-evidence path is covered in CI")
    errors = verify(root, require_evidence=True)
    assert any("e2e report" in error for error in errors)


@pytest.mark.parametrize(
    ("spec", "version", "expected"),
    [
        (">=0.2,<0.3", "0.2.0", True),
        (">=0.2,<0.3", "0.2", True),
        (">=0.2,<0.3", "0.3.0", False),
        (">=0.2,<0.3", "0.1.9", False),
        (">=0.1,<0.2", "0.2.0", False),
        (">=0.2", "0.2.5", True),
        ("<0.3", "0.2.9", True),
        ("==0.2.0", "0.2.0", True),
        ("~0.2", "0.2.0", False),
        ("", "0.2.0", False),
    ],
)
def test_interfaces_range_contains(spec: str, version: str, expected: bool) -> None:
    assert interfaces_range_contains(spec, version) is expected


def test_module_entry_requires_full_commit_and_range() -> None:
    errors = _module_entry_errors(
        "jcheng-teleop",
        {"version": "0.3.0", "commit": "eca8223", "interfaces": ">=0.1,<0.2"},
        "0.2.0",
    )
    assert any("40-hex" in error for error in errors)
    assert any("does not include 0.2.0" in error for error in errors)


def test_module_entry_rejects_system_repositories() -> None:
    errors = _module_entry_errors(
        "jcheng-system",
        {"version": "0.3.0", "commit": "a" * 40, "interfaces": ">=0.2,<0.3"},
        "0.2.0",
    )
    assert errors == ["module jcheng-system: L0/L1/L2 repositories belong in repos, not modules"]


def _make_module_repo(tmp_path: Path, version: str = "0.1.0", contract_hash: str = HASH) -> tuple[Path, str]:
    path = tmp_path / "jcheng-fake"
    path.mkdir()
    subprocess.run(["git", "init", "-q", str(path)], check=True)
    subprocess.run(["git", "-C", str(path), "config", "user.email", "test@example.com"], check=True)
    subprocess.run(["git", "-C", str(path), "config", "user.name", "Test"], check=True)
    (path / "VERSION").write_text(version + "\n", encoding="utf-8")
    (path / "capability.yaml").write_text(
        "schema_version: 1\n"
        "name: jcheng-fake\n"
        f"version: {version}\n"
        "contract:\n"
        '  interfaces: ">=0.2,<0.3"\n'
        f'  contract_hash: "{contract_hash}"\n'
        '  system_api: ">=0.1,<0.2"\n',
        encoding="utf-8",
    )
    subprocess.run(["git", "-C", str(path), "add", "."], check=True)
    subprocess.run(["git", "-C", str(path), "commit", "-qm", "init"], check=True)
    commit = subprocess.run(
        ["git", "-C", str(path), "rev-parse", "HEAD"],
        capture_output=True,
        text=True,
        check=True,
    ).stdout.strip()
    return path, commit


def test_module_checkout_matches_pin(tmp_path: Path) -> None:
    path, commit = _make_module_repo(tmp_path)
    errors = _module_checkout_errors(
        "jcheng-fake",
        {"version": "0.1.0", "commit": commit},
        path,
        HASH,
        "0.2.0",
        "0.1.0",
    )
    assert errors == []


def test_module_checkout_rejects_version_and_hash_mismatch(tmp_path: Path) -> None:
    path, commit = _make_module_repo(tmp_path)
    errors = _module_checkout_errors(
        "jcheng-fake", {"version": "9.9.9", "commit": commit}, path, "sha256:" + "0" * 64, "0.2.0"
    )
    assert any("VERSION at" in error for error in errors)
    assert any("contract_hash" in error for error in errors)


def test_module_checkout_rejects_system_api_mismatch(tmp_path: Path) -> None:
    path, commit = _make_module_repo(tmp_path)
    errors = _module_checkout_errors(
        "jcheng-fake",
        {"version": "0.1.0", "commit": commit},
        path,
        HASH,
        "0.2.0",
        "0.2.0",
    )
    assert any("system_api" in error for error in errors)


# --- interfaces waivers -----------------------------------------------------
# A module may be intentionally pinned behind the lock's interfaces version
# when it consumes no changed message. The waiver must be explicit, carry a
# reason and scope, and record the module's real contract hash and range.

WAIVER = {
    "reason": "intent-only; imports no changed message",
    "scope": "base intent",
    "evidence": "capability contract_hash; no IDL import",
    "owner": None,
    "review_condition": "re-evaluate on any v0.9 message import",
    "expiry_condition": "2027-06-30",
}


def test_waived_module_entry_allows_behind_pin() -> None:
    errors = _module_entry_errors(
        "jcheng-mobile",
        {
            "version": "0.2.0",
            "commit": "a" * 40,
            "interfaces": ">=0.2,<0.3",
            "contract_hash": HASH,
            "interfaces_waiver": WAIVER,
        },
        "0.3.0",
    )
    assert errors == []


def test_waiver_requires_reason_and_contract_hash() -> None:
    errors = _module_entry_errors(
        "jcheng-mobile",
        {
            "version": "0.2.0",
            "commit": "a" * 40,
            "interfaces": ">=0.2,<0.3",
            "interfaces_waiver": {"reason": "", "scope": ""},
        },
        "0.3.0",
    )
    assert any("interfaces_waiver.reason" in error for error in errors)
    assert any("interfaces_waiver.scope" in error for error in errors)
    assert any("contract_hash" in error for error in errors)


def test_unwaived_module_entry_still_requires_containment() -> None:
    errors = _module_entry_errors(
        "jcheng-mobile",
        {"version": "0.2.0", "commit": "a" * 40, "interfaces": ">=0.2,<0.3"},
        "0.3.0",
    )
    assert any("does not include 0.3.0" in error for error in errors)


def test_waived_checkout_matches_declared_pin(tmp_path: Path) -> None:
    path, commit = _make_module_repo(tmp_path)
    # Locked interfaces version is 0.3.0, but the pinned module declares
    # >=0.2,<0.3. With a waiver the entry's own contract_hash is authoritative.
    errors = _module_checkout_errors(
        "jcheng-fake",
        {
            "version": "0.1.0",
            "commit": commit,
            "interfaces": ">=0.2,<0.3",
            "contract_hash": HASH,
            "interfaces_waiver": WAIVER,
        },
        path,
        "sha256:" + "0" * 64,
        "0.3.0",
        "0.1.0",
    )
    assert errors == []


def test_waived_checkout_rejects_declared_hash_mismatch(tmp_path: Path) -> None:
    path, commit = _make_module_repo(tmp_path, contract_hash="sha256:" + "b" * 64)
    errors = _module_checkout_errors(
        "jcheng-fake",
        {
            "version": "0.1.0",
            "commit": commit,
            "interfaces": ">=0.2,<0.3",
            "contract_hash": HASH,
            "interfaces_waiver": WAIVER,
        },
        path,
        "sha256:" + "0" * 64,
        "0.3.0",
        "0.1.0",
    )
    assert any("contract_hash" in error for error in errors)


def test_waiver_requires_evidence_owner_review_and_expiry() -> None:
    errors = _module_entry_errors(
        "jcheng-mobile",
        {
            "version": "0.2.0",
            "commit": "a" * 40,
            "interfaces": ">=0.2,<0.3",
            "contract_hash": HASH,
            "interfaces_waiver": {"reason": "r", "scope": "s"},
        },
        "0.3.0",
        as_of="2026-12-11",
    )
    assert any("evidence" in error for error in errors)
    assert any("owner" in error for error in errors)
    assert any("review_condition" in error for error in errors)
    assert any("expiry_condition" in error for error in errors)


def test_expired_waiver_is_rejected() -> None:
    waiver = dict(WAIVER, expiry_condition="2026-01-01")
    errors = _module_entry_errors(
        "jcheng-mobile",
        {
            "version": "0.2.0",
            "commit": "a" * 40,
            "interfaces": ">=0.2,<0.3",
            "contract_hash": HASH,
            "interfaces_waiver": waiver,
        },
        "0.3.0",
        as_of="2026-12-11",
    )
    assert any("expired" in error for error in errors)


def test_unexpired_waiver_passes_as_of() -> None:
    errors = _module_entry_errors(
        "jcheng-mobile",
        {
            "version": "0.2.0",
            "commit": "a" * 40,
            "interfaces": ">=0.2,<0.3",
            "contract_hash": HASH,
            "interfaces_waiver": WAIVER,
        },
        "0.3.0",
        as_of="2026-12-11",
    )
    assert errors == []


def test_null_waiver_fields_are_rejected() -> None:
    errors = _module_entry_errors(
        "jcheng-mobile",
        {
            "version": "0.2.0",
            "commit": "a" * 40,
            "interfaces": ">=0.2,<0.3",
            "contract_hash": HASH,
            "interfaces_waiver": {
                "reason": None, "scope": None, "evidence": None,
                "owner": None, "review_condition": None, "expiry_condition": None,
            },
        },
        "0.3.0",
        as_of="2026-12-11",
    )
    for key in ("reason", "scope", "evidence", "review_condition", "expiry_condition"):
        assert any(f"interfaces_waiver.{key}" in error for error in errors)


def test_invalid_as_of_is_an_error(tmp_path: Path) -> None:
    # Build a minimal lock that passes the entry checks, then use an invalid date.
    root = tmp_path / "repo"
    root.mkdir()
    (root / "locks").mkdir()
    (root / "configs").mkdir()
    (root / "configs" / "robots").mkdir(parents=True)
    (root / "locks" / "ecosystem.lock.yaml").write_text(
        "schema_version: 1\nrelease: '2026.12.3'\nchannel: dev\n"
        "toolchain: {}\nrepos: {jcheng-interfaces: {version: '0.9.0', tag: v0.9.0, commit: '" + "a"*40 + "', contract_hash: 'sha256:" + "b"*64 + "'}}\n"
        "modules: {}\nrobot: {name: armpi_ultra, profile_version: '1.0.0', profile_sha256: ''}\n"
        "verification: {}\n", encoding="utf-8")
    (root / "configs" / "contract.yaml").write_text(
        "interfaces: {version: '0.9.0', tag: v0.9.0, commit: '" + "a"*40 + "', contract: {contract_hash: 'sha256:" + "b"*64 + "'}}\n",
        encoding="utf-8")
    (root / "configs" / "robots" / "armpi_ultra").mkdir()
    (root / "configs" / "robots" / "armpi_ultra" / "profile.yaml").write_text("x\n", encoding="utf-8")
    errors = verify(root, as_of="2028-02-30")
    assert any("invalid --as-of" in e for e in errors)
