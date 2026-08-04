#!/usr/bin/env python3
"""Seal or verify the PotreeConverter production installation."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Any, Dict, Mapping, Optional, Sequence


RECEIPT_SCHEMA = "go2.potree_converter_installation.v2"
RECEIPT_RELATIVE = Path("share/potree-converter/go2-installation.json")
LOCK_RELATIVE = Path("share/potree-converter/go2-vendor-lock.json")
BINARY_RELATIVE = Path("bin/PotreeConverter")
LICENSE_RELATIVE = Path("share/potree-converter/LICENSE")


class PotreeConverterError(ValueError):
    """The PotreeConverter installation is incomplete or has drifted."""


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _regular_file(path: Path, label: str, *, executable: bool = False) -> Path:
    if path.is_symlink() or not path.is_file():
        raise PotreeConverterError("%s must be a regular file: %s" % (label, path))
    if executable and not os.access(str(path), os.X_OK):
        raise PotreeConverterError("%s must be executable: %s" % (label, path))
    return path


def _installation_root(path: Path) -> Path:
    requested = Path(path)
    if not requested.is_absolute() or requested == Path("/"):
        raise PotreeConverterError("installation root must be a safe absolute path")
    if requested.is_symlink() or not requested.is_dir():
        raise PotreeConverterError("installation root must be a regular directory")
    return requested.resolve()


def _load_lock(path: Path) -> Dict[str, Any]:
    lock_path = _regular_file(Path(path), "PotreeConverter vendor lock")
    try:
        value = json.loads(lock_path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise PotreeConverterError("invalid PotreeConverter vendor lock") from exc
    if (
        not isinstance(value, dict)
        or value.get("schema") != "go2.vendor_lock.v1"
        or value.get("name") != "PotreeConverter"
        or len(str(value.get("commit", ""))) != 40
        or value.get("runtimeLibraries") != ["bin/liblaszip.so"]
    ):
        raise PotreeConverterError("unsupported PotreeConverter vendor lock")
    return value


def _runtime_library_hashes(root: Path, lock: Mapping[str, Any]) -> Dict[str, str]:
    return {
        relative: _sha256(
            _regular_file(root / relative, "PotreeConverter runtime library")
        )
        for relative in lock["runtimeLibraries"]
    }


def _runtime_probe(binary: Path) -> Dict[str, Any]:
    completed = subprocess.run(
        ["/usr/bin/ldd", str(binary)],
        check=False,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    combined = "%s\n%s" % (completed.stdout, completed.stderr)
    if "not found" in combined:
        raise PotreeConverterError("PotreeConverter has unresolved libraries")
    static = "not a dynamic executable" in combined or "statically linked" in combined
    if completed.returncode != 0 and not static:
        raise PotreeConverterError("PotreeConverter ldd probe failed")
    return {
        "dynamic": not static,
        "lddLineCount": len(
            [line for line in completed.stdout.splitlines() if line.strip()]
        ),
        "unresolvedLibraries": [],
    }


def _atomic_json(path: Path, value: Mapping[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    descriptor, temporary = tempfile.mkstemp(
        prefix=".%s." % path.name, dir=str(path.parent)
    )
    temporary_path = Path(temporary)
    try:
        with os.fdopen(descriptor, "w", encoding="utf-8") as handle:
            json.dump(value, handle, ensure_ascii=False, sort_keys=True, indent=2)
            handle.write("\n")
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(str(temporary_path), str(path))
    finally:
        if temporary_path.exists():
            temporary_path.unlink()


def seal_installation(*, lock_path: Path, installation_root: Path) -> Dict[str, Any]:
    lock = _load_lock(lock_path)
    root = _installation_root(installation_root)
    binary = _regular_file(root / BINARY_RELATIVE, "PotreeConverter", executable=True)
    installed_lock = _regular_file(root / LOCK_RELATIVE, "installed vendor lock")
    license_path = _regular_file(root / LICENSE_RELATIVE, "PotreeConverter license")
    if installed_lock.read_bytes() != Path(lock_path).read_bytes():
        raise PotreeConverterError("installed PotreeConverter vendor lock differs")
    receipt_path = root / RECEIPT_RELATIVE
    if receipt_path.exists() or receipt_path.is_symlink():
        raise PotreeConverterError("PotreeConverter receipt already exists")
    receipt = {
        "schema": RECEIPT_SCHEMA,
        "installationRoot": str(root),
        "commit": lock["commit"],
        "vendorLockSha256": _sha256(Path(lock_path)),
        "binarySha256": _sha256(binary),
        "runtimeLibrarySha256": _runtime_library_hashes(root, lock),
        "licenseSha256": _sha256(license_path),
    }
    _atomic_json(receipt_path, receipt)
    receipt_path.chmod(0o444)
    return receipt


def verify_installation(
    *, lock_path: Path, installation_root: Path, runtime_probe: bool = False
) -> Dict[str, Any]:
    lock = _load_lock(lock_path)
    root = _installation_root(installation_root)
    receipt_path = _regular_file(root / RECEIPT_RELATIVE, "PotreeConverter receipt")
    installed_lock = _regular_file(root / LOCK_RELATIVE, "installed vendor lock")
    binary = _regular_file(root / BINARY_RELATIVE, "PotreeConverter", executable=True)
    license_path = _regular_file(root / LICENSE_RELATIVE, "PotreeConverter license")
    try:
        receipt = json.loads(receipt_path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise PotreeConverterError("invalid PotreeConverter receipt") from exc
    expected = {
        "schema": RECEIPT_SCHEMA,
        "installationRoot": str(root),
        "commit": lock["commit"],
        "vendorLockSha256": _sha256(Path(lock_path)),
        "binarySha256": _sha256(binary),
        "runtimeLibrarySha256": _runtime_library_hashes(root, lock),
        "licenseSha256": _sha256(license_path),
    }
    if not isinstance(receipt, dict) or any(
        receipt.get(key) != value for key, value in expected.items()
    ):
        raise PotreeConverterError("PotreeConverter installation changed after sealing")
    if installed_lock.read_bytes() != Path(lock_path).read_bytes():
        raise PotreeConverterError("installed PotreeConverter vendor lock differs")
    probe = _runtime_probe(binary) if runtime_probe else None
    return {
        "schema": "go2.potree_converter_verification.v1",
        "verified": True,
        "installationRoot": str(root),
        "commit": lock["commit"],
        "binarySha256": expected["binarySha256"],
        "runtimeProbe": probe,
    }


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=("seal", "verify"))
    parser.add_argument("--lock", type=Path, required=True)
    parser.add_argument("--installation-root", type=Path, required=True)
    parser.add_argument("--runtime-probe", action="store_true")
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        if args.command == "seal":
            if args.runtime_probe:
                raise PotreeConverterError("seal does not accept --runtime-probe")
            result = seal_installation(
                lock_path=args.lock,
                installation_root=args.installation_root,
            )
        else:
            result = verify_installation(
                lock_path=args.lock,
                installation_root=args.installation_root,
                runtime_probe=args.runtime_probe,
            )
        print(json.dumps(result, ensure_ascii=False, sort_keys=True, indent=2))
        return 0
    except PotreeConverterError as exc:
        print("PotreeConverter verification failed: %s" % exc, file=sys.stderr)
        return 78


if __name__ == "__main__":
    raise SystemExit(main())
