#!/usr/bin/env python3
"""Seal or verify the explicit PDAL/GDAL mapping-host environment."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import platform
import re
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Any, Dict, Mapping, Optional, Sequence
from urllib.parse import urlsplit


RECEIPT_SCHEMA = "go2.geospatial_installation.v1"
RECEIPT_RELATIVE = Path("share/go2-dependency-locks/geospatial.json")
EXPLICIT_ROW = re.compile(
    r"^https://conda\.anaconda\.org/conda-forge/"
    r"(?P<subdir>linux-64|noarch)/(?P<filename>[^/#]+)"
    r"#(?P<sha256>[0-9a-f]{64})$"
)


class GeospatialError(ValueError):
    """The PDAL/GDAL environment is not the exact approved installation."""


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _regular_file(path: Path, label: str, *, executable: bool = False) -> Path:
    if path.is_symlink() or not path.is_file():
        raise GeospatialError("%s must be a regular file: %s" % (label, path))
    if executable and not os.access(str(path), os.X_OK):
        raise GeospatialError("%s must be executable: %s" % (label, path))
    return path


def _environment_root(path: Path) -> Path:
    requested = Path(path)
    if not requested.is_absolute() or requested == Path("/"):
        raise GeospatialError("environment root must be a safe absolute path")
    if requested.is_symlink() or not requested.is_dir():
        raise GeospatialError("environment root must be a regular directory")
    for name in ("pdal", "gdal_translate"):
        _regular_file(requested / "bin" / name, name, executable=True)
    return requested.resolve()


def load_lock(lock_path: Path, explicit_path: Path) -> Dict[str, Any]:
    lock_file = _regular_file(Path(lock_path), "geospatial toolchain lock")
    explicit_file = _regular_file(Path(explicit_path), "geospatial explicit lock")
    try:
        lock = json.loads(lock_file.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise GeospatialError("invalid geospatial toolchain lock") from exc
    if (
        not isinstance(lock, dict)
        or lock.get("schema") != "go2.geospatial_toolchain_lock.v1"
        or lock.get("platform") != "linux-64"
    ):
        raise GeospatialError("unsupported geospatial toolchain lock")
    explicit_contract = lock.get("explicitLock")
    runtime = lock.get("runtime")
    micromamba = lock.get("micromamba")
    if not all(isinstance(value, dict) for value in (explicit_contract, runtime, micromamba)):
        raise GeospatialError("incomplete geospatial toolchain lock")
    if explicit_contract.get("sha256") != _sha256(explicit_file):
        raise GeospatialError("geospatial explicit lock hash differs")
    rows: Dict[str, Dict[str, str]] = {}
    saw_header = False
    for raw in explicit_file.read_text(encoding="utf-8").splitlines():
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        if line == "@EXPLICIT" and not rows and not saw_header:
            saw_header = True
            continue
        match = EXPLICIT_ROW.fullmatch(line)
        if match is None or not saw_header:
            raise GeospatialError("geospatial lock contains a non-exact row")
        filename = match.group("filename")
        if filename in rows:
            raise GeospatialError("duplicate geospatial package: %s" % filename)
        rows[filename] = {
            "url": urlsplit(line).geturl().split("#", 1)[0],
            "sha256": match.group("sha256"),
            "subdir": match.group("subdir"),
        }
    if not saw_header or len(rows) != explicit_contract.get("packageCount"):
        raise GeospatialError("geospatial explicit package count differs")
    lock["packages"] = rows
    return lock


def _package_inventory(environment_root: Path) -> Dict[str, Dict[str, str]]:
    metadata_root = environment_root / "conda-meta"
    if metadata_root.is_symlink() or not metadata_root.is_dir():
        raise GeospatialError("geospatial environment has no conda metadata")
    inventory: Dict[str, Dict[str, str]] = {}
    for path in sorted(metadata_root.iterdir()):
        if path.name == "history":
            _regular_file(path, "conda history")
            continue
        if path.suffix != ".json":
            raise GeospatialError("unexpected conda metadata file: %s" % path.name)
        _regular_file(path, "conda package record")
        try:
            record = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            raise GeospatialError("invalid conda package record: %s" % path.name) from exc
        if not isinstance(record, dict):
            raise GeospatialError("invalid conda package record: %s" % path.name)
        filename = str(record.get("fn", ""))
        if not filename or filename in inventory:
            raise GeospatialError("invalid or duplicate conda package filename")
        inventory[filename] = {
            "name": str(record.get("name", "")),
            "version": str(record.get("version", "")),
            "url": str(record.get("url", "")),
            "sha256": str(record.get("sha256", "")),
            "subdir": str(record.get("subdir", "")),
            "recordSha256": _sha256(path),
        }
    return dict(sorted(inventory.items()))


def _validate_inventory(lock: Mapping[str, Any], inventory: Mapping[str, Any]) -> None:
    packages = lock["packages"]
    if set(inventory) != set(packages):
        raise GeospatialError("installed geospatial package set differs")
    for filename, expected in packages.items():
        actual = inventory[filename]
        for key in ("url", "sha256", "subdir"):
            if actual.get(key) != expected[key]:
                raise GeospatialError(
                    "installed geospatial package identity differs: %s" % filename
                )
    versions = {
        value["name"]: value["version"] for value in inventory.values()
    }
    for name in ("python", "pdal", "gdal"):
        if versions.get(name) != lock["runtime"][name]:
            raise GeospatialError("installed geospatial %s version differs" % name)


def _run(command: Sequence[str]) -> str:
    completed = subprocess.run(
        list(command),
        check=False,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    if completed.returncode != 0:
        raise GeospatialError("geospatial runtime probe failed: %s" % command[0])
    return completed.stdout


def _runtime_probe(root: Path, lock: Mapping[str, Any]) -> Dict[str, Any]:
    if platform.system() != "Linux" or platform.machine() != "x86_64":
        raise GeospatialError("geospatial runtime probe requires x86_64 Linux")
    pdal = root / "bin/pdal"
    gdal = root / "bin/gdal_translate"
    pdal_version = _run((str(pdal), "--version"))
    gdal_version = _run((str(gdal), "--version"))
    if lock["runtime"]["pdal"] not in pdal_version:
        raise GeospatialError("PDAL runtime version differs")
    if lock["runtime"]["gdal"] not in gdal_version:
        raise GeospatialError("GDAL runtime version differs")
    drivers = _run((str(pdal), "--drivers"))
    formats = _run((str(gdal), "--formats"))
    missing_drivers = [
        name for name in lock["runtime"]["requiredPdalDrivers"] if name not in drivers
    ]
    missing_formats = [
        name for name in lock["runtime"]["requiredGdalFormats"] if name not in formats
    ]
    if missing_drivers or missing_formats:
        raise GeospatialError(
            "geospatial runtime capabilities are missing: %s %s"
            % (missing_drivers, missing_formats)
        )
    return {
        "pdal": lock["runtime"]["pdal"],
        "gdal": lock["runtime"]["gdal"],
        "requiredPdalDrivers": lock["runtime"]["requiredPdalDrivers"],
        "requiredGdalFormats": lock["runtime"]["requiredGdalFormats"],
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


def seal_environment(
    *, lock_path: Path, explicit_path: Path, environment_root: Path
) -> Dict[str, Any]:
    lock = load_lock(lock_path, explicit_path)
    root = _environment_root(environment_root)
    inventory = _package_inventory(root)
    _validate_inventory(lock, inventory)
    receipt_path = root / RECEIPT_RELATIVE
    if receipt_path.exists() or receipt_path.is_symlink():
        raise GeospatialError("geospatial receipt already exists")
    receipt = {
        "schema": RECEIPT_SCHEMA,
        "environmentRoot": str(root),
        "toolchainLockSha256": _sha256(Path(lock_path)),
        "explicitLockSha256": _sha256(Path(explicit_path)),
        "packages": inventory,
    }
    _atomic_json(receipt_path, receipt)
    receipt_path.chmod(0o444)
    return receipt


def verify_environment(
    *,
    lock_path: Path,
    explicit_path: Path,
    environment_root: Path,
    runtime_probe: bool = False,
) -> Dict[str, Any]:
    lock = load_lock(lock_path, explicit_path)
    root = _environment_root(environment_root)
    receipt_path = _regular_file(root / RECEIPT_RELATIVE, "geospatial receipt")
    try:
        receipt = json.loads(receipt_path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise GeospatialError("invalid geospatial receipt") from exc
    inventory = _package_inventory(root)
    _validate_inventory(lock, inventory)
    if (
        not isinstance(receipt, dict)
        or receipt.get("schema") != RECEIPT_SCHEMA
        or receipt.get("environmentRoot") != str(root)
        or receipt.get("toolchainLockSha256") != _sha256(Path(lock_path))
        or receipt.get("explicitLockSha256") != _sha256(Path(explicit_path))
        or receipt.get("packages") != inventory
    ):
        raise GeospatialError("geospatial environment changed after sealing")
    probe = _runtime_probe(root, lock) if runtime_probe else None
    return {
        "schema": "go2.geospatial_verification.v1",
        "verified": True,
        "environmentRoot": str(root),
        "packageCount": len(inventory),
        "runtimeProbe": probe,
    }


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=("seal", "verify"))
    parser.add_argument("--lock", type=Path, required=True)
    parser.add_argument("--explicit", type=Path, required=True)
    parser.add_argument("--environment-root", type=Path, required=True)
    parser.add_argument("--runtime-probe", action="store_true")
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        if args.command == "seal":
            if args.runtime_probe:
                raise GeospatialError("seal does not accept --runtime-probe")
            result = seal_environment(
                lock_path=args.lock,
                explicit_path=args.explicit,
                environment_root=args.environment_root,
            )
        else:
            result = verify_environment(
                lock_path=args.lock,
                explicit_path=args.explicit,
                environment_root=args.environment_root,
                runtime_probe=args.runtime_probe,
            )
        print(json.dumps(result, ensure_ascii=False, sort_keys=True, indent=2))
        return 0
    except GeospatialError as exc:
        print("Geospatial verification failed: %s" % exc, file=sys.stderr)
        return 78


if __name__ == "__main__":
    raise SystemExit(main())
