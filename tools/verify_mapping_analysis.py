#!/usr/bin/env python3
"""Seal or verify the native mapping-analysis installation."""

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


RECEIPT_SCHEMA = "go2.mapping_analysis_installation.v1"
RECEIPT_RELATIVE = Path(
    "share/go2-dependency-locks/mapping-analysis.json"
)
EXECUTABLE_RELATIVE = Path(
    "install/lib/go2_mapping_analysis/go2_stability_observation_extractor"
)
SOURCE_FILES = (
    "go2_mapping_analysis/CMakeLists.txt",
    "go2_mapping_analysis/package.xml",
    "go2_mapping_analysis/src/stability_observation_extractor.cpp",
)


class MappingAnalysisError(ValueError):
    """The native mapping-analysis installation is not sealed or unchanged."""


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _absolute_directory(path: Path, label: str) -> Path:
    requested = Path(path)
    if not requested.is_absolute() or requested == Path("/"):
        raise MappingAnalysisError("%s must be a safe absolute path" % label)
    if requested.is_symlink() or not requested.is_dir():
        raise MappingAnalysisError("%s must be a regular directory" % label)
    return requested.resolve()


def _regular_file(path: Path, label: str, *, executable: bool = False) -> Path:
    if path.is_symlink() or not path.is_file():
        raise MappingAnalysisError("%s must be a regular file: %s" % (label, path))
    if executable and not os.access(str(path), os.X_OK):
        raise MappingAnalysisError("%s must be executable: %s" % (label, path))
    return path


def _source_inventory(source_root: Path) -> Dict[str, str]:
    source_root = _absolute_directory(source_root, "analysis source root")
    expected = set(SOURCE_FILES)
    actual = {
        path.relative_to(source_root).as_posix()
        for path in source_root.rglob("*")
        if path.is_file() or path.is_symlink()
    }
    if actual != expected:
        raise MappingAnalysisError("mapping analysis source file set changed")
    return {
        name: _sha256(_regular_file(source_root / name, "analysis source"))
        for name in SOURCE_FILES
    }


def _runtime_probe(executable: Path) -> Dict[str, Any]:
    completed = subprocess.run(
        ["/usr/bin/ldd", str(executable)],
        check=False,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    combined = "%s\n%s" % (completed.stdout, completed.stderr)
    if completed.returncode != 0:
        raise MappingAnalysisError("mapping analysis ldd probe failed")
    if "not found" in combined:
        raise MappingAnalysisError(
            "mapping analysis has unresolved dynamic libraries"
        )
    libraries = sorted(
        line.strip() for line in completed.stdout.splitlines() if line.strip()
    )
    return {"lddLineCount": len(libraries), "unresolvedLibraries": []}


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


def seal_installation(
    *, source_root: Path, workspace: Path
) -> Dict[str, Any]:
    source_inventory = _source_inventory(source_root)
    workspace = _absolute_directory(workspace, "analysis workspace")
    executable = _regular_file(
        workspace / EXECUTABLE_RELATIVE,
        "mapping analysis executable",
        executable=True,
    )
    receipt_path = workspace / RECEIPT_RELATIVE
    if receipt_path.exists() or receipt_path.is_symlink():
        raise MappingAnalysisError("mapping analysis receipt already exists")
    receipt = {
        "schema": RECEIPT_SCHEMA,
        "workspace": str(workspace),
        "sourceFiles": source_inventory,
        "executableRelative": EXECUTABLE_RELATIVE.as_posix(),
        "executableSha256": _sha256(executable),
    }
    _atomic_json(receipt_path, receipt)
    receipt_path.chmod(0o444)
    return receipt


def verify_installation(
    *, source_root: Path, workspace: Path, runtime_probe: bool = False
) -> Dict[str, Any]:
    source_inventory = _source_inventory(source_root)
    workspace = _absolute_directory(workspace, "analysis workspace")
    receipt_path = _regular_file(
        workspace / RECEIPT_RELATIVE, "mapping analysis receipt"
    )
    try:
        receipt = json.loads(receipt_path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise MappingAnalysisError(
            "invalid mapping analysis receipt: %s" % exc
        ) from exc
    if not isinstance(receipt, dict) or receipt.get("schema") != RECEIPT_SCHEMA:
        raise MappingAnalysisError("unsupported mapping analysis receipt schema")
    if receipt.get("workspace") != str(workspace):
        raise MappingAnalysisError("mapping analysis workspace differs from receipt")
    if receipt.get("sourceFiles") != source_inventory:
        raise MappingAnalysisError("mapping analysis source changed after build")
    if receipt.get("executableRelative") != EXECUTABLE_RELATIVE.as_posix():
        raise MappingAnalysisError("mapping analysis executable path changed")
    executable = _regular_file(
        workspace / EXECUTABLE_RELATIVE,
        "mapping analysis executable",
        executable=True,
    )
    executable_hash = _sha256(executable)
    if receipt.get("executableSha256") != executable_hash:
        raise MappingAnalysisError("mapping analysis executable changed after build")
    probe = _runtime_probe(executable) if runtime_probe else None
    return {
        "schema": "go2.mapping_analysis_verification.v1",
        "verified": True,
        "workspace": str(workspace),
        "executableSha256": executable_hash,
        "runtimeProbe": probe,
    }


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=("seal", "verify"))
    parser.add_argument("--source-root", type=Path, required=True)
    parser.add_argument("--workspace", type=Path, required=True)
    parser.add_argument("--runtime-probe", action="store_true")
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        if args.command == "seal":
            if args.runtime_probe:
                raise MappingAnalysisError("seal does not accept --runtime-probe")
            result = seal_installation(
                source_root=args.source_root,
                workspace=args.workspace,
            )
        else:
            result = verify_installation(
                source_root=args.source_root,
                workspace=args.workspace,
                runtime_probe=args.runtime_probe,
            )
        print(json.dumps(result, ensure_ascii=False, sort_keys=True, indent=2))
        return 0
    except MappingAnalysisError as exc:
        print("Mapping analysis verification failed: %s" % exc, file=sys.stderr)
        return 78


if __name__ == "__main__":
    raise SystemExit(main())
