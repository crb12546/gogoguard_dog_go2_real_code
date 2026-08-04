#!/usr/bin/env python3
"""Seal or verify the immutable Go2 Site Console frontend build."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import sys
import tempfile
from pathlib import Path
from typing import Any, Dict, Mapping, Optional, Sequence


LOCK_SCHEMA = "go2.site_console_frontend_toolchain_lock.v1"
RECEIPT_SCHEMA = "go2.site_console_frontend_build.v1"
RECEIPT_NAME = "go2-site-console-build.json"
SOURCE_FILES = {
    "index.html",
    "package.json",
    "pnpm-lock.yaml",
    "tsconfig.app.json",
    "tsconfig.json",
    "tsconfig.node.json",
    "vite.config.ts",
}
SOURCE_DIRECTORIES = {"public", "src"}
SOURCE_EXCLUDED_DIRECTORIES = {"dist", "node_modules"}
SOURCE_EXCLUDED_FILES = {"vite.config.d.ts", "vite.config.js"}


class FrontendVerificationError(ValueError):
    """The static frontend does not match its source and toolchain lock."""


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _safe_directory(path: Path, label: str) -> Path:
    requested = Path(path)
    if not requested.is_absolute() or requested == Path("/"):
        raise FrontendVerificationError("%s must be a safe absolute path" % label)
    if requested.is_symlink() or not requested.is_dir():
        raise FrontendVerificationError("%s must be a regular directory" % label)
    return requested.resolve()


def _regular_file(path: Path, label: str) -> Path:
    if path.is_symlink() or not path.is_file():
        raise FrontendVerificationError("%s must be a regular file: %s" % (label, path))
    return path


def _load_lock(path: Path) -> Dict[str, Any]:
    lock_path = _regular_file(Path(path), "frontend lock")
    try:
        value = json.loads(lock_path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise FrontendVerificationError("invalid frontend lock: %s" % exc) from exc
    if not isinstance(value, dict) or value.get("schema") != LOCK_SCHEMA:
        raise FrontendVerificationError("unsupported frontend lock schema")
    node = value.get("node")
    pnpm = value.get("pnpm")
    if not isinstance(node, dict) or not isinstance(pnpm, dict):
        raise FrontendVerificationError("frontend toolchain lock is incomplete")
    if set(node.get("archives", {})) != {"x86_64", "aarch64"}:
        raise FrontendVerificationError("frontend Node archives are incomplete")
    if value.get("build", {}).get("packageManagerField") != "pnpm@%s" % pnpm.get(
        "version"
    ):
        raise FrontendVerificationError(
            "frontend pnpm version contract is inconsistent"
        )
    for architecture, archive in node["archives"].items():
        if not isinstance(archive, dict):
            raise FrontendVerificationError("invalid Node archive: %s" % architecture)
        checksum = str(archive.get("sha256", ""))
        if len(checksum) != 64 or any(
            char not in "0123456789abcdef" for char in checksum
        ):
            raise FrontendVerificationError("invalid Node checksum: %s" % architecture)
        if not str(archive.get("url", "")).startswith(
            "https://nodejs.org/download/release/"
        ):
            raise FrontendVerificationError("invalid Node download URL")
    return value


def _measure_tree(root: Path, *, source: bool) -> list[Dict[str, Any]]:
    records = []
    if source:
        for relative in sorted(SOURCE_FILES):
            _regular_file(root / relative, "frontend source")
        for directory in sorted(SOURCE_DIRECTORIES):
            source_root = root / directory
            if source_root.is_symlink() or not source_root.is_dir():
                raise FrontendVerificationError(
                    "frontend source directory is missing: %s" % source_root
                )
        candidates = []
        for candidate in sorted(root.rglob("*")):
            relative = candidate.relative_to(root)
            if any(
                part in SOURCE_EXCLUDED_DIRECTORIES for part in relative.parts
            ):
                continue
            if candidate.name in SOURCE_EXCLUDED_FILES:
                continue
            if candidate.name.endswith(".tsbuildinfo"):
                continue
            candidates.append(candidate)
    else:
        candidates = sorted(root.rglob("*"))
    for candidate in candidates:
        if candidate.is_symlink():
            raise FrontendVerificationError(
                "frontend tree contains a symlink: %s" % candidate
            )
        if candidate.is_dir():
            continue
        if not candidate.is_file():
            raise FrontendVerificationError(
                "frontend tree contains a special file: %s" % candidate
            )
        relative = candidate.relative_to(root).as_posix()
        if not source and relative == RECEIPT_NAME:
            continue
        records.append(
            {
                "path": relative,
                "size": candidate.stat().st_size,
                "sha256": _sha256(candidate),
            }
        )
    if not records:
        raise FrontendVerificationError("frontend tree is empty")
    paths = [record["path"] for record in records]
    if len(paths) != len(set(paths)):
        raise FrontendVerificationError("frontend tree contains duplicate paths")
    return sorted(records, key=lambda record: record["path"])


def _atomic_json(path: Path, value: Mapping[str, Any]) -> None:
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


def seal_frontend(
    *, lock_path: Path, source_root: Path, static_root: Path
) -> Dict[str, Any]:
    lock = _load_lock(lock_path)
    source_root = _safe_directory(source_root, "frontend source root")
    static_root = _safe_directory(static_root, "frontend static root")
    package = json.loads(
        _regular_file(source_root / "package.json", "package.json").read_text(
            encoding="utf-8"
        )
    )
    if package.get("packageManager") != lock["build"]["packageManagerField"]:
        raise FrontendVerificationError("packageManager differs from toolchain lock")
    receipt = {
        "schema": RECEIPT_SCHEMA,
        "lockSha256": _sha256(Path(lock_path)),
        "sourceRoot": str(source_root),
        "staticRoot": str(static_root),
        "toolchain": {
            "node": lock["node"]["version"],
            "pnpm": lock["pnpm"]["version"],
        },
        "sourceFiles": _measure_tree(source_root, source=True),
        "outputFiles": _measure_tree(static_root, source=False),
    }
    receipt_path = static_root / RECEIPT_NAME
    if receipt_path.exists() or receipt_path.is_symlink():
        raise FrontendVerificationError("frontend receipt already exists")
    _atomic_json(receipt_path, receipt)
    receipt_path.chmod(0o444)
    return receipt


def verify_frontend(
    *, lock_path: Path, source_root: Path, static_root: Path
) -> Dict[str, Any]:
    lock = _load_lock(lock_path)
    source_root = _safe_directory(source_root, "frontend source root")
    static_root = _safe_directory(static_root, "frontend static root")
    receipt_path = _regular_file(static_root / RECEIPT_NAME, "frontend receipt")
    try:
        receipt = json.loads(receipt_path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise FrontendVerificationError("invalid frontend receipt: %s" % exc) from exc
    if not isinstance(receipt, dict) or receipt.get("schema") != RECEIPT_SCHEMA:
        raise FrontendVerificationError("unsupported frontend receipt schema")
    if receipt.get("lockSha256") != _sha256(Path(lock_path)):
        raise FrontendVerificationError("frontend toolchain lock changed after build")
    if receipt.get("sourceRoot") != str(source_root):
        raise FrontendVerificationError("frontend source root differs from receipt")
    if receipt.get("staticRoot") != str(static_root):
        raise FrontendVerificationError("frontend static root differs from receipt")
    if receipt.get("toolchain") != {
        "node": lock["node"]["version"],
        "pnpm": lock["pnpm"]["version"],
    }:
        raise FrontendVerificationError("frontend toolchain differs from receipt")
    if receipt.get("sourceFiles") != _measure_tree(source_root, source=True):
        raise FrontendVerificationError("frontend source changed after build")
    output_files = _measure_tree(static_root, source=False)
    if receipt.get("outputFiles") != output_files:
        raise FrontendVerificationError("frontend output changed after build")
    output_paths = {record["path"] for record in output_files}
    if not {"index.html", "potree-comparison.html"}.issubset(output_paths):
        raise FrontendVerificationError("frontend output lacks required entry points")
    return {
        "schema": "go2.site_console_frontend_verification.v1",
        "verified": True,
        "sourceFileCount": len(receipt["sourceFiles"]),
        "outputFileCount": len(output_files),
        "lockSha256": receipt["lockSha256"],
        "staticRoot": str(static_root),
    }


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=("seal", "verify"))
    parser.add_argument("--lock", type=Path, required=True)
    parser.add_argument("--source-root", type=Path, required=True)
    parser.add_argument("--static-root", type=Path, required=True)
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        function = seal_frontend if args.command == "seal" else verify_frontend
        result = function(
            lock_path=args.lock,
            source_root=args.source_root,
            static_root=args.static_root,
        )
        print(json.dumps(result, ensure_ascii=False, sort_keys=True, indent=2))
        return 0
    except (FrontendVerificationError, json.JSONDecodeError) as exc:
        print("Site Console frontend verification failed: %s" % exc, file=sys.stderr)
        return 78


if __name__ == "__main__":
    raise SystemExit(main())
