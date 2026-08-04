#!/usr/bin/env python3
"""Resolve one existing exact mapping lock for the current Python/platform wheels."""

from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Dict, Optional, Sequence


REQUIREMENT = re.compile(
    r"^(?P<name>[A-Za-z0-9_.-]+)==(?P<version>[^ ]+) "
    r"--hash=sha256:(?P<sha256>[0-9a-f]{64})$"
)


class LockError(ValueError):
    """The requested platform lock cannot be produced exactly."""


def _canonical(value: str) -> str:
    return re.sub(r"[-_.]+", "-", value).lower()


def _regular_file(path: Path, label: str) -> Path:
    if path.is_symlink() or not path.is_file():
        raise LockError(f"{label} must be a regular file: {path}")
    return path.resolve()


def _read_exact_versions(path: Path) -> Dict[str, Dict[str, str]]:
    values: Dict[str, Dict[str, str]] = {}
    for number, raw in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        match = REQUIREMENT.fullmatch(line)
        if match is None:
            raise LockError(f"source lock line {number} is not exact and hash-locked")
        canonical = _canonical(match.group("name"))
        if canonical in values:
            raise LockError(f"duplicate source requirement: {canonical}")
        values[canonical] = {
            "name": match.group("name"),
            "version": match.group("version"),
        }
    if not values:
        raise LockError("source lock is empty")
    return values


def build_lock(*, source: Path, output: Path, python: Path) -> Dict[str, object]:
    source = _regular_file(source, "source mapping lock")
    python = _regular_file(python, "Python executable")
    output = Path(output)
    if not output.is_absolute() or output == Path("/"):
        raise LockError("output must be one safe absolute path")
    if output.exists() or output.is_symlink():
        raise LockError("refusing to overwrite an existing output lock")
    versions = _read_exact_versions(source)

    with tempfile.TemporaryDirectory(prefix="go2-mapping-python-lock.") as temporary:
        root = Path(temporary)
        input_path = root / "requirements.txt"
        report_path = root / "report.json"
        input_path.write_text(
            "".join(
                f"{item['name']}=={item['version']}\n"
                for _, item in sorted(versions.items())
            ),
            encoding="utf-8",
        )
        completed = subprocess.run(
            [
                str(python),
                "-m",
                "pip",
                "install",
                "--dry-run",
                "--ignore-installed",
                "--only-binary=:all:",
                "--report",
                str(report_path),
                "--requirement",
                str(input_path),
            ],
            check=False,
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
        )
        if completed.returncode != 0:
            raise LockError("pip could not resolve the target wheels:\n" + completed.stdout)
        try:
            report = json.loads(report_path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            raise LockError("pip returned an invalid installation report") from exc

    resolved: Dict[str, Dict[str, str]] = {}
    for item in report.get("install", []):
        metadata = item.get("metadata", {})
        name = str(metadata.get("name", ""))
        version = str(metadata.get("version", ""))
        hashes = item.get("download_info", {}).get("archive_info", {}).get("hashes", {})
        sha256 = str(hashes.get("sha256", ""))
        canonical = _canonical(name)
        if (
            not name
            or canonical in resolved
            or len(sha256) != 64
            or any(character not in "0123456789abcdef" for character in sha256)
        ):
            raise LockError(f"pip report has an invalid wheel identity: {name}")
        resolved[canonical] = {"name": name, "version": version, "sha256": sha256}
    if set(resolved) != set(versions):
        missing = sorted(set(versions) - set(resolved))
        extra = sorted(set(resolved) - set(versions))
        raise LockError(f"resolved package set changed; missing={missing}, extra={extra}")
    for canonical, expected in versions.items():
        if resolved[canonical]["version"] != expected["version"]:
            raise LockError(f"resolved version changed: {canonical}")

    python_version = subprocess.check_output(
        [str(python), "-c", "import platform; print(platform.python_version())"],
        text=True,
    ).strip()
    output.parent.mkdir(parents=True, exist_ok=True)
    descriptor, temporary_name = tempfile.mkstemp(
        prefix=f".{output.name}.", dir=str(output.parent)
    )
    temporary_path = Path(temporary_name)
    try:
        with os.fdopen(descriptor, "w", encoding="utf-8") as handle:
            handle.write(
                f"# Fully resolved for CPython {python_version} on Linux x86_64.\n"
                "# Generated from the exact approved versions; install only with "
                "pip --require-hashes.\n"
            )
            for canonical in sorted(resolved):
                item = resolved[canonical]
                handle.write(
                    f"{item['name']}=={item['version']} "
                    f"--hash=sha256:{item['sha256']}\n"
                )
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temporary_path, output)
    finally:
        if temporary_path.exists():
            temporary_path.unlink()
    return {
        "schema": "go2.mapping_python_lock_generation.v1",
        "source": str(source),
        "output": str(output),
        "python": python_version,
        "packageCount": len(resolved),
    }


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--python", type=Path, default=Path(sys.executable))
    args = parser.parse_args(argv)
    try:
        result = build_lock(source=args.source, output=args.output, python=args.python)
        print(json.dumps(result, ensure_ascii=False, sort_keys=True, indent=2))
        return 0
    except (LockError, OSError, subprocess.SubprocessError) as exc:
        print(f"mapping Python lock generation failed: {exc}", file=sys.stderr)
        return 78


if __name__ == "__main__":
    raise SystemExit(main())
