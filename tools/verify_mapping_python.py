#!/usr/bin/env python3
"""Seal or verify the x86_64 mapping-host Python runtime."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Any, Dict, Mapping, Optional, Sequence


RECEIPT_SCHEMA = "go2.mapping_python_installation.v1"
RECEIPT_RELATIVE = Path("share/go2-dependency-locks/mapping-python.json")
REQUIREMENT = re.compile(
    r"^(?P<name>[A-Za-z0-9_.-]+)==(?P<version>[^ ]+) "
    r"--hash=sha256:(?P<sha256>[0-9a-f]{64})$"
)


class MappingPythonError(ValueError):
    """The mapping Python runtime does not satisfy the wheel lock."""


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _canonical_name(value: str) -> str:
    return re.sub(r"[-_.]+", "-", str(value)).lower()


def _regular_file(path: Path, label: str) -> Path:
    if path.is_symlink() or not path.is_file():
        raise MappingPythonError("%s must be a regular file: %s" % (label, path))
    return path


def _environment_root(path: Path) -> Path:
    requested = Path(path)
    if not requested.is_absolute() or requested == Path("/"):
        raise MappingPythonError("environment root must be a safe absolute path")
    if requested.is_symlink() or not requested.is_dir():
        raise MappingPythonError("environment root must be a regular directory")
    python = requested / "bin/python"
    if not python.exists() or not os.access(str(python), os.X_OK):
        raise MappingPythonError("environment has no executable Python")
    return requested.resolve()


def load_requirements(path: Path) -> Dict[str, Dict[str, str]]:
    requirements_path = _regular_file(Path(path), "mapping Python wheel lock")
    values: Dict[str, Dict[str, str]] = {}
    for line_number, raw in enumerate(
        requirements_path.read_text(encoding="utf-8").splitlines(), 1
    ):
        line = raw.strip()
        if not line or line.startswith("#"):
            continue
        match = REQUIREMENT.fullmatch(line)
        if match is None:
            raise MappingPythonError(
                "wheel lock line %d is not exact and hash-locked" % line_number
            )
        name = _canonical_name(match.group("name"))
        if name in values:
            raise MappingPythonError("duplicate wheel lock requirement: %s" % name)
        values[name] = {
            "version": match.group("version"),
            "sha256": match.group("sha256"),
        }
    required = {
        "numpy": "2.2.6",
        "open3d": "0.19.0",
        "opencv-python-headless": "4.13.0.92",
        "pyyaml": "6.0.2",
        "rosbags": "0.11.3",
    }
    versions_match = all(
        values.get(name, {}).get("version") == version
        for name, version in required.items()
    )
    if not versions_match:
        raise MappingPythonError("mapping Python top-level versions are incomplete")
    return values


def _probe(
    environment_root: Path, *, python_prefix: str = "3.10."
) -> Dict[str, Any]:
    program = r'''
import importlib.metadata
import json
import platform

import cv2
import numpy
import open3d
import rosbags
import yaml

cloud = open3d.geometry.PointCloud()
cloud.points = open3d.utility.Vector3dVector(
    numpy.asarray([[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]], dtype=float)
)
downsampled = cloud.voxel_down_sample(0.10)
if len(downsampled.points) != 1:
    raise SystemExit("Open3D point-cloud smoke test failed")

distributions = {}
for item in importlib.metadata.distributions():
    name = item.metadata.get("Name", "")
    canonical = __import__("re").sub(r"[-_.]+", "-", name).lower()
    if canonical:
        distributions[canonical] = item.version
print(json.dumps({
    "machine": platform.machine(),
    "python": platform.python_version(),
    "versions": {
        "numpy": importlib.metadata.version("numpy"),
        "open3d": importlib.metadata.version("open3d"),
        "opencv-python-headless": importlib.metadata.version("opencv-python-headless"),
        "pyyaml": importlib.metadata.version("PyYAML"),
        "rosbags": importlib.metadata.version("rosbags"),
    },
    "distributions": dict(sorted(distributions.items())),
}, sort_keys=True))
'''
    probe_environment = os.environ.copy()
    probe_environment.pop("PYTHONHOME", None)
    probe_environment.pop("PYTHONPATH", None)
    probe_environment["PYTHONNOUSERSITE"] = "1"
    completed = subprocess.run(
        [str(environment_root / "bin/python"), "-I", "-c", program],
        check=False,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        env=probe_environment,
    )
    if completed.returncode != 0:
        raise MappingPythonError(
            "mapping Python import/algorithm probe failed: %s"
            % completed.stderr.strip()
        )
    try:
        value = json.loads(completed.stdout)
    except ValueError as exc:
        raise MappingPythonError("mapping Python probe returned invalid JSON") from exc
    if value.get("machine") != "x86_64" or not str(value.get("python", "")).startswith(
        python_prefix
    ):
        raise MappingPythonError(
            "mapping Python must be CPython %s on x86_64" % python_prefix.rstrip(".")
        )
    return value


def _validate_distributions(
    requirements: Mapping[str, Mapping[str, str]], probe: Mapping[str, Any]
) -> None:
    distributions = probe.get("distributions")
    if not isinstance(distributions, dict):
        raise MappingPythonError("mapping Python distribution inventory is invalid")
    for name, requirement in requirements.items():
        if distributions.get(name) != requirement["version"]:
            raise MappingPythonError("mapping Python distribution mismatch: %s" % name)
    extras = set(distributions) - set(requirements)
    if extras - {"pip"}:
        raise MappingPythonError(
            "mapping Python contains unlocked distributions: %s"
            % sorted(extras - {"pip"})
        )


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
    *,
    requirements_path: Path,
    environment_root: Path,
    python_prefix: str = "3.10.",
) -> Dict[str, Any]:
    requirements = load_requirements(requirements_path)
    environment_root = _environment_root(environment_root)
    probe = _probe(environment_root, python_prefix=python_prefix)
    _validate_distributions(requirements, probe)
    receipt_path = environment_root / RECEIPT_RELATIVE
    if receipt_path.exists() or receipt_path.is_symlink():
        raise MappingPythonError("mapping Python receipt already exists")
    receipt = {
        "schema": RECEIPT_SCHEMA,
        "requirementsSha256": _sha256(Path(requirements_path)),
        "environmentRoot": str(environment_root),
        "pythonPrefix": python_prefix,
        "python": probe["python"],
        "machine": probe["machine"],
        "versions": probe["versions"],
        "distributions": probe["distributions"],
    }
    _atomic_json(receipt_path, receipt)
    receipt_path.chmod(0o444)
    return receipt


def verify_environment(
    *,
    requirements_path: Path,
    environment_root: Path,
    python_prefix: str = "3.10.",
) -> Dict[str, Any]:
    requirements = load_requirements(requirements_path)
    environment_root = _environment_root(environment_root)
    receipt_path = _regular_file(
        environment_root / RECEIPT_RELATIVE, "mapping Python receipt"
    )
    try:
        receipt = json.loads(receipt_path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise MappingPythonError("invalid mapping Python receipt: %s" % exc) from exc
    if not isinstance(receipt, dict) or receipt.get("schema") != RECEIPT_SCHEMA:
        raise MappingPythonError("unsupported mapping Python receipt schema")
    if receipt.get("requirementsSha256") != _sha256(Path(requirements_path)):
        raise MappingPythonError("mapping Python wheel lock changed after installation")
    if receipt.get("environmentRoot") != str(environment_root):
        raise MappingPythonError("mapping Python root differs from receipt")
    if receipt.get("pythonPrefix") != python_prefix:
        raise MappingPythonError("mapping Python version contract changed")
    probe = _probe(environment_root, python_prefix=python_prefix)
    _validate_distributions(requirements, probe)
    for key in ("python", "machine", "versions", "distributions"):
        if receipt.get(key) != probe.get(key):
            raise MappingPythonError("mapping Python %s changed after sealing" % key)
    return {
        "schema": "go2.mapping_python_verification.v1",
        "verified": True,
        "environmentRoot": str(environment_root),
        "requirementsSha256": receipt["requirementsSha256"],
        "distributionCount": len(probe["distributions"]),
        "versions": probe["versions"],
    }


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=("seal", "verify"))
    parser.add_argument("--requirements", type=Path, required=True)
    parser.add_argument("--environment-root", type=Path, required=True)
    parser.add_argument("--python-prefix", default="3.10.")
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        function = seal_environment if args.command == "seal" else verify_environment
        result = function(
            requirements_path=args.requirements,
            environment_root=args.environment_root,
            python_prefix=args.python_prefix,
        )
        print(json.dumps(result, ensure_ascii=False, sort_keys=True, indent=2))
        return 0
    except MappingPythonError as exc:
        print("Mapping Python verification failed: %s" % exc, file=sys.stderr)
        return 78


if __name__ == "__main__":
    raise SystemExit(main())
