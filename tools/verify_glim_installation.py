#!/usr/bin/env python3
"""Seal or verify one commit-locked GLIM mapping-host installation."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import platform
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Any, Dict, Mapping, Optional, Sequence


LOCK_SCHEMA = "go2.glim_stack_lock.v1"
RECEIPT_SCHEMA = "go2.glim_installation_receipt.v1"
RECEIPT_RELATIVE = Path("install/share/go2-dependency-locks/glim-stack.json")
LOCK_COPY_RELATIVE = Path("install/share/go2-dependency-locks/glim.lock.json")


class VerificationError(ValueError):
    """The installed bytes do not satisfy the locked runtime contract."""


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _absolute_directory(path: Path, label: str, *, must_exist: bool = True) -> Path:
    value = Path(path)
    if not value.is_absolute() or value == Path("/"):
        raise VerificationError("%s must be a safe absolute directory" % label)
    if value.is_symlink():
        raise VerificationError("%s must not be a symlink: %s" % (label, value))
    resolved = value.resolve()
    if must_exist and not resolved.is_dir():
        raise VerificationError("%s is not an available directory: %s" % (label, value))
    return resolved


def _regular_file(path: Path, label: str, *, executable: bool = False) -> Path:
    if path.is_symlink() or not path.is_file():
        raise VerificationError("%s is not a regular file: %s" % (label, path))
    if executable and not os.access(str(path), os.X_OK):
        raise VerificationError("%s is not executable: %s" % (label, path))
    return path


def load_lock(path: Path) -> Dict[str, Any]:
    lock_path = _regular_file(Path(path), "GLIM lock")
    try:
        value = json.loads(lock_path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise VerificationError("invalid GLIM lock: %s" % exc) from exc
    if not isinstance(value, dict) or value.get("schema") != LOCK_SCHEMA:
        raise VerificationError("unsupported GLIM lock schema")
    components = value.get("components")
    if not isinstance(components, dict) or set(components) != {
        "gtsam",
        "iridescence",
        "gtsam_points",
        "glim",
        "glim_ros2",
    }:
        raise VerificationError("GLIM lock has an incomplete component set")
    for name, component in components.items():
        if not isinstance(component, dict):
            raise VerificationError("invalid component lock: %s" % name)
        commit = str(component.get("commit", ""))
        repository = str(component.get("repository", ""))
        if len(commit) != 40 or any(char not in "0123456789abcdef" for char in commit):
            raise VerificationError("invalid commit in GLIM lock: %s" % name)
        if not repository.startswith(
            "https://github.com/"
        ) or not repository.endswith(".git"):
            raise VerificationError("invalid repository in GLIM lock: %s" % name)
    profiles = value.get("profiles")
    if not isinstance(profiles, dict) or set(profiles) != {"cpu", "gpu"}:
        raise VerificationError("GLIM lock must define cpu and gpu profiles")
    runtime = value.get("runtimeContract")
    if not isinstance(runtime, dict):
        raise VerificationError("GLIM runtime contract is missing")
    if not runtime.get("requiredExecutables") or not runtime.get("requiredConfigFiles"):
        raise VerificationError("GLIM runtime contract is incomplete")
    source_contract = value.get("sourceCompatibilityContract")
    if (
        not isinstance(source_contract, dict)
        or set(source_contract) != {"glim", "glim_ros2"}
    ):
        raise VerificationError("GLIM source compatibility contract is incomplete")
    for component, files in source_contract.items():
        if not isinstance(files, dict) or not files:
            raise VerificationError(
                "GLIM source compatibility files are missing: %s" % component
            )
        for relative_text, tokens in files.items():
            relative = Path(str(relative_text))
            if (
                relative.is_absolute()
                or ".." in relative.parts
                or not isinstance(tokens, list)
                or not tokens
                or len(set(tokens)) != len(tokens)
                or any(not isinstance(token, str) or not token for token in tokens)
            ):
                raise VerificationError(
                    "invalid GLIM source compatibility entry: %s/%s"
                    % (component, relative_text)
                )
    return value


def _token_set_sha256(tokens: Sequence[str]) -> str:
    payload = json.dumps(
        list(tokens), ensure_ascii=False, separators=(",", ":")
    ).encode("utf-8")
    return hashlib.sha256(payload).hexdigest()


def verify_source_compatibility(
    lock: Mapping[str, Any], source_roots: Mapping[str, Path]
) -> list[Dict[str, Any]]:
    """Prove the locked upstream source still exposes our production API."""

    records = []
    for component, files in sorted(lock["sourceCompatibilityContract"].items()):
        root = _absolute_directory(
            source_roots[component], "%s source" % component
        )
        for relative_text, tokens in sorted(files.items()):
            source = _regular_file(
                root / relative_text,
                "%s compatibility source" % component,
            )
            try:
                text = source.read_text(encoding="utf-8")
            except (OSError, UnicodeError) as exc:
                raise VerificationError(
                    "cannot read GLIM compatibility source: %s" % source
                ) from exc
            missing = [token for token in tokens if token not in text]
            if missing:
                raise VerificationError(
                    "GLIM source compatibility changed at %s/%s"
                    % (component, relative_text)
                )
            records.append(
                {
                    "component": component,
                    "path": relative_text,
                    "sourceSha256": _sha256(source),
                    "sourceSize": source.stat().st_size,
                    "tokenSetSha256": _token_set_sha256(tokens),
                    "tokenCount": len(tokens),
                }
            )
    return records


def _artifact_specs(
    lock: Mapping[str, Any], workspace: Path, config_root: Path
) -> list[Dict[str, Any]]:
    install = workspace / "install"
    specs: list[Dict[str, Any]] = [
        {
            "root": "workspace",
            "path": "install/setup.bash",
            "absolute": install / "setup.bash",
            "executable": False,
        },
        {
            "root": "workspace",
            "path": "install/share/glim_ros/package.xml",
            "absolute": install / "share/glim_ros/package.xml",
            "executable": False,
        },
    ]
    for executable in lock["runtimeContract"]["requiredExecutables"]:
        specs.append(
            {
                "root": "workspace",
                "path": "install/lib/glim_ros/%s" % executable,
                "absolute": install / "lib/glim_ros" / executable,
                "executable": True,
            }
        )
    for relative in lock["runtimeContract"]["requiredConfigFiles"]:
        specs.append(
            {
                "root": "config",
                "path": str(relative),
                "absolute": config_root / str(relative),
                "executable": False,
            }
        )
    return specs


def _measure_artifacts(
    lock: Mapping[str, Any], workspace: Path, config_root: Path
) -> list[Dict[str, Any]]:
    measured = []
    for spec in _artifact_specs(lock, workspace, config_root):
        path = _regular_file(
            spec["absolute"],
            "%s artifact" % spec["root"],
            executable=bool(spec["executable"]),
        )
        measured.append(
            {
                "root": spec["root"],
                "path": spec["path"],
                "sha256": _sha256(path),
                "size": path.stat().st_size,
                "executable": bool(spec["executable"]),
            }
        )
    return measured


def _git_head(path: Path) -> str:
    completed = subprocess.run(
        ["git", "-C", str(path), "rev-parse", "HEAD"],
        check=False,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    if completed.returncode != 0:
        raise VerificationError("cannot read source commit at %s" % path)
    return completed.stdout.strip()


def _git_submodules(path: Path) -> list[str]:
    completed = subprocess.run(
        ["git", "-C", str(path), "submodule", "status", "--recursive"],
        check=False,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    if completed.returncode != 0:
        raise VerificationError("cannot inspect source submodules at %s" % path)
    lines = [line.strip() for line in completed.stdout.splitlines() if line.strip()]
    if any(line.startswith(("-", "+", "U")) for line in lines):
        raise VerificationError(
            "source has uninitialized or mismatched submodules: %s" % path
        )
    return lines


def _parse_sources(values: Sequence[str]) -> Dict[str, Path]:
    sources: Dict[str, Path] = {}
    for value in values:
        if "=" not in value:
            raise VerificationError("source must use component=/absolute/path")
        name, raw_path = value.split("=", 1)
        if name in sources:
            raise VerificationError("duplicate source component: %s" % name)
        sources[name] = _absolute_directory(Path(raw_path), "%s source" % name)
    return sources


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
    *,
    lock_path: Path,
    workspace: Path,
    dependency_prefix: Path,
    config_root: Path,
    profile_name: str,
    source_roots: Mapping[str, Path],
) -> Dict[str, Any]:
    lock = load_lock(lock_path)
    workspace = _absolute_directory(workspace, "workspace")
    dependency_prefix = _absolute_directory(dependency_prefix, "dependency prefix")
    config_root = _absolute_directory(config_root, "config root")
    if profile_name not in lock["profiles"]:
        raise VerificationError("profile is not locked: %s" % profile_name)
    if set(source_roots) != set(lock["components"]):
        raise VerificationError("all locked component source roots are required")

    component_receipts: Dict[str, Any] = {}
    for name, component in lock["components"].items():
        source_root = _absolute_directory(source_roots[name], "%s source" % name)
        head = _git_head(source_root)
        if head != component["commit"]:
            raise VerificationError(
                "%s source commit mismatch: %s != %s"
                % (name, head, component["commit"])
            )
        component_receipts[name] = {
            "repository": component["repository"],
            "commit": head,
            "version": component["version"],
            "license": component["license"],
        }
        if name == "iridescence":
            component_receipts[name]["submodules"] = _git_submodules(source_root)

    source_compatibility = verify_source_compatibility(lock, source_roots)
    artifacts = _measure_artifacts(lock, workspace, config_root)
    receipt = {
        "schema": RECEIPT_SCHEMA,
        "sealedAt": time.time(),
        "lockSha256": _sha256(Path(lock_path)),
        "profile": profile_name,
        "platform": {
            "machine": platform.machine(),
            "rosDistro": lock["platform"]["rosDistro"],
            "operatingSystem": lock["platform"]["operatingSystem"],
        },
        "roots": {
            "workspace": str(workspace),
            "dependencyPrefix": str(dependency_prefix),
            "config": str(config_root),
        },
        "components": component_receipts,
        "sourceCompatibility": source_compatibility,
        "artifacts": artifacts,
    }
    receipt_path = workspace / RECEIPT_RELATIVE
    lock_copy = workspace / LOCK_COPY_RELATIVE
    lock_copy.parent.mkdir(parents=True, exist_ok=True)
    descriptor, temporary = tempfile.mkstemp(
        prefix=".%s." % lock_copy.name, dir=str(lock_copy.parent)
    )
    os.close(descriptor)
    temporary_path = Path(temporary)
    try:
        shutil.copyfile(str(lock_path), str(temporary_path))
        os.replace(str(temporary_path), str(lock_copy))
    finally:
        if temporary_path.exists():
            temporary_path.unlink()
    _atomic_json(receipt_path, receipt)
    lock_copy.chmod(0o444)
    receipt_path.chmod(0o444)
    return receipt


def _artifact_absolute(
    artifact: Mapping[str, Any], workspace: Path, config_root: Path
) -> Path:
    root = artifact.get("root")
    relative = Path(str(artifact.get("path", "")))
    if relative.is_absolute() or ".." in relative.parts:
        raise VerificationError("unsafe artifact path in receipt")
    if root == "workspace":
        return workspace / relative
    if root == "config":
        return config_root / relative
    raise VerificationError("unsupported artifact root in receipt")


def verify_installation(
    *,
    lock_path: Path,
    workspace: Path,
    dependency_prefix: Path,
    config_root: Path,
    profile_name: str,
) -> Dict[str, Any]:
    lock = load_lock(lock_path)
    workspace = _absolute_directory(workspace, "workspace")
    dependency_prefix = _absolute_directory(dependency_prefix, "dependency prefix")
    config_root = _absolute_directory(config_root, "config root")
    if profile_name not in lock["profiles"]:
        raise VerificationError("profile is not locked: %s" % profile_name)
    receipt_path = _regular_file(workspace / RECEIPT_RELATIVE, "GLIM receipt")
    lock_copy = _regular_file(workspace / LOCK_COPY_RELATIVE, "installed GLIM lock")
    try:
        receipt = json.loads(receipt_path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise VerificationError("invalid GLIM receipt: %s" % exc) from exc
    if not isinstance(receipt, dict) or receipt.get("schema") != RECEIPT_SCHEMA:
        raise VerificationError("unsupported GLIM receipt schema")
    lock_hash = _sha256(Path(lock_path))
    if _sha256(lock_copy) != lock_hash or receipt.get("lockSha256") != lock_hash:
        raise VerificationError("installed GLIM lock differs from repository lock")
    if receipt.get("profile") != profile_name:
        raise VerificationError("installed GLIM profile differs from requested profile")
    expected_platform = {
        "machine": platform.machine(),
        "rosDistro": lock["platform"]["rosDistro"],
        "operatingSystem": lock["platform"]["operatingSystem"],
    }
    if receipt.get("platform") != expected_platform:
        raise VerificationError("installed GLIM platform differs from requested lock")
    expected_roots = {
        "workspace": str(workspace),
        "dependencyPrefix": str(dependency_prefix),
        "config": str(config_root),
    }
    if receipt.get("roots") != expected_roots:
        raise VerificationError("GLIM installation roots differ from the receipt")
    components = receipt.get("components")
    if not isinstance(components, dict) or set(components) != set(lock["components"]):
        raise VerificationError("GLIM receipt component set is incomplete")
    for name, component in lock["components"].items():
        installed = components.get(name)
        if (
            not isinstance(installed, dict)
            or installed.get("commit") != component["commit"]
        ):
            raise VerificationError("GLIM receipt commit mismatch: %s" % name)

    source_records = receipt.get("sourceCompatibility")
    if not isinstance(source_records, list):
        raise VerificationError("GLIM receipt has no source compatibility proof")
    expected_source_contract = {
        (component, relative): {
            "tokenSetSha256": _token_set_sha256(tokens),
            "tokenCount": len(tokens),
        }
        for component, files in lock["sourceCompatibilityContract"].items()
        for relative, tokens in files.items()
    }
    observed_source_contract = {}
    for record in source_records:
        if not isinstance(record, dict):
            raise VerificationError("invalid GLIM source compatibility receipt")
        key = (str(record.get("component", "")), str(record.get("path", "")))
        source_hash = str(record.get("sourceSha256", ""))
        try:
            source_size = int(record.get("sourceSize", 0))
            token_count = int(record.get("tokenCount", 0))
        except (TypeError, ValueError) as exc:
            raise VerificationError(
                "invalid GLIM source compatibility measurement"
            ) from exc
        if (
            key in observed_source_contract
            or len(source_hash) != 64
            or any(character not in "0123456789abcdef" for character in source_hash)
            or source_size <= 0
        ):
            raise VerificationError("invalid GLIM source compatibility measurement")
        observed_source_contract[key] = {
            "tokenSetSha256": str(record.get("tokenSetSha256", "")),
            "tokenCount": token_count,
        }
    if observed_source_contract != expected_source_contract:
        raise VerificationError("GLIM source compatibility proof changed")

    measured = _measure_artifacts(lock, workspace, config_root)
    recorded = receipt.get("artifacts")
    if not isinstance(recorded, list) or recorded != measured:
        raise VerificationError("GLIM installation artifacts changed after sealing")
    required_config = set(lock["runtimeContract"]["requiredConfigFiles"])
    actual_config = set()
    for path in config_root.rglob("*"):
        if path.is_symlink() or (not path.is_file() and not path.is_dir()):
            raise VerificationError("GLIM config contains a symlink or special file")
        if path.is_file():
            actual_config.add(str(path.relative_to(config_root)))
    if actual_config != required_config:
        raise VerificationError("GLIM config tree differs from the locked file set")
    return {
        "schema": "go2.glim_installation_verification.v1",
        "verified": True,
        "profile": profile_name,
        "lockSha256": lock_hash,
        "workspace": str(workspace),
        "dependencyPrefix": str(dependency_prefix),
        "config": str(config_root),
        "artifactCount": len(measured),
    }


def runtime_probe(
    *,
    workspace: Path,
    dependency_prefix: Path,
    ros2_executable: str,
    expected_ros_distro: str = "humble",
) -> Dict[str, Any]:
    workspace = _absolute_directory(workspace, "workspace")
    dependency_prefix = _absolute_directory(dependency_prefix, "dependency prefix")
    if os.environ.get("ROS_DISTRO") != expected_ros_distro:
        raise VerificationError(
            "runtime probe requires sourced ROS 2 %s" % expected_ros_distro
        )
    expected_prefix = str((workspace / "install").resolve())
    prefix = subprocess.run(
        [ros2_executable, "pkg", "prefix", "glim_ros"],
        check=False,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    if prefix.returncode != 0 or prefix.stdout.strip() != expected_prefix:
        raise VerificationError("ROS resolves glim_ros outside the locked workspace")
    executables = subprocess.run(
        [ros2_executable, "pkg", "executables", "glim_ros"],
        check=False,
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    if executables.returncode != 0:
        raise VerificationError("ROS cannot enumerate glim_ros executables")
    discovered = {
        line.split(maxsplit=1)[1]
        for line in executables.stdout.splitlines()
        if len(line.split(maxsplit=1)) == 2 and line.split(maxsplit=1)[0] == "glim_ros"
    }
    required = {"glim_rosbag", "offline_viewer", "map_editor"}
    if not required.issubset(discovered):
        raise VerificationError("ROS cannot resolve all required GLIM executables")
    for executable in sorted(required):
        path = workspace / "install/lib/glim_ros" / executable
        linked = subprocess.run(
            ["ldd", str(path)],
            check=False,
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
        )
        if linked.returncode != 0 or "not found" in linked.stdout:
            raise VerificationError("unresolved shared library for %s" % executable)
    return {
        "runtimeProbe": True,
        "rosDistro": expected_ros_distro,
        "packagePrefix": expected_prefix,
        "dependencyPrefix": str(dependency_prefix),
        "executables": sorted(required),
    }


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    subparsers = parser.add_subparsers(dest="command", required=True)
    for name in ("seal", "verify"):
        command = subparsers.add_parser(name)
        command.add_argument("--lock", type=Path, required=True)
        command.add_argument("--workspace", type=Path, required=True)
        command.add_argument("--dependency-prefix", type=Path, required=True)
        command.add_argument("--config-root", type=Path, required=True)
        command.add_argument("--profile", choices=("cpu", "gpu"), required=True)
        if name == "seal":
            command.add_argument(
                "--source",
                action="append",
                default=[],
                help="locked component source as name=/absolute/path",
            )
        else:
            command.add_argument("--runtime-probe", action="store_true")
            command.add_argument("--ros2", default="ros2")
    return parser


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        if args.command == "seal":
            result = seal_installation(
                lock_path=args.lock,
                workspace=args.workspace,
                dependency_prefix=args.dependency_prefix,
                config_root=args.config_root,
                profile_name=args.profile,
                source_roots=_parse_sources(args.source),
            )
        else:
            lock = load_lock(args.lock)
            result = verify_installation(
                lock_path=args.lock,
                workspace=args.workspace,
                dependency_prefix=args.dependency_prefix,
                config_root=args.config_root,
                profile_name=args.profile,
            )
            if args.runtime_probe:
                result.update(
                    runtime_probe(
                        workspace=args.workspace,
                        dependency_prefix=args.dependency_prefix,
                        ros2_executable=args.ros2,
                        expected_ros_distro=lock["platform"]["rosDistro"],
                    )
                )
        print(json.dumps(result, ensure_ascii=False, sort_keys=True, indent=2))
        return 0
    except VerificationError as exc:
        print("GLIM installation verification failed: %s" % exc, file=sys.stderr)
        return 78


if __name__ == "__main__":
    raise SystemExit(main())
