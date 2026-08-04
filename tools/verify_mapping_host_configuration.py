#!/usr/bin/env python3
"""Validate one production mapping-host configuration without evaluating shell."""

from __future__ import annotations

import argparse
import ipaddress
import json
import os
import platform
import re
import stat
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, Iterable, Mapping, Sequence, Set


CANONICAL_REPOSITORY = "/opt/go2/gogoguard_dog_go2_real_code"
ENVIRONMENT_SCHEMA = "go2.mapping_host_configuration.v1"
SAFE_KEY = re.compile(
    r"^(?:GO2_[A-Z0-9_]+|ROS_DOMAIN_ID|RMW_IMPLEMENTATION|CYCLONEDDS_URI)$"
)
SAFE_VALUE = re.compile(r"^[A-Za-z0-9_./:@,+%-]+$")
REMOTE_IDENTITY = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.:-]{0,254}$")
TOKEN = re.compile(r"^[A-Za-z0-9._~+/=-]{32,512}$")
SCOPES = frozenset({"site", "mount", "acquisition", "release", "rollout", "all"})

REQUIRED_KEYS = frozenset(
    {
        "GO2_REPOSITORY_ROOT",
        "GO2_MAPPING_PYTHON_ROOT",
        "GO2_MAPPING_PYTHON",
        "GO2_ROS_SETUP",
        "GO2_GLIM_SETUP",
        "GO2_GLIM_WORKSPACE",
        "GO2_GLIM_DEPENDENCY_PREFIX",
        "GO2_ANALYSIS_SETUP",
        "GO2_ANALYSIS_WORKSPACE",
        "GO2_GLIM_CONFIG",
        "GO2_GLIM_PROFILE",
        "GO2_ROS2_EXECUTABLE",
        "GO2_POTREE_CONVERTER_ROOT",
        "GO2_POTREE_CONVERTER",
        "GO2_GEOSPATIAL_ROOT",
        "GO2_PDAL",
        "GO2_GDAL_TRANSLATE",
        "GO2_STABILITY_EXTRACTOR",
        "GO2_MAPPING_POLL_INTERVAL_S",
        "GO2_MAPPING_SOURCE_READY_TIMEOUT_S",
        "GO2_MAPPING_PREFLIGHT_LEASE_S",
        "GO2_MOUNT_CALIBRATION_ROOT",
        "GO2_MOUNT_CALIBRATION_POLL_INTERVAL_S",
        "GO2_SITE_CONSOLE_BIND",
        "GO2_SITE_CONSOLE_TOKEN_FILE",
        "GO2_SITE_CONSOLE_NODE_ROOT",
        "GO2_SITE_CONSOLE_STATIC_ROOT",
        "GO2_ROBOT_HOST",
        "GO2_ROBOT_USER",
        "GO2_ROBOT_SSH_PORT",
        "GO2_ROBOT_MAPPING_MODE_COMMAND",
        "GO2_ROBOT_RECORDER_COMMAND",
        "GO2_ROBOT_CAPTURE_ROOT",
        "GO2_ROBOT_MOUNT_CALIBRATION_COMMAND",
        "GO2_ROBOT_MOUNT_CALIBRATION_ROOT",
        "GO2_ROBOT_MAP_ROOT",
        "GO2_ROBOT_WORKSPACE",
        "GO2_ROBOT_ID",
        "GO2_LIDAR_SENSOR_ID",
        "ROS_DOMAIN_ID",
        "RMW_IMPLEMENTATION",
        "CYCLONEDDS_URI",
    }
)

PATH_KEYS = frozenset(
    {
        "GO2_REPOSITORY_ROOT",
        "GO2_MAPPING_PYTHON_ROOT",
        "GO2_MAPPING_PYTHON",
        "GO2_ROS_SETUP",
        "GO2_GLIM_SETUP",
        "GO2_GLIM_WORKSPACE",
        "GO2_GLIM_DEPENDENCY_PREFIX",
        "GO2_ANALYSIS_SETUP",
        "GO2_ANALYSIS_WORKSPACE",
        "GO2_GLIM_CONFIG",
        "GO2_ROS2_EXECUTABLE",
        "GO2_POTREE_CONVERTER_ROOT",
        "GO2_POTREE_CONVERTER",
        "GO2_GEOSPATIAL_ROOT",
        "GO2_PDAL",
        "GO2_GDAL_TRANSLATE",
        "GO2_STABILITY_EXTRACTOR",
        "GO2_SITE_CONSOLE_TOKEN_FILE",
        "GO2_SITE_CONSOLE_NODE_ROOT",
        "GO2_SITE_CONSOLE_STATIC_ROOT",
        "GO2_ROBOT_MAPPING_MODE_COMMAND",
        "GO2_ROBOT_RECORDER_COMMAND",
        "GO2_ROBOT_CAPTURE_ROOT",
        "GO2_ROBOT_MOUNT_CALIBRATION_COMMAND",
        "GO2_ROBOT_MOUNT_CALIBRATION_ROOT",
        "GO2_ROBOT_MAP_ROOT",
        "GO2_ROBOT_WORKSPACE",
        "GO2_MOUNT_CALIBRATION_ROOT",
        "GO2_MOUNT_CALIBRATION",
    }
)


class ConfigurationError(ValueError):
    """A mapping-host environment cannot be used safely."""


def load_environment(path: Path, *, require_private: bool = False) -> Dict[str, str]:
    requested = Path(path)
    if requested.is_symlink() or not requested.is_file():
        raise ConfigurationError("environment must be a regular non-symlink file")
    if require_private and requested.stat().st_mode & 0o027:
        raise ConfigurationError(
            "installed environment must not be writable by group or accessible by others"
        )
    values: Dict[str, str] = {}
    for line_number, raw_line in enumerate(
        requested.read_text(encoding="utf-8").splitlines(), start=1
    ):
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        if "=" not in line:
            raise ConfigurationError("invalid environment line %d" % line_number)
        key, value = line.split("=", 1)
        if not SAFE_KEY.fullmatch(key):
            raise ConfigurationError("unsafe environment key on line %d" % line_number)
        if key in values:
            raise ConfigurationError("duplicate environment key: %s" % key)
        if not value or not SAFE_VALUE.fullmatch(value):
            raise ConfigurationError("unsafe or empty value for %s" % key)
        values[key] = value
    return values


def _absolute_path(value: str, label: str) -> Path:
    path = Path(value)
    if not path.is_absolute() or path == Path("/") or ".." in path.parts:
        raise ConfigurationError("%s must be one safe absolute path" % label)
    return path


def _require_relation(values: Mapping[str, str], key: str, expected: Path) -> None:
    if Path(values[key]) != expected:
        raise ConfigurationError("%s does not match its sealed installation root" % key)


def validate_values(values: Mapping[str, str]) -> Dict[str, object]:
    missing = sorted(REQUIRED_KEYS - set(values))
    if missing:
        raise ConfigurationError(
            "missing required environment keys: %s" % ", ".join(missing)
        )
    for key in PATH_KEYS & set(values):
        _absolute_path(values[key], key)
    if values["GO2_REPOSITORY_ROOT"] != CANONICAL_REPOSITORY:
        raise ConfigurationError(
            "GO2_REPOSITORY_ROOT must match the systemd service path"
        )
    if values["GO2_SITE_CONSOLE_TOKEN_FILE"] != "/etc/go2/site-console-ingest.token":
        raise ConfigurationError(
            "GO2_SITE_CONSOLE_TOKEN_FILE must use the protected /etc/go2 location"
        )

    mapping_python_root = Path(values["GO2_MAPPING_PYTHON_ROOT"])
    glim_workspace = Path(values["GO2_GLIM_WORKSPACE"])
    analysis_workspace = Path(values["GO2_ANALYSIS_WORKSPACE"])
    converter_root = Path(values["GO2_POTREE_CONVERTER_ROOT"])
    geospatial_root = Path(values["GO2_GEOSPATIAL_ROOT"])
    _require_relation(values, "GO2_MAPPING_PYTHON", mapping_python_root / "bin/python")
    _require_relation(values, "GO2_GLIM_SETUP", glim_workspace / "install/setup.bash")
    _require_relation(
        values, "GO2_ANALYSIS_SETUP", analysis_workspace / "install/setup.bash"
    )
    _require_relation(
        values, "GO2_POTREE_CONVERTER", converter_root / "bin/PotreeConverter"
    )
    _require_relation(values, "GO2_PDAL", geospatial_root / "bin/pdal")
    _require_relation(
        values, "GO2_GDAL_TRANSLATE", geospatial_root / "bin/gdal_translate"
    )

    if values["GO2_GLIM_PROFILE"] not in {"cpu", "gpu"}:
        raise ConfigurationError("GO2_GLIM_PROFILE must be cpu or gpu")
    if values["RMW_IMPLEMENTATION"] != "rmw_cyclonedds_cpp":
        raise ConfigurationError("mapping host must use rmw_cyclonedds_cpp")
    if values["CYCLONEDDS_URI"] != "file:///etc/go2/cyclonedds-mapping.xml":
        raise ConfigurationError(
            "CYCLONEDDS_URI must select the generated dedicated-interface file"
        )
    try:
        domain_id = int(values["ROS_DOMAIN_ID"])
        ssh_port = int(values["GO2_ROBOT_SSH_PORT"])
        poll_interval = float(values["GO2_MAPPING_POLL_INTERVAL_S"])
        ready_timeout = float(values["GO2_MAPPING_SOURCE_READY_TIMEOUT_S"])
        preflight_lease = float(values["GO2_MAPPING_PREFLIGHT_LEASE_S"])
        mount_poll_interval = float(
            values["GO2_MOUNT_CALIBRATION_POLL_INTERVAL_S"]
        )
    except ValueError as exc:
        raise ConfigurationError("numeric mapping-host setting is invalid") from exc
    if not 0 <= domain_id <= 232:
        raise ConfigurationError("ROS_DOMAIN_ID must be within [0, 232]")
    if not 1 <= ssh_port <= 65535:
        raise ConfigurationError("GO2_ROBOT_SSH_PORT is invalid")
    if not 0.25 <= poll_interval <= 60.0:
        raise ConfigurationError(
            "GO2_MAPPING_POLL_INTERVAL_S must be within [0.25, 60]"
        )
    if not 15.0 <= ready_timeout <= 300.0:
        raise ConfigurationError(
            "GO2_MAPPING_SOURCE_READY_TIMEOUT_S must be within [15, 300]"
        )
    if not 60.0 <= preflight_lease <= 3600.0:
        raise ConfigurationError(
            "GO2_MAPPING_PREFLIGHT_LEASE_S must be within [60, 3600]"
        )
    if not 0.25 <= mount_poll_interval <= 10.0:
        raise ConfigurationError(
            "GO2_MOUNT_CALIBRATION_POLL_INTERVAL_S must be within [0.25, 10]"
        )

    try:
        bind = ipaddress.ip_address(values["GO2_SITE_CONSOLE_BIND"])
    except ValueError as exc:
        raise ConfigurationError(
            "GO2_SITE_CONSOLE_BIND must be a literal field IPv4 address"
        ) from exc
    if (
        bind.version != 4
        or bind.is_unspecified
        or bind.is_loopback
        or bind.is_multicast
    ):
        raise ConfigurationError(
            "GO2_SITE_CONSOLE_BIND must be a non-loopback unicast IPv4 address"
        )
    if not REMOTE_IDENTITY.fullmatch(values["GO2_ROBOT_HOST"]):
        raise ConfigurationError("GO2_ROBOT_HOST is invalid")
    if not REMOTE_IDENTITY.fullmatch(values["GO2_ROBOT_USER"]):
        raise ConfigurationError("GO2_ROBOT_USER is invalid")
    if values["GO2_ROBOT_HOST"] == values["GO2_SITE_CONSOLE_BIND"]:
        raise ConfigurationError("robot host and mapping-host bind address must differ")

    if not REMOTE_IDENTITY.fullmatch(values["GO2_ROBOT_ID"]):
        raise ConfigurationError("GO2_ROBOT_ID is invalid")
    if not REMOTE_IDENTITY.fullmatch(values["GO2_LIDAR_SENSOR_ID"]):
        raise ConfigurationError("GO2_LIDAR_SENSOR_ID is invalid")
    if values["GO2_MOUNT_CALIBRATION_ROOT"] != "/data/go2/mount-calibration":
        raise ConfigurationError(
            "GO2_MOUNT_CALIBRATION_ROOT must use /data/go2/mount-calibration"
        )
    if values["GO2_ROBOT_MOUNT_CALIBRATION_COMMAND"] != (
        "/usr/local/sbin/go2-mount-calibration-capture"
    ):
        raise ConfigurationError(
            "GO2_ROBOT_MOUNT_CALIBRATION_COMMAND must use the installed helper"
        )
    if values["GO2_ROBOT_MAPPING_MODE_COMMAND"] != (
        "/home/unitree/go2_fastlio_ws/scripts/control_mapping_mode.sh"
    ):
        raise ConfigurationError(
            "GO2_ROBOT_MAPPING_MODE_COMMAND must use the fixed robot helper"
        )
    if values["GO2_ROBOT_RECORDER_COMMAND"] != (
        "/home/unitree/go2_fastlio_ws/scripts/control_mapping_recording.sh"
    ):
        raise ConfigurationError(
            "GO2_ROBOT_RECORDER_COMMAND must use the fixed robot helper"
        )
    if values["GO2_ROBOT_CAPTURE_ROOT"] != "/data/go2/mapping-captures":
        raise ConfigurationError(
            "GO2_ROBOT_CAPTURE_ROOT must use /data/go2/mapping-captures"
        )
    configured_calibration = "GO2_MOUNT_CALIBRATION" in values
    if configured_calibration:
        mount_path = Path(values["GO2_MOUNT_CALIBRATION"])
        try:
            mount_path.relative_to("/etc/go2/calibration")
        except ValueError as exc:
            raise ConfigurationError(
                "GO2_MOUNT_CALIBRATION must stay under /etc/go2/calibration"
            ) from exc
    return {
        "schema": ENVIRONMENT_SCHEMA,
        "repositoryRoot": values["GO2_REPOSITORY_ROOT"],
        "mappingProfile": values["GO2_GLIM_PROFILE"],
        "fieldBind": str(bind),
        "robot": "%s@%s:%d"
        % (values["GO2_ROBOT_USER"], values["GO2_ROBOT_HOST"], ssh_port),
        "calibrationConfigured": configured_calibration,
    }


def _regular_file(path: Path, label: str, *, executable: bool = False) -> Path:
    if path.is_symlink() or not path.is_file():
        raise ConfigurationError("%s is missing or is not a regular file" % label)
    if executable and not os.access(path, os.X_OK):
        raise ConfigurationError("%s is not executable" % label)
    return path


def _directory(path: Path, label: str) -> Path:
    if path.is_symlink() or not path.is_dir():
        raise ConfigurationError("%s is missing or is not a regular directory" % label)
    return path


def _writable_directory(path: Path, label: str) -> Path:
    directory = _directory(path, label)
    if not os.access(directory, os.W_OK | os.X_OK):
        raise ConfigurationError("%s is not writable by the mapping service" % label)
    return directory


def _runtime_platform() -> None:
    if platform.system() != "Linux" or platform.machine() != "x86_64":
        raise ConfigurationError("complete mapping host requires Linux x86_64")
    release = {}
    for line in Path("/etc/os-release").read_text(encoding="utf-8").splitlines():
        if "=" in line:
            key, value = line.split("=", 1)
            release[key] = value.strip().strip('"')
    if release.get("ID") != "ubuntu" or release.get("VERSION_ID") != "22.04":
        raise ConfigurationError("complete mapping host requires Ubuntu 22.04")


def _assigned_ipv4_addresses() -> Set[str]:
    try:
        completed = subprocess.run(
            ["ip", "-j", "-4", "address", "show"],
            check=True,
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            timeout=5.0,
        )
        interfaces = json.loads(completed.stdout)
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        raise ConfigurationError("cannot inspect mapping-host IPv4 addresses") from exc
    return {
        str(address.get("local"))
        for interface in interfaces
        for address in interface.get("addr_info", [])
        if address.get("family") == "inet" and address.get("local")
    }


def _verify_token(path: Path) -> None:
    token_path = _regular_file(path, "Site Console ingest token")
    if stat.S_IMODE(token_path.stat().st_mode) not in {0o400, 0o600}:
        raise ConfigurationError(
            "Site Console ingest token must have mode 0400 or 0600"
        )
    if not TOKEN.fullmatch(token_path.read_text(encoding="utf-8").strip()):
        raise ConfigurationError("Site Console ingest token is invalid")


def _verify_cyclonedds(values: Mapping[str, str]) -> None:
    uri = values["CYCLONEDDS_URI"]
    path = _regular_file(Path(uri.removeprefix("file://")), "CycloneDDS configuration")
    if path.stat().st_mode & 0o022:
        raise ConfigurationError(
            "CycloneDDS configuration must not be writable by group or others"
        )
    try:
        root = ET.parse(path).getroot()
    except (OSError, ET.ParseError) as exc:
        raise ConfigurationError("CycloneDDS configuration is invalid XML") from exc
    namespace = "{https://cdds.io/config}"
    if root.tag != namespace + "CycloneDDS":
        raise ConfigurationError("CycloneDDS configuration namespace is invalid")
    domains = root.findall(namespace + "Domain")
    if len(domains) != 1 or domains[0].get("Id") != "any":
        raise ConfigurationError("CycloneDDS configuration must contain one any domain")
    general = domains[0].find(namespace + "General")
    if general is None:
        raise ConfigurationError("CycloneDDS configuration has no General section")
    interfaces = general.findall(
        namespace + "Interfaces/" + namespace + "NetworkInterface"
    )
    if (
        len(interfaces) != 1
        or interfaces[0].get("address") != values["GO2_SITE_CONSOLE_BIND"]
        or interfaces[0].get("presence_required") != "true"
        or set(interfaces[0].attrib) != {"address", "presence_required"}
    ):
        raise ConfigurationError(
            "CycloneDDS must bind exactly the configured, presence-required field IPv4"
        )
    allow_multicast = general.find(namespace + "AllowMulticast")
    dont_route = general.find(namespace + "DontRoute")
    if (
        allow_multicast is None
        or (allow_multicast.text or "").strip() != "spdp"
        or dont_route is None
        or (dont_route.text or "").strip() != "true"
    ):
        raise ConfigurationError(
            "CycloneDDS must use discovery-only multicast and refuse routed DDS traffic"
        )


def render_cyclonedds(template_path: Path, output_path: Path, address: str) -> Dict[str, str]:
    template_path = _regular_file(Path(template_path), "CycloneDDS template")
    output_path = Path(output_path)
    if output_path.is_symlink() or not output_path.is_absolute() or output_path == Path("/"):
        raise ConfigurationError("CycloneDDS output must be one safe absolute path")
    if output_path.parent.is_symlink() or not output_path.parent.is_dir():
        raise ConfigurationError("CycloneDDS output parent must be a regular directory")
    try:
        field_address = ipaddress.ip_address(address)
    except ValueError as exc:
        raise ConfigurationError("CycloneDDS field bind is not an IPv4 address") from exc
    if (
        field_address.version != 4
        or field_address.is_unspecified
        or field_address.is_loopback
        or field_address.is_multicast
    ):
        raise ConfigurationError("CycloneDDS field bind must be unicast and non-loopback")
    template = template_path.read_text(encoding="utf-8")
    if template.count("__GO2_FIELD_BIND__") != 1:
        raise ConfigurationError("CycloneDDS template placeholder is invalid")
    payload = template.replace("__GO2_FIELD_BIND__", str(field_address))
    try:
        ET.fromstring(payload)
    except ET.ParseError as exc:
        raise ConfigurationError("rendered CycloneDDS configuration is invalid XML") from exc
    descriptor, temporary = tempfile.mkstemp(
        prefix=".cyclonedds.", dir=str(output_path.parent)
    )
    temporary_path = Path(temporary)
    try:
        with os.fdopen(descriptor, "w", encoding="utf-8") as handle:
            handle.write(payload)
            handle.flush()
            os.fsync(handle.fileno())
        temporary_path.chmod(0o644)
        os.replace(temporary_path, output_path)
    finally:
        if temporary_path.exists():
            temporary_path.unlink()
    return {"path": str(output_path), "address": str(field_address)}


def _verify_ssh(values: Mapping[str, str], service_home: Path) -> None:
    home = _directory(service_home, "mapping service home")
    expected_uid = home.stat().st_uid
    ssh_root = _directory(service_home / ".ssh", "mapping service SSH directory")
    if stat.S_IMODE(ssh_root.stat().st_mode) != 0o700:
        raise ConfigurationError("mapping service SSH directory must have mode 0700")
    if ssh_root.stat().st_uid != expected_uid or not os.access(
        ssh_root, os.R_OK | os.X_OK
    ):
        raise ConfigurationError("mapping service cannot access its SSH directory")
    known_hosts = _regular_file(ssh_root / "known_hosts", "mapping service known_hosts")
    if known_hosts.stat().st_mode & 0o022:
        raise ConfigurationError(
            "mapping service known_hosts must not be writable by group or others"
        )
    if known_hosts.stat().st_uid != expected_uid or not os.access(
        known_hosts, os.R_OK
    ):
        raise ConfigurationError("mapping service cannot read its known_hosts")
    lookup = values["GO2_ROBOT_HOST"]
    if int(values["GO2_ROBOT_SSH_PORT"]) != 22:
        lookup = "[%s]:%s" % (lookup, values["GO2_ROBOT_SSH_PORT"])
    try:
        found = subprocess.run(
            ["ssh-keygen", "-F", lookup, "-f", str(known_hosts)],
            check=False,
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            timeout=5.0,
        )
    except (OSError, subprocess.SubprocessError) as exc:
        raise ConfigurationError("cannot inspect mapping service known_hosts") from exc
    if found.returncode != 0 or not found.stdout.strip():
        raise ConfigurationError(
            "robot host key is not pinned in mapping service known_hosts"
        )
    identities = []
    for name in ("id_ed25519", "id_ecdsa", "id_rsa"):
        candidate = ssh_root / name
        if candidate.exists() or candidate.is_symlink():
            _regular_file(candidate, "mapping service SSH identity")
            if stat.S_IMODE(candidate.stat().st_mode) not in {0o400, 0o600}:
                raise ConfigurationError(
                    "mapping service SSH identity must have mode 0400 or 0600"
                )
            if candidate.stat().st_uid != expected_uid or not os.access(
                candidate, os.R_OK
            ):
                raise ConfigurationError("mapping service cannot read its SSH identity")
            identities.append(candidate)
    if not identities:
        raise ConfigurationError("mapping service has no default SSH identity")


def verify_runtime(
    values: Mapping[str, str], *, scope: str, service_home: Path
) -> Dict[str, object]:
    if scope not in SCOPES:
        raise ConfigurationError("unsupported verification scope")
    _runtime_platform()
    repository = _directory(Path(values["GO2_REPOSITORY_ROOT"]), "repository root")
    _regular_file(
        repository / "tools/verify_mapping_host_configuration.py",
        "configuration verifier",
    )
    _directory(Path(values["GO2_MAPPING_PYTHON_ROOT"]), "mapping Python root")
    _regular_file(Path(values["GO2_MAPPING_PYTHON"]), "mapping Python", executable=True)
    _verify_cyclonedds(values)

    data_directories = {
        "site": {
            "site-console",
            "mount-calibration",
            "mapping-intake",
            "captures",
            "maps",
            "release",
        },
        "mount": {"mount-calibration"},
        "acquisition": {
            "site-console",
            "mount-calibration",
            "mapping-intake",
            "captures",
            "mapping-jobs",
            "maps",
        },
        "release": {"maps", "release", "validation-inputs"},
        "rollout": {"maps", "release"},
        "all": {
            "site-console",
            "mapping-intake",
            "captures",
            "mapping-jobs",
            "maps",
            "release",
            "validation-inputs",
            "acceptance",
        },
    }
    for name in data_directories[scope]:
        _writable_directory(Path("/data/go2") / name, "/data/go2/%s" % name)

    if scope in {"site", "acquisition", "all"}:
        if values["GO2_SITE_CONSOLE_BIND"] not in _assigned_ipv4_addresses():
            raise ConfigurationError(
                "GO2_SITE_CONSOLE_BIND is not assigned to this computer"
            )
        _verify_token(Path(values["GO2_SITE_CONSOLE_TOKEN_FILE"]))
        _directory(
            Path(values["GO2_SITE_CONSOLE_STATIC_ROOT"]), "Site Console frontend"
        )
    if scope in {"acquisition", "all"}:
        for key in (
            "GO2_GLIM_WORKSPACE",
            "GO2_GLIM_DEPENDENCY_PREFIX",
            "GO2_GLIM_CONFIG",
            "GO2_ANALYSIS_WORKSPACE",
            "GO2_POTREE_CONVERTER_ROOT",
            "GO2_GEOSPATIAL_ROOT",
        ):
            _directory(Path(values[key]), key)
        for key in (
            "GO2_ROS_SETUP",
            "GO2_GLIM_SETUP",
            "GO2_ANALYSIS_SETUP",
            "GO2_ROS2_EXECUTABLE",
            "GO2_POTREE_CONVERTER",
            "GO2_PDAL",
            "GO2_GDAL_TRANSLATE",
            "GO2_STABILITY_EXTRACTOR",
        ):
            _regular_file(
                Path(values[key]),
                key,
                executable=key
                not in {"GO2_ROS_SETUP", "GO2_GLIM_SETUP", "GO2_ANALYSIS_SETUP"},
            )
    if scope in {"mount", "acquisition", "rollout", "all"}:
        _verify_ssh(values, service_home)
    if scope in {"acquisition", "rollout", "all"} and not all(
        values.get(key)
        for key in ("GO2_MOUNT_CALIBRATION", "GO2_ROBOT_ID", "GO2_LIDAR_SENSOR_ID")
    ):
        raise ConfigurationError(
            "%s requires validated mount calibration and hardware identities" % scope
        )
    if values.get("GO2_MOUNT_CALIBRATION"):
        _regular_file(Path(values["GO2_MOUNT_CALIBRATION"]), "mount calibration")
    return {"runtimeVerified": True, "scope": scope, "serviceHome": str(service_home)}


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("command", choices=("verify", "value", "render-cyclonedds"))
    parser.add_argument("--env", type=Path)
    parser.add_argument("--scope", choices=sorted(SCOPES), default="all")
    parser.add_argument(
        "--service-home", type=Path, default=Path("/var/lib/go2mapping")
    )
    parser.add_argument("--runtime", action="store_true")
    parser.add_argument("--key")
    parser.add_argument("--template", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--address")
    args = parser.parse_args(argv)
    try:
        if args.command == "render-cyclonedds":
            if args.template is None or args.output is None or not args.address:
                raise ConfigurationError(
                    "render-cyclonedds requires template, output, and address"
                )
            print(
                json.dumps(
                    render_cyclonedds(args.template, args.output, args.address),
                    ensure_ascii=False,
                    sort_keys=True,
                    indent=2,
                )
            )
            return 0
        if args.env is None:
            raise ConfigurationError("verify/value requires --env")
        values = load_environment(args.env, require_private=args.runtime)
        if args.command == "value":
            if not args.key or args.key not in values:
                raise ConfigurationError("requested environment key is unavailable")
            print(values[args.key])
            return 0
        result = validate_values(values)
        if args.runtime:
            result.update(
                verify_runtime(values, scope=args.scope, service_home=args.service_home)
            )
    except (ConfigurationError, OSError) as exc:
        parser.error(str(exc))
    print(json.dumps(result, ensure_ascii=False, sort_keys=True, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
