"""Guarded switch between the robot's daily runtime and mapping source.

The field browser never owns SSH or ROS processes.  The durable acquisition
worker calls this controller, which can issue only the installed, fixed robot
mode command and then proves that the dedicated mapping topics are visible on
the mapping host.
"""

from __future__ import annotations

import json
import math
import re
import shlex
import shutil
import subprocess
import time
from pathlib import Path, PurePosixPath
from typing import Any, Dict, Mapping, Optional, Sequence


REMOTE_IDENTITY = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.:-]{0,254}$")
RECEIPT_SCHEMA = "go2.robot_mapping_mode.v1"
REQUIRED_MAPPING_TOPICS = {
    "/mapping/livox/lidar": "sensor_msgs/msg/PointCloud2",
    "/mapping/livox/imu": "sensor_msgs/msg/Imu",
    "/mapping/acquisition_pass": "std_msgs/msg/String",
    "/Odometry": "nav_msgs/msg/Odometry",
}
ACTIVITY_SAMPLE_COUNT = 2
MINIMUM_LIVOX_GRAVITY_G = 0.50
MAXIMUM_LIVOX_GRAVITY_G = 1.50


class MappingModeError(RuntimeError):
    pass


def _yaml_scalar(sample: str, name: str) -> str:
    """Read one simple scalar from ``ros2 topic echo`` output.

    This deliberately supports only the small scalar subset emitted for ROS
    frame IDs.  Pulling in a permissive YAML loader for data received over DDS
    would add parsing surface without improving this fixed semantic gate.
    """

    match = re.search(
        r"(?m)^[ \t]*%s:[ \t]*['\"]?([^'\"\s]+)['\"]?[ \t]*$"
        % re.escape(name),
        str(sample),
    )
    return match.group(1) if match else ""


def _yaml_vector3(sample: str, name: str) -> tuple[float, float, float]:
    section = re.search(
        r"(?m)^%s:[ \t]*\n(?P<body>(?:[ \t]+[^\n]*(?:\n|$))+)"
        % re.escape(name),
        str(sample),
    )
    if section is None:
        raise MappingModeError("mapping IMU sample has no %s vector" % name)
    values = []
    for axis in "xyz":
        match = re.search(
            r"(?m)^[ \t]+%s:[ \t]*([^\s]+)[ \t]*$" % axis,
            section.group("body"),
        )
        try:
            value = float(match.group(1)) if match else math.nan
        except ValueError:
            value = math.nan
        if not math.isfinite(value):
            raise MappingModeError(
                "mapping IMU sample has a non-finite %s.%s" % (name, axis)
            )
        values.append(value)
    return (values[0], values[1], values[2])


def validate_mapping_source_samples(
    samples: Mapping[str, Sequence[str]],
) -> Dict[str, Any]:
    """Fail closed on frame identity and the Livox accelerometer unit.

    Livox Driver2 publishes the Mid-360 accelerometer in ``g`` and the locked
    GLIM config converts it with ``acc_scale=9.80665``.  A driver that already
    publishes m/s² would otherwise look alive but corrupt every mapping job.
    """

    if set(samples) != set(REQUIRED_MAPPING_TOPICS) or any(
        len(samples.get(topic, ())) < ACTIVITY_SAMPLE_COUNT
        for topic in REQUIRED_MAPPING_TOPICS
    ):
        raise MappingModeError("mapping semantic gate has incomplete samples")

    lidar_frames = [
        _yaml_scalar(sample, "frame_id")
        for sample in samples["/mapping/livox/lidar"]
    ]
    if any(frame != "lidar_link" for frame in lidar_frames):
        raise MappingModeError(
            "mapping LiDAR frame must be lidar_link: %s" % lidar_frames
        )
    lidar_layouts = []
    for sample in samples["/mapping/livox/lidar"]:
        try:
            width = int(_yaml_scalar(sample, "width"))
            height = int(_yaml_scalar(sample, "height"))
            point_step = int(_yaml_scalar(sample, "point_step"))
            row_step = int(_yaml_scalar(sample, "row_step"))
        except ValueError as exc:
            raise MappingModeError(
                "mapping LiDAR sample has an invalid PointCloud2 layout"
            ) from exc
        little_endian = _yaml_scalar(sample, "is_bigendian") == "false"
        if (
            width <= 0
            or height <= 0
            or point_step != 26
            or row_step != width * point_step
            or not little_endian
        ):
            raise MappingModeError(
                "mapping LiDAR must use little-endian 26-byte PointXYZRTLT"
            )
        lidar_layouts.append(
            {
                "width": width,
                "height": height,
                "pointStep": point_step,
                "rowStep": row_step,
            }
        )

    imu_frames = [
        _yaml_scalar(sample, "frame_id")
        for sample in samples["/mapping/livox/imu"]
    ]
    if any(frame != "lidar_imu" for frame in imu_frames):
        raise MappingModeError(
            "mapping IMU frame must be lidar_imu: %s" % imu_frames
        )
    imu_norms_g = []
    for sample in samples["/mapping/livox/imu"]:
        acceleration = _yaml_vector3(sample, "linear_acceleration")
        norm = math.sqrt(sum(value * value for value in acceleration))
        if not MINIMUM_LIVOX_GRAVITY_G <= norm <= MAXIMUM_LIVOX_GRAVITY_G:
            raise MappingModeError(
                "mapping IMU acceleration norm %.6f is not Livox g units"
                % norm
            )
        imu_norms_g.append(norm)

    odometry_frames = [
        {
            "parent": _yaml_scalar(sample, "frame_id"),
            "child": _yaml_scalar(sample, "child_frame_id"),
        }
        for sample in samples["/Odometry"]
    ]
    if any(
        record != {"parent": "odom", "child": "base_link"}
        for record in odometry_frames
    ):
        raise MappingModeError(
            "mapping odometry frame must be odom -> base_link: %s"
            % odometry_frames
        )

    return {
        "schema": "go2.mapping_source_semantics.v1",
        "passed": True,
        "sampleCount": ACTIVITY_SAMPLE_COUNT,
        "lidarFrame": "lidar_link",
        "lidarLayout": "PointXYZRTLT",
        "lidarPointStep": 26,
        "lidarLittleEndian": True,
        "lidarObservedLayouts": lidar_layouts,
        "imuFrame": "lidar_imu",
        "odometryFrame": "odom",
        "odometryChildFrame": "base_link",
        "imuAccelerationUnit": "g",
        "imuAccelerationScaleToMps2": 9.80665,
        "imuAccelerationNormG": [round(value, 6) for value in imu_norms_g],
        "acceptedImuAccelerationNormG": [
            MINIMUM_LIVOX_GRAVITY_G,
            MAXIMUM_LIVOX_GRAVITY_G,
        ],
    }


def validate_mapping_source_readiness(value: Any) -> Dict[str, Any]:
    """Validate a complete readiness receipt before it can authorize rosbag."""

    if (
        not isinstance(value, dict)
        or value.get("schema") != "go2.mapping_source_readiness.v1"
    ):
        raise MappingModeError("mapping source returned an invalid readiness receipt")
    if value.get("topics") != REQUIRED_MAPPING_TOPICS:
        raise MappingModeError("mapping source readiness has the wrong topic contract")
    activity = value.get("activity")
    try:
        activity_valid = isinstance(activity, dict) and all(
            isinstance(activity.get(topic), dict)
            and int(activity[topic].get("sampleCount", 0))
            >= ACTIVITY_SAMPLE_COUNT
            for topic in REQUIRED_MAPPING_TOPICS
        )
    except (TypeError, ValueError):
        activity_valid = False
    if not activity_valid:
        raise MappingModeError(
            "mapping source readiness has no two-sample activity proof"
        )
    semantics = value.get("semantics")
    try:
        acceleration_scale = float(
            semantics.get("imuAccelerationScaleToMps2", 0.0)
        )
    except (AttributeError, TypeError, ValueError):
        acceleration_scale = math.nan
    if (
        not isinstance(semantics, dict)
        or semantics.get("schema") != "go2.mapping_source_semantics.v1"
        or semantics.get("passed") is not True
        or semantics.get("lidarFrame") != "lidar_link"
        or semantics.get("lidarLayout") != "PointXYZRTLT"
        or semantics.get("lidarPointStep") != 26
        or semantics.get("lidarLittleEndian") is not True
        or semantics.get("imuFrame") != "lidar_imu"
        or semantics.get("odometryFrame") != "odom"
        or semantics.get("odometryChildFrame") != "base_link"
        or semantics.get("imuAccelerationUnit") != "g"
        or not math.isclose(
            acceleration_scale, 9.80665, rel_tol=0.0, abs_tol=1e-9
        )
    ):
        raise MappingModeError("mapping source semantic proof is invalid")
    return dict(value)


def _remote_identity(value: str, label: str) -> str:
    normalized = str(value).strip()
    if not REMOTE_IDENTITY.fullmatch(normalized):
        raise MappingModeError("invalid %s" % label)
    return normalized


def _remote_executable(value: str) -> str:
    path = PurePosixPath(str(value))
    if (
        not path.is_absolute()
        or ".." in path.parts
        or any(character.isspace() for character in str(path))
    ):
        raise MappingModeError("robot mapping-mode command must be one absolute path")
    return str(path)


def _receipt(output: str, expected_action: str) -> Dict[str, Any]:
    for line in reversed(str(output).splitlines()):
        line = line.strip()
        if not line.startswith("{"):
            continue
        try:
            value = json.loads(line)
        except ValueError:
            continue
        if (
            isinstance(value, dict)
            and value.get("schema") == RECEIPT_SCHEMA
            and value.get("action") == expected_action
        ):
            return value
    raise MappingModeError("robot returned no valid mapping-mode receipt")


class SshRobotMappingModeController:
    """Call one fixed robot command and verify DDS topics on the mapping host."""

    def __init__(
        self,
        *,
        robot_host: str,
        robot_user: str = "unitree",
        ssh_port: int = 22,
        robot_command: str = (
            "/home/unitree/go2_fastlio_ws/scripts/control_mapping_mode.sh"
        ),
        ros2_executable: str = "/opt/ros/humble/bin/ros2",
        ready_timeout_s: float = 90.0,
        command_runner: Optional[Any] = None,
    ):
        self.robot_host = _remote_identity(robot_host, "robot host")
        self.robot_user = _remote_identity(robot_user, "robot user")
        if not 1 <= int(ssh_port) <= 65535:
            raise MappingModeError("robot SSH port is invalid")
        self.ssh_port = int(ssh_port)
        self.robot_command = _remote_executable(robot_command)
        requested_ros2 = str(ros2_executable)
        resolved_ros2 = (
            requested_ros2
            if Path(requested_ros2).is_absolute()
            else shutil.which(requested_ros2)
        )
        if not resolved_ros2 or not Path(resolved_ros2).is_absolute():
            raise MappingModeError("ros2 executable is unavailable")
        self.ros2_executable = str(Path(resolved_ros2))
        self.ready_timeout_s = float(ready_timeout_s)
        if (
            not math.isfinite(self.ready_timeout_s)
            or self.ready_timeout_s < 15.0
            or self.ready_timeout_s > 300.0
        ):
            raise MappingModeError("mapping readiness timeout must be within [15, 300]")
        self._run = command_runner or subprocess.run
        if command_runner is None and shutil.which("ssh") is None:
            raise MappingModeError("ssh executable is unavailable")

    def _ssh(self, action: str) -> Dict[str, Any]:
        if action not in {"enter", "exit", "status"}:
            raise MappingModeError("unsupported robot mapping-mode action")
        target = "%s@%s" % (self.robot_user, self.robot_host)
        remote = "%s %s" % (shlex.quote(self.robot_command), action)
        command = [
            "ssh",
            "-F",
            "/dev/null",
            "-p",
            str(self.ssh_port),
            "-o",
            "BatchMode=yes",
            "-o",
            "StrictHostKeyChecking=yes",
            "-o",
            "PasswordAuthentication=no",
            "-o",
            "KbdInteractiveAuthentication=no",
            "-o",
            "NumberOfPasswordPrompts=0",
            "-o",
            "IdentitiesOnly=yes",
            "-o",
            "ConnectTimeout=8",
            "-o",
            "ServerAliveInterval=5",
            "-o",
            "ServerAliveCountMax=3",
            target,
            remote,
        ]
        try:
            completed = self._run(
                command,
                check=True,
                text=True,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                timeout=min(self.ready_timeout_s, 45.0),
            )
        except subprocess.CalledProcessError as exc:
            detail = (exc.stderr or exc.stdout or str(exc)).strip()
            raise MappingModeError("robot mode command failed: %s" % detail[-2000:]) from exc
        except (OSError, subprocess.TimeoutExpired) as exc:
            raise MappingModeError("robot mode command unavailable: %s" % exc) from exc
        return _receipt(completed.stdout, action)

    def _topic_type(self, topic: str) -> str:
        try:
            completed = self._run(
                [self.ros2_executable, "topic", "type", topic],
                check=False,
                text=True,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                timeout=4.0,
            )
        except (OSError, subprocess.TimeoutExpired):
            return ""
        if completed.returncode != 0:
            return ""
        return completed.stdout.strip().splitlines()[0] if completed.stdout.strip() else ""

    def _topic_sample(self, topic: str, timeout_s: float) -> str:
        """Observe one live sample without serializing large point arrays."""

        try:
            completed = self._run(
                [
                    self.ros2_executable,
                    "topic",
                    "echo",
                    "--once",
                    "--no-arr",
                    "--qos-reliability",
                    "best_effort",
                    topic,
                ],
                check=False,
                text=True,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                timeout=max(0.25, float(timeout_s)),
            )
        except (OSError, subprocess.TimeoutExpired):
            return ""
        if completed.returncode != 0:
            return ""
        return completed.stdout.strip()

    def _wait_for_topics(self) -> Dict[str, str]:
        deadline = time.monotonic() + self.ready_timeout_s
        observed: Dict[str, str] = {}
        while time.monotonic() < deadline:
            observed = {
                topic: self._topic_type(topic) for topic in REQUIRED_MAPPING_TOPICS
            }
            if all(
                observed.get(topic) == expected
                for topic, expected in REQUIRED_MAPPING_TOPICS.items()
            ):
                return observed
            time.sleep(1.0)
        mismatch = [
            "%s=%s (expected %s)"
            % (topic, observed.get(topic) or "missing", expected)
            for topic, expected in REQUIRED_MAPPING_TOPICS.items()
            if observed.get(topic) != expected
        ]
        raise MappingModeError(
            "mapping topics did not become ready: %s" % "; ".join(mismatch)
        )

    def _wait_for_activity(self) -> tuple[Dict[str, Any], Dict[str, Any]]:
        """Prove every required topic produces fresh data twice.

        A ROS graph can retain a publisher and its type while the underlying
        sensor is stalled.  Two complete observation rounds make preflight a
        data-path check, not merely a topic-name check.  The second round also
        refreshes early observations after a slow FAST-LIO initialization.
        """

        deadline = time.monotonic() + self.ready_timeout_s
        observed: Dict[str, list] = {topic: [] for topic in REQUIRED_MAPPING_TOPICS}
        semantic_samples: Dict[str, list[str]] = {
            topic: [] for topic in REQUIRED_MAPPING_TOPICS
        }
        for round_index in range(ACTIVITY_SAMPLE_COUNT):
            for topic in REQUIRED_MAPPING_TOPICS:
                while True:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0.0:
                        counts = ", ".join(
                            "%s=%d" % (name, len(samples))
                            for name, samples in observed.items()
                        )
                        raise MappingModeError(
                            "mapping topics exist but live data was not observed twice: "
                            + counts
                        )
                    sample = self._topic_sample(topic, min(3.0, remaining))
                    if sample:
                        observed[topic].append(time.time())
                        semantic_samples[topic].append(sample)
                        break
                    time.sleep(min(0.25, max(0.0, deadline - time.monotonic())))
            if round_index + 1 < ACTIVITY_SAMPLE_COUNT:
                time.sleep(min(0.25, max(0.0, deadline - time.monotonic())))
        activity = {
            topic: {
                "sampleCount": len(samples),
                "firstObservedAt": samples[0],
                "lastObservedAt": samples[-1],
            }
            for topic, samples in observed.items()
        }
        return activity, validate_mapping_source_samples(semantic_samples)

    def enter(self) -> Dict[str, Any]:
        receipt = self._ssh("enter")
        if receipt.get("mappingActive") is not True:
            raise MappingModeError("robot did not enter mapping mode")
        if receipt.get("baseActive") is not False or receipt.get("runtimeActive") is not False:
            raise MappingModeError("daily runtime remained active during mapping mode")
        topics = self._wait_for_topics()
        activity, semantics = self._wait_for_activity()
        return validate_mapping_source_readiness({
            "schema": "go2.mapping_source_readiness.v1",
            "robotReceipt": receipt,
            "topics": topics,
            "activity": activity,
            "semantics": semantics,
            "readyAt": time.time(),
        })

    def status(self) -> Dict[str, Any]:
        receipt = self._ssh("status")
        for field in ("mappingActive", "baseActive", "runtimeActive"):
            if not isinstance(receipt.get(field), bool):
                raise MappingModeError("robot status receipt has invalid %s" % field)
        return {
            "schema": "go2.mapping_source_status.v1",
            "robotReceipt": receipt,
            "observedAt": time.time(),
        }

    def exit(self) -> Dict[str, Any]:
        receipt = self._ssh("exit")
        if receipt.get("mappingActive") is not False:
            raise MappingModeError("robot mapping mode remained active")
        if receipt.get("baseActive") is not True:
            raise MappingModeError("robot daily sensing runtime was not restored")
        return {
            "schema": "go2.mapping_source_exit.v1",
            "robotReceipt": receipt,
            "exitedAt": time.time(),
        }


class InProcessMappingModeController:
    """Explicit test/manual controller; production CLI never selects this."""

    def enter(self) -> Dict[str, Any]:
        now = time.time()
        return validate_mapping_source_readiness({
            "schema": "go2.mapping_source_readiness.v1",
            "mode": "prestarted",
            "topics": dict(REQUIRED_MAPPING_TOPICS),
            "activity": {
                topic: {
                    "sampleCount": ACTIVITY_SAMPLE_COUNT,
                    "firstObservedAt": now,
                    "lastObservedAt": now,
                }
                for topic in REQUIRED_MAPPING_TOPICS
            },
            "semantics": {
                "schema": "go2.mapping_source_semantics.v1",
                "passed": True,
                "mode": "prestarted-test-only",
                "sampleCount": ACTIVITY_SAMPLE_COUNT,
                "lidarFrame": "lidar_link",
                "lidarLayout": "PointXYZRTLT",
                "lidarPointStep": 26,
                "lidarLittleEndian": True,
                "lidarObservedLayouts": [
                    {
                        "width": 1,
                        "height": 1,
                        "pointStep": 26,
                        "rowStep": 26,
                    }
                ]
                * ACTIVITY_SAMPLE_COUNT,
                "imuFrame": "lidar_imu",
                "odometryFrame": "odom",
                "odometryChildFrame": "base_link",
                "imuAccelerationUnit": "g",
                "imuAccelerationScaleToMps2": 9.80665,
                "imuAccelerationNormG": [1.0] * ACTIVITY_SAMPLE_COUNT,
                "acceptedImuAccelerationNormG": [
                    MINIMUM_LIVOX_GRAVITY_G,
                    MAXIMUM_LIVOX_GRAVITY_G,
                ],
            },
            "readyAt": now,
        })

    def exit(self) -> Dict[str, Any]:
        return {
            "schema": "go2.mapping_source_exit.v1",
            "mode": "prestarted",
            "exitedAt": time.time(),
        }

    def status(self) -> Dict[str, Any]:
        return {
            "schema": "go2.mapping_source_status.v1",
            "mode": "prestarted",
            "robotReceipt": {
                "schema": RECEIPT_SCHEMA,
                "action": "status",
                "mappingActive": True,
                "baseActive": False,
                "runtimeActive": False,
            },
            "observedAt": time.time(),
        }
