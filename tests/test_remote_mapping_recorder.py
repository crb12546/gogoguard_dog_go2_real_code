import hashlib
import importlib.util
import json
import sqlite3
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PIPELINE_ROOT = ROOT / "services" / "go2_mapping_pipeline"
SITE_OPS_ROOT = ROOT / "src" / "go2_site_ops"
for dependency in (PIPELINE_ROOT, SITE_OPS_ROOT):
    if str(dependency) not in sys.path:
        sys.path.insert(0, str(dependency))

from go2_mapping_pipeline.remote_recorder import (  # noqa: E402
    SshRobotRecorderBackend,
)


SPEC = importlib.util.spec_from_file_location(
    "robot_mapping_recorder", ROOT / "scripts" / "robot_mapping_recorder.py"
)
robot_recorder = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(robot_recorder)


def canonical(value):
    return json.dumps(
        value, ensure_ascii=False, sort_keys=True, separators=(",", ":")
    ).encode("utf-8")


def write_remote_capture(destination: Path, session_id: str):
    diagnostics = destination / "diagnostics"
    diagnostics.mkdir(parents=True)
    (destination / "metadata.yaml").write_text("fixture metadata\n")
    (destination / "capture_0.db3").write_bytes(b"fixture storage")
    (diagnostics / "capture_integrity.json").write_text(
        json.dumps(
            {
                "schema": "go2.robot_capture_bag_diagnostics.v1",
                "health": {"passed": True, "failureCodes": []},
            }
        )
    )
    files = []
    for path in sorted(destination.rglob("*")):
        if path.is_file():
            files.append(
                {
                    "path": path.relative_to(destination).as_posix(),
                    "size": path.stat().st_size,
                    "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
                }
            )
    seal = {
        "schema": "go2.robot_capture_seal.v1",
        "sessionId": session_id,
        "state": "sealed",
        "productionCaptureHealthy": True,
        "createdAt": 1.0,
        "bagPath": "/data/go2/mapping-captures/%s/bag" % session_id,
        "files": files,
        "fileSetHash": hashlib.sha256(canonical({"files": files})).hexdigest(),
        "diagnosticsSha256": hashlib.sha256(
            (diagnostics / "capture_integrity.json").read_bytes()
        ).hexdigest(),
    }
    seal["sealSha256"] = hashlib.sha256(canonical(seal)).hexdigest()
    (destination / "remote_seal.json").write_text(json.dumps(seal))


class FakeTransport:
    def __init__(self):
        self.commands = []
        self.state = "recording"
        self.fail_status = False

    def __call__(self, command, **_kwargs):
        self.commands.append(list(command))
        if command[0] == "ssh":
            action = command[-1].split()[-2]
            session_id = command[-1].split()[-1]
            if action == "status" and self.fail_status:
                raise subprocess.TimeoutExpired(command, 20)
            if action == "stop":
                self.state = "sealed"
            receipt = {
                "schema": "go2.robot_capture_control.v1",
                "action": action,
                "sessionId": session_id,
                "unitActive": self.state == "recording",
                "state": {
                    "schema": "go2.robot_capture_state.v1",
                    "sessionId": session_id,
                    "state": self.state,
                    "productionCaptureHealthy": self.state == "sealed",
                    "failureCodes": [],
                    "recorderReturnCode": 0,
                },
            }
            return subprocess.CompletedProcess(
                command, 0, stdout=json.dumps(receipt) + "\n", stderr=""
            )
        destination = Path(command[-1].rstrip("/"))
        write_remote_capture(destination, "delivery-001")
        return subprocess.CompletedProcess(command, 0, stdout="sent\n", stderr="")


class RemoteMappingRecorderTest(unittest.TestCase):
    def test_robot_recording_survives_control_link_loss_and_transfer_is_verified(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            transport = FakeTransport()
            backend = SshRobotRecorderBackend(
                robot_host="192.168.123.18",
                command_runner=transport,
            )
            destination = root / "delivery-001"
            record = backend.start(
                ["unused-local-recorder", str(destination)],
                cwd=root,
                log_path=root / "transport.jsonl",
            )
            self.assertTrue(backend.running(record))
            transport.fail_status = True
            self.assertTrue(backend.running(record))
            self.assertEqual(record["networkFailureCount"], 1)
            transport.fail_status = False
            self.assertEqual(backend.stop(record, timeout_s=1.0), 0)
            receipt = backend.fetch(record, destination)
            self.assertEqual(receipt["schema"], "go2.capture_transfer_receipt.v1")
            self.assertTrue((destination / "remote_seal.json").is_file())
            ssh = transport.commands[0]
            self.assertIn("StrictHostKeyChecking=yes", ssh)
            self.assertIn("BatchMode=yes", ssh)
            self.assertNotIn("StrictHostKeyChecking=no", ssh)

    def test_sqlite_diagnostics_expose_message_rate_and_gaps(self):
        with tempfile.TemporaryDirectory() as directory:
            bag = Path(directory)
            database = bag / "capture_0.db3"
            connection = sqlite3.connect(str(database))
            connection.execute("CREATE TABLE topics(id INTEGER, name TEXT, type TEXT)")
            connection.execute(
                "CREATE TABLE messages(id INTEGER, topic_id INTEGER, timestamp INTEGER, data BLOB)"
            )
            for topic_id, (name, message_type) in enumerate(
                robot_recorder.REQUIRED_TYPES.items(), 1
            ):
                connection.execute(
                    "INSERT INTO topics VALUES (?, ?, ?)",
                    (topic_id, name, message_type),
                )
                for index, timestamp in enumerate((0, 100_000_000, 200_000_000), 1):
                    connection.execute(
                        "INSERT INTO messages VALUES (?, ?, ?, ?)",
                        (topic_id * 10 + index, topic_id, timestamp, b"x"),
                    )
            connection.commit()
            connection.close()
            diagnostics = robot_recorder._bag_sqlite_diagnostics(bag)
            self.assertTrue(diagnostics["health"]["passed"])
            self.assertEqual(
                diagnostics["topics"]["/mapping/livox/lidar"]["messageCount"], 3
            )
            self.assertAlmostEqual(
                diagnostics["topics"]["/mapping/livox/lidar"]["maximumGapS"],
                0.1,
            )

    def test_robot_service_is_persistent_and_mapping_exit_has_recorder_guard(self):
        unit = (
            ROOT / "deploy/systemd_user/go2-mapping-recorder@.service"
        ).read_text()
        control = (ROOT / "scripts/control_mapping_mode.sh").read_text()
        self.assertIn("KillSignal=SIGINT", unit)
        self.assertIn("BindsTo=go2-mapping-capture.service", unit)
        self.assertIn("TimeoutStopSec=900", unit)
        self.assertIn("Restart=no", unit)
        self.assertNotIn("[Install]", unit)
        self.assertIn("cannot exit mapping mode while robot-side recording is active", control)


if __name__ == "__main__":
    unittest.main()
