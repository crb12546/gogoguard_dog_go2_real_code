import json
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch


ROOT = Path(__file__).resolve().parents[1]
PIPELINE_ROOT = ROOT / "services" / "go2_mapping_pipeline"
SITE_OPS_ROOT = ROOT / "src" / "go2_site_ops"
for path in (PIPELINE_ROOT, SITE_OPS_ROOT):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from go2_mapping_pipeline.deployment import RobotRolloutWorker  # noqa: E402


class FakePipeline:
    def __init__(self, root: Path):
        self.root = root / "release"
        self.jobs_root = self.root / "release-jobs"
        self.job_root = self.jobs_root / "job-a"
        self.job_root.mkdir(parents=True)
        self.map_store = SimpleNamespace(root=root / "maps")
        self.map_store.root.mkdir()
        self.job = {
            "jobId": "job-a",
            "state": "published",
            "robotActivationReceiptHash": None,
        }

    def status(self, job_id):
        assert job_id == "job-a"
        return dict(self.job)

    def robot_rollout_status(self, job_id):
        assert job_id == "job-a"
        return json.loads((self.job_root / "robot_rollout.json").read_text())


class RobotRolloutWorkerTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.pipeline = FakePipeline(self.root)
        self.tool = self.root / "rollout.py"
        self.tool.write_text("print('fixture')\n")
        self.worker = RobotRolloutWorker(
            self.pipeline,
            rollout_tool=self.tool,
            robot_host="192.168.123.18",
        )

    def tearDown(self):
        self.temporary.cleanup()

    def write_request(self, state):
        request = {
            "schema": "go2.robot_rollout_request.v1",
            "requestId": "rollout-a",
            "jobId": "job-a",
            "requestedBy": "operator-a",
            "state": state,
        }
        (self.pipeline.job_root / "robot_rollout.json").write_text(
            json.dumps(request)
        )

    def test_queued_request_runs_exact_tool_and_completes(self):
        self.write_request("queued")

        def complete(command, **kwargs):
            self.assertEqual(Path(command[1]).resolve(), self.tool.resolve())
            self.assertIn("192.168.123.18", command)
            self.assertFalse(kwargs.get("shell", False))
            self.pipeline.job["state"] = "active"
            self.pipeline.job["robotActivationReceiptHash"] = "a" * 64
            return SimpleNamespace(
                stdout=json.dumps(
                    {"schema": "go2.runtime_rollout_result.v1"}
                ),
                stderr="",
            )

        with patch("go2_mapping_pipeline.deployment.subprocess.run", side_effect=complete):
            result = self.worker.run_once()
        self.assertEqual(result["jobs"][0]["action"], "activated")
        request = json.loads(
            (self.pipeline.job_root / "robot_rollout.json").read_text()
        )
        self.assertEqual(request["state"], "completed")
        self.assertEqual(request["robotActivationReceiptHash"], "a" * 64)

    def test_interrupted_request_fails_once_and_is_not_guessed_retryable(self):
        self.write_request("running")
        with patch("go2_mapping_pipeline.deployment.subprocess.run") as run:
            first = self.worker.run_once()
            second = self.worker.run_once()
        self.assertEqual(first["jobs"][0]["action"], "interrupted")
        self.assertEqual(second["jobs"][0]["action"], "none")
        run.assert_not_called()
        request = json.loads(
            (self.pipeline.job_root / "robot_rollout.json").read_text()
        )
        self.assertEqual(
            request["failure"], "interrupted_rollout_requires_operator_retry"
        )


if __name__ == "__main__":
    unittest.main()
