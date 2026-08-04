import json
import sys
import tempfile
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PIPELINE_ROOT = ROOT / "services" / "go2_mapping_pipeline"
SITE_OPS_ROOT = ROOT / "src" / "go2_site_ops"
for path in (PIPELINE_ROOT, SITE_OPS_ROOT):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from go2_mapping_pipeline.release import ReleaseError  # noqa: E402
from go2_mapping_pipeline.worker import ReleaseWorker  # noqa: E402


class StubPipeline:
    def __init__(self, root):
        self.root = Path(root)
        self.jobs_root = self.root / "release-jobs"
        self.jobs_root.mkdir(parents=True)
        self.calls = []

    def create_job(self, job_id="job-001"):
        job_root = self.jobs_root / job_id
        job_root.mkdir()
        job = {
            "schema": "go2.release_job.v1",
            "jobId": job_id,
            "state": "prepared",
            "routeHash": "b" * 64,
            "runtimeProfileHash": "c" * 64,
            "localizationMapBuild": None,
        }
        (job_root / "job.json").write_text(json.dumps(job))

    def _write(self, job):
        path = self.jobs_root / job["jobId"] / "job.json"
        path.write_text(json.dumps(job))

    def status(self, job_id):
        return json.loads((self.jobs_root / job_id / "job.json").read_text())

    def build_localization_map(self, job_id):
        job = self.status(job_id)
        job["state"] = "localization_map_ready"
        job["localizationMapBuild"] = {"outputMapHash": "a" * 64}
        self._write(job)
        self.calls.append("build")
        return job

    def run_validation(self, job_id, **paths):
        self.calls.append(("validate", paths))
        job = self.status(job_id)
        job["state"] = "validated"
        self._write(job)
        return {"passed": True, "failures": {}}

    def publish(self, job_id):
        job = self.status(job_id)
        job["state"] = "published"
        job["releaseVersionId"] = "release-001"
        self._write(job)
        self.calls.append("publish")
        return {"versionId": "release-001"}

    def record_validation_failure(self, job_id, *, run_id, message):
        job = self.status(job_id)
        job["lastValidationRun"] = {
            "runId": run_id,
            "passed": False,
            "datasetHash": None,
            "failures": {"validationInfrastructure": [message]},
        }
        self._write(job)
        self.calls.append("record_validation_failure")
        return job


class ReleaseWorkerTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.inputs = self.root / "validation-inputs"
        self.inputs.mkdir()
        self.pipeline = StubPipeline(self.root / "jobs")
        self.pipeline.create_job()
        self.worker = ReleaseWorker(
            self.pipeline,
            validation_input_root=self.inputs,
        )

    def tearDown(self):
        self.temporary.cleanup()

    def make_dataset(self):
        dataset = self.inputs / "run-001"
        dataset.mkdir()
        traces = {}
        for name in ("localization", "route", "safety"):
            path = dataset / (name + ".json")
            path.write_text("{}")
            traces[name] = path
        (dataset / "replay.mcap").write_bytes(b"sealed-replay")
        return dataset, traces

    def test_worker_builds_validates_and_publishes_but_does_not_activate(self):
        first = self.worker.run_once()
        self.assertEqual(first["jobs"][0]["actions"], ["localization_map_built"])
        dataset, traces = self.make_dataset()
        request = self.worker.submit_validation(
            "job-001",
            run_id="run-001",
            replay_dataset=dataset,
            localization_trace=traces["localization"],
            route_trace=traces["route"],
            safety_trace=traces["safety"],
            submitted_by="validation-harness",
        )
        self.assertEqual(request["state"], "queued")

        second = self.worker.run_once()

        self.assertEqual(second["jobs"][0]["after"], "published")
        self.assertEqual(
            second["jobs"][0]["actions"],
            ["validation_passed", "release_published"],
        )
        self.assertNotIn("activate", self.pipeline.calls)
        self.assertTrue(
            (self.pipeline.jobs_root / "job-001" / "validation-requests" / "run-001.json").is_file()
        )

    def test_request_rejects_trace_outside_the_sealed_dataset(self):
        self.worker.run_once()
        dataset, traces = self.make_dataset()
        outside = self.inputs / "outside.json"
        outside.write_text("{}")
        with self.assertRaisesRegex(ReleaseError, "outside"):
            self.worker.submit_validation(
                "job-001",
                run_id="run-001",
                replay_dataset=dataset,
                localization_trace=outside,
                route_trace=traces["route"],
                safety_trace=traces["safety"],
                submitted_by="validation-harness",
            )

    def test_worker_rechecks_candidate_bindings_after_queue_submission(self):
        self.worker.run_once()
        dataset, traces = self.make_dataset()
        self.worker.submit_validation(
            "job-001",
            run_id="run-001",
            replay_dataset=dataset,
            localization_trace=traces["localization"],
            route_trace=traces["route"],
            safety_trace=traces["safety"],
            submitted_by="validation-harness",
        )
        request_path = self.pipeline.jobs_root / "job-001" / "validation_request.json"
        request = json.loads(request_path.read_text())
        request["candidateBindings"]["routeHash"] = "f" * 64
        request_path.write_text(json.dumps(request))

        result = self.worker.run_once()

        self.assertIn("candidate bindings changed", result["jobs"][0]["error"])
        self.assertEqual(self.pipeline.status("job-001")["state"], "localization_map_ready")

    def test_running_validation_exception_is_archived_and_exposed_to_the_console(self):
        self.worker.run_once()
        dataset, traces = self.make_dataset()
        self.worker.submit_validation(
            "job-001",
            run_id="run-001",
            replay_dataset=dataset,
            localization_trace=traces["localization"],
            route_trace=traces["route"],
            safety_trace=traces["safety"],
            submitted_by="validation-harness",
        )

        def fail_validation(*_args, **_kwargs):
            raise ReleaseError("reference trace is incomplete")

        self.pipeline.run_validation = fail_validation
        result = self.worker.run_once()

        self.assertIn("reference trace is incomplete", result["jobs"][0]["error"])
        self.assertIn("validation_rejected", result["jobs"][0]["actions"])
        job = self.pipeline.status("job-001")
        self.assertFalse(job["lastValidationRun"]["passed"])
        archived = self.pipeline.jobs_root / "job-001" / "validation-requests" / "run-001.json"
        self.assertEqual(json.loads(archived.read_text())["state"], "rejected")


if __name__ == "__main__":
    unittest.main()
