import pathlib
import hashlib
import json
import sys
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]
SITE_OPS = ROOT / "src" / "go2_site_ops"
if str(SITE_OPS) not in sys.path:
    sys.path.insert(0, str(SITE_OPS))

from go2_site_ops.stability import StabilityEvidenceMap, StabilityPolicy  # noqa: E402
from go2_site_ops.review import ReviewQueue  # noqa: E402


class MapStabilityTests(unittest.TestCase):
    def evidence(self):
        return StabilityEvidenceMap(
            StabilityPolicy(
                resolution_m=0.5,
                minimum_review_component_voxels=2,
            )
        )

    def test_repeated_fixed_geometry_is_stable(self):
        evidence = self.evidence()
        voxels = {(0, 0, 0), (1, 0, 0)}
        for session in ("morning", "noon", "evening"):
            evidence.add_session(
                session,
                hit_voxels=voxels,
                observable_voxels=voxels,
            )
        self.assertEqual(evidence.summary()["stable"], 2)
        self.assertEqual(evidence.review_queue().summary()["total"], 0)

    def test_absence_only_counts_when_other_session_could_observe_voxel(self):
        evidence = self.evidence()
        car = {(10, 4, 0), (11, 4, 0)}
        evidence.add_session("with-car", hit_voxels=car, observable_voxels=car)
        evidence.add_session("route-not-visible", hit_voxels=set(), observable_voxels=set())
        self.assertEqual(evidence.summary()["uncertain"], 2)
        self.assertEqual(evidence.review_queue().summary()["total"], 0)

        evidence.add_session("clear-view-1", hit_voxels=set(), observable_voxels=car)
        evidence.add_session("clear-view-2", hit_voxels=set(), observable_voxels=car)
        self.assertEqual(evidence.summary()["transient_candidate"], 2)
        queue = evidence.review_queue()
        self.assertEqual(queue.summary()["total"], 1)
        task = queue.next_task().to_dict()
        self.assertEqual(task["kind"], "object_persistence")
        self.assertEqual(task["evidence"]["rule"], "absence_only_counts_when_observable")
        comparison = task["evidence"]["acquisitionComparison"]
        self.assertEqual(
            [(row["acquisitionId"], row["state"]) for row in comparison],
            [
                ("clear-view-1", "clear"),
                ("clear-view-2", "clear"),
                ("route-not-visible", "partial"),
                ("with-car", "present"),
            ],
        )
        self.assertEqual(task["bounds"]["min"], [5.0, 2.0, 0.0])
        self.assertEqual(task["bounds"]["max"], [6.0, 2.5, 0.5])
        rebuilt = ReviewQueue.from_dict(queue.to_dict())
        self.assertEqual(rebuilt.next_task().task_id, queue.next_task().task_id)
        self.assertTrue(queue.next_task().task_id.startswith("stability-"))

    def test_single_noise_voxel_is_not_sent_to_operator(self):
        evidence = self.evidence()
        noise = {(7, 7, 3)}
        evidence.add_session("hit", hit_voxels=noise, observable_voxels=noise)
        evidence.add_session("clear-1", hit_voxels=set(), observable_voxels=noise)
        evidence.add_session("clear-2", hit_voxels=set(), observable_voxels=noise)
        self.assertEqual(evidence.summary()["transient_candidate"], 1)
        self.assertEqual(evidence.review_queue().summary()["total"], 0)

    def test_hit_must_be_observable_in_same_session(self):
        evidence = self.evidence()
        with self.assertRaisesRegex(ValueError, "hit voxel"):
            evidence.add_session(
                "invalid",
                hit_voxels={(1, 2, 3)},
                observable_voxels=set(),
            )

    def test_partial_view_is_never_presented_as_clear_absence(self):
        evidence = self.evidence()
        candidate = {(0, 0, 0), (1, 0, 0)}
        evidence.add_session("present", hit_voxels=candidate, observable_voxels=candidate)
        evidence.add_session("clear-a", hit_voxels=set(), observable_voxels=candidate)
        evidence.add_session("clear-b", hit_voxels=set(), observable_voxels=candidate)
        evidence.add_session(
            "occluded",
            hit_voxels=set(),
            observable_voxels={(0, 0, 0)},
        )

        rows = evidence.review_queue().next_task().to_dict()["evidence"]["acquisitionComparison"]
        occluded = next(row for row in rows if row["acquisitionId"] == "occluded")

        self.assertEqual(occluded["state"], "partial")
        self.assertEqual(occluded["observableVoxelCount"], 1)

    def test_production_parser_rejects_legacy_threshold_evidence(self):
        with self.assertRaisesRegex(ValueError, "diagnostic-only"):
            StabilityEvidenceMap.from_observation_payload(
                {
                    "schema": "go2.stability_observations.v1",
                    "sessions": [
                        {"acquisitionId": "a", "hitVoxels": [], "observableVoxels": []},
                        {"acquisitionId": "b", "hitVoxels": [], "observableVoxels": []},
                    ],
                },
                allow_legacy=False,
            )

    def test_dufomap_owns_classification_and_octomap_only_explains_visibility(self):
        contract = {
            "schema": "go2.dynamic_map_engine_contract.v1",
            "id": "dufomap",
            "name": "DUFOMap",
            "version": "1.1.1",
            "sourceUrl": "https://github.com/KTH-RPL/dufomap",
            "publicationDoi": "10.1109/LRA.2024.3387658",
            "license": "BSD-3-Clause",
            "registrationProvider": "GLIM",
            "inputPointFrame": "map",
            "inputPoseFrame": "map_to_lidar_link",
            "classificationMeaning": {"static": "s", "dynamic": "d", "unknown": "u"},
            "parameters": {"minimumReviewComponentVoxels": 2},
            "runtime": {"pythonPackage": "dufomap==1.1.1"},
        }
        contract["contractSha256"] = hashlib.sha256(
            json.dumps(
                contract,
                sort_keys=True,
                separators=(",", ":"),
                ensure_ascii=False,
            ).encode("utf-8")
        ).hexdigest()
        candidate = [[4, 0, 0], [5, 0, 0]]
        evidence = StabilityEvidenceMap.from_observation_payload(
            {
                "schema": "go2.dynamic_map_observations.v2",
                "resolutionM": 0.25,
                "engine": contract,
                "sessions": [
                    {
                        "acquisitionId": "present",
                        "hitVoxels": [[0, 0, 0], *candidate],
                        "observableVoxels": [[0, 0, 0], *candidate],
                    },
                    {
                        "acquisitionId": "clear",
                        "hitVoxels": [[0, 0, 0]],
                        "observableVoxels": [[0, 0, 0], *candidate],
                    },
                ],
                "staticVoxels": [[0, 0, 0]],
                "dynamicVoxels": candidate,
                "unknownVoxels": [],
                "artifacts": {
                    "cleanMap": {
                        "path": "clean_map.pcd",
                        "frame": "map",
                        "pointCount": 1,
                        "sha256": "a" * 64,
                    },
                    "dynamicMap": {
                        "path": "dynamic_map.pcd",
                        "frame": "map",
                        "pointCount": 2,
                        "sha256": "b" * 64,
                    },
                },
            },
            allow_legacy=False,
        )
        self.assertEqual(evidence.summary()["stable"], 1)
        self.assertEqual(evidence.summary()["transient_candidate"], 2)
        task = evidence.review_queue().next_task().to_dict()
        self.assertEqual(
            task["evidence"]["decisionBasis"],
            "dufomap_static_dynamic_plus_observable_absence",
        )
        self.assertEqual(task["evidence"]["algorithmContract"]["id"], "dufomap")
        self.assertEqual(evidence.to_dict()["schema"], "go2.dynamic_map_evidence.v2")


if __name__ == "__main__":
    unittest.main()
