import sys
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PKG_ROOT = ROOT / "src" / "go2_site_ops"
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from go2_site_ops.review import ReviewQueue, ReviewTask  # noqa: E402


def object_task(priority=50):
    return ReviewTask(
        kind="object_persistence",
        title="道路旁的临时物体",
        question="这是长期固定设施，还是本次临时出现的物体？",
        map_center=(10.0, 2.0, 0.8),
        bounds_min=(9.0, 1.0, 0.0),
        bounds_max=(11.0, 3.0, 1.6),
        evidence={
            "seenSessions": 1,
            "totalSessions": 3,
            "acquisitionComparison": [
                {
                    "acquisitionId": "pass-a",
                    "state": "present",
                    "observableVoxelCount": 8,
                    "hitVoxelCount": 7,
                    "componentVoxelCount": 8,
                },
                {
                    "acquisitionId": "pass-b",
                    "state": "clear",
                    "observableVoxelCount": 8,
                    "hitVoxelCount": 0,
                    "componentVoxelCount": 8,
                },
            ],
            "visualComparison": {
                "schema": "go2.review_visual_comparison.v1",
                "frame": "map",
                "cameraContract": "same_task_bounds_v1",
                "present": {
                    "acquisitionId": "pass-a",
                    "artifact": "potree",
                    "metadataPath": "comparisons/pass-a/metadata.json",
                    "metadataSha256": "1" * 64,
                    "provenancePath": "comparisons/pass-a/provenance.json",
                    "provenanceSha256": "5" * 64,
                    "sourcePlySha256": "2" * 64,
                    "pointCount": 100,
                },
                "clear": {
                    "acquisitionId": "pass-b",
                    "artifact": "potree",
                    "metadataPath": "comparisons/pass-b/metadata.json",
                    "metadataSha256": "3" * 64,
                    "provenancePath": "comparisons/pass-b/provenance.json",
                    "provenanceSha256": "6" * 64,
                    "sourcePlySha256": "4" * 64,
                    "pointCount": 100,
                },
            },
        },
        priority=priority,
    )


def traversability_task(priority=50):
    return ReviewTask(
        kind="traversability",
        title="物业划定的绿化区域",
        question="是否允许机器狗进入？",
        map_center=(3.0, 4.0, 0.0),
        bounds_min=(2.0, 3.0, 0.0),
        bounds_max=(4.0, 5.0, 0.5),
        evidence={"source": "property_rule"},
        priority=priority,
    )


class ReviewQueueTest(unittest.TestCase):
    def test_only_field_truth_options_are_exposed(self):
        task = object_task()
        self.assertEqual(
            set(task.options),
            {"keep_fixed", "remove_temporary", "defer"},
        )
        self.assertNotIn("accept_loop_closure", task.options)

    def test_highest_priority_pending_task_is_presented_first(self):
        queue = ReviewQueue()
        low = object_task(priority=10)
        high = object_task(priority=90)
        queue.add(low)
        queue.add(high)
        self.assertEqual(queue.next_task().task_id, high.task_id)

    def test_review_kinds_are_kept_in_separate_operator_phases(self):
        queue = ReviewQueue()
        object_review = object_task(priority=5)
        access_rule = traversability_task(priority=100)
        queue.add(access_rule)
        queue.add(object_review)

        self.assertEqual(queue.next_task().task_id, object_review.task_id)
        self.assertEqual(
            queue.summary()["pendingByKind"],
            {"object_persistence": 1, "traversability": 1},
        )

        queue.decide(object_review.task_id, "keep_fixed", "现场交付员")
        self.assertEqual(queue.next_task().task_id, access_rule.task_id)

    def test_defer_is_a_valid_non_destructive_answer(self):
        queue = ReviewQueue()
        task = object_task()
        queue.add(task)
        queue.decide(task.task_id, "defer", "现场交付员", "现场看不清")
        self.assertEqual(task.state, "deferred")
        self.assertEqual(queue.summary()["deferred"], 1)

    def test_operator_can_reopen_a_decision_without_losing_audit_history(self):
        queue = ReviewQueue()
        task = object_task()
        queue.add(task)
        queue.decide(task.task_id, "remove_temporary", "现场交付员", "误以为是临时车辆")
        self.assertEqual(queue.summary()["lastDecidedTaskId"], task.task_id)

        queue.reopen(task.task_id, "现场交付员", "现场重新确认")

        self.assertEqual(task.state, "pending")
        self.assertIsNone(task.decision)
        self.assertEqual([item["action"] for item in task.decision_history], ["decision", "reopen"])
        self.assertEqual(queue.next_task().task_id, task.task_id)

    def test_math_decisions_cannot_be_injected(self):
        task = object_task()
        with self.assertRaisesRegex(ValueError, "unsupported decision"):
            task.decide("accept_bad_registration", "operator")

    def test_buttons_describe_field_facts_not_direct_map_mutations(self):
        options = object_task().to_dict()["options"]
        labels = {item["label"] for item in options}
        self.assertIn("本次采集才出现", labels)
        self.assertFalse(any(label.endswith("删除") for label in labels))

    def test_incomplete_cross_acquisition_evidence_cannot_be_answered(self):
        task = object_task()
        task.evidence = {"acquisitionComparison": [{"state": "present"}]}
        with self.assertRaisesRegex(ValueError, "evidence is not ready"):
            task.decide("remove_temporary", "operator")

    def test_numeric_counts_without_visual_pair_cannot_be_answered(self):
        task = object_task()
        task.evidence = dict(task.evidence)
        task.evidence.pop("visualComparison")
        with self.assertRaisesRegex(ValueError, "evidence is not ready"):
            task.decide("remove_temporary", "operator")

    def test_algorithm_cannot_invent_a_site_access_rule(self):
        task = ReviewTask(
            kind="traversability",
            title="一块空地",
            question="是否允许进入？",
            map_center=(0.0, 0.0, 0.0),
            bounds_min=(-1.0, -1.0, 0.0),
            bounds_max=(1.0, 1.0, 1.0),
            evidence={"source": "algorithm_guess"},
        )
        with self.assertRaisesRegex(ValueError, "evidence is not ready"):
            task.decide("forbid", "operator")


if __name__ == "__main__":
    unittest.main()
