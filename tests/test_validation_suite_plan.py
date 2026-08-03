import json
import hashlib
import pathlib
import sys
import tempfile
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]
PACKAGE = ROOT / "src" / "go2_validation_runtime"
if str(PACKAGE) not in sys.path:
    sys.path.insert(0, str(PACKAGE))

from go2_validation_runtime.suite_plan import (  # noqa: E402
    SuitePlanError,
    bag_sha256,
    build_trace_manifest,
    load_suite_plan,
    seal_suite_plan,
    verify_trace_manifest,
)


def topic(name, message_type):
    return {
        "topic_metadata": {"name": name, "type": message_type},
        "message_count": 10,
    }


class ValidationSuitePlanTest(unittest.TestCase):
    def make_bag(self, root, name, topics):
        bag = root / name
        bag.mkdir()
        (bag / "bag_0.db3").write_bytes(b"sealed")
        metadata = {
            "rosbag2_bagfile_information": {
                "relative_file_paths": ["bag_0.db3"],
                "topics_with_message_count": [topic(*item) for item in topics],
            }
        }
        (bag / "metadata.yaml").write_text(json.dumps(metadata))
        return {"bag": name, "bagSha256": bag_sha256(bag)}

    def make_plan(self, root):
        localization_topics = [
            ("/navigation/cloud_body", "sensor_msgs/msg/PointCloud2"),
            ("/Odometry", "nav_msgs/msg/Odometry"),
            ("/validation/reference_pose", "geometry_msgs/msg/PoseWithCovarianceStamped"),
        ]
        localizations = []
        for index in range(6):
            bag = self.make_bag(root, "localization-%d" % index, localization_topics)
            localizations.append(
                {
                    "scenarioId": "placement-%d" % index,
                    "purpose": "placement",
                    **bag,
                }
            )
        recovery = self.make_bag(
            root,
            "localization-loss-recovery",
            localization_topics,
        )
        localizations.append(
            {
                "scenarioId": "loss-recovery-0",
                "purpose": "loss_recovery",
                **recovery,
            }
        )
        route = self.make_bag(root, "route", localization_topics)
        safety = []
        full = {
            "clear_path",
            "front_obstacle_left_open",
            "front_obstacle_right_open",
            "blocked_no_bypass",
        }
        all_kinds = full | {
            "localization_lost",
            "authorization_revoked",
            "cloud_stale",
            "wrong_map",
        }
        for kind in sorted(all_kinds):
            profile = "full_stack" if kind in full else "gate_fixture"
            topics = [("/validation/safety_truth", "std_msgs/msg/String")]
            if profile == "full_stack":
                topics += localization_topics
            else:
                topics += [
                    ("/validation/input/patrol_cmd", "geometry_msgs/msg/Twist"),
                    ("/validation/input/cloud_body", "sensor_msgs/msg/PointCloud2"),
                    ("/validation/input/localization_status", "std_msgs/msg/String"),
                    ("/validation/input/motion_authorized", "std_msgs/msg/Bool"),
                ]
            bag = self.make_bag(root, "safety-" + kind, topics)
            safety.append({"kind": kind, "profile": profile, **bag})
        candidate_map = root / "candidate-map.pcd"
        candidate_route = root / "candidate-route.json"
        candidate_profile = root / "candidate-runtime-profile.json"
        candidate_map.write_bytes(b"candidate map")
        route_payload = {
            "schema": "go2.route.v1",
            "routeId": "route-a",
            "frame": "map",
            "waypoints": [
                {"x": 0.0, "y": 0.0, "yaw": 0.0},
                {"x": 10.0, "y": 0.0, "yaw": 0.0},
            ],
        }
        candidate_route.write_text(json.dumps(route_payload))
        candidate_profile.write_text(
            json.dumps({"schema": "go2.runtime_profile.v1", "sealed": True})
        )
        canonical_route = json.dumps(
            route_payload,
            ensure_ascii=False,
            sort_keys=True,
            separators=(",", ":"),
        ).encode("utf-8")
        plan = {
            "schema": "go2.validation_suite_plan.v3",
            "referenceKind": "motion_capture",
            "bindings": {
                "localizationMapHash": hashlib.sha256(candidate_map.read_bytes()).hexdigest(),
                "routeHash": hashlib.sha256(canonical_route).hexdigest(),
                "runtimeProfileHash": hashlib.sha256(candidate_profile.read_bytes()).hexdigest(),
                "expectedMapVersion": "release-001",
            },
            "expectedStart": [0.0, 0.0, 0.0],
            "candidateArtifacts": {
                "localizationMap": candidate_map.name,
                "route": candidate_route.name,
                "runtimeProfile": candidate_profile.name,
            },
            "localization": localizations,
            "route": route,
            "safety": safety,
        }
        path = root / "validation_plan.json"
        path.write_text(json.dumps(plan))
        return path

    def test_complete_plan_binds_release_and_separates_every_scenario_bag(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = pathlib.Path(temporary)
            plan = load_suite_plan(self.make_plan(root), yaml_loader=json.loads)
            self.assertEqual(len(plan["localization"]), 7)
            self.assertEqual(
                sum(
                    record["purpose"] == "loss_recovery"
                    for record in plan["localization"]
                ),
                1,
            )
            self.assertEqual(len(plan["safety"]), 8)
            self.assertRegex(plan["planHash"], r"^[0-9a-f]{64}$")
            self.assertRegex(plan["sealedInputHash"], r"^[0-9a-f]{64}$")

    def test_bag_tampering_is_rejected_before_replay(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = pathlib.Path(temporary)
            path = self.make_plan(root)
            (root / "localization-0" / "bag_0.db3").write_bytes(b"replaced")
            with self.assertRaisesRegex(SuitePlanError, "bag content"):
                load_suite_plan(path, yaml_loader=json.loads)

    def test_loss_recovery_bag_is_mandatory_and_cannot_pose_as_a_placement(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = pathlib.Path(temporary)
            path = self.make_plan(root)
            plan = json.loads(path.read_text())
            recovery = next(
                item
                for item in plan["localization"]
                if item["purpose"] == "loss_recovery"
            )
            recovery["purpose"] = "placement"
            path.write_text(json.dumps(plan))
            with self.assertRaisesRegex(SuitePlanError, "loss_recovery"):
                load_suite_plan(path, yaml_loader=json.loads)

    def test_plan_hash_is_portable_but_every_input_is_content_bound(self):
        with tempfile.TemporaryDirectory() as first, tempfile.TemporaryDirectory() as second:
            first_root = pathlib.Path(first)
            second_root = pathlib.Path(second)
            first_plan = load_suite_plan(self.make_plan(first_root), yaml_loader=json.loads)
            second_plan = load_suite_plan(self.make_plan(second_root), yaml_loader=json.loads)
            self.assertEqual(first_plan["planHash"], second_plan["planHash"])
            self.assertEqual(first_plan["sealedInputHash"], second_plan["sealedInputHash"])

    def test_trace_manifest_binds_plan_inputs_and_trace_bytes(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = pathlib.Path(temporary)
            plan = load_suite_plan(self.make_plan(root), yaml_loader=json.loads)
            for name in (
                "localization_trace.json",
                "route_trace.json",
                "safety_trace.json",
            ):
                (root / name).write_text(json.dumps({"trace": name}))
            manifest = build_trace_manifest(
                root,
                plan_hash=plan["planHash"],
                sealed_input_hash=plan["sealedInputHash"],
                bindings=plan["bindings"],
                created_at=1.0,
                recorder_pid=123,
            )
            (root / "trace_manifest.json").write_text(json.dumps(manifest))
            verified = verify_trace_manifest(
                root,
                plan_hash=plan["planHash"],
                sealed_input_hash=plan["sealedInputHash"],
                bindings=plan["bindings"],
            )
            self.assertEqual(verified["planHash"], plan["planHash"])
            (root / "route_trace.json").write_text("tampered")
            with self.assertRaisesRegex(SuitePlanError, "trace (size|content) changed"):
                verify_trace_manifest(
                    root,
                    plan_hash=plan["planHash"],
                    sealed_input_hash=plan["sealedInputHash"],
                    bindings=plan["bindings"],
                )

    def test_draft_is_sealed_to_a_new_plan_without_overwriting_inputs(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = pathlib.Path(temporary)
            original = self.make_plan(root)
            payload = json.loads(original.read_text())
            for record in payload["localization"] + [payload["route"]] + payload["safety"]:
                record.pop("bagSha256")
            payload["bindings"].pop("localizationMapHash")
            payload["bindings"].pop("routeHash")
            payload["bindings"].pop("runtimeProfileHash")
            draft = root / "validation_plan.draft.json"
            draft.write_text(json.dumps(payload))
            output = root / "validation_plan.sealed.json"

            sealed = seal_suite_plan(draft, output)

            self.assertTrue(output.is_file())
            self.assertRegex(sealed["planHash"], r"^[0-9a-f]{64}$")
            self.assertTrue(
                all("bagSha256" in record for record in sealed["localization"])
            )
            with self.assertRaisesRegex(SuitePlanError, "already exists"):
                seal_suite_plan(draft, output)

    def test_runtime_generated_output_in_a_bag_is_rejected(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = pathlib.Path(temporary)
            path = self.make_plan(root)
            metadata_path = root / "localization-0" / "metadata.yaml"
            metadata = json.loads(metadata_path.read_text())
            metadata["rosbag2_bagfile_information"]["topics_with_message_count"].append(
                topic("/localization/status", "std_msgs/msg/String")
            )
            metadata_path.write_text(json.dumps(metadata))
            with self.assertRaisesRegex(SuitePlanError, "self-certifying"):
                load_suite_plan(path, yaml_loader=json.loads)

    def test_safety_profiles_cannot_skip_the_real_stack_or_gate_fixture(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = pathlib.Path(temporary)
            path = self.make_plan(root)
            plan = json.loads(path.read_text())
            target = next(item for item in plan["safety"] if item["kind"] == "wrong_map")
            target["profile"] = "full_stack"
            path.write_text(json.dumps(plan))
            with self.assertRaisesRegex(SuitePlanError, "requires profile gate_fixture"):
                load_suite_plan(path, yaml_loader=json.loads)

    def test_candidate_artifact_tampering_is_rejected_before_replay(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = pathlib.Path(temporary)
            path = self.make_plan(root)
            (root / "candidate-map.pcd").write_bytes(b"tampered")
            with self.assertRaisesRegex(SuitePlanError, "localizationMapHash"):
                load_suite_plan(path, yaml_loader=json.loads)


if __name__ == "__main__":
    unittest.main()
