#!/usr/bin/env python3
"""Host-side tests for cloud command and route-evidence contracts."""

import argparse
import hashlib
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock


REPOSITORY = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPOSITORY / "scripts"))

import go2_saas_agent as agent  # noqa: E402


def _write_recorded_route(root, status="complete", errors=None):
    route = Path(root) / "route.csv"
    route.write_text("x,y,yaw,v\n0,0,0,0.5\n1,0,0,0.5\n")
    digest = hashlib.sha256(route.read_bytes()).hexdigest()
    sidecar = {
        "schema": "go2.route_recording_link.v1",
        "status": status,
        "route_sha256": digest,
        "same_fastlio_session_at_start_and_stop": True,
        "errors": errors or [],
    }
    Path(str(route) + ".recording.json").write_text(json.dumps(sidecar))
    return route


class SaasAgentCharacterizationTest(unittest.TestCase):
    def test_cloud_action_spelling_normalizes_to_one_runtime_command(self):
        for spelling in (
            "startPatrol",
            "startpatrol",
            "start_patrol",
            "start-patrol",
            "Start Patrol",
        ):
            self.assertEqual(
                agent.command_action({"action": spelling}),
                "start_patrol",
            )
        for spelling in ("stopPatrol", "stoppatrol", "stop_patrol"):
            self.assertEqual(
                agent.command_action({"command": spelling}),
                "stop_patrol",
            )

    def test_versioned_map_runtime_is_the_default_patrol_path(self):
        self.assertEqual(agent.localization_mode_from_params({}), "map")
        runtime_result = {
            "service": "/go2/patrol/start",
            "transportOk": True,
            "success": True,
            "message": json.dumps(
                {
                    "schema": "go2.patrol_response.v1",
                    "mapVersion": "release-001",
                    "routeId": "main-route",
                    "reason": "NAV2_GOAL_REQUESTED",
                    "operatorMessage": "开始请求已收到，正在等待导航系统确认路线；机器狗尚未获准行走",
                }
            ),
            "payload": {
                "schema": "go2.patrol_response.v1",
                "mapVersion": "release-001",
                "routeId": "main-route",
                "reason": "NAV2_GOAL_REQUESTED",
                "operatorMessage": "开始请求已收到，正在等待导航系统确认路线；机器狗尚未获准行走",
            },
        }
        with mock.patch.object(
            agent, "call_runtime_start", return_value=runtime_result
        ) as trigger, mock.patch.object(
            agent, "prepare_route_csv"
        ) as legacy_prepare:
            status, message, detail = agent.run_start_patrol(
                {
                    "mapVersion": "release-001",
                    "routeId": "main-route",
                    "fileName": "old-cloud-route.csv",
                },
                execute_safe=True,
            )

        self.assertEqual(status, "success")
        self.assertEqual(
            message,
            "开始请求已收到，正在等待导航系统确认路线；机器狗尚未获准行走",
        )
        trigger.assert_called_once_with(
            {
                "mapVersion": "release-001",
                "routeId": "main-route",
                "fileName": "old-cloud-route.csv",
            },
            timeout=0.45,
        )
        legacy_prepare.assert_not_called()
        self.assertEqual(
            detail["runtime"]["legacyRouteSelectorIgnored"],
            "old-cloud-route.csv",
        )

    def test_legacy_anchor_and_pcd_modes_fail_closed_without_explicit_switch(self):
        with mock.patch.dict(agent.os.environ, {}, clear=False):
            agent.os.environ.pop("GO2_ALLOW_LEGACY_PATROL", None)
            for mode in ("manual_anchor", "pcd"):
                status, message, _ = agent.run_start_patrol(
                    {"localizationMode": mode, "fileName": "route.csv"},
                    execute_safe=True,
                )
                self.assertEqual(status, "rejected")
                self.assertIn("LEGACY_PATROL_DISABLED", message)

    def test_runtime_identity_mismatch_requests_stop(self):
        start = {
            "transportOk": True,
            "success": True,
            "message": "ok",
            "payload": {
                "mapVersion": "release-002",
                "routeId": "other-route",
            },
        }
        stop = {
            "transportOk": True,
            "success": True,
            "message": "stopped",
            "payload": {},
        }
        with mock.patch.object(
            agent, "call_runtime_start", return_value=start
        ) as start_call, mock.patch.object(
            agent, "call_runtime_trigger", return_value=stop
        ) as stop_call:
            status, message, _ = agent.run_start_patrol(
                {"mapVersion": "release-001"}, execute_safe=True
            )
        self.assertEqual(status, "rejected")
        self.assertEqual(message, "REQUESTED_MAP_VERSION_IS_NOT_ACTIVE")
        start_call.assert_called_once()
        stop_call.assert_called_once_with("/go2/patrol/stop", timeout=1.0)

    def test_atomic_identity_rejection_does_not_stop_a_valid_patrol(self):
        rejected = {
            "transportOk": True,
            "success": False,
            "message": "wrong release",
            "payload": {
                "mapVersion": "release-002",
                "routeId": "main-route",
                "reason": "REQUESTED_MAP_VERSION_IS_NOT_ACTIVE",
            },
        }
        with mock.patch.object(
            agent, "call_runtime_start", return_value=rejected
        ), mock.patch.object(agent, "call_runtime_trigger") as stop_call:
            status, message, _ = agent.run_start_patrol(
                {"mapVersion": "release-001"}, execute_safe=True
            )

        self.assertEqual(status, "rejected")
        self.assertEqual(message, "REQUESTED_MAP_VERSION_IS_NOT_ACTIVE")
        stop_call.assert_not_called()

    def test_safe_node_process_alone_no_longer_means_patrolling(self):
        self.assertEqual(
            agent.infer_runtime_status({}, {"safe": True, "fastlio": True}),
            "ready",
        )
        self.assertEqual(
            agent.infer_runtime_status(
                {"schema": "go2.runtime_status.v1", "state": "PATROLLING"},
                {},
            ),
            "patrolling",
        )

    def test_complete_recording_with_matching_hash_is_accepted(self):
        with tempfile.TemporaryDirectory() as temporary:
            route = _write_recorded_route(temporary)

            evidence = agent.route_recording_evidence(route)

        self.assertTrue(evidence["available"])
        self.assertEqual(evidence["recordingStatus"], "complete")

    def test_complete_with_warnings_is_currently_rejected(self):
        with tempfile.TemporaryDirectory() as temporary:
            route = _write_recorded_route(
                temporary,
                status="complete_with_warnings",
                errors=["odom_record_gap_during_recording:0.5s"],
            )

            with self.assertRaisesRegex(
                RuntimeError, "ROUTE_RECORDING_EVIDENCE_INCOMPLETE"
            ):
                agent.route_recording_evidence(route)

    def test_incomplete_recording_is_rejected(self):
        with tempfile.TemporaryDirectory() as temporary:
            route = _write_recorded_route(
                temporary,
                status="incomplete",
                errors=["fastlio_session_changed_during_recording"],
            )

            with self.assertRaisesRegex(
                RuntimeError, "ROUTE_RECORDING_EVIDENCE_INCOMPLETE"
            ):
                agent.route_recording_evidence(route)

    def test_each_successful_result_is_seen_independently(self):
        args = argparse.Namespace(execute_safe=True)
        commands = [
            {"id": "first", "action": "status"},
            {"id": "second", "action": "status"},
        ]
        seen = set()

        with mock.patch.object(
            agent,
            "run_safe_command",
            return_value=("success", "ok", {}),
        ), mock.patch.object(
            agent,
            "post_command_result",
            side_effect=[7, 0],
        ):
            result = agent.handle_commands(args, commands, seen=seen)

        self.assertEqual(result, 7)
        self.assertNotIn("first", seen)
        self.assertIn("second", seen)

    def test_missing_command_id_fallback_is_stable_not_wall_clock_based(self):
        command = {"action": "startPatrol", "params": {"routeId": "main"}}
        with mock.patch.object(agent.time, "time", side_effect=[100, 200]):
            first = agent.command_id(command, 0)
            second = agent.command_id(command, 9)
        self.assertEqual(first, second)
        self.assertTrue(first.startswith("missing-"))

    def test_execution_ledger_reposts_result_without_reexecuting_command(self):
        args = argparse.Namespace(execute_safe=True)
        command = {"id": "durable-1", "action": "status"}
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "commands.json"
            first_ledger = agent.CommandExecutionLedger(path)
            with mock.patch.object(
                agent,
                "run_safe_command",
                return_value=("success", "ok", {"runtime": "ready"}),
            ) as dispatch, mock.patch.object(
                agent,
                "post_command_result",
                return_value=7,
            ):
                first_rc = agent.handle_commands(
                    args,
                    [command],
                    ledger=first_ledger,
                )
            self.assertEqual(first_rc, 7)
            dispatch.assert_called_once()
            self.assertEqual(first_ledger.entries["durable-1"]["state"], "completed")
            first_ledger.close()

            restarted_ledger = agent.CommandExecutionLedger(path)
            with mock.patch.object(agent, "run_safe_command") as redispatch, mock.patch.object(
                agent,
                "post_command_result",
                return_value=0,
            ) as repost:
                second_rc = agent.handle_commands(
                    args,
                    [command],
                    ledger=restarted_ledger,
                )
            self.assertEqual(second_rc, 0)
            redispatch.assert_not_called()
            repost.assert_called_once()
            self.assertEqual(restarted_ledger.entries["durable-1"]["state"], "reported")
            restarted_ledger.close()

    def test_execution_ledger_recovers_interrupted_claim_without_reexecution(self):
        args = argparse.Namespace(execute_safe=True)
        command = {"id": "interrupted-1", "action": "startPatrol"}
        fingerprint = agent.command_fingerprint(command)
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "commands.json"
            ledger = agent.CommandExecutionLedger(path)
            claimed, reason = ledger.claim(
                "interrupted-1",
                "start_patrol",
                fingerprint,
            )
            self.assertTrue(claimed, reason)
            ledger.close()

            restarted_ledger = agent.CommandExecutionLedger(path)
            with mock.patch.object(agent, "run_safe_command") as redispatch, mock.patch.object(
                agent,
                "post_command_result",
                return_value=0,
            ) as report:
                agent.handle_commands(
                    args,
                    [command],
                    ledger=restarted_ledger,
                )
            redispatch.assert_not_called()
            self.assertEqual(report.call_args.args[2], "failed")
            self.assertEqual(
                report.call_args.args[3],
                "COMMAND_EXECUTION_INTERRUPTED_OUTCOME_UNKNOWN",
            )
            restarted_ledger.close()

    def test_state_change_without_platform_id_fails_closed_before_dispatch(self):
        args = argparse.Namespace(execute_safe=True)
        command = {"action": "startPatrol", "params": {"routeId": "main"}}
        with tempfile.TemporaryDirectory() as temporary:
            ledger = agent.CommandExecutionLedger(
                Path(temporary) / "commands.json"
            )
            with mock.patch.object(agent, "run_safe_command") as dispatch, mock.patch.object(
                agent,
                "post_command_result",
                return_value=0,
            ) as report:
                agent.handle_commands(args, [command], ledger=ledger)
            dispatch.assert_not_called()
            self.assertEqual(report.call_args.args[2], "rejected")
            self.assertEqual(
                report.call_args.args[3],
                "COMMAND_ID_REQUIRED_FOR_STATE_CHANGE",
            )
            ledger.close()

    def test_execution_ledger_migrates_seen_list_and_writes_private_atomically(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "commands.json"
            path.write_text(json.dumps(["old-1", "old-2"]))
            ledger = agent.CommandExecutionLedger(path)
            self.assertEqual(ledger.entries["old-1"]["state"], "reported")
            claimed, reason = ledger.claim(
                "new-1",
                "status",
                agent.command_fingerprint({"id": "new-1", "action": "status"}),
            )
            self.assertTrue(claimed, reason)
            payload = json.loads(path.read_text())
            self.assertEqual(payload["schema"], agent.COMMAND_LEDGER_SCHEMA)
            self.assertEqual(path.stat().st_mode & 0o777, 0o600)
            self.assertEqual(list(path.parent.glob(".*.tmp.*")), [])
            ledger.close()

    def test_execution_ledger_rejects_a_second_command_consumer(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "commands.json"
            first = agent.CommandExecutionLedger(path)
            second = agent.CommandExecutionLedger(path)
            self.assertTrue(first.healthy)
            self.assertFalse(second.healthy)
            self.assertIn("COMMAND_LEDGER_LOCK_ERROR", second.load_error)
            second.close()
            first.close()

    def test_command_poll_uses_cached_telemetry_with_fresh_clock(self):
        source = {
            "robotId": "dog-1",
            "timestamp": 100,
            "sentAt": "old",
            "telemetry": {"battery": {"soc": 80}},
        }
        with mock.patch.object(agent.time, "time", return_value=200.9), mock.patch.object(
            agent, "now_local_text", return_value="local-now"
        ), mock.patch.object(agent, "now_text", return_value="iso-now"):
            payload = agent.command_poll_payload(source, 7, 1.234)

        self.assertEqual(payload["timestamp"], 200)
        self.assertEqual(payload["sentAt"], "iso-now")
        self.assertEqual(payload["commandPoll"]["sequence"], 7)
        self.assertEqual(payload["commandPoll"]["telemetryAgeMs"], 1234)
        self.assertEqual(payload["telemetry"]["battery"]["soc"], 80)
        self.assertNotIn("commandPoll", source)

    def test_command_poll_network_backoff_is_bounded(self):
        self.assertEqual(agent.command_poll_delay(0.25, 0, 10), 0.25)
        self.assertEqual(agent.command_poll_delay(0.25, 1, 10), 0.5)
        self.assertEqual(agent.command_poll_delay(0.25, 3, 10), 2.0)
        self.assertEqual(agent.command_poll_delay(0.25, 20, 10), 10.0)

    def test_command_result_contains_local_dispatch_timing(self):
        args = argparse.Namespace(execute_safe=True)
        command = {
            "id": "timed",
            "action": "status",
            "createdAtEpoch": 122.75,
        }
        with mock.patch.object(
            agent,
            "run_safe_command",
            return_value=("success", "ok", {"runtime": "ready"}),
        ), mock.patch.object(agent, "post_command_result", return_value=0) as result:
            agent.handle_commands(
                args,
                [command],
                seen=set(),
                received_at_epoch=123.5,
            )

        detail = result.call_args.args[4]
        self.assertEqual(detail["timing"]["receivedAtEpoch"], 123.5)
        self.assertEqual(detail["timing"]["platformIssuedAtEpoch"], 122.75)
        self.assertEqual(detail["timing"]["platformToRobotReceiveMs"], 750.0)
        self.assertIn("dispatchCompletedAtEpoch", detail["timing"])
        self.assertGreaterEqual(detail["timing"]["dispatchElapsedMs"], 0)

    def test_runtime_calls_use_the_installed_warm_client(self):
        client = mock.Mock()
        client.call_start.return_value = {"clientMode": "warm", "success": True}
        client.call_trigger.return_value = {"clientMode": "warm", "success": True}
        agent._set_warm_runtime_client(client)
        try:
            start = agent.call_runtime_start({"mapVersion": "release-001"}, timeout=0.4)
            stop = agent.call_runtime_trigger("/go2/patrol/stop", timeout=0.8)
        finally:
            agent._set_warm_runtime_client(None)

        self.assertEqual(start["clientMode"], "warm")
        self.assertEqual(stop["clientMode"], "warm")
        client.call_start.assert_called_once_with(
            {"mapVersion": "release-001"},
            timeout=0.4,
        )
        client.call_trigger.assert_called_once_with(
            "/go2/patrol/stop",
            timeout=0.8,
        )

    def test_warm_runtime_client_can_recover_after_boot_time_init_failure(self):
        client = agent.WarmRuntimeClient(retry_interval=60.0)
        node = mock.Mock()
        attempts = []

        def initialize():
            attempts.append(1)
            if len(attempts) == 1:
                raise RuntimeError("runtime overlay not ready")
            client._node = node

        with mock.patch.object(client, "_initialize", side_effect=initialize):
            self.assertFalse(client.start())
            self.assertFalse(client.maintain())
            self.assertTrue(client.start(force_retry=True))

        self.assertEqual(len(attempts), 2)
        self.assertTrue(client.diagnostics()["ready"])
        self.assertEqual(client.diagnostics()["attemptCount"], 2)
        client.close()

    def test_warm_runtime_client_discards_a_broken_ros_context(self):
        client = agent.WarmRuntimeClient(retry_interval=5.0)
        node = mock.Mock()
        rclpy = mock.Mock()
        rclpy.ok.return_value = False
        client._node = node
        client._rclpy = rclpy

        result = client._call(
            "/go2/patrol/start",
            client=None,
            request=None,
            timeout=0.2,
        )

        self.assertEqual(result["message"], "RUNTIME_CONTEXT_NOT_OK")
        self.assertIsNone(client._node)
        self.assertFalse(client.diagnostics()["ready"])
        node.destroy_node.assert_called_once_with()

    def test_command_loop_owns_one_warm_client_for_its_lifetime(self):
        args = argparse.Namespace(
            cycles=1,
            seen_file=None,
            interval=0.25,
            max_backoff=10.0,
            telemetry_refresh_interval=5.0,
            run_file=None,
            drain_outbox_jobs=0,
        )
        telemetry = mock.Mock()
        telemetry.payload_for_poll.return_value = {"robotId": "dog-1"}
        runtime = mock.Mock()
        with mock.patch.object(
            agent,
            "CommandTelemetryCache",
            return_value=telemetry,
        ), mock.patch.object(
            agent,
            "WarmRuntimeClient",
            return_value=runtime,
        ), mock.patch.object(
            agent,
            "cmd_command_poll_once",
            return_value=0,
        ):
            result = agent.cmd_command_loop(args)

        self.assertEqual(result, 0)
        telemetry.start.assert_called_once_with()
        runtime.start.assert_called_once_with()
        runtime.close.assert_called_once_with()
        telemetry.close.assert_called_once_with()
        self.assertIsNone(agent._WARM_RUNTIME_CLIENT)

    def test_deployed_command_service_uses_fast_cached_polling(self):
        service = (REPOSITORY / "systemd/go2-saas-command.service").read_text()
        installer = (REPOSITORY / "scripts/install_saas_autostart.sh").read_text()
        starter = (REPOSITORY / "scripts/start_saas_loops.sh").read_text()
        for text in (service, installer, starter):
            self.assertIn("telemetry-refresh-interval", text)
            self.assertIn("max-backoff", text)
        self.assertIn("--interval 0.25", service)
        self.assertIn("KillMode=control-group", service)
        self.assertNotIn("KillMode=process", service)
        self.assertIn("--seen-file", starter)
        self.assertIn("GO2_SAAS_COMMAND_INTERVAL:-0.25", installer)
        self.assertIn("--install-only", installer)
        self.assertIn('install_mode="start"', installer)
        self.assertIn("systemctl restart", installer)
        self.assertNotIn("systemctl enable --now", installer)
        self.assertIn('multiprocessing.get_context("spawn")', agent.__loader__.get_source(agent.__name__))


if __name__ == "__main__":
    unittest.main()
