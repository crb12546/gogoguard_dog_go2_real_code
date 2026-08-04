#!/usr/bin/env python3
"""Protect the startup ordering and cross-process string contracts."""

import ast
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock


REPOSITORY = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPOSITORY / "scripts"))

import go2_saas_agent as agent  # noqa: E402


class RuntimeContractsTest(unittest.TestCase):
    def test_startup_plan_still_contains_57_ordered_steps(self):
        source = (REPOSITORY / "scripts/go2_saas_agent.py").read_text()
        tree = ast.parse(source)
        start_function = next(
            node
            for node in ast.walk(tree)
            if isinstance(node, ast.FunctionDef)
            and node.name == "start_patrol_command"
        )
        commands_assignment = next(
            node
            for node in start_function.body
            if isinstance(node, ast.Assign)
            and any(
                isinstance(target, ast.Name)
                and target.id == "commands"
                for target in node.targets
            )
        )

        self.assertIsInstance(commands_assignment.value, ast.List)
        self.assertEqual(len(commands_assignment.value.elts), 57)

    def test_horizontal_startup_uses_interlock_as_last_motion_gate(self):
        route = (
            REPOSITORY
            / "src/go2_fastlio_patrol/routes/xbf8.csv"
        )
        route_info = {}
        with tempfile.TemporaryDirectory() as temporary, mock.patch.object(
            agent,
            "PATROL_RUNS_DIR",
            Path(temporary),
        ):
            command = agent.start_patrol_command(
                route,
                {
                    "speed": 0.5,
                    "loopMode": "once",
                    "localizationMode": "manual_anchor",
                },
                route_info,
            )

        run_directory = Path(route_info["patrolRunDir"])
        motion_file = run_directory / ".motion_enabled"
        release_command = "touch %s;" % motion_file
        self.assertTrue(route_info["horizontalFrameEnabled"])
        self.assertEqual(
            Path(route_info["followerRoutePath"]).name,
            "route_horizontal.csv",
        )
        self.assertIn("-p k_yaw:=0.900", command)
        self.assertIn("-p max_yaw_rate:=0.450", command)
        self.assertIn("-p lookahead_distance:=0.600", command)
        self.assertIn(release_command, command)
        self.assertLess(
            command.index("PATROL_START_GATE_FAILED"),
            command.index(release_command),
        )
        self.assertLess(
            command.index(release_command),
            command.index("FOLLOWER_MOTION_INTERLOCK_RELEASED"),
        )

    def test_ready_log_signals_have_producers_and_consumers(self):
        follower = (
            REPOSITORY / "scripts/waypoint_follower_go2_2_trace.py"
        ).read_text()
        agent_source = (
            REPOSITORY / "scripts/go2_saas_agent.py"
        ).read_text()
        for signal in (
            "FOLLOWER_EXACT_TRACE_READY",
            "FOLLOWER_ODOM_READY",
            "FOLLOWER_HORIZONTAL_FRAME_READY",
            "FOLLOWER_MOTION_INTERLOCK_RELEASED",
        ):
            self.assertIn(signal, follower)
            self.assertIn(signal, agent_source)

    def test_motion_topic_chain_is_contiguous(self):
        follower = (
            REPOSITORY
            / "src/go2_fastlio_patrol/go2_fastlio_patrol/waypoint_follower_go2_2.py"
        ).read_text()
        safe = (
            REPOSITORY
            / "src/go2_fastlio_patrol/go2_fastlio_patrol/unitree_safe_cmd_node.py"
        ).read_text()
        agent_source = (
            REPOSITORY / "scripts/go2_saas_agent.py"
        ).read_text()
        sender = (
            REPOSITORY
            / "src/go2_cmd_vel_bridge/src/cmd_vel_udp_sender.cpp"
        ).read_text()
        receiver = (
            REPOSITORY
            / "src/go2_cmd_vel_bridge/src/go2_sdk2_udp_receiver.cpp"
        ).read_text()
        self.assertIn("'/patrol_cmd'", follower)
        self.assertIn("'/patrol_cmd'", safe)
        self.assertIn("'/go2/safety/status'", safe)
        self.assertIn("safety_status_payload", safe)
        self.assertIn("-p output_cmd_topic:=/cmd_vel", agent_source)
        self.assertIn('"/cmd_vel"', sender)
        self.assertIn("sport_client.Move", receiver)
        self.assertIn("CMD_WATCHDOG_STOP", receiver)

    def test_posture_change_is_explicit_and_never_part_of_map_runtime_restart(self):
        receiver = (
            REPOSITORY
            / "src/go2_cmd_vel_bridge/src/go2_sdk2_udp_receiver.cpp"
        ).read_text()
        target_launch = (
            REPOSITORY
            / "src/go2_nav2_runtime/launch/active_map_patrol.launch.py"
        ).read_text()
        agent_source = (
            REPOSITORY / "scripts/go2_saas_agent.py"
        ).read_text()
        self.assertIn('std::string(argv[3]) != "prepare-posture"', receiver)
        self.assertIn("if (prepare_posture)", receiver)
        self.assertNotIn('"prepare-posture"', target_launch)
        self.assertIn("5005 prepare-posture", agent_source)

    def test_recording_producer_uses_unambiguous_failure_status(self):
        producer = (
            REPOSITORY / "scripts/route_recording_blackbox.py"
        ).read_text()
        self.assertIn(
            '"status": "complete" if not errors else "incomplete"',
            producer,
        )
        self.assertNotIn(
            'else "complete_with_warnings"',
            producer,
        )

    def test_legacy_line_controller_params_do_not_change_deployed_plan(self):
        route = (
            REPOSITORY
            / "src/go2_fastlio_patrol/routes/xbf8.csv"
        )
        legacy_params = {
            "kYaw": 1.1,
            "trackingLookaheadDistance": 0.66,
            "maxCorrectionAngleDeg": 15,
            "lineDeadband": 0.04,
            "cornerAngleDeg": 40,
            "useRouteSpeed": True,
        }
        fixed_run = Path("/tmp/go2-contract/run")
        with mock.patch.object(
            agent,
            "next_patrol_run_dir",
            return_value=fixed_run,
        ), mock.patch.object(
            agent.time,
            "strftime",
            return_value="2026-08-01T00:00:00+0800",
        ):
            baseline = agent.start_patrol_command(
                route,
                {
                    "speed": 0.5,
                    "loopMode": "once",
                    "localizationMode": "manual_anchor",
                },
                {},
            )
            with_legacy = agent.start_patrol_command(
                route,
                {
                    "speed": 0.5,
                    "loopMode": "once",
                    "localizationMode": "manual_anchor",
                    **legacy_params,
                },
                {},
            )

        self.assertEqual(with_legacy, baseline)


if __name__ == "__main__":
    unittest.main()
