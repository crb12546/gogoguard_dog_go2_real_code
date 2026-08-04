#!/usr/bin/env python3
"""Run a sealed validation plan without ever enabling robot hardware output."""

from __future__ import annotations

import json
import os
import signal
import subprocess
import threading
import time
from pathlib import Path

import rclpy
from go2_nav2_interfaces.srv import StartPatrol
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rosbag2_interfaces.srv import Pause, Resume
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .scenario_core import CONTROL_SCHEMA
from .suite_plan import (
    SuitePlanError,
    bag_sha256,
    load_suite_plan,
    verify_trace_manifest,
)


class SuiteRunError(RuntimeError):
    pass


class ValidationSuiteRunner(Node):
    def __init__(self):
        super().__init__("validation_suite_runner")
        self.declare_parameter("plan_path", "")
        self.declare_parameter("output_dir", "")
        self.declare_parameter("startup_timeout_s", 30.0)
        self.declare_parameter("scenario_timeout_s", 900.0)
        self.declare_parameter("playback_rate", 1.0)
        plan_path = Path(str(self.get_parameter("plan_path").value).strip())
        self.plan = load_suite_plan(plan_path)
        self.dataset_root = Path(self.plan["datasetRoot"]).resolve()
        output = Path(str(self.get_parameter("output_dir").value).strip()).resolve()
        if output != self.dataset_root:
            raise SuiteRunError("output_dir must be the sealed plan dataset root")
        self.startup_timeout_s = float(self.get_parameter("startup_timeout_s").value)
        self.scenario_timeout_s = float(self.get_parameter("scenario_timeout_s").value)
        self.playback_rate = float(self.get_parameter("playback_rate").value)
        if (
            self.startup_timeout_s <= 0.0
            or self.scenario_timeout_s <= 0.0
            or self.playback_rate <= 0.0
        ):
            raise SuiteRunError("runner timeouts and playback rate must be positive")

        self.control = self.create_publisher(
            String, "/validation/scenario_control", 20
        )
        self.reset_client = self.create_client(Trigger, "/localization/reset")
        self.start_client = self.create_client(StartPatrol, "/go2/patrol/start")
        self.stop_client = self.create_client(Trigger, "/go2/patrol/stop")
        self.pause_client = self.create_client(Pause, "/rosbag2_player/pause")
        self.resume_client = self.create_client(Resume, "/rosbag2_player/resume")
        self.create_subscription(
            String, "/localization/status", self._localization_status, 20
        )
        self.create_subscription(String, "/go2/runtime/status", self._runtime_status, 20)
        self.tracking = threading.Event()
        self.route_completed = threading.Event()
        self.done = threading.Event()
        self.exit_code = 1
        self.player = None
        self.player_bag = None
        self.player_bag_sha256 = None
        self.worker = None
        self.create_timer(0.1, self._start_worker_once)
        self.create_timer(0.1, self._shutdown_when_done)

    def _start_worker_once(self):
        if self.worker is None:
            self.worker = threading.Thread(target=self._run, daemon=True)
            self.worker.start()

    def _shutdown_when_done(self):
        if self.done.is_set() and rclpy.ok():
            rclpy.shutdown()

    def _localization_status(self, message):
        try:
            payload = json.loads(message.data)
        except (TypeError, ValueError):
            return
        bindings = self.plan["bindings"]
        if (
            isinstance(payload, dict)
            and payload.get("schemaVersion") == 1
            and payload.get("mapVersion") == bindings["expectedMapVersion"]
            and payload.get("state") == "TRACKING"
            and payload.get("usable") is True
        ):
            self.tracking.set()

    def _runtime_status(self, message):
        try:
            payload = json.loads(message.data)
        except (TypeError, ValueError):
            return
        if isinstance(payload, dict) and payload.get("state") == "COMPLETED":
            self.route_completed.set()

    def _wait_until(self, predicate, timeout, label):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            if self.player is not None and self.player.poll() is not None:
                raise SuiteRunError("bag ended while waiting for %s" % label)
            time.sleep(0.02)
        raise SuiteRunError("timeout waiting for %s" % label)

    def _call(self, client, request, label, timeout=None):
        timeout = self.startup_timeout_s if timeout is None else timeout
        if not client.wait_for_service(timeout_sec=timeout):
            raise SuiteRunError("service unavailable: %s" % label)
        future = client.call_async(request)
        self._wait_until(future.done, timeout, label)
        try:
            response = future.result()
        except Exception as exc:
            raise SuiteRunError("service failed %s: %s" % (label, exc)) from exc
        if hasattr(response, "success") and response.success is not True:
            raise SuiteRunError("%s rejected: %s" % (label, response.message))
        return response

    def _publish_control(self, suite, event, **fields):
        payload = {"schema": CONTROL_SCHEMA, "suite": suite, "event": event, **fields}
        message = String()
        message.data = json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
        self.control.publish(message)
        time.sleep(0.05)

    def _verify_player_bag(self, bag, expected_sha256, label):
        actual = bag_sha256(bag)
        if actual != expected_sha256:
            raise SuiteRunError("sealed bag changed %s" % label)

    def _start_player(self, record, label):
        if self.player is not None:
            raise SuiteRunError("another bag player is already active")
        bag = (self.dataset_root / record["bag"]).resolve()
        self._verify_player_bag(bag, record["bagSha256"], label)
        log_path = self.dataset_root / ("runner-%s.log" % label)
        if log_path.exists():
            raise SuiteRunError("runner log already exists: %s" % log_path.name)
        log_handle = log_path.open("wb")
        command = [
            "ros2",
            "bag",
            "play",
            str(bag),
            "--clock",
            "--start-paused",
            "--disable-keyboard-controls",
            "--rate",
            str(self.playback_rate),
        ]
        try:
            self.player = subprocess.Popen(
                command,
                stdin=subprocess.DEVNULL,
                stdout=log_handle,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        except Exception:
            log_handle.close()
            raise
        self.player_log = log_handle
        self.player_bag = bag
        self.player_bag_sha256 = record["bagSha256"]
        self._wait_until(
            lambda: self.resume_client.service_is_ready(),
            self.startup_timeout_s,
            "rosbag player",
        )

    def _finish_player(self, label):
        process = self.player
        if process is None:
            raise SuiteRunError("no active player for %s" % label)
        try:
            return_code = process.wait(timeout=self.scenario_timeout_s)
        except subprocess.TimeoutExpired as exc:
            self._terminate_player()
            raise SuiteRunError("scenario timed out: %s" % label) from exc
        finally:
            self.player = None
            self.player_log.close()
        if return_code != 0:
            raise SuiteRunError("rosbag player failed for %s: exit %d" % (label, return_code))
        self._wait_until(
            lambda: not self.resume_client.service_is_ready(),
            self.startup_timeout_s,
            "previous rosbag player shutdown",
        )
        self._verify_player_bag(self.player_bag, self.player_bag_sha256, label)
        self.player_bag = None
        self.player_bag_sha256 = None

    def _terminate_player(self):
        if self.player is None:
            return
        process = self.player
        if process.poll() is None:
            try:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=5.0)
            except (OSError, subprocess.TimeoutExpired):
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except OSError:
                    pass
        self.player = None
        self.player_bag = None
        self.player_bag_sha256 = None
        if getattr(self, "player_log", None) is not None:
            self.player_log.close()

    def _reset_localization(self):
        self.tracking.clear()
        self._call(self.reset_client, Trigger.Request(), "localization reset")

    def _resume(self):
        self._call(self.resume_client, Resume.Request(), "rosbag resume")

    def _pause(self):
        self._call(self.pause_client, Pause.Request(), "rosbag pause")

    def _wait_tracking_then_pause(self):
        self._resume()
        self._wait_until(
            self.tracking.is_set,
            self.scenario_timeout_s,
            "usable candidate localization",
        )
        self._pause()

    def _run_localization(self, record):
        scenario_id = record["scenarioId"]
        label = "localization-%s" % scenario_id
        self._reset_localization()
        self._start_player(record, label)
        self._publish_control(
            "localization",
            "start",
            scenarioId=scenario_id,
            purpose=record["purpose"],
        )
        self._resume()
        self._finish_player(label)
        self._publish_control("localization", "stop", scenarioId=scenario_id)

    def _start_patrol(self):
        self.route_completed.clear()
        request = StartPatrol.Request()
        request.expected_map_version = self.plan["bindings"]["expectedMapVersion"]
        request.expected_route_id = ""
        self._call(self.start_client, request, "patrol start")

    def _stop_patrol(self):
        try:
            self._call(self.stop_client, Trigger.Request(), "patrol stop", timeout=5.0)
        except SuiteRunError as exc:
            self.get_logger().error(str(exc))

    def _run_route(self):
        label = "route"
        self._reset_localization()
        self._start_player(self.plan["route"], label)
        self._wait_tracking_then_pause()
        self._start_patrol()
        self._publish_control("route", "start")
        self._resume()
        self._finish_player(label)
        if not self.route_completed.wait(timeout=2.0):
            raise SuiteRunError("route bag ended without Nav2 completion")
        self._publish_control("route", "stop")
        self._stop_patrol()

    def _run_full_safety(self, record):
        kind = record["kind"]
        label = "safety-%s" % kind
        self._reset_localization()
        self._start_player(record, label)
        self._wait_tracking_then_pause()
        self._start_patrol()
        self._publish_control("safety", "start", kind=kind)
        self._resume()
        self._finish_player(label)
        self._publish_control("safety", "stop", kind=kind)
        self._stop_patrol()

    def _run_gate_fixture(self, record):
        kind = record["kind"]
        label = "safety-%s" % kind
        self._start_player(record, label)
        self._publish_control("safety", "start", kind=kind)
        self._resume()
        self._finish_player(label)
        self._publish_control("safety", "stop", kind=kind)

    def _run(self):
        failure_path = self.dataset_root / "validation_suite_failure.json"
        try:
            self._wait_until(
                lambda: self.control.get_subscription_count() >= 2,
                self.startup_timeout_s,
                "validation recorder and safety adapter",
            )
            for record in self.plan["localization"]:
                self._run_localization(record)
            self._run_route()
            for record in self.plan["safety"]:
                if record["profile"] == "full_stack":
                    self._run_full_safety(record)
                else:
                    self._run_gate_fixture(record)
            self._publish_control("all", "finalize")
            manifest = self.dataset_root / "trace_manifest.json"
            self._wait_until(
                manifest.is_file, self.startup_timeout_s, "trace manifest"
            )
            verify_trace_manifest(
                self.dataset_root,
                plan_hash=self.plan["planHash"],
                sealed_input_hash=self.plan["sealedInputHash"],
                bindings=self.plan["bindings"],
            )
            self.exit_code = 0
        except Exception as exc:
            self._terminate_player()
            self._stop_patrol()
            payload = {
                "schema": "go2.validation_suite_failure.v1",
                "failedAt": time.time(),
                "error": str(exc),
                "planHash": self.plan.get("planHash"),
            }
            temporary = failure_path.with_suffix(".tmp")
            temporary.write_text(
                json.dumps(payload, ensure_ascii=False, sort_keys=True, indent=2),
                encoding="utf-8",
            )
            os.replace(temporary, failure_path)
            self.get_logger().fatal("validation suite failed: %s" % exc)
            self.exit_code = 2
        finally:
            self.done.set()


def main(args=None):
    rclpy.init(args=args)
    node = None
    executor = MultiThreadedExecutor(num_threads=4)
    exit_code = 2
    try:
        node = ValidationSuiteRunner()
        executor.add_node(node)
        executor.spin()
        if node.worker is not None:
            node.worker.join(timeout=2.0)
        exit_code = node.exit_code
    except (RuntimeError, SuitePlanError) as exc:
        rclpy.logging.get_logger("validation_suite_runner").fatal(str(exc))
    finally:
        if node is not None:
            executor.remove_node(node)
            node.destroy_node()
        executor.shutdown()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(exit_code)


if __name__ == "__main__":
    main()
