import pathlib
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]


class Nav2RuntimeContractTest(unittest.TestCase):
    def setUp(self):
        package = ROOT / "src" / "go2_nav2_runtime"
        self.config = (package / "config" / "go2_nav2_patrol.yaml").read_text()
        self.launch = (package / "launch" / "active_map_patrol.launch.py").read_text()
        self.manager = (
            package / "go2_nav2_runtime" / "patrol_runtime_manager.py"
        ).read_text()
        self.safe_node = (
            ROOT
            / "src"
            / "go2_fastlio_patrol"
            / "go2_fastlio_patrol"
            / "unitree_safe_cmd_node.py"
        ).read_text()
        self.sdk_receiver = (
            ROOT
            / "src"
            / "go2_cmd_vel_bridge"
            / "src"
            / "go2_sdk2_udp_receiver.cpp"
        ).read_text()

    def test_uses_humble_mppi_omni_follow_path(self):
        self.assertIn("plugin: nav2_mppi_controller::MPPIController", self.config)
        self.assertIn("motion_model: Omni", self.config)
        self.assertIn("goal.controller_id = \"FollowPath\"", self.manager)
        self.assertIn("goal.goal_checker_id = \"route_goal_checker\"", self.manager)
        self.assertIn("validate_nav2_profile(Path(nav2_config))", self.launch)
        self.assertIn("from go2_nav2_interfaces.srv import StartPatrol", self.manager)
        self.assertIn(
            'self.create_service(StartPatrol, "/go2/patrol/start"',
            self.manager,
        )
        self.assertIn("request.expected_map_version", self.manager)
        self.assertIn(
            '"initialization.xy_step": min(',
            self.launch,
        )
        self.assertIn("1.0, bundle.initialization_radius_m", self.launch)
        self.assertIn('"initialization.yaw_step_deg": min(', self.launch)
        self.assertIn("15.0, bundle.initialization_yaw_tolerance_deg", self.launch)

    def test_obstacle_chain_is_costmap_then_smoother_then_collision_monitor(self):
        self.assertIn("plugin: nav2_costmap_2d::VoxelLayer", self.config)
        self.assertIn("topic: /navigation/cloud_body", self.config)
        self.assertIn("use_path_orientations: true", self.config)
        self.assertIn("forward_preference: true", self.config)
        self.assertIn("vx_min: 0.0", self.config)
        self.assertIn("inflation_radius: 0.85", self.config)
        self.assertIn("cost_scaling_factor: 3.0", self.config)
        self.assertIn("width: 6\n", self.config)
        self.assertIn("height: 6\n", self.config)
        self.assertNotIn("width: 6.0", self.config)
        self.assertNotIn("height: 6.0", self.config)
        self.assertIn('"min_velocity": [0.0, -0.10, -0.45]', self.launch)
        self.assertNotIn('"min_velocity": [-min(speed', self.launch)
        self.assertIn("cmd_vel_in_topic: /nav2/smoothed_cmd_vel", self.config)
        self.assertIn("cmd_vel_out_topic: /patrol_cmd", self.config)
        self.assertIn('(\"cmd_vel\", \"/nav2/raw_cmd_vel\")', self.launch)
        self.assertIn('(\"cmd_vel_smoothed\", \"/nav2/smoothed_cmd_vel\")', self.launch)
        self.assertIn('"output_cmd_topic": "/cmd_vel"', self.launch)
        self.assertIn('executable="cmd_vel_udp_sender"', self.launch)
        self.assertIn('"go2_sdk2_udp_receiver"', self.launch)

    def test_twist_output_does_not_create_unitree_hardware_publisher(self):
        self.assertIn("self.pub = None", self.safe_node)
        self.assertIn(
            "else:\n            self.pub = self.create_publisher(Request",
            self.safe_node,
        )
        unconditional = (
            "self.pub = self.create_publisher(Request, "
            "self.sport_request_topic, 10)\n        self.twist_pub"
        )
        self.assertNotIn(unconditional, self.safe_node)
        self.assertIn("except KeyboardInterrupt:\n        pass", self.manager)

    def test_fast_start_has_attempt_timing_through_final_safe_command(self):
        timing = (
            ROOT
            / "src/go2_nav2_runtime/go2_nav2_runtime/start_timing.py"
        ).read_text()
        self.assertIn("StartAttemptTimeline.create", self.manager)
        self.assertIn("attempt.mark_goal_requested()", self.manager)
        self.assertIn("attempt.mark_goal_decision(True", self.manager)
        self.assertIn("attempt.mark_motion_authorized()", self.manager)
        self.assertIn("attempt.mark_first_final_nonzero()", self.manager)
        self.assertIn('self.declare_parameter("final_cmd_topic", "/cmd_vel")', self.manager)
        self.assertIn('"go2.start_timing.v1"', timing)
        self.assertIn('"activeStartAttempt"', self.manager)
        self.assertIn('"lastStartAttempt"', self.manager)

    def test_final_output_requires_exact_map_localization_and_runtime_authorization(self):
        self.assertIn('"expected_map_version": bundle.version_id', self.launch)
        self.assertIn('"require_runtime_authorization": True', self.launch)
        self.assertIn("localization_gate(", self.safe_node)
        self.assertIn("runtime_authorization_gate(", self.safe_node)
        self.assertIn("msg.header.frame_id != self.expected_cloud_frame", self.safe_node)

    def test_final_safety_watchdogs_accept_only_valid_clouds_within_250ms(self):
        localizer = (
            ROOT / "src/go2_map_manager/src/continuous_map_localizer.cpp"
        ).read_text()
        environment = (
            ROOT / "deploy/systemd_user/go2_runtime.env.example"
        ).read_text()
        self.assertIn("pointcloud_xyz_layout(", self.safe_node)
        self.assertIn("min_valid_cloud_points", self.safe_node)
        insufficient = self.safe_node.index(
            "if valid_point_count < self.min_valid_cloud_points"
        )
        refresh = self.safe_node.index("self.last_cloud_time = now")
        self.assertLess(insufficient, refresh)
        self.assertIn("row_base = row * msg.row_step", self.safe_node)
        self.assertIn("max(safety_timeouts) > 0.20", self.safe_node)
        self.assertIn('"cmd_timeout": safety_stream_timeout_s', self.launch)
        self.assertIn('"cloud_timeout": safety_stream_timeout_s', self.launch)
        self.assertIn('"localization_timeout": safety_stream_timeout_s', self.launch)
        self.assertIn(
            '"runtime_authorization_timeout": safety_stream_timeout_s',
            self.launch,
        )
        self.assertIn('"active_map_check_period_s": runtime_binding_check_period_s', self.launch)
        self.assertIn("status_publish_period_s_", localizer)
        self.assertIn("GO2_SAFETY_STREAM_TIMEOUT_S=0.20", environment)
        self.assertIn("GO2_RUNTIME_BINDING_CHECK_PERIOD_S=0.10", environment)

    def test_obstacle_stop_uses_hysteresis_before_resuming(self):
        self.assertIn("self.resume_distance", self.safe_node)
        self.assertIn("if self.obstacle_stop", self.safe_node)
        self.assertIn("resume_distance must not be below stop_distance", self.safe_node)

    def test_sdk_boundary_zeros_motion_on_startup_invalid_data_and_shutdown(self):
        self.assertIn("STARTUP_STOP", self.sdk_receiver)
        self.assertIn("INVALID_CMD_PACKET_STOP", self.sdk_receiver)
        self.assertIn("SIGTERM", self.sdk_receiver)
        self.assertIn("stop_signal_handler", self.sdk_receiver)
        self.assertIn("SHUTDOWN_STOP", self.sdk_receiver)
        self.assertIn("sanitize_planar_command", self.sdk_receiver)
        self.assertIn("if rclpy.ok():\n            try:", self.safe_node)
        self.assertIn("if rclpy.ok():\n            rclpy.shutdown()", self.safe_node)

    def test_active_runtime_requires_fresh_unitree_physical_state(self):
        core = (
            ROOT
            / "src/go2_nav2_runtime/go2_nav2_runtime/runtime_core.py"
        ).read_text()
        package = (ROOT / "src/go2_nav2_runtime/package.xml").read_text()
        safety_package = (ROOT / "src/go2_fastlio_patrol/package.xml").read_text()
        self.assertIn('self.require_robot_state = source == "active"', self.manager)
        self.assertIn('"/lf/sportmodestate"', self.manager)
        self.assertIn("ROBOT_POSTURE_NOT_READY", core)
        self.assertIn("ROBOT_NOT_STATIONARY", core)
        self.assertIn("<exec_depend>unitree_go</exec_depend>", package)
        self.assertIn("<depend>unitree_api</depend>", safety_package)

    def test_active_runtime_maintains_fastlio_health_before_start_requests(self):
        core = (
            ROOT
            / "src/go2_nav2_runtime/go2_nav2_runtime/runtime_core.py"
        ).read_text()
        environment = (
            ROOT / "deploy/systemd_user/go2_runtime.env.example"
        ).read_text()
        self.assertIn("class FastLioHealthTracker", core)
        self.assertIn('self.require_fastlio_health = source == "active"', self.manager)
        self.assertIn("Odometry", self.manager)
        self.assertIn("Path as NavPath", self.manager)
        self.assertIn('"fastlioHealth": fastlio_health', self.manager)
        self.assertIn('"/Odometry"', self.manager)
        self.assertIn("GO2_FASTLIO_SETTLE_WINDOW_S=5.0", environment)

    def test_active_runtime_records_low_overhead_cpu_evidence(self):
        self.assertIn("patrol_performance_monitor.py", self.launch)
        self.assertIn('LaunchConfiguration("runtime_log_dir")', self.launch)
        self.assertIn('"performance.jsonl"', self.launch)
        self.assertIn('executable="runtime_trace_recorder"', self.launch)
        setup = (ROOT / "src/go2_nav2_runtime/setup.py").read_text()
        recorder = (
            ROOT
            / "src/go2_nav2_runtime/go2_nav2_runtime/runtime_trace_recorder.py"
        ).read_text()
        self.assertIn("runtime_trace_recorder:main", setup)
        self.assertIn('"/localization/status"', recorder)
        self.assertIn('"/go2/runtime/status"', recorder)
        self.assertIn('"/go2/safety/status"', recorder)
        self.assertIn('"/nav2/raw_cmd_vel"', recorder)
        self.assertIn('"/nav2/smoothed_cmd_vel"', recorder)
        self.assertIn('"/patrol_cmd"', recorder)
        self.assertIn('"/cmd_vel"', recorder)
        self.assertIn('"/Odometry"', recorder)
        self.assertIn('"/navigation/cloud_body"', recorder)
        self.assertIn('"/lf/sportmodestate"', recorder)
        self.assertIn('"/go2/runtime/trace_status"', recorder)
        self.assertIn("max_file_bytes", recorder)
        self.assertIn("minimum_free_bytes", recorder)
        self.assertIn("self.create_timer(0.10", recorder)
        self.assertIn("evaluate_runtime_trace_gate", self.manager)
        self.assertIn('"runtimeTraceHealth"', self.manager)
        self.assertIn("GO2_RUNTIME_TRACE_STATUS_TIMEOUT_S", self.launch)

    def test_runtime_status_and_trace_pin_every_upstream_identity(self):
        for field in (
            '"runtimeProfileHash"',
            '"nav2ProfileHash"',
            '"controllerProfileId"',
            '"collisionProfileId"',
            '"calibrationHash"',
            '"robotId"',
            '"sensorId"',
        ):
            self.assertIn(field, self.manager)
        self.assertIn('"nav2_profile_hash": _sha256_file(nav2_config)', self.launch)
        self.assertIn("bundle.runtime_profile_path", self.manager)
        self.assertIn("hashlib.sha256", self.manager)
        recorder = (
            ROOT
            / "src/go2_nav2_runtime/go2_nav2_runtime/runtime_trace_recorder.py"
        ).read_text()
        self.assertIn('"runtimeProfileHash"', recorder)
        self.assertIn('"nav2ProfileHash"', recorder)
        self.assertIn('"calibrationHash"', recorder)
        self.assertIn('"robotId"', recorder)
        self.assertIn('"sensorId"', recorder)
        self.assertIn("localization_quality_profile_id", recorder)
        diagnostics = (
            ROOT
            / "src/go2_nav2_runtime/go2_nav2_runtime/runtime_diagnostics.py"
        ).read_text()
        self.assertIn("maximumRegistrationDeadlineMissCount", diagnostics)
        self.assertIn("minimumLocalMapTrackingPoints", diagnostics)

    def test_sdk_stopmove_events_are_structured_and_durable(self):
        self.assertIn("GO2_SDK_EVENT_LOG", self.launch)
        self.assertIn("go2.sdk_motion_event.v1", self.sdk_receiver)
        self.assertIn('event_log.Write("watchdog_stop"', self.sdk_receiver)
        self.assertIn('"move_failed"', self.sdk_receiver)
        self.assertIn('"invalid_packet_stop"', self.sdk_receiver)
        self.assertIn("receiver_exit_code = 12", self.sdk_receiver)
        self.assertIn("return receiver_exit_code", self.sdk_receiver)
        self.assertIn('"startup_stop"', self.sdk_receiver)
        self.assertIn('"shutdown_stop"', self.sdk_receiver)

    def test_recovered_localization_resumes_same_fixed_route_from_current_pose(self):
        self.assertIn("RECOVERABLE_LOCALIZATION_GATES", self.manager)
        self.assertIn(
            "self.resume_pending = reason in RECOVERABLE_LOCALIZATION_GATES",
            self.manager,
        )
        self.assertIn("def _request_resume", self.manager)
        self.assertIn("self._resume_goal_response_callback", self.manager)
        self.assertIn('self.runtime_state = "RESUMING"', self.manager)
        self.assertIn('"resumeCount": self.resume_count', self.manager)
        resume = self.manager[
            self.manager.index("def _request_resume") :
            self.manager.index("def _verify_runtime_binding")
        ]
        self.assertIn("goal.path = self.path", resume)
        self.assertNotIn("_make_path", resume)
        self.assertNotIn("initialization", resume)
        self.assertNotIn("sleep(", self.manager)
        self.assertNotIn("subprocess", self.manager)

    def test_runtime_loads_only_activated_immutable_bundle(self):
        self.assertIn("load_runtime_bundle(map_store_root, site_id", self.launch)
        self.assertIn("routeArtifact", (ROOT / "src" / "go2_site_ops" / "go2_site_ops" / "map_store.py").read_text())
        self.assertNotIn(".csv", self.manager)
        self.assertNotIn("anchor", self.manager.lower())
        self.assertIn("RuntimeArtifactGuard.capture", self.manager)
        self.assertIn("full_map_audit_period_s", self.manager)
        self.assertIn("store=self.map_store", self.manager)
        self.assertIn('self.runtime_source == "active"', self.manager)
        self.assertNotIn("self.candidate_guard", self.manager)

    def test_active_release_change_restarts_one_coherent_runtime_generation(self):
        service = (
            ROOT / "deploy" / "systemd_user" / "go2-active-map-runtime.service"
        ).read_text()
        environment = (
            ROOT / "deploy" / "systemd_user" / "go2_runtime.env.example"
        ).read_text()
        self.assertIn("runtime_binding_fault_at", self.manager)
        self.assertIn("binding_shutdown_delay_s", self.manager)
        self.assertIn("self.exit_code = 75", self.manager)
        self.assertIn("OnProcessExit", self.launch)
        self.assertIn("target_action=manager_node", self.launch)
        self.assertNotIn('name="patrol_runtime_manager",\n            output="screen",\n            respawn=True', self.launch)
        self.assertIn("Restart=always", service)
        self.assertIn("GO2_MAP_STORE_ROOT=/data/go2/maps", environment)
        self.assertIn('"runtimeInstanceId": self.runtime_instance_id', self.manager)
        self.assertIn('"publishedAt": time.time()', self.manager)

    def test_tilted_lidar_enters_navigation_only_through_validated_mount(self):
        self.assertIn('executable="mount_tf_publisher"', self.launch)
        self.assertIn('"release_calibration_bundle_path": str(', self.launch)
        self.assertIn("bundle.calibration_bundle_path", self.launch)
        self.assertIn("robot_id != bundle.robot_id", self.launch)
        self.assertIn('executable="calibrated_cloud_transformer"', self.launch)
        self.assertIn('"input_topic": "/navigation/cloud_lidar"', self.launch)
        self.assertIn('"output_topic": "/navigation/cloud_body"', self.launch)

    def test_replay_uses_simulated_clock_and_cannot_reach_the_robot(self):
        self.assertIn('DeclareLaunchArgument("use_sim_time"', self.launch)
        self.assertIn('DeclareLaunchArgument("hardware_output_enabled"', self.launch)
        self.assertIn('if hardware_output == "true"', self.launch)


if __name__ == "__main__":
    unittest.main()
