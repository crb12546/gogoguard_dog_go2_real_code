import json
import pathlib
import re
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[1]


class ContinuousLocalizationContractTests(unittest.TestCase):
    def setUp(self):
        self.source = (
            ROOT / "src" / "go2_map_manager" / "src" / "continuous_map_localizer.cpp"
        ).read_text(encoding="utf-8")
        self.cmake = (ROOT / "src" / "go2_map_manager" / "CMakeLists.txt").read_text(
            encoding="utf-8"
        )

    def test_publishes_map_to_odom_and_explicit_quality_gate(self):
        self.assertIn('transform.header.frame_id = map_frame_', self.source)
        self.assertIn('transform.child_frame_id = odom_frame_', self.source)
        self.assertIn('"/localization/usable"', self.source)
        self.assertIn('"/localization/status"', self.source)
        self.assertIn("hessian_condition", self.source)

    def test_never_rewrites_or_anchors_a_route(self):
        self.assertNotIn("route_file", self.source)
        self.assertNotIn("out_route", self.source)
        self.assertNotIn("anchor_route", self.source)
        self.assertNotIn(".csv", self.source)

    def test_requires_body_frame_cloud_and_versioned_map(self):
        self.assertIn('"/navigation/cloud_body"', self.source)
        self.assertIn('message->header.frame_id != base_frame_', self.source)
        self.assertIn('"map_version is required; unversioned maps are forbidden"', self.source)

    def test_small_gicp_is_pinned_and_not_fetched_by_colcon(self):
        lock = json.loads((ROOT / "dependencies" / "small_gicp.lock.json").read_text())
        installer = (ROOT / "tools" / "install_small_gicp.sh").read_text()
        self.assertRegex(lock["commit"], r"^[0-9a-f]{40}$")
        self.assertIn(lock["commit"], installer)
        self.assertIn("find_package(small_gicp 1.0 REQUIRED CONFIG)", self.cmake)
        self.assertIn("small_gicp::small_gicp", self.cmake)
        self.assertNotIn("FetchContent", self.cmake)
        self.assertIn("-DBUILD_WITH_PCL=ON", installer)
        self.assertTrue(lock["buildOptions"]["BUILD_WITH_PCL"])

    def test_map_manager_builds_new_node(self):
        self.assertRegex(
            self.cmake,
            re.compile(r"add_executable\(continuous_map_localizer\s+src/continuous_map_localizer.cpp"),
        )

    def test_standalone_launch_preserves_numeric_parameter_types(self):
        launch = (
            ROOT / "src/go2_map_manager/launch/continuous_map_localizer.launch.py"
        ).read_text(encoding="utf-8")
        self.assertIn("from launch_ros.parameter_descriptions import ParameterValue", launch)
        self.assertIn('LaunchConfiguration("initial_x"), value_type=float', launch)
        self.assertIn('LaunchConfiguration("initial_y"), value_type=float', launch)

    def test_coordinate_contract_exposes_localization_interfaces(self):
        contract = json.loads(
            (ROOT / "src" / "go2_site_ops" / "config" / "coordinate_contract.json").read_text()
        )
        topics = {item["topic"]: item for item in contract["topic_frames"]}
        self.assertEqual(topics["/localization/pose"]["frame_role"], "map")
        self.assertEqual(topics["/localization/usable"]["semantic"], "motion_safety_gate")

    def test_controlled_reset_revokes_pose_before_a_new_initial_search(self):
        self.assertIn('"/localization/reset"', self.source)
        self.assertIn("has_transform_ = false", self.source)
        self.assertIn("odometry_.clear()", self.source)
        self.assertIn("state_machine_.begin_search()", self.source)
        self.assertIn("motion remains blocked until fresh initial search succeeds", self.source)
        self.assertIn("find_package(std_srvs REQUIRED)", self.cmake)

    def test_replay_can_derive_odom_to_base_tf_only_from_raw_odometry(self):
        self.assertIn('"publish_odom_base_tf"', self.source)
        self.assertIn("transform.header = message->header", self.source)
        self.assertIn("transform.child_frame_id = base_frame_", self.source)

    def test_initial_search_uses_time_aligned_multiframe_evidence_and_bounded_refinement(self):
        self.assertIn("append_initial_scan(raw, odom, cloud_stamp)", self.source)
        self.assertIn("current_base_from_odom * sample.odom_from_base", self.source)
        self.assertIn("initialization.accumulation_window_s", self.source)
        self.assertIn("initialization.screening_iterations", self.source)
        self.assertIn("initialization.screening_min_inlier_ratio", self.source)
        self.assertIn("initialization.max_refine_candidates", self.source)
        self.assertIn("screening_registration_.setInputSource(scan)", self.source)
        self.assertIn("coarse_registration_.setInputSource(scan)", self.source)
        configuration = (
            ROOT / "src" / "go2_map_manager" / "config" / "continuous_map_localizer.yaml"
        ).read_text(encoding="utf-8")
        self.assertIn("initialization.screening_iterations: 5", configuration)
        self.assertIn("initialization.screening_min_inlier_ratio: 0.05", configuration)
        self.assertNotIn("initialization.screening_iterations: 3", configuration)

    def test_initial_result_must_remain_inside_sealed_start_zone(self):
        self.assertIn("initialization.yaw_center_deg", self.source)
        self.assertIn("initialization.yaw_radius_deg", self.source)
        self.assertIn("initial_result_within_declared_zone", self.source)
        self.assertIn("initial_result_outside_declared_zone", self.source)
        registration_helper = self.source[
            self.source.index("RegistrationRun run_registration(") :
            self.source.index("bool materially_different(")
        ]
        self.assertNotIn("setInputSource", registration_helper)

    def test_initial_search_zone_is_map_pose_not_current_odom_origin(self):
        self.assertIn("initial_pose_seed(", self.source)
        self.assertIn("guess_map_from_base", self.source)
        self.assertNotIn("guess_map_from_odom * odom.odom_from_base", self.source)
        initial_search = self.source[
            self.source.index("RegistrationRun initial_search(") :
            self.source.index("bool initial_result_within_declared_zone(")
        ]
        self.assertNotIn("const OdomSample & odom", initial_search)
        self.assertIn(
            "screening_registration_, scan, guess_map_from_base,",
            initial_search,
        )

    def test_initial_and_tracking_compute_are_bounded_before_runtime(self):
        store = (
            ROOT / "src/go2_site_ops/go2_site_ops/map_store.py"
        ).read_text(encoding="utf-8")
        self.assertIn("initial_xy_radius_ > 6.0", self.source)
        self.assertIn("initial_seed_count > 2000", self.source)
        self.assertIn("registration_threads_ > 4", self.source)
        self.assertIn("update_period_s_ < 0.2", self.source)
        self.assertIn("update_period_s_ > 0.5", self.source)
        self.assertIn("radius > 6.0", store)

    def test_stale_registration_stops_tf_then_forces_lost(self):
        self.assertIn("tracking.usable_timeout_s", self.source)
        self.assertIn("tracking.lost_timeout_s", self.source)
        self.assertIn('last_assessment_.reason = "localization_input_timeout"', self.source)
        self.assertIn("state_machine_.mark_lost()", self.source)
        transform = self.source[
            self.source.index("void publish_transform()") :
            self.source.index("std::string map_file_")
        ]
        self.assertIn("if (!localization_usable())", transform)

    def test_lost_recovery_is_centered_on_last_trusted_prediction_not_startup(self):
        self.assertIn("void begin_recovery_search", self.source)
        self.assertIn(
            "map_from_odom_ * current_odom->odom_from_base",
            self.source,
        )
        self.assertIn("recovery_search_active_ = true", self.source)
        self.assertIn('"recovery.xy_radius"', self.source)
        self.assertIn(r'\"searchMode\"', self.source)
        initial_search = self.source[
            self.source.index("RegistrationRun initial_search(") :
            self.source.index("bool initial_result_within_declared_zone(")
        ]
        self.assertIn("const double center_x = search_center_x()", initial_search)
        self.assertNotIn("initial_x_, initial_y_", initial_search)

    def test_registration_deadline_is_visible_for_cpu_tuning(self):
        self.assertIn(r'\"registrationMs\"', self.source)
        self.assertIn(r'\"maximumRegistrationMs\"', self.source)
        self.assertIn(r'\"registrationDeadlineMissCount\"', self.source)
        self.assertIn("LOCALIZATION_CPU", self.source)

    def test_full_map_is_indexed_once_and_registration_uses_nearby_map(self):
        self.assertIn("pcl/kdtree/kdtree_flann.h", self.source)
        self.assertIn("tracking_map_index_.setInputCloud(full_tracking_map_)", self.source)
        self.assertIn("coarse_map_index_.setInputCloud(full_coarse_map_)", self.source)
        self.assertIn("refresh_local_maps(local_map_center, false)", self.source)
        self.assertIn("local_map_refresh_distance_m_", self.source)
        self.assertIn(r'\"localMapTrackingPoints\"', self.source)
        self.assertIn(r'\"localMapRefreshMs\"', self.source)
        self.assertIn("LOCAL_MAP_REFRESH", self.source)

    def test_map_version_selects_one_enforced_quality_profile(self):
        runtime = (
            ROOT / "src/go2_nav2_runtime/go2_nav2_runtime/runtime_core.py"
        ).read_text(encoding="utf-8")
        release = (
            ROOT
            / "services/go2_mapping_pipeline/go2_mapping_pipeline/release.py"
        ).read_text(encoding="utf-8")
        launch = (
            ROOT / "src/go2_nav2_runtime/launch/active_map_patrol.launch.py"
        ).read_text(encoding="utf-8")
        self.assertIn('"quality.profile_id"', self.source)
        self.assertIn('registration_type_ != "VGICP"', self.source)
        self.assertIn("parameters do not match sealed quality profile", self.source)
        self.assertIn("resolve_localization_quality_profile", runtime)
        self.assertIn("bundle.localization_quality.ros_parameters()", launch)
        self.assertIn('"qualityProfileId": "go2-vgicp-orin-v1"', release)

    def test_ndt_gicp_vgicp_ab_benchmark_is_built_and_structured(self):
        benchmark = (
            ROOT
            / "src/go2_map_manager/src/localization_registration_benchmark.cpp"
        ).read_text(encoding="utf-8")
        self.assertIn("pcl::NormalDistributionsTransform", benchmark)
        self.assertIn("pcl::GeneralizedIterativeClosestPoint", benchmark)
        self.assertIn('setRegistrationType("VGICP")', benchmark)
        self.assertIn("go2.localization_registration_benchmark.v1", benchmark)
        self.assertIn("localization_registration_benchmark", self.cmake)

    def test_status_heartbeat_is_faster_than_final_safety_timeout(self):
        configuration = (
            ROOT / "src/go2_map_manager/config/continuous_map_localizer.yaml"
        ).read_text(encoding="utf-8")
        self.assertIn('declare_parameter<double>("status_publish_period_s", 0.1)', self.source)
        self.assertIn("status_publish_period_s_ > 0.1", self.source)
        self.assertIn("status_publish_period_s: 0.1", configuration)


if __name__ == "__main__":
    unittest.main()
