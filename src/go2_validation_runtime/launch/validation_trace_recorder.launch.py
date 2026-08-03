"""Launch the external-reference trace recorder for one sealed replay run."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument("output_dir"),
        DeclareLaunchArgument("reference_kind"),
        DeclareLaunchArgument("localization_map_hash"),
        DeclareLaunchArgument("route_hash"),
        DeclareLaunchArgument("runtime_profile_hash"),
        DeclareLaunchArgument("plan_hash"),
        DeclareLaunchArgument("sealed_input_hash"),
        DeclareLaunchArgument("expected_map_version"),
        DeclareLaunchArgument("expected_start_x"),
        DeclareLaunchArgument("expected_start_y"),
        DeclareLaunchArgument("expected_start_yaw"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
    ]
    recorder = Node(
        package="go2_validation_runtime",
        executable="validation_trace_recorder",
        name="validation_trace_recorder",
        output="screen",
        parameters=[
            {
                "output_dir": LaunchConfiguration("output_dir"),
                "reference_kind": LaunchConfiguration("reference_kind"),
                "localization_map_hash": LaunchConfiguration("localization_map_hash"),
                "route_hash": LaunchConfiguration("route_hash"),
                "runtime_profile_hash": LaunchConfiguration("runtime_profile_hash"),
                "plan_hash": LaunchConfiguration("plan_hash"),
                "sealed_input_hash": LaunchConfiguration("sealed_input_hash"),
                "expected_map_version": LaunchConfiguration("expected_map_version"),
                "expected_start.x": ParameterValue(
                    LaunchConfiguration("expected_start_x"), value_type=float
                ),
                "expected_start.y": ParameterValue(
                    LaunchConfiguration("expected_start_y"), value_type=float
                ),
                "expected_start.yaw": ParameterValue(
                    LaunchConfiguration("expected_start_yaw"), value_type=float
                ),
                "use_sim_time": ParameterValue(
                    LaunchConfiguration("use_sim_time"), value_type=bool
                ),
            }
        ],
    )
    safety_adapter = Node(
        package="go2_validation_runtime",
        executable="validation_safety_adapter",
        name="validation_safety_adapter",
        output="screen",
        parameters=[
            {
                "expected_map_version": LaunchConfiguration("expected_map_version"),
                "use_sim_time": ParameterValue(
                    LaunchConfiguration("use_sim_time"), value_type=bool
                ),
            }
        ],
    )
    safety_fixture = Node(
        package="go2_fastlio_patrol",
        executable="unitree_safe_cmd_node",
        name="validation_safety_gate_fixture",
        output="screen",
        parameters=[
            {
                "cmd_topic": "/validation/input/patrol_cmd",
                "pointcloud_topic": "/validation/input/cloud_body",
                "expected_cloud_frame": "base_link",
                "sport_request_topic": "/validation/fixture/sport/request",
                "output_cmd_topic": "/validation/fixture/cmd_vel",
                "safety_status_topic": "/validation/fixture/safety/status",
                "localization_status_topic": "/validation/input/localization_status",
                "runtime_authorization_topic": "/validation/input/motion_authorized",
                "expected_map_version": LaunchConfiguration("expected_map_version"),
                "require_localization": True,
                "require_runtime_authorization": True,
                "max_vx": 0.45,
                "max_vy": 0.10,
                "max_yaw_rate": 0.45,
                "roi_z_min": -0.10,
                "roi_z_max": 1.45,
                "use_sim_time": ParameterValue(
                    LaunchConfiguration("use_sim_time"), value_type=bool
                ),
            }
        ],
    )
    return LaunchDescription(arguments + [recorder, safety_adapter, safety_fixture])
