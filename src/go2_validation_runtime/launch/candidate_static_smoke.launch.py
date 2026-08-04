"""Start the complete candidate stack against an isolated synthetic fixture."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from go2_validation_runtime.candidate_static_smoke_core import verify_manifest


def _actions(context):
    manifest_path = Path(
        LaunchConfiguration("manifest_path").perform(context)
    ).absolute()
    output_dir = Path(LaunchConfiguration("output_dir").perform(context)).absolute()
    manifest = verify_manifest(manifest_path)
    nav_share = Path(get_package_share_directory("go2_nav2_runtime"))
    runtime = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(nav_share / "launch" / "active_map_patrol.launch.py")
        ),
        launch_arguments={
            "site_id": manifest["siteId"],
            "expected_map_version": manifest["versionId"],
            "runtime_source": "candidate",
            "candidate_localization_map": manifest["resolved"]["localizationMap"],
            "candidate_route": manifest["resolved"]["route"],
            "candidate_runtime_profile": manifest["resolved"]["runtimeProfile"],
            "localization_map_hash": manifest["bindings"]["localizationMapHash"],
            "route_hash": manifest["bindings"]["routeHash"],
            "runtime_profile_hash": manifest["bindings"]["runtimeProfileHash"],
            "runtime_log_dir": str(output_dir / "runtime_logs"),
            "use_sim_time": "false",
            "hardware_output_enabled": "false",
        }.items(),
    )
    observer = Node(
        package="go2_validation_runtime",
        executable="candidate_static_smoke",
        name="candidate_static_smoke",
        output="screen",
        parameters=[
            {
                "manifest_path": str(manifest_path),
                "output_dir": str(output_dir),
                "timeout_s": ParameterValue(
                    LaunchConfiguration("timeout_s"), value_type=float
                ),
            }
        ],
    )
    shutdown = RegisterEventHandler(
        OnProcessExit(
            target_action=observer,
            on_exit=[EmitEvent(event=Shutdown(reason="candidate static smoke finished"))],
        )
    )
    return [shutdown, runtime, observer]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("manifest_path"),
            DeclareLaunchArgument("output_dir"),
            DeclareLaunchArgument("timeout_s", default_value="30.0"),
            OpaqueFunction(function=_actions),
        ]
    )
