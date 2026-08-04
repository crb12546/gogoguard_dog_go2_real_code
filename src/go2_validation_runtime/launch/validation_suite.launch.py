"""Replay a complete validation plan against an unactivated candidate bundle."""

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

from go2_validation_runtime.suite_plan import load_suite_plan


def _suite_actions(context):
    plan_path = Path(LaunchConfiguration("plan_path").perform(context)).resolve()
    plan = load_suite_plan(plan_path)
    root = Path(plan["datasetRoot"])
    bindings = plan["bindings"]
    artifacts = {
        name: str((root / relative).resolve())
        for name, relative in plan["candidateArtifacts"].items()
    }
    expected_start = plan["expectedStart"]
    validation_share = Path(get_package_share_directory("go2_validation_runtime"))
    nav_share = Path(get_package_share_directory("go2_nav2_runtime"))

    candidate_runtime = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(nav_share / "launch" / "active_map_patrol.launch.py")
        ),
        launch_arguments={
            "site_id": LaunchConfiguration("site_id"),
            "expected_map_version": bindings["expectedMapVersion"],
            "runtime_source": "candidate",
            "candidate_localization_map": artifacts["localizationMap"],
            "candidate_route": artifacts["route"],
            "candidate_runtime_profile": artifacts["runtimeProfile"],
            "localization_map_hash": bindings["localizationMapHash"],
            "route_hash": bindings["routeHash"],
            "runtime_profile_hash": bindings["runtimeProfileHash"],
            "use_sim_time": "true",
            "hardware_output_enabled": "false",
        }.items(),
    )
    recorder = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(validation_share / "launch" / "validation_trace_recorder.launch.py")
        ),
        launch_arguments={
            "output_dir": str(root),
            "reference_kind": plan["referenceKind"],
            "localization_map_hash": bindings["localizationMapHash"],
            "route_hash": bindings["routeHash"],
            "runtime_profile_hash": bindings["runtimeProfileHash"],
            "plan_hash": plan["planHash"],
            "sealed_input_hash": plan["sealedInputHash"],
            "expected_map_version": bindings["expectedMapVersion"],
            "expected_start_x": str(expected_start[0]),
            "expected_start_y": str(expected_start[1]),
            "expected_start_yaw": str(expected_start[2]),
            "use_sim_time": "true",
        }.items(),
    )
    runner = Node(
        package="go2_validation_runtime",
        executable="validation_suite_runner",
        name="validation_suite_runner",
        output="screen",
        parameters=[
            {
                "plan_path": str(plan_path),
                "output_dir": str(root),
                "startup_timeout_s": ParameterValue(
                    LaunchConfiguration("startup_timeout_s"), value_type=float
                ),
                "scenario_timeout_s": ParameterValue(
                    LaunchConfiguration("scenario_timeout_s"), value_type=float
                ),
                "playback_rate": ParameterValue(
                    LaunchConfiguration("playback_rate"), value_type=float
                ),
                "use_sim_time": True,
            }
        ],
    )
    stop_when_runner_exits = RegisterEventHandler(
        OnProcessExit(
            target_action=runner,
            on_exit=[EmitEvent(event=Shutdown(reason="validation suite finished"))],
        )
    )
    return [candidate_runtime, recorder, runner, stop_when_runner_exits]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("plan_path"),
            DeclareLaunchArgument("site_id"),
            DeclareLaunchArgument("startup_timeout_s", default_value="30.0"),
            DeclareLaunchArgument("scenario_timeout_s", default_value="900.0"),
            DeclareLaunchArgument("playback_rate", default_value="1.0"),
            OpaqueFunction(function=_suite_actions),
        ]
    )
