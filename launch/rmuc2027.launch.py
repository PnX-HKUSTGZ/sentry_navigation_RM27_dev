"""Run the frozen RMUC2027 simulator and its sensor adapter, without navigation."""

import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
    SetEnvironmentVariable, TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    def value(key):
        return LaunchConfiguration(key).perform(context)

    share = Path(get_package_share_directory("rm_27_stimulation"))
    if not share.is_relative_to(os.environ["RM27_SIM_PREFIX"]):
        raise RuntimeError(f"Unexpected simulation package: {share}")

    def include(filename, **args):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / "launch" / filename)),
            launch_arguments={"sim_world": "RMUC2027", **args}.items(),
        )

    # Use only the matching adapter's original parameters. Do not start Nav2.
    config = Path(os.environ["RM27_BASE"]) / "config/simulation"
    profile = "minco" if value("navigation_mode") == "minco" else "nav2"
    params = yaml.safe_load((config / f"{profile}_params.yaml").read_text())
    if value("use_ground_truth_odom") == "true":
        name = executable = "rm27_ground_truth_localizer"
        package = "rm_27_stimulation"
        if os.environ.get("RM27_SIM_VERSION") == "v2":
            # Only the original ROG consumer understands synthetic free rays.
            params[name]["ros__parameters"]["reconstruct_no_return_rays"] = False
    else:
        name = package = "ign_sim_pointcloud_tool"
        executable = "ign_sim_pointcloud_tool_node"
    adapter = Node(package=package, executable=executable, name=name, output="screen",
                   parameters=[params[name]["ros__parameters"]])

    actions = []
    transport = os.getenv("FASTDDS_DEFAULT_PROFILES_FILE") or os.getenv("FASTRTPS_DEFAULT_PROFILES_FILE")
    if transport:
        if not Path(transport).is_file():
            raise FileNotFoundError(transport)
        for key in ("FASTDDS_DEFAULT_PROFILES_FILE", "FASTRTPS_DEFAULT_PROFILES_FILE"):
            actions.append(SetEnvironmentVariable(key, transport))
    # Allow the GUI to load the arena before the first entity is inserted.
    spawn = {"spawn_delay": "10.0"} if value("gui") == "true" and os.getenv("RM27_FLEET_CAPTURE") == "1" else {}
    return actions + [
        include("rm_simulation.launch.py", gui=value("gui"),
                hardware_acceleration=value("hardware_acceleration")),
        include("spawn_robot.launch.py", gimbal_panel=value("gimbal_panel"), **spawn),
        TimerAction(period=5.0, actions=[adapter]),
    ]


def generate_launch_description():
    options = {
        "gui": "false", "gimbal_panel": "true",
        "hardware_acceleration": "true", "use_ground_truth_odom": "true",
    }
    return LaunchDescription([
        *[DeclareLaunchArgument(key, default_value=default, choices=["true", "false"])
          for key, default in options.items()],
        DeclareLaunchArgument("navigation_mode", default_value="legacy", choices=["legacy", "minco"]),
        DeclareLaunchArgument("world", default_value="RMUC2027", choices=["RMUC2027"]),
        OpaqueFunction(function=start),
    ])
