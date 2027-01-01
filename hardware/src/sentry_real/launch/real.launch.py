"""All processes share a fresh, unguessable session identifier for this launch."""

import os
from pathlib import Path
import uuid

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    def arg(k):
        return LaunchConfiguration(k).perform(context)

    mode = arg("mode")
    drive = arg("drive") == "true"
    frontend = arg("frontend")
    target = Path(arg("directory")).expanduser().absolute()
    config = Path(arg("config")).expanduser().absolute()
    if mode == "map" and target.exists():
        raise RuntimeError(f"地图已存在，请使用新名称 {target}")
    if mode == "nav" and not (target / "manifest.json").is_file():
        raise RuntimeError(f"找不到已保存的地图 {target}")
    if drive and (mode != "nav" or frontend == "external_frames"):
        raise RuntimeError("drive requires navigation with the live Point-LIO frontend")
    speed = float(arg("trial_speed"))
    if not 0 <= speed <= 3 or (speed and mode != "nav"):
        raise RuntimeError("invalid formation mode or speed")
    brake = float(arg("brake_speed"))
    if brake and (not .25 <= brake <= 1 or speed or mode != "nav" or float(arg("trial_braking"))):
        raise RuntimeError("invalid brake test")
    common = dict(
        brake_speed=brake,
        trial_braking=float(arg("trial_braking")),
        trial_speed=speed,
        session=uuid.uuid4().hex,
        mode=mode,
        drive=drive,
        vehicle=str(config / "vehicle.yaml"),
        directory=str(target),
        cuda=arg("cuda") == "true",
        lite=arg("lite") == "true",
        use_sim_time=False,
    )
    nodes = []

    def add(package, exe, name, params):
        nodes.append(
            Node(
                package=package,
                executable=exe,
                name=name,
                output="screen",
                parameters=params,
                on_exit=Shutdown(reason=name + " stopped"),
            )
        )

    yaml = str(config / "frontend.yaml")
    if frontend == "internal":
        add(
            "livox_ros_driver2",
            "livox_ros_driver2_node",
            "livox_ros_driver2",
            [
                yaml,
                {
                    "user_config_path": str(config / "mid360_user_config.json"),
                    "use_sim_time": False,
                },
            ],
        )
    if frontend != "external_frames":
        # Mapping and the slalom visibility check need denser low returns.
        overrides = {"use_sim_time": False}
        if mode == "map" or speed or brake:
            overrides["point_filter_num"] = 2
        add("point_lio", "pointlio_mapping", "point_lio", [yaml, overrides])
    if drive:
        add("sentry_real", "real_guard", "real_output", [common])
    station = dict(common)
    if arg("reports"):
        station["reports"] = str(Path(arg("reports")).expanduser().absolute())
    add("sentry_real", "real_station", "real_station", [station])
    filename = mode + ("_lite" if common["lite"] else "") + ".rviz"
    rviz = Path(get_package_share_directory("sentry_real_rviz")) / "rviz" / filename
    nodes.append(
        Node(
            package="rviz2",
            executable="rviz2",
            name="sentry_rviz",
            output="screen",
            arguments=["-d", str(rviz)],
            parameters=[{"use_sim_time": False}],
            additional_env={
                "SENTRY_MODE": mode,
                "SENTRY_SESSION": common["session"],
                "SENTRY_BRAKE": str(brake) if brake else "",
                "SENTRY_TRIAL": str(speed) if speed else "",
                "SENTRY_DRIVE": "1" if drive else "0",
                "QT_QPA_PLATFORM": "xcb",
            },
            on_exit=Shutdown(reason="RViz closed"),
        )
    )
    return nodes


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("sentry_real"), "config")
    return LaunchDescription(
        [
            DeclareLaunchArgument("mode", choices=["map", "nav"]),
            DeclareLaunchArgument("directory"),
            DeclareLaunchArgument("config", default_value=cfg),
            DeclareLaunchArgument("reports", default_value=""),
            DeclareLaunchArgument(
                "frontend",
                default_value="internal",
                choices=["internal", "external_driver", "external_frames"],
            ),
            DeclareLaunchArgument("brake_speed", default_value="0.0"),
            DeclareLaunchArgument("trial_braking", default_value="0.0"),
            DeclareLaunchArgument("trial_speed", default_value="0.0"),
            DeclareLaunchArgument("drive", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument("lite", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument("cuda", default_value="true", choices=["true", "false"]),
            SetEnvironmentVariable("OPENBLAS_NUM_THREADS", "1"),
            SetEnvironmentVariable("OMP_NUM_THREADS", "2"),
            SetEnvironmentVariable("OMP_THREAD_LIMIT", "3"),
            OpaqueFunction(function=start),
        ]
    )
