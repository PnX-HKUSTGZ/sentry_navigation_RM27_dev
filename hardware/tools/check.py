"""Local preflight. Only --cmd-vel joins the ROS graph. No motion commands."""

import argparse
import ctypes
import ipaddress
import json
import os
from pathlib import Path
import platform
import re
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
CFG = ROOT / "src/sentry_real/config"


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def command(*args):
    return subprocess.run(
        args, check=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=15
    ).stdout


def runtime():
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    from ament_index_python.resources import get_resource
    from livox_ros_driver2.msg import CustomMsg
    from rm27_localization_interfaces.msg import FrontendFrame
    import _real_core
    import real_nav.station, real_nav.guard
    import yaml

    require(
        platform.system() == "Linux" and platform.machine() in ("aarch64", "x86_64"),
        "仅打包了 Linux x86_64 和 aarch64 版 Livox SDK",
    )
    require(os.getenv("ROS_DISTRO") == "jazzy", "请在 ROS 2 Jazzy 下运行")
    for pkg in (
        "sentry_real",
        "livox_ros_driver2",
        "sentry_real_rviz",
        "point_lio",
        "rm27_localization_interfaces",
    ):
        require(
            Path(get_package_prefix(pkg)).resolve() == (ROOT / "install" / pkg).resolve(),
            f"{pkg} 被其他工作区覆盖，请在干净终端中运行",
        )
    for mod in (real_nav.station, real_nav.guard, _real_core):
        require(
            Path(mod.__file__).resolve().is_relative_to(ROOT / "install"),
            f"{mod.__name__} 来自其他代码，请检查 PYTHONPATH",
        )
    CustomMsg()
    FrontendFrame()
    require(
        getattr(_real_core, "core_version", None) == "V313" and hasattr(_real_core, "FaceMotion"),
        "已安装内核与 V313 不符，请核对共享源码并重新执行 ./slam build",
    )
    print("✓ V313 共享内核 · 定位、地形规划和车面运动检查")
    print(
        f"✓ Linux {platform.machine()} · ROS 2 Jazzy · Python {platform.python_version()} · {len(os.sched_getaffinity(0))} 个可用逻辑核"
    )
    for path in (
        "sentry_real_rviz/lib/libsentry_real_rviz.so",
        "livox_ros_driver2/lib/liblivox_ros_driver2.so",
        "livox_ros_driver2/lib/livox_ros_driver2/livox_ros_driver2_node",
        "point_lio/lib/point_lio/pointlio_mapping",
        _real_core.__file__,
    ):
        binary = ROOT / "install" / path
        info = command("ldd", str(binary))
        missing = [l.strip() for l in info.splitlines() if "not found" in l]
        require(not missing, f"{binary.name} 缺少依赖 {missing}")
        if binary.name == "liblivox_ros_driver2.so":
            require(
                str(binary.parent / "liblivox_lidar_sdk_shared.so") in info,
                "驱动未加载本工作区的 Livox SDK",
            )
    print("✓ 雷达驱动、SDK、Point-LIO、导航内核和 RViz 插件依赖完整")
    ui = Path(get_package_share_directory("sentry_real_rviz"))
    get_resource("rviz_common__pluginlib__plugin", "sentry_real_rviz")
    plugins = {el.attrib["name"] for el in ET.parse(ui / "plugins.xml").findall("class")}
    required = {"sentry_real_rviz/Controls", "sentry_real_rviz/Goal"}
    require(required <= plugins, "RViz 插件未注册")
    for el in ET.parse(ui / "rviz/visual.urdf").iter("mesh"):
        path = ui / el.attrib["filename"].removeprefix("package://sentry_real_rviz/")
        require(path.is_file(), f"缺少显示模型 {path.name}")
    for mode in ("map", "nav", "map_lite", "nav_lite"):
        file = ui / "rviz" / (mode + ".rviz")
        profile = yaml.safe_load(file.read_text())
        panels = {p["Class"] for p in profile["Panels"]}
        vis = profile["Visualization Manager"]
        tools = {t["Class"] for t in vis["Tools"]}
        require(
            "sentry_real_rviz/Controls" in panels
            and (("sentry_real_rviz/Goal" in tools) == mode.startswith("nav"))
            and vis["Global Options"]["Fixed Frame"] == "map"
            and vis["Global Options"]["Frame Rate"] == (6 if mode.endswith("_lite") else 10),
            f"{mode} RViz 配置不匹配",
        )
    print("✓ 建图和导航 RViz 配置、按钮、选点工具及模型已安装")
    try:
        cuda = ctypes.CDLL("libcuda.so.1")
        accelerated = _real_core.cuda_search and cuda.cuInit(0) == 0
    except (OSError, AttributeError):
        accelerated = False
    print(
        "· 检测到 CUDA 驱动和 PTX，实际后端见 RViz"
        if accelerated
        else "· 可使用纯 CPU 定位，无需 CUDA"
    )


def configuration():
    import yaml
    from real_nav.settings import Vehicle

    v = Vehicle.load(CFG / "vehicle.yaml")
    cfg = yaml.safe_load((CFG / "frontend.yaml").read_text())
    driver = cfg["livox_ros_driver2"]["ros__parameters"]
    lio = cfg["point_lio"]["ros__parameters"]
    require(
        driver["multi_topic"] == 0
        and driver["xfer_format"] in (1, 4)
        and driver["data_src"] == 0
        and driver["frame_id"] == "left_mid360",
        "需要单雷达实车 Livox CustomMsg",
    )
    require(
        lio["common"]["lid_topic"].lstrip("/") == "livox/lidar"
        and lio["common"]["imu_topic"].lstrip("/") == "livox/imu"
        and lio["mapping"]["imu_en"]
        and lio["publish"]["backend_frame"]
        and not lio["publish"]["tf_send_en"]
        and not lio["odometry"]["publish_odometry_without_downsample"]
        and not lio["prior_pcd"]["enable"]
        and not lio["pcd_save"]["pcd_save_en"],
        "请复核 Point-LIO 的输入、原子帧、TF 和 PCD 配置",
    )
    net = json.loads((CFG / "mid360_user_config.json").read_text())
    addr = net["MID360"]["host_net_info"]
    hosts = {
        ipaddress.IPv4Address(addr[k + "_ip"])
        for k in ("cmd_data", "point_data", "imu_data", "push_msg")
    }
    require(
        len(hosts) == 1 and len(net["lidar_configs"]) == 1, "MID360 应只有一个雷达和一致的接收 IP"
    )
    host = str(hosts.pop())
    dev = net["lidar_configs"][0]
    lidar = str(ipaddress.IPv4Address(dev["ip"]))
    require(lidar != host, "雷达和网卡 IP 重复")
    mount = dev["extrinsic_parameter"]
    rpy = [mount[k] for k in ("roll", "pitch", "yaw")]
    print(
        f"✓ MID360 {lidar} → 网卡 {host} · 驱动 RPY {rpy}° · IMU 安装位置 {v.imu_xyz} m"
        f" · IMU ← LiDAR {v.calibration['lidar_to_imu_T']} m"
    )
    print(
        f"· 云台 {v.yaw_mount} · 速度上限 {v.max_speed:.2f} m/s · 偏航上限 {v.yaw_limit_deg:.1f}° · 过期 {v.frame_timeout*1000:.0f} ms"
    )
    return v, host


def site(name, v):
    import numpy as np
    from _real_core import Engine
    from real_nav.maps import load, coverage

    require(re.fullmatch(r"[\w-]+", name), "无效地图名")
    folder = ROOT / "maps" / name
    grid = load(folder, v)
    Engine(str(folder), v.imu_xyz, False)
    trace = np.loadtxt(folder / "trajectory.csv", delimiter=",", ndmin=2)
    stats, _ = coverage(grid, trace)
    print(
        f"✓ {name} · 地图完整且外参匹配 · {grid.cells.shape[1]} × {grid.cells.shape[0]} · 分辨率 {grid.res} m"
    )
    print(
        f"· 最大连通区域估计 {stats['largest_m2']} m² · 轨迹净空足够 {100*stats['track_clear_fraction']:.1f}%"
    )
    require(stats["center_m2"] > 0, "未发现具备整车净空的区域")


def inspect_cmd_vel(node):
    from rclpy.qos import DurabilityPolicy

    topic = "/cmd_vel"
    publishers = node.get_publishers_info_by_topic(topic)
    readers = node.get_subscriptions_info_by_topic(topic)
    for kind, endpoints in (("发布", publishers), ("订阅", readers)):
        for e in endpoints:
            print(f"{kind} {e.node_namespace.rstrip('/')}/{e.node_name}  {topic}  {e.topic_type}")
    require(not publishers, "已有 /cmd_vel 发布者，请在关闭驱动和旧导航后检查")
    require(readers, "未发现 /cmd_vel 订阅者，请检查电控接收程序和 ROS 域")
    for e in readers:
        require(e.topic_type == "geometry_msgs/msg/Twist", "订阅类型与 Twist 不符")
        # The actual guard is reliable/volatile. Discovery may encode infinite
        # durations differently from a locally constructed default profile.
        require(e.qos_profile.durability == DurabilityPolicy.VOLATILE,
                "订阅端持久性与速度发布器的 VOLATILE 设置不匹配或未知")
    print("发现匹配的 Twist 订阅端。请核对节点身份，无法据此确认电控接管、方向和制动。")


def check_cmd_vel():
    import rclpy
    import time

    rclpy.init(args=[])
    try:
        node = rclpy.create_node("sentry_interface_check", enable_rosout=False,
                                 start_parameter_services=False)
        try:
            time.sleep(2.0)  # Allow DDS discovery without creating a velocity endpoint.
            inspect_cmd_vel(node)
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("name", nargs="?", help="可选，校验 maps/ 下的已保存地图")
    parser.add_argument("--field", action="store_true", help="本机网卡或显示环境不匹配时返回失败")
    parser.add_argument("--cmd-vel", action="store_true", help="驱动关闭时只读检查 ROS 速度接口")
    args = parser.parse_args()
    if args.cmd_vel:
        check_cmd_vel()
    runtime()
    v, host = configuration()
    if args.name:
        site(args.name, v)
    warnings = []
    try:
        ips = {
            a["local"]
            for iface in json.loads(command("ip", "-j", "-4", "addr", "show", "up"))
            for a in iface.get("addr_info", [])
        }
        if host not in ips:
            warnings.append(f"未检测到 {host}，上车前请配置有线网卡或核对 MID360 JSON")
    except (OSError, subprocess.SubprocessError):
        warnings.append("未能运行 ip 检查本机网卡")
    if not os.getenv("DISPLAY"):
        warnings.append("未设置 DISPLAY，请在车载 Linux 图形桌面启动 RViz")
    if not shutil.which("fc-list") or not command("fc-list", ":lang=zh").strip():
        warnings.append("未检测到中文字体，建议安装 fonts-noto-cjk")
    for message in warnings:
        print("! " + message)
    if warnings and args.field:
        return 2
    print("本地软件检查完成。未打开设备，未检查实车反馈或制动。")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (
        ValueError,
        KeyError,
        IndexError,
        RuntimeError,
        TypeError,
        OSError,
        ImportError,
        subprocess.SubprocessError,
        ET.ParseError,
    ) as exc:
        print(f"检查失败  {exc}", file=sys.stderr)
        sys.exit(1)
