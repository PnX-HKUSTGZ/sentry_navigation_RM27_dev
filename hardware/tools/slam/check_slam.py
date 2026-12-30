"""Local launch and plugin preflight. Does not open devices or start ROS nodes."""

from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from ament_index_python.resources import get_resource
import yaml

from slam_field import commands
from slam_legacy import load_vehicle

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
CONFIG = ROOT / "src/sentry_real/config"


def check():
    pkg = "rm27_slam_rviz"
    prefix = Path(get_package_prefix(pkg)).resolve()
    if prefix != (ROOT / "install" / pkg).resolve():
        raise ValueError("回环面板来自其他工作区，请在干净终端执行 ./slam build")
    lib = prefix / "lib" / "librm27_slam_rviz.so"
    if not lib.is_file() or "not found" in subprocess.check_output(["ldd", str(lib)], text=True):
        raise ValueError("找不到回环面板或其依赖")
    get_resource("rviz_common__pluginlib__plugin", pkg)
    share = Path(get_package_share_directory(pkg))
    available = {el.attrib["name"] for el in ET.parse(share / "plugins.xml").findall("class")}
    cfg = yaml.safe_load((HERE / "manual_slam.rviz").read_text())
    if "rm27_slam_rviz/Survey" not in available & {panel["Class"] for panel in cfg["Panels"]}:
        raise ValueError("RViz 缺少手控建图面板")
    load_vehicle(CONFIG / "vehicle.yaml")
    for name, cmd in commands(ROOT, CONFIG, "internal"):
        if not Path(cmd[0]).is_file():
            raise ValueError("找不到实车程序 " + name)
    print("✓ 手控建图、回环面板、传感器配置及实车地图接口可加载")


if __name__ == "__main__":
    try:
        check()
    except (OSError, ValueError, KeyError, subprocess.CalledProcessError) as error:
        raise SystemExit(f"建图检查失败 {error}") from None
