"""Record the two live demo windows only, via the local X11 display."""

import math
import re
import subprocess
import time
from pathlib import Path

import psutil


def windows(sim, rviz):
    tree = subprocess.check_output(["xwininfo", "-root", "-tree"], text=True, errors="replace")
    own = {p.pid for p in psutil.Process(sim.pid).children(recursive=True)}
    found = {}
    for line in tree.splitlines():
        m = re.match(r'\s*(0x[0-9a-f]+) "([^"]*)".*? (\d+)x(\d+)[+-]', line)
        if not m or int(m[3]) < 500 or int(m[4]) < 300:
            continue
        wid, name = m[1], m[2]
        if name != "Gazebo Sim" and "navigation.rviz" not in name:
            continue
        prop = subprocess.run(["xprop", "-id", wid, "_NET_WM_PID"], capture_output=True, text=True)
        pid = re.search(r"= (\d+)", prop.stdout)
        if not pid:
            continue
        if name == "Gazebo Sim" and int(pid[1]) in own:
            found["gazebo"] = wid
        if "navigation.rviz" in name and int(pid[1]) == rviz.pid:
            found["rviz"] = wid
    return found


def overview():
    """Look north across RMUC2027. Never attach the camera to a model."""
    from gz.transport13 import Node
    from gz.msgs10.gui_camera_pb2 import GUICamera
    from gz.msgs10.boolean_pb2 import Boolean

    node = Node()
    camera = GUICamera()
    pitch = math.radians(55)
    camera.pose.position.y = -0.6 - 19.7 * math.cos(pitch)
    camera.pose.position.z = 19.7 * math.sin(pitch)
    q = camera.pose.orientation
    q.x, q.y = -math.sin(pitch / 2) / math.sqrt(2), math.sin(pitch / 2) / math.sqrt(2)
    q.z = q.w = math.cos(pitch / 2) / math.sqrt(2)
    for _ in range(4):
        ok, response = node.request("/gui/move_to/pose", camera, GUICamera, Boolean, 2000)
        if ok and response.data:
            time.sleep(1.5)  # Let the GUI finish moving before capturing frame one.
            return
    raise RuntimeError("Gazebo camera service unavailable")


def start(sim, rviz, folder):
    for _ in range(60):
        ids = windows(sim, rviz)
        if len(ids) == 2:
            break
        time.sleep(0.15)
    if set(ids) != {"gazebo", "rviz"}:
        raise RuntimeError(f"无法识别本次 Gazebo 和 RViz 窗口，已找到 {ids}")
    print(f"WINDOWS {ids}  录屏目录 {folder}", flush=True)
    overview()
    binary = Path(__file__).resolve().parents[2] / ".work/flow/record"
    proc = subprocess.Popen([binary, ids["gazebo"], ids["rviz"], folder], start_new_session=True)
    for _ in range(60):
        if proc.poll() is not None:
            raise RuntimeError("窗口录制启动失败")
        if (folder / "started").exists():
            return proc
        time.sleep(0.05)
    proc.terminate()
    proc.wait()
    raise RuntimeError("等待录屏首帧超时")
