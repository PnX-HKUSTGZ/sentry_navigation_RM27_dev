# 环境配置与构建

[返回首页](../README.md) · [仿真接口](../simulation/README.md) · [训练与评测](../evaluation/navigation/README.md)

本页用于仿真。车载电脑可直接按[实车部署说明](../hardware/README.md)构建导航与手控 SLAM。

以下命令在仓库根目录的 Bash 终端执行。已验证环境为 Ubuntu 24.04 amd64、ROS 2 Jazzy、Gazebo Harmonic、Python 3.12 和 GCC 13。WSL2 下建议把工程放在 Linux 主目录。图形演示使用 X11 或 WSLg，无界面评测无需打开 RViz。

## 1. 安装依赖

先按 [ROS 2 Jazzy 安装指南](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)配置 Ubuntu 的 ROS 软件源。构建使用 ROS 提供的 Gazebo vendor 包。下列命令列出本工程使用的依赖，软件源中的默认版本可能与冻结环境不同。已有团队环境时先做下一节的版本检查，避免直接升级。

```bash
sudo apt update
sudo apt install -y git patch xz-utils build-essential cmake pkg-config \
  python3-colcon-common-extensions python3-numpy python3-scipy \
  python3-opencv python3-yaml python3-psutil python3-tk \
  libeigen3-dev libnanoflann-dev libopencv-dev nlohmann-json3-dev \
  libfcl-dev libbullet3.24t64 \
  ros-jazzy-desktop ros-jazzy-ament-cmake-gtest ros-jazzy-ros-gz \
  ros-jazzy-nav2-msgs ros-jazzy-rmw-fastrtps-cpp \
  ros-jazzy-pcl-ros ros-jazzy-pcl-conversions ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher \
  ros-jazzy-rviz-default-plugins ros-jazzy-tf2-geometry-msgs
```

`nav2_msgs` 提供动作类型。导航器不需要启动 Nav2 服务器。启动脚本会自行加载 `/opt/ros/jazzy/setup.bash` 和本地工作空间，清除旧 ROS overlay 和自定义 Python 路径。请把 Python 依赖安装到系统 Python。

**可选功能**

| 需求 | 额外依赖 |
| --- | --- |
| Gazebo 与 RViz 双窗口录屏 | `sudo apt install x11-utils libx11-dev libxext-dev libavcodec-dev libavformat-dev libavutil-dev libswscale-dev` |
| CUDA 全局定位搜索 | 驱动支持对应显卡，安装 `clang-18` 且 `clang++-18 --print-targets` 包含 `nvptx64`。只加速全局搜索，主车演示固定用 CPU。批量评估默认请求 CUDA，设备不可用时回退 CPU。 |
| 离线三维回放 `tools/circuit-video` | `sudo apt install python3-pyqt5 qtbase5-dev libgl-dev` |

录屏和 `drive-test` 还需要 Gazebo Transport 13 与 Messages 10 的 Python 绑定。用以下命令检查。若本机 ROS vendor 包没有提供绑定，可按 [Gazebo Harmonic 安装指南](https://gazebosim.org/docs/harmonic/install_ubuntu/)配置软件源，再安装 `python3-gz-transport13 python3-gz-msgs10`。

```bash
source /opt/ros/jazzy/setup.bash
/usr/bin/python3 -c 'from gz.transport13 import Node; from gz.msgs10.gui_camera_pb2 import GUICamera'
```

## 2. 核对冻结版本

```bash
cut -f1 simulation/runtime.lock | xargs dpkg-query -W | diff -u simulation/runtime.lock -
```

没有输出表示列入清单的软件包匹配。出现差异时，减号行是要求版本，加号行是当前版本。可用 `apt-cache policy <包名>` 或 `apt-cache madison <包名>` 查看可用版本。若软件源已不提供对应构建，请使用已匹配的团队环境或软件包快照。`tools/setup` 和 `simulation/sim` 都会检查该清单。不要直接修改锁文件来绕过校验。

<a id="offline"></a>

## 3. 首次构建

```bash
./tools/setup
```

脚本从 [旧工程](https://github.com/PnX-HKUSTGZ/sentry_navgation_RM27) 提取 [固定提交](../simulation/revision) 的场地和仿真包。优先读取 `RM27_REPO`，其次查找相邻的 `../sentry_replace_gicp_relocalization`，否则按提交号浅拉取到 `.work/rm27-upstream.git`。不切换旧工程分支，不读取旧工作区的编译产物。

依赖已装好、旧提交已在本机时，可指定旧仓库完成离线构建。请将路径替换为本机路径。

```bash
export RM27_REPO=/path/to/local/old/repo
git -C "$RM27_REPO" cat-file -e "$(cat simulation/revision)^{commit}"
./tools/setup
```

脚本会重建当前仿真缓存，请先退出正在运行的场景。内存紧张时可用 `CMAKE_BUILD_PARALLEL_LEVEL=1 ./tools/setup`。首次构建完成后应有以下内容。

| 路径 | 用途 |
| --- | --- |
| `.sim/<提交号>-v2/` | 独立仿真和资源校验清单 |
| `install/sentry_navigation/` | 导航节点与离线工具 |
| `.work/coarse/`、`.work/drawing/` | 生成的粗地图和带误差图纸 |
| `.work/updated` | 指向训练地图的符号链接。已有链接或目录时保留原状。 |

首次安装的[示例地图](../maps/rmuc2027-demo.tar.xz)来自单场仿真训练，包含配准后的点云、地形、搜索索引、观测统计和文件摘要。启动时会核对图纸、构建脚本和地图资源。自行训练后，`./tools/nav adapt` 会更新 `updated` 指向的版本，详见[训练流程](../evaluation/navigation/README.md)。`.work/map` 是理想几何对照图，演示不会自动选用。

### 五辆旁车评估地图

安装脚本只准备日常演示地图。要复现五辆旁车的评估，按[V313 复现说明](RMUC2027-V313-release.md#reproduce)校验并解压三张训练地图。该步骤不会切换 `.work/updated`。要核对 GPU 搜索，检查构建后生成的 `build/sentry_navigation/search_ptx.hpp` 和评估记录的 `search_backend`。

## 4. 验证与启动

```bash
./simulation/sim check       # 校验冻结资源
./simulation/sim test        # 独立验证真值接口与传感器接口，自动关闭场景
./tools/nav check            # 检查历史对照试验的精简测试数据
./tools/nav test             # C++、导航脚本、车身外形和 RViz 接口
./tools/nav demo --headless --map updated --circuit --laps 1
```

最后一条会在传感器模式下从出生区驶向起点，完成一圈后退出。查看终端的 `LAP_COMPLETE`，确认 `missing` 为空。导航日志在 `.work/demo/nav.log`。需要图形界面时运行 `./tools/nav demo`，见 [RViz 点选说明](rviz-demo.md)。

## 5. 日常修改

| 修改内容 | 命令 |
| --- | --- |
| C++ 核心或节点 | `./tools/nav compile && ./tools/nav test` |
| 启动参数 `config/navigation.yaml` | 结束场景后重新启动 |
| 地形生成或图纸 | `./tools/nav build && ./tools/nav drawing`，随后按新图重新训练 |
| 场地或仿真缓存损坏 | 停止仿真后运行 `./tools/setup` |

## 常见问题

- **`prior changed` 或 `builder changed`**　先确认源码、图纸和训练地图属于同一版本。使用 `./tools/nav demo --map drawing` 可单独验证图纸。保留已有训练目录，按提示重建对应地图。
- **`DISPLAY` 为空**　用桌面终端或启用 WSLg。仅运行测试时使用 `--headless`。同时运行五套传感器、物理和录屏时，仿真时钟可能慢于实际时间。
- **录屏未找到窗口**　确保 Gazebo 和 RViz 均已打开并可通过 `xwininfo -root -tree` 看到。NVENC 不可用时可设置 `RM27_RECORD_CPU=1`。录屏需要 X11，不能与 `--headless` 或 `--rviz-only` 同用。
- **`已有仿真在运行`**　同一工作区只启动一个场景。先在原终端按 `Ctrl+C` 并等待退出。
