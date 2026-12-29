<h1 align="center">RMUC 2027 · 哨兵自主导航</h1>

<p align="center">
  <strong>Sensor-Based Sentry Navigation on Multi-Level Terrain</strong><br>
  PnX · 香港科技大学（广州）<br>
  <sub>ROS 2 Jazzy &nbsp; / &nbsp; Gazebo Harmonic &nbsp; / &nbsp; C++20 &nbsp; / &nbsp; Simulation</sub>
</p>

<p align="center">
  <a href="#demos">演示视频</a> &nbsp; · &nbsp;
  <a href="#start">快速开始</a> &nbsp; · &nbsp;
  <a href="docs/navigation.md">算法设计</a> &nbsp; · &nbsp;
  <a href="docs/demo/fleet.md">实验报告</a> &nbsp; · &nbsp;
  <a href="docs/setup.md">环境配置</a>
</p>

在只有一台侧置激光雷达的情况下，哨兵如何连续穿过六个低矮洞口，还能在会车时给其他机器人让路？本项目将全局定位、地形感知、时间代价规划和底盘控制集成在一个 ROS 2 节点中。主车使用雷达、IMU 和机构反馈自主导航，保留 `NavigateToPose` 接口。当前验证范围为 **RMUC 2027 冻结仿真**。

![五车实验第三圈的六洞环线与西侧会车距离曲线](docs/demo/circuit.png)

**图 1 · 五车实验的第三圈。** 左图为实测轨迹，蓝线是主车，绿线是四台巡航车，圆点标出六个洞口。右图记录主车与 S2 在西侧交会时的中心距，最近为 **1.13 m**。虚线是会车统计阈值。图中轨迹来自独立评分记录，仿真真值不参与导航。

<a id="demos"></a>

## 演示视频

| 单车 · 六洞环线连续五圈 | 五车 · 动态避障连续三圈 |
| :---: | :---: |
| [![播放单车五圈演示](docs/demo/RMUC2027-5-laps-5x.jpg)](https://github.com/PnX-HKUSTGZ/sentry_navigation_RM27_dev/raw/refs/heads/main/docs/demo/RMUC2027-5-laps-5x.mp4) | [![播放五车三圈演示](docs/demo/RMUC2027-fleet-3-laps-5x.jpg)](https://github.com/PnX-HKUSTGZ/sentry_navigation_RM27_dev/raw/refs/heads/main/docs/demo/RMUC2027-fleet-3-laps-5x.mp4) |
| [▶ RMUC2027-5-laps-5x](docs/demo/RMUC2027-5-laps-5x.mp4) · 01:56 | [▶ RMUC2027-fleet-3-laps-5x](docs/demo/RMUC2027-fleet-3-laps-5x.mp4) · 04:44 |

点击封面可打开或下载 MP4。每段都是 Gazebo 全场斜视与 RViz 的同步录屏，按录屏时间加速 5 倍。

## 方法

| 阶段 | 关键决策 | 实现 |
| --- | --- | --- |
| 适应性训练 | 从带误差的图纸出发，按观测更新障碍和洞口，训练结束后融合地图。 | [地图融合](tools/adapt.py) |
| 定位 | 出生区允许原地自转，匹配点云获得初始位姿。行驶中结合 IMU 和激光观测跟踪。 | [全局定位](src/sentry_navigation/src/localizer.cpp) · [状态估计](src/sentry_navigation/src/estimator.cpp) |
| 路径规划 | 根据地面高度、坡度和净空筛选通路。同高目标优先走平地和洞口，高地目标保留坡道。 | [规划器](src/sentry_navigation/src/planner.cpp) |
| 连续控制 | 普通途经点提前切换目标。过洞时对正车身，等待折叠确认，穿越后抬升。遇到动态障碍时可绕行、侧让、短退或等待。 | [感知](src/sentry_navigation/src/perception.cpp) · [控制](src/sentry_navigation/src/navigator.cpp) |

## 五车实验

主车连续跑三圈，四台巡航车在东西两侧交叉行驶。主车只用自身传感器，巡航车还可接收附近队友的定位估计。三圈主车共行驶 **414.78 m**，通过洞口 **24 次**。

| 圈次 | 仿真耗时 | 洞口覆盖 | 全场会车 | 主车参与 |
| :--- | ---: | ---: | ---: | ---: |
| 1 | 133.00 s | 6 / 6 | 23 | 2 |
| 2 | 125.58 s | 6 / 6 | 26 | 5 |
| 3 | 120.76 s | 6 / 6 | 22 | 3 |

71 次近距离会车中，27 次记录到至少一方的避让或制动状态与雷达轨迹匹配。按 50 Hz 检查未发现二维安全轮廓重叠。该指标不能替代接触传感器，也不能直接推断实车表现。[查看统计口径、主动退让实例与局限](docs/demo/fleet.md)

<a id="start"></a>

## 快速开始

使用 Ubuntu 24.04 amd64、ROS 2 Jazzy 和 Gazebo Harmonic。**首次使用请先按[环境配置](docs/setup.md)安装依赖并核对冻结版本**。以下命令在 Bash 中运行。

```bash
git clone https://github.com/PnX-HKUSTGZ/sentry_navigation_RM27_dev.git
cd sentry_navigation_RM27_dev
./tools/setup
./tools/nav test
./tools/nav demo
```

`tools/setup` 从团队旧仓库提取固定版本的仿真资源，编译仿真与导航，生成图纸并安装示例训练地图。已有本地旧仓库时可[离线构建](docs/setup.md#offline)。主车导航运行在 CPU 上，无需 CUDA。

在 RViz 显示 **READY** 后，选择 **2D Goal Pose**，在可通行区域按住鼠标左键并拖动指定终点朝向。只发坐标可用 **Publish Point**。等待 **ARRIVED** 后继续发点。按 `Ctrl+C` 关闭整套仿真。[图文操作说明](docs/rviz-demo.md)

### 复现视频

每次只运行一个场景。以下命令使用示例图或最近一次训练生成的 `updated` 地图。

```bash
# 单车五圈
./tools/nav demo --map updated --circuit --laps 5 --record

# 五车三圈，复现录制时五台车均使用 CPU 导航的配置
./tools/nav demo --map updated --circuit --fleet --laps 3 --cpu --record
```

去掉 `--record` 可只看窗口。换成 `--headless` 可无界面运行。录屏分段保存在 `.work/recordings/`，输出为原速。详见[连续行驶与录屏](docs/continuous.md)。

### 开发与复测

- [环境与编译](docs/setup.md) · [仿真版本与 ROS 接口](simulation/README.md) · [导航参数](config/navigation.yaml)
- [从一场适应性训练到正式赛](evaluation/navigation/README.md) · [路线定义](evaluation/navigation/routes.json) · [场地坐标图](docs/maps/RMUC2027-XY.png)
- [导航核心](src/sentry_navigation) · [C++ 回归测试](src/sentry_navigation/test/core.cpp) · [集成测试](tests)

仿真资源来自 [PnX RM27 原工程](https://github.com/PnX-HKUSTGZ/sentry_navgation_RM27/tree/f7d555492f8ce8ae5d7963ad03563ee085dde8f4)。本仓库不包含实车驱动或硬件部署流程。
