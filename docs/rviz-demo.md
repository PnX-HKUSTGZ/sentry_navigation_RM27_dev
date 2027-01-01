# RMUC2027 点选目标导航

[返回首页](../README.md) · [环境配置](setup.md) · [环线与录屏](continuous.md)

完成首次构建后，在仓库根目录用 Ubuntu 桌面或 WSLg 终端执行。

```bash
./tools/nav demo
```

一条命令同时启动 Gazebo、传感器适配器、新导航、目标转换节点和 RViz。启动脚本会加载 ROS 2 Jazzy 和本仓库的工作空间，不需要在另一个终端先开模拟器。**在 RViz 发目标，在 Gazebo 看车辆运动。**

## 怎么走到指定点

1. 等 RViz 地图上方显示 **READY**，并出现机器人和蓝色朝向箭头。启动时正在定位，短暂的 TF 提示可等定位结束后再看。出生区固定，不需要点初始位姿。
2. 点击上方 **2D Goal Pose**，在可通行的地面按住左键，拖出到达时的车头方向再松开。只想点位置可用 **Publish Point** 单击地面，终点朝向取点击时的估计朝向，途中仍允许自转。
3. 橙色箭头标出目标，绿色线显示当前规划段，经过洞口后会重新规划。看到 **ARRIVED** 就可以继续发下一个目标。行驶中重新发点会替换旧任务，已进入的过洞保护仍然有效。
4. 在启动终端按 **Ctrl+C** 一起退出。若 RViz 弹出保存配置提示，选择不保存即可。

第一次可在出生点右边一小段的白色地面试点，例如地图坐标约 `(-9.5, 3.1)`。要看过洞，可以从起点选中央高台黑色障碍上方的灰色空地，约 `(0.3, 4.2)`，向右拖出箭头。

![RViz 中的目标、车头、路径与当前洞号](rviz-goal.png)

地图来自本次导航使用的地形先验。浅色表示平地或高台，较深的灰色表示坡道或低净空，黑色表示禁行区域。地图仅作示意，实际落点还需满足车体包络、终点朝向和洞口保护距离。尽量避开贴墙、洞内和障碍边缘。

| 地图上方的状态 | 含义 |
| --- | --- |
| LOCALIZING | 等待可信定位或服务就绪，此时发点不会排队 |
| READY / DRIVE | 可以发点 / 正在行驶 |
| ALIGN / FOLD / CROSS / RAISE | 洞口对正、等待折叠锁定、穿越、出洞并抬升 |
| SETTLE / ARRIVED | 终点调整 / 导航动作已成功 |
| REJECTED / FAILED | 查看启动终端的提示，等定位稳定或换一个可通行点 |

![Gazebo 物理场景](gazebo-demo.png)

## 可选启动方式

```bash
./tools/nav demo --rviz-only      # Gazebo 后台运行，仅打开 RViz
./tools/nav demo --map drawing    # 使用带误差的图纸
./tools/nav demo --headless       # 不显示窗口，保留传感器和目标接口
```

默认使用现有训练图。地图自动选择顺序为 `updated`、`adapted`、`drawing`、`coarse`，不会自动使用理想地图。在别的机器首次使用时，先按照[环境说明](setup.md)完成仿真和导航构建。需要安装 RViz 2 和默认插件。这里使用当前工作区安装的导航程序，改过 C++ 后执行 `./tools/nav compile`。

## GPU 渲染与 CPU 导航

在这台 WSLg 机器上直接从桌面终端启动，保留系统的 `DISPLAY`。启动器只给 Gazebo 和 RViz 指定 Mesa D3D12 的 NVIDIA 适配器。Gazebo 使用 Ogre2 / OpenGL 渲染场景与雷达，冻结版 Bullet 物理和碰撞计算仍在 CPU 上。导航进程禁用 CUDA 搜索并屏蔽 CUDA 设备和 OpenCL，初始定位、跟踪、感知、规划、控制和过洞均在 CPU 上运行。原来的 `--cpu` 参数仍然兼容。

只看 RViz 时，Gazebo 仍在后台运行。在 WSLg 下即使不开窗口，服务器也通过 XWayland 创建 OpenGL 上下文。冻结启动文件中的 `hardware_acceleration:=false` 在此处用于跳过会回退到软件渲染的 `--headless-rendering`。不带桌面显示的环境继续走 EGL，实际加速能力取决于驱动。

启动后可在仓库根目录另开终端核对。

```bash
grep -m1 'search=' .work/demo/nav.log
grep GL_RENDERER ~/.gz/rendering/ogre2.log | tail -1
nvidia-smi
```

导航日志应有 `search=cpu`。本机渲染器应包含 `D3D12 (NVIDIA GeForce RTX 5070 Ti Laptop GPU)`，若为 `llvmpipe` 则仍在软件渲染。Gazebo 在显卡进程表里可能显示为 `ruby`。多套仿真共用 Ogre 日志，核对时请同时确认进程所属的工作区。

### 本机短测

使用冻结版 v2 和 `learned-hd3smakt` 先验，保留 RViz 30 帧设置。定位就绪后静止采样约 16 秒，用 `/sentry/status` 中的仿真时间增量除以单调时钟经过的时间。数值接近 1 表示仿真接近实时。各模式各测一次，测试期间机器上有其他仿真进程启停，结果仅作参考。

| 显示模式 | 原配置，软件渲染与 CUDA 初始搜索 | NVIDIA 渲染与 CPU 导航 |
| --- | ---: | ---: |
| Gazebo 和 RViz | 0.326 | 0.999 |
| 仅 RViz | 0.396 | 0.986 |

另一次双窗口测试通过 RViz 的目标话题依次发送 `(-9.5, 3.1)`、`(-10.8, 3.1)`、`(0.3, 4.2)`，三段均收到 `ARRIVED`，实测实时倍率分别为 0.989、0.979、0.993。最后一段经过 4 号洞，完成对正、折叠、穿越和抬升。该测试验证交互和速度，未对终点真值误差评分。

## 接口和排查

- 与无界面评测共用冻结的 v2 模拟器和仿真锁。使用 `navigation_mode:=minco` 选择雷达适配参数、`use_ground_truth_odom:=false`，没有启动旧 MINCO 或 Nav2 导航栈。示范时不自动派发评测路线，不做真值评分。
- [RViz 配置](../config/navigation.rviz)使用标准工具向 `/goal_pose` 或 `/clicked_point` 发布目标。[转换节点](../evaluation/navigation/demo.py)只接受 `map` 坐标系，调用 `/navigate_to_pose`。它将导航先验发布到 `/map`，根据 `/sentry/status` 显示车辆与动作状态。规划线订阅 `/sentry/path`。
- 提示已有仿真运行时，先结束上一场。不要另开默认 ROS 域的 RViz，本次进程共享启动器分配的独立 ROS 域和 Gazebo 分区。
- Gazebo 窗口卡顿时可改用 `--rviz-only`。若一直无法定位，检查 Gazebo 是否暂停，再查看 `.work/demo/nav.log`、`.work/demo/sim.log` 和 `.work/demo/rviz.log`。这些日志按程序名覆盖。RViz 若提示 GLSL 纹理采样器错误，先核对地图是否正常显示。本机测试出现过该提示，地图显示与两种发点操作均正常。

## 查看 V313 的计算结果

改动后先运行 `./tools/nav compile`，再运行 `./tools/nav demo`。普通界面可以在 Displays 中逐层开关，录屏时隐藏侧栏。所有显示只用于观察。导航节点的 `show_planner_layers` 默认关闭，图形演示只给主车开启。

| 图层 | 来源与读法 |
|---|---|
| S1 LiDAR | 蓝点来自主车 `/velodyne_points`，使用估计位姿 TF。显示最近 0.12 秒的扫描，折叠时视场会变。 |
| Static planning cost and inflation | `/sentry/base_cost` 取自规划器初始化的 `cost_`。黑色地图障碍保留底色，青色为普通直立栅格不可用区，紫红渐变为高于开阔平地的代价，包含净空、坡度和地形影响。过洞另有专用通道。 |
| Dynamic obstacle inflation | `/sentry/obstacle_cost` 显示最近一次规划计算留下的 `extra_`。红色为禁止进入，渐变为绕行代价。界面每隔至少 0.15 仿真秒采样，任务不活跃时清空。重规划之间该快照可能滞后于实时跟踪，也可能包含候选路线的计算结果。 |
| Current route | 青绿线是 `/sentry/path` 中的当前规划段，橙色箭头是目标。绿色箭头按主车地图系速度指令乘以 0.5 秒绘制，蓝色箭头表示车头。 |
| Tracks | 玫红圈表示 S1 跟踪的目标半径，线段表示跟踪速度乘以 0.5 秒。巡航车的独立定位箭头与 S1 观测分开绘制。 |

两张栅格按 RViz costmap 色标量化，颜色不表示概率。上方显示动作、洞号和每圈覆盖进度。右侧读数取自 `/sentry/status`，包含定位状态、匹配分数、估计平移速度、扫描处理和规划耗时、当前段剩余距离、跟踪目标数和控制原因。匹配分数不能直接换算成定位误差。膨胀层不包含独立的制动校验、所有车身姿态或任务交接保护。
