# 完整形态测评特调版 · V313

**[自动制动标定与报告](hardware/docs/brake.md)** · RViz 选直线，Point-LIO 测停距，四向分组统计。

**[从安装到实跑的完整指南](hardware/docs/formation.md)** · [外参核对](hardware/docs/field-audit.md) · [手控建图](hardware/SLAM.md)

车载部署进入 `hardware/`。本分支使用 MID360 和 Point-LIO 配套外参，固定倒头、水平起步，只发 XY 平移。加 `--formation` 启用四标专用规划和跟踪，默认仅预览。下方通用仿真流程可跳过。

## 1. Overview

**完整形态测评**　[固定倾角与高速跟踪](hardware/docs/formation.md) ·　[RViz 六点选取、路线预览和计时](hardware/docs/slalom.md)

**固定倒头实验**　[约束、复现与测试结果](docs/fixed-fold.md) · 仿真主车使用 `--fixed-fold`，仅输出 XY 平移。

PnX 哨兵导航 RM27 赛季开发仓（ROS 2 Jazzy / Livox MID360 / Gazebo Harmonic）

本仓库沿用 [RM27 旧导航工程](https://github.com/PnX-HKUSTGZ/sentry_navgation_RM27) 的仿真场地、机器人模型和传感器接口。定位、感知、规划与控制由 [sentry_navigation](src/sentry_navigation) 实现，通过 `/navigate_to_pose` 接收目标点。该接口用于 RMUC 2027 仿真。车载电脑使用独立的 [实车工作区](hardware/README.md)，支持 [手控 SLAM 建图](hardware/SLAM.md)、重定位和固定朝向选点导航。

**[导航算法图谱](docs/architecture.html)**　从总览点进定位、规划、避障、过洞、训练建图和实车流程。浏览器可直接打开本地 HTML。用 `./tools/nav architecture` 查看工作区变化。[使用说明与每次迭代的同步步骤](docs/architecture.md)

**当前交付 · V313**　[选版和测试报告](docs/RMUC2027-V313-release.md) · [车载部署](hardware/README.md) · [手控建图](hardware/SLAM.md) · [仿真启动](#start)

五辆脚本旁车、三张训练地图，V313 和 V258 在共同的 18 场里各严格通过 13 场。V313 在这组没有接触，另外 5 场都在西北段超时。独立的邻车突然起步测试仍有 3 场交接期接触。车端先做手控建图、静态定位和路线预览，保留固定朝向低速平移接口。**未做实车运动验收。**

[与 V258 逐场对照](docs/RMUC2027-V313.md) · [传感器拟真](docs/field-trace.md) · [V214 历史报告](docs/RMUC2027-V214.md)

<a id="demos"></a>

### 演示视频

| 单车 · 六洞环线连续五圈 | 五车 · 动态避障连续三圈 |
| :---: | :---: |
| [![播放单车五圈演示](docs/demo/RMUC2027-5-laps-5x.jpg)](https://github.com/PnX-HKUSTGZ/sentry_navigation_RM27_dev/raw/refs/heads/main/docs/demo/RMUC2027-5-laps-5x.mp4) | [![播放五车三圈演示](docs/demo/RMUC2027-fleet-3-laps-5x.jpg)](https://github.com/PnX-HKUSTGZ/sentry_navigation_RM27_dev/raw/refs/heads/main/docs/demo/RMUC2027-fleet-3-laps-5x.mp4) |
| [▶ RMUC2027-5-laps-5x](docs/demo/RMUC2027-5-laps-5x.mp4) · 01:56 | [▶ RMUC2027-fleet-3-laps-5x](docs/demo/RMUC2027-fleet-3-laps-5x.mp4) · 04:44 |

点击封面可打开或下载 MP4。左侧为 Gazebo，右侧为 RViz，两段视频均按录屏时间加速 5 倍。视频沿用早期演示，多车视频包含主车和四台巡航车。V313 的六车评估单独记录。

### 系统说明

这份图谱对应 V313 交付源码。V336 是开发分支单独保留的图谱快照。每次迭代都要同步[图谱解读与版本记录](docs/architecture.md#每次迭代都要同步)，运行 `./tools/nav architecture --sync` 和 `./tools/nav architecture --check`。

- **坐标变换与定位**

    导航节点发布 `map → odom → base_footprint`。目标点使用 `map` 坐标系，`/cmd_vel` 使用底盘坐标系。启动时底盘保持静止，利用己方半场先验、点云和重力方向搜索初始位姿。开阔区域允许底盘自转，行驶中通过激光雷达、IMU 和机构反馈更新位姿。仿真真值仅供独立评分。

- **路径规划与控制**

    [规划器](src/sentry_navigation/src/planner.cpp)根据地面高度、坡度和净空选择通路。同高目标优先走平地或过洞，前往高地时可走坡道。[控制器](src/sentry_navigation/src/navigator.cpp)在洞口前对正车身，确认机构折叠后通过，出洞后请求抬升。

- **Namespace**

    主车使用空命名空间。开启 `--fleet` 后，四台巡航车分别使用 `/west`、`/west_cross`、`/east` 和 `/east_cross`。主车只使用自身传感器避障。巡航车还会接收附近队友的定位估计。

- **LiDAR**

    Gazebo 发布 `/livox/lidar`，点云适配器将其转换为带 `ring` 和 `time` 字段的 `/velodyne_points`。雷达坐标系为 `left_mid360`，IMU 话题为 `/livox/imu`。详见[仿真接口](simulation/README.md)和[导航节点说明](docs/navigation.md)。

- **文件结构**

    ```text
    .
    ├── config/                     # 导航参数和 RViz 配置
    ├── docs/                       # 环境、使用说明和演示视频
    ├── evaluation/navigation/      # 建图评测、环线、多车和录屏
    ├── evaluation/transfer/        # 拟真输入、各版结果和净空分析
    ├── hardware/                   # MID360、Point-LIO、手控 SLAM 和实车 RViz
    ├── launch/                     # Gazebo 启动文件
    ├── maps/                       # RMUC 2027 示例训练地图
    ├── simulation/                 # 仿真版本、构建和接口检查
    ├── src/sentry_navigation/
    │   ├── include/sentry/         # 导航核心头文件
    │   ├── src/                    # ROS 节点、定位、感知、规划和控制
    │   └── test/                   # C++ 单元测试
    ├── tests/                      # 仿真和导航回归测试
    └── tools/                      # 构建、启动和地图处理脚本
    ```

<a id="start"></a>

## 2. Quick Start

实车请直接看 [2.3.5 手控建图与实车导航](#hardware)，无需下载或构建 Gazebo 场地。

### 2.1 Setup Environment

- Ubuntu 24.04 amd64
- ROS 2 Jazzy
- Gazebo Harmonic
- RViz 2，图形仿真使用桌面环境或 WSLg

首次使用请按[环境配置](docs/setup.md)安装依赖，并核对 [runtime.lock](simulation/runtime.lock) 中的版本。常规演示的主车导航使用 CPU。复现 V313 批量评估时用 CUDA 加速全局定位搜索，详见[环境说明](docs/setup.md)。

### 2.2 Build From Source

#### 2.2.1 Create Workspace

已有本地 V313 工作区可直接进入构建步骤。使用完整源码包时，在空目录下校验并解压。车载电脑只需单独的实车包。

```bash
sha256sum -c RMUC2027-V313.tar.gz.sha256
tar -xzf RMUC2027-V313.tar.gz
cd RMUC2027-V313
```

#### 2.2.2 Build

```bash
./tools/setup
./tools/nav test
```

`./tools/setup` 提取旧仓库的[固定提交](simulation/revision)，编译仿真与导航，生成图纸并安装[示例训练地图](maps/rmuc2027-demo.tar.xz)。已有旧仓库时可[指定本地路径构建](docs/setup.md#offline)。

> [!NOTE]
> 仅修改 C++ 源码时执行 `./tools/nav compile`。修改 [navigation.yaml](config/navigation.yaml) 或 [navigation.rviz](config/navigation.rviz) 后重新启动即可。

### 2.3 Running

#### 2.3.1 单车仿真

在仓库根目录启动 Gazebo、机器人、导航和 RViz。

```bash
./tools/nav demo
```

等待 RViz 显示 **READY**，用 **2D Goal Pose** 在可通行区域按住左键并拖动，松开后发送目标。只指定位置可用 **Publish Point**。按 `Ctrl+C` 退出。[RViz 操作与故障排查](docs/rviz-demo.md)

只显示 RViz，Gazebo 在后台运行。

```bash
./tools/nav demo --rviz-only
```

#### 2.3.2 适应性训练与建图

使用带误差的图纸启动训练，采集本场观测。

```bash
./tools/nav evaluate survey_all --survey --actor patrol_all --map drawing --cad --stops
```

训练结束后，将下方 `TRAIN` 替换为本场输出目录。融合成功后，`updated` 指向新的训练地图。

```bash
TRAIN=.work/runs/训练批次目录/01
./tools/nav adapt "$TRAIN"
./tools/nav demo --map updated
```

完整流程见[建图与复测说明](evaluation/navigation/README.md)。

#### 2.3.3 六洞环线与多车仿真

每次运行一条命令。以下两条分别对应首页的两段演示。

```bash
# 单车跑五圈
./tools/nav demo --map updated --circuit --laps 5 --record

# 主车跑三圈，另外四台哨兵交叉巡航
./tools/nav demo --map updated --circuit --fleet --laps 3 --cpu --record
```

录屏保存在 `.work/recordings/`，默认输出原速分段。去掉 `--record` 可只显示窗口，换成 `--headless` 可无界面运行。详见[环线与录屏](docs/continuous.md)。

#### 2.3.4 V313 动态避障评估

已有示例训练地图时，可用下方命令跑一场无界面测试。每段限时 25 秒。结果目录中的 `report/review.html` 可离线查看每段轨迹与评分。

```bash
./tools/nav batch -j 1 --review --wait-mode steady -- six_gate --map updated \
  --sensor-profile driver --real-trace normal --sensor-seed 341 \
  --drive-delay-ms 16 --drive-estimate-ms 15 --actor field_traffic
```

`updated` 随本地建图结果变化。[V313 复核步骤](docs/RMUC2027-V313-release.md#reproduce)提供固定训练地图、同场种子和离线复算方法。

<a id="hardware"></a>

#### 2.3.5 手控建图与实车导航

先按[车载部署说明](hardware/README.md)安装依赖。完整仓库可以直接编译，或用 `cd hardware && ./slam package` 生成独立源码包。单独拷贝 `hardware/` 会缺少 V313 共享源码。

```bash
cd hardware
JOBS=2 ./slam build --cpu
./slam check
./slam test
```

接车前核对雷达 IP、安装外参和云台锁定状态。以下示例假设驱动和 Point-LIO 尚未启动。按[手控建图说明](hardware/SLAM.md)手动巡场，回到起点慢转，停车保存并关闭建图窗口。每次新建地图使用不同名称。

```bash
./slam map hall_01 --lite --keep
./slam check hall_01
./real nav hall_01 --lite
```

实车版共用 V313 的全局搜索、点面配准、地形规划和车面运动检测。Point-LIO 提供已去畸变的同步帧。定位后手动对齐车身、锁向、选点，再预览路径。**建图和默认预览均不发布速度。** 实车只支持固定朝向平移，未启用自动旋转或收折过低洞。仿真数据不能作为实车精度或制动验收结果。详见[接口与限制](hardware/docs/integration.md)和[离线验证](hardware/docs/validation.md)。

### 2.4 Launch Arguments

下表适用于 `./tools/nav demo`。可执行 `./tools/nav demo --help` 查看当前版本支持的参数。

| 参数 | 描述 | 类型 | 默认值 |
| --- | --- | --- | --- |
| `--map` | 指定地图名称，也可选 `learned-*` 历史版本 | string | 依次查找 `updated`、`adapted`、`drawing`、`coarse` |
| `--rviz-only` | 只打开 RViz，后台运行 Gazebo | flag | 关闭 |
| `--headless` | 不打开 Gazebo 和 RViz 窗口，与 `--rviz-only` 互斥 | flag | 关闭 |
| `--circuit` | 自动派发六洞环线目标 | flag | 关闭 |
| `--laps` | 完成指定圈数后退出，需同时使用 `--circuit` | 正整数 | 单车环线持续运行 |
| `--fleet` | 加入四台巡航车，需同时指定 `--circuit --laps N` | flag | 关闭 |
| `--cpu` | 巡航车的全局定位搜索也使用 CPU | flag | 关闭，巡航车可用 CUDA |
| `--record` | 录制两个窗口，需要 X11 或 WSLg，不能与 `--headless` 或 `--rviz-only` 同用 | flag | 关闭 |

> [!TIP]
> [导航参数](config/navigation.yaml)控制车速、自转和过洞策略。[环线目标](evaluation/navigation/circuit.py)和[巡航路线](evaluation/navigation/fleet.py)分别配置。修改路线后，可先用 `./tools/nav demo --headless --circuit --laps 1` 检查单车是否通过全部六个洞。
