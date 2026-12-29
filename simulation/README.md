# RMUC2027 仿真基线

固定来源为 [PnX RM27 · f7d5554](https://github.com/PnX-HKUSTGZ/sentry_navgation_RM27/tree/f7d555492f8ce8ae5d7963ad03563ee085dde8f4)。提交号保存在 [revision](revision)。仿真复用这个提交的 Gazebo 场地、机器人、插件和传感器适配节点。新旧导航都应对接下表的 ROS 2 接口。

## 版本

默认 `v2` 使用同一提交的独立副本，在构建时应用 [底盘和传感器修复](v2.patch) 与 [碰撞配置修复](prepare.py)。修复原因是原底盘在平地几乎无法响应偏航指令、斜向指令可超过合速度限制，且大点云存在丢帧。历史对照保留 `original`，复测时用 `RM27_SIM_VERSION=original ./simulation/sim build`，同样的环境变量也适用于 `check`、`run`、`test` 和 `tools/nav`。旧导航的原版对照数据与 v2 的结果分开统计。

## 使用

首次使用建议按[环境说明](../docs/setup.md)执行 `./tools/setup`，自动准备旧提交、构建仿真并安装导航示例。下文介绍单独运行仿真器的方式。需要完整导航和 RViz 时用 `./tools/nav demo`。

在增强版仓库根目录执行，每次只运行一个实例。初次构建使用相邻旧工作区的 Git 对象，无需切换分支，也不依赖它的编译产物。

```bash
./simulation/sim build
./simulation/sim check
./simulation/sim run gui:=false gimbal_panel:=false
```

- 当前开发环境为 Ubuntu 24.04 amd64、ROS 2 Jazzy、Gazebo Harmonic。需要 colcon、ROS Gazebo 桥、PCL ROS、xacro、robot_state_publisher、PyYAML、psutil、patch、Gazebo Transport 13 和 Messages 10 的 Python 绑定及仿真包的编译依赖。云台窗口需要 Tk 和桌面环境。
- [runtime.lock](runtime.lock) 记录冻结时本机的关键 Gazebo、Bullet、ROS 桥和模型工具版本。脚本用 dpkg 核对，发现差异会打印对比并退出。该清单不覆盖显卡、驱动或所有传递依赖。
- 旧仓库默认在 `../sentry_replace_gicp_relocalization`。也可执行 `RM27_REPO=/path/to/old/repo ./simulation/sim build`，只要求它包含指定提交。
- 构建会重建当前版本的独立目录，分别为 `.sim/<提交号>-v2/` 和 `.sim/<提交号>/`。运行前核对 SHA-256，发现缓存变化时请重新构建。不要在仿真运行期间重新构建。
- 旧场地的碰撞缓存插件使用绝对路径。构建在安装副本的 `RM27_battlefield_collision/model.sdf` 中将 `mesh_directory` 指向本次安装的同一套 STL。原始快照保持不变。
- `v2` 默认加载原包的 `fastdds_large_clouds.xml`，自定义 Fast DDS 配置优先。单独启动的订阅者也应使用相同配置。
- `v2` 在 Gazebo 时钟回退时重启本次世界、机器人和适配节点，避免重置后只剩雷达数据。外部导航进程和动态障碍不由该入口重启，整趟评测仍须重新启动。
- `Ctrl+C` 停止。其他 ROS 节点使用相同 ROS 域、空命名空间和仿真时钟。保持新旧测试的 DDS 环境变量及渲染模式一致。

### 选择输入

```bash
# 默认真值定位，关闭 Gazebo 和云台窗口
./simulation/sim run gui:=false gimbal_panel:=false

# 用独立估计器时，保留旧 MINCO 配置的点云转换与 QoS
./simulation/sim run world:=RMUC2027 gui:=false gimbal_panel:=false use_ground_truth_odom:=false navigation_mode:=minco
```

`gui` 默认 false，`gimbal_panel` 和 `hardware_acceleration` 默认 true。无界面时默认采用 EGL，实际渲染器取决于本机驱动。`navigation_mode` 仅选择旧版 `legacy` 或 `minco` 的仿真适配参数。此入口不启动 Nav2、Point-LIO、规划、控制、地图服务或 RViz。

## 固定场景

| 项目 | 基线 |
| --- | --- |
| 世界 | RMUC2027，Gazebo 内部名称 `default`，原视觉网格、碰撞网格和 Ogre2 传感器渲染 |
| 物理 | Bullet Featherstone，步长 0.001 s，目标实时因子 1.0，目标更新率 1000 Hz |
| 出生 | `rm27_sentry`，位置 (-11.7, 3.1, 0.08) m，roll/pitch/yaw 均为 0，延迟 3 s 生成，5 s 启动适配节点 |
| 底盘 | 全向力控制，机体系平移指令向量上限 3 m/s，偏航指令上限 6 rad/s，指令超时 0.5 s |
| 雷达 | `left_mid360` 挂在 `gimbal_yaw`，平移 (0, 0.126, 0.130) m，roll −30°，360 × 192 瞬时扫描，10 Hz |
| 地图 | 分辨率 0.05 m，原点 (-14.6, -5.86, 0)，保留原栅格、高程、PCD 和 manifest |

`v2` 将轮面和场地接触面的额外扭转摩擦系数显式设为零，保留滑动摩擦、控制增益、质量、网格和出生位姿。限速约束作用在指令和驱动力上，碰撞、重力等外力仍可改变瞬时速度。地图沿用原始数据，`RMUC2027_runtime.json` 区分 PCD 生成时的碰撞模型和本次构建模型。

以上为配置值，实际墙钟速率取决于机器负载。模型质量、惯量、摩擦、网格、控制增益等以固定提交的 `src/pnx-stimulation/rm_27_stimulation` 下的 `urdf/`、`meshes/`、`world/`、`config/` 和 `src/` 为准。

`./simulation/sim check` 最后一行给出地图根目录。新导航从其下读取 `map/simulation/RMUC2027.yaml` 和 `pcd/simulation/RMUC2027.pcd`。PCD 已在 map 系中，保留零先验变换。

## 仿真接口

| ROS 名称 | 类型 | 含义 |
| --- | --- | --- |
| `/clock` | rosgraph_msgs/msg/Clock | Gazebo 仿真时间 |
| `/livox/lidar` | sensor_msgs/msg/PointCloud2 | 原始有组织点云，left_mid360 |
| `/livox/imu` | sensor_msgs/msg/Imu | imu_link，200 Hz。v2 只提供角速度和比力，orientation_covariance[0] 为 −1 |
| `/joint_states` | sensor_msgs/msg/JointState | 云台 yaw、roll 反馈 |
| `/tf`、`/tf_static` | tf2_msgs/msg/TFMessage | 动态和静态变换，保留云台关节运动 |
| `/ground_truth/odometry` | nav_msgs/msg/Odometry | world → base_footprint，50 Hz |
| `/cmd_vel` | geometry_msgs/msg/Twist | 导航向底盘发送机体系 vx、vy、wz，使用无时间戳消息 |
| `/sim/gimbal/set_spin`、`/sim/gimbal/set_upright` | std_srvs/srv/SetBool | 云台控制服务 |
| `/sim/gimbal/state` | std_msgs/msg/String | 云台状态 |
| `/sim/gimbal/yaw_position`、`/sim/gimbal/roll_position` | std_msgs/msg/Float64 | 由原云台控制器发给 Gazebo |

- `use_ground_truth_odom:=true` 为默认值。原真值定位节点提供 `map → odom → base_footprint`、`/odometry`、`/lidar_odometry`（nav_msgs/msg/Odometry）及 `/registered_scan`（sensor_msgs/msg/PointCloud2）。`v2` 的注册点云仅保留有效回波，去掉旧 ROG 专用的 10.5 m 无回波补点。TF 由 50 Hz 底盘位姿发布，按采集时间查询插值。不要再启动第二个定位发布者。
- `use_ground_truth_odom:=false` 启动原点云转换器，输出 `/velodyne_points`（sensor_msgs/msg/PointCloud2，包含 ring、time）。legacy 使用传感器 QoS，minco 使用可靠传输。此时定位 TF 由后续估计器负责，真值话题只供独立评分。

## 回归检查

运行 `./simulation/sim test`。测试分别在独立的本机 ROS 域和 Gazebo 分区启动 legacy 真值模式与 minco 传感器模式，检查出生位置、话题、坐标系、云台服务及扫描字段。每轮验证单发前进、超时停车和传感器更新。`v2` 另测正反向转动、斜向合速度、云台联锁、TF 时间、IMU 姿态隔离和时间重置后的数据恢复。旧版对照测试的目标与阈值见[固定路线协议](../evaluation/baseline/protocol.json)。
