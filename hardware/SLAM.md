# 实车手控建图与回环提示

请在含有 `real` 和 `slam` 两个入口的实车工程根目录执行以下命令。完整 Git 仓库请先执行 `cd hardware`。另见[导航与部署](README.md)和[离线验证](docs/validation.md)。

适用于没有图纸、没有先验点云的训练场。只使用 MID360、IMU 和原车的 Point-LIO 同步帧。全程由人控制行驶和旋转，建图程序没有底盘速度、串口和过洞动作出口。原来的 `./real map` 和 `./real nav` 保留。

## 首次部署

完整仓库可跳过解压。若用 `./slam package` 导出的独立源码包，请在车载电脑的空目录中解压。使用 Ubuntu 24.04、ROS 2 Jazzy 和新的终端，准备好 ROS 2 桌面环境和原实车工程依赖。无需把开发机的 build、install、日志或其他仓库拷过去。

```bash
sha256sum -c sentry_navigation_RM27_V313_real_slam.tar.gz.sha256
tar -xzf sentry_navigation_RM27_V313_real_slam.tar.gz
cd sentry_navigation_RM27_V313_real_slam
```

已经配置好原实车工程依赖的机器可跳过这一步。新机器先在上述目录安装系统依赖。

```bash
source /opt/ros/jazzy/setup.bash
sudo apt-get update
sudo apt-get install -y python3-colcon-common-extensions python3-rosdep \
  python3-dev python3-psutil python3-pytest fonts-noto-cjk iproute2 \
  build-essential cmake libeigen3-dev nlohmann-json3-dev libnanoflann-dev pybind11-dev
test -e /etc/ros/rosdep/sources.list.d/20-default.list || sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
```

编译后可先做离线测试。

```bash
JOBS=2 ./slam build --cpu
./slam check
./slam test
./slam demo
```

- `./slam demo` 在本机隔离的 ROS 域打开 RViz，演示三站往返、测站重访和起点确认。使用合成观测，不打开设备或写入正式地图。关闭 RViz 即可结束。需要更慢时用 `./slam demo --rate 1`。
- `./slam test --sensors` 用 10 Hz 滚动点云和 200 Hz IMU 驱动实际的 Point-LIO 可执行文件，在临时目录完成回环、保存、V313 实车导航读图、换起点重定位和规划。耗时约一分钟，使用仓库默认锁定配置。最后的统计保存在 `.work/slam_sensors.json`。不接雷达，不驱动车辆。
- 编译内存不足时用 `JOBS=1 ./slam build --cpu`。建图和回环在 CPU 计算。已有工程同步更新后，也要运行一次 `./slam build` 编译新面板。

## 接车前检查

1. 核对 `src/sentry_real/config/` 下的 `mid360_user_config.json`、`frontend.yaml`、`vehicle.yaml`。当前配置的雷达 IP 是 `192.168.1.139`，有线网卡 IP 是 `192.168.1.50`，以实际车辆为准。驱动已经按 RPY [0°, 30°, −90°] 补偿安装角，不能在建图端再转一次。
2. 默认 `yaw_mount: locked` 要求云台相对零位机械锁定。只有配好真实带时间戳的 `gimbal_yaw_joint` 反馈时才使用 `encoder`。不发虚拟关节，不用零值冒充反馈。面板箭头是雷达所在机构的朝向，若机构能相对底盘转动，箭头不能代替底盘朝向。
3. 在车载桌面执行 `./slam check --field`。检查包括运行环境、网卡和显示环境，不验证雷达是否真实收发、安装外参和机械锁定是否准确。确认之前的导航和建图会话都已关闭。
4. 先在平地静止看数据，再在空旷小范围内手控低速巡回。第一次接车建议保留关键帧。现场精度、时间同步、振动、滑移和丢帧都需要实测。

## 开始一次手控建图

按现有进程三选一，地图名称每次换新。命令默认打开 RViz。

| 现场已有的进程 | 启动命令 | 本次新启动的传感器进程 |
| --- | --- | --- |
| 驱动和前端都没启动 | `./slam map hall_01 --lite --keep` | MID360 驱动和 Point-LIO |
| 已有旧车 Livox 驱动 | `./slam map hall_01 --external-driver --lite --keep` | 仅 Point-LIO |
| 已有兼容 Point-LIO 同步输出 | `./slam map hall_01 --external-frames --lite --keep` | 无，只接收同步帧 |

外部进程需使用相同 ROS 域和标定。不要启动两个驱动或两个前端。运行时不要切换标定、重置前端或重新接入另一辆车的数据。`--lite` 降低预览点数和刷新频率，保留建图关键帧的分辨率。

1. 在平地静止，等“手控巡场”出现。先在起点慢转一圈。看“本次扫角”是否增长，若底盘自转但云台反向稳定，雷达可能根本没转。
2. 沿连续路线手控移动，在互相能看到相同墙面、墙角或立柱的位置停稳后慢转。转满一圈、再次停稳后再走。平地优先，在坡脚和坡顶补扫，避免在坡面上原地转。
3. 按“轨迹”自动取景，“全图”查看累计范围，“车旁”跟随当前雷达，“立体”查看高度。鼠标可自由旋转、缩放。勾选框分别开关地面、累计点云、当前扫描和测站。青到浅黄表示由低到高，白点是当前帧，橙线是轨迹，白圈标起点。地面预览只表示已有支撑观测，不能直接当作整车净空或可通行范围。
4. 回起点，朝原先看过的区域再慢转一圈。看到“起点回环已确认”后检查缺口。中途重访也能闭环，普通“回环已确认”不代表已回到起点。
5. **先停车，保持传感器运行，再点“结束采集并保存地图”。** 至少 12 个有效关键帧、停稳约 0.4 秒并持续收到新扫描后才能保存。界面进入复核，显示“地图已保存”后关闭 RViz。无图形桌面可用 `--no-rviz`，停稳后在终端按 Ctrl+C 请求保存。若按下 Ctrl+C 时还在移动、关键帧不够或未收到新扫描，程序会拒绝保存并继续采集。等提示过了 2 秒且条件满足后再按一次即可保存。若要放弃采集，在拒绝提示后的 2 秒内再次按 Ctrl+C。直接关窗口也会放弃未提交的采集。没有回环也能保存，界面会标黄，建议补扫后再用于定位。

## 读懂回环提示

| 提示 | 含义和操作 |
| --- | --- |
| 青色旋转站 | 已识别为测站。继续扫满一圈以增加视野。 |
| 黄色“接近旧测站” | 有明显的离站、返程过程，当前估计位置接近旧站。停车慢转，让雷达再次扫到原有结构。 |
| 黄色“核验中” | 正在核对两次点云，建议继续慢转。约半圈开始核验，首次失败时到约 310° 可再试一次。 |
| 绿色确认 | 双向点面匹配和位姿图检查都通过，轨迹和累计点云已更新。点面残差描述局部几何吻合程度，不能用作绝对位置精度。 |
| 红色“回环未通过” | 未采用本次约束。多看有立体结构的区域，离开一段距离后重新扫测。只扫地面、重复墙面或相差过远都可能无法通过。 |
| “扫描中断”或“采集已停止” | 停车并查终端。检查雷达供电、时间戳、ROS 域、前端状态和编码器。超时或原点变化时不会把两段数据强行拼在一起。 |

### 怎样根据粉叉补扫

每站转完停稳，等面板更新“净空检查”。系统根据这批已校正的点云和轨迹，用原车地形程序检查车体外接圆和栅格余量。面板写明检查到了第几个关键帧。轨迹满足率按关键帧统计，停在一个位置转圈会贡献多个样本。最大连通区表示有完整余量的最大相连区域。两项都不能替代全场覆盖检查。

- 粉叉标出已走轨迹中余量不足或地面观测缺失的位置。先从旁边有余量的位置慢转补扫，若现场有障碍就绕开。粉叉不能用作行驶目标。
- 新回环生效后，旧检查会失效。至少 12 个关键帧且停稳后自动检查，常规复查间隔至少 3 秒，需增加 8 个关键帧或有新回环。等待后台任务完成再看结果。起点只转一圈可能看不到车身附近的地面，需要移动到邻站补扫。
- 实车程序只在接收实时数据时检查，点保存会重新按全部关键帧检查并显示最终值。回放和演示仅复现点云与回环过程。

下面的两张图来自同一次实车程序联调。测试输入为合成的 MID360 逐点扫描和 IMU，前端为原车 Point-LIO。开始时 38 帧处有缺口，补扫并回到起点后原缺口消失。另见[接近旧站](docs/slam/nearby.png)和[保存完成](docs/slam/saved.png)。

![粉叉提示需要补扫，合成数据](docs/slam/recheck.png)

![实车建图面板与起点回环提示，合成数据](docs/slam/field.png)

## 保存、检查和回放

```bash
./slam check hall_01
./slam replay hall_01 --rate 2
./real nav hall_01 --lite --cpu
```

- 原生地图在 `maps/hall_01/`。同一份融合点云和轨迹生成 PCD、PGM、地形、定位索引和校验文件，调用原车读图程序验证后才发布目录。附加的 `slam.json` 记录最终复核、在线回环事件、净空检查和供核查的原生地图坐标 `recheck_xyz`。最后一条命令打开 V313 实车导航的预览，默认没有行驶出口。
- `--keep` 保留 `.work/slam/hall_01/frames.npz` 等中间文件，可离线回放。回放只使用封存关键帧，显示速度和帧数与实时采集有差异。未指定时，成功读图后只保留小型报告和正式地图。
- 如果录制完整但导出中途失败，排除问题后用 `./slam finish hall_01 --keep` 重试。前端重置、有效数据中断超过 0.52 秒、时序倒退、轨迹跳变或采集超限会隔离为 `frames.partial.npz`，不能用此文件发布地图。单次最多 2,000 个关键帧。
- 通过 `./slam package` 可重新生成不带地图与日志的源码包。包内包含共享的 V313 源码。

## 接口与边界

建图采集使用 `/point_lio/backend_frame`，类型为 `rm27_localization_interfaces/msg/FrontendFrame`，Best Effort，深度 1。点云已去畸变并位于 `camera_init`，与同时间戳的 `camera_init ← body` 配对。按标定扣除 IMU 杆臂，再按首帧平地基准校正高度。水平位置与朝向保持原车地图约定。关键帧间的近地回波按各自时刻的位姿对齐后参与下一帧投票。单个体素在一帧内最多计一次，需要两个不同关键帧的重复观测才保留。只有 `encoder` 配置会额外监听 `/joint_states`。不读取仿真真值、底盘反馈、遥控指令或先验地图。

RViz 接收 `/manual_slam/cloud`、`/manual_slam/floor`、`/manual_slam/scan`、`/manual_slam/path`、`/manual_slam/markers` 与 `/manual_slam/ui`。二维预览仍发布在 `/manual_slam/map`。单次回环事件可用 `ros2 topic echo /manual_slam/loop` 查看。保存请求使用本次会话专用服务。

一处水平位置只生成一层支撑面。移动物体在同一位置停留多帧仍可能留下残影。该流程不自动标注需要收折的过洞通道，也没有验证实车高速通过、避障或制动能力。
