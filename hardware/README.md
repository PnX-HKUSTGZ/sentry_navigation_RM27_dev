# RM27 V214 实车导航与手控 SLAM

这是一份独立的 ROS 2 工作区，面向车载 Linux 小电脑。沿用旧车 RViz2 的 Displays、Orbit、机器人模型和地图显示，左下角增加 **RM27 Control**。所有操作都在同一个 RViz 窗口完成。实车与仿真共用 V214 全局定位和地形规划源码，实车前端使用 Point-LIO，控制端只允许固定朝向平移。

目前适合先做手控建图和静止定位联调。实车平移、制动距离、偏航保持和机械收折尚未实测。**默认导航只预览，建图与预览均不创建速度发布者。**

[手控 SLAM 与回环](SLAM.md) · [建图界面](docs/rviz-map.png) · [手动对齐](docs/rviz-bearing.png) · [预览模式](docs/rviz-nav.png) · [实车模式](docs/rviz-drive.png) · [验证结果](docs/validation.md) · [接口和参数](docs/integration.md)

## 1　安装到车载电脑

目标环境为 Ubuntu 24.04、ROS 2 Jazzy、系统 Python 3.12 和带 OpenGL 的 Linux 桌面。已在 x86_64 上验证。包中也有 aarch64 的 Livox SDK，尚未在 ARM 主机上编译验证。RViz 和导航需运行在同一台机器上，可以通过远程桌面查看该机器的桌面。

**使用完整 Git 仓库**时，进入仓库根目录，执行 `cd hardware`，直接从安装依赖开始。不需要仿真工作区、Gazebo 或示例地图。

**离线部署**时，在完整仓库的 `hardware/` 下运行 `./slam package`，会将 V214 所需的共享源码一并装入 `dist/` 的独立包。把压缩包和同名的 `.sha256` 文件一起复制到小电脑，在一个**没有同名工作区的目录**内解压。不要从开发机拷贝 build、install 或 log。

```bash
sha256sum -c sentry_navigation_RM27_real_slam.tar.gz.sha256
tar -xzf sentry_navigation_RM27_real_slam.tar.gz
cd sentry_navigation_RM27_real_slam
```

在已经安装 ROS 2 Jazzy 的新终端执行下列命令。避免同时加载旧导航工作区。若已初始化过 rosdep，可跳过初始化那一行。

```bash
source /opt/ros/jazzy/setup.bash
sudo apt-get update
sudo apt-get install -y python3-colcon-common-extensions python3-rosdep \
  python3-dev python3-psutil python3-pytest fonts-noto-cjk iproute2 \
  build-essential cmake libeigen3-dev nlohmann-json3-dev libnanoflann-dev pybind11-dev
test -e /etc/ros/rosdep/sources.list.d/20-default.list || sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
./slam build
./slam check
./real test
./slam test
```

默认一次编译一个包，每包最多两个并行编译任务。内存紧张、无独显的车载电脑可直接用 `JOBS=1 ./slam build --cpu`。默认尝试编译 CUDA 搜索内核，需要可用的 clang++ 17–20 和 NVPTX 后端，运行还需要相容的 NVIDIA 驱动。条件不足时自动回退到 CPU。建图、定位与导航无需安装 CUDA Toolkit。

**车载电脑建议先加 `--lite`。** 该选项把 RViz 限制为 6 fps，累计显示最多 2.4 万点，当前扫描最多 1600 点。定位、控制、点云入图与磁盘保存仍用同样的数据。去掉选项可恢复 10 fps 和最多 6.5 万个累计显示点。

## 2　现场接线检查

1. 先核对 [MID360 配置](src/sentry_real/config/mid360_user_config.json)。当前沿用旧车有线网卡 `192.168.1.50`、雷达 `192.168.1.139`、驱动 roll 补偿 +30°。换网卡时同步检查 JSON 中的四个接收 IP。运行 `./real check --field` 检查本机网卡、图形环境和字体。该检查不会探测雷达。
2. 核对 [车体参数](src/sentry_real/config/vehicle.yaml)。默认 `yaw_mount: locked` 假定云台与底盘机械相对零位锁定。**没有真实编码器时，系统只能测出雷达的朝向，无法独立确认底盘和云台均未旋转。** 如果两者能相对转动，先提供真实的带时间戳编码器反馈并切到 `encoder`，详见接口文档。
3. 停掉旧导航、旧 Point-LIO 和重复的 TF 发布器。需要外部底盘 ROS 接收节点时仅保留该节点。若已启动旧车匹配版本的 Livox 驱动，两种启动命令都加 `--external-driver`，避免重复打开雷达。确保和车载底盘接收节点使用同一 ROS 域。
4. 首次使用先确认手控接管、硬件急停、底盘指令超时归零与上电默认状态。软件看门狗无法覆盖整机掉电、进程被强制终止、通信断开后的电控行为。

## 3　手控建图

### 推荐使用带回环的 SLAM 面板

```bash
./slam map practice_01 --lite --keep
```

按[建图操作说明](SLAM.md)手动驾驶，在平地静止起步，原地慢转一圈，移动到下一测站补扫。回到起点后等回环确认，停稳保存，退出建图窗口。执行 `./slam check practice_01`，确认地图可用再进入第 4 节。已有雷达驱动用 `--external-driver`，已有兼容同步帧用 `--external-frames`。保留关键帧时可用 `./slam replay practice_01` 回放。

### 兼容原有的基础采集面板

以下是另一种采集入口。两者任选一个，同名地图不会覆盖。

```bash
./real map practice_01 --lite
```

![RViz 手控建图，隔离测试的合成传感器画面](docs/rviz-map.png)

- 开始时保持静止，等待联合初始化。看到 **手控建图** 后自行驾驶，到不同位置停车慢转。系统只读雷达、IMU 和所需的真实关节反馈，允许手动旋转。画面中青色是累计点云，白色是当前扫描。
- 让不同观察点的视野重叠。起点、窄口两侧、边墙、坡脚、坡顶需要专门覆盖。只在原地旋转会留下近场盲区，建议离开后从旁边补扫。手控经过的轨迹用蓝线标出。
- 点击 **全图** 重新居中，**车旁** 放大当前位置，**立体** 切换斜视。停车点 **检查地面覆盖**。橙点标出上一次检查时，轨迹附近地面证据或机器人四周余量不足的地方。补扫后再点一次刷新。百分比按采样帧统计，不能单独证明某条路线可以通过。
- 全场扫完后停车，点 **结束采集并保存地图**。等左上状态变为 **已保存** 再关窗口。保存会生成 `maps/practice_01/`，含 PCD、PGM、YAML、支撑面、定位索引、轨迹和校验清单。程序拒绝覆盖同名地图。请保留整个目录。
- 若出现“里程计已重启或长时间中断”，只能保存中断前已采集的部分。完整建图要另起新名称重新采集，避免拼接不同原点。保存前直接关窗会丢失尚未保存的本次采集。

## 4　任意位置定位、手动对齐、地图选点

```bash
./real check practice_01
./real nav practice_01 --lite
```

![RViz 固定朝向定位及路径预览，隔离测试的合成传感器画面](docs/rviz-nav.png)

1. 把车放在已覆盖的可通行区域。先静止，系统对整张地图搜索位置和朝向，不用 RViz 的初始位姿工具。若面板提示歧义，手控原地慢转。长期无法区分相似位置时，换到有独特结构的位置，点 **重新定位**。
2. 出现 **已定位** 后，核对模型位置、当前扫描与墙面是否对齐。点击 **车旁** 放大局部。点 **量朝向**，沿通道中心线从近到远单击两点，第二点代表期望车头的朝向。尽量拉开两点。紫色箭头显示参考线，面板实时给出左调或右调角度。**线左 / 线右** 是车体中心相对于这条直线的位置和偏距。若你点的是墙边，偏距就是至墙边延长线的距离。按蓝色车头箭头和虚线手动旋转，停稳约一秒，点 **锁定当前朝向**。该线可保留，也可点 **清除参考**。手选直线只辅助观察，系统不会自动转向。偏距显示到厘米不代表有厘米级实车精度。
3. 点 **选点** 或在 RViz 视口按 **G**，在地图上单击目标。工具会回到俯视，右键可放弃本次选点。核对目标坐标，点 **预览路径**。橙线是规划结果，红色圆柱是新检测到的近场障碍。点 **停止并解锁** 或按 **Esc** 取消。可以在 Displays 勾选 Prior PCD Map 查看完整场地的抽样点云。
4. 预览关闭后，如果电控组已确认底盘接口、看门狗、速度方向与遥控优先权，并完成架空或隔离场地检查，才使用实车平移入口。重新启动会要求重新定位和手动锁向。

```bash
./real nav practice_01 --lite --drive
```

![实车模式下保留选点并预览路线，速度接收端为隔离测试节点](docs/rviz-drive.png)

实车模式下可先点 **预览路径** 核对路线，预览不会授权运动。保留该点后再点 **发送目标**，系统会根据最新扫描重新规划，可能与预览路线不同。默认限速 0.25 m/s。到达后保持锁向，可以重新选点。失去定位、偏航超过 2°、面板中断或输出冲突时撤销任务。停止后应复核现场状况并再次手动授权。需要强制纯 CPU 时，给导航命令加 `--cpu`。

**红色断弧** 标出低处回波覆盖不足的平移方向。起步方向落入红弧时会拒绝行驶，行驶途中转入受限方向时会停车解锁。该检查随姿态和现场回波变化，只能检查当前附近的视野。整条预览路径不保证都能执行。遇到这种情况先停车，再手动重新选定兼顾通道及视野的朝向。若所需朝向使通道入口始终在盲区内，应调整传感器覆盖并重新标定建图。没有红弧也不能排除近盲区和横穿风险。

![两点量取通道参考方向并显示手调角差](docs/rviz-bearing.png)

**低洞限制**　本版仅支持直立车体可通行的路线。已测得净高不足 0.43 m 的区域按障碍处理。旧车接口中尚未确认收折请求、收折到位、出洞恢复及其应答。对准洞口不会触发收折。未观测到顶板也不能证明通道足够高，现场禁止据此试闯低洞。

## 5　不接实车的复测

```bash
./real test-sensors
./real test-sensors --loop
./real test-stack --lite
./real build --gui-test
./real test-gui
./real test-gui --rolling
```

`test-sensors` 使用滚动扫描和 IMU 生成器运行 Point-LIO、建图、重定位、转圈、锁向和首次规划。加 `--loop` 包含前述测试，还会把隔离话题上的速度送到虚拟底盘，检查普通到点、横穿停让、障碍进入盲区、起步视野不足。两条命令任选其一。`test-stack` 需要桌面，启动实际 RViz2 和导航进程，并写入 `.work/stack_lite.json`，去掉 `--lite` 时写入 `.work/stack.json`。`test-gui` 在本机点击原生按钮，生成 `.work/rviz-map.png`、`.work/rviz-nav.png` 和 `.work/rviz-sink.png`。这些测试使用本机测试域，测试地图存于临时目录，结束后自动清理。为避免并行实例争用同一测试话题，请逐条运行。

希望一次走完操作流程时，先按上方命令启用原生按钮测试，再运行 `./real test-gui --rolling`。它会在轻量版 RViz 中实际点击保存、量朝向、锁定、选点、预览和发送。雷达和 IMU 均为合成数据，速度话题隔离到虚拟底盘，结果写入 `.work/rolling_ui.json`。看到自动打开的测试窗口后让它保持可见，避免手动点击。测试地图结束后自动清理。

## 6　回看现场问题

```bash
./real report
```

命令显示最近一次建图或导航的状态变化、进程负载和峰值常驻内存。现场摘要按变化及约两秒的间隔写到 `reports/field.jsonl`，共保留当前文件和两份滚动备份，每份约 1 MiB。包含位姿、锁向、匹配、障碍数量、速度请求大小和停止原因，便于定位问题。没有原始点云和 IMU 数据。程序不会自动录制 rosbag。ROS 自身的普通启动日志另存于系统配置的日志目录。

开发者可用 `./tools/package.sh` 重新生成源码包。它只收录部署文件、源码、说明、测试与必要的第三方 SDK，不包含个人地图、原始日志、编译目录或其他对话的工作区。
