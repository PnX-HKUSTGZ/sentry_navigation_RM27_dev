# RMUC 2027 六洞连续行驶与双窗口录屏

[返回首页](../README.md) · [环境配置](setup.md) · [点选导航](rviz-demo.md)

在仓库根目录的 WSLg 或 X11 终端执行。以下命令使用冻结仿真 v2 和训练地图，分别复现首页的单车与五车演示。

## 单车五圈

[单车五圈 · 5 倍速](demo/RMUC2027-5-laps-5x.mp4)

```bash
./tools/nav demo --map updated --circuit --laps 5 --record
```

左侧录制 Gazebo 从南向北的固定斜视全场画面，右侧录制 RViz 地图、车位、目标、当前规划段与本圈洞口覆盖数。相机只改变 GUI 视角。导航在 CPU 上运行，传感器定位，允许底盘自转。此命令未额外投放动态测试车。

录制期间请保持两个窗口打开，避免最小化、遮盖、缩放或拖动镜头。在 RViz 发送有效的手动目标会接管自动任务。按 Ctrl+C 会结束整套仿真并封存末段。去掉 `--record` 可单独运行环线，单车模式下去掉 `--laps 5` 可持续循环。

<a id="五车会车测试"></a>

## 五车三圈

[五车三圈 · 5 倍速](demo/RMUC2027-fleet-3-laps-5x.mp4) · [测试结果与会车轨迹](demo/fleet.md)

```bash
./tools/nav demo --map updated --circuit --fleet --laps 3 --cpu --record
```

五车录屏时，启动器将主车生成延迟从默认的 3 秒改为 10 秒，给 Gazebo GUI 留出加载场地的时间。收到主车三帧雷达点云后才加入巡航车。发布前检查原速片左侧的 Entity tree，应有 `rm27_sentry` 和 4 个 `sentry_*`。对照起步、各圈露天路段和终点确认 Gazebo 主车随 RViz 同步移动。仅凭传感器、RViz 和过洞日志无法确认 Gazebo GUI 已显示车辆。

五台车共用一个冻结场地，各自加载同一份哨兵模型，独立处理雷达、IMU、云台反馈，分别规划和控制。S1 从默认出生区跑六洞环线，蓝色箭头显示估计车位。S2 至 S5 在东西两区分别沿两条交叉路线循环巡航，红色箭头显示估计车位，出现主动避让状态时标成橙色。巡航目标见 [fleet.py](../evaluation/navigation/fleet.py)。主车完成第三圈后程序退出。若需延长测试，把 `--laps 3` 改为所需圈数。

- 主车 S1 只依靠自身传感器，不订阅巡航车的定位信息。它发布自己的传感器定位结果供巡航车避让。
- 巡航车最高速度 1.65 m/s。除了自己看到的障碍物，也把 4 米内、时间差小于 0.2 秒的其他车可信定位估计加入规划，防止转向时的短暂遮挡。估计位置不会计入本车雷达识别统计。
- 示例中的 `--cpu` 让五台车均使用 CPU 导航，与录制时一致。去掉该参数可允许巡航车用 CUDA 进行全局搜索。主车导航始终使用 CPU。Gazebo 物理工作在 CPU 上，WSLg 使用 D3D12 渲染，录屏优先用 NVENC，无法初始化时回退到 libx264。若要单独强制软件编码，可设置 `RM27_RECORD_CPU=1`。
- `--headless` 替代 `--record` 可以无界面复测。真值仅供 [独立记录器](../evaluation/navigation/fleet_log.py) 保存到 `.work/demo/fleet.jsonl`，下次运行前应保存本轮结果。独立 [评分脚本](../evaluation/navigation/fleet_score.py) 在跑完后离线读取它。只有启用 `--record` 才生成 `laps.jsonl`。无界面运行时可从终端的 `LAP_COMPLETE` 记录读取每圈的 `start` 和 `end`。

在仓库根目录对已结束且日志尚未覆盖的五车演示评分。

```bash
root="$PWD"
source simulation/profile.bash
source /opt/ros/jazzy/setup.bash
source "$cache/install/local_setup.bash"
python3 evaluation/navigation/fleet_score.py .work/demo/fleet.jsonl > fleet-score.json
```

默认评分覆盖完整观测时段。仅统计圈内数据时，追加 `--start` 和 `--end` 两个仿真时间参数。评分中 0 代表主车，其余 1 至 4 对应 S2 至 S5。按车对分别统计，中心距低于 2 米计为一次，拉开到 2.5 米以上才重新计数。同一时刻多车相遇可以产生多对事件。响应统计需要记录到制动、预测碰撞、让行或退让状态，且本车雷达轨迹与对车位置及时空匹配。常规绕行不一定触发这些状态。按 50 Hz 对齐后用二维安全轮廓检查重叠，该指标不能替代物理接触传感器。

## 十台脚本车压力测试

```bash
./tools/nav demo --map updated --circuit --shuttles --laps 3 --record
```

专用环线在 east_base 与 south_inner 之间增加两个平地途经点 (4.08, −2.60)、(2.18, −4.29)，引导主车靠近南侧内道。其余沿用标准环线，每圈仍要逐一通过六个不同的洞。主车遇阻时可能改走外道，漏洞仍判失败。

左侧 Gazebo 里只有主车使用哨兵模型。其余十台是带轮和碰撞体的验证车，各自沿[固定线段](../evaluation/navigation/scripted_traffic.py)做周期往返运动。指令速度随时间正弦变化，到端点减速换向。脚本从首次派发计时，全程不读主车状态或其他车辆位置，不部署导航或主动避障算法。实际轨迹会受动力学、碰撞和指令时延影响。右侧 RViz 只显示主车感知的目标。此模式与 `--fleet` 互斥，可用 `--headless` 替代 `--record` 试跑。

独立观察进程将位姿写到 `.work/demo/traffic.jsonl`。下一次同模式运行会覆盖此文件。运行结束后，在仓库根目录执行下列命令。可加 `--start` 和 `--end` 指定仿真时间范围。

```bash
root=$PWD
source simulation/profile.bash
source /opt/ros/jazzy/setup.bash
python3 evaluation/navigation/fleet_score.py .work/demo/traffic.jsonl --shuttles
```

主车编号为 0，脚本车为 1 到 10。只统计 `pair` 包含 0 的会车事件来评估主车压力。车心距离进入 2 米计一次，离开 2.5 米后才重新计数。每 20 毫秒插值比较主车轮廓与含车轮的 0.60 × 0.52 米测试车包络。间距为分离轴投影下界，轮廓无重叠不能证明物理上绝无接触。脚本车没有定位可信度输出。

## 如何连续运行

- 首帧采集后启动导航，待定位可信才发第一个目标。从出生区先驶向西北起点，首次经过起点后开始计圈。每圈 13 段，经过起点时直接切到下一圈第一段。坐标见 [FLOW](../evaluation/navigation/circuit.py)。
- 在普通行驶阶段，离途经点不足 1.75 m 且剩余路径不超过 2.05 m 时提前接续目标。取消逐点等待。洞前对齐、折叠锁止、穿越、出洞抬升和避障仍可使车辆减速或停车。
- 每圈独立核对 0 至 5 号洞。按导航估计检查锁止穿越横梁两侧和抬升确认。缺洞、目标失败、仿真时间回退、导航反馈或可信定位持续丢失超过 6 秒、单段超过 80 仿真秒都将中止压测。窗口进程退出、录制失败或新分段时可用空间不足 2 GiB 也会中止。

## 查看录像

启动终端会打印 `.work/recordings/日期-时间-域号/`。仅采集本次启动的两个窗口，H.264、3840 × 1200、目标 30 帧每秒，按实际时间录制。首次启动录制需要 g++、pkg-config、X11、Xext 和 FFmpeg 开发库、NVENC 或 libx264 编码器、xwininfo 和 xprop。

- `current.mp4` 为正在写入的片段。每圈结束或单段录满 5 分钟就封存为 `part-1.mp4`、`part-2.mp4` 等，继续写下一段。保留所有分段，长时间运行请关注剩余磁盘空间。
- `laps.jsonl` 每个完整圈一行，包含仿真用时、洞号顺序、缺洞列表和切点速度。`waypoint_stops` 统计走完到点停稳流程的次数，不含洞口联锁停车。故障中断的末圈请结合末段录像和 `.work/demo/nav.log` 查看。再次启动将重写该日志。

## 十五车全场测试

```bash
./tools/nav demo --map updated --circuit --pressure medium --laps 1 --record
```

主车正常导航，西侧平地 4 台、东侧平地 4 台、中央高地 4 台、洞口 2 台，旁车独立按时钟往返。高地西侧目标附近留出接近空间。橙色为平地车，青色为高地车，红车分别在 3、2 号洞外横穿并驻留 2 秒。主车的可视化与六洞验收条件保持不变。使用十车版的离线评分命令，将 `--shuttles` 换成 `--medium`。

## 中央高地与洞口封堵

```bash
./tools/nav demo --map updated --circuit --pressure pulse --laps 1 --record
./tools/nav demo --map updated --circuit --pressure closed --laps 1 --record
./tools/nav demo --map updated --circuit --pressure sweep --laps 1 --record
```

三种模式分别运行，共用同一张训练地图和十车测试的环线。主车之外有 24 辆脚本车，只有主车运行导航。橙色 1 至 10 号分布在路口，青色 11 至 18 号从 0.30 米高的中央平台起步，橙色 19 至 22 号分布在外围，红色 23、24 号分别在 3、2 号洞的通道外侧。测试车仅根据仿真时钟发送速度，没有避障、位置纠偏或被撞后的重置。侧车可能被推离预定位置，复盘应核查实际轨迹。

- `pulse` 在每个周期开始用 3 秒驶入，停留 4 秒，再用 3 秒撤出。两车周期分别为 21 秒和 24 秒。
- `sweep` 将两个横穿位置向洞外分别移 0.26、0.30 米。驶入和撤出仍各 3 秒，停留 2 秒，周期为 16 秒和 19 秒。
- `closed` 从通道中心启动并保持零速度。车辆仍受物理碰撞影响。检查停车、退让、改道以及是否出现轮廓重叠。绕行、超时和漏洞分别记录，不降低六洞验收要求。

每轮结束后，下一轮开始前保存 `.work/demo/traffic.jsonl` 和 `.work/demo/nav.log`。评分命令沿用十车版，将 `--shuttles` 改为 `--pressure`。脚本车高度字段为车体中心世界高度。评分中的间距为二维投影，坡面及高低差附近须结合录像复核。

### 无界面脚本车加速

在 ROS 2 Jazzy、Gazebo Harmonic 和冻结 v2 仿真环境中，以下命令运行主车加 14 台脚本车。保留主车 CPU 导航。

```bash
./tools/nav demo --map updated --circuit --pressure medium --laps 1 --fast-headless
```

- `--fast-headless` 自带无界面模式，仅用于 `--pressure` 或 `--shuttles`。首次使用会在 `.work/headless` 编译调度插件和记录器。常规对照使用 `--headless` 替换这个选项。
- 省去 RViz 地图和标记生成。每台旁车仍有独立的冻结里程计实例，统一在一次 Gazebo PostUpdate 中调用。车辆质量、轮子、关节、碰撞、驱动、物理步长和指令频率保持原样。旁车里程计保留原始采样时间和 50 Hz 配置。
- 独立的 C++ 记录器写出与原评分程序兼容的 `.work/demo/traffic.jsonl`。结束后查看 `.work/demo/observer.log` 的各车样本数和最大采样间隔。若启动 30 秒后仍有车辆完全没有里程计消息，记录器会报错退出。评分数据不进入导航。
- 如需对比主车全局定位候选评分，可以追加 `--cuda-search`。它会沿用系统显卡可见性设置，需使用已编译 CUDA 搜索的主车程序。查看 `.work/demo/nav.log` 的 `acquire: cuda` 或 `acquire: cpu` 确认实际后端。该开关不切换物理求解器。雷达仍由 Gazebo 的 GPU 激光传感器生成。
- 完整跑圈时，控制台的 `LAP_TIMING` 记录每圈实际耗时与实时倍率（仿真圈时除以实际耗时）。下次启动前保存需要分析的日志。比较方案时，检查逐车数据连续性、定位失跟和误差、过洞顺序及碰撞记录。不同车流相遇时刻可能造成圈时变化。
