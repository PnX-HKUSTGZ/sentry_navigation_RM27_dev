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

## 如何连续运行

- 首帧采集后启动导航，待定位可信才发第一个目标。从出生区先驶向西北起点，首次经过起点后开始计圈。每圈 13 段，经过起点时直接切到下一圈第一段。坐标见 [FLOW](../evaluation/navigation/circuit.py)。
- 在普通行驶阶段，离途经点不足 1.75 m 且剩余路径不超过 2.05 m 时提前接续目标。取消逐点等待。洞前对齐、折叠锁止、穿越、出洞抬升和避障仍可使车辆减速或停车。
- 每圈独立核对 0 至 5 号洞。按导航估计检查锁止穿越横梁两侧和抬升确认。缺洞、目标失败、仿真时间回退、导航反馈或可信定位持续丢失超过 6 秒、单段超过 80 仿真秒都将中止压测。窗口进程退出、录制失败或新分段时可用空间不足 2 GiB 也会中止。

## 查看录像

启动终端会打印 `.work/recordings/日期-时间-域号/`。仅采集本次启动的两个窗口，H.264、3840 × 1200、目标 30 帧每秒，按实际时间录制。首次启动录制需要 g++、pkg-config、X11、Xext 和 FFmpeg 开发库、NVENC 或 libx264 编码器、xwininfo 和 xprop。

- `current.mp4` 为正在写入的片段。每圈结束或单段录满 5 分钟就封存为 `part-1.mp4`、`part-2.mp4` 等，继续写下一段。保留所有分段，长时间运行请关注剩余磁盘空间。
- `laps.jsonl` 每个完整圈一行，包含仿真用时、洞号顺序、缺洞列表和切点速度。`waypoint_stops` 统计走完到点停稳流程的次数，不含洞口联锁停车。故障中断的末圈请结合末段录像和 `.work/demo/nav.log` 查看。再次启动将重写该日志。
