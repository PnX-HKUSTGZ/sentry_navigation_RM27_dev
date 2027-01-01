# 完整形态测评实车指南 · V313 四标绕行

本分支 `formation-v313` 用于封闭、平整、已清场的四标测评。车辆保持倒头，水平起步，底盘和大 Yaw 保持相对零位。导航只发 XY 平移，电控负责保持朝向、机构锁定和失联停车。**先建图和预览，完成低速验收后再提速。** 仿真记录见文末，尚未完成实车高速验收。

| 目标 | 使用入口 | 速度输出 |
|---|---|---|
| 手控建图 | `./slam map exam_01 --lite --keep` | 无 |
| 预览特调路线 | `./real nav exam_01 --lite --formation=0.25` | 无 |
| 低速实车联调 | 同上加 `--drive`，重新定位、锁向、选点并发送 | 仅 XY |
| 提高测评限速 | 同时设置 `--formation` 和实测的 `--trial-braking` | 仍须显式加 `--drive` |

不加 `--formation` 进入普通导航，普通四标模式默认限速 0.25 m/s。下文用 `exam_01` 作为地图名，换场后统一替换。

## 1　安装与编译

准备 Ubuntu 24.04、ROS 2 Jazzy Desktop、系统 Python 3.12 和有 OpenGL 的图形桌面。以下步骤以 x86_64 为准。车载机无需安装 Gazebo。打开新终端，确保没有加载旧车工作区。私有仓库需要 GitHub 读取权限。

```bash
sudo apt-get update
sudo apt-get install -y git
git clone --single-branch --branch formation-v313 https://github.com/PnX-HKUSTGZ/sentry_navigation_RM27_dev.git ~/rm27-formation
cd ~/rm27-formation/hardware
./tools/pinned_core.sh
```

保留完整分支历史，脚本会从 V313 发布提交提取并校验实车内核。使用[离线源码包](../README.md)时，解压后进入含 `real` 和 `slam` 的目录，跳过克隆和内核提取。下文命令均在该目录执行。

```bash
source /opt/ros/jazzy/setup.bash
sudo apt-get install -y python3-colcon-common-extensions python3-rosdep \
  python3-dev python3-psutil python3-pytest fonts-noto-cjk iproute2 \
  build-essential cmake libeigen3-dev nlohmann-json3-dev libnanoflann-dev pybind11-dev
test -e /etc/ros/rosdep/sources.list.d/20-default.list || sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
JOBS=2 ./slam build --cpu
./slam check
./real test tests/test_formation.py tests/test_fold_mount.py
```

检查输出应包含 **V313 共享内核**、驱动 RPY 和 IMU ← LiDAR 平移。内存不足用 `JOBS=1`。需要尝试 GPU 搜索时移除构建选项 `--cpu`。更新代码后重新执行内核检查和构建。入口脚本会加载本工作区，不用再加载原车导航的 setup.bash。

## 2　配网、核对外参与电控

| 配置文件 | 本车设置 | 现场核对 |
|---|---|---|
| [mid360_user_config.json](../src/sentry_real/config/mid360_user_config.json) | 网卡 192.168.1.50，雷达 192.168.1.139，RPY 为 0°、30°、−90°，平移全零 | 用 `ip -br addr` 查看有线网卡。改接收地址时同步修改 host_net_info 内 cmd、push、point、imu 四项 IP |
| [frontend.yaml](../src/sentry_real/config/frontend.yaml) | Point-LIO 的 IMU ← LiDAR 平移为 [−0.02329, −0.01253, 0.04371] m，旋转为单位阵 | 驱动已旋转点云与 IMU，不再给 TF 叠加安装角 |
| [vehicle.yaml](../src/sentry_real/config/vehicle.yaml) | IMU 相对大 Yaw 为 [0, −0.126, 0.130] m，yaw_mount 为 locked | 位移沿用原 URDF，需核对实物。大 Yaw 独立转动时先接入真实[编码器反馈](integration.md) |

关闭旧导航、旧 Point-LIO 和重复的 TF 发布器。默认由脚本启动驱动。若已单独运行相同标定的 Livox 驱动，所有建图、预览和实跑命令均加 `--external-driver`。保持 ROS_DOMAIN_ID 与车端接收程序一致。

```bash
./real check --field
./real check --cmd-vel
```

第一条检查本地网卡、桌面和依赖。第二条在底盘接收程序运行、自动驱动关闭时只读检查 ROS 图。建图和预览可以先不接电控。实跑前确认没有其他速度发布者，底盘接收 `/cmd_vel` 的 `geometry_msgs/msg/Twist`，按大 Yaw 坐标系解释 linear.x、linear.y（m/s），角速度全零。程序不提供串口桥。另行验证方向、急停、遥控接管、超时停车和制动距离。

## 3　手控建图与读图检查

**旧外参地图要重建。** 已用本套外参建好同一场地且标志物位置未变，可直接检查地图。

```bash
./slam map exam_01 --lite --keep
```

1. 平地静止等到 **手控巡场**。手控覆盖起终点、两列标志物外弧、横向加减速区和可辨认的墙角。保持相邻视野重叠，固定朝向时多从不同位置补扫盲区。建图程序不发送自转指令。
2. 回到起点，查看回环和地面覆盖。停稳并保持传感器运行，点击 **结束采集并保存地图**。至少需 12 个有效关键帧。看到 **地图已保存** 再关闭 RViz。保留整个 `maps/exam_01/`，同名地图不会覆盖。
3. 执行下列检查。校验失败时核对地图、标定和车体配置，勿修改清单跳过校验。详见[手控 SLAM](../SLAM.md)。

```bash
./slam check exam_01
```

## 4　摆车、静止重定位和六点预览

```bash
./real nav exam_01 --lite --formation=0.25
```

1. 以规则图向右为 0°，向上为 90°。车身水平，车头沿场地轴线，允许 0°、90°、180°、270°，偏差不超过 2°。按本车仿真结果优先 **车头向左 180°，起步向右平移**。地图旋转时以场地为准。车心放在起点中心 15 cm 内。
2. 看左下角 **四标测评 0.25 m/s · 预览**。静止等待 **已定位**，核对当前扫描、墙面与模型对齐。若有对称歧义，可手控移到有明显参照物的位置重定位，再回起点。停稳后点 **锁定当前朝向**。
3. 点 **四标绕行**，输入四个标志物中最大的外接圆半径，单位 cm。方形取对角线一半。按 **G**，依次点击 **起点 → 右下标 → 左下标 → 右上标 → 左上标 → 终点**。选标志物中心，点错可撤销。
4. 点 **预览路径**，核对橙线依次绕过四标外侧，检查弯道、边界、车身余量及低处盲区。若提示视野不足，取消并手动重新摆车，停稳后再锁向。提示的换向角度只供参考，程序不会自动转向。

![隔离 RViz 预览，示例限速 2.4 m/s](rviz-formation.png)

## 5　低速实跑与测评提速

**[先用导航自动测制动性能](brake.md)**。标定用单点直线，每次单独授权。运行 `./real brake-report` 查看各方向实速、停距和参考值。标定模式与四标模式分开启动。

关闭预览窗口，清场并确认电控接管有效。在隔离场地先做低速联调。下列命令会启用实车速度出口。

```bash
./real nav exam_01 --lite --formation=0.25 --drive
```

重新完成第 4 节的定位、锁向、六点选取和预览。确认面板显示 **实车** 且路线正确，再点 **发送目标**。面板显示已通过数量和从接单定位帧到确认停稳的用时。**按 Esc 或点停止并解锁可取消。** 异常时优先用硬件急停或遥控接管。退出后用 `./real report` 查看最近一次摘要。

提高速度时，先测量当前地面、载荷和电量下能稳定达到的制动减速度。限速范围为 (0, 3] m/s，制动参数为正值且不超过 4 m/s²。省略制动参数时沿用 vehicle.yaml 的 braking，默认 0.40 m/s²。速度越高，预检所需的制动空间越大。每次改参数先预览，再用同样参数加 `--drive` 重启。

```bash
# 仿真成绩对应的路线预览，不启用实车速度输出
./real nav exam_01 --lite --formation=3.0 --trial-braking=4.0
```

**3.0 和 4.0 仅为仿真取值。** 实车按实测能力逐级提高限速。若制动距离过长，降低限速，勿虚增制动参数。预览通过也不能证明实车可以按该速度安全停下。

每次重新开终端，从 Git 克隆安装的车载机可直接执行以下命令回到预览。

```bash
cd ~/rm27-formation/hardware
./real nav exam_01 --lite --formation=0.25
```

## 6　现场排查

| 现象 | 处理 |
|---|---|
| 等待雷达和 IMU | 查网卡、雷达供电、驱动是否重复、ROS 域以及 `/livox/lidar`、`/livox/imu` 是否持续发布 |
| 看到普通导航面板 | 检查是否带了 `--formation=数值`，关闭旧窗口并从本分支 hardware 目录重启 |
| 地图拒绝加载 | 核对地图名、完整目录和外参。外参变化后换新名称重新建图 |
| 视野不足或路线被拒绝 | 查六点顺序、标志半径、朝向、弯道地面覆盖及实际回波，保留视野保护 |
| 发送后没有平移 | 先取消任务，核对实车模式、授权、锁向及速度订阅者，查看 `./real report` |


## 路线与视野

- 依次绕过四标，比较三组外弧半径。用短过渡段降低直线往返时朝盲区的横向分量。按曲率、沿切线的制动空间和加减速能力计算时间表，选预计耗时最短且净空合格的候选。跟踪使用速度前馈、扫描延迟补偿、位置和误差变化率反馈。
- 预检比较整条路径的切线与当前实测可见方向，允许背向场地的扇区存在盲区。此模式把原来 0.9 m 处的 ±20° 检查改为 0.9 m 处 ±10° 的中心带和 3 m 处 ±7.5° 的远处带，后者半宽约 0.39 m。使用近三帧最多 0.22 s 内实际回波，短射线只用到返回点。测评模式提高 Point-LIO 点云保留密度。远处带不代表每条射线都能看到 3 m，近处两侧仍可能漏检低物体。
- 小幅偏差可将目标速度投影到相邻有回波的方向，最大修正 15°。方向不满足要求或实测速度、指令对应的制动净空不足时中止。保留原有时效、定位、偏航、轨迹偏差、车体净空、近场冲突、授权和停稳保护。每个标志物都要在外弧顶点附近确认通过。抵达后撤销速度授权，滑出终点范围不向盲区自动回调。
- 视野判定只用于限制行驶。没有验证动态避障或实车高速安全性。不得以本次成绩推定未知障碍、人员或其他车辆出现时能及时停车。

## Gazebo 验证

![实际仿真轨迹和速度。红箭头为车头，黑箭头为行进方向](formation.png)

按图中两列横距 6 m、相邻四标纵距 1 m 布置。假定起终点各与相邻一排相差 0.5 m，标志物 13 cm 见方、高 46 cm，规划输入外接半径 10 cm。生成与场地一致的合成先验地图。测评使用 Gazebo 物理车、倾斜雷达和 IMU，转换成实车输入格式，由真实 Point-LIO 可执行程序生成帧，实车工作站从全图搜索位置。测试程序模拟 RViz 心跳、锁向和六点操作，工作站和输出节点在同一测试执行器里运行，使用仿真时钟，输出只接入隔离的 Gazebo。真值只用于离线评分。独立 RViz 预览另测。

两轮均使用实车驱动 RPY [0°, 30°, −90°] 和测评 YAML 的 IMU ← LiDAR 平移，限速 3 m/s。车身水平、180° 起步，首次定位帧均在仿真时钟 3.8 s，随后开始平移。两轮均绕过四标，无标志物接触，车心到标志物中心最小距离 0.730 m。未测试额外障碍物。

前两列时间从第一条非零指令算起，终点范围为 4.5 cm。离线停稳要求持续留在范围内且速度低于 0.05 m/s，记录至少再覆盖 0.45 s。面板用时包含接单和停稳确认。

| 记录 | 首次进入终点 | 稳定停车 | 面板用时 | 最终误差 |
|---|---:|---:|---:|---:|
| pairedA | 18.872 s | 19.232 s | 20.20 s | 2.80 cm |
| pairedB | 18.862 s | 19.182 s | 20.20 s | 2.72 cm |

脚本的 30 选项从实车 JSON 读取完整安装角，−30 选项保留原版 Gazebo 车体的正 Y、横滚 −30°、IMU 与雷达同点配置。更换外参后重新建图。

在完整仓库构建 V2 仿真与 hardware 后，在仓库根目录执行下列命令。实车独立包不含 Gazebo。

```bash
HEADING=180 TOP=3 evaluation/formation/run trial 30
python3 evaluation/formation/score.py .work/formation/trial/trial.npz
python3 evaluation/formation/chart.py .work/formation/trial/trial.npz trial.png
```
