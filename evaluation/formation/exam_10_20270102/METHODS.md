# 数据字段和仿真复算

## 从哪里取数

记录来自 2027-01-02 的 exam_10 场地。用六位字符串 HHMMSS 作为 run，保留前导零。文件名标记采集器启动时刻，发令时刻见 [sessions.json](sessions.json)。025320 没有发令，只作无指令样本。其余 10 份每份有一趟，计入 [summary.csv](summary.csv)。全量保留 66069 条 IMU、3033 条里程计、4403 条状态、1305 条实收速度消息、10 条断发事件和 11 条元数据。

- 原始库是 SQLite，表 `samples(mono_ns, wall_ns, source, stamp_ns, data)`。data 是 JSON。按 `mono_ns, rowid` 排序。mono_ns 为采集进程的单调时钟，wall_ns 为接收时系统时钟。不同进程和设备的时间误差未独立标定。
- `meta` 记录地图名、配置、RC 偏移和话题。采集时工作站运行在预览模式，速度由独立脚本以约 25 Hz 发送，所以 status.drive=false、status.speed=0 也可以有真实运动。用 cmd 读取输入，用 odom 和 status.pose 读取响应。
- `event` 来自 /forward_step/event。start_ns 记录发布循环开始，last_publish_ns 在最后一次发布调用前采样。interrupt 依次为系统时间、单调时间和信号编号。早期记录没有 linear_x 或 command_axis，逐条核对 cmd 后缺省 X 取 0。所有导出相对时间 t_s 均以 Ctrl+C 为零，单位秒，向前为负值。未发零速。断发、底盘收到最后一条速度以及实际开始减速是不同事件。
- `cmd` 来自 /cmd_vel，stamp_ns 为 DDS 源时间。全为原始 Twist，线速度单位 m/s，角速度为 0。sent 为发送循环计数，received 为采集器收到的条数。每趟相差 2 条，首条实收消息的源时间比循环开始晚约 80 ms。没有电控接收回执，无法推断下位机漏收条数。重放实收序列可直接读 cmd.csv；按 start_s 至 last_publish_s 建模为方波时需注明是重建。
- `imu` 和 `odom` 的 stamp_ns 为消息头。imu.csv 逐条保留 /livox/imu 原始加速度和角速度，未另做重力、单位或零偏修正。odom 来自 /aft_mapped_to_init，原库含位置 p、四元数 q (x,y,z,w)、机体系 v 和 w、位姿协方差对角线及坐标系标识。
- `status` 来自 /sentry_real/status。stamp_ns 由接收时间减 age 估算，可能为空。多条状态可共用一帧 scan。status.csv 中 map_x_m、map_y_m 为车心位置，heading_rad、turret_rad 为定位和大 Yaw 航向。保留定位丢失的空值。估算时间不等同于硬件同步时间。所有位姿都依赖当时的安装标定。
- `keyframes` 是两次建图的独立关键帧，与直线测试不共用时间轴。frames.npz 中 times、poses、points、offsets、legacy 原样恢复。帧 i 取 `points[offsets[i]:offsets[i+1]]`。参照 [slam_replay.py](../../../hardware/tools/slam/slam_replay.py) 的 recording 和 legacy 中的 basis、origin 处理局部坐标。检查融合时请使用原始 10 的 frames_sha256。

## 计算口径

[prepare.py](prepare.py) 为可执行定义。根目录下的 series 是从发令前 1 秒起至采集结束的运动序列。未裁剪记录和无指令基线都保存在 raw 中。每个解压后的 SQLite 哈希见 sessions.json，压缩文件哈希见 SHA256SUMS。

1. 对每帧姿态 R，用 `p - R @ imu_xyz` 得车心，用 `R @ (v - cross(w, imu_xyz))` 估计车心速度。水平坐标投影到窗口首帧航向加 π 的固定 RC 前、左轴，并减去发令前位置中位数。forward 和 left 是初始 RC 坐标分量，与原始 /cmd_vel 轴及地图 XY 分开使用。speed_mps 是水平速度模长。yaw_delta_deg 为相对窗口首帧的展开角。
2. start_s 是发令开始相对 Ctrl+C 的时间。first_rx_stamp_s、last_rx_stamp_s 取实收指令的源时间。起点为发令前 0.6 s 的地图位姿中位数，终点为断发后 1.4–2.4 s 中位数。travel_m 取净位移，travel_deg 为 atan2(Δy, Δx)，地图 +X 为 0°，逆时针为正。heading_change_deg 为首尾定位航向差。max_abs_yaw_deg 为从发令到断发后 2.4 s 内，相对里程计窗口首帧的最大绝对角变化。
3. map_vx_mps、map_vy_mps 对发令满 1 秒至断发的有效地图位置按时间做一阶拟合。map_speed_mps 取拟合速度模长，短趟可能仍包含加速。pre_mps 取断发前 0.65 s 里程计速率中位数。peak_mps 取发令至断发后 2.4 s 的峰值。ramp_mps2 取起步后 0.17–0.92 s 速率拟合斜率。t90_s 是从开始发令到首次达到 0.9 × pre_mps 的时间，低速时易受噪声影响。
4. 用里程计位置线性插值，分别从 last_publish_ns 和 Ctrl+C 到停车位置计算净位移，得到 last_to_rest_m、interrupt_to_rest_m。停车位置取断发后 1.4–2.4 s 中位数。settled_s 为断发后第一次连续六帧均在该位置 1 cm 内的首帧时间。effective_mps2 用 pre_mps² / (2 × interrupt_to_rest_m) 估算，距离不超过 2 cm 时留空。它包含链路影响，不能等同于主动制动减速度。
5. max_odom_gap_s 为发令至断发后 2.4 s 的最大里程计帧间隔。nonlocalized 是该时段按接收时钟计的非“已定位”状态条数，025455、030411、030706、031624 非零。对应行保留用于排查。定位状态间断时优先核对原始里程计和 status.csv 的 note，不跨间断估计瞬时速度。

## 建议的仿真对比

先逐趟复现有符号的原始速度序列，按相同起点、初始航向、时间零点和采样口径导出模拟轨迹。独立比较地图位移向量、转向误差、速度上升时间、断发停距及偏航。可用重复趟 025455、030706、032015 检验拟合，不把同一趟拆成训练和验证。仿真需要自行实现指令中断后的响应。未采集车轮转速、下位机实际执行时间或独立的底盘绝对 Yaw；无法据此分离轮子死区、控制器延迟和大 Yaw 相对转动。
