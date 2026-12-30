# V214 传感器与实车时序拟真

[导航设计](navigation.md) · [固定批次复现](RMUC2027-V214.md#reproduce) · [评估命令](../evaluation/navigation/README.md)

常规演示沿用冻结仿真的点云快照。需要检查逐点去畸变、底盘指令延迟或传感器间断时，使用独立评估命令。所有工况都保持场地、碰撞模型、出生区和导航输入权限不变。旁车位置和主车真值只进入独立评分。

## 如何选工况

| 场景 | 选项 | 用途 |
| --- | --- | --- |
| 常规仿真 | 不传下列选项 | 日常发点和演示 |
| 驱动输入 | `--sensor-profile driver` | 模拟逐点时间、驱动消息布局和机构运动 |
| 独立压力测试 | `--sensor-profile stress` | 稀疏、高扰动输入，单列结果 |
| V214 五辆旁车 | `--sensor-profile driver --real-trace normal` | 以正常输入评估动态避障，无严重断流 |
| 跟踪期短间隔 | `--sensor-profile driver --real-trace tracking` | 合成来自两次跟踪的短间隔 |
| 双路异常 | `--sensor-profile driver --real-trace blocked` | 近似复现实车阻塞期间的异常时序 |
| 行驶或交接时异常 | `--sensor-profile driver --real-trace moving` 或 `handoff` | 额外压力场景，不用于估计实车故障发生率 |
| 建图时异常 | `--sensor-profile driver --real-trace mapping` | 搭配 `survey_all --survey` |

`--real-trace` 仅供 `evaluate` 及其批处理使用，会启用配套的输入保护和控制逻辑。单传 `driver` 不会启用。严重断流时仍按原超时规则评分。传感器过期后发零速，制动距离受车速和驱动响应影响。恢复导航需要新的观测及定位一致性检查。

## 点云处理

雷达完成一次扫描需要时间。车体自转时，墙面上的点会在一帧中对应不同航向。若全部套用同一时刻的位姿，墙面就会变形。测试中继利用冻结快照近似生成滚动扫描。[输入适配](../src/sentry_navigation/src/cloud_input.cpp)核验时间字段，[车体剔除](../src/sentry_navigation/src/body_echo.cpp)结合关节姿态过滤自身回波，[去畸变](../src/sentry_navigation/src/deskew.cpp)依据每点时间和惯性运动将回波统一到帧末。定位、建图与避障共用处理结果。默认快照没有逐点曝光信息，不人为推测点时。

## 实测与模拟的边界

[诊断摘要](../evaluation/transfer/real_profile.json)来自 12 月 26 日旧车日志，去重后分为 13 场导航和 6 场建图。启动 10 秒后，6 场有完整跟踪状态的导航记录提供了 132 个约一秒窗口。雷达约 10 Hz，IMU 约 200 Hz，首点到接收平均约 103.1 ms，P95 约 104.7 ms，含约 100 ms 扫描时间。比较帧末延迟时不能再加一整个扫描周期。

一次导航的严重间断集中于启动后约 59 至 71 秒，最长 IMU 时间间隔为 956 ms。两个窗口分别只有 2 对和 4 对雷达、IMU 消息。记录当时处于阻塞状态，无法确定因果顺序。[时序生成器](../evaluation/navigation/field_trace.py)按诊断间隔和接收窗口近似复现。由于缺少同步原始波形，仿真的测距噪声、IMU 噪声及插值均含假设。

## 单独验证

在仓库根目录完成构建后，按需选择一条。第二条会把异常时序移到行驶阶段。查看批次报告时同时检查输入实收频率、首点时延、停车响应和定位恢复。

```bash
./tools/nav batch -j 2 --review \\
  --case 'normal=--real-trace normal' --case 'blocked=--real-trace blocked' \\
  -- six_gate --map updated --sensor-profile driver --sensor-seed 205 \\
  --drive-delay-ms 16 --drive-estimate-ms 15

./tools/nav evaluate six_gate --map updated --sensor-profile driver \\
  --real-trace moving --trace-offset-s 14 --sensor-seed 205 \\
  --drive-delay-ms 16 --drive-estimate-ms 15 --cad --cuda
```
