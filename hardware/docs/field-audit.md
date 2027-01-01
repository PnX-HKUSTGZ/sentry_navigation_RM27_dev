# 固定倒头实车接口核对

对照 2026-12-26 保存的实车配置、运行时 URDF、MCU 日志和旧导航源码。以下结论适用于沿用旧车安装结构和坐标约定的车辆。

## 雷达与机构

- 两份运行时描述 tmp/launch_params_ojt0tb8a 和 tmp/launch_params_juw902wf 中，left_mid360 和 imu_link 均直接固定在 gimbal_yaw 下，平移为 [0, −0.126, 0.130] m，旋转为单位阵。gimbal_roll 是同级活动关节。倒头改变 Roll，不改变雷达相对大 Yaw 的变换。新版补回同名逻辑 TF，RViz 以 Roll 零位显示倒头，仅供参考。
- 测评车安装目录的 mid360_user_config.json 使用 RPY [0°, 30°, −90°]，平移为零。驱动对点云和 IMU 同时旋转。按这个顺序旋转包内 MID360 标称位移 [−11, −23.29, 44.12] mm，得到 [−23.29, −12.534, 43.709] mm，与 minco_slalom_exam_params.yaml 的 IMU ← LiDAR 平移在取整精度内一致。Point-LIO 使用单位旋转和该 YAML 的固定位移。不要再把安装角加进 TF。
- 以原 URDF 的 IMU 位置计算，光心相对大 Yaw 为 [−0.02329, −0.13853, 0.17371] m。旧日志使用横滚 +30° 和不同的平移，旧图需重建。启动前用 `./real check` 核对驱动、Point-LIO 与机构三组数值。
- 大 Yaw 和底盘相对零位尚无实测证明。旧 joint_state_publisher 的默认零值只代表配置。MCU 的“到折叠角”也不能证明偏航为 0。默认 locked 仅适用于大 Yaw 相对车体固定在零位。若偏航独立转动或停在非零角，先接真实的 gimbal_yaw_joint 反馈并使用 encoder 配置，确认方向、零位和时间戳。遥控慢转时确认雷达扫角增长。
- 保留 0.43 m 直立净高与全部停车保护。模型显示无法确认机械到位，未依据 CAD 缩减通行余量。

## 底盘接收端

ros_logs 下逐个读取 navigation.yaml，排除 use_sim_time 为真的一份仿真配置。19 份实车配置均以 gimbal_yaw 为参考、输出 cmd_vel、初始自转速度为零。旧 pnx-navigation/fake_vel_transform 的 transformVelocity 和当前 Controller.output 都将地图平移速度按大 Yaw 航向的负角旋转。新版直接输出 /cmd_vel 的 geometry_msgs/msg/Twist，只填写 linear.x 和 linear.y。勿同时启动旧速度转换节点。

autoaim_logs 中匹配 chassis 和“导航”的 757 条模式日志均为“导航未参与”。这些记录无法证明接收端实际使用了哪套协议或速度方向。软件包未包含车端串口桥。

在车载电脑启动电控接收程序，保持自动驱动关闭，在同一 ROS 域运行以下命令。

```bash
./real check --cmd-vel
```

该命令只查询 ROS 图，不发送或订阅速度。它列出节点名和类型，检查有无冲突发布者、订阅是否存在、Twist 类型和 VOLATILE 持久性。请核实列出的节点确实是底盘接收端，录包和监视器也可能订阅。若发现多个订阅者，逐个确认。该检查不验证端到端通信。实车仍须核实坐标方向、m/s 单位、零角速度含义、超时停车、遥控接管和制动。
