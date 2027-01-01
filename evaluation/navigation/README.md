# 新导航仿真与复评

[返回首页](../../README.md) · [模块和约束](../../docs/navigation.md) · [冻结仿真接口](../../simulation/README.md) · [构建环境](../../docs/setup.md)

导航和独立评分器分开运行。正式赛测试、适应性训练都使用传感器模式。以下示例在仓库根目录执行，默认使用 `v2`，每个试验从仿真原定出生区启动。

[接近实车的传感器测试](../../docs/field-trace.md)说明如何在冻结仿真之外叠加逐点扫描、IMU 和编码器误差、传输延迟与断流，如何用同一份原始观测比较去畸变前后，以及如何从训练记录生成独立地图。默认命令不启用这些扰动。

[并行迭代](#并行迭代)使用互相隔离的无界面仿真进程，批次默认使用 CUDA 进行全局定位搜索。[实车日志拟真](../../docs/field-trace.md)需显式传入 `--sensor-profile driver --real-trace 工况`。只传 `--sensor-profile driver` 仍按原配置运行。

## 环境

沿用仿真所需的 Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic 和 Python 3 环境。新代码用 C++20、Eigen3、OpenCV、nanoflann、nlohmann-json、GTest 和 ROS 消息接口。建图与复评用 NumPy、SciPy、OpenCV、PyYAML、psutil。离线网格间隙复核还要有 `pkg-config`、`libfcl-dev`。默认导航构建不需要 NVIDIA 驱动或 CUDA 工具链。

```bash
# 已按 docs/setup.md 构建并校验仿真缓存后
./tools/nav check
./tools/nav build
./tools/nav test
./tools/nav drawing
```

`build` 编译新包并生成先验。只修改 C++ 时用 `compile`，省去点云缓存重建。修改 `terrain.py` 后重建初始地图，修改 `drawing.py` 后重建带误差图纸，修改 `adapt.py` 后重新融合。程序检查输入和生成脚本摘要。仿真缓存与旧导航工作区都无需修改。

## 从一场训练到新一场比赛

```bash
./tools/nav evaluate survey_all --survey --actor patrol_all --map drawing --cad --stops
```

`survey_all` 是含 22 个目标的路线，`patrol_all` 加入动态测试车辆，`--survey` 打开实时地图与关键帧采集。终端会打印独立运行目录和 ROS 域。选刚完成的那一场，将下列 `TRAIN` 替换为该目录。正式测试请保留该目录以及生成的地图版本。在本机 WSLg 下，`run`、`evaluate` 和 `demo` 共用[显卡渲染配置](../../docs/rviz-demo.md#gpu-渲染与-cpu-导航)，默认导航使用 CPU。单场使用 GPU 全局搜索时给 `evaluate` 显式添加 `--cuda`。

```bash
TRAIN=.work/runs/训练批次目录/01
./tools/nav online .work/drawing "$TRAIN/survey/observations.bin" > .work/replayed-grid.json
./tools/nav adapt "$TRAIN"
./tools/nav audit --map .work/updated --output .work/map-audit.json
./tools/nav evaluate field --map updated --actor rematch --cad --stops
./tools/nav evaluate terraces --map updated --cad --views
```

- `online` 依时间顺序重放原始估计位姿与关键帧，输出增删的栅格索引和耗时，便于检查实时算法。在线控制器在对洞和穿越期间会推迟更新，因此两者提交地图变化的时刻可以不同。
- `adapt` 只消费本次 `survey/observations.bin`、来源摘要和对应的先验。通过校验后，在 `.work/learned-*` 写入配准点、地形、稀疏证据和统计，原子更新当前地图链接。未观测区域仍沿用先验。`audit` 才加载高分辨率参考图做独立比较。
- `--cad` 在评分器中另存车身姿态和高频实测关节，单独使用即可做完整复核。训练建图不读取评分器记录。
- `--record` 保存不超过 96 MiB 的传感器文件。初始搜索保存完整曝光，正常跟踪保存配准采样点。下列三项互斥，任选其一会自动启用记录。`--stops` 在动作成功后 0.85 秒内加密，`--views` 在等待可见性时加密，额外预算各为 40 MiB。`--dense` 用于短程感知实验，文件接近 64 MiB 时恢复采样。已达到总上限时停止写入。
- 未指定先验时，普通评测依次检查 `updated`、`adapted`、`drawing`、`coarse`，训练只检查后两者。可直接传 `--map learned-具体版本` 固定已封存的一代，避免 `updated` 指向新的训练结果。`--map map` 显式选择高精度先验对照，分列统计。

| 训练先验 | 偏差来源 | 融合后选择 |
| --- | --- | --- |
| `coarse` | 稀疏、有平滑位置误差的点云和量化地形 | `--map adapted` |
| `drawing` | 在前者上增加栅格错位、漏画的障碍和多画的箱体 | `--map updated` |

图纸由现有场地资产降质合成。它保留了场地整体拓扑，不能证明面对一张全新场地的纸质图也有同样能力。训练任务超过限时或提前结束时，可复核已封存的部分观测，结论中应标注实际完成段数。

## 闭环试验

```bash
./tools/nav evaluate baseline --repeat 2 --map map
./tools/nav evaluate south --map updated --cad
./tools/nav evaluate north --map updated --cad
./tools/nav evaluate inner --map updated --cancel-in-gate --relocalize --cad
./tools/nav evaluate bays --map updated --cancel-in-gap --cad
./tools/nav evaluate obstacle --map updated --actor traffic --cad
./tools/nav evaluate detour --map updated --actor in_lane --cad
./tools/nav evaluate north --map updated --drop imu CROSS 1.35 --cad
./tools/nav evaluate obstacle --map updated --boot-shadow 300 90 --cad
./tools/nav evaluate grade_lip --map updated --hold-seconds 6 --cad
./tools/nav evaluate random --seed 202707 --count 18 --map updated --cad --stops
./tools/nav evaluate random --cross-field --seed 202711 --count 4 --map updated --cad --stops
./tools/nav evaluate field --map updated --shortest --cad
```

[路线表](routes.json)列出附加目标。`baseline` 直接读取[原四段协议](../baseline/protocol.json)。`--shortest` 切换为几何长度目标，仍保留速度和安全约束。`--gate-speed` 用于对照固定的过洞速度。`--axis-fallback` 是原版底盘偏航异常的诊断开关，默认关闭，打开后不计入正面过洞成绩。

| 路线 | 场景 |
| --- | --- |
| `north`、`outer`、`inner`、`south` | 北、南两侧内外洞及往返 |
| `ramp_north`、`ramp_south` | 坡道洞双向重复 |
| `south_shoulder` | 在六洞环线西南侧的狭窄停车点与南坡上端之间往返，检查起步观察、折叠回中和单段时限 |
| `field`、`survey_all`、`survey`、`discrepancy` | 跨场、完整训练、较短训练、图纸误差局部复核 |
| `terraces` | 从西高台经南侧中央高台到东高台，再经北侧中央高台回西侧和起始区域。比较经过的洞、实测累计升降和用时 |
| `grade`、`grade_lip`、`angled_grade`、`grade_entry` | 坡上驻车、坡顶、斜向贴边、不同方向进坡 |
| `grade_toe`、`grade_corner` | 复现连续随机目标中的过洞后斜上坡、改变入射方向并从两侧停上坡沿 |
| `bays`、`deep_bay`、`diagonal_stops`、`oriented_stops` | 竖立斜向通行、贴墙停靠与原路驶离 |
| `angled_bays`、`perimeter` | 前者保留水平车身会越出周界的负例，首次拒绝后按协议停止。后者单独测试向场内移动后的贴墙目标 |
| `side_approach`、`far_side`、`perimeter` | 侧向接近洞口、跨区双洞、周边区域 |
| `random` | 给定种子、目标数和采样地图生成连续坐标与朝向。地图版本变化时用相同的 `--sample-map` 固定目标来源 |
| `random --cross-field` | 第一个目标在东侧，之后西、东交替。保留相同的开阔和近墙抽样比例，不按预测耗时筛选点对。按原单段超时和失败即停规则执行，与普通随机路线分列 |
| `obstacle` | `parked`、`crossing`、`oncoming`、`stop`、`reverse`、`fast`、`weave`、`traffic` |
| `obstacle` 分段速度 | `restart` 中途停车再起步，`reversal` 横穿后折返，`cut_in` 从侧面切入后转向，`junction` 两车异向交汇。分段时间以动作下发为零点，停车时段不下发非零速度 |
| `side_stop` 靠近并驶离 | `adjacent` 邻车停放，`occupied` 原目标被车占据，`pull_out_early`、`pull_out`、`pull_out_mid`、`pull_out_late`、`pull_out_turn`、`pull_out_finish` 分别在首个动作发出后 1.60、2.35、3.20、4.40、5.60、6.80 秒起步横穿。速度和运动持续时间相同。触发遵循预设时间，主车的实际阶段看日志 |
| `survey_all`、`field` 带车 | `patrol_all` 放置两辆短程移动车和一辆停车，`rematch` 改换初始位置，一车横穿、两车停放 |
| `detour` | `queue` 堵入口，`in_lane` 堵洞内，`joining` 从侧面汇入。省略障碍参数可测空场 |

测试车使用独立的 Gazebo 验证车辆和定时速度脚本，导航看不到它们的里程计或控制话题。故障注入只在独立试验中开启，按导航自身阶段截断 `lidar`、`imu`、`joints` 或 `gimbal` 单一输入。`DRIVE` 表示行驶时，`CROSS` 表示过洞时。恢复后继续同一个动作。每场使用独立 ROS 域和 Gazebo 分区。普通试验和不同批次通过 `.work/simulation.lock` 互斥，同一批次内可并行。

## 并行迭代

[复现 V214 固定三场与换种子三场](../../docs/RMUC2027-V214.md#reproduce)需要三张指定的训练地图。测试使用一台主车和五台定时运动的障碍车，验收时查看 `full_verified`。检查 `passed` 能确认合格目标数量，仍需检查车体重叠、驱动链路和过洞净空。


下例在同一张训练图上跑两套独立的 Gazebo、传感器和导航。每套都从原出生区启动。指定 `--review` 时，批次会额外作完整三维、关节和通过性复核，任一场未通过即返回非零状态。日志、耗时与复盘入口见打印的批次目录。

```bash
./tools/nav batch -j 2 --review \
  --case 'ordinary=--sensor-profile driver --sensor-seed 205' \
  --case 'pressure=--sensor-profile stress --sensor-seed 413' \
  -- six_gate --map updated --drive-delay-ms 16 --drive-estimate-ms 15
```

单场和多场都可以并行复核。输出按试验路径排序。批次可用 `--review-jobs` 单独指定复核并发数，空闲进程按姿态分摊三维网格距离计算。每个批次只执行所列场次，默认请求 CUDA。查 `batch.json` 的 `search_backend` 和 `search_fallback` 确认是否启用，`--cpu` 可显式关闭。普通单场仍用 `evaluate ... --cuda` 选择后端。

```bash
./tools/nav report "$RUN1" "$RUN2" --full --review -j 2 --output .work/paired-review
```

## 读结果

在 `report` 后加 `--review` 会在输出目录生成可离线打开的 `review.html`，可选场次和路段，查看目标点、独立评分轨迹、测试车路径与各阶段耗时。只显示摘要和地形文件均匹配的导航先验底图。轨迹已降采样，断档分段显示，极值与结论取自原始评分。加入 `--full` 可同时复核车体净距和机构编码器。不同仿真版本应分别复核，`original` 和 `v2` 的记录不能混用同一组碰撞模型。

```bash
RUN=.work/runs/正式测试目录/01
./tools/nav report "$TRAIN" "$RUN" --output .work/review --full --review
./tools/nav hinge "$RUN" --output .work/hinge.json
./tools/nav clearance "$RUN" --output .work/clearance.json
./tools/nav coverage .work/updated 1600 > .work/coverage.json
./tools/nav coverage .work/updated 8000 --continuous > .work/pairs.json
./tools/nav coverage .work/updated 25 --near-walls > .work/endpoints.json
./tools/nav profiles .work/updated --sample-map .work/updated --sets 64 --output .work/grade-audit
./tools/nav retrack "$RUN" --map updated --gap 15 1.6 --stream lidar
./tools/nav stress "$RUN" --map updated --stream imu --count 7 --output .work/imu-loss.json
```

- `trial.json` 保存版本、摘要、运行参数和分段结果。`runs.csv`、`legs.csv` 分列成功到达、严格停稳、超时、中止和未运行。协议每段最多 25 秒仿真时间、90 秒墙钟时间，动作结束后观察 0.8 秒，最后 0.3 秒至少 10 个采样且峰值速度小于 0.05 m/s，最终距离不超过 0.30 米。另报厘米级误差，不把协议容差当成定位精度。
- 新导航的 `time_*_s` 将每段动作时间拆分成互斥区间。`view` 包括观察和等待视野，`wait` 包括等待重规划、让行与绕行决策，`align`、`fold`、`cross`、`raise` 对应洞口四阶段，`narrow` 包括竖立狭口的定向和穿越，`dock` 包括调头和定向停靠，`settle` 表示到点后等待停稳。首次状态前和消息间隔超过 0.15 秒的区间归入 `unknown`。阶段切换即发状态，阶段内部的原因变化可能滞后约 0.1 秒。分解不含动作后的观察窗口，不参与验收判定。
- `xy_rmse_cm` 沿用旧流程的事后 TF 查询，tf2 可能跨过断流时间插值。`live_xy_rmse_cm` 只计入有真实发布且相邻广播间隔不超过 60 毫秒或时间戳完全重合的样本。结合 `live_rate`、停止延时、制动位移和恢复时间判断断流工况。
- `--relocalize` 在各目标停车后重新请求定位，保留上次可信位置和连续陀螺仪信息。报告核对每次请求对应的目标、参考采样时差、搜索次数以及全程零平移指令。记录缺失、重复、次序错误或有平移时，`relocalization_verified` 为假。另列最长确认时间和最大的平面误差、航向误差，不能用行驶段的平均误差代替。
- `runs.csv` 中的 `wall_watchdog_stops` 是墙钟看门狗触发停车的次数。同一次中断连续发零只计一次。`max_control_gap_ms` 记录活动时控制循环的最大墙钟间隔。超过 400 毫秒时，检查 `nav.log` 中带仿真时间的 `wall watchdog` 警告和同期速度指令。表格采用最后一条已记录的状态，旧日志无字段时留空。两项均不改变验收。
- `passages.csv` 分别记录短横梁和整段双侧矮墙。车身越界时间由独立位置与外形推算，检查收起和抬起的先后、全程锁定、朝向、投影宽度、数据间隔。未确认的样本保持未确认。
- 在同一张表中，`align_to_fold_s` 和 `fold_to_cross_s` 分开统计最后一次连续对准与折叠等待。`fold_initial_estimate_m`、`fold_peak_estimate_m` 是导航端估计的横向绝对偏差。`fold_pretrim_lateral_drift_m` 是独立评分轨迹在洞口横向的最大位移，起点为进入折叠的时刻，终点为首次主动修正，未修正时取开始穿越的时刻。区间长度见 `fold_pretrim_s`。重复穿过同一洞口、阶段记录断开或评分轨迹缺失时会留空相应指标。这些诊断项不改变验收结果。
- `actors.csv` 对每次新观测做一对一匹配，计算定位、速度误差和静止误判。另用投影多边形分离轴检查最小间隔。`./tools/nav tracks <含测试车的运行目录>` 只把时间和检测框送入跟踪器，程序退出后再对照参考轨迹。日志抽样可能漏掉曝光，因此保留采样间隔与原始评分。
- `clearance` 用独立采样的六自由度车身、最近的关节读数和冻结碰撞网格计算间隙。普通车身统计排除接地车轮，洞顶和侧墙复核包含车轮。分开统计缺失样本。正间隙只能说明采样时的模型距离，不能保证采样之间无接触，也不能当作实车剩余公差。
- `--full` 组合协议、通行、机构和碰撞间隙复核。查看 `full_verified`、`hinge.json` 与 `clearance.json`，分别检查仿真是否完整结束、编码器是否在受限区域全程合格、独立采样的几何是否发生干涉。
- `clearance.json` 中的 `requested_perimeter` 对原路线逐点检查，也包括未执行的目标。按指定航向将水平底盘和固定车轮的轮廓投影到四面场地外墙，负值表示轮廓越过墙内表面。正值不能排除与场内结构的干涉。它只用于事后诊断，和含云台及俯仰的实测车身间隙、动作成败分开。
- `coverage` 默认只在最大连通区抽取点对，分别测试时间与距离目标。`--continuous` 使用连续位置和朝向。`--near-walls` 的数字是每个近墙栅格的次数，主连通区的可接纳姿态须可进可出。拒绝和孤立单列，不能用这个通过率表示全场可行驶面积或闭环成功率。规划器输出的时间是估计值。实际耗时看同版本、同地图的闭环对照。
- `profiles` 固定姿态和地图，对比同一规划器启用和关闭坡度附加代价的路线。每组 12 个区域内点对和 4 个跨区点对，输出逐条 `profiles.csv` 和汇总 `profiles.json`。跨地图时保持抽样地图不变。`level_graph` 表示在低坡度栅格与等高通道组成的子图中连通。离线高度来自先验，闭环复盘的高度来自独立评分。
- `coverage` 和 `profiles` 均可在末尾加 `--drive-estimate-ms 15`，使用与该延迟估计对应的陡坡过洞速度曲线。取值为 0 至 40 的整数，默认 0。这个选项只影响规划模型，离线检查不模拟底盘执行。
- 用 `python3 evaluation/navigation/compare_profiles.py 旧版本目录 新版本目录` 比较两次 `profiles` 输出中各自的默认策略。只配对地图、延迟估计、抽样和六个起终姿态分量相同的请求。旧版未记录的延迟按 0 处理。分别统计两版均失败、单边成功、新增和消除的预计超 25 秒路线。预计时长不能替代实测。
- `report --review` 在有连续记录时绘制底盘相对高度。定位到轨迹后点击曲线，或聚焦曲线并按左右键逐点查看。`height_excess_m` 是累计升降量减去净高差的绝对值，4.8 cm 的反向变化才确认一次转折。它也包括无法绕开的起伏。`profiled_legs` 给出有有效记录的段数，断档和未执行段不以零计。
- `paired` 对同一组起终点比较两种目标，仅统计双方都成功且动作检查通过的点对。耗时之差在 25 毫秒以内计为持平。查看 `slower_total_extra_s` 和 `worst` 可定位时间目标反而较慢的情况。连续模式还报告获得或失去全程回转空间的点对数，以及较慢点对中有多少保留了更多回转空间。
- `time_by_passages` 将时间目标的路线按折叠过洞次数和直立穿隙次数分组。每组列出模型耗时中位数、95 分位、最大值和最慢点对的起终姿态。分位数按升序取向上取整的名次。`over_budget` 为模型耗时超过旧版协议单段时限的点对数，供闭环压力测试选点。模型未覆盖所有对正、视野等待和避障时间，规划连通也不保证按时停稳。
- `retrack` 和 `stress` 输入传感器日志。参考轨迹在进程退出后才加载。断流回放保留录制时的运动，不会因新控制器停驶而改变历史轨迹。恢复后平面误差达到 15 厘米或航向误差达到 5 度都标为异常。闭环故障试验另查停驶时间、保持期间的速度命令和联锁状态。缺测期的 TF 历史插值与当时实时可用的里程计必须分开看。

## CUDA 全局搜索与离线复查

```bash
./tools/nav build-cuda
./tools/nav replay "$RUN" --map updated --backend cuda --samples 64 --tilt --side 0
./tools/nav bootstrap "$RUN" --map updated --west southwest home --east east southeast \
    --cuda --unknown-side --output .work/start.json
./tools/nav bootstrap "$RUN" --map updated --all-stops --cuda --output .work/unhinted.json
./tools/nav bootstrap "$RUN" --map updated --route-halves --unknown-side --cuda --output .work/halves.json
```

需要支持 NVPTX 的 Clang 和本机 NVIDIA 驱动。正常构建时已探测支持情况，闭环的 `--cuda` 选项会预热并报告实际后端。`build-cuda` 用于构建独立检索工具。CPU 与 CUDA 使用同一评分和精配准。记录首次加载与热启动耗时。

已有多份原始记录时，可以跳过重新启动世界的等待。下面的 `RUN_A` 等指各次评估打印的试验目录。第一条需要分别带 `--record` 或 `--timed` 采集，第二条要求 `--sensor-profile driver --real-trace normal --relocalize --record` 产生的紧凑记录。

```bash
./tools/nav retrack "$RUN_A" "$RUN_B" --map recorded -j 2 --output .work/continuous.json
./tools/nav retrack "$RESET_A" "$RESET_B" --map recorded --restarts -j 2 --output .work/resets.json
```

多记录、`-j` 或 `--map recorded` 启用批量回放，默认最多并发 3 份，每份都要求实际 CUDA 搜索。程序校验原始记录、地图和估计器摘要，按命令行顺序输出。若当前地图链接已经变更，`recorded` 会拒绝使用不同的图。显式指定另一张训练图可以测试跨图泛化。回放只复现已有观测，不能验证新的避障、制动或云台指令会怎样改变运动。

`replay` 独立处理每帧，不沿用上一帧解。`--side 0` 刻意移除半场先验，检查对称拒绝。`--side -1` 和 `--side 1` 只用于预先指定半场的片段，可用 `--legs` 选取完整路段。`--tilt` 读取观测估计的竖直方向。`--occlude` 可裁去部分视野。要检查开局时原始比力估计竖直方向的过程，可对 `--stops` 留下的独立停车窗口运行 `bootstrap`。上例按 `field` 路线预先指定各目标的半场。切换路线后使用 `--west` 和 `--east` 传对应目标名。

`bootstrap --all-stops` 遍历每个返回 `SUCCEEDED` 的动作，截取完成后最多 0.8 秒且早于下一动作的原始传感器记录。即使后续路段失败也保留已有窗口。此模式始终移除半场先验，不与 `--west`、`--east` 或 `--unknown-side` 联用。场地近似旋转对称，候选难以区分时应拒绝输出。将未锁定、错误锁定、缺少评分样本与成功定位分别统计。短窗口无法评估等待更长时间后能否锁定。

随机路线可使用 `--route-halves`。评测程序按下发前的目标顺序预先指定半场，名称重复也按序号处理。目标的允许误差圆触及中线时不给提示。每次重启只收到半场标志、时间窗和遮挡条件，不能读取目标坐标、停车位置或其他窗口的状态。只统计动作完成的窗口，保留停稳评分不合格的样本。加 `--unknown-side` 可在同一批窗口再移除提示，未获得提示的中线窗口只执行一次。这是离线条件试验，正式开局的半场来自队伍配置。

## 拟真路口和靠停复盘

[本交付的同场数据与复算](../../docs/RMUC2027-V313-release.md#reproduce)不依赖逐周期诊断。以下 `SENTRY_JUNCTION_TRACE` 采集命令仅适用于 V338 及后续带诊断的实验源码，**V313 没有该记录器**。为保留原评测版本，交付目录只带离线分析器，可另读已有的诊断批次。

在仓库根目录运行。使用新的批次目录，保留失败场次。评审完成后，即使部分场次未通过，也可用第二条命令分析。

```bash
SENTRY_JUNCTION_TRACE=1 ./tools/nav batch -j 1 --review --wait-mode steady \
  --output .work/batches/nw-example -- six_gate --map updated \
  --sensor-profile driver --real-trace normal --sensor-seed 2642 \
  --drive-delay-ms 16 --drive-estimate-ms 15 --actor field_traffic --cad --cuda
python3 evaluation/navigation/junction_audit.py .work/batches/nw-example
```

默认关闭诊断。启用时，拟真主车将相关控制周期的决策合并到下一条状态记录，包含所试出口、停车路线、制动与否决原因。诊断不向控制器提供仿真位姿、车流时钟或其他机器人的真值。复测时固定训练地图摘要、输入配置、随机种子和验收协议。`updated` 会随建图结果变化。请将 `field_traffic`、`field_traffic_early`、`field_traffic_late` 分别汇总。后两项分别将四辆远端车的脚本提前、延后 1.65 秒。

脚本只复盘第 4 号洞之后的西北段。各时刻以抬升结束后的第一条状态为零点。车心到达旁车名义路线的时刻 `plane_s` 来自离线观测，仅作对齐。车身此时可能仍在冲突区。

- `first_test_s` 是首次实际检验出口的时刻。`first_open_s` 仅表示有候选通过初筛，控制器找到满意的出口就会停止枚举。没有记录不代表没有安全空档。
- `launches` 分列采用路线、发出正向速度、通过制动检查的正向速度、开始沿出口移动 2 cm，以及通过后续通行检查的时刻。`travel_s` 要求测得速度超过 0.15 m/s，可能包含准备阶段的惯性。相同路线的持续校验单独计数。`trace_gap` 会中止归因。
- `arrival` 中的余量是离本段时限还剩多少秒。首次进入半米、单次进入 5 cm 且速度不超过 0.05 m/s、进入停车确认、返回成功、独立验收该段通过分别记录。单帧低速不能代替停车和交接检查。阶段耗时按状态时间差累加，等待阶段可能发生实际退让。
- `unavailable` 表示缺少相应的决策证据。旧版没有路口记录时仍可核对过线与停车时刻。接触、过洞、输入完整性和整圈结论以原评审为准。

## 对照与清理

`RM27_SIM_VERSION=original ./tools/nav evaluate baseline --repeat 2 --map map` 用于与旧导航原版仿真对照。`v2` 的偏航、速度和碰撞基线不同，性能单列。`./simulation/sim test` 另含仿真器自检所需的真值模式，与以上导航评测互相隔离。

日常只保留小型报告和可复核的代表性传感器文件。不需要录包或开启 GUI。删除试验数据前先检查对应报告和仍在使用的地图来源。不要清理旧工程、`.baseline`、`.sim` 或正在使用的地图版本。
