# nav_acceptance —— 无图像导航验收

只用数值证据判断"是否真的到达"，**不需要 RViz、截图或人工观察**。

## 硬不变量：真值只做裁判

> 真值可以"用来看结果"，**不可以"用来帮系统"**。

| 允许 | 禁止 |
|---|---|
| 订阅真值、统计、打印、写 CSV、产出 VERDICT | 把真值发布回导航链路 |
| 用真值判断"是否真的到达" | 用真值修正定位、TF、costmap 或控制量 |
| 用真值决定"是否继续下一阶段测试" | 用真值生成或修正导航目标点 |

实现层面已保证：

- 本节点**只有 1 个订阅**（`--gt-topic`）、**0 个自建发布者**；
- `BasicNavigator` 内部虽会创建 `initial_pose_pub`，但本工具**从不调用 `setInitialPose()`**；
- 目标坐标来自 `--goals` 命令行常量，**不派生自真值**；
- 启动时打印 `[eval-only] ...` 一行，便于在日志中审计用途边界。

唯一涉及真值的"决策"是阶段门控（A 不过就不发 B）——它只决定**是否继续测试**，
终止实验而不改变导航输入，因此不构成"用真值帮助导航"。

**注意前提**：验收必须使用与正式运行相同的定位配置。若用 `use_icp:=false`
把 `map→camera_init` 直接设为出生点真值，则起点误差被人为清零，评测会偏乐观。

## 设计原则

> 只有 Gazebo 真值是独立参考；Nav2/LIO 的位姿一律按"不可信"处理。

"action 返回 SUCCEEDED" 只证明**规划器以为**自己到了。雷达/LIO 漂移会让这个判断
与物理事实脱钩。因此判定必须在三个时刻同时成立：

| 时刻 | 检查 | 失败原因码 |
|---|---|---|
| 起点 | 估计与真值一致（否则整轮无效） | `anchor_offset` |
| 过程 | 路程比 ≈ 1、航向一致、原地不漂、无跳变 | `path_scale` / `heading_drift` / `stationary_drift` / `loc_jumps` |
| 终点 | 动作成功 + 真值到点 + 估计误差小 | `action_*` / `distance` / `false_arrival` / `loc_err_end` |

其中 **`false_arrival`** 专门对付"雷达漂了却以为到达"：
估计到点距离 ≤ tol 而真值到点距离 > tol。

真值本身也可能崩坏（实测出现过 `z = -139611 m` 仍在"正常"规划），
所以真值要先过健康门限（`|z|` 与 xy 包络），不健康时**禁止**判成功。

## 前置条件（本机必须处理，否则节点起不来）

1. `LD_LIBRARY_PATH` 里的 `/opt/MVS*`（海康 SDK）自带旧 `libusb-1.0`，缺
   `libusb_set_option`，会让 `libpcl_io` 与 `libminco_planner.so` 加载失败。
2. `python3` 不能指向 miniconda 3.13，否则 `rclpy` 的 C 扩展导入失败。
3. 仿真需以 `world:=rmuc_2027` 直接调 launch（`simlation.bash` 白名单不含 2027）。

## 用法

单点验收（A 点）：

```bash
python3 tools/nav_acceptance/check_nav_acceptance.py \
  --goals "A:12.9679,14.1371" \
  --tol 0.35 --timeout 120 \
  --log /tmp/bit_ab_diag2_20261118.log \
  --out /tmp/acc_A
```

A→B 分阶段（默认 A 不通过就不发 B）：

```bash
python3 tools/nav_acceptance/check_nav_acceptance.py \
  --goals "A:12.9679,14.1371; B:14.2218,14.8793" \
  --tol 0.35 --timeout 150 \
  --gt-bounds 0,29.15,0,16.2 --gt-z-max 5.0 \
  --max-err-end 0.30 --max-scale-dev 0.10 --max-heading-deg 10 \
  --log /tmp/nav_sim.log --out /tmp/acc_AB
```

收紧到"不允许任何规划拒绝"（研究模式）：

```bash
... --max-rejections 0
```

## 输出

```
PREFLIGHT: gt=(22.005,6.061) est=(22.010,6.058) anchor_err=0.006m
STAGE A: action=SUCCEEDED gt_dist=0.212 est_dist=0.104 min_gt_dist=0.180 elapsed=48.3s
          drift: err_start=0.006 err_end=0.108 err_max=0.221 err_rms=0.095
                 path_gt=14.21 path_est=14.35 scale=1.010 heading_deg=1.3
                 jumps=0 stationary_drift=0.024 est_invalid=0
          rejections: smac_fail=0 pgm=0 esdf=0 esdf_qfail=0 tf_reject=0 other=0 tf_warn=12
          -> PASS
VERDICT=PASS stages=1 out=/tmp/acc_A
```

退出码：`0` = 全部 PASS，`1` = 有阶段 FAIL，`2` = 环境/参数错误。
每个阶段另存 `<label>_gt.csv`（时间戳 + 真值 xyz），便于事后复核。

## 判据与阈值

| 参数 | 默认 | 含义 |
|---|---|---|
| `--tol` | 0.35 | 真值到点距离门限 [m] |
| `--max-err-start` | 0.30 | 起点锚定误差上限，超过直接 FAIL（整轮无效） |
| `--max-err-end` | 0.30 | 终点 估计-真值 误差上限 |
| `--max-scale-dev` | 0.10 | `|1 − path_est/path_gt|` 上限（仅 path_gt ≥ 2 m 时判定） |
| `--max-heading-deg` | 10 | 逐段航向差均值上限 |
| `--max-stationary-drift` | 0.30 | 真值静止时估计累计位移上限 |
| `--max-jumps` | 0 | 允许的单步误差突变（> `--max-jump`）次数 |
| `--max-est-invalid-ratio` | 0.30 | 估计位姿不可用样本占比上限 |
| `--max-rejections` | −1 | PGM+ESDF 拒绝次数上限；−1 = 只统计 |

## 已验证的检测能力（构造数据 + 真实日志）

| 场景 | 结论 |
|---|---|
| 真实日志 `esdf_dist=0.215 collision_dist=0.300` | 分类为 `esdf` 拒绝 ✅ |
| `costmap_cost=254` | 分类为 `pgm` 拒绝 ✅ |
| `esdf_status=TF_FAILED` | 分类为 `tf_rejected` ✅ |
| 端点正确但路程 3.6 倍 | `path_scale(3.60)` ✅ |
| 估计到点、真值差 3 m | `false_arrival(est_d=0.00,gt_d=3.00)` ✅ |
| 真值 z = −139611 | `gt_unhealthy:z_out_of_range` ✅ |
| 真值静止、估计漂 0.95 m | 拦截 ✅ |
| 正常到达（误差 3 cm） | PASS ✅ |

## 局限（已知未覆盖）

- **物理碰撞一致性**：不检查"规划认为无碰撞、物理却撞墙"，需结合 SMAC/MINCO 校验结论。
- **洞穴语义**：不做 PGM/ROG 洞分类一致性判断。
- **拒绝原因依赖日志文本**：若日志格式变更需同步 `classify_log_chunk()`；
  更稳健的替代是让 planner 发布低频诊断 topic（属改动运行逻辑，需单独立项）。
- **真值来自 Gazebo**：真值崩坏时不判成功，但无法区分"物理崩坏"与"模型飞出场地"。

## 洞穴分类自动实验

实验问题、场景、出生点、探针和判据集中在 `cave_experiment.yaml`。运行全部场景：

```bash
bash tools/nav_acceptance/run_cave_experiment.sh --scenario all
```

只运行右侧 AB：

```bash
bash tools/nav_acceptance/run_cave_experiment.sh \
  --scenario right_ab --out-root /tmp/cave_ab
```

每组自动执行：清理环境、按场景出生、就绪检查、静止观察、发送目标、采集并分析、清理。输出包括：

- `samples.csv`：逐时刻、逐探针的 ROG 分类/分类原因/垂直占据率/置信度/柱高差/ESDF、全局 cost、GT/估计位姿和控制状态。中心探针保存 `ground_z/ceiling_z/vertical_clearance` 和车身带 `body_occupied/free/unknown`。六类 ROG 消息时间戳一致时，`rog_synchronized=1`，并保存最近占据格的位置、分类、柱高、占据率、地面/顶面净空、车身带和地面连续性字段；不同步时不保存障碍源，避免跨帧拼接。
- `paths.csv`：`candidate` 为可视化定时器发布、可能被拒绝的 MINCO 候选，`guide` 为已接受轨迹对应的 SMAC/A* 引导路径，`accepted` 为实际发布到 `/opt_path` 且 `command_flag=NORMAL_COMMAND` 的 MPC 轨迹；三者分别记录，避免把 rejected candidate 当成实际执行轨迹。`seed_guide`、`sparse` 和 `candidate_attempt` 进一步记录同一次局部重规划的原始局部引导、稀疏控制点和每次优化候选；它们共享 `stamp`，`attempt` 区分优化轮次，日志中的 `replan_stamp` 给出每轮 L-BFGS 返回码及首个不安全点。这些调试路径只有实验订阅时才生成。
- `route_cells.csv`：guide/candidate/seed_guide/sparse 中 ESDF 低于碰撞门限、ROG OCCUPIED 或全局致命代价的点，附地面/顶面/车身带统计及最近动态障碍源。ROG 内部 mask=0 表示障碍，但发布的 OccupancyGrid 中障碍值为 100、自由值为 0；采集器按共同 `rog_stamp` 快照分析。
- `route_path_summary.csv`：每条 guide/candidate/seed_guide/sparse 的同步状态、实际评估点数、最低 ESDF、硬格数和首个硬格；`NO_SNAPSHOT`、`NO_TF`、`NO_MAP_DATA` 与真正评估后无硬格的 `OK` 明确区分，避免把未采样误判为安全。
- `summary.json`：分类计数、`OCCUPIED` 判因及其 H/占据率/ESDF 统计、路径点数、动作状态和日志计数。
- `report.md`：自动判读报告。
- `sim.log`：同轮完整启动与规划日志。

`EXPERIMENT_COMPLETE` 只表示采集流程完成，不表示导航或物理过洞通过。真值只用于评判；工具不会把 GT 回灌定位、costmap 或控制。

### 随机样本生成

`random_sampling.yaml` 定义右侧上下两个出生区域、左侧出生区域和中央目标区域。生成器直接读取当前 PGM、Nav2 膨胀半径及车体 footprint，不单独维护一套地图或车形参数：

```bash
/usr/bin/python3 tools/nav_acceptance/generate_random_samples.py \
  --output /tmp/random_nav/samples.yaml
```

默认生成 120 个场景，每组 40 个。可用 `--seed` 改随机种子、`--count` 改每组数量；相同配置和种子生成完全相同的 YAML 与 manifest。已有输出不会被覆盖，除非显式传入 `--force`。

每个出生点和目标点同时满足：

- PGM 中是自由格，不是 UNKNOWN；
- 到最近静态障碍格的净距严格大于当前全局 `inflation_radius`；
- 出生点与目标点在“净距不小于 footprint 外接圆半径”的栅格中属于同一四连通分量。

因此“可到达”指当前静态 PGM 内存在满足车体外接圆净距的四连通 Witness 路径，不是对 ROG、定位、MINCO、控制器或 Gazebo 实际任务成功的预先保证。端点避开整个膨胀区，但中间 Witness 路径允许进入非致命膨胀区，否则窄洞会在采样阶段被错误排除。

输出 `samples.yaml` 与现有场景读取接口兼容，`samples.manifest.json` 另外保存地图和参数哈希、采样区域、端点净距、连通分量及随机种子。单轮可这样运行：

```bash
bash tools/nav_acceptance/run_cave_experiment.sh \
  --spec /tmp/random_nav/samples.yaml \
  --scenario right_upper_to_center_0001 \
  --out-root /tmp/random_nav/run_0001
```

### 洞口穿越判定

`hole_crossing.py` 只使用 Gazebo 真值轨迹判断车辆是否穿过 A/B/C，不读取 Point-LIO 轨迹代替物理运动，也不把 action SUCCEEDED 或接近洞口作为穿越证据。

每个洞用一条有方向的二维门线表示。以 `normal_xy` 为正方向，完整穿越必须按顺序满足：

1. 从入口侧穿过 `-confirm_distance` 确认面；
2. 穿过洞口中心门线；
3. 从出口侧穿过 `+confirm_distance` 确认面；
4. 三个交点到门线中心的横向距离都不超过 `half_length`。

`cave_experiment.yaml` 的 `hole_gates` 集中定义 A/B/C。A/B 正方向取 A→B，C 正方向取该标记点指向中央区域；反向穿越独立计数。`half_length` 是判据允许的门线半长，`confirm_distance` 是排除“只到洞口附近”的前后确认距离，二者都不是车体碰撞半径，也不会修改地图或导航行为。

- `hole_crossing.max_time_gap`：允许连接相邻 GT 样本的最大时间间隔，默认 1.0 s；更大间隔不桥接。
- `hole_crossing.max_abs_z`：GT 高度健康门限，默认 2.0 m；异常点前后不拼接成穿越。
- `entries`：穿过入口确认面的次数，不等同于任务尝试数。
- `crossings`：完成入口—门线—出口序列的次数。
- `aborted_entries`：进入确认面后退回或未按有效门线完成穿越的次数。

采集器新增以下输出：

- `gt_trajectory.csv`：原始 GT 位置序列；
- `hole_crossings.csv`：每次完整穿越的方向、入口/门线/出口时间和交点；
- `hole_crossing_summary.json`：每洞正反向计数、首次穿越、退回及门线外穿越统计；
- `summary.json`、`report.md`：嵌入同一判定结果。

可对历史 `samples.csv` 或新生成的 `gt_trajectory.csv` 独立复查：

```bash
/usr/bin/python3 tools/nav_acceptance/hole_crossing.py \
  --spec tools/nav_acceptance/cave_experiment.yaml \
  --trajectory /path/to/gt_trajectory.csv \
  --out /tmp/hole_crossing_review
```

构造轨迹回归：

```bash
/usr/bin/python3 tools/nav_acceptance/hole_crossing_checks.py -v
```

### 批量控制与汇总

随机场景包含 `intended_hole` 和 `sample_group`。当前实验任务分配为右上→A、右下→B、左侧→C；它只表示该轮要评价的目标洞，实际选择其他洞时单独记为路线选择偏离。

`batch_experiment.py` 串行调用现有 `run_cave_experiment.sh`，每个场景都启动全新的无界面 Gazebo、Point-LIO 和 Nav2。每次调用只对应一个场景，因此固定复用同一个 ROS Domain，不会随 120 个场景无界递增。

先运行小批次：

```bash
/usr/bin/python3 tools/nav_acceptance/batch_experiment.py \
  --spec /tmp/random_nav_batch/samples.yaml \
  --out-root /tmp/nav_batch \
  --max-runs 6
```

断点续跑：

```bash
/usr/bin/python3 tools/nav_acceptance/batch_experiment.py \
  --spec /tmp/random_nav_batch/samples.yaml \
  --out-root /tmp/nav_batch \
  --resume
```

控制器行为：

- 单轮启动器内部最多进行 3 次环境启动/采集重试；导航 TIMEOUT、搜索失败、轨迹拒绝、定位漂移和未穿洞不重试。
- `VALID_PASS`、`VALID_FAIL` 和 `INFRA_INVALID` 都是已完成样本，恢复时跳过，不能通过续跑刷成功。
- 每轮使用独立进程组和外层看门狗，默认总上限 600 s；超时时终止整个进程组。
- 每轮启动前及运行中检查磁盘和可用内存，默认下限分别为 1024 MiB、512 MiB。
- 连续 3 轮环境无效时暂停批次；导航失败不会触发批次暂停。
- 每轮结束先清理 Gazebo、Nav2、生命周期节点、静态 TF 和 DDS 共享内存，再回收 launch，防止失败启动的同名残留节点污染下一轮。
- `batch_state.json` 原子记录每轮状态；恢复时要求 spec、runner 和 ROS Domain 与批次 manifest 一致。
- `--scenario` 可重复指定单轮，`--max-runs` 限制本次新执行数量；子集运行不会把整个批次标为 COMPLETE。

每轮 `scenarios/<name>/run_result.json` 保存 action、GZ 到点距离、末端速度、定位指标、目标洞进入/穿越、路线选择、失败原因及环境状态。批量输出：

- `runs.csv`：每轮一行；
- `summary.json`：按目标洞和采样组统计；
- `report.md`：任务通过率、Wilson 95% 区间、入口后条件通过率、路线偏离和失败分布。

可独立重新汇总：

```bash
/usr/bin/python3 tools/nav_acceptance/summarize_batch.py --root /tmp/nav_batch
```

当前 `VALID_PASS` 的几何口径是 **action SUCCEEDED + GZ 最终到点 + 目标洞完整穿越**。物理碰撞仍为 `NOT_EVALUATED`，`clean_pass` 和严格任务通过保持空值；末端是否停稳单独统计，不混入几何通过率。

模拟进程与恢复回归：

```bash
/usr/bin/python3 tools/nav_acceptance/batch_experiment_checks.py -v
```

### 定位受控实验

`localization_experiment.yaml` 定义 2027/2025 静止、开阔地和 C 洞的 GICP off/initial/continuous 对照。场景可设置：

- `use_icp`：是否启用 GICP 全局链；
- `gicp_continuous`：初始定位后是否继续增量校正；
- `vertical_dynamic_acceleration_limit`：仿真 IMU 世界系竖直动态加速度限幅，默认 0 保持原行为。

```bash
bash tools/nav_acceptance/run_cave_experiment.sh \
  --spec tools/nav_acceptance/localization_experiment.yaml \
  --scenario 2027_open_continuous --domain 90 \
  --out-root /tmp/localization_experiment
```

除常规样本外，采集器记录 GT/估计 yaw、z、速度、雷达点数/时间戳年龄、原始与滤波 IMU 世界系动态加速度。GICP 每次对齐写入场景目录的 `gicp_results_attemptN.csv`。

TF Listener 和 `/aft_mapped_to_init` 现在运行在独立轻量节点及后台 `SingleThreadedExecutor` 中，主采集循环只处理导航 action、点云、ROG 和路径。估计位姿按 LIO 消息时间戳查询，最多等待对应 TF 100ms；未提高 TF 队列深度，也未改为 BEST_EFFORT。

`est_stamp`、`lio_stamp`、`tf_lio_skew_ms`、`localization_valid` 和 `localization_invalid_reason` 用于时效审计。`max_tf_lio_skew_ms` 默认 500ms；任一样本超时或位姿不可用时，整轮 summary/report 标为 `INVALID`，`anchor_error` 置空，分析器也将估计路程、定位/yaw 误差、假运动和估计到点指标置空，只保留 GT、传感器和失败原因。

```bash
/usr/bin/python3 tools/nav_acceptance/analyze_localization_experiment.py \
  --root /tmp/localization_experiment
```

生成 `analysis.json/csv`，汇总静止漂移、运动路程比、yaw 误差、假运动、传感器时间戳和 GICP 接受情况。

### 新增移动障碍对照

场景可配置 `gazebo_obstacle`，在发送导航目标后向 Gazebo 注入一个先验 PGM 中不存在的箱体：

```yaml
gazebo_obstacle:
  name: eval_dynamic_box
  world: default
  xyz: [20.25, 5.0, 0.5]
  size: [0.6, 0.6, 1.0]
  move_to: [19.75, 4.6, 0.5]  # 可选；省略则保持静止
  move_delay_sec: 4.0
```

`summary.json` 的 `events` 记录创建和移动请求。Gazebo 服务返回成功本身不足以证明障碍有效，还必须核对 `sim.log` 无 SDF/实体错误，并确认探针 ESDF、分类或轨迹发生相应变化。箱体仅改变仿真环境，不向导航回灌 GT。

### 路线稳定与 MINCO 快照回归

`route_stability_experiment.yaml` 集中定义 B 洞、路外到路中移动箱体以及 2025/2027 开阔地。示例：

```bash
bash tools/nav_acceptance/run_cave_experiment.sh \
  --spec tools/nav_acceptance/route_stability_experiment.yaml \
  --scenario right_b_goal --out-root /tmp/route_stability_b

bash tools/nav_acceptance/run_cave_experiment.sh \
  --spec tools/nav_acceptance/route_stability_experiment.yaml \
  --scenario 2027_obstacle --out-root /tmp/route_stability_obstacle
```

移动箱体先位于路线外，再移动到原直行路线中央，用于验证全局路线保持没有吞掉真实动态障碍响应。判读时分别检查 candidate/guide 的绕行、GT 最终距离与末端速度；动态绕行存在不代表任务通过。

### 有序多点 benchmark（2027 场地）

固定诊断路线初版可用 `--manifest tools/nav_acceptance/fixed_diagnostic_routes.json` 传给同一个批次入口，包含开阔地有/无箱体配对和 B 洞接近案例。箱体按首段接受后的仿真时间执行一次瞬移，服务请求结果写入 `obstacle_events`；不代表已验证感知响应或连续运动。路线覆盖与物理可行性待验证，洞口穿越及连续碰撞尚未判定。批次签名包含三个先验地图文件的内容哈希，旧签名的批次需用新 ID。完整需求和状态见[benchmark 需求与进度](../../docs/ai_refactor_records/20261207_benchmark需求与进度.md)。

从已确认的中央和右侧候选网格随机有序抽取 2～6 个不同点，每条路线均包含两个区域；第 1 点出生，其余点逐个作为目标。同一个种子和相同候选文件可复现路线：

```bash
/usr/bin/python3 tools/nav_acceptance/waypoint_benchmark.py generate \
  --seed 20261207 --runs 10 --points 6 \
  --output /home/gwood/codex_artifacts/module_repair/random_route_candidates/waypoint_benchmark_20261207

bash tools/nav_acceptance/run_waypoint_batch.sh \
  --manifest /home/gwood/codex_artifacts/module_repair/random_route_candidates/waypoint_benchmark_20261207/routes.json \
  --batch-id waypoint20261207
```

批次逐轮启动仿真并依次执行目标；每段必须导航返回成功且仿真真值距目标不超过 6 cm，车辆横滚或俯仰达到 45° 则记为失败；失败后停止当前轮，记录失败阶段。结果保存在 `~/codex_artifacts/module_repair/random_route_candidates/waypoint_batches/<batch-id>/batch.json`，各轮目录记录每段状态、距离、真值轨迹、配置哈希、日志及 rosbag。相同参数重运行会跳过已完成的轮次；中断的部分目录需先检查。默认每段墙钟超时 120 秒；`--timeout` 可以调整。脚本串行运行，单轮内存低于 1.5 GiB 持续 10 秒时中止。

采用上一轮的仿真雷达、定位和导航、理想底盘及运动生成的 IMU，启动点提示来自所选出生点；真值仅用于评估结果。出生高度由场景静态网格射线测量，并做出生车身静态碰撞筛查。候选网格基于二维地图与静态连通性，不能保证任意点的三维可行性；结果不包含连续碰撞检测。出生区域与中心区域均可作为首点。切换先验用 `--prior` 指定完整先验目录。

### 静态几何接触筛查（实验性）

多点批次可加 `--static-contact-audit`，在每轮结束后对记录的仿真真值轨迹以约 10 Hz 查询固定场景网格，按该轮模型的 SDF 碰撞形状筛查，并保存 `waypoints/static_contact_audit.json`。本结果与导航到点状态分开记录，不自动修改既有通过判据。`suspected_contact` 表示采样点有可疑接触，需进一步验证；`no_sampled_contact` 只表示采样点未检出。轮子支撑接触按法向排除，网格数值深度绝对值超过 0.17 mm 才记录。

该方法不是连续碰撞检测或仿真接触力，采样间仍可能漏检；不覆盖动态障碍。当前仿真 SDF 未启用车体主体碰撞体，只包含轮子和雷达，不能据此认定整车包络无碰撞。审计失败或没有轨迹时结果为未评估。

另有实验性 Gazebo 接触消息审计 `--gazebo-contact-audit`，须配合在车辆 SDF 中为各轮及雷达碰撞体启用接触传感器、在世界中启用 Contact 系统，并通过 ROS 桥接记录 `/benchmark/contact/*` 的 runner。当前试验运行器及模型在 `/home/gwood/codex_artifacts/module_repair/contact_probe_20261210/` 与 `random_route_candidates/run_waypoints_contact_probe_20261210.py`。判定 `contact_observed` 需要雷达接触或法向显示非支撑的轮接触；无消息、轮接触缺法向时为 `undetermined`，不是无碰撞。受控箱体接触仅用于检验传感器，不计入导航通过率。

### 七区域固定点路线

`seven_region_points.json` 保存用户指定的 31 个原始截图坐标及七组分区。每轮在每组各随机选一个点，按区域 1→7 连线：区域 1 的点作为出生点，后六个为路径点；相同种子可复现。13、17 号点沿用此前固定路线的原始坐标，不使用未确认的移动建议。原始点并未在本次重新完成膨胀层、三维可出生和整条路线的安全检查。

```bash
/usr/bin/python3 tools/nav_acceptance/waypoint_benchmark.py generate-seven \
  --seed 20261211 --runs 10 --output /home/gwood/codex_artifacts/blue_points_20261211/seven_regions_seed20261211

bash tools/nav_acceptance/run_seven_region_batch.sh \
  --manifest /home/gwood/codex_artifacts/blue_points_20261211/seven_regions_seed20261211/routes.json \
  --batch-id seven_regions_seed20261211
```

执行脚本沿用近期 0.40 米体素仿真、直接初始化出生位姿、真值生成的 IMU 与 15 cm 到点容差；逐轮串行，支持按同一配置恢复已完成的批次。分点到达只证明到点；连续碰撞检查需另行配置，启动错误归为无效运行。

### 31 点交互启动

双击桌面的“导航 Benchmark”，或执行 `bash tools/nav_acceptance/launch_navigation_gui.sh`。启动后打开选点窗口、RViz2 和 Gazebo；选择随机抽点或手动点击地图/输入编号，再点“确定并开始运行”。第一个点为出生点；Gazebo 在车生成后自动俯视跟随。界面折线只表示目标顺序，不是实际规划路径。每轮路线及启动日志保存在 `/home/gwood/codex_artifacts/blue_points_20261211/gui_runs/`，仿真数据保存在 `/home/gwood/codex_artifacts/module_repair/random_route_candidates/runs/` 对应编号目录。
