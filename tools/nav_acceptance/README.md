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

- `samples.csv`：逐时刻、逐探针的 ROG 分类/分类原因/垂直占据率/置信度/柱高差/ESDF、全局 cost、GT/估计位姿和控制状态。
- `paths.csv`：`candidate` 为可视化定时器发布、可能被拒绝的 MINCO 候选，`guide` 为已接受轨迹对应的 SMAC/A* 引导路径，`accepted` 为实际发布到 `/opt_path` 且 `command_flag=NORMAL_COMMAND` 的 MPC 轨迹；三者分别记录，避免把 rejected candidate 当成实际执行轨迹。`seed_guide`、`sparse` 和 `candidate_attempt` 进一步记录同一次局部重规划的原始局部引导、稀疏控制点和每次优化候选；它们共享 `stamp`，`attempt` 区分优化轮次，日志中的 `replan_stamp` 给出每轮 L-BFGS 返回码及首个不安全点。这些调试路径只有实验订阅时才生成。
- `route_cells.csv`：guide/candidate/seed_guide/sparse 中 ESDF 低于碰撞门限、ROG OCCUPIED 或全局致命代价的点，附地面/顶面/车身带统计及最近动态障碍源。ROG 内部 mask=0 表示障碍，但发布的 OccupancyGrid 中障碍值为 100、自由值为 0；采集器按共同 `rog_stamp` 快照分析。
- `route_path_summary.csv`：每条 guide/candidate/seed_guide/sparse 的同步状态、实际评估点数、最低 ESDF、硬格数和首个硬格；`NO_SNAPSHOT`、`NO_TF`、`NO_MAP_DATA` 与真正评估后无硬格的 `OK` 明确区分，避免把未采样误判为安全。
- `summary.json`：分类计数、`OCCUPIED` 判因及其 H/占据率/ESDF 统计、路径点数、动作状态和日志计数。
- `report.md`：自动判读报告。
- `sim.log`：同轮完整启动与规划日志。

`EXPERIMENT_COMPLETE` 只表示采集流程完成，不表示导航或物理过洞通过。真值只用于评判；工具不会把 GT 回灌定位、costmap 或控制。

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
