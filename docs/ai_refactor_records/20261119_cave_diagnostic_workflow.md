# 洞穴运行时分类与规划失败自动实验记录

日期：2026-11-19  
范围：数据采集工作流与证据分析；未修改导航算法、ROG 分类阈值或地图。  
结果：工作流和数据采集 PASS；洞穴导航仍为 NEEDS_FIX。

## User Intent

用高效、参数化、全自动的工作流完成“提出问题→设计实验→运行→采集→分析”，用数据回答洞穴为什么被系统拒绝，不再依赖截图和手工翻日志。必要时允许设计专门验证场地。

## Experiment question

洞穴在运行时究竟被分类成墙，还是分类已放行但被 ESDF 净距、定位、路径搜索或 MINCO 校验拒绝？

## Workflow implementation

新增：

- `tools/nav_acceptance/cave_experiment.yaml`
  - 保存实验问题、对立判据、阈值、出生点、探针和目标。
  - 场景：`right_ab`（A 目标）、`right_b_goal`（B 目标对照）、`c_side`。
- `tools/nav_acceptance/cave_experiment.py`
  - 自动静止观察、发送目标、采样、汇总并生成报告。
  - 采集 `/rog_map/layer_type`、`layer_confidence`、`layer_value`、`layer_height_delta`、`field`、GT、LIO、TF、`/opt_path` 和 `/cmd_vel_mpc`。
  - costmap 有数据时记录，缺失时显式标记，不阻断 ROG 主实验。
  - 真值只用于评判，不回灌导航。
- `tools/nav_acceptance/run_cave_experiment.sh`
  - 自动清理、按场景出生、就绪检查、采集、分析和清理。
  - 场景使用独立 DDS 域；启动或采集失败自动清理重试，最多 3 次。
- `tools/nav_acceptance/README.md`
  - 增加用法与输出说明。
- `src/simulation/sentry_simulation/launch/simulation.launch.py`
  - 新增可选 `spawn_x/y/z/yaw` 覆盖，默认空值时完全使用原 `worlds.yaml` 出生点。
  - 用于在洞口附近已选平地进行静止对照，避免长距离行驶先引入漂移。

无需 C++ 构建；使用现有 ROG 可视化话题。Python AST、YAML、shell 语法和 ROS Python 导入检查通过。

## Data validity and environment handling

- ROG 可视化 publisher 为 best-effort，采集器已使用 matching sensor-data QoS。
- 采集节点显式启用 `use_sim_time`，保证 field/stamp 年龄使用相同时间域。
- 曾遇到 DDS 域污染、SHM 端口锁、map 未送达和 ROG 帧积压；无效运行不用于分类结论。
- 正式数据采用独立有效运行：
  - A：`/tmp/cave_experiment_20261119_141827/right_ab`
  - B：`/tmp/cave_experiment_b_20261119/right_b_goal`
  - C：`/tmp/cave_experiment_c_20261119/c_side`
- 每组包含 `samples.csv`、`summary.json`、`report.md` 和 `sim_attempt1.log`。

## Results

### A：静止分类不是墙，持续失败来自 ESDF 净距

A 静止/目标实验共 71 个有效探针样本：

- 分类：FREE 32、PASSABLE 39、OCCUPIED 0。
- H：0~0.25 m；FREE 样本 H=0，PASSABLE 时最高 0.25 m。
- ESDF：min 0.050、median 0.112、max 0.212 m，全部低于 `collision_dist=0.30`。
- 定位锚定误差：min 0.006、median 0.085、max 0.199 m；无 odom timeout、无进程死亡。
- SMAC 目标格反复报告：
  - `costmap_cost=60`，PGM 不是致命拒绝；
  - `esdf_status=OK`；
  - `esdf_dist=0.081/0.124 < 0.300`；
  - 目标拒绝日志 505 次。
- GT 始终未动，最终距 A 1.973 m。

结论：**这次 A 不是被分类成墙，而是分类放行后仍因侧壁净距不足被拒绝。** A 光源/探针位置同时被用作导航终点，但该点本身不满足 0.30 m 车辆中心净空，不能把它直接当作合格终点或证明整条洞不可通。

### B 目标对照：action 成功是真值未到达的假成功

B 对照共 108 行场景样本：

- A 探针：FREE 34、PASSABLE 18、OCCUPIED 2；ESDF min -0.050、median 0.154、max 1.897 m。
- B 探针：UNKNOWN 15、FREE 36、越界/无类型 3；ESDF min 0.071、median 0.696、max 2.777 m。
- 出现 34 次 open set exhausted、9 次目标不可通行、37 次 MINCO 轨迹校验失败。
- 部分 open set exhausted 的起终点 ESDF 均大于 0.30，说明拒绝发生在中间路径，而不只终点。
- action 最终 `SUCCEEDED`，但 GT 最终距 B 2.876 m，最小也为 2.626 m。
- 估计—真值锚定误差最大 3.086 m。

结论：**B 的 action 成功不是物理通过证据。** 该运行同时说明“端点合格仍可能中间无路”和“定位失真可造成假到达”。

### C：分类波动、净距和 MINCO 校验共同存在

C 共 69 个探针样本：

- UNKNOWN 30、PASSABLE 30、FREE 8、OCCUPIED 1。
- H：0~0.35 m。
- ESDF：min 0.100、median 0.300、max 0.364 m；26 个 FREE/PASSABLE 样本低于 0.30 m。
- SMAC 目标格实测 `esdf_dist=0.215~0.277 < 0.300`，costmap cost=36，不是 PGM 致命拒绝。
- MINCO `Trajectory validation failed` 28 次。
- GT 最小距 C 0.293 m，但最终距 C 1.430 m，不能判物理到点。

结论：C 不是持续被分类成墙，但存在明显分类波动、临界/不足净距和后续轨迹校验失败。

## Final diagnosis

现有数据否定了“洞穴一直被 ROG 固定分类成实体墙”这一单一解释。更准确的故障结构是：

1. **洞口边缘探针/目标点的 ESDF 净距不足**是当前最直接的 SMAC 拒绝原因。
2. **分类会随观测和运动波动**，个别 OCCUPIED 存在，但不是静止 A 的主因。
3. **中间通道连通和 MINCO 校验是第二层阻塞**，只移动目标点不够。
4. **定位失真会制造 action 假成功**，任何后续修复必须以 GT 到点验收。

## Modification boundary for the next fix

- 不再以“把洞从 OCCUPIED 改成 PASSABLE”为唯一修复目标。
- 将点光源标记与真正的导航目标分离；目标应选在满足实际车包络净空的洞心/出口，而不是默认使用光源边缘。
- 用几何 tunnel mask 定义连续、可通行且满足实际包络的中心线，并贯通 SMAC 与 MINCO；不得重开真实墙体。
- 不把 `collision_dist` 降到物理包络以下来制造通过；需要朝向感知包络和连续通道检查。
- 在定位失真未受控前，不用 action 结果评价过洞修复。
- 本轮没有实施上述算法修复，没有构建，没有 Git 写操作。
