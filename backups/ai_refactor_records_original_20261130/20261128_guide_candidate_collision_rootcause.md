# B 洞 guide 与 MINCO candidate 碰撞冲突根因记录

## User Intent

验证规划器结果为什么与 ESDF 硬碰撞校验冲突，必须用同轮运行数据区分全局 guide、稀疏化和 MINCO 曲线，不凭推测修改碰撞阈值或 ROG。

## Scope

- 分析既有 `route_cells.csv`、`paths.csv` 和规划日志。
- 增强实验采集器的路径级同步状态与 ESDF 摘要。
- 必要时增加临时诊断，结束后恢复规划器和默认配置。
- 不修改 SMAC/MINCO 规划逻辑、ROG 分类逻辑、Point-LIO、车模、PGM 或碰撞阈值。

## Explorer Findings

最终碰撞校验在 `trajectory_safety_checker.cpp` 中要求每个轨迹点满足 `ESDF > collision_dist`，当前硬门限为 0.30 m；MINCO 优化器的 `safe_dist=0.45 m` 是软惩罚目标，不保证输出满足硬门限。

既有采集器只保存硬格，未记录一条路径是否真正取得同步快照，因此 `guide` 没有硬格不能直接证明其安全。`/astar_path_vis` 只在轨迹被接受后更新，`/minco_candidate_path_vis` 则以约 15 Hz 重发缓存，二者消息时间戳和消息数量均不能直接当作同一次优化。

## Modifier Changes

保留的实验工具改动：

- `tools/nav_acceptance/cave_experiment.py`
  - 新增 `route_path_summary.csv`。
  - 每条 guide/candidate/seed_guide/sparse 记录 `OK`、`NO_SNAPSHOT`、`NO_TF`、`NO_MAP_DATA`。
  - 记录实际评估点数、最低 ESDF、硬格数和首个硬格，区分“未采集”与“采集后安全”。
- `tools/nav_acceptance/README.md`：同步说明新输出。

临时 C++ 诊断曾覆盖当前 guide 发布及同进程 guide/sparse ESDF 查询；取得最终数据后已逐字恢复。`vehicle_clearance_enable` 最终恢复为 `false`。未保留高频诊断日志或可视化行为变化。

修改前快照：

- `/home/gwood/navigation_versions/20261128_guide_candidate_rootcause_before`
- `/home/gwood/navigation_versions/20261128_current_guide_diagnostics_before`

## Experimental Results

数据目录：`/home/gwood/vehicle_clearance_20261128/guide_candidate_rootcause`。

### run1：已发布 guide 对照

- B 洞仍 TIMEOUT，83 次轨迹校验失败，无全局搜索耗尽。
- 同一 ROG 快照下，已发布 guide 最低 ESDF 分别为 0.35、0.55 m，无硬格；candidate 最低降至 0.158、0.269 m。
- 对应 candidate 硬点距已发布 guide 约 1.02 m。
- 但已发布 guide 不一定等于失败轮次内部 guide，因此只作为线索，不作最终定论。

### run2/run3：可视化时序核查

- run2 出现 125 次 `open set exhausted` 和最大 3.39 m 定位误差，不能用于判定 MINCO 局部曲线。
- candidate 缓存重复发布且 guide 快照覆盖不足，证明仅比较话题时间戳不足以形成同轮结论。

### run4：同一 ReplanLocal 内直接比较

数据：`run4_inprocess_compare/right_b_goal`。

- B 洞仍 TIMEOUT，60 次轨迹校验失败。
- 全局搜索耗尽 0 次，ROG 查询失败 0 次。
- 每次失败后立即查询同一轮 `seed.dense_path` 和 `sparse_path` 的最低 ESDF；60 次 `guide_invalid` 均为 0。
- 按 0.30 m 硬门限及 ±0.0001 m 浮点边界分组：

| 同轮 guide/sparse 状态 | 次数 | 含义 |
|---|---:|---|
| 两者均明确大于 0.3001 m | 26 | 控制点安全，MINCO 多项式曲线仍被硬校验拒绝，低净距由曲线段产生 |
| guide 处于 0.30 m 边界，实际均未严格大于门限 | 26 | guide 没有数值余量，微小离散化或曲线偏移即失败 |
| guide 低于 0.2999 m | 8 | 失败前 guide 本身已不满足硬净距；其中 3 次 sparse 也低于门限 |

60 次中没有“guide 明确安全而 sparse 控制点反而更差”的样本；sparse 最低点明确低于门限仅 3 次。主要问题不是稀疏取点单纯选错，而是：

1. 一部分走廊在 ROG 中恰好只有 0.30 m 净距，guide 零余量运行；
2. MINCO 软优化不能保证路径点之间的多项式曲线继续满足 0.30 m 硬约束；
3. 少数失败前 guide 本身已低于门限，需要继续区分全局搜索后地图更新、路径插值或查询失效放行，不能直接断言 SMAC 搜索时忽略了有效 ESDF。

因此，“全部是全局 guide 选错”与“全部是 MINCO 平滑侵入”都不符合本轮数据。最终校验是在正常拦截不安全候选，不应通过降低 `collision_dist` 或关闭校验解决。

## Auditor Review

- Python `py_compile` 通过。
- 临时 C++ 文件与诊断前快照逐字比较一致；`nav2_sim.yaml` 与实验前快照一致。
- 最终构建命令：

```bash
source /opt/ros/humble/setup.bash && colcon build --symlink-install \
  --executor sequential --parallel-workers 1 \
  --packages-select minco_planner --cmake-args -DCMAKE_BUILD_TYPE=Release
```

- 构建通过；输出为既有 ROG 头文件编译警告。
- 未执行 Git 暂存、提交、回退或其他写操作。

## Final Result

同轮碰撞冲突根因判定 PASS：已定量区分 MINCO 曲线引入、guide 零余量和 guide 本身低净距三类情况。B 洞整体导航仍 NEEDS_FIX。下一步优先处理 guide 的 0.30 m 零余量及 MINCO 段间硬可行性，不再修改 UNKNOWN 语义或放宽最终碰撞校验。


## 动态箱体场景补充与修复边界（2026-11-28）

### 新增数据核对

数据：`/home/gwood/route_stability_20261128/obstacle_off_to_on/2027_obstacle`。

- 箱体于仿真时间 10.197 s 从 `(20.25, 6.5)` 移至 `(20.25, 5.0)` 后，candidate 确实出现绕行响应，不能归因于动态障碍完全未进入规划。
- 49 次 `Trajectory validation failed` 已逐条回溯前置日志，**49/49 均为 `validateTrajectory: collision detected`**；没有速度、加速度或终点误差拒绝。
- 数据中同时存在两类候选：
  1. 绕开箱体但局部样本 ESDF 低于 0.30 m；
  2. 直接穿过箱体中心的候选，例如 12.898 s 附近的 candidate 经过 `(20.274, 4.991)`，距箱体中心约 0.025 m。
- 部分候选从第一个样本起就不满足净距，不能通过接受安全前缀解决；后续定位漂移和 ROG 边界失败属于另一层问题。

### 北理基线对照

北理基线 `8288b752` 已采用相同结构：

- MINCO 在每段 16 个积分样本上使用 `safe_dist` ESDF 软惩罚；L-BFGS 收敛或达到迭代上限只表示软目标求解结束，不表示硬可行。
- 优化后由 `TrajectorySafetyChecker` 按时间/空间分辨率逐点检查 `ESDF > collision_dist`，任一硬点失败即拒绝整条轨迹。
- 北理没有正常主轨迹的安全走廊硬约束，也没有碰撞后的安全前缀 fallback；当前 0.5 栅格空间采样只是提高硬检查覆盖率，不改变软优化不保证硬可行的事实。

### 当前修改边界

拟实现并验证“安全前缀 fallback”：仅当完整候选因碰撞被拒、且首个碰撞点之前存在足够长的安全轨迹时，截取该前缀，并重新执行同一套动力学、终点一致性和碰撞检查，全部通过后才发布。起点碰撞、前缀过短或复检失败仍拒绝。

该方案用于避免“整条候选全部丢弃导致活性丧失”，**不等价于已经实现数学硬约束或完整安全走廊**。不降低 `collision_dist`，不关闭最终校验，不接受穿过障碍的完整 candidate。动态箱体可重复性、定位漂移和 ROG 边界问题必须在仿真回归后另行判读。
