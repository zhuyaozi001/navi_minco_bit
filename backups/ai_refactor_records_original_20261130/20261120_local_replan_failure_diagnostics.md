# MINCO 局部重规划失败诊断改造记录

日期：2026-11-20  
状态：**NEEDS_FIX（首轮诊断已构建并确认 OPTIMIZER_FAILED；扩展诊断待构建）**

## User Intent

继续定位管状距离场回归中 B/C 车辆原地不动、没有 candidate/guide 的原因。本轮只增加可观测性，不调整 mask、碰撞阈值、优化器或控制器行为。

## Explorer Findings

- B/C 日志反复出现 SMAC 全局搜索输入，没有 SMAC 搜索失败、open exhausted 或 goal not traversable。
- 两场均没有 candidate/guide，且没有 MINCO optimization time 或最终 validation 输出。
- `createPlan()` 仍向 Nav2 返回起点+终点的两点占位 Path；真正的局部轨迹由 FSM 异步生成。
- `ReplanLocal()` 的提前退出包括 seed 无效、恢复触发、优化器非有限结果和最终校验失败。
- 这些提前退出通过 `finish(false, reason)` 记录到详细性能 CSV，但当前 `performance.detailed_csv_enable=false`，所以现场日志没有失败原因。

## Modifier Changes

文件：`src/navigation/minco_planner/src/minco_core/minco_planner.cpp`

在 `ReplanLocal()` 的统一 `finish` 返回点增加：

```text
[MincoPlanner] Local replan failed: reason=<reason>
```

使用 `RCLCPP_WARN_THROTTLE(..., 2000)`，同一日志调用点每 2 秒最多输出一次。没有改变任何返回值、状态转移、轨迹或参数。

扩展诊断在 `OPTIMIZER_FAILED` 时继续输出已有的 `lastReturnCode()`、`lastIterationCount()`、`lastQueryFailureCount()` 和 `lastObjectiveTotal()`，不新增优化器状态，不改变规划行为。

## Auditor Review

- 诊断覆盖 `ReplanLocal()` 的统一失败返回点。
- 日志仅在失败时触发，并做 2 秒节流。
- 未修改地图、mask、ESDF 公式、SMAC、MINCO 权重、碰撞门限或 controller。
- 首轮诊断经用户授权构建，`minco_planner` 20.9s 构建通过；二进制确认包含新日志字符串。

## Runtime result

数据：`/home/gwood/cave_experiment_20261120_local_replan_diagnostics/right_b_goal`。

第一次启动采集器未等到 GT/odom，脚本自动重试；第二轮数据完整并保留两次日志。第二轮从给目标到超时每约 2 秒出现一次：

```text
Local replan failed: reason=OPTIMIZER_FAILED
```

共 13 次。SMAC open exhausted/not traversable、最终 validation、ROG query failed 日志均为 0；candidate/guide 仍为空，车辆未移动。

结论：失败位于 MINCO `optimize()` 返回非有限结果的分支，不是局部 seed 无效或最终轨迹校验。当前仍不知道 L-BFGS 返回码和查询失败计数。代码中任何一次地图查询失败都会让 `costFunctional()` 返回 INFINITY，但它目前只是待验证候选原因，不能提前定论。

## Next verification

扩展诊断尚未构建，因为需要新的明确构建授权。授权后只构建 `minco_planner` 并复测 B，读取 `lbfgs_ret / iterations / query_failures / objective`，再决定是修复地图查询失败关闭策略，还是处理管状场梯度/连续性；本轮不直接放宽安全条件。

## Final result

**NEEDS_FIX**：已确认 OPTIMIZER_FAILED，导航问题尚未修复；扩展诊断尚未构建运行。
