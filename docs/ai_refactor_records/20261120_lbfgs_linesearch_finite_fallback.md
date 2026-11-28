# L-BFGS 最大线搜索有限结果校验放行记录

日期：2026-11-20  
状态：**NEEDS_FIX（构建通过并产生候选；B 为定位假成功，78 次最终校验失败）**

## User Intent

解决 mask 开启后 B/C 每次冷启动均 OPTIMIZER_FAILED、车辆不动的问题。不得将 action 成功或定位漂移后的假到点视为过洞，不删除最终安全校验。

## Controlled experiments

### 连续管状场 mask-on

数据：`/home/gwood/cave_experiment_20261120_tunnel_continuous/right_b_goal`

- 连续边界和梯度修复后，13 次失败仍全部为 `lbfgs_ret=-1009 / MAXIMUMLINESEARCH`。
- `query_failures=0`，objective 有限。
- candidate/guide=0/0，GT 原地不动，最终距 B 3.3406m。
- 结论：边界连续性是实际代码问题，但不是唯一阻塞；不能宣称该修复已解决线搜索。

### 同二进制 mask-off 对照

试验时仅临时移除 `worlds.yaml` 中 rmuc_2027 的 tunnel_mask 引用，结束后立即恢复；未改 PGM/mask，未重新构建。

数据：`/home/gwood/cave_experiment_20261120_tunnel_continuous_mask_off/right_b_goal`

- action SUCCEEDED，candidate=27666、guide=15847，车辆实际移动，GT 路程 5.190m。
- 大多数优化正常完成；仍有 35 次最终 validation 失败及少量其他优化失败。
- 但 GT 最终距 B 1.2584m，估计距 0.2894m，末端定位误差 1.5448m、最大 2.1025m，path_est/path_gt=1.5967。
- 因此这是 mask-off 的“能规划但定位失真”假成功，不是过洞 PASS。
- 对照支持 mask-on 的系统性冷启动 -1009 与洞穴适配路径/查询有关，但同时改变 SMAC 路径和 MINCO 查询，不能声称已隔离到单一函数。

## Modifier Changes

文件：`src/navigation/minco_planner/src/traj_opt/minco_optimizer.cpp`

原实现只接受正常收敛和 `MAXIMUMITERATION`，`MAXIMUMLINESEARCH` 即使当前最佳目标值有限也直接返回 INFINITY。

现仅增加以下分支：

```cpp
ret == LBFGSERR_MAXIMUMLINESEARCH && std::isfinite(minCostFunctional)
```

满足时构造当前最佳轨迹，并继续进入 `ReplanLocal()` 已有的最终校验。非有限目标、其他 L-BFGS 错误仍失败关闭。

## Behavior preserved

- 最终校验仍检查轨迹时长、有限速度/加速度、严重运动学超限、终点误差和全段碰撞。
- 未接受 query failure 导致的 INFINITY。
- 未修改 mask、PGM、safe_dist、collision_dist、L-BFGS 最大线搜索次数或优化权重。
- 该分支不表示优化已收敛，只表示“有限候选可以交给既有硬校验”。

## Auditor Review

- 改动仅限返回状态接受条件；轨迹生成后仍经过原有 `validateTrajectory()`。
- 需要运行确认候选是否真正有限且安全，以及是否只会把 OPTIMIZER_FAILED 转化为 COLLISION。
- 用户授权后构建通过：`Finished <<< minco_planner [2.85s]`；日志 `/tmp/minco_planner_lbfgs_finite_fallback_build_20261120.log`。

## Runtime result

B 已产生 candidate=6513、guide=4563 并实际移动，但最终 validation 失败 78 次。action SUCCEEDED 时 GT 距 B 1.9300m、估计距 0.2202m，定位末端误差 1.7164m，严格验收 FAIL。

早期定位健康 candidate 仍有 44 个 PGM 黑点，追查发现 TunnelAware 静态非自由格原先只是不应用 mask 特判，并未硬拒绝。后续修复见 `20261120_tunnel_static_nonfree_fail_closed.md`。

## Final result

**NEEDS_FIX**：该分支达到了候选可观测目的，但未解决过洞，且制造了可执行的定位假成功场景；不能视为最终验收通过。
