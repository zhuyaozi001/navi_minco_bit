# MINCO 不安全曲线输出与失败线搜索接受根因记录

## User Intent

继续追查 MINCO 为什么会输出不安全平滑曲线，要求定位具体代码和运行原因，而不是停留在“软约束不保证安全”的泛化解释。

## Scope

- 审查 MINCO 的 L-BFGS 返回码接受、轨迹解码、障碍惩罚和 ROG 查询时序。
- 采集失败候选的返回码、最终障碍违反量、查询失败和优化期间快照变化。
- 不实施正式规划行为修复，不调整碰撞阈值、ROG 分类、车模或地图。
- 临时诊断结束后恢复规划器和默认配置。

## Explorer Findings

### 直接代码链路

当前 `MincoOptimizer::optimize()` 在以下情况仍解码输出轨迹：

```cpp
ret >= 0 ||
ret == LBFGSERR_MAXIMUMITERATION ||
(ret == LBFGSERR_MAXIMUMLINESEARCH && std::isfinite(minCostFunctional))
```

其中 `MAXIMUMLINESEARCH` 接受分支是当前工作区相对北理基线新增的；基线只额外接受 `MAXIMUMITERATION`。

`line_search_lewisoverton()` 每次试验都会执行：

```cpp
x = xp + stp * s;
f = cd.proc_evaluate(...);
```

达到 `max_linesearch` 时直接返回 `LBFGSERR_MAXIMUMLINESEARCH`，没有恢复 `xp` 或上一次已被接受的迭代点。因此当前接受逻辑可能把一个**未被 Wolfe 线搜索接受的试验点**当作优化结果解码，而不是收敛解或最后有效解。

`ReplanLocal()` 对 optimize 返回值只检查 `std::isfinite(final_cost)`，随后才进入最终轨迹硬校验。因此“优化器输出候选”不等于“向控制器放行”；最终安全检查仍会拒绝这些候选。

### 障碍惩罚含义

`penalty_log(1)` 保存的是最大位置违反量 `max(safe_dist - esdf_dist)`，不是位置积分代价。soft `safe_dist=0.45 m` 时，Pos=0.15 m 已对应最低 ESDF 约 0.30 m；Pos 更大则明显违反硬门限。惩罚非零说明优化过程并非没有看见障碍。

ROG `QueryAdapter::query()` 每次单独获取最新 `MapSnapshot`，没有固定整轮 L-BFGS 优化的地图版本；地图更新使用独立回调组，因此目标函数可在优化期间变化。但是否为唯一原因必须用快照序列验证。

## Experimental Results

数据目录：`/home/gwood/vehicle_clearance_20261128/minco_acceptance_rootcause`。

### run1_optimizer_state：返回码与最终 Pos

- 41 条最终硬校验拒绝轨迹中：
  - 40 条 `ret=-1009 = LBFGSERR_MAXIMUMLINESEARCH`；
  - 1 条 `ret=1 = LBFGS_STOP`。
- 41 条最终 Pos 全部非零，ROG 查询失败全部为 0。
- 结论：绝大多数不安全候选来自“失败线搜索仍被接受并解码”，不是 ROG 查询失败，也不是优化器没有障碍项。

### run2_snapshot_changes：优化期间地图是否变化

- 31 条拒绝轨迹中，24 条为 `-1009`，7 条为正常 `LBFGS_STOP`。
- 24 条线搜索失败中：
  - 17 次整个优化期间 snapshot 完全不变；
  - 7 次 snapshot 发生变化。
- 结论：地图变化是部分样本的非平稳因素，但不能解释全部失败。固定快照下仍有大量线搜索失败，离散 ESDF 插值/梯度、非凸零余量走廊和软惩罚问题本身仍可能导致 Wolfe 搜索失败。
- 7 次正常停止仍产生不安全候选，说明即使 L-BFGS 正常结束，有限软惩罚也不等价于 `ESDF>0.30 m` 的硬可行保证。

## Root Cause

直接根因分两层：

1. **当前修改引入的确定性错误接受**：`MAXIMUMLINESEARCH` 被当作可解码成功状态，导致未收敛且可能未被接受的试验轨迹进入后续候选校验。这解释了 run1 中 40/41 的主要样本。
2. **原有软约束架构没有硬可行保证**：少数正常停止结果仍带非零位置违反量，所以最终独立硬校验仍是必要的安全门。

不能将问题简单归结为“权重太小”或“ROG 没给障碍”。返回码、Pos 和查询计数均已证明：障碍项存在且非零，主要异常是失败迭代状态被显式接受。

## Recommended Modification Boundary

- 首先移除对 `LBFGSERR_MAXIMUMLINESEARCH` 的成功式解码，恢复北理基线的失败处理；这把不安全 candidate 提前转为 `OPTIMIZER_FAILED`，但不会自动让 B 洞规划成功。
- 随后再处理线搜索失败诱因：固定单次优化的地图/TF 快照、减少 guide 的 0.30 m 零余量情况，并检查离散 ESDF 代价的数值连续性。
- 不应通过接受失败试验点、降低 `collision_dist` 或关闭最终校验来制造“规划成功”。

## Auditor Review

修改前快照：`/home/gwood/navigation_versions/20261128_minco_acceptance_rootcause_before`。

- 临时返回码日志、snapshot 计数和配置开启均已移除。
- `minco_planner.cpp`、`minco_optimizer.cpp/.hpp`、`nav2_sim.yaml` 与诊断前快照逐字一致。
- `vehicle_clearance_enable=false`、`print_optimizer_log=false` 已恢复。
- 最终 `minco_planner` Release 构建通过，只有既有 ROG 头文件警告。
- 未执行 Git 暂存、提交、回退或其他写操作。

## Final Result

不安全候选输出的直接代码根因验证 PASS；失败线搜索接受是当前主要问题。B 洞整体导航仍 NEEDS_FIX，移除错误接受只负责阻止不安全候选，不等于完成过洞。
