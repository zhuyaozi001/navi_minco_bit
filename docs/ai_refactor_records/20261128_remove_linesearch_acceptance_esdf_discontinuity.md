# 撤销失败线搜索接受与 ESDF 不连续根因验证记录

## User Intent

先撤销 `LBFGSERR_MAXIMUMLINESEARCH` 的有限结果接受分支，观察 B 洞结果，再排查 `-1009` 的具体原因。要求使用 TODO 跟踪、良好版本管理和真实数据，不把 action 成功单独视为过洞。

## Scope

- 正式修改仅限 `src/navigation/minco_planner/src/traj_opt/minco_optimizer.cpp` 的返回码接受条件。
- 临时记录 Armijo/Wolfe 条件、中心差分方向导数，并实验静态 EDT 双线性插值。
- 不改变 `safe_dist`、`collision_dist`、优化权重、ROG 分类、最终安全校验、地图或车模。
- 临时探针和插值在实验结束后恢复；默认 `vehicle_clearance_enable=false`。

## Modifier Changes

正式保留：

```cpp
if (ret >= 0 || ret == lbfgs::LBFGSERR_MAXIMUMITERATION) {
```

移除了 `ret == LBFGSERR_MAXIMUMLINESEARCH && std::isfinite(minCostFunctional)` 的成功式解码。现在 `-1009` 返回 `INFINITY`，由 `ReplanLocal()` 按 `OPTIMIZER_FAILED` 处理，不再把未接受的试验点解码成轨迹。

修改前快照：`/home/gwood/navigation_versions/20261128_remove_linesearch_acceptance_before`。

## Experimental Results

### 1. 撤销分支后的 B 洞

数据：`/home/gwood/vehicle_clearance_20261128/remove_linesearch_acceptance/run1/right_b_goal`。

- 首次冷启动仍为 `ret=-1009`，但 `cost=inf`，不再生成该失败试验轨迹。
- 最终轨迹碰撞校验失败为 **0**，而接受分支版本同类实验曾出现 41 次，证明未接受试验点不再进入候选校验。
- action 仍 TIMEOUT，GT 最近距 B `3.3406 m`，没有接近目标。
- 后续存在正常优化和安全 candidate，但出现不符合任务方向的轨迹及恢复运动；不能把后续全局路线/控制问题归因于撤销分支本身。

结论：止血生效，B 洞导航未修复。

### 2. 线搜索具体失败条件

数据：`/home/gwood/vehicle_clearance_20261128/linesearch_mechanism/run1/right_b_goal`。

前 20 次 `-1009` 均为 Wolfe 曲率条件不满足：

- 12 次 Armijo 与曲率均不满足；
- 8 次 Armijo 满足，仅曲率不满足。

因此 `-1009` 不是目标值 NaN/Inf，而是 64 次试验内未找到满足 Wolfe 条件的步长。

### 3. 方向导数和静态 EDT 不连续

数据：`/home/gwood/vehicle_clearance_20261128/linesearch_gradient/run1/right_b_goal`。

- 同一试验点重复评价的差异为 0，排除这些探针期间目标值自发变化。
- 多数失败点的中心差分方向导数与解析方向导数出现百万级差异，表明微小位移下目标函数存在跳变，不能按普通光滑函数处理。

源码对应问题：`FrameAwareRogQuery::staticDistance()` 直接返回当前静态栅格的常数 EDT，却返回由邻格计算的梯度。静态栅格跨越时距离值不连续，且梯度被归一化，不满足实际距离函数的导数关系。该静态距离又与连续 ROG 查询取 `min` 后进入 MINCO 软惩罚。

### 4. 双线性插值受控对照

临时将静态 EDT 改为保留栅格中心语义的双线性插值，并使用未归一化的插值梯度。

数据：`/home/gwood/vehicle_clearance_20261128/static_esdf_interpolation/run1/right_b_goal`。

- 首次优化由撤销版的 `-1009` 变为正常 `ret=1`，支持静态 EDT 不连续是首次失败的重要数值根因。
- 前两次失败探针的数值方向导数与解析值基本一致，进一步支持梯度/距离一致性改善。
- 后续仍有 8 次 `-1009` 和 33 次最终校验失败，说明并非全部问题都已解决。
- action 虽为 SUCCEEDED，但 GT 最终及最近距 B 均为 `1.7021 m`，最大定位误差 `1.8651 m`，严格验收 FAIL。

插值实验已恢复，未作为正式修复保留。`query()` 中静态非自由格直接赋值 `distance=-1` 仍是代码中明确存在的离散跳变；后续应把连续软优化场与离散硬占据/最终校验分接口处理，而不是简单平滑或删除安全障碍。

## Root Cause

`-1009` 是多个因素叠加，但本轮已确定一条具体代码因果链：

```text
静态 EDT 栅格常数距离 + 不匹配梯度
→ 跨栅格时目标函数跳变，解析方向导数不能描述实际代价
→ Wolfe 线搜索 64 次仍找不到可接受步长
→ 返回 -1009
```

此前另一层错误是接受 `-1009` 并解码最后的试验点；该接受分支现已撤销。地图 snapshot 变化只解释部分样本，不是主要统一解释。

## Auditor Review

- `lbfgs.cpp`、`map_query_adapters.cpp`、`nav2_sim.yaml` 已与实验前快照逐字恢复。
- 临时 Armijo/Wolfe 日志和中心差分探针均已删除。
- 正式源码仅保留 `-1009` 接受分支撤销。
- 最终构建命令：

```bash
source /opt/ros/humble/setup.bash && colcon build --symlink-install \
  --executor sequential --parallel-workers 1 \
  --packages-select minco_planner --cmake-args -DCMAKE_BUILD_TYPE=Release
```

- 构建通过。
- 未执行 Git 暂存、提交、回退或其他写操作。

## Final Result

撤销失败线搜索接受 PASS；首次 `-1009` 的静态 EDT 不连续根因验证 PASS。B 洞整体导航和全部线搜索失败仍 NEEDS_FIX。下一步应设计连续软优化距离场与独立硬安全查询，并单独处理全局路线振荡和 MINCO 段间可行性。
