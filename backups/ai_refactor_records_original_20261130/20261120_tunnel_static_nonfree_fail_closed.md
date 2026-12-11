# TunnelAware 静态非自由格硬碰撞修复记录

日期：2026-11-20  
状态：**NEEDS_FIX（accepted 轨迹已无黑格；B/C/开阔地严格验收仍失败）**

## User Intent

修复过洞候选轨迹仍进入 PGM 黑格的问题，保证 SMAC、MINCO 和最终校验对静态障碍语义一致。不得用 action 成功替代真实过洞验收。

## Runtime evidence

有限线搜索候选版本构建 2.85s 通过。B 数据：

`/home/gwood/cave_experiment_20261120_lbfgs_finite_fallback/right_b_goal`

- action SUCCEEDED，但 GT 最终距 B 1.9300m、估计距 0.2202m；末端定位误差 1.7164m、最大 2.1836m，属于假成功。
- candidate=6513、guide=4563，最终 validation 失败 78 次。
- 全部 candidate 中 406 点位于 PGM 黑格，1307 点静态净空低于 0.30m，最大离 mask 中心线 0.5335m。
- 在定位误差尚未超过 0.30m 的早期 candidate 中，仍有 44 个 PGM 黑点，最大离中心线 0.5335m；不能完全归因于后期定位漂移。
- 相比首版约 90% 点不在单格 mask，本轮为 39.67%；中心线贴近程度有所改善，但黑格侵入仍未消除。

分析输出：`path_geometry_analysis.json`。

## Root cause

`TunnelAwareRogQuery::query()` 原先在静态 costmap 非自由时直接返回原始 ROG 结果。若 ROG 对该位置返回正距离，MINCO 和最终 `TrajectorySafetyChecker` 仍可能将其判为安全。

最终校验的 `value()` 也来自 raw ROG，不是静态 costmap。因此“静态非自由格不应用 mask 特判”不等于“静态非自由格硬拒绝”。原启动日志 `static non-free cells remain forbidden` 与该实现不一致。

## Modifier Changes

文件：

- `src/navigation/minco_planner/src/minco_core/components/map_query_adapters.cpp`
- `src/navigation/minco_planner/README.md`

当静态坐标转换成功且 `static_map_->isFree()==false` 时：

```cpp
result.distance = -1.0;
result.gradient = Eigen::Vector3d::Zero();
return result;
```

查询仍保持 ok，由统一碰撞门限明确拒绝。静态坐标转换失败仍保留原 raw 结果，本轮未扩大改动到地图外策略。

## Behavior notes

- 该检查位于 TunnelAware 适配器的公共查询入口，mask 启用时对静态非自由格均生效，不限于中心线附近。
- SMAC、MINCO 和最终轨迹校验现在对静态非自由格均得到硬碰撞语义。
- PGM/mask、ROG 分类、碰撞阈值和 L-BFGS 参数未改。
- 零梯度不提供逃离静态墙的优化方向；其作用是失败关闭，最终是否可优化出合法轨迹需要运行验证。

## Auditor Review

- 用户授权后构建通过：`Finished <<< minco_planner [4.44s]`；日志 `/tmp/minco_planner_static_nonfree_build_20261120.log`。
- `candidate` 是校验前候选，不能要求其黑点为 0。采集器已新增 `accepted`：只记录 `/opt_path` 中 `NORMAL_COMMAND` 的实际发布轨迹，见 `tools/nav_acceptance/cave_experiment.py` 和 README。

## Runtime results

数据：`/home/gwood/cave_experiment_20261120_static_nonfree`；补充 accepted 复测：`/home/gwood/cave_experiment_20261120_static_nonfree_accepted`。

| 场景 | action | GT 最终距目标 | 末端/最大定位误差 | validation | 结论 |
|---|---|---:|---:|---:|---|
| B | TIMEOUT | 2.5759m | 1.0549/2.4230m | 39 | 未过洞 |
| C | SUCCEEDED | 0.4255m | 0.4679/0.5102m | 42 | 假成功 |
| 开阔地 | SUCCEEDED | 0.5213m | 0.3675/0.3675m | 0 | 假成功 |

accepted 专项 B：16 条、1019 点，PGM 黑点=0，最大离 mask 中心线 0.1251m。静态硬拒绝对实际发布轨迹有效；候选仍有黑点属于被拒绝候选，不再误当执行轨迹。

该轮 GT 最终约 (11.786,14.060)，估计 (11.782,13.943)，车仅走到洞口附近后停止。SMAC 从估计格 (11.925,14.125) 开始时 ESDF=0.198m<0.30m，连续 389 次 open exhausted。

## Remaining blocker

`projectStartToFreeCell()` 只保证静态 free，不保证 ESDF 安全；同时最终校验检查 t=0，当前位置低于 collision_dist 时，任何真实起点轨迹都会被拒绝。只改 SMAC 起点投影不足以解决问题。下一步需要联合检查 SMAC 安全起点、局部 start_state 和 RecoverServer 的低净距退出链，不能简单跳过 t=0 校验。

## Final result

**NEEDS_FIX**：静态黑格安全语义已修复并由 accepted 数据验证；过洞、低净距恢复和定位假成功仍未解决。
