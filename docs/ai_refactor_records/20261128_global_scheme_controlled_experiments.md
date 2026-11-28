# 全局路线稳定方案受控实验记录

## User Intent

不只做架构推演，实际运行并比较动态 ROG 全局、静态 PGM+EDT 全局、动态阻断连续 N 次确认三种方案。评价单帧假墙、真实新增障碍、定位、计算耗时和工程代价。GT 只评估、不回灌；以北理代码为基准；保留新车型与双雷达适配；禁止 Git 写操作。

## Scope

- B 洞固定出生点 `(11,14)`、目标 `(14.2218,14.8793)`，25 秒动作超时。
- 2027/2025 开阔地固定目标回归。
- 2027 开阔地发目标时注入 `0.6×0.6×1.0 m` 箱体，4 秒后移动；箱体不在先验 PGM 中。
- 记录 action、GT/LIO、ROG 分类/ESDF、SMAC guide、执行轨迹和 MINCO 性能 CSV。
- 数据根目录：`/home/gwood/bit_scheme_compare_20261128`。

## Out of Scope

- 未修改 Point-LIO、MPC、车模、PGM、碰撞门限和 ROG 分类阈值。
- 未把 action 成功单独视为物理到点；B 的严格到点门限为 0.35 m。
- 未复现其他队伍的绝对净空、法向量或全局 PCD 做差方案。

## Explorer Findings

此前根因记录 `20261128_global_route_oscillation_rootcause.md` 已证明：ROG 瞬时硬阻断被 SMAC 全局搜索直接放大成拓扑切换，MINCO 跟随 guide。

现有 `Nav2CostmapQuery` 对自由格只返回一个分辨率，不能直接用作静态 EDT。性能监控还存在配置覆盖：`MincoPlanner.performance.enable=true` 会被 `MincoPlanner.rog_map.performance.enable=false` 覆盖；实验轮显式同时打开，ROG 详细 CSV 仍关闭。

首个移动障碍采集请求缺少 `<sdf version="1.6">` 外层，Gazebo 虽返回 true，日志却明确报 SDF 读取失败；该轮 `dynamic_obstacle` 无效。修正后 `dynamic_obstacle_valid` 的探针 ESDF 从约 2.44 m 降至 0.05 m，才作为有效场景。

## Modifier Changes

- `Nav2CostmapQuery` 增加默认关闭的真实静态 EDT 模式；原默认查询行为不变。
- SMAC 增加默认关闭的 `smac_2d.use_static_esdf`，只替换全局 ESDF；局部 MINCO 和安全检查仍用实时 ROG+静态 EDT。
- SMAC 增加默认 1 的 `smac_2d.dynamic_block_confirmations`；N=3 时仅全局动态硬阻断需连续三次，局部安全检查不延时。
- 增加启动时全局 ESDF 来源、确认次数和性能监控实际生效值日志。
- 实验采集器支持参数化 Gazebo 箱体创建和延时移动；README 同步说明有效性判据。
- 修改前快照：
  - `/home/gwood/navigation_versions/20261128_static_global_before`
  - `/home/gwood/navigation_versions/20261128_route_confirmation_before`
- 未执行任何 Git 写操作。

## Experimental Results

### 1. 动态全局基线

有效 B 轮 `dynamic_baseline_run2`、`dynamic_perf_run3`、`dynamic_perf_run4` 均超时。run4 在 18.355 秒后进入持续左侧大绕行，最终 GT 距目标约 0.870 m，最大定位误差 38.349 m。性能有效轮 run4 的全局搜索中位耗时 3.553 ms、均值 7.857 ms；失败搜索构成与后续方案不同，不能把总重规划均值直接解释为整体 CPU 降幅。

2027、2025 开阔地 action 均成功；2025 GT 距目标 0.273 m。2027 GT 距目标 0.362 m，且最大定位误差 0.442 m，不能当作全指标严格通过。

有效移动障碍轮中，SMAC 先在上下两条绕行间变化，随后持续绕行；action 成功但 GT 距目标 0.941 m、最大定位误差 1.420 m，故只用于障碍响应比较，不算完整验收通过。

### 2. 静态全局

`static_perf_run1/2/3` 均未观察到动态基线的左侧大绕行，初始 guide 与动态轮相同，后续主要删除已走过前缀。run1/2 action 成功，但 GT 距 B 分别为 0.517/0.435 m，均超过 0.35 m 严格门限；run3 超时。因此只能判定全局拓扑稳定改善，不能判定 B 导航通过。

run3 全局搜索中位耗时 0.671 ms、均值 0.870 ms。静态模式新增一份持久 float EDT，约 0.72 MiB，另有一次性 EDT 构建开销；局部原有静态 EDT 不在每帧重建。

同一新增障碍下，静态 guide 始终穿过箱体。局部最初检测到轨迹碰撞，随后 `/opt_path` 持续过期，35 秒动作超时，车辆停在距目标约 3.49 m 处。证明“局部保留实时 ROG”并不能替代持续动态阻挡所需的全局换路。该场景全局搜索中位耗时 0.541 ms，但性能改善不能抵消功能退化。

静态 2027 开阔地三次启动均卡在生命周期服务等待，属于无效环境轮；2025 静态轮未因此执行，不据此评价开阔地规划。

### 3. 连续三次动态阻断确认

`confirm3_b_run1` 超时。左侧大绕行从动态基线的持续状态缩短到约 12.505–13.114 s 的短暂区间，但没有消除。该轮 A 探针有 5 个 `SOLID_VERTICAL_WALL` 样本，足以越过三次确认。其全局搜索中位耗时 2.341 ms。`confirm3_b_run2` 未出现左侧绕行，但也超时，且最大定位误差达到 25.675 m。两轮都不能判为 B 导航通过。

`confirm3_obstacle` 能最终全局绕开箱体，没有退化为静态方案的持续穿障 guide；action 成功，最大定位误差 0.189 m，GT 距目标 0.3508 m，仍比 0.35 m 严格门限大约 0.8 mm。全局搜索中位耗时 3.934 ms。确认机制额外维护 `583×324` 个 `uint32_t` 状态，约 0.72 MiB；局部安全校验没有等待三次。

`confirm3_open2027/2025` action 均成功，全局搜索中位耗时分别为 0.855/0.972 ms，未出现搜索功能退化；GT 距目标分别为 0.577/0.363 m，仍均超过 0.35 m 严格门限，不能宣称全指标无回归。

这些结果说明计数能过滤部分短促闪烁并保留真实动态换路，但不能修复持续语义误判，也不能单独解决局部轨迹和定位问题。

## Auditor Review

### Checks performed

- [x] 动态/静态/确认模式启动日志核对实际生效来源和参数
- [x] action 与 GT 分开判定，记录假到达和严格到点失败
- [x] SMAC guide 与 GT/执行轨迹分开分析
- [x] 动态障碍 SDF 和实体错误核对，无效轮剔除
- [x] MINCO 性能 CSV 实际生效值核对
- [x] `minco_planner` 构建；第一次静态构建缺头文件、第一次确认构建 ROS int64 类型错误均已修正，最终构建通过
- [x] `git diff --check` 通过
- [x] 最终默认恢复 `use_static_esdf=false`、`dynamic_block_confirmations=1`，MINCO/ROG 性能采集关闭
- [x] 最终 `minco_planner` 构建通过
- [x] 合同测试 `32 passed / 11 failed`；初次为 `31/12`，本次新增的静态净距源码表达式失败已修复，剩余 11 项为既有地图、CRLF、GICP 等合同偏差
- [x] 关键数据汇总：`/home/gwood/bit_scheme_compare_20261128/key_results.json`

### Issues found

- 静态全局有明确新增障碍功能退化，不能直接启用为最终方案。
- 三次确认能保留真实动态换路并减少部分瞬时换路，但两个 B 轮均失败，不能标为修复。
- 所有方案都有后续局部轨迹或定位失败，路线稳定不能替代完整导航验收。
- 下一步应先改 ROG 对门楣的绝对净空/持续语义，再做路线稳定；Point-LIO 大幅漂移必须独立保留为验收阻断项。全局 PCD 做差仍不宜在定位波动未控制前作为第一步。

### Final result

NEEDS_FIX。受控实验完成，默认行为已恢复；没有把任何实验方案标为最终修复。
