# MINCO 碰撞候选安全前缀 Fallback 改造记录

## User Intent

全力处理“MINCO 已优化出轨迹，但无法通过最终硬碰撞校验”的问题，说明北理原版是否也有该机制；不得降低碰撞门限、关闭最终校验或把危险完整候选强行放行。及时更新本地 Markdown 记录。

## Scope

- 动态箱体 49 次校验失败的真实原因分类。
- 北理基线 `8288b752` 的软优化与硬校验结构对照。
- 为“前段安全、后段碰撞”的候选增加有界安全前缀 fallback。
- 单元测试、动态箱体和开阔地回归。

## Out of Scope

- 不修改 `collision_dist`、ROG 分类、Point-LIO、车模、PGM 或 GICP 配置。
- 不把安全前缀称为完整安全走廊或数学硬约束。
- 不用 GT 回灌导航、定位、TF 或控制器。
- 不在本轮解决全部定位漂移和 ROG 窗口边界问题。

## Explorer Findings

- 动态箱体数据：`/home/gwood/route_stability_20261128/obstacle_off_to_on/2027_obstacle`。
- 49 次失败逐条核对后全部为 `validateTrajectory: collision detected`，没有动力学或终点误差拒绝。
- 北理原版同样在每条多项式的有限积分样本上施加 ESDF 软惩罚，再于优化后逐点执行硬检查；软目标收敛不代表硬可行。
- 数据同时存在绕开箱体但局部净距不足、直接穿过箱体和起点即低净距的候选，不能只用一种 fallback 宣称全部解决。
- 最终硬校验是在履行安全职责，不能通过降低门限或跳过校验制造成功。

## Modifier Changes

### Files changed

- `src/navigation/minco_planner/include/minco_core/components/trajectory_safety_checker.hpp`
- `src/navigation/minco_planner/src/minco_core/components/trajectory_safety_checker.cpp`
- `src/navigation/minco_planner/src/minco_core/minco_planner.cpp`
- `src/navigation/minco_planner/test/test_route_stability_and_snapshot.cpp`
- `docs/ai_refactor_records/20261128_guide_candidate_collision_rootcause.md`
- 本记录。

### Key changes

1. `TrajectorySafetyChecker::findCollisionInterval()` 复用原有硬检查采样规则，返回首个无效样本及其之前最后一个安全样本。
2. 完整 candidate 仅因碰撞失败时，若之前存在至少 0.20 s、0.05 m 的前缀，则截取该前缀。
3. 前缀必须重新通过原有动力学、终点一致性和完整硬碰撞检查后才发布；起点碰撞、前缀过短或复检失败仍拒绝。
4. 增加跨多项式前缀、起点碰撞和空轨迹拒绝测试。

### Behavior preserved

- 完整安全 candidate 的优化、发布和控制路径不变。
- `collision_dist` 和最终硬校验不变；动态障碍与静态非自由语义不变。
- 不安全完整 candidate 不会发布；安全前缀也会再次接受同一套校验。

### Behavior intentionally adjusted

- 原先“后段一个硬点失败导致整条候选全部丢弃”的情况，现在允许发布经复检的安全前缀，由后续重规划继续推进。
- 该 fallback 不保证每个场景都可恢复，也不解决 guide 本身穿障或车辆起点已处于低净距区的问题。

### Implementation audit note

曾短暂怀疑跨段截断工具的末段时长计算有误，但单元测试和源码核对证明 `locatePieceIdx(t0)` 已将 `t0` 转为末段局部时长，原实现正确。该误改已立即撤销，最终 `trajectory.cpp` 无修改；跨段测试作为正确行为回归保留。

## Auditor Review

### Build

执行：

```bash
source /opt/ros/humble/setup.bash && \
colcon build --symlink-install --executor sequential --parallel-workers 1 \
  --packages-select minco_planner \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
```

结果：构建通过；仅有既有 ROG 头文件警告。

### Unit tests

`test_route_stability_and_snapshot` 共 4 个 GTest 全部通过：

- 原 SMAC 路线保持测试；
- 原 ROG 快照固定测试；
- 跨多项式安全前缀复检；
- 起点碰撞无安全前缀及空轨迹拒绝。

### Runtime verification

动态箱体、同进程诊断、开阔地和重复实验见下文。最终结论以文末“最终结论”为准，不在首轮数据阶段宣称修复。


## 动态箱体首轮与同进程诊断补充

### 安全前缀首轮结果

数据：`/home/gwood/safe_prefix_20261128/obstacle_run1/2027_obstacle`。

- 安全前缀实际采用 2 次，但仍有 64 次最终碰撞拒绝，action TIMEOUT。
- 最大估计-GT 误差约 7.51 m，最终 GT 距目标约 5.17 m。
- 因此安全前缀只覆盖少量样本，不能视为动态箱体修复，也不继续靠同类截断补丁调参。

### 同进程诊断

数据：`/home/gwood/safe_prefix_20261128/obstacle_diag/2027_obstacle`。

临时诊断逐次记录同一轮 dense guide、sparse 和 candidate 的硬点，规划行为不变。36 次最终碰撞拒绝显示：

- L-BFGS 返回码全部为 1，即软优化正常收敛，不是求解器错误码被误放行。
- `guide_hard>0`：0/36；`sparse_hard>0`：0/36。
- 18/36 从 candidate 起点即低于 0.30 m 硬净距；另 18/36 为段内低净距。
- 多次段内失败仅低于门限少量，但也有起点 ESDF 约 0.21–0.28 m 的明确失败。

这证明该轮主要不是全局 guide 或稀疏控制点已经穿障，而是 candidate 起点状态与曲线形状产生硬违规。

### 热启动假设复核与撤销

进一步阅读 `prepareHotStart()` 后确认：其位置已经使用当前实际位置，只有速度和加速度来自旧轨迹，因此此前“预测位置导致起点碰撞”的推断不成立，相关热启动回退代码已撤销。

20 秒对照 `/home/gwood/safe_prefix_20261128/obstacle_hotstart_guard` 中，最终碰撞拒绝由 36 次降为 1 次、最大定位误差约 1.52 m，但热启动回退日志触发次数为 0，故该改善只能记为运行间差异，不能归因于热启动修改。

另发现两个需要区分的几何事实：

- dense guide 首点是实际位置向全局路径的投影，不一定等于实际位置；candidate 则从实际位置开始。这可以形成 guide/sparse 首点安全而 candidate 实际起点低净距的情况。
- 北理原有 `projectOutOfObstacle()` 仅处理负 ESDF，且投影目标为 0.05 m，而最终硬门要求大于 0.30 m；若该分支触发，会产生合同矛盾。但既有诊断尚未记录投影前后状态，不能把全部起点失败归因于该分支。

下一步诊断直接记录 candidate 起点与 dense 首点的坐标差、各自 ESDF 及投影分支触发情况，再决定最小修复。安全前缀暂时保留；临时 `CollisionDiag` 在取得数据后恢复，不作为正式高频日志保留。


## 起点几何诊断与安全投影实验

### 起点几何证据

数据：`/home/gwood/safe_prefix_20261128/obstacle_start_geometry/2027_obstacle`。

- 19 次最终拒绝中 17 次为 candidate 起点低净距。
- 这些起点与 dense guide 投影首点相距约 0.23–0.31 m；candidate 实际起点 ESDF 约 0.23–0.30 m，而 guide 首点约 0.525 m。
- `ProjectionDiag` 触发 0 次，排除这些样本由负 ESDF 投影分支直接造成的可能。
- 这证实 dense guide 首点只是路径投影，不等于实际位置；实际位置偏离到路径旁低净距区后，原逻辑仍从非法起点生成 candidate，最终硬门必然拒绝。

针对性实现：仅当 guide 首点明确通过同一硬检查、实际起点未通过且两点距离不超过 0.35 m 时，将**参考轨迹起点**置于安全 guide 首点。它不修改机器人定位或 GT，完整 candidate 仍须重新通过原硬校验；无安全首点或距离过远时保持拒绝。

### 首轮成功但不能归因

数据：`/home/gwood/safe_prefix_20261128/obstacle_start_snap/2027_obstacle`。

- action SUCCEEDED；GT 最终距目标约 0.154 m，最大估计-GT 误差约 0.286 m。
- 全局搜索耗尽 0，最终轨迹拒绝 0，ROG 查询失败 0。
- 但 `StartSnapDiag`、安全前缀和负障碍投影均 0 次触发，因此该轮只是当前构建的一次有利完整样本，不能证明安全投影已经生效。
- 末端 GT 速度约 1.21 m/s；停止闭环按用户此前要求继续搁置，不据此宣称停稳。

需要同构建重复并观察安全投影在失败分支上的真实触发，才能判定针对性修改是否有效。


### 同构建完整重复

数据：`/home/gwood/safe_prefix_20261128/obstacle_start_snap_repeat/2027_obstacle`。

- action TIMEOUT，最终碰撞拒绝 4 次，全局搜索耗尽 0 次，最大估计-GT 误差约 1.74 m。
- 安全前缀采用 1 次；安全起点投影仍 0 次触发，因为该轮没有“实际起点非法且附近 guide 首点安全”的样本。
- 该轮说明最终拒绝次数可以明显下降，但任务可重复性仍未通过，不能把首轮 SUCCEEDED 或拒绝次数下降单独视为修复完成。

继续用同构建 20 秒诊断场景寻找安全起点投影的真实触发样本。


### 安全投影触发边界与 0.60 m 版本

数据：`/home/gwood/safe_prefix_20261128/obstacle_start_snap_trigger1/2027_obstacle`。

- 39 次最终拒绝中，一组近端起点失败的 `start_delta` 约 0.50–0.52 m，guide 首点安全；原 0.35 m 上限因此未覆盖，安全投影仍 0 次触发。
- 后期还出现 1–4.6 m 的起点-guide 偏差和定位无效样本，这些不能通过无限放大投影距离处理。

将近端安全投影上限调整为 0.60 m，仅覆盖上述已测近端类别，超过仍拒绝。20 秒数据：`/home/gwood/safe_prefix_20261128/obstacle_start_snap_060/2027_obstacle`。

- 最终轨迹拒绝 0，全局搜索耗尽 0，最大估计-GT 误差约 0.36 m；安全前缀采用 1 次。
- action 仍在 20 秒超时，安全投影 0 次触发，所以不能把改善归因于安全投影，需完整 40 秒任务数据。

截至本轮，安全前缀有真实触发和完整硬复检证据；安全起点投影只有输入分类与代码路径证据，尚缺真实触发后的效果证据。


## 安全投影真实触发后的完整动态箱体结果

数据：`/home/gwood/safe_prefix_20261128/obstacle_start_snap_060_full/2027_obstacle`。

- 安全起点投影实际触发 1 次：`distance=0.3825 m`，实际起点 ESDF 约 0.2957 m，安全 guide 首点 ESDF 为 0.675 m。
- 安全前缀实际采用 1 次，前缀时长约 0.268 s。
- 最终轨迹拒绝 0 次，全局搜索耗尽 0 次，action SUCCEEDED。
- GT 最终距目标约 0.173 m，最大估计-GT 误差约 0.407 m；末端 GT 速度约 1.15 m/s，停止闭环仍不在本轮验收范围内。

这是两条新增机制均有真实触发、且任务物理到点的首轮完整证据，但单次成功仍不等于可重复稳定。

临时 `CollisionDiag` 和 `ProjectionDiag` 已移除；起点安全投影仅保留 2 秒节流的一次性行为日志。正式构建与 4 个 GTest 再次全部通过。2025/2027 开阔地正在使用清理后的同一构建回归。


## 清理后构建与开阔地回归

- `minco_planner` Release 构建通过；4 个 GTest 全部通过。
- 仿真合同为 **41 passed / 2 failed**，与本轮修改前一致。剩余两项仍是已记录的 GICP hint recovery 实现缺口和 continuous 配置合同，不因本轮修改而隐藏。
- 2025 开阔地：`/home/gwood/safe_prefix_20261128/open_2025_final/2025_open`
  - action SUCCEEDED，GT 最终距目标约 0.277 m，末端 GT 速度约 0.299 m/s，最终拒绝 0，安全投影/前缀均未触发。
- 2027 开阔地：`/home/gwood/safe_prefix_20261128/open_2027_final/2027_open`
  - action SUCCEEDED，最终拒绝 0，安全投影/前缀均未触发；GT 最终距目标约 0.364 m，略高于 0.35 m 门限，末端 GT 速度约 1.34 m/s。
  - 该场景仍属于此前决定搁置的到点距离边缘与停止闭环问题，不记为本次碰撞修复通过项。


## 正式重复剩余失败与 dense guide 降级

数据：`/home/gwood/safe_prefix_20261128/obstacle_final_clean/2027_obstacle`。

- action TIMEOUT，最终碰撞拒绝 9 次，安全起点投影触发 1 次，全局搜索耗尽 0 次；最终 GT 距目标约 3.38 m。
- 这 9 次仍全部属于碰撞拒绝。部分候选软目标代价高达约 10000，说明软优化落入不满足硬约束的局部解；安全前缀并未覆盖全部短前段情况。

新增最后一层故障降级：仅当 MINCO candidate 与安全前缀均不能发布时，按 dense guide 相邻点构造分段线性参考，短时低速跟踪由 MPC 执行。该参考必须重新通过原动力学、终点一致性和完整硬碰撞校验；起点安全或距安全 guide 不超过 0.60 m 才允许使用，否则继续拒绝。

该降级优先保证“安全 guide 不必经过会侵入障碍的平滑曲线”，不把分段参考称为 MINCO 硬约束。方向切换处的速度连续性、实车跟踪舒适性和可重复性仍需单独验收。实验输出：`/home/gwood/safe_prefix_20261128/obstacle_dense_guide/2027_obstacle`。


### dense guide 降级结果与撤销

数据：`/home/gwood/safe_prefix_20261128/obstacle_dense_guide/2027_obstacle`。

- dense guide 降级实际采用 4 次，安全前缀 3 次，安全起点投影 1 次，但仍有 20 次最终拒绝并 TIMEOUT。
- 最终 GT 距目标约 4.28 m，最大估计-GT 误差约 4.10 m，未改善任务活性，且可能加重跟踪与定位问题。
- 该实验不能作为修复，相关代码已全部撤销，不保留在主路径中。

这个负结果说明：即便参考几何通过硬校验，也不能把分段 guide 直接等同于适合 MPC 的可靠轨迹。后续不能再通过增加更多 fallback 类型掩盖软优化、跟踪和定位之间的系统问题。


## 最终结论

### 保留的代码修改

1. `TrajectorySafetyChecker` 增加碰撞区间查询，硬校验采样规则保持不变。
2. 对“前段安全、后段碰撞”的 MINCO candidate，只有前缀重新通过完整硬校验才发布；起点碰撞或前缀过短仍拒绝。
3. 实际起点未通过硬检查、附近 guide 投影首点安全且距离不超过 0.60 m 时，将参考起点恢复到该安全投影点；不修改定位或碰撞阈值。
4. 临时诊断、热启动误改、dense guide 降级和 `trajectory.cpp` 误改均已撤销。

### 已证实效果

- 原始动态箱体一轮 49 次最终拒绝；保留修改后的不同运行分别出现 0、4、9 次拒绝，存在两次 action 成功且 GT 到点的样本。
- 安全起点投影与安全前缀均有真实触发记录；一轮完整实验同时实现零最终拒绝、零搜索耗尽和 GT 距目标约 0.173 m。
- 2025 开阔地无规划回归；2027 开阔地也无新增规划拒绝，但距离边缘和停止闭环仍未通过。
- 最终 Release 构建通过，4 个 GTest 全部通过；仿真合同保持 41 passed / 2 failed，红项仍为既有 GICP 合同。

### 未解决

- 动态箱体仍有 TIMEOUT 样本，不能宣称可重复修复。软 MINCO 局部解、短前段碰撞和运行间定位漂移仍然存在。
- 多轮最大定位误差从约 0.3 m 到数米不等，后续必须将 Point-LIO 在动态箱体近旁及车辆受阻时的漂移作为独立主线，不能继续只靠 planner fallback 掩盖。
- 北理原生同样没有安全前缀、起点安全投影或主 MINCO 硬可行保证；本轮属于新增有界防护，不是数学硬约束或完整安全走廊。

**Final Result：代码与单元测试 PASS；动态箱体碰撞拒绝机制有实证改善，但任务可重复性和全系统验收仍为 NEEDS_FIX。**
