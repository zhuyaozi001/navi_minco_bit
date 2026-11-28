# 静态 EDT、ROG 越界回退与 MINCO 可行性实验记录

## User Intent

修复 B 右端“PGM 已知低净距，但 ROG 未观测完整时轨迹仍被接受”的代码缺口。静态净距需要同时进入 SMAC、MINCO 和最终校验，不能只做事后 veto；tunnel 内已验证路线不能被全局硬膨胀封死。用户随后明确允许单线程 Release 构建 `minco_planner` 并进行 B 回归。

本文补充记录完整实验链：出现了什么问题、做了哪些修改和实验、实际效果如何、下一步应该干什么。

## Scope

- `TunnelAwareRogQuery` 静态 EDT、静态几何和 `OUT_OF_MAP` 回退。
- SMAC 与最终校验的等号边界一致性。
- MINCO 加速度/碰撞候选的有限重优化实验。
- 首查询失败和安全拒绝点诊断。
- B 洞单目标回归；真值仅评估，不回灌导航。

## Out of Scope

- 未实现朝向感知车体外廓；`trajectory_validation.envelope_aware` 仍无读取者。
- 未修改 ROG 分类阈值、Point-LIO、MPC 或车模。
- 未进行 A→B、C、2025/2027 开阔地的组合回归。
- 不把车辆不动但 action 超时解释为导航成功。

## 改造前基线与问题

完整 STL 墙体补全后、静态 EDT 接入前的数据：

`/home/gwood/cave_b_full_stl_wall_20261121/right_b_goal`

- 全局 SMAC exhausted=0，accepted=49，车辆能从右侧绕墙。
- GT 最近距 B=0.8621 m，最终 1.2252 m，TIMEOUT。
- 全部 304 条 guide 都含静态 EDT<0.30 m 的点，但没有 PGM 黑点。
- 49 条 accepted 中 33 条含静态 EDT<0.30 m 的点，也没有 PGM 黑点。
- 最后 accepted 右端转弯点实际距 STL 墙约 0.235 m，最终 GT 距墙约 0.084 m。
- 325 次 severe dynamics 都是加速度超过 2.4 m/s²，速度未超限。

代码根因：

1. SMAC/最终校验只对 costmap lethal/inscribed 和 ROG 动态距离做硬判断，静态低净距白格不进入硬 EDT 语义。
2. `prior_esdf_weight/prior_safe_dist/trajectory_validation.envelope_aware` 启动均提示无读取者。
3. MINCO 的位置、速度、加速度都是软惩罚；优化器可输出超限候选，最终硬校验再拒绝。
4. 有限 `MAXIMUMLINESEARCH` 候选此前被允许继续进入完整校验；它可能安全，也可能只是未收敛。

## 当前源码修改

### Files changed

- `src/navigation/minco_planner/include/minco_core/components/map_query_adapters.hpp`
- `src/navigation/minco_planner/src/minco_core/components/map_query_adapters.cpp`
- `src/navigation/minco_planner/include/traj_opt/minco_optimizer.hpp`
- `src/navigation/minco_planner/src/traj_opt/minco_optimizer.cpp`
- `src/navigation/minco_planner/src/minco_core/components/trajectory_safety_checker.cpp`
- `src/navigation/minco_planner/src/minco_core/minco_planner.cpp`
- `src/navigation/minco_planner/src/smac_search/smac_planner_2d_simple.cpp`
- `src/navigation/minco_planner/README.md`
- `src/simulation/sentry_simulation/test/test_simulation_contract.py`

### 静态 EDT 与查询

- 从全局静态 costmap 的 `LETHAL_OBSTACLE` 格构建 chamfer EDT；INSCRIBED 不重复作为实体墙。
- 改为首次实际查询时用 `std::call_once` 延迟构建，避免 lifecycle 配置阶段地图尚未载入。
- 启动实测：`cells=188892 lethal=35104`，与当前 PGM 黑格数一致。
- tunnel 影响区外：`min(ROG 距离, 静态 EDT)`。
- tunnel 影响区内：仅在静态 EDT<`collision_dist` 时用静态距离和梯度兜底；净距合格的中心线和 blend 保持原管状场。
- EDT 平台中心差分为零时，使用距离最大的相邻格方向作为离墙梯度。
- `TunnelAwareRogQuery` 的栅格几何和代价值统一使用全场地静态 costmap，ROG 负责动态距离。
- 只对 `OUT_OF_MAP` 使用静态 EDT 回退；TF、插值、快照等其它失败仍失败关闭。
- SMAC 碰撞条件由 `<collision_dist` 改为 `<=collision_dist`，与最终校验 `distance>collision_dist` 的等号边界一致。

### MINCO 有限重优化实验

- 最多 3 次；每次使用当前轨迹点和段时间热启动，结束后恢复原配置。
- 加速度/速度超限：放大段时间初值，并将加速度权重每轮提高 10 倍。
- 碰撞：不放大时间，位置权重每轮提高；当前源码为 2 倍实验版。
- 原最终速度、加速度、目标误差和碰撞硬校验未放宽。

### 诊断

- MINCO 记录首个查询失败的 status 和位置，避免把 OUT_OF_MAP、TF、插值混为一谈。
- 最终安全校验的既有节流日志增加拒绝点坐标、cost、ESDF 和门限。
- 最终优化日志增加 feasibility_retries、L-BFGS 返回码和迭代数。

## 实验时间线与效果

### 1. 首次静态 EDT：只在 tunnel 影响区外取 min

构建：`/tmp/minco_static_edt_build_20261121.log`，59.5 s 通过，只有既有 ROG 头文件警告。

数据：`/home/gwood/cave_b_static_edt_20261121/right_b_goal`

- 启动出现静态 EDT 日志，但 304/304 guide 仍含低静态净距点；accepted=60，其中 36 条仍低净距。
- GT 最近/最终距 B=0.8822/1.2189 m，仍 TIMEOUT。
- 原因：右端点虽然自身 mask=0，但距中心线 0.10～0.15 m，仍在 capture_radius=0.60 m 内，根本不会走“区外”分支。
- 纠正此前口径：**mask 格为 0 不等于不受管状场影响。**

### 2. 增加 tunnel 内硬净距兜底

数据：`/home/gwood/cave_b_static_edt_guarded_20261121/right_b_goal`

- 仍保留旧 guide，说明还有构建时序问题；后期定位误差达 7.43 m，晚期样本不作算法根因。
- 发现 EDT 在 lifecycle 配置阶段构建，静态层尚未载入，可能得到空场。

### 3. 首次查询延迟构建

`/home/gwood/cave_b_static_edt_lazy_20261121` 三次启动未完成采集，含 DDS 共享内存端口锁错误；清理后换域重跑。

有效数据：`/home/gwood/cave_b_static_edt_lazy_retry_20261121/right_b_goal`

- 首次确认 `lethal=35104`，静态场确实建立。
- accepted=0，GT 原地，最终距 B=3.3406 m。
- 505 次最终拒绝全部是加速度超限，collision=0；最大加速度约 2.60965 m/s²。
- 效果：静态场生效并失败关闭，但没有可发布轨迹；不能算导航改善。

### 4. 首次加速度重试：出现确定性 OUT_OF_MAP

数据：

- `/home/gwood/cave_b_static_edt_kinematic_retry_20261121/right_b_goal`
- `/home/gwood/cave_b_static_edt_kinematic_retry_repeat_20261121/right_b_goal`

两轮都在首次 MINCO 即失败，尚未进入重试：17 次查询失败、`lbfgs_ret=-1012 (INVALID_FUNCVAL)`、accepted=0、GT 原地。

诊断数据：`/home/gwood/cave_b_query_failure_diagnostic_20261121/right_b_goal`

- 首个失败明确为 `OUT_OF_MAP at (16.064,13.995)`。
- 右侧绕行使候选越过出生点中心 ROG 窗口 x≈16 m 边界。
- SMAC 将 OUT_OF_MAP 作为唯一放行例外，MINCO 却将任何查询失败变成 INFINITY，形成接口合同不一致。

### 5. OUT_OF_MAP 静态回退

数据：`/home/gwood/cave_b_static_out_of_map_fallback_20261121/right_b_goal`（前两次环境未就绪，第三次有效）

- 不再出现 17 次 OUT_OF_MAP 失败，能生成 candidate。
- 但只改时间初值的 3 次重试仍收敛到原软惩罚最优点，最终 |a|≈2.48882，accepted=0，GT 原地。
- 效果：ROG 越界接口问题被修复到可优化阶段；加速度重试本身尚无效。

### 6. 加速度重试同时提高权重

数据：`/home/gwood/cave_b_kinematic_weight_retry_20261121/right_b_goal`

- 多数候选只需 1 次重试即通过动力学阶段，失败原因转为 COLLISION。
- accepted=0、GT 原地；candidate 最小静态 EDT 约 0.112 m。
- 效果：加速度重试有实际作用，但暴露连续的曲线切角/碰撞问题。

### 7. 碰撞重试与安全点诊断

数据：

- `/home/gwood/cave_b_feasibility_retry_20261121/right_b_goal`
- `/home/gwood/cave_b_safety_point_diagnostic_retry_20261121/right_b_goal`

结果：

- 位置权重每轮提高 10 倍时，目标值升到约 10^7，仍全部 COLLISION，accepted=0。
- 安全拒绝明确为 `distance=0.250 limit=0.300`，位置包括 `(15.633,14.492)`、`(13.464,14.100)` 等。
- 这证明最终拒绝来自静态 EDT，而不是 ROG 临时误墙。
- SMAC 的栅格中心 y=14.075 与 MINCO 连续曲线 y=14.100 会落入不同距离格；栅格/连续曲线之间存在边界问题。
- 右端多个 0.25 m 格形成距离平台，中心差分梯度为 0。

### 8. SMAC 等号统一与平台梯度修正

数据：`/home/gwood/cave_b_static_gradient_smac_equal_20261121/right_b_goal`

- 仍全部 candidate、accepted=0、GT 原地。
- 这两项修改在语义上正确，但未单独解决优化可行性。

### 9. L-BFGS 返回码确认

数据：`/home/gwood/cave_b_lbfgs_final_log_20261121/right_b_goal`

- 大量最终候选为 `lbfgs_ret=-1009 (MAXIMUMLINESEARCH)`，典型迭代 65～92 次。
- 少数 ret=1 的候选仍碰撞。
- 结论：高权重使数值收敛恶化；不能把有限 -1009 候选当作“优化已收敛”。

### 10. 位置权重降为每轮 2 倍后停止

- 契约测试 `2 passed, 40 deselected`，单包构建 21.3 s 通过。
- B 场景已启动，但用户要求停止；后台任务被终止并清理仿真，**没有有效回归结果**。
- 当前源码就是这个 2 倍实验版，不能宣称优于 10 倍版或原基线。

## 总体结论

### 已被数据证明有效

1. 静态 EDT 能在首次查询时正确构建，lethal 数与 PGM 一致。
2. 最终校验现在确实以 0.25<0.30 拒绝静态低净距候选，先验墙语义已进入硬安全链。
3. OUT_OF_MAP 静态回退消除了确定性 17 次查询失败，使 MINCO 能继续生成候选。
4. 加速度重试配合权重提升，能把多数候选从 KINEMATIC_VIOLATION 推进到 COLLISION 阶段。

### 未解决或出现回退

1. 当前静态版本没有任何 accepted，车辆原地；相比旧基线“能移动、最近 0.862 m”，导航能力明显回退，虽然更安全地失败关闭。
2. 碰撞重试无论 10 倍还是已构建但未回归的 2 倍版本，都没有证据能生成安全曲线。
3. 高权重会触发 -1009 线搜索失败，继续堆权重不是有效路线。
4. 车体外廓仍未实现；即使质心 EDT≥0.30，也不能保证约 0.387 m 对角轮组安全。
5. 当前组合未做开阔地、A→B、C 或真机参数回归，不能部署为已完成版本。

## 下一步应该干什么

### 1. 停止继续堆权重，先补齐同轮路径证据

当前失败时 paths.csv 只有 candidate，没有对应 guide，无法严格区分：

- SMAC 原始 guide 本身低净距；
- 稀疏化/isLineFree 选择了切角点；
- MINCO 在合法稀疏点之间鼓包；
- 重试后的未收敛候选覆盖了一个本来更好的中间候选。

下一轮诊断应记录同一 replan_id 的：原始 guide、稀疏点、每次重试后的 candidate、每次返回码和首个碰撞点。不要先看最终一条候选就继续调参。

### 2. 优先修全局/稀疏路径合同，而不是只修 MINCO 末端

若原始 guide 或稀疏点已经低于静态门限，应在 SMAC/稀疏化阶段提供合法替代路径；若 guide 合法而 MINCO 切角，应使用合法 guide 作为时间参数化安全回退，或在连续碰撞约束中修复段间曲线。不能恢复“只拒绝、不提供替代”的事后 veto 死循环。

### 3. 分开处理收敛与安全

- -1009 未收敛候选必须带独立返回码记录；完整硬校验可以继续保证安全，但不能把 ret>=0 与 -1009 混称为优化成功。
- 碰撞重试的 2 倍版需要先做一次有效回归；若无改善，应保留静态 EDT/OUT_OF_MAP/诊断，撤回无效的碰撞重试实验，避免代码库继续堆积。
- 加速度重试目前只证明能推进到下一阶段，尚需开阔地跟踪和逐轮返回码验证。

### 4. 质心连续曲线安全后，再实现朝向包络

右端开阔区域使用真实轮组朝向包络，窄洞保留经过验证的局部策略。不要简单把全局 collision_dist 提到 0.387 m 以上而封洞。

### 5. 最终验收顺序

1. 当前 2 倍实验版有效 B 数据采集，判断是否保留。
2. 2025 与 2027 开阔地：无回退、无假成功、无控制超时。
3. B：accepted 路径全部满足静态硬净距，GT 真正到点。
4. A→B 和 C：连续穿行，不仅 action 成功。
5. 最后再评估车体包络和真机部署参数。

## 检查、快照与当前状态

- 多次 `minco_planner` Release 单包构建均通过；最后一次 2 倍版构建通过，日志 `/tmp/minco_moderate_feasibility_retry_build_20261121.log`。
- 最新相关源码契约：`2 passed, 40 deselected`。
- `clang-format --dry-run --Werror` 对既有文件有大量历史格式差异，未自动全文件格式化。
- 快照：
  - `/home/gwood/navigation_versions/20261121_static_edt_query`
  - `/home/gwood/navigation_versions/20261121_minco_kinematic_retry`
  - `/home/gwood/navigation_versions/20261121_static_out_of_map_fallback`
- 未执行任何 Git 写操作。
- 当前无活动构建或仿真；最后的 B 回归由用户要求停止。

## Final result

**NEEDS_FIX。** 静态 EDT、OUT_OF_MAP 回退和诊断已取得实测进展，但 B 没有安全可执行轨迹，当前版本车辆原地，不能宣称修复完成或用于部署。


## 11. 2 倍碰撞权重的有效回归与撤回

数据：`/home/gwood/cave_b_moderate_feasibility_retry_resume_20261121/right_b_goal`

- action=`TIMEOUT`，accepted=0，candidate=37236 点，505 次硬安全校验失败。
- 最终候选仍全部为 COLLISION，典型返回码仍为 `lbfgs_ret=-1009`；2 倍权重没有恢复导航能力。
- 定位数据有效，无效样本 0；anchor error 中位数 0.090 m、最大 0.213 m。本轮不能归因于定位失效。
- 停止碰撞加权路线，撤回碰撞位置权重逐轮 2 倍及碰撞后的重复优化；保留静态 EDT、OUT_OF_MAP 回退、硬安全校验和原有的运动学重试。

## 12. 同一重规划的分阶段诊断

修改范围：`minco_planner.cpp/.hpp`、`visualizer.cpp/.hpp`、`trajectory_safety_checker.cpp/.hpp`、`cave_experiment.py`、相关 README 和源码契约测试。

- 新增仅在有实验订阅者时生成的 `seed_guide`、`sparse`、`candidate_attempt` 路径。
- 同一重规划共用 `header.stamp`；`candidate_attempt` 用 attempt 区分优化轮次。
- 每轮记录 L-BFGS 返回码、迭代数、目标值和首个硬校验不安全点；正常无订阅运行不增加候选碰撞复检和逐轮日志。
- `paths.csv` 新增 `attempt` 字段，避免只能分析最后一次候选。
- 修改前快照：`/home/gwood/navigation_versions/20261121_minco_stage_diagnostics_before`。
- Python AST 解析通过；使用 `/usr/bin/python3` 的两项相关源码契约测试通过。默认 Conda Python 3.13 因缺少 yaml 无法导入 ROS launch，这不是代码测试失败。
- 本轮新诊断代码尚未构建、尚未运行 B 洞实验；AGENTS.md 要求新的构建必须重新取得用户明确许可。

当前结果仍为 **NEEDS_FIX**：诊断已补齐，但首个不安全来源必须等构建后的同轮数据判定，不能提前假定是 guide、稀疏化或 MINCO。


## 13. 同轮分阶段诊断定位到稀疏化切角

诊断版构建：`colcon build --symlink-install --executor sequential --parallel-workers 1 --packages-select minco_planner --cmake-args -DCMAKE_BUILD_TYPE=Release`，22.1 秒通过，仅有既有 ROGMap 头文件警告。

数据：`/home/gwood/cave_b_stage_diagnostics_20261122/right_b_goal`

- action=`TIMEOUT`，508 次轨迹校验失败，定位 VALID、无效样本 0、最大 anchor error 0.195 m。
- 新话题实际采到 seed_guide=58734、sparse=5020、candidate_attempt=235535 点；不再是只看最终 candidate。
- 第一条 `replan_stamp=8.949000000` 的原始 guide 静态 EDT 最小值为 0.30 m，没有低于 0.30 m 的点。
- 同一轮稀疏连线最小静态 EDT 降为 0.1414 m；末段 `(15.675,14.525)→(15.025,14.875)` 切近墙角。
- 原 `isLineFree()` 通过 `occupancy_map->isFree()` 拒绝未知和内层膨胀等非 free 格，但允许普通膨胀区，且不检查 `collision_dist`；原修复流程插入 corner 前没有验证 `current→corner`，最后又无条件追加 goal。
- MINCO 后续候选也有低净距，但它不是最早引入危险的阶段；继续调优化权重不能修复已经非法的稀疏输入。

## 14. 稀疏路径安全合同修复及首次回归

修改：`local_path_processor.cpp/.hpp`、`minco_utils.cpp`、调用处、README 与现有源码契约测试。

- `isLineFree()` 同时接收静态占据查询和动态/静态合成净距查询，逐样本要求 `clearance.distance > collision_dist`。
- `getSparseWaypoints()` 用统一 `appendVerified()` 提交目标点、修复拐点及末端连接；所有提前返回也经过同一段检查。
- 插入 corner 前验证当前点到 corner；失败时尝试原始下一栅格点，仍失败则清空 seed，禁止无条件追加 goal。
- 静态 EDT、tunnel mask、碰撞阈值、MINCO 权重和最终安全校验均未放宽。
- 修改前快照：`/home/gwood/navigation_versions/20261122_sparse_clearance_before`。
- 三项相关源码契约测试通过，AST 和 scoped `git diff --check` 通过；C++ 构建通过后进行了 B 洞回归。

数据：`/home/gwood/cave_b_sparse_clearance_20261122/right_b_goal`

- action=`TIMEOUT`，122 行，定位 VALID，505 次校验失败，accepted=0。
- 第一条 `replan_stamp=8.955000000` 的 guide 为 117 点，最低静态净距 0.30 m；sparse 增至 15 点，但离线半分辨率连线检查仍发现最低 0.2828427 m，约位于 `(15.598077,14.736539)`。
- 首个运行时拒绝改善为 `distance=0.291 limit=0.300 at (15.453,14.109)`，此前典型值为 0.250 m。
- 共 1519 次优化尝试；125 个不同 replan 的中间候选 `collision_free=1`，但因运动学超限继续重试，后续几何又出现碰撞。该现象留作稀疏合同闭合后的 MINCO 阶段线索。

## 15. 半分辨率连线采样回归与静态 EDT 误差定位

修改：`isLineFree()` 的采样步长由 `resolution` 降为 `0.5 * resolution`。修改前快照：`/home/gwood/navigation_versions/20261122_sparse_linesample_before`。三项契约测试和 C++ 构建通过。

数据：`/home/gwood/cave_b_sparse_linesample_20261122/right_b_goal`

- action=`TIMEOUT`，504 次轨迹校验失败，accepted=0；定位 VALID，无效样本 0，最大 anchor error 0.206 m。
- 共 502 条同轮 guide/sparse。精确欧氏 EDT 离线复算显示：所有 guide 均不低于 0.30 m；所有 sparse 仍有连线低于 0.30 m。
- 第一条 `replan_stamp=11.536000000`：guide=117 点、min=0.30 m；sparse=16 点、min=0.2915476 m，危险段为 `(15.625,14.725)→(15.425,14.875)`。
- 使用与 C++ 相同的两遍栅格松弛算法复算，同一位置距离为 0.3121320 m，因此运行时错误放行。根因不是采样点遗漏，而是近似静态 EDT 高估了精确欧氏距离。
- 1521 次优化日志中仍有 106 个 replan 的中间候选 `collision_free=1`，但最终没有 accepted；运动学重试覆盖安全几何的问题仍需在稀疏合同闭合后处理。

## 16. 复用精确欧氏 EDT 修复静态距离源

修改前快照：`/home/gwood/navigation_versions/20261127_static_exact_edt_before`。

- `map_query_adapters.cpp` 的 `buildStaticDistance()` 改为复用仓库已有的 `rog_map::ESDFUtils::computeEDT2D()`，将精确平方栅格距离开方后乘以分辨率；不再使用会高估距离的两遍近似松弛。
- 占据来源仍仅为 `LETHAL_OBSTACLE`；静态占据、动态/静态合成、OUT_OF_MAP 回退、tunnel mask、`collision_dist` 和最终安全校验均不改变。
- 现有静态净距契约测试新增精确 EDT 调用约束；三项相关契约测试、Python 语法检查和 scoped `git diff --check` 通过。
- `minco_planner` Release 构建 5.17 秒通过，无警告输出。
- 修改后快照：`/home/gwood/navigation_versions/20261127_static_exact_edt_validated`。

数据：`/home/gwood/cave_b_exact_edt_20261127/right_b_goal`

- action=`TIMEOUT`，461 次轨迹校验失败，accepted=0；定位 VALID，最大 anchor error 0.193 m，因此整场景仍未通过。
- 459 条 guide 和 459 条 sparse 的精确 EDT 最低值均为 0.30 m；sparse 不再出现低于门限的连线，首条 sparse 由 16 点增至 17 点。稀疏连线合同已闭合。
- 已采集的 769 条 MINCO attempt 全部低于 0.30 m，第一条 attempt 0/1/2 最低分别为 0.25/0.25/0.2693 m；首个危险阶段已推进到 MINCO 连续曲线。
- 1392 条优化日志中本轮没有 `collision_free=1` 的中间候选；1350 次返回 `-1009`（256 次迭代上限），42 次返回 1。
- 当前生效软目标 `safe_dist=0.45 m`，硬门限 `collision_dist=0.30 m`。下一步记录优化器自身 16 等分采样净距及逐轮速度/加速度，区分漏采与窄通道多约束不可行；不再调碰撞权重。

当前仍为 **NEEDS_FIX**：静态 EDT 和稀疏连线修复已实测有效，但 B 洞没有安全可执行轨迹，问题已进入 MINCO 连续曲线阶段。


## 17. 仿真执行链、北理源码对照与 accepted 口径修正

### 速度桥接实验

- GUI 对照中 `/cmd_vel_mpc` 峰值 2.02 m/s，但 GT 位移小于 10 微米；`cmd_vel_adapter.py` 能把 0.2 m/s 正确输出到 `/sim/cmd_vel`。
- 直接使用 Gazebo 原生 `/sentry/cmd_vel`，车辆移动 0.1126 m；使用相同话题配置的独立临时 ROS→Gazebo 桥，车辆移动 0.0972 m。
- 原多话题桥重启后，同一探针移动 0.0952 m，证明配置和底盘插件本身可用。
- 干净启动发现所有 ROS 进程同时出现 `RTPS_TRANSPORT_SHM open_and_lock_file failed`，原始桥也在其中。实验清理曾遗漏 Nav2 孤儿进程，并在清理共享内存后才杀死它们，污染下一轮。
- `sim_harness.sh` 已补充 `bt_navigator`、`waypoint_follower`、`velocity_smoother` 的完整清理路径；正确执行“杀进程→清共享内存”后，SHM 错误消失，原桥打印 `Passing message from ROS ... Twist` 并实际转发。

### 北理源码基线

- `src/simulation` 是独立子模块，HEAD=`be40e3d`。`ros_gz_bridge.yaml`、`cmd_vel_adapter.py`、`MecanumDrive2.cc` 与其 HEAD 完全一致；launch 中桥接节点未改。
- 北理原版已有最终运动学和碰撞硬校验；MINCO 碰撞代价、16 等分采样和 L-BFGS 主体未改。当前新增的是静态/隧道查询、诊断和运动学重试。
- 仿真 YAML 的原版 `collision_dist=0.20 m`，当前为 0.30 m；`safe_dist=0.45 m` 未变。当前硬拒绝不能直接与原版低门限结果等同。
- 原版稀疏化确实无条件追加 corner/goal；当前逐段验证属于新增安全合同。

### accepted 采集口径

源码确认 `publishEscapeCommand()` 也复用 `publishOptimizedTrajectory()`，同样发布 `NORMAL_COMMAND`，固定 10 点、0.5 秒。因此旧 `accepted` 同时包含真实 MINCO 与逃逸轨迹。

- `cave_experiment.py` 现在仅把能与同 stamp 的 `candidate_attempt` 匹配的 NORMAL_COMMAND 记为 `accepted`，其他记为 `normal_command_unmatched`。
- 修改前快照：`/home/gwood/navigation_versions/20261127_cave_accepted_source_before`；三项契约测试、Python 语法和 diff 检查通过。
- 旧干净 headless 数据的 14 条 NORMAL_COMMAND 中，仅 5 条是真实 MINCO，另外 9 条均为 10 点逃逸命令。后续不得直接拿旧 accepted 总数当成功指标。

## 18. 隧道距离场不连续修复与 25 秒回归

### 源码根因

原 `TunnelAwareRogQuery::query()` 在静态距离小于 `collision_dist` 时返回真实静态 EDT，达到门限后却切换为人工 corridor 距离。跨 0.30 m 时查询值可能由约 0.30 突跳到约 0.46，破坏 MINCO 代价和梯度连续性。日志中反复出现的 0.41/0.36 即人工 corridor 值。

### 修改

- capture 内先计算 corridor/混合距离，再用静态 EDT 作为最终上限；capture 外仍保留原静态上限。
- 保留 corridor 中心引导、静态占据检查、OUT_OF_MAP 回退、精确 EDT、硬门限和最终安全校验。
- 删除已无意义的 `static_collision_distance_` 及 setter；不再按硬门限切换查询值。
- 修改前快照：`/home/gwood/navigation_versions/20261127_tunnel_continuous_static_cap_before`。
- 三项契约测试通过；`minco_planner` Release 构建通过，仅有既有 ROGMap 头文件警告。

数据：`/home/gwood/cave_b_continuous_static_cap_20261128/right_b_goal`

- action=`TIMEOUT`，但 GT 从 `(11.0,13.996)` 前进到 `(14.683,14.041)`，真实前进约 3.68 m；此前对照仅约 0.1 m。
- 316 次优化中 135 次安全；采集器记录真实 accepted=10945 点、unmatched=1064 点。
- 定位 VALID，最大 anchor error 0.252 m，无进程死亡，速度桥正常。
- 最后 accepted 的目标确为 B，`opt_path_age=0.115 s` 且车辆仍有非零速度；25 秒时尚未完成，而不是末段规划停摆。
- 终点距 B 0.957 m，主要缺少 y 方向行程，不能判定通过。
- 中段仍出现 start ESDF 低于门限导致 Smac 首轮耗尽，以及局部碰撞拒绝，连续上限不是全场景完成证明。

已启动仅将 action timeout 延长到 60 秒的对照：`/home/gwood/cave_b_continuous_static_cap_60s_20261128/right_b_goal`，结果待补充。当前仍为 **NEEDS_FIX**。


## 19. 60 秒结果的可复现性否定与安全候选时间缩放

### 首轮 60 秒结果

数据：`/home/gwood/cave_b_continuous_static_cap_60s_20261128/right_b_goal`

- action=`SUCCEEDED`，GT 最终为 `(14.5233,14.9806)`，距 B 0.3181 m；LIO 距 B 0.2134 m，Nav2 的 0.30 m 目标判定成功。
- 定位 VALID，无进程死亡，真实车辆穿过 B 区域。
- 但 66 条真实 accepted 中有 1 条在离线半栅格检查下最低静态 EDT 为 0.2915 m，说明最终校验仍存在整栅格空间采样漏检，不能判为全安全通过。

### 同版本重复失败

数据：`/home/gwood/cave_b_continuous_static_cap_60s_repeat_20261128/right_b_goal`

- action=`TIMEOUT`，1207 次校验失败，accepted=0，车辆原地。
- 成功与失败首轮的 guide/sparse 完全一致。两轮 attempt 1 都曾 `collision_free=1`，但加速度超过 1.2×amax；attempt 2 又将安全几何重优化为碰撞并覆盖，最终拒绝。
- 这证明单次穿过不能作为稳定修复结论，运动学重试覆盖安全候选是实际分叉点之一。

### 修改

- 新增 `timeScaledTrajectory()`，按 `q(u)=p(u/k)` 直接缩放每段多项式系数，保持空间路径严格不变；速度降为 1/k、加速度降为 1/k²。
- 仅在当前候选碰撞安全但运动学超限时尝试该时间缩放；满足 1.2×vmax/amax 后直接进入最终校验，否则保留原重优化 fallback。
- 最终碰撞校验的空间步长由 `resolution/max_velocity` 改为 `0.5*resolution/max_velocity`，与稀疏连线一致。
- 修改前快照：`/home/gwood/navigation_versions/20261128_exact_time_scale_before`。
- 三项契约测试、Python 语法和 scoped diff 检查通过；`minco_planner` Release 构建通过，仅有既有 ROGMap 头文件警告。

验收数据：`/home/gwood/cave_b_exact_time_scale_20261128/right_b_goal`，结果待补充。当前仍为 **NEEDS_FIX**。
