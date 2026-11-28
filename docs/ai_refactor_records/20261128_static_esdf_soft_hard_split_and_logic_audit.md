# 静态 EDT 软硬查询分离修复与规划逻辑审计记录

## User Intent

修复北理原版不存在、由后续改动引入的问题，运行验证后，继续审查当前代码在逻辑闭环上不合理之处。不得把 action 成功单独视为物理到点，不削弱真实动态障碍和最终安全校验。

## Scope

- 保持 `LBFGSERR_MAXIMUMLINESEARCH` 失败关闭，不再解码未接受试验点。
- 修复后续新增的静态 EDT 栅格常数距离、梯度不一致和非自由格跳变。
- 分离 MINCO 连续软距离查询与 SMAC/恢复/最终校验的硬占据语义。
- 运行 B 洞、移动箱体和 2025/2027 开阔地，随后只读审计剩余逻辑问题。
- 不调整车辆尺寸、`safe_dist`、`collision_dist`、ROG 分类、PGM、Point-LIO 或控制器。

## Explorer Findings

原后续实现存在三层相互混淆的语义：

1. 静态 EDT 每格保存常数距离，却返回邻格归一化梯度，跨格函数不连续且导数不匹配。
2. `query()` 在静态非自由格直接返回 `-1`，进一步引入跳变。
3. SMAC、MINCO、恢复和最终校验共用该查询，无法同时满足“软优化需要连续代价”和“硬安全需要离散非自由失败关闭”。

直接把所有 `isFree()==false` 的格子作为 EDT 障碍源也不成立：全局 costmap 已含内切膨胀和 NO_INFORMATION，会把既有膨胀再计入一次。首轮因此出现目标格持续 `not traversable`。

## Modifier Changes

### 返回码

`minco_optimizer.cpp` 仅接受正常返回和 `MAXIMUMITERATION`；`MAXIMUMLINESEARCH` 返回 `INFINITY`。

### 连续静态符号 EDT

`map_query_adapters.cpp`：

- 以 LETHAL 几何障碍为源计算正、反双向 EDT；自由格为正距离，障碍格为负距离。
- 使用保留 costmap 栅格中心语义的双线性插值。
- 梯度由同一个插值函数求导，不再归一化。
- 日志改为 `static signed EDT built`。

### 软硬查询分离

`map_query_adapters.hpp/.cpp`、`planner_mode_context.hpp/.cpp`、`minco_planner.cpp`：

- 新增 `optimizerQuery()`，供 MINCO 使用连续符号距离，不执行静态非自由格直接 `-1` 特判。
- `dynamicQuery()` 继续供 SMAC、稀疏连线、恢复和最终校验使用，保留静态非自由格 `-1` 失败关闭。
- EDT 障碍源仅使用 LETHAL，避免把内切膨胀和 NO_INFORMATION 再作为一轮几何膨胀。
- EXPLORATION 模式查询关系保持原样。

### 文档和默认配置

- `minco_planner/README.md` 修正 `safe_dist`/`collision_dist` 的实际作用，补充软硬查询关系及 `smac_2d.use_static_esdf` 的真实作用域。
- `vehicle_clearance_enable` 最终恢复 `false`。
- 修改前快照：
  - `/home/gwood/navigation_versions/20261128_remove_linesearch_acceptance_before`
  - `/home/gwood/navigation_versions/20261128_static_signed_esdf_before`
  - `/home/gwood/navigation_versions/20261128_static_soft_hard_split_before`

## Experimental Results

### B 洞

数据：`/home/gwood/vehicle_clearance_20261128/static_soft_hard_split/b_run1/right_b_goal`。

- 首次优化正常 `ret=1`；整轮 `optimize cost=inf` 为 0，不再错误解码 `-1009` 试验点。
- GT 最近距 B 由此前撤销版约 3.34 m 改善至 **0.8959 m**。
- 仍 TIMEOUT，最终距 B 2.9488 m，最大定位误差 4.5444 m。
- 后续 62 次最终校验失败和 103 次 SMAC open-set exhausted，说明软优化与硬校验、全局路线和定位问题尚未闭环。
- **B 洞 FAIL，不把最近距离改善当作通过。**

### 移动箱体

数据：`regression/2027_obstacle`。

- action SUCCEEDED，但 GT 最终距目标 **0.4683 m**，大于既有 0.35 m 门限；最大定位误差 0.3411 m。
- guide 距初始箱体中心最小值约 0.426 m，移动后约 0.775 m，仍有动态绕行响应。
- **动态绕行存在，但严格到点/定位指标 FAIL。**

### 开阔地

- 2025：GT 最终 **0.2711 m**，最大定位误差 0.1243 m，最终校验失败 0，**PASS**。
- 2027：GT 最终 **1.0428 m**，最大定位误差 1.2015 m，**FAIL**；action SUCCEEDED 仍属于估计到点而非物理到点。

## Remaining Logic Audit

### 1. 全局路线没有稳定闭环

既有独立调查已证明瞬时 ROG 硬阻断会导致 guide 在直行和绕行之间切换。当前 `dynamic_block_confirmations=1`、ROG hysteresis 关闭，瞬时变化直接进入 SMAC。该计数按规划调用累计，不是独立地图帧确认，不能替代时间/快照一致性。

### 2. MINCO 优化期间仍没有固定地图和 TF

`QueryAdapter::query()` 每次独立读取最新快照，`FrameAwareRogQuery` 每次读取当前 TF。连续静态场只消除本次已证实的静态跳变，并未保证一次 L-BFGS 优化期间目标函数 stationary。

### 3. 正常优化与硬校验仍可能冲突

本次 62 次拒绝已不再是 `-1009` 被错误解码，而是正常/最大迭代软解仍违反硬净距。软惩罚＋最终校验在安全上可以解释，但没有保证任务可执行性；guide 的 0.30 m 零余量和段间曲线侵入仍需处理。

### 4. 旧轨迹没有明确目标归属

`has_last_traj_` 未按新目标作废旧轨迹，优化失败时只要旧轨迹未过期且当前安全，就可能继续执行。代码没有目标 ID 与轨迹 ID 的任务级绑定，A→B 等多目标场景尤其需要审查，不能把“安全旧轨迹”自动等同于“当前任务正确轨迹”。

### 5. 恢复逻辑阈值和失败语义不统一

`minco_fsm.cpp` 用 `ESDF>=0.25 m` 判断自身安全，而最终硬校验要求 `>0.30 m`；`ENTER_EMER_STOP` 又直接转回 GENERATE_TRAJ，真实急停发布被注释。当前恢复可能继续运动而非形成明确的安全停止，逻辑上不能称为闭环。

### 6. 到点只依赖估计位姿

`checkGoalReached()` 仅比较当前估计位置与目标容差。2027 开阔地和移动箱体均出现 action 成功但 GT 未达门限，说明内部到点闭环在定位漂移时不成立。GT 只用于外部评估是正确的，但系统缺少定位健康失效保护。

### 7. 参数语义和实际作用不一致

- `smac_2d.use_static_esdf=false` 只表示 SMAC 不创建自身 `Nav2CostmapQuery(true)`；`FrameAwareRogQuery` 仍始终包含静态场，因此不是静态 EDT 总开关。
- `prior_esdf_weight`、`prior_safe_dist` 只有 YAML，没有源码读取者。
- `trajectory_validation.envelope_aware` 只有 YAML，没有源码读取者。
- `time_allocation_iters` 被读入配置，但优化流程没有实际使用。
- 这些参数会让调参者误以为改变了实际行为。

### 8. 同一静态场被构建两次

软硬查询各持有一个 `FrameAwareRogQuery`，日志中静态 EDT 构建两次。除了重复计算和内存，两个 `once_flag` 若在不同时刻构建，还可能得到不同静态快照；后续应共享同一不可变静态场，而不是分别缓存。

## Auditor Review

- `minco_planner` Release 构建通过。
- scoped `git diff --check` 通过。
- 默认实验开关已恢复，临时线搜索探针未保留。
- 未执行 Git 暂存、提交、回退或其他写操作。

## Final Result

后续引入的错误返回码接受和静态 EDT 数值接口已修复并有对照证据；2025 开阔地通过。B 洞、2027 开阔地和动态场景严格验收仍 **NEEDS_FIX**。下一阶段应优先处理全局路线稳定、优化快照一致性、旧轨迹目标归属与恢复/到点闭环，再继续调 MINCO 权重或阈值。

## Post-document Baseline Attribution and Change Inventory

本节补充于本文档首次完成之后。该阶段只进行了源码、Git 基线、既有实验数据和外部开源方案的只读核对，**没有新增代码修改、参数修改或仿真回归**。

### Changes since the previous document

- 新增代码改动：无。
- 新增实验：无；下列结论来自既有实验数据与北理 `HEAD=8288b75` 的对照。
- 新增文档结论：区分北理 2026 原生缺口、后续修改引入的确定性错误、后续仿真参数对原生问题的放大。
- 版本口径：当前算法主线是北理 2026 开源版本；中科大 RoboWalker 2025 是其技术上游。“2025 开阔地”只是回归场景，不是算法版本。

### Attribution against the BIT 2026 baseline

1. **全局路线振荡：原生机制已有，当前仿真配置放大。**
   - 原生已经将实时 `dynamicQuery()` 接入 SMAC ESDF 硬净距和可选软代价，并在每轮从当前位置重新搜索，没有上一条同拓扑路线保持。
   - 原生实车配置的 `obstacle_hold_time=1.5` 只能延迟 OCCUPIED 清除，不能阻止 OCCUPIED 立即进入。
   - 当前仿真取消障碍保持、提高 `collision_dist` 和 ESDF 权重，并新增静态 EDT 与 ROG 距离取 `min`，使瞬时 ROG 变化更容易影响选路。
   - 新增 `dynamic_block_confirmations` 默认仍为 1，且按规划调用计数，不是独立地图帧确认。

2. **MINCO 输入非平稳：原生已有。**
   - 原生 ROG 查询逐次读取最新地图快照，TF 也逐次获取，没有固定整轮 L-BFGS 的输入。
   - 后续新增的静态 EDT 距离/梯度不连续是另一项独立数值错误；当前修复只解决后者，尚未固定 ROG/TF 快照。

3. **软 MINCO 与硬校验冲突：原生架构已有。**
   - 原生采用 ESDF 软惩罚和优化后的离散 Safety Gate，能够拒绝不安全候选，但不保证优化器始终找到硬可行轨迹。
   - 后续新增 `LBFGSERR_MAXIMUMLINESEARCH` 接受分支则会把未接受试验点解码为候选；这是已经修复的后续回归，不得恢复。
   - 北理官方开源说明同样承认该软约束与离散安全检查的局限，并提出 Hard Constraint / Safe Corridor 为后续方向。

4. **旧轨迹和恢复状态机：主要为原生逻辑。**
   - 原生在优化失败时继续执行安全且未过期的旧轨迹，但没有轨迹与目标 ID 的任务级绑定。
   - 原生固定使用 `ESDF>=0.25 m` 判断恢复安全，并将 `ENTER_EMER_STOP` 转回 `GENERATE_TRAJ`，真实急停发布被注释。
   - 当前 0.25/0.30 m 阈值矛盾是后续把仿真 `collision_dist` 从 0.20 提至 0.30 后形成的组合问题；北理实车原参数不是这一组合。

5. **定位与到点：原生规划器只看估计位姿。**
   - 原生 `checkGoalReached()` 不检查定位健康；GICP 可提供全局配准，但不改变这一到点语义。
   - 当前仿真默认 `gicp_continuous=false`。2027 开阔地和动态场景的 GT 数据已经证明 action SUCCEEDED 不等于物理到点。
   - GT 继续只用于外部评估，不回灌导航。

6. **参数和静态场。**
   - `time_allocation_iters` 被读取但无实际使用是原生遗留。
   - `prior_esdf_weight`、`prior_safe_dist`、`envelope_aware` 无源码读取者，`use_static_esdf` 名称与作用域不符，以及双静态 EDT 构建，均是后续修改引入的问题。

### External solution evidence

- 中科大 RoboWalker 2025 报告声称实现“新障碍物出现时路径平滑过渡、可通行下相同路径选择”及无先验过洞，但文章发布时核心模块尚未开源，当前无法核验实现细节。
- 哈工大 I Hiter 使用 2.5D `occ + bev + topo` 地图，并提供过洞/不过洞地图版本，结合全局搜索、轨迹优化和 NMPC 局部避障；可借鉴地形语义表达，不能直接作为 MINCO 补丁。
- 西电 IRobot 使用 FAR Planner 动态可见图和 CMU 局部轨迹库；动态障碍通过断开/重连可见边处理，另有 GICP 与外部定位健康恢复思路。
- TEB 同伦规划提供 `selection_cost_hysteresis`、`selection_prefer_initial_plan`、`switching_blocking_period`，可作为全局路线保持机制的直接设计参照。
- GCOPTER 提供安全走廊与 MINCO 几何约束路线，可用于处理正常软解与段间硬可行性之间的缺口。

参考链接：

- 北理 2026：https://bbs.robomaster.com/article/1940848
- 中科大 2025：https://bbs.robomaster.com/article/803727
- 哈工大：https://github.com/zzt-180/sentry_planning
- 西电：https://github.com/IRobot-Algorithm/sentry_navigation
- FAR Planner：https://github.com/MichaelFYang/far_planner
- TEB 参数：https://github.com/rst-tu-dortmund/teb_local_planner
- GCOPTER：https://github.com/ZJU-FAST-Lab/GCOPTER

### Checkpoint inventory

在建立线上检查点前的只读盘点发现：

- 主仓库有 35 个文件包含相对 `8288b75` 的实质内容修改；大量其他状态来自 LF/CRLF 换行噪声，不应作为真实修改提交。
- `src/simulation` 是独立 `nav-simulation` submodule，基线为 `be40e3d`；其中 13 个已跟踪文件有实质修改，另有 2027 地图、模型和生成工具未跟踪。
- 检查点应分别保存仿真仓库和主仓库，再更新主仓库 gitlink；排除 `__pycache__`、中间地图和纯换行噪声。
- `docs/ai_refactor_records` 被仓库级 `.gitignore` 忽略，需要显式纳入本次审计记录，否则线上无法复现修改依据。

### Next implementation boundary

1. 保留 `-1009` 失败关闭、连续静态 EDT 和软硬查询分离，不整体回退北理原生。
2. 首先处理全局路线稳定：使用独立地图快照/帧确认，并在上一条路线仍安全时偏好同拓扑路线；局部 MINCO 和最终硬校验继续响应真实动态障碍。
3. 固定单次 MINCO 优化的地图和 TF 快照，避免目标函数在一次求解期间变化。
4. 随后处理旧轨迹目标归属、恢复阈值一致性、真实急停和定位健康失效保护。
5. 最后处理 guide 余量、MINCO 段间硬可行性、共享静态 EDT 和无效参数清理。

以上项目在进入对应实现与实验前均仍为 **NEEDS_FIX**，不得写成已经解决。

### Checkpoint test status

上传检查点前执行：

```bash
PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin \
  /usr/bin/python3 -m pytest sentry_simulation/test/test_simulation_contract.py -q
```

结果为 **32 passed, 11 failed**，因此检查点状态为 **NEEDS_FIX**，不是稳定发布。失败项如下：

- 2027 世界加入后，世界集合、出生点等旧合同断言尚未同步。
- `test_large_tracking_error_really_uses_cold_start` 发现实际代码在大跟踪误差/速度误差日志声明冷启动后仍返回 `HOT_START`，属于需要修复的真实逻辑矛盾。
- `simlation.bash` 的 CRLF 使 `/usr/bin/env bash\r` 失败，属于真实可执行性问题。
- GICP hint recovery、连续重定位配置、Point-LIO 启动形式和静态 EDT 断言与当前源码/配置不一致，需要逐项判断是合同过期还是对应实现缺失，不能直接忽略。
- 使用系统 Python 后，首次测试中由 Miniconda Python 3.13 导致的 `rclpy` 扩展加载失败已排除；最终 11 项失败不含该环境问题。

后续构建与仿真回归必须同时复核这些红项，不能仅凭 action SUCCEEDED 或单场景改善宣称整体通过。
