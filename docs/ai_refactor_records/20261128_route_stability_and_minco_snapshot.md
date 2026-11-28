# 全局路线稳定、MINCO 快照与冷启动修复改造记录

## User Intent

在北理 2026 MINCO + ROGMap + PGM 主线上，优先处理瞬时 ROG 阻断导致的全局路线振荡和单次 L-BFGS 优化期间地图/TF 非平稳；保留真实动态障碍响应与最终硬安全校验。同步整理文档、建立可回溯 Git 检查点并用 GitHub CLI 上传，不把 action 成功单独视为物理到点。

## Scope

- SMAC 同目标安全路线保持、不同 ROG 快照的动态阻断确认。
- PRIORMAP 下单次 MINCO 及可行性重试使用固定 ROG/TF 快照。
- 修复大跟踪误差/速度误差日志声明冷启动但实际返回 HOT_START 的明确矛盾。
- 增加真实行为单元测试，更新 2027 仿真合同，修复 `simlation.bash` 的 CRLF 启动问题。
- B 洞、移动箱体和 2025/2027 开阔地回归。

## Out of Scope

- 未降低 `collision_dist`，未关闭最终校验，未删除动态障碍，未恢复 `-1009` 接受分支或 B 版 tunnel mask。
- 未把 GT 回灌导航、定位、costmap 或控制器。
- 未在本轮处理 GICP 连续重定位策略、hint recovery 扩展、恢复急停阈值和定位健康到点保护。
- 未宣称 B 洞、动态场景或 2027 全系统已经稳定通过。

## Explorer Findings

- 北理原生已将实时 ROG ESDF 接入 SMAC，每轮重新搜索且没有同目标安全路线保持；后续静态 EDT 和参数调整不是该机制的唯一来源。
- 后续 `dynamic_block_confirmations` 原实现按规划调用累计，无法区分同一地图快照的重复查询。
- 北理原生 MINCO 每次查询读取最新 ROG 快照和 TF，目标函数可在一次 L-BFGS 求解期间变化。
- 仿真合同发现大误差分支日志声明 COLD_START，实际却返回 HOT_START；该问题会使失效热启动继续参与轨迹初始化。
- 主仓库和 `src/simulation` 是不同 Git 仓库，必须分别提交并固定 submodule gitlink。

## Modifier Changes

### 1. SMAC 路线稳定

文件：`smac_planner_2d_simple.cpp/.hpp`

- 同一目标格下，裁剪上一条路径到当前最近点，仅在剩余路径仍满足当前占据与 ESDF 门限时复用。
- 路径失效后保持原 A* 重搜索；新目标、地图/查询或碰撞门限变化会作废旧路径。
- `dynamic_block_confirmations` 改为按不同 ROG `snapshot_sequence` 的连续阻断观测计数，同一快照重复查询不再增加计数。
- 仿真配置设为 2 个快照确认，仅作用于全局 SMAC；MINCO 后最终硬校验不延迟。

### 2. MINCO 单次优化快照

文件：`map_query_adapters.cpp/.hpp`、`planner_mode_context.cpp/.hpp`、`minco_planner.cpp`

- `FrameAwareRogQuery::pinSnapshot()` 从实时 `QueryAdapter` 取得不可变 `MapSnapshot`，创建该轮专用查询。
- 同时固定 planning frame 与 ROG frame 的双向 TF；距离和梯度旋转变换使用同一组固定 TF。
- `ReplanLocal()` 在首次优化前固定快照，后续动力学可行性重试不更换输入。
- 只冻结 PRIORMAP 的 `optimizerQuery()`；SMAC、稀疏连线、ROG 边界、恢复和 Safety Gate 继续读取最新动态查询。EXPLORATION 保持原关系。

### 3. 冷启动与仿真合同

- 大跟踪误差或大速度误差现在真正返回 `PlanningState::COLD_START`。
- `simlation.bash` 恢复 LF，消除 `/usr/bin/env: bash\r`；相关两个合同测试通过。
- 合同同步 2027 世界、出生点、独立 Point-LIO 进程、当前标定值和连续静态 signed EDT 实现。
- 删除冷启动测试中与该测试目的无关的旧 candidate 清理字符串断言，不削弱实际冷启动检查。

### 4. 行为测试与实验配置

- 新增 `test_route_stability_and_snapshot.cpp`：
  - 单快照阻断保持路线、下一不同快照确认后绕行、障碍消失后不来回切回；
  - 固定查询不随实时地图更新改变，重新 pin 后才读取新快照。
- 新增 `route_stability_experiment.yaml`，集中定义 B 洞、路外到路中移动箱体和 2025/2027 开阔地。

## Git Checkpoint and Upload

文档补充与上传前的基线检查点：

- 主仓库：`c1b09c01ea9bcc293ce9422a6ad55a8ce2693b46`
- 仿真仓库：`cba27eaf9187e879edd45eca57b6710e69527d6c`

私有远端：

- https://github.com/zhuyaozi001/navi_minco_bit
- https://github.com/zhuyaozi001/nav-simulation

上传时排除了纯 LF/CRLF 噪声、`__pycache__` 和中间地图。主仓库公开上游对象通过 GitHub 官方远端分批上传，临时 `upload-bootstrap` 分支已删除；最终 master 保留原始北理基线 SHA 和正式增量提交。

## Experimental Results

### Build and static checks

- `minco_planner` Release 构建通过，只有既有 ROG 头文件警告。
- `colcon test`：`Summary: 9 tests, 0 errors, 0 failures`。
- 新增两个行为 GTest 均通过。
- XML/YAML 解析、Python `py_compile`、scoped `git diff --check` 通过。
- `simlation.bash` 两个 preflight 合同测试通过。
- 仿真合同由最初的 32 passed/11 failed 改善为 **41 passed/2 failed**。剩余两项均与 GICP 有关：当前源码没有测试所期待的 hint recovery 扩展实现；当前连续重定位配置与测试注释中的预期不一致。未通过修改测试把这两项隐藏。

### B 洞首轮：路线稳定但任务失败

数据：`/home/gwood/route_stability_20261128/b_run1/right_b_goal`

- 125 组 guide 仅 4 次路径变化，主要表现为车辆前进后的剩余路径裁剪，未复现原先直行/绕行高频往返。
- 仍 TIMEOUT，175 次最终校验失败，GT 最近距 B 0.823 m；后期出现物理真值飞出，因此该轮不能用于证明过洞。
- 结论：路线保持减少振荡，但软 MINCO 与最终硬校验、冷启动和定位问题尚未闭环。

### B 洞冷启动修复后

数据：`/home/gwood/route_stability_20261128/b_after_cold_fix/right_b_goal`

- action SUCCEEDED，GT 最终及最近距 B **0.2246 m**。
- SMAC open-set exhausted 为 0；最终校验失败 23 次，较首轮 175 次明显下降。
- 7 组 guide 有 3 次路径变化，未出现物理飞出。
- 末端 GT 速度仍约 0.711 m/s，不能将 action 成功解释为已经停稳。
- 单次改善不能排除运行间差异；重复实验结果见下节。

### B 洞同构建重复

数据：`/home/gwood/route_stability_20261128/b_after_cold_fix_repeat/right_b_goal`

- 同构建第二轮 TIMEOUT，190 次最终校验失败、168 次 SMAC open-set exhausted。
- GT 最近距 B 0.8264 m，最终距 B 1.1476 m；后期估计位姿严重漂移，最大估计-GT 误差约 80.5 m。
- 162 组 guide 仅 3 次路径变化，路线振荡仍受控，但任务活性完全未得到保证。
- 结论：前一轮 0.2246 m 成功只是有利样本，不能据此宣称冷启动或路线稳定已经修复 B 洞；B 洞可重复性 **FAIL**。

### 强制动态障碍：路外到路中

数据：`/home/gwood/route_stability_20261128/obstacle_off_to_on/2027_obstacle`

- 箱体从路外移到原直行路线中央后，candidate 距箱体中心由约 0.07 m 增至约 0.75 m，随后 guide 距箱体约 0.81 m，证明动态绕行没有被路线保持吞掉。
- 该轮仍 TIMEOUT，49 次最终校验失败、9 次 SMAC open-set exhausted，最大定位误差约 9.97 m。
- 结论：动态响应存在，但任务失败；不能用该轮宣称全场景通过。

### 2027 开阔地

数据：`/home/gwood/route_stability_20261128/open_2027/2027_open`

- action SUCCEEDED，GT 最终距目标 **0.3395 m**，满足本轮 0.35 m 距离门限；最终校验失败 0。
- 最大定位误差约 0.355 m，末端 GT 速度约 1.27 m/s。
- 距离指标改善，但停止闭环仍未通过。

### 2025 开阔地

数据：`/home/gwood/route_stability_20261128/open_2025/2025_open`

- action SUCCEEDED，GT 最终距目标 **0.2358 m**，最大定位误差约 0.162 m。
- 末端 GT 速度约 0.262 m/s，cmd_speed 为 0，最终校验失败 0。
- **PASS**，未发现基本搜索和跟踪回归。

## Auditor Review

- 保留最新动态 Safety Gate，不用全局快照替代安全校验。
- 不用降低碰撞门限、关闭动态障碍或接受优化失败状态制造成功。
- 路线变化次数、动态障碍距离、GT 到点和速度分别判读，未将 action SUCCEEDED 单独视为通过。
- 当前改造记录包含所有失败场景和剩余合同红项。

## Final Result

路线稳定和 MINCO 快照实现及单元测试 **PASS**；2025 开阔地 **PASS**。B 洞出现一次物理到点改善，动态绕行机制存在，但 B 可重复性、动态任务、2027 停止闭环和两项 GICP 合同仍 **NEEDS_FIX**。

下一步：

1. 复核 B 洞重复结果，区分冷启动修复、路线稳定和运行间差异。
2. 增加定位健康与停止闭环，避免估计到点但 GT 仍高速运动时提前成功。
3. 继续处理 MINCO 正常软解与最终硬校验冲突，不单纯放大权重。
4. 明确 GICP hint recovery 的实现缺失及连续重定位配置合同，再进行定位专项回归。
