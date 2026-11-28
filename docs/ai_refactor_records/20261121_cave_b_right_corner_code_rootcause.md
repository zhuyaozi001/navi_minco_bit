# B 右端墙角安全查询与 MINCO 加速度根因记录

## User Intent

用户要求继续排查完整补墙后 B 在右端接近段停顿的原因，区分地图、规划安全语义、优化器和物理执行，不凭现象调参。

## Scope

- 静态检查当前实际生效的 SMAC、TunnelAwareRogQuery、TrajectorySafetyChecker、MINCO 和 YAML。
- 用 `/home/gwood/cave_b_full_stl_wall_20261121/right_b_goal/paths.csv` 重放静态 PGM EDT。
- 本轮不修改代码、参数或地图。

## Explorer Findings

### 1. PGM 低净距没有进入当前硬安全语义

实际链路：

- `smac_planner_2d_simple.cpp:417-428`：costmap 仅对 `NO_INFORMATION` 和 `>=INSCRIBED_INFLATED_OBSTACLE` 硬拒绝；其余高代价格继续由 `isESDFCollision()` 判定。
- `smac_planner_2d_simple.cpp:237-257`：该 ESDF 判定只使用 dynamic query 的 ROG 距离与 `collision_dist=0.30`。
- `trajectory_safety_checker.cpp:78-107`：最终校验同样只硬拒绝 lethal/inscribed 格，再要求 dynamic query 距离大于 0.30；没有读取静态 PGM EDT。
- `map_query_adapters.cpp:495-513`：mask 外直接返回 raw ROG 查询；只有静态非自由格被显式设为 -1，静态低净距白格不会按 EDT 拒绝。
- 启动日志明确警告：`minco_optimizer.prior_esdf_weight`、`prior_safe_dist`、`trajectory_validation.envelope_aware` 没有读取者。YAML 中这些配置及注释不是当前运行行为。

### 2. paths.csv 静态 EDT 重放证据

使用当前完整补墙 PGM、0.05 m 分辨率重放全部路径点：

| source | 轨迹数 | 含静态 EDT<0.30 m | 含 PGM 黑格 |
|---|---:|---:|---:|
| guide | 304 | **304** | 0 |
| candidate | 302 | 268 | 158 |
| accepted | 49 | **33** | 0 |

- 第一条 accepted 已含 15 个低净距点，最小 EDT=0.25 m。
- 最后 accepted 最小 EDT=0.158 m，含 10 个低净距点。
- 这证明“已知静态低净距但无黑格”的轨迹可系统性地通过当前硬校验；不是单帧偶发或 mask 豁免，相关右端点 mask=0。
- ROG 初始未完整观测右端墙面时给出较大距离，车辆接近后代价升高、碰撞拒绝增多，旧轨迹又继续执行到超时，最终形成右端物理接触。

### 3. 车体包络配置未生效

`nav2_sim.yaml` 的注释已正确写出轮组对角半径约 0.387 m，但 `trajectory_validation.envelope_aware=true` 无代码读取者。当前最终校验仍是质心距离，不随 yaw 或轮组形状变化。最后 accepted 转弯起点实际距 STL 墙 0.235 m、最终 GT 距墙 0.084 m，均不能被当前质心/ROG 链路可靠阻止。

### 4. MINCO 加速度不是硬约束

- `minco_optimizer.cpp:302-310` 仅以 `weightAcc * smoothedL1(|a|²-amax²)` 加软惩罚。
- 当前 `penalty_weight_pos=50000`、`penalty_weight_acc=1500`、`penalty_weight_time=100`；位置和时间目标可压制加速度可行性。
- `minco_optimizer.cpp:93-115` 在 L-BFGS 成功、最大迭代或有限 MAXIMUMLINESEARCH 时都会输出轨迹，不要求加速度残差为零。
- `minco_planner.cpp:1792-1807` 最终另以 `1.2*amax=2.4` 采样硬拒绝；因此形成“软优化交付 → 硬验收丢弃”的闭环。
- `time_allocation_iters` 除读取/存储外没有实际使用；已有 `checkMaxAccRate()` 也没有调用者。调该参数或期待优化成功自动保证加速度，均不符合当前代码。
- 本轮 325 次 severe dynamics 全部为加速度超限，约 2.401～3.611 m/s²，速度超限为 0；这不是偶发浮点误差。

### 完整因果链

1. 完整 PGM 已正确表达墙体，全局 SMAC 连通恢复。
2. 但静态 EDT 只体现为部分软代价，ROG 尚未观测完整时，SMAC/MINCO/最终校验可接受低静态净距轨迹。
3. 无生效的朝向包络校验，右端转弯对质心看似可接受，对真实轮组不可行。
4. 车辆执行旧轨迹并在右端墙角受阻。
5. 后续 MINCO 在短路径、高位置代价和时间代价下持续输出加速度超硬门限的候选，无法接替旧轨迹。
6. 旧轨迹超过 MPC 3 秒时效后零速，表现为永久停车。

### Recommended modification boundary

- 首先让静态 EDT 同时进入 SMAC、MINCO 位置代价和最终校验，提供替代路径与优化梯度；不能只恢复事后 veto。
- 在右端等开阔区域使用真实朝向包络，窄洞保留经过验证的局部策略，不能简单全局抬高 collision_dist 封洞。
- 加速度需要实际时间分配/可行性修复或带保证的重试机制，并处理非零边界速度；不能只放宽硬门限或继续堆软权重。
- 上述涉及 C++，实施前需单独获得构建许可。

## Modifier Changes

本轮未修改任何正式代码、参数或地图，仅新增本记录。

## Auditor Review

### Checks performed

- [x] SMAC、动态查询、最终校验实际代码链路
- [x] 启动 NO reader 警告与 YAML 对照
- [x] 全部 guide/candidate/accepted 静态 EDT 重放
- [x] MINCO 软约束、L-BFGS 输出条件和最终硬校验对照
- [x] time_allocation_iters/checkMaxAccRate 读取者检查
- [x] 未执行构建、Git 写操作或仿真参数修改

### Final result

PASS（右端停顿代码根因已闭合）；B 导航仍 NEEDS_FIX，下一步是静态净距/朝向包络和加速度可行性的最小实现与回归。
