# MINCO 洞穴管状通道距离场改造记录

日期：2026-11-20  
前置记录：`20261120_tunnel_centerline_esdf.md`  
后续修复：`20261120_tunnel_corridor_continuous_boundary.md`（距离/梯度连续性；本文公式为该轮历史实现）  
状态：**NEEDS_FIX（构建通过；B/C 未生成候选轨迹且车辆未移动，开阔地严格验收未通过）**

## User Intent

继续解决首轮验证暴露的问题：SMAC 已不再封洞，但 MINCO 候选轨迹约 90% 点偏离单格 mask，部分进入低净空/黑格，导致 B 持续碰撞校验失败。不能扩大 mask 包含黑格，不能删除最终校验或降低全局安全距离。

## Root cause boundary

首轮数据证明：

- mask 内局部 ESDF 调整已使 B 的 SMAC 目标拒绝和 open exhausted 降为 0；
- 主 MINCO 仍只看原始/局部调整后的距离，不具备通道几何约束；
- 单格 mask 对优化轨迹没有足够的几何吸引，优化器可以离开通道；
- 后期定位漂移产生超过 1 m 的偏离，不属于本轮可通过地图修复的问题。

本轮运行后需要进一步收紧结论：B/C 没有生成 candidate/guide，不能把这轮 validation=0 归因于管状场有效，更不能据此宣称过洞成功。

## Modifier Changes

### 管状距离场

在 `TunnelAwareRogQuery` 构造时，根据 210 格 mask 建立两遍 chamfer 距离场。查询时同时给出：

- 当前位置到中心线的近似距离 `d`；
- 指向中心线的单位梯度。

在中心线 `4 × corridor_radius` 范围内，正 ESDF 查询使用管状距离：

```text
0 <= d <= radius:
  distance = esdf_distance - d

radius < d < 4*radius:
  distance = (esdf_distance-radius) * (4*radius-d) / (3*radius)

d >= 4*radius:
  保持原始 ROG 查询
```

当前参数：

```yaml
esdf_distance: 0.46
corridor_radius: 0.15
```

因此：

| 位置 | 管状距离 | 行为 |
|---|---:|---|
| 中心线 | 0.46 m | 高于 MINCO safe_dist=0.45，无位置惩罚 |
| d=0.10 m | 0.36 m | 硬校验可过，软代价把轨迹拉回中心 |
| d=0.15 m | 0.31 m | 仍高于 collision_dist=0.30 |
| d=0.20 m | 0.276 m | 硬校验拒绝，优化梯度指向中心线 |
| d=0.60 m | 影响边界 | 之外恢复原 ROG 查询 |

SMAC、MINCO 和最终轨迹校验仍共享同一适配器，语义一致。

### 安全条件保持不变

管状场只在以下条件成立时替换距离：

- 原始 ROG 查询成功且有限；
- 原始距离严格大于 0；
- 当前静态 costmap 格为 free；
- 当前位置处于中心线影响范围内。

查询失败、ROG 实体占据/非正距离、静态非自由格均保持原判定。

### 配置约束

新增 `priormap.tunnel_mask.corridor_radius`，启动时要求：

```text
esdf_distance > max(safe_dist, collision_dist)
esdf_distance - corridor_radius > collision_dist
corridor_radius > 0 且有限
```

启动日志增加 `corridor_radius` / `tunnel_radius`。

### 构建修复

首次构建在 `corridorDistance()` 的 Eigen 三目表达式失败：`NegativeReturnType` 与 `ConstantReturnType` 类型不同。仅将该表达式改为等价 `if/else`，没有改变距离场或梯度公式。

### 文件

- `src/navigation/minco_planner/include/minco_core/components/map_query_adapters.hpp`
- `src/navigation/minco_planner/src/minco_core/components/map_query_adapters.cpp`
- `src/navigation/minco_planner/include/minco_core/components/planner_mode_context.hpp`
- `src/navigation/minco_planner/src/minco_core/components/planner_mode_context.cpp`
- `src/navigation/minco_planner/src/minco_core/minco_planner.cpp`
- `src/navigation/minco_planner/README.md`
- `src/simulation/sentry_simulation/config/nav2_sim.yaml`
- `src/simulation/sentry_simulation/test/test_simulation_contract.py`

PGM 与 210 格 mask 本轮未改变。

## Auditor Review

### Static checks

- Python AST、YAML 和 `git diff --check` 通过。
- tunnel 契约测试通过。
- 数值剖面检查：中心 0.46、半宽 0.31、半宽外低于 0.30、影响边界外恢复 raw。
- B/C 距中心线 0；A 约 0.70 m，开阔地目标约 2.5 m，均不在 0.60 m 影响范围。
- 原 PGM/mask 校验和复核通过。

### Build

用户明确授权本次构建。工作命令：

```bash
env -i HOME="$HOME" USER="$USER" LOGNAME="$USER" \
  PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin" \
  LANG="${LANG:-C.UTF-8}" bash -c 'set -o pipefail; source /opt/ros/humble/setup.bash; MAKEFLAGS=-j1 colcon build --symlink-install --executor sequential --parallel-workers 1 --packages-select minco_planner --cmake-args -DCMAKE_BUILD_TYPE=Release'
```

- 首次：上述 Eigen 类型错误，退出码 2；属于本轮新代码的编译错误。
- 修复后：`Finished <<< minco_planner [57.5s]`，退出码 0。
- 日志：`/tmp/minco_planner_tunnel_corridor_build_20261120.log`。
- `install/minco_planner/lib/libminco_planner.so` 已确认包含 `priormap.tunnel_mask.corridor_radius`、`tunnel_radius` 和 `TunnelAwareRogQuery`。
- 编译输出仍有 ROG 头文件的未使用参数/类型限定符警告，不是本轮新增的构建失败。

### Runtime results

数据根目录：`/home/gwood/cave_experiment_20261120_tunnel_corridor`。所有轮次均保留，不以 action 状态单独判定成功。

| 场景 | action | candidate/guide 点 | MINCO validation | GT 距目标最终值 | 最大定位锚定误差 | 结论 |
|---|---|---:|---:|---:|---:|---|
| B | TIMEOUT | 0/0 | 0 | 3.3406 m | 0.2252 m | 车辆原地不动，未验证过洞 |
| C | TIMEOUT | 0/0 | 0 | 1.5711 m | 0.0269 m | 车辆原地不动，未验证过洞 |
| 开阔地 | SUCCEEDED | 3164/2748 | 0 | 0.4552 m | 0.2073 m | action 成功但严格 GT 验收失败 |

补充指标：

- B 的 GT 总位移约 0.000038 m，最大采集 cmd_speed=0；SMAC open exhausted/not traversable 均为 0。
- C 的 GT 总路程约 0.00324 m，最大采集 cmd_speed=0；SMAC open exhausted/not traversable 均为 0。
- B 上一版基线为 22 次 validation、GT 距目标 2.282 m。本轮 validation=0 发生在没有任何候选轨迹的情况下，因此不是改善证据。
- C 上一版为 action SUCCEEDED、GT 距目标 0.536 m 的假成功；本轮甚至未开始运动，不能判为改善。
- 开阔地估计位置距目标 0.2559 m，而 GT 距目标 0.4552 m；`path_est/path_gt=1.0933`。日志另有 15 次目标格 ESDF=0.258 m、低于 0.30 m 的拒绝。
- 开阔地 guide/candidate 共 5912 点，最近 mask 中心线距离分别约 2.465 m/2.449 m，0 个点进入 0.60 m 影响范围。本轮开阔地路径没有受到管状场直接作用。

### Issues found

1. B/C 均反复向 controller 传递 `createPlan()` 的“起点+终点”占位 Path，但没有 candidate/guide、没有实际速度且车辆不动；需要继续定位全局路径到局部 seed/MINCO 的提前退出分支及占位路径合同。
2. 当前日志不足以区分 B/C 是局部 seed 稀疏化失败、优化器提前退出还是其他状态分支；不得凭 validation=0 猜测根因。
3. 开阔地仍出现估计到点与真实到点不一致；管状场不能修复定位或路径合同问题。

### Risks

- chamfer 距离为栅格近似，梯度在中心线拐角和等距分界处可能不平滑。
- 影响边界存在局部通道语义切换；最终硬校验仍负责拒绝不合规轨迹。
- 原始 ROG 非正距离或查询失败会退出 mask 特判；影响边界外恢复 raw，仍可能引起重规划语义变化。
- 管状场不能修复 Point-LIO/GICP 漂移或 `createPlan()` 占位路径假成功。

## Final result

**NEEDS_FIX**

代码已在修复一个编译类型错误后成功构建并加载，但运行验收失败。B/C 没有产生可用于评价中心线吸引效果的候选轨迹，开阔地真实到点误差 0.455 m。下一步应先补采/定位局部规划提前退出原因及路径合同，不继续扩大 mask、降低全局阈值或删除最终校验。

版本快照：`/home/gwood/navigation_versions/20261120_tunnel_corridor_field`。
