# 连续洞穴中心线与局部 ESDF 语义改造记录

日期：2026-11-20  
范围：`minco_planner` 查询适配器、2027 tunnel mask、地图生成器与现有契约测试  
状态：**NEEDS_FIX（构建与首轮运行完成；SMAC 前端已解除，MINCO/真值验收仍未通过）**

## User Intent

修复“洞并非被直接分类为 OCCUPIED，而是 FREE/PASSABLE 后因侧壁 ESDF 净距不足，被 SMAC/MINCO 间接封死”的问题。不能简单降低全局 `collision_dist`，不能重开真实墙体，A/B/C 仍需以定位健康和 Gazebo 真值验收。

## Scope

- 核实并替换 2027 tunnel mask。
- 让同一洞穴语义贯通 SMAC、MINCO 优化与最终轨迹校验。
- 保留静态 PGM/costmap 和 ROG 实体占据的双重安全约束。
- 同步地图生成器、参数文档和现有测试。

## Out of Scope

- 不修改全局 `safe_dist=0.45`、`collision_dist=0.30`。
- 不修改 ROG 分类阈值、Point-LIO、GICP、MPC 或路径合同。
- 不把 A 点光源强行设为合格车辆中心目标。
- 不宣称已经实现完整朝向感知包络或物理过洞。

## Explorer Findings

### 旧 mask 不连续

旧 `rmuc_2027_tunnel.pgm`：

- 与 PGM 同为 583×324、0.05 m、origin=(0,0,0)；
- 仅 28 个白格，分为 4 段、每段 7 格；
- 所有白格均位于 PGM 白区；
- 右侧 AB 只覆盖 B 附近小段，A 完全不在 mask 内；
- 不能表达入口—洞心—出口的连续通道，直接使用只会移动失败点。

### 点光源不等于车辆中心

A `(12.9679,14.1371)` 距 PGM 黑格只有 0.25 m，不满足当前 0.30 m 车辆中心门限。B/C 与出生侧点在静态 PGM 腐蚀后存在合法路线，因此不能为了经过 A 而开通低净空区域。

A 保留为 ROG 诊断探针，不作为本轮必须压过的导航中心。

### 共用查询入口

`PlannerModeContext` 在 PRIORMAP 下构造 `FrameAwareRogQuery`，并分发给：

- SMAC/A* 动态 ESDF 查询；
- MINCO 位置软代价；
- `TrajectorySafetyChecker` 最终校验；
- corridor/recovery 等现有查询。

在此增加装饰器，可避免分别修改各算法造成语义再次分裂。

### 必须保留的拒绝条件

局部距离调整只允许在以下条件同时成立时发生：

1. ROG 查询成功且距离有限；
2. 原始 ESDF 距离严格大于 0；
3. 位置位于 mask 白色中心线路线；
4. 当前全局 costmap 对应格仍为 `isFree()`。

因此：

- 查询失败仍按原状态处理；
- ROG 实体占据/负距离不被豁免；
- PGM 黑格、未知或致命膨胀格不被豁免；
- mask 外保持原始 ESDF。

## Modifier Changes

### 1. `TunnelAwareRogQuery`

新增于：

- `include/minco_core/components/map_query_adapters.hpp`
- `src/minco_core/components/map_query_adapters.cpp`

它包装 `FrameAwareRogQuery`，其余 MapQueryInterface 方法原样委托。核心语义：

```cpp
result = raw_->query(pos);
if (result.ok && isfinite(result.distance) && result.distance > 0.0 &&
    centerline_mask.contains(pos) && static_map->isFree(pos)) {
  result.distance = std::max(result.distance, tunnel_esdf_distance_);
}
return result;
```

`PlannerModeContext` 在 mask 启用时把该适配器分发给全部现有消费者。

### 2. 配置真实性与失败关闭

`minco_planner.cpp` 现在实际读取：

- `priormap.tunnel_mask.enable`；
- `yaml_path`；
- `pgm_path`；
- 新增 `esdf_distance`。

启动时验证：

- YAML 路径非空；
- ESDF 距离为正且有限；
- mask 非空；
- 仅允许 PRIORMAP；
- mask 宽高、分辨率、origin、yaw 与全局 costmap 一致；
- 所有 mask 格在当前 costmap 中均为 free；
- `esdf_distance` 必须同时大于 MINCO `safe_dist` 和硬 `collision_dist`。

任一条件失败会明确让 configure 失败，不静默伪装成功。

启动日志新增：

```text
tunnel_mask active: cells=210 esdf_distance=0.460
effective config: ... tunnel_mask=1 tunnel_cells=210 tunnel_esdf=0.460
```

“无读取者”告警中移除 `priormap.tunnel_mask.*`。

### 3. 连续 mask

部署的新 mask 有 210 格，由四条独立路线组成：

| 路线 | 起点 | 终点 |
|---|---|---|
| 右侧 AB 侧 | (11.0,14.0) | B (14.2218,14.8793) |
| AB 对侧 | (17.0,2.0) | (13.7782,1.1207) |
| C 侧 | (11.0,2.7) | C (9.4293,2.6575) |
| C 对侧 | (17.0,13.3) | (18.5707,13.3425) |

路线搜索约束：

- 每格静态 PGM 距离场≥0.30 m（含 1e-9 数值容差）；
- 禁止从两个受阻正交格之间斜穿；
- 每条路线独立搜索，不假设人工修订后的 PGM 完全中心对称；
- 不重开任何黑格。

旧 28 格 mask 备份：`/home/gwood/rmuc_2027_tunnel_28cell_backup.pgm`。

### 4. 可复现生成器

`gen_pgm_from_stl.py` 中旧的“7 格横/纵段腐蚀”已替换为上述连续路线搜索。若路线端点净空不足、静态不连通、试图穿黑格或输出为空，生成器直接报错。

用当前 PGM 执行生成器中的真实路线函数，输出与部署 mask 逐像素一致。

### 5. 配置、测试与文档

- `nav2_sim.yaml`：移除无读取者的 `cost: 200`，改为 `esdf_distance: 0.46`。
- `test_simulation_contract.py`：检查 210 格、零黑格重开、四条路线连通、生成器关键规则和 launch 注入。
- `minco_planner/README.md`：补充查询语义及 safe/collision/tunnel 距离关系；删除未实现时间屏障的旧描述。
- `HANDOFF.md`：更新 tunnel mask 当前实现状态。

### Behavior preserved

- 全局 ESDF、ROG 分类和 PGM 主地图不变。
- 普通墙体、mask 外区域和查询异常不变。
- topic/frame/QoS、SMAC 搜索、MINCO 求解器、MPC 和场地边界不变。
- 其他 world 默认 `tunnel_mask.enable=false`，行为不变。

### Behavior intentionally adjusted

- 连续 mask 内的正侧壁 ESDF 距离最低解释为 0.46 m，使 SMAC、MINCO 和最终校验不再互相否决同一已验证路线。
- A 不再被当作必须通过的车辆中心；合法静态路线绕开该低净空点。

## Auditor Review

### Checks performed

- [x] Python AST、YAML、shell 语法通过。
- [x] `git diff --check` 通过。
- [x] 目标契约测试单独运行 PASS。
- [x] mask=210 格，黑格重开=0，最小静态净空=0.30 m。
- [x] 四条路线连通测试通过。
- [x] 生成器输出与部署 mask 逐像素一致。
- [x] 检查适配器在 PlannerModeContext 中被所有现有查询消费者共享。
- [x] `minco_planner` 单线程构建通过（56.5 s），日志 `/tmp/minco_planner_tunnel_esdf_build_20261120.log`。
- [x] 启动确认 `dynamic_query=TunnelAwareRogQuery`、`tunnel_cells=210`、`tunnel_esdf=0.460`。
- [x] A/B/C/开阔地首轮运行与真值分析完成；B/C/开阔地均未取得物理 PASS，后续 MINCO 轨迹诊断进行中。

### Existing test baseline

全量 `test_simulation_contract.py` 仍有原有 14 个失败，另有此前 `spawn_*` launch 接口与旧测试上下文不一致导致的 1 个错误。目标 tunnel 测试通过；本轮未处理无关旧测试漂移，不能宣称全仓测试通过。

### Runtime verification round 1

构建通过，启动日志确认 `TunnelAwareRogQuery`、210 格和 0.46 m 均真实生效。数据目录：`/home/gwood/cave_experiment_20261120_tunnel_esdf`。

| 场景 | 前端/优化器结果 | GT 与判定 |
|---|---|---|
| A 负向对照 | A 仍持续报告 ESDF<0.30，未被 mask 全局放开 | 后期锚定误差 18.040 m，整轮不作通过证据 |
| B | SMAC 目标拒绝=0、open exhausted=0；但 22 次 MINCO collision validation | TIMEOUT，GT 距 B 最小/最终 2.282 m，FAIL |
| C | MINCO validation=0，目标拒绝降至 7 次 | action SUCCEEDED，但 GT 距 C 0.536 m、估计距 0.226 m，假成功/FAIL |
| 开阔地首轮 | action SUCCEEDED，1 次 validation、2 次目标拒绝 | GT 距目标 0.690 m，err_end=0.461 m，FAIL |
| 开阔地复跑 | action SUCCEEDED，3 次 validation、19 次目标拒绝 | GT 距目标最终 0.245 m，但 err_end=0.486 m、路程比 1.12，严格验收仍 FAIL |

开阔地复跑目录：`/home/gwood/cave_experiment_20261120_tunnel_esdf_open_repeat`。两轮都保留，未以到点距离单项或 action 判 PASS。mask 远离开阔地且 mask 外查询逻辑未改，当前失败形态与既有定位失真一致，但本轮没有取得正常导航严格 PASS。

B 的前端结果证明局部 ESDF 适配器解决了原来的 SMAC 封洞；但整个过洞仍未通过。

### Candidate path diagnosis

扩展采集器保存 `/minco_candidate_path_vis` 和 `/astar_path_vis` 到 `paths.csv`。B 专项数据：

`/home/gwood/cave_experiment_20261120_tunnel_paths/right_b_goal`

- candidate 27651 点，guide 64937 点；
- 定位健康早期，guide 离 mask 最大约 0.11 m；
- candidate 约 90% 点不在单格 mask 上，最大偏离约 0.35 m；
- 部分 candidate 进入静态净空<0.30 m，个别进入 PGM 黑格；
- 后期定位漂移时偏离超过 1 m，不能用 mask 扩大掩盖。

因此不能简单把 mask 扩大成包含所有候选轨迹，也不能把碰撞校验删掉。下一根因是主 MINCO 缺少与该洞穴语义一致的通道硬约束/有效中心线吸引。

逐 Path 统计保存在 `path_mask_analysis.csv`。后续若继续，应实现并验证主优化通道约束，同时独立处理路径合同与定位失真。

### Risks

- 实跑已证实单格 mask 会被 MINCO 平滑轨迹偏离，主优化需要通道约束而不是更宽的事后豁免。
- 当前实现是“静态已验证中心线上的局部距离语义”，不是完整朝向感知碰撞体求解。
- 定位漂移会使 map/ROG 错位，mask 无法修复错误定位。
- action 占位路径合同仍可能制造假成功，必须保留 GT 和日志判据。

## Final result

**PARTIAL_EFFECT；系统 NEEDS_FIX**

构建、首轮 A/B/C/开阔地回归和 B 候选轨迹诊断均已完成。SMAC 前端封洞已解除，B 的搜索/目标拒绝降为 0，C 的 MINCO 校验失败降为 0；但 B 仍有 22 次 MINCO 碰撞拒绝，B/C 和开阔地严格真值验收均未通过。

当前不能宣称过洞完成。下一步是主 MINCO 通道约束，并独立处理路径合同与定位健康；不得通过扩大 mask 包含黑格、删除最终校验或降低全局安全距离制造通过。
