# B 洞全局路线振荡根因调查记录

## User Intent

从失败数据深入调查 B 洞全局轨迹反复换向的原因，区分北理原有机制、后续静态 EDT/参数修改、ROG 分类、MINCO、物理阻滞和定位漂移。GT 只用于评估，不回灌导航；不靠 GUI 猜测，不继续堆 MINCO 实验补丁。

## Scope

- 对比有限 L-BFGS 线搜索版本的一成一败两轮 B 数据。
- 临时在 SMAC 成功路径变化时记录旧/新路线净距、硬格数量、软代价、障碍源梯度。
- 使用静态 PGM、碰撞 STL 和 ROG 探针交叉核对。
- 本轮只做根因调查，不改变正式导航行为。

## Out of Scope

- 未调整 `collision_dist`、ROG 分类阈值、ESDF 权重或安全校验门限。
- 未加入全局路径稳定机制，未宣称 B 已修复。
- 未把 action 成功单独视为物理过洞。

## Explorer Findings

### 1. 最早异常先于物理阻滞和定位漂移

历史对照：

- 成功：`/home/gwood/bit_static_edt_frame_20261128/b_finite_linesearch_retry/right_b_goal`
- 失败：`/home/gwood/bit_static_edt_frame_20261128/b_finite_linesearch_retry_repeat1/right_b_goal`

失败轮目标后约 1.62 秒，全局 guide 从长度约 6.68 m 的直接路线变成约 9.16 m 的绕行，MINCO 同期改为向左上方运动。之后在 2.48、2.88、3.27、6.31、9.34 秒附近继续往返切换。

车辆最接近 B 时 GT 为 `(12.86031,14.00992,-0.05735)`，距目标 1.61538 m，仍在平地。定位误差在 6.76 秒才首次超过 0.25 m，9.03 秒超过 0.50 m，后期才超过 2 m。第一次 Smac open-set exhausted 在约 17.45 秒才出现。

结论：全局 guide 换向是首个已证实异常；坡面阻滞、定位漂移和大量 Smac 失败是后续结果，不是首轮诱因。

### 2. 北理原机制与后续放大部分

北理根仓库 `HEAD=8288b75` 已包含：

- SMAC 使用静态 costmap 提供全局占据；
- `setESDFQuery(mode_context_->dynamicQuery())` 将实时 ROG ESDF 同时用于全局硬净距和可选软代价；
- 每次从当前位置重新搜索，没有全局同拓扑保持机制。

仿真仓库原始 `HEAD=be40e3d` 已启用 `use_esdf_cost=true`，原参数为 `collision_dist=0.20`、ESDF weight 1.0、max cost 0.5。

当前工作区改为 `collision_dist=0.30`、weight 3.0、max cost 2.0，并新增静态 EDT 与 ROG 距离取 min。这些后续改动提高了硬拒绝范围和软代价敏感度，但“瞬时 ROG 参与全局选路”不是新引入的。

### 3. 换向由瞬时硬拒绝触发，不是软代价重排

临时诊断数据：

- `/home/gwood/bit_static_edt_frame_20261128/b_route_diagnostic_run2/right_b_goal`
- `/home/gwood/bit_static_edt_frame_20261128/b_route_diagnostic_run3/right_b_goal`
- `/home/gwood/bit_static_edt_frame_20261128/b_route_gradient_run5/right_b_goal`

run2 中，旧直接路线出现 5 个硬格，最小净距 0.2742 m，SMAC 改为绕行；约 0.34 秒后，直接路线恢复最小净距 0.3000 m、硬格为 0，再次成为新路线。

run3 中，6 个硬格位于：

- `(12.525–12.675,13.875)`；
- `(12.975–13.025,13.925)`。

这些点的静态 PGM EDT 为 0.300–0.361 m，全部满足 0.30 m 门限；同一时刻动态查询只有 0.274–0.286 m。静态 EDT 在轮内不变，因此旧路线从合格变为硬拒绝只能来自 ROG 动态部分。

run5 中，另一次直接路线出现 11 个硬格，最小净距 0.1273 m；ESDF 梯度反推障碍源集中在约 `(12.95,13.80)`。约 0.24 秒后，直接路线重新恢复为硬格 0。

结论：初始换向是 ROG 瞬时硬阻断出现/消失导致的全局拓扑切换，不是 ESDF 软代价在两条均合法路线之间择优。

### 4. 障碍源对应真实 STL 门楣/立面，语义随观测统计变化

对碰撞 STL 按模型 pose 变换后，障碍源附近存在竖直面板：

- `x≈12.8987217`；
- Y 范围约 `13.5628–14.3651`；
- 底、顶 Z 约 `0.1835/0.2806 m`；
- 法向近似 `(-1,0,0)`。

这说明 ROG 看到了真实几何，不是完全无中生有的点。但 PGM 将该区域作为可通过区域，ROG 需要在“上方结构/隧道”与“实体墙”之间正确分类。

run3 的 A 柱分类时间线：

1. `HOLLOW_TUNNEL`：H=0.25，垂直占据率 0.20；
2. `SOLID_VERTICAL_WALL`：H=0.20，占据率 1.00；
3. `SOLID_VERTICAL_WALL`：H=0.30，占据率 0.83；
4. `AMBIGUOUS_OCCUPIED`：H=0.40，占据率 0.63；
5. `HOLLOW_TUNNEL`：H=0.40，占据率 0.25。

当前分类边界：

- H≤0.15：THIN_SURFACE，PASSABLE；
- H≥0.17 且占据率≥0.70：SOLID_VERTICAL_WALL，OCCUPIED；
- 0.24≤H≤0.60 且占据率≤0.60：HOLLOW_TUNNEL，PASSABLE。

雷达视角和遮挡变化会改变同一 XY 柱的最高/最低占据体素及垂直占据率，使类别跨越这些边界。问题不是单一阈值永远错误，而是瞬时分类输入本身变化，并被全局规划立即放大。

### 5. 单帧变化为何直接变成全局换向

当前配置：

- `hysteresis_enable: false`；
- `obstacle_hold_time: 0.0`；
- `denoise_occ_max: 0`。

`projection_layer.cpp` 中 OCCUPIED 默认立即进入，清除滞回又未启用；瞬时 OCCUPIED/PASSABLE 可直接反映到 ESDF。SMAC 每轮重新以此硬拒绝全局格子，没有要求连续多帧确认，也没有保持上一条仍合法的同拓扑路线。MINCO 只是跟随新的 guide。

完整因果链：

```text
门楣/立面真实存在，且 PGM 与 ROG 对可通过语义不同
→ 视角/遮挡改变柱的 H 和垂直占据率
→ ROG 在 OCCUPIED 与 PASSABLE 间瞬时切换
→ ESDF 硬阻断出现/消失
→ SMAC 全局拓扑在直行与绕行之间切换
→ MINCO 轨迹反复换向
→ 车辆走平地区域时已来回运动，随后才阻滞和定位漂移
```

## Modifier Changes

临时增加过 SMAC 路线诊断，构建通过并采集 run1–run6。run1 发现 SMAC 内部路径为终点到起点，旧路线裁剪方向错误，该轮旧路线统计未用于结论；修正后使用 run2–run6。

调查结束后已从以下快照恢复 SMAC 头文件和实现，临时诊断不留在正式源码：

`/home/gwood/navigation_versions/20261128_global_route_diagnostic_before`

未修改正式参数、地图、Point-LIO、MPC 或车模。

## Auditor Review

### Checks performed

- [x] 一成一败历史数据时间线对齐
- [x] 北理根仓库与仿真仓库 Git 基线只读核对
- [x] SMAC 硬拒绝和软代价分项记录
- [x] 静态 PGM EDT 与动态 ROG 距离对照
- [x] 碰撞 STL 几何核对
- [x] ROG 类别、H、占据率和 ESDF 梯度交叉核对
- [x] 临时诊断恢复，未执行 Git 写操作

### Issues found

- F 探针专项 run6 没有复现路线变化，不能用该轮证明 F 在换向时为 OCCUPIED；结论来自 run2/run3/run5 的硬格与梯度，以及 run3 的邻近柱分类时间线的交叉证据。
- 尚未用受控实验验证哪种稳定机制既能消除全局振荡，又能保留真实动态障碍响应。

### Recommended modification boundary

优先在全局选路层处理“瞬时 ROG 硬阻断”：比较连续帧确认或上一条同拓扑路线保持，局部 MINCO 与最终安全校验保持原硬门限。不要通过降低 `collision_dist`、关闭最终校验或单纯放大 ESDF 软代价掩盖问题。

ROG 分类本身也需要后续独立改进：当前仅用柱 H 和垂直占据率表达隧道，未直接表达低矮车对上方结构的绝对净空。不能仅靠继续微调 0.15/0.17/0.24 阈值宣称通用修复。

### Final result

根因调查 PASS；B 导航仍 NEEDS_FIX。下一步是受控实现并验证全局路线稳定机制，再重复 B、2025 开阔地和 2027 开阔地回归。
