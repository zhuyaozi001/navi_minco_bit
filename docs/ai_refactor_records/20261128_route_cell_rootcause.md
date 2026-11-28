# B 洞路线硬格与在线障碍源根因调查

## User Intent

继续解释绝对净空分类后 B 洞仍失败的原因。不得只凭 A/B 探针或 action 判断，直接记录 guide 换路时的硬格和 MINCO candidate 碰撞点，区分垂直语义、横向净距、静态地图与在线 ROG。

## Scope

- 扩展 ROG 高度诊断点云附加字段。
- 扩展 `tools/nav_acceptance/cave_experiment.py`，记录 guide/candidate 硬格和最近动态障碍源。
- 运行 B 洞并对照静态 PGM EDT。
- 不改变 SMAC、MINCO、碰撞阈值或规划行为，净空实验仍默认关闭。

## Modifier Changes

- `/rog_map/layer_height_delta` 保留原 `x/y/z/intensity`，新增 `ground_z`、`ceiling_z`、`vertical_clearance`、`body_occupied/free/unknown` 字段。
- 采集器按栅格缓存点云，避免逐路径点遍历整张云。
- 新增 `route_cells.csv`：只记录 ESDF 低于 0.30 m、ROG OCCUPIED 或全局致命代价的 guide/candidate 点。
- 记录最近 `/rog_map/layer_value_dynamic` mask=0 源及其分类。
- 修改前快照：`/home/gwood/navigation_versions/20261128_route_cell_diagnostics_before`。
- 首次诊断构建的 `PointCloud2.clear()` API 错误已改为默认构造赋值；最终 `rog_map`、`minco_planner` 构建通过，7 个分类测试通过。

## Experimental Results

### 1. guide 硬格不是 OCCUPIED，而是在线净距不足

数据：`/home/gwood/vehicle_clearance_20261128/b_route_cells/right_b_goal`。

该轮 action `TIMEOUT`，有 79 次轨迹校验失败。`route_cells.csv` 中 guide 只有 9 个硬格，全部位于：

```text
x = 12.675–13.075 m
y = 13.925 m
```

9 个点的分类全部 FREE/PASSABLE，无 OCCUPIED；ROG ESDF 为 `0.200–0.283 m`，低于 `collision_dist=0.30 m`。因此当前硬阻断不是“路线格被分类为墙”，而是“路线格周围的在线障碍源使 ESDF 低于门限”。

### 2. 同一位置静态 PGM 净距明显更大

使用 `rmuc_2027.pgm` 的真实 0.05 m 栅格做 EDT，对上述 9 个点逐一查询，静态净距均为 `0.350 m`：

| 路线点 X(m) | ROG ESDF(m) | 静态 PGM EDT(m) |
|---:|---:|---:|
| 12.675 | 0.283 | 0.350 |
| 12.725 | 0.250 | 0.350 |
| 12.775 | 0.224 | 0.350 |
| 12.825 | 0.206 | 0.350 |
| 12.875 | 0.200 | 0.350 |
| 12.925 | 0.206 | 0.350 |
| 12.975 | 0.224 | 0.350 |
| 13.025 | 0.250 | 0.350 |
| 13.075 | 0.283 | 0.350 |

这证明 PGM 在该段本来满足 0.30 m 门限，是在线 ROG 将净距额外压低约 0.15 m。查询层取静态和在线距离的较小值后，通道被压成硬阻断。

### 3. MINCO 早期碰撞点也落在同一低净距带

12.185–14.802 秒的 candidate 首个硬格主要集中在 `x≈12.7–12.9、y≈13.85–13.90`，ROG ESDF 为 `0.224–0.292 m`，对应静态 EDT 多为 `0.30–0.35 m`。这说明局部轨迹并非只在远处偶然碰撞，而是在同一在线低净距区域反复被最终校验拒绝。

### 4. 后续纠正：最近源搜索的发布值解释错误

后续同步实验证明，此前“mask=0 但源类型 FREE”的矛盾主要来自采集器错误：ROG 内部 mask=0 表示障碍，但发布为 OccupancyGrid 后障碍值为 100、自由值为 0。最近源搜索最初误选了数值 0 的自由格，不能据此推断 ROG 数据竞争或语义矛盾。

修正为选择发布值 100 后，真正的最近障碍源均为 OCCUPIED。统一可视化时间戳和共同快照采集进一步消除了混帧分析。后续车身带证据、UNKNOWN 语义修复和回归见 `20261128_synced_clearance_rootcause_fix.md`。

静态与在线净距差约 0.15 m，与洞口常见的 0.1–0.2 m map→ROG 锚定误差同量级；在 guide 硬格时刻附近锚定误差约 0.104 m。它支持“同一结构配准偏差可能放大净距差”的假设，但不能据此排除瞬时在线障碍或 PGM 漏掉真实侧壁。

## Root Cause Statement

已证实的直接软件根因是：

```text
静态 PGM 在该段有约 0.35 m 净距
→ 在线 ROG 障碍源将同一带净距压到约 0.20 m
→ 查询层取静态/在线最小距离，低于 0.30 m 硬门限
→ SMAC 绕行，MINCO candidate 也在同带被最终校验拒绝
→ B 洞持续换路和局部轨迹拒绝
```

这解释了为什么“洞格 FREE/PASSABLE”仍会失败，也解释了只修改门楣垂直净空分类不能根治。后续同步数据进一步发现：部分净空合格的柱因车身带 UNKNOWN 被拒绝，与系统 `unknown_as_occupied=false` 语义冲突；该部分已修复。其他低净空障碍仍应保留。

## Recommended Next Boundary

1. 使用修正后的发布值 100 和共同快照继续分析真实低净距源，不再混用内部 mask 与 OccupancyGrid 数值。
2. 若确属同一静态结构的配准差，应先处理 map→ROG 对齐或静态/动态关联，不能简单取最大净距。
3. 真实移动箱体和低净空结构必须继续被拒绝，不得通过整体放宽 UNKNOWN 或取最大净距掩盖。
4. 不降低 `collision_dist`，不关闭最终校验，不恢复纯静态全局。

## Final Result

根因调查 PASS：已定位到在线 ROG 净距降低及其对 SMAC/MINCO 的共同阻断。采集器的最近源数值解释错误已纠正，UNKNOWN 语义问题已完成后续修复。B 导航仍需单独处理真实低净空路线和局部轨迹问题。
