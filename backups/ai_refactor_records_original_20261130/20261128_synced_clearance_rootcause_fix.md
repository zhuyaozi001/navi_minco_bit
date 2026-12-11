# 同步障碍源与 ROG UNKNOWN 语义根因修复记录

## User Intent

全力查清 ROG 为什么将静态净距压低并解决该问题。要求以同步障碍源数据为依据，不误放真实低净空墙和动态障碍，完成 B 洞、移动箱体和开阔地验证，保持良好版本管理。

## Scope

- ROG 可视化快照、柱诊断字段和 `unknown_as_occupied` 语义一致性。
- 采集器共同快照、路线硬格、最近障碍源及其车身带/地面证据。
- 必要时修改 ProjectionLayer，但不修改 SMAC/MINCO、碰撞阈值、Point-LIO、车模或 PGM。

## Explorer Findings

### 已证实的现象

- 一段 guide 的静态 PGM EDT 为 0.35 m，在线 ROG ESDF 为 0.20–0.283 m，路线格本身却是 FREE/PASSABLE。
- MINCO 早期 candidate 也在同一区域低于 0.30 m 硬门限。
- ROG 内部 mask=0 表示障碍，但发布为 OccupancyGrid 后障碍值为 100、自由值为 0。最近源采集最初误选 0，导致把自由格误当障碍源；该采集错误已纠正，不能据此推断 ROG 数据竞争。

### 同步障碍源证据

统一时间戳后，采集器只在 type/reason/occupancy_ratio/dynamic_mask/height/field 具有共同 `rog_stamp` 时分析路线点。修正最近源选择后，真实最近源均为 OCCUPIED。

关键样本包括：

```text
vertical_clearance = 0.25 m
body_occupied = 0
body_free = 0
body_unknown = 4
raw_reason = AMBIGUOUS_OCCUPIED
```

车辆要求净空为 0.24 m，因此该柱几何高度足够且没有车身带占据，仅因车身带全部 UNKNOWN 而被拒绝。当前系统同时配置 `unknown_as_occupied=false`，新绝对净空分支却把 UNKNOWN 多数单独判为障碍，与系统原有 UNKNOWN 语义不一致。

另有 `clearance=0.30 m、body_free=4、body_unknown=0` 的拒绝样本，指向 `3×3` 地面连续性过滤；后续两轮未再出现净空合格的硬阻断，因此未据此放宽地面过滤。

## Modifier Changes

### 同步与诊断

- ROG 的 `refreshLayers()` 改为虚函数，ROS 派生类在基类刷新完成后发布 layer/field，避免可视化线程与地图更新线程交叉读取。
- 同次发布统一 `visualization_stamp_`，保留原 topic 和消息类型。
- 高度点云保留 `x/y/z/intensity`，附加地面、顶面、实际净空和车身带计数。
- 采集器保存最近消息并选择共同 `rog_stamp`，新增 `route_cells.csv`。
- 最近障碍源改为选择 OccupancyGrid 发布值 100，并记录其车身带计数、地面支持数、地面中位数和偏差。

### 行为修复

`projection_layer.cpp` 的自由证据拒绝现在只在 `unknown_as_occupied=true` 时启用：

```cpp
if (config.unknown_as_occupied &&
    (body_free < min_observed || body_free * 2 < body_observed)) {
  return OCCUPIED;
}
```

当配置为 false 时，UNKNOWN 不再单独否决几何净空合格的柱。以下条件仍全部保留：

- 车身带存在明确 OCCUPIED：拒绝；
- 实际净空不足：拒绝；
- `3×3` 地面连续性不合格：拒绝；
- 默认 `vehicle_clearance_enable=false`：北理原行为不变。

新增 UNKNOWN=false 放行单元测试，并将 UNKNOWN=true 的拒绝测试显式配置为 true。README 同步说明该语义。

## Build and Checks

- 修改前快照：
  - `/home/gwood/navigation_versions/20261128_synced_obstacle_source_before`
  - `/home/gwood/navigation_versions/20261128_clearance_unknown_semantics_before`
- `rog_map`、`minco_planner` 构建通过。
- ProjectionLayer 测试 **8/8 通过**，CTest 汇总 9 tests、0 errors、0 failures。
- Python 采集器 `py_compile`、XML/YAML 和 scoped diff 检查通过。
- 既有仿真合同仍为 `32 passed / 11 failed`，失败数量和既有 2027 地图、CRLF、GICP、Python 环境及 MINCO 合同偏差一致，没有新增失败。
- 未执行 Git 暂存、提交、回退或其他写操作。

## Experimental Results

### 1. UNKNOWN 语义修复后的 B 洞

数据：`b_unknown_semantics_fix/right_b_goal`。

- A 探针为 38 FREE、18 PASSABLE、5 UNKNOWN，**没有 OCCUPIED**。
- action 仍 TIMEOUT，GT 最近距 B 2.500 m，最大定位误差 0.255 m。
- 仍有 126 次轨迹校验失败，说明 UNKNOWN 修复不是完整过洞方案。

### 2. 后续两轮剩余硬阻断

数据：`b_ground_continuity/right_b_goal`、`b_ground_continuity_run2/right_b_goal`。

- 两轮 `vertical_clearance≥0.24 m` 的硬阻断样本均为 **0**。
- 第一轮剩余障碍源净空为 `0.10–0.15 m`，第二轮为 `0.10–0.20 m`，均低于车辆所需净空，必须继续拒绝。
- 第一轮 GT 最近 2.376 m、最大定位误差 0.343 m；第二轮 GT 最近 3.295 m、最大定位误差 0.202 m，均未通过。

结论：UNKNOWN 误判分支已被消除，但当前规划仍尝试进入真实低净空区域。不能继续通过放宽 ROG 来让车通过，下一步应处理替代路线和局部轨迹。

### 3. 新增移动箱体

数据：`obstacle_unknown_fix/2027_obstacle`。

- action `SUCCEEDED`，GT 最终距目标 0.3548 m，比 0.35 m 门限大约 4.8 mm；最大定位误差 0.3148 m，因此不标为严格全指标通过。
- guide 距箱体中心由约 0.426 m 增至 0.813 m，真实动态绕行仍然有效。

### 4. 开阔地

- 2027 开启实验分支：action 成功，GT 最终 0.373 m、最大定位误差 0.382 m，严格指标未全通过。
- 2025 开启实验分支：action 成功，GT 最终 0.248 m、最大定位误差 0.164 m，通过。
- 2027 最终默认关闭分支：action 成功，GT 最终 0.340 m、最大定位误差 0.307 m；默认功能回归完成，定位误差仍处既有边界附近。

## Root Cause and Remaining Work

本次 ROG 问题的完整因果链是：

```text
静态 PGM 与在线 ROG 对同一区域给出不同障碍源/净距
→ 绝对净空分支又把 UNKNOWN 单独视为障碍，与全局配置语义冲突
→ 几何净空合格的柱仍成为 ESDF 障碍
→ 静态/在线最小净距低于 0.30 m，SMAC/MINCO 共同拒绝
```

UNKNOWN 语义修复后，净空合格的硬阻断在后续两轮中消失。剩余失败主要是真实低净空路线和局部轨迹，不应再归因于同一 UNKNOWN 误判。

下一步应利用同步证据检查可替代走廊，而不是继续放宽 UNKNOWN、地面过滤或碰撞门限。若需要处理静态/在线配准差，必须先证明障碍源是同一静态结构，不能直接取 `max(static, ROG)`。

## Final Result

ROG UNKNOWN 语义根因修复 PASS；同步诊断和动态障碍能力保留。B 洞整体导航仍 NEEDS_FIX，实验参数最终恢复 `vehicle_clearance_enable=false`，不建议在未完成真实低净空走廊验证前默认启用。
