# ROG 车辆绝对垂直净空分类实验记录

## User Intent

针对 2027 场地门楣被 ROG 瞬时判为实体墙、引起全局路线切换的问题，调研并实现车辆绝对垂直净空分类。要求保留北理三维占据、动态障碍响应和现有规划链路，实验参数默认关闭，不恢复 B 版 tunnel mask，不用 GT 回灌导航，并实际构建、运行 B 洞、动态障碍、开阔地和性能对照。

## Scope

- `src/perception/rog_map` 的柱扫描、ProjectionLayer 分类、参数和单元测试。
- 仿真 YAML 只新增实验参数，正式默认保持关闭。
- 数据目录：`/home/gwood/vehicle_clearance_20261128`。
- 修改前快照：
  - `/home/gwood/navigation_versions/20261128_vehicle_clearance_before`
  - `/home/gwood/navigation_versions/20261128_vehicle_clearance_single_pass_before`

## Out of Scope

- 未修改 SMAC、MINCO、Point-LIO、MPC、车模、PGM 或 B 版 tunnel mask。
- 未引入完整 PCT-Planner、多层切片、CUDA 或新点云/ESDF 管线。
- 未把 action 成功单独视为物理过洞，未执行 Git 写操作。

## Explorer Findings

### Files inspected

- `projection_layer.hpp/.cpp`：原有柱高差 H、垂直占据率、墙/洞分类和 ESDF mask。
- `rog_map.cpp`：逐 Z 柱扫描、虚拟地面和 Projection 更新。
- `rog_map_core/config.hpp`：参数加载和合法性检查。
- B 版 `TunnelAwareRogQuery`：只在先验 mask 附近调整正距离查询，不修复 ROG 分类。
- PCT-Planner 论文及其实现：分别表达地面和顶面高度，以 `eC-eG` 与机器人所需净空比较。

### Active logic path

原逻辑先以 H 和垂直占据率判 `SOLID_VERTICAL_WALL`，再判 `HOLLOW_TUNNEL`。同一门楣随视角和遮挡改变柱统计后，可在 OCCUPIED/PASSABLE 间切换；`OCCUPIED` 写入 ESDF mask=0，SMAC 和 MINCO 都受到影响。

### Risk notes

- 不能删除三维门楣点或强制所有洞柱 FREE，否则真实墙和动态障碍会被放行。
- 最低占据点不必然是地面，虚拟地面也不能当作车辆实际站立面。
- 自由观测不足时放行会引入安全风险，因此新增分支必须保守。
- 全局 guide 与局部轨迹校验要分别验收，不能因 SMAC 失败减少就宣称导航通过。

## Modifier Changes

### Files changed

- `src/perception/rog_map/include/rog_map/projection_layer.hpp`
- `src/perception/rog_map/src/rog_map/projection_layer.cpp`
- `src/perception/rog_map/src/rog_map/rog_map.cpp`
- `src/perception/rog_map/include/rog_map/rog_map_core/config.hpp`
- `src/perception/rog_map/README.md`
- `src/perception/rog_map/CMakeLists.txt`
- `src/perception/rog_map/package.xml`
- `src/perception/rog_map/tests/test_projection_layer.cpp`（新增）
- `src/simulation/sentry_simulation/config/nav2_sim.yaml`
- `.gitignore`（仅允许上述测试文件进入版本管理）

### Key changes

1. 新增默认关闭的 `projection.vehicle_clearance_enable`，以及 `vehicle_height=0.2137`、`vehicle_vertical_margin=0.0263`，实验所需净空为 0.24 m。
2. 柱扫描跳过 ROG 虚拟地面，将第一段薄占据面作为地面候选、其后第一段占据作为顶面候选，统计车身高度带占据、自由和未知体素。
3. 新分类优先于旧墙/洞规则：车身带占据或净空不足拒绝；自由观测不足拒绝；满足净空且自由观测占多数才给 PASSABLE。
4. 新增 `3×3` 地面高度连续性检查，至少三个有效地样本且中心地面与邻域中位数一致才允许新分支放行。
5. 保留三维占据、原 UNKNOWN/FREE/PASSABLE 语义、ESDF、动态衰减和默认旧分类。开关关闭时不执行新增分类。
6. 初版第二次 Z 扫描造成明显额外耗时，最终合并为原有单趟 Z 循环；未增加点云回调、raycast、EDT 或全局搜索。
7. 新增 7 个真实 ProjectionLayer 单元测试，覆盖默认不变、门楣放行、低净空、车身障碍、自由证据不足、地面不连续和无顶面薄地面。

### Behavior preserved

- 正式 YAML 最终为 `vehicle_clearance_enable: false`。
- `use_static_esdf=false`、`dynamic_block_confirmations=1` 未改变。
- MINCO/ROG 性能采集最终均关闭。
- 动态障碍仍由实时 ROG 参与全局和局部查询，未使用纯静态全局。

### Behavior intentionally adjusted

仅显式开启实验参数时，具备可信地面和顶面的柱按车辆实际净空分类，不再仅凭整柱 H 和垂直占据率决定洞穴通行性。

## Build and Checks

- 首次 `rog_map` 构建因新增扫描 lambda 漏捕获 `res` 失败；补捕获后通过。该错误属于本次新增代码，已修正。
- 最终构建命令：

```bash
source /opt/ros/humble/setup.bash && colcon build --symlink-install \
  --executor sequential --parallel-workers 1 \
  --packages-select rog_map minco_planner --cmake-args -DCMAKE_BUILD_TYPE=Release
```

- 最终两包构建通过，仅有已有 fmt/ROG 头文件警告。
- `colcon test --packages-select rog_map`：目标测试 7/7 通过；`test-result` 汇总 8 tests、0 errors、0 failures（含 CTest 汇总项）。
- XML/YAML 解析通过；ROG、仿真 YAML 和记录文件的 `git diff --check` 通过。`.gitignore` 为既有 CRLF 文件，`git diff --ignore-space-at-eol` 确认本轮只新增两条测试例外，未改写其他规则。
- 既有仿真合同测试仍为 `32 passed / 11 failed`，与实验前相同；失败仍是 2027 地图合同、CRLF、GICP、Python 环境和既有 MINCO 合同偏差，没有新增失败数量。
- 最终 YAML 与修改前快照相比只新增上述三个默认参数，性能采集和实验开关均已恢复。

## Experimental Results

### 1. B 洞，双趟扫描实现

数据：`b_run1/right_b_goal`、`b_run2/right_b_goal`。

- run1：action `SUCCEEDED` 但为假成功；GT 最终距目标 `4.416 m`、最近 `2.383 m`，最大定位误差 `4.334 m`。A 有 5 个 OCCUPIED 样本，SMAC open exhausted 36、目标不可通行 82，不能判通过。
- run2：`TIMEOUT`；GT 最终 `3.994 m`、最近 `2.308 m`，最大定位误差 `0.797 m`。A 仅 2 个 OCCUPIED，SMAC 失败为 0，但仍有 46 次轨迹校验失败。
- 两轮说明部分全局阻断减少，但均未真实接近目标，不证明 B 洞修复。

### 2. B 洞，最终单趟实现

数据：`b_single_pass/right_b_goal`。

- `TIMEOUT`；GT 最终 `5.100 m`、最近 `2.657 m`，GT 路程 `4.367 m`。
- 最大定位误差仅 `0.157 m`，本轮定位不能作为失败借口。
- A 仅 2 个 OCCUPIED，B 为 61 个 FREE、无 OCCUPIED；SMAC 搜索失败为 0，轨迹碰撞校验失败 30 次。
- 但 guide 仍在约 `6.85 m` 直达、`9–10 m` 左绕之间切换，并出现一次约 `31.4 m` 大绕。因此“探针分类改善”和“SMAC 不失败”不等于全局拓扑稳定，也不等于局部轨迹可执行。
- 结论：最终 B 仍 NEEDS_FIX；残余问题同时包括其他路线格的动态硬净距/语义和局部碰撞校验，不能继续只看 A/B 两个探针。

### 3. 新增移动箱体

数据：`obstacle_retry/2027_obstacle`。前一组 `obstacle` 三次均卡生命周期服务等待，未发目标，已作为无效环境轮剔除。

- action `SUCCEEDED`，GT 最终距目标 `0.459 m`，最大定位误差 `0.654 m`，不满足严格全指标通过。
- 箱体出现后，guide 距箱体中心最小距离由 `0.426 m` 增至 `1.096 m`；箱体移动后 guide 继续调整。
- 这证明新实现没有退化成静态穿障，真实动态全局换路仍有效。

### 4. 开阔地

- 2027：action `SUCCEEDED`，GT 最终 `0.334 m`，最大定位误差 `0.298 m`，无规划/轨迹失败。
- 2025：action `SUCCEEDED`，GT 最终 `0.261 m`，最大定位误差 `0.134 m`，无规划/轨迹失败。
- 最终单趟性能轮 2027：action `SUCCEEDED`，GT 最终 `0.267 m`，最大定位误差 `0.276 m`。
- 默认关闭分支有效性能轮：action `SUCCEEDED`，GT 最终 `0.111 m`，最大定位误差 `0.188 m`，补做了默认配置端到端回归。

### 5. Projection 性能

有效 CSV：`rog_enabled_summary.csv`、`rog_disabled_summary.csv`、`rog_single_pass_summary.csv`。首轮空 CSV 是外层性能开关覆盖导致，已剔除并重跑。

| 实现 | Projection 中位(ms) | 总更新中位(ms) | 样本窗口 |
|---|---:|---:|---:|
| 默认关闭 | 22.410 | 43.892 | 17 |
| 双趟 Z 扫描 | 38.280 | 60.541 | 18 |
| 最终单趟 Z 扫描 | 25.626 | 47.792 | 17 |

单趟优化将新增 Projection 中位开销从约 15.87 ms 降至约 3.22 ms。上述为同场不同轮的中位数，不换算为整体 CPU 百分比；总更新 p95 仍受系统负载影响，真机需要重新测量。

## Auditor Review

### Checks performed

- [x] 默认开关、参数加载和合法性检查
- [x] 旧墙/洞优先级与新绝对净空分支检查
- [x] 车身占据、自由证据、虚拟地面和邻域地面检查
- [x] 单趟扫描与双趟实现的性能对照
- [x] B 洞 action、GT、定位、ROG、guide 和局部校验分别分析
- [x] 同一新增移动障碍的全局响应验证
- [x] 2027/2025 开阔地及默认关闭端到端回归
- [x] 构建、单元测试、既有合同、diff/XML/YAML 检查
- [x] 最终实验参数恢复、仿真进程清理、未执行 Git 写操作

### Issues found

1. 新分类只评估柱内地面—顶面，不覆盖整条路线所有格的动态硬净距，B 的全局 guide 仍会切换。
2. B 最终轮还存在独立的局部轨迹碰撞拒绝，ROG 分类改造不是完整过洞方案。
3. 邻域地面估计和车身自由证据阈值需要更多洞口原始柱数据验证，不能用两个探针代表整条走廊。
4. Point-LIO 大幅漂移在部分轮次仍出现，必须独立保留为验收阻断项。
5. 真机 Projection 开销和不同坡度/遮挡下的安全性尚未验证，实验参数不得默认开启。

### Recommended next boundary

先保存并比较 guide 发生切换时整条旧/新路线的硬格位置及其 `ground_z/ceiling_z/body_free/body_unknown`，不要只继续调 A/B 探针阈值。若动态硬格已不在门楣柱，再单独定位局部碰撞点；不得通过降低 `collision_dist`、关闭最终校验或恢复纯静态全局掩盖失败。

### Final result

NEEDS_FIX。默认关闭的绝对净空实验分支已实现并构建测试，动态障碍和开阔地功能保留，单趟性能开销已压低；但三个 B 轮均未通过，不能宣称过洞修复，也不建议当前默认启用。
