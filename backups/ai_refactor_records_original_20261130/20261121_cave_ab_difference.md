# A/B 洞差异对照实验记录

## User Intent

用户指出 A、B 洞实际形状一致，要求解释为什么旧结果中 A 成功而 B 失败。要求从数据入手，不假定是 ROG、定位或洞穴本体问题。

## Scope

- 只读检查历史 A/B 数据、PGM、tunnel mask、车模和 2027 STL。
- 使用修复后的独立 TF Executor 和 TF/LIO 时效保护，从同一起点重跑 `right_ab` 与 `right_b_goal`。
- 真值只用于评估，不回灌导航。

## Out of Scope

- 本轮不修改导航、地图、tunnel mask、车模或实验参数。
- 不调整 SMAC、ESDF、GICP、ROG 阈值，不跳过轨迹安全校验。
- 不宣称完成 A→B 过洞修复。

## Explorer Findings

### Files and data inspected

- 历史 A：`/home/gwood/cave_experiment_20261120_rog_reason_linked/right_ab`
- 历史 B：`/home/gwood/localization_yaw_tf_fixed_20261120/right_b_goal`
- 新对照：`/home/gwood/cave_ab_difference_20261121/right_ab`
- 新对照：`/home/gwood/cave_ab_difference_20261121/right_b_goal`
- `maps/rmuc_2027.pgm`、`maps/rmuc_2027_tunnel.pgm`
- `resource/models/rmuc_2027/meshes/rmuc_2027.stl`
- `resource/models/sentry_omni/model.sdf`
- `utils/gen_pgm_from_stl.py`
- `sentry_simulation/cmd_vel_adapter.py`
- `plugins/mecanum_drive2/MecanumDrive2.cc`

### 旧 A 不是有效过洞对照

旧 A action 为 `SUCCEEDED`，但最终 GT 为 `(12.72348, 14.00260)`，距 A `(12.9679,14.1371)` 还有 `0.279 m`，处于约 `0.30 m` 到点容差内。GT z 仍约 `-0.057 m`，车辆只是从 `(11,14)` 沿入口前区域前进，没有证据证明穿过 A 或完成 A→B。因此旧“A 成功、B 失败”不是同一物理过洞任务的对照。

### 新 A/B 同起点对照

两轮均满足 `localization_valid=true`、无效样本 0、TF/LIO skew=0 ms，定位不是本轮失败前提。

| 项目 | 新 A | 新 B |
|---|---:|---:|
| action | TIMEOUT | TIMEOUT |
| GT 最终位置 | `(10.99999,13.99623)` | `(11.28080,13.99623)` |
| 最终距目标 | `1.97295 m` | `3.07072 m` |
| SMAC 目标不可通行 | 327 | 0 |
| SMAC open exhausted | 178 | 0 |
| 轨迹校验失败 | 0 | 68 |
| candidate/guide/accepted | 无 | 22904/17069/9104 点 |

A 的 PGM 静态净空为 `0.25 m`，小于 `collision_dist=0.30 m`，且 A 不在 tunnel mask 内，最近 mask 格约 `0.70 m` 外。因此新 A 在全局搜索入口失败，未生成轨迹、未运动。

B 的 PGM 静态净空为 `0.35 m`，位于 tunnel mask 内，全局搜索能生成轨迹。其 guide/candidate/accepted 在 `x≈12.88~12.98` 时走 `y≈14.83~14.85`，而 A 为 `y≈14.14`，横向相差约 `0.69 m`。B 任务没有先经过 A，而是试图从入口区域斜向直接接近 B。

### B 的首个物理阻塞

- B 的 GT x 最大仅到 `11.52624 m`，随后回到 `11.28080 m`；末段 GT 不动而 `/cmd_vel_mpc` 速度模长约 `1.83 m/s`。
- 对 2027 碰撞 STL 做射线检查，在车辆入口附近存在真实墙面 `y≈14.358 m`。
- 首轮 accepted 轨迹经过 `(11.625,14.21)` 附近；该处在轮高 `0.076 m` 到 `+y` 墙面仅约 `0.148 m`，物理上无法容纳车辆。
- 同一点 PGM 为白格，静态 EDT 净空却为 `0.863 m`，且 tunnel mask=0。因此这里的直接证据是 **PGM 与 STL 墙几何不一致**，不是 tunnel mask 在该点强行放行。
- B 最终 GT yaw=`0.36383 rad`。按车模轮心 `±0.22,±0.22 m`、轮半径 `0.076 m`，四轮外廓在 `+y` 方向支撑距离为 `0.35989 m`；GT 中心到 STL 墙面为 `0.36202 m`，剩余仅 `0.00213 m`，与物理接触一致。
- 仿真 omni 插件是对 `base_link` 施加速度 PID wrench，不发布轮速或 joint state；不能用“轮子是否转动”作为该模型的卡滞判据。

### Active logic and risk notes

`tunnel_route(start, goal)` 只按 PGM 静态 EDT≥0.30 m 搜索起终点最短路线，并未强制经过 A。即使物理洞形相同，A、B 目标在软件中的 mask 覆盖、目标合法性、全局路径和实际经过墙体均不同。

当前直接证据按先后排序：

1. 旧 A 验收口径无效，不能作为“A 洞已穿过”的基线。
2. 新 A 因目标净距不足且无 mask 豁免，在 SMAC 入口失败。
3. 新 B 能规划，但全局路线没有经过 A，并进入 PGM 漏墙区域，车辆未到洞前即发生物理接触。
4. 当前 `0.30 m` 质心距离也小于本车任意朝向最大外廓半径约 `0.387 m`，但本轮轨迹局部真实净距约 `0.15 m`，即使只补回墙体并按现有 0.30 m 检查，也足以拒绝该具体轨迹；不能把全部失败只归因于包络阈值。

### Recommended modification boundary

先修正该处 PGM 与 STL 的几何一致性，再建立真正经过 A 的 A→B 路线/中间目标，并分别验收入口、穿 A、到 B。随后再评估朝向感知包络；不要先调 ROG 分类或跳过 validation。

## Modifier Changes

本轮未修改任何运行代码、参数或地图，仅新增本实验记录。

## Auditor Review

### Checks performed

- [x] 历史 A/B summary、samples 和日志交叉检查
- [x] 新采集器同起点 A/B 实跑，两轮定位时效均 VALID
- [x] 对 paths.csv 的 guide/candidate/accepted 几何进行检查
- [x] 对 PGM、tunnel mask 和静态 EDT 逐点核对
- [x] 对真实 STL 做垂直/水平射线检查
- [x] 按 SDF 轮心和轮半径计算实际朝向下的外廓支撑距离
- [x] 未执行 Git 写操作
- [x] 未执行构建；本轮没有 C++/Python 运行代码修改

### Issues found

- 旧 A action 成功被误作过洞成功，验收口径不成立。
- PGM 在 B 接近路线附近漏掉真实 STL 墙。
- 当前 A/B 场景不是同一过洞路径的对照。

### Final result

PASS（差异与 B 首个物理阻塞已定位）；导航修复仍未实施，A→B 仍 NEEDS_FIX。
