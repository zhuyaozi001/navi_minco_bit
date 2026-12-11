# 小型仿真车适配记录

## User Intent

缩小仿真车型以提高 A/B 洞通行能力，同时保持雷达绝对位置和姿态不变。最终包络为 `0.358 × 0.358 m`，且四个实际轮子必须完整位于包络内。C 洞已封黑，不参与本轮验收。

## Scope

- `src/simulation/sentry_simulation/resource/models/sentry_omni/model.sdf`
- `src/simulation/sentry_simulation/config/nav2_sim.yaml`
- 独立 PGM 包络碰撞检查。

## Out of Scope

- 真实机器人参数。
- 雷达安装位置、姿态和点云适配器外参。
- MINCO、控制器、定位算法修改。
- 整段 AB 路线和 Gazebo 运动验收。

## Explorer Findings

- 原四个轮球心位于 `(±0.22,±0.22)`，轮半径 `0.076 m`，轮组外宽 `0.592 m`。
- 底盘碰撞已移除，物理碰撞由四个轮球和两个雷达盒组成。
- 原位双 MID360 碰撞盒的实际 y 向总跨度为 `0.357886 m`，因此 `0.358 m` 是容纳双雷达的近似下限。
- `0.358 m` 方包络半边长为 `0.179 m`、半对角线约 `0.253144 m`，现有 `collision_dist=0.30 m` 可继续覆盖任意朝向。

## Modifier Changes

- 曾过渡为轮心 `±0.12 m`、包络 `0.40 m`；最终按用户要求调整为以下尺寸。
- 四个轮球心的 x/y 偏距从 `±0.22 m` 改为 `±0.10 m`。
- 轮半径、轮高、质量、关节和驱动插件保持不变。
- 轮组外宽变为 `0.352 m`，各轮相对轴线的最外点为 `0.176 m`，小于包络半边长 `0.179 m`。
- local/global costmap 的仿真 footprint 均改为 `0.358 × 0.358 m` 方形。
- `safe_dist=0.45`、`collision_dist=0.30` 保持不变。
- 三个雷达 link 的 pose 与修改前逐项一致：
  - `sim_lidar`: `0 -0.2 0.17 0 0 0`
  - `sim_lidar_left`: `-0.0496 0.136 0.17 -0.5835987756 0 0`
  - `sim_lidar_right`: `-0.0496 -0.136 0.17 0.5835987756 0 0`

## Auditor Review

- [x] SDF XML 解析通过。
- [x] Nav2 YAML 解析通过，两处 footprint 均为 `0.358 m` 方包络。
- [x] 雷达 link 位姿与持久化备份逐项比较一致。
- [x] 四个轮子的碰撞范围均在 `0.358 m` 包络内。
- [x] 双 MID360 碰撞盒均在包络内，最大坐标绝对值约 `0.178943 m`。
- [x] 使用当前 PGM 做精确多边形/栅格碰撞检查，扫描 180 个朝向。

### PGM 门线中心结果

| 包络 | 洞口 | 速度朝向碰撞 | 可行朝向数（180 个扫描姿态） |
|---|---|---:|---:|
| 原 `0.60 × 0.64 m` 矩形 | A | 是 | 0 |
| 最终 `0.358 m` 方形 | A | 是 | 50 |
| 原 `0.60 × 0.64 m` 矩形 | B | 是 | 14 |
| 最终 `0.358 m` 方形 | B | 否 | 180 |

A 的可行朝向主要分布在约 `0°/90°` 附近；A 仍不能强制按约 `30.62°` 的速度方向进入。B 可按速度方向进入。以上仅是门线中心静态几何结果，不等于 AB 整段轨迹或 Gazebo 动力学验收通过。

### Artifacts

- 原始车模备份：`corridor_prototype/model_changes/model_before_shrink.sdf`
- 原始参数备份：`corridor_prototype/model_changes/nav2_sim_before_shrink.yaml`
- 上一轮 `0.40 m` 车模备份：`corridor_prototype/model_changes/model_before_0p358.sdf`
- 上一轮 `0.40 m` 参数备份：`corridor_prototype/model_changes/nav2_sim_before_0p358.yaml`
- 结果：`corridor_prototype/model_changes/small_footprint_results.json`
- 实际碰撞体检查：`corridor_prototype/model_changes/physical_envelope_0p358.json`
- 图像：`corridor_prototype/model_changes/small_footprint_AB.png`
- 独立检查：`corridor_prototype/model_changes/check_small_footprint.py`

## Final result

PASS（最终车型、参数、实际碰撞体包含关系和静态门线包络检查通过；AB 全路径与 Gazebo 运行尚未验收）。

未执行构建：AGENTS.md 禁止未获用户明确许可前运行构建命令。
