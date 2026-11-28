# 新车型与雷达摆放适配基线记录

## User Intent

在已恢复的北理 MINCO 干净算法基线上，明确保留并纳入此前针对低矮新车型和双 MID360 摆放的适配，不因规划器回退而丢失。

## Scope

- 低矮 omni 车模、双 MID360 安装位置、IMU 公共坐标系、扫描裁剪表、点云适配外参。
- Nav2 车体外廓、ROGMap 地形/隧道高度参数和 MINCO 净距参数。
- 更新仍断言旧车型和旧雷达位置的既有契约测试，归档并做实际仿真回归。

## Out of Scope

- 不恢复隧道 mask、时间缩放、静态 EDT 等已移出的规划器实验代码。
- 不把没有读取者的 `envelope_aware`、`hot_restart` 配置当成已启用能力。
- 不修改真机车模、真机雷达参数或真机默认 yaw 行为。

## Explorer Findings

规划器回退只恢复了 `src/navigation/minco_planner`，新车型和雷达适配一直保留在仿真子模块与 Point-LIO 中，且安装目录与源码一致。本轮没有重复修改这些运行参数；主要补齐契约测试和统一版本归档。

### 当前生效适配

1. **低矮车模**
   - `sentry_omni/model.sdf` 注释掉原底盘 `base_collision` 和 `base_visual`，物理/visual 均保留四轮和双 MID360，避免 visual 被 GPU LiDAR 渲染后遮挡低雷达。
   - 四轮中心为 `(±0.22, ±0.22)`，轮半径 `0.076 m`。

2. **雷达与 IMU 位置**
   - 公共 `sim_lidar`：`(0, -0.2, 0.17)`。
   - 左雷达：`(-0.0496, 0.136, 0.17)`，roll `-0.5835987756`。
   - 右雷达：`(-0.0496, -0.136, 0.17)`，roll `+0.5835987756`。
   - 每个雷达前后两个光学传感器保留 `z=0.03 m` 光学原点偏移及 rear 的 π 转向。
   - 适配器继续以原 XY 外参将双雷达点变换到公共 `sim_lidar`；Point-LIO 的 `extrinsic_T=0`、`extrinsic_R=I` 与该公共 LiDAR/IMU 输入框架配套，不表示真实雷达安装位置为零。

3. **lowprofile 扫描表**
   - launch 使用 `mid360-real-centr-lowprofile.csv`，不是原始表。
   - 原始表 800000 条射线，lowprofile 表 741027 条；方位角和天顶角范围保持一致。
   - 实际启动日志确认：`Loaded 741027 MID360 pattern rays`。

4. **定位朝向**
   - `base_link_tf_real_yaw: true`，Point-LIO 发布真实 LIO yaw 的参数声明、读取和 TF 路径仍保留。

5. **车体外廓和通行参数**
   - local/global costmap 使用同一 16 边形 footprint，XY 极值为 `0.30/0.32 m`，轮组对角外廓约 `0.387 m`。
   - inflation radius `0.55 m`，corridor robot radius `0.42 m`。
   - MINCO `safe_dist=0.45 m`、`collision_dist=0.30 m`。
   - ROGMap `surface_height_delta_max=0.15 m`、`wall_height_delta_min=0.17 m`、`tunnel_height_delta_min=0.24 m`。
   - `trajectory_validation.envelope_aware` 在北理干净基线中没有读取者，不计入上述生效能力；完整朝向包络仍是独立后续任务。

## Modifier Changes

仅修改既有测试 `src/simulation/sentry_simulation/test/test_simulation_contract.py`：

- 扫描表测试同时检查原始表和 lowprofile 表，并要求 launch 使用 lowprofile 表。
- omni 断言公共 LiDAR/IMU 与左右雷达 `z=0.17 m`、外壳顶部低于 `0.21 m`，且原底盘 collision/visual 不再生效；diff 保留原安装位置断言。
- 参数测试加入 `collision_dist=0.30`，地形/隧道阈值更新为当前生效的 `0.15/0.17/0.24`。

修改前测试与参数快照：`/home/gwood/navigation_versions/20261128_vehicle_lidar_contract_before`。

## Build and Checks

- SDF XML、YAML 和 Python 静态解析通过。
- `sentry_simulation` Release 构建通过：`1 package finished [0.52s]`。
- 以下 6 项既有目标契约测试通过：`6 passed, 37 deselected`。
  - MID360 dense grid；
  - MID360 scan pattern and adapter；
  - compact chassis and dual mounts；
  - Point-LIO real-yaw TF；
  - navigation simulation parameters；
  - pointcloud adapter contract。
- 安装目录中的车模、lowprofile 表、Point-LIO/Nav2 参数和 launch 与源码逐项 `cmp` 一致。

## End-to-end Regression

数据：`/home/gwood/bit_clean_baseline_20261128/2027_open_vehicle_lidar/2027_open_off`

- action：`SUCCEEDED`。
- 最终 GT 距目标：`0.3141 m`，满足 `0.35 m` 到点判据。
- 最终定位误差：`0.2749 m`；最大定位误差 `0.3132 m`。
- 轨迹校验失败 0，进程死亡 0。
- 启动日志确认加载 741027 条 lowprofile 射线。

## Version Archive

适配文件、Point-LIO yaw 修复和本记录统一保存在：

`/home/gwood/navigation_versions/20261128_bit_clean_baseline/vehicle_lidar`

北理规划器本身继续与 `HEAD=8288b75` 保持一致，未因本轮适配重新引入实验补丁。

## Remaining Issues

- 本轮只回归 2027 开阔地，没有据此宣称 B 洞或 2027 特异性平移漂移已解决。
- 完整朝向感知车体外廓尚未实现。
- 全量契约测试仍有与本次无关的历史陈旧断言，本次只声明上述 6 项目标测试通过。

## Final Result

PASS（新车型与雷达适配已纳入干净基线并通过目标测试及 2027 开阔地回归）；B 洞和定位鲁棒性仍按独立任务保持 NEEDS_FIX。
