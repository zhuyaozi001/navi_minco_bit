# 朝向感知轨迹硬校验改造记录

## User Intent

将正式规划链路从“位置轨迹先校验、yaw 后生成、只检查中心净距”改为“位置与 yaw 先生成，再按 `(x, y, yaw)` 校验真实车体包络”。碰撞后截取安全前缀时，位置与 yaw 必须同步截断。当前仿真车型为 `0.358 × 0.358 m` 方形包络。

## Scope

- MINCO 候选轨迹发布前的安全校验。
- 碰撞安全前缀的位置/yaw 同步截断。
- 安全定时器对已发布轨迹的复查。
- 读取现有 `trajectory_validation.envelope_aware` 与 Nav2 未填充 footprint。
- 朝向包络单元测试、静态 PGM 门线核算与文档同步。

## Out of Scope

- 不修改 MINCO 优化器内部的中心 ESDF 软罚。
- 不接入独立安全走廊原型，不修改正式走廊生成器。
- 不修改 PGM、车型、雷达位置、控制器或 Point-LIO。
- 不宣称整条 A→B 路线或 Gazebo 过洞已经通过。
- 未执行任何编译、链接或 Git 提交类操作。

## Explorer Findings

### Files inspected

- `src/navigation/minco_planner/src/minco_core/minco_planner.cpp`
- `src/navigation/minco_planner/include/minco_core/minco_planner.hpp`
- `src/navigation/minco_planner/src/minco_core/components/trajectory_safety_checker.cpp`
- `src/navigation/minco_planner/include/minco_core/components/trajectory_safety_checker.hpp`
- `src/navigation/minco_planner/test/test_route_stability_and_snapshot.cpp`
- `src/simulation/sentry_simulation/config/nav2_sim.yaml`

### Active logic path

原顺序为：MINCO 位置优化 → `validateTrajectory(opt_traj, ...)` → 必要时截断位置前缀 → `optimizeYaw()` → 发布。`TrajectorySafetyChecker::checkPoint()` 只接收三维位置，以中心栅格代价值和 `esdf_dist > safe_dist_` 判定。

`trajectory_validation.envelope_aware: true` 已存在于仿真 YAML，但原代码没有读取者。Nav2 `Costmap2DROS` 能提供当前未填充 footprint，仿真配置为 `0.358 × 0.358 m` 方形。

### Data flow

改造后：MINCO 位置优化 → 生成等时长 yaw → 按位置+yaw 校验 → 碰撞时同步截取两条轨迹并重新校验 → 发布与缓存。安全定时器在同一互斥锁快照中读取位置和 yaw，使用同一朝向校验接口。

### Risk notes

1. 将中心圆 `collision_dist=0.30 m` 再叠加到每个车体边界采样点会形成二次保守约束。当前 PGM 静态 EDT 核算中，转换出的约 `0.046856 m` 额外边界余量使 A 门线可行朝向从 50/180 降为 0/180。
2. `INSCRIBED_INFLATED_OBSTACLE` 是机器人中心进入内切膨胀区的代价值，不能继续逐点叠加到车体顶点，否则会重复计算包络膨胀。
3. 只提前生成 yaw、但截断时仍只截位置，会造成两条轨迹时间长度不一致。
4. 仅按中心平移速度决定采样周期会漏掉原地旋转时的角点扫掠，因此朝向模式将外接圆半径乘 yaw 速率计入采样时间步长。

### Recommended modification boundary

保留中心点 `checkPoint()` 给优化重试、起点投影和无 footprint 回退使用；新增位置+yaw 接口给发布前校验、同步安全前缀和安全定时器使用。直接复用 Nav2 footprint，不新增另一套车宽参数。

## Modifier Changes

### Files changed

- `src/navigation/minco_planner/include/minco_core/components/trajectory_safety_checker.hpp`
- `src/navigation/minco_planner/src/minco_core/components/trajectory_safety_checker.cpp`
- `src/navigation/minco_planner/include/minco_core/minco_planner.hpp`
- `src/navigation/minco_planner/src/minco_core/minco_planner.cpp`
- `src/navigation/minco_planner/test/test_route_stability_and_snapshot.cpp`
- `src/navigation/minco_planner/README.md`
- `src/simulation/sentry_simulation/config/nav2_sim.yaml`
- `HANDOFF.md`

### Key changes

1. `envelope_aware` 默认 `false`，仿真现有 `true` 配置现在实际生效；多边形 footprint 使用 Nav2 未填充值。
2. 新增 `checkPose(pos, yaw)` 及位置/yaw 轨迹校验、碰撞区间查询接口。
3. 朝向校验旋转完整 footprint，按半栅格步长检查边界，并检查内部栅格；地图外、查询失败、非法 yaw、位置/yaw 时长不一致均失败关闭。
4. 朝向实体采样点只拒绝实际致命格并要求 ESDF 距离大于 0，不再把中心内切膨胀值或 `collision_dist` 二次叠加到车体边界。中心点快速通道和原回退接口保持原判定。
5. yaw 生成移动到发布前硬校验之前；固定 yaw 回退与位置轨迹等时长。
6. 安全前缀同时截断位置与 yaw，并重新执行完整校验；缓存仍在一个锁内发布一致快照。
7. 安全定时器改为复查位置+yaw；已发布位置缺少对应 yaw 时失败关闭。
8. 回归测试覆盖：中心圆拒绝但轴向方形可行、旋转 45° 后碰撞、位置/yaw 时长不一致拒绝，以及内切膨胀值不重复作用于实体顶点。

### Behavior preserved

- 默认 `envelope_aware=false` 时仍使用原中心净距校验。
- MINCO 软优化、SMAC 搜索、起点投影、优化重试的中心点接口未改。
- 原有安全前缀的最短时长、最短位移和重校验策略未改。
- 雷达、车型、地图、控制器与通信接口未改。

### Behavior intentionally adjusted

- 仿真发布前与安全定时器从中心圆硬校验改为真实朝向 footprint 硬校验。
- 安全前缀现在包含一致的时间对齐 yaw。
- 朝向校验不把中心圆距离和中心内切膨胀值重复叠加到实体边界。

### Notes

本修改只保证“校验器使用真实包络”，不保证前端一定能搜索或优化出可通行轨迹。A/B 门线静态可行不等于整条连续位置+yaw 路线可执行。

## Auditor Review

### Checks performed

- [x] 关键调用链检查：yaw 生成早于校验，发布晚于校验。
- [x] 同步截断检查：位置和 yaw 使用同一 `last_safe_time`。
- [x] 安全定时器检查：同一锁快照读取位置和 yaw。
- [x] 头源接口与所有 `checkClearance()` 调用检查。
- [x] 目标文件 `git diff --check`。
- [x] `/usr/bin/python3` 解析 `nav2_sim.yaml`，确认 `envelope_aware=true`、`collision_dist=0.30`。
- [x] 静态源码断言：yaw 顺序、同步前缀、定时器位置+yaw 调用。
- [x] 当前 PGM 的 A/B 门线 180 朝向静态 EDT 核算。
- [x] 用户回复“继续”后执行授权构建：`colcon build --packages-select minco_planner --symlink-install --cmake-args -DBUILD_TESTING=ON`，通过。
- [x] `colcon test --packages-select minco_planner`：5 个 GTest 全部通过，21 项 CTest 汇总 0 error、0 failure。
- [x] A 目标 Gazebo 场景：动作 `TIMEOUT`，未穿洞；25 次 SMAC ESDF 起终点拒绝，0 次轨迹硬校验拒绝。
- [x] B 目标 Gazebo 场景：真值确认 A 正向完整穿越 1 次，B 未穿越，动作 `TIMEOUT`；80 次碰撞校验拒绝，无 yaw 时长不匹配。
- [x] 开阔地短目标：动作 `SUCCEEDED`，真值终点距目标约 0.286 m（容差 0.30 m），0 次校验拒绝，定位最大误差约 0.107 m。
- [ ] 连续 A→B 路线仍未完成；A 穿出后定位误差持续增长，需要高频定位数据继续定因。

构建首轮缺少 `Footprint` 类型别名定义，已在 `trajectory_safety_checker.hpp` 补入 `nav2_costmap_2d/footprint_collision_checker.hpp` 后通过。GTest 首轮未进入用例，原因是当前 shell 的 `/opt/MVS/lib/64/libusb-1.0.so.0` 缺少 `libusb_set_option`；按 `tools/nav_acceptance/README.md` 的既有前置条件过滤 `/opt/MVS*` 和旧工作区后，标准 `colcon test` 通过，未修改系统库。

静态数据：

- `docs/ai_refactor_records/data/20261130_envelope_validation/static_gate_clearance.json`：额外约 47 mm 边界余量下，A 为 0/180，B 为 180/180。
- `docs/ai_refactor_records/data/20261130_envelope_validation/static_gate_clearance_zero_margin.json`：真实 `.358 m` 边界、零额外余量下，A 为 50/180，B 为 180/180；A 最佳朝向 0°，最小采样净距约 0.0339 m。

全仓 `git diff --check` 曾被仓库已有的大量行尾问题淹没，后续改为仅检查本次目标文件并通过。`clang-format --dry-run --Werror` 对目标整文件仍报告既有格式差异，未进行全文件格式化，避免无关改写。

### Issues found

- 初版“`collision_dist` 减外接圆半径作为实体边界余量”在 A 门线失败，已根据静态数据移除该二次余量。
- 初版将中心内切膨胀值应用到实体顶点会重复膨胀，已改为实体采样只拒绝致命格并检查 ESDF 正净距。
- A 目标场景证明 SMAC 仍用 `collision_dist=0.30 m` 中心 ESDF 门限，可在 MINCO 和新硬校验执行前拒绝目标；25 次 `smac_not_traversable`，0 次 `trajectory_validation_failed`。证据位于 `docs/ai_refactor_records/data/20261130_envelope_validation/gazebo_right_ab/right_ab/`。
- B 目标场景中，A 的入口/门线/出口真值穿越时刻为 14.51/14.80/15.08 s，确认正向穿越 1 次；B 未穿越，最近门线距离约 0.707 m。证据位于 `gazebo_right_b_goal/right_b_goal/hole_crossings.csv`。
- A 穿出前定位误差中位数约 0.032 m，穿出后约 3.733 m；13.34–18.68 s 的稀疏样本显示误差持续增长而非单次跳变。现有数据不足以区分点云、IMU、Point-LIO 更新或控制输入原因，需要该时段高频原始数据。分析文件为 `b_failure_analysis.json` 与 `post_a_localization_events.csv`。
- 后续复核发现前三轮 Gazebo 均打印 `Envelope-aware validation requires a polygon footprint; using center clearance`，因此这些运行不能作为真实包络验收。运行时全局 costmap 为 `footprint=[]`、`robot_radius=0.1`，局部 costmap 才是 `.358 m` 多边形。随后订阅 `published_footprint` 的实验因该话题是地图系实时姿态而非原始车体系形状，408 次候选全部拒绝；已最终改为直接读取 `trajectory_validation.footprint` 原始多边形，缺失或非法时配置失败，并加互斥快照。构建和 5 个 GTest 已通过，新的正式场景验收另行记录。
- A 成功穿越的实际条件是：B 目标使 SMAC 不必终止于 A 中心，guide 走 `y≈13.925 m` 的偏置通道；穿越 candidate 最低 ROG 净距约 0.316–0.350 m，满足当时的中心 0.30 m 回退校验；实际穿越点相对门线中心切向偏移约 -0.136 m，车头约 5.6°，落在静态扫描可行的 0–12° 区间。证据位于 `gazebo_right_b_goal/right_b_goal/a_crossing_analysis.{json,png}`。
- 原始多边形正式场景 `gazebo_open_space_raw_polygon/open_space/` 已通过：启动日志 `loaded 4 raw footprint vertices`，动作 `SUCCEEDED`，0 次校验拒绝，无中心圆回退。
- 真实 `.358 m` 方形校验下的 B 目标复验 `gazebo_right_b_goal_raw_polygon/right_b_goal/` 中，A 于 11.44/11.74/12.03 s 完成入口/门线/出口正向穿越，B 未穿越。此次穿越点切向偏移约 -0.107 m，车头约 6.37°，与首次成功条件一致；A 穿出前定位误差中位数约 0.038 m，穿出后约 3.989 m。
- 真实包络下 A 目前仍只有 1 次成功样本，连续 A→B 未完成，不能把该结果写成可重复通过。

### Final result

NEEDS_FIX：A 的成功条件已在真实 `.358 m` 方形校验下复现 1 次，证明偏置 guide 与约 6°车头在正式链路中可穿过 A。真实包络已通过构建、GTest、开阔地导航和单次 A 穿越验收；后续主线是 A 穿出后的定位误差增长、B 后半段以及同版本重复穿越与连续 A→B 验收。
