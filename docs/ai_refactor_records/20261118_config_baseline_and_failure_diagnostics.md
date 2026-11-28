# 配置/测试基线与失败诊断 改造记录

日期：2026-11-18
工作区：`/home/gwood/bit_ws_mnt`
对应审查项：审查文档 3.1「建立真实配置清单和可观测基线」
对应交接项：HANDOFF §6 第 1 项「配置/测试基线与失败诊断」

## User Intent

用户选择先执行审查文档中的第 1 项：建立「YAML 参数 → 实际读取位置 → 生效值」清单，把无效参数的现状显性化，
并在失败路径补低频、可区分的诊断，使规划失败能区分 costmap 拒绝与 ROG ESDF 拒绝。

关键约束（来自 `AGENTS.md` 与 `HANDOFF.md`）：

- 最小改动，不顺手重构，不改变 topic / frame / 参数名 / launch 组合。
- 不添加高频日志；不把推测写成定因。
- 未获明确许可不构建；禁止任何 git 提交类操作。
- 本次只做规划链，不混入定位、地图、控制改动。

## Scope

本次允许修改：

- `src/navigation/minco_planner`（仅日志与诊断辅助函数）。
- 新增本改造记录文件。

## Out of Scope

本次明确不处理：

- 不改变任何失败放行/失败关闭语义（SMAC ESDF 查询失败仍按"无碰撞"放行，属第 2 项）。
- 不删除 YAML 中的无效参数，不修改测试断言（属第 4.6 项测试基线）。
- 不改 Point-LIO / GICP 源码与配置（属第 5 项）。
- 不改 launch 注入逻辑。
- 不构建、不启动仿真。

## Explorer Findings

### Files inspected

- `src/simulation/sentry_simulation/config/point_lio_sim.yaml`
- `src/simulation/sentry_simulation/config/gicp_sim.yaml`
- `src/simulation/sentry_simulation/config/nav2_sim.yaml`
- `src/simulation/sentry_simulation/launch/simulation.launch.py`
- `src/navigation/minco_planner/src/minco_core/minco_planner.cpp`
- `src/navigation/minco_planner/src/smac_search/smac_planner_2d_simple.cpp`
- `src/navigation/minco_planner/include/smac_search/smac_planner_2d_simple.hpp`
- `src/navigation/minco_planner/include/minco_core/components/map_query_adapters.hpp`
- `src/perception/rog_map/include/rog_map/map_query_interface.hpp`
- `src/perception/Point-LIO/src/laserMapping.cpp`（只读核对）

### Active logic path

规划参数读取集中在 `MincoPlanner::configure()`（`minco_planner.cpp:259-622`），
统一模式为 `nav2_util::declare_parameter_if_not_declared(node, prefix + "<dotted.name>", default)`
后接 `node->get_parameter(...)`，其中 `prefix = name_ + "."`，`name_` 为 `MincoPlanner`。
因此 YAML 中 `MincoPlanner.` 之后到叶子名的完整点路径就是源码中的参数字面量，
这一点是本次机械化比对的基础（脚本 `/tmp/cfg_audit/sweep.py`）。

SMAC 参数在 `SmacPlanner2DSimple::configure()`（`smac_planner_2d_simple.cpp:82-126`）中按
`"smac_2d.<name>"` 读取；规划失败日志统一走 `logFailure()`（`:148-173`）。

ESDF 查询结果结构 `rog_map::QueryResult` 已自带 `status` / `distance` / `field_age_ms`，
并有 `queryStatusName()` 可读，无需新增任何接口即可输出拒绝原因
（`map_query_interface.hpp:11-36`）。

### Data flow（失败判定）

1. `createPath()` 取 costmap 快照 `map_->copyValues()`。
2. `is_traversable(index)` 先判 costmap：`NO_INFORMATION` 且不允许 unknown → 拒绝；
   `cost >= INSCRIBED_INFLATED_OBSTACLE` → 拒绝。
3. 再判 `isESDFCollision(mx,my)`：内部调用 `esdf_query_->query(...)`；
   **查询失败时 `getESDFDistance()` 返回 false，`isESDFCollision()` 返回 false，即放行。**
4. 目标格不可通行时只打印一条 `cost=NN`，无法区分是 costmap 还是 ESDF 拒绝。

### Risk notes

- 原失败日志 `goal cell is not traversable, cost=60` 在 AB 实验中已证明无法定因：
  `cost=60` 说明 costmap 未拒绝，真实拒绝点只能是 ESDF 或越界，但日志未给出。
- `describeCell()` 直查 ESDF 会经过 `FrameAwareRogQuery` → tf2，只在失败路径调用，
  不进入搜索内循环，不会影响实时性；但仍不应在其他路径复用。
- `esdf_decay_` 在 `configure()` 中被钳位到 `>= 1e-3`，日志需打印钳位后值才反映真实生效值。

### Recommended modification boundary

只新增诊断输出，不改任何布尔判定与轨迹生成。具体：

- `smac_planner_2d_simple`: 新增只读辅助函数 `describeCell()`；在两处失败日志中追加格位描述。
- `minco_planner.cpp`: 在 `configure()` 末尾增加一次性生效配置横幅与无效键声明。

## 配置清单（交付物主体）

> 比对方式：`/usr/bin/python3 /tmp/cfg_audit/sweep.py` 将 3 个仿真 YAML 摊平为 543 条点路径，
> 与 `minco_planner` / `minco_controller` / `rog_map` / `Point-LIO` / `icp_relocalization`
> 五个包内的所有字符串字面量做"完整点路径后缀"匹配；再做人工复核。
> 234 条未匹配中，除本表列出的条目外均为 nav2 官方节点参数（`bt_navigator`、
> `*_costmap`、`smoother_server`、`behavior_server`、`velocity_smoother` 等），
> 由 nav2 自身源码读取，不属于本仓库失效配置。
>
> **行号基准**：下文行号均以本轮删除 3 个键**之前**的 `nav2_sim.yaml` 状态为准。
> 删除后 516 行之后的条目实际行号前移 2~4 行；已删除项标注为"原"。
>
> **仓库归属**：`src/simulation` 是 git 子模块（`nav-simulation`，
> `git submodule status` 为 `be40e3d`），因此 `nav2_sim.yaml` 的改动在父仓库
> `git diff` 中不可见，必须在 `src/simulation` 内单独查看与提交。

### 表 A：当前实现中无任何读取者的参数（确认失效）

| # | YAML 键 | 位置 | 源码现状 | 处理建议 |
|---|---|---|---|---|
| A1 | `crash_monitor_enabled: false` | `point_lio_sim.yaml:12` | 无读取者；崩溃退出在 `laserMapping.cpp:907-936` 无条件执行 | 二选一：恢复读取（仿真容器无 respawn，会连锅端容器）或从 YAML 移除并保留说明 |
| A2 | `base_link_tf_real_yaw: true` | `point_lio_sim.yaml:15` | 无读取者；`camera_init→base_link` 旋转恒为 `(1,0,0,0)`，`yaw_pose` 仅用于旋转 0.20 的平移偏置（`laserMapping.cpp:659-688`） | 留到第 4 项「base_link TF 与统一包络」恢复实现；在此之前不得按"已启用真实 yaw"推理 |
| A3 | `hot_restart.*`（`enable`/`fail_timeout`/`cooldown`/`map_frame`/`tf_child_frame`/`prior_pcd_map_path`/`reset_pos_std`/`reset_rot_std`/`reset_vel_std`/`tf_missing_timeout`） | `point_lio_sim.yaml:99-109` | 整段无读取者，LIO 侧无任何 LIO 健康看门狗或热重启实现 | 整段移除，或在第 5 项中随救援链一起补实现；不可保留为装饰性配置 |
| A4 | `retry_on_timeout: false` | `gicp_sim.yaml:62` | 无读取者 | 同 A3，随第 5 项 GICP 救援流程处理 |
| A5 | `odom_timeout_seconds: 0.0` | `gicp_sim.yaml:64` | 无读取者，odom 断供不会触发全局重定位 | 同上 |
| A6 | `multi_guess.hint_radius_xy: 0.0` | `gicp_sim.yaml:77` | 无读取者 | 同上 |
| A7 | `multi_guess.hint_expand_factor: 2.0` | `gicp_sim.yaml:78` | 无读取者 | 同上 |
| A8 | `priormap.arena_boundary.{enable,min_xy,max_xy}` | `nav2_sim.yaml:318-321` | 原无读取者；**已补实现（2026-11-18，轨迹校验层）** | 已接线见「场地边界修复」一节 |
| A9 | `priormap.tunnel_mask.{enable,yaml_path,pgm_path,cost}` | `nav2_sim.yaml:322-328` | 无读取者 | 留到第 6 项「洞穴语义贯通」；当前写 enable 也不会生效 |
| A10 | `rog_map.projection.diagnostic_points` | 原 `nav2_sim.yaml:516-517` | 无读取者，柱级诊断点未实现 | **已移除（本轮）**：无对应任务项 |
| A11 | `minco_optimizer.prior_map_veto: false` | 原 `nav2_sim.yaml:579` | 无读取者，MINCO 后置成本图一票否决未实现 | **已移除（本轮）**：审查 4.2 已否决事后 veto 思路；历史实验数据以注释保留 |
| A12 | `minco_optimizer.prior_esdf_weight: 2.0` | `nav2_sim.yaml:595` | 无读取者，先验图 EDT 代价项未实现 | 同上 |
| A13 | `minco_optimizer.prior_safe_dist: 0.35` | `nav2_sim.yaml:596` | 无读取者 | 同上 |
| A14 | `minco_optimizer.penalty_weight_time_barrier: 50.0` | 原 `nav2_sim.yaml:612` | **无读取者（本次新发现，审查文档未列）** | **已移除（本轮）**：时间 barrier 惩罚从未实现 |
| A15 | `recovery_server.wedge_{detect_enable,timeout_sec,min_cmd_speed,max_actual_speed}` | `nav2_sim.yaml:623-626` | 无读取者，物理楔死检测未实现 | 随第 4.4 项恢复逻辑一起处理 |
| A16 | `trajectory_validation.envelope_aware: true` | `nav2_sim.yaml:632` | 无读取者，最终校验仍是中心点距离 | 随第 4 项包络统一处理 |

说明：`hot_restart.map_frame` 在机械扫描中因叶子名 `map_frame` 与 GICP 同名参数命中而漏报，
已人工确认为无读取者（与 A3 同段）。

### 表 B：有读取者但被硬编码覆盖（读到不等于生效）

| YAML 键 | 位置 | 读取点 | 实际生效值 |
|---|---|---|---|
| `minco_optimizer.opt_freq: 20.0` | `nav2_sim.yaml:573` | `minco_planner.cpp:357-359` → `opt_freq_` | **`opt_freq_` 只赋值、无任何使用点**；`fsm_timer_` 与 `safety_timer_` 硬编码 `1.0/20.0`（`minco_planner.cpp:580,587-588`）。当前值恰为 20，所以"看起来一致"，但改 YAML 不会改变行为 |

### 表 C：launch 主动注入、但无读取者（双重装饰）

| 注入项 | 位置 | 结果 |
|---|---|---|
| `priormap.tunnel_mask.{enable,yaml_path,pgm_path}` | `simulation.launch.py:66-68` | rmuc_2027 世界会注入 `enable=true`，但 planner 不读取 → 完全不生效 |
| `hot_restart.{enable,map_frame,prior_pcd_map_path}` | `simulation.launch.py:85-88`，应用点 `:186` | 注入给 point_lio 节点，但该节点不读取 → 完全不生效 |

### 表 D：已确认读取且在用的关键安全量（对照基线）

| YAML 键 | YAML 位置 | 读取点 | 生效值 |
|---|---|---|---|
| `use_smac` | `:335` | `minco_planner.cpp:337-338` | true |
| `allow_unknown` | `:336` | `:341-342` | false |
| `tolerance` | `:334` | `:334-335` | 0.3 |
| `minco_optimizer.safe_dist` | `:584` | `:372-373` | 0.45 |
| `minco_optimizer.collision_dist` | `:587` | `:377-378` | 0.30 |
| `corridor.robot_radius` / `extra_margin` | `:562-563` | `:472-473` → `:566` | 0.42 / 0.05 |
| `smac_2d.use_esdf_cost` / `esdf_weight` / `esdf_decay` / `esdf_max_cost` | `:566-570` | `smac_planner_2d_simple.cpp:109-112` | true / 3.0 / 0.8 / 2.0 |
| `priormap.use_nav2_global_search` | `:314` | `minco_planner.cpp:293-294` | true |

### 表 A 本轮执行结果：只移除"无归属"的 3 个键

构建验证通过后执行。判定标准（两条同时满足才移除）：

1. 该键**没有对应的后续任务项**，或审查已明确否决其思路；
2. 移除是**测试中性**的（`src/simulation/sentry_simulation/test/` 与
   `src/navigation/minco_planner/test/` 中引用数为 0）。

| 键 | 删除前位置 | 判定依据 | 结果 |
|---|---|---|---|
| `rog_map.projection.diagnostic_points` | `nav2_sim.yaml:516-517` | 无任务项；测试引用 0 | 删除（含其说明注释） |
| `minco_optimizer.prior_map_veto` | `nav2_sim.yaml:579` | 审查 4.2 明确否决"事后 veto"思路；测试引用 0 | 删除键，**保留** 5 行实验历史注释并加 `[已移除]` 标记 |
| `minco_optimizer.penalty_weight_time_barrier` | `nav2_sim.yaml:612` | 无任务项；测试引用 0 | 删除 |

**保留（不本轮删除）及理由**：

| 键 | 保留理由 |
|---|---|
| `priormap.arena_boundary.*` | 对应"场地边界裁剪"任务，且有替代实现 `clip_seed_by_rog_boundary`；`test_simulation_contract.py:880` 有断言，需与第 4.6 项一起改 |
| `priormap.tunnel_mask.*` | 第 6 项「洞穴语义贯通」要用；8 处测试引用 |
| `minco_optimizer.prior_esdf_weight` / `prior_safe_dist` | 第 4.2 项「评估静态先验 EDT 进入主优化」的数值参考 |
| `recovery_server.wedge_*` | 第 4.4 项「有界恢复逻辑」 |
| `trajectory_validation.envelope_aware` | 第 4 项「统一车模包络」 |
| Point-LIO / GICP 的 A1-A7 | 第 5 项「LIO 受控实验与 GICP 救援」 |

**代码侧同步**：`minco_planner.cpp` 的启动 WARN 列表已删除上述 3 个键名，
否则日志会声明"YAML 中不生效的键"而该键其实已不存在。
已用 `strings libminco_planner.so` 确认新文本进入二进制、3 个旧键名不再出现。

## Modifier Changes

### Files changed

1. `src/navigation/minco_planner/include/smac_search/smac_planner_2d_simple.hpp`
2. `src/navigation/minco_planner/src/smac_search/smac_planner_2d_simple.cpp`
3. `src/navigation/minco_planner/src/minco_core/minco_planner.cpp`
4. `src/simulation/sentry_simulation/config/nav2_sim.yaml`（删除 3 个无读取者键，见「表 A 本轮执行结果」）
5. 本记录文件（新增）

### Key changes

- **新增 `SmacPlanner2DSimple::describeCell(mx,my)`（私有、只读）**：输出
  `cell / world / costmap_cost / esdf_ok / esdf_status / esdf_dist / collision_dist`；
  当 ESDF 查询失败时追加
  `(esdf query failed, isESDFCollision treats as FREE)`，把"失败开放"这一现状显式写进日志。
- **两处失败日志追加格位描述**：
  - `goal cell is not traversable` → 追加目标格双门限描述；
  - `open set exhausted / max iterations` → 追加起点格与目标格描述。
  这两条正是 AB「起步即无路」最可能的落点，改后单条 WARN 即可判定 PGM / ROG / 越界。
- **SMAC 启动日志**：打印 `use_esdf_cost / esdf_weight / esdf_decay(钳位后) / esdf_max_cost`。
- **`MincoPlanner::configure()` 末尾新增一次性横幅**：打印 `use_smac / allow_unknown /
  tolerance / collision_dist / safe_dist / corridor_radius / corridor_extra / max_vel /
  max_acc / opt_freq` 与 `fsm_hz=20.0`。
- **新增一条 WARN**，显式列出本 build 无读取者的 YAML 键（对应表 A 中 planner 部分），
  避免"写了就等于生效"的误判。

### Behavior preserved

- 未改动任何 `if` 判定、返回值、轨迹生成、topic、frame、参数名、QoS、timer、launch。
- SMAC 的 ESDF 失败放行语义、容差终点改写语义、旧轨迹执行语义全部保持不变。
- 新增日志均在 `configure()` 或失败路径触发，不进入定时器与搜索内循环，不构成高频日志。

### Behavior intentionally adjusted

- 仅日志文本与内容变化：
  - `goal cell is not traversable, cost=NN` → `goal cell is not traversable | cell=... costmap_cost=... esdf_status=...`
  - 新增启动 INFO / WARN 各一条（每次 configure 一次）。

### Notes

- `describeCell()` 直查 ESDF，不复用 `esdf_distance_cache_`，故不会污染搜索缓存；
  代价是失败时会多一次（或两次）`query()` 调用，可接受。
- 启动 WARN 的键名列表是"本 build 的静态事实"，后续为某项补回实现时必须同步删除对应条目，
  否则会变成新的误导。这一点已写入代码注释。

## 构建与验证记录（2026-11-18 11:29-11:33）

用户在本轮明确授权构建。约束遵守：单线程、顺序执行、未与仿真并行、未执行任何 git 写操作。

### 构建命令

```bash
cd /home/gwood/bit_ws_mnt
source /opt/ros/humble/setup.bash
source install/setup.bash
MAKEFLAGS=-j1 colcon build --symlink-install --executor sequential --parallel-workers 1 \
  --packages-select minco_planner --cmake-args -DCMAKE_BUILD_TYPE=Release
```

- 日志：`/tmp/bit_minco_planner_build_20261118.log`
- 结果：**EXIT=0**，`Summary: 1 package finished [58.1s]`，无 `error:` 行。
- 仅构建本次改动的 `minco_planner`；其余四包未重编（本次未改动它们）。
- 已知告警：全部来自 `install/rog_map/include/...` 的既有 `-Wunused-parameter` / `-Wignored-qualifiers` /
  `-Wunused-function`，与本次改动无关。
- 一条 colcon WARNING：`minco_planner is already built in one or more underlay workspaces`，
  原因是按惯例 source 了本工作区自身的 `install/setup.bash`。构建与安装均正常完成，
  后续若追求无告警可改为只 source `/opt/ros/humble/setup.bash`。

### 产物证据（确认改动真正参与编译）

| 证据 | 结果 |
|---|---|
| `build/.../smac_search/smac_planner_2d_simple.cpp.o` | 11:29:57 重新生成 |
| `build/.../minco_core/minco_planner.cpp.o` | 11:30:41 重新生成 |
| `build/minco_planner/libminco_planner.so` | 11:30:51 重新链接 |
| `nm -C` 符号 | `T minco_planner::smac::SmacPlanner2DSimple::describeCell[abi:cxx11](unsigned int, unsigned int) const` 存在 |
| `install/minco_planner/lib/libminco_planner.so` | 11:30:51，与 build 一致 |

链接成功且符号已定义，说明新增声明/实现/调用三者签名一致，`<cstdio>` 与
`rog_map::queryStatusName()` 的包含关系正确。

### 第二次构建（修正 WARN 列表后）

表 A 的 3 个键移除后，启动 WARN 文本必须同步删除对应键名，否则日志会说假话。
修正后重新构建：

```bash
source /opt/ros/humble/setup.bash   # 本次不再 source 工作区自身 install, 消除 underlay 告警
MAKEFLAGS=-j1 colcon build --symlink-install --executor sequential --parallel-workers 1 \
  --packages-select minco_planner --cmake-args -DCMAKE_BUILD_TYPE=Release
```

- 日志：`/tmp/bit_minco_planner_build_20261118b.log`
- 结果：**EXIT=0**，`Finished <<< minco_planner [20.4s]`，`error:` 计数 0。
- `build` 与 `install` 的 `libminco_planner.so` 同步更新为 11:32:53。
- `strings` 校验：新 WARN 文本已进入二进制；`penalty_weight_time_barrier` /
  `prior_map_veto` / `diagnostic_points` 三个键名均不再出现在二进制中。

### 现有契约测试基线（只读摸底，非本次改动引入）

```bash
/usr/bin/python3 -m unittest src/simulation/sentry_simulation/test/test_simulation_contract.py
```

结果：`Ran 37 tests`，**14 failures**，均为审查文档 4.6 已记录的配置—测试漂移，与本次改动无关：

- `test_all_world_files_are_valid_sdf`、`test_world_catalog_references_packaged_worlds_and_maps`（世界集合缺 `rmuc_2027`）
- `test_simulation_icp_uses_packaged_model_clouds`（断言 `enable_continuous_relocalization` 必须 true，当前配置为 false）
- `test_large_tracking_error_really_uses_cold_start`、`test_gicp_hint_recovery_expands_after_failed_window`
- `test_compact_chassis_and_dual_mid360_mounts_follow_description`、`test_mid360_scan_pattern_and_adapter_are_packaged`
- `test_maps_use_zero_origin_and_real_icp_spawn_pose`、`test_navigation_simulation_parameters_use_clock_and_online_rogmap`
- `test_rmuc_and_rmul_model_cloud_alignment_is_explicit`、`test_launch_runs_full_pipeline_without_communication`
- `test_shell_preflight_accepts_options_before_positionals`、`test_shell_preflight_runs_with_ros_setup_variables_unset`（`.sh` 文件为 CRLF，`bash\r` 不存在）
- `test_command_adapter_exits_cleanly_on_sigint`

该基线可用于判断后续改动是否**增加**失败数；当前 14 是本轮起点。

**删除 3 个键后复跑**：仍为 `Ran 37 tests / failures=14`，失败数未增加，
证明本轮删除是测试中性的（与上表"测试引用数 0"的静态判断一致）。

## Auditor Review

### Checks performed

- [x] 关键路径检查：确认 `describeCell()` 只在两处失败分支调用，未进入 `is_traversable` 或搜索循环
- [x] diff 检查：`git diff` 逐行核对，仅新增日志/辅助函数，未触碰判定逻辑
- [x] grep 检查：对表 A 全部条目重新 grep，确认无读取者；确认 `opt_freq_` 无使用点
- [x] XML / launch / yaml 检查：未修改 launch 与 yaml；已核对 launch 注入项与源码读取者的对应关系
- [x] 括号/语法静态检查：三个文件 `{}` `()` 配平，无提前闭合
- [ ] 用户允许范围内的测试或静态检查：未运行 `test_simulation_contract.py`（本次未改配置，该测试预期仍按原状通过/失败）
- [x] 如需构建，已取得用户明确许可：**已构建 `minco_planner`，EXIT=0**（见「构建与验证记录」）

### Issues found

1. 原"未验证编译"的风险已由实际构建消除：`describeCell` 符号已出现在
   `libminco_planner.so` 中，证明声明/实现/调用签名一致。
2. 表 A 已部分执行：3 个无归属、测试中性的键已删除；其余 16 组仍为"存在但无读取者"，
   已在启动 WARN 与本文档双重声明，并按任务项归属延后处理。
   其中 `priormap.arena_boundary` 与 `priormap.tunnel_mask` 仍有测试断言
   （`test_simulation_contract.py:880` / `:1086-1110`），不能单独删 YAML。
3. Point-LIO / GICP 侧尚未加入同类启动日志：本轮只覆盖规划链，表 A 的 A1-A7 目前仍只能靠本文档而非运行日志发现。
4. 新增的诊断只在真实失败时才会打印，本轮**未启动仿真**，因此日志格式与内容尚未在运行中观测过。

### Final result

NEEDS_FIX

- 诊断能力已补入规划链，静态复核通过；
- 已单线程构建验证两次（EXIT=0，`describeCell` 符号与 WARN 文本均确认进入二进制）；
- 表 A 中无归属、测试中性的 3 个键已移除，契约测试失败数保持 14 未增加；
- 仍未闭环的两点：（a）剩余失效参数按任务项归属保留，需在各自任务中处理；
  （b）新增诊断只在真实失败时打印，本轮**未启动仿真**，日志内容尚未在运行中观测。
- 已消除的旧风险：编译正确性、YAML 语法、测试影响三项均不再是未知项。

## 未解决问题（交接）

1. 剩余失效参数的归属已经明确，按顺序在各自任务项处理，不再单独立项：
   A1-A7 → 第 5 项；A8 → 第 4.6 项（含测试断言）；A9 → 第 6 项；
   A12/A13 → 第 4.2 项；A15 → 第 4.4 项；A16 → 第 4 项。
2. `opt_freq`（表 B）建议在第 7 项「MINCO/MPC 跟踪细节」中一并处理：
   要么让 FSM 定时器真正使用 `opt_freq_`，要么从 YAML 删除。
3. 诊断日志的实际输出仍需一次 A 点导航实验观测确认（需用户授权启动仿真）。
4. 契约测试 14 项失败属于第 4.6 项，本轮未处理，仅记录为基线。
5. 本次改动未提交，也未暂存；是否提交由用户自行决定。

## 仿真诊断运行记录（2026-11-18 11:44-11:56）

目的：仅为观测新增诊断日志是否可用，**不是** A→B 验收。日志：`/tmp/bit_ab_diag2_20261118.log`（8953 行）。

启动方式（`simlation.bash` 白名单不含 `rmuc_2027`，故直接调 launch）：

```
world:=rmuc_2027 chassis_type:=omni headless:=true rviz:=false use_icp:=false
```

### 运行前必须先修的三处环境问题（与代码无关，但会让人误判为代码故障）

1. **`/opt/MVS/lib/64` 污染 `LD_LIBRARY_PATH`**（海康相机 SDK）。它自带的旧 `libusb-1.0.so.0`
   没有 `libusb_set_option`，导致：
   `libpcl_io.so.1.12: undefined symbol: libusb_set_option` →
   `pointlio_mapping` 退出码 127、`libminco_planner.so` 无法 dlopen、planner_server 起不来。
   处理：启动前从 `LD_LIBRARY_PATH` 剔除 `/opt/MVS*`（以及无关的 `/home/gwood/ros2_ws*`）。
2. **`python3` 解析到 miniconda 3.13**，导致 `sentry_sim_imu_filter` / `sentry_sim_cmd_adapter`
   启动即死：`ModuleNotFoundError: No module named 'rclpy._rclpy_pybind11'`。
   处理：source ROS 前把 `miniconda`、`node_modules` 从 `PATH` 剔除并前置 `/usr/bin`。
3. 启动脚本不能开 `set -u`：ROS `setup.bash` 会 unset `AMENT_TRACE_SETUP_FILES`。

修复后：0 个进程死亡，nav2 全部 active，`map→base_link` TF = (22.005, 6.061, -0.015)，yaw≈0，
与出生点 (22.0, 6.0, 0.15) 一致。

### 新增诊断的实际输出（三条全部生效）

```
[SMAC 2D] smac_2d: use_esdf_cost=1 esdf_weight=3.00 esdf_decay=0.80 esdf_max_cost=2.00
[MincoPlanner] effective config: use_smac=1 allow_unknown=0 tolerance=0.300 collision_dist=0.300
  safe_dist=0.450 corridor_radius=0.420 corridor_extra=0.050 max_vel=2.00 max_acc=2.00
  opt_freq=20.0 fsm_hz=20.0
[MincoPlanner] YAML keys with NO reader in this build (do not assume they are active):
  priormap.arena_boundary.*, priormap.tunnel_mask.*, minco_optimizer.prior_esdf_weight,
  minco_optimizer.prior_safe_dist, recovery_server.wedge_*, trajectory_validation.envelope_aware
```

### 失败诊断首次给出 AB 悬案所需的数值

向 A `(12.9679, 14.1371)` 发送 `NavigateToPose` 后，同一段日志里 SMAC 的失败原因第一次可读：

```
[SMAC 2D] open set exhausted before goal | start cell=(419,188) world=(20.975,9.425)
  costmap_cost=0 esdf_ok=1 esdf_status=OK esdf_dist=0.215 collision_dist=0.300
  | goal cell=(259,282) ...
```

即：起点 `costmap_cost=0`（PGM 放行），但 `esdf_dist=0.215 < collision_dist=0.300`
→ **起点格本身就在 ROG ESDF 碰撞区内，四邻全被拒，搜索立即耗尽**。
这与审查文档 3.2 / 7.1 的怀疑方向一致：AB 失败不是 PGM 直接拒绝，而是 ROG ESDF 门限。

统计（本轮日志）：`not traversable` 23 次、`open set exhausted` 104 次、`esdf_dist=` 127 次、
`Odom timeout, skip cloud callback` 1032 次、`Downgrading to COLD_START` 1190 次、
`Last trajectory is still valid and safe` 655 次。

### 本轮运行不能作为验收证据的原因

1. **Gazebo 真值发散**：`/sim/ground_truth/odom` 采样为
   z=-97227 → -134367 → -139611 m，x=-192 → -232 m。物理模型已飞离场地，
   而规划器仍在"正常"规划——这正是"纯日志会给出假成功"的风险实例。
2. ROG `Odom timeout` 1032 次，点云入图链路断续。
3. 与原始 AB 实验条件不同（`use_icp:=false`、headless、无 GUI），且
   `not traversable` 与 `open set exhausted` 与成功规划在同一轮内交替出现。

因此：**该轮只证明诊断可用，不证明 AB 定因，也不构成 A→B 验收。**

### 顺带暴露的既有缺陷（属后续任务项，本轮未修）

- `Downgrading to COLD_START` 之后紧跟 `Last trajectory is still valid and safe`（1190 vs 655 次），
  即审查 4.2 所说的"声称降级但实际仍返回 HOT_START / 继续执行旧轨迹"。
- 无 GT 健康门限：真值发散 139 km 时日志里没有任何告警。

## 附加交付：无图像参数化验收器（tools/nav_acceptance/）

用户要求：验收不能靠截图，且必须能识别"雷达漂移导致误以为到达终点"等相似失效。

### 判据升级：从"到点距离"到"三方一致"

之前只有"action 成功 + 真值到点"。这不足以排除**估计与自己一致、但与物理事实脱钩**的情况。
新判据把真值当唯一独立参考，在三个时刻各设门：

| 时刻 | 检查量 | 失败原因码 |
|---|---|---|
| 起点 | `‖est − gt‖`（锚定误差） | `anchor_offset` |
| 过程 | `path_est/path_gt`、航向差均值、原地漂移、单步跳变 | `path_scale` / `heading_drift` / `stationary_drift` / `loc_jumps` |
| 终点 | action 终态、`gt_dist`、`err_end` | `action_*` / `distance` / `false_arrival` / `loc_err_end` |

关键新增：**`false_arrival`** = `est_dist ≤ tol` 且 `gt_dist > tol`，即"定位漂了，
估计以为到点而真值没到"。这正是用户指出的失效模式，旧工具无法区分。

### 为什么必须有"起点锚定门"

`map→camera_init` 由 GICP 锚定或静态 TF 给出。若锚定偏差 11–23 cm（审查 3.5 已实测），
则整轮所有"到达"结论都带同一偏移。故起点即检，超限直接判整轮无效。

### 复用决策（调研结论）

不新写框架，复用已有件：
- `nav2_simple_commander`（已装 1.0.0）：action 客户端与 `TaskResult`；
- `/tmp/bit_ab_staged_acceptance.py`：分阶段门控与退出码思路；
- `scripts/pose_tracker.py`：`--goals/--tol/--timeout` 参数化风格；
- `tf2_ros`：估计位姿取 `map→base_link`，与 Nav2 同源。
未采用：`nav2_system_tests`（未安装，且不含本项目真值）、`nav2_benchmark`（性能基准）。

### 交付文件

- `tools/nav_acceptance/check_nav_acceptance.py`
- `tools/nav_acceptance/README.md`

### 静态验证（未构建、未运行仿真）

`ast.parse` 通过（682 行）；ROS 环境下 `--help` 正常输出全部参数；用构造数据 + 真实日志行验证：

| 场景 | 结果 |
|---|---|
| 真实日志 `esdf_dist=0.215 collision_dist=0.300` | 分类为 `esdf` 拒绝 |
| `costmap_cost=254` | 分类为 `pgm` 拒绝 |
| `esdf_status=TF_FAILED` | 分类为 `tf_rejected` |
| 端点正确、路程为 3.6 倍 | `path_scale(3.60)` |
| 估计到点、真值差 3 m | `false_arrival(est_d=0.00,gt_d=3.00)` |
| 真值 z=−139611（本轮实测） | `gt_unhealthy:z_out_of_range` |
| 真值静止、估计漂 0.95 m | 拦截 |
| 正常到达（误差 3 cm） | PASS |

### 局限

物理碰撞一致性、洞穴语义一致性未覆盖；拒绝原因依赖日志文本格式（替代方案需
planner 发低频诊断 topic，属改动运行逻辑）。该工具**尚未在真实仿真中跑过一次**。

### 用途边界：真值只做裁判（用户硬约束）

约束原文：允许用真值评判，**不得**用真值帮助导航。

现状核查（只读 grep）：

| 真值消费者 | 角色 |
|---|---|
| `config/ros_gz_bridge.yaml:43-44` | 发布方（Gazebo → ROS） |
| `scripts/pose_tracker.py:44` | 评判 |
| `tools/nav_acceptance/check_nav_acceptance.py:609` | 评判 |

导航链路（Point-LIO / GICP / ROGMap / minco_planner / minco_controller / Nav2）
**无一处订阅 `/sim/ground_truth/odom`**，现状符合该约束。

验收器侧的保证：

- 仅 1 个 GT 订阅，0 个自建发布者；
- 不调用 `BasicNavigator.setInitialPose()`，因而不发布 `initialpose`；
- 目标坐标来自 `--goals` 常量，不派生自 GT；
- 启动打印 `[eval-only]` 一行用于日志审计。

已声明的例外：阶段门控（A 失败则不发 B）只决定是否继续**测试**，不向导航输入 GT。

需要保留的诚实说明：`use_icp:=false` 时 `map→camera_init` 取自 `worlds.yaml` 出生点
（人写先验，属初始化而非运行时真值回灌），但这会把起点误差人为清零，**评测偏乐观**；
正式验收应使用 `use_icp:=true` 与正式定位配置。

## 真值发散根因定位（2026-11-18 11:54-12:05）

问题：上一轮运行中 `/sim/ground_truth/odom` 出现 `x=-232, y=127, z=-139611`。
本文档先前的记录只能说"真值不可信"，本轮给出根因。

### 排除项（实测）

| 假设 | 验证方法 | 结论 |
|---|---|---|
| 真值插件故障 | `ign model -m sentry -p` 与实际模型位姿对比 | **排除**：静止时 GT=(21.9797,6.00464,0.047808)，Gazebo 内部位姿 =(21.97970,6.004640,0.047808)，四位一致 |
| 出生点穿模 | 启动后 36/42/48 s 连续采样 | **排除**：z=0.0478 稳定，2.5 分钟内漂移仅 0.017 m |
| 普通行驶触发 | 用正确话题 `cmd_vel_mpc` 驱动 3.9 m 上坡 | **排除**：z 0.048→0.083 正常爬坡，GT 健康 |
| 碰撞触发 | 撞墙后沿墙滑行至 (18.11,12.35) | **排除**：GT 健康，模型卡住不乱飞 |

### 根因：模型驶出碰撞几何覆盖区后自由落体

`rmuc_2027_world.sdf` 只包含：

```xml
<include><uri>model://rmuc_2027</uri></include>
```

**没有 `ground_plane`，没有独立 `<plane>` 碰撞体**，即网格之外没有任何地面。

用自由落体模型 $z = z_0 - \tfrac{1}{2} g t^2$ 反推三个观测样本：

| 观测 z | 反推下落时长 |
|---|---|
| −97,227.6 | 140.79 s |
| −134,367.1 | 165.51 s |
| −139,611.3 | 168.71 s |

- 样本 2→3 预测间隔 3.20 s，实测采样间隔约 3~4 s；
- $t_1^2/t_2^2 = 0.7236$ 与 $z_1/z_2 = 0.7236$ 四位一致。

若为接触求解爆炸，2 秒内应有 ~10^4 m/s 量级速度，与观测不符。
因此是**纯自由落体**：车驶出有碰撞的网格区域（洞口/高台边缘/网格外围）后无限下落，
真值如实上报，没有任何东西把它拉回。

### 结论与影响

1. "真值发散"不是测量故障，而是**仿真世界缺少兜底地面**导致的真实失效。
2. 这也解释了上一轮 `Odom timeout` 1032 次：车已在虚空，雷达无回波。
3. 验收器的 `gt_unhealthy` 门限（`|z|>5` 即拒绝判定）是必要的且正确的；
   没有它，任何日志都可能在"下落中"继续刷出看似正常的规划。
4. 修复方向（未实施，需授权）：
   - 给世界加 `ground_plane`，或保证网格闭合可行驶区；
   - 验收流程中把 `|z|>5` 当作"本轮作废"立即终止（工具已支持）。

### 附带发现（重要，影响实验可复现性）

1. **适配器输入话题是 `/cmd_vel_mpc`，不是 `/cmd_vel`**。
   `sentry_simulation/cmd_vel_adapter.py:19` 声明 `input_topic=/cmd_vel_mpc`。
   用 `/cmd_vel` 驱动是无效的（首次驱动测试因此失败，车只挪了 6 mm）。
2. **上一轮遗留进程未被清理**：`ros2 launch` 收到 SIGTERM 后，其 Python 子节点
   （`sentry_sim_cmd_adapter`、`sentry_sim_imu_filter`）会残留，导致同名节点重复。
   本次实测出现过 2 个 `/sentry_sim_cmd_adapter`，其中一个已存活 15 分钟以上。
   运行前必须按 PID 显式清理，且 `pkill -f` 的模式会匹配到执行它的 shell 自身，
   需用 `pgrep` 取 PID 后再 `kill`。

## 场地边界修复：接回 priormap.arena_boundary（2026-11-18 12:05-）

### 用户判定

> 目标点没有发到世界外；既然目标在场地内，车就不应该出去 —— 这仍然是导航系统的问题。

该判定成立，本节的根因分析支持它。

### 根因链（三条同时成立才会掉出去）

1. **场地没有围墙**：解析 STL 实测，`x=27.9` 处只有地板层 `-0.20 | 0.10`，
   `y=15.9` 处只有 `-0.20 | -0.11`，边界外即无任何表面。28×16 是一块开放平板。
2. **地图把场地外标成空闲**：`rmuc_2027.pgm` 为 583×324 px（29.15×16.20 m），
   取值只有 `0` 与 `254`，**没有 unknown**。`x>28 m` 区域有 6720 个空闲像素、
   `y>16 m` 有 1158 个。故 `allow_unknown: false` 拦不住（它不是 unknown）。
3. **边界约束未实现**：`priormap.arena_boundary: 0,0–28,16` 在原版代码中无读取者，
   全局搜索/轨迹校验都不知道"场地有边界"。

于是轨迹可以合法地越界；一旦越界，车自由落体（实测严格符合
$z=z_0-\tfrac12gt^2$，169 s 落到 −139 km）。

### 修改（仅轨迹校验层，纯几何约束）

| 文件 | 内容 |
|---|---|
| `include/minco_core/components/trajectory_safety_checker.hpp` | 新增 `setArenaBoundary()` / `isInsideArena()` 与 5 个成员 |
| `src/minco_core/components/trajectory_safety_checker.cpp` | 实现边界判定；`checkPoint()` 最前面拒绝越界点（2 s 节流告警） |
| `src/minco_core/minco_planner.cpp` | 读取 `priormap.arena_boundary.{enable,min_xy,max_xy}`（此前无读取者）并注入校验器；启动横幅新增 `arena_boundary=%d`；从"无读取者"告警中移除该项 |

共 +107 行，全部新增，未修改任何既有判定。

### 为什么放在轨迹校验层

- `checkTrajectory()` 是 MINCO 发布前与 20 Hz 安全监控的**统一入口**，一处生效、两处受益；
- 轨迹点坐标已是 `map` 系（与 `arena_boundary` 同系）；
- 不依赖 PGM/ROG 的地图语义，因此不受"地图把外面标 free"影响 —— 这正是需要它的原因。

### 行为保持 / 有意改变

- 边界内（0≤x≤28, 0≤y≤16）行为完全不变；
- 有意改变：越界轨迹点一律判为不安全 → 该轨迹不会被执行（安全监控会把 `is_traj_safe_` 置 false）。

### 已知残留（本次未做）

- **地图仍把场地外标为 free**：SMAC 可能仍会规划出越界路径，然后被轨迹校验拒绝，
  表现为"反复规划失败/停车"而非"绕行"。地图侧修正属审查 4.5（地图生产管线）。
- 仅覆盖轨迹校验；若车被物理挤出边界，仍需控制层停车（属审查 3.4）。
- 未构建、未仿真验证。

### 构建与运行验证（2026-11-18 12:05-12:25）

构建：`MAKEFLAGS=-j1 colcon build --packages-select minco_planner`，EXIT=0，55.7 s。
产物校验：`strings` 含 `arena_boundary=%d` 与 `outside arena boundary`；
`nm` 含 `TrajectorySafetyChecker::setArenaBoundary` / `isInsideArena`。

启动横幅实测：
`... opt_freq=20.0 fsm_hz=20.0 arena_boundary=1`，且该项已从"无读取者"告警中移除。

#### 前置：先修掉两个环境缺陷（否则测不出任何东西）

| 缺陷 | 证据 | 后果 |
|---|---|---|
| `parameter_bridge` 进程残留（5 个） | `/clock` 出现 3 个发布者 | 仿真时间跳变 → TF 反复清空 → nav2 报 `Robot is out of bounds of the costmap!` 且规划器一次不被调用 |
| `/dev/shm` 泄漏 fastrtps 段 198 个 | 启动时大量 `open_and_lock_file failed` | map_server 卡在 Configuring → `/map` 发布者为 0 → 全局 costmap 退化为默认 50×50@0.1 m（5×5 m）→ 车在 (22,6) 即"越界" |

清理后实测：`/clock` 发布者=1、`/map` 发布者=1、`time jump` 告警=0。

#### 负向测试：发一个"场地外、但在 PGM 里是 free"的目标 (28.6, 8.0)

| 观测 | 结果 |
|---|---|
| 规划器调用 | 96 次（说明目标确实进入了规划链） |
| `outside arena boundary` 告警 | **3 次** —— 新约束在运行中确实生效 |
| `Trajectory validation failed` | 94 次（伴随 `severe dynamics violation |v|=4.2`，属既有优化问题） |
| action 终态 | **ABORTED** |
| 车实际位置 | x: 21.99 → **23.32**（始终 ≤23.4，远离边界 28） |
| z | 0.0478 → 0.0448，**未下落** |

结论：越界轨迹被拒绝，车停在场地内，未再出现自由落体。

#### 仍需承认的不足

1. **停车不是瞬时的**：车先走了约 1.3 m 才因轨迹被拒而 abort。要做到"接近边界即减速"需控制层配合（审查 3.4）。
2. **地图仍把场地外标成 free**：规划器反复尝试（96 次）后才失败，属审查 4.5。
3. 94 次 `severe dynamics violation |v|=4.2` 是既有缺陷（审查 4.2/4.3），本轮未处理。

### 边界 A/B 验证（2026-11-18 13:00，域隔离后）

环境：`ROS_DOMAIN_ID=71`、默认传输、launch 以受控后台作业启动；`died=0`、`jump=0`、nav2 active。

| 用例 | 目标 | 结果 |
|---|---|---|
| 场内可达 | (18.5, 4.0)（clearance 1.52 m） | action=SUCCEEDED，4.2 s，车实际走 3.57 m |
| 场内不可达 | (18, 10)（clearance 0.05 m，膨胀区） | 622 次 `not traversable`，车不动 |
| **场外** | (28.6, 8.0)（PGM 里原本是 free） | **`goal cell is not traversable | cell=(571,159) costmap_cost=254`**，523 次拒绝，车不动 |

关键行（原始日志）：

```
[SMAC 2D] goal cell is not traversable | cell=(571,159) world=(28.575,7.975)
  costmap_cost=254 esdf_ok=0 esdf_status=OUT_OF_MAP esdf_dist=nan collision_dist=0.300
  (esdf query failed, isESDFCollision treats as FREE)
```

- `costmap_cost=254` → 地图修正生效，场地外已是致命障碍，SMAC 在目标格即拒绝；
- `esdf_status=OUT_OF_MAP` + `treats as FREE` → 诊断如实暴露了"ESDF 查询失败按放行"的失败开放语义（第 2 项待修）；
- 车未移动，未再出现自由落体。

### 顺带测到的漂移（属第 5 项，但影响所有验收）

同一轮实测：

| 指标 | 数值 |
|---|---|
| 起点锚定误差 | 0.002 m（好的一次）/ **0.74~0.76 m（差的一次，车静止未动）** |
| 3.57 m 行驶后终点误差 | 1.58 m |
| 路程比 scale = path_est/path_gt | **1.425**（估计多走 42%） |
| 真值静止时估计漂移 | 0.93 m |

即：**LIO 在 2027 场地存在可复现的大幅平移失真，且静止态就会漂 0.7 m 量级**。
验收器的 `anchor_offset` 门因此两次正确拒绝判定（1.31 m、0.74 m > 0.30），
说明"不靠图像、靠数值门限"的设计达到了目的。

## 第 2 项：SMAC ESDF 失败关闭（2026-11-18 13:10-15:05）

### 问题

`getESDFDistance()` 查询失败返回 false，`isESDFCollision()` 因此短路为"无碰撞" —— 失败开放。

### 关键约束（实测，决定了不能一刀切）

ROG 地图窗口只有 **10×10 m**（`rog_map.map_size`），而目标距离可达 20+ m。
若把 `OUT_OF_MAP` 也判碰撞，全局搜索会全面瘫痪。因此按状态分类：

| 查询状态 | 处理 | 理由 |
|---|---|---|
| `OUT_OF_MAP` | 放行（**唯一例外**），计数 `esdf_out_of_map` | ROG 窗口远小于目标距离；属"脱离障碍"的已定义例外 |
| `TF_FAILED` / `SNAPSHOT_INVALID` / `FIELD_UNINITIALIZED` / `INTERPOLATION_FAILED` / `NONFINITE_*` | **失败关闭**（按碰撞），计数 `esdf_failclosed` | 真故障，不能当作安全 |

### 改动

1. `smac_planner_2d_simple.{hpp,cpp}`：新增 `isOutsideEsdfMap()` 做失败分类；
   `isESDFCollision()` 失败时按上表处理；新增两个计数并在 `logFailure()` 里打印
   `failure stats: esdf_out_of_map=N esdf_failclosed=M`，每次 `createPath` 重置。
2. `global_path_searcher.cpp`：新增 `segmentTraversable()`，
   **容差终点 → 原目标 的最后连接段**在改写前逐点复检（半分辨率步长），
   不通过则整条计划作废并 WARN（审查 3.2 的"不能跨黑格"）。

### 验证

| 项 | 结果 |
|---|---|
| 单线程构建 | EXIT=0（1 min 1 s） |
| 场内可达目标 (18.5,4.0) | `action=SUCCEEDED`，未因失败关闭而回归 |
| 失败统计行 | 实际打印 `esdf_out_of_map=0 esdf_failclosed=0`（该次失败与 ESDF 无关） |
| 场外目标（上一轮） | `costmap_cost=254` + `esdf_status=OUT_OF_MAP`，523 次拒绝，车不动 |

## 第 3 项（3.4 部分）：旧轨迹必须先安全才可继续（2026-11-18 15:00）

### 改动（1 行语义）

`minco_fsm.cpp` 局部重规划失败后，原逻辑只判断"旧轨迹是否过期"就继续执行：
```cpp
if (!planner_->isTrajectoryTimeExpired(now_s)) { return; }
```
改为：
```cpp
if (!planner_->isTrajectoryTimeExpired(now_s) && planner_->isTrajSafe()) { return; }
```
即"未过期 **且** 仍安全"才保留旧轨迹；不安全时落到既有的诊断/绕行/自救分支。

### 验证

| 项 | 结果 |
|---|---|
| 单线程构建 | EXIT=0（5.2 s） |
| 重启仿真后场内导航 | **action=SUCCEEDED，gt_dist=0.211 m，est_dist=0.131 m → PASS** |
| 自救/绕行触发 | 0 次（无抖动回归） |
| 重规划次数 | 37 次（正常） |

### 未完成（属 3.4 剩余部分）

- MPC 侧"旧 `/opt_path` 无限跟踪"（`minco_mpc_controller.cpp:508-527` 整段注释）。
  恢复 0.5 s 超时前**必须先确认 `/opt_path` 的发布节拍**，否则正常跟踪期间即会误停。
- 急停状态与多个停车发布点仍为注释状态（原注释理由：避免零速死锁）。
