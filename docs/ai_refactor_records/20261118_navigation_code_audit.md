# 北理导航代码只读审查与后续任务清单

日期：2026-11-18  
工作区：`/home/gwood/bit_ws_mnt`  
审查方式：只读静态审查  
状态：NEEDS_FIX，尚未实施修复

## 1. 审查范围与基线

本次审查覆盖：

- 仿真传感器、IMU 滤波、双雷达点云适配。
- Point-LIO、GICP 重定位、TF 链。
- ROGMap 占据投影、地形分类、ESDF 和查询接口。
- Nav2 costmap、SMAC、局部路径处理、MINCO、轨迹校验、MPC 和底盘命令。
- Nav2 BT、内部恢复逻辑、真机 `bt_manager` 接口。
- 2027 地图生成/修复工具、仿真入口、测试和真值验收工具。
- 真机启动脚本与仿真配置之间的兼容性。

未展开审查 qpOASES、IKFoM、 cereal 等第三方库内部实现；只检查其当前调用方式。

当前五个算法包已恢复原版北理实现：

- `src/perception/Point-LIO`
- `src/perception/icp_relocalization`
- `src/perception/rog_map`
- `src/navigation/minco_planner`
- `src/navigation/minco_controller`

但仿真 YAML、launch、地图工具和测试仍保留部分改造版内容，存在明显的配置—代码—测试版本漂移。

本次审查没有修改代码或参数、没有构建、没有启动仿真。

## 2. 总体结论

当前问题不是单纯的“地图不好”或“Point-LIO 漂移”，而是以下问题叠加：

1. 原版算法与改造版配置、测试混用，多项参数实际上无效。
2. PGM/costmap 与 ROGMap/ESDF 是两套障碍语义，SMAC 同时受两者约束。
3. Nav2 规划接口与内部 MINCO 状态机脱节，多点目标和恢复行为不可靠。
4. 若干地图查询失败被当成安全，旧轨迹在已判定不安全后仍可能继续执行。
5. 2027 的 LIO 平移失真与洞穴无法规划是两个独立问题，不能继续混为一个根因。

因此，不建议先继续调膨胀半径、`collision_dist` 或 Point-LIO 协方差。应先恢复配置真实性、失败可观测性、安全执行语义和真值验收，再做定位与地图调参。

## 3. P0：阻塞当前运行的任务

### 3.1 建立真实配置清单和可观测基线

#### 已证实的问题

大量 YAML 参数在当前原版代码中没有读取者：

- Point-LIO：`crash_monitor_enabled`、`base_link_tf_real_yaw`、整个 `hot_restart`。
  - 配置：`src/simulation/sentry_simulation/config/point_lio_sim.yaml:10-15,91-109`
  - 崩溃退出仍硬编码执行：`src/perception/Point-LIO/src/laserMapping.cpp:907-936`
- GICP：`retry_on_timeout`、`odom_timeout_seconds`、`hint_radius_xy`、`hint_expand_factor`。
- Planner：`arena_boundary`、`tunnel_mask`、`prior_map_veto`、`prior_esdf_weight`、`prior_safe_dist`、`wedge_*`、`envelope_aware`、`diagnostic_points`。
  - 配置仍存在：`src/simulation/sentry_simulation/config/nav2_sim.yaml:318-328,517,575-579,593-596,618-632`
  - 当前实现中没有对应读取逻辑。
- `minco_optimizer.opt_freq` 被读取，但 FSM 频率仍硬编码为 20 Hz：
  `src/navigation/minco_planner/src/minco_core/minco_planner.cpp:358-359,578-588`

#### 后续任务

- 生成“YAML 参数→实际读取位置→生效值”清单。
- 无效参数要么恢复对应实现，要么从当前基线移除，不能只靠注释表示功能存在。
- 在失败时和低频节流下记录 costmap cost、ROG 查询状态、ESDF 距离、TF 错误、轨迹 ID 和拒绝原因。
- Gazebo 真值、LIO、TF、cmd_vel 必须按时间戳对齐，不能只比较各话题最新值。

#### 验收

启动日志能明确显示关键功能是否真实启用；每次规划失败都能区分 PGM、ROG、TF、优化器或控制器拒绝。

### 3.2 修复 SMAC 的 ESDF 失败放行和目标连接问题

#### 已证实的问题

- ESDF 查询失败时，`isESDFCollision()` 返回 `false`，即“没有碰撞”：
  `src/navigation/minco_planner/src/smac_search/smac_planner_2d_simple.cpp:175-218`
- SMAC 同时检查 costmap 和 ROG ESDF：
  `src/navigation/minco_planner/src/smac_search/smac_planner_2d_simple.cpp:335-356`
- 搜索进入目标容差后即可结束，随后代码直接把最后一个点改写成原目标，没有重新检查最后连接段：
  `src/navigation/minco_planner/src/minco_core/components/global_path_searcher.cpp:739-747`
- 八连通搜索没有禁止从两个受阻正交格之间斜穿：
  `src/navigation/minco_planner/src/smac_search/smac_planner_2d_simple.cpp:420-455`

已有原版 AB 日志中，目标 `cost=60` 且 costmap 可通过，但仍然无路。ROG ESDF 第二道门限高度可疑，但目前没有实际距离输出，不能直接宣布它就是根因。

#### 后续任务

- 查询失败、TF 失败、超出 ROG 边界时默认拒绝；任何“脱离障碍”的例外必须单独定义和记录。
- 打印目标点实际的 `query.status/distance`。
- 对容差终点到原目标的最后一段重新做完整检查。
- 增加斜角穿越、起终点障碍、越界、ESDF 未初始化等单元测试。

#### 验收

所有地图查询异常均失败关闭；AB 失败日志能直接看到拒绝值；容差终点到原目标的连接段不能跨黑格。

### 3.3 修复 Nav2 规划合同和中间 waypoint 丢失

#### 已证实的问题

- `createPlan()` 不执行真正规划，立即返回“起点+终点”的占位路径：
  `src/navigation/minco_planner/src/minco_core/minco_planner.cpp:862-898`
- 真正的全局规划由内部 FSM 异步执行：
  `src/navigation/minco_planner/src/minco_core/minco_fsm.cpp:36-52,76-146`
- 插件只有一个 `pending_goal_`，`NavigateThroughPoses` 连续调用时中间目标会被覆盖。
- Nav2 BT 收到的占位路径不代表 MINCO 已成功，官方路径有效性和恢复语义因此被削弱。

#### 后续任务

- 明确唯一的规划执行 owner，避免“Nav2 以为已经成功、内部 FSM 还没开始”的双轨状态。
- 保留目标队列和中间 waypoint。
- 只有真实全局路径和局部轨迹满足约定后，才向 Nav2 返回成功。

#### 验收

A→B 多点动作必须先实际到达 A，再规划并到达 B；后续重规划仍保留未完成的中间点，不得只保留最终 B。

### 3.4 恢复“轨迹不安全就停止”的执行语义

#### 已证实的问题

- 安全检查只设置 `is_traj_safe_`：
  `src/navigation/minco_planner/src/minco_core/minco_planner.cpp:1698-1714`
- FSM 在局部重规划失败后，只要旧轨迹未过期就继续执行，没有再次要求它仍然安全：
  `src/navigation/minco_planner/src/minco_core/minco_fsm.cpp:195-199`
- 急停状态及多个停车发布点被整体注释：
  `src/navigation/minco_planner/src/minco_core/minco_fsm.cpp:27-29,113-125,228-240,280-329`
- MPC 的旧轨迹超时判断被注释，最近点追踪可以无限使用旧 `/opt_path`：
  `src/navigation/minco_controller/src/minco_mpc_controller.cpp:508-527`

#### 后续任务

- 不安全、定位失效、轨迹过期、规划连续失败时，进入明确的减速/停车状态。
- 旧轨迹只有在“未过期且仍安全”时才能保留。
- 对停车后的恢复设置次数和时间上限。
- 急停轨迹和逃逸轨迹也经过统一的静态+动态障碍检查。

#### 验收

运行中注入障碍或地图查询故障后，车在约定时间内减速停止；不得继续执行已判定碰撞的旧轨迹。

### 3.5 统一底盘 TF、真实包络和各层安全距离

#### 已证实的问题

- Point-LIO 计算了 yaw，但 `camera_init→base_link` 的旋转始终设为单位四元数：
  `src/perception/Point-LIO/src/laserMapping.cpp:659-688`
- YAML 中声称启用真实 yaw 的参数，在原版 Point-LIO 中没有实现。
- MPC 当前 yaw 来自 Nav2 的 `pose`，会继承该 TF；使用 LIO yaw 的代码反而被注释：
  `src/navigation/minco_controller/src/minco_mpc_controller.cpp:693-707`
- 当前各层安全量不统一：
  - footprint 侧向约 0.32、角约 0.3875：`src/simulation/sentry_simulation/config/nav2_sim.yaml:164-165,226`
  - corridor 半径 0.42：`src/simulation/sentry_simulation/config/nav2_sim.yaml:561-563`
  - MINCO 软安全距离 0.45：`src/simulation/sentry_simulation/config/nav2_sim.yaml:581-584`
  - SMAC/最终校验 0.30：`src/simulation/sentry_simulation/config/nav2_sim.yaml:585-587`
- 原版主轨迹校验仍是中心点距离，不是朝向感知包络；`envelope_aware: true` 不生效。

#### 后续任务

- 先修正 TF，再统一物理轮组/雷达碰撞体、footprint、SMAC、MINCO、恢复控制使用的包络定义。
- 区分物理不可碰撞距离、优化软余量和定位误差余量，不能简单把 `collision_dist` 降回 0.20。
- 过洞时评估朝向相关包络，不能始终使用最大外接圆。

#### 验收

底盘旋转 90° 后，RViz footprint、Nav2 当前 yaw、Gazebo 真值一致；同一狭窄通道在 SMAC、MINCO 校验和物理碰撞中的通过结论一致。

### 3.6 对 2027 LIO 平移失真做受控分解实验

#### 已证实的输入差异

- 仿真适配器把所有点的 `offset_time` 设为 0：
  `src/simulation/sentry_simulation/src/pointcloud_adapter.cpp:238-240,284-290`
- Point-LIO 因而把整帧合成一个时间批次：
  `src/perception/Point-LIO/include/time_batching.h:18-47`
- `publish_frequency_hz: 100` 不等于实际有 100 次 LiDAR EKF 更新。
- 仿真 IMU 滤波把世界系竖直动态加速度强制清零：
  `src/simulation/sentry_simulation/sentry_simulation/imu_filter.py:67-84`
  启动参数确为 0：`src/simulation/sentry_simulation/launch/simulation.launch.py:127-140`
- 原版 Point-LIO 没有运行时健康救援；严重时间错误时直接 `exit()`，仿真节点又没有 respawn。

#### 高度怀疑但尚未定因

- 坡面竖直动态被删除，可能导致 IMU 与 LiDAR 约束冲突。
- 高 yaw 速率、整帧单批次更新、定位误差反馈到控制，可能共同放大平移失真。
- 这些都不能仅凭现有日志认定为唯一根因。

#### 后续任务与验收

- 录制并同步 raw IMU、滤波 IMU、点云时间、LIO 状态、有效约束数、GT、cmd_vel。
- 分别做静止、平地直行、原地旋转、坡面、洞穴五组对照。
- 瞬时快照保持全点同一时刻是合理模式，不要伪造非零扫描时间；若需要真实逐点扫描，应同时修改传感器采样和时间语义。
- 同一路线不再出现既有实验中 `GT 20.154m / LIO 46.220m` 的明显路径比例失真，才进入下一项调参。

### 3.7 建立可信的 LIO 健康检测和 GICP 救援流程

#### 已证实的问题

- GICP 确认初始定位后停止匹配并冻结 TF：
  `src/perception/icp_relocalization/src/gicp_ros_interface.cpp:1080-1113`
- 超时后会发布默认位姿并进入 `LOCALIZED`，即使全局匹配没有成功：
  `src/perception/icp_relocalization/src/gicp_ros_interface.cpp:810-845`
- `retry_on_timeout` 和 odom 断流参数当前没有实现。
- GICP 的 FSM/TF 使用 wall timer，超时使用 `steady_clock`：
  `src/perception/icp_relocalization/src/gicp_ros_interface.cpp:308-345,813-819`
  与仿真时间语义不统一。

#### 后续任务

- 区分无有效约束、滤波数值异常、持续平移不一致和 GICP 不可用。
- 健康异常时先停车，再触发全局重定位；只有配准质量和稳定性通过才更新全局 TF。
- 超时不得伪装成定位成功；失败应保持停车和明确错误状态。
- 重定位期间协调 LIO 重置、ROG 清理和旧轨迹失效，不能只恢复 GICP。

#### 验收

人工注入数米定位偏差后，系统能停车、全局搜索、质量门控并恢复；配准失败时不得发布“已定位”的假成功。

### 3.8 打通 PGM、ROG、SMAC、MINCO 的洞穴语义

#### 已证实的问题

- 2027 tunnel mask 会由 launch 注入：
  `src/simulation/sentry_simulation/launch/simulation.launch.py:59-69`
  但原版 planner 没有读取者，因此当前不生效。
- ROG 原版有 `HOLLOW_TUNNEL`：
  `src/perception/rog_map/src/rog_map/projection_layer.cpp:69-73`
- 该分类只按单列上下占据面判断，未直接验证整车高度、宽度、朝向和连续通道。
- 当前 ROG 先验 PGM 融合关闭：`src/simulation/sentry_simulation/config/nav2_sim.yaml:439-448`
- 主 MINCO 优化和最终轨迹校验只看 ROG，不看 PGM：
  `src/navigation/minco_planner/src/traj_opt/minco_optimizer.cpp:268-288`
  `src/navigation/minco_planner/src/minco_core/components/trajectory_safety_checker.cpp:37-68`

#### 后续任务

- 明确定义可通行洞：真实顶板净空、宽度、车体朝向、连续入口和出口。
- 同一语义贯通 PGM/costmap、ROG ESDF、SMAC、MINCO 和恢复控制。
- 不允许通过 tunnel mask 把真实黑墙重新打开。
- 车体不能上台阶的约束同时进入地图和规划，不能只靠坡度注释。

#### 验收

分别独立验收 A→B 和 C，不串洞；全程真值通过，且 SMAC、MINCO、物理碰撞结论一致。旁边真实墙体和台阶仍禁止通行。

## 4. P1：高概率故障和鲁棒性任务

### 4.1 补齐 ROG 时间同步与坡/台阶语义

- 点云使用“回调时最新 odom”，不是点云时间戳对应的位姿：
  `src/perception/rog_map/include/rog_map_ros/rog_map_ros2.hpp:191-248`
- 多帧积压时只保留最新帧：`src/perception/rog_map/include/rog_map_ros/rog_map_ros2.hpp:270-288`
- `surface_height_delta_max` 内的薄表面全部 PASSABLE，单列方法不能区分矮台阶和坡：
  `src/perception/rog_map/src/rog_map/projection_layer.cpp:45-78`
- `unknown_as_occupied: false` 时，未观测区域在 ESDF 中可视为 free，需要结合先验地图审查。

任务与验收：按点云时间插值 odom；用局部高度梯度和竖直立面区分坡与台阶；记录同一柱位的原始点、层级、分类和 ESDF，避免再用截图猜分类原因。

### 4.2 修正 MINCO 主优化和热启动状态

- 主 MINCO 没有安全走廊硬约束，安全走廊仅用于 backup：
  `src/navigation/minco_planner/README.md:192-196`
- 日志声称降级 COLD_START，实际仍返回 HOT_START：
  `src/navigation/minco_planner/src/minco_core/minco_planner.cpp:1475-1486`
- HOT_START 混用实测位置和旧轨迹速度/加速度：
  `src/navigation/minco_planner/src/minco_core/minco_planner.cpp:1518-1526`

任务与验收：先修返回值和边界状态一致性，再评估静态先验 EDT 或安全走廊进入主优化；不能重新只靠事后 veto。大跟踪误差测试必须真正进入预期状态。

### 4.3 修复 MPC 的旧轨迹、跳转和速度约束

- 每次全轨迹搜索最近点，未保证单调进度，交叉路径可能回跳：
  `src/navigation/minco_controller/src/minco_mpc_controller.cpp:473-527`
- 加速度约束使用上一帧命令而非实测速度：
  `src/navigation/minco_controller/src/mpc_solver.cpp:175-197`
- 各轴 ±3 m/s 不代表合速度不超过 3 m/s；velocity smoother 当前关闭：
  `src/simulation/sentry_simulation/config/nav2_sim.yaml:679-689`
- Gazebo 插件自身没有命令超时，适配器死亡后可能保留最后速度：
  `src/simulation/sentry_simulation/plugins/mecanum_drive2/MecanumDrive2.cc:155-186,200-204`

任务与验收：加入轨迹超时、进度保持/回环处理、实际加速度约束和底层看门狗；八字和交叉路线不能跳段，命令合速度受明确限制。

### 4.4 重做有界恢复逻辑

- `NavigateThroughPoses` 的 RoundRobin 中没有实际恢复动作：
  `src/simulation/sentry_simulation/behavior_tree/navigate_through_pose_w_replanning_and_recovery.xml:24-30`
- 单目标 BT 有 BackUp，但不能解决定位错误和地图双门限：
  `src/simulation/sentry_simulation/behavior_tree/navigate_to_pose_w_replanning_and_recovery.xml:28-35`
- `movement_time_allowance: 1000s` 基本失去卡死检测意义：
  `src/simulation/sentry_simulation/config/nav2_sim.yaml:88-92`
- 内部逃逸只使用 ROG ESDF，成功阈值又硬编码为 0.40：
  `src/navigation/minco_planner/src/minco_fsm.cpp:250-277`

任务与验收：恢复动作必须有静态+动态安全检查、次数/时间上限和最终停车；真机 `bt_manager` 的隧道恢复链与仿真 BT 分别验收，不能相互代替。

### 4.5 建立唯一、可复现的地图生产管线

当前问题包括：

- 固定 `/tmp/rmuc2027_tri.npy` 缓存，未按 STL 内容做哈希：
  `src/simulation/sentry_simulation/utils/gen_pgm_from_stl.py:24-26,75-84`
- 人工墙线、单格清除和中心对称逻辑：
  `src/simulation/sentry_simulation/utils/gen_pgm_from_stl.py:49-73`
- 修复脚本直接覆盖正式 PGM：
  `src/simulation/sentry_simulation/utils/repair_pgm_tunnels_exact.py:227-252`
- `spawn_clearance` 在配置中存在但 launch 未使用：
  `src/simulation/sentry_simulation/config/worlds.yaml:65`
  与 `src/simulation/sentry_simulation/launch/simulation.launch.py:91-96`
- `worlds.yaml` 注释中的 mesh Z 与当前 SDF 数值不一致：
  `src/simulation/sentry_simulation/config/worlds.yaml:66-70`
  对比 `src/simulation/sentry_simulation/resource/models/rmuc_2027/model.sdf:6`
- 现有 `pcd2pgm` 只是高度过滤后投影占据，不具备坡/洞语义：
  `src/utils/pcd2pgm/src/pcd2pgm.cpp:72-83,107-152`

任务与验收：从干净缓存生成唯一版本输出，不直接覆盖正式图；记录 STL 哈希、车模参数、生成器和人工修订；同时检查几何对齐、实际包络腐蚀后的连通性和 Gazebo 真值可通过性。

### 4.6 重建有效测试体系

已证实：

- `src/navigation/minco_planner/CMakeLists.txt` 没有注册测试。
- `test_frame_aware_rog_query.cpp` 仍调用改造版的边界和 tunnel mask 接口，与当前头文件不匹配：
  `src/navigation/minco_planner/test/test_frame_aware_rog_query.cpp:80-107,165-218`
  对比 `src/navigation/minco_planner/include/minco_core/components/map_query_adapters.hpp:8-40`
- `test_simulation_contract.py` 仍断言：
  - 世界集合没有 2027：`src/simulation/sentry_simulation/test/test_simulation_contract.py:575-579,701-708`
  - GICP continuous 必须为 true：同文件 `:797-807`，当前配置实际为 false。
  - ROG 阈值为 0.25/0.50/0.26：同文件 `:959-963`，当前是 0.15/0.17/0.24。
  - 旧雷达高度、旧出生点和真实 COLD_START：同文件 `:448-548,747-761,1114-1120`，均与当前代码不一致。

任务与验收：先让测试描述当前合同，再补 SMAC 查询失败、waypoint、轨迹过期、TF 旋转、洞穴和真值验收测试；action `SUCCEEDED` 与 Gazebo 真值到达必须同时满足。

## 5. P2：可维护性和诊断改进

- `simlation.bash` 不接受 `rmuc_2026/rmuc_2027`：`simlation.bash:5,38-41`。
- `start.bash` 硬编码 `~/2027-sentry-navi`，不适合作为当前工作区通用入口：`start.bash:2`。
- 拒绝的候选轨迹和已接受旧轨迹会同时显示，RViz 双轨迹不等于两个控制器同时输出：
  `src/navigation/minco_planner/src/minco_core/visualizer.cpp:208-227`
  应明确标注 accepted/rejected/expired 和轨迹 ID。
- 每次成功优化都打印耗时，后续性能排查应改为低频汇总：
  `src/navigation/minco_planner/src/minco_core/minco_planner.cpp:1196-1200`
- `bond_timeout: 600` 只是避免拆栈的临时保护，不能当作节点挂起治理：
  `src/simulation/sentry_simulation/launch/simulation.launch.py:199-204`

## 6. 建议的实际执行顺序

1. 配置/测试基线与失败诊断。
2. SMAC 失败关闭和真实拒绝原因。
3. Nav2 路径合同、waypoint、旧轨迹停车语义。
4. base_link TF 与统一车模包络。
5. LIO 受控实验与 GICP 救援。
6. ROG 时间/地形语义和洞穴贯通。
7. MINCO/MPC 跟踪细节。
8. 地图复现和完整 A→B、C 真值回归。

每个任务应尽量独立修改、独立记录、独立验收，不要把定位、地图、规划和控制参数放在同一轮改动中。

## 7. 当前不能下定论的事项

- AB 起步即无路：costmap 已证明不是直接拒绝原因，ROG ESDF 是高度怀疑对象，但还缺实际查询状态和距离。
- 2027 LIO 平移漂移：IMU 竖直动态清零、整帧单批次、高速 yaw 和地图失真均是待分解因素，当前不能指定唯一根因。
- 物理撞墙：base_link 姿态和包络不一致是确定缺陷，但它对每一次撞墙的贡献比例仍需真值和轨迹数据判断。
- 主 MINCO 安全走廊属于建议改进，不应在尚未统一地图语义前直接增加更多硬拒绝，否则可能再次形成持续 veto 死循环。

## 8. 审查结果

Final Result：NEEDS_FIX。

本文件只记录审查结论和后续任务，没有实施修复。未执行构建：`AGENTS.md` 禁止在未获用户明确许可前运行构建命令。
