# 北理导航仿真工作交接

日期：2026-11-18  
工作区：`/home/gwood/bit_ws_mnt`  
当前状态：代码审查完成，等待用户选择下一项修复；不要把本文当作继续修改或启动仿真的授权。

## 1. 接手后先读

1. `/home/gwood/bit_ws_mnt/AGENTS.md`：所有操作的强制约束。
2. `docs/ai_refactor_records/20261118_navigation_code_audit.md`：完整静态审查、源码定位、P0/P1/P2 问题和验收标准。
3. 本文件：当前基线、实验口径和接续入口。

详细源码证据以审查文档为准，不要重新进行无目标的全仓扫描，也不要凭截图或 RViz 单独判断导航成功。

## 2. 操作约束

- 只使用北理代码，不要混入 `/media/gwood/Data/北极熊开源/pb2025_sentry_nav-main` 下的北极熊实现。
- 未经用户明确许可，禁止任何构建；auto permission 模式不构成构建许可。
- 禁止 `git add`、`commit`、`push`、`reset`、`restore`、合并、标签等版本控制写操作。只读 `status/diff/log/show` 可以使用。
- 未经用户明确要求，不使用子 Agent。
- 最小化修改，不顺手重构，不改变 topic、frame、参数名、launch 组合和比赛验证逻辑。
- 不添加高频日志，不把推测写成定因。
- 每次非平凡修改后，在 `docs/ai_refactor_records/` 留下独立改造记录。
- 构建必须单线程、顺序执行，并避免与仿真同时运行；此前并行构建出现过内存问题。
- 当前用户尚未授权实施审查文档中的修复。下一步应等待用户指定任务。

## 3. 当前代码与工作区基线

Git HEAD：`8288b75`（`git log -1 --oneline` 显示 `8288b75 none`）。

以下五个算法包已恢复为该 HEAD 的原版北理实现：

- `src/perception/Point-LIO`
- `src/perception/icp_relocalization`
- `src/perception/rog_map`
- `src/navigation/minco_planner`
- `src/navigation/minco_controller`

改造版完整备份：

- `/tmp/bit_modified_algo_backup_20261118_1039`
- 文件清单：`/tmp/bit_modified_algo_backup_20261118_1039/RESTORE_MANIFEST.txt`
- 原版 planner 不包含、已移入备份的改造文件包括 `prior_distance_field.hpp/.cpp`。

注意：当前并不是“纯原版北理系统”。仿真 YAML、launch、地图工具、测试和车模仍保留此前改造内容，存在配置—代码—测试版本漂移。工作区还有大量既有修改，不能擅自清理、覆盖或回退；交接时 `git status --short` 还显示未跟踪文件 `scripts/pose_tracker.py`。

当前仿真关键值：

- 世界：2027 场地。
- 出生点：`(22.0, 6.0, 0.15)`，`yaw=0`。
- 局部和全局 costmap：`inflation_radius=0.55`，`cost_scaling_factor=3.0`。
- 配置文件：
  - `src/simulation/sentry_simulation/config/nav2_sim.yaml`
  - `src/simulation/sentry_simulation/config/point_lio_sim.yaml`
  - `src/simulation/sentry_simulation/config/gicp_sim.yaml`
- 当前无活动仿真、构建、录制或其他后台任务。

## 4. 已完成的审查结论

完整证据见审查文档。以下只保留接续工作所需的主线。

### 4.1 配置与测试失真

当前原版代码没有读取多项仍留在 YAML 中的改造参数，包括：

- Point-LIO：`hot_restart`、`base_link_tf_real_yaw`、`crash_monitor_enabled`。
- GICP：`retry_on_timeout`、`odom_timeout_seconds`、`hint_*`。
- Planner 中仍需按任务处理的无效参数：`prior_esdf_weight`、`prior_safe_dist`、`wedge_*`；`arena_boundary`、`tunnel_mask` 与 `envelope_aware` 已在工作区接回实现。`envelope_aware` 已通过构建和 GTest，尚待仿真验收；`tunnel_mask` 尚待构建和运行验收。

因此，看到 YAML 中写了某功能，不能认为该功能正在生效。现有测试也仍断言旧世界、旧雷达高度、旧出生点、旧 ROG 阈值和改造接口，不能作为可信回归依据。

### 4.2 规划与执行安全

- SMAC 同时检查 Nav2 costmap 和 ROG ESDF，不是只看 PGM。
- ROG ESDF 查询失败目前被当成“无碰撞”，属于失败开放。
- 搜索进入目标容差后直接改写最后点到原目标，最后连接段没有重新检查。
- `createPlan()` 立即返回起点+终点占位路径，真正规划由内部 FSM 异步执行。
- 单一 `pending_goal_` 会覆盖 `NavigateThroughPoses` 的中间 waypoint。
- 旧轨迹已判定不安全后，只要未过期仍可能继续执行；多个急停分支和 MPC 旧轨迹超时检查被注释。
- 主 MINCO 没有安全走廊硬约束；不要在没有统一地图语义前继续叠加硬 veto，否则容易形成持续拒绝死循环。

### 4.3 底盘 TF 与包络

- `camera_init→base_link` 的旋转始终发布为单位四元数，YAML 的真实 yaw 开关在原版 Point-LIO 中无效。
- Nav2 footprint、corridor、MINCO 软安全距离、SMAC/最终校验距离并不统一。
- footprint、安全走廊、软优化距离和物理碰撞距离不是同一个概念，不能简单把 `collision_dist` 降回 `0.20`。
- 原版主轨迹校验偏中心点距离。工作区已接回 `envelope_aware`，直接读取 `trajectory_validation.footprint` 原始车体系多边形，缺失或非法时配置失败。构建、5 个 GTest、开阔地正式导航和真实 `.358 m` 方形校验下的单次 A 正向穿越已通过；成功路线为偏置 guide、约 6°车头。连续 A→B 与同版本重复穿越尚未完成；两次 B 目标任务均在 A 穿出后出现定位误差持续增长。

### 4.4 Point-LIO 与 GICP

已证实的仿真输入特征：

- 点云适配器给所有点设置 `offset_time=0`，Point-LIO 因而将整帧作为一个时间批次。
- 配置 `publish_frequency_hz: 100` 不代表实际有 100 次 LiDAR EKF 更新。
- 仿真 IMU 滤波把世界系竖直动态加速度清零，launch 中该参数确实为 0。
- 瞬时快照保持全点同一时刻可以是合理模式，不应为了“去畸变”伪造非零扫描时间。

尚未定因：2027 场地平移失真可能与坡面竖直动态被删除、高 yaw、单批次更新及误差反馈共同相关，不能指定唯一根因。需要静止、平地直行、原地旋转、坡面和洞穴的对照数据。

GICP 初始收敛后冻结 TF；超时可能发布默认位姿并进入 `LOCALIZED`，不是可信重定位。后续救援必须遵循“停车→健康检测→全局重定位→质量门控→协调 LIO/ROG/旧轨迹恢复”，不能默认持续用 GICP 纠偏。

### 4.5 ROG、地图与洞穴

- ROG 有 `HOLLOW_TUNNEL` 分类；`TunnelAwareRogQuery` 已让 tunnel mask 同时作用于 SMAC、MINCO 和最终校验。首版已构建并解除 B 的 SMAC 封洞；当前管状距离场迭代尚未构建。
- 首版只调整 mask 内正 ESDF；当前迭代在中心线 4 倍半宽内使用连续管状距离与回中心梯度。查询失败、ROG 非正距离和 PGM/costmap 非自由格仍拒绝，不允许重开真实墙体。
- 主 MINCO 和最终校验仍通过同一 ROG 查询适配器工作，静态 PGM 只作为 mask 安全的第二道门，不是事后 veto。
- ROG 使用回调时最新 odom，而非点云时间戳对应位姿；多帧积压只保留最新帧。
- 单列高度分类不能可靠地区分坡、矮台阶和洞。
- 地图生产存在固定 `/tmp` 缓存、人工修订、直接覆盖正式 PGM、注释与 SDF 数值不一致等复现问题；`pcd2pgm` 不具备坡/洞语义。

## 5. 洞穴与实验口径

必须严格区分三个点光源/洞：

- A：`(12.9679, 14.1371)`
- B：`(14.2218, 14.8793)`，与 A 同侧
- C：`(9.4293, 2.6575)`，另一侧

A→B 与 C 必须分别验收，不得用经过 C 或其他坐标的路线替代 A→B。

已有原版实验：

- 目录：`/tmp/bit_original_inflation_AB_20261118_104809`
- A 的 action 状态为 `5`（ABORTED）。
- 真值距 A 为 `1.973 m`，因此没有发送 B。
- 失败发生在运动前，不能用这次实验归因于运动后的 Point-LIO 漂移。
- 目标 costmap `cost=60`，已排除 costmap 直接拒绝；ROG ESDF 是高度怀疑对象，但缺少实际查询状态和距离，尚不能定因。

分阶段脚本示例：

- `/tmp/bit_ab_staged_acceptance.py`
- 其门控思路是“action 成功且 Gazebo 真值实际到达 A 后，才发送 B”。
- 本轮没有运行该脚本；`/tmp` 文件可能随系统清理消失，使用前先确认。

验收必须同时满足：

1. Nav2 action 状态正确。
2. Gazebo 真值到达目标并完成预期路线。
3. SMAC、MINCO 和物理碰撞结论一致。
4. 不以 RViz 路径、action `SUCCEEDED` 或单张截图代替真值通过。

## 6. 建议接续入口

如果用户要求开始修复，先只领取第一项“配置/测试基线与失败诊断”，不要同时改定位、地图、规划和控制：

1. 生成“YAML 参数→实际读取位置→生效值”清单。
2. 对无效参数明确选择恢复实现或从当前基线移除，不能只保留装饰性配置。
3. 在失败路径增加低频、可区分的诊断：costmap cost、ROG 查询状态、ESDF 距离、TF 错误、轨迹 ID、拒绝原因。
4. 让测试描述当前真实合同，再补关键回归；不要为迎合旧测试改回错误行为。
5. 修改后更新独立改造记录。构建仍需用户另行明确许可。

后续顺序保持为：

1. 配置/测试基线与失败诊断。
2. SMAC 失败关闭和真实拒绝原因。
3. Nav2 路径合同、waypoint、旧轨迹停车语义。
4. `base_link` TF 与统一车模包络。
5. LIO 受控实验与 GICP 救援。
6. ROG 时间/地形语义和洞穴贯通。
7. MINCO/MPC 跟踪细节。
8. 地图复现和完整 A→B、C 真值回归。

不要重新排序成“先调膨胀、协方差或碰撞距离”。每项独立修改、独立记录、独立验收。

## 7. 构建与验证记录

历史上，恢复后的原版五包曾使用以下命令构建通过：

```bash
MAKEFLAGS=-j1 colcon build --symlink-install --executor sequential --parallel-workers 1 \
  --packages-select point_lio icp_relocalization rog_map minco_planner minco_controller \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

历史日志：`/tmp/bit_original_algo_build_j1.log`。

这只是历史结果，不代表当前或后续修改已经验证。本轮代码审查和本交接文档编写均未执行构建、测试或仿真。现有测试静态上已能确定多项与当前代码不匹配，不能宣称测试通过。

## 8. 当前未完成事项

- 尚未修复任何审查发现的问题。
- 尚未完成右侧 A→B 的完整导航验收。
- 尚未独立完成 C 洞验收。
- 尚未确定 2027 场地 Point-LIO 平移失真的唯一根因。
- 尚未建立可信的自动重定位、统一包络和统一洞穴语义。
- 尚未重建可信测试和可复现地图生产管线。

Final Result：HANDOFF_READY；系统本身仍为 NEEDS_FIX。
