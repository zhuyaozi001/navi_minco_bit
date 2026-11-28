# SMAC2D ESDF 避障代价调参 改造记录

## User Intent

仿真中车反复在墙角楔死。用户判断：①规划曲线一开始就太贴墙；②costmap 膨胀梯度太窄。
经排查确认主因之一是全局搜索的避障代价过弱（数学上"贴墙走近"成立），用户要求按最小风险方案修改参数，并要求用 git 做版本管理（提交动作由用户执行，Agent 不做任何提交类操作）。

## Scope

仅修改 `src/simulation/sentry_simulation/config/nav2_sim.yaml` 中 `smac_2d` 的两个数值参数。
（仿真实际加载的就是该文件，install 下为软链接，无需重新构建。）

## Out of Scope

- costmap inflation_layer 的 `cost_scaling_factor` / `inflation_radius`（方案 2，未实施，待验证本方案效果后再定）。
- MINCO `safe_dist` / corridor margin（方案 3，未实施）。
- 行为树 recovery 分支、GICP 锚定改进。
- 实车参数文件（sentry1.yaml / nav2_params.yaml）——本次只动仿真配置。

## Explorer Findings

### Files inspected

- `src/simulation/sentry_simulation/config/nav2_sim.yaml`（smac_2d / minco_optimizer / corridor / inflation_layer 段）
- `src/simulation/sentry_simulation/launch/simulation.launch.py`（确认仿真加载 nav2_sim.yaml）
- 运行日志 `/tmp/bit_sim_20261029_134919.log`

### Active logic path

MincoPlanner 全局搜索使用 SMAC2D + 自定义 ESDF 代价（`use_esdf_cost: true`），
路径总代价 = 路径长度 + esdf_weight × ESDF代价（单格上限 esdf_max_cost）。

### Data flow

静态地图 → global_costmap → MincoPlanner(SMAC2D 搜索 + MINCO 优化) → /opt_path → MPC → 底盘。

### Risk notes

- 原值 `esdf_max_cost: 0.5` 与单格路径长度代价（~1）同量级，贴墙省格的收益恒大于避障代价，导致路线系统性贴墙（用户观察①成立）。
- costmap inflation（scaling 6.0 / 0.8m）在 0.6m 外代价≈0，视觉与数值上"墙边大片区域 cost 一致"（用户观察②成立），但全局搜索主要用 ESDF 代价，故本记录先不改 inflation。
- 改大代价后预期路线离墙变远；极端狭窄区域可能从"贴墙通过"变为"找不到路/绕行"，需实跑观察。

### Recommended modification boundary

只改 `smac_2d.esdf_weight` 与 `smac_2d.esdf_max_cost`，不动 decay、不动其他模块。

## Modifier Changes

### Files changed

- `src/simulation/sentry_simulation/config/nav2_sim.yaml`（smac_2d 段，2 行数值）

### Key changes

- `esdf_weight: 1.0 → 2.0`
- `esdf_max_cost: 0.5 → 2.0`
- （追加）`minco_optimizer.collision_dist: 0.2 → 0.32`：用户确认"路径应按膨胀后的障碍物计算"后实施。
  该参数同时喂给 SMAC/Astar 搜索的硬拒绝（minco_planner.cpp:508/516）与 TrajectorySafetyChecker（:529）。
  原值 0.2 小于 footprint 外缘 0.30m，等于允许包络嵌进墙 10cm（真 bug）；
  曾试 0.45，但 rmuc_2025 地图净空连通性分析显示 >0.32m 会把自由空间切成孤岛
  （0.33m→3 块、0.45m→7 块/54% 面积封死），场地咽喉净空半径仅 ~0.32m（通道 ~0.65m 宽 vs 车宽 0.60m）。
  故取 0.32 = 包络 0.30 + 2cm：硬边界只保证"不嵌墙+隧道可过"，离墙余量交给 esdf_weight/max_cost 软代价表达
  （开阔地优先走宽处，窄道允许居中挤过）。
- （追加）`sentry_omni/model.sdf` 底盘碰撞盒 `0.40×0.40 → 0.592×0.592`（z 范围不变 0.08~0.24）：
  对齐四轮外缘包络（轮心 ±0.22 + r0.076 = 0.296m）与规划 footprint（x±0.30），
  使物理碰撞与 costmap 使用同一车宽。实测量：PB 底盘网格仅 0.485×0.367（原碰撞盒 0.40 偏大于网格、
  又远小于轮外缘，物理/规划包络不一致）；场地主坡道中位 10.7°，碰撞盒底 z=0.08 的刮坡角 15.1°，有余量。
- （追加）`rog_map` 地形分类阈值（用户确认其战队不涉及台阶/起伏路面后实施）：
  - `surface_height_delta_max: 0.25 → 0.15`
  - `wall_height_delta_min: 0.50 → 0.20`
  根因：场地 12cm 矮墙基（踢脚板）在原阈值下被分类为"可通行地面"（PASSABLE 不进 ESDF），
  MINCO 优化器与 TrajectorySafetyChecker 均不可见 → 轨迹横穿矮墙基、校验放行、物理楔死。
  实测量：穿墙点 ROG 占据点 z∈[0.03,0.12] 有 87 点，但 ESDF 场值 1.118m（认为无障碍）。
  取值过程（二分实证）：0.08/0.10 → 规划完全瘫痪（地面/自身轮子点云柱 H≈0.10~0.15m 被误判为墙，
  机器人被假墙包围，5655 次搜索 0 次优化）；回滚 0.25/0.50 → 恢复但路缘陷阱复现（车再次楔死同一墙角）；
  **0.15/0.20 → 健康且过障：轮子柱（H≈0.15）留在"地面"，路缘柱（H≈0.25~0.35）进"墙"，
  同一目标点导航 SUCCEEDED（实测绕过楔死墙角到达 (13.66,3.90)）**。
  该阈值原本为实车上台阶语义服务；仿真车（轮 r0.076/盒底 0.08）物理上无法爬 12cm，阈值按仿真车能力下压。
  坡道（每柱高差 ~1cm）不受影响。

### Behavior preserved

- 搜索算法（SMAC2D）、MINCO 优化、MPC、地图、定位链路全部不变。
- `esdf_decay: 0.8` 不变，代价随距离的衰减速率不变。

### Behavior intentionally adjusted

- 全局路径规划对"贴近障碍"的惩罚加大：单格避障代价上限 0.5→2.0（约为单格路程代价的 2 倍），权重翻倍。
  预期效果：全局路径与墙保持更大距离，减少 MINCO 切角后间隙被锚定误差（11~23cm）吃光导致蹭墙楔死的概率。

### Notes

- 本次修改涉及比赛验证逻辑的仿真镜像参数，采用最小改动策略；实车参数未动。
- 验证方式：重启仿真，复现此前楔死的墙角路线（map 系约 (6.5,3.1) 的 L 形墙角），观察全局路径离墙距离与通过性。

## Auditor Review

### Checks performed

- [x] 关键路径检查（确认仿真加载该 yaml、install 为软链接）
- [x] diff 检查（仅 2 行数值变化）
- [x] grep 检查（`esdf_weight|esdf_max_cost` 全仓库唯一使用点即此处）
- [x] XML / launch / yaml 检查（yaml 语法未破坏，仅改数值）
- [x] 用户允许范围内的测试或静态检查（无需构建：参数文件经软链接生效）
- [x] 如需构建，已取得用户明确许可（本次无需构建）

### Issues found

- git 工作区存在全仓库行尾（CRLF）导致的 807 文件"伪修改"，提交前需注意只暂存本次相关文件，
  否则会带入巨量行尾 diff。

### Final result

PASS

---

# 附：同日二次改造 —— 轨迹校验死锁（目标点无响应）修复记录（2026-10-29 晚）

## User Intent

用户回归测试时发现：点击目标点后车完全不动（RViz 无响应）。要求定位原因并修复。

## 现象与根因链（全部有日志实证）

回归测试路线：驻车 (13.31,3.85) → (7.35,3.03) → (15.94,11.89) → (22.01,10.61) 均成功；
随后目标 (3.05,5.46)、(6.06,4.89) 开始永久失败：

1. **动力学硬校验死锁**：MINCO 优化器对 amax 的约束是 smoothed-L1 软惩罚
   （`minco_optimizer.cpp` constraintsFunctional），时间分配（PTAllocation, rho=100）又贴着
   amax 上限设计，L-BFGS 收敛残差使轨迹最大 |a| 稳定落在约 1.21~1.27 倍 bound 处；
   `validateTrajectory`（`minco_planner.cpp:1589`）硬门为 1.2×amax=2.4 → 永久拒绝。
   实测：amax 2.0→3.0 运行时上调后违约值同步涨到 3.64（门 3.6）——上调 bound 永远追不上；
   penalty_weight_acc 1500→6000 无效（2.44→2.45）。
2. **碰撞硬校验零余量**：vmax 3.0→2.0 运行时下调后动力学门通过，但 100% 改卡
   `validateTrajectory: collision detected`——collision_dist=0.32 恰等于场地咽喉净净空半径
   (0.64m 宽/2)，软优化任何抖动都跌破 0.32 → 永久拒绝。
3. **拒绝→冷冻链**：轨迹被拒 → `last_traj_` 不更新 → 热启动 t_dur 无限增长永拒 →
   /opt_path 停发 → MincoMpcController 无参考输出零速度（cmd_vel_mpc 静默）→ 车冻结。
4. **压垮层**：仿真挂 5.5h、负载 13.5 后 BT 50Hz tick 超时、compute_path_to_pose ack 超时，
   bt_navigator Aborting handle → Goal failed，follow_path 被取消。此后点目标彻底无响应。

另注：排查中发现 footprint 对角半径实为 0.387m（[±0.274,±0.274]），并非 0.30 圆；
中心距校验语义下 0.64m 咽喉理论上贴边通过时角部会侵入障碍 ~7cm——BIT 中心距+单半径
模型无法表达 yaw 相关包络，暂接受（隧道语义属 bt_manager，仿真未启用）。

## Modifier Changes

### Files changed

- `src/simulation/sentry_simulation/config/nav2_sim.yaml`（数值+注释）
- `/tmp/bit_sim_run_log.bash`（tee 改重定向，防后台任务 16MiB 输出上限杀仿真；非仓库文件）

### Key changes

- `minco_optimizer.max_velocity`: 3.0→2.5（降低时间分配的进攻性，避开 1.25× 结构超调区；
  2.0 实测定动力学门 0 失败，2.5 为折中，回归若再触发则降 2.0）
- `minco_optimizer.collision_dist`: 0.32→0.30（校验/搜索净空=包络半径 0.30，咽喉余量 2cm）
- `minco_optimizer.safe_dist`: 0.45→0.34（优化器软目标；0.45 在 0.64m 咽喉不可达，
  导致 pos 惩罚(weight 50000)全程压制 acc/vel 惩罚，轨迹被锁死在墙边）
- 修正 0.15/0.20 阈值处过时注释（原注释写 0.08/0.10 的中间实验值）

### Behavior preserved

- SMAC 搜索 esdf 2.0/2.0、地形阈值 0.15/0.20、碰撞盒 0.592 均不变。
- max_acceleration 保持 2.0，与 MPC use_acc_constraints ±2.0/axis 一致，不破坏规划-控制一致性。
- penalty 权重、rho、corridor 参数未动。

### Behavior intentionally adjusted

- 规划极速 3.0→2.5 m/s；优化器安全距离目标 0.45→0.34 m；碰撞硬校验 0.32→0.30 m。

## Auditor Review

### Checks performed

- [x] 关键路径检查（onSetParameters 支持动态调 max_velocity/max_acceleration/penalty_weight_*，
  实验即以此进行；collision_dist/safe_dist 为 configure-time，需重启生效）
- [x] diff 检查
- [x] 日志实证（四轮动态参数实验的违约值/cost 数据见上）
- [x] 无需构建（yaml 软链接）

### Issues found

- 遗留：validation 死锁时无任何 fallback 发布（连 backup_traj 也不发），整车冷冻只能等 BT 超时；
  北理比赛场景由 bt_manager 恢复逻辑兜底，仿真 nav2 栈无此保护。属设计差异，本次不改代码。

### Final result

PASS（待用户回归确认）

---

# 附：同日三次改造 —— 高台楔死根治（先验图机身带投影 + 全局图禁 STVL 清除）（2026-10-30 凌晨）

## User Intent

用户回归中车再次卡死；用户明确"战队不涉及上台阶或起伏路面，直接改掉"。

## 根因（实证）

车驻车 (5.63,2.18,z=0.203)（20cm 高台），车头 16cm 处为 40cm 台阶块立面（z 0→0.403，
世界碰撞 STL 实测）。MPC 输出 vx=1.12 但车速 4mm/s = 物理楔死。该台阶块对全部感知源隐形：
1. 先验 pgm（北极熊 pcd 黑白投影）不含此类低矮结构（查图值为 254=free）；
2. MID360 竖直 FOV -7°，近距离看不到台面以下的立面（盲区）；
3. ROG 在线衰减 keep 0.5s/clear 1.2s，远处扫到的台面顶（0.403 < 雷达高）很快被抹掉。
=> 全局 STVL clearing=true 把先验"障碍"按雷达"自由"覆盖，SMAC 直线穿越 → 楔死。

## Modifier Changes

### Files changed

- `sentry_simulation/maps/rmuc_2025.pgm`（重新生成，二进制；原图在 git 历史与
  /tmp/rmuc_2025_orig_backup.pgm 均有备份）
- `sentry_simulation/config/nav2_sim.yaml`（global_costmap STVL mid360 clearing: true→false）

### Key changes

1. 先验图改由世界碰撞网格 `resource/models/rmuc_2025/meshes/rmuc_2025_collision.stl` 直接生成：
   - 坐标系：pgm 583x324 @0.05m，原点(0,0)，mesh→map 偏移 (+14.575,+7.5)
     （用卡死点车头 16cm 处台阶块交叉验证）。
   - 语义：无覆盖三角形 = 平地 z=0；水平面 z∈(0.05,0.34] = 机身带内高台 → 占据；
     非水平面 z 区间与 [support+0.03, support+0.34] 相交 → 占据（墙/立面/坡道全挡）；
     z>0.34 悬空（隧道顶）不受影响。
   - 结果：占据 46.5%；spawn→平地目标 A(22,10.6)/B(6.06,4.89) 连通；
     高台上的点（C(13.35,3.85) z=0.30、卡住点、用户目标 (24.4,1.6)）均转为占据。
   - 过程中发现并修正 pgm 行序(top-down)与装箱(bottom-up)不一致导致 y 镜像的 bug。
2. 全局 costmap STVL clearing 关闭：先验（含机身带投影）为权威，在线观测只加障碍、不再擦除。
   局部 costmap 未动（不参与全局搜索）。

### Behavior preserved

- 规划/控制/地形阈值/包络相关参数（vmax 2.5、amax 2.0、collision_dist 0.30、safe_dist 0.34、
  esdf 2.0/2.0、0.15/0.20、碰撞盒 0.592）全部不变。
- ICP 锚定用的 rmuc_model.pcd 未动。

### Behavior intentionally adjusted

- 高台/公路/坡道（z>5cm 的台面与坡）在规划中一律为禁行区；隧道（顶>0.34m）保持可通行。
- 全局 costmap 中在线标记的动态障碍不再被清除（静态仿真场无影响；动态目标会留痕）。

## Auditor Review

### Checks performed

- [x] 生成器语义离线验证（探针：spawn/A/B 无覆盖=平地；卡住点 z=0.203；台阶块 0.403）
- [x] 连通性洪泛（spawn→A/B 连通；高台点全占据）
- [x] 与 RViz 截图目视比对（中央斜向高地结构位置一致）
- [x] 无需构建（pgm/yaml 均为数据文件，install 软链接生效）

### Issues found

- 残留风险：MINCO 局部优化器 ESDF 仍用 ROG 在线图（对台面盲区不变），若全局路径贴着
  高台边缘，局部优化理论上仍可能切向边缘；本次靠先验禁行使种子路径整体远离高台来缓解。
- clearing:false 下若雷达自扫到机身或噪声，标记会累积（静态场未见；回归中观察）。

### Final result

PASS（待用户回归确认）
