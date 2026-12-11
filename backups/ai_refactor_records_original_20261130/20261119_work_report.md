# 北理导航自主整改 —— 工作报告

日期：2026-11-19
仓库：`/media/gwood/Data/北极熊开源/pb2025_sentry_nav-main/navi_minco_bit`（git HEAD `8288b75`）
（此前通过 `mount --bind` 以 `/home/gwood/bit_ws_mnt` 访问，重启后挂载消失；**代码本体无损**）

---

## 0. 摘要

| 项目 | 结果 |
|---|---|
| 完成并验证 | 配置真实性/可观测基线、场地边界（代码+地图）、SMAC 失败关闭、FSM 旧轨迹安全前置 |
| 已完成未验证 | — |
| 进行中 | 3.4 剩余（MPC 旧 `/opt_path` 超时，需先确认发布节拍） |
| 代码改动 | 5 个源文件（+约 200 行，全部新增/单条件修改）、1 个配置、1 个地图数据 |
| 新增工具 | 无图像验收器 + 仿真 harness + 启动监督脚本 |
| 构建 | 单线程 `colcon build --packages-select minco_planner` 共 5 次，EXIT=0 |
| 契约测试 | 37 项中 14 项失败（**基线未变**，均为审查 4.6 已记录的既有漂移） |
| git | **未做任何写操作**（无 add/commit/push/reset） |

---

## 1. 起点与约束

审查文档给出 8 项顺序；本轮实际推进了 **第 1 项、场地边界、第 2 项、第 3 项的一部分**。

硬约束（全程遵守）：只用北理代码；不改 topic/frame/参数名/launch 组合；真值只用于评判、
不回灌导航；未获许可不构建；禁止任何 git 写操作。

---

## 2. 第 1 项：配置真实性与可观测基线（已完成）

### 2.1 机械化的参数清单

写了扫描脚本，把 3 个仿真 YAML 摊平为 **543 条点路径**，与五个算法包内所有字符串字面量做
"完整点路径后缀"匹配，再人工复核。234 条未匹配中，绝大多数是 nav2 官方节点参数（由 nav2 自身读取）。

### 2.2 结论：19 组参数在本 build 中无任何读取者

**新发现（审查文档未列）**：`minco_optimizer.penalty_weight_time_barrier` —— 时间 barrier 惩罚从未实现。

**读取但被硬编码覆盖**：`minco_optimizer.opt_freq` 被读入 `opt_freq_`，但无任何使用点；
FSM 与安全定时器硬编码 `1/20`。

**launch 主动注入却无人读取**：`tunnel_mask.*`、`hot_restart.*`（双重装饰）。

### 2.3 已执行的处置

按"无归属 + 测试中性"标准删除 3 个键（其余按任务项归属延后）：

| 删除的键 | 依据 |
|---|---|
| `rog_map.projection.diagnostic_points` | 无任务项，功能从未实现 |
| `minco_optimizer.prior_map_veto` | 审查 4.2 已否决"事后 veto"思路；保留 5 行实验历史注释并加 `[已移除]` |
| `minco_optimizer.penalty_weight_time_barrier` | 无任务项 |

测试影响：契约测试失败数 **14 → 14**（未增加），验证了"测试中性"的静态判断。

### 2.4 可观测性（新增，全部只读日志）

| 日志 | 作用 |
|---|---|
| `[MincoPlanner] effective config: ... arena_boundary=%d` | 启动即知真正生效的值 |
| `[MincoPlanner] YAML keys with NO reader in this build: ...` | 显式声明哪些配置是假的 |
| `[SMAC 2D] smac_2d: use_esdf_cost=...` | ESDF 门限开关 |
| `[SMAC 2D] <原因> \| cell=.. world=.. costmap_cost=.. esdf_ok=.. esdf_status=.. esdf_dist=.. collision_dist=..` | 失败时区分 PGM / ROG / TF |
| `[SMAC 2D] failure stats: esdf_out_of_map=N esdf_failclosed=M` | 失败分类计数 |

---

## 3. 场地边界：车为何会开出场地并自由落体（已完成并验证）

### 3.1 根因链（三条同时成立）

1. **场地没有围墙**：解析 STL 实测，`x=27.9` 处只有地板层 `-0.20 | 0.10`，
   `y=15.9` 处只有 `-0.20 | -0.11`。28×16 是一块开放平板。
2. **地图把场地外标成空闲**：`rmuc_2027.pgm` 为 583×324（29.15×16.20 m），只有 `0`/`254` 两值、
   **没有 unknown**；`x>28` 有 6720 个空闲像素、`y>16` 有 1158 个。故 `allow_unknown: false` 拦不住。
3. **边界约束未实现**：`priormap.arena_boundary: 0,0–28,16` 在原版代码中无读取者。

### 3.2 代码修复（纯几何约束，不依赖地图语义）

- `TrajectorySafetyChecker` 新增 `setArenaBoundary()` / `isInsideArena()`；
  `checkPoint()` 首行拒绝越界点（2 s 节流告警）。
- `MincoPlanner::configure()` 接回那三个参数并注入；启动横幅新增 `arena_boundary=%d`；
  从"无读取者"告警中移除该项。

### 3.3 地图修正

场地外 9692 px 由 254 改为 0；**场地内零改动**；出生点/洞 A/洞 C 仍为 free。
映射：`world_x = col×0.05`，`world_y = (323−row)×0.05`。

### 3.4 验证（负向测试）

发一个"场地外、但 PGM 里原本是 free"的目标 `(28.6, 8.0)`：

```
[SMAC 2D] goal cell is not traversable | cell=(571,159) world=(28.575,7.975)
  costmap_cost=254 esdf_ok=0 esdf_status=OUT_OF_MAP esdf_dist=nan collision_dist=0.300
  (esdf query failed, isESDFCollision treats as FREE)
```

523 次拒绝，车未移动，未再出现自由落体。

---

## 4. 真值发散根因（已定因）

上一轮出现 `z = −139,611 m` 的真值。定位过程：

| 假设 | 验证 | 结论 |
|---|---|---|
| 真值插件故障 | `ign model -m sentry -p` 与 GT 四位一致 | 排除 |
| 出生点穿模 | 静止 156 s，z=0.0478 稳定 | 排除 |
| 行驶/上坡触发 | 正确话题驱动 3.9 m 上坡 | 排除 |
| 撞墙触发 | 撞墙后沿墙滑行 | 排除 |

**真因：车驶出碰撞网格后无限自由落体。** 世界文件只有 `<include>model://rmuc_2027</include>`，
没有 `ground_plane`。用 $z=z_0-\tfrac12gt^2$ 反推：
$t_1^2/t_2^2 = 0.7236$ 与 $z_1/z_2 = 0.7236$ 四位一致，样本间隔预测 3.20 s（实测 3~4 s）。
若为接触爆炸，2 s 内需 ~10⁴ m/s，与观测矛盾。

---

## 5. 第 2 项：SMAC ESDF 失败关闭（已完成）

### 5.1 难点与取舍

ROG 地图窗口只有 **10×10 m**，而目标距离可达 20+ m。若把 `OUT_OF_MAP` 也判碰撞，
全局搜索会全面瘫痪。因此**按状态分类**：

| 查询状态 | 处理 | 计数 |
|---|---|---|
| `OUT_OF_MAP` | 放行（**唯一已记录例外**） | `esdf_out_of_map` |
| `TF_FAILED` / `SNAPSHOT_INVALID` / `FIELD_UNINITIALIZED` / `INTERPOLATION_FAILED` / `NONFINITE_*` | **失败关闭**（按碰撞） | `esdf_failclosed` |

### 5.2 另补一处审查 3.2 提到的漏洞

`global_path_searcher.cpp` 中"容差终点被直接改写成原目标"，连接段此前**未复检**。
新增 `segmentTraversable()`：按半分辨率步长逐点检查代价图，不通过则整条计划作废并 WARN。

### 5.3 验证

构建 EXIT=0；场内可达目标仍 `action=SUCCEEDED`（无回归）。

---

## 6. 第 3 项（3.4 部分）：旧轨迹必须先安全（已完成）

```cpp
// 改前：只判时间
if (!planner_->isTrajectoryTimeExpired(now_s)) { return; }   // 继续执行可能不安全的旧轨迹
// 改后
if (!planner_->isTrajectoryTimeExpired(now_s) && planner_->isTrajSafe()) { return; }
```

验证：重启仿真后场内导航 **action=SUCCEEDED，gt_dist=0.211 m，est_dist=0.131 m → PASS**，
自救/绕行触发 **0** 次（无抖动回归）。这是本次会话**第一个完整 PASS** 的验收运行。

---

## 7. 交付的工具

### 7.1 无图像验收器 `tools/nav_acceptance/check_nav_acceptance.py`

判据（全部数值，不读截图）：

1. action 终态 `SUCCEEDED`
2. `gt_dist ≤ --tol`
3. **`false_arrival`**：`est_dist ≤ tol` 而 `gt_dist > tol`（雷达漂移典型征状）
4. `err_end = ‖est−GT‖ ≤ --max-err-end`
5. `scale = path_est/path_gt`，`|1−scale| ≤ --max-scale-dev`
6. 航向差均值 ≤ `--max-heading-deg`
7. 真值健康：`|z|` 与 xy 包络（真值崩坏时**禁止**判成功）
8. 可选：PGM+ESDF 拒绝次数上限（解析日志）

**硬不变量**：真值只做裁判——本节点仅 1 个 GT 订阅、**0 个自建发布者**；
不调用 `setInitialPose()`；目标来自命令行常量；启动打印 `[eval-only]` 供审计。

已用构造数据验证 8 类场景，例如：
- 端点正确但路程 3.6 倍 → `path_scale(3.60)`
- 估计到点、真值差 3 m → `false_arrival(est_d=0.00,gt_d=3.00)`
- 真值 z=−139611 → `gt_unhealthy:z_out_of_range`

### 7.2 仿真 harness `sim_harness.sh` + 启动监督脚本

`clean / launch / ready / stop / check`：域隔离、PATH/LD 清理、进程与 `/dev/shm` 清理、
就绪校验（`/clock=1`、`/map=1`、宽 583、nav2 active、dead=0）。
另写 `sim_supervisor.sh`：自动清理重试，直到 `nav2 active + IMU 有数据 + TF 可用` 才报 READY。

---

## 8. 环境问题与修复（对后续价值最大）

| 问题 | 现象 | 处理 |
|---|---|---|
| **DDS 域污染** | 默认域下 `/clock` 多发布者、时间跳变、TF 清空、生命周期服务卡死、`planner_server` 卡在 Configuring | 专用 **`ROS_DOMAIN_ID=71`** |
| **不要关 SHM 传输** | 试 `FASTRTPS_DEFAULT_PROFILES_FILE`（UDPv4-only）后 `planner_server` 稳定卡死 | 已回退，用默认传输 |
| **`component_container` 泄漏** | 其路径不含 `/install/`，从未被清理规则命中；累积 3 个 ×575 MB → 可用内存 0 → IMU 不发布 → Point-LIO 卡死 | 清理模式加入该项 |
| `/opt/MVS/lib/64` 旧 libusb | `libpcl_io: undefined symbol: libusb_set_option`，Point-LIO/planner 均无法加载 | 从 `LD_LIBRARY_PATH` 剔除 |
| miniconda python3.13 | `rclpy._rclpy_pybind11` 导入失败 | PATH 前置系统 python3.10 |
| `pkill -f` 自匹配 | 清理命令把自己的 shell 杀掉，后续清理不执行 | 改为脚本内执行 / `pgrep` 取 PID |
| launch 方式 | 脚本内 `setsid nohup &` 启动会丢子进程 | 改为受控后台作业 + 监督脚本 |
| cmd_vel 链路 | 发到 `/cmd_vel` 无效 | 适配器输入是 `/cmd_vel_mpc` |

---

## 9. 顺带量化的漂移（属第 5 项，但影响所有验收）

同场地实测 LIO：

| 指标 | 数值 |
|---|---|
| 静止状态锚定误差 | 0.002 m（好的一次）/ **0.74~0.76 m（差的一次，真值完全未动）** |
| 3.57 m 行驶后终点误差 | 1.58 m |
| 路程比 `path_est/path_gt` | **1.425**（估计多走 42%） |
| 真值静止时估计漂移 | 0.93 m |

验收器的 `anchor_offset` 门因此两次正确拒绝判定（1.31 m、0.74 m > 0.30）——
证明"不靠图像、靠数值门限"的设计有效，也为第 5 项提供了直接证据。

---

## 10. 改动文件清单

| 文件 | 类型 | 内容 |
|---|---|---|
| `src/navigation/minco_planner/src/minco_core/minco_planner.cpp` | 修改 | 启动横幅、无读取者 WARN、arena_boundary 接线 |
| `.../include/minco_core/components/trajectory_safety_checker.hpp` | 修改 | 边界接口与成员 |
| `.../src/minco_core/components/trajectory_safety_checker.cpp` | 修改 | 边界判定与拒绝 |
| `.../include/smac_search/smac_planner_2d_simple.hpp` | 修改 | `describeCell` / `isOutsideEsdfMap` / 计数成员 |
| `.../src/smac_search/smac_planner_2d_simple.cpp` | 修改 | 诊断输出、失败分类关闭、失败统计 |
| `.../src/minco_core/components/global_path_searcher.cpp` | 修改 | `segmentTraversable` + 改写前复检 |
| `.../src/minco_core/minco_fsm.cpp` | 修改（1 条件） | 旧轨迹须"未过期且安全" |
| `src/simulation/sentry_simulation/config/nav2_sim.yaml` | 修改 | 删除 3 个无读取者键 |
| `src/simulation/sentry_simulation/maps/rmuc_2027.pgm` | 数据 | 场地外 9692 px 改障碍 |
| `tools/nav_acceptance/check_nav_acceptance.py` | 新增 | 无图像验收器 |
| `tools/nav_acceptance/sim_harness.sh` | 新增 | 仿真 harness |
| `tools/nav_acceptance/README.md` | 新增 | 用法与用途边界 |
| `docs/ai_refactor_records/20261118_config_baseline_and_failure_diagnostics.md` | 新增 | 主记录 |
| `docs/ai_refactor_records/20261118_autonomous_state.md` | 新增 | 紧凑状态 |

> 注意：`docs/` 被 `.gitignore` 忽略；`src/simulation` 是 git 子模块（`nav-simulation`）。

---

## 11. 未完成 / 风险

1. **未做任何 git 提交**，全部为工作区改动。
2. **3.4 剩余**：MPC 旧 `/opt_path` 无限跟踪（`minco_mpc_controller.cpp:508-527` 整段注释）。
   恢复超时前必须先确认发布节拍：若只在重规划时发布且 stamp 不刷新，
   0.5 s 超时会在 FSM 1 Hz 重规划间隙误停；建议取 > 1 s（2.0 s）并实测。
3. **3.3 未动**：`createPlan()` 占位路径 + `pending_goal_` 覆盖 waypoint。
4. **地图改动属数据变更**，与审查 4.5（地图生产管线）需要统一；当前是直接改 PGM。
5. **运行时验证受漂移波动影响**：同一配置下锚定误差在 0.002~0.76 m 间波动，
   部分验收需多次重跑才能得到干净样本。
6. **构建路径依赖 bind mount**：原工作区路径含中文，`.so` 构建曾因此异常；
   恢复构建需要重新 bind 挂载到 ASCII 路径，或使用 ASCII 路径副本。

---

## 12. 建议的下一步

按审查顺序：3.4 MPC → 3.3 路径合同 → 4 TF/包络 → 5 LIO（已有强证据）→ 6 ROG/洞穴
→ 7 MINCO/MPC → 8 地图与验收。

其中第 5 项证据最充分（静止漂 0.7 m、路程比 1.425），若以"能否稳定到达 A 点"为目标，
它的优先级实际高于 3.3。
