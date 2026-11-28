# 2027 场地迁移问题、代码改造与实验结论汇总

日期：2026-11-20  
仓库：`navi_minco_bit`  
基线：Git HEAD `8288b75`，仅使用北理代码，不混入北极熊导航实现  
状态：**NEEDS_FIX（若干局部安全闭环已验证，洞穴与全系统验收未完成）**

---

## 1. 文档目的

本文汇总迁移 `rmuc_2027` 场地后发现的问题，并回答以下问题：

1. 哪些问题来自 2027 地图、车模和仿真资产迁移？
2. 哪些问题是北理原代码已经存在、只是被新场地暴露的？
3. 哪些问题由后续实验性改造引入或放大？
4. 为解决这些问题实施过哪些代码和配置修改？
5. 做过哪些实验，结果如何？
6. 当前哪些能力已经闭环，哪些仍未解决？
7. 下一步应依据什么结论继续推进？

本文同时区分**历史实验能力**和**当前工作区实际能力**。历史实验中出现过某个功能，不代表该功能在当前代码中仍然生效。

---

## 2. 总体结论

迁移 2027 场地后暴露的不是单一“地图不好”或“车不会过洞”，而是三类问题叠加：

1. **迁移本身引入的问题**：2027 的 PGM、PCD、STL 坐标、地面高度和边界处理经历过多轮错误生成与人工修补。
2. **北理原代码已有、旧场地不一定触发的问题**：ESDF 查询失败放行、旧轨迹继续执行、MPC 无限跟踪旧参考、定位失效后缺乏可靠救援、洞穴语义没有贯通等。
3. **实验性补丁引入或放大的问题**：事后 PGM veto 死循环、连续 GICP 在对称场地错锁、配置与代码版本混用等。相关五个核心算法包后来已恢复北理原版，不能把历史实验能力当成当前能力。

目前有几个局部安全闭环已经验证通过，但整个导航系统仍为 **NEEDS_FIX**，尤其是：

- 洞穴尚未完成算法修复；
- 2027 下仍可能出现严重定位失真；
- `action=SUCCEEDED` 不能单独证明物理到点；
- A→B 多目标合同、朝向感知包络和可复现地图管线仍未闭环；
- 现有契约测试不是全绿基线。

---

## 3. 问题来源分类

### 3.1 PGM 地图错误：主要是迁移过程引入的

2027 不是北理原生自带场地，需要新增：

- STL 碰撞模型和 Gazebo world；
- 全局 PGM；
- GICP 先验 PCD；
- 出生点、地图坐标变换和 launch 配置。

早期从 STL 生成 PGM 时出现过：

- 把底层假地板当行走面，导致洞穴净空被高估；
- 墙丢失、薄墙断裂；
- 可通行区域被误封；
- 台阶、坡面、门楣和洞穴混淆；
- 多轮手工涂改、中心对称复制及 recast 实验之间语义不一致。

这些主要是新生成器和人工修补的问题，不是北理原算法的问题。北理原版没有这套 2027 地图资产。

由此得到一个重要结论：

> 不能继续靠“这里涂白、那里涂黑”同时承担几何表达、车辆能力和洞穴语义。最终需要唯一、可复现、记录车辆参数的地图生产管线。

当前地图只能视为实验资产，不能视为已经完成严格几何验收。

### 3.2 车掉出世界：新增地图数据与原有规划缺陷共同造成

曾出现 Gazebo 真值落到 `z=-139611 m`。受控实验排除了：

- 真值插件故障；
- 出生点穿模；
- 普通上坡；
- 普通撞墙导致的接触爆炸。

最后确认是：**车驶出 STL 碰撞网格后自由落体**。

根因链有三条：

1. 2027 场地外围没有围墙，world 中也没有兜底地面；
2. PGM 把场地外很多像素标成 FREE，而不是 UNKNOWN；
3. 北理代码里虽然配置了 `priormap.arena_boundary`，但原版没有读取者，轨迹校验不知道场地边界。

所以：

- “场地外是 free”“没有地面”属于迁移数据问题；
- “边界参数存在但未实现”属于北理原有代码缺口；
- 两者叠加才造成自由落体。

### 3.3 2027 下 Point-LIO 平移失真：原架构弱点被新场地放大

已测到：

- 静止时锚定误差好的一次约 `0.002 m`，差的一次约 `0.74~0.76 m`；
- 真值静止时估计位置漂移可达 `0.93 m`；
- 一次实际行驶 `3.57 m` 后，终点定位误差 `1.58 m`；
- 路程比 `path_est/path_gt=1.425`，即估计路程比真实多约 42.5%。

这说明 2027 下确实存在定位问题，而不是单纯视觉偏差。

已确认的输入和架构差异包括：

- 仿真点云适配器把所有点的 `offset_time` 设为 0，Point-LIO 将整帧合为一个时间批；
- 仿真 IMU 滤波会清除世界系竖直动态加速度；
- 低顶棚、重复结构和弱几何特征区域会降低 LIO 可观测性；
- 原版 GICP 初始定位后会挂起，不能持续修正漂移；
- 原版 Point-LIO 没有完整的运行时健康检测和可信恢复链。

但目前不能把某一项认定为唯一根因。竖直 IMU 动态清零、整帧单批次、低顶几何退化和对称结构误配准，需要继续分解实验。

这部分应归类为：

> 北理原有定位架构的边界，被 2027 的低顶、对称结构和仿真输入差异放大；不能简单归因于 PGM 画错。

### 3.4 洞穴无法通过：不是简单的“洞被分类成墙”

最初怀疑 ROG 把洞顶或洞壁当成实体障碍。自动采集 A/B/C 数据后，结论更具体。

#### A 洞探针

71 个有效样本：

- FREE 32；
- PASSABLE 39；
- OCCUPIED 0；
- ESDF 为 `0.050~0.212 m`；
- 全部小于 `collision_dist=0.30 m`。

SMAC 日志中：

- `costmap_cost=60`，不是 PGM 致命障碍；
- `esdf_status=OK`；
- `esdf_dist=0.081/0.124 < 0.300`。

因此 A 静止实验的直接原因是：

> 分类已经放行，但车辆中心所需净距不满足，被 ROG ESDF 拒绝。

同时，A 点光源本身只是诊断标记，位于洞口边缘，并不满足 `0.30 m` 车辆中心净空。把光源直接当导航终点，本身就不是一个合格过洞终点。

#### B 目标对照

出现了：

- 34 次 open set exhausted；
- 9 次目标不可通行；
- 37 次 MINCO 轨迹校验失败；
- 部分搜索失败时，起点和终点 ESDF 都大于 `0.30 m`。

说明不只是终点净距不够，**中间通道也会被阻断**。

而且 action 最后报告 `SUCCEEDED`，Gazebo 真值却：

- 最终距 B `2.876 m`；
- 全程最小距离也有 `2.626 m`；
- 定位锚定误差最大 `3.086 m`。

这是明确的**假成功**。

#### C 洞

出现：

- UNKNOWN、FREE、PASSABLE 和少量 OCCUPIED 随观测变化；
- 26 个 FREE/PASSABLE 样本的 ESDF 仍小于 `0.30 m`；
- 28 次 MINCO `Trajectory validation failed`。

所以 C 同时存在：

1. 分类波动；
2. 临界或不足净距；
3. 后续 MINCO 校验拒绝。

#### 洞穴的系统级结论

北理原版虽然有 `HOLLOW_TUNNEL` 分类，但它只判断单个柱位的上下表面，并没有完整表达：

- 整车高度和宽度；
- 底盘朝向；
- 从入口到出口的连续可通行通道；
- SMAC、MINCO 优化和最终校验的一致性。

另外：

- 全局 costmap 当前主要由 PGM 和 inflation 构成；
- SMAC 同时受 costmap 与 ROG ESDF 约束；
- MINCO 主优化及最终轨迹校验仍只看 ROG；
- launch 会注入 `tunnel_mask.*`，但当前 planner 没有读取者，所以 mask 实际不生效。

因此洞穴问题属于**北理原有规划语义缺口在 2027 新地形上的暴露**，不是新增某一行代码把洞变成了墙。

### 3.5 规划与控制安全问题：基本是北理原代码已有

静态审查和运行实验确认了以下原有缺陷：

- SMAC 的 ESDF 查询失败曾被视为“无碰撞”；
- 进入目标容差后，把末端直接改写成原目标，最后连接段没有复检；
- 局部重规划失败后，只要旧轨迹未过期，就可能继续执行，即使它已被判为不安全；
- MPC 的旧 `/opt_path` 超时逻辑被注释，可能无限使用缓存参考；
- `createPlan()` 立即返回“起点+终点”的占位路径，真正规划由内部 FSM 异步执行；
- 单个 `pending_goal_` 会覆盖 `NavigateThroughPoses` 的中间 waypoint；
- Point-LIO 的 `camera_init→base_link` 旋转在原版中恒为单位四元数；
- footprint、corridor、MINCO 软安全距离和硬碰撞距离并不统一；
- 主 MINCO 校验原版是中心点圆形距离，不是真实朝向感知包络；
- 热启动日志、动力学校验、最近点进度和恢复逻辑仍有未解决缺口。

这些并不是迁移 2027 时才写进去的，只是旧场地和旧实验没有稳定触发。

### 3.6 配置—代码—测试漂移：主要是后续改造过程造成的

曾出现：

- 算法包恢复北理原版；
- 仿真 YAML、launch 和测试却仍保留改造版参数与断言。

扫描 543 条配置路径后，发现 19 组参数没有实际读取者，例如：

- `hot_restart.*`；
- `retry_on_timeout`；
- `odom_timeout_seconds`；
- `tunnel_mask.*`；
- `prior_esdf_weight`；
- `prior_safe_dist`；
- `envelope_aware`；
- `arena_boundary`；
- `opt_freq` 虽被读取，但定时器仍硬编码 20 Hz。

这会造成一种危险错觉：

> YAML 里写了、launch 也传了，就以为功能已开启，实际上代码完全没有执行。

这是后续改造与版本混用造成的问题，不应当归咎于北理原版。

---

## 4. 历史实验性修改及其价值边界

迁移前后曾实施过：

- PGM 事后 veto；
- 先验 PGM 距离场接入 MINCO 优化；
- 朝向感知轨迹包络；
- 物理楔死检测和反向逃逸；
- GICP 连续重定位；
- Point-LIO hot restart；
- GICP 超时重试、提示窗口和 odom 断供检测；
- 低构型车模和雷达射线剪枝。

其中得到过一些有效结果：

- 楔死检测最终能触发反向逃逸，并成功退出卡点；
- 先验距离场确实能让轨迹离 PGM 黑边更远；
- hot restart 的机械链路曾完整跑通：检测失能、冻结 EKF、重建 ivox、等待 GICP、恢复 odom；
- 朝向包络曾在旧场地的窄通道回归中通过。

但也暴露出结构性问题：

- 事后 veto 不参与优化，会反复拒绝同一解，形成死循环；
- PGM 本身错位时，先验距离场只会让车“正确地远离错误的墙”；
- 对称场地中 GICP 可能锁到错误孪生位置；
- hot restart 能恢复流程，不等于恢复结果一定正确；
- 配置与原版代码混用后，很多开关变成无效装饰。

因此后来将五个核心算法包恢复为北理原版，再从较小、可独立验证的安全问题重新推进。当前不能宣称 veto、wedge、hot restart 或连续 GICP 仍是现网能力。

---

## 5. 当前保留并验证的代码修改

### 5.1 配置真实性和失败诊断

在 `minco_planner` 中增加：

- 启动时打印真正生效的安全参数；
- 明示当前 build 无读取者的 YAML 键；
- SMAC 失败时输出：
  - `costmap_cost`；
  - `esdf_status`；
  - `esdf_dist`；
  - `collision_dist`；
  - 起点或终点坐标。

删除了三个无归属且无测试引用的无效配置键：

- `rog_map.projection.diagnostic_points`；
- `minco_optimizer.prior_map_veto`；
- `minco_optimizer.penalty_weight_time_barrier`。

效果：后续 A 点实验才能明确区分“PGM 拒绝”和“ROG ESDF 净距拒绝”。

主要文件：

- `src/navigation/minco_planner/src/minco_core/minco_planner.cpp`
- `src/navigation/minco_planner/include/smac_search/smac_planner_2d_simple.hpp`
- `src/navigation/minco_planner/src/smac_search/smac_planner_2d_simple.cpp`
- `src/simulation/sentry_simulation/config/nav2_sim.yaml`

### 5.2 场地边界

在轨迹安全校验器中接回：

- `priormap.arena_boundary.enable`；
- `min_xy`；
- `max_xy`。

所有轨迹点先检查是否位于场地内。

同时把 PGM 场地外 9692 个像素从 FREE 改为 OCCUPIED，场地内部不因这次操作改变。

主要文件：

- `src/navigation/minco_planner/include/minco_core/components/trajectory_safety_checker.hpp`
- `src/navigation/minco_planner/src/minco_core/components/trajectory_safety_checker.cpp`
- `src/navigation/minco_planner/src/minco_core/minco_planner.cpp`
- `src/simulation/sentry_simulation/maps/rmuc_2027.pgm`

### 5.3 SMAC 失败关闭与末端复检

ESDF 查询现在按状态处理：

- `OUT_OF_MAP`：仍放行，因为 ROG 只有约 `10×10 m`，全局目标可能超过 20 m；
- TF 失败、快照无效、ESDF 未初始化、插值失败、非有限数值等：按碰撞拒绝。

另外，对“容差终点→原目标”的最后连接段增加逐点 costmap 复检，不再直接强行接到原目标。

主要文件：

- `src/navigation/minco_planner/include/smac_search/smac_planner_2d_simple.hpp`
- `src/navigation/minco_planner/src/smac_search/smac_planner_2d_simple.cpp`
- `src/navigation/minco_planner/src/minco_core/components/global_path_searcher.cpp`

### 5.4 旧轨迹安全前置

原来：

```cpp
if (!planner_->isTrajectoryTimeExpired(now_s)) {
  return;  // 继续旧轨迹
}
```

现在要求：

```cpp
if (!planner_->isTrajectoryTimeExpired(now_s) && planner_->isTrajSafe()) {
  return;
}
```

即旧轨迹必须同时满足“未过期”和“仍安全”。

文件：

- `src/navigation/minco_planner/src/minco_core/minco_fsm.cpp`

### 5.5 MPC 旧 `/opt_path` 超时与显式零速

先实测正常 `/opt_path` 发布节拍：

- 最大正常到达间隔为 `1.951 s`；
- 旧注释中的 `0.5 s` 超时会误停；
- `2.0 s` 只剩约 49 ms 余量，也不可靠。

因此新增：

```yaml
FollowPath.opt_path_timeout_sec: 3.0
```

仿真和真机 YAML 均显式配置。

控制器现在会：

- 拒绝超时、负年龄或非有限时间的 `/opt_path`；
- 到点、无有效参考、轨迹超时和 QP 失败时，向真实主输出 `/cmd_vel_mpc` 显式发零速；
- 新鲜轨迹恢复后继续正常控制。

正常 P/V/A/J/yaw 参考构造和 QP 求解没有改变。

主要文件：

- `src/navigation/minco_controller/include/minco_controller/minco_mpc_controller.hpp`
- `src/navigation/minco_controller/src/minco_mpc_controller.cpp`
- `src/navigation/minco_controller/README.md`
- `src/simulation/sentry_simulation/config/nav2_sim.yaml`
- `src/navigation/navi2_bringup/params/sentry1.yaml`

---

## 6. 实验与验收工具

### 6.1 通用无图像验收器

新增 `tools/nav_acceptance/check_nav_acceptance.py`，同时检查：

- action 是否成功；
- Gazebo 真值是否到点；
- 是否出现 `false_arrival`；
- 起点锚定误差；
- 估计/真实路程比；
- 航向误差；
- 真值 z 和位置是否健康。

真值只用于评判，没有回灌导航。

配套工具：

- `tools/nav_acceptance/sim_harness.sh`
- `tools/nav_acceptance/sim_supervisor.sh`
- `tools/nav_acceptance/README.md`

### 6.2 洞穴自动实验工作流

新增：

- `tools/nav_acceptance/cave_experiment.yaml`：场景、探针、目标和判据；
- `tools/nav_acceptance/cave_experiment.py`：自动采样与分析；
- `tools/nav_acceptance/run_cave_experiment.sh`：清理、启动、采集、分析和重试；
- 可选 `spawn_x/y/z/yaw`：让实验从洞口附近开始，避免长距离行驶先污染定位。

采集 ROG 分类、柱高差、ESDF、置信度、LIO、TF、GT、`/opt_path` 和控制输出，不再依赖截图判断洞穴状态。

正式有效数据：

- A：`/tmp/cave_experiment_20261119_141827/right_ab`
- B：`/tmp/cave_experiment_b_20261119/right_b_goal`
- C：`/tmp/cave_experiment_c_20261119/c_side`

注意：完整串行运行曾失败，不能简单以某次总控命令退出码否定已经单独验收过的 A 数据；也不能把不同轮次的无效运行混入正式结论。

---

## 7. 实验结果与当前效果

| 项目 | 实验结果 | 当前判断 |
|---|---|---|
| 配置扫描与日志 | 找到 19 组无读取者参数；A 点失败首次能直接看到 ESDF 数值 | 有效 |
| 现有契约测试 | 37 项中 14 项失败；修改后仍为 14，未新增失败 | 仅证明未恶化，不是全测试通过 |
| 场外目标 | `(28.6,8.0)` 被 `costmap_cost=254` 拒绝，约 523 次，车未再越界下落 | 边界闭环通过 |
| SMAC 失败关闭 | 场内可达目标仍能成功，没有因新失败关闭而全面瘫痪 | 范围内通过 |
| 旧轨迹安全前置 | 场内目标真值距终点 `0.211 m`，无自救/绕行回归 | 范围内通过 |
| MPC 正常回归 | `gt_dist=0.236 m`，路程比 `0.996`，`err_end=0.125 m` | PASS |
| MPC 过期轨迹注入 | 注入年龄 `10.008 s` 的轨迹，约 `0.009 s` 后出现显式零速；新鲜轨迹可恢复 | PASS |
| A 洞 | 分类不是墙，但 ESDF 全部低于 `0.30 m`，车未动 | 已定位直接拒绝层 |
| B 洞目标 | action 成功但真值距目标 `2.876 m` | 假成功，不通过 |
| C 洞 | 分类波动、净距不足、28 次 MINCO 校验失败 | 不通过 |
| 整体洞穴导航 | 尚未实施中心线、包络和 SMAC/MINCO 贯通修复 | NEEDS_FIX |

当前效果可以概括为：

> 安全性、可观测性和实验可信度明显提高；普通场内导航能够取得真值 PASS；但洞穴通过和 2027 全局稳定性尚未解决。

构建记录方面：

- `minco_planner` 在授权范围内进行了多次单线程构建，均通过；
- `minco_controller` 单线程构建通过；
- 洞穴自动诊断工作流只使用已有 ROS 接口，没有进行洞穴算法 C++ 修改或构建；
- 没有执行 Git 暂存、提交、推送或回退写操作。

---

## 8. 完整系统结论

目前有完整的故障结构结论，但还没有完整的修复闭环。

```text
2027 地图/低构型车模
        ↓
暴露 PGM、PCD、地面基准和边界数据问题
        ↓
低顶、坡面、对称结构放大 LIO/GICP 原有弱点
        ↓
定位误差进一步造成 ROG、PGM 与真实世界错位
        ↓
SMAC 同时受 PGM/costmap 和 ROG ESDF 约束
        ↓
MINCO 又主要依据 ROG 独立优化与校验
        ↓
洞穴中表现为：分类波动、中心净距不足、中间通道断开、轨迹校验失败
        ↓
定位失真还可能让 action 在物理未到达时报告成功
```

因此：

- 只改 PGM，解决不了 ROG ESDF 和 MINCO；
- 只把洞改成 PASSABLE，解决不了车辆中心净距；
- 只降低 `collision_dist`，会把物理碰撞风险引入系统；
- 只移动目标点，解决不了中间通道；
- 只看 action，无法识别定位造成的假成功；
- 只做定位恢复，也不能自动获得正确的洞穴规划语义。

---

## 9. 下一步工作

### 9.1 当前洞穴专项的直接下一步

不再重复讨论“洞是不是墙”，而是按已有数据实施：

1. **检查现有 tunnel mask 的真实内容和几何对齐**
   - 实际格数；
   - 是否只覆盖 PGM 白格；
   - 是否覆盖真实洞心；
   - 是否误开真实墙体。

2. **把诊断探针与导航目标分开**
   - A/B/C 点光源继续作为分类和 ESDF 探针；
   - 导航终点另选满足真实车辆包络的洞心或出口；
   - 换目标必须明确记录，不能把“换一个容易目标”冒充原目标通过。

3. **建立连续洞穴中心线和朝向感知包络**
   - 不只是单个格子放行；
   - 要验证入口—洞内—出口的连续通道；
   - 普通区域仍使用保守包络，洞内按行驶方向评估宽度和高度。

4. **让同一语义贯通 SMAC 和 MINCO**
   - SMAC 不应在入口把中心线切断；
   - MINCO 优化和最终校验也不能再把同一通道重新否掉；
   - 不通过简单降低 `collision_dist` 制造通过。

5. **分别验收右侧 A→B 和 C**
   - 不串联经过其他洞；
   - action 与 Gazebo 真值必须同时通过；
   - 真实墙体和台阶仍必须保持禁行。

### 9.2 全系统必须处理的独立阻塞

- `createPlan()` 占位路径和 `pending_goal_` 覆盖 waypoint；
- `base_link` 真实朝向与各层包络统一；
- 2027 LIO 平移失真的受控分解；
- GICP 对称结构错锁和可信恢复；
- 可复现的地图生产管线；
- 当前 14 项过期契约测试；
- MINCO 热启动、动力学校验、MPC 最近点单调进度和有界恢复。

这些不能与洞穴修复混成一轮大改。正确定位是：

> 下一步可以继续做洞穴专项修复，但最终过洞验收同时受路径合同和定位可信度约束；这些问题必须分别关闭，不能互相代替。

每次非平凡修改仍应保持：

- 最小范围；
- 独立记录；
- 独立构建和回归；
- 真值只做裁判，不回灌导航；
- 构建前取得明确许可；
- 不执行 Git 写操作。

---

## 10. 相关审计材料

- `docs/ai_refactor_records/20261118_navigation_code_audit.md`
- `docs/ai_refactor_records/20261118_config_baseline_and_failure_diagnostics.md`
- `docs/ai_refactor_records/20261119_work_report.md`
- `docs/ai_refactor_records/20261119_mpc_opt_path_timeout.md`
- `docs/ai_refactor_records/20261119_cave_diagnostic_workflow.md`
- `docs/ai_refactor_records/20261118_autonomous_state.md`

## Final Result

**NEEDS_FIX**

已闭环：配置可观测性、场地边界、SMAC 指定故障失败关闭、末端连接复检、旧轨迹安全前置、MPC 旧参考超时和显式零速、洞穴自动诊断工作流。

未闭环：洞穴连续可通行语义、A→B/C 真值验收、路径合同、统一定位与包络、2027 LIO/GICP 稳定性、可复现地图管线和测试基线。
