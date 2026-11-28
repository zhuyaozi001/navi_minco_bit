# 底盘碰撞盒回退北理原版（0.592→0.40）+ v17 先验图补录 改造记录

## User Intent

- 用户质疑当前仿真车："要不直接用北理的那个车做仿真？目前这个车的问题是它的轮子压根不在轴的中心"。
- 事实核查：仿真仓库仅 `sentry_omni`/`sentry_diff` 两个模型，均为北理所写
  （model.config: "Minimal mecanum sentry model for navigation simulation"）；
  仅视觉外壳借用北极熊 `pb2025_visuals/meshes/chassis_base.dae`。无第二个"北理真车"模型、无 URDF。
- 视觉/物理错位属实：视觉网格 0.485×0.367（x±0.242, y±0.184），物理轮子 ±0.22 正方形
  → y 方向 4 轮整体悬在视觉车身外。纯视觉问题，物理仿真不受影响。
- 但核查发现 20261029 把底盘碰撞盒 0.40→0.592 的改动有副作用，是台沿楔死的放大器，本次回退。

## Scope

- `src/simulation/sentry_simulation/resource/models/sentry_omni/model.sdf`（底盘碰撞盒尺寸）
- 补录此前未记录的 v17 先验图（`rmuc_2025.pgm`）与搁浅根因分析。

## Out of Scope

- 视觉外壳与物理轮位的错位（纯视觉，不影响仿真）。
- 轮子球碰撞、wrench 驱动插件、雷达碰撞盒、其余 nav2 参数。
- wall_height_delta_min / esdf_weight 的进一步二分（待定，见未解决问题）。

## Explorer Findings

### Files inspected

- `sentry_simulation/resource/models/sentry_omni/model.sdf`（git diff HEAD 核实）
- `sentry_simulation/resource/models/pb2025_visuals/meshes/chassis_base.dae`（DAE 顶点解析）
- `sentry_simulation/resource/models/*/model.config`

### Active logic path

- 物理碰撞链：4 个球轮（(±0.22,±0.22), r=0.076，外缘 ±0.296）+ 底盘盒（底棱离地 0.08）
  + 2 个 mid360 碰撞盒（y 外缘 0.166，在 0.40 盒内）。
- 驱动：MecanumDrive2 wrench 插件直接推 base_link，轮子不承担驱动（装饰+接触）。

### Data flow / Risk notes

- 0.592 盒（20261029 改）底棱与轮子包络齐平 → 20cm 台沿（实测 z=0.203）先卡盒底棱
  → 底盘坐上棱、轮悬空 → wrench 上限（x±100N/y±200N）推不动 → 楔死（(6.29,2.95) 实证）。
- 北理原版 0.40 盒凹进轮包络 9.6cm → 台沿先撞轮子球 → 车被"挡住"而非"骑上去"，可退可重规划。
- 规划 footprint（16 边形, ±0.30/±0.32）> 物理 0.40 盒 → 规划恒比物理保守，回退不引入新碰撞风险。
- 0.40 盒 < 视觉网格（0.485×0.367）→ 视觉穿模可能存在，物理无碍。

### Recommended modification boundary

- 仅改 `<size>0.592 0.592 0.16</size>` → `0.40 0.40 0.16`，摩擦/接触参数不动。

## Modifier Changes

### Files changed

- `src/simulation/sentry_simulation/resource/models/sentry_omni/model.sdf`

### Key changes

- 底盘碰撞盒 `0.592×0.592×0.16` → `0.40×0.40×0.16`（恢复北理原版数值，z 范围不变 0.08~0.24），
  注释更新为当前设计理由。

### Behavior preserved

- 轮位/轮径/摩擦/wrench 插件/雷达碰撞/质量惯量全部不变；规划与控制参数不变。

### Behavior intentionally adjusted

- 物理碰撞包络回到轮球为最外层：20cm 台沿/台阶块先挡轮球（阻挡），不再卡盒底棱（楔死）。
- 物理包络 < 规划 footprint 0.6 → 仿真偏乐观（能挤过规划认为过不去的缝），对"不卡死"目标有利。

### 补录：v17 先验图（此前已部署未记录）

- `sentry_simulation/maps/rmuc_2025.pgm` 已替换为 v17 生成图（原图 git 内有备份，
  另有 /tmp/rmuc_2025_orig_backup.pgm）。
- 源：rmuc_2025_collision.stl（66809 三角片，无平地地板）；mesh→map 偏移 (+14.575,+7.5)；
  pgm 583×324 @0.05m，origin (0,0)，254=free/0=occ。
- 语义：可行走面（法线倾角≤25°）按格收集 z；多层洪泛自 spawn(z=0) 按 |Δz|≤0.06 连通
  （隧道格附加地面 0 层）；台面存在且任何层不可达且 min(z)≤0.6 → 障碍。
- 结果：占据 30.1%（旧 27.8%+2.3%）；40cm 台阶块 (5.77,2.05) 已封；
  spawn→B/C/公路段/用户目标连通（原始与 0.3m 膨胀均通）。
- 实证：B(6.06,4.89) SUCCEEDED；C(13.35,3.85) 正确上坡上公路后在 (6.29,2.95) 骑台沿搁浅
  （Gazebo 截图：左前轮悬空、RPY 平、cmd 拉满不动、LIO 正常）→ 引出本次碰撞盒回退。

## Auditor Review

### Checks performed

- [x] git diff 核实 model.sdf 仅 1 处改动（盒尺寸+注释）
- [x] DAE 网格顶点解析（min/max、底部顶点聚类）确认视觉/物理错位数据
- [x] mid360 碰撞盒（y 外缘 0.166）在 0.40 盒内，不引入新的最外层碰撞
- [x] 规划 footprint（±0.30/±0.32）> 物理 0.40，保守方向不变
- [x] 无需构建（sdf 为数据文件，install 软链接，重启仿真生效）
- [ ] 仿真回归：B、C（高台+公路段）、搁浅点复查 —— 待执行

### Issues found

- 视觉外壳大于物理盒，Gazebo 中可能出现视觉穿模（可接受）。

### Final result

PASS（待仿真回归确认）

---

# 追加（2026-10-30 03:16）：v17 地图 y 偏移 -0.45m 错误修复（v18）

## 问题

用户指出先验图内容错误（"你的这个图就错了"）。实证：v17 生成时使用的
mesh→map 偏移 `(+14.575, +7.5)` 中 **y 偏移错误**（正确值 ≈ 7.95，按 STL y 跨度
[-8.078, 8.078] 与 pgm 高度 16.2m 推算并对旧图做墙面匹配搜索确认：(14.55, 7.95)
评分 93.7% @10cm vs 错误偏移下 62%）。增量障碍层整体偏 -0.45m(y)/-0.025m(x)，
形成"双重墙"、走廊变窄、台沿位置错误（骑台搁浅、部分区域不可达的根因）。

## 修复

- v18 = 旧图（坐标系正确，不动）+ v17 新增层整体平移 (0, +0.45m)（9 格）。
- x 残差 -0.025m（半格）忽略。
- 已知边界：v17 分析时 y<0.578m 的 STL 几何被裁剪，底边 0.58m 内不会有新增标记
  （旧图底子覆盖该区域，影响可忽略）。

## 验证

- STL 墙面 vs v18：96.8% @10cm / 99.0% @20cm（v17 为 74.1%；旧图为 93.7%）。
- v18 新增格距 STL 几何：91.5% @10cm，中位 3.6cm。
- 连通性：spawn→A/B/C/用户目标(24.4,1.6)/搁浅点 原始与 0.3m 膨胀全通
  （v17 中 A 与 (24.4,1.6) 膨胀后不通，v18 已恢复）；台阶块前 (5.63,2.18) 膨胀后
  正确转为不可达。
- 活雷达（/cloud_registered 经锚定转 map）在 spawn 周边对两图均 5-10cm 级吻合。

## 文件

- `sentry_simulation/maps/rmuc_2025.pgm` 替换为 v18（v17 备份 /tmp/rmuc_2025_v17_backup.pgm，
  旧图备份 /tmp/rmuc_2025_old.pgm 与 git）。

## 仿真回归（v18 + 0.40 碰撞盒，2026-10-30 03:17-03:22）

- 锚定：GICP 3 窗口收敛 max_dxy=2.8mm，inlier 76%，正常挂起。
- B(6.06,4.89)：SUCCEEDED，5.3s，真值落点 (6.10,4.74)。
- C(13.35,3.85，30cm 高台路线)：SUCCEEDED，17.6s，真值 (13.30,3.95,z=0.303)
  —— 上一轮在 (6.29,2.95) 骑台搁浅的路段本次直接通过，未再楔死。
- A(22,10.6，窄通道)：SUCCEEDED，24.9s，真值 (21.78,10.70)
  —— v17 时 0.3m 膨胀不可达，v18 恢复可达并实走成功。

---

# 追加（2026-10-30 03:44）："上坡卡住"复现与定性——非轮子问题，系角部楔死

## 现象

用户目标 (7.466,5.586)：车在公路（z=0.203 抬高路面）上冻结 106.6s @ (5.55-5.67,3.18-3.22)，
期间优化器正常出轨迹（632 次）、无 validation 失败、无 MPC 超时，
Planner 持续报 "Large velocity error ~1.25m/s"（参考在运动、车不动）。

## 复现（A→(7.47,5.59)）关键证据

- 车真值冻结 (5.697,2.119,z=0.203) 时 /sentry/cmd_vel 持续 (1.095,0.277,ω=-0.29) **非零**
  → 控制链完好，物理楔死。
- 第二次楔死 (5.572,2.815)，cmd (1.15,-0.61) 非零直到 nav2 ABORTED。
- 两楔死点均在 40cm 台阶块带（STL: y 2.45-2.60, x 5.75-7.59, 顶 z=0.403）西端角 0.3m 内。
- 车 footprint 对角半径 0.387m > minco collision_dist=0.30 / safe_dist=0.34
  → 硬校验按 0.30m 圆形余量放行，角部可贴障 6-9cm；地图/锚定残差 ~5cm 后物理接触。
- 驱动插件 MecanumDrive2 为纯 P（x±100N/y±200N），无脱困逻辑 → 持续顶死。
- 锚定残差实测（活雷达 vs v18）：≤5cm，非主因。

## 结论

不是轮子/驱动问题。根因：凸角处规划硬余量（0.30m 圆）< 真实对角包络（0.387m），
加纯 P 驱动无脱困。0.64m 窄道约束使硬余量不能简单加到 0.39+（矛盾）。

## 修复（2026-10-30 03:52）：凸角楔死三件套（未回归）

1. `nav2_sim.yaml` rog_map `wall_height_delta_min: 0.20→0.17`
   —— 场地路沿/台阶带实测 H=0.203 压在 0.20 临界线致 ROG 时隐时现（凸角楔死根因）；
   轮顶高 0.152<0.17，不触及 0.08/0.10 的轮子误判区。
2. `nav2_sim.yaml` smac_2d `esdf_weight: 2.0→3.0` —— 种子路径推离凸角。
3. `rmuc_2025.pgm` 台阶块带（y2.45-2.60, x5.75-8.22）外扩 2 格（南/西全段+北侧 x<6.30，
   避开 x>6.33 坡道入口），+105 格。连通性（0.3m 膨胀）：spawn→A/B/C/(7.47,5.59)/
   公路上/坡道入口 全通 ✓

## 追加（2026-10-30 04:05）：凸角楔死根因定位——Mid-360 垂直 FOV 盲区

回归（三件套后）车仍沿台阶带南面磨行 67s。定位链：
1. 锚定/LIO 残差 ≤14cm（活云对 v18 95%@10cm），排除定位。
2. Dijkstra 全图：spawn→A 最短路 39.2m，被中央结构逼入南侧 y≈2.0 窄巷（地图真实几何）。
3. 规划车道中心 y=2.0（角部净空 6cm 可行），但车实际跑在 y=2.15-2.19（角部侵入立面 10cm）。
4. /rog_map/occupied 块带窗口 0 点：Mid-360 垂直 FOV [-7.3°, +52.3°]，
   车高 0.68m 处看 20cm 台阶带（顶 0.403）在 ~2.15m 内俯角超界 → **近距失明**，
   ROG decay 1.2s 清除后 MINCO 对低矮障碍全盲，轨迹切进先验图早已标出的台阶带。
修复：`rog_map.projection.prior_map.enable: false→true`，
yaml_path 指向 rmuc_2025.yaml（v18）——先验硬障碍注入 ROG ESDF，近距盲区也有约束。
（该特性代码 rog_map/prior_map.cpp 完整，y 翻转/阈值/TF 变换均验证无误。）

## 追加（2026-10-30 04:25）：prior_map 注入回退 + 台阶带南侧压 6 格

- prior_map.enable 实验（true）：近目标 B4(7.47,5.59) 正常，远目标 A(22,10.6) 的 FSM
  卡死在 GENERATE_TRAJ（4000 次重规划零优化调用，buildSeed 静默失败）→ 回退 false。
  根因未完全定位（疑与抬高公路/边沿在 ROG 的分类和先验叠加有关），留待后续。
- 凸角磨墙问题的替代处理：pgm 台阶带向南再压 6 格（南沿 y2.45→2.05，+312 格），
  迫使 SMAC 种子南移到 y≤1.85，抵消 MINCO 对盲区的拉直偏移（实测偏移 ~0.17m）。
- 连通性（0.3m 膨胀）：spawn→A/B/C/(7.47,5.59) 全通 ✓

## 最终回归（2026-10-30 04:35，南压 6 格版）

- A(22,10.6)：SUCCEEDED（z=0.303 高架段正常通行）
- (7.47,5.59)：SUCCEEDED，落点 (7.398,5.484)
- 全程除终点 settling 外无慢速段；距台阶带南面最近 0.61m（此前磨行时 0.28m）
- FSM 正常：689+ 次优化调用，无冻结、无 ABORTED

## 本轮全部生效改动汇总（src/simulation 子模块）

1. `maps/rmuc_2025.pgm` = v18（v17 偏移修正 + 台阶带外扩：南沿 y2.45→2.05、西端+2格、
   北侧 x<6.30 +2格）
2. `config/nav2_sim.yaml`：wall_height_delta_min 0.20→0.17；esdf_weight 2.0→3.0；
   prior_map 保持 false（注入实验已记录回退原因）
3. `resource/models/sentry_omni/model.sdf`：底盘碰撞盒回退北理原版 0.40×0.40

---

# 追加（2026-11-01）：safe_dist 0.34→0.45 恢复 BIT 原值 + TF base_link 旋转恒 identity 根因定位

## 问题

用户：仿真仍然会卡；RViz/地图里车没撞墙，Gazebo 里物理撞墙，怀疑包络问题。

## 实证

1. **TF base_link 旋转恒为单位阵**（Point-LIO `laserMapping.cpp:683-686` 硬编码 w=1）：
   nav2（robot_base_frame=base_link）盖 footprint、SMAC 碰撞检查、RViz 显示全部按 yaw=0。
   实测：Gazebo 真值 yaw=-0.27 rad 时 TF yaw=0.000。方车侧向伸出 0.296m、45° 角部
   0.387m；物理车一旦转，角部转出"地图所见包络"最多 ~9cm → 地图显示安全、物理撞墙。
2. **safe_dist 我曾从 BIT 原值 0.45 降到 0.34**（20261029 记录：0.45 在 0.64m 咽喉全程惩罚
   致轨迹锁死墙边）。但 0.34 < 角部 0.387，软约束放行的轨迹角部物理压墙最多 ~5cm
   （再叠锚定残差 ~5cm 更差）。BIT 0.45 ≈ 0.387 + 5cm 残差 + 裕量，是有依据的。
3. MINCO 碰撞模型为圆（collision_dist 0.30），角部 0.387 超出 8.7cm —— 圆形模型固有
   缺陷，只能靠 safe_dist 软裕量覆盖（硬校验提到 0.39+ 会堵死咽喉，不可行）。

## 修改

- `nav2_sim.yaml` minco_optimizer.safe_dist: 0.34→0.45（恢复 BIT 原值，补注释说明依据与
  咽喉权衡）。collision_dist 0.30 不变（咽喉硬校验 2cm 余量，回归曾通过）。
- 未执行构建（AGENTS.md 禁止未授权构建）。

## 待办（需用户授权编译）

- 根因修复：`laserMapping.cpp:683-686` base_link TF 旋转由 identity 改为真实 yaw
  （q 已在 662-663 行算好，仅未用于 rotation）。改动影响面已核查：MPC 用自身 odom
  （body 系）控制、不用 base_link TF 朝向；nav2 侧只会更正确。需重新编译 Point-LIO。

---

# 追加（2026-11-01 晚）："规划又没作用"= 容器段错误 + Point-LIO 漂移致验证死循环

## 现象

用户：刚开始规划正常，之后点目标无反应。

## 实证（log /tmp/bit_sim_20261101_193858.log）

1. **直接原因：component_container_mt 段错误（exit -11）**，20:00:41。
   触发链：laserMapping `[CRASH MONITOR] Large Time Gap (>0.5s). Respawning...`
   → GICP 收到 re-trigger → planner_server 心跳丢失 → 容器 SIGSEGV。
   Point-LIO/MINCO/MPC/ROG 全在同一容器，全灭；nav2 无自动拉起机制。
   崩溃后 /aft_mapped_to_init 停发、camera_init TF 冻结。
2. **崩溃前的慢性冻结（19:52-19:57）**：20Hz 重规划循环，优化正常返回（cost 恒定）
   但 validateTrajectory 交替报 `collision detected` 与 `severe dynamics violation`
   （|a|=2.41-2.44 vs 门限 2.4=1.2×amax）。冻结数分钟后可自行恢复（ROG decay）。
3. **Point-LIO 漂移 ~0.26m**：车静止时 Gazebo 真值 (22.173,10.266) vs
   TF base_link (22.262,10.024)（body 系换算后误差一致）。GICP 锚定启动后即挂起，
   漂移无人校正。后果：先验图（map 系）与 ROG 活图（camera_init 系）错位 0.26m，
   SMAC/MINCO 按先验图留 0.45m 余量，ROG 侧硬校验（collision_dist 0.30）时障碍已
   "逼近"到 0.19m → 硬校验恒拒 → 验证死循环（对应已知的"validation 死锁无 fallback"）。
   启动初期无漂移所以"刚开始正常"。
4. 附带发现：`Hot Start Rejected: Invalid time duration` 的 t_dur 随会话时间单调增长
   （140→662s），冻结期间 hot start 恒失效，每次都冷启动。
5. ROG 实测数据：车周 0.47m 起有 occupied 格（z=-0.28，地平面以下，疑为错位/分类假象），
   先验 pgm 同位置 1.25m 内无任何障碍 → 确为活图幻影。

## 结论

- 本轮"规划没作用"分两层：慢性=LIO 漂移致双图错位 → 验证死锁；急性=crash monitor
  respawn 路径段错误，整容器崩溃。
- 待办（均需编译授权）：(a) crash monitor respawn 段错误修复或仿真下关闭；
  (b) GICP 定期重锚定抑制漂移；(c) base_link TF 旋转根因修复（前述）。

---

# 追加（2026-11-01 深夜）：仿真专用三件套修复（真机需改回，见末尾清单）

## 背景

仿真长会话暴露三个问题（详见上一条追加）：容器段错误团灭、Point-LIO 漂移 0.26m
致验证死锁、base_link TF 旋转恒单位阵致包络错位。用户授权修改并要求"上真机改回来"。

## 修改（全部为参数化设计，真机默认值=北理原行为，零影响）

1. **`Point-LIO/src/parameters.{h,cpp}`**：新增两个全局参数
   - `crash_monitor_enabled`（默认 true）
   - `base_link_tf_real_yaw`（默认 false）
2. **`Point-LIO/src/laserMapping.cpp`**：
   - 崩溃监视器（时间乱序/大间隔 → exit(EXIT_FAILURE)）整体包在
     `if (crash_monitor_enabled)` 内。原设计依赖真机独立节点 + launch respawn；
     仿真组件容器内 exit() 在多线程析构时 SIGSEGV（实测 exit code -11），
     Point-LIO/MINCO/MPC/ROG 同容器团灭且无 respawn。
   - camera_init→base_link TF：base_link_tf_real_yaw=true 时旋转用真实 yaw
     （q 原本就算好了），false 时保持北理原行为（恒单位阵）。
     影响面已核查：MPC 用自身 odom(body 系)不用 base_link TF 朝向；nav2 侧
     （footprint 盖章/SMAC 校验/RViz）只会更正确。
3. **`sentry_simulation/config/point_lio_sim.yaml`（仅仿真）**：
   `crash_monitor_enabled: false`、`base_link_tf_real_yaw: true`
4. **`sentry_simulation/config/gicp_sim.yaml`（仅仿真）**：
   `enable_continuous_relocalization: true`（5Hz 低频校正，跳变门 0.1m/0.1rad
   逐次吸收漂移，连丢 3 次自动回 UNINITIALIZED 全量重锚定）
5. **`sentry_simulation/test/test_simulation_contract.py`**：合同断言同步为 true。

## ⚠️ 上真机改回清单（部署真机前必查）

| 文件 | 真机应为 | 仿真当前值 |
|---|---|---|
| `sentry_simulation/config/point_lio_sim.yaml` | 仅仿真用，真机不读此文件 | crash_monitor_enabled: false, base_link_tf_real_yaw: true |
| `sentry_simulation/config/gicp_sim.yaml` | 仅仿真用，真机不读此文件 | enable_continuous_relocalization: true |
| `icp_relocalization/config/gicp_relocalization.yaml` | enable_continuous_relocalization: false | 未动 ✓ |
| `Point-LIO` C++ 默认值 | crash_monitor_enabled=true, base_link_tf_real_yaw=false | 未动 ✓（真机 yaml 不写这两个参数即原行为） |

结论：真机只要不部署 sim 的两个 yaml，行为与北理原版完全一致；C++ 改动全部以
"默认值=原行为"方式参数化，无逻辑分叉风险。

## 验证

- `colcon build --packages-select point_lio`（用户授权）：通过，47.5s。
- 重启仿真（log /tmp/bit_sim_20261101_204750.log）：
  - GICP 锚定正常（max_dxy=0.056m），之后无 "Suspending GICP"，
    `/cloud_registered_full` 订阅保持 → 连续重定位生效。
  - base_link TF 旋转实测 -0.198 rad（真值 -0.158），不再恒 0 → 朝向修复生效。
  - 全程 0 次 CRASH MONITOR、0 次 TF jump back。
  - 用户手动驾驶：目标 SUCCEEDED，23 次瞬时 validation failed 均自动恢复（正常重规划）。
- 漂移抑制效果（长会话对照）待后续观察。

---

# 追加（2026-11-02）：锚定系统性偏差 0.23m 定位与 pcd_to_map 重标定

## 现象

车在抬高公路台阶带西立面（x=5.75）楔死：地图显示 ~0.39m 余量，物理轮子（伸出 0.296m）
已顶墙。cmd_vel 非零车不动（820 次 Large velocity error），规划未死锁（仅 53 次瞬时校验失败）。

## 实证链

1. TF map→base_link 与 Gazebo 真值在三个位置一致偏差 ~(-0.14, +0.24)m（刚性平移+小旋转）。
2. 锚定 map→camera_init 实测 (4.24,7.334,0.014)（9 次重锚定均收敛于此，重复性 ±3cm），
   出生点真值推算理想值 (4.242,7.100,0.040) → 锚定恒定偏差 (+0.23y, -0.026rad)。
3. 活点云（camera_init→TF→map）与 STL mesh（link pose 14.5,8.0，真世界）平移拟合：
   零偏移命中率 53%，平移 (-0.05,-0.30) 后 100% → TF 链整体偏差实锤。
4. v18 pgm 与 mesh 平移拟合：零偏移即最优 → pgm 与世界对齐无误，问题在锚定侧。
5. 根因：GICP 对齐的 rmuc_model.pcd 未被 v17/v18 偏移修正波及（记录中"pcd 未动"），
   BIT 原 pcd_to_map 标定 (-0.185,0.387,-0.0227) 吸收的偏移方向不对/不足。
   旁证：rmuc_2026 的 pcd_to_map 为恒等 [0,0,0]（其 PCD 与地图同系）。
6. GICP 连续重定位无法消除该偏差——它忠实对齐到同一张有偏差的 PCD。

## 修改（yaml，仿真专用）

- `sentry_simulation/config/worlds.yaml` rmuc_2025.pcd_to_map:
  [-0.18495, 0.38684, -0.022672] → [-0.00085, 0.04035, 0.00333]
  （由 S_new = A_true ∘ A_meas⁻¹ ∘ S_old 计算，两种组合路径交叉验证一致）
- launch 的 GICP initial_pose 由同一 pcd_to_map 推导，自动一致。

## 验证

- 锚定 map→camera_init = (4.260,7.097,0.040rad) vs 理想 (4.242,7.100,0.040) → 残差 1.8cm/0rad
  （原偏差 23cm/-0.026rad）。
- 出生点 TF vs 真值：1.8cm（原 23cm）。
- 回归：C(13.35,3.85) SUCCEEDED 22s（过台阶带无楔死，落点 0.23m）；
  A(22,10.6) SUCCEEDED 26s（穿咽喉无锁死）。
- 远端 TF vs 真值：位置残差 7mm、yaw 残差 0.018rad（21m 杠杆臂；原 yaw 偏差在此会放大到 ~0.55m）。
- 0 次 jump back、0 次 CRASH MONITOR。

---

# 追加（2026-11-02 凌晨）：动力学门死锁 —— max_velocity 2.5→2.0

## 现象

锚定重标定后碰撞类死锁消失，但目标 (7.61,5.72)（A 点返程）触发纯动力学死锁：
validateTrajectory 连续报 `severe dynamics violation`（|a|=2.41~2.68，门限 1.2×amax=2.4），
20Hz 重规划全拒，车原地冻结。safe_dist 0.45 下 pos 惩罚(weight 50000)压制 acc/vel 惩罚，
L-BFGS 残差系统性超 1.2 门。

## 处置

- 执行 20261029 记录的预案（"回归若再触发则降 2.0"）：动态 `ros2 param set
  /planner_server MincoPlanner.minco_optimizer.max_velocity 2.0` → 死锁立即解除，车恢复行驶。
- `nav2_sim.yaml` max_velocity 2.5→2.0 固化（含注释更新）。
- MPC use_acc_constraints ±2.0/axis 与 amax 2.0 的一致性不变。

## 备注

- 动态参数改动只对当前进程生效；yaml 已改，重启后即为 2.0。
- 遗留：`Hot Start Rejected: Invalid time duration`（t_dur 随会话单调增长）仍未修，
  冻结期间 hot start 恒失效（只影响恢复效率，不阻断）。

---

# 追加（2026-11-02）：启用 BackUp 自动脱困恢复

## 背景

用户问"卡了之后有没有自动重启机制"。盘点现有机制：
- BT 恢复分支结构在（RecoveryFallback/RoundRobin），但 BackUp/Spin 均被注释 → 空转
- behavior_server 只挂 wait 插件 → 卡死后无自动脱困，直接 ABORTED 等用户重发
- MINCO 仅有 Large velocity error→COLD_START 降级（防轨迹幻觉，不管物理楔死）
- crash monitor 管 LIO 时序（仿真已关）；GICP 连续重定位管漂移；均不管"卡住"
- 真机比赛栈由 bt_manager 恢复逻辑兜底，仿真 nav2 栈未接入

## 修改（仿真专用，xml+yaml，免编译）

- `behavior_tree/navigate_to_pose_w_replanning_and_recovery.xml`：启用 RoundRobin 内
  BackUp（backup_dist=0.3, backup_speed=0.05，沿用 BIT 注释里的值）；Spin 保持注释。
- `nav2_sim.yaml` behavior_server：behavior_plugins 增加 backup(nav2_behaviors/BackUp)。

## 验证

- behavior_server 日志：backup 插件创建成功；锚定正常；B(6.06,4.89) SUCCEEDED（BT 解析正常）。
- 真实楔死场景的自动脱困效果待用户测试中观察。

## 真机影响

无：BT xml 与 nav2_sim.yaml 均为仿真子模块文件，真机栈不使用。

---

# 追加（2026-11-15）：发现记录 —— getSparseWaypoints 视线修复的左半段未验证缺口

## 类型

纯代码审计发现，无文件修改。属 MINCO planner 已知结构性弱点，与"贴墙/穿墙"问题族同源。

## 缺口描述

`minco_utils.cpp` getSparseWaypoints 第 4 步视线安全修复（:429-469）：
`is_line_free` 只以 `(current_safe, target)` 为入参。插入角点 C（findCornerIndex，
(A,B) 内垂距最大点）后，循环重新检查的是**剩余段 C→B**；
**前半段 A→C 从未被验证即被接纳进稀疏序列**。

即：循环保证"拆分会收敛到自由路径"（退化极限为原始相邻点，即 A* 路径自身，
必然 free；且有 32 次 guard 与 next-raw-point 兜底），但**不保证每一次左半段
A→C 自由**。

## 影响边界

- 单障碍凸绕行：C 为绕行顶点，A→C 通常与折线同侧，假设成立。
- 多障碍 S 弯/往复绕行：A→C 可能穿障，代码不会发现，错误段直接进入
  PTAllocation 初值与 MINCO waypoint 吸引项。
- 兜底链：ESDF 软罚（优化内纠正）→ validateTrajectory 硬校验（0.05s 采样，
  碰撞即整条拒、记重规划失败）。无走廊硬约束，该缺口不会被几何层面根除。

## 处置

暂不修改（比赛验证逻辑，最小改动原则）。若后续要修，方向：插入角点后对
(old_safe, corner) 同样执行 is_line_free，不自由则继续向左子窗口递归拆分
（即标准 Douglas-Peucker 双侧校验），改动仅限 getSparseWaypoints 内部。

---

# 追加（2026-11-15）：validateTrajectory 增加先验图(costmap)一票否决 prior_map_veto

## User Intent

pgm 先验图中小台阶为黑色障碍，但 ROG 地形分类（H≤0.15 PASSABLE）使其在 ESDF 中为自由，
MINCO 段间鼓包可合法穿越（RViz 可见"轨迹穿黑块"）。用户要求"规划严格不穿过黑色"，
选择路线 2：最终校验加 pgm 否决（不改任何感知阈值）。

## Scope / 修改文件

- `src/navigation/minco_planner/include/minco_core/minco_planner.hpp`：新增成员
  `bool prior_map_veto_{false};`
- `src/navigation/minco_planner/src/minco_core/minco_planner.cpp`：
  - 参数声明 `minco_optimizer.prior_map_veto`（默认 **false = 北理原行为**，真机不部署
    仿真 yaml 则零影响）；
  - `validateTrajectory` 新增 2.5 节：PRIORMAP 模式下按 min(0.05s, resolution/vmax) 步长
    采样轨迹位置 + 显式补查终点，经 `mode_context_->sparsifyQuery()`（Nav2 costmap）查
    `isFree`（cost<253 且非 NO_INFORMATION；出界同样否决），命中即拒，拒因
    `"PRIOR_MAP_COLLISION"`（进 perf CSV 与候选轨迹诊断）。
- `src/simulation/sentry_simulation/config/nav2_sim.yaml`：`minco_optimizer.prior_map_veto: true`（仿真启用）。

## 行为保持 / 有意改变

- 保持：默认关闭；EXPLORATION 模式不生效；ESDF 碰撞校验、动力学校验、终点校验原序不变；
  否决阈值复用前端 isFree 语义（与 SMAC/稀疏化一致），未引入新阈值参数。
- 改变：仿真中发布的轨迹不再可能穿越 pgm lethal/膨胀格。代价：pgm 获得否决权后，
  pgm 画错/锚定残差大的区域可能引发持续拒（死锁风险前移，靠 pgm 维护质量兜底）。

## 检查

- [x] grep：符号声明/读取/使用/yaml 四处一致（prior_map_veto、PRIOR_MAP_COLLISION）。
- [x] YAML 解析 OK，运行时读取确认 `prior_map_veto = True`。
- [x] test_simulation_contract.py 只断言 safe_dist，无需同步。
- [ ] **未执行构建：AGENTS.md 禁止在未获用户明确许可前运行构建命令。**

## 遗留

- 编译验证与仿真回归（A/B/C 点 + 台阶带区域观察 PRIOR_MAP_COLLISION 拒因出现频率）
  待用户授权构建后进行。

---

# 追加（2026-11-15 二版）：prior_map_veto 语义修订 isFree→lethal-only + 首轮回归发现

## 语义修订

首版否决用 costmap `isFree`（cost<253 且非未知），回归 C 时 8747 次连续拒绝死锁：
拒点全部落在墙体膨胀环（≥253 但非本体），MINCO 过弯鼓包属 ROG ESDF 已验证的
物理安全行为，被膨胀环级否决误杀。修订为**只否决 lethal 本体（cost==254）**：
- 膨胀环仍归 ROG ESDF/collision_dist 管（恢复原职责分工）；
- 未知(NO_INFORMATION)/出界不再否决（避免新型死锁）；
- 与用户"严格不穿过黑色"诉求对齐：pgm 黑格本体不可穿。

## 首轮回归结果（lethal 语义）

- 编译通过；B(6.06,4.89) SUCCEEDED（0 误伤）；
- C 被用户 RViz 点击抢占（preemption），非规划失败，可达性未验证；
- veto 拒点全部命中 y=3.80 手绘禁行墙东北角（真阳性，无免费区误伤）。

## 已确认缺陷：veto 陷阱（逃不出的手绘区）

车物理驶入东南角大片手绘禁行块（高台/公路 z>5cm 一律禁行的 v18 语义，车物理
爬坡可入）后，任何逃离轨迹前段必穿 lethal → 每轮否决同点 (26.56,1.59) → 永久冻结
（优化器对 veto 盲，重复提交同一解）。本质：veto 是事后门，不在优化代价里。
缓解方向（未实施）：a) 连续 veto 拒同点时升级全局 reroute/恢复而非原地重提；
b) pgm 距离场作为代价接入 MINCO 优化（治本）；
c) 手绘禁行区改灰（高代价非 lethal）让 veto 只管真实墙体。
当前操作约定：veto 开启期间，避免把车手动开进/目标点进手绘禁行区。

---

# 追加（2026-11-15 三版）：prior_map_veto 起步豁免 + 完整回归通过

## 陷阱复发与根因

A 点回归中车停在 (17.88,2.88)（骑路缘、roll 10°），veto 每轮拒同点 (17.86,2.53)——
正南 0.35m 的手绘薄黑带东端角。去 A 的 SMAC 路由南下 y≈2.0 窄巷，候选轨迹起步段
必贴黑带角，样条切角擦入 1~2 格 lethal → 同点无限拒（TF 与真值仅差 5cm，非定位问题）。
确认 veto 固有陷阱：**车已贴黑格边时，逃生轨迹起步段也会被 veto**。

## 修订（minco_planner.cpp，第三版）

veto 采样跳过距轨迹起点 `safe_dist`(0.45m) 半径内的点（含终点检查同样豁免）：
车当前所在区域是既成事实，veto 只管前方。默认参数不变（默认关闭）。

## 完整回归（第三版，干净无干扰）

- B(6.06,4.89) SUCCEEDED；C(13.35,3.85) SUCCEEDED 21s 落点 0.26m；
- A(22,10.6) SUCCEEDED 30s 落点 0.23m——原陷阱段 (17.9,2.85) 顺利通过，全程无冻结。
- veto 共 83 次，全部命中 y=3.80 手绘墙角（真阳性），单次拒绝后优化器即给出合规解，
  未再出现同点连拒死锁。

## 遗留

- veto 仍是事后门：治本方向是 pgm 距离场接入 MINCO 优化代价（未实施）。
- 起步豁免 0.45m 内不再防穿黑：贴墙起步目标正后方有薄黑带时理论上可穿，
  物理上由 ROG ESDF 兜底。
- 豁免半径复用 safe_dist 未新增参数（最小改动）。

---

# 追加（2026-11-15）：物理楔死检测 wedge_detect → 自动 escape 脱困

## User Intent

车骑路缘脊线高中心托底（cmd 1.18m/s、零位移），但 planner 正常出解、controller 正常接收、
goal 活跃 → BackUp/RECOVERING 均无失败信号可触发，永久卡死。用户选方案 A：
在 planner FSM 增加物理楔死检测，触发既有 escape 脱困链路，并记录修改。

## 根因（审计结论）

"卡住检测"缺口：MINCO 每轮都算出 Large velocity error（仅用于热启动降级），
该信号不上报；Nav2 层无失败 → BT 恢复不触发。车不是没法脱困，是没有节点发现它需要脱困。

## Scope / 修改文件

- `recovery_behaivor.hpp/.cpp`：
  - Config 新增 4 参数（`wedge_detect_enable` 默认 **false=北理原行为**、
    `wedge_timeout_sec` 2.0、`wedge_min_cmd_speed` 0.5、`wedge_max_actual_speed` 0.1）；
  - 新增 `handleWedgeFailure()`：与 handleReplanFailure 共用 calculateEscapeVelocity
    （含平坦梯度 36 向环形搜索），但**不复用连续失败计数**（重规划成功会清零计数，
    物理楔死恰恰发生在重规划持续成功时），保留 cooldown/recovery_active 语义；
  - 新增 `getConfig()` 访问器。
- `minco_planner.hpp/.cpp`：新增 `getTrajExpectedSpeed()`（读 last_traj_ 当前时刻期望速度，
  t_dur 越界返回 0）；声明 recovery_server.wedge_* 4 参数。
- `minco_fsm.hpp/.cpp`：
  - FOLLOW_TRAJ 每 tick 检测：期望速度 >0.5 且实测 <0.1 持续 2s → handleWedgeFailure
    → DO_ESCAPE 进 RECOVERING（逃逸速度沿 ESDF 最大梯度/环形搜索方向，0.5m/s）；
  - RECOVERING 成功条件补最小执行时间 1s（修复：PASSABLE 地形上楔死时 ESDF 已很大，
    原条件会瞬间"成功"导致逃逸指令从未下发）；
  - changeState 进 RECOVERING 时记录 recovering_entry_time_。
- `nav2_sim.yaml`：recovery_server.wedge_detect_enable: true（仿真启用，真机不部署本 yaml）。

## 行为保持 / 有意改变

- 保持：默认关闭；原有 replan-failure 恢复链路（fail_threshold/cooldown/escape）不变；
  EMER_STOP 禁用约定不变（WEDGE_RECOVERY_FAIL → GENERATE_TRAJ）。
- 改变：仿真中物理楔死 2s 后自动进入 1s+ 的 escape 脱困（覆盖 MPC 的伪轨迹指令），
  成功（ESDF>0.40）或超时（recovery_window_sec 3s）后回 GENERATE_TRAJ 重新规划。

## 检查

- [x] grep：7 处新符号声明/使用一致；YAML 解析 OK 读回 4 参数。
- [x] 编译通过（colcon build --packages-select minco_planner，用户已授权）。
- [ ] 仿真回归（B/C/A 无误触发）与真实楔死场景 escape 效果待验证。

## 遗留

- escape 方向取 ESDF 最大净空方向，不保证是"下路缘"方向；极端地形可能多次
  wedge→escape 循环（cooldown 1s 限制频率）。
- RECOVERING 成功判据仍是 ESDF 距离，不直接验证车速恢复。

---

# 追加（2026-11-15）：pgm 回退对照实验（原版 vs v18）

## 背景

路缘脊线楔死复发，用户要求回退 pgm 到"我们修改前的版本"做对照。

## 关键事实（git 考古）

- `src/simulation` 是 git 子模块（nav-simulation.git），pgm 被其追踪；
  原版 = 子模块 HEAD（93805454），经 `git show HEAD:...` 只读提取（未用 git restore）。
- **我们的 v18 改动达 65938 格（35%）**：把大片 UNKNOWN(255) 区域（公路路面/路肩/走廊）
  涂成 FREE(254)。原版中这些区域是 UNKNOWN，在 allow_unknown=false 与 isFree 语义下
  对搜索/连线均不可通行——即原版天然禁止规划压路缘。
- 手绘黑区（台阶带/y3.80 墙/SE 块/薄黑带）两版一致，非我们所画（来自上游）。
- 楔死点 (18.0,2.92)：原版=255(UNKNOWN) v18=254(FREE)——正是我们放开的路肩。

## 操作

- v18 备份：/home/gwood/rmuc_2025_v18_backup.pgm（df30f2aa）
- 现网恢复原版（93805454），其余全部配置/代码保持当前版（veto lethal 语义、
  wedge_detect 开启），隔离 pgm 单变量。重启生效。

## 预期

- 原版下公路/路肩对搜索不可达，若车不再压路缘 → 证实 v18 放开路肩是楔死入口之一；
- 注意：原版下依赖 UNKNOWN 区的路线（A/C/窄巷）可能变得不可达，属预期语义差异。

---

# 追加（2026-11-15 二版）：wedge 检测器挂点修复 FOLLOW_TRAJ→callMainFsmOnce

## 问题

首版检测器零触发。现场证据：期望速度 1.196>0.5、实测 0.003<0.1 持续满足，
但无任何 escape。根因：**bt_navigator 每次 BT 重规划都 consumePendingGoal →
changeState("NewGoal", GENERATE_TRAJ)，FSM 几乎每个 tick 都在 GENERATE_TRAJ**
（日志：PlanGlobalPath "global search input" 以 ~5Hz 出现），而检测器放在
FOLLOW_TRAJ 分支里，几乎永远执行不到。另注：changeState 的日志输出本就被注释，
状态迁移在日志中不可见，排查只能靠话题/位姿侧写。

## 修改

`minco_fsm.cpp`：检测逻辑从 FOLLOW_TRAJ 移至 `callMainFsmOnce` 公共前导
（has_goal_ && has_odom && state∈{FOLLOW_TRAJ, GENERATE_TRAJ} 时执行，
RECOVERING 中自然跳过），逻辑与阈值不变。

## 检查

- [x] 编译通过。
- [ ] 现场验证：楔死场景应 2s 后进 RECOVERING（/opt_path 出现 0.5s、0.5m/s 逃逸伪轨迹）。

---

# 追加（2026-11-15）：朝向感知包络校验 trajectory_validation.envelope_aware

## User Intent

用户指认卡死根因是"包络与障碍重合"：MINCO 校验用质心圆（collision_dist 0.30），
物理角部伸出 0.387m，0.60~0.77m 宽的缝"图上合法、物理卡死"。collision_dist 不能
全局提高（0.64m 咽喉净半径 0.32 会判死），故选方向 1：朝向感知包络校验。

## 修改

- `trajectory_safety_checker.hpp/.cpp`：
  - 16 边形轮包络表（与 costmap footprint 一致，角 0.387/侧 0.32/前 0.30）+
    射线-多边形求交 `envelopeRadius(phi)`；
  - `checkPointOriented`：按 ESDF 梯度取障碍方向，换算底盘系夹角查包络半径，
    与 safe_dist_ 取 max（门不弱于原圆形检查）；梯度退化时保守取最大半径 0.3875；
  - `checkTrajectory(traj, start_yaw)`：逐采样点维护 yaw（|v|>0.3 取速度方向，
    低速保持上一 yaw；omni 原地旋转域由控制器负责，首段由 odom yaw 约束）；
  - configure 增加 `envelope_aware` 开关（默认 false=北理原行为）。
- `minco_planner.hpp/.cpp`：参数 `trajectory_validation.envelope_aware`（默认 false），
  开启时 checkCollision 两个入口均传入 getCurrentYawFromOdom()。
- `nav2_sim.yaml`：`trajectory_validation.envelope_aware: true`（仿真启用）。

## 回归（原版 pgm 背景下）

- B(6.06,4.89) SUCCEEDED 5s；C(13.35,3.85) SUCCEEDED 46s（校验更严，重规划略增）；
- **A(22,10.6) SUCCEEDED 29s 落点 0.18m——0.64m 咽喉顺向通过未被误杀**；
- 全程 ESDF 硬拒 8 次（合理摩擦）、veto 真阳性不阻断、wedge 0 误触发。

## 遗留

- yaw 用速度方向近似：omni 低速原地旋转时段以最后 yaw 保持，理论上旋转中擦障
  检测存在盲区（由 monitoring 周期检查兜底）。
- 优化期代价仍是圆形软罚：朝向感知只在校验端，窄缝场景重规划次数会增加
  （C 46s 即此代价）；若要优化期也感知，需把方向相关权重接入 minco_optimizer
  （更动比赛代码，未做）。
- 包络表与 costmap footprint 为两处手工同步，改底盘需同时改。

---

# 追加（2026-11-15）：事件记录 —— 定位 x 向 18m 跳变（非渐变漂移）

## 现象

包络版回归 A 落点后不久用户报"彻底飘了"。取证：真值 (16.01,2.17,yaw 0.576)，
TF (-2.02,2.23,yaw 0.569)——**y、yaw 正常，x 错 18m 且已出图**。日志含 102 次
GICP Reject in CONVERGING。

## 研判

不是 Point-LIO 渐变漂移（yaw/y 不可能保持毫米级而 x 漂 18m）。形态符合
**GICP 重定位错锁**：场地 x 向结构有周期性，scan-to-PCD 对齐命中了 x 偏移 ~18m
的错误周期解，3 窗口一致性校验（只查窗间一致、不查与先验的距离）误确认后锚点跳变。
与之前"拒绝风暴→偶发确认→大跳变"的设计缺陷同源（见前文 GICP 条目），
此为首次抓到跳变后的现场。已重启恢复。未修（待用户决定是否动 GICP 确认逻辑）。

---

# 追加（2026-11-15 三版）：getTrajExpectedSpeed 冷启动盲区修复

## 问题

挂点修复后检测器仍零触发。现场：期望 1.21>0.5（determinePlanningState 同周期
打印 Large velocity error 1.21），但检测条件不满足。根因：`getTrajExpectedSpeed()`
取**新轨迹 t_dur≈0 处**的速度——楔死后每轮都是冷启动重规划，新轨迹初速≈0
（start_state 继承实测零速），1s 后才爬到 1.2m/s。瞬时取值恰好把楔死场景本身判为
"无运动需求"，检测器自我屏蔽。

## 修改

`minco_planner.cpp`：getTrajExpectedSpeed 改为未来 1s 时域内 10 采样最大期望速度。
语义："轨迹是否在近期要求显著运动"，与楔死定义对齐。

## 检查

- [x] 编译通过。
- [ ] 现场验证：楔死 2s 后进 RECOVERING。

---

# 追加（2026-11-15）：prior_map_veto 实验关闭（死循环定性）

## 结论

用户判定 veto 为当前最大问题并指出现象："veto 拒绝后也不给指令，感觉是一个死循环"。
现场数据证实：71 次校验拒绝中 57 次为 veto，全部命中台阶带西端角，
优化器对事后否决无感知、同解重提、车磨进角里物理顶住。

## 定性

veto 把"ROG 盲区里 pgm 刷黑的区域"封死——台阶立面恰好在 Mid-360 垂直视场盲区
（1.2m 外 0 点），旧系统（唯一闸门=ESDF 圆 0.30）在角上不设防、车擦/爬能磨过去；
veto 用 pgm 补上盲区后该角被判死。这是"事后拒绝"结构性缺陷的最终形态：
不给优化器代价/替代方向的硬门，在优化器无法绕开的区域必然死循环。

## 操作

`nav2_sim.yaml`: prior_map_veto true→false（代码与参数保留，默认本就 false）。
envelope_aware（朝向包络校验）与 wedge_detect 保持开启。pgm 维持原版。
veto 的完整实验记录（三版语义迭代+陷阱+起步豁免）保留在本文件备查；
如未来重启该方向，正路是"pgm 距离场接入 MINCO 优化代价"（事前感知）而非事后门。

---

# 追加（2026-11-15 四版）：recovery_active_ 粘滞修复（检测器被静默锁死）

## 问题

horizon 修复后检测器仍零触发。现场三值：参数 True、实测 |v|<0.1、期望 1.02>0.5，
全部满足但无 escape。研判根因：`handleReplanFailure` 在逃逸速度计算失败时返回
ENTER_EMER_STOP，但 EMER_STOP 状态被禁用（回退 GENERATE_TRAJ），
**onReplanFailure 已置位的 recovery_active_ 从此无人清除** →
`handleWedgeFailure` 的 active 检查返回 NONE → 检测器被永久静默。

## 修改（recovery_behaivor.cpp / minco_fsm.cpp）

1. `handleReplanFailure` ENTER_EMER_STOP 路径补 `finishRecovery(false, now_s)`
   （与 EMER_STOP 禁用现实对齐，消除粘滞标志，属既有 bug 修复）；
2. `handleWedgeFailure` 去掉 recovery_active_ 检查（FSM 状态门已防重入，
   粘滞标志不得静默检测器）；
3. wedge 触发时打印期望值/实测值（changeState 日志本被注释，补可观测性）。

## 检查

- [x] 编译通过。
- [ ] 现场验证：路缘楔死 2s 后应见 "Wedge detected" 并进入 RECOVERING。

---

# 追加（2026-11-15 五版）：wedge 实测速度 EMA 抗振（计时器被振动清零）

## 问题

recovery_active 修复后检测器仍零触发。取证：楔死中 odom 2D 速度以每秒数次的频率
冲 0.18~0.23 m/s（麦轮 1.2m/s 打滑引起的底盘抖动）——瞬时阈值 0.1 下每次尖峰都把
wedge_start_time_ 清零，2s 计时永远攒不满。

## 修改

`minco_fsm`：实测速度改为 EMA 低通（α=0.05 @20Hz，τ≈1s）后再判阈。
抖动尖峰被平滑到 ~0.03-0.05，真实起步 ~1s 内超过 0.1 不误判。
检测总时延变为 EMA 衰减(~2.5s)+计时(2s)≈4.5s，可接受。

## 检查

- [x] 编译通过。[ ] 现场验证。

---

# 追加（2026-11-15 六版）： configure() 选择性拷贝导致 wedge 参数从未生效（真根因）

## 根因（插桩实证）

加 2s 节流插桩后日志显示 `enable=0`：yaml/参数服务器值为 True，但进程内
`RecoverServer::config_.wedge_detect_enable` 恒 false。
**`RecoverServer::configure()` 是逐字段选择性拷贝（仅原有 4 字段），
新增 wedge 4 字段从未被拷贝**，C++ 默认值 false 永远生效——
检测器从首版起就从未真正开启，前五次修复（挂点/horizon/recovery_active/EMA）
修的都是真实但次级的 bug。

## 修改

`recovery_behaivor.cpp` configure() 补 wedge 4 字段拷贝（带合法性回退）。
插桩（WEDGE-DBG/WEDGE-DBG2，0.5Hz）暂时保留用于现场验证，escape 验证通过后移除。

## 检查

- [x] 编译通过；[x] 插桩确认 enable=1 生效。
- [ ] escape 现场验证（楔死 → Wedge detected → RECOVERING）。

---

# 追加（2026-11-15 七版）：wedge 逃逸方向改为"沿来向退出"（ESDF 梯度在盲区反向）

## 现场证据

检测器（configure 修复后）正常触发：expected≈1.65/actual≈0.005 → escape 0.5m/s×3s
循环运转，但车位置漂移 <1mm。/opt_path 逃逸速度向量 = (+0.499,-0.03) 正东，
**台阶带恰在车东侧——逃逸指令把车往楔死它的墙上怼**。
机理：台阶立面在 Mid-360 垂直视场盲区，ROG 无占据、ESDF 全自由且梯度指向
"更开阔"的墙内方向——ESDF 梯度逃逸在盲区里方向不可信。

## 修改

- `minco_planner`：getTrajExpectedSpeed 重构为 getTrajExpectedVelocity
  （返回 1s 时域内最大速度采样点的速度向量，Speed 为其模）；
- `minco_fsm`：wedge 触发时逃逸方向 = -(轨迹需求速度方向)×escape_speed，
  向量退化（<0.2）时回退 -(odom 朝向)。handleWedgeFailure 的 cooldown/记账保留，
  仅覆盖方向。

## 检查

- [x] 编译通过。[ ] 现场验证：楔死后逃逸应把车**退出**角落而非顶入。

---

# 追加（2026-11-15 终版）：wedge 检测-逃逸全链路验证成功 + 插桩移除

## 验证（用户现场确认）

楔死 → `Wedge detected: expected=1.58, actual=0.062` → 反向逃逸退出 →
重规划 → **bt_navigator Goal succeeded**（落点 (15.96,1.15)，目标 (15.63,1.17)）。
七版迭代全部闭环：

| 版 | 修复 | 类型 |
|---|---|---|
| 1 | 检测器+逃逸管线（FOLLOW_TRAJ） | 功能 |
| 2 | 挂点移至 callMainFsmOnce 公共前导（FSM 常驻 GENERATE_TRAJ） | 架构 |
| 3 | 期望速度 horizon 化（冷启动初速≈0 盲区） | 信号 |
| 4 | recovery_active_ 粘滞（ENTER_EMER 路径无 finalize） | 既有 bug |
| 5 | 实测速度 EMA 抗振（打滑抖动 0.2m/s 清零计时器） | 信号 |
| 6 | configure() 选择性拷贝丢 wedge 4 字段（**从未开机**） | 配置 |
| 7 | 逃逸方向 = 沿来向退出（ESDF 梯度在台阶盲区指向墙内） | 策略 |

## 清理

WEDGE-DBG/WEDGE-DBG2 临时插桩已移除并重新编译（[x] 编译通过）。

## 遗留

- "卡-退-卡"循环（脱困后规划又把车引回同一角）未做防重入策略；
  若复现需评估 escape 成功后加代价/禁向。
- 检测总时延 ~4.5s（EMA 衰减 2.5s + 计时 2s）。

---

# 追加（2026-11-15）：wedge_detect 暂时关闭（用户决定）+ 卡点形态修正

## 用户决定与推理

"暂时关掉这个。它假如朝后退能解决这个问题就说明极大概率不是脊线的问题，
大概率就是轮子卡了。"——推理成立：**反向逃逸能退出 ⟹ 轮仍有附着 ⟹
不是托底失载的脊线高中心**（真高中心轮载卸空，倒车同样推不动）。
卡点形态修正为：**轮子/车头卡进立面或缝**（顶台阶立面/路缘角，
前进被挡、倒车可拔），修复主方向转向"规划为何把车头开进立面/缝"。

## 操作

`nav2_sim.yaml`: wedge_detect_enable true→false。检测器代码、逃逸管线、
七版修复（含 configure 丢字段、反向逃逸）全部保留，仅关闭开关。

---

# 追加（2026-11-15）：方案 A 落地 —— 先验图 EDT 代价接入 MINCO 优化器

## User Intent

轨迹贴边（窄走廊 cost 均匀无居中偏好 + ROG 盲区无 ESDF 梯度）的治本方案：
让优化器"事前知情"，用先验图距离场在优化过程中产生离墙力，替代事后 veto。

## 实现

- 新增 `PriorDistanceField`（components/）：costmap LETHAL(254) 为障碍源的两遍
  chamfer EDT（NO_INFORMATION 按自由），双线性插值距离 + 中心差分梯度；
  每次 PlanGlobalPath 成功后刷新（PRIORMAP 模式限定）。
- `MincoOptimizer`：Config/OptVars 增加 `prior_safe_dist`/`prior_esdf_weight` 与
  `prior_field` 指针；constraintsFunctional 采样循环在 ROG ESDF 项后并列新增
  先验罚（同 smoothedL1 结构，梯度回传控制点）。
- 参数（默认=北理原行为）：`minco_optimizer.prior_esdf_weight` 默认 **0.0（关）**、
  `minco_optimizer.prior_safe_dist` 默认 0.35；`nav2_sim.yaml` 设 2.0/0.35。

## 验证

- [x] 编译通过；参数运行时读回 2.0/0.35。
- B(6.06,4.89) SUCCEEDED 5s。
- C 途中实证：**先验代价精确生效**——车停在台阶带"图上"黑边外 0.35m 处，
  不再贴图上的墙。**但发现 pgm 台阶带比物理立面偏东 ~0.2m**（图上 5.85 vs
  物理 5.65，剖面实测），车头（前伸 0.30）仍顶住物理立面楔死——
  机理从"轨迹贴墙"转为"地图与物理错位"，属地图数据问题非代码问题。

## 遗留

- pgm 台阶带（及其他手绘区）与物理的 ~0.2m 错位：需按物理重绘该带
  （或从 STL/PCD 重新生成该区域），否则任何 pgm 派生的约束（EDT 代价/搜索/校验）
  都会在错位带两侧留下物理碰撞窗口。
- prior 罚只进优化不进校验（设计决策，不复活事后门）。

---

# 追加（2026-11-15）：pgm 从碰撞 STL 重新生成（物理对齐）

## 背景

实证 pgm 台阶带比物理立面偏东 ~0.2m（图上 5.85/物理 5.70），且手绘图与物理
多处错位致轨迹"穿黑块"、撞"图上不存在的墙"。决定弃手绘，从碰撞网格直接生成。

## 生成器（/tmp/gen_pgm_from_stl.py，规则）

- 逐三角面按法线 |nz| 三分类：>0.85（<32°）可驾驶面→填地面；
  0.3~0.85（32~72°陡坡面）→填内部为阻挡证据；≤0.3（近垂直墙）→仅栅格化 2D 轮廓线
  （斜立面 bbox 会大片误标、精确点在三角形内又会丢掉零面积投影，故轮廓线法）；
- 阻挡规则：阻挡证据格且面高>0.10m、起于当地可驾驶面 0.40m 内 → occupied；
  无几何数据格按平地 free（Gazebo 地面平面不在 STL 内）；
- 输出 583×324 @0.05m origin[0,0,0]，与原 yaml/锚定帧完全一致（无需重标定）。

## 迭代记录

- v1 bbox 覆盖→坡面裙边误标坡道；v2 精确点在三角形内→垂直面零投影全丢；
  v3 退化立面 bbox→斜立面污染整片（中央全封死）；
  v4（现行）三分类（面内填/陡坡填/垂直描边），中央 26° 坡道放行、凸包/立面/
  直壁全部物理位正确，全场 BFS 连通性 B/C/A/公路/缓坡全过。
- 关键实测：物理台阶立面在 x=5.70（非旧图 5.85）；14° 正规坡 x≈18 y3.0~3.8；
  中央结构含 101 个 18~32° 可驾驶坡面（均值 26°）。

## 验证

- 关键点位逐项核对正确；B 回归 5s；v1 版回归 C 时车不再卡台阶带西角
  （改走北绕路线），慢漂移（GICP 785 拒）与地图无关已另行记录。

## 备份

- 手绘 v18: /home/gwood/rmuc_2025_v18_backup.pgm
- BIT 原版手绘: /home/gwood/rmuc_2025_orig_bit_backup.pgm
- 现网: STL 生成版（生成器 /tmp/gen_pgm_from_stl.py，需转正存放位置）

---

# 追加（2026-11-15）：场地全量更换 rmuc_2027（用户供 STL）+ 过洞语义修复

## 换场内容

- 模型 `resource/models/rmuc_2027/`（用户 STL，378k 三角，link pose
  (9.876,3.720,-1.617)：mesh 地板 1.417→主地板≈0 校准；model.sdf/model.config/
  world sdf rmuc_2027_world.sdf 新建）；
- pgm 由碰撞网格生成（生成器 /tmp/gen_pgm_2027.py，v4 三分类规则）；
- GICP 先验 PCD 由 STL 面采样（map 系，pcd_to_map [0,0,0]）；
- worlds.yaml 新增 rmuc_2027 条目，spawn (16,6,z=0.1)（连通大区+特征最密）；
- launch 默认 world:=rmuc_2027（/tmp/bit_sim_run_log.bash 同步）。

## 关键修正: 过洞语义（tunnel exemption）

问题: 场地有"上沿顶板+下方净空"的门洞（基地门、平台通道），纯立面规则全封死
（基地内室、多平台不可达, 连通率 87.1%）。
修复: 生成器加豁免——格内有可驾驶地板、有 ≥0.26m 净空的**可驾驶顶棚**、
且顶板与地板间无贯通立面(框架柱) → 判可通行。台阶立面/实体墙无顶棚, 维持阻挡。
结果: 连通率 93.7%, 基地内室/南北平台/西北区/东北结构全部打通;
**坡道验证**: 基地坡道 (0.8,2.4) 与东廊道 (24.7) 均连通。

## 现场数据(备查)

- 主地板实际高 0.10~0.30m（非 0），模型底壳 z=1.417 非地面基准 → link z 额外 -0.2
  使主地板≈0，spawn z 0.1；GICP initial_pose 容差 0.5m 覆盖。
- 基地: 台高 0.12m, 内室被 1m 墙( y1.4~1.5 )与台阶(0.15~0.19)包围,
  坡道在 x0.8 y2.2~2.7(0.12→-0.03)。
- 东口袋 (x24.9~25.0, x26.5): 被 x24.8 实体墙(y0.5~5.1 连续 z-0.10~0.42 无门洞)
  等封闭, 物理扫描确认墙体内无地面层开口 → 判真封闭, 未放行(待用户现场确认)。

## 遗留

- 东口袋语义待用户现场确认（若实物有门洞, 需定位其坐标单独开）。
- 碰撞网格 378k 三角面, 若 Gazebo 物理帧率下降需抽稀 collision。

---

# 2026-11-15 下午: rmuc_2027 先验图连通性治理 (pgm 生成器 v2)

## 问题

用户反馈: "中间根本走不进去"、"两处对应的洞应该 passable 但 rviz 里没通"、
"图中基本上都是黑色连住的"。实测: 发基地内室目标 (0.5,1.4) 时 SMAC2D open set
耗尽 (起点 (22,6) 与目标不连通)。

## 根因分析 (逐隔离带几何核对)

旧生成器 (v1) 按"立面自身高度>0.10 且起于地面 0.40m 内"判阻挡, 导致:

1. **伪线**: 退化三角面产生的 1cm 级"墙" (如底边 y0.5 x17.75~24.85 段、
   顶边 y15.45 段), 实测几何 maxface_h=0.00/flat-only, 却把起点所在大连通域
   (comp1, 7.2 万格) 与左翼 (comp3, 6.3 万格) 封断。
2. **洞被误封**: 带门楣的门洞 (基地门 lintel z0.50~0.95 净空 0.43m、
   中央塔底洞 lintel 0.44m 净空约 0.34m, 两场皆点对称成对) 立面横跨车体高度,
   旧规则无差别封死; v1 的"可驾驶顶棚豁免"要求顶棚 |nz|>0.85, 覆盖不到墙类门楣。
3. 中央八边形平台环周路缘实测高 0.12~0.24m (逐点: (11.5,2.55)0.20/(17.7,5.85)0.18/
   (17.45,12.5)0.24/(10.5,3.5)0.24/(10.2,5.5)0.12/(10.15,10.1)0.17/(17.8,10.45)0.15),
   对本车(离地 0.08, 轮半径 0.076)物理不可跨越 → 维持阻挡是正确行为,
   "中间走不进去"主要是中央环开口被伪线/门槛误封叠加 inflation 的观感。

## 修改: 生成器 v2 (碰撞带规则)

新文件 `src/simulation/sentry_simulation/utils/gen_pgm_from_stl.py`
(转正自 /tmp/gen_pgm_2027.py, 规则重写):

- 每格取局部地板 = 最低可驾驶面 (|nz|>0.85), 缺失时用 4 格内最近地板, 再缺省 0.10。
- 非驾驶面 (|nz|<=0.85) 只有当它与**车体碰撞带 [地板+0.05, 地板+0.26) 相交**
  才判阻挡:
  - 顶出低于 地板+0.05 的接缝/纹理面 → 忽略 (修伪线);
  - 起于 地板+0.26 及以上的门楣 → 放行 (过洞, 与 ROG tunnel_height_delta_min 对齐);
  - 横跨带内的路缘/墙/陡坡 → 阻挡 (物理不可跨越, 保持保守)。
- 无几何格默认 free (Gazebo 地面不在 STL)。

未编译 (纯 python 工具+pgm 数据文件, 走 install 软链接, 重启仿真生效)。

## 验证

- 生成后 BFS 连通性 + 目标可达性审计见生成器输出。
- 待仿真重启后端到端重发基地内室目标 (0.5,1.4) 验证。

---

# 2026-11-15 午后: pgm 生成器 v4/v5 + 用户 Gazebo 对照标注

## 用户标注 (QQ 截图, 蓝=应有障碍, 红=不应有)

坐标变换(经车/塔/角点四点标定): img_x = 820 - 45*wy, img_y = 65 + 45*wx
(注意: rviz 视图为旋转+镜像, 模板匹配得分低不可靠, 最终以 B1/B5 六角塔
和出生点车位反推, 误差 ±0.5m 以内)。

- 红(放行): R1 西北角 (0.6-3.9,12.0-13.4), R2 底边带 (9.4-14.7,0.5-2.4),
  R3 环西 (11.9-13.2,8.2-10.4), R4 顶边带 (12.5-18.8,14.3-15.4),
  R5 环东南 (13.0-16.3,4.9-7.4), R6 环北 (13.2-15.3,9.1-10.7),
  R7 顶边带东延 (13.9-17.0,13.5-14.2), R8 底边带东延 (17.9-19.0,1.6-3.5),
  R9 东南角 (24.7-28.3,2.7-4.0)
- 蓝(封死): B1 西六角塔 (1.7-4.0,7.3-9.9), B2 西南结构 (2.2-2.8,2.9-5.3),
  B3 环西北0.4m块 (10.8-12.5,11.1-12.3), B4 环东南0.4m块 (15.9-17.5,3.4-4.6),
  B5 东六角塔 (22.9-25.8,6.0-8.9)

## 生成器 v4/v5 规则 (src/simulation/sentry_simulation/utils/gen_pgm_from_stl.py)

1. 墙类立面由"边线栅格化"改为**精确 2D 投影填充** (退化垂直面仍走边线)——
   修复大三角面只画稀疏轮廓线导致塔楼变"线框、内部放行"的问题。
2. 地板 = 格内**最高朝上驾驶面** (signed nz>0.85; 朝下面为顶棚不算地板)。
3. **双基准阻挡**: 立面与 [F+0.15, F+0.26) 或 [G+0.15, G+0.26) 任一相交即封,
   F=格内最高驾驶面, G=9 格窗口地形最低。解决三起冲突案例:
   - B3/B4 0.4m 矮块: F=块顶放行自身 → G=周围地面补封;
   - 中央环路缘 (楼面+0.12~0.24): G=底壳(-0.20)会误算成 0.32~0.44 → F=楼面
     按 0.15 语义放行低段 (红框段再由覆盖层强制放行);
   - 0.3m 崖 (楼面边缘): F=楼面放行崖面 → G=底壳补封, 防坠崖。
4. 覆盖层: 红框内仅清除 ≤floor+1.0 的证据 (保留塔楼), 蓝框整框封死。

## 物理实验记录 (teleport 实测)

- 基地(SW)口袋入口门槛 x≈0.9 (高出地面 0.11~0.22m): 车 teleport 至 (1.8,1.5)
  朝门发 0.4/0.6 m/s 前进, 在 x≈1.197 被门槛顶死 8.5s 纹丝不动 →
  **物理不可跨越, 口袋维持封死** (与 ROG 0.15 语义一致)。
- /sim/cmd_vel (ROS→GZ 桥) 才是底盘指令入口; /sentry/cmd_vel 是 GZ 侧话题。
- lifecycle deactivate controller_server 后再发指令有效 (先解除零速流)。

## 地图语义备忘 (rmuc_2027)

- 场地无 Gazebo 地面平面; 底壳 z=-0.20 为基准地面(右半场), 左半场/中央为
  抬高 0.3m 的楼面, 两部分靠坡道/隧道连接。
- 门洞 (portal): (9.0-9.6,3.8-4.0) 及其点对称 (18.4-19.0,12.0-12.2),
  门楣 0.42m, 已放行。
- 南门塔 footprint x10.6-11.1 y3.8-4.4; 北门塔 x16.9-17.4 y11.6-12.2 (均已封)。
- 基地 SW/NE 口袋: 门槛物理不可跨越 → 封死 (实测, 非猜测)。

## 验证

- v5: 自由格 172288, 出生点 BFS 连通 99.3%; 左翼/中央环/门洞/边带可达;
  塔楼(B1/B5/南北门塔/B3/B4)、基地口袋、0.3m 崖均 OCC ✓。
- 待: 仿真重启后 rviz 目检 + 端到端目标验证。

---

# 2026-11-15 下午: 生成器两遍扫描重构 (逐面投票) + 隧道核实

## 根因: 格内 z 范围合并错误

v4~v6 把格内所有立面合并成 [face_zmin, face_zmax] 再判阻挡——
底壳下表面 (-0.20, 朝下面) 与台面/门楣 (0.42+) 同格时合成虚假全封带
[-0.20,0.43], 把隧道/门洞一律封死。

## 修改 (gen_pgm_from_stl.py)

- 改为两遍扫描: pass 1 朝上驾驶面算地板(最高/最低); pass 2 立面
  **逐面独立投票** (每个面与 [F+0.15,F+0.26)/[G+0.15,G+0.26) 比较, 不合并)。
- 朝下水平面 (底壳/台面下表面) 只作为面证据参与投票, 平坦即豁免,
  台面下表面 (0.42) 按门楣豁免 → 隧道自动放行, OVERRIDE_TUNNEL 撤销。

## STL 核实 (用户点击 (9.34,2.66) 引导)

- 南隧道 (9.0-10.0, 2.55-3.0): 0.52m 台面下方, 地板 -0.05, 顶棚 0.42~0.52,
  净空 0.47m, 通道内无立面; 西口门框 x=8.81 y2.58-2.93 (z-0.04~0.43, 保留封),
  南口 (y2.5) 通向 0.13~0.16 楼面, 北口 (y3.0) 通 -0.05 地面。
- 北隧道 (18.0-19.1, 13.05-13.45): 点对称同构。
- 台阶区 (x10.0-11.8, y2.5-3.1, 0.13→0.27 缓升): 维持 free。

---

# 20261115 rmuc_2027 先验图改用 recast-navigation 开源方案

## User Intent

放弃手搓的 gen_pgm_from_stl.py（v4~v9 逐面投票/粒子启发式反复修不好），
"直接去找开源的生成 bgm 的方案"。

## 选型（调研结论）

- sdf2map / pcd2pgm / pcd2ele / gazebo 2Dmap 插件：均为单 z 带切片，
  无法表达"缓坡地面 + 0.30 m 净空环廊 + 隧道"的多层语义。
- leggedrobotics traversability_estimation / grid_map：概念对但 ROS1 重链、
  2.5D DEM 无隧道净空语义。
- **recast-navigation（ISAAC mason 的 WASM 绑定 @recast-navigation/core@0.44）**：
  游戏工业标准体素化可行走面管线，参数 agentHeight/agentClimb/agentMaxSlope
  与本车物理语义一一对应，且 span 模型天然支持多层与顶棚净空。采用。

## Modifier Changes

- 新增 `src/simulation/sentry_simulation/utils/recast_bgm/`（gen.mjs +
  rasterize.py + README.md）。流程：STL(+link pose)→recast 坐标系→
  generateTiledNavMesh(cs=0.05,ch=0.01,slope=30°,height=0.26m,climb=0.09m,
  radius=0)→从出生点 floodFillPruneNavMesh 洪泛剪枝→只导出 flags!=0 的
  poly 扇形三角化→python 5cm 栅格化→用户标注禁行区→BFS 去孤岛→
  20 个语义探针自检→/tmp/rmuc_2027_recast.pgm→cp 部署。
- `maps/rmuc_2027.pgm` 替换为 recast 生成版（白色 365.9 m² 单连通）。
- 旧 `utils/gen_pgm_from_stl.py` 保留不删，但已被本方案取代。

## 地形重新认知（修正交接摘要中的错误结论）

- 整个场地地面是**一张连续缓波曲面**（~1.5°），不存在"右半场 -0.20 /
  左半场 +0.3 两个独立楼面"；所谓环形高台是离地 0.3~0.5 m 的**悬空桌板**，
  下方是可通行的环廊（净空≈0.30 m ≥ 0.26 阈值）。
- 南隧道西口 x=8.81 处**网格中并不存在门框**，开阔可通行（旧"应封"结论作废）。
- 基地 SW 口袋：楔形坡道板（顶 0.06→0.14），东缘是齐刷刷 0.15 m 台阶、
  西缘顶到 0.87~1.1 m 基地平台壁——物理不可入，recast 自动封死。
- climb=0.06 m 时全场被网格穿插垃圾面（幻影 0.07~0.1 台阶）切碎，
  连通率仅 147 m²；实测阈值为 0.11 m 不可上，故取 climb=0.09 m
  （容忍 <0.09 网格噪声，仍封 0.11 门槛）→ 连通率 393.9 m²。
- 中央塔顶 2.9 m 垃圾楼梯、各塔顶等不可达可行走面由洪泛剪枝自动去除。

## Auditor Review

- [x] 20 项语义探针全过（隧道 S/N、门洞 S/N、双门塔、双六角塔、中央塔、
      B3/B4、基地口袋两面、环廊、左右半场、两个整框禁行区、出生点）。
- [x] pgm 目视检查：结构边界清晰，白色单连通。
- [ ] 仿真内物理回归（隧道穿行/环廊穿行/导航端到端）：重启后执行。
- 未执行构建（纯 pgm + 脚本改动，无需编译）。

## 待办 / 风险

- "红线"标注语义用户未澄清，当前只保留红框/蓝框整框禁行。
- 探针期望已按新几何认知修正 2 处（tunnel_S_frame、base_pocket_SW）。
- 改动未提交，需用户自行 git commit。

---

# 20261115 仿真开启 GICP 连续重定位 + 地图人工治理记录

## 地图 (maps/rmuc_2027.pgm, 基于 v1 手工编辑)

- 回退 recast 生成版, 以 v1 (/tmp/rmuc_2027_v1_backup.pgm) 为底。
- 用户标注编辑: 顶部梯子区清障; 南隧道口两处清障; 八边形外环 6 段删边
  (保留内六边形与中央塔); 新增 1px 墙 y=14.45 (居中于两墙之间);
  (10.92,4.09) 圆圈障碍; 上述全部以 (14,8) 中心对称到对侧
  (梯子/隧道区用内容级旋转覆盖, 因 v1 上下两半本身不对称)。
- 用户指示: 南北隧道 (8.95-10.05,2.50-3.05) 与镜像 (17.95-19.05,12.95-13.50)
  封死, 其他开口不动。

## GICP 连续重定位 (config/gicp_sim.yaml)

- 根因: 低顶场景 LIO 几何退化发散 (日志见位姿飞到 (18580,-2544)),
  容器析构时 segfault 只是后果。
- 改动: enable_continuous_relocalization false→true (仅仿真 yaml;
  真机 gicp_relocalization.yaml 保持 false)。
- 机制: 5Hz GICP 对先验 PCD 持续校正; 跳变护栏 dxy<=0.1m dyaw<=0.1rad;
  tracking_lost>=3 自动 fallback UNINITIALIZED 重新 multi_guess 全局定位;
  手动救援: ros2 service call /gicp_recall std_srvs/srv/Trigger。
- 验证: 日志无 "Suspending GICP", TF pcd_map->camera_init 实时更新。
- 未执行构建 (yaml 为 install 软链接, 免编译)。

## 2026-11-16 低构型车模 + STL 地面真值封图（仅仿真）

### User Intent
- 用户车队已有"矮底盘+矮雷达"新构型，要求仿真车改成能过洞的低构型：删底盘只留四轮+双雷达，雷达压到轮子上方（中心 z=0.17，总高 0.20m），剪掉打到轮子的雷达点。
- 地图以 STL 物理真值为准：物理过不去的地方 pgm 必须是墙；能过的洞不许被识别成墙。

### 关键事实修正（推翻 2026-11-15 的净空结论）
- STL 地面是双层板：板底 z=1.417（世界系 −0.20，在地下）是假底，**行走面=板顶 1.55~1.72（缓波）**。用 1.417 当地面的净空全部高估 ~0.25m。
- 世界 offset −1.6175 → 行走面在世界系 +0.048（spawn z=0.0478 实测吻合）。
- 修正后净空：八边形桌底环带一圈 0.30m（能过）；NE 开口 0.237m；塔环廊 0.20m（贴死不可过）；NW/SE 两大片 0.19~0.20m（不可过）；南通道 y≈2 只有 0.06m（基本实心）；南北隧道 0.14~0.16m（用户坚持物理能过，按其判断保留开口）。

### Modifier Changes（全部仅仿真，真机配置未动）
1. `resource/models/sentry_omni/model.sdf`：注释掉 base_collision 和 base_visual（Ignition gpu_lidar 渲染 visual，留 visual 会瞎）；`sim_lidar` z 0.3→0.17；两个 mid360 link z 0.27497→0.17（碰撞盒顶 0.2025m）。
2. 新增 `resource/models/mid360/scan_mode/mid360-real-centr-lowprofile.csv`：从原 pattern 表删除 58973/800000 条会命中四轮（球 r=0.076+0.008 余量）的射线；`launch/simulation.launch.py` 指向新表。install 目录补同名软链接（组件运行时按 install 路径读文件，不补会 Component constructor threw）。
3. `maps/rmuc_2027.pgm`：
   - 恢复南北隧道口（用户确认物理能过）：从 /tmp/rmuc_2027_before_seal.pgm 拷回南 (8.9-10.1,2.45-3.1)、北 (17.9-19.1,12.9-13.55) 两矩形；
   - 按 STL 全图逐格射线扫描（0.1m 网格，地面=最低 z>1.43 层，障碍带=地面+0.03~0.23m）封死全部低顶区，共 49771 格（26.3%），两隧道矩形保护区除外。备份 /tmp/rmuc_2027_before_stl_seal.pgm。
4. adapter 的 left/right_sensor_pose z=0 与新几何恰好一致（雷达与 sim_lidar 同高 0.17），无需改。

### 已知风险
- 钻 0.30m 桌底时顶板全程在雷达近场，LIO 有发散风险（已有机理实锤），GICP 连续重定位兜底。
- 低顶区若漏封，车钻入会被接触解算弹飞（z 飞到 −2900 已实测复现）→ 封图是安全必须，不是美观。
- 隧道内真实通行性未实测（STL 探针显示 0.14~0.16m 低顶，与用户"能过"判断冲突，暂按用户）。
- 未执行构建：AGENTS.md 禁止未授权构建；本次全部改动为资源/配置文件，走软链接生效。

## 2026-11-17 Point-LIO 热重启（hot_restart）+ GICP 超时重试（仅仿真默认开启）

### User Intent
- 低顶/退化场景下 LIO 漂移死亡后无法自愈（odom/TF 停发进入死亡螺旋，或"喋喋不休地错"），
  要求做看门狗：检测失能后借助 GICP 全局重定位自动恢复，不能每次靠人工重启。

### 机理结论（实验实锤）
- LIO 两种死法：①静默死（连续无成功 EKF 更新 → odom 停发，ivox 不更新 → 正反馈）；
  ②喋喋不休地错（瞬移/硬冲击后更新仍"成功"但位姿全错，点云被发散状态抹花）。
- ①可被"无成功更新超时"检测；②不产生任何失败信号，只能靠外部参照检测。
- GICP 的 map→camera_init TF 是天然的外部参照：LIO 无论内部漂成什么样，该 TF 都能把
  map 系位姿锚回真值；LIO 复位不需要"新鲜"TF——用最新可得（哪怕陈旧）TF 把先验图
  inv(TF) 转回 camera_init 灌入 ivox，系统即自洽，GICP 后续会修正锚定。
- tf2_ros::Buffer 懒清理：TF 停发后 lookup(TimePointZero) 仍长期返回旧变换，判"断供"
  必须检查返回变换的 header.stamp（与 lidar 时间同为仿真时钟基）。
- 瞬移实验（v1 设计"等新鲜 TF 再复位"）：GICP 回退后 TF 停发 → tracker 全程
  est=INVALID；LIO 抹花的点云让 GICP 搜索 7 分钟不收玫（inliers=0/0 空窗反复）。
  → v2 改为"立即复位"，复位后点云恢复刚性，GICP 对齐难度大幅下降。

### Modifier Changes
1. `src/perception/Point-LIO/src/laserMapping.cpp`（新功能，参数默认关）：
   - 看门狗（processingLoop 每帧）：触发源A `lio_dead`=连续 `hot_restart.fail_timeout`(2s)
     无成功更新或状态 NaN；触发源B `tf_starved`=曾见过 map→camera_init TF 且其 stamp
     断供超 `hot_restart.tf_missing_timeout`(10s)。冷却 `hot_restart.cooldown`(30s)。
   - 复位（tryPerformHotRestart/performHotRestartReset）：恢复 last_good 位姿、
     vel/omg/acc 清零、bg/ba/gravity/外参保留、协方差在 P_init 基础上放大
     pos(0.5m)/rot(0.3rad)/vel(1m/s)（reset_*_std 参数）；ivox 重建并灌入先验 pcd
     （经 inv(map→camera_init) 变换；无 TF 时按恒等+警告）；清 full_cloud 管线/可视化
     缓存；is_first_frame=true 重锚传播时间；无 pcd 时退化 init_map=false 冷启动。
   - lio_dead 时先异步调 /gicp_recall 催 GICP 进全局搜索（服务不在不阻塞复位）。
   - TF 监听用独立小节点 + TransformListener(spin_thread=true)，不依赖容器 executor。
2. `src/perception/icp_relocalization`：新增 `retry_on_timeout`(默认 false)；
   超时分支在 true 时不发默认位姿不自杀，改为与 tracking-lost 回退一致地清空状态、
   重置计时器并重新全局搜索（仿真自愈链需要"永不放弃"的 GICP）。
3. 配置/launch：
   - `config/gicp_sim.yaml`: retry_on_timeout: true（真机 gicp_relocalization.yaml 不动）。
   - `config/point_lio_sim.yaml`: 新增 hot_restart 段（enable:false 占位 + 各阈值）。
   - `launch/simulation.launch.py`: world 启用 icp 时注入
     hot_restart.enable=true / map_frame=pcd_map / prior_pcd_map_path=<target_pcd>。
     真机 mid360.yaml 无 hot_restart 段，默认关闭，行为不变。
4. 启动脚本 `/tmp/bit_sim_run_log.bash`（非仓库文件，仿真调试基建）：
   剔 /opt/MVS（海康旧 libusb 劫持 libpcl_io 符号解析）；重置系统 PATH（miniconda
   py3.13 会崩 rclpy）；清 /dev/shm fastrtps 残留；RMW_FASTRTPS_USE_SHM=0 +
   FASTDDS_BUILTIN_TRANSPORTS=UDPv4（SHM 锁残留导致服务响应丢失、组件加载挂死）；
   防双实例；补杀 nav2 全家（四代 nav2 树并存实坑）。

### 构建
- `colcon build --symlink-install --packages-select point_lio` ×3 通过（用户已授权）；
  icp_relocalization ×1 通过。修过 1 个编译错（change_P 需要左值，右值 lambda 返回值
  改具名变量）。

### 验证
- 启动链七连跪全部归因并修复（环境泄漏 A1-A4 / 杀进程脏状态 B1-B2 / 外敌 ign 实例 C），
  与本次代码改动无关；详见会话记录与脚本注释。
- 瞬移实验（ign set_pose 12m）v1：GICP 回退链工作正常；LIO "喋喋不休地错"不触发
  看门狗；GICP 单独搜索因点云抹花 7 分钟未收敛 → 促成 v2 设计。
- v2（立即复位 + tf_starved）瞬移验证：进行中。

### 2026-11-17 下午：v2.2 迭代与瞬移实验结论（仿真）

**实验链路与三轮迭代**（均为 ign set_pose 瞬移测试）：
1. v1（等新鲜 TF 再复位）：LIO 喋喋不休地错 → 看门狗不触发；GICP 单独搜索被抹花点云
   拖死，7 分钟不收敛。
2. v2.1（立即复位 + tf_starved 触发）：复位链 10s 内触发，477727 点先验图灌入 ivox 仅
   ~50ms；但每次 lio_dead 都发 /gicp_recall（30s 冷却一次），反复清空 GICP 搜索中途
   累积的点云 → 越帮越忙。v2.2 删除 recall（GICP 自身 tracking-lost ~1s 回退足够快）。
3. 又暴露 GICP 侧缺口：LIO 静默死 → odom 停发 → GICP 跟踪循环失去输入，跳变检测
   无从触发，抱错误锚点空转（TF 还在发，tf_starved 也不触发）→ 新增 GICP odom 断供
   看门狗 `odom_timeout_seconds`（LOCALIZED 下 odom 停发 3s 即回退全局搜索，
   真机默认 0=关闭）。

**GICP 提示窗口（hint window）**：
- `multi_guess.hint_radius_xy`(默认 0=关闭) + `hint_expand_factor`：回退后以"漂移前最后
  锚点"为中心收窄搜索（1080 候选 → ~60），超时重试半径指数扩大、到配置矩形外接盒
  封顶；hint 中心在 tracking-lost 回退中保留（不被清空），因为漂移恢复恰恰需要它。
- **对称假孪生实锤**：rmuc_2027 场地高度对称，hint 6m 时真身 (19,7) 的静态点云在
  (25.8,1.5,yaw-97°) 打出 normalized_score=0.0074/inlier 0.58/overlap 0.85 并通过 3 窗口
  静态稳定性验证 → 假锚定被 confirm 发布。纯几何全局匹配在对称场无法区分真身/孪生，
  唯一可靠判据是与漂移前锚点的连续性 → 把 hint_radius_xy 调到 3.5m（小于孪生距离
  ~5m；自然漂移 ≪2m，富余），扩大交给超时重试（3.5→7→14）。
- 残余风险：>3.5m 的跳变恢复会逐级扩窗，扩到含孪生的环后仍可能锚错（全局匹配的
  固有风险）；真身/孪生优选（候选间按锚点距离决胜）留作后续工作。

**启动链基建**（/tmp/bit_sim_run_log.bash，非仓库文件）：
- 组件加载挂死（laserMapping/adapter 的 load_node 服务请求偶发丢失）→ laserMapping
  在仿真改为独立进程（pointlio_mapping，真机仍组件容器零拷贝）。
- SIGTERM 幸存者与新实例抢 UDP 端口/ign transport 导致连续启动失败 → 全部 pkill -9
  并循环等死透；/dev/shm fastrtps 残留每次清；IGN_IP=127.0.0.1 修 ign 发现层瘫痪；
  启动健康自检（IMU init 100% + Localization confirmed 双锚点）失败自动清场重试
  （最多 3 次，实测 attempt1 挂 attempt2 起）。
- 已知未决：nav2 lifecycle 在 TF 长时间缺失后自动 deactivate，component_container
  在 cleanup 过程中 segfault（exit -11，2026-11-16 已有"容器析构 segfault"前科，
  与本次改动无关）→ 恢复必须在 ~3min 内完成，提示窗口正是为此。

### 2026-11-17 傍晚至深夜：全链路贯通与剩余风险（仿真）

**最终验证状态（v12-v15，ign set_pose 瞬移 2.2-3.2m）**：
机械链路已完整跑通多个全周期——
GICP odom 看门狗(3s) → 回退全局搜索 → LIO tf_starved 触发(10s) → 复位(恢复位姿/零运动/零偏/放大协方差,
ivox 灌入 477727 点先验图 ~50ms) → 冻结 EKF 等新 TF → GICP 提示窗口(3.5m, ~60候选, 秒级)接受
→ 新 TF 发布 → LIO 最终复位并恢复 odom(~9-10Hz)。nav2 全程不死(bond_timeout=600)。

**本阶段修复的问题（全部实测实锤）**：
1. last_good 被发散污染（EKF 发散由更新驱动, 速度可达 100m/s, 实测 (-263,231,-132)）→
   只在 GICP TF 新鲜(<1s)时更新 last_good; z 超 [-0.4,2.0] 回原点(xy 污染对形状匹配无害, z 会逃出
   GICP source_crop 让源变空)。
2. 复位间 EKF 在错误系注入地图上"成功"更新, 米/秒级再发散抹花点云, GICP 稳定性验证永败 →
   awaiting_fresh_tf 冻结机制: 复位一次后冻结 EKF, 点云刚性, 等新 TF 最终复位。
3. GICP fine 配准在重复结构里振荡打满迭代 converged=false, isAlignmentAccepted 硬卡 converged
   冤杀好配准(4907/6890 inlier, score 0.008 被拒) → 取消硬卡(质量门保留); updateResultQuality
   同步不再跳过(否则 overlap/planar 保持默认 0 二次冤杀)。
4. updateLocalMap 在跟踪态被远处/稀疏候选毒化共享 small_gicp_target_(实测 src_pts=0) →
   构造时备份全图目标, 每个 INITIALIZING tick restoreFullMapTarget()。
5. 锚点过滤只挡 coarse 候选, fine 配准走出边界(实测走出到 4.49m 的孪生) → INITIALIZING 加
   精配准后锚点复查(last_hint_*), 边界 half×1.05(×1.2 曾放进 4.29m 孪生)。

**剩余风险（明确, 未解）**：
- 对称场锚点稳定性: rmuc_2027 高度对称, 几何歧义区(如 (19,7) 一带)真身评分持续输给孪生
  (孪生 inlier 0.65-0.88), 即使锚点过滤把误差限在 ~3.5m 内, 窗口内仍可能锚错并进入
  "假锚定→跟踪拒绝→回退→再搜索"循环。改进路径(按优先级):
  ①候选评分连续性决胜: 质量过线候选中按距锚点距离加权(score×(1+w·d)), 漂移场景真身恒近于孪生;
  ②用 2D pgm/ROG 语义图否决候选(机器人必须在 free 格);
  ③漂移实测代替瞬移测试(真实漂移 <1m, 窗口内歧义基本消失)。
- LIO 复位后裸匹配收敛速度一般(odom ~9-10Hz vs 正常 100Hz, 多数时间桶更新失败),
  跟踪接管后恢复。
- gazebo/启动侧: ign 传感器偶发启动后数秒停摆(物理活着但 gpu_lidar 渲染线程挂起, ~30% 概率),
  由启动脚本健康自检(IMU init 100% + Localization confirmed 双锚点, 失败清场重试≤3次)兜底。

**构建记录**: colcon build --symlink-install --packages-select point_lio ×6,
icp_relocalization ×5, 全部通过(用户已授权)。
**真机影响**: Point-LIO hot_restart 默认关(mid360.yaml 无此段); GICP retry_on_timeout/
odom_timeout_seconds/hint_radius_xy 默认关/0(真机 yaml 不设); isAlignmentAccepted 不再硬卡
converged(质量门保留, 影响真机, 但振荡冤杀同样存在); bond_timeout launch 默认 4.0 不变,
仅仿真 launch 传 600。

---

## 2026-11-18 续：restoreFullMapTarget 编译修复 + "车在禁区"根因诊断

### User Intent

用户问"现在车为什么在禁区里"（RViz 中车显示压在 pgm 膨胀高代价区/墙上）。

### 诊断结论（基于仿真日志 /tmp/bit_sim_20261117_225150.log + gazebo 真值）

- 真车（gazebo 真值）静止在 **(22.28, 7.96)**（出生点附近 2m），并未在禁区。
- 定位链自认在 **(4.6, 0.7)**（pgm cost=165 膨胀区），偏差 **~19m**。
- 根因是**锚定级联跳变**：GICP 提示窗口中心从 (21.97,5.80) 逐级迁移
  (20.49,3.32)→(19.11,1.19)→(16.85,0.03)→(10.83,-0.23)→(4.42,0.40)。
  每次跟踪丢失回退后以上一个错误锚点为中心 ±3.5m 搜索，又接受窗口内新孪生
  （inlier 0.63~0.96 全过质量门），错误自我延续、每跳 ≤3.5m 爬过整张地图。
  此即此前记录的"假锚定循环"剩余风险的实锤形态（从原地打转变为级联跳变）。
- 加重因素：该次仿真 icp_relocalization **编译失败但启动脚本照常继续**，
  锚点复查补丁未生效（跑的是旧二进制）。
- 同期 LIO 幻觉 ~1m/s 速度（真车静止），planner 持续 "Large velocity error →
  COLD_START" 重规划循环。

### Modifier Changes

- `src/perception/icp_relocalization/include/gicp_filter.hpp`：
  `restoreFullMapTarget()` 从 private 区移到 public 区
  （gicp_ros_interface.cpp 跨类调用，编译错误 `is private within this context`）。
  纯可见性调整，无逻辑变化。

### 构建记录

- 失败（修复前）：`colcon build --packages-select icp_relocalization`，
  gicp_filter.hpp:166 private 访问错误。
- 通过（修复后）：同命令，35.8s finished。用户已授权编译。

### 后续

重启仿真验证锚点复查补丁实际生效后的行为。

---

## 2026-11-18 续二：真洞修复 pgm（精确柱几何 + 保留手动禁行区）

### User Intent

"车还是会把洞识别为墙，不敢走"；"洞绝对是能进的"（Gazebo 截图证实门洞存在）。

### 诊断链（实锤）

1. 现场实验：给洞正后方目标 (15.5,6.4)，planner 连续报
   `SMAC 2D open set exhausted before goal` → 全局 costmap(pgm+膨胀) 不连通，
   与 ROGMap 在线隧道语义/local costmap 无关（全局 costmap 只有 static+inflation）。
2. RViz 里"黑色线条能连上"是**兜底路径**：`/astar_path_vis` 终点 (15.58,9.13)，
   离目标还差 2.7m，停在可达区边界，根本没进洞。
3. 曾误判 8 处"洞"（如 17.2,6.36）：逐柱垂直求交+法向证明那些是**实心矮台**
   （顶面法向 +1），不是洞。真洞签名 = 顶板下表面法向朝下 + 下方净空。
4. 用户截图真洞 (18.25~19.05, 13.2~13.4)：开口宽 0.80m、净空 0.289m，
   车（轮心 ±0.22/r0.076 → 实宽 0.592m，雷达顶 0.2025m）可过；
   但旧 pgm 该处白色净宽仅 ~0.5m < 车宽 → 全局搜索断开。
5. 全图真洞柱 12065 个，仅 **11.1%** 在旧 pgm 中为白 → 洞口普遍被画窄/画死。

### Modifier Changes

- 新增 `src/simulation/sentry_simulation/utils/repair_pgm_tunnels_exact.py`：
  精确逐柱垂直求交（空间哈希加速，全图 ~10s）→ 有效驾驶层级（上方净空≥0.22m）
  → 出生点分层可达性洪泛（|ΔL|≤0.15）→ **仅在真洞区域聚类内**把精确可通行格刷白，
  其余区域（含用户全部手动禁行区/标注）保持旧 pgm 不变。
- 重写 `maps/rmuc_2027.pgm`（新打开 5005 格，旧图备份 `/tmp/rmuc_2027.pgm.bak_20261118`）。

### 检查结果（离线，0.30m 内切半径腐蚀后连通性）

| 指标 | 旧图 | 修复后 |
|---|---|---|
| 连通分量数 | 9 | 10 |
| spawn 可达分量 | 31729 格 | 88312 格 |
| (15.5,6.4) 中央区 | 不连通 | **连通** |
| (16,10) | 不连通 | **连通** |
| (18.56,13.3) 真洞 | 连通 | 连通 |

- 全量精确重建（不保留标注）可达 161335 格但会冲掉用户手动禁行区，故未采用。
- 西/东大洞 (2.45,8.0)/(25.9,7.97) 仍为孤岛：进洞坡道净宽实测仅 0.05~0.11m，
  物理上 0.59m 宽的车就走不了，非地图问题。

### 构建记录

无 C++ 改动，仅 pgm/脚本，无需编译。

### 待办

仿真回归：目标 (15.5,6.4) 应能出全局路径并过洞。

---

## 2026-11-18 续三：射线法丢墙根因 + 回滚 + 最小开洞（北洞112格）

### 用户反馈与回滚

- 首版"真洞区域精确打开"（5005格）被用户指出"地图更错了"：东西六角塔被掏空、
  部分墙消失。加 KEEP_SEALED（B1-B5+两个整框禁行）后第二版（3419格）仍"有一些地方的墙没了"。
- **已全部回滚**到 `/tmp/rmuc_2027.pgm.bak_20261118`（用户标注后的原图）。

### 丢墙根因（实锤）

自研"逐柱精确垂直求交"只覆盖**水平面**：竖直墙面与射线平行无交点。
- 墙面格 (17.90,6.00)：粒子碰撞带 7 粒子（粒子法判黑，正确），射线法判可站层 0.0483（错误）。
- 实心块内部柱 (17.20,6.36)：地面 0.0575 上方最近水平面是块顶 0.3576，
  被误判"净空0.30m可站"——实心体积被当成空腔。
- 墙面格变白 → 分层洪泛直接穿墙进入结构内部 → 塔/墙整片变白。
- 粒子语义管线无此问题：竖直面在柱内留粒子，碰撞带命中即封，洪泛被挡在结构外。

### v9 生成器不可复现当前图（重要事实）

原样重跑 `gen_pgm_from_stl.py`（BAND_HI=0.26）：白格 71315、出生点可达率仅 8.8%，
与当前图（白格 131418、基本连通）完全不同；改 BAND_HI=0.22 后输出**逐格相同**，
说明瓶颈不在净空参数。当前图是"第一版"+用户手工编辑，不是 v9 产物。
**全量重生成路线放弃**（备份 `/tmp/gen_pgm_v9_backup.py`；脚本 BAND_HI 已改 0.22 并注释）。

### 最终最小修复（当前生效）

不重生成地图，仅对用户截图确认的北洞做 0.05m 细网格洞腔签名扫描
（顶板下表面法向朝下 + 下方净空≥0.22m），把洞内 112 格刷白：
- 范围 x[18.35,19.10], y[13.15,13.45]（实测开口 0.80m、净空 0.289m，车 0.592×0.2025 可过）。
- 其余一格未动；旧图备份 `/tmp/rmuc_2027.pgm.bak_20261118`。
- 修复后该洞中心 dist 0.35m（>0.30 内切半径），与外场连通。

### 未解决

- 南侧对称洞候选 (10.5,2.9) 附近开口形状不规则，实测净宽仍不足，未开（不瞎开）。
- 中央环区在 0.30m 腐蚀下仍与外场不连通，与北洞无关，需用户指明其他应开的位置。
- 其他洞等用户指位置后按同一签名扫描开小范围。


---

## 2026-11-18 续四：粒子地图 M 版缺墙诊断与 N 版局部语义修复

### User Intent

- 用户指出 M 版对照图四个红框内应有明确墙体，要求检查原因并继续修复。
- 保留足够密度的 STL 表面粒子；真实坡道可通行、台阶不可通行、真洞不能被误封。
- 不随意替换生效图；保留可回退候选和可审计记录。

### Scope

- `src/simulation/sentry_simulation/utils/gen_pgm_from_stl.py`
- `src/simulation/sentry_simulation/maps/rmuc_2027_semantic_prior.pgm`（新增冻结先验）
- `src/simulation/sentry_simulation/maps/rmuc_2027_regen_20261118_N.pgm`（新增 N 候选）
- 不修改导航、ROGMap、planner、controller、车辆模型和当前生效 `rmuc_2027.pgm`。

### Explorer Findings

1. 缺墙不是闭运算或 RViz 显示造成：标注区域原黑现白的格子均有非空 `reach`，在输出前已被判成可通行。
2. `NZ_DRIVE=0.906` 接受坡度不超过 25 度的朝上表面；水平墙顶上方无碰撞粒子时也形成有效层级。
   洪泛沿连续小高差路径进入这些层级，最终“任一层可达即整格白色”把墙擦除。
3. 不能简单调小 `STEP_MAX`：重放路径中，墙顶可经连续小高差到达，不依赖一次跨越 0.20m。
4. 初次手工读图轴存在偏差。经红色标注连通域、深色轴线和浅色网格线配准，纵轴等间距刻度实际为
   0/2.5/5/7.5/10/12.5/15（标签取整显示为 0/2/5/8/10/12/15）。最终四个世界坐标区域为：
   - A：x[9.16,11.09], y[10.21,12.17]
   - B：x[9.75,13.07], y[2.42,6.67]
   - C：x[17.06,18.87], y[4.79,6.25]
   - D：x[19.03,20.76], y[1.96,3.96]
5. STL 连通体分析证明，部分墙体和底座含合法浅坡，与真实道路在局部法向/高度上同形，
   仅靠坡度和局部立面规则无法表达用户确认的比赛语义。

### 被实验否决的方案（均未进入最终 N）

- 全图车身圆域支撑腐蚀：能恢复窄墙顶，但把地面附近也变成硬黑，和 Nav2 inflation 重复。
- 仅腐蚀抬高层：减轻了地面误伤，但仍改变大量非标注区域，且不能完整恢复底座墙形。
- 按完整 STL 连通体禁止驾驶：中央下部连通体及底座连通体同时承担真实通路；实验导致左翼、中央区、
  南北洞被洪泛封死，自由格降到 68715 或 53847，故全部撤回。
- 上述实验仅产生 `/tmp` 中的 N1-N5 临时候选，没有替换生效图。

### Modifier Changes

- 最终 N 以 M 的粒子管线为基础，不保留全图 footprint 腐蚀，也不做整连通体禁驾驶。
- 保持约 1900 万表面粒子、25 度坡度上限、0.20m 跨层粗筛、立面坡面判别、0.22m 净空带及 3x3 闭运算。
- 新增冻结的 `rmuc_2027_semantic_prior.pgm`，内容为用户已人工纠正且当时正在使用的地图。
- 仅在上述四个配准区域中，将先验黑格且当前 STL 柱内有粒子的格子加入 `force_block`；
  不按矩形全部填黑，不删除粒子，不改变其他区域的坡度/洪泛语义。
- 更新生成器文件头和 OVERRIDE 注释，使其与实际 N 管线一致。

### Behavior preserved

- 当前生效 `rmuc_2027.pgm` 未修改，仿真未重启。
- M 候选 `rmuc_2027_regen_20261118.pgm` 保留不变。
- 旧 OVERRIDE 矩形仍全部为空；全局坡度、台阶/坡、净空和粒子采样参数不变。
- N 没有重新打开任何 M 版黑格。

### Behavior intentionally adjusted

- 四个用户确认区域恢复人工墙形：生成器报告 2575 个原白格被语义先验封禁，证据格总数 2823；
  闭运算后四区域内共有 2708 格相对 M 发生变化。
- 区域边缘闭运算额外补黑 2 格：(17.025,4.775)、(17.025,4.825)；区域外无其他变化。

### Auditor Review / Checks performed

- [x] Python AST 静态解析通过。
- [x] 冻结先验后完整重跑生成器，输出 SHA256 与保存的 N 候选完全一致：
  `be1487033ff10ae85220a1703a425e1c9dbc90298f7ca3f02784b80c96a79e1c`。
- [x] PGM 尺寸 583x324，像素值仅 0/254。
- [x] 四区域 M 缺墙格 A/B/C/D 分别 124/771/153/1517，N 中剩余缺墙均为 0。
- [x] 未腐蚀：1 个自由连通分量，spawn 可达 165438/165438 = 100%。
- [x] 左翼、中央环、(15.5,6.4)、portal、门洞 N、隧道 S/N 全部 free 且 reachable。
- [x] 南门塔、东六角塔、基地内室保持 occupied/sealed。
- [x] 0.30m 距离场腐蚀后：14 个分量，spawn 分量 130923 格；上述关键通路点仍全部连通。
- [x] 南/北真洞中心距离场分别 0.300m/0.350m；南洞是临界余量，需在后续仿真重点观察。
- [x] 高于 0.5m 的白格共 1671 个，全部位于中央高台，高度约 0.500m，且在冻结人工先验中全部为 free；
  M/N 完全相同，不是 N 引入的爬墙泄漏。
- [x] 最终对照图 `/tmp/compare_N_final.png` 已生成并读取检查。

### 构建与仿真

- 未执行构建：本任务为 Python 离线地图生成与 PGM 数据，无 C++ 改动；AGENTS.md 禁止未授权构建。
- 未执行仿真回归：N 仅保存为候选，尚未替换生效图或重启，不能宣称真车/仿真过洞已验证。

### Git 状态

- 文件位于 `src/simulation` 子模块；相关生成器和 PGM 当前在子模块中显示为 untracked。
- Agent 未执行任何 git add/commit/push；用户需审查后自行暂存和提交。

### 未解决问题

- N 的仿真全局规划、ROGMap/local STVL 和车辆实际过洞仍需在用户确认激活后回归。
- 南洞 0.300m 距离场余量临界；若 Nav2 实际膨胀半径大于该值，仍需按真实车宽/地图对齐处理。

### Final result

PASS（离线 N 候选的四区域墙体与连通性验收）；仿真行为未激活、未验证。


---

## 2026-11-18 续五：O 版左侧可通行缺口与右侧实体墙修正

### User Intent

用户在新截图中指出：左侧红框是可通行洞口/缺口，右侧蓝框是墙，当前结果疑似把两者搞反。

### Explorer Findings

- 新截图标题为较早的 H 版，不直接等同于 N；先把标注配准到 N/O 坐标系再修改。
- 红框原始范围约 x[17.77,19.37], y[1.92,4.08]；蓝框约 x[19.20,20.55], y[2.13,3.96]，边框有重叠。
- N 在红框中心 (18.55,3.0) 已是白色、蓝框中心 (19.9,3.0) 已是黑色，因此不是整体反转；
  实际错误是红框右缘的可通行坡面被 D 区墙形先验封住。
- (19.10,3.00) 的 STL 柱：地面 -0.0305m，上方坡面 0.1455m，nz=0.926（约22度），M 为白色、N 为黑色。
- (19.90,3.00) 的 STL 柱：地面 -0.0305m，上方实体水平面 0.1697m，N 为黑色。
- 此处用户所称“洞”表现为可通行坡面/缺口，不是带朝下顶板的封闭隧道。

### Modifier Changes

- 新增 `SEMANTIC_FREE_REGIONS`，最终仅包含 x[17.77,19.10], y[1.92,4.08]。
- 先保存几何洪泛 `geometric_passable`，应用墙体先验后，仅恢复该红色区域内原本几何可通行的格子。
- 红色右缘限制在格中心 19.125，右侧蓝色实体墙继续由 D 区先验封禁。
- 不把整个蓝框无差别填黑：蓝框上方原有12格在人工先验中也是白色，属于墙外区域，应保持不变。
- 文件头更新为 O 版；当前生效图仍未修改。

### 边界试错与回退

- 初次红色右缘取 19.20，按5cm取格后与蓝框共用格列，导致蓝框白格由12增至80，不能采用。
- 最终右缘改为 19.10，重新生成后仅打开101格，蓝框先验黑格重新打开数为0。

### Auditor Review

- [x] 红色恢复区内，M 可通行而 O 仍为黑的格子为0。
- [x] 蓝框中“人工先验黑且 N 黑”的格子被 O 重新打开数为0。
- [x] 蓝框白格 N/O 均为12，全部位于 y>=3.825 且先验也是白色，未误填墙外区域。
- [x] N->O 打开101格、封死0格；O 没有重新打开任何 M 黑格。
- [x] 之前 A/B/C 三处修复区域 N/O 逐格相同。
- [x] 自由格1个连通分量，spawn 可达165539/165539 = 100%。
- [x] 0.30m 腐蚀后14个分量，spawn 分量131049格；目标、中央区和南北洞保持连通。
- [x] 红色通道主体 (18.55,3.0) 距离场0.600m，0.30m腐蚀后仍连通。
- [x] 贴蓝墙的红色右缘 (19.1,3.0) 距离场仅0.050m，腐蚀后不可站，不会引导车中心贴墙。
- [x] 蓝墙 (19.9,3.0) 为 occupied，距离场0。
- [x] 南/北洞距离场仍为0.300m/0.350m；南洞临界风险不变。
- [x] Python AST 通过；完整重跑输出与 O 候选 SHA256 一致：
  `a2728ba21c699719fa63d8d824e1e4b427b596f42c42234ce715eb5c6c346f98`。
- [x] 最终对照图 `/tmp/compare_O_final.png` 已生成并读取检查。

### Files

- `src/simulation/sentry_simulation/utils/gen_pgm_from_stl.py`
- `src/simulation/sentry_simulation/maps/rmuc_2027_regen_20261118_O.pgm`（最终 O 候选）
- 备份 `/tmp/rmuc_2027_regen_keep_O.pgm`；N 候选和生效图均保留。

### 构建、仿真与 Git

- 未执行构建：仅 Python/PGM 修改，AGENTS.md 禁止未授权构建。
- 未激活 O、未重启仿真，因此实际导航过缺口尚未验证。
- 未执行任何 git add/commit/push；相关文件仍需用户审查后自行提交。

### Final result

PASS（O 候选的左缺口/右墙和离线连通性检查）；仿真回归未执行。


---

## 2026-11-18 续六：两个 Gazebo 点光源验证、通用修复实验与无效方案撤回

### User Intent

- 不使用红蓝框、光源位置或人工区域做语义填充。
- 以 Gazebo 中两个点光源为例，找出 PGM 生成器局部误判的可复用原因并修改通用逻辑。

### Gazebo 实测与局部几何

通过 `/world/default/pose/info` 读取：

- `pointlight`: (9.570770,2.708302,2.0)
- `pointlight_0`: (8.250321,2.355789,2.0)

场地 link pose 为 (9.876033782958984,3.7196600437164307,-1.6174602031707764)，与生成器坐标变换一致。

`pointlight` 的精确柱面：可驾驶坡面 z=0.13098/nz=0.9729，朝下顶板 z=0.42190，
净空约0.29092m，是可过洞；M/N/O 均为白色。

`pointlight_0` 的精确柱面：地面 -0.04738、实心体下表面 0.00264、顶面 0.15259；
M/N/O 均为白色，人工原图为黑色。

### 局部代码缺陷确认

- 原 `psteep=abs(nz)<0.7` 只把近竖直面作为跨层阻挡。
- 顶面相邻面128192的 nz=0.905945154，略低于 NZ_DRIVE=0.906，既不提供驾驶层，也不进入原 steep_z。
- 朝下表面同样不进入 steep_z；`ramp_ok` 的 `|ΔL|<=0.02` 还会无条件绕过检查。
- 顶面有效性只检查其上方净空，不证明能从地面连续驶上顶面。

### 通用修复实验 P1（非驾驶面全部阻挡）

改动：`blocker_z=z[~pdriv]`，陡坡/竖直面/朝下面均参与跨层检查，删除2cm无条件放行。

结果：自由格161449，全自由格仍连通；洞保持白色，但第二个光源仍为白色。
此前四区域部分墙格恢复，但目标问题未解决，不能作为最终方案。

### 通用修复实验 P2（连续面ID）

在 P1 上增加：共面合法三角面分组、采样点携带 surface_id、洪泛状态改为 `(高度,连续面ID)`，
不同面仅允许 |ΔL|<=0.03 的衔接；生成器直接读取包内STL。

结果：自由格和逐格行为与 P1 相同，第二个光源仍为白色，说明连续面ID没有增加有效约束。
该复杂化已撤回。

### 关键反证：目标点在精确 STL 中确实存在连续合法坡道

不是采样均值制造的假坡。精确柱面依次测得：

- (22,5.0)：地面0.02191，坡面0.06794/nz=0.9304。
- (22,4.9)：坡面0.10733/nz=0.9304。
- (22,4.8)：坡面0.14672/nz=0.9304。
- (22,4.7)：坡面0.18612/nz=0.9304。
- (22,4.6)：平台0.21159/nz=0.9998。
- (22,2.375)：连续平台0.15328/nz=0.9997。
- (18,1.425)：平台0.12859/nz=0.9996。
- (12.625,1.425)：平台0.12832/nz=0.9996。
- (10,2.375)：平台0.15319/nz=0.9997。
- (8.250321,2.355789)：顶面0.15259/nz=0.9997。

`nz=0.9304` 对应约21.6度，小于用户确认的22度最陡坡和25度阈值。
因此按“机器人可爬22度坡”的物理规则，从出生点经真实坡道和连续平台到达第二个光源是合法的。
这也解释了为什么 P1/P2 不会把该点封掉：它并非仅靠高度跳变或分类盲区进入。

### 结论与撤回

- 能把该点强制改黑，但无法再称为纯几何通用修复；需要额外的平台/场地通行规则。
- 若把坡度阈值压到21.6度以下，会误伤用户明确要求保留的其他22度真实坡道，不采用。
- 最终恢复 `gen_pgm_from_stl.py` 为 M 版，AST检查通过；`/tmp` 输出和调试数组也恢复为 M。
- N/O及语义先验移出仓库，保存到 `/tmp/semantic_map_candidates/`。
- P1/P2脚本和中间数据仅保存在 `/tmp`，不作为仓库候选。
- 当前生效 `rmuc_2027.pgm` 始终未修改，仿真未重启。

### 未解决问题

需要用户明确一条可复用的通行定义，能够同时解释：
“第二个光源所在平台不可通行”与“其他22度坡道及其连接平台可通行”。
在该定义给出前，继续改法向、层高或连通面只会引入新的错误或隐性语义。

### 构建与 Git

未执行构建：只有离线 Python 实验，AGENTS.md 禁止未授权构建。
未执行 git add/commit/push。

### Final result

NEEDS_FIX：两种通用实验均未使目标点封禁，且精确STL证明该点存在合法连续坡道；
无效修改已清理，不能宣称目标问题已解决。


---

## 2026-11-18 续七：P 版局部悬空实体板占据判定（最终通用修复）

### User Intent / 关键澄清

用户指出：“可达”和“途中无障碍物”不是一回事；实体墙必须保持禁行，不能因为能从旁边洞或其他路径
到达其顶面就把墙刷白。不得使用光源、红蓝框或人工区域做语义特判。

### 正确修改边界

实体占据必须在分层洪泛之前确定。洪泛只能传播已经保留下来的驾驶层，不能反向证明实体墙可通行。

### 被否决的过滤实验

- P3：过滤所有近水平低矮实体板顶，删除46679个顶层，导致左翼、中央区、南洞全部断开。
- P4：给上方有朝下顶板且净空足够的洞内层增加豁免，仍删除45447个顶层；
  洞的低层虽保留但洪泛不可达，方案仍不可用。
- P1（非驾驶面阻挡）和P2（连续面ID）见续六，均未使目标墙格封禁，已撤回。

### 根因细化

普通可通行平台与目标墙板都有近水平顶面，不能全部过滤。
可复用几何区别是：目标墙板存在**悬空朝下底面**——底面明显高于同柱下层地面；
普通平台的实体底面通常与地面相接，不应被过滤。

### Modifier Changes（最终 P）

在每个5cm柱、每个候选层上增加局部判定：

1. 候选顶面近水平（平均 nz>0.99）。
2. 柱内存在更低的朝上面，且顶面与下层高度差不超过 BAND_HI=0.22m。
3. 柱内存在朝下实体底面，位于 base+0.02 与 L-0.03 之间，且距顶面不超过 BAND_HI。
4. 若上方另有朝下顶板且净空大于 BAND_HI，则属于洞内驾驶面，不删除。

满足悬空实体板条件时，在洪泛前删除该顶面。全部粒子仍保留用于碰撞带和立面判断；
没有使用光源坐标、地图区域、三角面编号或人工语义先验。

同时保留每个粒子的 nz 数组用于近水平/朝下面分类；M 的采样、坡度和洪泛规则不变。

### 两个 Gazebo 光源验收

- 洞 `pointlight (9.570770,2.708302)`：P=254，保持可通行。
- 墙 `pointlight_0 (8.250321,2.355789)`：P=0，成功封禁；M=254，人工原图=0。

### Auditor Review

- [x] 最终仅拒绝5217个悬空实体板顶层，远少于P3/P4的过度过滤。
- [x] 自由格163170，spawn可达163170/163170=100%。
- [x] 左翼、中央环、portal、门洞N、隧道S/N均reachable。
- [x] 南门塔、东六角塔、基地内室保持occupied/sealed。
- [x] P没有重新打开任何M黑格；相对M仅新增4978个封禁格。
- [x] 0.30m腐蚀后14个分量，spawn分量129645格；目标(15.5,6.4)、中央环、隧道S/N仍连通。
- [x] 南侧通道(9.4,2.75)距离场0.300m，北侧通道(18.6,13.25)0.350m。
- [x] 南洞ROI最大距离场0.500m且与spawn连通，北洞ROI最大0.472m且与spawn连通。
- [x] 光源标记点自身距墙0.150m，0.30m腐蚀后不可站；它是洞口边缘标记，不当作唯一通行中心线。
- [x] Python AST通过；确定性重跑SHA256与P候选一致：
  `d6e1a415a7e47ce94b31127706f903d6217b391c9a479bc998f7c9f1b0d89c7c`。
- [x] 对照图 `/tmp/compare_P5.png` 已生成并读取检查。

### Files

- `src/simulation/sentry_simulation/utils/gen_pgm_from_stl.py`
- `src/simulation/sentry_simulation/maps/rmuc_2027_regen_20261118_P.pgm`
- 备份 `/tmp/rmuc_2027_regen_keep_P.pgm`。

### Behavior preserved / 未解决

- 当前生效 `rmuc_2027.pgm` 未修改，未重启仿真。
- 无区域语义、无光源特判、无连续面ID复杂化。
- 之前截图中的A/C/D缺墙仍存在，不能宣称本版已修复那些区域；B区部分墙格恢复。
- 实际Nav2规划、ROGMap/local STVL与车辆过洞仍需激活后仿真回归。

### 构建与 Git

未执行构建：仅Python/PGM修改，AGENTS.md禁止未授权构建。
未执行任何git add/commit/push。

### Final result

PASS（P候选的通用洞墙判定与离线连通性检查）；仿真行为未验证。


---

## 2026-11-18 续八：P5 红框断墙、蓝框实体板与死端洞分析

### User Intent

- P5整体可接受，但红框墙体过离散且下段有断开。
- 新Gazebo点光源标记一个只有入口、没有出口、暂时没有进入价值的洞。
- 询问蓝框内新增黑色块的原因；完成后需自动打开PNG。

### 新光源与洞腔

最新 `/world/default/pose/info`：`pointlight=(10.448331,3.490728,2.0)`。

精确柱面：地面 -0.01750m、朝下顶板 0.21053m、顶板上表面 0.28237m。
净空=0.22803m，仅比 BAND_HI=0.22 多0.00803m，所以P5按几何规则打开。
这是局部净空结果，不代表有出口；死端是否有导航价值应另做支路/出口分析，不能用净空阈值代替。

### 红框断线分类

- 上方红框的斜向虚线主要继承自M；P5仅在其顶缘新增48个实体板过滤格。
- 下方红框新增断线包含171个洪泛不可达格、12个实体板过滤格和5个其他/闭运算格。
- 因此不是简单“粒子不够”或单一闭运算问题。

### 蓝框黑块实锤

蓝框新增黑块连通区域约 x[14.4,17.8], y[0.5,1.65]，共约1380格，其中1379格为P5悬空实体板过滤。

多处精确柱面一致：地面约 -0.076m、朝下底面 0.0137m、近水平顶面约 0.124m。
底面高于地面且顶/地面高差约0.20m，满足P5悬空实体板条件，因此形成连续黑色矩形；
不是显示错误或3x3闭运算随机产生。若该区域被认为应通行，则需要新的几何证据区分它与实体墙，
不能直接删除过滤结果。

### 方向性闭运算实验（全部未激活）

测试保留原黑格的水平/竖直/双斜向闭运算，长度3/5/7/9/11/13/15/17/21格：

- 长度11能连接下方红框部分断线，但上段仍有断点并出现星形/三角伪影。
- 长度15在 (12,8) 附近产生明显假斜墙，不能采用。
- 长度17和21把南洞、北洞及首个光源洞口封死，明确否决。
- 所有候选均未替换P5，未写入仓库地图。

### 当前状态与PNG

- P5仍是最新正式候选，生成器未因这些形态学实验修改。
- 最新分析图 `/tmp/P5_latest_analysis.png` 已生成、读取并在桌面用 DISPLAY=:1 自动打开。
- 当前生效地图和仿真未修改/重启。

### 未解决

上方斜墙离散和下方断线仍需按墙体几何连通关系修复，不能用大结构元素硬连。
死端洞的支路剪枝与蓝框是否符合比赛通行语义，需分别处理，不与实体板几何混为一谈。

### Final result

NEEDS_FIX（红框断线尚未解决）；蓝框黑块成因已确认，P5保持最新。


---

## 2026-11-18 续九：Q 版用户授权的死端洞封禁与离散墙线连接

### User Intent

用户明确授权：对指定“只有入口、没有出口、暂时没有进入价值”的洞直接特判封上，
并手动连接红框中的离散黑格。此任务不再要求这些两处修改具备自动泛化语义。

### Modifier Changes

以P5为基础，仅增加输出末端人工修正：

1. 无出口洞按实际朝下顶板投影封禁。选择质心位于 x[10.1,10.8], y[3.2,3.75], z[0.18,0.23]
   且 nz<-0.85 的三角面，共10张（128450-128453、221512-221517）。
   光栅化其XY投影，封禁71格；光源(10.448331,3.490728)由白变黑。
2. `MANUAL_WALL_LINES` 仅连接以下指定线段：
   - (9.95,9.95) -> (12.55,13.35)
   - (10.05,5.45) -> (10.25,5.20)
   - (10.25,5.20) -> (10.25,4.95)
   - (10.25,4.95) -> (10.45,4.75)
3. 所有修改与原黑格取并集，不删除原黑格；Q相对P5新增196个黑格。
4. 文件头明确这些为用户授权人工修正，不参与通用几何分类。

### 预览脚本错误与纠正

第一次预览的线段插值误用x0->y0/x1->y1，产生范围外假线，未写入生成器。
修正为标准x0->x1/y0->y1后重新生成；正式生成器输出与修正后的预览SHA256完全一致。

### Auditor Review

- [x] Python AST通过。
- [x] 正式生成器死端封禁71格、总新增196格，与预览一致。
- [x] Q自由格162974，spawn可达162974/162974=100%。
- [x] 0.30m腐蚀后14个分量，spawn分量129490格。
- [x] 左翼(5,5)距离场0.550m且连通；中央环1.450m且连通；目标0.743m且连通。
- [x] 南/北主通道(9.4,2.75)/(18.6,13.25)仍0.300m/0.350m且连通。
- [x] 第一个洞(9.57077,2.7083)保持白色；第二个光源实体墙(8.25032,2.35579)保持黑色。
- [x] 指定死端洞变为黑色，蓝框实体板区域未被额外修改。
- [x] 确定性重跑SHA256一致：`9f59f4ec9eb6708da97973722f74327c1055e6e5e2d2bd7f46f50bd6ec7d9233`。
- [x] `/tmp/Q_latest.png` 已生成、读取并在桌面自动打开。

### Files

- `src/simulation/sentry_simulation/utils/gen_pgm_from_stl.py`
- `src/simulation/sentry_simulation/maps/rmuc_2027_regen_20261118_Q.pgm`
- 备份 `/tmp/rmuc_2027_regen_keep_Q.pgm`。

### 未解决 / 构建 / Git

- 当前生效地图未替换，仿真未重启，实际导航仍需激活后回归。
- 先前其他区域的地图语义问题不因本次人工连线自动解决。
- 未执行构建：仅Python/PGM修改，AGENTS.md禁止未授权构建。
- 未执行任何git add/commit/push。

### Final result

PASS（Q候选指定封洞、墙体连接和离线主通道检查）；仿真行为未验证。


---

## 2026-11-18 续十：R 版人工修正的场地中心对称

### User Intent

用户指出不只是红框一侧需要处理：地图中心对称，对侧也必须执行相同墙线连接和死端洞封禁。

### 对称几何核实

采用场地中心 MAP_CENTER=(14,8)，变换为 (x,y)->(28-x,16-y)，不直接按PGM像素宽高镜像。

- 原死端洞光源 (10.448331,3.490728) 的对称点为 (17.551669,12.509272)，Q中该点为白色。
- 对称区域存在完全对应的10张朝下顶板三角面（128408-128411、160973-160978），
  高度与原侧一致，证明不能只按外观假定，已完成STL核实。
- 原上段墙线 (9.95,9.95)->(12.55,13.35) 的对称线为
  (18.05,6.05)->(15.45,2.65)，落在右下离散墙面上。
- 原下段短线的对称线落在右上离散墙面上。

### Modifier Changes

- `BASE_MANUAL_WALL_LINES` 保留原侧4段，`MANUAL_WALL_LINES` 自动加入其中心镜像，共8段。
- `BASE_DEAD_END_REGIONS` 的原侧区域自动镜像为 x[17.2,17.9], y[12.25,12.8]；
  原侧与镜像侧均按实际顶板投影封禁。
- 原侧与镜像侧封洞合计139格（部分投影与既有黑格重合）。
- R相对P5新增395格，Q->R新增199格；Q->R重新打开黑格数为0。
- 文件头更新为R并明确双侧人工修正不参与通用分类。

### Auditor Review

- [x] 原死端洞保持黑色；镜像死端洞由白变黑。
- [x] 右下镜像墙线末端(15.45,2.65)由白变黑，右上镜像线接入既有黑格。
- [x] R自由格162775，spawn可达162775/162775=100%。
- [x] 0.30m腐蚀后14个分量，spawn分量129301格。
- [x] 左翼0.550m、中央环1.450m、目标0.743m，均保持连通。
- [x] 南/北主通道仍0.300m/0.350m且连通。
- [x] Python AST通过；确定性重跑SHA256一致：
  `370d3dae411b2bc7c1b30996d2bdedde107c4d5fffdbaf47ef39817cbb8d49f3`。
- [x] `/tmp/R_latest.png` 已生成、读取并在桌面自动打开。

### Files

- `src/simulation/sentry_simulation/utils/gen_pgm_from_stl.py`
- `src/simulation/sentry_simulation/maps/rmuc_2027_regen_20261118_R.pgm`
- 备份 `/tmp/rmuc_2027_regen_keep_R.pgm`。

### 未解决 / 构建 / Git

- 当前生效地图未替换，仿真未重启，实际导航需激活后回归。
- 未执行构建：仅Python/PGM修改，AGENTS.md禁止未授权构建。
- 未执行任何git add/commit/push。

### Final result

PASS（R候选双侧人工修正和离线主通道检查）；仿真行为未验证。


---

## 2026-11-18 续十一：S 版连续高架通道地板恢复与真墙反例验收

### User Intent / Scope

用户确认 A、B 两洞都能通过，路线为 A -> pointlight_0 连接点 -> B；要求修改生成器，
不能直接用光源坐标或整框刷白。B 大黑矩形需要恢复，A 的真实洞口边界不能简单擦除。
本次只修改生成器并生成新候选，不替换生效地图、不重启仿真。

### 根因与位置澄清

- pointlight_0 是 A->B 的连接点，不是先前误框的窄顶板通道本身；B 是其右侧大区域。
- 连接点与 B 黑矩形属于同一连续平台顶面。R 的 `solid_top` 只看本格地面、悬空朝下底面
  和顶面，误把可从 A 连续驶上的高架通道地板当成不可踩的墙顶。
- A 的薄黑线来自真实洞口上沿立面落入 5cm 栅格碰撞带，不是同类假墙，保持不动。

### 被否决的中间实验

1. 只按近水平、相邻格 |ΔL|<=0.01m 传播洞内覆盖面豁免：B 打开，但原真墙及其对称侧
   也重新打开；R->候选新增白格4775个，拒绝。
2. 只增加“传播必须属于同一STL实体”：输出仍打开4775格，原真墙仍被打开，拒绝。
3. 路径追踪发现假种子 `(8.975,2.575)`：平台属于 component 1227，覆盖顶板属于
   component 2039；精确柱面检查在该格没有任何真实净空足够的上下覆盖位置。
4. 多实体混合在同一高度层时，另一实体的顶板仍能错误提供覆盖证据。最终要求覆盖种子
   必须是单一实体层，且朝下顶板也属于该实体。上述失败候选均未替换R或生效图。

### Modifier Changes

文件：`src/simulation/sentry_simulation/utils/gen_pgm_from_stl.py`

1. 用项目已有的 `trimesh` 对STL面做网格实体连接分组，粒子携带 component_id；未安装新依赖。
2. 实体板顶面先作为候选层保留，不再立即删除。
3. 覆盖种子只接受：近水平、单一实体层、同实体朝下顶板且净空大于 BAND_HI。
4. 从种子在同一STL实体内做四邻域连续面传播；相邻格 |ΔL|<=0.01m，且碰撞带必须为空。
5. 只有没有连续洞内驾驶面证据的实体板候选才删除；其余采样、碰撞带、坡/台阶判别、
   3x3闭运算和R版人工修正保持原样。
6. 修正门楣注释中的车高：按倾斜雷达碰撞盒实际最高点0.2137m，而非未计旋转的0.2025m。

### Files

- `src/simulation/sentry_simulation/utils/gen_pgm_from_stl.py`
- `src/simulation/sentry_simulation/maps/rmuc_2027_regen_20261118_S.pgm`
- 备份 `/tmp/rmuc_2027_regen_keep_S.pgm`
- R版生成器备份 `/tmp/gen_pgm_from_stl_R.py`
- 最终生成日志 `/tmp/gen_S_final.log`
- 对照图 `/tmp/S_latest.png`，已读取并在桌面自动打开。

### Behavior preserved

- 生效 `rmuc_2027.pgm` 未修改，R候选未覆盖，仿真未重启。
- A光源格保持白色，A真实边界 `(14.925,2.425)` 保持黑色。
- 原真墙 `(8.250321,2.355789)` 及对称点 `(19.749679,13.644211)` 均保持黑色。
- 两个人工封死洞及其镜像保持黑色。
- 相对R新增黑格数为0；没有重新打开原真墙或其他被封区域。

### Behavior intentionally adjusted

- B区域 `x[14.4,17.8], y[0.5,1.65]` 恢复1380格。
- 中心对称区域 `x[10.2,13.6], y[14.35,15.5]` 恢复1380格。
- R->S仅新增以上两块，共2760个白格；不使用光源坐标或区域特判来决定放行。

### Auditor Review

- [x] Python AST通过。
- [x] 完整重跑：约1900万粒子；恢复2758个候选顶层，最终拒绝2600个实体板顶层。
- [x] 自由格165535，occupied 23357；spawn可达165535/165535=100%。
- [x] 原真墙及其对称侧保持黑色；两个人工封死洞及镜像保持黑色。
- [x] 0.30m腐蚀后14个分量，spawn分量132163格；0.32m腐蚀后11个分量，spawn分量128489格。
- [x] 两种腐蚀半径下，A中心、连接点、B入口、B内部均与spawn连通，关键路径距离场均0.40m。
- [x] 目标 `(15.5,6.4)` 距离场0.743m且连通；原真墙距离场0且不可站。
- [x] 确定性完整重跑与S候选SHA256一致：
  `2eb0ed26b84e8e6a3474bfcae7313a4b708ea31f885c53c5ac91102cd43c7072`。
- [x] `/tmp/S_latest.png` 已生成、读取并在桌面自动打开。

### 未解决 / 构建 / Git

- 尚未激活S，未验证Nav2是否真正选择A->连接点->B，也未验证ROGMap/local STVL和车辆过洞。
- 离线自由格与距离场通过不等于整条三维轨迹或车辆仿真已通过。
- 未执行构建：AGENTS.md禁止未获用户明确许可的构建。
- 未执行任何git add/commit/push；生成器和地图所在目录存在既有未跟踪/修改文件，未擅自暂存。

### Final result

PASS（S候选的B连续平台恢复、原真墙反例及离线车宽连通性检查）；实际仿真行为仍待用户确认激活后回归。


---

## 2026-11-18 续十二：T 版两个洞内孤立采样伪黑格清除

### User Intent / Scope

用户指出红框中需要清除的是洞内一两个孤立黑格，不是横向墙；随后明确要求中心对称的另一个洞
也清除孤立点。先分析原因，再只处理指定孤立格，不扩大删除范围，不替换生效图或重启仿真。

### 原因核实

- 原侧目标 `(13.925,2.225)` 在R/S均为黑色，四/八邻域均为孤立单格，`levels_used=[None]`。
- 该格地面 `z≈-0.0514m` 与薄坡板 `z≈0.02m` 高差约0.074m，小于0.10m分层间隔，
  合并为 `L=-0.013408m` 的单一候选层。
- 一个薄板朝下底面采样点 `z=0.02919584m`，仅比最高驾驶点 `zhi=0.02829646m`
  高约0.00090m，触发碰撞带，导致唯一候选层被拒绝。不是横向墙、人工封墙或S连续面恢复造成。
- 镜像几何对应格 `(14.075,13.775)` 为白色，说明该伪黑对边界采样位置敏感。
- 另一洞实际孤立格为 `(14.075,14.125)`，同样是 `levels_used=[None]`，STL柱面也包含
  地面和薄坡板；其镜像 `(13.925,1.875)` 已为白色。两个清除目标不是互为镜像的坐标。
- 扫描发现的区域边缘两格黑块不属于本次洞内孤立点，不处理。

### Modifier Changes

文件：`src/simulation/sentry_simulation/utils/gen_pgm_from_stl.py`

- 版本改为T，新增 `MANUAL_FREE_CELLS=[(13.925,2.225),(14.075,14.125)]`。
- 在人工封墙和3x3闭运算之后，仅将这两个坐标格设为可通行，打印实际清除数。
- 这是用户明确授权的局部伪黑清理；粒子阈值、碰撞带、实体板规则和横向墙均不修改。

### Files

- `src/simulation/sentry_simulation/utils/gen_pgm_from_stl.py`
- `src/simulation/sentry_simulation/maps/rmuc_2027_regen_20261118_T.pgm`
- 备份 `/tmp/rmuc_2027_regen_keep_T.pgm`
- S版生成器备份 `/tmp/gen_pgm_from_stl_S.py`
- 最终日志 `/tmp/gen_T_final.log`
- 对照图 `/tmp/T_latest.png`，已读取并在桌面自动打开。

### Auditor Review

- [x] Python AST通过，完整生成打印 `manual isolated-cell cleanup: 2 cells`。
- [x] S->T仅新增两个白格，坐标与授权目标一致；新增黑格为0，其他像素未改变。
- [x] 两个几何镜像格保持白色，A上沿横墙、原真墙和人工封死洞保持黑色。
- [x] 自由格165537，occupied 23355；spawn可达165537/165537=100%。
- [x] 0.32m腐蚀后A中心、连接点、B入口和内部仍与spawn连通，距离场均为0.40m。
- [x] 两个被清理格的距离场分别为0.20m和0.05m，仍小于0.32m；不把格点清白误称为车辆中心可站。
- [x] 确定性完整重跑与T候选SHA256一致：
  `03aacaa121e33ee3d3f607cafc577f636a5646c6b970176061dc60372a6ceb17`。

### 未解决 / 构建 / Git

- 当前生效地图未替换，仿真未重启；Nav2、ROGMap/local STVL和车辆过洞尚未回归。
- 清理孤立格不等于车辆中心可以直接放在该格；不为追求格点可站继续删除周边真实边界。
- 未执行构建：AGENTS.md禁止未获用户明确许可的构建。
- 未执行任何git add/commit/push。

### Final result

PASS（T候选仅清除两个授权孤立格且其他地图行为保持不变）；实际仿真行为仍待激活后验证。


---

## 2026-11-18 续十三：U 版横墙间竖向短黑段清除

### User Intent / Scope

用户纠正T版目标：需要处理的是上、下横墙之间夹住的竖直黑格，这些格子经膨胀后会阻断通道，
不只是孤立单格。要求原侧与中心对称侧一起处理，横向墙不能删除。本次保留T已授权的两格清理，
新增竖段清理，生成U候选，不替换生效图或重启仿真。

### 精确目标与边界

通过逐行横向连续长度检查，区分竖向突出格与横向墙整行：

- 原侧 `x=13.925`：清除 `y=1.675,1.725,1.775`，共3格。
- 镜像侧 `x=14.075`：清除 `y=14.175,14.225,14.275,14.325`，共4格。
- 原侧横墙 `y=1.475,1.525,1.575,1.625` 每行横向连续59格，全部保留。
- 镜像侧横墙 `y=14.375,14.425,14.475,14.525` 每行横向连续59格，全部保留。
- 区域边缘其他黑块及孤立点不因本次规则自动清除。

### Modifier Changes

文件：`src/simulation/sentry_simulation/utils/gen_pgm_from_stl.py`

- 版本改为U，在 `MANUAL_FREE_CELLS` 中追加上述7个竖段格。
- 输出日志改为 `manual corridor-cell cleanup`，本次共清理9格（T版2格+新增7格）。
- 清除仍只在人工封墙和闭运算之后执行；通用粒子、碰撞带和实体板规则不变。

### Files

- `src/simulation/sentry_simulation/utils/gen_pgm_from_stl.py`
- `src/simulation/sentry_simulation/maps/rmuc_2027_regen_20261118_U.pgm`
- 备份 `/tmp/rmuc_2027_regen_keep_U.pgm`
- T版生成器备份 `/tmp/gen_pgm_from_stl_T.py`
- 最终日志 `/tmp/gen_U_final.log`
- 对照图 `/tmp/U_latest.png`，已读取并在桌面自动打开。

### Auditor Review

- [x] Python AST通过，完整生成打印 `manual corridor-cell cleanup: 9 cells`。
- [x] T->U仅新增上述7个白格，新增黑格为0；没有扩大删除范围。
- [x] 原侧和镜像侧所有横向墙整行与T逐格一致。
- [x] 原侧竖段位置最大距离场由0.30m提高到0.40m，0.32m包络由不通过变为通过。
- [x] 镜像侧竖段位置最大距离场由0.25m提高到0.35m，0.32m包络由不通过变为通过。
- [x] A中心、连接点、B区域保持可通行，原真墙保持黑色。
- [x] 自由格165544，occupied 23348；spawn可达165544/165544=100%。
- [x] 确定性完整重跑与U候选SHA256一致：
  `2db108f56f2ebbc7c412cc718a704ab590495bde1858b4659863f8dad50f59fc`。

### 未解决 / 构建 / Git

- 当前生效地图未替换，仿真未重启；真实Nav2规划、ROGMap/local STVL及车辆过洞仍待回归。
- 本次是用户明确授权的竖段语义修正，未把该局部处理泛化为自动删除所有竖向黑格。
- 未执行构建：AGENTS.md禁止未获用户明确许可的构建。
- 未执行任何git add/commit/push。

### Final result

PASS（U候选精确清除两侧竖段、横墙保持不变且0.32m包络检查通过）；实际仿真行为未验证。


---

## 2026-11-18 续十四：V 版补清下方剩余两格

### User Intent / Scope

用户在 `/tmp/U_latest.png` 中指出下方仍有两格未清。仅补清这两格，保留上下横墙及U版全部其他修改，
生成V候选，不替换生效图或重启仿真。

### 目标确认

- 新增清除 `(14.075,13.625)`、`(14.075,13.675)`，横向连续长度均为1格。
- 下方横墙 `y=13.475,13.525,13.575` 保留；上方横墙 `y=14.375～14.525` 同样保留。
- 两格的中心对称对应位置 `(13.925,2.375)`、`(13.925,2.325)` 原本已是白色。

### Modifier Changes / Files

- `src/simulation/sentry_simulation/utils/gen_pgm_from_stl.py`：版本改为V，向
  `MANUAL_FREE_CELLS` 追加上述两格；输出阶段累计清理11格（U版9格+本次2格）。
- `src/simulation/sentry_simulation/maps/rmuc_2027_regen_20261118_V.pgm`
- 备份 `/tmp/rmuc_2027_regen_keep_V.pgm`；U版生成器备份 `/tmp/gen_pgm_from_stl_U.py`。
- 日志 `/tmp/gen_V_final.log`；对照图 `/tmp/V_latest.png` 已读取并在桌面自动打开。

### Auditor Review

- [x] Python AST通过，完整生成打印 `manual corridor-cell cleanup: 11 cells`。
- [x] U->V仅新增上述两个白格，新增黑格为0；上下横墙整行逐格一致。
- [x] 原侧通道最大距离场保持0.40m；镜像侧由0.35m提高到0.40m，均通过0.32m包络检查。
- [x] 自由格165546，occupied 23346；spawn可达165546/165546=100%。
- [x] 确定性完整重跑与V候选SHA256一致：
  `2a1ebe0e6ed407552ea68d5b024f8c1b1259df7261e626637be96d5f555990a4`。

### 未解决 / 构建 / Git

- 生效地图未替换，仿真未重启；Nav2、ROGMap/local STVL和车辆过洞仍未回归。
- 未执行构建：AGENTS.md禁止未获用户明确许可的构建。
- 未执行任何git add/commit/push。

### Final result

PASS（V候选补清指定下方两格、横墙不变且双侧0.32m包络检查通过）；实际仿真行为未验证。


---

## 2026-11-18 续十五：V 候选激活与仿真启动方向验收

### User Intent / Scope

用户确认V整图可用，要求开启仿真，并提醒PGM与Gazebo可能存在方向翻转。此次先核对坐标，再备份并激活V，
启动后验证实际ROS地图方向和运行健康；不额外翻转地图，不发送导航目标。

### 坐标与部署检查

- Gazebo模型位姿无旋转，模型平移与生成器一致；PGM按ROS标准以顶行对应较大的world y。
- `rmuc_2027.yaml`：resolution=0.05、origin=[0,0,0]、negate=0，无额外旋转/偏移。
- install中的PGM/YAML均为指向src生效文件的符号链接，不需要构建或另拷install地图。
- 因此不再翻转V；仅凭图像视觉方向做二次翻转反而会破坏已建立的坐标关系。

### 激活与备份

- 旧生效图备份：`/tmp/rmuc_2027.pgm.before_V_20261118_052323`。
- 已将 `rmuc_2027_regen_20261118_V.pgm` 复制为生效 `maps/rmuc_2027.pgm`。
- 生效SHA256：`2a1ebe0e6ed407552ea68d5b024f8c1b1259df7261e626637be96d5f555990a4`。
- 旧仿真任务已停止，新任务 `bash-hkwx7r4l` 正在运行。
- 启动日志：`/tmp/bit_sim_20261118_052346.log`。

### Runtime Auditor Review

- [x] IMU初始化100%，GICP三窗口定位确认，Nav2 localization/navigation均 `Managed nodes are active`。
- [x] `/map_server`、`/planner_server`、`/controller_server` lifecycle均为active[3]。
- [x] 实际订阅ROS `/map`：583x324、resolution≈0.05、origin=(0,0)、frame=map。
- [x] 将 `/map` 按ROS左下角起始索引与V逐格比较，mismatch=0，证明实际加载无上下翻转。
- [x] Gazebo真值通过桥接后的实际ROS话题 `/sim/ground_truth/odom` 读取：
  `(21.9904327,6.0046464,0.0478081)`，出生区域为自由格。
- [x] Gazebo仿真时钟运行，RTF≈1.0017，Gazebo和RViz GUI窗口存在。
- [x] 当前仅一个仿真后台任务，无重复启动。

### 未解决 / 构建 / Git

- 本次只完成激活、启动、地图方向和基础健康验收，未发送目标，未做A->连接点->B导航/过洞回归。
- 未执行构建：AGENTS.md禁止未获用户明确许可的构建；本次激活的是PGM数据文件。
- 未执行任何git add/commit/push。

### Final result

PASS（V已激活，仿真与Nav2健康，实际ROS地图逐格无翻转）；导航和车辆过洞仍待后续目标回归。


---

## 2026-11-18 续十六：V 仿真当前停车与定位恢复死锁诊断

### User Intent / Scope

用户报告车辆刚才在当前位置发生问题，要求查看现场。仅诊断，不重启、不归位、不改代码或地图。

### 现场证据

- Gazebo真值约 `(21.630175,10.984190,0.021992)`，线速度为0；V图该格为254自由格。
- `/odom` publisher count=0，`/cmd_vel_nav`、`/sim/cmd_vel`无新消息，TF也无新动态帧；车辆不是在正常执行控制。
- 雷达左前点云约10Hz，IMU约200Hz，传感器仍在供数；`cloud_registered_full`仍由laserMapping发布。
- Point-LIO已触发至少4次HotRestart。日志均为 `tf_starved=1`，随后
  `TF stale (GICP searching); freezing filter until fresh TF`，滤波器无限期等待。
- GICP最初因连续大跳变拒绝而tracking-lost，之后进入MULTI_GUESS。当前提示中心长期为
  `(23.3753,3.10261)`，半径3.5m、retry=0；真值距该中心8.072m，不在搜索窗内。
- 规划器后续把起点当作 `(21.674,5.038)`，与真值相差约5.95m；ROG反复报时间戳错配、
  Odom below virtual ground和out-of-map reset，地图中心滑动是错误定位的下游结果，不是车辆真在地下。

### 代码根因

1. `gicp_ros_interface.cpp:913` 只在INITIALIZING/CONVERGING且未 localized 时检查180s超时。
2. 搜索/质量/稳定性失败会在 `:1347` 等分支设回UNINITIALIZED，于是超时检查被跳过；
   `hint_expand_factor` 只在超时分支 `:947` 增加，因此日志一直retry=0、half=3.5m。
3. 被接受但未通过后续稳定验证的候选还会在 `:1132` 重置 `reloc_start_time_`，进一步延后扩窗。
4. Point-LIO在 `laserMapping.cpp:1048-1057` 等fresh TF，在 `:1817-1821` 设置冻结；
   没有超时退出或独立全图恢复路径。错误提示窗与无限冻结互相等待，形成恢复死锁。

### 与V地图的关系

- V激活时已通过ROS `/map` 全格一致性检查，不存在上下翻转。
- 本次真值格也是自由格；当前停车主因不是PGM禁行、地图反向或Gazebo物理卡墙。
- 日志早期确有轨迹碰撞/validation拒绝，但当前无odom、无速度、TF断链是更上游的失效。

### 建议修复顺序

1. GICP超时扩窗必须覆盖UNINITIALIZED及长搜索失败循环，不能只在INITIALIZING/CONVERGING检查。
2. 将搜索episode计时与“候选被暂时接受”解耦；只有稳定验证通过才重置恢复进度。
3. Point-LIO冻结必须有明确超时和退出策略；不能无限等一个永远出不来的fresh TF。
4. 不建议只再次调用 `/gicp_recall` 或继续改PGM：当前提示中心仍错误，recall会重复同一失败路径。

### Files / 构建 / Git

- 现场图 `/tmp/current_failure_pose.png` 已读取并在桌面自动打开。
- 日志 `/tmp/bit_sim_20261118_052346.log`。
- 未修改代码或地图，未重启仿真；未执行构建或任何git写操作。

### Final result

NEEDS_FIX（GICP提示窗/超时状态机与Point-LIO无限冻结造成定位恢复死锁）；V地图方向及该真值格本身无异常。


---

## 2026-11-18 续十七：GICP 提示窗恢复死锁修复

### User Intent / Scope

用户要求修改当前定位恢复死锁。修复GICP状态机，保持真机默认路径及Point-LIO安全冻结语义，
不在未验证恢复前让错误位姿直接驱动车辆。未获构建许可，不执行编译或重启。

### Modifier Changes

文件：`src/perception/icp_relocalization/src/gicp_ros_interface.cpp`

1. `retry_on_timeout=true` 的仿真恢复路径，超时检查增加UNINITIALIZED；失败搜索返回该状态后
   仍可执行超时扩窗。真机默认 `retry_on_timeout=false` 仍只检查INITIALIZING/CONVERGING。
2. 完整提示窗被拒绝时，在仿真恢复路径立即递增 `hint_retry_count_`，下一次搜索扩大窗口，
   不再无限循环 `retry=0`。
3. 候选接受后仍给稳定验证新的计时窗口，但未通过稳定验证不会清零扩窗进度；只有稳定验证
   成功才清零 `hint_retry_count_`。
4. Point-LIO仍等待有效TF，不贸然解除冻结或注入默认错误位姿。

文件：`src/simulation/sentry_simulation/test/test_simulation_contract.py`

- 新增 `test_gicp_hint_recovery_expands_after_failed_window` 静态回归契约，检查UNINITIALIZED
  超时覆盖、完整失败窗扩窗及稳定成功后重试清零。

### 备份与检查

- 原文件备份 `/tmp/gicp_ros_interface_before_hint_fix.cpp`；测试文件备份
  `/tmp/test_simulation_contract_before_hint_fix.py`。
- 与修改前备份逐段比较：17 insertions、4 deletions，没有整文件逻辑重写；原CRLF格式保留。
- 相关静态契约测试及既有ICP配置测试通过；最终与ROG包络测试合计3项均OK。
- 未执行C++构建：AGENTS.md要求先取得用户明确许可，因此尚未验证编译和运行时行为。

### Final result

PASS（源码修改与静态回归契约）；实际编译、GICP扩窗恢复和Point-LIO解冻仍需授权后仿真回归。

---

## 2026-11-18 续十八：ROGMap 固定场地包络与框外硬拒绝

### User Intent / Scope

用户以RViz红框粗略标出场地包络，要求框外全部设为墙，框内保持现有地图行为。
实际采用固定ROGMap场地边界，不裁改PGM有效区域，不把框内UNKNOWN全部改成障碍，不修改真机配置。

### Modifier Changes

文件：`src/simulation/sentry_simulation/config/nav2_sim.yaml`

- `rog_map.map_size`: `[28.0,16.0,3.0]`。
- `rog_map.fix_map_origin`: `[14.0,8.0,0.0]`。
- `rog_map.map_sliding.enable`: `false`，不再随里程计滑动局部地图。
- `projection.unknown_as_occupied` 保持 `false`，框内UNKNOWN语义不变。
- `cloud_filter.enable` 保持 `false`，不额外删除点云，不改射线、坡/台阶、膨胀或PGM参数。

越界由现有查询适配器硬拒绝：`worldToMap=false`、`isFree=false`、`value=254` 和 `OUT_OF_MAP`。
因此不需要把框内UNKNOWN统一改成障碍，也不需要伪造墙点云。

文件：`src/simulation/sentry_simulation/test/test_simulation_contract.py`

- 新增 `test_rog_map_uses_fixed_arena_envelope`，固定以上配置并约束UNKNOWN/点云过滤行为不变。

### 备份与检查

- 原配置备份 `/tmp/nav2_sim_before_arena_bound.yaml`。
- YAML解析通过；网格为 `[561,321,61]`，共10,984,941个体素。
- 按奇数格计算的实际边界约为 `x[-0.025,28.025]`、`y[-0.025,16.025]`、
  `z[-1.525,1.525]`，覆盖用户红框对应的完整场地。
- 与GICP相关的3项静态测试全部OK；测试文件AST通过，YAML/测试diff check通过。

### 未解决 / 构建 / 部署

- 固定图体素数约为原10x10滑动图的4.46倍，启动后需观察内存、Projection耗时和RTF。
- 当前仿真未重启，运行实例仍使用旧配置；GICP C++修改也尚未编译。
- 未执行构建或任何git写操作；需要用户明确授权构建后再重启验证框外硬拒绝和定位恢复。

### Final result

PASS（固定包络配置、框外查询语义及静态测试）；实际ROGMap显示、性能和规划行为未做运行时验证。


---

## 2026-11-18 续十九：全场禁行边界移至 map 查询层并补鲁棒性测试

### User Intent / Scope

用户要求修复固定 ROGMap 后车辆在场地内却被判越界的问题并构建。根因是 `fix_map_origin=[14,8,0]` 实际位于 `camera_init`，而 `[14,8]` 是 `map` 系场地中心；非恒等 TF 下，场地内点被变换到局部图边界外。

本次将全场禁行职责移到规划查询适配器的 `map` 系，恢复原有局部滑动 ROGMap，不修改 Point-LIO、GICP、控制器或 PGM。

### Modifier Changes

文件：
- `src/navigation/minco_planner/include/minco_core/components/map_query_adapters.hpp`
- `src/navigation/minco_planner/src/minco_core/components/map_query_adapters.cpp`
- `src/navigation/minco_planner/include/minco_core/components/planner_mode_context.hpp`
- `src/navigation/minco_planner/src/minco_core/components/planner_mode_context.cpp`
- `src/navigation/minco_planner/src/minco_core/minco_planner.cpp`
- `src/navigation/minco_planner/test/test_frame_aware_rog_query.cpp`（新增）
- `src/navigation/minco_planner/CMakeLists.txt`
- `src/navigation/minco_planner/package.xml`
- `src/navigation/minco_planner/README.md`
- `src/simulation/sentry_simulation/config/nav2_sim.yaml`
- `src/simulation/sentry_simulation/test/test_simulation_contract.py`

关键行为：
1. `FrameAwareRogQuery` 新增默认关闭的 `priormap.arena_boundary`，边界直接以 planning/map 系 `min_xy/max_xy` 判断，再做 `map→camera_init` 转换和局部 ROGMap 查询。
2. 仿真启用 `[0,0]` 至 `[28,16]` 的全场边界。框外 `worldToMap=false`，ESDF/query 返回 `OUT_OF_MAP`；非法或非有限边界参数 fail-closed。
3. 默认关闭时保持旧行为，真机未新增开启配置；EXPLORATION 路径不变。
4. 局部 ROGMap 恢复 `map_size=[10,10,3]`、`fix_map_origin=[0,0,0]`、`map_sliding.enable=true`，不再把局部占据存储误作全局场地边界。
5. 新增真实 C++ 行为测试，而非只检查 YAML：非恒等 TF 下 `(21.97,6.04)` 可查；`(28.1,6.04)` 即使转换后仍在局部 raw map 内也被全场边界拒绝；默认关闭兼容；非法边界 fail-closed。

### 备份

- `/tmp/map_query_adapters_before_arena.{hpp,cpp}`
- `/tmp/planner_mode_context_before_arena.{hpp,cpp}`
- `/tmp/minco_planner_before_arena.cpp`
- `/tmp/nav2_sim_before_arena_query_fix.yaml`
- `/tmp/minco_cmake_before_arena.txt`
- `/tmp/minco_package_before_arena.xml`

### Auditor Review / 构建与测试

- 三项仿真静态契约测试通过，包括更新后的 `test_arena_envelope_is_in_planning_frame`。
- YAML 与 Python AST 通过。`git diff --check` 受仓库既有 CRLF 行尾噪声影响，未做整文件换行重写；已用 `--strip-trailing-cr` 对关键文件逐一审计差异。
- 构建命令：`colcon build --packages-select minco_planner sentry_simulation`，两包通过；仅有既有 ROGMap 头文件警告。
- 后续测试装配修正后 `colcon build --packages-select minco_planner` 通过。
- `colcon test --packages-select minco_planner` 最终 4/4 C++ 用例通过，`colcon test-result` 汇总 0 error / 0 failure。
- 第一次测试运行未进入用例：交互环境 MVS 旧 libusb 导致 PCL `libusb_set_option` 符号缺失；使用与仿真启动脚本一致的干净环境解决，未修改系统库。
- 测试初版将 TF 父子帧写反，前置校验和逆变换数值定位后修正测试装配；没有为通过测试而放宽生产边界判断。

### 未解决

- 编译和单元测试已通过，但新二进制的仿真启动、实际局部路径生成、框外拒绝与完整导航仍需运行时回归。
- `/odom` publisher=0 是独立问题，本次未修改。

### Final result

PASS（查询层修复、构建及非中心/非恒等TF单元测试）；仿真端到端结果待续。


### 运行时回归追加（日志 `/tmp/bit_sim_20261118_083027.log`）

- 新实例正常完成 IMU 100%、GICP `Localization confirmed` 和 Nav2 `Managed nodes are active`。
- 实际加载 `map_sliding_en:1`、局部图 `[10.05,10.05,3.05]`；V 地图 `/map` 与源 PGM 全格比较 `mismatch=0`。
- 同一目标 `(17.5664,14.0681)` 前半段不再出现局部种子越界，规划起点由 `(21.981,6.067)` 连续移动，Gazebo 真值车从 `(21.998,6.005)` 行至 `(20.921,11.529)`，证明非中心车辆的 map→camera_init 查询修复生效。
- 但动作最终 `ABORTED`。行驶中 GICP 连续拒绝 >0.1m 跳变并回退 UNINITIALIZED，规划位姿随后冻结在 `(21.440,8.238)`；Point-LIO 后续以 `tf_starved=1` 热重启并等待新 TF。此后才再次出现局部种子/TF/odom timeout，属于定位失效下游，不是全场矩形把该场地内点拒绝。
- `/odom` publisher 仍为 0，本次未修改该独立链路。
- 因此运行时全场边界修复得到前半段实证，但完整导航不通过；剩余阻塞是既有 GICP/LIO 定位恢复链，而不是继续调整 PGM 或 arena 矩形。
- 全量 `test_simulation_contract` 另有10个旧断言失败（2027世界、低构型雷达、独立Point-LIO进程、旧地形/ICP参数和CRLF脚本），本次未顺手改写；本次相关3项契约和4项C++行为测试均通过。

### Runtime final result

NEEDS_FIX（构建、单元测试和非中心查询修复通过；完整导航因既有定位恢复链失败而ABORTED）。


---

## 2026-11-18 续二十：首次漂移同步数据回归（只采集分析，无代码/参数修改）

### User Intent / Scope

用户要求重开仿真、发送一个目标、记录数据并从证据分析反复漂移，明确禁止假定。本次仅使用最新已构建工作区运行和 `/tmp` 记录器，不修改生产代码、地图或参数，不执行构建或任何 Git 写操作。

### Data artifacts

- 仿真日志：`/tmp/bit_sim_20261118_083741.log`
- 原始 rosbag：`/tmp/bit_drift_20261118_083822/bag`（约251 MiB，已正常停止）
- 同步 CSV：`/tmp/bit_drift_20261118_083822/{ground_truth,lio,cloud,cmd_vel}.csv`
- 从原始 `/tf` 恢复的 GICP 位姿：`tf_camera_init.csv`
- 真值/LIO/GICP 时间对齐结果：`aligned_pose_error.csv`
- 本次目标仍为 `(17.5664,14.0681)`；action 最终 `ABORTED`。

### Evidence

1. GICP 实际 TF 是 `pcd_map→camera_init`，静态 `map→pcd_map` 为恒等；初版记录器只筛 `map→camera_init` 因而不适用，已从原始 bag 恢复正确 TF，未用空 CSV 推断 TF 不存在。
2. 首次三次拒绝发生在运动约 `67.4s` 后，修正量为 `0.173944/0.215848/0.170858m`，质量门已通过，但固定 `max_translation_jump=0.1` 拒绝；第三次触发 UNINITIALIZED。配置 `alignment_frequency=5Hz`，0.2s 周期内车辆运动量本身即可超过0.1m。
3. 首次拒绝前点云充足：`67.5s` 原始10626点、高度过滤10594点、ROI 10419点；不是空点云或高度裁空。LIO roll/pitch 与真值坡面姿态基本一致，合成全局姿态误差约毫米级至0.003rad量级。
4. 不能据此宣称 LIO 完全正常。合成全局 XY 误差由约0.128m 增至首次拒绝时0.236m；独立相对位移指标也显示 LIO 平移误差增长。配置 `extrinsic_T=[0,0,0]`，不是已配置 IMU 杆臂可解释的量。最佳额外时间偏移拟合0.15s 后 XY 分量 RMS 仍约0.126m，不能仅归因于时间戳偏移。
5. GICP 最后一帧 TF stamp 为 `68.353s`；之后 Point-LIO 继续局部递推，导航发生 TF 时间外推并 ABORTED。TF 断供后的二次失控与首次拒绝应分开分析。
6. 本论 `cloud_registered_full` 高度未复现此前 `-52m`：全程原始 z 范围约 `[-1.136,3.653]m`。首次 ROI=0 在 `83.5s`，原始13766点、高度过滤13758点，但所有 x 均小于约-8.05m，属于横向 ROI 裁空而非高度裁空，是 TF 断供后局部坐标继续漂走的后续症状。
7. Point-LIO 后续以 `tf_starved=1` 热重启并“freezing filter until fresh TF”；GICP 又依赖 Point-LIO 点云搜索，日志随后反复出现 `src_pts=0`、无候选、扩大 hint、再次热重启。该循环依赖是恢复链的独立缺陷，不应与首次跳变门限混为一个根因。

### Missing evidence / boundary

- 现有 LOCALIZED 日志只打印拒绝修正量，不打印被拒绝候选的完整6DOF；`results.enable=false`。因此可确认“质量通过的候选被固定门限拒绝并直接造成 TF 断供”，但不能从本轮数据证明每个候选都是正确修复。
- 若实施修复，需先补低频候选位姿/真值对照或启用现有结果记录，再针对运动量感知的跳变校验和恢复循环依赖分别回归；不能仅靠放大阈值宣称根因已闭环。

### Final result

NEEDS_FIX（数据采集与因果顺序已验证；完整导航失败，生产代码本轮未修改）。


---

## 2026-11-18 续二十一：外围墙、候选判别与版本污染审计

### 外围地图修改

- 文件：`src/simulation/sentry_simulation/maps/rmuc_2027.pgm`（嵌套 simulation 仓库）。
- 备份：`/tmp/rmuc_2027_before_perimeter_walls.pgm`；预览：`/tmp/rmuc_2027_perimeter_walls.png`。
- 四边最外2格（0.10m）全部写为黑色障碍。共改变3506格，边界外区域无改动，内部像素逐项保持一致。
- 新实例 `/map` 与源 PGM 翻转后逐格一致（mismatch=0），最外2格3612个单元全部为 lethal。
- 旧白格现墙格目标 `(22.0,0.05)`：实际 FSM 的 SMAC2D 明确报告 `goal_cost=254` 并持续拒绝，没有进入 MINCO 优化。场内 `(17.5664,14.0681)` 仍能正常搜索并优化。
- `createPlan()` action 返回的两点 Path 是 `minco_planner.cpp:931-956` 的 Nav2 调试占位，不是实际 MPC 轨迹，不能用它判定外围封锁失效。

### 候选数据补充

- 数据：`/tmp/bit_drift_20261118_084544`、`/tmp/gicp_sim_candidate_run3.csv`、日志 `/tmp/bit_sim_20261118_084527.log`。
- 被拒大跳变候选并非全都正确：30.5/31.7/33.7/34.5s 候选减小真值误差，30.9/32.9s 候选增大误差。因此不能仅放大 `max_translation_jump` 后全部接受。
- 临时 `results.enable` 已恢复 false；未改生产 C++。

### 版本审计（只读）

- 顶层状态显示808文件、约263万行等量增删，主要是 `i/lf,w/crlf` 行尾污染，不是等量功能改写。
- `git diff --ignore-cr-at-eol` 后，顶层实际功能差异为26个文本文件+simulation gitlink，约1219行新增，集中于 MINCO、Point-LIO 热重启和 GICP 恢复。
- simulation 是独立嵌套仓库：另有13个 tracked 文件修改和一批2027地图、车模、实验生成器/候选PGM等 untracked 资源；只看顶层 diff 会漏掉这些变化。
- 原始仿真 `enable_continuous_relocalization=false`，GICP 只做初始定位；当前启用5Hz连续重定位，并叠加0.1m跳变拒绝、超时重试、提示窗和Point-LIO热重启。当前TF断供、候选振荡和热重启循环属于新增恢复链，不是原始配置行为。
- launch 会在 `icp.enable=true` 时强制覆盖 `hot_restart.enable=True`，所以仅改 `point_lio_sim.yaml` 的 false 不能完成恢复链A/B回退。
- 原始规划没有朝向包络、prior ESDF、wedge等附加拿验/恢复层；这些层可减少碰撞但也增加硬拒绝与状态交互。原始测试还使用不同地图和车模，不能把“原版正常”直接当成同条件对照。

### 建议的回退边界

1. 第一阶段只关闭连续GICP、retry/odom看门狗、hint和launch注入的hot_restart，保持2027地图、低构型车模、真实yaw、规划器及外围墙不变，用同目标A/B验证。
2. 若定位恢复后仍有轨迹问题，再单独关闭 `trajectory_validation.envelope_aware` 与 `prior_esdf_weight`，不要和定位回退同时进行。
3. 不整库 reset：会删除用户要求的2027地图/低构型车模以及已验证的map系全场边界修复。
4. 本续仅完成审计与建议，尚未执行上述A/B回退；未执行构建。

### Final result

NEEDS_FIX（外围墙验证通过；导航定位恢复链仍需定向回退对照，未宣称整库回退已执行）。


---

## 2026-11-18 续二十二：定向关闭新增定位恢复链并做同目标 A/B

### User Intent / Scope

用户确认采用定向回退而非整库回退：只恢复最初“GICP 初始定位一次、之后由 Point-LIO 持续递推”的仿真工作方式。保留2027地图、外围墙、低构型车模、真实 yaw、map 系 ROGMap 边界修复和全部规划参数，不同时关闭轨迹包络或 prior ESDF。

### Modifier Changes

- `src/simulation/sentry_simulation/config/gicp_sim.yaml`
  - `enable_continuous_relocalization: false`
  - `retry_on_timeout: false`
  - `odom_timeout_seconds: 0.0`
  - `multi_guess.hint_radius_xy: 0.0`
  - 保留 GICP 初始定位、先验 PCD、初始位姿保护及质量阈值。
- `src/simulation/sentry_simulation/launch/simulation.launch.py`
  - 有可用先验 PCD 时仍传入其路径和 `map_frame`，但显式覆盖 `hot_restart.enable=False`，避免 launch 将 Point-LIO 热重启强制打开。
- 备份：`/tmp/gicp_sim_before_localization_ab.yaml`、`/tmp/simulation_launch_before_localization_ab.py`。

### Static Checks

- `/usr/bin/python3` YAML 解析和四项参数断言通过；launch Python AST 通过，热重启覆盖断言通过。
- install 中两个配置路径均直接解析到上述 src 文件，因此本阶段不需要构建。
- 默认 `python3` 缺少 `yaml` 模块，已改用系统 `/usr/bin/python3`；不是配置解析失败。
- 未执行构建，因为本次仅修改 YAML/launch 且 AGENTS.md 禁止未授权构建；未执行任何 Git 写操作。

### Runtime Verification

待本次仿真启动和同目标 `(17.5664,14.0681)` 数据采集后追加；必须同时确认 IMU 100%、GICP `Localization confirmed` 和 Nav2 `Managed nodes are active`，并检查持续重定位拒绝、热重启、TF 断供及真值误差。

### Final result

NEEDS_FIX（定向配置回退与静态检查完成，完整导航运行时结果待验证）。


### 续二十二运行时结果（日志 `/tmp/bit_sim_20261118_085707.log`）

- 数据目录：`/tmp/bit_localization_ab_20261118_085707`，含同步 CSV、403MiB rosbag 和 `aligned_pose_error.csv`。
- 启动三项锚点均满足：IMU 100%、GICP `Localization confirmed`、Nav2 `Managed nodes are active`。
- launch 实际生成的 Point-LIO 参数文件明确为 `hot_restart.enable: false`。全日志无 `Reject large jump`、`HotRestart`、`tf_starved`、TF 外推或 `src_pts=0`；持续重定位拒绝和热重启断供不再发生。
- 同一目标 `(17.5664,14.0681)` 动作报告 `SUCCEEDED`，但这是错误定位下的假成功：成功时刻地图估计 `(17.6493,13.6750)`，距目标0.402m；真值 `(20.2245,11.3572)`，距目标3.797m，全局XY误差3.465m。
- 记录段全局XY误差从0.139m增长，最大4.792m；误差方向并非固定小偏置。点云 `roi_count` 最小1454、无0点云，最终恢复到14011，因此不能归因于全程空点云。
- 结论：定向回退消除了新增恢复链的TF断供，但未解决Point-LIO/传感器数据链本身的漂移。不能继续把主要问题归结为0.1m GICP门限，也不能把action成功当作导航验收通过。

### 续二十二最终结论

NEEDS_FIX（恢复链A/B完成且日志症状符合配置，但真值导航失败；下一阶段保持车模与定位配置，只切回rmuc_2026做场地对照）。


---

## 2026-11-18 续二十三：北极熊原始 rmuc_2025 车栈基线

### User Intent / Scope

用户澄清“最早的地图”是北极熊配套仿真自带的 `rmuc_2025`，不是北理 `rmuc_2026`。本次启动 `/home/gwood/ros2_ws` 的原始 `rmu_gazebo_simulator` 和 `/home/gwood/pb_nav_ws` 的原始导航，检验原车原场地是否也有严重Point-LIO漂移；不修改两个原始工作区源码，不执行构建。

### 文件与数据核对

- 北极熊默认世界确为 `rmuc_2025`；其场地STL与北理导入版SHA256完全一致（`cb73b46f...4556`）。world文件仅北理版显式增加重力等差异。
- 北理PGM及origin已改，不将其冒充北极熊原版PGM。
- 原仓库默认先验 `pcd/simulation/rmuc_2025.pcd` 不存在，small_gicp报错并使组件容器退出。因此本次只验收原车真值与Point-LIO相对位移，不宣称原始完整导航通过。
- 两次 `/cmd_vel` 测试无效：高速仿真订阅发现及原teleop零速度仲裁导致真值不动，且一次Python CSV记录器中途异常。均不作为漂移证据。
- 最终有效样本使用官方同类 `ChassisCmd` 接口 `/red_standard_robot1/robot_base/chassis_cmd`，先确认控制器和bag两个订阅均已连接，再以0.3m/s行驶10s、停车2s。

### 有效结果

- 数据：`/tmp/polar_rmuc2025_baseline_run3/bag` 与 `probe_summary.csv`。
- bag含28635个真值、873574个LIO、242个底盘指令消息，其中199个非零运动指令。
- Gazebo真值从 `(3.399994,9.500000,0)` 到 `(6.296321,9.500000,0)`，位移长度2.896327m。
- Point-LIO原始 `camera_init` 位移长度2.817900m，与真值长度差0.078427m（约2.7%）。
- 原始LIO增量方向不能直接与Gazebo世界XYZ相减：`camera_init`存在约30°倾斜，缺少small_gicp全局变换时直接比较各轴会伪造约4m“误差”。本结论使用不依赖全局地图原点的位移长度，未把轴系差异误判为漂移。
- 对照北理2027当前车栈：动作成功时真值距目标3.797m、全局XY误差3.465m。原始车栈未复现这种米级乱漂。

### 结论边界

原始车栈基线不支持“北极熊原始仿真本身就会严重漂移”。差异集中于当前北理车模/传感器外参/点云管线/2027场地这一组变化；但本次同时改变了场地、车模和软件栈，不能单独为2027场地或当前车模免责。下一步若继续隔离，应保持北理当前车栈，只切到几何完全相同的rmuc_2025 STL做单车栈对照。

未执行构建，因为AGENTS.md禁止未授权构建；未执行任何Git写操作。

### Final result

NEEDS_FIX（北极熊原始相对LIO基线有效且未见米级漂移；北理当前完整导航仍未通过，具体差异项尚未单独隔离）。


---

## 2026-11-18 续二十四：北理当前车栈 + rmuc_2025 单变量对照及轨迹/洞穴分析

### 同车栈旧场地对照

按用户要求，不使用北极熊车或导航栈，仅使用北理当前代码、当前低构型车和续二十二回退后的Point-LIO/GICP配置，将WORLD切为rmuc_2025。

- 日志：`/tmp/bit_sim_20261118_091547.log`；数据：`/tmp/bit_rmuc2025_current_stack_20261118_091547`。
- 目标 `(8.0,7.3)` 动作 `SUCCEEDED`。成功时地图估计距目标0.270m，Gazebo真值距目标0.231m，真值/估计XY误差0.0929m。
- 全程XY误差最大0.2797m、RMS 0.1635m、最终0.1200m；点云ROI最小13256、无空点云；无持续GICP拒绝、热重启或TF断供。
- 同一当前车栈在2027中动作假成功且误差3.465m，在本场地为真成功，故当前低构型车和回退后的Point-LIO配置并非在任何场地都必然失败。2027特异性问题仍需查场地几何、先验锚定及该环境中的LIO递推。
- 相对路径长度补充：2027有效段GT 26.94m/LIO 30.23m，5s窗口LIO/GT比例约0.728~1.741；2025段GT 7.169m/LIO 7.449m，窗口比例约0.984~1.122。2027既有全局锚定误差可能，也有局部递推不一致，不能只用固定TF偏置解释。

### 双轨迹反复跳变（只分析，未改代码）

当前新目标 `(5.912,1.493)` 日志反复出现 `Large tracking error`、`Hot Start Rejected: Direction mismatch`、`validateTrajectory: collision detected`，新候选与旧执行轨迹交替。

- `minco_planner.cpp:1285-1296` 在硬校验失败后拒绝新轨迹；`1266-1271` 在旧轨迹仍安全时继续执行旧轨迹。
- `visualizer.cpp:435-445` 无论候选是否通过校验都发布 `/minco_candidate_path_vis`，因此RViz可同时看到候选与 `/opt_path_vis` 旧执行轨迹，不应把两条线理解为两个控制器同时输出。
- `determinePlanningState()` 在 `minco_planner.cpp:1557-1568` 的日志声称降为COLD_START，实际却返回HOT_START（真正COLD_START被注释），大热跟踪/速度误差仍沿用旧轨迹状态，与日志和预期不一致，是优先修复点。

### 洞穴语义复用分析（只分析，未改代码）

- 在线ROGMap已经存在同类逻辑：`projection_layer.cpp:51-78` 区分薄地面/坡面、连续竖墙和 `HOLLOW_TUNNEL`；当前配置 `passable_as_free=true`。
- 但全局SMAC输入在 `nav2_sim.yaml:229-238` 仅使用静态PGM+0.80m通用膨胀。窄洞即使PGM为free，也可在膨胀后重新成为不可穿越，在线三维PASSABLE无法反向打开该全局路径。
- 局部MINCO另有包络碰撞校验，故只打开全局PGM仍不足以保证过洞。
- 可复用且应复用的是统一的地面/墙/洞语义及对应mask，而不是简单把所有洞顶或洞周设为free。建议先记录洞口柱的height_delta、vertical_occupancy_ratio、raw_reason、膨胀前后cost和MINCO碰撞距离，再分别处理分类、全局膨胀和局部包络，不盲调阈值。

未执行构建，因为AGENTS.md禁止未授权构建；未执行任何Git写操作。

### Final result

NEEDS_FIX（同车栈rmuc_2025导航与定位对照通过；2027定位、双轨迹状态机和洞穴全链路仍未修复）。


---

## 2026-11-18 续二十五：2027 洞穴语义链路、AB/C口径纠正及原版北理对照切换

### User Intent / Scope

用户要求修复过洞并按Gazebo点光源顺序统一A/B/C口径：A、B在右侧同一侧，C在另一侧；随后要求停止改造版，仅保留当前低构型车模、2027地图和雷达，使用HEAD `8288b75` 原版北理算法验收右侧A `(12.968,14.137)` 到B `(14.222,14.879)`。构建已获用户明确许可；禁止Git暂存、提交和其他版本控制写操作。

### 洞穴语义与规划改动（原版切换前的改造版）

- `sentry_simulation/launch/simulation.launch.py`：使用完整ROS参数路径加载 `MincoPlanner.priormap.tunnel_mask`。
- `sentry_simulation/utils/gen_pgm_from_stl.py`：洞穴mask只在真实净空且PGM白色的区域生成；通用膨胀重开沿墙面方向两侧各收缩 `ceil(0.32/0.05)=7` 格，只保留洞心通道。最终mask由432格缩至28格，未重开当前PGM黑格。
- `sentry_simulation/config/nav2_sim.yaml`：删除Humble无法转换的空 `diagnostic_points: []`；洞柱高度差阈值由0.26调至0.24m，依据是同一洞柱实测会从0.30变为0.25m，而低构型车最高约0.2137m。
- `minco_planner/.../trajectory_safety_checker.cpp/.hpp`：mask内按速度方向对16边形车身逐边查询ROGMap，洞内使用实际物理半宽0.296m，洞外保持原ESDF与安全余量；增加失败采样日志。
- `rog_map/src/rog_map/rog_map.cpp`：显式配置柱级诊断点后以1Hz独立输出，不再依赖performance总开关。ROG值0为FREE/PASSABLE，254为OCCUPIED，255为UNKNOWN。
- Point-LIO另加入可关闭的 `lidar_observability.csv` 诊断；仿真默认关闭运行时总开关。

### 构建与定向测试（改造版）

- `point_lio`、`sentry_simulation`、`rog_map`、`minco_planner` 曾分别构建成功；最终0.296m洞内包络构建日志为 `/tmp/minco_physical_tunnel_envelope_build.log`。
- MINCO六项C++测试曾在干净MVS库环境下全部通过（`/tmp/minco_tunnel_envelope_tests.log`），但发生在最终0.296m修改前，不能冒充最终代码测试。
- 28格mask的定向合同测试通过；整个 `test_simulation_contract.py` 另有12项旧合同/旧地图/旧出生点/CRLF失败，未宣称全套通过。

### 口径纠正与运行证据

- 曾误把mask四个连通区域称为四个物理洞，并把 `(18.675,13.225)` 与 `(9.325,2.775)` 简单称为A/B。用户随后明确：只有三个洞，A/B同侧、C另侧，之前共同清理漂浮黑格的是AB。
- Gazebo实际光源：A `pointlight=(12.9679,14.1371)`，B `pointlight_0=(14.2218,14.8793)`，C `pointlight_1=(9.4293,2.6575)`。用户进一步指出 `(18.675,13.225)` 的路线会经过C通道，不能作为AB验收路线。
- `(18.675,13.225)` 的早期穿越确有真值成功：约 `(18.679,11.996)` 到 `(18.577,14.516)`，action成功且真值到目标，但它不再被计作AB通过证据。
- `(9.325,2.775)` 的测试action误报成功，真值只到 `(9.324,2.139)`，距目标 `(9.325,1.5)` 约0.64m且车身转约72°，因此失败。日志：`/tmp/bit_sim_20261118_100830.log`，数据：`/tmp/bit_tunnel_B_physical_20261118_100830`（目录名为旧误称，实际按C通道理解）。
- ROG诊断参数是随动ROG局部坐标，不是全场map坐标；原先五点诊断不能稳定证明某个全场洞柱的性质，拒绝采样须结合TF逐时刻换算。
- 右侧AB直接目标会绕路；`NavigateThroughPoses` 初次全局路径虽含中间点，但MINCO持续重规划只保留最终目标，不能强制A→B，故应分段验收。
- 两次RViz额外目标 `(12.004,1.889)`、`(11.726,1.669)` 均由日志确认是RViz2 `2D Goal Pose`当场发布并抢占action，不是Point-LIO自行生成。后续自动实验关闭RViz，仅保留Gazebo。
- A光源正下方及A西侧1m均不适合直接出生：真值分别倾斜约38.4°和24.1°，Point-LIO在静止真值下发散。STL中心格白色/水平不代表整个车轮包络都能平地接触。
- 改用A西侧开阔平地 `(11.0,14.0)` 后，真值横滚/俯仰约1.5°、LIO厘米级稳定、GICP三窗确认正常；但运动后定位再次失败。日志 `/tmp/bit_sim_20261118_103355.log`，数据 `/tmp/bit_right_AB_20261118_103355`。
- 该次 `map_camera_init` 始终冻结于 `(11.0084,13.9223)`，不是GICP平移跳变。GT路径长度20.154m，LIO局部路径长度46.220m；t=51时GT约 `(11.73,13.19)` 而LIO局部 `(6.29,2.92)`，t=61规划输入已到 `(23.666,10.629)`，真值仍约十米级位置。姿态角大体跟随真值，但平移路径显著失真。cmd速度最大3.439m/s、角速度最大4.199rad/s，激进运动与平移发散并存，尚不能据此断言唯一因果。
- 右侧A→B未完成，任何action状态均不得替代真值验收；改造版结论为NEEDS_FIX。

### 原版北理切换

- 仅恢复 `src/perception/Point-LIO`、`src/perception/icp_relocalization`、`src/perception/rog_map`、`src/navigation/minco_planner`、`src/navigation/minco_controller` 的算法内容到HEAD；`sentry_simulation` 的车模、2027地图、雷达及其余配置未作为恢复对象。
- 修改版完整备份：`/tmp/bit_modified_algo_backup_20261118_1039`，清单为 `RESTORE_MANIFEST.txt`。共按HEAD重写504个跟踪文件（大量文件原本只有换行差异），两个新增先验距离场文件移出工作区并保留在备份；未执行任何Git写操作。
- 首次并行构建日志 `/tmp/bit_original_algo_build.log` 停在四个包同时启动，进程消失且用户报告应用崩溃。随后改为仿真关闭、`MAKEFLAGS=-j1`、`--executor sequential --parallel-workers 1`，日志 `/tmp/bit_original_algo_build_j1.log`。内存检查时可用约11GiB，单个cc1plus约1.1GiB。
- 原版构建、右侧AB真值验收和最终配置恢复结果待后续追加。

### Final result

NEEDS_FIX（改造版洞穴链路有局部进展，但右侧AB未通过且定位平移发散；原版北理对照已切换，构建与运行验收待完成）。


---

## 2026-11-18 续二十六：原版北理 + 当前车模/2027地图/雷达对照结果

### Scope与构建

- 按用户要求，以HEAD `8288b75` 原版北理算法进行对照，保留当前低构型车模、2027地图和雷达。算法恢复范围与修改版备份见续二十五。
- 为吸取首次并行构建崩溃教训，仿真关闭，使用 `MAKEFLAGS=-j1 colcon build --symlink-install --executor sequential --parallel-workers 1 --packages-select point_lio icp_relocalization rog_map minco_planner minco_controller --cmake-args -DCMAKE_BUILD_TYPE=Release`。
- 五个包全部构建成功，耗时5min53s；`minco_planner`、`rog_map` 只有原代码警告。日志 `/tmp/bit_original_algo_build_j1.log`。构建后可用内存约11GiB。
- `git diff --ignore-cr-at-eol --stat HEAD -- <五个算法包>` 为空，确认没有继续携带改造版算法差异；未执行任何Git写操作。

### 实验一：原版代码 + 实验前膨胀参数

- 日志 `/tmp/bit_sim_20261118_104551.log`，数据 `/tmp/bit_original_right_AB_20261118_104551`。
- 初始IMU 100%、GICP三窗确认正常；日志无改造版 `Tunnel mask enabled`，原版MINCO链路实际生效。
- 从 `(11.0,14.0)` 只发A `(12.968,14.137)`，SMAC持续 `Failed to find path`，真值不动，未进入B阶段。
- 此时全局膨胀半径0.80m、局部0.50m、衰减6.0；它是“原版代码+当前参数”结果，不冒充完整原版参数效果。

### 实验二：原版代码 + 北理原始膨胀参数

- 北理 `navi2_bringup/params/nav2_params.yaml` 原始局部/全局膨胀半径均0.55m、衰减3.0。将 `sentry_simulation/config/nav2_sim.yaml` 两处参数改为该值；当前车模16边形footprint、PGM、雷达和其他仿真配置不变。修改前备份 `/tmp/nav2_sim_before_original_inflation.yaml`。
- `/usr/bin/python3` YAML解析和两组参数断言通过；配置为symlink安装，无需再次构建。
- 日志 `/tmp/bit_sim_20261118_104809.log`，数据 `/tmp/bit_original_inflation_AB_20261118_104809`。
- IMU/GICP初始化仍正常；A目标cost=60且端点诊断显示query_free=true，但SMAC仍持续无解，车真值始终约 `(10.99999,13.99623)`。
- 自动真值门控脚本 `/tmp/bit_ab_staged_acceptance.py` 最终输出：A `action_status=5`（ABORTED），真值距A 1.973m，`PASS=False`。因此没有发送B，不能宣称AB通过。

### 当前工作区与结论

- 当前五个算法包保留原版北理，便于用户复核；修改版仍在 `/tmp/bit_modified_algo_backup_20261118_1039`，未丢失。
- 当前 `nav2_sim.yaml` 保留北理原始膨胀参数0.55m/3.0。实验出生点已恢复正式 `(22.0,6.0)`；仿真、action和记录进程均已停止，结束后可用内存约12GiB。
- 结论：在当前2027 PGM与现车包络下，原版北理无论使用实验前膨胀还是北理原始膨胀，均卡在A之前的全局路径搜索，右侧A→B不通过。该对照没有证明原版可解决过洞，也未进入可用于比较定位漂移的运动阶段。
- 下一步若继续，应在原版上单独检查SMAC端点诊断与真实costmap连通域，或恢复修改版洞穴mask链路；不能仅靠继续缩小膨胀/调速度宣称修复。

### Final result

NEEDS_FIX（原版五包构建通过，但两组膨胀参数下右侧A→B均失败；仿真已停止，正式出生点已恢复，修改版有完整可恢复备份）。
