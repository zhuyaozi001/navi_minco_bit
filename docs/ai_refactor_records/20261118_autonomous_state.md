# 自主工作状态（紧凑恢复点）

最后更新：2026-11-21（静态 EDT/OUT_OF_MAP 回退有进展；组合版仍无 accepted，实验暂停）
目标：按审查文档顺序自主修复北理导航；每项最小改动 + 单线程构建 + 仿真验证 + 记录。

## 最新恢复点（2026-11-21，静态 EDT 与 MINCO 可行性实验暂停）

- 静态 EDT 已改为首次查询 `call_once` 构建，实测 cells=188892、lethal=35104；tunnel 区外 min(ROG,静态EDT)，区内低于 collision_dist 时硬兜底，合格中心线保留管状场。最终安全日志确认 distance=0.250<0.300 的拒绝确实来自静态 EDT。
- 确定性 17 次失败已定位为 OUT_OF_MAP `(16.064,13.995)`：右端候选越过 ROG x≈16m 边界。已实现仅 OUT_OF_MAP 的静态回退和统一静态栅格几何，其他错误仍失败关闭；回退后能生成 candidate。
- 加速度重试用时间放大热启动+权重 10×，多数一轮后从 KINEMATIC 转为 COLLISION，说明有效但仍未发布。碰撞重试 10× 时 cost 达 1e7，最终大量 lbfgs_ret=-1009，继续堆权重无效。当前源码为碰撞权重 2×版，构建通过、契约 2 passed，但用户停止 B 场景，尚无该版有效回归。
- 当前所有静态组合版 accepted=0、GT 原地，较旧基线“最近 0.862m”导航能力回退，虽然能安全失败关闭；不得部署或宣称完成。SMAC 等号已统一为 <=，EDT 平台使用最大邻距方向，仍未单独解决曲线可行性。
- 下一步停止堆权重：同 replan_id 记录原始 guide、稀疏点、每轮 candidate/ret/首碰撞点，区分 guide/稀疏化非法与 MINCO 段间切角；若 2×无改善，保留静态 EDT/OUT_OF_MAP/诊断并撤回无效碰撞重试。之后开阔地、B、A→B、C 严格回归；朝向包络仍未实现。
- 完整实验表、数据路径与下一步见 `20261121_static_edt_query.md`。当前无活动构建/仿真，未执行 Git 写操作。

## 上一恢复点（2026-11-21，B 右端代码根因已闭合）

- 当前 SMAC/最终校验只硬拒绝 costmap lethal/inscribed，再用 dynamic ROG 距离>0.30；静态 PGM 低净距白格不进入硬 EDT 语义。`prior_esdf_weight/prior_safe_dist/trajectory_validation.envelope_aware` 启动均明确 NO reader，YAML 注释不代表生效行为。
- 全量 paths 静态 EDT 重放：guide 304/304 含 <0.30m 点且全为 0 黑格；accepted 49 中 33 含低净距点且全为 0 黑格。第一条 accepted 最小 0.25m，最后一条最小 0.158m。右端 mask=0，证明不是 mask 豁免，而是静态低净距未进硬查询、ROG 初始观测不完整。
- MINCO 加速度仅 `1500*smoothedL1(|a|²-amax²)` 软惩罚，位置权重 50000、时间 100；L-BFGS 成功/有限特定失败仍输出轨迹，最终再以 2.4m/s² 硬拒，形成反复交付/丢弃。325 次 severe 全是加速度超限。`time_allocation_iters` 无实际使用，`checkMaxAccRate()` 无调用者。
- 下一步静态 EDT 必须同时进入 SMAC、MINCO 位置代价与最终校验，提供替代路径和梯度，不能仅恢复事后 veto；开阔右端用真实朝向包络，窄洞保留局部策略；加速度需实际时间分配/可行性修复并处理非零边界速度，不能只放宽硬门限。涉及 C++，实施前重新请求构建许可。
- 记录：`20261121_cave_b_right_corner_code_rootcause.md`。本轮未改正式代码/地图/参数，未构建。

## 上一恢复点（2026-11-21，STL 整段墙与 B 右侧回归）

- 轮高截面提取真实斜墙 `(9.541141,13.411247)→(10.132590,14.358046)` 和水平延伸；PGM/生成脚本按四格厚补全并中心对称，相对上一版新增 332 黑格。mask 按原算法 263→347，黑格重叠 0，契约 2 passed；快照 `20261121_cave_b_full_stl_wall`。
- B 回归 `/home/gwood/cave_b_full_stl_wall_20261121/right_b_goal`：SMAC exhausted=0，accepted 3→49，GT 最近距 B 3.2198→0.8621m，车辆从右侧绕墙并登上 z≈0.128m 平台；全局连通修复有效。
- 仍 TIMEOUT，最终距 B 1.2252m。最后 accepted 转弯起点实际距墙 0.2354m、PGM EDT 0.20m、mask=0；最终 GT 距 STL 墙 0.0836m、PGM EDT 0.0707m、mask=0，朝墙轮组外廓约 0.3582m。停稳前 cmd≈1.0～1.17、GT≈0～0.06，随后超时零速，符合右端墙角物理阻塞。
- 当前不是 mask 豁免或全局连通：早期 ROG 净距允许贴墙轨迹，随后高代价/碰撞和加速度拒绝使轨迹无法接续；325 次 severe dynamics 均为加速度>2.4（约 2.401～3.611），速度未超限。下一步处理右端静态净距/朝向包络与 MINCO 加速度可行性，不再改真实墙。
- 记录：`20261121_cave_b_full_stl_wall.md`；预览 `/home/gwood/cave_b_full_stl_wall_preview.png`。未构建（无 C++ 修改），B 严格验收仍 NEEDS_FIX。

## 上一恢复点（2026-11-21，B 左侧绕行根因已定位）

- 左侧探针实采：`LEFT_BOTTOM=(10.675,14.275)` 早期定位健康时 ESDF 已降到 0.05～0.10m；`LEFT_TOP` 多次低于 0.30m，并出现一次 SOLID_VERTICAL_WALL。ROG/ESDF 不是无故封路。
- STL 射线确认 LEFT_BOTTOM 到真实墙面仅 0.083m。水平墙 `y≈14.358m` 实际至少延伸到 `x≈10.2m`，上次 PGM 只补到 `x=10.9m`；更左还有 `x≈9.8～10.2m` 斜向墙段。
- 因而新 mask 从 `x≈10.675m` 绕过 PGM 左端时仍穿真实墙。首要根因是上次人工补墙不完整，下一步应按 STL 补齐水平延伸和斜段及中心对称，再重算 mask；不能只随意向左移一点或降低安全门限。
- 次级问题：MINCO 候选加速度常超过 2.4m/s² 硬门限，跟踪误差后冷启动；第二轮约 14s 后定位误差超过 1m。两者会恶化恢复，但不能解释早期健康定位下的真墙低净距。
- 数据：`/home/gwood/cave_b_left_bypass_diagnostic_20261121/right_b_goal`；记录：`20261121_cave_b_left_bypass_rootcause.md`。本轮未改正式运行代码/地图/参数，未构建。

## 上一恢复点（2026-11-21，漏墙与中心对称已修改）

- `rmuc_2027.pgm` 原侧补齐 `x=10.9～12.45m` 的四格厚横墙，与既有 `x=12.45m` 起横墙合并；关于 `(14,8)` 的对称侧同步添加。总计 248 格由白变黑，其他 PGM 像素不变。
- `gen_pgm_from_stl.py` 已加入四条人工墙线并由既有镜像循环生成对侧，避免重新生成时丢失。
- 新墙与旧 mask 冲突 8 格；按原 `tunnel_route()`、0.30m 静态净空重算 mask，210→263 格，黑格重叠为 0，四条路线连通。B 路线长度约 3.62→4.83m。契约预期格数已同步更新。
- 源码/install 为软链接，PGM/mask 校验和分别一致。相关 tunnel/spawn 两项测试通过；同命令另两项既有失败仍是 world catalog 未接纳 2027 与旧 spawn 断言，本次未改 worlds.yaml。
- 快照：`/home/gwood/navigation_versions/20261121_cave_missing_wall_center_symmetric`；记录：`20261121_cave_missing_wall_center_symmetric.md`；预览：`/home/gwood/cave_ab_difference_20261121/rmuc_2027_wall_merged_symmetric_preview.png`。未构建。
- 补墙后 B 回归：`/home/gwood/cave_b_wall_merged_20261121/right_b_goal`，定位 VALID。guide/accepted 已从左侧绕墙（最左 x≈10.60m），不再穿原碰撞点；但仍 TIMEOUT，GT 最近/最终距 B 3.2198/3.7510m。仅 3 条 accepted，后续 331 次校验失败、157 次 SMAC exhausted；最终 opt_path_age=23.299s、cmd=0。问题已转移到左侧绕行的 ROG/ESDF 连通与局部轨迹有效性，不回退墙体或重开黑格。

## 上一恢复点（2026-11-21，A/B 洞差异已定位）

- 使用新 TF/LIO 时效采集器从同一起点重跑 A、B，两轮均 VALID、skew=0ms；当前 A 也 TIMEOUT，旧“A 成功/B 失败”不是有效同路过洞对照。旧 A 最终距目标 0.279m、在约 0.30m 容差内，GT 只到入口前 `(12.72348,14.00260)`，没有证明穿 A。
- 新 A：PGM 静态净空 0.25m<0.30m，且不在 tunnel mask（最近约 0.70m），SMAC 目标不可通行 327、open exhausted 178，无轨迹且车不动。
- 新 B：目标在 mask 内且静态净空 0.35m，能生成 accepted 轨迹；路线在 `x≈12.9` 走 `y≈14.84`，没有经过 A（`y≈14.14`）。68 次校验失败，末段 GT 不动而 cmd_speed≈1.83m/s。
- STL 射线确认入口附近真实墙 `y≈14.358m`。accepted 轨迹在 `(11.625,14.21)` 附近距墙约 0.148m，但 PGM 在同一点给出静态净空 0.863m、mask=0：首要直接证据是 PGM 漏墙，不是 mask 在该点豁免或 ROG OCCUPIED。
- 最终 GT yaw=0.36383rad 时四轮 `+y` 外廓支撑 0.35989m，中心到 STL 墙 0.36202m，仅剩 0.00213m，符合物理接触。先修 PGM/STL 一致性并建立真正 A→B 中间路线，再评估朝向包络；不要先调 ROG/GICP 或跳过校验。
- 数据：`/home/gwood/cave_ab_difference_20261121`；记录：`20261121_cave_ab_difference.md`。本轮无运行代码修改、无构建。

## 上一恢复点（2026-11-21，验收器 TF 根修）

- `cave_experiment.py` 已将 TF Listener 与 `/aft_mapped_to_init` 移到独立轻量节点和后台 SingleThreadedExecutor；主循环不再承担 TF/LIO 回调。按 LIO 时间戳查询 TF，等待上限 100ms，退出时先停 Executor 再销毁节点。
- 新增 `est_stamp/lio_stamp/tf_lio_skew_ms/localization_valid/localization_invalid_reason`，500ms 时效门限；无效样本使整轮 summary/report 为 INVALID、anchor_error=null，分析器置空全部估计漂移指标。未修改 Point-LIO、TF QoS、KEEP_LAST 或导航运行代码。
- 用户授权后 `sentry_simulation` 单线程构建 2.98s 通过，仅既有 CMP0074/PCL_ROOT 开发警告；构建后目标测试 5 passed（新增独立 Executor 架构与构造过期样本失败关闭，加此前 3 项）。构造 16s 偏差样本确认 err/end/max、路程比、yaw、假运动均为 null。
- 2025 最终 v4：VALID、无效样本 0、TF/LIO skew=0ms，LIO 年龄中位约 -5ms；err_end=0.007m、err_max=0.140m、motion_ratio=0.992、GT 到点 0.205m。
- 2027 最终：VALID、无效样本 0、TF/LIO skew=0ms；err_end=0.179m、err_max=0.239m、motion_ratio=0.977、GT 到点 0.194m。用户授权后已用 sudo 恢复 bind mount，2025/2027 回归均通过。记录与快照：`20261121_tf_executor_freshness_guard.md`、`/home/gwood/navigation_versions/20261121_tf_executor_freshness_guard`。

## 上一恢复点（2026-11-21，定位 yaw TF 修复已验证）

- 修复前证据：base_link TF yaw 全样本固定 0，但 /aft_mapped_to_init 的 LIO yaw 能跟随 GT；根因是 laserMapping.cpp 的 camera_init->base_link 旋转硬编码单位四元数，`base_link_tf_real_yaw=true` 原无读取者。
- 已实现真实参数读取，默认 false 保持原版，仿真原 YAML=true 时发布已有 yaw q。point_lio Release 单包构建 1min57s 通过，新二进制含参数字符串；目标契约/launch/IMU 测试再次为 3 passed。
- 2027 open GICP off：修复前 GT 到点 0.940m、定位末端/最大误差 1.215/1.303m；修复后两轮 GT 到点 0.301/0.246m，定位末端 0.318/0.225m、最大 0.343/0.320m，路程比 0.958/0.973。base_link yaw 不再固定且与 LIO 统计一致。
- 2027 C GICP off：action 成功且 GT 到点 0.2007m，定位末端/最大误差 0.171/0.201m，路程比 1.003；不是仅凭 action 的假成功。
- 2027 B：仍 TIMEOUT，GT 距目标 3.1173m；但定位最大误差从 0.4847m 降为 0.1968m、SMAC exhausted 从 389 降为 0，A/B 探针无 OCCUPIED。末段 GT 静止而 cmd_speed 约 2m/s、定位末端误差约 0.075m。下一实验应补接触力、轮速/滑移和执行轨迹，区分物理卡滞与控制执行，不再盲调 GICP/SMAC。
- 快速旋转时 yaw 最大瞬时误差仍约 18.6~18.9°，与 LIO 自身误差一致，属于后续 LIO/采样候选，不是 TF 继续固定 yaw。
- 2025“估计位置冻结”已复核为重型验收器假异常：独立探针动作结束误差 0.0812m、最大 0.2171m、GT 到点 0.2241m、路程比 0.9777。最底层根因已由脱离 Gazebo 的双进程最小复现确认：单线程 spin_once 每个 TF 订阅只能服务约 8TF/s，而输入为 24TF/s，有限 KEEP_LAST 覆盖未取样本；RELIABLE 不保证有限历史下应用逐条取全，message_lost=0 也不代表没有历史覆盖。轻量执行器三 frame 各 200，限速后可靠订阅约 20 body/20 base/139 slambase、BE 154 base，复现选择性表象。
- 数据：`/home/gwood/localization_yaw_tf_fixed_20261120`、`/home/gwood/localization_yaw_tf_fixed_repeat_20261121`、`/home/gwood/localization_2025_tf_probe_v4_20261121`、`/home/gwood/localization_2025_collector_probe_20261121`、`/home/gwood/localization_2027_collector_probe_20261121`、`/home/gwood/tf_executor_minimal_repro_20261121`；完整记录：`20261120_localization_yaw_tf_experiment.md`。临时 TF/CDR 探针已撤出正式采集器。下一项工具修复是独立 TF 执行器/排空回调 + 时效失败关闭，再处理 B 的物理/执行阻塞。

## 上一恢复点（2026-11-20，管状通道场）

- 静态非自由 distance=-1 已构建回归。accepted 采集已加入 /opt_path：B 的 16 条 accepted/1019 点黑格=0、最大离中心线 0.1251m，证明实际发布轨迹安全语义生效；candidate 黑点属于校验前候选。B 仍 TIMEOUT/GT 2.5759m；C/open action 成功但 GT 分别 0.4255/0.5213m，均假成功。B 停止后起点 ESDF=0.198<0.30、SMAC open exhausted=389。下一步联合处理静态起点投影、局部 t=0 低净距和 RecoverServer，不能只改 SMAC 或跳过起点校验。记录：`20261120_tunnel_static_nonfree_fail_closed.md`。

- 扩展诊断确认 B 的 13 次失败均为 lbfgs_ret=-1009（MAXIMUMLINESEARCH），query_failures=0、objective 有限。统一线性管状场+smoothstep 连续边界已构建，但 B 仍全部 -1009，连续性修复不足。mask-off 对照能移动/产生轨迹，但 GT 距 B 1.2584m、定位末端误差 1.5448m，仍是假成功。最新改动仅让有限 MAXIMUMLINESEARCH 候选继续接受既有完整硬校验，其他错误和 INFINITY 仍拒绝；待构建。记录：`20261120_tunnel_corridor_continuous_boundary.md`、`20261120_lbfgs_linesearch_finite_fallback.md`。
- TunnelAwareRogQuery 已使用两遍 chamfer 距离场和指向中心线梯度；SMAC/MINCO/最终校验共用。中心 0.46m、半宽 0.15m、影响范围 0.60m；ROG 非正距离、查询失败和静态非自由格不豁免。
- 首次构建因 Eigen 三目表达式类型不一致失败；改为等价 if/else 后，minco_planner 单线程构建 57.5s 通过。二进制已确认包含 corridor_radius/tunnel_radius，运行日志确认 210 格 mask 和新参数生效。
- B：TIMEOUT，candidate/guide=0/0，validation 从上一版 22 变为 0，但本轮根本没有候选轨迹；GT 原地不动、距目标 3.3406m，cmd_speed 始终 0，不能算作改善或过洞。
- C：TIMEOUT，candidate/guide=0/0，GT 距目标 1.5711m，cmd_speed 始终 0；定位最大锚定误差仅 0.0269m。
- 开阔地：action SUCCEEDED 但 GT 距目标 0.4552m、估计距 0.2559m、err_end=0.2073m、path_est/path_gt=1.0933，严格验收失败。5912 个 guide/candidate 点全部在 mask 影响范围外，未受管状场直接作用。
- ReplanLocal 低频诊断已构建并复测 B：连续 13 次 reason=OPTIMIZER_FAILED，排除 seed 无效和最终 validation；车辆仍不动。已追加 lbfgs_ret/iterations/query_failures/objective 诊断，但扩展版本尚未构建。任何地图查询失败会使 costFunctional 返回 INFINITY，目前仅为候选原因，不能定论。
- 数据：`/home/gwood/cave_experiment_20261120_tunnel_corridor`；快照：`/home/gwood/navigation_versions/20261120_tunnel_corridor_field`、`/home/gwood/navigation_versions/20261120_local_replan_diagnostics`；记录：`docs/ai_refactor_records/20261120_tunnel_corridor_field.md`、`docs/ai_refactor_records/20261120_local_replan_failure_diagnostics.md`。

## 上一恢复点（2026-11-20，tunnel ESDF 首轮）

- 新增 `TunnelAwareRogQuery`，在 PlannerModeContext 同时供 SMAC、MINCO、最终校验使用；仅 mask 内、ROG 查询有效、ESDF>0、静态 costmap free 时把距离提升到 0.46m。查询失败、ROG 非正距离、PGM 非自由和 mask 外不变。
- `tunnel_mask.*` 已有读取者与启动几何/非自由格校验；`esdf_distance` 必须大于 safe_dist=0.45 和 collision_dist=0.30，全局阈值未改。
- 新 mask 为四条独立连续路线共 210 格，所有格静态净空>=0.30m、零黑格重开；A 仅作探针，不强行作为车辆中心。
- 构建 56.5s 通过；运行确认 TunnelAwareRogQuery/210 格/0.46m 生效。B 的 SMAC 目标拒绝和 open exhausted 均降为 0，但仍有 22 次 MINCO collision，GT 距 B 2.282m；C validation=0 但 GT 距 C 0.536m，action 为假成功。
- 开阔地两轮严格验收均未过：首轮 GT 距目标 0.690m；复跑最终 GT 距 0.245m 但 err_end=0.486m、路程比 1.12。未选择性判 PASS。
- B paths.csv 诊断：早期 guide 最大离 mask 0.11m，candidate 约 90% 点不在单格 mask 上、最大偏离 0.35m，部分进入静态低净空/黑格；不能扩大 mask 或删除校验。下一根因是主 MINCO 无通道硬约束/有效中心线吸引。
- 数据：`/home/gwood/cave_experiment_20261120_tunnel_esdf`、`..._tunnel_paths`、`..._open_repeat`；版本快照：`/home/gwood/navigation_versions/20261120_tunnel_centerline_esdf`。
- 旧 mask 备份：`/home/gwood/rmuc_2027_tunnel_28cell_backup.pgm`。记录：`docs/ai_refactor_records/20261120_tunnel_centerline_esdf.md`。

## 上一恢复点（2026-11-20，ROG 诊断）

- 当前专项：洞穴“ROG 识别为墙”分支。新增 `/rog_map/layer_reason`（0 观测不足、1 空柱、2 薄表面、3 实体竖墙、4 中空隧道、5 模糊占据、6 邻域补洞）和 `/rog_map/layer_occupancy_ratio`（0~100）。
- `cave_experiment.py` 已采集上述字段，并按探针汇总 OCCUPIED 判因、H、占据率和 ESDF；构造样本报告检查通过。
- 修复 `classifyCell()` 包含阈值的 IEEE 边界误差：H=0.25、4 个占据体素、resolution=0.05 时 ratio=0.60000000000000009，原代码会把理论 0.60 的隧道边界误送进 AMBIGUOUS_OCCUPIED；现加 `1e-9` 比较容差，未改任何地形参数。
- bind mount 已恢复；`rog_map` 构建 15.7s、`minco_planner` 重链 20.5s 均通过；实际 planner 二进制已确认包含两个新话题。
- 正式数据：`/home/gwood/cave_experiment_20261120_rog_reason_linked`。三场均收到 reason/ratio，227 行样本无 OCCUPIED；当前健康数据不支持“持续误墙”为主因，不再优先调 ROG 阈值。
- A：action 成功、GT 距 A 0.279m、锚定误差健康，但仍有 53 次目标拒绝；B：无 OCCUPIED 但定位最大误差 8.123m、TIMEOUT；C：action 成功但 GT 距 C 0.359m，仍有 50 次目标拒绝和 16 次 MINCO 校验失败。
- H=0.25 的 8 个现场样本都是 ratio=20%，未覆盖精确 60% 浮点边界；不能把无 OCCUPIED 全归功于边界修复，精确边界行为覆盖仍待补。
- 下一步：转向合法洞心/出口目标、连续中心线、ESDF/朝向包络和 MINCO 贯通；定位健康与路径合同仍是独立阻塞。
- 记录：`docs/ai_refactor_records/20261120_rog_occupied_diagnostics.md`。

## 上一恢复点（2026-11-19）

- MPC `FollowPath.opt_path_timeout_sec=3.0` 已在仿真和真机 YAML 生效；基线实测 `/opt_path` 最大正常间隔 1.951 s，未采用旧 0.5 s 或余量不足的 2.0 s。
- 非有限/负年龄或超时轨迹会被拒绝；到点、无参考和 QP 失败均向 `/cmd_vel_mpc` 显式发零速。
- `minco_controller` 单线程构建 EXIT=0；场内 `(18.5,4.0)` 正常回归 PASS；注入 age=10.008 s 的过期轨迹后 0.009 s 出现零速，新鲜轨迹随后恢复，故障判定 PASS。
- `sim_harness.sh` 已移除 UDP-only 注入，恢复默认 DDS 传输。
- 完整记录：`docs/ai_refactor_records/20261119_mpc_opt_path_timeout.md`。
- 下一项：3.3 `createPlan()` 占位路径与 `pending_goal_` 覆盖 waypoint；不要重复实施 MPC 超时。
- 洞穴自动实验已证明：A 静止时 FREE/PASSABLE 而非 OCCUPIED，持续拒绝来自 ESDF 0.05~0.212<0.30；B action 成功但 GT 距目标 2.876m，是假成功；C 同时有分类波动、净距不足和 MINCO 校验失败。
- 洞穴工作流：`bash tools/nav_acceptance/run_cave_experiment.sh --scenario all`；配置 `cave_experiment.yaml`，记录 `20261119_cave_diagnostic_workflow.md`。启动新增可选 `spawn_x/y/z/yaw`，默认行为不变。
- 洞穴修复不得再以“分类为墙”为唯一前提；先分离光源探针与合格目标，再统一连续中心线、SMAC/MINCO 和真实包络。

## 一、环境铁律（每轮必读）

1. **域隔离**：`ROS_DOMAIN_ID=71`。默认域 0 会被本机其它 ROS 进程污染（`/clock` 多发布者、
   时间跳变、TF 清空、生命周期服务卡死）。
2. **不要关 SHM 传输**：试过 `FASTRTPS_DEFAULT_PROFILES_FILE`（UDPv4-only），
   结果 `planner_server` 稳定卡在 Configuring。已回退，用默认传输。
3. **启动方式**：必须用**受控后台作业**跑 `bash /tmp/bit_start_sim.sh > /tmp/sim_harness.log 2>&1`；
   从脚本里 `setsid nohup ... &` 启动会丢子进程。
4. **每轮先清**：`tools/nav_acceptance/sim_harness.sh stop && clean`
   （清理进程 + `/dev/shm/fastrtps_*`）。
5. **`sim_harness.sh clean/stop` 的匹配模式含 `/home/gwood/bit_ws_mnt/install/`**，
   任何命令行里写了这个路径的 shell 会被自己杀掉 → 清理要单独一条命令执行。
6. **cmd_vel 链路**：适配器输入是 `/cmd_vel_mpc`。
7. **PATH/LD**：`miniconda` 的 python3.13 会顶掉系统 3.10；`/opt/MVS/lib/64` 旧 libusb
   会让 libpcl_io 失败。`/tmp/bit_start_sim.sh` 与 `/tmp/bit_ros.sh` 已处理（含域 71）。

## 二、工具

- `tools/nav_acceptance/sim_harness.sh`：`stop | clean | check`（ready 的 topic 探针不稳，
  改用日志判定：`Managed nodes are active` 出现 2 次 + `process has died` = 0）。
- `tools/nav_acceptance/check_nav_acceptance.py`：无图像验收器。
  参数：`--goals "L:x,y" --tol --timeout --no-anchor-check --no-gating --log --out`。
- `/tmp/bit_start_sim.sh`：可信启动器（域 71 + PATH/LD 清理）。
- `/tmp/bit_ros.sh`：同环境 ros2 CLI 包装（域 71）。

## 三、已完成并验证

| 项 | 状态 |
|---|---|
| 配置清单 + 启动横幅 + 失败诊断 | ✅ 构建+运行验证 |
| 删除 3 个无读取者键 | ✅ 测试仍 14 失败（未增加） |
| `arena_boundary` 接回（轨迹校验层） | ✅ 构建；运行中触发过 3 次 |
| 地图：场地外标为障碍 | ✅ **场外目标 `costmap_cost=254` 当场拒绝（523 次）** |
| 真值发散根因 | ✅ 驶出网格后自由落体（世界无地面） |

**边界这一项可以视为已验证闭环。**

## 四、已完成（本轮新增）

### 第 2 项 SMAC 失败关闭（3.2）— 已实现并验证

- `isESDFCollision()` 按查询状态分类：`OUT_OF_MAP` 放行（唯一例外，计数）、其余一律失败关闭；
  `logFailure()` 打印 `failure stats: esdf_out_of_map=N esdf_failclosed=M`。
- `global_path_searcher.cpp` 新增 `segmentTraversable()`：容差终点→原目标的最后连接段复检。
- 构建 EXIT=0；场内目标仍 SUCCEEDED（无回归）。

### 第 3 项（3.4 部分）旧轨迹安全前置 — 已实现并验证

- `minco_fsm.cpp`：`isTrajectoryTimeExpired && isTrajSafe` 才保留旧轨迹。
- 构建 EXIT=0；重启后场内导航 **PASS**（gt_dist 0.211，est_dist 0.131），自救触发 0 次。

## 五、下一项：3.3（路径合同/waypoint）

3.4 的 MPC 旧轨迹超时已完成，见顶部最新恢复点和 `20261119_mpc_opt_path_timeout.md`。最近点单调推进仍未处理，属于后续 4.3，不要与 3.3 混改。

### 3.3 路径合同

- `createPlan()` 立即返回"起点+终点"占位路径（`minco_planner.cpp:862-898` 附近），
  真正规划由 FSM 异步做；`pending_goal_` 单一变量会覆盖 `NavigateThroughPoses` 的中间点。

### 原「四、下一项」以下内容保留为历史

### 已确认的现状

`smac_planner_2d_simple.cpp` 的 `isESDFCollision()`：

```cpp
if (collision_distance_ <= 0.0) return false;
double distance = 0.0;
return getESDFDistance(mx, my, distance) && distance < collision_distance_;
```

`getESDFDistance()` 在 `query` 失败时返回 false → 上式短路为 false → **按"无碰撞"放行**。

### 关键约束（已实测，不能盲改）

- ROG 地图窗口只有 **10×10 m**（`rog_map.map_size: [10.0, 10.0, 3.0]`），
  而目标距离可达 20+ m。若把 `OUT_OF_MAP` 也当碰撞，**全局搜索会全面瘫痪**。
- 因此计划：**状态相关失败关闭**
  - `TF_FAILED / SNAPSHOT_INVALID / FIELD_UNINITIALIZED / INTERPOLATION_FAILED / NONFINITE_*`
    → 判为碰撞（真故障，失败关闭）；
  - `OUT_OF_MAP` → 保持放行，但作为**已记录的唯一例外**，并在日志里单列计数
    （审查 3.2 允许"脱离障碍的例外必须单独定义和记录"）。
- 同时把容差终点到原目标的最后连接段补做检查（`global_path_searcher.cpp:739-747`）。

### 待办

1. 改 `isESDFCollision()`；2. 加失败计数与低频日志；3. 补最后连接段检查；
4. 单线程构建；5. 用验收器跑场内可达目标 + 场外目标，确认：场内仍能规划、场外仍被拒、
   `esdf_qfail` 不再被当作可通行；6. 记录。

## 六、后续顺序

3 路径合同/waypoint/停车（3.3/3.4）→ 4 TF 与包络（3.5）→ 5 LIO/GICP（3.6/3.7，已有强证据：
静止漂 0.7 m、路程比 1.425）→ 6 ROG/洞穴（3.8/4.1）→ 7 MINCO/MPC（4.2/4.3）→ 8 地图与验收（4.5/4.6）。

## 七、硬约束

- 只用北理代码；**禁止任何 git 写操作**。
- 不改 topic / frame / 参数名 / launch 组合。
- 真值只用于评判，绝不回灌导航。
- 每次非平凡修改后写记录；状态变化更新本文件。
