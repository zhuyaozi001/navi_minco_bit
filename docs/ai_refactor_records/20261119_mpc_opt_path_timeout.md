# MPC 旧 `/opt_path` 超时与零速输出改造记录

日期：2026-11-19  
工作区：`/home/gwood/bit_ws_mnt`（bind mount 到北理仓库）  
结果：PASS（仅限本记录范围）

## User Intent

继续工作报告中的主线整改，完成第 3.4 项剩余的 MPC 旧 `/opt_path` 无限跟踪问题。要求先确认真实发布节拍，不直接恢复旧注释中的 0.5 s 超时；最小修改、保持 topic/frame/QoS，不做 Git 写操作。

## Scope

- MPC 缓存 `/opt_path` 的消息年龄检查。
- 超时、无参考、QP 失败和到点时，实际 `/cmd_vel_mpc` 主链路的零速输出。
- 仿真与真机 YAML 中显式配置同一阈值。
- 修正验收 harness 与已验证环境结论相冲突的 UDP-only 设置。
- 单包构建、正常场内导航回归和过期轨迹输入故障验证。

## Out of Scope

- 最近点单调进度、交叉轨迹回跳。
- `createPlan()` 占位路径和 waypoint 覆盖。
- Point-LIO、GICP、TF、包络、ROG、PGM、洞穴和膨胀参数。
- A→B、C 洞验收。
- 不新增控制器测试脚手架；该包当前没有测试目录或测试注册。

## Explorer Findings

### Files inspected

- `src/navigation/minco_controller/src/minco_mpc_controller.cpp`
- `src/navigation/minco_controller/include/minco_controller/minco_mpc_controller.hpp`
- `src/navigation/minco_planner/src/minco_core/minco_fsm.cpp`
- `src/navigation/minco_planner/src/minco_core/minco_planner.cpp`
- `src/navigation/minco_planner/src/minco_core/minco_utils.cpp`
- `src/simulation/sentry_simulation/sentry_simulation/cmd_vel_adapter.py`
- `tools/nav_acceptance/sim_harness.sh`
- 仿真/真机 Nav2 YAML 与控制器 README。

### Active logic path

`MincoPlanner::ReplanLocal()` 成功后在 `minco_utils.cpp` 发布 `/opt_path`，每次发布使用当前 ROS 时间并递增轨迹 ID。FSM 另有约 1 Hz 强制重规划。MPC 缓存最新消息，旧注释中的 0.5 s 超时未生效，因此规划停止后会无限使用缓存参考。

控制器实际主输出为 `/cmd_vel_mpc`。多个已有零速提前返回只修改 Nav2 返回值，没有向该 publisher 显式发零。仿真适配器有 0.25 s 看门狗，但不能据此证明 MPC 自身已经拒绝旧轨迹。

### Baseline data

在改动 MPC 前记录 `/opt_path`：

- 第一次有效采集：28 条，最大到达间隔 1.0503 s，28 个不同 stamp/轨迹 ID。
- 使用 `use_sim_time=true` 复核：46 条，最大到达间隔 1.9510 s，header 年龄 0~0.005 s，46 个不同 stamp/轨迹 ID。
- 数据：`/tmp/opt_path_baseline_20261119.csv`、`/tmp/opt_path_baseline_simtime_20261119.csv`。

因此旧 0.5 s 会误停；2.0 s 对实测最大间隔只剩约 49 ms 余量，也不稳妥。本轮选择 3.0 s，约为实测最大正常间隔的 1.54 倍。

### Risk notes

- 超时仅使用消息 stamp 不够时，可能把正常规划抖动误判成断流，所以必须先测量。
- 直接停用 `/planner_server` 会触发 Nav2 取消目标和生命周期拆栈，不是隔离的 MPC 断流测试。
- 不能仅凭车辆停止判成功，因为仿真适配器会独立发看门狗零速。

## Modifier Changes

### Files changed

- `src/navigation/minco_controller/include/minco_controller/minco_mpc_controller.hpp`
- `src/navigation/minco_controller/src/minco_mpc_controller.cpp`
- `src/navigation/minco_controller/README.md`
- `src/simulation/sentry_simulation/config/nav2_sim.yaml`
- `src/navigation/navi2_bringup/params/sentry1.yaml`
- `tools/nav_acceptance/sim_harness.sh`
- `docs/ai_refactor_records/20261118_autonomous_state.md`
- 本记录。

### Key changes

1. 新增 `FollowPath.opt_path_timeout_sec`，默认和两份 YAML 均为 3.0 s；非有限值或非正值在 configure 时拒绝。
2. `buildReferenceFromOptPath()` 使用节点 ROS 时钟减 `/opt_path.header.stamp`：
   - 年龄非有限、为负或超过阈值时返回失败；
   - 2 s 节流 WARN 打印轨迹 ID、年龄和阈值；
   - 不恢复旧注释中的最近点时间推进逻辑。
3. 到点、无有效参考/超时和 QP 失败时，除返回零 `TwistStamped` 外，还向 `/cmd_vel_mpc` 显式发布零 `Twist`。
4. harness 取消 UDP-only 环境变量注入，保留默认 DDS 传输；清理逻辑不变。
5. README 删除当前代码并不具备的“单调推进”描述，补充真实超时与零速语义。

### Behavior preserved

- 正常 `/opt_path` 数据、P/V/A/J/yaw 参考构造、最近点搜索、QP、杆臂和速度限制不变。
- topic、frame、消息类型、QoS、launch 组合不变。
- 规划器、Point-LIO、ROG、地图和控制器其他参数不变。

### Behavior intentionally adjusted

- `/opt_path` 超过 3.0 s 未刷新或时间异常时，MPC 不再继续跟踪。
- 已有零速分支现在也直接驱动实际 `/cmd_vel_mpc` 主输出，而不是只给 Nav2 返回零。

## Auditor Review

### Checks performed

- [x] 关键路径检查：publisher stamp、FSM 重规划、MPC 缓存和 `/cmd_vel_mpc` 输出链。
- [x] diff 检查：仅新增超时、零速发布、参数与对应文档/harness 修正。
- [x] grep 检查：参数声明、读取、启动值和所有目标零速提前返回。
- [x] YAML 检查：仿真与真机均解析成功，值均为 3.0。
- [x] `git diff --check` 通过；修正了编辑真机 YAML 时引入的整文件 CRLF 变化，最终仅新增 1 行。
- [x] 用户已在批准计划中明确授权一次 `minco_controller` 单包构建和仿真验证。

### Build

```bash
MAKEFLAGS=-j1 colcon build --symlink-install --executor sequential --parallel-workers 1 \
  --packages-select minco_controller --cmake-args -DCMAKE_BUILD_TYPE=Release
```

结果：`Finished <<< minco_controller [10.4s]`，EXIT=0。没有与仿真同时构建。

### Runtime verification

正常回归，目标 `(18.5, 4.0)`：

- action `SUCCEEDED`；
- `gt_dist=0.236 m`，`est_dist=0.255 m`；
- `err_end=0.125 m`，`path_est/path_gt=0.996`；
- 无 `/opt_path` 超时误报；
- `VERDICT=PASS`，输出 `/tmp/mpc_opt_path_timeout_regression`。

故障输入验证：向真实 `/opt_path` 订阅链注入一条 stamp 比当前仿真时间早 10 s 的轨迹：

- 日志：`trajectory_id=5 age=10.008 timeout=3.000`；
- `/cmd_vel_mpc` 在 0.009 s 后出现显式零速；
- 后续新鲜轨迹恢复非零控制；
- 同一轮正常导航 action 与真值验收仍 PASS；
- 故障判定 `STALE_VERDICT=PASS`，数据 `/tmp/mpc_opt_path_stale_cmd.csv`。

### Invalid test retained for audit

另一轮尝试直接停用 `/planner_server`。Nav2 立即取消目标，lifecycle manager 随后拆栈，组件进程退出；控制器没有继续运行到超时，因此该轮是 **无效故障注入**，不作为通过证据。后续采用上述单条过期消息直接验证 MPC 输入处理，避免上层取消动作混淆结果。

### Issues found

- 基线部分导航因既有 LIO 波动出现 `false_arrival`，本次没有通过放宽阈值掩盖；最终正常回归使用同一验收标准取得 PASS。
- 本验证覆盖了真实 ROS 输入下的过期拒绝、显式零速和新鲜轨迹恢复，但不是一次持续数秒的 planner 断流集成测试；持续断流会触发上层生命周期行为，需要后续单独设计有界恢复测试。
- 未运行既有仿真契约测试；报告中的 14 个既有失败不属于本轮修改，不能宣称全仓测试通过。

### Final result

PASS：MPC 旧 `/opt_path` 超时和实际主输出零速闭环已完成并按范围验证。整个导航系统仍为 NEEDS_FIX；下一主线项是 3.3 路径合同与 waypoint，不是 A→B 已验收。
