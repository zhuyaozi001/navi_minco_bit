# 大批量控制与汇总统计改造记录

## User Intent

在随机样本和 A/B/C 真值穿门判定之后，实现大批量实验控制与汇总统计。要求串行可控、环境失败与导航失败分开、支持断点续跑，不能用重复试验刷成功，并分别输出任务级通过率、入口后条件通过率和路线选择分布。

## Scope

- 为随机场景加入 `intended_hole` 和 `sample_group`。
- 新增串行批量控制器、单轮结果合同、跨轮汇总器和模拟进程测试。
- 复用现有 `run_cave_experiment.sh` 的单轮启动及三次环境重试逻辑。
- 每轮完成后即时更新 CSV、JSON 和 Markdown 汇总。

## Out of Scope

- 不修改 Gazebo、Point-LIO、ROGMap、MINCO、MPC、PGM 或导航参数。
- 不实现物理碰撞检测；不生成 clean-pass 或严格任务通过数字。
- 不并行运行多个 Gazebo。
- 本轮不启动真实 120 轮动态实验。

## Explorer Findings

### Files inspected

- `tools/nav_acceptance/run_cave_experiment.sh`：单场景启动、三次环境重试、清理及 Domain 设置。
- `tools/nav_acceptance/cave_experiment.py`：action、GT、定位、ROG、路径和穿门结果。
- `tools/nav_acceptance/generate_random_samples.py`：三组随机场景生成。
- `tools/nav_acceptance/hole_crossing.py`：每洞正反向进入与完整穿越计数。

### Active logic path

随机 spec → `batch_experiment.py` → 每轮单独调用 `run_cave_experiment.sh` → `run_result.json` → `batch_results.py` → `runs.csv`、`summary.json`、`report.md`。

### Data flow

每个控制器调用只处理一个场景，现有 shell 的 `SCENARIO_INDEX=0`，因此同一串行 worker 可固定复用 Domain。批次 manifest 固定 spec、runner、Domain、工作区和代码元数据；状态文件记录每轮 PENDING/STARTING/COLLECTING/最终结果。

### Risk notes

- 右上→A、右下→B、左侧→C 是实验任务分配，不是物理路线预测。实际进入或穿过其他洞必须单独统计。
- 现有启动器已经执行环境重试，控制器不能对导航失败再增加重试。
- `localization_valid=false` 表示采集器 TF/LIO 数据时效无效，归为 INFRA_INVALID；Point-LIO 在数据有效时发生漂移仍是 VALID_FAIL。
- 当前没有物理碰撞数据，不能输出 clean pass。
- 同一轮多次穿洞只用于诊断，任务统计按每轮一个布尔结果。

### Recommended modification boundary

只新增验收控制与离线统计，不改变单轮导航和采集行为。

## Modifier Changes

### Files changed

- `tools/nav_acceptance/random_sampling.yaml`
- `tools/nav_acceptance/cave_experiment.yaml`
- `tools/nav_acceptance/generate_random_samples.py`
- `tools/nav_acceptance/batch_experiment.py`
- `tools/nav_acceptance/batch_results.py`
- `tools/nav_acceptance/summarize_batch.py`
- `tools/nav_acceptance/batch_experiment_checks.py`
- `tools/nav_acceptance/README.md`
- `docs/ai_refactor_records/20261129_batch_control_and_statistics.md`

### Key changes

- 三组各 40 个任务分别写入目标洞 A/B/C 和采样组。
- 批量控制器支持指定场景、限制本次轮数、固定 Domain、外层 600 s 看门狗、资源检查和连续三轮环境无效暂停。
- 支持原子状态与断点续跑；VALID_PASS、VALID_FAIL、INFRA_INVALID 恢复时均跳过。
- 恢复时 spec、runner 或 Domain 变化会拒绝续跑；子集执行不会把整个批次标为 COMPLETE。
- 单轮结果包括 action、GZ 最终/最近目标距离、末端速度、定位误差、目标洞进入/穿越、其他洞选择、日志计数和失败分类。
- 按目标洞和采样组输出任务通过率、Wilson 95% 区间、入口后条件通过率、路线偏离和主要失败原因。
- `VALID_PASS` 当前定义为 action SUCCEEDED + GZ 最终到点 + 目标洞完整穿越；碰撞和严格 clean pass 明确为未评估。

### Behavior preserved

既有单轮启动、环境重试、导航和采集逻辑未改变。随机样本的地图、坐标、seed 和数量未改变。

### Behavior intentionally adjusted

随机 YAML 新增目标洞与采样组字段；新增批量调度与统计文件。

### Notes

控制器默认串行，不提供并行 worker 参数。`--runner-script` 仅用于可控进程测试，正常实验使用原启动器。

## Auditor Review

### Checks performed

- [x] 模拟完整批次：首轮执行 2 个任务，恢复后跳过前两个并执行第 3 个。
- [x] 合成 A 为 VALID_PASS，B 为 VALID_FAIL，C 为 INFRA_INVALID。
- [x] 恢复后 worker 总调用次数仍为 3，没有重复刷导航失败或环境失败样本。
- [x] 外层 1 s 看门狗终止 30 s 假任务，结果为 INFRA_INVALID/TIMEOUT。
- [x] Wilson 1/2 的 95% 区间数值检查通过。
- [x] A/B/C 分组计数、入口后通过率、失败原因和碰撞未评估字段检查通过。
- [x] 洞口判定回归 8/8 通过。
- [x] 随机场景重新生成 120 个，A/B/C 各 40，三个采样组各 40。
- [x] Python AST、YAML 和 scoped `git diff --check` 检查。

测试命令：

```bash
/usr/bin/python3 tools/nav_acceptance/batch_experiment_checks.py -v
/usr/bin/python3 tools/nav_acceptance/hole_crossing_checks.py -v
```

结果：批量控制 3/3、洞口判定 8/8，全部 OK。

### Issues found

尚未进行真实 Gazebo 冒烟批次，因此不能把模拟 worker 的调度通过表述为真实仿真大批量稳定。物理碰撞统计仍缺失，严格 clean pass 尚未实现。A/B/C 的实际路线覆盖需要由真实批次验证，不能由 intended_hole 预先假定。

### Final result

PASS（批量控制、断点续跑、结果合同和汇总统计的模拟进程验收通过；真实 Gazebo 大批量实验尚未运行）。

未执行构建：AGENTS.md 禁止在未获用户明确许可前运行构建命令；本次仅修改 Python、YAML 和 Markdown。


## 真实 Gazebo 冒烟批次（6 轮）

### 运行配置

- 输出：`/tmp/nav_batch_smoke`。
- 场景：`right_upper_to_center_0001` 至 `0006`，目标洞均设为 A。
- 固定 ROS Domain 71，串行无界面运行。
- 总墙钟时间约 673.5 s；每轮平均 112.2 s。
- 未重新构建，使用现有工作区 `/home/gwood/bit_ws_mnt`。

### 原始结果

| 场景 | action | 结果 | GZ 最终/最近目标距离(m) | 最大定位误差(m) | SMAC exhausted | 轨迹校验失败 |
|---|---|---|---:|---:|---:|---:|
| 0001 | TIMEOUT | VALID_FAIL | 10.794 / 10.119 | 1384.793 | 29 | 29 |
| 0002 | TIMEOUT | INFRA_INVALID，GT_Z_UNHEALTHY | 1723.919 / 10.332 | 1726.250 | 46 | 306 |
| 0003 | TIMEOUT | VALID_FAIL | 11.339 / 10.546 | 345.619 | 72 | 251 |
| 0004 | TIMEOUT | VALID_FAIL | 9.341 / 6.698 | 1.614 | 0 | 8 |
| 0005 | TIMEOUT | VALID_FAIL | 6.837 / 6.597 | 165.720 | 74 | 273 |
| 0006 | TIMEOUT | VALID_FAIL | 10.405 / 2.883 | 497.563 | 96 | 71 |

合计：5 个有效导航失败、1 个环境无效、0 个几何任务通过、0 个目标洞入口到达、0 个到点。主要失败为 4 次 SMAC_OPEN_EXHAUSTED 和 1 次 INTENDED_HOLE_NOT_ENTERED。

0002 的 GZ z 最低为 -12076.424 m，按真值健康合同归为 INFRA_INVALID，未混入导航成功率。其余轮次即使定位误差很大，只要 GT 和采集时效健康，就保留为有效导航失败。

### 控制器验收

- 六轮 `summary.json`、GT、samples、paths、route cells、穿门明细和报告全部存在。
- 没有 `process has died`，批次结束后无残留 Gazebo、Point-LIO、Nav2 或采集进程。
- 对六个已完成场景执行 `--resume`，全部 `RUN_SKIP`，`executed_this_invocation=0`，未重复刷样本。
- 批次只完成指定 6 轮，状态正确保持 PARTIAL，而不是把整个 120 轮批次标为 COMPLETE。
- 数据目录约 101 MiB；按当前体量估算 120 轮约 2 GiB，磁盘不是当前瓶颈。

### 实验设计检查

对 120 对样本的静态最短四连通 Witness 路径套用当前门线：

- 右上 40 条均未穿 A；
- 右下 40 条均未穿 B；
- 左侧 40 条均未穿 C，其中 17 条穿 A、1 条穿 B、22 条不穿三门。

当前采样区域、intended_hole 分配与门线几何存在错配。真实前 6 轮也均为目标 A 入口 0 次，与这一风险一致。不能直接把当前任务分配扩大到 120 轮用于三洞性能对比。

### 结论与下一步

真实批量控制、数据完整性、失败分流、汇总和断点续跑 **PASS**；本轮导航任务 **FAIL**，A 洞目标分配与路线覆盖 **NEEDS_FIX**。

不继续盲目扩大样本。下一步先用 0004（SMAC=0、仅 8 次校验失败）分析规划/执行阻断，用其余轮次分析定位漂移，并重新校准三洞任务分配与门线。物理碰撞统计仍未接入。


## 五轮失败链分析（排除 0002）

### 分析方法

对 0001、0003、0004、0005、0006 对齐 goal_sent、GT、map→base_link 估计、cmd_vel_mpc、/opt_path、SMAC 日志和 guide/candidate 硬格。`anchor_error` 是 map→base_link 与 GZ 的平面误差，`localization_valid` 只表示 TF/LIO 时效可用，不代表估计正确。

### 出生与运动时间轴

| 轮次 | 观察期 GZ 位移(m) | 发目标时误差(m) | GT 路程(m) | 接受轨迹最后时刻(s) | 首次 SMAC 耗尽(s) | 主要时序 |
|---|---:|---:|---:|---:|---:|---|
| 0001 | 0.567 | 2.774 | 0.881 | 4.84 | 5.118 | 出生阶段已失真；车辆几乎不动，随后估计持续发散 |
| 0003 | 0.622 | 0.081 | 4.349 | 18.44 | 2.373 | 初始估计正常；SMAC 原始起点已阻挡，随后误差超过 0.5 m |
| 0004 | 0.065 | 0.066 | 30.439 | 86.00 | 无 | 定位长期健康；局部安全前缀和参考超时导致间歇运动 |
| 0005 | 0.391 | 1.287 | 26.529 | 53.81 | 25.589 | 发目标前已有误差；运动一段后搜索失败并停车 |
| 0006 | 0.611 | 0.242 | 16.723 | 21.41 | 4.463 | 早期 candidate 碰撞和定位误差先出现，随后搜索失败 |

0001 的 GT 最大速度仅 0.106 m/s，cmd_vel_mpc 最大 3.36 m/s；最终 LIO 速度约 26.72 m/s 而 GT 约为 0，不能用其后续 SMAC 数据评价洞或全局路径。0003 在首次 SMAC 耗尽时原始起点 cost=254，投影后的 used start 为 165，目标 5x5 全自由。0005、0006 同样是 used start 高代价、邻域有阻挡，而目标自由。SMAC 失败主要发生在起点及其连通区域，不是随机目标点落在障碍里。

### 0004 专项：不是 SMAC 无路

- 43 条可评估 guide 硬格为 0，最低 ESDF=0.316 m；candidate 最低 ESDF=-0.071 m，21 条 candidate 有硬格。
- 26 次 full candidate collision 后发布 safe prefix；接受轨迹共 28 条，说明执行主要依赖截断后的短轨迹。
- 接受轨迹间隔中位数 3.401 s、最大 5.001 s；150 个含 opt_path_age 的样本中 93 个超过 3 s。
- 源码只在新候选通过校验时发布新 `/opt_path`（`minco_planner.cpp:1279-1383`）。规划器可按轨迹结束时间继续认为旧轨迹有效（`minco_planner.cpp:1261-1266,2041-2048`），但 MPC 按消息头年龄超过 3 s 拒绝参考（`minco_mpc_controller.cpp:528-533`）。两者没有相同的旧轨迹有效期合同。
- 该轮 123 次 yaw optimization fallback，可能增加朝向相关轨迹难度，但现有数据不能把它定为根因。
- 采集器观测到 lidar/IMU 年龄中位数约 2.00/1.51 s；0005 约 0.97/0.49 s。需要进一步区分采集器回调积压和实际传感器/规划管线延迟。
- 0004 最终仍在运动（GZ 速度 1.421 m/s），不是完全静止死锁；它因局部轨迹安全性、参考更新和较长绕行共同未能在 90 s 内到点。

### 五轮共同证据

1. 所有 action TIMEOUT，所有目标洞进入/穿越和到点均为 0。
2. 路线硬格中 global_cost>=253 的样本为 0，不支持“candidate 主要因 PGM 黑格被拒绝”的解释；candidate 的 ESDF/ROG 类型问题更直接。
3. 0005 guide 有 4 条低净距路径，0006 guide 有 13 条；0001、0003 大量 guide 为 NO_MAP_DATA，不能把 guide 一律视为安全。
4. MPC 的 3 s 超时保护普遍生效。0001、0003、0006 的接受轨迹分别只持续到目标后 4.84、18.44、21.41 s，之后长期无新参考并输出零速。
5. 随机 PGM 合法点不保证出生初始化稳定。0001、0005 在 goal_sent 前已分别漂移/滑移 0.567、0.391 m 且估计误差达 2.774、1.287 m，应从规划对照中单独标记。

### 结论

- 0001：出生初始化/物理阻滞与定位失真主导，不能用于评价 SMAC 或洞。
- 0003：初始定位正常，但早期起点阻挡、候选碰撞和定位失真耦合，不能归为单一全局规划缺陷。
- 0004：最适合分析局部规划与控制。主要是 guide 安全而 candidate 不安全、safe-prefix 依赖及 /opt_path 新旧有效期合同不一致；不是 SMAC 搜索失败。
- 0005：发目标前定位已退化，后续搜索失败和传感器年龄增大使其不能作为干净规划对照。
- 0006：早期 candidate 碰撞先出现，随后定位误差与 SMAC 起点高代价共同阻断。

### 下一轮需要补的证据

1. 用 0004 同 seed 做轻量采集对照，记录 planner perf、/opt_path 发布时间、传感器年龄和 MPC 零速，验证采集负载是否影响 3.4 s 更新间隔。
2. 做确定性旧轨迹合同测试：保留一条安全且未到结束时间的轨迹，停止产生新候选，核对规划器不刷新与 MPC 3 s 零速是否同时发生。不能只调大 3 s。
3. 增加出生门控：goal_sent 前 GT 位移和估计误差超限时不发目标，标为初始化无效。
4. 补充原始 `/aft_mapped_to_init` x/y 与 map→base_link 的分量对照，区分 LIO 局部轨迹和其他 TF 锚定变化。
5. 在完成上述对照前不扩大为 120 轮，不把五轮失败统一归因于洞口、SMAC 或 MINCO。


## 夜间批次暂停与清理修复

### 现象与数据

- 第一批 `/tmp/nav_batch_smoke` 完成 15/120 轮后暂停，第二批 `/tmp/nav_batch_seed_20261130` 完成 16/120 轮后暂停，共保留 31 轮结果。
- 两批最后三轮均为 `RUNNER_RETURNCODE_1`。单轮启动器内的三次启动均只打印 `Waiting for service map_server/get_state` 和 `Waiting for service controller_server/get_state`，没有进入 `Configuring map_server`。
- 第一批 0010 还记录了 `RTPS_TRANSPORT_SHM Error: open_and_lock_file failed`，并触发外层 600 s 看门狗。

### 根因

`sim_harness.sh` 的清理规则没有匹配 `/opt/ros/humble/lib/nav2_lifecycle_manager/lifecycle_manager` 和 `/opt/ros/humble/lib/tf2_ros/static_transform_publisher`。失败启动后，这些进程留在同一 ROS Domain 中，与新节点重名并继续持有 DDS 资源。进程清单中能看到各次失败启动对应参数文件和出生点的大批残留实例。清理 `/dev/shm/fastrtps_*` 时这些旧进程仍存活，进一步破坏后续服务发现。

原 `run_cave_experiment.sh` 还先 `wait` 卡住的 `ros2 launch`，再调用清理脚本，导致外层看门狗到期前可能一直无法清理子节点。

### 最小修改

- `tools/nav_acceptance/sim_harness.sh`：补充上述两个实际可执行文件路径的清理匹配。
- `tools/nav_acceptance/run_cave_experiment.sh`：先请求 launch 停止，立即清理整个仿真环境，再回收 launch；不改变导航、规划、控制、地图或采集参数。
- 两个批次 manifest 保留旧 runner SHA-256、升级原因和新 SHA-256；既有 31 轮结果及状态不变。

### 验证

- `bash -n` 和两个 Python 回归套件通过：洞口 8/8、批量控制 3/3。
- 清理后复跑第一批 `right_upper_to_center_0013`：第一次启动即进入采集并正常写出结果，不再重试三次；action 为 TIMEOUT，属于导航结果而非启动失败。
- 该轮退出后 `lifecycle_manager`、`static_transform_publisher`、Gazebo、bridge 和工作区节点均无残留。
- 未执行构建：本次只修改 shell 和文档，AGENTS.md 禁止未授权构建。

### 恢复口径

从 `/tmp/nav_batch_smoke` 断点续跑，前 15 轮全部 `RUN_SKIP`，从 0016 开始；一次只运行一批。当前采样区域、intended_hole 与门线错配仍未修复，恢复运行是为了取得数据，不代表该实验口径已经通过验收，也不提前解释成功率。
