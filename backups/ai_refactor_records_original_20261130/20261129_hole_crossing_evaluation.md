# 洞口穿越判定改造记录

## User Intent

在随机样本生成器之后实现 A/B/C 洞口穿越判定，为后续大批量实验提供统一的物理通过证据。不能把 action 成功、估计位姿到点或车辆接近洞口误判为过洞。

## Scope

- 新增独立 Gazebo 真值穿门判定模块及单元测试。
- 在 `cave_experiment.yaml` 中参数化 A/B/C 门线。
- 将判定接入 `cave_experiment.py`，输出明细、汇总和报告。
- 随机样本 YAML 自动继承同一套门线配置。
- 支持历史轨迹离线复查。

## Out of Scope

- 不修改导航、ROGMap、Point-LIO、PGM、车体或仿真物理。
- 不实现物理碰撞检测、批量成功率汇总和断点续跑。
- 不用 GT 回灌导航或在线改变实验流程。
- 本轮不运行新的 Gazebo 动态任务。

## Explorer Findings

### Files inspected

- `tools/nav_acceptance/cave_experiment.py`：已有 GT、ROG、路径、action 和报告采集链。
- `tools/nav_acceptance/cave_experiment.yaml`：A/B/C 点光源/标记坐标和场景配置。
- `tools/nav_acceptance/generate_random_samples.py`：随机场景 YAML 生成接口。
- `docs/ai_refactor_records/20261121_cave_ab_difference.md`：旧 A 只到入口前，不能作为穿越证据。
- `docs/ai_refactor_records/20261030_chassis_collision_box_revert.md`：A/B/C 坐标及历史口径纠正。
- 飞书问题文档中的 `rmuc_2027_abc.png`：A/B 同侧、C 另一侧的标注图。

### Active logic path

`/sim/ground_truth/odom` → 原始 GT 轨迹文件 → 离线穿门状态机 → `hole_crossings.csv`、`hole_crossing_summary.json`、`summary.json` 和 `report.md`。

### Data flow

每个洞由中心、单位法向、门线半长和前后确认距离定义。对相邻 GT 位置形成的线段求入口面、洞口面和出口面交点，按顺序触发状态机。正向和反向使用独立状态机。

### Risk notes

- A/B/C 坐标来自用户确认的点光源/中间点标记；门线方向和宽度是显式实验判据，不能当成由 STL 自动识别的物理洞宽。
- 单个位置样本可能跳过洞口，因此必须对连续线段求交，不能只检查离散点是否落入门内。
- 只到目标附近不要求穿过出口面，所以“到点”和“穿洞”仍是两个独立指标。
- GT 异常或长时间断档时不能跨段拼接。

### Recommended modification boundary

仅在验收工具中新增离线评估，不改变导航数据流。

## Modifier Changes

### Files changed

- `tools/nav_acceptance/hole_crossing.py`
- `tools/nav_acceptance/hole_crossing_checks.py`
- `tools/nav_acceptance/cave_experiment.py`
- `tools/nav_acceptance/cave_experiment.yaml`
- `tools/nav_acceptance/generate_random_samples.py`
- `tools/nav_acceptance/README.md`
- `docs/ai_refactor_records/20261129_hole_crossing_evaluation.md`

### Key changes

- 完整穿越要求依次穿过 `-confirm_distance`、洞口中心和 `+confirm_distance` 三个平面，交点均满足 `abs(lateral)<=half_length`。
- 支持单个稀疏线段依次跨过三个平面，正反向分别计数。
- 进入后退回、门线外穿过、从入口之后开始、异常 GT 和超时断档均不计完整穿越。
- 记录入口、门线和出口的插值时间、坐标及首次穿越。
- 采集器保存原始 `gt_trajectory.csv`；判定在 `finish()` 中离线执行，不影响实时回调。
- 随机样本生成器继承 `hole_crossing` 和 `hole_gates`，避免两套判定参数。

### Behavior preserved

导航、仿真、地图、控制和 action 行为完全不变。旧实验没有 `hole_gates` 时输出 `NOT_CONFIGURED`，不影响既有采集字段。

### Behavior intentionally adjusted

每轮实验新增 GT 穿越明细与汇总，报告中增加 A/B/C 正反向穿越表。

### Notes

门线预览：`/tmp/random_nav_gates/gates_preview.png`。A/B 正方向为 A→B，C 正方向为标记点指向中央区域；方向名称只是配置定义，不代表地理东西南北。

## Auditor Review

### Checks performed

- [x] 8 个单元测试全部通过：正向、反向、双方向、稀疏单段、只接近、门线外、进入后退回、异常 GT、入口后开始。
- [x] 采集器集成测试通过，合成 A 轨迹得到 1 次 forward 穿越，入口/门线/出口时间分别为 0.3/0.5/0.7 s。
- [x] `gt_trajectory.csv`、`hole_crossings.csv`、`hole_crossing_summary.json`、`summary.json` 和 `report.md` 均生成并回读。
- [x] 历史 `right_ab`、`right_b_goal`、`c_side` 真实日志均为 A/B/C 0 次完整穿越，没有把旧到点或假成功误报为穿洞。
- [x] 随机生成器重新生成 120 个场景，三组数量和原有采样结果保持，YAML 包含三洞配置。
- [x] 门线预览已生成并读取检查。

验证输出：

- 单元测试命令：`/usr/bin/python3 tools/nav_acceptance/hole_crossing_checks.py -v`，8/8 OK。
- 集成输出：`/tmp/hole_crossing_validation/integration/`。
- 历史日志复查：`/tmp/hole_crossing_validation/right_ab/`、`right_b_goal/`、`c_side/`。

### Issues found

当前门线几何来自既有 A/B/C 标记，而不是自动测量实体开口。后续若批量轨迹显示门线位置不合适，应根据真实轨迹和 STL 调整 YAML，而不是放宽成“靠近即通过”。历史负例和合成正例已覆盖，但尚未取得新版本真实正例动态回归。

### Final result

PASS（洞口穿越判定模块、采集集成、构造测试和历史负例复查通过；新版本动态正例待后续批量实验取得）。

未执行构建：AGENTS.md 禁止在未获用户明确许可前运行构建命令；本次仅修改 Python、YAML 和 Markdown。
