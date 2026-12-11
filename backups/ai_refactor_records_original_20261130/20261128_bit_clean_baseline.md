# 北理 MINCO 干净基线恢复与验收记录

## User Intent

用户认为当前代码在北理源码上叠加了过多实验补丁，要求停止继续堆补丁，以北理源码为算法基线重新建立可归因版本。保留当前车模、雷达、2027 地图、仿真配置和实验数据；GT 只用于评估，不回灌导航。

## Scope

- 归档并恢复 `src/navigation/minco_planner` 中有实际内容差异的 20 个文件。
- 构建 `minco_planner`，运行 2025/2027 开阔地和 2027 B 洞场景。
- 不修改车模、雷达、地图、Point-LIO、仿真子模块及参数。

## Out of Scope

- 本次不重新移植精确 EDT、半栅格校验、隧道 mask、时间缩放或优化重试。
- 本次不根据受定位漂移污染的 B 洞数据继续调 MINCO。
- 不执行任何 Git 暂存、提交、合并、回退命令。

## Explorer Findings

恢复前规划器相对 `HEAD=8288b75` 的实际内容差异为 20 个文件、1156 行新增和 66 行删除。通用安全修复、2027 场地适应、优化行为改变和实验诊断混在主流程中。新增的直接时间缩放会把缩放后轨迹存入 `last_traj_`，下一轮再截取其余段时间作为热启动初值，形成额外的时长累积链条；北理原版只复用优化器求出的时间，没有该旁路。

## Modifier Changes

### Files changed

恢复 `src/navigation/minco_planner` 下 20 个有内容差异的文件，使其内容与北理仓库 `HEAD` 完全一致。恢复后 `git diff --exit-code -- src/navigation/minco_planner` 返回 0。

### Preserved

- 当前仿真子模块、车模、雷达、2027 地图及参数保持不变。
- 全部历史实验数据保持不变。
- 恢复前完整规划器保存在：
  `/home/gwood/navigation_versions/20261128_pre_bit_clean_baseline`
- 归档包含完整 `minco_planner`、工作区 diff 和状态清单，并已用 `diff -qr` 验证一致。

### Intentionally removed from the active planner

直接时间缩放、`last_traj_time_scaled_`、隧道 mask、arena boundary、本轮 candidate/attempt/time-scale 重诊断及其他未逐项重新验收的规划器改动。

## Build

命令：

```bash
source /opt/ros/humble/setup.bash && colcon build --symlink-install \
  --executor sequential --parallel-workers 1 --packages-select minco_planner \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

结果：通过，`1 package finished [20.9s]`。只有已有 ROGMap 头文件警告，没有编译或链接错误。

## Experiments

统一使用 `tools/nav_acceptance/run_cave_experiment.sh`，每轮前清理仿真和 DDS 残留。真值只用于评价。

### 2025 开阔地

数据：`/home/gwood/bit_clean_baseline_20261128/2025_open/2025_open_off`

- action：`SUCCEEDED`。
- 最终 GT 距目标：`0.2337 m`，满足 `0.35 m` 验收距离。
- 最终定位误差：`0.0434 m`；全程最大定位误差：`0.1250 m`。
- GT 路程：`3.5050 m`。
- 轨迹校验失败、SMAC 搜索失败、进程死亡：均为 0。
- 结论：基础导航与定位通过。

### 2027 开阔地

数据：`/home/gwood/bit_clean_baseline_20261128/2027_open/2027_open_off`

- action：`SUCCEEDED`，车辆真实移动 `4.1589 m`。
- 最终 GT 距目标：`0.3746 m`，略高于 `0.35 m` 验收距离。
- 最终定位误差：`0.4584 m`，超过 `0.30 m` 参考阈值。
- 轨迹校验失败、SMAC 搜索失败、进程死亡：均为 0。
- 结论：基础运动链路可用，但严格物理到点与定位精度未通过，不能只凭 action 判 PASS。

### 2027 B 洞，60 秒

数据：`/home/gwood/bit_clean_baseline_20261128/b_goal_run1/right_b_goal`

- action：`TIMEOUT`。
- GT 距 B 最小为 `0.9138 m`，最终为 `3.1827 m`，没有真实到点。
- 车辆 GT 路程 `8.9060 m`，但最终回到 `(11.6697, 12.9775)` 附近。
- 定位误差在约 5 秒动作后超过 `0.3 m`，随后超过 `1 m`、`5 m`、`20 m`；最终达到 `153.17 m`，最终估计位置为 `(30.206, -139.071)`。
- 日志有 83 次轨迹校验失败、81 次 SMAC open exhausted、32 次 not traversable，但大量失败与严重漂移同时存在，不能据此判定 MINCO 是首要根因。
- A/B 探针存在 FREE/PASSABLE 样本，也有净距不足样本；该分类数据不能抵消定位输入已失真的事实。
- 结论：B 洞 NEEDS_FIX，但本轮不是可用于评价 MINCO 安全或洞穴通过能力的有效对照。

## Auditor Review

- [x] 恢复前完整归档并校验。
- [x] 恢复后规划器与北理 `HEAD` 内容一致。
- [x] 构建通过。
- [x] 2025 开阔地真实到点。
- [x] 2027 开阔地基础运动验证，严格指标未全通过。
- [x] B 洞使用 action、GT 和定位数据联合判断，未把 action 或日志计数单独当结论。
- [x] 仿真已清理，无活动实验进程。

当前北理基线不再发布实验版 `candidate_attempt` 等诊断话题，因此采集器将正常轨迹记为 `normal_command_unmatched`；这些计数不能当作旧实验版的 accepted 统计，也不能直接套用旧的离线安全复核结果。

仿真 YAML 中仍保留 `tunnel_mask`、`envelope_aware` 等实验配置键，但北理基线没有对应读取者，不能把这些键当成已启用功能。仿真子模块中的部分 contract test 也仍断言实验版源码特征；本次按边界未修改子模块，这些测试不能作为当前干净基线的有效验收依据。

## Conclusion and Next Boundary

干净基线说明：北理规划器在 2025 开阔地可正常工作；2027 仍存在定位精度问题，B 洞附近会发生灾难性漂移。下一步应先对 2027 洞口前后的雷达、IMU、Point-LIO 和 TF 做同时间段受控对照，定位稳定后再评价规划器。不要在本轮 B 洞数据上继续增加碰撞权重、时间缩放或隧道特判。

精确 EDT、半栅格校验等旧修改只保存在实验归档中；后续若要重新进入主线，必须一次只移植一项，并重复 2025 开阔地、2027 开阔地和定位有效的 B 洞验收。

## Final Result

NEEDS_FIX：干净算法基线已建立并构建验证，但 2027 定位与 B 洞任务尚未通过。
