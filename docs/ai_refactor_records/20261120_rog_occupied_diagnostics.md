# ROGMap 洞穴 OCCUPIED 判因诊断与阈值边界修复记录

日期：2026-11-20  
范围：ROGMap 投影分类可观测性、洞穴实验采集字段、包含阈值的浮点比较  
结果：**DIAGNOSTIC_PASS（新话题与重链验证通过；健康样本中 OCCUPIED 未复现）；洞穴系统仍 NEEDS_FIX**

## User Intent

继续解决 2027 场地洞穴无法通过问题，本轮优先检查“ROGMap 把洞识别为墙”的分支。要求先依据数据定位，不把 ESDF 净距、定位失真和 ROG 分类混为同一原因。

## Scope

- 区分最终 `OCCUPIED` 的不同来源。
- 在现有 ROG 可视化链路增加逐格分类原因和垂直占据率。
- 扩展 `cave_experiment.py` 的采样、汇总和报告。
- 修复分类源码中“包含阈值”比较的浮点边界误差。
- 不改变现有地形阈值、topic/frame/QoS、ESDF 或规划参数。

## Out of Scope

- 不把 `OCCUPIED` 一律改为 `PASSABLE`。
- 不调整 `surface_height_delta_max`、`wall_height_delta_min`、`tunnel_height_delta_*` 或占据率阈值。
- 不修改 Point-LIO、GICP、PGM、tunnel mask、SMAC、MINCO 或 MPC。
- 不宣称洞穴已经贯通。

## Explorer Findings

### 现有数据状态

上一轮正式数据目录位于 `/tmp`，当前已被系统清理：

- `/tmp/cave_experiment_20261119_141827/right_ab`
- `/tmp/cave_experiment_b_20261119/right_b_goal`
- `/tmp/cave_experiment_c_20261119/c_side`

文档中的汇总结论仍有效：

- A 静止实验 71 个样本没有 OCCUPIED，主因是 ESDF 净距不足；
- B 对照的 A 探针出现过 2 个 OCCUPIED；
- C 探针出现过 1 个 OCCUPIED。

由于原始 CSV 不在，不能事后确定这些少量 OCCUPIED 的 `raw_reason` 和垂直占据率。本轮必须重新采集，不能凭汇总猜测。

### OCCUPIED 的三条来源

`src/perception/rog_map/src/rog_map/projection_layer.cpp` 中，最终 `layer_type=100` 可能来自：

1. `SOLID_VERTICAL_WALL`：H 和垂直占据率达到实体墙门限；
2. `AMBIGUOUS_OCCUPIED`：既不是薄表面，也不满足实体墙或中空隧道条件；
3. `NEIGHBORHOOD_HOLE_FILL`：原始柱为 FREE/UNKNOWN，但 8 邻域补洞将其最终类型改为 OCCUPIED。

旧 `layer_type` 只输出 0/33/66/100，旧采集器只记录分类、置信度、H 和 ESDF，无法区分以上三者。

### 分类死区与迟滞语义

当前仿真参数：

```text
surface_height_delta_max = 0.15
wall_height_delta_min = 0.17
wall_occupancy_ratio_min = 0.70
tunnel_height_delta_min/max = 0.24/0.60
tunnel_occupancy_ratio_max = 0.60
hysteresis_enable = false
mask_filter_en = true
fill_occ_min = 8
denoise_occ_max = 0
```

在 H=0.15~0.24 m 且占据率未达到实体墙门限时，柱会进入 `AMBIGUOUS_OCCUPIED`。这是一处明确的候选原因，但是否解释实际洞穴 OCCUPIED，必须由重采数据回答。

现有迟滞逻辑即使开启，也是“OCCUPIED 立即进入、FREE/PASSABLE 延迟退出”，不能抑制单帧 OCCUPIED 进入。因此不能简单把 `hysteresis_enable=false` 当成唯一根因。

### 确定的浮点边界错误

分类器计算：

```cpp
height_delta = span_steps * resolution;
vertical_occupancy_ratio = (occupied_count - 1) * resolution / height_delta;
```

在仿真 `resolution=0.05`、H=0.25 m、4 个占据体素时：

```text
理论 H = 0.25
理论 ratio = 3 × 0.05 / 0.25 = 0.60
IEEE 双精度 ratio = 0.60000000000000009
```

源码使用 `ratio <= 0.60` 表示包含阈值，但浮点结果会比 0.60 大约 `8.3e-17`，导致本应满足 `HOLLOW_TUNNEL` 的边界样本进入 `AMBIGUOUS_OCCUPIED`。

这是静态可复现的确定缺陷，但尚不能声称它解释 B/C 的所有 OCCUPIED。

## Modifier Changes

### Files changed

1. `src/perception/rog_map/src/rog_map/projection_layer.cpp`
2. `src/perception/rog_map/include/rog_map/rog_map_visualizer.hpp`
3. `src/perception/rog_map/src/rog_map/rog_map_visualizer.cpp`
4. `src/perception/rog_map/include/rog_map_ros/rog_map_ros2.hpp`
5. `src/perception/rog_map/README.md`
6. `tools/nav_acceptance/cave_experiment.py`
7. `tools/nav_acceptance/README.md`
8. 本记录。

### Key changes

#### 逐格分类原因

新增 best-effort 诊断话题：

```text
/rog_map/layer_reason
```

`nav_msgs/OccupancyGrid` 编码：

| 值 | 含义 |
|---:|---|
| 0 | INSUFFICIENT_OBSERVATION |
| 1 | EMPTY_COLUMN |
| 2 | THIN_SURFACE |
| 3 | SOLID_VERTICAL_WALL |
| 4 | HOLLOW_TUNNEL |
| 5 | AMBIGUOUS_OCCUPIED |
| 6 | NEIGHBORHOOD_HOLE_FILL |

原因 6 只在 `hole_filled=true` 且最终类型为 OCCUPIED 时输出，其他情况保留柱分类的 `raw_reason`。

#### 垂直占据率

新增：

```text
/rog_map/layer_occupancy_ratio
```

使用相同 OccupancyGrid 几何和 QoS，数据为 0~100 的百分比。配合原因 3/5、H 和 ESDF，可以直接判断是实体墙、阈值死区、占据率临界还是邻域补洞。

两个话题均只在有订阅者时构造和发布数据，不改变分类、mask 或 ESDF。

#### 洞穴采集与报告

`samples.csv` 新增：

- `rog_reason`；
- `rog_occupancy_ratio`。

`summary.json` 每个探针新增：

- `occupied_reason_counts`；
- `occupied_height_delta`；
- `occupied_occupancy_ratio`；
- `occupied_esdf`。

`report.md` 增加“OCCUPIED 判因”列。原始逐时刻数据仍保留在 CSV 中。

采集器不强制等待新话题，因此仍能诊断旧二进制并明确显示缺少原因数据；正式新实验应确认 `topics_received` 包含 `reason` 和 `occupancy_ratio`。

#### 包含阈值浮点修复

在 `classifyCell()` 内使用 `1e-9` 的数值比较容差，仅恢复源码比较符号已经表达的包含边界语义：

- 薄表面 H 上界；
- 实体墙 H 下界和占据率下界；
- 隧道 H 上下界和占据率上界。

没有改变任何配置值，也没有扩大有物理意义的阈值范围。

### Behavior preserved

- ROG 占据更新、分类规则、mask、ESDF 和规划输入不变。
- 现有 topic、frame、消息类型和 QoS 不变。
- 新话题只用于诊断，不被规划器订阅。
- 所有地形阈值和车辆包络参数不变。

### Behavior intentionally adjusted

- 数学上恰好位于分类阈值的样本不再因 IEEE 舍入误差落到相邻类别。
- 洞穴报告可以直接分解 OCCUPIED 的来源，不再只显示“存在墙”。

## Auditor Review

### Checks performed

- [x] 检查分类、状态保持、邻域补洞和发布链。
- [x] 检查新 publisher 的声明、创建、订阅者检测、绑定和发布是否齐全。
- [x] Python AST 和 shell 语法检查通过。
- [x] `git diff --check` 通过。
- [x] 用构造样本调用真实 `summarize()` 和 `write_report()`，确认 `AMBIGUOUS_OCCUPIED` 计数及占据率统计进入报告。
- [x] 数值复现 H=0.25/ratio=0.60000000000000009，并验证容差恢复包含阈值语义。
- [x] `rog_map` 单线程顺序构建通过（15.7 s），日志 `/tmp/rog_map_build_20261120.log`。
- [x] A/B/C 首轮自动重采完成，输出 `/home/gwood/cave_experiment_20261120_rog_reason`。
- [ ] 新话题实采未成功：三个场景均未收到 `reason` 和 `occupancy_ratio`，不能用于新判因或浮点修复验证。

### Build and first runtime attempt

用户授权后已通过 `pkexec` 恢复 bind mount，并构建 `rog_map`。二进制检查确认：

- `build/rog_map/librog_map.a` 和 `install/rog_map/lib/librog_map.a` 均包含 `layer_reason`、`layer_occupancy_ratio`；
- `install/minco_planner/lib/libminco_planner.so` 仍是 2026-11-18 15:02 的旧文件，只包含旧 `layer_type`，不包含两个新话题。

`rog_map` 在 CMake 中以 `STATIC` 库构建，ROGMapROS 又通过头文件内联进 MincoPlanner。运行日志明确显示 ROGMap 在 MincoPlanner 插件内创建。因此，只重编 `rog_map` 不会更新已经静态链接进 `libminco_planner.so` 的分类和发布代码；必须再重编 `minco_planner`，不能用本轮运行验证新代码。

首轮数据保留为旧逻辑复现：

- A：定位健康，FREE/PASSABLE，无 OCCUPIED，71 个样本全部 ESDF<0.30；GT 最终距 A 1.973 m。
- B：A 探针有 2 个 OCCUPIED，H=0.30/0.20，但对应锚定误差约 0.567/0.379 m，均超过 0.30 m 健康门；没有原因和占据率，不作新分类定因。整轮最大锚定误差 10.105 m。
- C：无 OCCUPIED，出现 UNKNOWN/PASSABLE；action SUCCEEDED，GT 距 C 最小和最终均为 0.282 m，但本轮不用于证明洞穴算法修复。

### Linked runtime verification

用户随后授权重链 `minco_planner`。构建结果：

```text
Finished <<< minco_planner [20.5s]
Summary: 1 package finished [20.6s]
```

日志：`/tmp/minco_planner_rog_reason_build_20261120.log`。输出只有既有 unused-parameter/ignored-qualifiers/unused-function 警告。

二进制检查确认 `install/minco_planner/lib/libminco_planner.so` 同时包含：

- `/rog_map/layer_type`
- `/rog_map/layer_reason`
- `/rog_map/layer_occupancy_ratio`

正式数据：`/home/gwood/cave_experiment_20261120_rog_reason_linked`。三个场景的 `topics_received` 均包含 `reason` 和 `occupancy_ratio`，新诊断链生效。

| 场景 | ROG 结果 | 规划/定位与真值结果 |
|---|---|---|
| A | 无 OCCUPIED；FREE/PASSABLE，含 HOLLOW_TUNNEL | action SUCCEEDED，GT 距 A 最小/最终 0.279 m；锚定误差最大 0.195 m；仍有 53 次目标不可通行 |
| B | 无 OCCUPIED；A/B 探针 FREE/PASSABLE/UNKNOWN | TIMEOUT；18 次 open exhausted、57 次轨迹校验失败；锚定误差最大 8.123 m，GT 最终距 B 11.547 m |
| C | 无 OCCUPIED；UNKNOWN/FREE/PASSABLE | action SUCCEEDED，但 GT 距 C 最小/最终 0.359 m；50 次目标不可通行、16 次轨迹校验失败，不能判干净物理到点 |

合计 227 行样本中无 OCCUPIED。此前旧逻辑少量 OCCUPIED 的对应锚定误差又均超过 0.30 m 健康门，因此当前证据不支持“洞穴被 ROG 稳定分类成墙”作为主故障。

A/C 的 action 成功也不能当作规划链完全通过：日志直到 `Goal succeeded` 前仍持续拒绝原目标，符合已知 `createPlan()` 占位路径/内部 FSM 双轨合同问题。C 的 GT 距离还大于 0.30 m。

### 浮点边界覆盖边界

正式数据中 H=0.25 m 的 8 个样本全部为：

```text
PASSABLE / HOLLOW_TUNNEL / occupancy_ratio=20%
```

这些样本在原逻辑下也会通过，没有自然覆盖“4 个占据体素、理论 ratio=60%”的精确边界。因此：

- 新运行证明诊断链工作，且本轮未复现 OCCUPIED；
- 不能把本轮无 OCCUPIED 全部归功于浮点修复；
- 浮点修复仍是静态 IEEE 数值验证通过，精确 60% 边界的运行时/自动化行为覆盖仍待补。

### Current diagnosis and next boundary

当前不再优先调整 ROG 地形阈值：

1. 没有定位健康的 OCCUPIED 证据支持持续误墙；
2. A/C 仍有 FREE/PASSABLE 但 ESDF<0.30 的拒绝；
3. B/C 仍有 MINCO 校验失败；
4. B 的严重定位失真会独立摧毁规划和验收；
5. A/C 的 action 与持续目标拒绝并存，路径合同仍需单独修复。

下一专项应转向“合法洞心/出口目标 + 连续中心线 + ESDF/朝向包络贯通”，同时保留定位健康和 GT 验收。若未来健康样本再次出现 OCCUPIED，按下表处理：

| 观测 | 后续 |
|---|---|
| SOLID_VERTICAL_WALL | 检查原始占据点，不用 tunnel mask 覆盖 |
| AMBIGUOUS_OCCUPIED | 按 H/占据率判断死区或离散化 |
| NEIGHBORHOOD_HOLE_FILL | 查二维补洞，不改柱级隧道阈值 |

正常墙体专项回归和精确 ratio=60% 自动行为测试仍未完成，不能用本轮探针数据冒充。

### Issues found

- ROG 误墙不是当前数据支持的主阻塞，但间歇分类仍需在后续过洞实验中持续监视。
- B 的定位失真和 A/C 的假/弱成功说明 action 不能单独验收。
- 原始 `/tmp` 数据丢失后，正式诊断已改用 `/home/gwood/cave_experiment_20261120_rog_reason_linked` 持久目录。
- 当前没有 ROGMap 已注册的测试目录，本轮未新增测试脚手架。

## Final result

**DIAGNOSTIC_PASS；系统 NEEDS_FIX**

逐格 OCCUPIED 诊断链、`rog_map` 构建、`minco_planner` 重链和 A/B/C 有效实采已完成。当前健康样本没有 OCCUPIED，不能继续把“洞被识别成墙”当作主因，也没有依据调整 ROG 阈值。浮点包含边界修复已静态数值验证，但精确 60% 边界未在现场自然覆盖。

洞穴仍未完整验收：下一阻塞是 ESDF/连续通道、MINCO 校验、路径合同和定位健康，而不是已证实的固定 ROG 墙体。
