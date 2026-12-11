# 验收器独立 TF/LIO Executor 与时效失败关闭改造记录

日期：2026-11-21  
状态：**PASS（2025/2027 实际回归均通过）**

## User Intent

修复 2025 高负载下验收器读取旧 TF 的根因：独立轻量执行器持续取 TF；base TF 与 LIO 时间戳不一致时整轮失败关闭；不通过加大 KEEP_LAST、改 BEST_EFFORT 或修改 Point-LIO 掩盖问题。

## Scope

- `tools/nav_acceptance/cave_experiment.py`
- `tools/nav_acceptance/analyze_localization_experiment.py`
- `tools/nav_acceptance/cave_experiment.yaml`
- `tools/nav_acceptance/localization_experiment.yaml`
- `tools/nav_acceptance/README.md`
- `src/simulation/sentry_simulation/test/test_simulation_contract.py`
- 实验记录与版本快照

## Out of Scope

- Point-LIO 发布内容、yaw 修复和滤波器
- TF topic/frame、QoS reliability、KEEP_LAST 深度
- 导航、规划、控制、ROGMap 和仿真车模
- Git 写操作与 C++ 构建

## Explorer Findings

最小复现已证明：主采集循环 `spin_once` 每次只取一个回调，高负载时每个 TF 订阅输入约 24TF/s、实际只处理约 8TF/s，有限 KEEP_LAST 历史覆盖未取样本。Listener 因此得到不连续 base TF。2025 高点云负载只是触发条件，实际导航 TF 正常。

## Modifier Changes

### 独立定位执行器

- 新增独立 `tf_node`，仅承载 TransformListener 与 `/aft_mapped_to_init`。
- 使用独立后台 `SingleThreadedExecutor`，不再让重型主循环处理 TF/LIO。
- 主 BasicNavigator 与定位节点分属不同 executor，不将同一节点加入多个 executor。
- `close()` 先 shutdown executor、join 线程，再销毁定位节点与导航节点。

### 时间对齐与失败关闭

- `current_est(lio)` 按 LIO header stamp 查询 `map→base_link`，避免拿最新 TF 与主循环旧 LIO 比较。
- 精确时间查询最多等待 100ms，容纳 Point-LIO 先发布 odom、随后发布 TF 的瞬时竞争。
- 新增 `est_stamp/lio_stamp/tf_lio_skew_ms/localization_valid/localization_invalid_reason`。
- 两个实验 YAML 均配置 `max_tf_lio_skew_ms: 500.0`。
- 任一样本出现 `TF_LIO_SKEW/EST_UNAVAILABLE/LIO_UNAVAILABLE`，整轮 `localization_valid=false`，summary/report 的 `anchor_error=null`。
- 分析器对无效轮次置空估计路程、路程比、定位/yaw 误差、假运动及估计到点指标，保留 GT、传感器、无效样本数和原因。

### Behavior preserved

- Point-LIO、TF QoS、KEEP_LAST、topic/frame 和导航运行行为完全不变。
- GT 仍只用于评估，不回灌导航。
- 旧 CSV 缺少时效字段时分析器保持原兼容路径；新生成数据启用失败关闭。

## Auditor Review

### 静态与构造测试

目标测试：`5 passed, 35 deselected`。

1. 独立 TF 节点、Executor、后台 spin 与清理路径检查。
2. 构造 16000ms TF/LIO 偏差样本：整轮 INVALID，err_end/err_max、路程比、yaw、假运动等全部为 null。
3. 此前 base_link yaw、launch 和 IMU 三项测试保持通过。
4. Python AST 与 YAML 解析通过。

### 2025 实际仿真迭代

- v1：独立 TF Executor 已消除 16s 旧 TF，但主循环 LIO 与最新 TF 异步，最大 skew 600ms，按规则 INVALID；未放宽阈值。
- v2：改为按 LIO 时间戳查 TF，skew=0ms、VALID，但发现主循环 LIO 年龄中位约 485ms，误差被采样滞后放大。
- v3：将 LIO 也移到轻量 Executor，LIO 年龄中位约 -10.5ms；一次 odom 先于 TF 到达导致 EST_UNAVAILABLE，按规则 INVALID。
- v4：精确时间查询增加 100ms 等待后，32 行样本全部 VALID、skew=0ms，LIO 年龄中位约 -5ms、范围约 -71~99ms。
- v4 指标：err_end=0.007m、err_max=0.140m、motion_est_gt_ratio=0.991995、GT 到点 0.204632m、action SUCCEEDED。最大定位误差较此前独立探针 0.2171m 进一步降低。

数据：`/home/gwood/localization_tf_executor_fixed_v4_20261121`。

### 2027 实际仿真回归

用户明确授权后使用 sudo 恢复 `/home/gwood/bit_ws_mnt` bind mount，确认 HEAD 与 Point-LIO 二进制路径正常，再运行同一修复版本的 `2027_open_off`。

- 35 行样本全部 VALID、无效样本 0、TF/LIO skew=0ms。
- LIO 年龄中位约 112ms、范围约 39~125ms，符合该场 8Hz 采样节奏。
- err_end=0.179m、err_max=0.239m、motion_est_gt_ratio=0.976739、GT 到点 0.194365m、action SUCCEEDED。
- 无 odom timeout、轨迹校验失败、ROG 查询失败或进程死亡。

2025/2027 汇总：`/home/gwood/localization_tf_executor_fixed_v4_20261121/analysis.json`。

### Issues found

暂停期间 bind mount 曾消失；获得用户明确授权后已恢复。该阻塞已解除，无剩余本任务功能问题。

### Build and checks not performed

- 用户明确授权后执行 `colcon build --symlink-install --executor sequential --parallel-workers 1 --packages-select sentry_simulation --cmake-args -DCMAKE_BUILD_TYPE=Release`，单包构建通过，总耗时 2.98s；仅有既有 CMP0074/PCL_ROOT 开发警告，无错误。日志：`/tmp/sentry_simulation_tf_executor_build_20261121.log`。
- 构建后再次运行目标测试：5 passed, 35 deselected。
- 未运行全量契约测试；仅声明上述 5 项目标测试。

## Final result

**PASS**：独立 Executor、LIO 时间对齐和整轮失败关闭均已实现；构造失效样本能正确抑制全部估计漂移指标，2025/2027 实际仿真均为 VALID 且真实到点、定位误差和路程比正常。Point-LIO、TF QoS 与导航运行代码未改。