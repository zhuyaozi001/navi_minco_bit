# 2027 定位漂移与 base_link yaw TF 受控实验记录

日期：2026-11-20  
状态：**NEEDS_FIX（yaw TF 已构建并验证；B 洞仍有独立阻塞）**

## User Intent

通过受控实验判断 2027 漂移来自北理旧代码、近期洞穴修改、Point-LIO 内部估计、仿真输入或全局校正缺失。GT 只评估，不回灌导航。

## Experiment tooling

新增/更新：

- `tools/nav_acceptance/localization_experiment.yaml`：静止、开阔地、C 洞、2025/2027、GICP off/initial/continuous 参数化场景。
- `cave_experiment.py`：新增 GT/TF/LIO yaw、z、速度、雷达点数与时间戳、原始/滤波 IMU 动态加速度；支持无目标静止实验；记录 `/opt_path` accepted 轨迹。
- `run_cave_experiment.sh`、`simulation.launch.py`：新增 `use_icp`、`gicp_continuous`、`gicp_results_path`、`vertical_dynamic_acceleration_limit` 实验参数，默认保持原行为。
- `analyze_localization_experiment.py`：输出 `analysis.json/csv`。
- 更新 launch/IMU 测试上下文；目标测试通过。未执行 C++ 构建。

## Completed evidence

数据：

- `/home/gwood/localization_experiment_20261120`
- `/home/gwood/localization_yaw_probe_20261120/2027_open_off`

### 静止与 GICP

2027 静止 20s（GICP off）：最大平面误差 0.0626m，末端 0.0228m；雷达约 1.0~1.2 万点/帧，offset_time=0。初始 GICP 与连续 GICP 均能高质量匹配，inlier 约 0.99、overlap 约 0.998。

连续 GICP 静止段的估计路程和假运动计数高于 off，说明连续校正本身有厘米级扰动，但不能解释运动中的米级失真。

GICP open_initial 场次出现 map_server 心跳重置，采集未通过 ready 检查；这些日志保留，但不作为运动对照结论。

### 决定性 yaw 对照

开阔地运动中，GT 车体持续旋转，而 `map->base_link` 估计 yaw 在所有样本中严格为 0。最初曾据此怀疑 LIO yaw，但补采 `/aft_mapped_to_init` 后确认：

- LIO 内部 yaw 能跟随 GT 旋转；
- LIO yaw 绝对误差中位数仅 0.068°，最大 17.97°，快速旋转时有滞后；
- base_link TF yaw 始终固定 0；
- 同一轮末端平面定位误差达到 1.215m。

因此不能把 base_link 固定 yaw 当成 LIO 内部姿态不旋转。

## Root cause

`src/perception/Point-LIO/src/laserMapping.cpp` 中 `camera_init→base_link`：

- 平移杆臂使用 `q.setRPY(0,0,yaw_pose)`；
- 但发布旋转被硬编码为 `(w=1,x=y=z=0)`；
- `base_link_tf_real_yaw: true` 在原源码中没有声明或读取，运行二进制也不包含该参数。

这使 Nav2 footprint、MPC 当前姿态和 RViz 包络朝向与真实车辆不一致。真实车旋转时，控制器拿到的 base_link yaw 仍为 0，姿态反馈被破坏，并可间接加剧平移定位、ROG 和规划问题。

这属于北理现有源码缺陷/无效配置，不是最近 mask、MINCO 或静态黑格代码引入。当前实验不能证明所有平移误差都由它引起，但它是必须先修复的确定缺陷。

## Modifier Changes

文件：

- `src/perception/Point-LIO/src/parameters.h`
- `src/perception/Point-LIO/src/parameters.cpp`
- `src/perception/Point-LIO/src/laserMapping.cpp`
- `src/simulation/sentry_simulation/test/test_simulation_contract.py`

新增根参数 `base_link_tf_real_yaw` 的真实声明和读取，默认 false。false 时 base_link 旋转仍为单位四元数，保持原版默认行为；true 时发布已有的 LIO yaw 四元数 `q`。仿真 `point_lio_sim.yaml` 原本已为 true。

不修改 LIO 滤波、IMU、点云适配器、平移杆臂、GICP 或规划参数。

## Auditor Review

- 新增契约测试检查参数读取和 TF 发布路径。
- launch 参数化及 IMU 目标测试共 3 项通过；构建后再次运行为 `3 passed, 35 deselected`。
- scoped diff 检查通过，修改仅限参数声明/读取和 base_link TF 四元数选择。
- 用户授权后执行 `colcon build --packages-select point_lio`，单包 Release 构建通过，用时 1min57s；日志为 `/tmp/point_lio_base_link_yaw_build_20261120.log`。
- 新二进制 `install/point_lio/lib/point_lio/pointlio_mapping` 包含 `base_link_tf_real_yaw` 字符串，确认运行对象已更新。

## Post-build verification

数据：

- 修复前：`/home/gwood/localization_yaw_probe_20261120/2027_open_off`
- 修复后：`/home/gwood/localization_yaw_tf_fixed_20261120`
- 开阔地重复：`/home/gwood/localization_yaw_tf_fixed_repeat_20261121`

所有下述 2027 定位验收均为 GICP off，GT 只评估、不回灌。

### 2027 开阔地

| 指标 | 修复前 | 修复后第 1 次 | 修复后第 2 次 |
|---|---:|---:|---:|
| action | SUCCEEDED | SUCCEEDED | SUCCEEDED |
| GT 最终距目标 | 0.940m | 0.301m | 0.246m |
| 末端平面定位误差 | 1.215m | 0.318m | 0.225m |
| 最大平面定位误差 | 1.303m | 0.343m | 0.320m |
| 估计/GT 运动路程比 | 1.105 | 0.958 | 0.973 |

修复前 base_link yaw 全部严格为 0，而 LIO yaw 能转动。修复后 base_link yaw 随车辆变化，base_link 与 LIO 的 yaw 误差统计相同；第 1 次二者最大采样差异约 0.00109rad，第 2 次约 0.04099rad（异步采样时刻差异），不再存在固定单位四元数造成的整条姿态断裂。

两次开阔地 yaw 绝对误差中位数分别为 0.082°、0.044°，最大值仍为 18.908°、18.598°，且与 LIO 自身误差一致。这说明快速旋转时的瞬时滞后仍属于 LIO/采样链候选问题，不是 base_link TF 继续固定 yaw。

### 2027 C 洞

- action=SUCCEEDED，GT 最终距目标 0.2007m；末端定位误差 0.171m，最大 0.201m。
- 估计/GT 路程比 1.00296。
- yaw 绝对误差中位数 0.030°、最大 11.434°，base_link 与 LIO 一致。
- 仍有 64 次轨迹校验失败及 4 个探针样本 ESDF 低于 0.30m，因此该轮证明真实到点和定位改善，不证明规划净距问题全部消失。

### 2027 B 洞

- action=TIMEOUT，GT 最终位置 `(11.2314, 13.9988)`，距 B 目标 3.1173m。
- 最大平面定位误差由此前同场景 0.4847m 降为 0.1968m，yaw 最大误差 4.55°。
- 修复前 `smac_open_exhausted=389`，本轮为 0；本轮 A/B 探针均无 OCCUPIED。
- 末段 GT 位置基本不变，但 `cmd_speed` 持续约 2m/s；估计位置与 GT 末端误差仅约 0.075m。
- 因而本轮 B 的失败不能再解释为米级定位漂移或 SMAC 低净距起点耗尽。尚需接触力、轮速/滑移和实际执行轨迹联合数据，区分物理碰撞、轮组卡滞与控制执行问题；不能仅凭现有数据断言具体机械根因。

### 2025 对照异常复核：采集器假异常，不是定位冻结

原始 `2025_open_off` 曾显示 GT 到点而 `est_x/est_y` 冻结于出生点，分析器因此误报末端误差 3.498m、估计路程比 0。追加同轮轻量探针和原采集器内部诊断后，已否定“2025 实际定位冻结”：

- 同轮规划器的 `start_world` 持续从 `(4.234,7.300)` 更新到 `(4.319,10.654)` 并正常到点，证明导航进程一直获得新 base TF。
- `/home/gwood/localization_2025_tf_probe_v4_20261121/direct_probe.csv` 的独立轻量探针收到 161 次原始 `camera_init→base_link`，原始 body TF 与 LIO XYZ 完全一致、时间戳相同。独立 Buffer 最终与 GT 仅差 0.0031m；按 action 结束时刻统计，GT 距目标 0.2241m、定位末端误差 0.0812m、运动段最大误差 0.2171m、估计/GT 路程比 0.9777。
- 同一轮原重型采集器仍把 est 冻结在出生点并误报 3.502m。因此原始 `analysis.json` 中 2025 的 3.498m 和 motion_ratio=0 是无效采集结果，不能作为 Point-LIO 或 yaw 修复回归证据。
- 原采集器内部插桩后，2025 的 LIO 时间戳持续到 17.6s，但可靠原始 base TF 仅收到 12 次并停在 1.6s，Buffer 随之冻结；2027 同插桩对照收到 158 次 base TF，base/LIO 最终时间戳都为 17.9s，est 正常更新。
- 2025/2027 插桩场的雷达点数中位数分别约 36351/11542 点。BasicNavigator-only 轻量对照收到 169 次 base/body，排除 ActionClient；原始 CDR 订阅重现相同异常，排除消息反序列化。
- 早期独立探针两轮空数据是探针环境漏设 `ROS_LOCALHOST_ONLY=1`，与正式实验发现域不一致，不作为证据。修正环境后才得到上述有效数据。

### 最底层根因：executor 服务不足与有限 KEEP_LAST 历史覆盖

Point-LIO 每轮依次单独发布 `body/base_link/slambase` 三条 TF。轻量探针每个订阅实际处理约 24 TF/s（三种各 8Hz）；重型采集器每个 TF 订阅只处理约 8 TF/s。采集器主循环的 `rclpy.spin_once` 每次只执行一个回调，还要处理高点云、ROG、路径等订阅及采样计算，应用取消息速度低于输入速度。

动态 TF 默认 QoS 为 `KEEP_LAST(100)+RELIABLE`，`qos_profile_sensor_data` 为有限小队列+BEST_EFFORT。RELIABLE 只负责检测/重传，并不保证有限历史下应用最终能逐条取走所有样本。生产持续快于消费时，DataWriter/DataReader 的有限历史会覆盖尚未被应用取走的样本；Fast DDS 官方文档也说明 KEEP_LAST 下未完全确认的旧样本可被覆盖，并通过 GAP 告知订阅端该样本永久丢失。因此可靠订阅出现滞后和缺帧，BEST_EFFORT 则保留另一组较新子集。当前 RMW 对这些覆盖没有触发 `message_lost` 回调，实测事件数为 0，不能用该事件为 0 判断没有应用层缺帧。

脱离 Gazebo 的双进程最小复现 `/home/gwood/tf_executor_minimal_repro_20261121` 使用相同 8Hz 三元组发布：

- 轻量执行器：两个 RELIABLE 和一个 BEST_EFFORT 订阅均为 body/base/slambase 各 200 条，无丢失。
- 仅给订阅执行器增加 40ms 限速：RELIABLE A 为 20 body、20 base、139 slambase；RELIABLE B 为 20 body、19 base、140 slambase；BEST_EFFORT 为 154 base、2 body、3 slambase，重现“可靠订阅主要剩 slambase、best-effort 主要剩 base”的选择性表象。
- 最小复现同样没有 `message_lost` 事件，证明该现象不依赖 Point-LIO、2025 地图、Gazebo 或消息类型反序列化。

所以 frame 选择性只是固定发布顺序、执行器调度和有限历史共同作用的表象，不是系统按语义过滤 base。正式采集器中的临时额外 TF/CDR/QoS 探针已撤掉并恢复到插桩前版本，诊断源码与最小复现脚本保存在 `/home/gwood/navigation_versions/20261121_tf_executor_keep_last_rootcause`。

结论：2025 没有地图特异性定位冻结；base_link yaw TF 修复在 2025 同样得到正常定位结果。需要修的是验收器执行模型和失效保护，不是 Point-LIO TF 发布内容。

## Remaining work

1. yaw TF 缺陷本身已通过构建、2025/2027 开阔地和 C 洞实测验证。
2. 2027 open/C 在 GICP off 下已恢复到厘米至约 0.3m 量级，不再需要通过连续 GICP 掩盖米级失真；此前静止实验还显示连续 GICP 会引入额外扰动。
3. B 洞仍 NEEDS_FIX，下一步应采集物理接触、轮速/滑移和控制器执行数据，而不是继续盲调 GICP 或把 SMAC/ESDF 校验直接跳过。
4. 验收器应把 TF 监听放入能持续取空的独立轻量执行器/线程，或在主循环中真正排空就绪回调，并增加 base TF 与 LIO 时间戳一致性失败关闭。只加大 KEEP_LAST 只能推迟耗尽，不是根修；额外诊断 TF 订阅也会增加负载，不应留在正式版本。
5. 全量契约测试存在既有失败，本轮只声明上述 3 项目标测试通过，未声明全仓测试通过。

## Final result

**NEEDS_FIX**：base_link yaw TF 修复验证通过，2025/2027 开阔地和 C 洞均有真实到点与正常定位证据；2025“估计位置冻结”已用最小复现确认为验收器 executor/有限历史问题。B 洞仍阻塞，高负载验收器的执行模型与 TF 时效校验仍需修复。
