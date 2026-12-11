# 北理原生代码在 2025、2027 场地的表现与问题

代码仓库：https://github.com/zhuyaozi001/navi_minco_bit

本文当前只记录北理原生代码的实验结果和问题。问题按“**现象 → 分层数据 → 归因 → 源码位置**”组织；后续修改按轮次补充：**要解决的问题、实际修改、验收结果**。

## 1. 实验口径

- 基线：北理 2026 开源代码 `8288b752`，不是北极熊导航。
- 场景：2025uc、2027uc 仿真场地，简称 2025、2027；三个洞称为 A、B、C。
- **GZ（Gazebo 真值）**：仿真直接给出的车辆真实位姿和速度，只用于实验评价。
- **Point-LIO**：激光惯性里程计，输出导航系统实际使用的估计位姿。“定位误差”指估计位置与 GZ 的偏差。
- **action**：导航任务返回状态；**ROG**：根据实时点云维护的在线局部地图。
- PASS：通过；FAIL：未通过；NEEDS_FIX：仍需修复；TIMEOUT：任务超时。

自动化程序统一采集 action、规划轨迹、ROG、Point-LIO、GZ 和速度，用于核对 action 与车辆真实运动是否一致。

## 2. 原生算法基线结果

原生算法基线指：规划器保持北理原版，保留当前车型、雷达和 yaw（车体水平朝向角）等必要适配。

| 场景 | 结果 | 判定 |
|---|---|---|
| 2025 开阔地 | action SUCCEEDED；GZ 最终距目标 **0.2337 m**；最终定位误差 **0.0434 m**，最大 **0.1250 m**；轨迹校验、SMAC 搜索和进程失败均为 0 | PASS |
| 2027 开阔地，车模已改为低矮四轮构型并接入双 MID360 | action SUCCEEDED；GZ 最终距目标 **0.3141 m**；最终定位误差 **0.2749 m**，最大 **0.3132 m**；轨迹校验和进程失败均为 0 | 到点通过，平移定位问题见[第 4 节](#4-现象二定位姿态错误平移漂移或位置冻结) |

2025 场地也有洞并有通过记录。2027 B 洞更窄，且入口同时存在门楣和侧墙：

1. **横向余量**：2025 最窄通道约 0.64 m 宽；2027 B 洞可用路线的静态中心净距约 0.35 m，实测在线净距可降至 **0.20–0.28 m**，低于 0.30 m 通行门限。
2. **入口结构**：B 洞实测立面板位于 `x≈12.899 m`、`y≈13.563–14.365 m`、`z≈0.184–0.281 m`。
3. **地图错位**：轨迹经过 `(11.625,14.21)` 附近时，到真实墙面仅 **0.148 m**，PGM（先验二维栅格地图）却标为白格、静态净距约 **0.863 m**。该项来自 PGM 制作。

### 2.1 随机起点批量实验：车型适配后仍有系统性失败

**实验目的**：检查北理导航框架在当前低矮四轮、双 MID360 和已有代码适配状态下的随机任务稳定性。该批实验包含修改文档第 2–8 节已经记录的修复，**不是纯净原版对照**；它与前述原生实验共同说明，车型适配和现有局部修复尚未形成稳定的整车导航闭环。

**实验设置**：两个随机种子各 120 组，共 240 组。出生点和目标点均位于先验 PGM 膨胀区外，且通过静态车体外接圆半径下的四连通可达检查。180 组数据时效和 GZ 高度有效，60 组环境无效。

| 结果 | 数量 | 含义 |
|---|---:|---|
| SMAC_OPEN_EXHAUSTED | **115** | 占 180 组有效样本的 **63.9%**；两个 seed 内分别为 63.4% 和 64.4% |
| 未进入指定洞且无 SMAC 耗尽 | 65 | 包含路线本不需要经过指定洞、局部规划或执行失败等混合情况 |
| 环境无效 | 60 | 47 组 GZ 高度异常、11 组早期启动失败、2 组定位采集无效 |
| 几何任务通过 | **0** | action 成功、GZ 到点和指定洞完整穿越三项同时满足的数量 |

**主要结论**：所有 180 组有效样本均未进入各自指定洞，失败主要发生在到洞之前。两个随机种子重复出现约 64% 的 SMAC 搜索耗尽，说明当前版本在随机出生条件下存在稳定的系统性失败，而不是单个目标点的偶发问题。所有样本均存在静态可行路径，SMAC 失败不能解释为“先验地图没有路”，需要继续检查运行时定位、ROG/costmap 起点状态和规划链。

**洞口口径**：静态最短 Witness 路径穿过各自指定洞的数量为 **0/240**，因此这批数据不能用于比较 A/B/C 的物理过洞能力，也不能把 0 次几何任务通过写成“三洞通过率为 0”。物理碰撞本轮未采集，未输出 clean-pass。

**证据边界**：逐轮原始 CSV 和仿真日志因临时目录被清理而缺失；上述统计来自幸存批次日志，样本 YAML 已按相同 seed 重建且 SHA-256 与原批次清单一致。该批用于支持“车型适配和现有修复仍未解决随机任务稳定性”，不用于逐轮 TF 或轨迹复盘。

## 3. 现象一：B 洞无法通过

### 3.1 任务层：车辆没有到达 B 目标

**解决定位**：[B 洞与执行未解决项](https://fcn47qghdcqf.feishu.cn/wiki/GjNpwPngLiZBFckMjyOcEYOtnjb#doxcnd4vwLaBhcTmwba4ZNvrrDe)

**现象**：已有 yaw 修复后的一轮 B 洞实验返回 **action TIMEOUT**。

**数据**：GZ 最终位置为 `(11.2314,13.9988)`，距 B 目标 **3.1173 m**；SMAC 搜索耗尽 0 次，A/B 探针没有持续报 OCCUPIED（障碍物占据）。末段车辆仍收到约 **2 m/s** 的非零速度指令，但 GZ 位置基本不变。

**归因**：失败发生在实际执行结果，不是 action 误判成功。搜索耗尽和持续 OCCUPIED 不能解释这一轮失败，需要继续向下检查定位、地图、规划、轨迹和执行层。

### 3.2 定位层：这一轮不是米级漂移导致未到点

**分层定位**：[第 4 节定位问题](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnWwrzonVSRmHYAtrn7VCGPf)；**解决定位**：[当前未解决项](https://fcn47qghdcqf.feishu.cn/wiki/GjNpwPngLiZBFckMjyOcEYOtnjb#doxcnd4vwLaBhcTmwba4ZNvrrDe)

**数据**：本轮最大定位误差 **0.1968 m**，末段估计位置与 GZ 仅差约 **0.075 m**。

**归因**：本轮 3.1173 m 的到点缺口不能归因于米级定位漂移。其他轮次确实出现过大漂移，单列为[第 4 节](#4-现象二定位姿态错误平移漂移或位置冻结)，不与本轮混为一个原因。

### 3.3 地图层：FREE/PASSABLE 不代表净距满足通行门限

**官方证据**：[8.4 ROG 分类限制](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnOHCtlLhkaNKftq6qtGzDsh)、[8.5 负障碍](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnCfUD9rtUATjn63Z99xLQUn)；**解决定位**：[第 5 节静态格与 UNKNOWN 修复](https://fcn47qghdcqf.feishu.cn/wiki/GjNpwPngLiZBFckMjyOcEYOtnjb#doxcnLc8coUeNiCqXiEAU8Rcqnd)

**数据**：一轮 B 洞实验有 79 次轨迹校验失败。guide 中只有 9 个硬格，全部位于 `x=12.675–13.075 m、y=13.925 m`；这些格子的分类全部为 FREE/PASSABLE，没有 OCCUPIED，但 ROG ESDF（到最近在线障碍物的距离）只有 **0.200–0.283 m**。相同位置的 PGM 静态净距均为 **0.350 m**。

**归因**：阻断条件不是“洞口这一格被直接标成墙”，而是“周围在线障碍源把该格的净距压到 0.30 m 门限以下”。查询层取静态与在线距离的较小值后，FREE/PASSABLE 格仍会被硬拒绝。部分 PGM 与真实墙位不一致又放大了这一问题。

先验 PGM 与在线 ROG 的安全约束也未完整互补：全局搜索使用静态占据和实时 ROG ESDF，但 PGM 的连续距离信息没有完整参与 MINCO 软优化和最终硬校验。在线点云漏看、遮挡或分类变化时，已知墙体对轨迹的约束会减弱。

**源码位置**：`rog_map/projection_layer.cpp:73`、`:416`、`:474`；`smac_search/smac_planner_2d_simple.cpp`；`rog_map/query_adapter.cpp`。

### 3.4 全局规划层：瞬时净距变化触发直行路线与绕行路线反复切换

**官方证据**：[8.4 ROG 分类限制](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnOHCtlLhkaNKftq6qtGzDsh)、[8.8 重规划耦合](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcn9wUfwz4DivST9srxuEgHld)；**解决定位**：[第 7 节路线稳定](https://fcn47qghdcqf.feishu.cn/wiki/GjNpwPngLiZBFckMjyOcEYOtnjb#doxcnBP8nP3EA2e7fbWwzYDyaNe)

**数据**：失败轮收到目标约 1.62 秒后，guide（全局参考路径）从 **6.68 m 直行**变为 **9.16 m 绕行**，随后在 2.48、2.88、3.27、6.31、9.34 秒附近继续切换。定位误差到 6.76 秒才首次超过 0.25 m，第一次 SMAC 搜索耗尽在约 17.45 秒才出现。

另一组路线点的 PGM 净距为 **0.300–0.361 m**，全部满足门限；同一时刻 ROG 净距降至 **0.274–0.286 m**，直接路线出现硬格并改为绕行。约 0.34 秒后，直接路线恢复到 **0.300 m**、硬格归零，再次被选回。

**归因**：首个已证实异常是全局 guide 换向，早于大漂移和搜索耗尽。其过程为：

```text
雷达视角和遮挡变化
→ ROG 对门楣/侧墙的占据分类和 ESDF 发生变化
→ 直接路线在“满足门限”和“硬拒绝”之间切换
→ SMAC 每轮重新搜索，且不保持上一条仍安全的路线
→ guide 在直行与绕行之间切换，MINCO 跟随新的 guide
```

**源码位置**：`rog_map/projection_layer.cpp`；`smac_search/smac_planner_2d_simple.cpp`。

### 3.5 局部轨迹层：参考路径安全，不代表 MINCO 曲线安全

**官方证据**：[8.1 MINCO 软优化限制](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnjbvetgheXA7A3ApswFcOzg)；**解决定位**：[第 8 节安全前缀与起点恢复](https://fcn47qghdcqf.feishu.cn/wiki/GjNpwPngLiZBFckMjyOcEYOtnjb#doxcn5rzXjyjZz2OKKqC2OzmWye)

**术语**：guide 是 SMAC 在栅格地图上搜索得到的离散参考路径；candidate 是 MINCO 从车辆实际状态出发生成的平滑候选轨迹，通过最终硬校验后才交给控制器。

**数据**：同一轮 `ReplanLocal` 内共记录 60 次 candidate 校验失败，全局搜索耗尽和 ROG 查询失败均为 0：

| 同轮 guide / 稀疏控制点状态 | 次数 | 定位结果 |
|---|---:|---|
| 两者均明确大于 0.3001 m | 26 | 控制点安全，但点间多项式曲线侵入低净距区 |
| guide 位于 0.30 m 边界，未严格大于门限 | 26 | 参考路径没有数值余量，微小曲线偏移即失败 |
| guide 低于 0.2999 m | 8 | 失败前参考路径本身已低于门限，其中 3 次稀疏控制点也低于门限 |

另有失败样本中，guide 首点与 candidate 实际起点相距 **0.23–0.52 m**：guide 首点满足净距，车辆实际起点低于 0.30 m。candidate 从实际状态出发，因此 guide 首点安全不能代替 candidate 起点安全。

**归因**：B 洞局部轨迹失败由三类情况组成，不能统一归为“全局路径选错”或“MINCO 平滑切墙”。北理原生 MINCO 只在有限样本上施加 ESDF 软惩罚，优化结束不保证整条曲线满足最终硬门限。

**源码位置**：`traj_opt/minco_optimizer.cpp:207`、`:249`；`components/trajectory_safety_checker.cpp:37`、`:128`；`components/local_path_processor.cpp:185`、`:203`；`minco_planner.cpp:1615`、`:1619`。

### 3.6 执行层：非零指令下静止的具体原因尚未分开

**官方证据**：[8.6 MPC 模型边界](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcndeBY8vblWXUtg3kDeKW7vg)；**当前状态**：[未解决](https://fcn47qghdcqf.feishu.cn/wiki/GjNpwPngLiZBFckMjyOcEYOtnjb#doxcnd4vwLaBhcTmwba4ZNvrrDe)

**数据**：已有 yaw 修复的一轮末段，GZ 位置基本不变，`cmd_speed` 持续约 **2 m/s**，定位末端误差约 0.075 m。

**当前归因**：该数据把问题缩小到物理接触、轮组卡滞/滑移或控制执行链，但缺少同时间段的接触力、轮速和实际执行轨迹，三层尚不能进一步拆分。规划侧的已证实链路是“在线净距变化 → 全局换路 → candidate 被拒绝”；它不能替代对末段静止原因的执行层检查。

## 4. 现象二：定位姿态错误、平移漂移或位置冻结

### 4.1 姿态发布层：LIO 内部 yaw 正常，base_link TF 的 yaw 固定

**解决定位**：[第 2 节 yaw 修复](https://fcn47qghdcqf.feishu.cn/wiki/GjNpwPngLiZBFckMjyOcEYOtnjb#doxcnTT4cdWurDzIvlS2e5DBL3d)；**证据边界**：[8.9 本地源码与实验发现](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnyc4HzblAHJkn22da2h9Ydf)

**现象**：2027 开阔地运动中，车辆真实朝向持续变化，但 Nav2、MPC 和 RViz 使用的 `base_link` 朝向不变。

**数据**：Point-LIO 的 `/aft_mapped_to_init` 内部 yaw 能跟随 GZ 旋转，绝对误差中位数约 **0.068°**；同一轮 `camera_init → base_link` TF 的 yaw 却始终为 0，末端平移定位误差达到 **1.215 m**。

**归因**：问题不在“LIO 完全不旋转”，而在 base_link TF 发布。原代码计算了平移杆臂所需的 yaw，却把 TF 旋转硬编码为单位四元数，导致下游车体姿态、包络朝向和控制反馈错误。

**yaw 修复的含义**：yaw 是车辆绕竖直轴旋转的水平朝向角。这里的修复指让 `camera_init → base_link` TF 使用 Point-LIO 估计的真实朝向；它只修正朝向发布，不代表 x/y 平移定位已经修复。

**源码位置**：`Point-LIO/src/laserMapping.cpp` 的 TF 发布流程；`Point-LIO/src/parameters.cpp` 的相关参数。

### 4.2 平移估计层：仍有漂移，尚未定位到具体源码行

**官方风险**：[8.7 Point-LIO 时序边界](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnQwrfsN1iusft8BhVPh46C4)；**当前状态**：[未解决](https://fcn47qghdcqf.feishu.cn/wiki/GjNpwPngLiZBFckMjyOcEYOtnjb#doxcnd4vwLaBhcTmwba4ZNvrrDe)

**现象与数据**：2027 B 洞、动态箱体近旁及车辆受阻时均出现过 Point-LIO 平移漂移，多轮最大定位误差从约 **0.3 m** 到数十米。已有 yaw 修复后，2027 开阔地最大定位误差仍为 **0.3132 m**；B 洞另一轮又曾达到数米。

**当前归因**：时间线中同时存在“路线振荡先于漂移”和“定位基本正常但车辆受阻”的样本，因此平移漂移不是所有失败的统一首因。具体来源尚需对同一时间段的点云去畸变、状态更新、IMU 输入和 TF 时间戳进行对照，目前不能归到某一行 Point-LIO 源码。

### 4.3 数据采集层：2025 的“位置冻结”来自高负载采集器，不是 Point-LIO 冻结

**解决定位**：[第 4 节 TF/LIO 时效修复](https://fcn47qghdcqf.feishu.cn/wiki/GjNpwPngLiZBFckMjyOcEYOtnjb#doxcnWoymFqbkrp60iDbOXcsF1f)；**证据边界**：[8.9 本地实验发现](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnyc4HzblAHJkn22da2h9Ydf)

**现象**：2025 一轮数据中，GZ 已到点，但采集器保存的估计位置停在出生点，分析器误报末端定位误差约 **3.5 m**。

**数据**：同轮规划器的 `start_world` 持续更新并正常到点；独立轻量 TF 探针收到 161 次 `camera_init → base_link`，与 LIO 位置和时间戳一致，最终与 GZ 仅差 **0.0031 m**。原重型采集器却只取到 12 次可靠 base TF，并停在 1.6 秒。

最小复现中，给订阅执行器增加 40 ms 限速后，同样的 TF 三元组发布就重现了选择性缺帧；该现象不依赖 Point-LIO、2025 地图或 Gazebo。

**归因**：采集器主循环的 `rclpy.spin_once` 每次只执行一个回调，还要处理高点云、ROG 和路径订阅。应用取消息速度低于发布速度时，有限的 `KEEP_LAST(100)` 历史会覆盖尚未取走的样本，造成旧 TF 被反复读取。RELIABLE 只负责可靠传输，不保证有限队列中的每条旧样本最终都会被应用取走。

**结论**：这项“位置冻结”应修采集器的执行模型和 TF 时效检查，不应据此修改 Point-LIO 发布内容。

## 5. 现象三：动态箱体出现后，候选轨迹持续被拒绝

**实验设置**：在 2027 开阔地临时加入一个 **0.6×0.6×1.0 m** 的箱体，先放在原路线外，再移到原直行路线中央。箱体不在先验 PGM 中，只能靠实时点云和 ROG 发现。

### 5.1 感知与响应层：箱体已进入规划，不是完全看不见

**官方证据**：[8.2 动态避障限制](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnaiv0OzIFzuBNRy756Hiryg)；**解决定位**：[第 7 节路线稳定与动态回归](https://fcn47qghdcqf.feishu.cn/wiki/GjNpwPngLiZBFckMjyOcEYOtnjb#doxcnBP8nP3EA2e7fbWwzYDyaNe)

**数据**：箱体在仿真时间 10.197 s 移到路线中央后，candidate 出现绕行响应；guide 距移动后箱体中心的最小值约 **0.775 m**。

**归因**：失败不能归为“动态障碍完全未进入规划”，应继续检查优化输出与最终硬校验。

### 5.2 轨迹优化层：正常软优化结果仍可能违反硬净距

**官方证据**：[8.1 MINCO 软优化限制](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnjbvetgheXA7A3ApswFcOzg)；**解决定位**：[第 6 节数值接口](https://fcn47qghdcqf.feishu.cn/wiki/GjNpwPngLiZBFckMjyOcEYOtnjb#doxcnQL62uYY3EEy3BQ9ojN3Uph)、[第 8 节候选防护](https://fcn47qghdcqf.feishu.cn/wiki/GjNpwPngLiZBFckMjyOcEYOtnjb#doxcn5rzXjyjZz2OKKqC2OzmWye)

**数据**：一轮出现 **49 次碰撞拒绝**，49 次全部是 `validateTrajectory: collision detected`，不是速度、加速度或终点误差拒绝。另一次诊断的 36 次拒绝中，L-BFGS 返回码全部为 1，dense guide（加密参考路径）和稀疏控制点全部安全；18 次为 candidate 起点低净距，18 次为多项式段内低净距。部分 candidate 甚至穿过箱体中心，距中心约 **0.025 m**。

**归因**：L-BFGS 是 MINCO 内部反复调整轨迹参数、降低软代价的数值求解器。返回码 1 只表示软目标求解结束，不表示硬碰撞约束满足。北理原生结构是“有限样本 ESDF 软惩罚 → 优化后整条 candidate 硬校验”，因此能拦截危险曲线，但不保证每轮都能产出可执行曲线。

**源码位置**：`traj_opt/minco_optimizer.cpp:207`、`:249`；`components/trajectory_safety_checker.cpp:37`、`:128`。

### 5.3 起点层：投影后的 guide 首点与车辆实际位置不一致

**解决定位**：[第 8 节有界起点恢复](https://fcn47qghdcqf.feishu.cn/wiki/GjNpwPngLiZBFckMjyOcEYOtnjb#doxcn5rzXjyjZz2OKKqC2OzmWye)

**数据**：失败样本中两点相距 **0.23–0.52 m**，guide 首点安全而 candidate 实际起点低于 0.30 m。

**归因**：系统把车辆实际位置投影到 guide 上作为参考首点，但 candidate 从车辆实际位置开始。18 次起点低净距与这一接口差异相符，不能通过检查 guide 首点来替代 candidate 起点校验。

**源码位置**：`components/local_path_processor.cpp:185`、`:203`；`minco_planner.cpp:1615`、`:1619`。

## 6. 现象四：action 成功时车辆未停稳，或估计到点而 GZ 未到点

### 6.1 到点判定层：只检查估计位置和 yaw，不检查速度与定位健康

**当前状态**：[未解决](https://fcn47qghdcqf.feishu.cn/wiki/GjNpwPngLiZBFckMjyOcEYOtnjb#doxcnd4vwLaBhcTmwba4ZNvrrDe)；**证据边界**：[8.9 本地源码与实验发现](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnyc4HzblAHJkn22da2h9Ydf)

**数据**：2027 开阔地 action 成功时，GZ 末端速度约 **1.27 m/s**；B 洞一轮到点时约 **0.711 m/s**。其他实验还出现 action SUCCEEDED、但 GZ 最终距目标超过既有 0.35 m 门限的情况。

**归因**：Nav2 `SimpleGoalChecker` 只检查位置和 yaw；MINCO FSM 的低速条件与 Nav2 成功判定相互独立。规划器只根据估计位姿判断到点，也没有定位健康失效保护，因此“估计到点”不必然等于“真实到点并停稳”。

**源码位置**：`navi2_bringup/params/sentry1.yaml:95`；`sentry_simulation/config/nav2_sim.yaml:93`；`minco_fsm.cpp:166`；`minco_planner.cpp:1993`。

### 6.2 停止输出层：旧轨迹超时和零速发布没有形成闭环

**解决定位**：[第 3 节 MPC 超时与零速修复](https://fcn47qghdcqf.feishu.cn/wiki/GjNpwPngLiZBFckMjyOcEYOtnjb#doxcnOmY56yan9Bimmc0UVoTdMe)；**证据边界**：[8.9 本地源码与实验发现](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnyc4HzblAHJkn22da2h9Ydf)

**机制**：MPC（模型预测控制）根据 MINCO 的 `/opt_path` 和当前状态计算 `/cmd_vel_mpc`。原版旧轨迹超时逻辑被注释，多个零速分支只修改函数返回值，没有把零速发到主输出。

**结果**：规划停止后可能继续跟踪缓存轨迹；执行端没有收到新零速时，可能保持最后一次非零命令。

**源码位置**：`minco_controller/src/minco_mpc_controller.cpp` 的超时判断、零速返回和 `/cmd_vel_mpc` 发布流程。

## 7. 代码审计发现的其他原生缺陷

这些问题已能定位到源码，但现有实验尚未把它们分别证明为上述某次失败的首因，因此单独列出，不混入现象归因链。

### 7.1 单次 MINCO 优化期间 ROG/TF 不固定

**解决定位**：[第 7 节固定 MINCO 快照](https://fcn47qghdcqf.feishu.cn/wiki/GjNpwPngLiZBFckMjyOcEYOtnjb#doxcnBP8nP3EA2e7fbWwzYDyaNe)；**证据边界**：[8.9 本地源码发现](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnyc4HzblAHJkn22da2h9Ydf)

MINCO 在一次 L-BFGS 求解过程中逐次读取最新 ROG 和 TF。同一条轨迹在求解过程中可能对应不同的障碍距离和坐标变换，优化输入随时间变化。

位置：`rog_map/query_adapter.cpp:291`；`minco_core/minco_planner.cpp`。

### 7.2 大误差分支声明冷启动，实际返回热启动

**官方证据**：[8.3 热启动工程折中](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnuuAMO1725ouUKvCosrMyPe)；**解决定位**：[第 7 节真正冷启动](https://fcn47qghdcqf.feishu.cn/wiki/GjNpwPngLiZBFckMjyOcEYOtnjb#doxcnBP8nP3EA2e7fbWwzYDyaNe)

COLD_START（冷启动）重新初始化；HOT_START（热启动）沿用旧轨迹状态。原代码在大跟踪误差或大速度误差时打印“Downgrading to COLD_START”，实际返回 `HOT_START`。北理 README 已说明这是为补偿电控速度稳态误差而保留前馈的工程折中，但日志状态与实际返回不一致，且位置来自最新 odom、速度/加速度来自旧轨迹，当前仿真需要重新验证这一恢复策略。官方原文见 8.3。

位置：`minco_planner.cpp:1552`、`:1577`、`:1583`，`determinePlanningState()`。

### 7.3 负障碍投影目标低于最终硬门限

**当前状态**：[未解决](https://fcn47qghdcqf.feishu.cn/wiki/GjNpwPngLiZBFckMjyOcEYOtnjb#doxcnd4vwLaBhcTmwba4ZNvrrDe)；**证据边界**：[8.9 本地源码发现](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnyc4HzblAHJkn22da2h9Ydf)

起点 ESDF<0 时，`projectOutOfObstacle()` 的投影目标为 **0.05 m**，当前最终硬校验要求 **0.30 m**，所以该分支的投影结果仍可能被拒绝。动态箱体专项诊断中该分支触发 0 次，已有起点失败样本来自其他机制。

位置：`minco_planner.cpp:1092`；`trajectory_safety_checker.cpp:154`。

### 7.4 旧轨迹、恢复和急停未形成任务闭环

**官方证据**：[8.2 旧轨迹复用](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnaiv0OzIFzuBNRy756Hiryg)；**当前状态**：[未解决](https://fcn47qghdcqf.feishu.cn/wiki/GjNpwPngLiZBFckMjyOcEYOtnjb#doxcnd4vwLaBhcTmwba4ZNvrrDe)

- `has_last_traj_` 未绑定目标 ID，新目标可能继续使用旧轨迹。
- 恢复条件为 `ESDF>=0.25 m`，当前最终硬门限为 0.30 m。
- `ENTER_EMER_STOP` 返回 GENERATE_TRAJ，真实急停发布被注释。

位置：`minco_planner.cpp:1401`；`minco_fsm.cpp:113`、`:123`、`:206`、`:228`、`:238`。

## 8. 北理官方文档中的对应证据

本节只收录北理 2026 官方开源文章及基线 `8288b752` 中已有 README 的原文。它们证明北理已经公开说明相关局限；本文的碰撞点、净距和定位数值仍来自本地实验。

### 8.1 MINCO 软优化不保证硬可行

**问题定位**：[3.5 局部轨迹层](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnc1gGhzXZ4XWKqiAybLkudg)、[5.2 轨迹优化层](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnV7PkpCEDQAEgMOuU7vrNGg)

北理在[官方开源文章](https://bbs.robomaster.com/article/1940848)中直接写道：

> 目前 MINCO 中的障碍避让主体仍然属于 ESDF 软代价，再配合优化完成后的离散 Safety Check，它可以拒绝危险轨迹，但并不能保证优化搜索过程始终位于安全可行空间。

文章随后把 **ESDF Hard Constraint、Safe Corridor、其他约束优化形式**列为后续方向，并在 Safety Gate 介绍处写明“这部分仍存在执行问题尚未完项”。这直接对应本文 3.5 和 5.2：优化正常结束与 candidate 通过最终碰撞校验不是同一件事。

基线 [MincoPlanner README：主优化缺少安全走廊硬约束](https://github.com/Walker152/navi_minco_bit/blob/rog_map_work/src/navigation/minco_planner/README.md#主优化缺少安全走廊硬约束)进一步写道：

> 发布前虽有动力学、终点和 ESDF 离散采样校验，但它属于事后拒绝，不能从求解空间中排除所有畸形候选。

同节还说明 `corridor` 只用于 backup trajectory，主优化不受安全走廊硬约束，`max_allowed_cost` 总代价拒绝逻辑被注释。这与本文“安全前缀只是有界防护，不是完整安全走廊”的修改边界一致。

### 8.2 动态避障响应和旧轨迹复用

**问题定位**：[5.1 动态障碍响应](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcn6LCKrVOvr3huVUo2fwgcbb)、[7.4 旧轨迹与恢复](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnw65LrJaGsjMNsodr8SsCKe)

基线 [MincoPlanner README：动态避障响应不够灵敏](https://github.com/Walker152/navi_minco_bit/blob/rog_map_work/src/navigation/minco_planner/README.md#动态避障响应不够灵敏)写道：

> 当前策略在动态障碍出现后可能继续复用仍被判定安全的旧轨迹，或因新轨迹被门控拒绝而延迟切换；现场表现为避障反应不够敏捷。

这直接对应本文 5.1 和 7.4，也解释了为什么不能只通过提高 MINCO 频率判断动态避障能力。

北理在[官方开源文章](https://bbs.robomaster.com/article/1940848)中还明确说明，动态机器人主要依赖 ROGMap 概率占据和时间衰减：

> 地图实际上并不知道：这个点属于静态墙体，还是另一台正在运动的机器人。

文章把显式动态点云分割、动态目标位置和速度估计列为后续方向。基线 [ROGMap README：其他性能边界](https://github.com/Walker152/navi_minco_bit/blob/rog_map_work/src/perception/rog_map/README.md#其他性能边界)也指出，遮挡区域没有新的 free ray 时，动态障碍响应仍受保持时间和观测覆盖限制。

### 8.3 大误差仍使用热启动是官方记录的工程折中

**问题定位**：[7.2 热启动分支](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcngIMDAFHMhTpXuflS9ErCDc)

基线 [MincoPlanner README：热启动是当前实车折中](https://github.com/Walker152/navi_minco_bit/blob/rog_map_work/src/navigation/minco_planner/README.md#热启动是当前实车折中)写道：

> 当前 `determinePlanningState()` 在位置误差或速度误差超阈值时仍返回 `HOT_START`，强制继承旧轨迹速度/加速度，以维持速度前馈。这是实车跟随问题下的工程折中，不是理想热启动判据。

同节还指出，热启动位置来自最新 odom，速度和加速度来自旧轨迹，P/V/A 边界状态来源不一致。该原文直接对应本文 7.2：北理并非不知道这一行为，而是将其记录为补偿电控稳态跟踪误差的折中；本文后续改为真正 COLD_START，属于针对当前仿真与控制链的修改，不应写成北理遗漏了这段逻辑。

### 8.4 ROG 分类依赖安装、遮挡和地面点云

**问题定位**：[3.3 地图层](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnPLQXr0QZEgp6CJ79K6Ed5e)、[3.4 全局规划层](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnj5reDq9YmMEmusfdIOSFbg)

基线 [ROGMap README：地形分析强依赖雷达安装与地面点云](https://github.com/Walker152/navi_minco_bit/blob/rog_map_work/src/perception/rog_map/README.md#地形分析强依赖雷达安装与地面点云)写道：

> 雷达高度、俯仰/横滚、车体遮挡和地面回波密度会直接改变观测体素数与高度跨度。

这对应本文 3.3 和 3.4 中“视角和遮挡变化导致柱分类与 ESDF 改变”的机制。基线 [ROGMap README：尚未支持坡面分割](https://github.com/Walker152/navi_minco_bit/blob/rog_map_work/src/perception/rog_map/README.md#尚未支持坡面分割)还明确写道：

> `surface_height_delta_max` 只判断单柱内的占据高度跨度，不能稳定区分普通可通行坡面、堡垒斜面和垂直结构。

因此，官方已经承认 ProjectionLayer 不是通用地形分析器；本文坡底、门楣和侧墙问题还需要结合具体点云与净距数据定位。

### 8.5 高台、断崖等负障碍尚未形成地面支撑语义

**问题定位**：[3.3 地图层](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnPLQXr0QZEgp6CJ79K6Ed5e)；**术语区别**：[7.3 ESDF 障碍内部投影](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnX72MONpEXWD82PNhkaqkCV)

北理在[官方开源文章](https://bbs.robomaster.com/article/1940848)中写道：

> 没有障碍物，不代表那里可以走。

文章列出的例子包括高台边缘、断崖、无支撑区域、坡面终止区域和特殊高度突变，并把地面支撑、先验高程、负障碍和更多地形语义列为后续方向。这属于地图表达能力限制，与本文 3.3 的地图语义问题相关。

这里的“负障碍”指**缺少地面支撑的区域**，不是本文 7.3 中 `ESDF<0` 的障碍内部起点投影；两者不能用同一段官方原文互相证明。

### 8.6 MPC 没有描述轮组滑移和完整底盘动态

**问题定位**：[3.6 执行层](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnOq4Uyk9zGHH5y4q2qj4dod)、[7.2 热启动分支](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcngIMDAFHMhTpXuflS9ErCDc)

基线 [MincoMpcController README：已知问题与改进方向](https://github.com/Walker152/navi_minco_bit/blob/rog_map_work/src/navigation/minco_controller/README.md)写道：

> 模型是速度层 SE(2) 运动学模型，未显式描述轮胎侧滑、电机/底盘执行延迟变化和速度闭环动态；高加速度、坡面或碰撞扰动下模型误差会增大。

同节还说明，上游强制热启动前馈是为补偿电控速度稳态误差，不能替代底盘速度闭环标定。该原文对应本文 3.6 和 7.2：非零指令下静止需要同时采集轮速、接触和底盘反馈，不能只看 MPC 输出。

### 8.7 Point-LIO batch 与去畸变存在官方记录的时序边界

**问题定位**：[4.2 平移估计层](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcn4C2XF8TvjwmcfMgz0ZjdKg)

基线 [Point-LIO README：Batch 是有界近似](https://github.com/Walker152/navi_minco_bit/blob/rog_map_work/src/perception/Point-LIO/README.md#batch-是有界近似)写道：

> 它缓解了高频 EKF 更新和 odom 调度压力，但 batch 过大时会牺牲高速旋转场景的时序精度。

同一 README 的稠密点云性能设计还指出，点时间、去畸变或姿态传播错误会把静态墙面拉成动态障碍。该原文为本文 4.2 提供了需要检查的官方已知风险，但没有直接证明本次米级平移漂移就由 batch 或去畸变造成。

### 8.8 北理明确说明系统仍有相互耦合的问题

**问题定位**：[3.4 重规划跳变](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnj5reDq9YmMEmusfdIOSFbg)、[4.2 定位漂移](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcn4C2XF8TvjwmcfMgz0ZjdKg)

北理在[官方开源文章](https://bbs.robomaster.com/article/1940848)结尾列出了实际上车后的耦合问题：

> 点云时间同步、去畸变、TF、地图坐标、动态障碍残影、轨迹安全、重规划跳变、控制延迟、世界系速度、小陀螺以及比赛战术之间都会互相影响。

文章同时说明开源方案不是“已经完全解决问题的方案”。这与本文采用分层证据链的方式一致：重规划跳变、地图变化、定位误差和控制执行需要分别采集数据，不能由单一现象直接指定根因。

### 8.9 未找到官方直接承认的项目

**问题定位**：[4.1 yaw](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnwp2bD35vuPLnq2U2QmLSSc)、[4.3 采集器](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnOfO8XtcNrlotbEIbx3431g)、[6.1 到点](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnJDi5u2RuNZdaOvmIGetTLh)、[6.2 MPC 输出](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnnmsmMqlc0GnlFcTjYxYfhf)、[7.1 快照](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnTRkGgHeW73zpsrOxOEgedf)、[7.3 投影](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnX72MONpEXWD82PNhkaqkCV)

在上述官方文章和基线 README 中，未找到对以下具体实现的直接承认：**base_link yaw 固定为单位四元数、验收器读取旧 TF、Nav2 到点不检查停稳、单次 MINCO 优化期间 ROG/TF 不固定、`ESDF<0` 投影目标 0.05 m、MPC 旧 `/opt_path` 超时失效及零速未发主输出**。这些项目继续以本文源码位置和实验数据为证据，不附加“北理官方已承认”的标签。

## 9. 原始记录

- `20261128_bit_clean_baseline.md`：2025/2027 基线。
- `20261128_global_route_oscillation_rootcause.md`：全局路线振荡。
- `20261128_route_cell_rootcause.md`：ROG 净距与路线硬格。
- `20261128_guide_candidate_collision_rootcause.md`：guide、控制点与 candidate 碰撞分类。
- `20261128_static_esdf_soft_hard_split_and_logic_audit.md`：原生机制归因。
- `20261120_localization_yaw_tf_experiment.md`：yaw、定位与 B/C 洞对照。
