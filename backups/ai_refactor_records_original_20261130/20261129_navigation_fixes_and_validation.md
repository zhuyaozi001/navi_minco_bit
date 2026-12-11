# 北理导航修改与验收记录

代码仓库：https://github.com/zhuyaozi001/navi_minco_bit

配套问题文档：[北理原生代码在 2025、2027 场地的表现与问题](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh)

本文按修改轮次记录“要解决的问题、实际修改、验收结果”。“PASS”只对应本轮修改目标，不代表整个导航系统通过。

## 阅读约定
- **GZ（Gazebo 真值）**：仿真器直接给出的车辆真实位姿和速度，只用于验收，不回灌导航。
- **action**：Nav2（ROS 2 导航框架）的导航任务返回状态。SUCCEEDED 表示任务层判定成功，仍需用 GZ 核对车辆是否真实到点、是否停稳；TIMEOUT 表示任务超时。
- **PASS / FAIL / NEEDS_FIX**：分别表示本轮验收通过、未通过、仍需修复；状态只对应所标记的修改目标。
- **仿真合同（simulation contract）**：对源码、配置、车模、启动文件和测试预期是否一致所做的自动检查。它检查系统是否按约定组装，不等同于一次整车物理仿真，也不代表导航任务通过。
- **GTest（GoogleTest）**：C++ 单元测试框架。文中的“4 个 GTest”指 4 个函数级测试用例，例如路线保持、快照固定和安全前缀复检，不是 4 次整车仿真。
- **Release 构建**：以优化选项编译代码，验证代码能够编译链接；**端到端回归**：真正启动仿真车辆和导航系统，输入目标并检查实际运动结果。仿真合同、GTest 和端到端回归分别检查代码结构、函数行为和整车表现。


## 1. 低矮车型与双 MID360 适配

**术语**：MID360 是 Livox 激光雷达型号；IMU 是惯性测量单元；Gazebo 的 `collision` 是参与物理碰撞计算的模型，`visual` 是仅用于显示的模型；Nav2 是 ROS 2 导航框架；ROG 是根据实时点云维护的在线局部地图。
**参数**：lowprofile 是为低矮车裁剪雷达扫描射线的配置表，不是降低雷达频率；`collision_dist` 是规划允许的最小障碍净距；16 边形外廓是用多边形近似车体在平面的占用范围。


**问题定位**：[2027 场景与基线](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnkInGhY2lb7DBxDKcATYU2d)、[3.3 地图与车体通行约束](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnPLQXr0QZEgp6CJ79K6Ed5e)

**要解决的问题**：原底盘碰撞体遮挡低位雷达，车高无法通过 2027 洞口；旧车体外廓、雷达外参和地形阈值不适用于新车。

**实际修改**：

- 物理与可视模型保留低矮四轮和双 MID360，停用原底盘 collision/visual；四轮中心为 `(±0.22,±0.22)`，轮半径 `0.076 m`。
- 公共 LiDAR/IMU 坐标为 `(0,-0.2,0.17)`，左右雷达按实际安装位置接入公共坐标系。
- 使用 lowprofile 扫描表，射线由 800000 条裁剪为 741027 条，保留原方位角和天顶角范围。
- Nav2 使用同一 16 边形外廓；`collision_dist=0.30 m`，ROG 地形/墙体/隧道高度阈值为 `0.15/0.17/0.24 m`。
- 补齐车模、扫描表、雷达外参和参数的合同测试。

**验收结果**：6 项目标合同测试通过；2027 开阔地 action SUCCEEDED，GZ 最终距目标 **0.3141 m**，最大定位误差 **0.3132 m**，轨迹校验和进程失败均为 0。车型雷达适配 **PASS**；B 洞和定位鲁棒性另行验收。

## 2. Point-LIO base_link yaw 修复

**术语**：Point-LIO 是激光惯性里程计，LIO 表示激光雷达与 IMU 联合估计状态。yaw 是车辆绕竖直轴旋转的水平朝向角；MPC（模型预测控制）用于跟踪参考轨迹；RViz 是 ROS 可视化工具。TF 是 ROS 坐标系之间的变换；`camera_init` 是 Point-LIO 建立的世界坐标系，`base_link` 是导航使用的车体参考坐标系。


**问题定位**：[4.1 base_link yaw 固定](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnwp2bD35vuPLnq2U2QmLSSc)

**要解决的问题**：LIO 内部 yaw 能跟随车辆旋转，但 `camera_init → base_link` TF 的旋转被硬编码为单位四元数，Nav2、MPC 和 RViz 得到固定朝向。

**实际修改**：在 `Point-LIO/src/parameters.*` 中真正声明并读取 `base_link_tf_real_yaw`；启用时，`laserMapping.cpp` 发布 LIO 估计旋转，不再发布固定单位四元数。仿真配置启用该参数，默认真机行为不变。

**验收结果**：

- 修复前 2027 开阔地 base_link yaw 全程为 0，末端定位误差 **1.215 m**。
- 修复后 base_link 与 LIO yaw 一致；两轮开阔地 GZ 最终距目标分别为 **0.301 m、0.246 m**，最大定位误差分别为 **0.343 m、0.320 m**。
- C 洞一轮 GZ 最终距目标 **0.2007 m**，最大定位误差 **0.201 m**。

固定 yaw 缺陷 **PASS**；x/y 平移漂移仍需独立处理。

## 3. MPC 旧轨迹超时与零速主输出

**术语**：MPC（模型预测控制）根据参考轨迹和当前状态计算车辆速度；MINCO 是把离散参考路径优化成连续时间轨迹的规划器；`/opt_path` 是 MINCO 发布给 MPC 的轨迹消息；QP（二次规划）是 MPC 内部求解控制量的数学问题；`/cmd_vel_mpc` 是实际送往底盘链路的速度指令。topic 是 ROS 消息通道，frame 是坐标系，QoS 是消息可靠性、队列等传输策略。


**问题定位**：[6.2 停止输出层](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnnmsmMqlc0GnlFcTjYxYfhf)

**要解决的问题**：`/opt_path` 超时判断被注释，规划停止后 MPC 仍可能跟踪旧轨迹；多个零速分支只修改函数返回值，没有向实际 `/cmd_vel_mpc` 发布零速。

**实际修改**：

- 新增 `FollowPath.opt_path_timeout_sec=3.0 s`。正常参考轨迹实测最大发布间隔为 1.951 s，旧 0.5 s 阈值会误停正常规划。
- 轨迹年龄异常或超过 3 s 时拒绝缓存参考；到点、无有效参考和 QP 求解失败时，向 `/cmd_vel_mpc` 显式发布零速。
- 保持 topic、frame、QoS、参考构造和 QP 主流程不变。

**验收结果**：正常导航 GZ 距目标 **0.236 m**；注入一条过期 **10.008 s** 的轨迹后，控制器在约 **0.009 s** 后发布零速，输入新鲜轨迹后恢复非零控制。本项 **PASS**。Nav2 到点时不检查速度的问题不在本轮修改范围内。

## 4. 高负载验收器 TF/LIO 时效修复

**术语**：TF Listener 是接收并缓存坐标变换的 ROS 工具；SingleThreadedExecutor 是用一个独立线程持续处理 ROS 回调的执行器；`KEEP_LAST` 是只保留指定数量最新消息的队列策略。这里的“失败关闭”指数据时间不一致时将整轮定位指标标为无效，不输出看似精确的漂移结果。


**问题定位**：[4.3 高负载采集器读取旧 TF](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnOfO8XtcNrlotbEIbx3431g)

**要解决的问题**：重型采集器处理回调的速度低于 TF 输入速度，有限 KEEP_LAST 队列覆盖未取样本，导致 2025 数据反复读取旧 TF 并误报“定位冻结”。

**实际修改**：

- TF Listener 和 `/aft_mapped_to_init` 放入独立轻量节点及后台 SingleThreadedExecutor。
- 按 LIO 消息时间戳查询对应 TF，精确时间查询最多等待 100 ms。
- 记录 TF/LIO 时间差；出现 `TF_LIO_SKEW`、`EST_UNAVAILABLE` 或 `LIO_UNAVAILABLE` 时整轮定位指标失败关闭，不输出误导性的漂移数值。
- 不修改 Point-LIO、TF QoS、KEEP_LAST 深度或导航运行行为。

**验收结果**：5 项目标测试通过。2025 全部样本 VALID、TF/LIO 时间差 0 ms，GZ 最终距目标 **0.2046 m**，最大定位误差 **0.140 m**；2027 全部样本 VALID，GZ 最终距目标 **0.1944 m**，最大定位误差 **0.239 m**。采集器时效问题 **PASS**。

## 5. 静态非自由格与 ROG UNKNOWN 语义修复

**术语**：UNKNOWN 表示观测不足，既不直接等于障碍，也不等于自由；第 5.2 节进一步说明它在车身高度带中的判定作用。

### 5.1 静态非自由格失败关闭

**术语**：TunnelAware 是实验性的隧道感知查询适配器；PGM 是先验二维栅格地图，黑格表示障碍或不可通行区域；MINCO 已在第 3 节介绍；SMAC 是在二维栅格上搜索全局参考路径的规划器；accepted 轨迹是实际发布到 `/opt_path` 的轨迹，不包括仍在校验或被拒绝的候选。


**问题定位**：[3.3 地图层](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnPLQXr0QZEgp6CJ79K6Ed5e)

**要解决的问题**：TunnelAware 查询在 PGM 非自由格仍可能返回 ROG 正距离，使 MINCO 和最终校验把静态黑格当成安全区域。

**实际修改**：静态坐标转换成功且 PGM 非自由时，查询返回 `distance=-1`，由统一碰撞门限拒绝；SMAC、MINCO 和最终校验使用一致的静态障碍语义。后续软硬查询分离继续保留这一硬查询行为。

**验收结果**：B 洞实际发布的 16 条 accepted 轨迹共 1019 点，PGM 黑点数为 **0**。静态黑格约束 **PASS**；该轮 B 洞仍 TIMEOUT，低净距起点和定位问题未由本项解决。

### 5.2 UNKNOWN 不再单独否决净空合格柱

**术语**：ProjectionLayer 把 ROG 三维点云柱投影成二维可通行语义；UNKNOWN 表示观测不足，既不直接等于障碍，也不等于自由；ESDF 是到最近障碍物的带符号距离，正值通常表示在障碍外；OccupancyGrid 是 ROS 二维占据栅格消息，本文使用的发布值中 100 表示障碍、0 表示自由。


**问题定位**：[3.3 地图层](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnPLQXr0QZEgp6CJ79K6Ed5e)

**要解决的问题**：实验性绝对净空分支在 `unknown_as_occupied=false` 时，仍把车身带全部 UNKNOWN 的柱判成障碍；部分柱净空 0.25 m、车身带无占据，仍成为 ESDF 障碍。

**实际修改**：只有 `unknown_as_occupied=true` 时，UNKNOWN 证据不足才单独拒绝；明确车身带占据、实际净空不足和地面连续性不合格仍拒绝。默认 `vehicle_clearance_enable=false`，北理默认行为不变。同步统一 ROG 各可视化层时间戳，并修正采集器把 OccupancyGrid 自由值 0 误当障碍源的问题。

**验收结果**：ProjectionLayer 测试 **8/8** 通过；后续两轮 B 洞中，净空达到 0.24 m 的柱被硬阻断的样本均为 **0**，剩余阻断来自 0.10–0.20 m 的真实低净空结构。UNKNOWN 语义修复 **PASS**；B 洞整体仍 **NEEDS_FIX**。

## 6. L-BFGS 失败关闭、连续静态 EDT 与软硬查询分离

**术语**：L-BFGS 是 MINCO 内部反复调整轨迹参数的数值求解器；Wolfe 条件用于判断线搜索步长是否可接受。EDT 是计算每个栅格到障碍距离的距离变换，本文用正、负双向 EDT 构建 ESDF。costmap 是 Nav2 使用的二维代价地图，LETHAL 是其中明确致命障碍的格子。
**软约束与硬约束**：软约束通过代价惩罚引导优化，仍可能被违反；硬约束决定候选是否必须拒绝。`optimizerQuery()` 为优化提供连续距离，`dynamicQuery()` 为搜索和最终校验提供最新硬安全语义。


**问题定位**：[5.2 软优化与硬校验冲突](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnV7PkpCEDQAEgMOuU7vrNGg)；**官方证据**：[8.1 MINCO 限制](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnjbvetgheXA7A3ApswFcOzg)

**要解决的问题**：后续实验曾接受 `LBFGSERR_MAXIMUMLINESEARCH (-1009)` 的有限试验点；静态 EDT 跨格常数距离与不匹配梯度使目标函数跳变，导致 Wolfe 线搜索失败。连续软优化与离散硬碰撞查询也混用了同一接口。

**实际修改**：

- 仅接受正常 L-BFGS 返回和 `MAXIMUMITERATION`；`-1009` 返回 `INFINITY`，不再解码未接受试验点。
- 以 LETHAL 几何障碍为源建立正、负双向 EDT；自由格为正距离、障碍格为负距离。
- 使用保留栅格中心语义的双线性插值，梯度由同一插值函数求导，不再归一化。
- MINCO 使用连续 `optimizerQuery()`；SMAC、稀疏连线、恢复和最终校验继续使用 `dynamicQuery()`，静态非自由格保持失败关闭。

**验收结果**：B 洞首次优化由 `-1009` 变为正常 `ret=1`，整轮错误试验点解码为 0；2025 开阔地 GZ 最终距目标 **0.2711 m**、最大定位误差 **0.1243 m**，通过。该轮 B 洞仍 TIMEOUT，动态箱体和 2027 开阔地严格指标未通过。数值接口修复 **PASS**；正常软解与最终硬校验的冲突保留到第 7、8 轮处理。

## 7. 全局路线稳定、MINCO 快照与真正冷启动

**术语**：SMAC 是在二维栅格上搜索全局参考路径的规划器；guide 是这条离散参考路径；地图快照是某一时刻固定不变的地图数据，`snapshot_sequence` 是其版本号；PRIORMAP 是使用先验地图的导航模式。COLD_START 重新初始化轨迹状态，HOT_START 沿用旧轨迹的速度和加速度。


**问题定位**：[3.4 路线振荡](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnj5reDq9YmMEmusfdIOSFbg)、[7.1 ROG/TF 不固定](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnTRkGgHeW73zpsrOxOEgedf)、[7.2 热启动](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcngIMDAFHMhTpXuflS9ErCDc)

**要解决的问题**：瞬时 ROG 阻断使 SMAC 在直行与绕行间反复切换；一次 L-BFGS 内 ROG/TF 持续变化；大误差分支日志声明冷启动，实际仍返回 HOT_START。

**实际修改**：

- 同一目标下，上一条 guide 的剩余路径仍满足当前占据和 ESDF 门限时优先复用；新目标、地图或门限变化会作废旧路径。
- 动态阻断按不同 ROG `snapshot_sequence` 连续确认，仿真设置为 2 个快照；最终硬校验不延迟。
- PRIORMAP 的 MINCO 首次优化和可行性重试固定同一 ROG 快照及双向 TF；SMAC 和最终安全校验仍读取最新动态地图。
- 大跟踪误差或大速度误差真正返回 `PlanningState::COLD_START`。

**验收结果**：

- 行为单元测试覆盖路线保持、跨快照阻断确认和固定查询；`colcon test` 为 9 tests、0 errors、0 failures。
- B 洞冷启动修复后一轮 GZ 最终距目标 **0.2246 m**，搜索耗尽 0，最终校验失败由前一轮 175 次降至 23 次。
- 同构建第二轮 TIMEOUT，190 次校验失败、168 次搜索耗尽，最大定位误差约 **80.5 m**；两轮 B 洞可重复性 **FAIL**。
- 动态箱体移到路线中央后，guide 距箱体约 **0.81 m**，动态绕行仍生效，但该轮任务 TIMEOUT。
- 2025 开阔地 GZ 最终距目标 **0.2358 m**，通过；2027 开阔地为 **0.3395 m**，但末端速度约 **1.27 m/s**。

路线保持、固定快照和冷启动代码 **PASS**；B 洞可重复性与停止闭环未通过。

## 8. MINCO 安全前缀与有界起点恢复

**术语**：candidate 是 MINCO 生成、尚未通过全部校验的候选轨迹；TrajectorySafetyChecker 是发布前检查动力学和碰撞的组件；安全前缀是候选后段碰撞时，截取此前仍安全的一段并重新校验。安全走廊是一组限制轨迹可行驶几何空间的约束，安全前缀不具备这种全程硬约束能力。GICP 是用于点云配准和全局定位校正的方法。


**问题定位**：[3.5 局部轨迹校验](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnc1gGhzXZ4XWKqiAybLkudg)、[5.2 软硬校验冲突](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnV7PkpCEDQAEgMOuU7vrNGg)、[5.3 起点不一致](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcn9XLXu8IrfufbkN0MkfBQsh)

**要解决的问题**：正常软优化输出的 candidate 仍有段内碰撞或非法起点，整条拒绝后车辆无法持续推进。

**实际修改**：

- `TrajectorySafetyChecker` 增加碰撞区间查询，找出首个无效样本及之前的安全区间。
- 完整 candidate 仅因后段碰撞失败时，截取至少 0.20 s、0.05 m 的安全前缀；前缀重新通过动力学、终点一致性和完整碰撞检查后才发布。
- 实际起点未通过硬检查、附近 guide 投影首点安全且距离不超过 0.60 m 时，将参考起点恢复到该安全点；不修改定位或碰撞门限。
- 起点碰撞、前缀过远/过短或复检失败仍拒绝。

**验收结果**：

- Release 构建和 4 个 GTest 通过；仿真合同为 **41 passed / 2 failed**，两项红项仍为既有 GICP 合同。
- 一轮完整动态箱体实验中，起点恢复真实触发 1 次，安全前缀采用 1 次；最终轨迹拒绝 0、搜索耗尽 0，action SUCCEEDED，GZ 最终距目标 **0.173 m**，最大定位误差 **0.407 m**。
- 其他重复轮次仍出现 4、9 次拒绝和 TIMEOUT，动态箱体可重复性 **NEEDS_FIX**。
- 2025 开阔地 GZ 最终距目标 **0.277 m**，无新增拒绝；2027 开阔地为 **0.364 m**，无新增拒绝，但距离边缘和停止闭环仍未通过。

安全前缀与有界起点恢复的代码及单元测试 **PASS**；它们是有界防护，不是完整安全走廊或 MINCO 数学硬约束。

## 9. 已回退或不进入主路径的方案

**术语**：dense guide 是把离散参考路径加密后的路径点序列；tunnel mask 是人工指定隧道可通行区域的实验方法；`max(static,ROG)` 指对静态地图与在线 ROG 的净距取较大值，它可能忽略在线真实障碍，因此未进入主路径。


**问题定位**：[5.2 软优化与硬校验冲突](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnV7PkpCEDQAEgMOuU7vrNGg)

| 方案 | 实验结果 | 当前状态 |
|---|---|---|
| 接受 `-1009` 的有限试验点 | B 洞出现 78 次最终校验失败及定位假成功；未接受试验点不应进入 candidate | 已撤销，改为失败关闭 |
| dense guide 分段线性降级 | 实际采用 4 次，仍有 20 次最终拒绝并 TIMEOUT；GZ 最终距目标 4.28 m，最大定位误差 4.10 m | 已全部撤销 |
| 热启动回退补丁 | 对照轮拒绝次数下降，但补丁触发次数为 0，改善与补丁无关 | 已撤销 |
| tunnel mask、纯静态全局、`max(static,ROG)` | 会绕开在线障碍、真实低净空或配准问题，未形成完整安全闭环 | 不进入当前主路径 |
| 降低 `collision_dist`、关闭最终硬校验 | 直接削弱车体与动态障碍安全约束 | 不采用 |

## 10. 当前未解决项

**术语**：GICP hint recovery 指利用已有位姿变换作为配准初值进行恢复；continuous 配置指是否持续执行 GICP 全局校正。这里的两项“合同红项”是仿真合同中的失败检查，不是两次车辆撞墙实验。


**问题定位**：[3.6 执行层](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnOq4Uyk9zGHH5y4q2qj4dod)、[4.2 平移漂移](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcn4C2XF8TvjwmcfMgz0ZjdKg)、[6.1 到点判定](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnJDi5u2RuNZdaOvmIGetTLh)、[7.3 投影门限](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnX72MONpEXWD82PNhkaqkCV)、[7.4 恢复闭环](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnw65LrJaGsjMNsodr8SsCKe)

**当前版本的批量证据**：包含第 2–8 节修改后，两个随机种子共 240 组任务仍出现 115 组 SMAC 搜索耗尽，几何任务通过为 0；该结果不是三洞通过率实验。详见问题文档[2.1 随机起点批量实验](https://fcn47qghdcqf.feishu.cn/wiki/Q81cwQyMFiFPaKkL2nPcv2QQnKh#doxcnQ4B9lNPlpx3GVTwx7Dzbjb)。

1. **B 洞可重复性**：路线振荡已受控，但搜索耗尽、局部轨迹拒绝、真实低净空路线和执行阻滞仍会使任务失败。
2. **Point-LIO 平移漂移**：yaw 已修复；动态箱体近旁和车辆受阻时仍出现米级漂移，需要同时间段点云、IMU、状态更新和 TF 数据定位。
3. **到点与停止闭环**：Nav2 仍只检查估计位置和 yaw；MPC 零速主输出已修复，但 Nav2 到点时不检查真实停稳状态。
4. **规划恢复闭环**：旧轨迹目标 ID 绑定、0.25/0.30 m 恢复门限一致性、真实急停和负障碍投影门限仍待处理。
5. **车体外廓**：当前主要使用中心净距与单半径约束，完整朝向相关包络尚未实现。
6. **GICP 合同**：仿真合同仍有 2 项红项，分别涉及 hint recovery 实现缺口和 continuous 配置合同。

## 11. 原始修改记录

- `20261128_vehicle_lidar_baseline.md`
- `20261120_localization_yaw_tf_experiment.md`
- `20261119_mpc_opt_path_timeout.md`
- `20261121_tf_executor_freshness_guard.md`
- `20261120_tunnel_static_nonfree_fail_closed.md`
- `20261128_synced_clearance_rootcause_fix.md`
- `20261128_remove_linesearch_acceptance_esdf_discontinuity.md`
- `20261128_static_esdf_soft_hard_split_and_logic_audit.md`
- `20261128_route_stability_and_minco_snapshot.md`
- `20261128_safe_prefix_fallback.md`
