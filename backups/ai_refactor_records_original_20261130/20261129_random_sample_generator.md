# 随机导航样本生成器改造记录

## User Intent

为 2027 A/B/C 洞批量实验生成可复现样本。出生点位于右侧上/下区域或左侧区域，目标点位于中央区域；端点不能在黑格、UNKNOWN 或膨胀区内，样本之间必须存在静态可通行路径。不得把静态可到达写成动态导航必然成功。

## Scope

- `tools/nav_acceptance/` 中的离线随机采样配置、生成器和使用说明。
- 读取当前 `rmuc_2027.yaml`、PGM 和 `nav2_sim.yaml`。
- 输出与现有 `run_cave_experiment.sh` 兼容的场景 YAML。

## Out of Scope

- 不修改 PGM、车体、膨胀参数、规划器、控制器、ROGMap 或 Point-LIO。
- 不实现洞口穿越判定、物理碰撞判定、批量汇总和断点续跑。
- 不运行 Gazebo 大批量实验。

## Explorer Findings

### Files inspected

- `src/simulation/sentry_simulation/maps/rmuc_2027.yaml`：分辨率 0.05 m，原点 `[0,0,0]`。
- `src/simulation/sentry_simulation/config/nav2_sim.yaml`：全局膨胀半径 0.55 m，多边形 footprint。
- `tools/nav_acceptance/cave_experiment.yaml`：既有场景字段和阈值。
- `tools/nav_acceptance/run_cave_experiment.sh`：逐场景读取 spawn、goal、world 和仿真配置。

### Active logic path

离线生成器 → 随机场景 YAML → 现有 `run_cave_experiment.sh --spec ... --scenario ...` → `cave_experiment.py`。

### Data flow

PGM 自由/占据阈值生成静态自由栅格；EDT 给出格中心到最近障碍格的净距。端点使用严格大于 0.55 m 的条件，路径使用不小于 footprint 外接圆半径的条件，再以四连通分量筛选可连通端点。

当前 footprint 最大顶点模长为 **0.3874945 m**，不是只取前后顶点得到的 0.32 m。生成器自动计算该值。

### Risk notes

- 只要求端点在膨胀区外；若整条路径也禁止进入膨胀区，窄洞会被采样器预先排除。
- 四连通静态 Witness 只证明当前 PGM 几何连通，不覆盖在线 ROG、定位漂移、优化失败、控制失败或 PGM/STL 错位。
- 外接圆是任意朝向下车体多边形的保守近似。

### Recommended modification boundary

仅新增离线采样工具，不改变导航运行逻辑。

## Modifier Changes

### Files changed

- `tools/nav_acceptance/generate_random_samples.py`
- `tools/nav_acceptance/random_sampling.yaml`
- `tools/nav_acceptance/README.md`
- `docs/ai_refactor_records/20261129_random_sample_generator.md`

### Key changes

- 默认生成右侧上区域→中央、右侧下区域→中央、左侧→中央三组，每组 40 对，共 120 对。
- 出生 yaw 在 `[-pi,pi]` 随机，目标 yaw 固定为 0；坐标取合法栅格中心。
- 使用 seed 保证复现，拒绝非同一四连通分量的端点对，并避免重复端点对。
- 输出场景 YAML 和 manifest；manifest 保存地图/参数 SHA256、采样区域、端点净距、连通分量和样本坐标。
- 默认拒绝覆盖已有输出，`--force` 才允许覆盖。

### Behavior preserved

未修改任何导航、仿真、地图或通信运行行为。

### Behavior intentionally adjusted

新增离线样本生成能力；既有固定场景不变。

### Notes

“可到达”的准确含义是：当前静态 PGM 内存在满足车体外接圆净距的四连通路径。

## Auditor Review

### Checks performed

- [x] 当前 PGM、膨胀半径和 footprint 自动读取。
- [x] 6 轮冒烟生成成功。
- [x] 120 轮完整生成成功，每组 40 轮。
- [x] 独立 BFS 逐对验证 120/120 存在四连通 Witness。
- [x] 120/120 出生点和目标点净距严格大于 0.55 m。
- [x] 同配置同 seed 的 YAML 和 manifest 逐字节一致。
- [x] 生成样本预览已读取检查：`/tmp/random_nav_full/samples_preview.png`。
- [x] 未修改既有工作区文件中的换行噪声和未跟踪地图。

独立验证结果：`/tmp/random_nav_full/validation.json`。

- 最小出生点净距：0.6000 m。
- 最小目标点净距：0.5522681 m。
- 路径净距门限：0.3874945 m。
- 最短/平均/最长 Witness：7.75 / 18.4746 / 25.95 m。
- 确定性复跑：`DETERMINISM_PASS`。

### Issues found

批量运行器的 ROS Domain 递增、洞口判定、物理碰撞判定和跨轮汇总仍不属于本工具，不能把生成 120 个场景表述为已经完成 120 轮仿真。

### Final result

PASS（随机样本生成及离线几何验收通过；动态导航未运行）。

未执行构建：AGENTS.md 禁止在未获用户明确许可前运行构建命令；本次仅新增和修改 Python、YAML、Markdown，未执行构建。
