# B 洞 STL 整段墙补全与右侧接近回归记录

## User Intent

继续修复补墙后 B 左侧绕行失败：按真实 STL 补齐水平延伸、左侧斜段和中心对称侧，保持可复现并验证 B。

## Scope

- 从 STL 轮高截面提取整段墙轮廓。
- 修改 PGM、生成脚本和 tunnel mask，运行相关契约测试及 B 仿真。
- 不修改 ROG、MINCO、MPC、Point-LIO 或车模。

## Out of Scope

- 本轮不实施朝向包络或 MINCO 加速度代码修改。
- 不因后续失败回退真实墙体。

## Explorer Findings

### STL 截面

在轮高附近 `z=0.012 m` 提取到：

- 斜墙主段：`(9.541141,13.411247)` → `(10.132590,14.358046)`。
- 水平墙：从 `x≈10.13259 m` 延伸，接到既有 `x=12.45 m` 起横墙。
- 上次 PGM 仅补到 x=10.9 m，确实缺少水平延伸和完整斜段。

## Modifier Changes

### Files changed

- `src/simulation/sentry_simulation/maps/rmuc_2027.pgm`
- `src/simulation/sentry_simulation/maps/rmuc_2027_tunnel.pgm`
- `src/simulation/sentry_simulation/utils/gen_pgm_from_stl.py`
- `src/simulation/sentry_simulation/test/test_simulation_contract.py`

### Key changes

- 生成脚本按上述 STL 斜段和水平段生成四条平行线，保持四格厚，并由既有正确镜像逻辑生成对侧。
- 相比上一版部分补墙，PGM 新增 332 个黑格；其他像素不变。
- mask 按原算法重算：263→347 格，黑格重叠 0，四条起终点路线连通。
- B 静态路线长度约 4.83→7.31 m，改从右端绕过整墙。
- 契约预期 mask 格数同步为 347。

### Checks

- 生成脚本 AST 通过。
- `tunnel_mask...` 与 `each_spawn...`：`2 passed, 38 deselected`。
- 源码/install 软链接校验和一致。
- PGM：`a75a866cdf0a979727815f5a4214b2be35cfe895e75298c1b1f9bfe70b4071b3`
- mask：`8a27c2fe78a34f67c3890eebba33ee11e611842c73417b1167cf27372c76fdaf`
- 预览：`/home/gwood/cave_b_full_stl_wall_preview.png`
- 快照：`/home/gwood/navigation_versions/20261121_cave_b_full_stl_wall`
- 未执行构建，因为本轮无 C++ 修改。

## B 仿真回归

数据：`/home/gwood/cave_b_full_stl_wall_20261121/right_b_goal`。

### 改善

- 运行确认 mask=347；`smac_open_exhausted=0`，全局连通问题消失。
- accepted 轨迹从上一版 3 条增至 49 条。
- 车辆实际从右侧绕墙，GT 最近距 B 由上一版 3.2198 m 改善到 **0.8621 m**。
- GT z 从地面约 -0.057 m 上升到平台约 0.128 m，确实进入右侧结构区域。

### 仍未通过

- action TIMEOUT；最终 GT `(15.4092,14.5773)`，距 B `1.2252 m`。
- 最后 accepted 在实验时间 17.542 s，最终 opt_path_age=16.47 s、cmd=0。
- 末段仍有 338 次 validation 输出；低频 Local replan 汇总为 KINEMATIC_VIOLATION=10、COLLISION=1。325 次 severe dynamics 都是加速度超过 2.4，范围约 2.401～3.611，速度未超限。

### 右端几何与首个停顿

- 最后 accepted 转弯起点 `(15.5824,14.4116)`：STL 轮高射线到墙约 `0.2354 m`，PGM 静态 EDT=`0.20 m`，mask=0。
- 候选转弯点 `(15.5329,14.5586)`：STL 到墙约 `0.2498 m`，PGM EDT=`0.158 m`，mask=0。
- 最终 GT：STL 到墙约 `0.0836 m`，PGM EDT=`0.0707 m`，mask=0；朝墙方向轮组外廓支撑约 `0.3582 m`。
- 停稳前 cmd 约 `1.0～1.17 m/s`，GT 仅约 `0～0.06 m/s`，随后轨迹超时零速，符合右端墙角的物理阻塞。
- 这些点不在 mask 内，因此不能归因于 mask 豁免。当前问题是早期 ROG 净距允许了贴墙轨迹，随后高代价/碰撞与加速度拒绝使新轨迹无法接续；现有质心门限也不足以表达真实轮组包络。

## Auditor Review

### Final result

地图补全与全局连通修复 PASS；B 严格到点仍 NEEDS_FIX。下一步应处理右端接近段的静态净距/朝向包络与 MINCO 加速度可行性，不能再通过修改真实墙体几何解决。
