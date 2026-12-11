# 2027 B 接近路线漏墙补全与中心对称记录

## User Intent

用户要求将红色标出的真实 STL 墙段与旁边既有横墙合并，并在中心对称侧添加同样墙体。保持版本可恢复、地图可复现。

## Scope

- 修改 `rmuc_2027.pgm`，补齐 B 接近路线的漏墙并做关于 `(14,8)` 的中心对称。
- 将人工墙段写回 `gen_pgm_from_stl.py`。
- 为维持“mask 不重开黑格且路线连通”的既有契约，按原 `tunnel_route()` 算法同步重算 mask。

## Out of Scope

- 不修改 ROG、SMAC、MINCO、MPC、Point-LIO 或车模。
- 不调整全局安全距离，不删除安全校验。
- 本轮不宣称 A→B 仿真导航已修复。

## Explorer Findings

- 既有横墙从 `x=12.45 m` 开始，厚 4 格。
- 新增长度为 `x=10.9～12.45 m` 的同厚墙段后即可连续合并。
- 安装目录的 PGM 和 tunnel mask 均为源码文件软链接，无需复制或构建同步。
- 新墙最初与旧 mask 有 8 格冲突；专项契约实测 `reopened_black=8`，不能直接保留旧 mask。

## Modifier Changes

### Files changed

- `src/simulation/sentry_simulation/maps/rmuc_2027.pgm`
- `src/simulation/sentry_simulation/maps/rmuc_2027_tunnel.pgm`
- `src/simulation/sentry_simulation/utils/gen_pgm_from_stl.py`
- `src/simulation/sentry_simulation/test/test_simulation_contract.py`

### Key changes

- 原侧新增 124 个黑格，镜像侧新增 124 个黑格，总计 248 格；其他 PGM 像素不变。
- 原侧在 `y=14.375 m` 检查行形成 `x=10.925～15.375 m` 连续黑墙。
- 对称侧在 `y=1.625 m` 检查行形成 `x=12.625～17.075 m` 连续黑墙。
- 生成脚本的 `BASE_MANUAL_WALL_LINES` 增加四条同厚线段，既有中心镜像循环自动生成对侧。
- tunnel mask 按未改的 `TUNNEL_STATIC_CLEARANCE=0.30` 和 `tunnel_route()` 重新搜索：总格数 210→263；B 路线长度约 3.62→4.83 m；mask 与黑格重叠为 0。
- 契约测试的 mask 预期格数由 210 更新为 263，其他断言不变。

### Behavior preserved

- 原 PGM 尺寸 583×324、分辨率 0.05 m、origin 不变。
- 新增墙在实际 PGM 中为黑色；预览图的红色只用于标示新增像素。
- mask 仍只服务原四条路线，仍禁止重开静态黑格。

## Auditor Review

### Checks performed

- [x] 修改前后逐像素比较：仅预期 248 格由白变黑
- [x] 两侧连续墙段检查
- [x] 生成脚本 AST 解析通过
- [x] tunnel mask 重算后无黑格重叠，四条路线保持连通
- [x] 源码和 install 软链接目标校验和一致
- [x] 专项测试：`tunnel_mask...` 与 `each_spawn...` 通过
- [x] 未执行 Git 写操作
- [x] 未执行构建；本次没有需要编译的 C++ 修改

### Test result

执行：

```bash
/usr/bin/python3 -m pytest -q src/simulation/sentry_simulation/test/test_simulation_contract.py \
  -k 'tunnel_mask_is_scoped_and_never_opens_current_black_cells or world_catalog_references_packaged_worlds_and_maps or each_spawn_is_in_free_map_space or maps_use_zero_origin_and_real_icp_spawn_pose'
```

结果为 `2 passed, 2 failed, 36 deselected`。两项失败均为既有 2027 迁移契约陈旧：测试仍断言 world catalog 不含 `rmuc_2027`，并期待旧 spawn `(4.234,7.3)`；本次未改 `worlds.yaml` 或 spawn。与本次墙体/mask 直接相关的两项测试均通过。

### Artifacts

- 修改前快照：`/home/gwood/navigation_versions/20261121_cave_missing_wall_center_symmetric`
- 检查图：`/home/gwood/cave_ab_difference_20261121/rmuc_2027_wall_merged_symmetric_preview.png`
- PGM 新校验和：`548ef2cffebbb4aa116f327985b7b5f8b24dd4dfd3fcf2e01275f5738d4aee81`
- tunnel mask 新校验和：`6235ea2c232a3a0351f6722a6593dc7abddc84edce42dff1935529a249531ba6`

### Final result

PASS（墙体、中心对称和 mask 一致性修改完成）；完整 A→B 导航仍待仿真验收，不能据地图修改直接宣称过洞成功。

## 补墙后 B 回归（2026-11-21）

数据：`/home/gwood/cave_b_wall_merged_20261121/right_b_goal`。

- 运行确认 tunnel mask=263 生效；定位 VALID、无效样本 0、TF/LIO skew=0 ms，最大锚定误差 0.168 m。
- guide 已改为从左侧绕过新墙，accepted 轨迹最左到 `x≈10.60 m`，不再穿过原 `(11.625,14.21)` 撞墙区段。
- GT x 最大仅 `11.128 m`，最终 `(10.5803,13.9796)`，距 B 最近/最终为 `3.2198/3.7510 m`，action TIMEOUT，严格验收失败。
- 仅 3 条 accepted 轨迹；后续出现 331 次轨迹校验失败和 157 次 SMAC open exhausted。
- 最终 `opt_path_age=23.299 s`、`cmd_speed=0`，不是旧版非零速度下持续物理撞墙；当前失败已转移到左侧绕行的 ROG/ESDF 连通和局部轨迹有效性。
- 补墙达到“禁止错误穿墙”的目的，但没有解决 B 到点。下一步应分析左侧绕行首个校验失败点和搜索连通收缩，不回退墙体、不重开黑格。
