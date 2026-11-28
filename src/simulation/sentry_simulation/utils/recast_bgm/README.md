# recast_bgm: STL → rmuc_2027 语义先验栅格图

用开源库 [recast-navigation](https://github.com/isaac-mason/recast-navigation-js)
（WASM 绑定，Recast & Detour 体素化管线）替代旧的 `gen_pgm_from_stl.py`
逐面投票启发式，从 `rmuc_2027.stl` 直接生成带物理语义的二值栅格图。

## 语义参数（在 gen.mjs 的 config 里）

| 参数 | 值 | 含义 |
|---|---|---|
| `cs` | 0.05 m | 栅格分辨率（与 yaml 一致） |
| `ch` | 0.01 m | 高度体素分辨率 |
| `walkableSlopeAngle` | 30° | 可通行坡度上限 |
| `walkableHeight` | 26 (0.26 m) | 门楣/顶棚最小净空（底盘顶 0.24 + 2cm 余量） |
| `walkableClimb` | 9 (0.09 m) | 可跨越台阶上限（0.11 m 门槛已实测不可上） |
| `walkableRadius` | 0 | 不做膨胀（膨胀/禁行区由规划器侧处理） |

连通性：从出生点 (22, 6) 在 navmesh 上洪泛剪枝
（`floodFillPruneNavMesh`），只有从出生点可达的可行走面才输出为白色；
塔顶、环裙顶等孤立可行走面自动变黑。

## 用法

```bash
npm install @recast-navigation/core @recast-navigation/generators
node gen.mjs            # 输出 navmesh.json（剪枝后可行走多边形）
python3 rasterize.py    # 栅格化 + 禁行区 + BFS + 探针自检，输出 pgm
```

rasterize.py 中的 `OVERRIDE_BLOCK` / `OVERRIDE_BLOCK_FULL`
是用户人工标注的禁行区（世界坐标），最后输出前还有 20 个固定语义探针
（隧道/门洞/双门塔/六角塔/中央塔/基地口袋/环廊等）全过才算生成成功。

rasterize.py 输出 `/tmp/rmuc_2027_recast.pgm`，人工核对探针全过后
`cp` 覆盖 `../../maps/rmuc_2027.pgm` 并重启仿真即可生效
（install 下是指向 src 的软链接，无需编译）。
