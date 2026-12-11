# C 洞静态 PGM 封禁记录

## User Intent

当前阶段只验证 A、B 洞，不考虑 C 洞及上层路面。只修改 C 洞的静态 PGM，不重生成全图，不改变 A/B。

## Scope

- `src/simulation/sentry_simulation/maps/rmuc_2027.pgm`
- 仅填充 C 洞两侧墙之间的开口。

## Out of Scope

- A/B 洞及其他地图区域。
- `rmuc_2027_tunnel.pgm`、导航参数、规划器和定位代码。
- Gazebo/STL 几何。

## Explorer Findings

- PGM 为 583×324、0.05 m、零原点，文件行相对世界 y 上下翻转。
- C 门线中心为 `(9.4293, 2.6575)`。
- 直接按配置门线绘制黑带不能可靠连接两侧墙，因此改为填充实际开口。
- 修改前 SHA-256：`a75a866cdf0a979727815f5a4214b2be35cfe895e75298c1b1f9bfe70b4071b3`。

## Modifier Changes

- 将 C 口世界坐标矩形 `[8.85, 9.85] × [2.525, 2.925]` 内的开口格设为占用。
- 实际改变 140 个像素，文件像素包围盒为 `(177,265)-(196,273)`。
- 修改后 SHA-256：`5e16c2870d9b090c9adb6e54a803ad2be6c4dcf0af55bb66c8af97c02c3d0481`。
- A/B 附近各 4.5 m 区域逐像素比较完全一致，其他区域未改。

## Behavior preserved

- A/B 静态可通行状态保持不变。
- 地图尺寸、分辨率、原点、黑白取值和其余障碍保持不变。

## Behavior intentionally adjusted

- C 洞在静态 PGM 中变为不可通行。

## Auditor Review

- [x] 地图尺寸和像素值检查。
- [x] 修改前后逐像素差异检查。
- [x] A/B 局部区域不变检查。
- [x] C 新黑区与两侧墙体属于同一八连通障碍分量。
- [x] C 中心像素为 0。
- 修改前地图备份：`corridor_prototype/map_alignment/rmuc_2027_before_C_block.pgm`。
- 对比图：`corridor_prototype/map_alignment/C_blocked_preview.png`。
- 像素修改报告：`corridor_prototype/map_alignment/C_block_report.json`。

## Final result

PASS（静态 PGM 修改及局部几何检查通过；尚未进行仿真导航验收）。

未执行构建：本次仅修改 PGM 资源，且 AGENTS.md 禁止未授权构建。
