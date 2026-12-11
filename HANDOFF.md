# 北理导航工作交接

更新日期：2026-11-30

## 先读

1. `AGENTS.md`：构建、版本控制和实验数据约束。
2. `docs/ai_refactor_records/README.md`：有效文档索引和原始备份位置。
3. `docs/ai_refactor_records/20261130_current_status.md`：当前配置、最新实验和未解决项。

旧过程文档不再作为当前状态入口。整理前原文完整保存在 `backups/ai_refactor_records_original_20261130/`，旧版本文件保存在 `backups/HANDOFF_original_20261130.md`。

## 当前基线

- 工作区：`/home/gwood/bit_ws_mnt`，源码链接到本仓库。
- 当前使用北理 2026 导航框架及本项目适配，不混用北极熊算法。
- 仿真为低矮四轮、双 MID360；规划包络 `.358 × .358 m`，雷达绝对位置未随缩车改变。
- 发布前和安全定时器已按 `(x,y,yaw)` 校验原始车体系多边形，零额外边界余量；不是中心净距回退。
- C 洞已封黑，当前只验收 A/B。
- 独立安全走廊尚未正式接入。

## 最新有效结果

- `minco_planner` 构建通过，5 个 GTest 通过，CTest 21 tests、0 errors、0 failures。
- 真实原始多边形链路的开放场地导航成功，0 次轨迹校验拒绝。
- B 目标下 A 正向穿越 1 次，使用约 `-0.107 m` 切向偏置和约 `6.37°` 车头；B 未穿越，A 后定位误差增长。
- 最新强制 A 中心目标实验为 `TIMEOUT`：8 次 SMAC 目标不可通行，无 guide/candidate，GZ 最大位移仅 9.1 mm。失败发生在 MINCO 和真实包络校验前，未进入物理穿洞阶段。

实验数据均在 `docs/ai_refactor_records/data/` 持久化；强制中心本轮位于 `20261130_a_center_forced_validation/gazebo_a_center_current/right_ab/`。

## 下一项工作

先处理 A 穿出后的定位误差增长及 B 后半段，并做同版本重复穿越和连续 A→B 验收。不要把单次 A 成功写成稳定通过，也不要把强制中心目标的规划拒绝解释为物理碰撞。

## 操作约束

- 未经用户明确许可，不执行任何构建；auto permission 不构成构建许可。
- 不执行 Git 暂存、提交、推送、回退或其他历史/索引写操作。
- 实验数据实时写入 `docs/ai_refactor_records/data/`，不能只保存到 `/tmp`。
- 真值只用于评价，不回灌定位、地图或控制。
- 修改保持最小范围，并在有效文档中更新结果；历史原文只在备份中追溯。

Final Result：HANDOFF_READY；系统仍为 NEEDS_FIX。
