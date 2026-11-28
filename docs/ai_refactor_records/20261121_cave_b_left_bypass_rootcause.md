# B 洞补墙后左侧绕行失败根因记录

## User Intent

用户要求分析补墙及 mask 重算后，B 仍在左侧绕行段停止的原因。不得通过回退墙体、重开黑格或跳过安全校验解决。

## Scope

- 分析 `/home/gwood/cave_b_wall_merged_20261121/right_b_goal` 的规划、轨迹、GT/LIO 时间线。
- 增加左侧 guide 路线探针重采 ROG 分类、H、占据率和 ESDF。
- 对 2027 碰撞 STL 做射线复核。
- 本轮只诊断，不修改运行代码、地图或参数。

## Out of Scope

- 不调整 ROG 分类阈值、ESDF 门限、MINCO 最大加速度或 MPC。
- 不把后期定位漂移倒置为首个失败原因。

## Explorer Findings

### 失败时间线

首轮补墙回归中：

- 最后 accepted 轨迹在实验时间约 `10.819 s`；最终只有 3 条 accepted。
- 车辆先沿左侧绕行动作运动，随后出现大跟踪误差和冷启动降级。
- 最终 `opt_path_age=23.299 s`，MPC 已按 3 秒超时规则发零速；不是非零指令持续物理撞墙。
- 日志包含 331 次 validation 输出、157 次 SMAC exhausted。`Local replan failed` 低频汇总为 COLLISION=5、KINEMATIC_VIOLATION=4、OPTIMIZER_FAILED=3。

运动学拒绝确实存在：配置 `max_acc=2.0`、硬门限 `1.2*max_acc=2.4`，候选加速度多为 `2.40～2.71`，少量速度也超限。这是一个次级规划可行性问题，但首轮早期已有 accepted，且后续 SMAC 连通明确收缩，不能用它单独解释所有失败。

### 左侧路线探针

补充数据：`/home/gwood/cave_b_left_bypass_diagnostic_20261121/right_b_goal`。

- `LEFT_BOTTOM=(10.675,14.275)`：接近时 ESDF 降到 `0.05～0.10 m`，分类为 FREE/PASSABLE，属于侧壁净距不足。
- `LEFT_TOP=(10.775,14.625)`：ESDF 多次低于 `0.30 m`，出现一次 `SOLID_VERTICAL_WALL`，H=0.20 m、占据率 75%、ESDF=-0.05 m。
- `TOP_ENTRY/TOP_MID` 也随观测出现低 ESDF，B 目标本身保持 FREE 且 ESDF>0.30。
- 在 `t<=14 s` 时最大定位锚定误差约 0.200 m，早期 LEFT_BOTTOM 低净距不能用后期漂移解释。
- 第二轮在约 14 秒后定位误差增至 1 m 以上，是后续恶化因素；这些晚期样本不用于判定最初墙体几何。

### STL 几何闭环

对碰撞 STL 在轮高处射线检查：

- `LEFT_BOTTOM` 到 `+y` 墙面仅 `0.083 m`，所以 ROG/ESDF 的低净距与真实几何一致。
- 水平墙 `y≈14.358 m` 实际至少延伸到 `x≈10.2 m`，并非上次 PGM 补墙的左端 `x=10.9 m`。
- 更左侧还有斜向墙段：轮高射线在 x=9.8/9.9/10.0/10.1 m 时分别遇到 y≈13.826/13.986/14.146/14.306 m 的表面。
- 因而 mask 从 `x≈10.675 m` 绕左侧时仍穿真实墙；PGM 对该斜段和 `x=10.2～10.9 m` 水平段仍缺少障碍表达。

### 根因排序

1. **首要原因：上次人工补墙只覆盖了 B 原碰撞段，没有覆盖 STL 整段墙体。** 新 mask 按不完整 PGM 找到的最短左侧绕路物理不可行。
2. ROG/ESDF 在左侧低净距是对真实墙体的正确响应，不是本轮无故封洞。
3. MINCO 候选存在加速度略超最终硬门限、跟踪误差后冷启动等问题，使系统更难恢复，但不是左侧真实墙存在的根因。
4. 后期定位漂移会进一步污染地图与规划，需要后续独立回归，但不能解释早期健康定位下已出现的 0.05～0.10 m 真墙净距。

### Recommended modification boundary

下一次地图修改应按 STL 补齐整段墙：水平段至少延伸到 `x≈10.2 m`，并包含 `x≈9.8～10.2 m` 的斜向段及中心对称侧；随后重新运行同一 mask 路线搜索。不能只把左端随意再向左移一点，也不能删除 ROG 障碍或降低安全门限。地图闭环后再单独评估 MINCO 加速度可行性。

## Modifier Changes

本轮仅新增诊断配置 `/tmp/cave_b_left_bypass_diagnostic.yaml` 和本记录，未修改正式运行代码、地图或参数。

## Auditor Review

### Checks performed

- [x] 首轮失败时间线和 accepted/candidate/guide 对照
- [x] validation 细节、SMAC exhausted、MPC 超时日志交叉检查
- [x] 第二轮左侧多点 ROG/ESDF 实采
- [x] 早晚定位误差分离，避免倒置因果
- [x] STL 多位置、多方向射线复核
- [x] 未执行构建和 Git 写操作

### Final result

PASS（左侧失败首要根因已定位为 PGM 仍未完整表达 STL 墙体）；B 导航仍 NEEDS_FIX，尚未实施第二轮地图修补。
