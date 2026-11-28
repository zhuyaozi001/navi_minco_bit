# MINCO 管状场梯度与边界连续性修复记录

日期：2026-11-20  
状态：**NEEDS_FIX（构建通过；B 仍全部 -1009，连续性修复不足以解除阻塞）**

## User Intent

在管状距离场导致 B/C 原地不动后，依据实际优化器诊断修复问题；不通过删除最终校验、降低全局碰撞门限或扩大 mask 来掩盖失败。

## Runtime evidence

扩展诊断构建 20.9s 通过。B 复测数据：

`/home/gwood/cave_experiment_20261120_optimizer_diagnostics/right_b_goal`

25s 任务内 13 次失败均为：

```text
reason=OPTIMIZER_FAILED lbfgs_ret=-1009 query_failures=0
```

- 每次迭代数约 71~99；objective 为有限值约 4046~7605。
- `lbfgs.h` 中 -1009 对应 `LBFGSERR_MAXIMUMLINESEARCH`。
- 因此不是地图查询失败，也不是目标函数直接变成 NaN/Inf，而是 L-BFGS 线搜索无法满足收敛条件。

## Root cause in new code

1. 原管状场在影响边界 `d=0.60m` 处，内部距离趋于 0，外部却直接恢复正的原始 ROG 距离，距离和梯度都不连续。
2. 原半宽外线性距离斜率为 `0.31/0.45≈0.689`，但返回梯度始终是单位向量，解析梯度与距离函数不一致。
3. 半宽内外两个线性段的斜率也不同，半宽处存在梯度跳变。

这些问题与线搜索失败方向一致，但是否为唯一原因仍需运行验证。

## Modifier Changes

文件：

- `src/navigation/minco_planner/src/minco_core/components/map_query_adapters.cpp`
- `src/navigation/minco_planner/README.md`

中心线到混合起点统一使用：

```text
B(d) = esdf_distance - d
gradient = gradient_to_center
```

不再使用两个不同斜率的线性段。中心和半宽值保持 0.46m/0.31m；d=0.20m 时距离变为 0.26m，仍低于 0.30m 硬碰撞门限，比旧公式略保守。

最外侧一倍半宽，即 `0.45m < d < 0.60m`，使用 smoothstep 混合原始 ROG 查询：

```text
t = (d - 0.45) / 0.15
w = 3*t^2 - 2*t^3
F = (1-w)*B + w*raw_distance
```

梯度按乘积法则同步混合：

```text
grad = ((1-w) - (raw_distance-B)*w')*gradient_to_center
       + w*raw_gradient
```

在混合两端 `w=0/1、w'=0`，距离和梯度分别接回管状场与原始 ROG。原始 ROG 查询失败、非正距离和静态非自由格仍不豁免；mask、PGM、全局 safe_dist/collision_dist 均未改。

## Auditor Review

- 数值检查通过：中心 0.46、半宽 0.31、d=0.20 时 0.26。
- 半宽、混合起点和影响边界的左右距离连续；解析梯度在边界连续。
- 对多个内部点进行有限差分，解析梯度与数值梯度一致。
- tunnel mask 契约测试通过；scoped `git diff --check` 通过。
- chamfer 栅格距离在中心线拐角和等距分界仍可能不平滑，本轮没有声称消除所有非光滑性。
- 用户授权后构建通过：`Finished <<< minco_planner [4.53s]`；日志 `/tmp/minco_planner_tunnel_continuous_build_20261120.log`。

## Runtime result

B 数据：`/home/gwood/cave_experiment_20261120_tunnel_continuous/right_b_goal`。-1009 仍出现 13 次，query_failures=0、candidate/guide 为空、车辆不动。因此连续性修复没有达到运行目标。

同二进制 mask-off 对照能生成轨迹并移动，但 GT 最终距 B 1.2584m、定位末端误差 1.5448m，仍是假成功。详见 `20261120_lbfgs_linesearch_finite_fallback.md`。

## Final result

**NEEDS_FIX**：数学问题已修复且静态检查通过，但运行阻塞仍在；不得宣称连续性修复解决了过洞。
