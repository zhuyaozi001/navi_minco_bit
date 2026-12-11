# 洞穴实验报告：right_b_goal

问题：洞穴在运行时究竟被分类为墙，还是分类放行后被 ESDF/定位/规划其他环节拒绝？

本报告评估数据采集与分类证据，不把 action 成功单独视为物理过洞。

- 动作状态：`TIMEOUT`（仅诊断上下文）
- 样本行数：122
- 定位数据：`VALID`；无效样本 0；原因 `{}`
- 已收到话题：`confidence, dynamic_mask, field, gt, height, imu_filtered, imu_raw, lidar, mask, occupancy_ratio, odom, reason, type`

| 探针 | 分类计数 | OCCUPIED 判因 | H 中位数(m) | ESDF min/median/max(m) | 放行但净距不足样本 | 观察结论 |
|---|---|---|---:|---|---:|---|
| A | `{"FREE": 35, "PASSABLE": 16, "None": 10}` | `{}` | 0.000 | 0.100/0.224/3.560 | 28 | 分类放行，但存在 ESDF 净距不足 |
| B | `{"UNKNOWN": 42, "None": 10, "FREE": 9}` | `{}` | nan | 0.403/1.142/2.463 | 0 | 数据不足或存在 UNKNOWN/越界样本 |

## 洞口穿越（GZ 真值）

完整穿越要求依次穿过入口确认面、洞口门线和出口确认面，且交点均在门线宽度内。

| 洞 | 入口穿越 正/反 | 完整穿越 正/反 | 进入后退回 | 首次门线穿越时间(s) |
|---|---:|---:|---:|---:|
| A | 1/1 | 1/0 | 0 | 14.802 |
| B | 0/0 | 0/0 | 0 | — |
| C | 0/0 | 0/0 | 0 | — |

## 运行健康与日志

```json
{
  "localization_valid": true,
  "localization_invalid_samples": 0,
  "max_abs_tf_lio_skew_ms": 0.0,
  "anchor_error": {
    "min": 0.002213342953867637,
    "median": 1.3977021365843265,
    "max": 5.447184393115289,
    "samples": 122
  },
  "gt_z": {
    "min": -0.05773186138188027,
    "median": -0.03989691785763158,
    "max": 0.15546157525280563,
    "samples": 122
  },
  "log_counts": {
    "smac_open_exhausted": 175,
    "smac_not_traversable": 0,
    "odom_timeout": 0,
    "trajectory_validation_failed": 80,
    "rog_query_failed": 0,
    "process_died": 0
  }
}
```
