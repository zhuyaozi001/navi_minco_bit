# 洞穴实验报告：open_space

问题：真实包络校验接入后，正式节点能否在开阔地完成位置+yaw轨迹优化、硬校验、发布与跟踪？

本报告评估数据采集与分类证据，不把 action 成功单独视为物理过洞。

- 动作状态：`TIMEOUT`（仅诊断上下文）
- 样本行数：106
- 定位数据：`VALID`；无效样本 0；原因 `{}`
- 已收到话题：`confidence, dynamic_mask, field, gt, height, imu_filtered, imu_raw, lidar, mask, occupancy_ratio, odom, reason, type`

| 探针 | 分类计数 | OCCUPIED 判因 | H 中位数(m) | ESDF min/median/max(m) | 放行但净距不足样本 | 观察结论 |
|---|---|---|---:|---|---:|---|
| START | `{"FREE": 53}` | `{}` | nan | 0.350/1.458/1.460 | 0 | 分类持续放行，且未观察到 ESDF 低于门限 |
| GOAL | `{"FREE": 53}` | `{}` | nan | 0.381/1.055/1.055 | 0 | 分类持续放行，且未观察到 ESDF 低于门限 |

## 洞口穿越（GZ 真值）

完整穿越要求依次穿过入口确认面、洞口门线和出口确认面，且交点均在门线宽度内。

| 洞 | 入口穿越 正/反 | 完整穿越 正/反 | 进入后退回 | 首次门线穿越时间(s) |
|---|---:|---:|---:|---:|
| A | 0/0 | 0/0 | 0 | — |
| B | 0/0 | 0/0 | 0 | — |
| C | 0/0 | 0/0 | 0 | — |

## 运行健康与日志

```json
{
  "localization_valid": true,
  "localization_invalid_samples": 0,
  "max_abs_tf_lio_skew_ms": 0.0,
  "anchor_error": {
    "min": 0.004010815623286769,
    "median": 0.01878475292790397,
    "max": 0.07418493775413694,
    "samples": 106
  },
  "gt_z": {
    "min": -0.057293298524410424,
    "median": -0.05729251518569109,
    "max": -0.05729250145831591,
    "samples": 106
  },
  "log_counts": {
    "smac_open_exhausted": 0,
    "smac_not_traversable": 0,
    "odom_timeout": 0,
    "trajectory_validation_failed": 408,
    "rog_query_failed": 0,
    "process_died": 0
  }
}
```
