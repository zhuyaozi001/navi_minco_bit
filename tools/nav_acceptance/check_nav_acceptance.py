#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""北理导航参数化验收器（无图像）——带定位漂移/假到达检测。

设计原则
--------
**硬不变量：真值只做裁判，绝不回灌导航。**

  真值（/sim/ground_truth/odom）允许被本工具读取、统计、打印、写 CSV、产出 VERDICT；
  **禁止**以任何形式发布回导航链路（不发布 initialpose / TF / goal 以外的任何量，
  不参与 costmap、不修正定位、不改变控制）。本节点除 action 目标外不产生任何导航输入，
  且 action 目标坐标来自命令行常量，不派生自真值。

**只有 Gazebo 真值是独立参考；Nav2/LIO 的位姿一律按"不可信"处理。**
因此"是否到达"不能只看 action 成功，也不能只看估计位姿，必须在三个时刻
同时成立：

  起点：估计与真值必须一致（否则整轮无效 → anchor_offset）
  过程：路径形状/航向/原地漂移必须与真值同构（否则 → path_scale / heading_drift）
  终点：动作成功 且 真值到点 且 估计误差小（否则 → false_arrival / loc_err_end）

判据（全部数值，不读截图）
--------------------------
  1) action 终态 SUCCEEDED
  2) gt_dist   = ‖GT − goal‖ ≤ --tol
  3) false_arrival = (est_dist ≤ --tol) 且 (gt_dist > --tol)      —— 雷达漂移的典型征状
  4) err_end   = ‖est − GT‖ (终点) ≤ --max-err-end
  5) scale     = path_est / path_gt，|1 − scale| ≤ --max-scale-dev（仅当 path_gt ≥ 2 m）
  6) heading   = 逐段航向差均值 ≤ --max-heading-deg（仅当 path_gt ≥ 2 m）
  7) 真值健康：|z| ≤ --gt-z-max 且 xy 在 --gt-bounds 内（否则 GT 崩坏，禁止判成功）
  8) 可选：PGM+ESDF 拒绝次数 ≤ --max-rejections（解析日志，零侵入）

退出码：0 = 全部 PASS，1 = 有阶段 FAIL，2 = 环境/参数错误。

用法见同目录 README.md。
"""

from __future__ import annotations

import argparse
import csv
import math
import os
import re
import sys
import time
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from tf2_ros import Buffer, TransformListener

# SMAC 失败日志格式（见 minco_planner/src/smac_search/smac_planner_2d_simple.cpp）
_RE_COST = re.compile(r"costmap_cost=(\d+)")
_RE_ESDF_OK = re.compile(r"esdf_ok=(\d+)")
_RE_ESDF_STATUS = re.compile(r"esdf_status=(\w+)")
_RE_ESDF_DIST = re.compile(r"esdf_dist=([-+]?\d*\.?\d+|nan|inf)")
_RE_COLLISION_DIST = re.compile(r"collision_dist=([-+]?\d*\.?\d+)")

_INSCRIBED_INFLATED_OBSTACLE = 253
_MAP_FRAME = "map"
_BASE_FRAME = "base_link"


# --------------------------------------------------------------------------- #
# 日志统计
# --------------------------------------------------------------------------- #
@dataclass
class RejectionStats:
    """一个时间窗内的规划拒绝原因计数。"""

    smac_fail: int = 0
    pgm: int = 0
    esdf: int = 0
    esdf_query_failed: int = 0
    tf_failed: int = 0
    other: int = 0
    tf_warnings: int = 0  # 其它 TF 报错（信息项，不是规划拒绝）

    def summary(self) -> str:
        return (
            f"smac_fail={self.smac_fail} pgm={self.pgm} esdf={self.esdf} "
            f"esdf_qfail={self.esdf_query_failed} tf_reject={self.tf_failed} "
            f"other={self.other} tf_warn={self.tf_warnings}"
        )


def _to_float(text: Optional[str]) -> Optional[float]:
    if text is None:
        return None
    try:
        return float(text)
    except ValueError:
        return None


def classify_log_chunk(text: str) -> RejectionStats:
    """按行分类日志。只依赖既有日志文本，属于零侵入方案。"""
    stats = RejectionStats()
    for line in text.splitlines():
        if (
            "not traversable" in line
            or "open set exhausted" in line
            or "max iterations reached" in line
        ):
            stats.smac_fail += 1
            cost = _RE_COST.search(line)
            ok = _RE_ESDF_OK.search(line)
            status = _RE_ESDF_STATUS.search(line)
            dist = _RE_ESDF_DIST.search(line)
            collision = _RE_COLLISION_DIST.search(line)

            status_name = status.group(1) if status else ""
            esdf_ok = (ok.group(1) == "1") if ok else None
            esdf_dist = _to_float(dist.group(1)) if dist else None
            collision_dist = _to_float(collision.group(1)) if collision else None
            costmap_cost = int(cost.group(1)) if cost else None

            if status_name in ("TF_FAILED", "OUT_OF_MAP"):
                stats.tf_failed += 1
            elif esdf_ok is False or esdf_dist is None or not math.isfinite(esdf_dist):
                stats.esdf_query_failed += 1
            elif costmap_cost is not None and costmap_cost >= _INSCRIBED_INFLATED_OBSTACLE:
                stats.pgm += 1
            elif (
                esdf_dist is not None
                and collision_dist is not None
                and esdf_dist < collision_dist
            ):
                stats.esdf += 1
            else:
                stats.other += 1
        elif (
            "Invalid frame ID" in line
            or "Timed out waiting for transform" in line
            or "Could not obtain transform" in line
        ):
            stats.tf_warnings += 1
    return stats


class LogTap:
    """从某个字节偏移开始读取日志文件的新增内容。"""

    def __init__(self, path: Optional[str]) -> None:
        self.path = path
        self._offset = 0
        if path:
            try:
                self._offset = os.path.getsize(path)
            except OSError as exc:
                raise SystemExit(f"--log 不可读: {path} ({exc})")

    def mark(self) -> None:
        if not self.path:
            return
        try:
            self._offset = os.path.getsize(self.path)
        except OSError:
            self._offset = 0

    def read_since_mark(self) -> str:
        if not self.path:
            return ""
        try:
            size = os.path.getsize(self.path)
            if size < self._offset:  # 日志被截断/轮转
                self._offset = 0
            with open(self.path, "r", errors="ignore") as handle:
                handle.seek(self._offset)
                chunk = handle.read()
                self._offset = handle.tell()
            return chunk
        except OSError:
            return ""


# --------------------------------------------------------------------------- #
# 真值
# --------------------------------------------------------------------------- #
@dataclass
class GroundTruth:
    x: float = math.nan
    y: float = math.nan
    z: float = math.nan
    stamp: float = 0.0
    samples: int = 0
    bad_samples: int = 0
    first_bad_reason: str = ""

    def bad_reason(self) -> str:
        return "" if self.bad_samples == 0 else (self.first_bad_reason or "gt_unhealthy")

    def check(self, z_max: float, bounds: Tuple[float, float, float, float]) -> None:
        reason = ""
        for value, name in ((self.x, "x"), (self.y, "y"), (self.z, "z")):
            if not math.isfinite(value):
                reason = f"nonfinite_{name}"
                break
        if not reason:
            x_min, x_max, y_min, y_max = bounds
            if abs(self.z) > z_max:
                reason = f"z_out_of_range({self.z:.1f})"
            elif not (x_min <= self.x <= x_max):
                reason = f"x_out_of_range({self.x:.1f})"
            elif not (y_min <= self.y <= y_max):
                reason = f"y_out_of_range({self.y:.1f})"
        if reason:
            self.bad_samples += 1
            if not self.first_bad_reason:
                self.first_bad_reason = reason


# --------------------------------------------------------------------------- #
# 漂移跟踪
# --------------------------------------------------------------------------- #
@dataclass
class DriftTracker:
    """逐样本累积"估计 vs 真值"的差异统计。"""

    errs: List[float] = field(default_factory=list)
    gt_path: float = 0.0
    est_path: float = 0.0
    heading_diffs: List[float] = field(default_factory=list)
    jump_count: int = 0
    stationary_drift: float = 0.0
    est_invalid_samples: int = 0
    samples: int = 0
    _prev_gt: Optional[Tuple[float, float]] = None
    _prev_est: Optional[Tuple[float, float]] = None
    _prev_err: Optional[float] = None

    def add(
        self,
        gt: Tuple[float, float],
        est: Optional[Tuple[float, float]],
        jump_threshold: float = 0.5,
    ) -> None:
        self.samples += 1
        if not all(math.isfinite(v) for v in gt):
            # 真值非法时该样本不参与任何统计（否则 NaN 会污染 path/err 累计量）
            return
        if est is None or not all(math.isfinite(v) for v in est):
            self.est_invalid_samples += 1
            self._prev_gt = gt
            self._prev_est = None
            self._prev_err = None
            return

        err = math.hypot(est[0] - gt[0], est[1] - gt[1])
        if self._prev_err is not None and abs(err - self._prev_err) > jump_threshold:
            self.jump_count += 1
        self._prev_err = err
        if math.isfinite(err):
            self.errs.append(err)

        if self._prev_gt is not None and self._prev_est is not None:
            dgx, dgy = gt[0] - self._prev_gt[0], gt[1] - self._prev_gt[1]
            dex, dey = est[0] - self._prev_est[0], est[1] - self._prev_est[1]
            dg = math.hypot(dgx, dgy)
            de = math.hypot(dex, dey)
            self.gt_path += dg
            self.est_path += de
            if dg < 0.01 and de > 0.05:
                self.stationary_drift += de
            if dg > 0.02 and de > 0.02:
                diff = math.atan2(dgy, dgx) - math.atan2(dey, dex)
                self.heading_diffs.append(math.atan2(math.sin(diff), math.cos(diff)))

        self._prev_gt = gt
        self._prev_est = est

    # --- 汇总 ---
    def err_start(self) -> float:
        return self.errs[0] if self.errs else math.nan

    def err_end(self) -> float:
        return self.errs[-1] if self.errs else math.nan

    def err_max(self) -> float:
        return max(self.errs) if self.errs else math.nan

    def err_rms(self) -> float:
        return math.sqrt(sum(e * e for e in self.errs) / len(self.errs)) if self.errs else math.nan

    def scale(self) -> float:
        if self.gt_path < 2.0 or self.est_path <= 0.0:
            return math.nan
        return self.est_path / self.gt_path

    def heading_deg(self) -> float:
        if not self.heading_diffs:
            return math.nan
        sx = sum(math.sin(a) for a in self.heading_diffs)
        cx = sum(math.cos(a) for a in self.heading_diffs)
        return math.degrees(math.atan2(sx, cx))

    def summary(self) -> str:
        def fmt(value: float) -> str:
            return "nan" if not math.isfinite(value) else f"{value:.3f}"

        return (
            f"err_start={fmt(self.err_start())} err_end={fmt(self.err_end())} "
            f"err_max={fmt(self.err_max())} err_rms={fmt(self.err_rms())} "
            f"path_gt={self.gt_path:.2f} path_est={self.est_path:.2f} "
            f"scale={fmt(self.scale())} heading_deg={fmt(self.heading_deg())} "
            f"jumps={self.jump_count} stationary_drift={self.stationary_drift:.3f} "
            f"est_invalid={self.est_invalid_samples}"
        )


# --------------------------------------------------------------------------- #
# 阶段
# --------------------------------------------------------------------------- #
@dataclass
class StageSpec:
    label: str
    x: float
    y: float
    yaw: float = 0.0


@dataclass
class StageOutcome:
    label: str
    passed: bool = False
    reason: str = ""
    timed_out: bool = False
    action_status: str = "UNKNOWN"
    final_distance: float = math.inf
    est_final_distance: float = math.inf
    min_distance: float = math.inf
    elapsed_sec: float = 0.0
    tracker: DriftTracker = field(default_factory=DriftTracker)
    rejections: RejectionStats = field(default_factory=RejectionStats)


def parse_goals(text: str) -> List[StageSpec]:
    specs: List[StageSpec] = []
    for raw in text.split(";"):
        item = raw.strip()
        if not item:
            continue
        label = ""
        if ":" in item:
            label, item = item.split(":", 1)
            label = label.strip()
        parts = [p for p in item.replace(",", " ").split() if p]
        if len(parts) < 2:
            raise SystemExit(f"目标格式错误: {raw!r}（应为 label:x,y[,yaw]）")
        x, y = float(parts[0]), float(parts[1])
        yaw = float(parts[2]) if len(parts) >= 3 else 0.0
        specs.append(StageSpec(label or f"G{len(specs)}", x, y, yaw))
    if not specs:
        raise SystemExit("--goals 为空")
    return specs


def make_pose(nav: BasicNavigator, spec: StageSpec) -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = _MAP_FRAME
    pose.header.stamp = nav.get_clock().now().to_msg()
    pose.pose.position.x = spec.x
    pose.pose.position.y = spec.y
    pose.pose.position.z = 0.0
    pose.pose.orientation.z = math.sin(spec.yaw / 2.0)
    pose.pose.orientation.w = math.cos(spec.yaw / 2.0)
    return pose


def lookup_est(tf_buffer: Buffer) -> Optional[Tuple[float, float]]:
    """估计位姿 = TF map -> base_link（与 Nav2 使用的位姿同源）。"""
    try:
        tr = tf_buffer.lookup_transform(_MAP_FRAME, _BASE_FRAME, rclpy.time.Time())
    except Exception:  # noqa: BLE001 - TF 未就绪属正常启动态
        return None
    t = tr.transform.translation
    if not (math.isfinite(t.x) and math.isfinite(t.y)):
        return None
    return (t.x, t.y)


def distance_to(x: float, y: float, spec: StageSpec) -> float:
    if not (math.isfinite(x) and math.isfinite(y)):
        return math.inf
    return math.hypot(x - spec.x, y - spec.y)


def run_stage(
    nav: BasicNavigator,
    gt: GroundTruth,
    tf_buffer: Buffer,
    tap: LogTap,
    spec: StageSpec,
    args: argparse.Namespace,
) -> StageOutcome:
    outcome = StageOutcome(label=spec.label)
    tracker = outcome.tracker
    tap.mark()
    started = time.monotonic()

    nav.get_logger().info(
        f"[{spec.label}] send goal=({spec.x:.3f},{spec.y:.3f}) tol={args.tol:.2f} "
        f"gt=({gt.x:.3f},{gt.y:.3f})"
    )
    if not nav.goToPose(make_pose(nav, spec)):
        outcome.reason = "goal_rejected"
        outcome.elapsed_sec = time.monotonic() - started
        outcome.rejections = classify_log_chunk(tap.read_since_mark())
        return outcome

    timed_out = False
    while True:
        est = lookup_est(tf_buffer)
        tracker.add((gt.x, gt.y), est, jump_threshold=args.max_jump)
        outcome.min_distance = min(outcome.min_distance, distance_to(gt.x, gt.y, spec))
        if nav.isTaskComplete():
            break
        if time.monotonic() - started > args.timeout:
            timed_out = True
            nav.cancelTask()
            break

    outcome.elapsed_sec = time.monotonic() - started
    outcome.timed_out = timed_out
    outcome.action_status = str(nav.getResult()).split(".")[-1]

    # 动作结束后继续采样一段时间，避免用旧样本判定终点
    settle_deadline = time.monotonic() + max(0.0, args.settle)
    while time.monotonic() < settle_deadline:
        rclpy.spin_once(nav, timeout_sec=0.05)
        tracker.add((gt.x, gt.y), lookup_est(tf_buffer), jump_threshold=args.max_jump)

    outcome.final_distance = distance_to(gt.x, gt.y, spec)
    outcome.min_distance = min(outcome.min_distance, outcome.final_distance)
    est = lookup_est(tf_buffer)
    outcome.est_final_distance = (
        distance_to(est[0], est[1], spec) if est is not None else math.nan
    )
    outcome.rejections = classify_log_chunk(tap.read_since_mark())

    outcome.passed, outcome.reason = judge(outcome, gt, spec, args)
    return outcome


def judge(
    outcome: StageOutcome,
    gt: GroundTruth,
    spec: StageSpec,
    args: argparse.Namespace,
) -> Tuple[bool, str]:
    """判定顺序即"最可能的误判"的排查顺序。"""
    tracker = outcome.tracker

    if outcome.timed_out:
        return False, f"timeout(d={outcome.final_distance:.2f})"

    if outcome.action_status != TaskResult.SUCCEEDED.name:
        return False, f"action_{outcome.action_status}"

    gt_bad = gt.bad_reason()
    if gt_bad:
        return False, f"gt_unhealthy:{gt_bad}"

    # 1) 假到达：估计说到了，真值没到 —— 雷达漂移的典型征状
    if (
        math.isfinite(outcome.est_final_distance)
        and outcome.est_final_distance <= args.tol
        and outcome.final_distance > args.tol
    ):
        return False, (
            f"false_arrival(est_d={outcome.est_final_distance:.2f}"
            f",gt_d={outcome.final_distance:.2f})"
        )

    # 2) 物理到达
    if outcome.final_distance > args.tol:
        return False, f"distance({outcome.final_distance:.2f}>{args.tol:.2f})"

    # 3) 终点定位误差
    err_end = tracker.err_end()
    if math.isfinite(err_end) and err_end > args.max_err_end:
        return False, f"loc_err_end({err_end:.2f}>{args.max_err_end:.2f})"

    # 4) 比例失真（仅有足够路程时才判，短路径噪声大）
    scale = tracker.scale()
    if math.isfinite(scale) and abs(1.0 - scale) > args.max_scale_dev:
        return False, f"path_scale({scale:.2f})"

    # 5) 航向漂移
    heading = tracker.heading_deg()
    if math.isfinite(heading) and abs(heading) > args.max_heading_deg:
        return False, f"heading_drift({heading:.1f}deg)"

    # 6) 原地漂移
    if tracker.stationary_drift > args.max_stationary_drift:
        return False, f"stationary_drift({tracker.stationary_drift:.2f})"

    # 7) 定位跳变
    if tracker.jump_count > args.max_jumps:
        return False, f"loc_jumps({tracker.jump_count})"

    # 8) 估计位姿长期不可用
    if tracker.samples > 0 and tracker.est_invalid_samples > args.max_est_invalid_ratio * tracker.samples:
        return False, f"est_invalid({tracker.est_invalid_samples}/{tracker.samples})"

    # 9) 规划拒绝次数（可选）
    if args.max_rejections >= 0 and (
        outcome.rejections.pgm + outcome.rejections.esdf > args.max_rejections
    ):
        return False, (
            f"rejections({outcome.rejections.pgm + outcome.rejections.esdf}"
            f">{args.max_rejections})"
        )

    return True, ""


def write_csv(path: str, rows: List[Tuple[float, float, float, float]]) -> None:
    try:
        with open(path, "w", newline="") as handle:
            writer = csv.writer(handle)
            writer.writerow(["t", "x", "y", "z"])
            for row in rows:
                writer.writerow([f"{v:.4f}" for v in row])
    except OSError as exc:
        print(f"[warn] 无法写入 {path}: {exc}", file=sys.stderr)


# --------------------------------------------------------------------------- #
# main
# --------------------------------------------------------------------------- #
def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        description="北理导航参数化验收（无图像）：action + 真值 + 漂移/假到达检测",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    ap.add_argument(
        "--goals",
        default="A:12.9679,14.1371",
        help='分号分隔，形如 "A:12.9679,14.1371; B:14.2218,14.8793,0.0"',
    )
    ap.add_argument("--tol", type=float, default=0.35, help="真值到点距离门限 [m]")
    ap.add_argument("--timeout", type=float, default=120.0, help="单阶段超时 [s]")
    ap.add_argument("--settle", type=float, default=1.0, help="动作结束后继续采样 [s]")

    ap.add_argument("--gt-topic", default="/sim/ground_truth/odom")
    ap.add_argument("--gt-z-max", type=float, default=5.0, help="真值 |z| 健康上限 [m]")
    ap.add_argument(
        "--gt-bounds", default="0,29.15,0,16.2", help="真值 xy 健康包络 x_min,x_max,y_min,y_max"
    )

    ap.add_argument("--max-err-end", type=float, default=0.30, help="终点 估计-真值 误差上限 [m]")
    ap.add_argument("--max-err-start", type=float, default=0.30, help="起点锚定误差上限 [m]")
    ap.add_argument(
        "--max-scale-dev", type=float, default=0.10, help="路程比 |1-scale| 上限（path_gt≥2m 时生效）"
    )
    ap.add_argument("--max-heading-deg", type=float, default=10.0, help="航向漂移上限 [deg]")
    ap.add_argument("--max-stationary-drift", type=float, default=0.30, help="原地漂移累计上限 [m]")
    ap.add_argument("--max-jumps", type=int, default=0, help="允许的定位跳变次数")
    ap.add_argument("--max-jump", type=float, default=0.5, help="单步误差突变判定阈值 [m]")
    ap.add_argument(
        "--max-est-invalid-ratio", type=float, default=0.30, help="估计位姿不可用样本占比上限"
    )

    ap.add_argument("--log", default="", help="规划器日志文件；留空则不统计拒绝原因")
    ap.add_argument("--out", default="/tmp/nav_acceptance", help="CSV 输出目录")
    ap.add_argument(
        "--max-rejections", type=int, default=-1, help="PGM+ESDF 拒绝次数上限；-1 = 只统计"
    )
    ap.add_argument(
        "--no-anchor-check", action="store_true", help="跳过起点锚定误差拦截（不推荐）"
    )
    ap.add_argument(
        "--no-gating", action="store_true", help="某阶段失败后仍继续发送后续阶段"
    )
    return ap


def main() -> int:
    args = build_parser().parse_args()
    try:
        bounds = tuple(float(v) for v in args.gt_bounds.replace(" ", "").split(","))
        if len(bounds) != 4:
            raise ValueError("需要 4 个数")
    except ValueError as exc:
        print(f"--gt-bounds 解析失败: {exc}", file=sys.stderr)
        return 2
    if args.tol <= 0.0:
        print("--tol 必须为正", file=sys.stderr)
        return 2

    specs = parse_goals(args.goals)
    tap = LogTap(args.log or None)
    os.makedirs(args.out, exist_ok=True)

    rclpy.init()
    nav = BasicNavigator(node_name="nav_acceptance")
    tf_buffer = Buffer()
    TransformListener(tf_buffer, nav, spin_thread=False)

    gt = GroundTruth()
    rows: List[Tuple[float, float, float, float]] = []

    def on_ground_truth(msg: Odometry) -> None:
        pos = msg.pose.pose.position
        gt.x, gt.y, gt.z = pos.x, pos.y, pos.z
        gt.stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        gt.samples += 1
        gt.check(args.gt_z_max, bounds)  # type: ignore[arg-type]
        rows.append((gt.stamp, gt.x, gt.y, gt.z))

    nav.create_subscription(Odometry, args.gt_topic, on_ground_truth, 20)
    # 显式声明用途边界：真值仅用于判定，本节点不向导航发布任何真值派生量。
    nav.get_logger().info(
        f"[eval-only] {args.gt_topic} 仅用于评判；"
        "本节点不发布 initialpose/TF/真值派生量，不参与定位与 costmap"
    )

    try:
        if not nav.nav_to_pose_client.wait_for_server(timeout_sec=20.0):
            print("navigate_to_pose action server 不可用", file=sys.stderr)
            return 2

        # 预热：至少一帧真值 + 一次有效 TF，否则无法做"三方一致"判定
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            rclpy.spin_once(nav, timeout_sec=0.1)
            if gt.samples > 0 and lookup_est(tf_buffer) is not None:
                break
        if gt.samples == 0:
            print(f"{args.gt_topic} 无数据，无法做真值验收", file=sys.stderr)
            return 2

        est0 = lookup_est(tf_buffer)
        if est0 is None:
            print(f"TF {_MAP_FRAME}->{_BASE_FRAME} 不可用，无法做漂移检测", file=sys.stderr)
            return 2

        anchor_err = math.hypot(est0[0] - gt.x, est0[1] - gt.y)
        print(
            f"PREFLIGHT: gt=({gt.x:.3f},{gt.y:.3f}) est=({est0[0]:.3f},{est0[1]:.3f}) "
            f"anchor_err={anchor_err:.3f}m"
        )
        if anchor_err > args.max_err_start and not args.no_anchor_check:
            print(
                f"VERDICT=FAIL reason=anchor_offset({anchor_err:.2f}>{args.max_err_start:.2f}) "
                f"—— 起点定位即失真，本轮任何到达结论都不成立"
            )
            return 1

        outcomes: List[StageOutcome] = []
        for spec in specs:
            outcome = run_stage(nav, gt, tf_buffer, tap, spec, args)
            tmp = os.path.join(args.out, f"{spec.label}_gt.csv")
            write_csv(tmp, rows)
            rows.clear()
            outcomes.append(outcome)

            print(
                f"STAGE {spec.label}: action={outcome.action_status} "
                f"gt_dist={outcome.final_distance:.3f} est_dist={outcome.est_final_distance:.3f} "
                f"min_gt_dist={outcome.min_distance:.3f} elapsed={outcome.elapsed_sec:.1f}s"
            )
            print(f"          drift: {outcome.tracker.summary()}")
            print(f"          rejections: {outcome.rejections.summary()}")
            print(
                f"          -> {'PASS' if outcome.passed else 'FAIL'}"
                + (f" reason={outcome.reason}" if outcome.reason else "")
            )

            if not outcome.passed and not args.no_gating:
                print(f"STAGE {spec.label} 失败，按门控不再发送后续阶段")
                break

        all_passed = len(outcomes) == len(specs) and all(o.passed for o in outcomes)
        if all_passed:
            print(f"VERDICT=PASS stages={len(outcomes)} out={args.out}")
            return 0
        failed = [o for o in outcomes if not o.passed]
        detail = "; ".join(f"{o.label}:{o.reason}" for o in failed) or "incomplete"
        print(f"VERDICT=FAIL reason={detail} out={args.out}")
        return 1
    finally:
        nav.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
