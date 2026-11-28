#!/usr/bin/env python3
"""Pose tracker: ground truth vs estimated localization, CSV + plots.

数据源:
  真值: /sim/ground_truth/odom (gazebo OdometryPublisher 桥接)
  估计: TF map -> base_link (map->pcd_map 静态 + pcd_map->camera_init GICP + camera_init->base_link LIO)

用法:
  python3 pose_tracker.py --out /tmp/exp1 --rate 20
  python3 pose_tracker.py --out /tmp/exp2 --goals "18.5,12.0,0; 22,6,0" --goal-tol 0.35 --goal-timeout 120
产物: <out>/track.csv, <out>/track.png (轨迹+误差曲线), 标准输出实时摘要
"""
import argparse
import math
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped
import tf2_ros


def yaw_of(q):
    return __import__("math").atan2(2.0 * (q.w * q.z + q.x * q.y),
                                    1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class PoseTracker(Node):
    def __init__(self, args):
        super().__init__("pose_tracker")
        self.args = args
        self.truth = None          # (x, y, yaw)
        self.est = None            # (x, y, yaw, stamp)
        self.rows = []
        self.events = []           # (t, label)
        self.goals = []
        self.goal_idx = 0
        self.goal_sent_time = None
        self.tf_buf = tf2_ros.Buffer(cache_time=rclpy.duration.Duration(seconds=30.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buf, self)
        self.create_subscription(Odometry, "/sim/ground_truth/odom", self.on_truth, 10)
        self.goal_pub = self.create_publisher(PoseStamped, "/goal_pose", 10)
        self.create_subscription(PoseStamped, "/goal_pose", self.on_goal, 10)
        self.t0 = None
        self.create_timer(1.0 / args.rate, self.tick)
        if args.goals:
            for part in args.goals.split(";"):
                x, y, yaw = [float(v) for v in part.split(",")]
                self.goals.append((x, y, yaw))
        self.last_print = 0.0

    def now_sim(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_truth(self, msg: Odometry):
        self.truth = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                      yaw_of(msg.pose.pose.orientation))

    def on_goal(self, msg: PoseStamped):
        self.events.append((self.now_sim(),
                            f"goal {msg.pose.position.x:.2f},{msg.pose.position.y:.2f}"))

    def lookup_est(self):
        try:
            t = self.tf_buf.lookup_transform("map", "base_link", Time())
            return (t.transform.translation.x, t.transform.translation.y,
                    yaw_of(t.transform.rotation),
                    t.header.stamp.sec + t.header.stamp.nanosec * 1e-9)
        except Exception:
            return None

    def tick(self):
        t = self.now_sim()
        if self.t0 is None:
            self.t0 = t
        est = self.lookup_est()
        est_valid = 0
        ex = ey = eyaw = math.nan
        pos_err = yaw_err = math.nan
        if est is not None:
            ex, ey, eyaw, estamp = est
            if abs(t - estamp) < 1.0:
                est_valid = 1
            if self.truth is not None:
                pos_err = math.hypot(ex - self.truth[0], ey - self.truth[1])
                yaw_err = abs(math.atan2(math.sin(eyaw - self.truth[2]),
                                         math.cos(eyaw - self.truth[2])))
        tx = ty = tyaw = math.nan
        if self.truth is not None:
            tx, ty, tyaw = self.truth
        self.rows.append((t, tx, ty, tyaw, ex, ey, eyaw, est_valid, pos_err, yaw_err))

        # goal sequence
        if self.goals and self.goal_idx < len(self.goals):
            if self.goal_sent_time is None:
                self.send_goal(self.goals[self.goal_idx])
            elif self.truth is not None:
                gx, gy, _ = self.goals[self.goal_idx]
                dist = math.hypot(self.truth[0] - gx, self.truth[1] - gy)
                if dist < self.args.goal_tol:
                    self.events.append((t, f"reached goal{self.goal_idx} d={dist:.2f}"))
                    self.goal_idx += 1
                    self.goal_sent_time = None
                elif t - self.goal_sent_time > self.args.goal_timeout:
                    self.events.append((t, f"timeout goal{self.goal_idx} d={dist:.2f}"))
                    self.goal_idx += 1
                    self.goal_sent_time = None

        if t - self.last_print > 2.0:
            self.last_print = t
            if self.truth is not None:
                es = f"est=({ex:.2f},{ey:.2f}) err={pos_err:.3f}m/{math.degrees(yaw_err):.1f}deg" \
                    if est_valid else "est=INVALID"
                print(f"[{t - self.t0:7.1f}s] true=({tx:6.2f},{ty:6.2f},{math.degrees(tyaw):7.1f}) {es}",
                      flush=True)

        if self.args.duration > 0 and t - self.t0 > self.args.duration:
            raise SystemExit

    def send_goal(self, g):
        msg = PoseStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = g[0], g[1]
        msg.pose.orientation.z = math.sin(g[2] / 2.0)
        msg.pose.orientation.w = math.cos(g[2] / 2.0)
        for _ in range(3):
            self.goal_pub.publish(msg)
        self.goal_sent_time = self.now_sim()
        print(f"sent goal{self.goal_idx}: ({g[0]}, {g[1]}, {g[2]})", flush=True)

    def finish(self):
        os.makedirs(self.args.out, exist_ok=True)
        csv_path = os.path.join(self.args.out, "track.csv")
        with open(csv_path, "w") as f:
            f.write("t,true_x,true_y,true_yaw,est_x,est_y,est_yaw,est_valid,pos_err,yaw_err\n")
            for r in self.rows:
                f.write(",".join(f"{v:.4f}" for v in r) + "\n")
            for et, label in self.events:
                f.write(f"# EVENT {et:.2f} {label}\n")
        print(f"csv: {csv_path} ({len(self.rows)} rows)")
        if self.args.plot:
            self.plot(csv_path)

    def plot(self, csv_path):
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        ts = [r[0] - self.t0 for r in self.rows]
        tx = [r[1] for r in self.rows]
        ty = [r[2] for r in self.rows]
        ex = [r[4] for r in self.rows]
        ey = [r[5] for r in self.rows]
        valid = [r[7] for r in self.rows]
        perr = [r[8] for r in self.rows]
        yerr = [math.degrees(r[9]) for r in self.rows]
        fig, axes = plt.subplots(1, 3, figsize=(18, 5))
        axes[0].plot(tx, ty, "g-", lw=1.5, label="truth")
        exv = [e if v else math.nan for e, v in zip(ex, valid)]
        eyv = [e if v else math.nan for e, v in zip(ey, valid)]
        axes[0].plot(exv, eyv, "r--", lw=1, label="est")
        axes[0].set_aspect("equal")
        axes[0].legend(); axes[0].set_title("trajectory"); axes[0].grid(alpha=0.3)
        axes[1].plot(ts, perr, lw=1)
        axes[1].set_title("pos err (m)"); axes[1].grid(alpha=0.3)
        axes[2].plot(ts, yerr, lw=1)
        axes[2].set_title("yaw err (deg)"); axes[2].grid(alpha=0.3)
        png = os.path.join(self.args.out, "track.png")
        plt.tight_layout(); plt.savefig(png, dpi=110)
        print(f"plot: {png}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="/tmp/pose_track")
    ap.add_argument("--rate", type=float, default=20.0)
    ap.add_argument("--duration", type=float, default=0.0, help="0 = until Ctrl+C")
    ap.add_argument("--goals", default="", help='比如 "18.5,12.0,0; 22,6,0"')
    ap.add_argument("--goal-tol", type=float, default=0.35)
    ap.add_argument("--goal-timeout", type=float, default=120.0)
    ap.add_argument("--plot", action="store_true", default=True)
    args = ap.parse_args()
    rclpy.init()
    node = PoseTracker(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    node.finish()


if __name__ == "__main__":
    main()
