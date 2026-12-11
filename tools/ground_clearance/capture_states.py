"""Capture raw occupied and unknown voxels together for offline inspection."""
import json
import os
import time
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2

OUT = Path(os.environ["CAPTURE_OUT"])
BOUNDS = (1.3, 2.3, 0.0, 1.1, -0.5, 0.5)  # camera_init, A opening


def timestamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def xyz(msg):
    offsets = {f.name: f.offset for f in msg.fields}
    dtype = np.dtype({"names": ["x", "y", "z"], "formats": ["<f4"] * 3,
                      "offsets": [offsets[k] for k in ("x", "y", "z")],
                      "itemsize": msg.point_step})
    data = np.frombuffer(msg.data, dtype=dtype)
    p = np.column_stack([data[k] for k in ("x", "y", "z")])
    return p[(p[:, 0] >= BOUNDS[0]) & (p[:, 0] <= BOUNDS[1]) &
             (p[:, 1] >= BOUNDS[2]) & (p[:, 1] <= BOUNDS[3]) &
             (p[:, 2] >= BOUNDS[4]) & (p[:, 2] <= BOUNDS[5])]


class Capture(Node):
    def __init__(self):
        super().__init__("ground_clearance_capture")
        self.latest = {}
        self.by_stamp = {}
        for name, topic, typ in (("occupied", "/rog_map/raw_occupied", PointCloud2),
                                 ("unknown", "/rog_map/unknown", PointCloud2),
                                 ("type", "/rog_map/layer_type", OccupancyGrid),
                                 ("odom", "/aft_mapped_to_init", Odometry)):
            self.create_subscription(typ, topic, lambda msg, n=name: self.receive(n, msg),
                                     qos_profile_sensor_data)

    def receive(self, name, msg):
        self.latest[name] = msg
        if name == "odom":
            return
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        self.by_stamp.setdefault(stamp, {})[name] = msg
        for key in sorted(self.by_stamp)[:-5]:
            del self.by_stamp[key]


def main():
    rclpy.init()
    node = Capture()
    start = time.monotonic()
    saved = 0
    last_stamp = None
    try:
        while saved < 3 and time.monotonic() - start < 35:
            rclpy.spin_once(node, timeout_sec=0.1)
            if len(node.latest) != 4 or time.monotonic() - start < 2 + saved * 2:
                continue
            ready = [k for k, v in node.by_stamp.items() if len(v) == 3 and
                     (last_stamp is None or k[0] + k[1] * 1e-9 > last_stamp)]
            if not ready:
                continue
            selected = max(ready)
            d = dict(node.by_stamp[selected])
            d["odom"] = node.latest["odom"]
            stamps = {k: timestamp(v) for k, v in d.items()}
            # All three visualization messages are emitted in one callback.
            if max(stamps[k] for k in ("occupied", "unknown", "type")) - min(
                    stamps[k] for k in ("occupied", "unknown", "type")) > 1e-6:
                continue
            if last_stamp is not None and stamps["type"] <= last_stamp:
                continue
            last_stamp = stamps["type"]
            grid = d["type"]
            pos = d["odom"].pose.pose.position
            folder = OUT / f"snapshot_{saved}"
            folder.mkdir(parents=True, exist_ok=True)
            occ, unknown = xyz(d["occupied"]), xyz(d["unknown"])
            np.savez_compressed(folder / "states.npz", occupied=occ, unknown=unknown,
                                grid=np.asarray(grid.data, dtype=np.int8))
            metadata = {"stamps": stamps, "bounds": BOUNDS,
                        "frame": d["occupied"].header.frame_id,
                        "resolution": grid.info.resolution,
                        "grid_width": grid.info.width, "grid_height": grid.info.height,
                        "grid_origin": [grid.info.origin.position.x, grid.info.origin.position.y],
                        "odom_position": [pos.x, pos.y, pos.z],
                        "counts": {"occupied": len(occ), "unknown": len(unknown)}}
            (folder / "metadata.json").write_text(json.dumps(metadata, indent=2))
            print(json.dumps(metadata), flush=True)
            saved += 1
        if saved < 3:
            raise RuntimeError(f"Only {saved} synchronized snapshots captured")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
