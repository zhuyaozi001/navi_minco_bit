"""Record bounded projection grids, without expensive 3D unknown clouds."""
import json
import os
import time
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class Capture(Node):
    def __init__(self):
        super().__init__("fireline_projection_capture")
        self.latest = None
        self.clouds = {}
        self.create_subscription(OccupancyGrid, "/rog_map/layer_type", self.on_grid, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, "/rog_map/raw_occupied", self.on_cloud, qos_profile_sensor_data)

    def on_grid(self, msg):
        self.latest = msg

    def on_cloud(self, msg):
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        self.clouds[stamp] = msg
        for old in sorted(self.clouds)[:-10]:
            del self.clouds[old]


def main():
    out = Path(os.environ["CAPTURE_OUT"])
    rclpy.init()
    node = Capture()
    start, previous, count = time.monotonic(), -1, 0
    try:
        while count < 3 and time.monotonic() - start < 30:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.latest is None or time.monotonic() - start < 2 + 2 * count:
                continue
            msg = node.latest
            key = (msg.header.stamp.sec, msg.header.stamp.nanosec)
            if key not in node.clouds:
                continue
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if stamp <= previous:
                continue
            previous = stamp
            directory = out / f"projection_{count}"
            directory.mkdir(parents=True, exist_ok=True)
            np.save(directory / "grid.npy", np.asarray(msg.data, dtype=np.int8))
            cloud = node.clouds[key]
            offsets = {f.name: f.offset for f in cloud.fields}
            dtype = np.dtype({"names": ["x", "y", "z"], "formats": ["<f4"] * 3,
                              "offsets": [offsets[k] for k in ("x", "y", "z")],
                              "itemsize": cloud.point_step})
            points = np.frombuffer(cloud.data, dtype=dtype)
            xyz = np.column_stack([points[k] for k in ("x", "y", "z")])
            np.save(directory / "raw_occupied.npy", xyz)
            info = {"stamp": stamp, "frame": msg.header.frame_id, "width": msg.info.width,
                    "height": msg.info.height, "resolution": msg.info.resolution,
                    "origin": [msg.info.origin.position.x, msg.info.origin.position.y]}
            (directory / "metadata.json").write_text(json.dumps(info, indent=2))
            print(json.dumps(info), flush=True)
            count += 1
        if count < 3:
            raise RuntimeError(f"only {count} grids received")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
