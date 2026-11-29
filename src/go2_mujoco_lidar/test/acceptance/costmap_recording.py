"""Bounded, lossless /scan and full+update costmap evidence for simulation.

Each JSONL row contains ROS CDR bytes, type, topic, header and receipt clocks.
Replay rows in sequence with deserialize_message; a full grid starts a baseline,
then apply_update patches it. Origin/size changes arrive as new full grids.
The byte budget fails the run before writing an incomplete row; no data rotates
out of a reconstruction chain. Memory holds only the latest grids and scan.
"""

import base64
from collections import Counter
import json
import time

from map_msgs.msg import OccupancyGridUpdate
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.serialization import serialize_message
from sensor_msgs.msg import LaserScan


def apply_update(grid, update):
    """Apply the publisher's row-major rectangle to its latest full baseline."""
    if (update.header.frame_id != grid.header.frame_id
            or update.x + update.width > grid.info.width
            or update.y + update.height > grid.info.height
            or len(update.data) != update.width * update.height):
        raise ValueError("costmap update does not match the full grid")
    for row in range(update.height):
        start = (update.y + row) * grid.info.width + update.x
        grid.data[start:start + update.width] = update.data[
            row * update.width:(row + 1) * update.width]
    # Humble 1.1.20 publishes update.header.stamp=0. Keep the full baseline's
    # header; event receipt clocks in the recording time the reconstructed state.


class CostmapRecording:
    def __init__(self, node, output, grids, max_bytes=512 * 1024 * 1024):
        self.node, self.grids, self.max_bytes = node, grids, max_bytes
        self.stream = (output / "costmap_scan.cdr.jsonl").open("xb")
        self.bytes = 0
        self.exhausted = False
        self.counts = Counter()
        self.last_scan = None
        self.subscriptions = [
            node.create_subscription(LaserScan, "/scan", self.scan, qos_profile_sensor_data)]
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        updates = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for name in ("global_costmap", "local_costmap"):
            self.subscriptions += [
                node.create_subscription(
                    OccupancyGrid, f"/{name}/costmap",
                    lambda m, key=name: self.full(key, m), durable),
                node.create_subscription(
                    OccupancyGridUpdate, f"/{name}/costmap_updates",
                    lambda m, key=name: self.update(key, m), updates)]

    def record(self, topic, message, message_type):
        # The first overflow fails the run. Teardown must still be able to pump
        # ROS callbacks while shutting down owned nodes and their clock source.
        if self.exhausted:
            return
        row = {
            "sequence": sum(self.counts.values()),
            "topic": topic, "type": message_type, "encoding": "ros2-cdr-base64",
            "stamp": [message.header.stamp.sec, message.header.stamp.nanosec],
            "frame": message.header.frame_id,
            "received_steady_ns": time.monotonic_ns(),
            "received_sim_ns": self.node.get_clock().now().nanoseconds,
            "cdr": base64.b64encode(serialize_message(message)).decode("ascii"),
        }
        data = (json.dumps(row, separators=(",", ":")) + "\n").encode()
        if self.bytes + len(data) > self.max_bytes:
            self.exhausted = True
            raise RuntimeError(f"costmap/scan recording byte budget exhausted: {self.max_bytes}")
        self.stream.write(data)
        self.stream.flush()
        self.bytes += len(data)
        self.counts[topic] += 1

    def full(self, name, message):
        self.record(f"/{name}/costmap", message, "nav_msgs/msg/OccupancyGrid")
        self.grids[name] = message

    def update(self, name, message):
        self.record(f"/{name}/costmap_updates", message, "map_msgs/msg/OccupancyGridUpdate")
        # Preserve even an update received before the first durable full grid.
        # Such a prefix has no baseline; replay starts at the first full row.
        if name in self.grids:
            apply_update(self.grids[name], message)

    def scan(self, message):
        self.record("/scan", message, "sensor_msgs/msg/LaserScan")
        self.last_scan = message

    def close(self):
        self.stream.close()
        return {"bytes": self.bytes, "max_bytes": self.max_bytes,
                "exhausted": self.exhausted, "counts": dict(self.counts)}
