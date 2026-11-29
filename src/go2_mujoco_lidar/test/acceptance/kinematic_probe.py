"""Fresh-session SIM-ONLY velocity/zero/sensor/contact validation, before G04-K."""
import bisect
import math
import struct
import xml.etree.ElementTree as ET


CASES = {f"vx{int(v*100):02}": (v, 0., 0.) for v in (.05, .1, .2, .3)}
CASES.update({f"wz{int(v*100):02}": (0., 0., v) for v in (.05, .1, .2, .4)})
CASES.update(arc=(.1, .05, .2), wall=(0., -.2, 0.), wall_oblique=(.05, -.2, 0.))
WALL_CASES = ("wall", "wall_oblique")
WALL_GEOM = "south_band_mid"  # Partition bounding P06 near S09, north surface y=-2.34.

# Instrument tolerances: noiseless raycast, half of the 0.05 m map cell.
WALL_RESIDUAL_M = .025
SELF_HALF_BOX_M = (.42+.05, .42+.05, .50+.05)


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def delta(a, b):
    return math.atan2(math.sin(a-b), math.cos(a-b))


def pose(row):
    q = [float(row[k]) for k in ("qw", "qx", "qy", "qz")]
    return [float(row["sim_time"]), float(row["x"]), float(row["y"]),
            float(row["z"]), math.atan2(2*(q[0]*q[3]+q[1]*q[2]),
                                       1-2*(q[2]*q[2]+q[3]*q[3]))]


def tracking(rows, command, start, end):
    points = [pose(r) for r in rows if start <= float(r["sim_time"]) <= end]
    if len(points) < 3 or points[-1][0]-points[0][0] < 3.9:
        return {"passed": False, "missing": "less than 3.9 s of steady GT"}
    total = [0., 0., 0.]
    for a, b in zip(points, points[1:]):
        angle = a[4]+delta(b[4], a[4])/2
        dx, dy = b[1]-a[1], b[2]-a[2]
        total[0] += math.cos(angle)*dx+math.sin(angle)*dy
        total[1] += -math.sin(angle)*dx+math.cos(angle)*dy
        total[2] += delta(b[4], a[4])
    measured = [v/(points[-1][0]-points[0][0]) for v in total]
    errors = [abs(actual-wanted)/abs(wanted) if wanted else None
              for actual, wanted in zip(measured, command)]
    return {"command": command, "measured": measured, "relative_errors": errors,
            "passed": all(math.isfinite(v) for v in measured)
            and all(e is None or e < .05 for e in errors)}


def zero_drift(rows, start, end):
    points = [pose(r) for r in rows if start <= float(r["sim_time"]) <= end]
    if len(points) < 3 or points[-1][0]-points[0][0] < 7.9:
        return {"passed": False, "missing": "less than 7.9 s of zero GT"}
    xy = max(math.hypot(p[1]-points[0][1], p[2]-points[0][2]) for p in points)
    angle = max(abs(delta(p[4], points[0][4])) for p in points)
    return {"xy_m": xy, "yaw_rad": angle, "passed": xy <= .001 and angle <= .001}


def interpolate(points, stamp):
    stamps = [p[0] for p in points]
    i = bisect.bisect_left(stamps, stamp)
    if i < len(points) and stamps[i] == stamp:
        return points[i]
    if i == 0 or i == len(points):
        return None
    a, b = points[i-1], points[i]
    f = (stamp-a[0])/(b[0]-a[0])
    return [stamp, *[a[k]+f*(b[k]-a[k]) for k in (1, 2, 3)],
            a[4]+f*delta(b[4], a[4])]


class KinematicProbe:
    def __init__(self, node, buffer, world):
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import PointCloud2
        from rclpy.qos import qos_profile_sensor_data
        self.node, self.buffer = node, buffer
        self.message = Twist()
        self.publisher = node.create_publisher(Twist, "/go2_nav2/shadow_cmd_vel", 10)
        self.timer = node.create_timer(.02, lambda: self.publisher.publish(self.message),
                                       clock=node.get_clock())
        self.odometry, self.clouds = [], []
        self.cloud_messages = []
        self.last_cloud = None
        self.subscriptions = [
            node.create_subscription(Odometry, "/odom", self.odom, 100),
            node.create_subscription(PointCloud2, "/utlidar/cloud", self.cloud,
                                     qos_profile_sensor_data)]
        self.geoms = []
        for g in ET.parse(world).findall("./worldbody/geom"):
            self.geoms.append((g.get("type"), [float(v) for v in g.get("pos", "0 0 0").split()],
                               [float(v) for v in g.get("size", "").split()],
                               float(g.get("euler", "0 0 0").split()[-1])))
        self.receipt = {}

    def odom(self, m):
        p = m.pose.pose
        self.odometry.append([m.header.stamp.sec+m.header.stamp.nanosec/1e9,
                              p.position.x, p.position.y, p.position.z, yaw(p.orientation)])

    def cloud(self, m):
        self.clouds.append([m.header.stamp.sec+m.header.stamp.nanosec/1e9,
                            m.header.frame_id, m.width*m.height])
        self.last_cloud = m
        self.cloud_messages.append(m)
        self.cloud_messages = self.cloud_messages[-10:]

    def command(self, values):
        self.message.linear.x, self.message.linear.y, self.message.angular.z = values
        self.publisher.publish(self.message)

    def run(self, case, advance, truth, until, safety, all_truth):
        self.receipt["case"] = case
        self.receipt["publisher_endpoints"] = [
            {"gid": bytes(e.endpoint_gid).hex(), "node": e.node_name}
            for e in self.node.get_publishers_info_by_topic("/go2_nav2/shadow_cmd_vel")
            if e.node_name == self.node.get_name()]
        if case in WALL_CASES:
            # Move west of the central pillar, then approach the south partition.
            self.command((-.2, 0., 0.))
            advance(5.)
            self.command(CASES[case])
            self.receipt["approach_start"] = truth()["sim_time"]
            self.receipt["wall_geom"] = WALL_GEOM
            limit = truth()["sim_time"]+20.
            def detected():
                alert = safety.poll()
                if alert:
                    self.receipt["wall_detection"] = {
                        "message": alert, "first_native_row": safety.alert_row}
                return bool(alert)
            until(lambda: detected() or truth()["sim_time"] >= limit, 25.)
            if "wall_detection" not in self.receipt:
                raise RuntimeError("forced wall approach not detected within 20 sim s")
        else:
            self.command(CASES[case])
            self.receipt["motion_start"] = truth()["sim_time"]
            advance(8.)
            self.receipt["motion_end"] = truth()["sim_time"]
        self.command((0., 0., 0.))
        # Allow bridge timer/FIFO one sample before measuring the zero window.
        advance(.2)
        self.receipt["zero_start"] = truth()["sim_time"]
        advance(8.)
        self.receipt["zero_end"] = truth()["sim_time"]
        self.receipt["sensors"] = self.sensors(all_truth())
        self.release()
        return self.receipt

    def release(self):
        if self.publisher is not None:
            self.command((0., 0., 0.))
            self.node.destroy_timer(self.timer)
            self.node.destroy_publisher(self.publisher)
            self.timer = self.publisher = None

    def sensors(self, recent_truth):
        import rclpy.time
        from rclpy.duration import Duration
        # Odom and TF use the original DDS sensor conversion; GT remains qpos.
        gt = [pose(r) for r in recent_truth]
        errors = []
        for p in self.odometry:
            match = interpolate(gt, p[0])
            if match is not None:
                errors.append([math.hypot(p[1]-match[1], p[2]-match[2]),
                               abs(delta(p[4], match[4]))])
        if not errors or self.last_cloud is None:
            return {"passed": False, "missing": "odom/GT/cloud"}
        paired_stamp = self.odometry[-3][0]
        transform = self.buffer.lookup_transform("odom", "base",
            rclpy.time.Time(nanoseconds=round(paired_stamp*1e9)),
            timeout=Duration(seconds=0.))
        stamp = transform.header.stamp.sec+transform.header.stamp.nanosec/1e9
        expected = interpolate(self.odometry, stamp)
        t = transform.transform
        tf_xy = math.hypot(t.translation.x-expected[1], t.translation.y-expected[2])
        tf_yaw = abs(delta(yaw(t.rotation), expected[4]))
        m = next(m for m in reversed(self.cloud_messages)
                 if m.header.stamp.sec+m.header.stamp.nanosec/1e9 <= paired_stamp)
        cloud_tf = self.buffer.lookup_transform("odom", m.header.frame_id,
            rclpy.time.Time.from_msg(m.header.stamp), timeout=Duration(seconds=0.))
        fields = {f.name: f for f in m.fields}
        if any(name not in fields or fields[name].datatype != 7 for name in ("x", "y", "z")):
            return {"passed": False, "missing": "FLOAT32 XYZ cloud"}
        q, t = cloud_tf.transform.rotation, cloud_tf.transform.translation
        points = []
        data = bytes(m.data)
        for i in range(m.width*m.height):
            offset = (i//m.width)*m.row_step+(i % m.width)*m.point_step
            p = [struct.unpack_from(">f" if m.is_bigendian else "<f", data,
                                    offset+fields[k].offset)[0] for k in ("x", "y", "z")]
            if not all(math.isfinite(v) for v in p):
                return {"passed": False, "missing": "nonfinite cloud"}
            # Quaternion vector rotation and translation, without a GT cloud.
            u = [q.y*p[2]-q.z*p[1], q.z*p[0]-q.x*p[2], q.x*p[1]-q.y*p[0]]
            v = [q.y*u[2]-q.z*u[1], q.z*u[0]-q.x*u[2], q.x*u[1]-q.y*u[0]]
            point = [p[k]+2*q.w*u[k]+2*v[k]+shift
                     for k, shift in enumerate((t.x, t.y, t.z))]
            points.append(point)
        base = interpolate(self.odometry, m.header.stamp.sec+m.header.stamp.nanosec/1e9)
        consistency = self.world_consistency(points, base, self.geoms)
        self.receipt["cloud_world_sample"] = {
            "stamp": [m.header.stamp.sec, m.header.stamp.nanosec],
            "base": base, "points": points}
        cloud_ok = consistency["passed"] and all(row[1] and row[2] > 0 for row in self.clouds)
        cloud_ok &= all(b[0] > a[0] for a, b in zip(self.clouds, self.clouds[1:]))
        maximum = [max(e[k] for e in errors) for k in (0, 1)]
        return {"odom_gt_max_xy_m": maximum[0], "odom_gt_max_yaw_rad": maximum[1],
                "odom_gt_final_xy_m": errors[-1][0], "odom_gt_final_yaw_rad": errors[-1][1],
                "tf_odom_xy_m": tf_xy, "tf_odom_yaw_rad": tf_yaw,
                "cloud_frame": m.header.frame_id, "cloud_count": len(self.clouds),
                **consistency,
                "passed": maximum[0] <= .02 and maximum[1] <= .02 and
                tf_xy <= .001 and tf_yaw <= .001 and cloud_ok}

    @staticmethod
    def world_consistency(points, base, geoms):
        """Exclude base-frame body/footprint and ground, then test static surfaces."""
        walls = [g for g in geoms if g[0] in ("box", "cylinder")]
        floors = [g for g in geoms if g[0] == "plane"]
        distances, self_count, ground_count = [], 0, 0
        for point in points:
            x, y, z = [a-b for a, b in zip(point, base[1:4])]
            local = (math.cos(base[4])*x+math.sin(base[4])*y,
                     -math.sin(base[4])*x+math.cos(base[4])*y, z)
            if all(abs(v) <= bound for v, bound in zip(local, SELF_HALF_BOX_M)):
                self_count += 1
                continue
            if any(KinematicProbe.surface_distance(point, g) <= WALL_RESIDUAL_M
                   for g in floors):
                ground_count += 1
                continue
            distances.append(min(KinematicProbe.surface_distance(point, g) for g in walls))
        maximum = max(distances) if distances else None
        return {"cloud_world_surface_max_m": maximum,
                "cloud_world_surface_p95_m": (
                    sorted(distances)[int(.95*(len(distances)-1))] if distances else None),
                "cloud_wall_points": len(distances), "cloud_self_excluded": self_count,
                "cloud_ground_excluded": ground_count,
                "cloud_wall_threshold_m": WALL_RESIDUAL_M,
                "passed": bool(distances) and maximum <= WALL_RESIDUAL_M}

    @staticmethod
    def surface_distance(point, geom):
        kind, centre, size, angle = geom
        x, y, z = [a-b for a, b in zip(point, centre)]
        if kind == "plane":
            return abs(z)
        if kind == "cylinder":
            q = [math.hypot(x, y)-size[0], abs(z)-size[1]]
        elif kind == "box":
            x, y = math.cos(angle)*x+math.sin(angle)*y, -math.sin(angle)*x+math.cos(angle)*y
            q = [abs(a)-b for a, b in zip((x, y, z), size)]
        else:
            return math.inf
        return abs(math.sqrt(sum(max(v, 0.)**2 for v in q))+min(max(q), 0.))


def wall_summary(receipt, physics, contacts):
    detection = receipt.get("wall_detection", {}).get("first_native_row", {})
    frames = [r for r in physics
              if float(r["sim_time"]) >= receipt.get("approach_start", math.inf)]
    if not frames or not detection:
        return {"passed": False, "missing": "wall frames/detection"}
    minimum = min(float(r["wall_signed_distance_m"]) for r in frames)
    target = all(r["wall_geom"] == WALL_GEOM for r in frames)
    detected_target = detection.get("world_geom_name") == WALL_GEOM
    events = [r for r in contacts if r["world_geom"] == WALL_GEOM]
    penetrations = [r for r in events if float(r["distance"]) < 0.]
    latch = all(any(float(p["sim_time"]) >= float(c["sim_time"])
                    and p["kinematic_blocked"] == "1" for p in frames)
                for c in penetrations)
    clearance = float(detection["min_clearance_m"])
    travel = max(math.hypot(float(r["x"])-float(detection["x"]),
                            float(r["y"])-float(detection["y"]))
                 for r in frames if float(r["sim_time"]) >= float(detection["sim_time"]))
    return {"geom_name": WALL_GEOM, "detected_geom_name": detection.get("world_geom_name"),
            "min_signed_distance_m": minimum, "detection_clearance_m": clearance,
            "post_detection_travel_m": travel, "travel_bound_m": .10,
            "contact_events": len(events), "penetration_events": len(penetrations),
            "contact_latch_consistent": latch,
            "latch_observed": any(r["kinematic_blocked"] == "1" for r in frames),
            "passed": target and detected_target and math.isfinite(minimum) and minimum > 0.
                      and clearance <= .10 and travel <= .10 and latch}


def summarize(receipt, rows, physics=(), contacts=()):
    case = receipt.get("case")
    if case not in CASES or "zero_end" not in receipt:
        return {"passed": False, "missing": "incomplete probe"}
    receipt["zero"] = zero_drift(rows, receipt["zero_start"], receipt["zero_end"])
    if case not in WALL_CASES:
        receipt["tracking"] = tracking(rows, CASES[case], receipt["motion_end"]-4.,
                                       receipt["motion_end"])
    else:
        receipt["tracking"] = wall_summary(receipt, physics, contacts)
    receipt["passed"] = all(receipt.get(k, {}).get("passed", False)
                            for k in ("zero", "tracking", "sensors"))
    return receipt
