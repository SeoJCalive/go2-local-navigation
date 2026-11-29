"""Replay the existing CDR stream for the approved fixed-box course.

Full grids establish baselines; updates patch them in sequence. Exact-stamp
recorded TF assigns scan endpoints and published lethal (100) cells to the
world box. Missing TF contributes no evidence. Native lethal 254 is not a ROS
OccupancyGrid value. The unchanged saved map must contain only free box cells.
"""

import base64
from collections import deque
import json
import math

from map_msgs.msg import OccupancyGridUpdate
from nav_msgs.msg import OccupancyGrid
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan

from costmap_recording import apply_update
from saved_map import WORLD_MAP

BOX = (-1.9, -1.3, -.4, .2)


def world_xy(tf, x, y):
    tx, ty, _, qx, qy, qz, qw = tf
    mx = tx + (1-2*(qy*qy+qz*qz))*x + 2*(qx*qy-qz*qw)*y
    my = ty + 2*(qx*qy+qz*qw)*x + (1-2*(qx*qx+qz*qz))*y
    a, dx, dy = WORLD_MAP
    return (math.cos(a)*(mx-dx)+math.sin(a)*(my-dy),
            -math.sin(a)*(mx-dx)+math.cos(a)*(my-dy))


def surface(x, y, tolerance=.09):
    left, right, bottom, top = BOX
    return (left-tolerance <= x <= right+tolerance
            and bottom-tolerance <= y <= top+tolerance
            and min(abs(x-left), abs(x-right), abs(y-bottom), abs(y-top)) <= tolerance)


def grid_points(grid, value):
    """Return world cell centres with the given published value."""
    p, q = grid.info.origin.position, grid.info.origin.orientation
    angle = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    ca, sa = math.cos(angle), math.sin(angle)
    for i, cost in enumerate(grid.data):
        if cost != value:
            continue
        x = (i % grid.info.width + .5)*grid.info.resolution
        y = (i // grid.info.width + .5)*grid.info.resolution
        yield i, p.x+ca*x-sa*y, p.y+sa*x+ca*y


def path_hits_box(poses, padding=.395):
    """Test continuous path distance to BOX against the circular hard margin."""
    # Post-data relaxation: robot_radius .42 minus half the .05 m grid cell.
    # This is the approved run-2 criterion; the original run remains FAIL.
    a, tx, ty = WORLD_MAP
    ca, sa = math.cos(a), math.sin(a)
    points = [(ca*(p[0]-tx)+sa*(p[1]-ty), -sa*(p[0]-tx)+ca*(p[1]-ty))
              for p in poses]
    bounds = ((BOX[0], BOX[1]), (BOX[2], BOX[3]))
    for x, y in points:
        if math.hypot(max(BOX[0]-x, 0., x-BOX[1]),
                      max(BOX[2]-y, 0., y-BOX[3])) <= padding:
            return True
    for start, end in zip(points, points[1:]):
        low, high = 0., 1.
        for dim, (lo, hi) in enumerate(bounds):
            delta = end[dim]-start[dim]
            if delta == 0:
                if not lo <= start[dim] <= hi:
                    low, high = 1., 0.
                    break
            else:
                t0, t1 = sorted(((lo-start[dim])/delta, (hi-start[dim])/delta))
                low, high = max(low, t0), min(high, t1)
        if low <= high:
            return True
        # For disjoint segments, a closest pair contains an endpoint of one.
        # Path endpoints were checked above; project all four box corners.
        dx, dy = end[0]-start[0], end[1]-start[1]
        length_sq = dx*dx+dy*dy
        if length_sq == 0:
            continue
        for x in bounds[0]:
            for y in bounds[1]:
                t = max(0., min(1., ((x-start[0])*dx+(y-start[1])*dy)/length_sq))
                if math.hypot(start[0]+t*dx-x, start[1]+t*dy-y) <= padding:
                    return True
    return False


def box_evidence(output, maps, paths):
    grids, scans = {}, deque()
    marking = {}
    missing_tf = {}
    with (output / "costmap_scan.cdr.jsonl").open() as stream:
        for line in stream:
            row = json.loads(line)
            topic, tf = row["topic"], row.get("map_from_frame")
            stamp = row.get("transform_stamp_ns", row["received_sim_ns"])
            if tf is None:
                missing_tf[topic] = missing_tf.get(topic, 0)+1
            message_type = (LaserScan if topic == "/scan" else
                            OccupancyGridUpdate if topic.endswith("_updates") else OccupancyGrid)
            message = deserialize_message(base64.b64decode(row["cdr"]), message_type)
            if topic == "/scan":
                if tf is not None:
                    hits = []
                    for i, distance in enumerate(message.ranges):
                        if math.isfinite(distance) and message.range_min <= distance <= message.range_max:
                            angle = message.angle_min+i*message.angle_increment
                            point = world_xy(tf, distance*math.cos(angle), distance*math.sin(angle))
                            if surface(*point):
                                hits.append(point)
                    if hits:
                        scans.append((stamp, row["sequence"], hits))
                continue
            name = topic.split("/")[1]
            if topic.endswith("_updates"):
                if name not in grids:
                    continue
                apply_update(grids[name], message)
            else:
                grids[name] = message
            if tf is None or name in marking:
                continue
            while scans and scans[0][0] < stamp-10**9:
                scans.popleft()
            candidates = [(i, world_xy(tf, x, y)) for i, x, y in grid_points(grids[name], 100)]
            candidates = [(i, p) for i, p in candidates if surface(*p)]
            for i, point in candidates:
                match = next(((s, seq, hit) for s, seq, hits in scans
                              if abs(s-stamp) <= 10**9 for hit in hits
                              if math.dist(point, hit) <= .10), None)
                if match is not None:
                    marking[name] = {
                        "sequence": row["sequence"], "topic": topic,
                        "stamp_ns": stamp, "received_sim_ns": row["received_sim_ns"],
                        "cell": i, "world_cell": point, "published_cost": 100,
                        "scan_stamp_ns": match[0], "scan_sequence": match[1],
                        "world_scan_hit": match[2], "surface_lethal_cells": len(candidates)}
                    break
    free_maps = []
    for grid in maps:
        selected = []
        identity = [0., 0., 0., 0., 0., 0., 1.]
        margin = grid.info.resolution/2
        for i, x, y in grid_points(grid, 0):
            wx, wy = world_xy(identity, x, y)
            if BOX[0]-margin <= wx <= BOX[1]+margin and BOX[2]-margin <= wy <= BOX[3]+margin:
                selected.append(i)
        # Count every overlapping ROI cell, including any non-free cell.
        expected = 0
        for j in range(grid.info.height):
            for i in range(grid.info.width):
                wx, wy = world_xy(identity,
                    grid.info.origin.position.x+(i+.5)*grid.info.resolution,
                    grid.info.origin.position.y+(j+.5)*grid.info.resolution)
                if BOX[0]-margin <= wx <= BOX[1]+margin and BOX[2]-margin <= wy <= BOX[3]+margin:
                    expected += 1
        free_maps.append({"free_cells": len(selected), "roi_cells": expected,
                          "passed": expected > 0 and len(selected) == expected})
    global_mark = marking.get("global_costmap")
    after = [p for p in paths if global_mark and p["stamp"][0]*10**9+p["stamp"][1]
             > global_mark["received_sim_ns"]]
    plan_checks = [{"stamp": p["stamp"], "hits_hard_box": path_hits_box(p["poses"])}
                   for p in after]
    criteria = {
        "box_marked_both_costmaps": set(marking) == {"global_costmap", "local_costmap"},
        "box_absent_static_map": bool(free_maps) and all(m["passed"] for m in free_maps),
        "global_plans_avoid_box": bool(plan_checks) and not any(p["hits_hard_box"] for p in plan_checks),
    }
    return {"criteria": criteria, "marking": marking, "static_maps": free_maps,
            "plans_after_global_marking": plan_checks, "missing_exact_tf_rows": missing_tf}
