"""Stationary SIM-ONLY regression: real /scan -> real local obstacle layer.

Stand through the existing RL/FIFO protocol, latch kinematic pose, then start
sensor bringup and the configured controller-owned local costmap. No bridge,
goal client, Twist publisher or navigation action is created. A known cylinder
in the unchanged world must have scan returns and lethal cells in the 3 m grid.
Raw CDR, exact-stamp TF points, ros2 param get output and full reconstructed
grid are saved. Owned lifecycle shutdown precedes stopping the clock source.
"""

import argparse
from collections import Counter
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import struct
import subprocess
import time
import traceback
import xml.etree.ElementTree as ET

import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Twist
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav2_msgs.srv import GetCostmap
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from tf2_ros import Buffer, TransformListener

from costmap_recording import CostmapRecording
from owned_processes import OwnedProcesses, existing_stack
from saved_map import load_csv, truth_tail

PROJECT = Path(__file__).resolve().parents[4]
HERE = Path(__file__).resolve().parent
TARGET = "pillar_central"


def scan_points(scan, transform):
    """The same planar z=0 LaserScan contract, transformed at its header stamp."""
    q, t = transform.rotation, transform.translation
    points = []
    for i, distance in enumerate(scan.ranges):
        if not math.isfinite(distance) or not scan.range_min <= distance <= scan.range_max:
            continue
        angle = scan.angle_min + i * scan.angle_increment
        x, y = distance * math.cos(angle), distance * math.sin(angle)
        u = (q.y * 0. - q.z * y, q.z * x, q.x * y - q.y * x)
        v = (q.y * u[2] - q.z * u[1], q.z * u[0] - q.x * u[2],
             q.x * u[1] - q.y * u[0])
        points.append([a + 2 * q.w * b + 2 * c + d for a, b, c, d in
                       zip((x, y, 0.), u, v, (t.x, t.y, t.z))])
    return points


def evaluate(grid, points, centre, radius, base):
    """Cylinder geometry is independent of the costmap and scan producer."""
    resolution = grid.info.resolution
    ox, oy = grid.info.origin.position.x, grid.info.origin.position.y
    obstacle = [p for p in points
                if abs(math.hypot(p[0] - centre[0], p[1] - centre[1]) - radius) <= .025
                and centre[2] - centre[3] <= p[2] <= centre[2] + centre[3]]
    lethal, free, footprint = [], [], []
    for row in range(grid.info.height):
        for col in range(grid.info.width):
            x, y = ox + (col + .5) * resolution, oy + (row + .5) * resolution
            value = grid.data[row * grid.info.width + col]
            if value == 100:
                lethal.append([x, y])
            if base[0] - .7 <= x <= base[0] - .3 and abs(y - base[1]) <= .2:
                free.append(value)
            if math.hypot(x - base[0], y - base[1]) <= .42:
                footprint.append(value)
    expected = [p for p in lethal if abs(
        math.hypot(p[0] - centre[0], p[1] - centre[1]) - radius)
        <= math.sqrt(2) * resolution]
    in_grid = [p for p in obstacle if ox <= p[0] < ox + grid.info.width * resolution
               and oy <= p[1] < oy + grid.info.height * resolution]
    checks = {
        "scan_hits_known_obstacle": len(in_grid) >= 5,
        "lethal_at_known_obstacle": len(expected) >= 3,
        "no_false_lethal_cells": len(lethal) == len(expected),
        "free_space_unmarked": bool(free) and all(v == 0 for v in free),
        "own_footprint_unmarked": bool(footprint) and all(v == 0 for v in footprint),
        "scan_excludes_ground": all(p[2] > .05 for p in points),
        "scan_excludes_self": all(math.hypot(p[0] - base[0], p[1] - base[1]) > .42
                                  for p in points),
    }
    return {"checks": checks, "scan_points": len(points),
            "scan_obstacle_returns": len(obstacle), "scan_obstacle_returns_in_grid": len(in_grid),
            "scan_height_odom_m": [min(p[2] for p in points), max(p[2] for p in points)],
            "scan_obstacle_height_odom_m": [min(p[2] for p in obstacle),
                                           max(p[2] for p in obstacle)] if obstacle else [],
            "lethal_cells": len(lethal), "lethal_at_obstacle": len(expected),
            "free_patch_cells": len(free), "free_patch_nonzero": sum(v != 0 for v in free),
            "footprint_cells": len(footprint), "footprint_nonzero": sum(v != 0 for v in footprint),
            "grid_histogram": dict(Counter(grid.data)),
            "obstacle_points_odom": obstacle, "passed": all(checks.values())}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--simulator", type=Path, required=True)
    parser.add_argument("--controller", type=Path, required=True)
    parser.add_argument("--controller-cwd", type=Path, required=True)
    parser.add_argument("--world", type=Path, required=True)
    parser.add_argument("--tf2-prefix", type=Path, required=True)
    parser.add_argument("--progress-log", type=Path, required=True)
    args = parser.parse_args()
    config = HERE / "cyclonedds.xml"
    if (os.environ.get("ROS_DOMAIN_ID") != "41"
            or os.environ.get("ROS_LOCALHOST_ONLY") != "1"
            or os.environ.get("CYCLONEDDS_URI") != config.as_uri()):
        parser.error("requires isolated Domain 41 and this harness's lo-only DDS XML")
    args.output.mkdir(parents=True, exist_ok=False)
    result = {"label": "SIM-ONLY stationary costmap; no goals or velocity commands",
              "source": subprocess.check_output(["git", "rev-parse", "HEAD"],
                                                cwd=PROJECT, text=True).strip()}
    result["config_sha256"] = hashlib.sha256(
        (PROJECT / "src/go2_nav2/config/nav2_mujoco.yaml").read_bytes()).hexdigest()
    result["probe_sha256"] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    baseline = existing_stack(PROJECT)
    logs, grids, commands = [], {}, []
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

    def interrupted(number, _frame):
        raise RuntimeError(f"probe interrupted by signal {number}")

    signal.signal(signal.SIGINT, interrupted)
    signal.signal(signal.SIGTERM, interrupted)
    node = rclpy.create_node("stationary_costmap_probe", parameter_overrides=[
        Parameter("use_sim_time", value=True)])
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    recording = CostmapRecording(node, args.output, grids)
    subscriptions = [node.create_subscription(Twist, topic, lambda m: commands.append(str(m)), 100)
                     for topic in ("/cmd_vel", "/go2_nav2/shadow_cmd_vel")]

    def pump():
        rclpy.spin_once(node, timeout_sec=.02)

    manager = OwnedProcesses(pump)

    def progress(message):
        with args.progress_log.open("a") as file:
            file.write("G04-K 수정 " + message + "\n")
        print(message, flush=True)

    def start(name, command, **kwargs):
        log = (args.output / f"{name}.log").open("w")
        logs.append(log)
        return manager.start(command, stdout=log, stderr=subprocess.STDOUT, **kwargs)

    def until(predicate, timeout=20.):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            pump()
            for process in manager.processes:
                if process.poll() is not None:
                    raise RuntimeError(f"owned process exited: {process.args}: {process.returncode}")
            if predicate():
                return
        raise TimeoutError("stationary costmap condition timeout")

    def truth():
        return truth_tail(args.output / "truth.csv")[-1]

    def advance(seconds):
        end = truth()["sim_time"] + seconds
        until(lambda: truth()["sim_time"] >= end, seconds + 10)

    def transition(value):
        client = node.create_client(ChangeState, "/controller_server/change_state")
        until(client.service_is_ready)
        request = ChangeState.Request()
        request.transition.id = value
        future = client.call_async(request)
        until(future.done)
        if not future.result().success:
            raise RuntimeError(f"controller lifecycle transition {value} failed")
        node.destroy_client(client)

    fifo = args.output / "joystick.fifo"
    os.mkfifo(fifo)
    writer = os.open(fifo, os.O_RDWR | os.O_NONBLOCK)

    def event(kind, number, value):
        os.write(writer, struct.pack("<IhBB", int(time.monotonic() * 1000) & 0xffffffff,
                                     value, kind, number))

    active = False
    try:
        progress("정지 재현 시작; 원본 world·현재 Nav2 설정, goal·Twist 발행 없음")
        native = os.environ.copy()
        native.pop("LD_LIBRARY_PATH", None)
        sim = start("simulator", [str(args.simulator), "-s", str(args.world), "-i", "41",
                    "-n", "lo", "--dds-config", str(config), "--fifo", str(fifo),
                    "--output", str(args.output), "--base-mode", "kinematic",
                    "--progress-log", str(args.progress_log), "--progress-prefix", "G04-K 수정 "],
                    env=native)
        start("controller", ["stdbuf", "-oL", "-eL", str(args.controller), "-n", "lo", "-d", "41"],
              env=native, cwd=args.controller_cwd)
        until(lambda: "FSM: Start Passive" in (args.output / "controller.log").read_text())
        event(2, 5, 32767)
        advance(.25)
        event(1, 0, 1)
        advance(.3)
        event(1, 0, 0)
        event(2, 5, 0)
        until(lambda: "to FixStand" in (args.output / "controller.log").read_text())
        advance(3.)
        (args.output / "kinematic.request").touch()
        until(lambda: (args.output / "base_mode.json").exists())
        result["base_mode"] = json.loads((args.output / "base_mode.json").read_text())
        assert result["base_mode"]["active"]
        start("sensors", ["ros2", "launch", "go2_mujoco_lidar", "go2_sim_bringup.launch.py",
                         f"simulator_pid:={sim.pid}", "mapping:=false"])
        until(lambda: recording.last_scan is not None)
        binary = Path(get_package_prefix("nav2_controller")) / "lib/nav2_controller/controller_server"
        start("costmap", ["python3", "-m", "go2_nav2.tf2_exec",
              str(args.tf2_prefix / "tf2/lib/libtf2.so"), str(binary), "--ros-args",
              "--params-file", str(PROJECT / "src/go2_nav2/config/nav2_mujoco.yaml"),
              "-r", "cmd_vel:=/go2_nav2/shadow_cmd_vel"])
        transition(Transition.TRANSITION_CONFIGURE)
        transition(Transition.TRANSITION_ACTIVATE)
        active = True
        until(lambda: "local_costmap" in grids)
        parameters = {}
        for name in ("global_frame", "robot_base_frame", "robot_radius",
                     "obstacle_layer.observation_sources", "obstacle_layer.max_obstacle_height",
                     "obstacle_layer.scan.topic", "obstacle_layer.scan.min_obstacle_height",
                     "obstacle_layer.scan.max_obstacle_height", "obstacle_layer.scan.marking",
                     "obstacle_layer.scan.clearing", "obstacle_layer.scan.obstacle_max_range",
                     "obstacle_layer.scan.raytrace_max_range"):
            command = ["ros2", "param", "get", "/local_costmap/local_costmap", name]
            # Keep draining scan/update callbacks during the CLI's discovery.
            with subprocess.Popen(command, text=True, stdout=subprocess.PIPE,
                                  stderr=subprocess.STDOUT) as query:
                deadline = time.monotonic() + 10
                while query.poll() is None and time.monotonic() < deadline:
                    pump()
                if query.poll() is None:
                    query.kill()
                    query.wait()
                    raise TimeoutError(f"parameter CLI timeout: {name}")
                reply = query.stdout.read()
                if query.returncode:
                    raise RuntimeError(f"parameter CLI failed: {name}: {reply}")
            parameters[name] = {"command": command, "output": reply.strip()}
        (args.output / "parameters.json").write_text(json.dumps(parameters, indent=2) + "\n")
        advance(3.)
        # Select a slightly older scan so its exact-stamp odom TF has arrived.
        scan = recording.last_scan
        until(lambda: buffer.can_transform("odom", scan.header.frame_id,
                                           rclpy.time.Time.from_msg(scan.header.stamp)))
        transform = buffer.lookup_transform("odom", scan.header.frame_id,
                                            rclpy.time.Time.from_msg(scan.header.stamp))
        points = scan_points(scan, transform.transform)
        geom = next(g for g in ET.parse(args.world).findall("./worldbody/geom")
                    if g.get("name") == TARGET)
        centre = [float(v) for v in geom.get("pos").split()]
        radius, half_height = [float(v) for v in geom.get("size").split()]
        p = truth()
        grid = grids["local_costmap"]
        result["observation"] = evaluate(grid, points, [*centre, half_height], radius, [p["x"], p["y"]])
        result["scan_sample"] = {"stamp": [scan.header.stamp.sec, scan.header.stamp.nanosec],
            "frame": scan.header.frame_id, "transform": str(transform), "points_odom": points}
        client = node.create_client(GetCostmap, "/local_costmap/get_costmap")
        until(client.service_is_ready)
        future = client.call_async(GetCostmap.Request())
        until(future.done)
        raw = future.result().map
        node.destroy_client(client)
        result["native_grid_histogram"] = dict(Counter(raw.data))
        result["native_lethal_cells"] = sum(v == 254 for v in raw.data)
        (args.output / "native_local_grid.json").write_text(json.dumps({
            "frame": raw.header.frame_id, "stamp": [raw.header.stamp.sec, raw.header.stamp.nanosec],
            "width": raw.metadata.size_x, "height": raw.metadata.size_y,
            "resolution": raw.metadata.resolution,
            "origin": [raw.metadata.origin.position.x, raw.metadata.origin.position.y],
            "data": list(raw.data)}) + "\n")
        (args.output / "local_grid.json").write_text(json.dumps({
            "frame": grid.header.frame_id, "stamp": [grid.header.stamp.sec, grid.header.stamp.nanosec],
            "width": grid.info.width, "height": grid.info.height, "resolution": grid.info.resolution,
            "origin": [grid.info.origin.position.x, grid.info.origin.position.y],
            "data": list(grid.data)}) + "\n")
        rows = [r for r in load_csv(args.output / "truth.csv")
                if float(r["sim_time"]) >= result["base_mode"]["sim_time"]]
        result["stationary_max_xy_m"] = max(math.hypot(float(r["x"]) - p["x"],
                                                      float(r["y"]) - p["y"]) for r in rows)
        result["velocity_messages"] = len(commands)
        result["passed"] = (result["observation"]["passed"]
                            and result["stationary_max_xy_m"] <= .001 and not commands
                            and result["native_lethal_cells"] == result["observation"]["lethal_cells"])
        progress(f"정지 재현 {'PASS' if result['passed'] else 'FAIL'} "
                 f"scan={len(points)} obstacle={result['observation']['scan_obstacle_returns_in_grid']} "
                 f"height={result['observation']['scan_height_odom_m']} "
                 f"lethal={result['observation']['lethal_cells']}")
    except Exception:
        result["failure"] = traceback.format_exc()
        result["passed"] = False
        progress("정지 재현 오류 " + result["failure"].splitlines()[-1])
    finally:
        errors = []
        if active:
            try:
                # Controller::on_shutdown does not clean its owned costmap.
                # Release the plugin/update thread before finalizing the node.
                transition(Transition.TRANSITION_DEACTIVATE)
                transition(Transition.TRANSITION_CLEANUP)
                transition(Transition.TRANSITION_UNCONFIGURED_SHUTDOWN)
                client = node.create_client(GetState, "/controller_server/get_state")
                future = client.call_async(GetState.Request())
                until(future.done)
                result["finalized_state"] = future.result().current_state.id
                node.destroy_client(client)
            except Exception as error:
                errors.append(str(error))
        for process in reversed(manager.processes):
            try:
                manager.stop(process)
            except Exception as error:
                errors.append(str(error))
        result["shutdowns"] = manager.stops
        result["cleanup_errors"] = errors
        result["owned_remaining"] = manager.remaining()
        result["preexisting_unchanged"] = all(existing_stack(PROJECT).get(k) == v
                                             for k, v in baseline.items())
        result["recording"] = recording.close()
        os.close(writer)
        fifo.unlink()
        for log in logs:
            log.close()
        result["passed"] = (result.get("passed", False) and not errors
                            and not result["owned_remaining"] and result["preexisting_unchanged"]
                            and result.get("finalized_state") == 4
                            and all(set(s["signals"]) <= {int(signal.SIGINT)}
                                    for s in manager.stops))
        (args.output / "result.json").write_text(json.dumps(result, indent=2) + "\n")
        progress(f"정지 시험 종료 {'PASS' if result['passed'] else 'FAIL'}; "
                 f"잔류={result['owned_remaining']} 종료오류={errors}")
        node.destroy_node()
        rclpy.shutdown()
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
