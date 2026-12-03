"""Trusted ROS adapter in the simulator container. Stdout is the worker protocol."""
import base64
import json
import math
import select
import struct
import sys
import time

import rclpy
from geometry_msgs.msg import PoseArray, PoseStamped
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import ParamVec
from sensor_msgs.msg import Image, Imu, NavSatFix, PointCloud2
from std_msgs.msg import Float64
from mission import Mission


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


def goal(p):
    return [p.position.x, p.position.y, yaw(p.orientation)]


def boat(node, name, observation):
    prefix = "/" + name
    node.create_subscription(NavSatFix, prefix + "/sensors/gps/gps/fix",
                             lambda m: observation.update(gps=[m.latitude, m.longitude]), qos_profile_sensor_data)
    node.create_subscription(Imu, prefix + "/sensors/imu/imu/data",
                             lambda m: observation.update(yaw=yaw(m.orientation), yaw_rate=m.angular_velocity.z),
                             qos_profile_sensor_data)
    return [node.create_publisher(Float64, f"{prefix}/thrusters/{side}/thrust", 1)
            for side in ("left", "right")]


def advance(obs, index):
    if index < len(obs["goals"]):
        lat, lon = obs["gps"]
        a, b, _ = obs["goals"][index]
        distance = 111195 * math.hypot(lat-a, (lon-b)*math.cos(math.radians(lat)))
        if distance < 4:
            return index + 1
    return index


def main():
    with open("/trial/chart.json") as stream:
        obs = json.load(stream)
    seed = obs.pop("seed")
    mission = Mission(obs["task"], obs["goals"], seed) if obs["task"] in ("delivery", "survey", "inspection", "tracking", "rescue") else None
    rclpy.init()
    node = rclpy.create_node("ibo_competition_bridge")
    publishers = boat(node, "wamv", obs)
    fleet = obs["task"] == "regatta"
    if fleet:
        rival = {"task": "regatta", "goals": obs["goals"]}
        rival_thrusters = boat(node, "rival", rival)
        passed = [0, 0]
        finish = [None, None]
    node.create_subscription(PoseStamped, "/vrx/stationkeeping/goal",
                             lambda m: obs.update(goals=[goal(m.pose)]), 1)
    node.create_subscription(PoseArray, "/vrx/wayfinding/waypoints",
                             lambda m: obs.update(goals=[goal(p) for p in m.poses]), 1)
    result = {}
    if obs["task"] == "perception":
        def camera(msg):
            if msg.encoding not in ("rgb8", "bgr8"):
                return
            width, height = 96, 64
            pixels = bytearray()
            for y in range(height):
                row = (y * msg.height // height) * msg.step
                for x in range(width):
                    offset = row + 3 * (x * msg.width // width)
                    rgb = msg.data[offset:offset+3]
                    pixels.extend(rgb if msg.encoding == "rgb8" else rgb[::-1])
            obs["rgb"] = base64.b64encode(pixels).decode("ascii")

        node.create_subscription(Image, "/wamv/sensors/cameras/front_left_camera_sensor/image_raw",
                                 camera, qos_profile_sensor_data)
        def cloud(msg):
            offsets = {f.name: f.offset for f in msg.fields}
            number = struct.Struct(">f" if msg.is_bigendian else "<f")
            hits = []
            for row in range(msg.height):
                for col in range(msg.width):
                    start = row*msg.row_step + col*msg.point_step
                    xyz = [number.unpack_from(msg.data, start+offsets[k])[0] for k in ("x", "y", "z")]
                    if all(math.isfinite(v) for v in xyz):
                        hits.append([round(v, 2) for v in xyz])
            obs["cloud_xyz_m"] = hits[::max(1, math.ceil(len(hits)/192))]

        node.create_subscription(PointCloud2, "/wamv/sensors/lidars/lidar_wamv_sensor/points",
                                 cloud, qos_profile_sensor_data)
        reports = node.create_publisher(PoseStamped, "/vrx/perception/landmark", 1)

    def status(msg):
        values = {p.name: p.value for p in msg.params}
        result.update(state=values["state"].string_value, score=values["score"].double_value,
                      collisions=values["num_collisions"].integer_value,
                      elapsed=values["elapsed_time"].double_value,
                      timed_out=values["timed_out"].bool_value)

    node.create_subscription(ParamVec, "/vrx/task/info", status, 10)
    last = -1
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)
        if result.get("state") == "finished":
            if mission:
                mission.finish(result)
            if fleet:
                # Each checkpoint is worth more than the maximum time bonus.
                points = [n * 1000 + (300-t if t is not None else 0)
                          for n, t in zip(passed, finish)]
                result.update(score=points[0]-points[1], checkpoints=passed, finish_s=finish)
            print(json.dumps({"result": result}, allow_nan=False), flush=True)
            return
        now = time.monotonic()
        if (result.get("state") != "running" or now - last < 0.2
                or not {"gps", "yaw"}.issubset(obs)
                or not (obs["goals"] or mission or {"rgb", "cloud_xyz_m"}.issubset(obs))):
            continue
        obs["elapsed"] = result["elapsed"]
        if mission:
            mission.observe(obs)
        frame = {"observation": obs}
        if obs["task"] == "gnss_dropout" and 12 <= obs["elapsed"] % 40 < 26:
            frame = {"observation": {**obs, "gps": None}, "position": obs["gps"]}
        if fleet:
            if not {"gps", "yaw"}.issubset(rival):
                continue
            rival.update(elapsed=obs["elapsed"], traffic=obs["gps"])
            obs["traffic"] = rival["gps"]
            for i, vessel in enumerate((obs, rival)):
                passed[i] = advance(vessel, passed[i])
                if passed[i] == len(vessel["goals"]) and finish[i] is None:
                    finish[i] = obs["elapsed"]
            frame["opponent"] = rival
        print(json.dumps(frame, allow_nan=False), flush=True)
        if not select.select([sys.stdin], [], [], 10)[0]:
            raise TimeoutError("worker did not return a command")
        command = json.loads(input())
        if fleet:
            command, rival_command = command
            for publisher, force in zip(rival_thrusters, rival_command, strict=True):
                publisher.publish(Float64(data=float(force)))
        if isinstance(command, dict):
            report = PoseStamped()
            report.header.frame_id = command["type"]
            report.pose.position.x = float(command["latitude"])
            report.pose.position.y = float(command["longitude"])
            report.pose.orientation.w = 1.0
            reports.publish(report)
            command = [0, 0]
        for publisher, force in zip(publishers, command, strict=True):
            publisher.publish(Float64(data=float(force)))
        last = now


if __name__ == "__main__":
    main()

