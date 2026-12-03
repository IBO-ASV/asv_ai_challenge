"""Trusted ROS adapter in the simulator container. Stdout is the worker protocol."""
import json
import math
import select
import sys
import time

import rclpy
from geometry_msgs.msg import PoseArray, PoseStamped
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import ParamVec
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import Float64


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


def goal(p):
    return [p.position.x, p.position.y, yaw(p.orientation)]


def main():
    with open("/trial/chart.json") as stream:
        obs = {"goals": json.load(stream)}
    rclpy.init()
    node = rclpy.create_node("ibo_competition_bridge")
    publishers = [node.create_publisher(Float64, f"/wamv/thrusters/{side}/thrust", 1)
                  for side in ("left", "right")]
    node.create_subscription(NavSatFix, "/wamv/sensors/gps/gps/fix",
                             lambda m: obs.update(gps=[m.latitude, m.longitude]), qos_profile_sensor_data)
    node.create_subscription(Imu, "/wamv/sensors/imu/imu/data",
                             lambda m: obs.update(yaw=yaw(m.orientation), yaw_rate=m.angular_velocity.z),
                             qos_profile_sensor_data)
    node.create_subscription(PoseStamped, "/vrx/stationkeeping/goal",
                             lambda m: obs.update(goals=[goal(m.pose)]), 1)
    node.create_subscription(PoseArray, "/vrx/wayfinding/waypoints",
                             lambda m: obs.update(goals=[goal(p) for p in m.poses]), 1)
    result = {}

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
            print(json.dumps({"result": result}, allow_nan=False), flush=True)
            return
        now = time.monotonic()
        if (result.get("state") != "running" or now - last < 0.2
                or not {"gps", "yaw"}.issubset(obs) or not obs["goals"]):
            continue
        obs["elapsed"] = result["elapsed"]
        print(json.dumps({"observation": obs}, allow_nan=False), flush=True)
        if not select.select([sys.stdin], [], [], 10)[0]:
            raise TimeoutError("worker did not return a command")
        command = json.loads(input())
        for publisher, force in zip(publishers, command, strict=True):
            publisher.publish(Float64(data=float(force)))
        last = now


if __name__ == "__main__":
    main()

