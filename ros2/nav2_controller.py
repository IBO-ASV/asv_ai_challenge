"""Nav2-backed policy for the ROS participant relay."""
import math
import os
from pathlib import Path
import subprocess
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TransformStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatStatus
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from asv_interfaces.msg import BoatCommand, BoatObservation

from nav2_geometry import local_xy, yaw_quaternion


def start_nav2():
    base = Path("/opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml")
    defaults = Path("/opt/ibo/nav2_overrides.yaml")
    overlay = Path(os.environ.get("ASV_NAV2_OVERRIDES", str(defaults)))
    if not base.is_file() or not defaults.is_file() or not overlay.is_file():
        raise RuntimeError(f"Nav2 params not found: {base} / {defaults} / {overlay}")
    # Keep the upstream defaults for all Nav2 servers and replace only the boat setup.
    import yaml

    def merge(dst, src):
        for key, value in src.items():
            if isinstance(value, dict) and isinstance(dst.get(key), dict):
                merge(dst[key], value)
            else:
                dst[key] = value
        return dst

    params = merge(yaml.safe_load(base.read_text()), yaml.safe_load(defaults.read_text()))
    if overlay != defaults:
        merge(params, yaml.safe_load(overlay.read_text()))
    params["bt_navigator"]["ros__parameters"]["default_nav_to_pose_bt_xml"] = "/opt/ibo/nav2_simple.xml"
    params["bt_navigator"]["ros__parameters"]["navigators"] = ["navigate_to_pose"]
    generated = Path("/tmp/asv_nav2_params.yaml")
    generated.write_text(yaml.safe_dump(params, sort_keys=False))
    return subprocess.Popen(
        ["ros2", "launch", "/opt/ibo/nav2_minimal.launch.py",
         f"params_file:={generated}"],
        stdout=sys.stderr, stderr=sys.stderr,
    )


class Nav2Policy(Node):
    def __init__(self):
        super().__init__("asv_nav2_policy")
        self.commands = self.create_publisher(BoatCommand, "/asv/command", 1)
        self.odom_pub = self.create_publisher(Odometry, "/odom", qos_profile_sensor_data)
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.static_tf.sendTransform(self.transform("map", "odom", 0, 0, 0))
        self.action = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.create_subscription(BoatObservation, "/asv/observation", self.observe, 1)
        self.create_subscription(Twist, "/cmd_vel_nav", self.velocity, 1)
        self.origin = None
        self.last_position = None
        self.cmd = None
        self.cmd_time = 0.0
        self.velocity_seen = False
        self.active_goal = None
        self.goal_handle = None
        self.goal_pending = False
        self.goal_index = 0
        self.goal_count = 0
        self.process = None
        self.goal_complete = False
        self.current_pose = None

    def transform(self, parent, child, x, y, yaw):
        msg = TransformStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id, msg.child_frame_id = parent, child
        msg.transform.translation.x, msg.transform.translation.y = float(x), float(y)
        q = yaw_quaternion(yaw)
        msg.transform.rotation.x, msg.transform.rotation.y = q[0], q[1]
        msg.transform.rotation.z, msg.transform.rotation.w = q[2], q[3]
        return msg

    def velocity(self, msg):
        if not self.velocity_seen:
            self.get_logger().info("Nav2 controller velocity received")
            self.velocity_seen = True
        self.cmd = msg
        self.cmd_time = time.monotonic()

    def pose_and_odom(self, obs):
        if obs.fix.status.status == NavSatStatus.STATUS_NO_FIX:
            return None
        lat, lon = obs.fix.latitude, obs.fix.longitude
        if self.origin is None:
            self.origin = lat, lon
        x, y = local_xy(lat, lon, *self.origin)
        qx, qy, qz, qw = yaw_quaternion(obs.yaw)
        stamp = self.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id = stamp, "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
        odom.pose.pose.orientation.x, odom.pose.pose.orientation.y = qx, qy
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = qz, qw
        odom.twist.twist.angular.z = obs.yaw_rate
        if self.last_position:
            old_t, old_x, old_y, _ = self.last_position
            dt = obs.elapsed - old_t
            if dt > 1e-3:
                east, north = (x-old_x)/dt, (y-old_y)/dt
                odom.twist.twist.linear.x = east*math.cos(obs.yaw) + north*math.sin(obs.yaw)
                odom.twist.twist.linear.y = -east*math.sin(obs.yaw) + north*math.cos(obs.yaw)
        self.last_position = obs.elapsed, x, y, obs.yaw
        self.current_pose = x, y, obs.yaw
        self.odom_pub.publish(odom)
        tf = self.transform("odom", "base_link", x, y, obs.yaw)
        tf.header.stamp = stamp
        self.tf.sendTransform(tf)
        return x, y

    def set_goal(self, obs):
        if not obs.goals:
            self.active_goal = None
            self.goal_index = self.goal_count = 0
            self.goal_complete = False
            self.cmd = None
            if self.goal_handle:
                self.goal_handle.cancel_goal_async()
                self.goal_handle = None
            return
        self.goal_count = len(obs.goals)
        self.goal_index = min(self.goal_index, self.goal_count - 1)
        goal = obs.goals[self.goal_index]
        if self.origin is None:
            return
        x, y = local_xy(goal.x, goal.y, *self.origin)
        key = (x, y, goal.z)
        unchanged = (self.active_goal and math.hypot(x-self.active_goal[0], y-self.active_goal[1]) < 1.0
                     and abs(math.remainder(goal.z-self.active_goal[2], 2*math.pi)) < 0.15)
        if unchanged and self.goal_complete and self.current_pose:
            px, py, yaw = self.current_pose
            if math.hypot(x-px, y-py) < 1.5 and abs(math.remainder(goal.z-yaw, 2*math.pi)) < 0.25:
                return
            self.goal_complete = False
        if unchanged and (self.goal_handle or self.goal_pending):
            return
        if unchanged and not self.action.server_is_ready():
            return
        self.active_goal = key
        self.goal_complete = False
        self.goal_pending = False
        self.cmd = None
        if self.goal_handle:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None
        if not self.action.server_is_ready():
            return
        msg = NavigateToPose.Goal()
        msg.pose.header.frame_id = "map"
        msg.pose.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        q = yaw_quaternion(goal.z)
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = q[2], q[3]
        future = self.action.send_goal_async(msg)
        self.goal_pending = True
        future.add_done_callback(lambda f: self.goal_response(f, key))

    def goal_response(self, future, key):
        if self.active_goal != key:
            return
        self.goal_pending = False
        try:
            handle = future.result()
        except Exception as exc:
            self.get_logger().warning(f"Nav2 goal request failed: {exc}")
            return
        if not handle.accepted:
            return
        self.get_logger().info("Nav2 navigation goal accepted")
        self.goal_handle = handle
        result = handle.get_result_async()
        result.add_done_callback(lambda f: self.goal_result(f, handle))

    def goal_result(self, future, handle):
        if self.goal_handle is handle:
            try:
                if future.result().status == GoalStatus.STATUS_SUCCEEDED:
                    if self.goal_count > 1:
                        self.goal_index = min(self.goal_index + 1, self.goal_count - 1)
                        self.active_goal = None
                    else:
                        self.goal_complete = True
            except Exception:
                pass
            self.goal_handle = None
            self.goal_pending = False
            self.cmd = None

    def observe(self, obs):
        position = self.pose_and_odom(obs)
        if position is not None and self.process is None:
            self.process = start_nav2()
        self.set_goal(obs)
        cmd = BoatCommand(sequence=obs.sequence, velocity_mode=True)
        if position is not None and self.cmd is not None and time.monotonic()-self.cmd_time <= 0.35:
            cmd.surge_mps = max(-0.8, min(0.8, self.cmd.linear.x))
            cmd.yaw_rate_rps = max(-0.7, min(0.7, self.cmd.angular.z))
        self.commands.publish(cmd)


def main():
    rclpy.init()
    node = Nav2Policy()
    try:
        rclpy.spin(node)
    except ExternalShutdownException:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        if node.process is not None:
            node.process.terminate()
            try:
                node.process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                node.process.kill()


if __name__ == "__main__":
    main()
