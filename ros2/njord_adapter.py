"""Njord ROS 2 adapter for velocity-mode policies. Defaults to a shadow output."""
import argparse
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from asv_interfaces.msg import BoatCommand, BoatObservation
from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, NavSatStatus


class NjordAdapter(Node):
    def __init__(self, args):
        super().__init__("asv_njord_adapter")
        self.args = args
        self.fix = self.odom = None
        self.seq = 0
        self.started = time.monotonic()
        self.pending = {}
        self.last_command = 0
        self.last_seq = 0
        self.observation = self.create_publisher(BoatObservation, "/asv/observation", 1)
        topic = "/cmd_vel_nav" if args.drive else "/asv/shadow/cmd_vel_nav"
        self.output = self.create_publisher(Twist, topic, 1)
        self.create_subscription(NavSatFix, "/sensor/vehicle_gnss/fix/raw",
                                 lambda m: setattr(self, "fix", m), qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odometry/filtered/global",
                                 lambda m: setattr(self, "odom", m), qos_profile_sensor_data)
        self.create_subscription(BoatCommand, "/asv/command", self.command, 1)
        self.create_timer(.1, self.tick)

    def fresh(self, msg, limit):
        if msg is None:
            return False
        stamp = msg.header.stamp
        age = (self.get_clock().now().nanoseconds - stamp.sec*10**9-stamp.nanosec)*1e-9
        return 0 <= age <= limit

    def ready(self):
        if not self.fresh(self.fix, 1.5) or not self.fresh(self.odom, .5):
            return False
        q = self.odom.pose.pose.orientation
        return (self.fix.status.status >= NavSatStatus.STATUS_FIX and self.odom.header.frame_id == "map"
                and -90 <= self.fix.latitude <= 90 and -180 <= self.fix.longitude <= 180
                and .99 < q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w < 1.01
                and math.isfinite(self.odom.twist.twist.angular.z))

    def stop(self):
        if self.last_command:
            self.output.publish(Twist())
        self.last_command = 0

    def tick(self):
        now = time.monotonic()
        if not self.ready():
            self.pending.clear()
            self.stop()
            return
        if self.last_command and now-self.last_command > .35:
            self.stop()
        self.pending = {i:t for i,t in self.pending.items() if now-t <= .35}
        self.seq += 1
        self.pending[self.seq] = now
        msg = BoatObservation(sequence=self.seq, task="stationkeeping", elapsed=now-self.started)
        q = self.odom.pose.pose.orientation
        msg.yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        msg.yaw_rate = self.odom.twist.twist.angular.z
        msg.fix = self.fix
        msg.traffic.status.status = NavSatStatus.STATUS_NO_FIX
        msg.sounder_depth_m = math.nan
        msg.goals = [Point(x=self.args.lat, y=self.args.lon, z=self.args.yaw)]
        self.observation.publish(msg)

    def command(self, cmd):
        stamp = self.pending.pop(cmd.sequence, None)
        if stamp is None or cmd.sequence <= self.last_seq or time.monotonic()-stamp > .35:
            return
        self.last_seq = cmd.sequence
        if not self.ready() or not cmd.velocity_mode or not all(map(math.isfinite,(cmd.surge_mps,cmd.yaw_rate_rps))):
            self.stop()
            return
        if self.args.drive and self.count_publishers(self.output.topic_name) > 1:
            self.pending.clear()
            self.last_command = 0
            return
        msg = Twist()
        msg.linear.x = max(-self.args.max_surge,min(self.args.max_surge,cmd.surge_mps))
        msg.angular.z = max(-self.args.max_yaw_rate,min(self.args.max_yaw_rate,cmd.yaw_rate_rps))
        self.output.publish(msg)
        self.last_command = time.monotonic()


def main():
    import sys
    p = argparse.ArgumentParser()
    p.add_argument("--lat", required=True, type=float)
    p.add_argument("--lon", required=True, type=float)
    p.add_argument("--yaw", type=float, default=0)
    p.add_argument("--max-surge", type=float, default=.4)
    p.add_argument("--max-yaw-rate", type=float, default=.4)
    p.add_argument("--drive", action="store_true")
    args = p.parse_args(remove_ros_args(sys.argv)[1:])
    if not (-90 <= args.lat <= 90 and -180 <= args.lon <= 180 and math.isfinite(args.yaw)
            and 0 < args.max_surge <= 1.1 and 0 < args.max_yaw_rate <= 1.0):
        p.error("invalid geographic goal or velocity limits")
    rclpy.init()
    node = NjordAdapter(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop()
            rclpy.shutdown()
        node.destroy_node()


if __name__ == "__main__":
    main()
