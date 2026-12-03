"""Run inside the ROS SDK with Docker --network none, using only local DDS fixtures."""
from argparse import Namespace
import time
import unittest

import rclpy
from rclpy.executors import SingleThreadedExecutor
from asv_interfaces.msg import BoatCommand, BoatObservation
from geometry_msgs.msg import Twist
from sensor_msgs.msg import NavSatFix
from nav_msgs.msg import Odometry
from njord_adapter import NjordAdapter


class NjordTest(unittest.TestCase):
    def test_shadow_mux_and_timeout(self):
        rclpy.init()
        adapter = NjordAdapter(Namespace(lat=35.,lon=140.,yaw=0.,drive=False,max_surge=.4,max_yaw_rate=.4))
        peer = rclpy.create_node("test_njord_peer")
        executor = SingleThreadedExecutor()
        executor.add_node(adapter)
        executor.add_node(peer)
        gps = peer.create_publisher(NavSatFix,"/sensor/vehicle_gnss/fix/raw",1)
        odometry = peer.create_publisher(Odometry,"/odometry/filtered/global",1)
        commands = peer.create_publisher(BoatCommand,"/asv/command",1)
        speeds = []
        peer.create_subscription(Twist,"/asv/shadow/cmd_vel_nav",lambda m:speeds.append(m.linear.x),10)
        peer.create_subscription(BoatObservation,"/asv/observation",lambda m:commands.publish(
            BoatCommand(sequence=m.sequence,velocity_mode=True,surge_mps=1.0)),1)
        try:
            deadline = time.monotonic()+8
            while .4 not in speeds and time.monotonic()<deadline:
                stamp = peer.get_clock().now().to_msg()
                fix = NavSatFix(latitude=35.,longitude=140.)
                fix.header.stamp=stamp
                fix.status.status=0
                odom=Odometry()
                odom.header.stamp=stamp
                odom.header.frame_id="map"
                odom.pose.pose.orientation.w=1.
                gps.publish(fix)
                odometry.publish(odom)
                for _ in range(8):
                    executor.spin_once(timeout_sec=.015)
            self.assertIn(.4,speeds)
            self.assertEqual(peer.count_publishers("/cmd_vel_nav"),0)
            deadline=time.monotonic()+1.5
            while speeds[-1]!=0 and time.monotonic()<deadline:
                executor.spin_once(timeout_sec=.03)
            self.assertEqual(speeds[-1],0)
        finally:
            executor.shutdown()
            adapter.destroy_node()
            peer.destroy_node()
            rclpy.shutdown()


if __name__=="__main__":
    unittest.main()
