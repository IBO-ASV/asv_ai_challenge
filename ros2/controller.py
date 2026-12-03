"""Example typed ROS 2 controller for charted tasks."""
import rclpy
from asv_interfaces.msg import BoatCommand, BoatObservation
from sensor_msgs.msg import NavSatStatus
from baseline import steer


def main():
    rclpy.init()
    node = rclpy.create_node("participant")
    pub = node.create_publisher(BoatCommand, "/asv/command", 1)
    waypoint = 0

    def control(msg):
        nonlocal waypoint
        cmd = BoatCommand(sequence=msg.sequence)
        if msg.fix.status.status != NavSatStatus.STATUS_NO_FIX:
            obs = dict(gps=[msg.fix.latitude,msg.fix.longitude], goals=[[p.x,p.y,p.z] for p in msg.goals],
                       yaw=msg.yaw, yaw_rate=msg.yaw_rate)
            thrust, waypoint = steer(obs, waypoint)
            cmd.left_newtons, cmd.right_newtons = map(float, thrust)
        pub.publish(cmd)

    node.create_subscription(BoatObservation, "/asv/observation", control, 1)
    rclpy.spin(node)


if __name__ == "__main__":
    main()
