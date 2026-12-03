"""Example portable ROS controller. Publishes body velocity setpoints for a geographic goal."""
import math
import rclpy
from asv_interfaces.msg import BoatCommand, BoatObservation
from sensor_msgs.msg import NavSatStatus


def main():
    rclpy.init()
    node = rclpy.create_node("asv_velocity_policy")
    output = node.create_publisher(BoatCommand, "/asv/command", 1)

    def follow(obs):
        cmd = BoatCommand(sequence=obs.sequence, velocity_mode=True)
        if obs.goals and obs.fix.status.status != NavSatStatus.STATUS_NO_FIX:
            goal = obs.goals[0]
            dx = 111195*(goal.y-obs.fix.longitude)*math.cos(math.radians(obs.fix.latitude))
            dy = 111195*(goal.x-obs.fix.latitude)
            dist = math.hypot(dx,dy)
            angle = goal.z if dist < 1.5 else math.atan2(dy,dx)
            error = math.remainder(angle-obs.yaw, math.tau)
            cmd.surge_mps = min(.4,.08*dist)*max(0,math.cos(error)) if dist >= 1.5 else 0.
            cmd.yaw_rate_rps = max(-.4,min(.4,.7*error))
        output.publish(cmd)

    node.create_subscription(BoatObservation, "/asv/observation", follow, 1)
    rclpy.spin(node)


if __name__ == "__main__":
    main()
