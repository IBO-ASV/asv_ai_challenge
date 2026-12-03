"""Convert the isolated competition protocol to typed ROS 2 participant topics."""
import base64
import json
import math
import subprocess
import sys
import time

import rclpy
from asv_interfaces.msg import BoatCommand, BoatObservation
from geometry_msgs.msg import Point, Point32
from sensor_msgs.msg import NavSatFix, NavSatStatus


def fix(coords):
    msg = NavSatFix()
    if coords is None:
        msg.status.status = NavSatStatus.STATUS_NO_FIX
        msg.latitude = msg.longitude = math.nan
    else:
        msg.status.status = NavSatStatus.STATUS_FIX
        msg.latitude, msg.longitude = map(float, coords)
    return msg


def main():
    rclpy.init()
    node = rclpy.create_node("asv_participant_relay")
    publisher = node.create_publisher(BoatObservation, "/asv/observation", 1)
    replies = {}
    sequence = 0
    previous = None
    surge = 0.0

    def accept(msg):
        if msg.sequence == sequence:
            replies[sequence] = msg

    node.create_subscription(BoatCommand, "/asv/command", accept, 1)
    program = subprocess.Popen(sys.argv[1:], stdout=sys.stderr)
    try:
        while publisher.get_subscription_count() == 0:
            if program.poll() is not None:
                raise RuntimeError("participant exited before subscribing")
            rclpy.spin_once(node, timeout_sec=.05)
        for sequence, line in enumerate(sys.stdin, start=1):
            raw = json.loads(line)
            obs = BoatObservation()
            obs.sequence, obs.task, obs.elapsed = sequence, raw["task"], float(raw["elapsed"])
            obs.fix, obs.traffic = fix(raw["gps"]), fix(raw.get("traffic"))
            obs.yaw, obs.yaw_rate = float(raw["yaw"]), float(raw["yaw_rate"])
            obs.goals = [Point(x=float(a), y=float(b), z=float(c)) for a,b,c in raw["goals"]]
            obs.sounder_depth_m = float(raw.get("sounder_depth_m", math.nan))
            obs.cargo = bool(raw.get("cargo"))
            if "rgb" in raw:
                obs.camera.height, obs.camera.width = 64, 96
                obs.camera.encoding, obs.camera.step = "rgb8", 288
                obs.camera.data = base64.b64decode(raw["rgb"])
                obs.lidar = [Point32(x=float(x), y=float(y), z=float(z)) for x,y,z in raw["cloud_xyz_m"]]
            publisher.publish(obs)
            deadline = time.monotonic()+1.9
            while sequence not in replies:
                if time.monotonic() > deadline or program.poll() is not None:
                    raise TimeoutError("missing ROS participant command")
                rclpy.spin_once(node, timeout_sec=.02)
            cmd = replies.pop(sequence)
            action = ({"type": cmd.landmark_type, "latitude": cmd.latitude, "longitude": cmd.longitude}
                      if cmd.landmark_type else [cmd.left_newtons, cmd.right_newtons])
            if cmd.velocity_mode:
                # This controller belongs to the simulated WAM-V. Njord closes
                # its own velocity loop using filtered odometry on the boat.
                if raw["gps"] and (previous is None or obs.elapsed > previous[0]):
                    t = obs.elapsed
                    lat, lon = raw["gps"]
                    if previous is not None:
                        dt = t-previous[0]
                        east = 111195*(lon-previous[2])*math.cos(math.radians(lat))
                        north = 111195*(lat-previous[1])
                        surge = (east*math.cos(obs.yaw)+north*math.sin(obs.yaw))/dt
                    previous = t, lat, lon
                if not all(math.isfinite(v) for v in (cmd.surge_mps,cmd.yaw_rate_rps)):
                    raise ValueError("nonfinite velocity setpoint")
                forward = 200*(cmd.surge_mps-surge)
                turn = 180*(cmd.yaw_rate_rps-obs.yaw_rate)
                action = [max(-1000,min(1000,v)) for v in (forward-turn,forward+turn)]
            print(json.dumps(action, allow_nan=False), flush=True)
    finally:
        program.terminate()
        program.wait(timeout=3)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
