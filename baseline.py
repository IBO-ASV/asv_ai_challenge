"""Reference participant. Run with Python 3; one JSON object per line."""
import json
import math
import sys


def steer(obs, index):
    lat, lon = obs["gps"]
    goals = obs["goals"]
    if not goals:
        return [0, 0], 0
    index = min(index, len(goals) - 1)
    target_lat, target_lon, heading = goals[index]
    north = math.radians(target_lat - lat) * 6371000
    east = math.radians(target_lon - lon) * 6371000 * math.cos(math.radians(lat))
    distance = math.hypot(east, north)
    if distance < 3 and index + 1 < len(goals):
        return steer(obs, index + 1)
    desired = heading if distance < 1.5 else math.atan2(north, east)
    error = math.remainder(desired - obs["yaw"], 2 * math.pi)
    thrust = min(450, 30 * distance) * max(0, math.cos(error))
    turn = max(-350, min(350, 260 * error - 65 * obs["yaw_rate"]))
    return [thrust - turn, thrust + turn], index


if __name__ == "__main__":
    waypoint = 0
    for line in sys.stdin:
        action, waypoint = steer(json.loads(line), waypoint)
        print(json.dumps(action, allow_nan=False), flush=True)

