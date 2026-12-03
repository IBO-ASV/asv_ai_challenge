"""Reference participant. Run with Python 3; one JSON object per line."""
import base64
import json
import math
import sys


def landmark(obs, reported):
    """Estimate red/green buoy position from its apparent width in the camera."""
    pixels = base64.b64decode(obs["rgb"])
    focal = 48 / math.tan(math.radians(40))
    for color in ("red", "green"):
        if color in reported:
            continue
        columns = []
        for y in range(15, 55):
            for x in range(96):
                idx = 3 * (96 * y + x)
                r, g, b = pixels[idx:idx+3]
                signal, other = (r, g) if color == "red" else (g, r)
                if signal > 75 and signal > 1.65 * max(other, b):
                    columns.append(x)
        if len(columns) < 4:
            continue
        lo, hi = min(columns), max(columns)
        width = hi - lo + 1
        if not 2 <= width <= 18:
            continue
        bearing = obs["yaw"] - math.atan(((lo + hi)/2 - 47.5) / focal)
        distance = 0.65 * focal / width
        lat, lon = obs["gps"]
        reported.add(color)
        return {"type": "mb_marker_buoy_" + color,
                "latitude": lat + math.degrees(distance * math.sin(bearing) / 6371000),
                "longitude": lon + math.degrees(distance * math.cos(bearing) /
                                                (6371000 * math.cos(math.radians(lat))))}
    return [0, 0]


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
    reported = set()
    last_fix = None
    last_time = None
    speed = 0
    for line in sys.stdin:
        obs = json.loads(line)
        if obs.get("task") == "gnss_dropout":
            now = obs["elapsed"]
            if obs["gps"] is None and last_fix is not None:
                # Constant-speed dead reckoning, steered by the current IMU heading.
                distance = speed * (now-last_time)
                lat, lon = last_fix
                obs["gps"] = [lat + math.degrees(distance*math.sin(obs["yaw"])/6371000),
                              lon + math.degrees(distance*math.cos(obs["yaw"])/
                                                 (6371000*math.cos(math.radians(lat))))]
            elif last_fix is not None and now > last_time:
                lat, lon = obs["gps"]
                speed = min(4, 111195 * math.hypot(lat-last_fix[0],
                            (lon-last_fix[1])*math.cos(math.radians(lat)))/(now-last_time))
            if obs["gps"] is None:
                print("[0,0]", flush=True)
                continue
            if now != last_time:
                last_fix, last_time = obs["gps"], now
        if "rgb" in obs:
            action = landmark(obs, reported)
        else:
            action, waypoint = steer(obs, waypoint)
        print(json.dumps(action, allow_nan=False), flush=True)

