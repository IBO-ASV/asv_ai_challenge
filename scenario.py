"""Produce a seeded VRX world and its participant-facing navigation chart."""
import math
import json
import random
import re
from pathlib import Path
from xml.etree import ElementTree as ET

TASKS = ("stationkeeping", "wayfinding", "navigation", "perception", "regatta", "survey", "delivery",
         "gnss_dropout", "inspection", "rescue", "tracking")
HIGH_SCORE = {"navigation", "regatta", "survey", "delivery", "inspection", "rescue", "tracking"}
WORLDS = Path(__file__).parent / "vendor/vrx/vrx_gz/worlds"


def generate(task, seed, directory):
    if task not in TASKS:
        raise ValueError(task)
    rng = random.Random(seed)
    template = "stationkeeping" if task in ("regatta", "survey", "delivery", "gnss_dropout", "inspection", "rescue", "tracking") else task
    tree = ET.parse(WORLDS / f"{template}_task.sdf")
    world = tree.getroot().find("world")
    world.set("name", f"{task}_task")
    if world.find("plugin[@name='gz::sim::systems::NavSat']") is None:
        ET.SubElement(world, "plugin", filename="gz-sim-navsat-system", name="gz::sim::systems::NavSat")
    if task != "perception":
        renderer = world.find("plugin[@filename='gz-sim-sensors-system']")
        if renderer is not None:
            world.remove(renderer)
    wind = world.find("plugin[@name='vrx::USVWind']")
    wind.find("wind_direction").text = str(rng.randrange(360))
    wind.find("wind_mean_velocity").text = f"{rng.uniform(0.2, 4):.4f}"
    wind.find("random_seed").text = str(rng.randrange(1, 2**31))
    waves = world.find(".//message[@topic='/vrx/wavefield/parameters']")
    if waves is not None and waves.text:
        for key, value in (("direction", rng.uniform(-math.pi, math.pi)),
                           ("period", rng.uniform(4, 7)), ("gain", rng.uniform(0.1, 0.35))):
            pattern = rf'(key:\s*"{key}"\s*value\s*\{{\s*type:\s*DOUBLE\s*double_value:\s*)[-.\d]+'
            waves.text = re.sub(pattern, lambda m: m[1] + f"{value:.5f}", waves.text)
    # Keep goals within a small radius of the upstream navigable water.
    for pose in world.findall(".//goal_pose") + world.findall(".//waypoint/pose"):
        lat, lon, yaw = map(float, pose.text.split())
        lat += math.degrees(rng.uniform(-4, 4) / 6371000)
        lon += math.degrees(rng.uniform(-4, 4) / (6371000 * math.cos(math.radians(lat))))
        pose.text = f"{lat:.10f} {lon:.10f} {yaw:.8f}"
    goals = []
    if task == "gnss_dropout":
        goals.append(list(map(float, world.findtext(".//goal_pose").split())))
    if task in ("survey", "delivery", "inspection", "rescue", "tracking"):
        origin = world.find("spherical_coordinates")
        lat, lon = (float(origin.findtext(k)) for k in ("latitude_deg", "longitude_deg"))
        east0, north0 = -527 + rng.uniform(-2, 2), 183 + rng.uniform(-2, 2)
        cells = [(i if j%2 == 0 else 3-i, j) for j in range(3) for i in range(4)]
        routes = {"survey": cells, "delivery": [(0,0),(3,2),(1,1),(3,0)],
                  "inspection": [(0,0),(2,1),(3,3)], "rescue": [(1,1),(0,-2)], "tracking": [(0,0)]}
        for i, j in routes[task]:
            goals.append([lat + math.degrees((north0 + 8*j) / 6371000),
                          lon + math.degrees((east0 + 8*i) / (6371000*math.cos(math.radians(lat)))), 0])
    if task == "regatta":
        boats = [dict(model_name=name, model_type="wam-v",
                      position=dict(xyz=[-532+offset, 162, 0], rpy=[0, 0, 1.3]))
                 for name, offset in (("wamv", 0), ("rival", 10))]
        (directory / "boats.yaml").write_text(json.dumps(boats))
        origin = world.find("spherical_coordinates")
        lat, lon = (float(origin.findtext(k)) for k in ("latitude_deg", "longitude_deg"))
        for east, north in ((-525, 194), (-510, 220), (-496, 193)):
            goals.append([lat + math.degrees((north + rng.uniform(-2, 2)) / 6371000),
                          lon + math.degrees(east / (6371000 * math.cos(math.radians(lat)))), 0])
    for pose in world.findall(".//object_sequence/object/pose"):
        x, y, *rest = map(float, pose.text.split())
        pose.text = " ".join(map(str, [x + rng.uniform(-1, 1), y + rng.uniform(-1, 1), *rest]))
    if task == "navigation":
        course = next(i for i in world.findall("include") if "short_navigation_course" in i.findtext("uri"))
        x, y, z, roll, pitch, angle = map(float, course.findtext("pose").split())
        angle += rng.uniform(-0.12, 0.12)
        course.find("pose").text = f"{x} {y} {z} {roll} {pitch} {angle}"
        origin = world.find("spherical_coordinates")
        lat, lon = (float(origin.findtext(k)) for k in ("latitude_deg", "longitude_deg"))
        # Public chart, in course coordinates: three gate centres plus a departure point.
        for along in (0, -30, -60, -68):
            east = x + along * math.cos(angle) + 10 * math.sin(angle)
            north = y + along * math.sin(angle) - 10 * math.cos(angle)
            goals.append([lat + math.degrees(north / 6371000),
                          lon + math.degrees(east / (6371000 * math.cos(math.radians(lat)))),
                          angle + math.pi])
    path = directory / f"{task}_task.sdf"
    tree.write(path, encoding="utf-8", xml_declaration=True)
    return path, goals

