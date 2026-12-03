"""Produce a seeded VRX world and its participant-facing navigation chart."""
import math
import random
from pathlib import Path
from xml.etree import ElementTree as ET

TASKS = ("stationkeeping", "wayfinding", "navigation")
WORLDS = Path(__file__).parent / "vendor/vrx/vrx_gz/worlds"


def generate(task, seed, directory):
    if task not in TASKS:
        raise ValueError(task)
    rng = random.Random(seed)
    tree = ET.parse(WORLDS / f"{task}_task.sdf")
    world = tree.getroot().find("world")
    world.set("name", f"{task}_task")
    wind = world.find("plugin[@name='vrx::USVWind']")
    wind.find("wind_direction").text = str(rng.randrange(360))
    wind.find("wind_mean_velocity").text = f"{rng.uniform(0.2, 4):.4f}"
    wind.find("random_seed").text = str(rng.randrange(1, 2**31))
    goals = []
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

