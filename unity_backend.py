"""Translate Unity ENU rigid-body states into the existing competition protocol."""
import argparse
import json
import math
import os
from pathlib import Path
import random
import subprocess
import sys
import tempfile
from xml.etree import ElementTree as ET

from mission import Mission, separation
from scenario import generate

TASKS = ("stationkeeping", "wayfinding", "gnss_dropout", "survey", "delivery", "inspection", "rescue", "tracking")
DEFAULT_PLAYER = Path(__file__).resolve().parent / "unity/Build/ASV.x86_64"


def player_path():
    return Path(os.environ.get("ASV_UNITY_PLAYER", DEFAULT_PLAYER)).resolve()


def trial(task, seed, output, duration=300):
    if task not in TASKS:
        raise ValueError("unsupported Unity event")
    with tempfile.TemporaryDirectory() as tmp:
        path, goals = generate(task, seed, Path(tmp))
        world = ET.parse(path)
    origin = world.find(".//spherical_coordinates")
    lat = float(origin.findtext("latitude_deg")) + math.degrees(162/6371000)
    lon = float(origin.findtext("longitude_deg")) - math.degrees(532/(6371000*math.cos(math.radians(float(origin.findtext("latitude_deg"))))))
    if task == "stationkeeping":
        goals = [list(map(float,world.findtext(".//goal_pose").split()))]
    if task == "wayfinding":
        goals = [list(map(float,p.text.split())) for p in world.findall(".//waypoint/pose")]
    mission = None if task in ("wayfinding","stationkeeping","gnss_dropout") else Mission(task,goals,seed)
    errors = [math.inf]*len(goals)
    total_error = 0.
    rng = random.Random(seed)
    config = dict(yaw=1., windEast=rng.uniform(-12,12), windNorth=rng.uniform(-12,12))
    with (output/"unity-player.log").open("w") as log:
        proc = subprocess.Popen([str(player_path()), "-batchmode","-nographics","-logFile",
                                 str((output/"unity-engine.log").resolve())], stdin=subprocess.PIPE,
                                stdout=subprocess.PIPE,stderr=log,text=True,bufsize=1)
        try:
            print(json.dumps(config), file=proc.stdin, flush=True)
            for step in range(duration*5+1):
                for line in proc.stdout:
                    if line.startswith("ASV "):
                        state = json.loads(line[4:])
                        break
                    log.write(line)
                else:
                    raise RuntimeError("Unity exited before returning its next state")
                t = step/5
                gps = [lat+math.degrees(state["north"]/6371000),
                       lon+math.degrees(state["east"]/(6371000*math.cos(math.radians(lat))))]
                obs = dict(task=task, gps=gps, yaw=state["yaw"], yaw_rate=state["yaw_rate"],
                           elapsed=t, goals=goals)
                if mission:
                    mission.observe(obs)
                else:
                    for i,g in enumerate(goals):
                        error = separation(gps,g) + abs(math.remainder(obs["yaw"]-g[2],math.tau))
                        errors[i] = min(errors[i],error)
                        if i == 0 and step > 0:
                            total_error += error
                if step == duration*5:
                    result = dict(state="finished", elapsed=t, collisions=state["collisions"],timed_out=True)
                    if mission:
                        mission.finish(result)
                    else:
                        result["score"] = sum(errors)/len(errors) if task=="wayfinding" else total_error/step
                    print("stop",file=proc.stdin,flush=True)
                    if proc.wait(timeout=15):
                        raise RuntimeError("Unity exited with an error")
                    print(json.dumps({"result":result},allow_nan=False),flush=True)
                    return
                frame = {"observation": obs}
                if task=="gnss_dropout" and 12 <= t%40 < 26:
                    frame["position"],obs["gps"] = gps,None
                print(json.dumps(frame,allow_nan=False),flush=True)
                left,right = json.loads(input())
                print(json.dumps(dict(left=left,right=right),allow_nan=False), file=proc.stdin,flush=True)
        finally:
            proc.stdin.close()
            proc.stdout.close()
            if proc.poll() is None:
                proc.kill()
                proc.wait()


if __name__ == "__main__":
    p=argparse.ArgumentParser()
    p.add_argument("task",choices=TASKS)
    p.add_argument("seed",type=int)
    p.add_argument("output",type=Path)
    args=p.parse_args()
    trial(args.task,args.seed,args.output)
