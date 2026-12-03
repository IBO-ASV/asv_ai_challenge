"""Export only public practice telemetry and three reference perception scores."""
import argparse
import json
import math
from pathlib import Path


def export(station, perception, target):
    if len(perception) != 3:
        raise ValueError("provide one perception result for each practice seed 1, 2, 3")
    scores = {}
    for path in perception:
        obj = json.loads(path.read_text())
        if obj["task"] != "perception" or obj["state"] != "finished":
            raise ValueError("expected finished perception task")
        scores[obj["seed"]] = obj["score"]
    if sorted(scores) != [1, 2, 3]:
        raise ValueError("expected public seeds 1, 2, 3")
    track = []
    with station.open() as stream:
        for line in stream:
            obs = json.loads(line)["observation"]
            if obs["task"] != "stationkeeping":
                raise ValueError("expected stationkeeping")
            t = int(obs["elapsed"])
            if track and t <= track[-1][0]:
                continue
            lat, lon = obs["gps"]
            a, b, _ = obs["goals"][0]
            track.append([t, round(111195*(lon-b)*math.cos(math.radians(a)),2), round(111195*(lat-a),2)])
    if not track:
        raise ValueError("empty trace")
    data = dict(track=track, scores=[scores[i] for i in (1,2,3)])
    target.write_text("window.asvDemo = "+json.dumps(data, allow_nan=False)+";\n")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("station", type=Path)
    p.add_argument("perception", nargs=3, type=Path)
    p.add_argument("--output", type=Path, default=Path("site/demo.js"))
    args = p.parse_args()
    export(args.station, args.perception, args.output)
