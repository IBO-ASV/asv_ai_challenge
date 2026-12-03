"""Summarize judged trials and export observation/action pairs for imitation learning."""
import argparse
import json
import math
from pathlib import Path
import statistics
from scenario import HIGH_SCORE


def track_metrics(path, dataset=None, trial=None):
    distance = 0
    previous = None
    steps = 0
    thrust_sum = 0
    with path.open() as stream:
        for line in stream:
            row = json.loads(line)
            obs = row["observation"]
            lat, lon = map(math.radians, obs["gps"] or row["position"])
            if previous:
                last_lat, last_lon = previous
                distance += 6371000 * math.hypot(lat-last_lat,
                                                (lon-last_lon)*math.cos((lat+last_lat)/2))
            previous = lat, lon
            force = row["action"]
            if isinstance(force, list):
                thrust_sum += sum(map(abs, force))
            if dataset:
                dataset.write(json.dumps({"trial": trial, "step": steps, "observation": obs,
                                          "action": force}, allow_nan=False)+"\n")
            steps += 1
    if not steps:
        raise ValueError(f"empty trace: {path}")
    return round(distance, 3), round(thrust_sum/steps, 3)


def summarize(paths, dataset=None):
    groups = {}
    for directory in paths:
        result = json.loads((directory/"result.json").read_text())
        name, seed = result["task"], result["seed"]
        backend = result.get("backend", "vrx")
        group = groups.setdefault((backend, name), {})
        if seed in group:
            raise ValueError(f"duplicate {name=} {seed=}, select one run per seed")
        distance, force = track_metrics(directory/"replay.jsonl", dataset, f"{backend}-{name}-{seed}")
        group[seed] = result["score"], result["collisions"], distance, force
    for (backend, task), trials in sorted(groups.items()):
        scores, collisions, distances, forces = zip(*trials.values())
        yield dict(backend=backend, task=task, seeds=sorted(trials), n=len(scores), mean=statistics.mean(scores),
                   median=statistics.median(scores), stddev=statistics.pstdev(scores),
                   worst=(min if task in HIGH_SCORE else max)(scores),
                   collisions=sum(collisions), mean_path_m=statistics.mean(distances),
                   mean_absolute_total_thrust_n=statistics.mean(forces))


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("trials", nargs="+", type=Path)
    p.add_argument("--dataset", type=Path, help="write a new imitation-learning JSONL dataset")
    args = p.parse_args()
    if args.dataset:
        # Publish only a complete dataset; avoid exposing a catch-all results directory.
        import tempfile
        import os
        with tempfile.NamedTemporaryFile(mode="w", dir=args.dataset.parent, delete=False) as out:
            temp = Path(out.name)
            try:
                report = list(summarize(args.trials, out))
                out.flush()
                os.link(temp, args.dataset)
            finally:
                temp.unlink()
    else:
        report = list(summarize(args.trials))
    print(json.dumps(report, indent=2))
