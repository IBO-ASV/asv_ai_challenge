"""Run paired isolated containers and record authoritative VRX results."""
import argparse
import contextlib
import json
import math
import os
from pathlib import Path
import select
import subprocess
import tempfile
import time
import uuid

from scenario import TASKS, generate

ROOT = Path(__file__).resolve().parent
SIM = "ghcr.io/osrf/vrx-builder@sha256:6f8913e17bb922f4213e7f4852bc277977ed2db4a2e22df9ffb01a12cf55c09f"
# Use the system Python shipped in the same pinned Ubuntu image for participants.


def receive(stream, deadline, limit):
    data = bytearray()
    while len(data) <= limit:
        left = deadline - time.monotonic()
        if left <= 0 or not select.select([stream], [], [], left)[0]:
            raise TimeoutError("protocol response exceeded deadline")
        part = os.read(stream.fileno(), min(4096, limit + 1 - len(data)))
        if not part:
            raise RuntimeError("container closed its protocol stream")
        data.extend(part)
        if b"\n" in data:
            if not data.endswith(b"\n") or data.count(b"\n") != 1:
                raise ValueError("expected exactly one protocol response")
            return json.loads(data)
    raise ValueError("protocol message too large")


def action(raw):
    if not isinstance(raw, list) or len(raw) != 2:
        raise ValueError("expected [left, right] thrust")
    for value in raw:
        if type(value) not in (int, float) or not -1000 <= value <= 1000:
            raise ValueError("invalid thrust")
    return raw


@contextlib.contextmanager
def container(args, log):
    name = f"ibo-{uuid.uuid4().hex}"
    proc = subprocess.Popen(["docker", "run", "--rm", "--init", "-i", "--name", name,
                             "--log-driver=none", *args], stdin=subprocess.PIPE,
                            stdout=subprocess.PIPE, stderr=log, bufsize=0)
    try:
        yield proc
    finally:
        subprocess.run(["docker", "rm", "-f", name], capture_output=True, timeout=30)
        proc.terminate()
        proc.wait(timeout=15)
        proc.stdin.close()
        proc.stdout.close()


def send(proc, value):
    proc.stdin.write((json.dumps(value, allow_nan=False) + "\n").encode())
    proc.stdin.flush()


def run(policy, task, seed, output):
    policy = Path(policy).resolve(strict=True)
    output.mkdir(parents=True, exist_ok=False)
    with tempfile.TemporaryDirectory() as tmp, contextlib.ExitStack() as stack:
        trial = Path(tmp)
        world, chart = generate(task, seed, trial)
        (trial / "chart.json").write_text(json.dumps(chart))
        launch = (
            "set -e; source /opt/ros_gz_ws/install/setup.bash; source /ws/install/setup.bash; "
            "export GZ_CONFIG_PATH=${GZ_CONFIG_PATH:-}:/usr/share/gz; "
            'ros2 launch vrx_gz competition.launch.py "world:=/trial/$1" headless:=True '
            'competition_mode:=True extra_gz_args:=--headless-rendering >&2 & '
            'exec python3 -u /bridge.py'
        )
        sim_log = stack.enter_context((output / "simulator.log").open("wb"))
        controller = stack.enter_context(container([
            "--network=none", "--read-only", "--cap-drop=ALL", "--security-opt=no-new-privileges",
            "--user=65534:65534", "--pids-limit=48", "--memory=256m", "--memory-swap=256m",
            "--cpus=1", "--tmpfs=/tmp:size=16m,noexec,nosuid", "-v", f"{policy}:/policy.py:ro",
            "--entrypoint", "/usr/bin/python3", SIM, "-I", "-B", "-u", "/policy.py",
        ], subprocess.DEVNULL))
        sim = stack.enter_context(container([
            "--shm-size=512m", "-e", "LIBGL_ALWAYS_SOFTWARE=1",
            "-v", "ibo-vrx-fuel:/root/.gz/fuel", "-v", f"{trial}:/trial:ro",
            "-v", f"{ROOT / 'bridge.py'}:/bridge.py:ro", "--entrypoint", "/bin/bash",
            SIM, "-c", launch, "bash", world.stem,
        ], sim_log))
        deadline = time.monotonic() + 1800
        steps = 0
        with (output / "replay.jsonl").open("w") as replay:
            while True:
                msg = receive(sim.stdout, deadline, 65536)
                if "result" in msg:
                    result = msg["result"]
                    if not steps or result["state"] != "finished" or not math.isfinite(result["score"]):
                        raise RuntimeError("trial ended without valid observations or final score")
                    result.update(task=task, seed=seed, steps=steps)
                    (output / "result.json").write_text(json.dumps(result, allow_nan=False))
                    return result
                obs = msg["observation"]
                send(controller, obs)
                command = action(receive(controller.stdout, min(deadline, time.monotonic() + 2), 256))
                send(sim, command)
                replay.write(json.dumps({"observation": obs, "action": command}) + "\n")
                steps += 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("task", choices=TASKS)
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--policy", type=Path, default=ROOT / "baseline.py")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(run(args.policy, args.task, args.seed, args.output)))

