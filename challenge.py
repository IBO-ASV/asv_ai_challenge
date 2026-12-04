"""Run paired isolated containers and record authoritative VRX results."""
import argparse
import signal
import sys
import unity_backend
import contextlib
import json
import math
import os
from pathlib import Path
import select
import subprocess
import tempfile
import threading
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


def action(raw, task=None):
    if task == "perception" and isinstance(raw, dict):
        if set(raw) != {"type", "latitude", "longitude"} or raw["type"] not in (
                "mb_marker_buoy_red", "mb_marker_buoy_green", "mb_marker_buoy_black"):
            raise ValueError("invalid landmark report")
        for field, limit in (("latitude", 90), ("longitude", 180)):
            if type(raw[field]) not in (int, float) or not -limit <= raw[field] <= limit:
                raise ValueError("invalid landmark coordinates")
        return raw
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
    payload = memoryview((json.dumps(value, allow_nan=False) + "\n").encode())
    os.set_blocking(proc.stdin.fileno(), False)
    deadline = time.monotonic() + 2
    while payload:
        left = deadline - time.monotonic()
        if left <= 0 or not select.select([], [proc.stdin], [], left)[1]:
            raise TimeoutError("container did not consume its input")
        count = os.write(proc.stdin.fileno(), payload[:4096])
        payload = payload[count:]


@contextlib.contextmanager
def participant(policy, image=None, log_path=None):
    policy = Path(policy).resolve(strict=True)
    program = ["--pull=never", "--", image] if image else [
        "-v", f"{policy}:/policy.py:ro", "--entrypoint", "/usr/bin/python3",
        SIM, "-I", "-B", "-u", "/policy.py",
    ]
    with container([
        "--network=none", "--read-only", "--cap-drop=ALL", "--security-opt=no-new-privileges",
        "--user=65534:65534", "--pids-limit=128", "--memory=512m", "--memory-swap=512m",
        "--cpus=1", "--tmpfs=/tmp:size=16m,noexec,nosuid",
        "-e", "HOME=/tmp", "-e", "ROS_HOME=/tmp/ros", *program,
    ], subprocess.PIPE) as proc:
        tail = bytearray()

        def drain():
            for block in iter(lambda: proc.stderr.read(8192), b""):
                tail.extend(block)
                del tail[:-16384]

        reader = threading.Thread(target=drain, daemon=True)
        reader.start()
        try:
            yield proc
        finally:
            # The outer container manager removes the process on exit.
            proc.stdin.close()
            reader.join(timeout=0.3)
            if log_path is not None:
                log_path.write_bytes(bytes(tail))


def response(controller, obs, deadline, task):
    send(controller, obs)
    return action(receive(controller.stdout, min(deadline, time.monotonic() + 2), 256), task)


@contextlib.contextmanager
def simulator(task, seed, output):
    with tempfile.TemporaryDirectory() as tmp, contextlib.ExitStack() as stack:
        trial = Path(tmp)
        world, chart = generate(task, seed, trial)
        (trial / "chart.json").write_text(json.dumps({"task": task, "goals": chart, "seed": seed}))
        launch = (
            "set -e; source /opt/ros_gz_ws/install/setup.bash; source /ws/install/setup.bash; "
            "export GZ_CONFIG_PATH=${GZ_CONFIG_PATH:-}:/usr/share/gz; "
            'if test "$1" = perception_task; then python3 /camera_setup.py; fi; '
            'config=(); if test -f /trial/boats.yaml; then config=(config_file:=/trial/boats.yaml); fi; '
            'ros2 launch vrx_gz competition.launch.py "${config[@]}" "world:=/trial/$1" headless:=True '
            'competition_mode:=True extra_gz_args:=--headless-rendering >&2 & '
            'exec python3 -u /bridge.py'
        )
        sim_log = stack.enter_context((output / "simulator.log").open("wb"))
        sim = stack.enter_context(container([
            "--shm-size=512m", "-e", "LIBGL_ALWAYS_SOFTWARE=1",
            "-e", "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST", "-e", f"GZ_PARTITION={uuid.uuid4().hex}",
            "-v", "ibo-vrx-fuel:/root/.gz/fuel", "-v", f"{trial}:/trial:ro",
            "-v", f"{ROOT / 'bridge.py'}:/bridge.py:ro", "-v", f"{ROOT / 'mission.py'}:/mission.py:ro",
            "-v", f"{ROOT / 'camera_setup.py'}:/camera_setup.py:ro",
            "--entrypoint", "/bin/bash",
            SIM, "-c", launch, "bash", world.stem,
        ], sim_log))
        yield sim


@contextlib.contextmanager
def unity_simulator(task, seed, output):
    if not unity_backend.player_path().is_file():
        raise FileNotFoundError("Build the Unity Linux Player first (see UNITY.md)")
    with (output/"simulator.log").open("w") as log:
        proc = subprocess.Popen([sys.executable, "-u", str(ROOT/"unity_backend.py"), task,
                                 str(seed), str(output.resolve())],stdin=subprocess.PIPE,
                                stdout=subprocess.PIPE,stderr=log,start_new_session=True,bufsize=0)
        try:
            yield proc
        finally:
            proc.stdin.close()
            proc.stdout.close()
            try:
                os.killpg(proc.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            proc.wait(timeout=15)


def run(policy, task, seed, output, opponent=None, image=None, backend="vrx"):
    if backend not in ("unity","vrx") or (backend=="unity" and task not in unity_backend.TASKS):
        raise ValueError("unsupported backend/task combination")
    if opponent and task != "regatta":
        raise ValueError("--opponent requires regatta")
    output.mkdir(parents=True, exist_ok=False)
    with contextlib.ExitStack() as stack:
        controller = stack.enter_context(participant(policy, image, output / "participant.log"))
        if task == "regatta":
            rival = stack.enter_context(participant(opponent or ROOT / "baseline.py",
                                                   log_path=output / "opponent.log"))
        engine = unity_simulator if backend == "unity" else simulator
        sim = stack.enter_context(engine(task, seed, output))
        deadline = time.monotonic() + 1800
        steps = 0
        with (output / "replay.jsonl").open("w") as replay:
            while True:
                msg = receive(sim.stdout, deadline, 65536)
                if "result" in msg:
                    result = msg["result"]
                    if not steps or result["state"] != "finished" or not math.isfinite(result["score"]):
                        raise RuntimeError("trial ended without valid observations or final score")
                    result.update(task=task, seed=seed, steps=steps, backend=backend)
                    (output / "result.json").write_text(json.dumps(result, allow_nan=False))
                    return result
                obs = msg["observation"]
                command = response(controller, obs, deadline, task)
                msg["action"] = command
                if task == "regatta":
                    msg["opponent_action"] = response(rival, msg["opponent"], deadline, task)
                    send(sim, [command, msg["opponent_action"]])
                else:
                    send(sim, command)
                replay.write(json.dumps(msg) + "\n")
                steps += 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("task", choices=TASKS)
    parser.add_argument("--backend", choices=("vrx","unity"), default="vrx")
    parser.add_argument("--seed", type=int, default=1)
    parser.add_argument("--policy", type=Path, default=ROOT / "baseline.py")
    parser.add_argument("--opponent", type=Path)
    parser.add_argument("--controller-image", help="local OCI image with a JSON-lines entrypoint")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(run(args.policy, args.task, args.seed, args.output, args.opponent, args.controller_image, args.backend)))

