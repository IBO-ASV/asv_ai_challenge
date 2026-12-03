"""Live stationkeeping environment using the competition Gazebo and ROS adapter."""
import math
from pathlib import Path
import tempfile
import time

import gymnasium as gym
import numpy as np

from challenge import action, receive, send, simulator


class StationkeepingEnv(gym.Env):
    """ENU target error, heading sine/cosine, target yaw error and measured yaw rate."""

    def __init__(self, output="runs/training"):
        self.output = Path(output)
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, shape=(6,), dtype=np.float32)
        self.action_space = gym.spaces.Box(-1, 1, shape=(2,), dtype=np.float32)
        self.session = None
        self.last = None

    def observe(self):
        frame = receive(self.sim.stdout, self.deadline, 65536)
        if "result" in frame:
            return None, frame["result"]
        obs = frame["observation"]
        lat, lon = obs["gps"]
        a, b, target = obs["goals"][0]
        self.last = np.array([111195*(b-lon)*math.cos(math.radians(lat)), 111195*(a-lat),
                              math.sin(obs["yaw"]), math.cos(obs["yaw"]),
                              math.remainder(target-obs["yaw"], math.tau), obs["yaw_rate"]], dtype=np.float32)
        return self.last.copy(), {"elapsed": obs["elapsed"]}

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        self.close()
        self.output.mkdir(parents=True, exist_ok=True)
        folder = Path(tempfile.mkdtemp(dir=self.output, prefix="episode-"))
        trial_seed = int(self.np_random.integers(0, 2**31)) if seed is None else seed
        self.session = simulator("stationkeeping", trial_seed, folder)
        try:
            self.sim = self.session.__enter__()
            self.deadline = time.monotonic()+1800
            obs, info = self.observe()
            if obs is None:
                raise RuntimeError("episode ended before the first observation")
            return obs, {**info, "seed": trial_seed}
        except BaseException:
            self.close()
            raise

    def step(self, thrust):
        if self.session is None:
            raise RuntimeError("reset the environment before stepping")
        value = np.asarray(thrust, dtype=np.float32)
        if not self.action_space.contains(value):
            raise ValueError("expected two normalized thrust commands")
        try:
            send(self.sim, action((value.astype(float)*1000).tolist()))
            obs, info = self.observe()
            if obs is None:
                self.close()
                return self.last.copy(), -info["score"], False, True, info
            return obs, -float(np.hypot(*obs[:2])), False, False, info
        except BaseException:
            self.close()
            raise

    def close(self):
        if self.session is not None:
            self.session.__exit__(None, None, None)
            self.session = None
