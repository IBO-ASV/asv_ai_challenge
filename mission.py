"""Trusted judges for charted hydrographic sampling and staged cargo transfer."""
import math
import random
import statistics


def separation(a, b):
    return 111195 * math.hypot(a[0]-b[0], (a[1]-b[1])*math.cos(math.radians(a[0])))


class Mission:
    def __init__(self, task, goals, seed):
        self.task = task
        self.goals = goals
        self.index = 0
        self.arrival = None
        self.samples = {}
        self.rng = random.Random(seed)
        self.phase = self.rng.uniform(0, math.tau)

    def depth(self, gps):
        origin = self.goals[0]
        x = 111195 * (gps[1]-origin[1]) * math.cos(math.radians(origin[0]))
        y = 111195 * (gps[0]-origin[0])
        return 8 + 1.8*math.sin(self.phase+x/14) + math.cos(y/8-self.phase)

    def observe(self, obs):
        if self.task == "delivery":
            if self.index < len(self.goals):
                target = self.goals[self.index]
                if separation(obs["gps"], target) <= 3:
                    if self.arrival is None:
                        self.arrival = obs["elapsed"]
                    if obs["elapsed"] - self.arrival >= 3:
                        self.index += 1
                        self.arrival = None
                else:
                    self.arrival = None
            obs["goals"] = self.goals[self.index:self.index+1]
            obs["cargo"] = bool(self.index%2)
            return
        reading = self.depth(obs["gps"]) + self.rng.gauss(0, 0.05)
        obs["sounder_depth_m"] = round(reading, 3)
        distances = [separation(obs["gps"], p) for p in self.goals]
        cell = min(range(len(distances)), key=distances.__getitem__)
        if distances[cell] <= 4:
            self.samples.setdefault(cell, []).append(reading)

    def finish(self, result):
        if self.task == "delivery":
            result.update(transfers=self.index, deliveries=self.index//2,
                          score=100*self.index-10*result["collisions"])
        else:
            errors = [(statistics.mean(samples)-self.depth(self.goals[idx]))**2
                      for idx, samples in self.samples.items()]
            rmse = math.sqrt(statistics.mean(errors)) if errors else None
            coverage = len(errors)/len(self.goals)
            result.update(coverage=coverage, depth_rmse_m=rmse,
                          score=100*coverage/(1+(rmse or 0))-5*result["collisions"])
