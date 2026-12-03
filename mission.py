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
        self.last_elapsed = 0.
        self.on_station = 0.
        self.samples = {}
        self.rng = random.Random(seed)
        self.phase = self.rng.uniform(0, math.tau)

    def depth(self, gps):
        origin = self.goals[0]
        x = 111195 * (gps[1]-origin[1]) * math.cos(math.radians(origin[0]))
        y = 111195 * (gps[0]-origin[0])
        return 8 + 1.8*math.sin(self.phase+x/14) + math.cos(y/8-self.phase)

    def moving_target(self, t):
        lat, lon, _ = self.goals[0]
        if self.task == "rescue":
            east, north = .12*t, 2*math.sin(t/30+self.phase)
        else:
            angle = t/32+self.phase
            east, north = 12*math.cos(angle), 12*math.sin(angle)
        return [lat+math.degrees(north/6371000),
                lon+math.degrees(east/(6371000*math.cos(math.radians(lat)))), 0.]

    def observe(self, obs):
        if self.task in ("inspection", "rescue", "tracking"):
            t = obs["elapsed"]
            if self.task == "tracking":
                target = self.moving_target(t)
                # Follow at an 8 m offset south of the published vessel track.
                obs["traffic"] = target[:2]
                goal = [target[0]-math.degrees(8/6371000), target[1], 0.]
                obs["goals"] = [goal]
                if separation(obs["gps"], goal) <= 3:
                    self.on_station += max(0, t-self.last_elapsed)
                self.last_elapsed = t
                return
            if self.index < len(self.goals):
                target = self.moving_target(t) if self.task == "rescue" and self.index == 0 else self.goals[self.index]
                close = separation(obs["gps"], target) <= 3
                aligned = abs(math.remainder(obs["yaw"]-target[2], math.tau)) <= math.radians(25)
                if close and (self.task == "rescue" or aligned):
                    if self.arrival is None:
                        self.arrival = t
                    if t-self.arrival >= (4 if self.task == "inspection" else 2):
                        self.index += 1
                        self.arrival = None
                else:
                    self.arrival = None
                obs["goals"] = [target] if self.index < len(self.goals) else []
            else:
                obs["goals"] = []
            if self.task == "rescue":
                obs["survivor_aboard"] = self.index == 1
            return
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
        if self.task == "tracking":
            result.update(seconds_in_formation=self.on_station,
                          score=100*self.on_station/max(result["elapsed"], .2)-5*result["collisions"])
        elif self.task in ("inspection", "rescue"):
            result.update(stages_completed=self.index, score=100*self.index-10*result["collisions"])
        elif self.task == "delivery":
            result.update(transfers=self.index, deliveries=self.index//2,
                          score=100*self.index-10*result["collisions"])
        else:
            errors = [(statistics.mean(samples)-self.depth(self.goals[idx]))**2
                      for idx, samples in self.samples.items()]
            rmse = math.sqrt(statistics.mean(errors)) if errors else None
            coverage = len(errors)/len(self.goals)
            result.update(coverage=coverage, depth_rmse_m=rmse,
                          score=100*coverage/(1+(rmse or 0))-5*result["collisions"])
