import base64
import contextlib
import json
import os
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch
from xml.etree import ElementTree as ET

from baseline import landmark, steer
from challenge import action, receive
import portal
from replay import render
from scenario import generate, TASKS
from mission import Mission
from benchmark import summarize


class ChallengeTests(unittest.TestCase):
    def test_seeded_worlds(self):
        with tempfile.TemporaryDirectory() as tmp:
            for task in TASKS:
                path, goals = generate(task, 18, Path(tmp))
                first = path.read_bytes()
                self.assertEqual(ET.parse(path).find("world").get("name"), path.stem)
                expected = {"navigation": 4, "regatta": 3, "survey": 12, "delivery": 4, "gnss_dropout": 1,
                            "inspection": 3, "rescue": 2, "tracking": 1}
                self.assertEqual(len(goals), expected.get(task, 0))
                generate(task, 18, Path(tmp))
                self.assertEqual(first, path.read_bytes())
                generate(task, 19, Path(tmp))
                self.assertNotEqual(first, path.read_bytes())

    def test_control_and_protocol(self):
        obs = dict(gps=[0, 0], yaw=0, yaw_rate=0, goals=[[0, 0, 0], [.001, 0, 0]])
        thrust, index = steer(obs, 0)
        self.assertEqual(index, 1)
        self.assertLess(*action(thrust))
        for bad in ([True, 0], [float("nan"), 1], [1001, 0], [0], "0"):
            with self.assertRaises(ValueError):
                action(bad)
        read, write = os.pipe()
        with os.fdopen(read, "rb") as inp, os.fdopen(write, "wb", buffering=0) as out:
            out.write(b"[1,")
            out.write(b"2]\n")
            self.assertEqual(receive(inp, time.monotonic()+1, 10), [1, 2])
            with self.assertRaises(TimeoutError):
                receive(inp, time.monotonic()+0.01, 10)

    def test_submission_to_ranking(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(portal, "STATE", Path(tmp)):
            token = portal.register("ASV")
            with self.assertRaises(PermissionError):
                portal.submit("ASV", "wrong", TASKS[0], "pass")
            job = portal.submit("ASV", token, TASKS[0], "pass")
            with patch.object(portal, "built", return_value=contextlib.nullcontext("image")), \
                 patch.object(portal, "run", side_effect=lambda p,t,s,o,**kw: {"score":s}):
                self.assertTrue(portal.work_once())
            self.assertFalse(portal.work_once())
            self.assertIn("2.000", portal.page())
            self.assertIn(job[:10], portal.page())
            self.assertEqual(json.loads(portal.team_results("ASV", token))[0]["status"], "finished")
            with portal.database() as db:
                self.assertNotEqual(db.execute("SELECT token FROM teams").fetchone()[0], token)

    def test_replay(self):
        with tempfile.TemporaryDirectory() as tmp:
            source, target = Path(tmp)/"data", Path(tmp)/"out.html"
            row = dict(observation=dict(elapsed=1, gps=[35, 140], yaw=0), action=[50, 50])
            source.write_text(json.dumps(row)+"\n")
            render(source, target)
            self.assertIn("const f=[[1, 35, 140, 0, 50, 50]]", target.read_text())

    def test_landmark_report(self):
        pixels = bytearray(96 * 64 * 3)
        for y in range(28, 34):
            for x in range(47, 51):
                pixels[3*(96*y+x)] = 230
        obs = dict(rgb=base64.b64encode(pixels), yaw=0, gps=[35, 140])
        seen = set()
        report = action(landmark(obs, seen), "perception")
        self.assertEqual(report["type"], "mb_marker_buoy_red")
        self.assertGreater(report["longitude"], 140)
        self.assertEqual(landmark(obs, seen), [0, 0])

    def test_industrial_missions(self):
        goals = [[35, 140, 0], [35.001, 140, 0]]
        delivery = Mission("delivery", goals, 1)
        for t, gps in ((0, goals[0]), (3, goals[0]), (10, goals[1]), (13, goals[1])):
            delivery.observe({"elapsed": t, "gps": gps[:2]})
        result = {"collisions": 1}
        delivery.finish(result)
        self.assertEqual((result["deliveries"], result["score"]), (1, 190))
        survey = Mission("survey", goals, 1)
        for gps in goals:
            survey.observe({"gps": gps[:2]})
        survey.finish(result)
        self.assertEqual(result["coverage"], 1)
        self.assertLess(result["depth_rmse_m"], .25)

    def test_dataset_excludes_hidden_position(self):
        import io
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            row = {"observation": {"gps": None}, "position": [35, 140], "action": [1, 2]}
            (root/"replay.jsonl").write_text(json.dumps(row)+"\n")
            (root/"result.json").write_text(json.dumps(dict(task="gnss_dropout", seed=1, collisions=0, score=2)))
            out = io.StringIO()
            report, = summarize([root], out)
            self.assertEqual(report["mean_absolute_total_thrust_n"], 3)
            self.assertNotIn("position", json.loads(out.getvalue()))

