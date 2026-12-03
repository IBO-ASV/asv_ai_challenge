import io
import json
import os
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import patch
from xml.etree import ElementTree as ET

from baseline import steer
from challenge import action, receive
import portal
from replay import render
from scenario import generate, TASKS


class ChallengeTests(unittest.TestCase):
    def test_seeded_worlds(self):
        with tempfile.TemporaryDirectory() as tmp:
            for task in TASKS:
                path, goals = generate(task, 18, Path(tmp))
                first = path.read_bytes()
                self.assertEqual(ET.parse(path).find("world").get("name"), path.stem)
                self.assertEqual(len(goals), 4 if task == "navigation" else 0)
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
            with patch.object(portal, "run", side_effect=lambda p,t,s,o: {"score":s}):
                self.assertTrue(portal.work_once())
            self.assertFalse(portal.work_once())
            self.assertIn("2.000", portal.page())
            self.assertIn(job[:10], portal.page())
            with portal.database() as db:
                self.assertNotEqual(db.execute("SELECT token FROM teams").fetchone()[0], token)

    def test_replay(self):
        with tempfile.TemporaryDirectory() as tmp:
            source, target = Path(tmp)/"data", Path(tmp)/"out.html"
            row = dict(observation=dict(elapsed=1, gps=[35, 140], yaw=0), action=[50, 50])
            source.write_text(json.dumps(row)+"\n")
            render(source, target)
            self.assertIn("const f=[[1, 35, 140, 0, 50, 50]]", target.read_text())

