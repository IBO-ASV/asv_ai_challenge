"""Opt-in live Gazebo test for every competition adapter on Linux."""
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from xml.etree import ElementTree as ET

from challenge import ROOT, run
from scenario import TASKS, generate


@unittest.skipUnless(os.environ.get("ASV_LIVE_TEST") == "1", "set ASV_LIVE_TEST=1 for Gazebo")
class GazeboTests(unittest.TestCase):
    def test_closed_loop(self):
        def short_trial(task, seed, output):
            path, chart = generate(task, seed, output)
            tree = ET.parse(path)
            # Preserve spawning and release; shorten only the scoring interval.
            tree.find(".//running_state_duration").text = "25"
            tree.write(path, encoding="utf-8", xml_declaration=True)
            return path, chart

        parent = ROOT / "runs"
        parent.mkdir(exist_ok=True)
        folder = Path(tempfile.mkdtemp(prefix="integration-", dir=parent))
        with patch("challenge.generate", short_trial):
            for task in TASKS:
                with self.subTest(task=task):
                    result = run(ROOT/"baseline.py", task, 13, folder/task)
                    self.assertGreater(result["steps"], 0)
                    self.assertEqual(result["state"], "finished")
