"""Opt-in direction and units check for the compiled Unity Linux Player."""
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

from unity_backend import player_path


@unittest.skipUnless(os.environ.get("ASV_UNITY_LIVE_TEST") == "1", "set ASV_UNITY_LIVE_TEST=1 after building Unity")
class UnityPhysicsTest(unittest.TestCase):
    def trajectory(self,left,right):
        with tempfile.TemporaryDirectory() as tmp:
            controls = [dict(yaw=0,windEast=0,windNorth=0)] + [dict(left=left,right=right)]*10
            lines = "".join(json.dumps(c)+"\n" for c in controls)+"stop\n"
            run = subprocess.run([str(player_path()),"-nographics","-batchmode","-logFile",str(Path(tmp)/"engine.log")],
                                 input=lines,text=True,capture_output=True,timeout=60,check=True)
            states = [json.loads(s[4:]) for s in run.stdout.splitlines() if s.startswith("ASV ")]
            self.assertEqual(len(states),11)
            return states

    def test_enu_and_thrust(self):
        rest = self.trajectory(0,0)[-1]
        self.assertAlmostEqual(rest["east"],0,places=5)
        self.assertAlmostEqual(rest["north"],0,places=5)
        straight = self.trajectory(100,100)
        self.assertGreater(straight[-1]["east"],.5)
        self.assertLess(abs(straight[-1]["north"]),.02)
        # 200 N on 200 kg for 0.2 s, including ten semi-implicit integration steps and drag.
        self.assertGreater(straight[1]["east"],.018)
        self.assertLess(straight[1]["east"],.025)
        left_turn = self.trajectory(-100,100)[-1]
        self.assertGreater(left_turn["yaw"],0)
        self.assertGreater(left_turn["yaw_rate"],0)
        self.assertTrue(math.isfinite(left_turn["yaw"]))
