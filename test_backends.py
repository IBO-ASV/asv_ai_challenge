import contextlib
import io
import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from mission import Mission
import unity_backend


class ExtendedMissionTests(unittest.TestCase):
    def test_inspection_requires_heading_and_continuous_dwell(self):
        goal = [35,140,0]
        m = Mission("inspection", [goal], 11)
        for t,yaw in ((0,0),(3,1),(5,0),(8,0)):
            m.observe(dict(elapsed=t,gps=goal,yaw=yaw))
        self.assertEqual(m.index,0)
        m.observe(dict(elapsed=9,gps=goal,yaw=0))
        result = dict(collisions=1)
        m.finish(result)
        self.assertEqual(result["score"],90)

    def test_rescue_and_tracking(self):
        goals = [[35,140,0],[35.001,140,0]]
        rescue = Mission("rescue",goals,8)
        for t in (0,2):
            rescue.observe(dict(elapsed=t,gps=rescue.moving_target(t),yaw=0))
        self.assertEqual(rescue.index,1)
        for t in (3,5):
            rescue.observe(dict(elapsed=t,gps=goals[1],yaw=0))
        self.assertEqual(rescue.index,2)
        tracking = Mission("tracking",goals[:1],8)
        for t in range(11):
            target = tracking.moving_target(t)
            gps = [target[0]-math.degrees(8/6371000), target[1]]
            tracking.observe(dict(elapsed=t,gps=gps,yaw=0))
        result = dict(elapsed=10, collisions=0)
        tracking.finish(result)
        self.assertEqual(result["score"],100)

    def test_unity_protocol_contract(self):
        # Protocol fixture only. PhysX is exercised by the optional player test.
        with tempfile.TemporaryDirectory() as tmp:
            directory = Path(tmp)
            fixture = directory/"fixture"
            fixture.write_text("""#!/usr/bin/env python3
import json, sys
json.loads(input())
for i in range(6):
    print('ASV '+json.dumps(dict(east=i,north=0,yaw=0,yaw_rate=0,collisions=0)),flush=True)
    s=input()
    if s=='stop': break
    assert json.loads(s)==dict(left=1,right=2)
""")
            fixture.chmod(0o755)
            for task in unity_backend.TASKS:
                with self.subTest(task=task), patch("unity_backend.player_path",return_value=fixture), \
                     patch("builtins.input",return_value="[1,2]"), contextlib.redirect_stdout(io.StringIO()) as out:
                    unity_backend.trial(task,3,directory,duration=1)
                frames = [json.loads(s) for s in out.getvalue().splitlines()]
                self.assertEqual(len(frames),6)
                self.assertEqual(frames[-1]["result"]["state"],"finished")
                self.assertTrue(math.isfinite(frames[-1]["result"]["score"]))
