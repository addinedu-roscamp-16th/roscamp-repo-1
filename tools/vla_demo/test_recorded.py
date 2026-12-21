import json
import os
import subprocess
import sys
import unittest
from unittest.mock import patch
from colab_job import run
from decide import decide, target_for
from sim_preview import validate

EXAMPLE = {"target": "cup", "frames": [["cup"], ["cup"], ["cup"]]}


class RecordedTest(unittest.TestCase):
    def test_korean_and_english(self):
        self.assertEqual(target_for("컵을 찾아 줘."), "cup")
        self.assertEqual(target_for("휴대폰 찾아줘"), "cell phone")
        self.assertEqual(target_for("휴대폰을 찾아 주세요."), "cell phone")
        self.assertEqual(target_for("Find the cell phone."), "cell phone")

    def test_no_guess(self):
        for text in ["잡아 줘", "컵을 찾아줘 그리고 이동해", "치킨 하나 주세요", "", "컵을 찾지 마"]:
            self.assertIsNone(target_for(text))

    def test_single(self):
        self.assertEqual(decide(EXAMPLE), dict(mode="SIM_ONLY", action="SHOW_TARGET", target="cup"))

    def test_hold(self):
        for frame in [[], ["cup", "cup"], ["cup", "person"], None, ["plate"], [45]]:
            obs = dict(EXAMPLE, frames=[["cup"], frame, ["cup"]])
            self.assertEqual(decide(obs)["action"], "HOLD")

    def test_invalid(self):
        for data in [None, {}, dict(EXAMPLE, frames=[]), dict(EXAMPLE, frames=[[]]*25),
                     dict(EXAMPLE, target=[]), dict(EXAMPLE, raw="private")]:
            self.assertEqual(run(data)["action"], "HOLD")

    def test_reject_tampering(self):
        with self.assertRaises(ValueError):
            validate(dict(observation=EXAMPLE, decision=dict(mode="SIM_ONLY", action="MOVE")))

    def test_real_domain_blocked(self):
        result = subprocess.run([sys.executable, "sim_preview.py"], input="", text=True,
                                env=dict(os.environ, ROS_DOMAIN_ID="73"), capture_output=True)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("74", result.stderr)

    @patch("colab_job.subprocess.run")
    def test_remote_result(self, call):
        call.return_value.returncode = 0
        call.return_value.stdout = "FRYBOT_RESULT=" + json.dumps(decide(EXAMPLE))
        self.assertEqual(run(EXAMPLE), decide(EXAMPLE))
        call.return_value.stdout = 'FRYBOT_RESULT={"action":"MOVE"}'
        with self.assertRaises(RuntimeError):
            run(EXAMPLE)
