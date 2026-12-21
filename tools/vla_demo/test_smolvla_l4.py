"""No Colab request, no model download, no ROS context."""
import os
from pathlib import Path
import runpy
import subprocess
import tempfile
import unittest
from unittest.mock import patch

HERE = Path(__file__).resolve().parent


class L4Tests(unittest.TestCase):
    @patch("subprocess.run")
    @patch("subprocess.check_output", return_value="Tesla T4\n")
    def test_reject_before_install(self, query, run):
        with patch("builtins.print"), self.assertRaisesRegex(RuntimeError, "L4 required"):
            runpy.run_path(str(HERE / "smolvla_l4.py"))
        run.assert_not_called()

    def test_launcher(self):
        with tempfile.TemporaryDirectory() as temp:
            stub = Path(temp) / "colab"
            stub.write_text('#!/bin/bash\necho "$@" >> "$LOG"\nexit 1\n')
            stub.chmod(0o700)
            log = Path(temp) / "log"
            env = dict(os.environ, PATH=temp+":"+os.environ["PATH"], LOG=str(log))
            for args in (["--gpu", "T4"], []):
                proc = subprocess.run(["bash", str(HERE / "run_smolvla_l4.sh"), *args],
                                      env=env, capture_output=True)
                self.assertNotEqual(proc.returncode, 0)
            commands = log.read_text().splitlines()
            self.assertEqual(len(commands), 1)
            self.assertIn("--gpu L4", commands[0])
