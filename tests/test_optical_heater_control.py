"""Run the Teensy optical heater policy against RTD samples on a host compiler."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest


class TestOpticalHeaterControl(unittest.TestCase):
    def test_relay_transitions(self):
        tests = Path(__file__).resolve().parent
        firmware = tests.parent / "pnc/firmware/teensy"
        with tempfile.TemporaryDirectory() as work:
            binary = Path(work) / "optical-heater"
            subprocess.run([
                os.environ.get("CXX", "g++"), "-std=c++17", "-iquote", str(firmware),
                str(tests / "optical_heater_control_test.cpp"), str(firmware / "double.cpp"),
                "-o", str(binary),
            ], check=True)
            subprocess.run([str(binary)], check=True)
