#!/usr/bin/env python3
"""Exercise the BRINGUP.md u boundaries in the serial mock and host gait model."""
import itertools
import os
import shlex
import subprocess
import tempfile
import unittest
from pathlib import Path

from nano_serial_mock import GAIT_DEFAULTS, GAIT_USAGE, MockNano


SOFTWARE = Path(__file__).resolve().parents[1] / "software"

# Keep expectations independent of the mock's range table. Use decimal
# offsets that remain outside the endpoints at Nano float precision.
ENDPOINTS = ((10, 60), (0.4, 0.75), (-0.6, 0.6))
OUTSIDE = ((9.99, 60.01), (0.399, 0.751), (-0.601, 0.601))


def vary_one_parameter(values_by_parameter):
    for index, values in enumerate(values_by_parameter):
        for value in values:
            params = list(GAIT_DEFAULTS)
            params[index] = value
            yield tuple(params)


BOUNDARY_CASES = (
    *vary_one_parameter(ENDPOINTS),
    *itertools.product(*ENDPOINTS),
)
OUTSIDE_CASES = tuple(vary_one_parameter(OUTSIDE))


def command_args(params):
    return [str(value) for value in params]


def send_gait(nano, params):
    nano.write(("u " + " ".join(command_args(params)) + "\n").encode("ascii"))
    return nano.readline().decode("ascii").rstrip("\r\n")


class NanoBoundaryTest(unittest.TestCase):
    def test_accepts_endpoints_and_corners(self):
        nano = MockNano(boot_banner=False, timeout=0)
        for params in BOUNDARY_CASES:
            with self.subTest(params=params):
                self.assertEqual(send_gait(nano, params), "ok")
                self.assertEqual(tuple(nano.gait), params)

    def test_rejects_just_outside_without_applying_a_partial_update(self):
        nano = MockNano(boot_banner=False, timeout=0)
        # All three stored values differ from every rejected tuple, so even
        # a partial write of an otherwise valid parameter would be visible.
        initial = (24, 0.6, 0.2)
        self.assertEqual(send_gait(nano, initial), "ok")
        self.assertEqual(tuple(nano.gait), initial)
        for params in OUTSIDE_CASES:
            with self.subTest(params=params):
                self.assertEqual(send_gait(nano, params), GAIT_USAGE)
                self.assertEqual(tuple(nano.gait), initial)


class HostBoundaryTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        build_dir = tempfile.TemporaryDirectory()
        cls.addClassCleanup(build_dir.cleanup)
        cls.probe = Path(build_dir.name) / "gait_boundary_probe"
        flags = shlex.split(os.environ.get("CXXFLAGS", "-std=c++17 -Wall -Wextra -O2"))
        subprocess.run(
            [
                "g++", *flags,
                str(SOFTWARE / "tests/gait_boundary_probe.cpp"),
                str(SOFTWARE / "gait.cpp"),
                str(SOFTWARE / "leg_ik.cpp"),
                "-o", str(cls.probe),
            ],
            check=True,
        )

    def test_reachable_foot_targets_and_finite_servo_commands(self):
        for params in (*BOUNDARY_CASES, *OUTSIDE_CASES):
            with self.subTest(params=params):
                result = subprocess.run(
                    [str(self.probe), *command_args(params)],
                    capture_output=True,
                    text=True,
                )
                self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == "__main__":
    unittest.main(verbosity=2)
