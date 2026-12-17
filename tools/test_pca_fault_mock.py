#!/usr/bin/env python3
"""Host-only transition and serial regression tests for PCA status."""

from itertools import product
import unittest

from nano_serial_mock import HELP, MockNano, PcaFaultPrototype


class PcaFaultMockTest(unittest.TestCase):
    def assert_status(self, nano, boot, failures, channel):
        nano.write(b"i\r\n")
        expected = f"pca9685 boot={boot} write_failures={failures} last_channel={channel}"
        self.assertEqual(nano.readline(), expected.encode("ascii") + b"\r\n")
        self.assertEqual(nano.in_waiting, 0)

    def test_boot_probe_and_pose_write_outcomes_are_independent(self):
        for present, write_ok in product((False, True), repeat=2):
            with self.subTest(present=present, write_ok=write_ok):
                fault = PcaFaultPrototype(pca_present=present, pca_write_ok=write_ok,
                                          counter_max=20)
                nano = MockNano(pca_fault=fault, boot_banner=False, timeout=0)
                self.assertIs(fault.boot_present, present)
                self.assertIs(fault.write_failed, not write_ok)
                self.assertEqual(fault.write_failures, 0 if write_ok else 8)
                self.assertFalse(nano.gait_running)
                self.assertEqual(nano.readline(), b"")
                self.assert_status(nano, "present" if present else "absent",
                                   0 if write_ok else 8, -1 if write_ok else 7)

    def test_runtime_write_paths(self):
        fault = PcaFaultPrototype(counter_max=100)
        nano = MockNano(pca_fault=fault, timeout=0)
        fault.pca_write_ok = False
        for command, failures in (
            (b"?\np\nu 20 0.6 0\ns 8 90\ns 0 nan\nx\n", 0),
            (b"s 3 45\n", 1),
            (b"n\n", 9),
            (b"c\n", 17),
            (b"g\n", 17),
        ):
            with self.subTest(command=command):
                nano.write(command)
                self.assertEqual(fault.write_failures, failures)
        self.assertTrue(nano.gait_running)
        nano.reset_input_buffer()
        self.assert_status(nano, "present", 17, 7)
        nano.gait_tick()
        self.assertEqual(nano.in_waiting, 0)
        self.assert_status(nano, "present", 25, 7)
        self.assertTrue(nano.gait_running)
        nano.write(b"g\n")
        nano.gait_tick()
        self.assertEqual(fault.write_failures, 25)
        self.assertEqual(nano.servo, {3: 45.0})

    def test_success_leaves_failure_latched_and_new_boot_resets_it(self):
        fault = PcaFaultPrototype(counter_max=3)
        nano = MockNano(pca_fault=fault, timeout=0)
        fault.pca_present = False
        fault.pca_write_ok = False
        nano.write(b"s 0 90\n")
        nano.reset_input_buffer()
        self.assert_status(nano, "present", 1, 0)
        self.assertTrue(fault.boot_present)
        self.assertTrue(fault.write_failed)
        self.assertEqual(fault.write_failures, 1)

        fault.pca_write_ok = True
        nano.write(b"c\n")
        self.assertTrue(fault.write_failed)
        self.assertEqual(fault.write_failures, 1)

        fault.pca_write_ok = False
        nano.write(b"c\nn\n")
        self.assertEqual(fault.write_failures, 3)

        fault.pca_write_ok = True
        nano = MockNano(pca_fault=fault, boot_banner=False, timeout=0)
        self.assert_status(nano, "absent", 0, -1)
        self.assertFalse(fault.boot_present)
        self.assertFalse(fault.write_failed)
        self.assertEqual(fault.write_failures, 0)

    def test_status_updates_last_channel_after_saturation(self):
        fault = PcaFaultPrototype(pca_write_ok=False)
        nano = MockNano(pca_fault=fault, boot_banner=False, timeout=0)
        nano.write(b"g\n")
        self.assertEqual(nano.readline(), b"gait on\r\n")
        for _ in range(8192):  # Eight failures per tick cross the 16-bit limit.
            nano.gait_tick()
        self.assert_status(nano, "present", 65535, 7)
        nano.write(b"s 4 90\n")
        self.assertEqual(nano.readline(), b"set\r\n")
        fault.pca_write_ok = True
        nano.write(b"s 2 90\n")
        self.assertEqual(nano.readline(), b"set\r\n")
        self.assert_status(nano, "present", 65535, 4)

    def test_serial_bytes_match_default_in_each_fault_state(self):
        for present, write_ok, imu in product((False, True), repeat=3):
            with self.subTest(present=present, write_ok=write_ok, imu=imu):
                fault = PcaFaultPrototype(pca_present=present, pca_write_ok=write_ok,
                                          counter_max=20)
                default = MockNano(imu_present=imu, timeout=0)
                injected = MockNano(imu_present=imu, pca_fault=fault, timeout=0)
                self.assertEqual(injected.readline(), HELP.encode("ascii") + b"\r\n")
                self.assertEqual(default.readline(), HELP.encode("ascii") + b"\r\n")
                injected.write(b"info\ni 1\ni" + b"x" * 40 + b"\n")
                self.assertEqual(injected.in_waiting, 0)
                self.assert_status(default, "present", 0, -1)
                for command in (b"?\r\n", b"n\n", b"c\r", b"s 2 90\n", b"s 8 90\n",
                                b"g\n", b"g\n", b"p\n", b"p\n", b"u 20 0.6 0\n",
                                b"u 20\n", b"x\n"):
                    default.write(command)
                    injected.write(command)
                    default.gait_tick()
                    injected.gait_tick()
                    self.assertEqual(injected.read(injected.in_waiting),
                                     default.read(default.in_waiting), command)
                    self.assertEqual(injected.gait_running, default.gait_running)


if __name__ == "__main__":
    unittest.main()
