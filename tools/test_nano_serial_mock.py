#!/usr/bin/env python3
"""Tests for tools/nano_serial_mock.py (no hardware, no serial port)."""
import re
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import nano_serial_mock as mock  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
FIRMWARE = ROOT / "software" / "firmware" / "quadruped_nano" / "quadruped_nano.ino"


class NanoMockTest(unittest.TestCase):
    def setUp(self):
        self.sleeps = []
        self.nano = mock.MockNano(sleep=self.sleeps.append)
        self.assertEqual(self.reply(), mock.HELP)  # boot banner, as setup() prints it

    def reply(self):
        return self.nano.readline().decode("latin-1").rstrip("\r\n")

    def send(self, line, end="\n"):
        self.nano.write((line + end).encode("latin-1"))
        return self.reply()

    def test_documented_session1_replies(self):
        self.assertEqual(self.send("?"), mock.HELP)
        self.assertEqual(self.send("c"), "center")
        for deg in ("0", "90", "180"):
            self.assertEqual(self.send(f"s 0 {deg}"), "set")
        self.assertEqual(self.nano.servo[0], 180.0)
        self.assertEqual(self.send("n"), "neutral")
        self.assertEqual(self.send("p"), "no imu")
        self.assertEqual(self.nano.in_waiting, 0)

    def test_lines_end_with_cr_lf_and_cr_alone_terminates(self):
        self.nano.write(b"c\r")
        self.assertEqual(self.nano.readline(), b"center\r\n")
        self.nano.write(b"c\r\n")  # CR then LF: the empty second line is ignored
        self.assertEqual(self.nano.readline(), b"center\r\n")
        self.assertEqual(self.nano.in_waiting, 0)

    def test_gait_toggle_and_stops(self):
        self.assertEqual(self.send("g"), "gait on")
        self.assertEqual(self.send("g"), "gait off")
        for cmd, reply in (("n", "neutral"), ("c", "center"), ("s 3 45", "set")):
            self.send("g")
            self.assertEqual(self.send(cmd), reply)
            self.assertFalse(self.nano.gait_running)
        self.send("g")
        self.assertEqual(self.send("s 8 45"), mock.SERVO_USAGE)
        self.assertTrue(self.nano.gait_running)  # rejected s leaves the gait running

    def test_timed_blend_queues_latest_valid_update_and_wraps(self):
        self.nano = mock.MockNano(boot_banner=False, timeout=0, track_gait_blend=True)
        self.assertEqual(self.send("u 30 0.5 0"), "ok")
        self.assertFalse(self.nano.blending)
        self.assertEqual(self.send("g"), "gait on")
        self.assertTrue(self.nano.blending)
        self.nano.gait_tick(0xFFFFFFF0)
        self.assertEqual(self.send("u 20 0.6 -0.3"), "ok")
        self.assertEqual(self.send("u 40 0.7 0.3"), "ok")
        self.assertEqual(self.send("u 25 0.6 1"), mock.GAIT_USAGE)
        self.assertEqual(self.send("u 25 0.6 0" + " " * 30), mock.GAIT_USAGE)
        self.nano.gait_tick(483)
        self.assertTrue(self.nano.blending)
        self.assertEqual(self.nano.gait, [30, 0.5, 0])
        self.nano.gait_tick(484)
        self.assertTrue(self.nano.blending)
        self.assertEqual(self.nano.gait, [40, 0.7, 0.3])
        self.assertIsNone(self.nano.pending_gait)
        self.nano.gait_tick(520)
        self.nano.gait_tick(1019)
        self.assertTrue(self.nano.blending)
        self.nano.gait_tick(1020)
        self.assertFalse(self.nano.blending)
        self.assertEqual(self.send("u 50 0.5 0.1"), "ok")
        self.assertEqual(self.nano.gait, [50, 0.5, 0.1])
        self.assertTrue(self.nano.blending)

    def test_timed_blend_stop_keeps_pending_params_for_restart(self):
        for command, reply in (("g", "gait off"), ("n", "neutral"),
                               ("c", "center"), ("s 3 120", "set")):
            with self.subTest(command=command):
                self.nano = mock.MockNano(boot_banner=False, timeout=0, track_gait_blend=True)
                self.assertEqual(self.send("g"), "gait on")
                self.nano.gait_tick(100)
                self.assertEqual(self.send("u 20 0.6 0"), "ok")
                self.assertEqual(self.send("s 8 90"), mock.SERVO_USAGE)
                self.assertTrue(self.nano.blending)
                self.assertEqual(self.send(command), reply)
                self.assertFalse(self.nano.gait_running)
                self.assertFalse(self.nano.blending)
                self.assertIsNone(self.nano.pending_gait)
                self.assertEqual(self.nano.gait, [20, 0.6, 0])
                self.assertEqual(self.send("g"), "gait on")
                self.assertTrue(self.nano.blending)

    def test_timed_blend_snapshots_manual_and_injected_frames(self):
        self.nano = mock.MockNano(boot_banner=False, timeout=0, track_gait_blend=True)
        self.assertEqual(self.send("c"), "center")
        self.assertEqual(self.send("s 3 200"), "set")
        manual_frame = (90, 90, 90, 180, 90, 90, 90, 90)
        self.assertEqual(self.send("g"), "gait on")
        self.assertEqual(self.nano.blend_from_pose, manual_frame)
        self.nano.gait_tick(100, commanded_angles=manual_frame)
        gait_frame = (89, 92, 88, 177, 92, 89, 89, 91)
        self.nano.gait_tick(180, commanded_angles=gait_frame)
        self.assertEqual(self.nano.blend_from_pose, manual_frame)
        self.assertEqual(self.send("g"), "gait off")
        self.nano.gait_tick(200)
        self.assertEqual(tuple(self.nano.servo_cmd), gait_frame)
        self.assertEqual(self.send("g"), "gait on")
        self.assertEqual(self.nano.blend_from_pose, gait_frame)
        self.assertEqual(self.send("n"), "neutral")
        self.assertEqual(tuple(self.nano.servo_cmd), (None,) * 8)

    def _timed_mock(self):
        return mock.MockNano(boot_banner=False, timeout=0, track_gait_blend=True)

    def test_gait_phase_continuous_across_millis_wrap(self):
        self.nano = self._timed_mock()
        self.assertEqual(self.send("g"), "gait on")
        before = 0xFFFFFFF0
        self.nano.gait_tick(before)
        self.assertEqual(self.nano.gait_cycle_ms, before % 1600)
        # The firmware adds 2^32 % 1600 on wrap, so a 20 ms step moves 20 ms of phase.
        self.nano.gait_tick(4)  # 20 ms after 0xFFFFFFF0
        self.assertEqual(mock.MILLIS_WRAP_PHASE_MS, 896)
        self.assertEqual(self.nano.gait_cycle_ms, (before % 1600 + 20) % 1600)
        self.assertAlmostEqual(self.nano.gait_phase, self.nano.gait_cycle_ms / 1600)
        # Second wrap accumulates the offset modulo the cycle.
        self.nano.gait_tick(0x7FFFFFFF)
        self.nano.gait_tick(3)
        self.assertEqual(self.nano.gait_cycle_ms, (3 + 2 * 896) % 1600)

    def test_gait_phase_wrap_detected_while_stopped_and_without_blend(self):
        self.nano = self._timed_mock()
        self.nano.gait_tick(0xFFFFFF00)  # stopped: no gait, but the clock still runs
        self.assertFalse(self.nano.gait_running)
        self.nano.gait_tick(100)
        self.assertEqual(self.send("g"), "gait on")
        self.nano.gait_tick(120)
        self.assertEqual(self.nano.gait_cycle_ms, (120 + 896) % 1600)
        self.assertEqual(self.send("g"), "gait off")
        self.nano.gait_tick(0xFFFFFFFF)
        self.nano.gait_tick(5)  # second wrap while stopped
        self.assertEqual(self.send("g"), "gait on")
        self.nano.gait_tick(25)
        self.assertEqual(self.nano.gait_cycle_ms, (25 + 2 * 896) % 1600)

    def test_gait_phase_default_mock_unchanged(self):
        nano = mock.MockNano(boot_banner=False, timeout=0)
        nano.write(b"g\n")
        nano.gait_tick(0xFFFFFFF0)
        nano.gait_tick(4)
        self.assertEqual((nano.gait_cycle_ms, nano.gait_phase), (0, 0.0))
        self.assertEqual(nano.readline(), b"gait on\r\n")

    def test_blend_and_queued_update_continue_across_wrap_with_phase(self):
        self.nano = self._timed_mock()
        self.assertEqual(self.send("g"), "gait on")
        self.nano.gait_tick(0xFFFFFFF0)
        self.assertEqual(self.nano.blend_weight, 0.0)
        self.assertEqual(self.send("u 20 0.6 0.1"), "ok")
        self.nano.gait_tick(100)  # 116 ms after start, across the wrap
        self.assertEqual(self.nano.gait_cycle_ms, (100 + 896) % 1600)
        self.assertAlmostEqual(self.nano.blend_weight, mock._smoothstep(116 / 500))
        self.assertEqual(self.nano.gait, list(mock.GAIT_DEFAULTS))
        self.nano.gait_tick(483)  # 499 ms
        self.assertTrue(self.nano.blending)
        self.nano.gait_tick(484)  # 500 ms: queued update applies, new blend starts
        self.assertEqual(self.nano.gait, [20, 0.6, 0.1])
        self.assertTrue(self.nano.blending)
        self.assertEqual(self.nano.gait_cycle_ms, (484 + 896) % 1600)
        self.nano.gait_tick(500)
        self.assertEqual(self.nano.blend_weight, 0.0)  # restarted blend
        self.nano.gait_tick(1000)
        self.assertFalse(self.nano.blending)
        self.assertEqual(self.nano.blend_weight, 1.0)

    def test_firmware_wrap_constants_match_mock(self):
        source = FIRMWARE.read_text(encoding="utf-8")
        self.assertIn(f"const unsigned long CYCLE_MS = {mock.GAIT_CYCLE_MS};", source)
        self.assertIn("(4294967296ULL) % CYCLE_MS", source)
        self.assertEqual(mock.MILLIS_WRAP_PHASE_MS, (1 << 32) % mock.GAIT_CYCLE_MS)

    def test_posture_log_toggle_with_imu(self):
        nano = mock.MockNano(imu_present=True, boot_banner=False)
        for want in (b"log on\r\n", b"log off\r\n"):
            nano.write(b"p\n")
            self.assertEqual(nano.readline(), want)

    def test_servo_parsing(self):
        for line in ("s 7 90", "s0 90", "s 1 -10", "s 2 200", "s 1 2.5abc", "s  4\t90"):
            self.assertEqual(self.send(line), "set", line)
        for line in ("s", "s 1", "s -1 90", "s 8 90", "s x 90", "s 1 x", "set"):
            self.assertEqual(self.send(line), mock.SERVO_USAGE, line)

    def test_servo_rejects_non_finite_deg(self):
        # #95: NaN passes the 0-180 clamp, so non-finite deg gets the usage line
        self.assertEqual(self.send("s 3 45"), "set")
        self.send("g")
        for line in ("s 3 nan", "s 3 NAN", "s 3 -nan", "s 3 inf", "s 3 -inf",
                     "s 3 Infinity", "s 3 1e39", "s 3 -1e39", "s 3 1e400"):
            self.assertEqual(self.send(line), mock.SERVO_USAGE, line)
        self.assertEqual(self.nano.servo, {3: 45.0})  # nothing stored by rejects
        self.assertTrue(self.nano.gait_running)  # rejected s leaves the gait running
        for line in ("s 3 3.4e38", "s 3 -3.4e38", "s 3 1e-50", "s 3 200", "s 3 -10"):
            self.assertEqual(self.send(line), "set", line)  # finite: still clamped later

    def test_gait_params(self):
        self.assertEqual(self.send("u 20 0.6 -0.3  "), "ok")
        self.assertEqual(self.nano.gait, [20.0, 0.6, -0.3])
        for line in ("u", "u 20 0.6", "u 9 0.6 0", "u 20 0.8 0", "u 20 0.6 0.7",
                     "u 20 0.6 0 1", "u20 0.6 0", "u 20,0.6,0", "u nan 0.6 0", "u 20 0.6 0x"):
            self.assertEqual(self.send(line), mock.GAIT_USAGE, line)
        self.assertEqual(self.nano.gait, [20.0, 0.6, -0.3])  # unchanged by rejects

    def test_line_buffer_truncation(self):
        self.assertEqual(self.send("u 20 0.6 0" + " " * 30), mock.GAIT_USAGE)  # > 31 chars
        self.assertEqual(self.nano.gait, list(mock.GAIT_DEFAULTS))
        self.assertEqual(self.send("c" + "x" * 40), "center")  # other commands still run

    def test_unknown_or_empty_input_times_out(self):
        for line in ("x", "N", " n", ""):
            self.nano.write((line + "\n").encode())
            self.assertEqual(self.nano.readline(), b"")
        self.assertEqual(self.sleeps, [1.0] * 4)

    def test_partial_line_waits_for_terminator(self):
        self.nano.write(b"ce")
        self.assertEqual(self.nano.readline(), b"")
        self.nano.write(b"nter\n")  # only line[0] is checked: "center" -> c
        self.assertEqual(self.reply(), "center")

    def test_silent_device_times_out(self):
        nano = mock.MockNano(responsive=False, timeout=2.5, sleep=self.sleeps.append)
        nano.write(b"?\n")
        self.assertEqual((nano.readline(), nano.read(4)), (b"", b""))
        self.assertEqual(self.sleeps, [2.5, 2.5])

    def test_reply_strings_match_firmware_source(self):
        source = FIRMWARE.read_text(encoding="utf-8")
        literals = set(re.findall(r'"([^"\\]*)"', source))
        for text in (mock.HELP, mock.GAIT_USAGE, mock.SERVO_USAGE, "neutral", "center", "set",
                     "gait on", "gait off", "no imu", "log on", "log off", "ok"):
            self.assertIn(text, literals, text)
        self.assertIn("char cmdBuf[%d];" % mock.CMD_BUF, source)
        self.assertIn(f"const unsigned long BLEND_MS = {mock.GAIT_BLEND_MS};", source)
        for name, value in zip(("STRIDE", "DUTY", "TURN"), mock.GAIT_DEFAULTS):
            self.assertEqual(float(re.search(rf"const float {name} = ([-\d.]+);", source)[1]), value)
        ranges = re.findall(r"parseInRange\(args, ([-\d.]+)f, ([-\d.]+)f", source)
        self.assertEqual([(float(a), float(b)) for a, b in ranges], list(mock.GAIT_RANGES))

    def test_servo_command_reads_deg_with_strtod(self):
        # AVR scanf has no %f by default (#91): s reads deg with strtod, like u
        source = FIRMWARE.read_text(encoding="utf-8")
        self.assertIsNone(re.search(r"\bv?s?f?scanf\s*\(", source))
        body = re.search(r"\nbool parseServoArgs\(.*?\n}\n", source, re.S)
        self.assertIsNotNone(body)
        self.assertIn("strtod(", body[0])
        # #95: non-finite deg is rejected before ch / deg are written
        self.assertLess(body[0].index("if (isnan(d) || isinf(d)) return false;"),
                        body[0].index("deg = d;"))
        self.assertIn("if (parseServoArgs(line + 1, ch, deg))", source)

    def test_sample_log_help_line_matches_mock(self):
        sample = ROOT / "software" / "tools" / "sample_posture_log.txt"
        self.assertEqual(sample.read_text(encoding="utf-8").splitlines()[0], mock.HELP)


if __name__ == "__main__":
    unittest.main()
