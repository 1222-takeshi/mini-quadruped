#!/usr/bin/env python3
"""Host-side mock of the Nano firmware serial interface (no hardware, stdlib only).

Mirrors the command handling in software/firmware/quadruped_nano/quadruped_nano.ino
so scripts that drive a session (send a command, read the reply) can be tested
off-device. It models the serial protocol only: no servo, PWM, gait or IMU math.

Covered: n, c, s <ch> <deg>, g, p, u <stride> <duty> <turn>, i, ?; lines ended by \\n
or \\r, empty lines ignored, the 32-byte line buffer (31 chars kept, a truncated `u`
line is rejected), unknown commands answered with nothing, and the help line
printed once at boot. Reads follow pyserial's timeout rule: readline() returns
b"" when no full line is waiting. `responsive=False` models a silent device.
This is a host serial timeout. `imu_present` selects the simulated IMU startup
result. `i` reports simulated PCA9685 outcomes, with optional `pca_fault` injection.
Serial replies provide no evidence of I2C activity, recovery, or PWM.

`s` follows parseServoArgs() in the firmware (strtol for ch, strtod for deg, the
same inputs as the former "%d %f" scan): a valid line answers `set`. A deg that is
not finite as the firmware's float (nan, inf, or too large such as 1e39) answers the
usage line. The help line is the one in the firmware source.

Usage: python3 tools/nano_serial_mock.py  (type commands, replies are printed)
"""
import math
import re
import struct
import sys
import time

HELP = ("cmds: n=neutral, c=center90, s <ch> <deg>, g=gait on/off, "
        "p=posture log on/off, u <stride> <duty> <turn>=gait params, i=PCA9685 status, ?=help")
GAIT_USAGE = "usage: u <stride 10-60> <duty 0.4-0.75> <turn -0.6..0.6>"
SERVO_USAGE = "usage: s <ch 0-7> <deg>"
CMD_BUF = 32  # char cmdBuf[32] in the firmware: 31 chars + '\0'
SERVO_COUNT = 8
PCA_WRITE_FAILURE_MAX = 65535
GAIT_DEFAULTS = (36.0, 0.5, 0.0)  # STRIDE, DUTY, TURN
GAIT_RANGES = ((10.0, 60.0), (0.4, 0.75), (-0.6, 0.6))

# Leading part of a string that strtod / scanf("%f") would consume (decimal form).
_FLOAT = re.compile(r"[ \t\n\v\f\r]*([+-]?(?:\d+\.?\d*|\.\d+)(?:[eE][+-]?\d+)?"
                    r"|[+-]?(?:inf(?:inity)?|nan))", re.IGNORECASE)
_INT = re.compile(r"[ \t\n\v\f\r]*([+-]?\d+)")


def _strtod(text):
    """(value, rest) like strtod; value None when nothing was converted."""
    m = _FLOAT.match(text)
    return (float(m.group(1)), text[m.end():]) if m else (None, text)


def _finite_as_float(value):
    """isnan/isinf on the firmware's `float`: False for NaN, inf or beyond FLT_MAX."""
    try:
        return math.isfinite(struct.unpack("<f", struct.pack("<f", value))[0])
    except OverflowError:  # finite double that becomes inf as a float
        return False


class PcaFaultPrototype:
    """Opt-in host model of a boot probe and a sticky PWM write failure.

    Set `pca_present` before constructing a MockNano to select its boot probe
    result. Set `pca_write_ok` before boot or between write batches to inject
    their result. Tests can supply a lower counter ceiling.
    """

    def __init__(self, pca_present=True, pca_write_ok=True, *, counter_max=PCA_WRITE_FAILURE_MAX):
        if type(counter_max) is not int or counter_max < 1:
            raise ValueError("counter_max must be a positive integer")
        self.pca_present = pca_present
        self.pca_write_ok = pca_write_ok
        self._counter_max = counter_max
        self.boot_present = None
        self.write_failures = 0
        self.last_failed_channel = -1

    @property
    def write_failed(self):
        return self.write_failures > 0

    def _boot(self):
        self.boot_present = self.pca_present
        self.write_failures = 0
        self.last_failed_channel = -1

    def _record_writes(self, channels):
        if not self.pca_write_ok:
            self.write_failures = min(self.write_failures + len(channels), self._counter_max)
            self.last_failed_channel = channels[-1]


class MockNano:
    """Serial-port stand-in with the subset of the pyserial API scripts use."""

    def __init__(self, imu_present=False, responsive=True, boot_banner=True,
                 timeout=1.0, sleep=time.sleep, *, pca_fault=None):
        self.imu_present, self.responsive = imu_present, responsive
        self.timeout, self._sleep = timeout, sleep
        self.gait_running = self.posture_logging = False
        self.gait = list(GAIT_DEFAULTS)
        self.servo = {}  # ch -> last commanded deg (unclamped, as sent)
        self._buf, self._truncated, self._out = "", False, b""
        self.is_open = True
        self._pca_fault = PcaFaultPrototype() if pca_fault is None else pca_fault
        self._pca_fault._boot()
        self._record_pca_writes()  # Boot neutral writes follow either probe result.
        if boot_banner:
            self._println(HELP)

    # ----- pyserial-like API -----
    @property
    def in_waiting(self):
        return len(self._out)

    def write(self, data):
        for byte in bytes(data):
            self._feed(chr(byte))
        return len(data)

    def readline(self):
        end = self._out.find(b"\n")
        if end < 0:
            if self.timeout:
                self._sleep(self.timeout)
            return b""
        line, self._out = self._out[:end + 1], self._out[end + 1:]
        return line

    def read(self, size=1):
        if len(self._out) < size and self.timeout:
            self._sleep(self.timeout)
        data, self._out = self._out[:size], self._out[size:]
        return data

    def reset_input_buffer(self):
        self._out = b""

    def close(self):
        self.is_open = False

    def gait_tick(self):
        """Simulate one scheduled gait update for PCA status reporting."""
        if self.gait_running:
            self._record_pca_writes()

    # ----- firmware behaviour -----
    def _record_pca_writes(self, channels=range(SERVO_COUNT)):
        self._pca_fault._record_writes(channels)

    def _println(self, text):
        if self.responsive:
            self._out += text.encode("latin-1") + b"\r\n"  # Serial.println ends with CR LF

    def _feed(self, c):  # pollSerial()
        if c in "\r\n":
            if self._buf:
                if self._truncated and self._buf[0] == "u":
                    self._println(GAIT_USAGE)
                else:
                    self._run(self._buf)
            self._buf, self._truncated = "", False
        elif len(self._buf) < CMD_BUF - 1:
            self._buf += c
        else:
            self._truncated = True

    def _run(self, line):  # runCommand()
        cmd = line[0]
        if cmd == "n":
            self.gait_running = False
            self._record_pca_writes()
            self._println("neutral")
        elif cmd == "c":
            self.gait_running = False
            self._record_pca_writes()
            self._println("center")
        elif cmd == "g":
            self.gait_running = not self.gait_running
            self._println("gait on" if self.gait_running else "gait off")
        elif cmd == "s":
            self._set_servo(line[1:])
        elif cmd == "p":
            if not self.imu_present:
                self._println("no imu")
                return
            self.posture_logging = not self.posture_logging
            self._println("log on" if self.posture_logging else "log off")
        elif cmd == "u":
            self._set_gait(line[1:])
        elif line == "i":
            fault = self._pca_fault
            boot = "present" if fault.boot_present else "absent"
            self._println(f"pca9685 boot={boot} write_failures={fault.write_failures}"
                          f" last_channel={fault.last_failed_channel}")
        elif cmd == "?":
            self._println(HELP)

    def _set_servo(self, args):  # parseServoArgs(): strtol ch in 0..7, then finite strtod deg
        m = _INT.match(args)
        deg = _strtod(args[m.end():])[0] if m else None
        if deg is None or not 0 <= int(m.group(1)) < SERVO_COUNT or not _finite_as_float(deg):
            self._println(SERVO_USAGE)
            return
        self.gait_running = False
        ch = int(m.group(1))
        self.servo[ch] = deg
        self._record_pca_writes((ch,))
        self._println("set")

    def _set_gait(self, args):  # setGaitParams(): all three valid or nothing changes
        values = []
        for lo, hi in GAIT_RANGES:  # parseInRange(): needs a leading space
            value, rest = _strtod(args) if args[:1] == " " else (None, args)
            if value is None or not lo <= value <= hi:  # NaN fails here too
                self._println(GAIT_USAGE)
                return
            values.append(value)
            args = rest
        if args.lstrip(" ") != "":
            self._println(GAIT_USAGE)
            return
        self.gait = values
        self._println("ok")


def main():
    nano = MockNano(timeout=0)
    print(nano.readline().decode().rstrip())
    for line in sys.stdin:
        nano.write(line.encode())
        while nano.in_waiting:
            print(nano.readline().decode().rstrip())
    return 0


if __name__ == "__main__":
    sys.exit(main())
