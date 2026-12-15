#!/usr/bin/env python3
"""Host-side mock of the Nano firmware serial interface (no hardware, stdlib only).

Mirrors the command handling in software/firmware/quadruped_nano/quadruped_nano.ino
so scripts that drive a session (send a command, read the reply) can be tested
off-device. It models the serial protocol only: no servo, PWM, gait or IMU math.

Covered: n, c, s <ch> <deg>, g, p, u <stride> <duty> <turn>, ?; lines ended by \\n
or \\r, empty lines ignored, the 32-byte line buffer (31 chars kept, a truncated `u`
line is rejected), unknown commands answered with nothing, and the help line
printed once at boot. Reads follow pyserial's timeout rule: readline() returns
b"" when no full line is waiting. `responsive=False` models a silent device.

`s` follows the firmware source as compiled for the host (sscanf "%d %f"): a
valid line answers `set`. Whether the AVR build parses %f is a separate issue
and is not modelled here. The help line is the one in the firmware source.

Usage: python3 tools/nano_serial_mock.py  (type commands, replies are printed)
"""
import re
import sys
import time

HELP = ("cmds: n=neutral, c=center90, s <ch> <deg>, g=gait on/off, "
        "p=posture log on/off, u <stride> <duty> <turn>=gait params, ?=help")
GAIT_USAGE = "usage: u <stride 10-60> <duty 0.4-0.75> <turn -0.6..0.6>"
SERVO_USAGE = "usage: s <ch 0-7> <deg>"
CMD_BUF = 32  # char cmdBuf[32] in the firmware: 31 chars + '\0'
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


class MockNano:
    """Serial-port stand-in with the subset of the pyserial API scripts use."""

    def __init__(self, imu_present=False, responsive=True, boot_banner=True,
                 timeout=1.0, sleep=time.sleep):
        self.imu_present, self.responsive = imu_present, responsive
        self.timeout, self._sleep = timeout, sleep
        self.gait_running = self.posture_logging = False
        self.gait = list(GAIT_DEFAULTS)
        self.servo = {}  # ch -> last commanded deg (unclamped, as sent)
        self._buf, self._truncated, self._out = "", False, b""
        self.is_open = True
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

    # ----- firmware behaviour -----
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
            self._println("neutral")
        elif cmd == "c":
            self.gait_running = False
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
        elif cmd == "?":
            self._println(HELP)

    def _set_servo(self, args):  # sscanf(line + 1, "%d %f", &ch, &deg) == 2 && 0 <= ch < 8
        m = _INT.match(args)
        deg = _strtod(args[m.end():])[0] if m else None
        if deg is None or not 0 <= int(m.group(1)) < 8:
            self._println(SERVO_USAGE)
            return
        self.gait_running = False
        self.servo[int(m.group(1))] = deg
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
