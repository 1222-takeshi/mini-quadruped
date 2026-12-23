#!/usr/bin/env python3
"""Host-side mock of the Nano firmware serial interface (no hardware, stdlib only).

Mirrors the command handling in software/firmware/quadruped_nano/quadruped_nano.ino
so scripts that drive a session (send a command, read the reply) can be tested
off-device. The mock models serial replies and command state. Set
`track_gait_blend=True` and pass scheduled 32-bit times to `gait_tick(now_ms)`
to exercise blend timing, queued parameters, and gait phase. The phase clock
follows gaitClockMs(): it advances on every timed tick, also while stopped, and
adds 2^32 % 1600 = 896 ms per uint32 wrap. Pass `commanded_angles` to
supply a gait frame. The pose snapshot uses known command angles and `None`
for neutral or gait angles the test has left unspecified.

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

Optional `hils_log` records the boot banner and command exchange in the shared
versioned JSONL contract (tools/hils_log.py): pass a text stream (wrapped in a
HilsLogWriter with `clock` for synthetic timestamps) or an existing writer.
Commands longer than the 31-character firmware buffer are logged as the
truncated buffer (including rejected `u` lines), and `responsive=False` records
commands without replies. Recording never changes replies. `log_fault(...)`
adds a manual annotation marker record without coupling to `PcaFaultPrototype`
or changing mock behavior.

Usage: python3 tools/nano_serial_mock.py  (type commands, replies are printed)
"""
import math
import re
import struct
import sys
import time

from hils_log import HilsLogWriter, fault_marker

HELP = ("cmds: n=neutral, c=center90, s <ch> <deg>, g=gait on/off, "
        "p=posture log on/off, u <stride> <duty> <turn>=gait params, i=PCA9685 status, ?=help")
GAIT_USAGE = "usage: u <stride 10-60> <duty 0.4-0.75> <turn -0.6..0.6>"
SERVO_USAGE = "usage: s <ch 0-7> <deg>"
CMD_BUF = 32  # char cmdBuf[32] in the firmware: 31 chars + '\0'
SERVO_COUNT = 8
PCA_WRITE_FAILURE_MAX = 65535
GAIT_BLEND_MS = 500  # BLEND_MS in the Nano sketch
GAIT_CYCLE_MS = 1600  # CYCLE_MS in the Nano sketch
MILLIS_WRAP_PHASE_MS = (1 << 32) % GAIT_CYCLE_MS  # 896: phase added per millis() wrap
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


def _smoothstep(s):
    s = max(0.0, min(1.0, s))
    return s * s * (3.0 - 2.0 * s)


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
                 timeout=1.0, sleep=time.sleep, *, pca_fault=None, track_gait_blend=False,
                 hils_log=None, clock=None):
        self.imu_present, self.responsive = imu_present, responsive
        self.timeout, self._sleep = timeout, sleep
        self._hils_clock = None
        if hils_log is not None and hasattr(hils_log, "record"):
            self._hils_log = hils_log
            self._hils_clock = clock
        elif hils_log is not None:
            self._hils_log = HilsLogWriter(
                hils_log, source="nano_serial_mock", clock=clock,
            )
        else:
            self._hils_log = None
        self._log_reply_parts = None
        self.gait_running = self.posture_logging = False
        self.gait = list(GAIT_DEFAULTS)
        self.blending = False
        self.pending_gait = None
        self.servo_cmd = [None] * SERVO_COUNT
        self.blend_from_pose = None
        self._track_gait_blend = track_gait_blend
        self._blend_start_ms = None
        self._clock_prev_ms = 0  # static prev in gaitClockMs()
        self._wrap_offset_ms = 0  # static wrapOffset, in [0, GAIT_CYCLE_MS)
        self.gait_cycle_ms = 0  # last phase clock value, ms into the cycle
        self.gait_phase = 0.0  # gait_cycle_ms / GAIT_CYCLE_MS
        self.blend_weight = 1.0
        self.servo = {}  # ch -> last commanded deg (unclamped, as sent)
        self._buf, self._truncated, self._out = "", False, b""
        self.is_open = True
        self._pca_fault = PcaFaultPrototype() if pca_fault is None else pca_fault
        self._pca_fault._boot()
        self._record_pca_writes()  # Boot neutral writes follow either probe result.
        if boot_banner:
            self._println(HELP)
        self._log_record(command=None,
                         reply=HELP if boot_banner and self.responsive else None)

    def _pca_snapshot(self):
        fault = self._pca_fault
        if fault.boot_present is None:
            boot = "unknown"
        else:
            boot = "present" if fault.boot_present else "absent"
        return {
            "boot": boot,
            "write_failures": fault.write_failures,
            "last_channel": fault.last_failed_channel,
        }

    def _log_record(self, *, command=None, reply=None, faults=None):
        if self._hils_log is None:
            return
        timestamp = self._hils_clock() if self._hils_clock is not None else None
        self._hils_log.record(
            timestamp_ms=timestamp, command=command, reply=reply,
            servo_cmd=list(self.servo_cmd), pca9685=self._pca_snapshot(),
            faults=faults,
        )

    def log_fault(self, fault_type, **params):
        """Append a validated fault-injection marker record; behavior is unchanged."""
        marker = fault_marker(fault_type, **params)
        self._log_record(command=None, faults=[marker])
        return marker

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

    def gait_tick(self, now_ms=None, *, commanded_angles=None):
        """Record one gait tick, optionally supplying eight clamped command angles."""
        if self._track_gait_blend and now_ms is not None:
            self._update_gait_clock(now_ms)  # loop() does this before the gaitRunning check
        if not self.gait_running:
            return
        if self._track_gait_blend:
            frame = [None] * SERVO_COUNT if commanded_angles is None else list(commanded_angles)
            if len(frame) != SERVO_COUNT:
                raise ValueError("A gait frame needs one angle per servo")
            self.servo_cmd = frame
        self._record_pca_writes()
        if now_ms is None or not self.blending:
            return
        if self._blend_start_ms is None:
            self._blend_start_ms = now_ms
        elapsed = (now_ms - self._blend_start_ms) & 0xFFFFFFFF
        self.blend_weight = _smoothstep(elapsed / GAIT_BLEND_MS)
        if elapsed >= GAIT_BLEND_MS:
            self.blending = self.pending_gait is not None
            self.blend_from_pose = None
            self._blend_start_ms = None
            self.blend_weight = 1.0
            self._apply_pending_gait()

    def _update_gait_clock(self, now_ms):  # gaitClockMs()
        now = now_ms & 0xFFFFFFFF
        if now < self._clock_prev_ms:
            self._wrap_offset_ms = (self._wrap_offset_ms + MILLIS_WRAP_PHASE_MS) % GAIT_CYCLE_MS
        self._clock_prev_ms = now
        self.gait_cycle_ms = (now % GAIT_CYCLE_MS + self._wrap_offset_ms) % GAIT_CYCLE_MS
        self.gait_phase = self.gait_cycle_ms / GAIT_CYCLE_MS

    # ----- firmware behaviour -----
    def _apply_pending_gait(self):
        if self.pending_gait is not None:
            self.gait = self.pending_gait
            self.pending_gait = None

    def _stop_gait(self):
        self.gait_running = self.blending = False
        self.blend_from_pose = None
        self._blend_start_ms = None
        self.blend_weight = 1.0
        self._apply_pending_gait()

    def _record_pca_writes(self, channels=range(SERVO_COUNT)):
        self._pca_fault._record_writes(channels)

    def _println(self, text):
        if not self.responsive:
            return
        if self._log_reply_parts is not None:
            self._log_reply_parts.append(text)
        self._out += text.encode("latin-1") + b"\r\n"  # Serial.println ends with CR LF

    def _feed(self, c):  # pollSerial()
        if c in "\r\n":
            if self._buf:
                self._run(self._buf, truncated=self._truncated)
            self._buf, self._truncated = "", False
        elif len(self._buf) < CMD_BUF - 1:
            self._buf += c
        else:
            self._truncated = True

    def _run(self, line, *, truncated=False):  # runCommand()
        self._log_reply_parts = []
        try:
            if truncated and line[0] == "u":
                self._println(GAIT_USAGE)
            else:
                self._dispatch(line)
        finally:
            parts, self._log_reply_parts = self._log_reply_parts, None
            self._log_record(command=line, reply="\r\n".join(parts) if parts else None)

    def _dispatch(self, line):
        cmd = line[0]
        if cmd == "n":
            self._stop_gait()
            self.servo_cmd = [None] * SERVO_COUNT
            self._record_pca_writes()
            self._println("neutral")
        elif cmd == "c":
            self._stop_gait()
            self.servo_cmd = [90.0] * SERVO_COUNT
            self._record_pca_writes()
            self._println("center")
        elif cmd == "g":
            if self.gait_running:
                self._stop_gait()
            else:
                self.gait_running = True
                self.blending = self._track_gait_blend
                if self.blending:
                    self.blend_from_pose = tuple(self.servo_cmd)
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
        self._stop_gait()
        ch = int(m.group(1))
        self.servo[ch] = deg
        self.servo_cmd[ch] = max(0.0, min(180.0, deg))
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
        if self.blending:
            self.pending_gait = values
        else:
            self.gait = values
            self.blending = self.gait_running and self._track_gait_blend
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
