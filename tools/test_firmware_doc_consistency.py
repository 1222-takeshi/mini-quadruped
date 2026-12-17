#!/usr/bin/env python3
"""Check Nano documentation against the sketch without hardware."""
import re
import unittest
from pathlib import Path

from nano_serial_mock import HELP
from session1_serial_check import CHECKS

ROOT = Path(__file__).resolve().parents[1]
SKETCH = ROOT / "software/firmware/quadruped_nano/quadruped_nano.ino"
NUMBER = r"[+-]?(?:\d*\.\d+|\d+)"
STRING = r'"(?:\\.|[^"\\])*"'
# Keep quoted text intact while removing comments and counting braces.
CPP_TOKEN = re.compile(rf"""{STRING}|'(?:\\.|[^'\\])*'|//[^\n]*|/\*.*?\*/|[{{}}]""", re.S)


def function_body(source, name):
    """Read a sketch function body, allowing nested blocks and multiline code."""
    start = re.search(rf"\b(?:void|bool)\s+{name}\s*\([^)]*\)\s*\{{", source)
    if not start:
        raise AssertionError(f"Missing firmware function {name}")
    depth = 1
    for token in CPP_TOKEN.finditer(source, start.end()):
        depth += (token[0] == "{") - (token[0] == "}")
        if depth == 0:
            return source[start.end():token.start()]
    raise AssertionError(f"Unclosed firmware function {name}")


def println_literals(body):
    calls = re.findall(r"\bSerial\s*\.\s*println\s*\(([^;]*?)\)\s*;", body)
    return [literal[1:-1] for call in calls for literal in re.findall(STRING, call)]


class FirmwareDocConsistencyTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        source = SKETCH.read_text(encoding="utf-8")
        cls.source = CPP_TOKEN.sub(
            lambda match: " " if match[0].startswith(("//", "/*")) else match[0],
            source,
        )
        cls.docs = {
            name: (ROOT / "docs" / name).read_text(encoding="utf-8")
            for name in ("BRINGUP.md", "SESSION1.md")
        }
        dispatch = function_body(cls.source, "runCommand")
        _, *branches = re.split(
            r"\bif\s*\(\s*line\s*\[\s*0\s*\]\s*==\s*'(.)'\s*\)", dispatch,
        )
        cls.handlers = dict(zip(branches[::2], branches[1::2]))
        cls.help_line, = println_literals(function_body(cls.source, "printHelp"))
        cls.help_forms = {}
        for entry in cls.help_line.removeprefix("cmds: ").split(","):
            command, *args = entry.partition("=")[0].split()
            cls.help_forms[command] = args

    def test_help_covers_firmware_dispatch_and_matches_mock(self):
        self.assertEqual(set(self.help_forms), set(self.handlers), "printHelp vs runCommand")
        self.assertEqual(HELP, self.help_line, "Nano mock boot/help banner")
        for name, body in (("setup", function_body(self.source, "setup")),
                           ("? handler", self.handlers["?"])):
            with self.subTest(location=name):
                self.assertRegex(body, r"\bprintHelp\s*\(\s*\)\s*;")

    def test_command_examples_use_firmware_help_syntax(self):
        for name, doc in self.docs.items():
            prose = re.sub(r"^```[^\n]*\n.*?^```", "", doc, flags=re.M | re.S)
            examples = re.findall(r"`([^\n`]+)`", prose)
            for example in examples:
                # A bare command can name the handler in prose. Arguments in
                # examples start with a placeholder or number (unlike `x = 0`).
                if not re.match(rf"^[a-zA-Z?](?:$|\s+(?:<|{NUMBER}))", example):
                    continue
                with self.subTest(doc=name, example=example):
                    command, *args = example.split()
                    self.assertIn(command, self.help_forms)
                    expected = self.help_forms[command]
                    if args:
                        self.assertEqual(len(args), len(expected))
                    for value, placeholder in zip(args, expected):
                        if value != placeholder:
                            self.assertRegex(value, rf"^{NUMBER}$")

    def test_session1_printed_replies_match_firmware_and_runner(self):
        section = re.search(
            r"^## Section 1\b[^\n]*\n(.*?)(?=^## |\Z)", self.docs["SESSION1.md"], re.M | re.S,
        )
        self.assertIsNotNone(section, "Missing SESSION1.md Section 1")
        examples = re.findall(
            r"((?:`[^`\n]+`\s*,\s*)*`[^`\n]+`)\s*(?:->\s*)?"
            r"(?:each\s+)?prints\s+`([^`\n]+)`",
            section[1],
        )
        documented = []
        for inputs, reply in examples:
            for line in re.findall(r"`([^`]+)`", inputs):
                with self.subTest(command=line):
                    command = line.split()[0]
                    self.assertIn(command, self.handlers)
                    expected = (self.help_line,) if command == "?" else println_literals(
                        self.handlers[command],
                    )
                    self.assertIn(reply, expected, f"SESSION1.md reply for {line!r}")
                    documented.append((line, reply))
        self.assertEqual(
            documented,
            [(line, reply) for phase, line, reply in CHECKS if phase == "single_servo"],
            "SESSION1.md single-servo replies vs session1_serial_check.py",
        )
        self.assertIn(("startup", None, self.help_line), CHECKS)

    def test_bringup_gait_ranges_match_firmware_parser(self):
        ranges = re.findall(
            rf"\bparseInRange\s*\(\s*args\s*,\s*({NUMBER})f?\s*,"
            rf"\s*({NUMBER})f?\s*,\s*(\w+)\s*\)",
            function_body(self.source, "setGaitParams"),
        )
        self.assertTrue(ranges, "No gait limits found in firmware setGaitParams")
        documented = re.findall(
            rf"`(\w+)`\s+({NUMBER})\s*(?:\.\.|[-–])\s*({NUMBER})(?=[,\s)])",
            self.docs["BRINGUP.md"],
        )
        self.assertEqual(
            [(name, float(lo), float(hi)) for name, lo, hi in documented],
            [(name, float(lo), float(hi)) for lo, hi, name in ranges],
            "BRINGUP.md gait limits vs setGaitParams",
        )

    def test_documented_serial_rates_match_firmware_setup(self):
        setup = function_body(self.source, "setup")
        rate = re.search(r"\bSerial\s*\.\s*begin\s*\(\s*(\d+)\s*\)", setup)
        self.assertIsNotNone(rate, "No Serial.begin baud rate found in setup")
        for name, doc in self.docs.items():
            with self.subTest(doc=name):
                self.assertEqual(set(re.findall(r"\b(\d+)\s+bps\b", doc)), {rate[1]})

    def test_nano_compile_record_matches_sketch_header(self):
        header = SKETCH.read_text(encoding="utf-8").split("*/", 1)[0]
        sketch_record = re.search(r"^\* Nano compile on .+(?:\n\* .+)*", header, re.M)
        self.assertIsNotNone(sketch_record, "Missing compile record in the sketch header")
        record = " ".join(line.removeprefix("* ") for line in sketch_record[0].splitlines())
        bringup = self.docs["BRINGUP.md"]
        _, heading, section = bringup.partition("\n### Nano compile size\n\n")
        self.assertTrue(heading, "Missing Nano compile size section in BRINGUP.md")
        self.assertEqual(record, " ".join(section.split("\n\n", 1)[0].split()))

    def assert_source_order(self, body, *fragments):
        remaining = re.sub(rf"{STRING}|\s+", lambda match: match[0].strip(), body)
        for fragment in fragments:
            _, found, remaining = remaining.partition(fragment)
            self.assertTrue(found, f"Missing or out of order: {fragment}")

    def test_bringup_wire_timeout_matches_guard_and_ci_core(self):
        setup = function_body(self.source, "setup")
        timeout = re.search(
            r"(?m)^\s*#if defined\(WIRE_HAS_TIMEOUT\)\s*"
            r"Wire\.setWireTimeout\(\s*(\d+)\s*,\s*true\s*\);\s*"
            r"#endif\b",
            setup,
        )
        self.assertIsNotNone(timeout, "Check the Wire timeout conditions in BRINGUP.md")
        self.assert_source_order(setup, "Wire.begin();", "Wire.setWireTimeout(", "pwm.begin();")
        ci = (ROOT / ".github/workflows/firmware-compile.yml").read_text(encoding="utf-8")
        core = re.search(r"arduino-cli core install arduino:avr@([\d.]+)", ci)
        self.assertIsNotNone(core, "Check the documented Wire behavior for the CI core")
        doc = self.docs["BRINGUP.md"]
        self.assertIn(f"{int(timeout[1]) / 1000:g} ms Wire timeout", doc)
        self.assertIn(f"AVR core {core[1]} Wire header", doc)
        self.assertIn(f"ArduinoCore-avr/blob/{core[1]}/libraries/Wire/src/Wire.h", doc)

    def test_pwm_status_capture_preserves_boot_order_and_command_replies(self):
        # A change to error handling here calls for reviewing the runbook's
        # interpretation of the serial replies.
        setup = function_body(self.source, "setup")
        self.assert_source_order(
            setup, "pcaBootPresent=pwm.begin();pwm.setPWMFreq(PWM_FREQ);setNeutralPose();",
            "initImu();", "printHelp();",
        )
        self.assert_source_order(
            function_body(self.source, "setServoAngle"),
            "deg=clampServoAngle(deg);servoCmd[ch]=deg;",
            "if(pwm.setPWM(ch,0,counts)!=0){",
            "if(pcaWriteFailures<UINT16_MAX)pcaWriteFailures++;pcaLastFailedChannel=ch;",
        )
        self.assertEqual(len(re.findall(r"\bpwm\s*\.\s*setPWM\s*\(", self.source)), 1)
        for command, action, reply in (
            ("n", "setNeutralPose()", "neutral"),
            ("c", "setAllCenter()", "center"),
            ("s", "setServoAngle(ch,deg)", "set"),
        ):
            with self.subTest(command=command):
                self.assert_source_order(
                    self.handlers[command], f'stopGait();{action};Serial.println("{reply}");',
                )
        self.assert_source_order(
            self.handlers["g"],
            "if(gaitRunning){stopGait();}", "blendFromPose[ch]=servoCmd[ch];",
            'gaitRunning=true;startBlend(false);', 'Serial.println(gaitRunning?"gait on":"gait off");',
        )

    def test_knee_offsets_follow_the_leg_in_neutral_and_gait(self):
        self.assertRegex(self.source, r"\bCH_KNEE\[4\]\s*=\s*\{1,\s*3,\s*5,\s*7\}")
        for name in ("setNeutralPose", "legAngles"):
            with self.subTest(function=name):
                self.assert_source_order(
                    function_body(self.source, name),
                    "knee=SERVO_CENTER+KNEE_DIR[leg]*a2+KNEE_OFFSET[leg];",
                )
        self.assert_source_order(
            function_body(self.source, "updateLeg"), "legAngles(leg,basePhase,gait,hip,knee);",
            "setServoAngle(CH_KNEE[leg],knee);",
        )

    def test_pca_status_reply_matches_bringup(self):
        self.assert_source_order(self.handlers["i"], "if(cmdLen==1)printPcaStatus();")
        self.assert_source_order(
            function_body(self.source, "printPcaStatus"),
            'Serial.print(F("pca9685 boot="));',
            'Serial.print(pcaBootPresent?F("present"):F("absent"));',
            'Serial.print(F(" write_failures="));Serial.print(pcaWriteFailures);',
            'Serial.print(F(" last_channel="));Serial.println(static_cast<int>(pcaLastFailedChannel));',
        )
        self.assertIn("`pca9685 boot=present write_failures=0 last_channel=-1`", self.docs["BRINGUP.md"])

    def test_imu_startup_checks_identity_and_wake_before_enabling_logging(self):
        self.assert_source_order(
            function_body(self.source, "imuRead"),
            "if(Wire.endTransmission(false)!=0)returnfalse;",
            "if(Wire.requestFrom(IMU_ADDR,len)!=len)returnfalse;",
            "buf[i]=Wire.read();", "returntrue;",
        )
        self.assert_source_order(
            function_body(self.source, "imuWrite"), "returnWire.endTransmission()==0;",
        )
        self.assert_source_order(
            function_body(self.source, "initImu"),
            "if(!imuRead(0x75,&id,1)||id!=0x68)return;",
            "if(!imuWrite(0x6B,0x00))return;",
            "imuPresent=true;",
        )
        self.assertRegex(self.source, r"\bbool\s+imuPresent\s*=\s*false\s*;")
        self.assert_source_order(
            self.handlers["p"], 'if(!imuPresent){Serial.println("no imu");return;}',
            'postureLogging=!postureLogging;Serial.println(postureLogging?"log on":"log off");',
        )

    def test_only_startup_initializes_devices_and_polling_can_resume(self):
        setup = function_body(self.source, "setup")
        for call in (r"\bpwm\s*\.\s*begin\s*\(\s*\)", r"\binitImu\s*\(\s*\)\s*;"):
            self.assertRegex(setup, call)
            self.assertEqual(len(re.findall(call, self.source)), 1)
        self.assert_source_order(
            function_body(self.source, "loop"), "pollSerial();", "updatePosture();",
            "logPosture();", "if(!gaitRunning)return;",
        )
        self.assert_source_order(
            function_body(self.source, "updatePosture"),
            "if(!imuPresent||now-lastRead<UPDATE_MS)return;",
            "lastRead=now;",
            "if(!imuRead(0x3B,b,sizeof(b)))return;",
            "if(ax==0.0&&ay==0.0&&az==0.0)return;",
            "postureFresh=true;",
        )
        self.assert_source_order(
            function_body(self.source, "logPosture"),
            "if(!postureLogging||!postureFresh||now-lastLog<LOG_MS)return;",
            "postureFresh=false;",
        )


if __name__ == "__main__":
    unittest.main()
