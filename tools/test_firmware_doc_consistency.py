#!/usr/bin/env python3
"""Check documented Nano serial commands against the sketch without hardware."""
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
    """Read a void function body, allowing nested blocks and multiline code."""
    start = re.search(rf"\bvoid\s+{name}\s*\([^)]*\)\s*\{{", source)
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


if __name__ == "__main__":
    unittest.main()
