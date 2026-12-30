#!/usr/bin/env python3
"""Check the repository's block-style CI workflows without a YAML dependency."""

import json
import os
import re
import shlex
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
WORKFLOWS = ROOT / ".github/workflows"
HOST = "ci.yml"
FIRMWARE = "firmware-compile.yml"
FIELD = re.compile(r"^( *)(?:- +)?([\w-]+):(?: +|$)(.*)$")
HOSTED_RUNNER = re.compile(r"(?:ubuntu|windows|macos)-(?:latest|\d+(?:\.\d+)?)(?:-arm|-intel)?")
FIRMWARE_ACTIONS = {"actions/checkout", "arduino/setup-arduino-cli"}
FIRMWARE_COMPILE = ("python3", "software/firmware/compile_with_size_summary.py")
ARDUINO_SETUP = {
    ("core", "update-index"),
    ("core", "install"),
    ("core", "list"),
    ("lib", "install"),
    ("lib", "list"),
}


def workflow_fields(source):
    """Yield mapping fields and their indented bodies in the repo's YAML style."""
    lines = source.splitlines()
    for index, line in enumerate(lines):
        match = FIELD.match(line)
        if not match:
            continue
        indent, key, value = match.groups()
        body = []
        for child in lines[index + 1:]:
            if child.strip() and not child.lstrip().startswith("#"):
                if len(child) - len(child.lstrip()) <= len(indent):
                    break
                body.append(child)
        yield index + 1, len(indent), key, value, body


def scalar(value):
    """Read a simple workflow value with optional quotes and a trailing comment."""
    value = value.partition(" #")[0].strip()
    if len(value) >= 2 and value[0] == value[-1] and value[0] in "\"'":
        return value[1:-1]
    return value


def command_words(command):
    lexer = shlex.shlex(command, posix=True, punctuation_chars=True)
    lexer.whitespace_split = True
    return tuple(lexer)


class WorkflowStaticTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.workflows = {
            path.name: list(workflow_fields(path.read_text(encoding="utf-8")))
            for path in sorted(WORKFLOWS.iterdir())
            if path.suffix in {".yml", ".yaml"}
        }
        for name in (HOST, FIRMWARE):
            if name not in cls.workflows:
                raise AssertionError(f"Missing workflow {name}")

    def commands(self, name):
        for line, _, key, value, body in self.workflows[name]:
            if key != "run":
                continue
            value = scalar(value)
            if re.fullmatch(r"\|[+-]?", value):
                commands = (entry.strip() for entry in body)
            elif re.fullmatch(r">[+-]?", value):
                commands = (" ".join(entry.strip() for entry in body),)
            else:
                self.assertTrue(value and not body, f"{name}:{line}: unsupported run syntax")
                commands = (value,)
            for command in commands:
                words = command_words(command)
                if words:
                    for word in words:
                        self.assertNotRegex(word, r"[`$;&|<>()]",
                                            f"{name}:{line}: expected a simple command")
                    yield line, words

    def test_workflows_use_read_only_permissions(self):
        for name, fields in self.workflows.items():
            with self.subTest(workflow=name):
                permissions = [field for field in fields if field[2] == "permissions"]
                self.assertEqual(sum(indent == 0 for _, indent, *_ in permissions), 1,
                                 "Declare workflow-level permissions explicitly")
                for line, _, _, value, body in permissions:
                    with self.subTest(line=line):
                        value = scalar(value)
                        if value in {"read-all", "{}"}:
                            self.assertFalse(body)
                        elif value.startswith("{") and value.endswith("}") and not body:
                            for entry in value[1:-1].split(","):
                                scope, sep, access = entry.partition(":")
                                self.assertTrue(scope.strip() and sep and
                                                scalar(access) in {"read", "none"}, entry)
                        else:
                            self.assertFalse(value, f"Unexpected permissions value {value!r}")
                            self.assertTrue(body, "Expected a permissions mapping")
                            for entry in body:
                                scope = FIELD.fullmatch(entry)
                                self.assertTrue(scope and scalar(scope[3]) in {"read", "none"},
                                                f"Expected read-only permission: {entry.strip()}")

    def test_jobs_use_github_hosted_runners(self):
        for name, fields in self.workflows.items():
            with self.subTest(workflow=name):
                jobs = [field for field in fields if field[1:3] == (0, "jobs")]
                self.assertEqual(len(jobs), 1)
                _, _, _, value, body = jobs[0]
                self.assertFalse(scalar(value), "Expected a jobs mapping")
                self.assertTrue(body, "Expected at least one job")
                job_fields = list(workflow_fields("\n".join(body)))
                self.assertTrue(job_fields, "Expected block-style job definitions")
                job_indent = min(field[1] for field in job_fields)
                for _, indent, job, value, job_body in job_fields:
                    if indent != job_indent:
                        continue
                    with self.subTest(job=job):
                        self.assertFalse(scalar(value), "Expected a block-style job")
                        children = list(workflow_fields("\n".join(job_body)))
                        self.assertTrue(children, "Job has no fields")
                        child_indent = min(field[1] for field in children)
                        runners = [field for field in children
                                   if field[1:3] == (child_indent, "runs-on")]
                        self.assertEqual(len(runners), 1, "Job must declare one hosted runner")
                        _, _, _, label, nested = runners[0]
                        self.assertFalse(nested, "Expected a hosted runner label")
                        self.assertRegex(scalar(label), rf"^{HOSTED_RUNNER.pattern}$")

    def repository_path(self, value):
        path = ROOT / value
        self.assertTrue(path.resolve().is_relative_to(ROOT), f"Path leaves repository: {value}")
        return path

    def test_host_test_and_check_paths_exist(self):
        for line, _, key, _, _ in self.workflows[HOST]:
            self.assertNotEqual(key, "working-directory",
                                f"{HOST}:{line}: path checks assume the checkout directory")
        commands = list(self.commands(HOST))
        self.assertTrue(commands, "No host test or check commands found")
        for line, words in commands:
            with self.subTest(line=line, command=shlex.join(words)):
                program, *args = words
                if re.fullmatch(r"python3(?:\.\d+)?", program) and args[:3] == ["-m", "pip", "install"]:
                    self.assertEqual(args[3:-1], ["-q", "-r"], "Expected pip install -q -r FILE")
                    self.assertTrue(self.repository_path(args[-1]).is_file(), args[-1])
                elif re.fullmatch(r"python3(?:\.\d+)?", program):
                    self.assertTrue(args and args[0].endswith(".py"), "Expected a script path")
                    self.assertTrue(self.repository_path(args[0]).is_file(), args[0])
                elif program == "make":
                    self.assertTrue(len(args) >= 3 and args[0] == "-C",
                                    "Expected make -C DIRECTORY TARGET")
                    makefile = self.repository_path(args[1]) / "Makefile"
                    self.assertTrue(makefile.is_file(), makefile)
                    rules = makefile.read_text(encoding="utf-8")
                    targets = {target for rule in re.findall(r"^([^\s:#=]+(?: +[^\s:#=]+)*):(?!=)",
                                                             rules, re.M)
                               for target in rule.split()}
                    for target in args[2:]:
                        self.assertIn(target, targets, makefile)
                else:
                    self.fail(f"Unsupported host check command: {program}")

    def test_firmware_workflow_only_sets_up_compiles_and_summarizes(self):
        for line, _, key, value, _ in self.workflows[FIRMWARE]:
            if key == "uses":
                with self.subTest(line=line):
                    action, _, ref = scalar(value).partition("@")
                    self.assertTrue(ref and action in FIRMWARE_ACTIONS, value)

        sketches = []
        for line, words in self.commands(FIRMWARE):
            with self.subTest(line=line, command=shlex.join(words)):
                if words[:2] == FIRMWARE_COMPILE:
                    self.assertTrue(self.repository_path(words[1]).is_file(), words[1])
                    # Keep upload and export options outside the allowed flags.
                    args = " ".join(words[2:-1])
                    self.assertRegex(args, r"^(?:--fqbn[ =]|-b )arduino:avr:nano$")
                    self.assertFalse(words[-1].startswith("-"), "Expected a sketch path")
                    sketch = self.repository_path(words[-1])
                    self.assertTrue((sketch / f"{sketch.name}.ino").is_file(), sketch)
                    sketches.append(sketch)
                else:
                    self.assertEqual(words[0], "arduino-cli")
                    self.assertTrue(words[1:] == ("version",) or words[1:3] in ARDUINO_SETUP,
                                    "Expected an Arduino CLI setup command")
        self.assertEqual(len(sketches), 1, "Expected one Arduino sketch compile")


class FirmwareSummaryTest(unittest.TestCase):
    """Synthetic wrapper tests with a fake CLI and invented sizes."""

    FAKE_CLI = """#!/usr/bin/env python3
import json
import os
import sys

args = sys.argv[1:]
with open(os.environ["FAKE_CLI_LOG"], "a") as log:
    print(json.dumps(args), file=log)
if args[0] == "compile":
    print("Synthetic compiler diagnostic", file=sys.stderr)
    if os.environ["FAKE_CLI_MODE"] != "missing":
        print("Sketch uses 123 bytes (0%) of program storage space. Maximum is 30720 bytes.")
        print("Global variables use 45 bytes (2%) of dynamic memory.")
    sys.exit(7 if os.environ["FAKE_CLI_MODE"] == "failed" else 0)

responses = {
    ("version", "--json"): {"VersionString": "0.0.1"},
    ("core", "list", "--json"): {
        "platforms": [{"id": "arduino:avr", "installed_version": "0.0.2"}],
    },
    ("lib", "list", "--json"): {
        "installed_libraries": [
            {"library": {"name": "Adafruit BusIO", "version": "0.0.3"}},
            {"library": {"name": "Adafruit PWM Servo Driver Library", "version": "0.0.4"}},
        ],
    },
}
print(json.dumps(responses[tuple(args)]))
"""

    def run_wrapper(self, mode, summary_is_directory=False):
        with tempfile.TemporaryDirectory() as directory:
            temp = Path(directory)
            cli = temp / "arduino-cli"
            cli.write_text(self.FAKE_CLI, encoding="utf-8")
            cli.chmod(0o755)
            summary = temp / "job summary.md"
            if summary_is_directory:
                summary.mkdir()
            else:
                summary.write_text("Existing text\n", encoding="utf-8")
            log = temp / "cli.log"
            compile_args = ["--fqbn", "arduino:avr:nano", "software/firmware/quadruped_nano"]
            result = subprocess.run(
                [sys.executable, FIRMWARE_COMPILE[1], *compile_args],
                cwd=ROOT,
                env={
                    **os.environ,
                    "PATH": f"{temp}{os.pathsep}{os.environ['PATH']}",
                    "GITHUB_STEP_SUMMARY": str(summary),
                    "FAKE_CLI_LOG": str(log),
                    "FAKE_CLI_MODE": mode,
                },
                capture_output=True,
                text=True,
            )
            calls = [json.loads(line) for line in log.read_text().splitlines()]
            expected = [["compile", *compile_args]]
            if mode != "failed":
                expected.extend([
                    ["version", "--json"],
                    ["core", "list", "--json"],
                    ["lib", "list", "--json"],
                ])
            self.assertEqual(calls, expected)
            self.assertIn("Synthetic compiler diagnostic", result.stdout)
            return result, summary.read_text() if summary.is_file() else ""

    def test_reports_compile_lines_and_tool_versions(self):
        result, summary = self.run_wrapper("success")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertTrue(summary.startswith("Existing text\n"))
        for line in result.stdout.splitlines()[1:]:
            self.assertIn(f"\n{line}\n", summary)
        commit = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
        for item in (commit, "arduino:avr:nano", "0.0.1", "arduino:avr@0.0.2", "0.0.3", "0.0.4"):
            self.assertIn(f"`{item}`", summary)

    def test_compile_failure_survives_and_leaves_summary_alone(self):
        result, summary = self.run_wrapper("failed")
        self.assertEqual(result.returncode, 7)
        self.assertEqual(summary, "Existing text\n")

    def test_missing_size_lines_and_write_errors_do_not_fail_build(self):
        result, summary = self.run_wrapper("missing")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("No size line starting with 'Sketch uses'.", summary)
        self.assertIn("No size line starting with 'Global variables use'.", summary)
        result, _ = self.run_wrapper("success", summary_is_directory=True)
        self.assertEqual(result.returncode, 0)
        self.assertIn("Unable to write Nano firmware size summary", result.stderr)


if __name__ == "__main__":
    unittest.main()
