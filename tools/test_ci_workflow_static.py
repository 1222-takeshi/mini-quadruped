#!/usr/bin/env python3
"""Check the repository's block-style CI workflows without a YAML dependency."""

import re
import shlex
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
WORKFLOWS = ROOT / ".github/workflows"
HOST = "ci.yml"
FIRMWARE = "firmware-compile.yml"
FIELD = re.compile(r"^( *)(?:- +)?([\w-]+):(?: +|$)(.*)$")
HOSTED_RUNNER = re.compile(r"(?:ubuntu|windows|macos)-(?:latest|\d+(?:\.\d+)?)(?:-arm|-intel)?")
FIRMWARE_ACTIONS = {"actions/checkout", "arduino/setup-arduino-cli"}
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
                if re.fullmatch(r"python3(?:\.\d+)?", program):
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

    def test_firmware_workflow_only_sets_up_and_compiles(self):
        for line, _, key, value, _ in self.workflows[FIRMWARE]:
            if key == "uses":
                with self.subTest(line=line):
                    action, _, ref = scalar(value).partition("@")
                    self.assertTrue(ref and action in FIRMWARE_ACTIONS, value)

        sketches = []
        for line, words in self.commands(FIRMWARE):
            with self.subTest(line=line, command=shlex.join(words)):
                self.assertEqual(words[0], "arduino-cli")
                if words[1:2] == ("compile",):
                    # Accept the board flag in either common spelling and keep
                    # upload and binary export options outside the allowed flags.
                    args = " ".join(words[2:-1])
                    self.assertRegex(args, r"^(?:--fqbn[ =]|-b )\S+$")
                    self.assertFalse(words[-1].startswith("-"), "Expected a sketch path")
                    sketch = self.repository_path(words[-1])
                    self.assertTrue((sketch / f"{sketch.name}.ino").is_file(), sketch)
                    sketches.append(sketch)
                else:
                    self.assertTrue(words[1:] == ("version",) or words[1:3] in ARDUINO_SETUP,
                                    "Expected an Arduino CLI setup command")
        self.assertTrue(sketches, "No Arduino sketch compile found")


if __name__ == "__main__":
    unittest.main()
