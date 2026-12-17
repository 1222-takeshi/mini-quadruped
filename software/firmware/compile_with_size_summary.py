#!/usr/bin/env python3
"""Compile once and report the Arduino CLI size lines in the Actions job summary."""

import argparse
import json
import os
import subprocess
import sys
from pathlib import Path


SIZE_PREFIXES = ("Sketch uses ", "Global variables use ")
LIBRARIES = ("Adafruit BusIO", "Adafruit PWM Servo Driver Library")


def cli_json(*args):
    return json.loads(subprocess.check_output(["arduino-cli", *args, "--json"]))


def write_summary(path, fqbn, size_lines):
    commit = subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip()
    cli_version = cli_json("version")["VersionString"]
    cores = {
        core["id"]: core["installed_version"]
        for core in cli_json("core", "list")["platforms"]
    }
    libraries = {
        entry["library"]["name"]: entry["library"]["version"]
        for entry in cli_json("lib", "list")["installed_libraries"]
    }
    core_id = ":".join(fqbn.split(":")[:2])
    lines = [
        "## Nano firmware size",
        "",
        f"- Commit `{commit}`",
        f"- FQBN `{fqbn}`",
        f"- Arduino CLI `{cli_version}`",
        f"- AVR core `{core_id}@{cores[core_id]}`",
        *(f"- {name} `{libraries[name]}`" for name in LIBRARIES),
        "",
    ]
    lines.append("```text")
    for prefix in SIZE_PREFIXES:
        lines.append(size_lines.get(prefix, f"No size line starting with {prefix.strip()!r}."))
    lines.extend(("```", ""))
    with Path(path).open("a", encoding="utf-8") as summary:
        summary.write("\n".join(lines) + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fqbn", "-b", required=True)
    parser.add_argument("sketch")
    args = parser.parse_args()

    size_lines = {}
    command = ["arduino-cli", "compile", "--fqbn", args.fqbn, args.sketch]
    with subprocess.Popen(
        command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT
    ) as compile_process:
        for raw_line in compile_process.stdout:
            sys.stdout.buffer.write(raw_line)
            sys.stdout.buffer.flush()
            line = raw_line.decode("utf-8", errors="replace").rstrip("\r\n")
            for prefix in SIZE_PREFIXES:
                if line.startswith(prefix):
                    size_lines[prefix] = line

    status = compile_process.returncode
    summary_path = os.environ.get("GITHUB_STEP_SUMMARY")
    if status == 0 and summary_path:
        try:
            write_summary(summary_path, args.fqbn, size_lines)
        except (OSError, subprocess.CalledProcessError, ValueError, KeyError, TypeError) as error:
            # The compiler result is the only build criterion.
            print(f"Unable to write Nano firmware size summary: {error}", file=sys.stderr)
    return status if status >= 0 else 128 - status


if __name__ == "__main__":
    sys.exit(main())
