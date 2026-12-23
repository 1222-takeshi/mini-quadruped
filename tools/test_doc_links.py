#!/usr/bin/env python3
"""Check local Markdown destinations and literal repository paths offline."""

import re
import subprocess
import unittest
from functools import lru_cache
from html import unescape
from pathlib import Path
from urllib.parse import unquote, urlsplit

ROOT = Path(__file__).resolve().parents[1]
FENCE = re.compile(r"^ {0,3}(`{3,}|~{3,})(.*)$")
CODE = re.compile(r"(?<!`)(`+)(?!`)(.+?)(?<!`)\1(?!`)")
DEST = r'''(?:<([^<>]*)>|((?:\\[() ]|[^\s()<>\\]|\([^\s()]*\))*))'''
TITLE = r'''(?:[ \t]+(?:"[^"]*"|'[^']*'|\([^)]*\)))?'''
LINK_TEXT = r"(?<!\\)\[(?:[^\[\]]|\[[^\[\]]*\])*\]\(\s*"
LINK = re.compile(LINK_TEXT + DEST + TITLE + r"\s*\)")
LINK_START = re.compile(r"(?=" + LINK.pattern + r")")
DEFINITION = re.compile(r"^ {0,3}\[[^\[\]]+\]:[ \t]*" + DEST + TITLE + r"[ \t]*$")
HEADING = re.compile(r"^ {0,3}#{1,6}[ \t]+(.+?)(?:[ \t]+#+)?[ \t]*$")
PATH = re.compile(r"(?:\.{1,2}/|/?)(?:[\w.-]+/)+[\w.-]*")
PYTHON = re.compile(
    r"(?:python(?:3(?:\.\d+)?)?|cad/\.venv/bin/python)\s+(\S+\.py)(?=\s|$)"
)
MAKE = re.compile(r"make\s+-C\s+([\w.-]+(?:/[\w.-]+)*/?)(?=\s|$)")
SKETCH = re.compile(r"arduino-cli\s+(?:compile|upload)\s+.*?((?<!\S)[\w.-]+/\S+)\s*$")
GENERATED = ("cad/out/", "session1_record/", "calibration_record/", "session_output/")


def markdown_lines(source):
    """Yield line numbers, text, and language (None for Markdown prose)."""
    source = re.sub(r"<!--.*?-->", lambda m: "\n" * m[0].count("\n"), source, flags=re.S)
    marker = ""
    language = None
    for number, line in enumerate(source.splitlines(), 1):
        fence = FENCE.match(line)
        if marker:
            if fence and fence[1].startswith(marker) and not fence[2].strip():
                marker = ""
            else:
                yield number, line, language
        elif fence:
            marker = fence[1]
            language = fence[2].strip().partition(" ")[0]
        else:
            yield number, line, None


def local_links(line):
    line = CODE.sub(lambda m: " " * len(m[0]), line)
    definition = DEFINITION.match(line)
    matches = [definition] if definition else LINK_START.finditer(line)
    for match in matches:
        destination = re.sub(r"\\([() ])", r"\1", match[1] or match[2] or "")
        if destination and not re.match(r"^(?:[a-zA-Z][a-zA-Z0-9+.-]*:|//)", destination):
            yield destination


def literal_paths(line, language, root_dirs):
    """Read exact code-span paths and selected command operands."""
    if language is None:
        snippets = [match[2].strip() for match in CODE.finditer(line)]
        if line.startswith(("    ", "\t")):
            snippets.append(line.strip())
    elif language in {"sh", "bash", "shell"}:
        snippets = [line.strip()]
    else:
        return

    for snippet in snippets:
        make = MAKE.match(snippet)
        if make:
            yield "/" + make[1]
            continue
        command = PYTHON.match(snippet) or SKETCH.fullmatch(snippet)
        value = command[1] if command else snippet
        if not PATH.fullmatch(value) or value.startswith(GENERATED):
            continue
        # Require a repo-relative prefix, explicit relative path, or a file
        # extension so slash-separated notation in prose is ignored.
        if (value.split("/")[0] in root_dirs or value.startswith(("./", "../"))
                or Path(value).suffix):
            yield value


@lru_cache(maxsize=None)
def anchors(path):
    slugs = set()
    for _, line, language in markdown_lines(path.read_text(encoding="utf-8")):
        heading = HEADING.match(line) if language is None else None
        if heading:
            label = LINK.sub(lambda m: m[0].split("](", 1)[0][1:], heading[1])
            base = re.sub(r"[^\w -]", "", unescape(label).lower()).replace(" ", "-")
            slug = base
            suffix = 1
            while slug in slugs:
                slug = f"{base}-{suffix}"
                suffix += 1
            slugs.add(slug)
    return slugs


def link_error(document, destination):
    url = urlsplit(destination)
    value = unquote(url.path)
    if value.startswith("/"):
        path = ROOT / value.lstrip("/")
    else:
        path = document.parent / value if value else document
    path = path.resolve()
    if not path.is_relative_to(ROOT):
        return "target leaves the repository"
    if not path.exists() or (value.endswith("/") and not path.is_dir()):
        return "target does not exist"
    if path.suffix.lower() == ".md" and path.is_file() and url.fragment:
        if unquote(url.fragment) not in anchors(path):
            return "heading anchor does not exist"
    return None


class DocLinksTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tracked = subprocess.check_output(["git", "ls-files", "-z"], cwd=ROOT)
        files = [Path(name.decode("utf-8")) for name in tracked.split(b"\0") if name]
        cls.documents = [ROOT / path for path in files if path.suffix.lower() == ".md"]
        cls.root_dirs = {path.parts[0] for path in files if len(path.parts) > 1}

    def test_local_links_and_images(self):
        self.assertTrue(self.documents, "No tracked Markdown documents found")
        for document in self.documents:
            for number, line, language in markdown_lines(document.read_text(encoding="utf-8")):
                if language is not None:
                    continue
                for destination in local_links(line):
                    with self.subTest(document=document.relative_to(ROOT), line=number,
                                      link=destination):
                        self.assertIsNone(link_error(document, destination))

    def test_literal_repo_paths(self):
        for document in self.documents:
            for number, line, language in markdown_lines(document.read_text(encoding="utf-8")):
                for value in literal_paths(line, language, self.root_dirs):
                    with self.subTest(document=document.relative_to(ROOT), line=number,
                                      path=value):
                        if value.startswith("/") or value.split("/")[0] in self.root_dirs:
                            target = ROOT / value.lstrip("/")
                        else:
                            target = document.parent / value
                        self.assertTrue(target.resolve().is_relative_to(ROOT),
                                        "path leaves the repository")
                        self.assertTrue(target.is_dir() if value.endswith("/") else target.exists(),
                                        "path does not exist")

    def test_common_link_syntax(self):
        self.assertEqual(
            list(local_links('![x](<pic one.svg> "title") [x](../README.md#usage) '
                             '[x](file(one).md) [web](https://example.com) '
                             '`[x](ignored.md)` [web](//example.com)')),
            ["pic one.svg", "../README.md#usage", "file(one).md"],
        )
        self.assertEqual(list(local_links('[![x](image.svg)](page.md)')),
                         ["page.md", "image.svg"])
        self.assertEqual(list(local_links('[pic]: <figures/pic.svg> "title"')),
                         ["figures/pic.svg"])

    def test_code_block_scope(self):
        source = "<!-- [x](ignored.md) -->\n~~~sh\npython3 tools/example.py\n~~~~\n[x](a.md)"
        lines = list(markdown_lines(source))
        self.assertEqual(lines[1:], [
            (3, "python3 tools/example.py", "sh"), (5, "[x](a.md)", None),
        ])
        self.assertEqual(list(literal_paths(lines[1][1], "sh", {"tools"})),
                         ["tools/example.py"])
        self.assertEqual(list(literal_paths("`cad/out/frame.stl` `software/gait.*`", None,
                                            {"cad", "software"})), [])


if __name__ == "__main__":
    unittest.main()
