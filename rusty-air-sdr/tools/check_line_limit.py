#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
"""List the code files of the repository that are longer than 512 lines.

A code file has at most 512 lines (the count of `wc -l`). The check reads every tracked file with a code
extension in all folders (rusty-air-sdr/, rust/, tools/, .github/ ...). Only legacy/ is not checked: it is the
upstream C++ program, kept as the porting reference. Run from anywhere:

    python3 rusty-air-sdr/tools/check_line_limit.py    # exit 1 if a file is too long
"""
import os
import subprocess
import sys

LIMIT = 512
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))  # the repository
CODE = (".rs", ".py", ".sh", ".ps1", ".c", ".h", ".cpp", ".hpp", ".js", ".ts", ".kt", ".java", ".wgsl", ".glsl")
SKIP = ("legacy/",)


def tracked_files():
    """The tracked files; without git (a source archive) every file under the repository except build folders."""
    try:
        out = subprocess.run(["git", "-C", ROOT, "ls-files", "-z"], capture_output=True, check=True).stdout
        return [f for f in out.decode().split("\0") if f]
    except (OSError, subprocess.CalledProcessError):
        found = []
        for root, dirs, files in os.walk(ROOT):
            dirs[:] = sorted(d for d in dirs if d not in ("target", ".git"))
            found += [os.path.relpath(os.path.join(root, name), ROOT).replace(os.sep, "/") for name in sorted(files)]
        return found


def count_lines(path):
    with open(path, "rb") as f:
        return f.read().count(b"\n")


def main():
    long_files = []
    for rel in tracked_files():
        if not rel.endswith(CODE) or rel.startswith(SKIP):
            continue
        path = os.path.join(ROOT, rel)
        if not os.path.isfile(path):
            continue
        n = count_lines(path)
        if n > LIMIT:
            long_files.append((n, rel))
    for n, rel in sorted(long_files, key=lambda x: x[1]):
        print(f"{n:6} {rel}")
    if long_files:
        print(f"{len(long_files)} file(s) longer than {LIMIT} lines", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
