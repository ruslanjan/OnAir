#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
"""List the Rust files of onair-rs/crates and onair-rs/modes that are longer than 512 lines.

A code file has at most 512 lines (the count of `wc -l`). Run from anywhere:

    python3 onair-rs/tools/check_line_limit.py    # exit 1 if a file is too long
"""
import os
import sys

LIMIT = 512
HERE = os.path.dirname(os.path.abspath(__file__))
RS = os.path.dirname(HERE)  # onair-rs


def count_lines(path):
    with open(path, "rb") as f:
        return f.read().count(b"\n")


def main():
    long_files = []
    for top in ("crates", "modes"):
        for root, dirs, files in os.walk(os.path.join(RS, top)):
            dirs[:] = sorted(d for d in dirs if d != "target")
            for name in sorted(files):
                if name.endswith(".rs"):
                    path = os.path.join(root, name)
                    n = count_lines(path)
                    if n > LIMIT:
                        long_files.append((n, os.path.relpath(path, RS)))
    for n, path in sorted(long_files, key=lambda x: x[1]):
        print(f"{n:6} {path}")
    if long_files:
        print(f"{len(long_files)} file(s) longer than {LIMIT} lines", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
