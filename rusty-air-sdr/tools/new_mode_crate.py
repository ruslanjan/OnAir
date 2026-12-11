#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Create an empty mode crate modes/<name>/ and register it in rusty-air-sdr-modes.

usage: python3 tools/new_mode_crate.py [--group <feature>] <name> [<name> ...]
<feature> is the Cargo feature of the mode group in crates/rusty-air-sdr-modes/Cargo.toml
(tv, ham, satellite ...; the default is "custom"). See docs/BUILD_FEATURES.md.
The crate exposes `pub const MODES: &[ModeDef] = &[];` until its agent fills it.
"""
import os, re, sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

def add_crate(name, group):
    d = os.path.join(ROOT, "modes", name)
    crate = f"rusty-air-sdr-mode-{name}"
    rs = crate.replace("-", "_")
    if not os.path.exists(d):
        os.makedirs(os.path.join(d, "src"))
        open(os.path.join(d, "Cargo.toml"), "w").write(f'''[package]
name = "{crate}"
description = "RustyAirSDR modes: {name}"
version.workspace = true
edition.workspace = true
rust-version.workspace = true
publish.workspace = true
license.workspace = true

[dependencies]
rusty-air-sdr-core.workspace = true
rusty-air-sdr-dsp.workspace = true
log.workspace = true
''')
        open(os.path.join(d, "src", "lib.rs"), "w").write(f'''// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: {name} (not ported yet).

use rusty_air_sdr_core::ModeDef;

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[];
''')
    # workspace dependency
    ws = os.path.join(ROOT, "Cargo.toml")
    s = open(ws).read()
    line = f'{crate} = {{ path = "modes/{name}" }}\n'
    if line not in s:
        s = s.replace("rusty-air-sdr-engine = { path = \"crates/rusty-air-sdr-engine\" }\n",
                      "rusty-air-sdr-engine = { path = \"crates/rusty-air-sdr-engine\" }\n" + line)
        open(ws, "w").write(s)
    # rusty-air-sdr-modes dependency
    mc = os.path.join(ROOT, "crates", "rusty-air-sdr-modes", "Cargo.toml")
    s = open(mc).read()
    dep = f"{crate} = {{ workspace = true, optional = true }}\n"
    if dep not in s:
        s = s.replace("[dependencies]\n", "[dependencies]\n" + dep, 1)
        # the crate goes into the feature of its group (docs/BUILD_FEATURES.md)
        feat = re.search(rf"^{re.escape(group)} = \[(.*)\]$", s, re.M)
        if not feat:
            sys.exit(f"no feature {group} in {mc}")
        s = s[:feat.start(1)] + feat.group(1) + f', "dep:{crate}"' + s[feat.end(1):]
        open(mc, "w").write(s)
    # registry line
    rg = os.path.join(ROOT, "crates", "rusty-air-sdr-modes", "src", "registry.rs")
    s = open(rg).read()
    reg = f'    #[cfg(feature = "{group}")]\n    {rs}::MODES,\n'
    if reg not in s:
        s = s.replace("const MODULES: &[&[ModeDef]] = &[\n", "const MODULES: &[&[ModeDef]] = &[\n" + reg, 1)
        open(rg, "w").write(s)

if __name__ == "__main__":
    args = sys.argv[1:]
    group = "custom"
    if args[:1] == ["--group"]:
        if len(args) < 2:
            sys.exit("--group needs a feature name")
        group, args = args[1], args[2:]
    for n in args:
        if not re.fullmatch(r"[a-z0-9_]+", n):
            sys.exit(f"bad name {n}")
        add_crate(n, group)
