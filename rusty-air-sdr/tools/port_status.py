#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
"""Write rusty-air-sdr/PORT_STATUS.md: every mode of the C++ app and how far it is proven in the Rust port.

Reads the C++ mode table (legacy/app/ui/mode_table.cpp, kBuiltinModes and kGroupNames), the group headings of MODES.md,
the test-signal switch of legacy/core/src/engine/modes.cpp (to guess each family's core/src/<folder>), and the ModeInfo ids
in rusty-air-sdr/crates/rusty-air-sdr-modes/src (to mark the ported modes), and rusty-air-sdr/REAL_SIGNALS.tsv (the modes that were checked
with a real signal). Run from anywhere:

    python3 rusty-air-sdr/tools/port_status.py            # writes rusty-air-sdr/PORT_STATUS.md
    python3 rusty-air-sdr/tools/port_status.py --check    # exit 1 if the file is out of date
"""
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
RS = os.path.dirname(HERE)            # rusty-air-sdr
ROOT = os.path.dirname(RS)            # the repository
LEGACY = os.path.join(ROOT, "legacy")  # the upstream C++ program (core/, app/), not built
OUT = os.path.join(RS, "PORT_STATUS.md")
REAL = os.path.join(RS, "REAL_SIGNALS.tsv")

# C++ row name -> (Rust ids, note) for the rows the port covers. Keep in step with the MODES of rusty-air-sdr-modes.
PORTED = {
    "FM": ("fm", "stereo, RDS PS / RT / PI; RDS burst error correction (1 and 2 bits); no soft or voted correction"),
    "AM broadcast": ("am", "AM in the general receiver; MW and SW presets are in Known frequencies; AMSS station name and service identifier"),
    "FM (two-way radio)": ("nfm", "noise squelch; channel presets are in Known frequencies"),
    "General receiver": ("usb, lsb", "NFM, AM, USB, LSB are separate modes (nfm, am, usb, lsb); CW and CW-L are the CW detector of usb and lsb, WFM mono is the Mono setting of fm; no DSB and RAW"),
    "ADS-B": ("adsb", "coherent slicer with sequence estimation, subtraction of a decoded reply and separation slicer (two replies at the same time)"),
    "ACARS": ("acars", "multi-block reassembly"),
    "AIS": ("ais", "collision cancelling, satellite mode without the TLE Doppler hints"),
    "POCSAG": ("pocsag", "FLEX is the mode flex (modes/pager)"),
    "APRS (AFSK)": ("aprs", "1200 Bd AFSK, as the C++ row"),
}

# Each mode crate lists its ported C++ rows in modes/<crate>/PORTED.tsv ("<C++ row name>\t<rust id>").
for _crate in sorted(os.listdir(os.path.join(RS, "modes"))):
    _tsv = os.path.join(RS, "modes", _crate, "PORTED.tsv")
    if os.path.exists(_tsv):
        for _line in open(_tsv, encoding="utf-8"):
            _parts = _line.rstrip("\n").split("\t")
            if len(_parts) >= 2 and _parts[0].strip():
                PORTED.setdefault(_parts[0].strip(), (_parts[1].strip(), "modes/" + _crate))


# families the scans above cannot place (no test-signal or screen entry of their own)
FIXED_FOLDERS = {0: "dvbt"}


def read(path):
    with open(path, encoding="utf-8", errors="replace") as f:
        return f.read()


def strip_comments(src):
    """Remove // and /* */ comments, keeping string literals intact."""
    out, i, n = [], 0, len(src)
    while i < n:
        c = src[i]
        if c == '"':
            j = i + 1
            while j < n and src[j] != '"':
                j += 2 if src[j] == "\\" else 1
            out.append(src[i:j + 1])
            i = j + 1
        elif src.startswith("//", i):
            j = src.find("\n", i)
            i = n if j < 0 else j
        elif src.startswith("/*", i):
            j = src.find("*/", i + 2)
            i = n if j < 0 else j + 2
        else:
            out.append(c)
            i += 1
    return "".join(out)


def split_top(s, sep=","):
    """Split at `sep` outside brackets and strings."""
    parts, depth, cur, i = [], 0, [], 0
    while i < len(s):
        c = s[i]
        if c == '"':
            j = i + 1
            while j < len(s) and s[j] != '"':
                j += 2 if s[j] == "\\" else 1
            cur.append(s[i:j + 1])
            i = j + 1
            continue
        if c in "({[":
            depth += 1
        elif c in ")}]":
            depth -= 1
        if c == sep and depth == 0:
            parts.append("".join(cur).strip())
            cur = []
        else:
            cur.append(c)
        i += 1
    if "".join(cur).strip():
        parts.append("".join(cur).strip())
    return parts


def c_string(expr):
    """The text of "a" "b", N_("a") or nullptr."""
    expr = expr.strip()
    if expr in ("nullptr", "NULL", ""):
        return ""
    parts = re.findall(r'"((?:[^"\\]|\\.)*)"', expr)
    return "".join(p.replace('\\"', '"').replace("\\\\", "\\") for p in parts)


def braced_body(src, start):
    """The text inside the braces that open at src[start] == '{'."""
    depth, i = 0, start
    while i < len(src):
        c = src[i]
        if c == '"':
            j = i + 1
            while j < len(src) and src[j] != '"':
                j += 2 if src[j] == "\\" else 1
            i = j + 1
            continue
        if c == "{":
            depth += 1
        elif c == "}":
            depth -= 1
            if depth == 0:
                return src[start + 1:i]
        i += 1
    raise ValueError("unbalanced braces")


_CONSTS = None


def int_expr(expr):
    """A family number: a literal, a named constant (kKlwFamily), or such + / - a literal."""
    global _CONSTS
    expr = expr.strip()
    if re.fullmatch(r"-?\d+", expr):
        return int(expr)
    if _CONSTS is None:
        _CONSTS = {}
        for top in ("core", "app"):
            for dirpath, _, files in os.walk(os.path.join(LEGACY, top)):
                for fn in files:
                    if fn.endswith((".h", ".cpp")):
                        for k, v in re.findall(r"constexpr\s+int\s+(\w+)\s*=\s*(\d+)\s*;", read(os.path.join(dirpath, fn))):
                            _CONSTS.setdefault(k, int(v))
    m = re.fullmatch(r"(?:\w+::)*(\w+)\s*(?:([+-])\s*(\d+))?", expr)
    if not m or m.group(1) not in _CONSTS:
        raise ValueError(f"cannot read the family {expr!r}")
    v = _CONSTS[m.group(1)]
    if m.group(2):
        v = v + int(m.group(3)) if m.group(2) == "+" else v - int(m.group(3))
    return v


def mode_rows(table_src):
    src = strip_comments(table_src)
    m = re.search(r"kBuiltinModes\[\]\s*=\s*\{", src)
    body = braced_body(src, m.end() - 1)
    rows = []
    for entry in split_top(body):
        if not entry.startswith("{"):
            continue
        f = split_top(entry[1:-1])
        rows.append({
            "family": int_expr(f[0]),
            "name": c_string(f[1]),
            "group": int_expr(f[2]),
            "blurb": c_string(f[4]) if len(f) > 4 else "",
        })
    return rows


def group_names(table_src):
    src = strip_comments(table_src)
    m = re.search(r"kGroupNames\[kNumGroups\]\s*=\s*\{", src)
    return [c_string(x) for x in split_top(braced_body(src, m.end() - 1))]


def md_headings():
    heads = re.findall(r"^## (.+?) \(\d+\)\s*$", read(os.path.join(ROOT, "MODES.md")), re.M)
    return heads


def core_folders():
    base = os.path.join(LEGACY, "core", "src")
    return sorted(d for d in os.listdir(base) if os.path.isdir(os.path.join(base, d)))


def family_folders(folders):
    """family number -> core/src folder, from the test-signal switch of modes.cpp."""
    src = read(os.path.join(LEGACY, "core", "src", "engine", "modes.cpp"))
    m = re.search(r"makeModeSynth\(int stdMode[^{]*\{", src)
    body = src[m.end():]
    # where each make*Synth / *Synth class is defined
    defs = {}
    base = os.path.join(LEGACY, "core", "src")
    for d in folders:
        if d == "engine":
            continue
        for dirpath, _, files in os.walk(os.path.join(base, d)):
            for fn in files:
                if not fn.endswith((".cpp", ".h")):
                    continue
                text = read(os.path.join(dirpath, fn))
                for sym in re.findall(r"\b(make\w*Synth)\s*\([^;{]*\)\s*\{", text):
                    defs.setdefault(sym, d)
                for sym in re.findall(r"\b(?:class|struct)\s+(\w+Synth)\b[^;]*\{", text):
                    defs.setdefault(sym, d)
    out = {}
    for line in body.splitlines():
        if line.strip().startswith("default:"):
            break
        cases = []
        for x in re.findall(r"case\s+([\w:]+(?:\s*[+-]\s*\d+)?)\s*:", line):
            try:
                cases.append(int_expr(x))
            except ValueError:
                pass
        sym = re.search(r"\b(make\w*Synth)\s*\(", line) or re.search(r"make_unique<(\w+Synth)>", line)
        if not cases or not sym:
            continue
        folder = defs.get(sym.group(1))
        if not folder:
            continue
        fams = [c - 2 for c in cases]
        note = re.search(r"\(famil(?:y|ies)\s+(\d+)(?:\s*-\s*(\d+))?\)", line)
        if note:
            lo = int(note.group(1))
            hi = int(note.group(2) or lo)
            fams = list(range(lo, hi + 1))
        for fam in fams:
            out.setdefault(fam, folder)
    return out


def ui_folders(folders):
    """family number -> core/src folder, from the screen switch of app/panels/modeui.cpp (kAvRoadUi -> avroad)."""
    path = os.path.join(LEGACY, "app", "panels", "modeui.cpp")
    out = {}
    if not os.path.exists(path):
        return out
    for line in strip_comments(read(path)).splitlines():
        cases = [int(x) for x in re.findall(r"case\s+(\d+)\s*:", line)]
        sym = re.search(r"return\s+&?k(\w+?)Ui\b", line)
        if not cases or not sym:
            continue
        folder = sym.group(1).lower()
        if folder in folders:
            for fam in cases:
                out.setdefault(fam, folder)
    return out


def slug(name):
    s = re.sub(r"[^a-z0-9]+", "_", name.lower()).strip("_")
    return s[:32].strip("_") or "mode"


def rust_ids():
    """Ids of the ModeInfo consts in rusty-air-sdr-modes (ModeId("..."))."""
    ids = set()
    for top in (os.path.join(RS, "crates", "rusty-air-sdr-modes", "src"), os.path.join(RS, "modes")):
        for dirpath, _, files in os.walk(top):
            for fn in files:
                if fn.endswith(".rs"):
                    ids.update(re.findall(r'ModeId\("([a-z0-9_]+)"\)', read(os.path.join(dirpath, fn))))
    # ids built by macros are not visible to the regex: ask the CLI when it is built
    import subprocess
    tdir = os.environ.get("CARGO_TARGET_DIR", os.path.join(RS, "target"))
    ext = ".exe" if os.name == "nt" else ""
    names = ("rustyairsdr-cli", "rusty-air-sdr-cli")  # the name of the fork, then the name before the rename
    for exe in (os.path.join(tdir, prof, n + ext) for prof in ("release", "ci", "debug") for n in names):
        if os.path.exists(exe):
            try:
                out = subprocess.run([exe, "--list-modes"], capture_output=True, text=True, timeout=60).stdout
                ids.update(line.split()[0] for line in out.splitlines() if line.strip())
            except (OSError, subprocess.SubprocessError):
                pass
            break
    return ids


def level(proof):
    """The evidence level of a registered mode from its proof text (see the table in the head of PORT_STATUS.md)."""
    if proof.startswith(("test:", "manual:")):
        return "L3 off-air"
    if proof.startswith("vector:"):
        return "L2 vectors"
    return "L1 smoke"


def real_signals():
    """Rust id -> text of the "Proof" column, from REAL_SIGNALS.tsv."""
    out = {}
    if not os.path.exists(REAL):
        return out
    for n, line in enumerate(read(REAL).splitlines(), 1):
        if not line.strip() or line.startswith("#"):
            continue
        parts = [p.strip() for p in line.split("\t")]
        if len(parts) != 3 or parts[1] not in ("test", "manual", "vector") or not parts[2]:
            sys.exit(f"REAL_SIGNALS.tsv line {n}: need <rust id><TAB>test|manual|vector<TAB><evidence>")
        rid, kind, evidence = parts
        if rid in out:
            sys.exit(f"REAL_SIGNALS.tsv line {n}: {rid!r} is listed two times")
        if kind in ("test", "vector"):
            path = evidence.split(" (")[0]
            if not os.path.exists(os.path.join(RS, path)):
                sys.exit(f"REAL_SIGNALS.tsv line {n}: {path!r} is not in rusty-air-sdr")
        out[rid] = f"{kind}: {evidence}"
    return out


def cell(s):
    return s.replace("|", "\\|").replace("\n", " ")


def build():
    table = read(os.path.join(LEGACY, "app", "ui", "mode_table.cpp"))
    rows = mode_rows(table)
    cgroups = group_names(table)
    heads = md_headings()
    if len(heads) != len(cgroups) or any(h.upper() != c.upper() for h, c in zip(heads, cgroups)):
        sys.exit("MODES.md headings do not match kGroupNames")
    folders = core_folders()
    fam_dir = family_folders(folders)
    for fam, d in ui_folders(folders).items():
        fam_dir.setdefault(fam, d)
    have = rust_ids()
    taken = set(have)
    real = real_signals()
    used = set()
    counts = {"L1 smoke": 0, "L2 vectors": 0, "L3 off-air": 0}
    lines = []
    done = 0
    for gi, g in enumerate(heads):
        for r in (r for r in rows if r["group"] == gi):
            name = r["name"]
            ported = PORTED.get(name)
            if ported and all(i.strip() in have for i in ported[0].split(",")):
                rid, status, note = ported[0], "done", ported[1]
                done += 1
            else:
                base = slug(name)
                rid = base if base not in taken else f"{base}_{r['family']}"
                taken.add(rid)
                status, note = "todo", ""
                if ported:
                    note = f"listed as ported ({ported[0]}) but not registered"
            folder = fam_dir.get(r["family"]) or (FIXED_FOLDERS.get(r["family"]))
            if not folder:
                flat = re.sub(r"[^a-z0-9]", "", name.lower())
                first = re.sub(r"[^a-z0-9]", "", name.lower().split()[0]) if name.split() else ""
                folder = next((d for d in (flat, first) if d in folders), "")
            src = f"core/src/{folder}" if folder else ""
            ids = [i.strip() for i in rid.split(",") if i.strip() in real] if status == "done" else []
            used.update(ids)
            proof = "; ".join(sorted((real[i] for i in ids), key=lambda t: level(t), reverse=True))
            if status == "done":
                status = level(proof)
                counts[status] += 1
            lines.append(f"| {cell(g)} | {cell(name)} | {r['family']} | `{rid}` | {status} | {cell(proof)} | {cell(src)} | {cell(note)} |")
    unknown = sorted(set(real) - used)
    if unknown:
        sys.exit("REAL_SIGNALS.tsv: not the id of a registered mode: " + ", ".join(unknown))
    head = f"""# Port status of the RustyAirSDR modes

Generated by `tools/port_status.py` from `app/ui/mode_table.cpp` (the C++ mode table), `MODES.md` (the group names)
and `core/src/engine/modes.cpp` / `app/panels/modeui.cpp` (to guess each family's `core/src/<folder>`). Do not edit by hand:
run `python3 rusty-air-sdr/tools/port_status.py` after a mode is registered.
The C++ paths in this file (`app/`, `core/`) are under `legacy/`: the upstream C++ program, kept as the porting reference.

**{done} of {len(rows)} C++ modes are registered and pass the synthetic tests (level L1 or higher).
{counts["L3 off-air"]} of them are proven with a real signal (L3), {counts["L2 vectors"]} with independent test vectors (L2).
No mode is assessed as feature-equivalent to its C++ mode (L4).**

This is an experimental port. A mode in this table is not a claim that it does all that the C++ mode does: the
**Evidence** column says how far each mode is proven, and the **Notes** column lists the parts that are known to be
missing. The test signal of a mode is made by this program: the receiver and its test signal can agree on a wrong
reading of a standard, so L1 shows that the mode runs, not that it reads the standard correctly.

| Level | What is proven | What may be said |
|---|---|---|
| todo | The mode is not in the Rust program. | Not ported. |
| L1 smoke | The mode is registered; its receiver decodes the program's own test signal and survives hostile input (NaN, noise, garbage) with no panic. | Available, experimental. |
| L2 vectors | Test vectors that this program did not make (a standards suite, another implementation) give the expected decodes in an automated test. | Verified against test vectors. |
| L3 off-air | A real signal was decoded: a recording in the repository with an automated test, or a decode by a person with data that proves it. | Reception of a real signal shown. |
| L4 equivalent | The features, the known omissions, the sensitivity and the speed were compared with the C++ mode. | Parity for the listed features. |

The level of a row is the highest level with a proof in `REAL_SIGNALS.tsv`; with no line there it is L1. Nothing in
this repository gives L4 yet.

* **Rust id**: the id of a ported mode (`ModeId` in `crates/rusty-air-sdr-modes`). For a todo row it is a suggestion (the
  name made into a key); a mode agent may pick a better short key, but it must be unique, lower case, `[a-z0-9_]`.
* **C++ family**: the receiver family number (`setMode()`, `app/app.h`); rows with the same family share a receiver.
* **Proof**: what gives the row a level above L1, from `REAL_SIGNALS.tsv`. `test`: a recording of a real signal in
  the repository with an automated test. `manual`: a person decoded a real signal; the recording is not in the
  repository. `vector`: independent test vectors in the repository with an automated test. Blank: no proof beyond
  the synthetic tests. To add a proof, add a line to `REAL_SIGNALS.tsv` and run this script.
* **Notes**: the parts of the C++ mode that are known to be missing, or the crate of the mode.
* **C++ source**: the folder that makes the family's test signal or its screen, a guess; blank when the script
  could not tell.

| Group | Mode | C++ family | Rust id | Evidence | Proof | C++ source | Notes |
|---|---|---|---|---|---|---|---|
"""
    return head + "\n".join(lines) + "\n"


def main():
    text = build()
    if "--check" in sys.argv:
        ok = os.path.exists(OUT) and read(OUT) == text
        print("PORT_STATUS.md is " + ("up to date" if ok else "out of date"))
        sys.exit(0 if ok else 1)
    with open(OUT, "w", encoding="utf-8") as f:
        f.write(text)
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
