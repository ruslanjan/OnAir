#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
"""Turns the JSON lines of the `perf_curves` example into the performance report.

    python3 tools/perf_curves/report.py curves.jsonl [more.jsonl ...] --out docs/perf

Writes into the output folder:
    modes.json       one row per mode: what was measured, the thresholds, the notes
    curves.json      one row per measured point: mode, SNR, the fraction decoded right (`fraction`), the
                     fraction decoded at all, right or wrong (`any`), and the smoothed curve (`fit`)
    theory.json      the ideal curves of the few modes that have a simple one
    weak.json        the FT8 family: the 50 % point per station, in 2500 Hz, and the WSJT-X figure
    stations.json    the FT8 family: one row per station and measured point
    thresholds.tsv   mode, SNR for 50 % and 90 % of the clean decodes
    PERFORMANCE.md   the method and the table (written one folder up)

A later line of a mode replaces an earlier one, so a second pass can be appended.
Python 3.9, no packages.
"""
import argparse
import json
import math
import os
import re

# Groups whose modes measure or look at a signal instead of decoding one.
NOT_DEMODULATORS = {"Meters", "Interference Hunting", "Receivers & Analysers", "Plugins"}

WHY = {
    "no_generator": "no test signal",
    "no_decodes": "no countable decodes from the test signal: sound, picture and measuring modes, and a few modes this tool does not drive right",
    "too_slow": "too few decodes within the time budget (a wide or slow mode)",
    "panic": "the receiver or its test signal failed",
    "probe": "not swept",
}


def isotonic(ys, ws):
    """Least-squares non-decreasing fit (pool adjacent violators)."""
    blocks = []
    for y, w in zip(ys, ws):
        blocks.append([y, w, 1])
        while len(blocks) > 1 and blocks[-2][0] > blocks[-1][0]:
            y2, w2, n2 = blocks.pop()
            y1, w1, n1 = blocks.pop()
            blocks.append([(y1 * w1 + y2 * w2) / (w1 + w2), w1 + w2, n1 + n2])
    out = []
    for y, _, n in blocks:
        out += [y] * n
    return out


def crossing(xs, ys, level):
    """The lowest x where the non-decreasing curve reaches `level` (linear between points)."""
    if not xs or ys[-1] < level:
        return None
    if ys[0] >= level:
        return xs[0]
    for i in range(1, len(xs)):
        if ys[i] >= level:
            x0, x1, y0, y1 = xs[i - 1], xs[i], ys[i - 1], ys[i]
            return x0 + (x1 - x0) * (level - y0) / (y1 - y0)
    return None


def q(x):
    return 0.5 * math.erfc(x / math.sqrt(2.0))


# The ideal receiver of a few simple modes: the chance that every bit of a frame is right. `bits` is the
# number of bits that must be right, `rate` the bit rate, `duty` the part of a bit the carrier is on.
THEORY = {
    "ais": {
        "label": "Ideal coherent GMSK (BT 0.4), 200 bits, no error correction",
        "rate": 9600.0, "bits": 200, "duty": 1.0,
        "ber": lambda ebn0: q(math.sqrt(2.0 * 0.8 * ebn0)),
    },
    "adsb": {
        "label": "Ideal non-coherent pulse position, 112 bits, no error correction",
        "rate": 1.0e6, "bits": 112, "duty": 0.5,
        "ber": lambda ebn0: 0.5 * math.exp(-ebn0 / 2.0),
    },
}


# The FT8 family: the test signal is several stations of different strength in one slot, so the curve of the
# whole signal has steps. Here each station gets its own SNR (in the 2500 Hz that WSJT-X reports in), and all
# stations of a mode fall on one curve. `guide` is the decoding threshold that the WSJT-X user guide gives
# (https://wsjt.sourceforge.io/wsjtx-doc/wsjtx-main-2.7.0.html), None where it gives none. The stations are
# those of `test_stations` in modes/wsjt/src/signal.rs: message, level in dB.
JT = [("CQ K1ABC FN42", 0.0), ("K1ABC W9XYZ -12", -4.0), ("W9XYZ K1ABC R-05", -8.0), ("CQ DX G4ABC IO91", -3.0),
      ("TNX BOB 73 GL", -10.0)]
WEAK = {
    "ft8": (-20.0, [("CQ K1ABC FN42", 0.0), ("K1ABC W9XYZ -12", -6.0), ("W9XYZ K1ABC R-05", -10.0),
                    ("CQ PJ4/K1ABC", -3.0), ("TNX BOB 73 GL", -12.0), ("G4ABC DL1XYZ RR73", -8.0),
                    ("CQ JA1XYZ PM95", -14.0), ("7123456789ABCDEF01", -9.0)]),
    "ft4": (-16.5, [("CQ K1ABC FN42", 0.0), ("K1ABC W9XYZ EN37", -5.0), ("W9XYZ K1ABC +03", -8.0),
                    ("CQ TEST DL1XYZ JO62", -3.0), ("VK2ABC ZL1XYZ 73", -10.0)]),
    "wspr": (-31.0, [("K1ABC FN42 37", 0.0), ("G4XYZ IO91 23", -6.0), ("PJ4/K1ABC 30", -10.0),
                     ("DL1XYZ/P 10", -4.0), ("<K1ABC> FN42AX 37", -8.0)]),
    "jt65": (-25.0, JT),
    "jt9": (-27.0, JT),
    "q65": (None, [("CQ K1ABC FN42", 0.0), ("K1ABC W9XYZ -12", -4.0), ("W9XYZ K1ABC RRR", -8.0),
                   ("CQ DX G4ABC IO91", -3.0)]),
    "fst4": (None, [("CQ K1ABC FN42", 0.0), ("K1ABC W9XYZ -12", -4.0), ("W9XYZ K1ABC RRR", -8.0),
                    ("CQ DX G4ABC IO91", -3.0), ("TNX BOB 73 GL", -6.0)]),
    "ft2": (None, [("CQ K1ABC FN42", 0.0), ("K1ABC W9XYZ -10", -4.0), ("W9XYZ K1ABC RRR", -7.0)]),
    "jt4": (-23.0, JT[:4]),
    "msk144": (None, [("CQ K1ABC FN42", 0.0)]),
}


def words(text):
    """The words of a message or a summary line, without the signed numbers (the tool drops those)."""
    return [w for w in text.split() if not re.fullmatch(r"[+-]\d+(\.\d+)?", w)]


def weak_rows(d):
    """Per station of a weak-signal mode: its own SNR in 2500 Hz and the fraction of its messages decoded."""
    guide, stations = WEAK[d["mode"]]
    items = d.get("items") or []
    if d["status"] != "ok" or not items:
        return None, []
    total = 10.0 * math.log10(sum(10 ** (level / 10.0) for _, level in stations))
    to_2500 = 10.0 * math.log10(d["noise_width_hz"] / 2500.0)
    pts = {p["snr_db"]: p for p in d["coarse"]}
    pts.update({p["snr_db"]: p for p in d["points"]})
    rows = []
    for msg, level in stations:
        want = words(msg)
        mine = [i for i, name in enumerate(items) if words(name)[-len(want):] == want]
        if not mine:
            continue
        for x in sorted(pts):
            each = pts[x].get("each") or []
            if len(each) != len(items):
                continue
            rows.append({
                "mode": d["mode"], "station": msg, "level_db": level,
                "snr2500_db": round(x + to_2500 + level - total, 2),
                "fraction": round(sum(each[i] for i in mine) / len(mine), 4), "trials": pts[x]["trials"],
            })
    rows.sort(key=lambda r: r["snr2500_db"])
    fit = isotonic([r["fraction"] for r in rows], [r["trials"] for r in rows])
    for r, f in zip(rows, fit):
        r["fit"] = round(f, 4)
    half = crossing([r["snr2500_db"] for r in rows], fit, 0.5)
    summary = {
        "mode": d["mode"], "name": d["name"], "stations": len({r["station"] for r in rows}),
        "station_snr50_db": None if half is None else round(half, 1), "guide_db": guide,
    }
    return summary, rows


def load(paths):
    modes = {}
    for p in paths:
        with open(p, encoding="utf-8") as f:
            for line in f:
                line = line.strip()
                if line:
                    d = json.loads(line)
                    modes[d["mode"]] = d
    return list(modes.values())


def analyse(d):
    """The row of `modes.json` and the rows of `curves.json` of one mode."""
    row = {
        "mode": d["mode"], "name": d["name"], "group": d["group"],
        "sample_rate": d["sample_rate"], "bandwidth": d["bandwidth"],
        "status": d["status"], "measured": False, "why_not": "", "notes": "",
        "metric": d.get("metric", ""), "basis": d.get("basis", ""),
        "clean_items": d.get("clean_words" if d.get("metric") == "text" else "clean_decodes", 0),
        "signal_secs": round(d.get("signal_secs", 0.0), 2),
        "snr10": None, "snr50": None, "snr90": None, "cn0_50": None,
    }
    if d["group"] in NOT_DEMODULATORS:
        row["why_not"] = "a meter or analyser, not a demodulator"
        return row, []
    if d["status"] != "ok":
        row["why_not"] = WHY.get(d["status"], d["status"])
        return row, []
    pts = {p["snr_db"]: p for p in d["coarse"]}
    pts.update({p["snr_db"]: p for p in d["points"]})
    xs = sorted(pts)
    raw = [min(1.0, pts[x]["fraction"]) for x in xs]
    fit = isotonic(raw, [pts[x]["trials"] for x in xs])
    top = max(raw)
    if top < 0.8:
        row["why_not"] = "unstable: under 80 % of the clean decodes even with 40 dB of SNR"
        return row, []
    if min(raw) > 0.5:
        row["why_not"] = "no threshold found: it reports the same on noise alone (a detector)"
        return row, []
    width = d["noise_width_hz"]
    row["measured"] = True
    for key, level in (("snr10", 0.1), ("snr50", 0.5), ("snr90", 0.9)):
        v = crossing(xs, fit, level)
        row[key] = None if v is None else round(v, 1)
    if row["snr50"] is not None:
        row["cn0_50"] = round(row["snr50"] + 10.0 * math.log10(width), 1)
    notes = []
    if row["metric"] == "text":
        notes.append("scored by the words of its running text")
    if row["basis"] == "count":
        notes.append("scored by the number of decodes, right or wrong (their text changes from run to run)")
    if row["clean_items"] < 12:
        notes.append(f"only {row['clean_items']} decodes in the clean signal")
    if d.get("cut_short"):
        notes.append("sweep cut short by the time limit")
    if row["snr10"] is not None and row["snr90"] is not None and row["snr90"] - row["snr10"] > 15.0:
        notes.append("wide transition: the test signal has parts of different strength or kind")
    if row["snr90"] is None:
        notes.append("never reaches 90 % in a steady way")
    row["notes"] = "; ".join(notes)
    curve = [
        {"mode": d["mode"], "snr_db": x, "cn0_db": round(x + 10.0 * math.log10(width), 2),
         "fraction": round(raw[i], 4), "any": round(min(1.0, pts[x]["count"]), 4), "fit": round(fit[i], 4),
         "trials": pts[x]["trials"]}
        for i, x in enumerate(xs)
    ]
    return row, curve


def theory_rows(rows):
    out = []
    for r in rows:
        t = THEORY.get(r["mode"])
        if t is None or not r["measured"]:
            continue
        width = r["bandwidth"] if 0 < r["bandwidth"] < r["sample_rate"] else r["sample_rate"]
        x = -10.0
        while x <= 30.0:
            ebn0 = 10 ** (x / 10.0) * width * t["duty"] / t["rate"]
            ok = (1.0 - t["ber"](ebn0)) ** t["bits"]
            out.append({"mode": r["mode"], "label": t["label"], "snr_db": round(x, 2), "fraction": round(ok, 5)})
            x += 0.25
    return out


def fmt(v):
    return "" if v is None else f"{v:.1f}"


def markdown(rows, weak):
    measured = [r for r in rows if r["measured"]]
    rest = [r for r in rows if not r["measured"]]
    out = [
        "# Receiver performance against noise",
        "",
        "Generated by `tools/perf_curves/report.py` from the output of the `perf_curves` example of",
        "`rusty-air-sdr-cli`; do not edit by hand. The data is in [perf/](perf/).",
        "",
        "**Measured on generated signals with added noise, not off the air.** Each mode's own test signal goes",
        "into its receiver with white Gaussian noise added. There is no fading, no frequency error, no",
        "interference and no radio, so a real antenna needs more signal than these numbers say. Use them to",
        "compare the receivers with each other, with theory and with themselves after a change.",
        "The same sweep on off-air recordings is in [PERFORMANCE_RECORDINGS.md](PERFORMANCE_RECORDINGS.md).",
        "",
        "## How to read the numbers",
        "",
        "- **Decoded** is the part of what the receiver decodes from the clean test signal that it still",
        "  decodes with the noise. Each decode is matched by its summary line without the measured values in",
        "  it (level, SNR, error rate), so a false or garbled decode does not count.",
        "- **SNR** is the power of the signal while it is on, against the noise power in the mode's channel",
        "  width (the width column). **C/N0** is the same against the noise in 1 Hz, so it does not depend on",
        "  that width.",
        "- **50 %** and **90 %** are the SNR where half and nine tenths of the clean decodes come through.",
        "- A test signal with several stations or bursts of different strength gives a curve with steps; the",
        "  SNR is then that of the whole signal.",
        "",
        f"{len(measured)} of {len(rows)} modes have a curve; the others are listed at the end with the reason.",
        "",
        "## Thresholds",
        "",
        "| Group | Mode | Id | Width, Hz | 50 %, dB | 90 %, dB | C/N0 at 50 %, dB-Hz | Notes |",
        "|---|---|---|---:|---:|---:|---:|---|",
    ]
    for r in sorted(measured, key=lambda r: (r["group"], r["snr50"] if r["snr50"] is not None else 99.0)):
        width = r["bandwidth"] if 0 < r["bandwidth"] < r["sample_rate"] else r["sample_rate"]
        out.append(
            f"| {r['group']} | {r['name']} | `{r['mode']}` | {width:.0f} | {fmt(r['snr50'])} | {fmt(r['snr90'])} "
            f"| {fmt(r['cn0_50'])} | {r['notes']} |"
        )
    if weak:
        out += [
            "",
            "## The FT8 family, per station",
            "",
            "The test signals of these modes hold several stations of different strength, so the table above",
            "gives the SNR of all of them together. Here each station has its own SNR, in the 2500 Hz that",
            "WSJT-X reports in, and the 50 % point is that of all stations of the mode together. The last column",
            "is the decoding threshold from the",
            "[WSJT-X user guide](https://wsjt.sourceforge.io/wsjtx-doc/wsjtx-main-2.7.0.html).",
            "",
            "| Mode | Stations | 50 % per station, dB in 2500 Hz | WSJT-X guide, dB |",
            "|---|---:|---:|---:|",
        ]
        for w in weak:
            out.append(f"| {w['name']} | {w['stations']} | {fmt(w['station_snr50_db'])} | {fmt(w['guide_db'])} |")
    out += ["", "## Not measured", ""]
    reasons = {}
    for r in rest:
        reasons.setdefault(r["why_not"], []).append(r["name"])
    for why, names in sorted(reasons.items(), key=lambda kv: -len(kv[1])):
        out.append(f"- **{why[0].upper()}{why[1:]}** ({len(names)}): {', '.join(sorted(names))}")
    out += [
        "",
        "## Measure again",
        "",
        "```text",
        "cd rusty-air-sdr",
        "cargo run --profile ci -p rusty-air-sdr-cli --example perf_curves -- --out curves.jsonl",
        "python3 tools/perf_curves/report.py curves.jsonl --out docs/perf",
        "```",
        "",
        "`--modes a,b` measures only some modes, and a later line of a mode replaces an earlier one, so one",
        "mode can be measured again and appended. The whole sweep takes about an hour and a half on four cores. The modes that decode in time slots (the FT8 family) get twice the signal and ten times the processor time of the others, and `--mode-secs 900` lets their sweeps finish.",
        "",
    ]
    return "\n".join(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("inputs", nargs="+")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    rows, curves, weak, stations = [], [], [], []
    for d in sorted(load(args.inputs), key=lambda d: (d["group"], d["mode"])):
        row, curve = analyse(d)
        if d["mode"] in WEAK and row["measured"]:
            summary, per_station = weak_rows(d)
            if summary is not None and per_station:
                weak.append(summary)
                stations += per_station
                row["notes"] = "; ".join(n for n in (row["notes"], "see the per-station numbers") if n)
        rows.append(row)
        curves += curve
    os.makedirs(args.out, exist_ok=True)

    def dump(name, value):
        with open(os.path.join(args.out, name), "w", encoding="utf-8") as f:
            f.write("[\n" + ",\n".join(json.dumps(v, ensure_ascii=False) for v in value) + "\n]\n")

    dump("modes.json", rows)
    dump("curves.json", curves)
    dump("theory.json", theory_rows(rows))
    dump("weak.json", weak)
    dump("stations.json", stations)
    with open(os.path.join(args.out, "thresholds.tsv"), "w", encoding="utf-8") as f:
        f.write("mode\tsnr50_db\tsnr90_db\tcn0_50_dbhz\tnoise_width_hz\n")
        for r in rows:
            if r["measured"] and r["snr50"] is not None:
                width = r["bandwidth"] if 0 < r["bandwidth"] < r["sample_rate"] else r["sample_rate"]
                f.write(f"{r['mode']}\t{fmt(r['snr50'])}\t{fmt(r['snr90'])}\t{fmt(r['cn0_50'])}\t{width:.0f}\n")
    with open(os.path.join(os.path.dirname(os.path.abspath(args.out)), "PERFORMANCE.md"), "w", encoding="utf-8") as f:
        f.write(markdown(rows, weak))
    print(f"{sum(r['measured'] for r in rows)} of {len(rows)} modes measured")


if __name__ == "__main__":
    main()
