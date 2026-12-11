#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
"""Turns the JSON lines of `perf_curves --recordings` into the report on off-air recordings.

    python3 tools/perf_curves/recorded_report.py recorded.jsonl [more.jsonl ...] --out docs/perf

Reads `modes.json` in the output folder (the test-signal thresholds, from `report.py`) and writes there:
    recorded.json          one row per recording: what it decodes, the thresholds, the test-signal threshold
    recorded_curves.json   one row per measured point
    recorded_none.json     the recordings that gave nothing to count
    PERFORMANCE_RECORDINGS.md   the table (written one folder up)

A later line of a recording replaces an earlier one. With `--keep` the recordings that the inputs do not have stay
as they are in the output folder (to measure one recording again without the whole sweep). Python 3.9, no packages.
"""
import argparse
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from report import crossing, fmt, isotonic  # noqa: E402

# Recordings of the Signal Identification Wiki that were tried and gave no decode to count
# (archive, mode id, what the receiver does with it). Checked at the recording's centre, on the
# strongest carrier, and with the spectrum mirrored.
NOT_DECODED = [
    ("ACARS_IQ.zip", "acars", "5 frames started, no block decoded. The receiver decoded 4 of its 5 messages before the soft-decision change (PR 77)"),
    ("DPMR.zip", "dpmr_pmr446", "searching: no frame sync on a strong continuous signal"),
    ("Gqrx_20180224_175841_162476000.wav.zip", "dmr", "searching"),
    ("AM_HD_Radio_iBiquity.zip", "hd_radio", "searching (an AM-band HD Radio signal; the receiver is made for the FM band)"),
    ("DVB-C.zip", "dvb_c", "half a second of signal: the equaliser does not converge in that time"),
    ("GSM_downlink_BCCH.zip", "gsmr", "no cell found"),
    ("Inmarsat-C_TDM_EGC_IQ.zip", "inmarsat_c", "frames decode (station and frame number shown), but the recording holds no message to count"),
    ("E084_radiosonde_raw.zip", "radiosonde", "searching (not a sonde type that the receiver knows)"),
    ("13.56MHz_RFID_roomlock.zip", "nfc_rfid_13_56_mhz", "no frame"),
    ("125kHz_RFID_doorlock.zip", "em4100", "carrier found, no tag read"),
    ("Vor_IQ.zip", "vor", "a radial is shown; the receiver gives a reading, not decodes to count"),
    ("W-Mbus_Mode_S_68b.zip", "wireless_m_bus_meters", "no telegram from the one burst of the recording"),
    ("BLE_AndroidTV.zip", "bluetooth_le", "no packet (250 kS/s is too narrow for the 1 MHz signal)"),
    ("UMTS_O2_5_downlink.zip", "umts", "no cell found"),
    ("NR_OR_10_downlink.zip", "nr", "no cell found"),
    ("PAL.zip", "analog_tv", "the standard is recognised; a picture, not decodes to count"),
    ("SECAM.zip", "analog_tv", "the standard is recognised; a picture, not decodes to count"),
    ("Ggak_l2_baseband.zip", "arktika_m_ggak", "no frame"),
    ("Epirbsignal.zip", "cospas_sarsat_406_mhz", "no beacon decoded from the one burst"),
    ("MFSKIQ.zip", "mfsk", "no text, and none to be had: one tone at a time that steps down 877 Hz every 53 ms in a fixed staircase "
     "over 5 kHz at 130.9 kHz. No MFSK of the receiver (8 to 64 tones in 150 to 630 Hz), and no page of the wiki uses the file"),
]


def load(paths):
    recs = {}
    for p in paths:
        with open(p, encoding="utf-8") as f:
            for line in f:
                if line.strip():
                    d = json.loads(line)
                    recs[d["recording"]] = d
    return list(recs.values())


def seen(snr, own):
    """The SNR that the receiver sees: the added noise and the recording's own noise together."""
    if own is None:
        return snr
    return -10.0 * math.log10(10 ** (-snr / 10.0) + 10 ** (-own / 10.0))


def analyse(d, modes):
    own = d.get("recorded_snr_db")
    test = modes.get(d["mode"], {})
    row = {
        "recording": d["recording"], "mode": d["mode"], "name": d["name"], "status": d["status"],
        "recorded_snr": own, "clean_items": d.get("clean_words" if d.get("metric") == "text" else "clean_decodes", 0),
        "signal_secs": round(d.get("signal_secs", 0.0), 1), "measured": False, "notes": "",
        "snr50": None, "snr90": None, "added50": None, "test50": test.get("snr50"), "gap": None,
    }
    if d["status"] != "ok":
        row["notes"] = "nothing to count in the recording" if d["status"] == "no_decodes" else d["status"]
        return row, []
    pts = {p["snr_db"]: p for p in d["coarse"]}
    pts.update({p["snr_db"]: p for p in d["points"]})
    added = sorted(pts)
    raw = [min(1.0, pts[x]["fraction"]) for x in added]
    fit = isotonic(raw, [pts[x]["trials"] for x in added])
    xs = [seen(x, own) for x in added]
    notes = []
    if max(raw) < 0.8:
        notes.append("unstable: under 80 % of its decodes come again with 40 dB of added-noise SNR")
    elif min(raw) > 0.5:
        notes.append("no threshold found")
    else:
        row["measured"] = True
        for key, level in (("snr50", 0.5), ("snr90", 0.9)):
            v = crossing(xs, fit, level)
            row[key] = None if v is None else round(v, 1)
        v = crossing(added, fit, 0.5)
        row["added50"] = None if v is None else round(v, 1)
        # a comparison only where it means something: enough decodes, and a recording as wide as the mode
        if row["snr50"] is not None and row["test50"] is not None and row["clean_items"] >= 4 and not d.get("recording_note"):
            row["gap"] = round(row["snr50"] - row["test50"], 1)
    if d.get("recording_note"):
        notes.append(d["recording_note"] + ": the SNR is not comparable with the test signal's")
    if own is None:
        notes.append("own noise of the recording not visible: the SNR is of the added noise alone")
    elif row["added50"] is not None and own - row["added50"] < 6.0:
        notes.append("the recording is close to the threshold already: its own noise counts, and that estimate is rough")
    if row["clean_items"] < 4:
        notes.append(f"only {row['clean_items']} decode{'s' if row['clean_items'] != 1 else ''} in the recording")
    if d.get("basis") == "count":
        notes.append("scored by the number of decodes")
    if d.get("cut_short"):
        notes.append("sweep cut short by the time limit")
    row["notes"] = "; ".join(notes)
    curve = [
        {"recording": d["recording"], "mode": d["mode"], "snr_db": round(xs[i], 2), "added_snr_db": x,
         "fraction": round(raw[i], 4), "fit": round(fit[i], 4), "trials": pts[x]["trials"]}
        for i, x in enumerate(added)
    ]
    return row, curve


def markdown(rows, modes):
    ok = [r for r in rows if r["measured"]]
    out = [
        "# Receiver performance on off-air recordings",
        "",
        "Made by `tools/perf_curves/recorded_report.py`; do not edit by hand.",
        "",
        "[PERFORMANCE.md](PERFORMANCE.md) measures each receiver on its own generated test signal. Here the signal is a",
        "recording made off the air by somebody else: the I/Q samples of the",
        "[Signal Identification Wiki](https://www.sigidwiki.com). White noise is added to the recording, and the curve is",
        "the fraction of what the receiver decodes from the recording as it is that it still decodes with the noise.",
        "The recordings are not in this repository; `tools/perf_curves/recordings.py` downloads them.",
        "",
        "## How to read the numbers",
        "",
        "- **SNR** is in the channel width of the mode, as in PERFORMANCE.md, and is the SNR that the receiver sees:",
        "  the added noise together with the noise that the recording already has. That own noise is an estimate from",
        "  the spectrum of the recording (\"own SNR\"); where it cannot be seen, the SNR is of the added noise alone.",
        "- **against the test signal**: the 50 % point on the recording less the 50 % point on the generated signal.",
        "  A real transmitter, a real receiver filter and frequency error cost something, so a few dB is expected;",
        "  a large number says that the receiver leans on something only its own test signal has.",
        "- A recording is short and holds what it holds: a handful of messages, often of different strength. The",
        "  curves have steps, and a 50 % point from under ten decodes is good to a few dB.",
        f"- {len(ok)} recordings measured; {len(rows) - len(ok)} more decode but give no curve; "
        f"{len(NOT_DECODED)} recordings of signals that the app has a mode for gave nothing to count.",
        "",
        "## Thresholds",
        "",
        "| Recording | Mode | Decodes | Own SNR, dB | 50 %, dB | 90 %, dB | Test signal 50 %, dB | Against the test signal, dB | Notes |",
        "|---|---|---:|---:|---:|---:|---:|---:|---|",
    ]
    for r in sorted(rows, key=lambda r: (not r["measured"], r["name"].lower(), r["recording"])):
        gap = "" if r["gap"] is None else f"{r['gap']:+.1f}"
        out.append(
            f"| {r['recording']} | {r['name']} (`{r['mode']}`) | {r['clean_items']} | {fmt(r['recorded_snr'])} | {fmt(r['snr50'])} | "
            f"{fmt(r['snr90'])} | {fmt(r['test50'])} | {gap} | {r['notes']} |"
        )
    out += [
        "",
        "## Recordings that gave nothing to count",
        "",
        "Each was tried at its centre, on its strongest carrier and with the spectrum mirrored. Some are faults of a",
        "receiver, some are recordings too short or too narrow for it, some are modes that show a reading or a picture",
        "and make no decodes.",
        "",
        "| Archive on the wiki | Mode | What the receiver does |",
        "|---|---|---|",
    ]
    for archive, mode, what in NOT_DECODED:
        out.append(f"| {archive} | {modes.get(mode, {}).get('name', mode)} (`{mode}`) | {what} |")
    out += [
        "",
        "## Measure again",
        "",
        "```text",
        "python3 tools/perf_curves/recordings.py --dir /tmp/sigid",
        "cargo run --profile ci -p rusty-air-sdr-cli --example perf_curves -- --recordings /tmp/sigid/list.tsv --out recorded.jsonl",
        "python3 tools/perf_curves/recorded_report.py recorded.jsonl --out docs/perf",
        "```",
        "",
    ]
    return "\n".join(out)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("inputs", nargs="+")
    ap.add_argument("--out", required=True)
    ap.add_argument("--keep", action="store_true", help="keep the recordings of the output folder that the inputs do not have")
    args = ap.parse_args()
    with open(os.path.join(args.out, "modes.json"), encoding="utf-8") as f:
        modes = {m["mode"]: m for m in json.load(f)}
    rows, curves = [], []
    for d in load(args.inputs):
        row, curve = analyse(d, modes)
        rows.append(row)
        curves += curve

    def dump(name, value):
        with open(os.path.join(args.out, name), "w", encoding="utf-8") as f:
            f.write("[\n" + ",\n".join(json.dumps(v, ensure_ascii=False) for v in value) + "\n]\n")

    if args.keep:
        have = {r["recording"] for r in rows}
        for name, into in (("recorded.json", rows), ("recorded_curves.json", curves)):
            with open(os.path.join(args.out, name), encoding="utf-8") as f:
                into.extend(v for v in json.load(f) if v["recording"] not in have)
    rows.sort(key=lambda r: (r["name"].lower(), r["recording"]))
    dump("recorded.json", rows)
    dump("recorded_curves.json", curves)
    dump("recorded_none.json", [{"archive": a, "mode": m, "name": modes.get(m, {}).get("name", m), "what": w} for a, m, w in NOT_DECODED])
    with open(os.path.join(os.path.dirname(os.path.abspath(args.out)), "PERFORMANCE_RECORDINGS.md"), "w", encoding="utf-8") as f:
        f.write(markdown(rows, modes))
    print(f"{sum(r['measured'] for r in rows)} of {len(rows)} recordings measured")


if __name__ == "__main__":
    main()
