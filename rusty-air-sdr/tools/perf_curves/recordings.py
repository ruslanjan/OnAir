#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
"""Off-air recordings as the signal of `perf_curves --recordings`.

The recordings are the I/Q samples of the Signal Identification Wiki
(https://www.sigidwiki.com). They are not part of this repository: this script
downloads the ones in RECORDINGS, cuts the wanted channel out of each (moved to
the centre, at the sample rate of its mode) and writes the list that
`perf_curves --recordings` reads.

    python3 tools/perf_curves/recordings.py --dir /tmp/sigid            # download + prepare
    cargo run --profile ci -p rusty-air-sdr-cli --example perf_curves -- \
        --recordings /tmp/sigid/list.tsv --out recorded.jsonl

A recording already has noise of its own. The script estimates it (see
`levels`) and writes the SNR of the recording in the channel width of its mode
beside the signal power; `report.py` puts the curve on the SNR that the
receiver sees: the recording's own noise and the added noise together.
Needs numpy and scipy.
"""
import argparse
import json
import os
import subprocess
import sys
import time
import zipfile
from fractions import Fraction

import numpy as np
from scipy import signal as sp

HERE = os.path.dirname(os.path.abspath(__file__))
MODES = os.path.join(HERE, "..", "..", "docs", "perf", "modes.json")
WIKI = "https://www.sigidwiki.com/wiki/Special:FilePath/"

# (label, archive on the wiki, WAV inside it, mode id, offset of the wanted channel from the centre in Hz)
RECORDINGS = [
    ("AIS", "AIS_IQ.zip", "AIS IQ.wav", "ais", 25000),
    # as it was recorded, tuned to the middle of the signal: the receiver finds the tones (the dial frequency is 1749 Hz lower)
    ("Link-11 CLEW", "Link-11_CLEW.zip", "Link-11 CLEW.wav", "link_11_clew", 0),
    ("TETRA", "TETRA_IQ.zip", "TETRA IQ.wav", "tetra", 0),
    ("VDL2", "VDL-M2_IQ.zip", "VDL2 IQ.wav", "vdl2", 0),
    ("ERMES", "ERMES_IQ.zip", "ERMES IQ.wav", "ermes", 0),
    ("DMR", "DMR.zip", "SDRSharp_20160101_231914Z_12kHz_IQ.wav", "dmr", 0),
    ("APRS 145.070 MHz", "APRS_IQ_145070kHz_IQ.zip", "SDRSharp_20150819_190253Z_145070kHz_IQ.wav", "aprs", 0),
    ("DAB", "DAB.zip", "DAB.wav", "dab", 0),
    ("DRM mode B", "DRM_B.zip", "DRM_B.wav", "drm", 0),
    ("DECT", "Dect.zip", "dect.wav", "dect_cordless_phones", 0),
    ("FLEX 929.613 MHz", "FLEX_Pager_IQ_20150816_929613kHz_IQ.zip", "FLEX Pager IQ 20150816_929613kHz_IQ.wav", "flex", 0),
    ("LTE 1.4 MHz", "LTE_VF_1.4_downlink.zip", "LTE_VF_1.4_downlink.wav", "lte", 0),
    ("LTE 10 MHz", "LTE_OR_10_downlink.zip", "LTE_OR_10_downlink.wav", "lte", 0),
    ("M20 sonde", "M20IQ.zip", "audio_405801400Hz_21-57-33_01-08-2023.wav", "radiosonde", 0),
    ("RS41 sonde", "RS41.zip", "RS41.wav", "radiosonde", 0),
    ("DFM17 sonde", "DFM17.zip", "DFM17.wav", "radiosonde", 0),
    ("NFC", "NFC.zip", "SDRSharp_20200527_065458Z_13560000Hz_IQ.wav", "nfc_rfid_13_56_mhz", 0),
    ("NXDN96", "NXDN_IQ.zip", "NXDN96 IQ.wav", "nxdn", 0),
    ("NXDN48", "NXDN_IQ.zip", "NXDN48 IQ.wav", "nxdn", 0),
    ("POCSAG", "POCSAG_IQ.zip", "POCSAG_IQ.wav", "pocsag", -10484),
    ("TETRAPOL", "Tetrapol_2_channels.zip", "Tetrapol.wav", "tetrapol", 750),
    ("Wi-Fi", "Wi-Fi.zip", "Wi-Fi.wav", "wi_fi_networks", 0),
    ("Bluetooth LE", "BLE_McDonalds.zip", "BLE_McDonalds.wav", "bluetooth_le", 0),
    ("GOES-17 HRIT", "GOES_HRIT+CDA.zip", "GOES17 HRIT+CDA.wav", "goes_hrit", 0),
    ("GOES-17 CDA", "GOES_HRIT+CDA.zip", "GOES17 HRIT+CDA.wav", "goes_cda", -806641),
    ("NB-IoT", "Telstra_NB_IoT.zip", "SDRSharp_20201028_014744Z_787200000Hz_IQ.wav", "nbiot", 0),
    ("SSTV Scottie 1", "SSTV_Scottie_1_LSB.7z", "SSTV Scottie 1 LSB.wav", "sstv", -1900),
    ("Inmarsat Aero 10500", "Inmarst_Aero_10500_Bd_OQPSK_IQ.zip", "Inmarst Aero 10500 Bd OQPSK.wav", "inmarsat_aero", 0),
    # The three below are left as recorded: the UMTS carrier is 100 kHz above the centre of its recording and the
    # 5G sync block 450 kHz below; the receivers look for them there.
    ("GSM BCCH", "GSM_downlink_BCCH.zip", "GSM_TK_03_downlink_BCCH.wav", "gsmr", 0),
    ("UMTS", "UMTS_O2_5_downlink.zip", "UMTS_O2_5_downlink.wav", "umts", 0),
    ("5G NR 10 MHz", "NR_OR_10_downlink.zip", "NR_OR_10_downlink.wav", "nr", 0),
]

# Recordings whose spectrum is mirrored (I and Q exchanged when they were made): the receivers
# decode them only when it is turned back.
MIRRORED = {"TETRA", "VDL2", "ERMES", "DMR"}
# Recordings of a lower-sideband transmission, for a receiver that takes the upper sideband: turned over the same way.
# (The SSTV recording has its carrier 1900 Hz above the centre.)
LOWER_SIDEBAND = {"SSTV Scottie 1"}
# Recordings far stronger than their own noise that are brought to a much higher rate: the images of the usual
# resampling filter (70 dB down) would stand above that noise as carriers of their own.
STRONG = {"Inmarsat Aero 10500"}
# Where the signal is in the recording when that is not at the offset: the AIS receiver takes two
# channels 25 kHz either side of its centre, and the recording holds one of them at its own centre.
SIGNAL_AT = {"AIS": 0, "SSTV Scottie 1": -150}
# What else makes a recording's threshold no measure of the receiver's sensitivity.
NOTES = {"SSTV Scottie 1": "the recording lost samples every few seconds, and the decode counted is its one picture in one piece"}


def fetch(folder, archive):
    """Downloads one archive (once) and unpacks it into its own folder."""
    zips, out = os.path.join(folder, "zips"), os.path.join(folder, "ex", archive.rsplit(".", 1)[0])
    os.makedirs(zips, exist_ok=True)
    path = os.path.join(zips, archive)
    if not os.path.exists(path):
        print("download", archive, file=sys.stderr)
        subprocess.run(["curl", "-sSfL", "--retry", "3", "-o", path + ".part", WIKI + archive], check=True)
        os.replace(path + ".part", path)
        time.sleep(1.5)  # a small site: one file at a time
    if not os.path.isdir(out):
        os.makedirs(out)
        if archive.endswith(".7z"):
            try:
                import py7zr  # pip install py7zr
                with py7zr.SevenZipFile(path) as z:
                    z.extractall(out)
            except ImportError:
                subprocess.run(["7z", "x", "-y", "-o" + out, path], check=True, stdout=subprocess.DEVNULL)
            return out
        try:
            with zipfile.ZipFile(path) as z:
                z.extractall(out)
        except (NotImplementedError, zipfile.BadZipFile):  # deflate64: the unzip program knows it
            subprocess.run(["unzip", "-o", "-q", path, "-d", out], check=True)
    return out


def read_wav(path):
    """The sample rate and the complex samples of a two-channel (I, Q) WAV file."""
    b = open(path, "rb").read()
    i = b.find(b"fmt ")
    fmt, _, rate, _, _, bits = np.frombuffer(b[i + 8:i + 24], dtype="<u2,<u2,<u4,<u4,<u2,<u2")[0]
    j = b.find(b"data", i)
    raw = b[j + 8:j + 8 + int.from_bytes(b[j + 4:j + 8], "little")]  # not the chunks after the samples
    if bits == 8:
        x = (np.frombuffer(raw, np.uint8).astype(np.float32) - 127.5) / 127.5
    elif bits == 16:
        x = np.frombuffer(raw[:len(raw) // 2 * 2], "<i2").astype(np.float32) / 32768
    elif bits == 24:
        a = np.frombuffer(raw[:len(raw) // 3 * 3], np.uint8).reshape(-1, 3).astype(np.int32)
        v = a[:, 0] | (a[:, 1] << 8) | (a[:, 2] << 16)
        x = np.where(v >= 1 << 23, v - (1 << 24), v).astype(np.float32) / (1 << 23)
    elif bits == 32 and fmt == 3:
        x = np.frombuffer(raw[:len(raw) // 4 * 4], "<f4").copy()
    else:
        x = np.frombuffer(raw[:len(raw) // 4 * 4], "<i4").astype(np.float32) / 2**31
    x = x[:len(x) // 2 * 2].reshape(-1, 2)
    return int(rate), (x[:, 0] + 1j * x[:, 1]).astype(np.complex64)


def channel(z, rate, offset, out_rate, strong=False):
    """The channel at `offset` moved to the centre, at `out_rate` (`strong`: with a filter 140 dB deep)."""
    if offset:
        z = z * np.exp(-2j * np.pi * offset / rate * np.arange(len(z))).astype(np.complex64)
    f = Fraction(out_rate / rate).limit_denominator(2000)
    if f != 1:
        z = sp.resample_poly(z, f.numerator, f.denominator, window=("kaiser", 14.0 if strong else 5.0))
    return z.astype(np.complex64)


def levels(z, rate, width):
    """(signal power per sample inside `width` while the signal is on, SNR in dB or None).

    `z` is the recording with the channel at the centre, at its own rate. The
    noise density is read from a spectrogram, as the weaker of two estimates:
    inside the channel in the pauses of the signal (the 10th percentile over
    time, for a signal that comes in bursts), and beside the channel (the 10th
    percentile over the part of the recording's passband outside the channel).
    A signal that fills the recording with no pause shows no noise: an SNR
    under 3 dB is given as unknown. It is an estimate: the noise beside a
    channel is not always the noise inside it."""
    width = min(width, rate) if width > 0 else rate
    nfft = 1024
    while nfft < 16384 and rate / nfft > width / 24:
        nfft *= 2
    hop = max(nfft, int(len(z) / 4000))
    k = (len(z) - nfft) // hop + 1
    if k < 8:
        return float(np.mean(np.abs(z) ** 2)), None
    win = np.hanning(nfft).astype(np.float32)
    s = np.empty((k, nfft), np.float32)
    for a in range(k):
        s[a] = np.abs(np.fft.fftshift(np.fft.fft(z[a * hop:a * hop + nfft] * win))) ** 2
    s /= (win**2).sum() * nfft  # power per bin, per sample: the sum over the bins of a row is the mean power
    f = np.fft.fftshift(np.fft.fftfreq(nfft, 1 / rate))
    inside = np.abs(f) <= width / 2
    p = s[:, inside].sum(axis=1)  # power in the channel, frame by frame
    on = p > np.percentile(p, 99.9) / 100  # within 20 dB of the strongest frames
    total = float(p[on].mean())
    # an exponential variable (the power of noise in one bin): its 10th percentile is 0.105 of its mean
    low = np.percentile(s, 10, axis=0) / 0.105
    floors = [float(low[inside].sum())] if (~on).mean() > 0.1 else []
    quiet = np.median(s, axis=0)
    passband = (quiet > np.median(quiet[inside]) * 1e-6) & ~inside & (np.abs(f) < rate * 0.47)
    if passband.sum() >= max(8, inside.sum() // 4):
        floors.append(float(np.percentile(quiet[passband], 10) / 0.693 * inside.sum()))
    if not floors or total <= min(floors) * 2:
        return total, None
    floor = min(floors)
    return total - floor, 10 * np.log10((total - floor) / floor)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--dir", required=True, help="folder for the downloads, the channel files and list.tsv")
    ap.add_argument("--only", help="labels to prepare, separated by commas")
    args = ap.parse_args()
    modes = {m["mode"]: m for m in json.load(open(MODES))}
    os.makedirs(os.path.join(args.dir, "cut"), exist_ok=True)
    rows = []
    for label, archive, wav, mode, offset in RECORDINGS:
        if args.only and label not in args.only.split(","):
            continue
        info = modes[mode]
        rate, z = read_wav(os.path.join(fetch(args.dir, archive), wav))
        if label in MIRRORED or label in LOWER_SIDEBAND:
            z = np.conj(z)
        power, snr = levels(channel(z, rate, SIGNAL_AT.get(label, offset), rate), rate, info["bandwidth"])
        z = channel(z, rate, offset, info["sample_rate"], label in STRONG)[:40_000_000]
        name = "".join(c if c.isalnum() else "_" for c in label) + ".cf32"
        z.tofile(os.path.join(args.dir, "cut", name))
        note = NOTES.get(label, "")
        if rate < info["bandwidth"] * 0.99:
            note = f"the recording is {rate / 1e3:.0f} kHz wide, the mode takes {info['bandwidth'] / 1e3:.0f} kHz"
        rows.append(f"{mode}\tcut/{name}\t{label}\t{power:.6g}\t{'' if snr is None else f'{snr:.1f}'}\t{note}")
        print(rows[-1], file=sys.stderr)
    with open(os.path.join(args.dir, "list.tsv"), "w") as f:
        f.write("# mode\tfile\tlabel\tpower\trecorded SNR dB\tnote\n" + "\n".join(rows) + "\n")


if __name__ == "__main__":
    main()
