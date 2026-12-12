#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
# Independent DVB-T / DVB-T2 test signals from GNU Radio gr-dtv (3.10, e.g. `apt install gnuradio`; set PYTHON to the python it was built for, such as python3.12), then the
# partial-band check: the example cuts them to what a 2.4 Msps radio passes. Writes about 1.7 GB to $OUT.
set -e
HERE=$(dirname "$0")
OUT=${OUT:-/tmp/grdtv}
mkdir -p "$OUT"
${PYTHON:-python3} "$HERE/mkts.py" "$OUT/ts.ts" 200000
# DVB-T 8K GI 1/4 64-QAM 2/3, cell id 1234 (15 s at 64/7 Msps)
${PYTHON:-python3} "$HERE/dvbt_tx.py" 8k 1/4 64qam 2/3 "$OUT/ts.ts" "$OUT/dvbt_8k.cf32" 1234
# DVB-T2 32K GI 1/128 PP7 extended 256-QAM 2/3 (parameters of gr-dtv's vv003-cr23.grc: 202 FEC blocks, 3 TI blocks, 59 data symbols)
${PYTHON:-python3} "$HERE/dvbt2_tx.py" 32k 1/128 256qam 2/3 7 202 3 59 ext "$OUT/ts.ts" "$OUT/t2_32k.cf32"
cd "$HERE/../../.."
for f in dvbt_8k t2_32k; do
  for off in 0 1500000 -2500000; do
    echo "== $f, 2.4 Msps radio, channel centre $off Hz from the tuned frequency, 10 dB"
    cargo run -q --release -p rusty-air-sdr-mode-dvbt --example dvb_file -- "$OUT/$f.cf32" cf32 9142857.142857 \
      --radio 2400000 --offset "$off" --snr 10 --seconds 6
  done
done
