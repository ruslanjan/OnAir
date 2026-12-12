#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
# Random transport stream (3 PIDs) to feed the gr-dtv transmitters. Usage: mkts.py out.ts packets
import sys, random
random.seed(1)
n = int(sys.argv[2])
with open(sys.argv[1], 'wb') as f:
    for i in range(n):
        pid = 0x100 + (i % 3)
        hdr = bytes([0x47, (pid >> 8) & 0x1f, pid & 0xff, 0x10 | (i & 15)])
        f.write(hdr + bytes(random.getrandbits(8) for _ in range(184)))
