#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
# DVB-T test signal (after /usr/share/gnuradio/examples/dtv/dvbt_tx_8k.grc; the reference signals block does the IFFT) from GNU Radio gr-dtv (independent of the RustyAirSDR modulator). Output cf32 at 64/7 Msps.
import sys
from gnuradio import gr, blocks, dtv, fft, digital
from gnuradio.fft import window
mode, gi, mod, cr, ts, out, cell = sys.argv[1:8]
T = {'2k': (dtv.T2k, 2048, 1512), '8k': (dtv.T8k, 8192, 6048)}[mode]
G = {'1/32': (dtv.GI_1_32, 32), '1/16': (dtv.GI_1_16, 16), '1/8': (dtv.GI_1_8, 8), '1/4': (dtv.GI_1_4, 4)}[gi]
M = {'qpsk': dtv.MOD_QPSK, '16qam': dtv.MOD_16QAM, '64qam': dtv.MOD_64QAM}[mod]
C = {'1/2': dtv.C1_2, '2/3': dtv.C2_3, '3/4': dtv.C3_4, '5/6': dtv.C5_6, '7/8': dtv.C7_8}[cr]
tb = gr.top_block()
n = T[2]
src = blocks.file_source(gr.sizeof_char, ts, False)
ed = dtv.dvbt_energy_dispersal(1)
rs = dtv.dvbt_reed_solomon_enc(2, 8, 0x11d, 255, 239, 8, 51, 8)
ci = dtv.dvbt_convolutional_interleaver(136, 12, 17)
ic = dtv.dvbt_inner_coder(1, n, M, dtv.NH, C)
bi = dtv.dvbt_bit_inner_interleaver(n, M, dtv.NH, T[0])
si = dtv.dvbt_symbol_inner_interleaver(n, T[0], 1)
mp = dtv.dvbt_map(n, M, dtv.NH, T[0], 1)
ref = dtv.dvbt_reference_signals(gr.sizeof_gr_complex, n, T[1], M, dtv.NH, C, C, G[0], T[0], 1, int(cell))
cp = digital.ofdm_cyclic_prefixer(T[1], T[1] + T[1] // G[1], 0, '')
gain = blocks.multiply_const_cc(0.05)
sink = blocks.file_sink(gr.sizeof_gr_complex, out, False)
tb.connect(src, ed, rs, ci, ic, bi, si, mp, ref, cp, gain, sink)
tb.run()
