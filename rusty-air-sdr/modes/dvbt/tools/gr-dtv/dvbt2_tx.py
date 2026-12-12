#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
# DVB-T2 test signal from GNU Radio gr-dtv. Output cf32 at 64/7 Msps (8 MHz channel).
import sys
from gnuradio import gr, blocks, dtv, fft, digital
from gnuradio.fft import window
fftn, gi, mod, cr, pp, fecblocks, tiblocks, syms, ext, ts, out = sys.argv[1:12]
F = {'1k': (dtv.FFTSIZE_1K, 1024), '2k': (dtv.FFTSIZE_2K, 2048), '4k': (dtv.FFTSIZE_4K, 4096), '8k': (dtv.FFTSIZE_8K_T2GI, 8192), '16k': (dtv.FFTSIZE_16K_T2GI, 16384), '32k': (dtv.FFTSIZE_32K_T2GI, 32768)}[fftn]
G = {'1/128': (dtv.GI_1_128, 128), '1/32': (dtv.GI_1_32, 32), '1/16': (dtv.GI_1_16, 16), '19/256': (dtv.GI_19_256, None), '1/8': (dtv.GI_1_8, 8), '19/128': (dtv.GI_19_128, None), '1/4': (dtv.GI_1_4, 4)}[gi]
glen = F[1] // G[1] if G[1] else {'19/256': F[1] * 19 // 256, '19/128': F[1] * 19 // 128}[gi]
M = {'qpsk': dtv.MOD_QPSK, '16qam': dtv.MOD_16QAM, '64qam': dtv.MOD_64QAM, '256qam': dtv.MOD_256QAM}[mod]
C = {'1/2': dtv.C1_2, '3/5': dtv.C3_5, '2/3': dtv.C2_3, '3/4': dtv.C3_4, '4/5': dtv.C4_5, '5/6': dtv.C5_6}[cr]
P = getattr(dtv, 'PILOT_PP' + pp)
E = dtv.CARRIERS_EXTENDED if ext == 'ext' else dtv.CARRIERS_NORMAL
fb, tib, ns = int(fecblocks), int(tiblocks), int(syms)
tb = gr.top_block()
src = blocks.file_source(gr.sizeof_char, ts, False)
bb = dtv.dvb_bbheader_bb(dtv.STANDARD_DVBT2, dtv.FECFRAME_NORMAL, C, dtv.RO_0_35, dtv.INPUTMODE_HIEFF, dtv.INBAND_OFF, 168, 4000000)
sc = dtv.dvb_bbscrambler_bb(dtv.STANDARD_DVBT2, dtv.FECFRAME_NORMAL, C)
bch = dtv.dvb_bch_bb(dtv.STANDARD_DVBT2, dtv.FECFRAME_NORMAL, C)
ldpc = dtv.dvb_ldpc_bb(dtv.STANDARD_DVBT2, dtv.FECFRAME_NORMAL, C, dtv.MOD_OTHER)
il = dtv.dvbt2_interleaver_bb(dtv.FECFRAME_NORMAL, C, M)
md = dtv.dvbt2_modulator_bc(dtv.FECFRAME_NORMAL, M, dtv.ROTATION_ON)
ci = dtv.dvbt2_cellinterleaver_cc(dtv.FECFRAME_NORMAL, M, fb, tib)
fm = dtv.dvbt2_framemapper_cc(dtv.FECFRAME_NORMAL, C, M, dtv.ROTATION_ON, fb, tib, E, F[0], G[0], dtv.L1_MOD_16QAM, P, 2, ns, dtv.PAPR_OFF, dtv.VERSION_111, dtv.PREAMBLE_T2_SISO, dtv.INPUTMODE_NORMAL, dtv.RESERVED_OFF, dtv.L1_SCRAMBLED_OFF, dtv.INBAND_OFF)
fi = dtv.dvbt2_freqinterleaver_cc(E, F[0], P, G[0], ns, dtv.PAPR_OFF, dtv.VERSION_111, dtv.PREAMBLE_T2_SISO)
pg = dtv.dvbt2_pilotgenerator_cc(E, F[0], P, G[0], ns, dtv.PAPR_OFF, dtv.VERSION_111, dtv.PREAMBLE_T2_SISO, dtv.MISO_TX1, dtv.EQUALIZATION_OFF, dtv.BANDWIDTH_8_0_MHZ, F[1])
pa = dtv.dvbt2_paprtr_cc(E, F[0], P, G[0], ns, dtv.PAPR_OFF, dtv.VERSION_111, 3.0, 10, F[1])
cp = digital.ofdm_cyclic_prefixer(F[1], F[1] + glen, 0, '')
p1 = dtv.dvbt2_p1insertion_cc(E, F[0], G[0], ns, dtv.PREAMBLE_T2_SISO, dtv.SHOWLEVELS_OFF, 3.3)
gain = blocks.multiply_const_cc(0.2)
sink = blocks.file_sink(gr.sizeof_gr_complex, out, False)
tb.connect(src, bb, sc, bch, ldpc, il, md, ci, fm, fi, pg, cp, p1, gain, sink)
tb.run()
