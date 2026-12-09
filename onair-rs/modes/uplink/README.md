<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->
# onair-mode-uplink

Ports of C++ `core/src/uplink` (Mode S uplink) and `core/src/codar` (CODAR / HF ocean radar).

## Modes

### `mode_s_uplink` — Mode S uplink

The 1030 MHz interrogations of ground radars and ACAS aircraft, at 10 Msps (8 Msps or more needed for the
4 Mchip/s DPSK of P6). Pulses are cut from the envelope (3.5 sigma over a Rayleigh noise floor, hysteresis across
the phase-reversal dips, half-amplitude edges) and grouped from each P1: Mode A / Mode C (P3 at 8 / 21 us), the
P2 sidelobe suppression level (main beam or suppressed sidelobe), intermode all-calls (P4 0.8 / 1.6 us), Mode S
(P1, P2 at the same level, P6). The P6 sync reversal is found to 0.02 us, chips are compared in phase with the one
before (DPSK) with the carrier offset removed by squared chip products and the chip instants fine-tuned to the
clearest decisions; a P5 over the sync reversal (sidelobe) is counted, not decoded. Formats UF0, 4, 5, 11, 16
(with the ACAS RA coordination of UDS 30), 20, 21, 24; the address is AP XOR the CRC (ICAO Annex 10 Vol. IV);
UF11 must give the all-ones address. Interrogator codes II / SI from UF11 IC/CL and the IIS / SIS of SD.

Outputs: one decode per Mode S interrogation (format, address, interrogator, Comm-B register asked for, RA fields,
hex, level, carrier offset); tables `interrogators` (per II / SI, the Mode A/C and the intermode interrogations:
counts by kind, rate, antenna rotation period from the main-beam bursts, level), `aircraft` (address, formats,
registers asked, interrogators, confirmed when addressed more than once), `tcas`, `counts`; text `log`.

The test signal is the C++ scene: radar II 3 (4.8 s rotation, all-calls, intermode, roll-calls UF4/5/20/21 asking
BDS 2,0 / 4,0 / 5,0 / 6,0, two sidelobe roll-calls 18 dB down), radar SI 17 (10 s, DI 3, 15 kHz off), a Mode A/C
SSR (6 s, sidelobe interrogations with P2 6 dB above P1, 16 dB down), an ACAS aircraft (UF0 every second, UF16
RA coordination every 5 s, 8 dB down, -40 kHz). SNR = main-beam amplitude over the complex noise rms.

Tests (release, ~16 s in all):
* 24 dB, 3 s: every Mode S message of the main beams (16, the weakest 16 dB over the noise) decoded bit for bit
  at its time, no wrong one; the 15 main-beam Mode A/C and both intermode all-calls; II 3 and SI 17 found.
* 20 dB with +120 kHz carrier offset and a 100 ppm clock error: >= 85 % (14 / 16; the weakest are 11.5 dB over
  the noise), at most one wrong message, the mean carrier offset measured.
* 22 dB, 15 s: rotation periods 4.8 s (II 3), 10 s (SI 17), 6 s (Mode A/C) within 0.05 s; aircraft registers;
  the RA coordination 4CA2B1 -> 3C6586 in the TCAS list.
* Blocks of 1, 37 and 4096 samples give the same decodes; noise only gives nothing; NaN / huge / random input.
* A P5 sidelobe interrogation is counted and not decoded; UF24 decodes.
* Single roll-calls (ignored test `snr_sweep`, 30 kHz offset): 16 dB 97.5 %, 14 dB 95 %, 12 dB 85 %, 10 dB 64 %,
  8 dB 5 % decoded; at most 1 wrong in 200 down to 8 dB.

Changes from the C++ (bugs and improvements):
* The P6 length (56 / 112 bits) is read from the envelope energy over the second half, not from joining pulse
  pieces: a run of phase reversals that broke P6 for more than 0.6 us made a 112-bit message read as 56 bits.
* A message with a chip decided on almost nothing (below 12 % of the median decision) is counted as not decoded:
  the address / parity formats carry no check, so this keeps wrong addresses out.
* Processing is in fixed 6 ms chunks, so the block size of the input never changes the result.
* The aircraft table is bounded (2000, oldest dropped).

## Not ported

* Mode S uplink: the results file (save / load of the tables), the UI's interrogator group view (Mode S / Mode A/C /
  both) beyond the table's Type column, the clear-results button (tables are kept until the receiver is rebuilt).
