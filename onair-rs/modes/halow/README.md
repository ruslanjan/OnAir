<!-- SPDX-License-Identifier: GPL-3.0-or-later -->
<!-- Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors -->

# onair-mode-halow

Modes of the C++ folders `core/src/lorawan`, `core/src/halow`, `core/src/rclink` and `core/src/xlink`. Receive only.

## LoRaWAN (all channels) — `lorawan_all_channels`

Port of `lorawan_rx.cpp`, `lora_bank.cpp`, `lorawan_plan.cpp`, `lorawan_fsk.cpp`, `lorawan_gen.cpp`. A 4 Msps capture is split into
every channel of the chosen regional plan (EU868, US915, AU915, AS923-1..4, EU433, sub-band choice) that fits; every channel runs
one LoRa demodulator (from the mesh crate) per allowed spreading factor, uplinks on normal IQ and gateway downlinks on inverted IQ,
plus the 50 kbit/s GFSK channel (DR7, 868.8 MHz in EU868: preamble, sync 0xC194C1, length, PN9 whitening, CRC-16). Each frame is
parsed down to the MAC layer: message type, DevAddr / NetID type, FCnt, FPort, flags, FOpts MAC commands, join request / accept,
MIC shown (not checked). Tables: the plan's channels (frames, CRC errors per channel) and the devices heard (FCnt gaps).

Tests: the EU868 scene (nine LoRa frames on six channels, SF7 - SF12, 125 and 250 kHz, two gateway downlinks) decodes exactly
once each at -5 dB SNR (in 125 kHz) with a 3 kHz carrier offset and 10 ppm clock offset; the three FSK frames at 12 dB with -5 kHz
and -20 ppm; block sizes 1, 37 and 4096 give the same decodes; NaN / huge / empty input.

Fixed on the way: a strong frame leaking into a neighbouring channel's filter was reported twice (now the strongest copy wins).
