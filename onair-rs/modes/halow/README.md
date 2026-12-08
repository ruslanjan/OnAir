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

## Wi-Fi HaLow (802.11ah) — `wi_fi_halow_802_11ah`

Port of `core/src/halow` (all of it: PHY tables, coding, SIG fields, PPDU builder, demodulator, receive chain, MAC and elements,
regional channel plans, test signal). Input 4 Msps (the receiver also runs at any rate it is built with: 8 MHz channels from 8 Msps,
16 MHz from 16 Msps, used by the tests). Receive chains on the 4 / 8 / 16 Msps tone grids: STF delay-and-correlate detector, LTF
timing / residual offset / channel, SIG fields of S1G_1M, S1G_SHORT and S1G_LONG (QBPSK detection), data field at MCS 0 - 10 with
BCC (Viterbi, depuncturing, two encoders at 16 MHz), FCS; plus the sub-channel scan (1 MHz chains at +-0.5 MHz, 2 MHz chains at
+-0.5 MHz at 4 Msps; further out at higher rates). Output: one decode per frame (beacon, probe response, data, management names,
or a "PPDU ... SIG field read" line for several streams / STBC / LDPC / A-MPDU / NDP), a network table (SSID, compressed SSID
resolved from a probe response, BSSID and vendor, channel from the S1G Operation element, widths, MCS, security as announced,
country, vendor elements) and the receiver counters. Settings: width (Auto or one), sub-channel scan.

Tests: the C++ test schedule (1 MHz WPA3, 2 MHz WPA2, 4 MHz open, compressed-SSID network at MCS 10 + its probe response, a data
frame, a two-stream PPDU) decodes completely at 10 dB SNR (in 1 MHz) with +2.5 kHz carrier and 20 ppm clock offset; every valid
MCS (0 - 10) x short / long GI at 1, 2 and 4 MHz at 34 dB with -1.5 kHz / -10 ppm; the 8 MHz S1G_LONG beacon at 10 Msps with a
2 us -10 dB echo at 20 dB; the 16 MHz beacon at 20 Msps with 15 ppm; blocks of 1, 37 and 4096 samples agree; noise, NaN, tones and
odd rates do not panic.

Changes against the C++: the receiver collects its input in fixed 4096-sample blocks and a candidate waits for its whole search
window, so the decodes do not depend on how the input is cut (the C++ results did); the detector's sliding sums are re-summed
exactly every 2^20 samples (the C++ let them drift); a frame seen by a main chain and a sub-channel chain is reported once; the
test schedule's 8 MHz beacon really uses the S1G_LONG preamble as its comment said (the C++ sent S1G_SHORT). The OUI vendor table
is the C++ one (`wifi_oui.cpp`).

## Radio-control and mesh links — `reticulum_rnode`, `mavlink_sik_radio`, `frsky_rc_d8_d16`, `flysky_rc_afhds_2a`, `futaba_rc_s_fhss`, `spektrum_rc_dsm2_dsmx`

Port of `core/src/rclink` (`rc_rx.cpp`, `rc_proto.cpp`, `rc_fsk.cpp`, `rc_dsm.cpp`, `rc_mav_table.inc`) and the generators of
`tests/rclink`. One receiver, one protocol per mode (the C++ protocol mask). Reticulum: one channel filter per bandwidth (62.5 /
125 / 250 kHz, or the one set) and a LoRa demodulator per SF 7 - 11 (mesh crate), RNode split-packet reassembly, packet header,
announces with the Ed25519 signature checked (public key in the packet). FSK links: an FFT burst finder over the whole capture, a
discriminator, sync search and slicer per air rate: SiK (every air speed, plain and Golay, net id, MAVLink v1 / v2 frames with
CRC_EXTRA, message names, GPS position, battery, altitude), FrSky D8 / D16, FlySky AFHDS / 2A, Futaba S-FHSS (hop channel, hop
code). Spektrum: DSSS 1 Mchip/s, all 40 code sets searched, 8DR symbols despread, DSM2 / DSMX from the hop channel when the
frequency is known. Output: one decode per frame (position on the map), a links table. Settings: Reticulum bandwidth and SF, SiK
air speed.

Tests (SNR per sample over the capture: 2.4 Msps for SiK, 1 Msps for Reticulum, 8 Msps for the rest): SiK 3 packets on 3 hop
channels at 10 dB, -30 kHz, 20 ppm; FrSky D8 + D16 at 7 dB, +25 kHz, -30 ppm; FlySky AFHDS + 2A at 4 dB, -40 kHz, 30 ppm; S-FHSS at
1 dB, +-300 kHz, 50 ppm; DSMX x 2 + DSM2 at 7 dB, at -2 MHz and +1.5 MHz with 100 ppm; Reticulum SF8 / 125 kHz announce at -4 dB
(+9 dB in 125 kHz), 900 Hz, all SF / bandwidths searched; each exact count, no false frames; noise alone gives nothing; blocks 1 /
37 / 4096 agree; NaN / huge / empty input.

Changes against the C++: `sliceBytes` turns the bits of an inverted sync hit back (the C++ left them inverted); the input is
collected in fixed blocks. The receiver has no `flush()` (the trait has none): a burst still open when the input stops is decoded
once more input arrives.
