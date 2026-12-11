# rusty-air-sdr-mode-ssdv

SSDV pictures, e-Czas (the Polish 225 kHz time signal) and NOAA Weather Radio SAME: ports of C++ `core/src/ssdv`,
`core/src/eczas` and `core/src/same`. `fm.rs` is the shared FM front end (port of C++ `pktdemod::FmFront` for input
already at 96 kHz: channel filter, discriminator, noise floor, carrier, SNR, AFC).

## `ssdv_pictures` (Weather & Sondes)

Input 96 kHz FM (a 12 kHz wide channel and a 3.5 kHz narrow one, AFC +-12 kHz). Every speed and both polarities run
at the same time: plain 2-FSK at 1200, 2400, 4800, 9600 and 19200 baud (sync word 0x55 0x66 / 0x67, MSB first, one
bit error allowed) and RTTY-framed bytes at 300, 600 and 1200 baud; 2400 baud and below use the narrow channel. Each
256-byte packet is checked with its CRC-32, else Reed-Solomon (up to 16 bytes) and the CRC again. The packet codec
(`ssdv/codec.rs`) is a translation of fsphil/ssdv by Philip Heron (GPL-3.0-or-later), the Reed-Solomon code
(`ssdv/rs8.rs`) of Phil Karn's (LGPL), both through the C++ port; JPEG decoding uses the `jpeg-decoder` crate, and
blocks lost packets left flat are filled from the rows above and below.

Output: an RGBA picture per call sign and image id (`ssdv.<call>.<id>`, partial until complete), rebuilt every
0.25 s while packets arrive; one `Decode` per picture when it is complete, or when it stops coming for 20 s (and at
`flush`); table `ssdv.packets`; settings `baud` (auto or one speed) and `save_dir` (write the JPEG there). Bounds: 20
pictures of at most 8192 packets, 200 lines of packet log.

Tests (`ssdv/tests.rs`, generator = port of `ssdv_gen.cpp`, Eb/N0):
* codec: round trip of the 96x64 test picture, 1 - 16 damaged bytes repaired, 40 refused, packets out of order /
  duplicated / late, no-FEC packets; 3000 random packets: none passes; gap fill lowers the error by 30 %;
* every speed clean (FSK 1200 - 19200, RTTY 300 - 1200) gives the exact JPEG and the right speed;
* 9600 baud: +-3 kHz, swapped tones, +-1000 ppm, 200 Hz/s drift, 16 dB, and +2 kHz + 500 ppm + drift + 17 dB +
  swapped: complete;
* weak, 700 Hz off: 1200 baud at 18 dB, 2400 and 9600 baud at 16 dB complete;
* a fixed speed decodes, the wrong fixed speed gives nothing; Reed-Solomon repairs 6 damaged bytes in every packet;
* noise alone and a stream with no sync word give nothing; NaN / random input; blocks of 1, 37 and 4096 samples give
  the same decodes; saving.

Not ported (SSDV): Wenet (115200 baud LDPC pictures and telemetry, `wenet_*.cpp`); WAV / audio input
(`ssdv_audio.cpp`); the C++ codec's "input ended" fallback that built a last packet from leftover data (the C++
driver never used it).

## `noaa_weather_radio_same` (Weather & Sondes)

Input 96 kHz, narrow FM (a 4.5 kHz channel of its own), audio at 48 kHz. AFSK 520.83 baud (mark 2083.3 Hz, space
1562.5 Hz): two tone correlators over one bit and a clock loop; two aligned 0xAB preamble bytes start a burst; the
three repeats of a header are voted bit by bit; parsing, the event / originator / state tables, partial-county
words, issue and purge times come from `rust/rusty_air_sdr_same`. The 1050 Hz attention tone is found with a Goertzel filter
and joined to the alert it follows.

Output: one `Decode` per header (event in words, originator, locations, valid for, issue time, sender, repeats that
agreed, bits fixed; `at` = the centre of the first state named), per end of message, and per attention tone; table
`same.alerts`; setting `country` (US / Canada location codes).

Tests (`same_tests.rs`, generator = port of `same_gen.cpp`, SNR in 25 kHz):
* two alerts with tone and end of message: clean, +4 kHz at 25 dB, -3 kHz at 14 dB, +500 Hz at 10 dB: all four messages exact, the tone 2 s;
* 3 dB at 0, +3 and -5 kHz: both alerts exact;
* transmitter clock 200 ppm off at 20 dB;
* a corrupted repeat (6 and 3 bit errors) repaired by the vote; a missing repeat; two repeats with one damaged;
* 31 locations with every partial-county digit; Canadian province names;
* noise alone and the tone alone: no message; blocks of 1, 37 and 4096 samples give the same decodes; NaN / random input.

Fixed on the way: the C++ AFC mixed out the carrier error per input block, so the result depended on the block size
(with 0.7 s blocks at 96 kHz, +-4 kHz signals lost their headers); here it acts sample by sample.

Not ported (SAME): the user's county name table (CSV loader; county names are never built in, so locations read
"county FIPS 201, Texas"), "listen" audio, saving / loading the alert history.

## `e_czas_225_khz_poland` (Weather & Sondes)

Input 8 kHz IQ centred on the 225 kHz carrier. Frame layout, check byte (CRC-8 0x07) and the "\nGUM+" scrambler follow
GUM's frame description v1.0; the sync search and bit slicer are ported from main.c of sp5wwp/e-Czas (GPL-3.0, see
THIRD_PARTY.md) through the C++ `eczas_rx.cpp`; the streaming front end from `eczas_live.cpp`: a coarse frequency
search (+-250 Hz) and a slow frequency loop, a 45 Hz 4th order channel filter, and two detectors with their own
slicer at 500 Hz, the phase change over a bit and a coherent one (a time packet either finds counts once). A packet
that disagrees with the established time is held back until a second one confirms it (the check byte is only 8 bits).

Output: one `Decode` per time packet (UTC, Polish local time, the offset, leap second and time zone change flags,
transmitter state, confirmed, the computer clock offset after the propagation delay from Solec Kujawski); table
`eczas.frames` (every frame behind a sync word: time, bad check, another slot's packet, disagreeing); status with the
running received time. Settings: `clock` (compare with the computer clock as samples arrive), receiver `lat` / `lon`.

Tests (`eczas_tests.rs`, generator = port of `eczas_gen.cpp`, carrier to noise in 100 Hz):
* the frame codec round trip, all 48 single bit errors of the protected part caught, the calendar and Poland's summer time;
* clean, 0.63 ms path delay: >= 4 packets a minute, frame timing bias < 12 ms, max < 25 ms, clock offset < 25 ms;
* carrier offsets -150 .. +140 Hz at 30 dB: decoded, tracked within 3 Hz;
* 22 dB: >= 7 of the 10 time packets in 2 minutes (the C++ test asks 8; it varies 7 - 9 with the noise seed), 17 dB:
  no wrong stamp, SNR measured within 3 dB; amplitude 0.03; 60 % fading; a radio clock +-100 ppm off;
* every flag and time zone value; noise alone and a bare carrier give nothing; 5 dB gives no wrong stamp;
* blocks of 1, 37 and 4096 samples give the same decodes; NaN / random input.

Not ported (e-Czas): the audio-input path (a BFO recording of the station as real samples, `eczas_preproc.cpp` and its
taps) and the WAV tools; the phase plot and symbol trace pictures of the C++ screen.
