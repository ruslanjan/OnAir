# onair-mode-ssdv

SSDV pictures, e-Czas (the Polish 225 kHz time signal) and NOAA Weather Radio SAME: ports of C++ `core/src/ssdv`,
`core/src/eczas` and `core/src/same`. `fm.rs` is the shared FM front end (port of C++ `pktdemod::FmFront` for input
already at 96 kHz: channel filter, discriminator, noise floor, carrier, SNR, AFC).

## `noaa_weather_radio_same` (Weather & Sondes)

Input 96 kHz, narrow FM (a 4.5 kHz channel of its own), audio at 48 kHz. AFSK 520.83 baud (mark 2083.3 Hz, space
1562.5 Hz): two tone correlators over one bit and a clock loop; two aligned 0xAB preamble bytes start a burst; the
three repeats of a header are voted bit by bit; parsing, the event / originator / state tables, partial-county
words, issue and purge times come from `rust/onair_same`. The 1050 Hz attention tone is found with a Goertzel filter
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
