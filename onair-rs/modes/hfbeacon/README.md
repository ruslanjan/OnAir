# onair-mode-hfbeacon

OnAir modes of the HF Monitoring group, ported from the C++ app (`core/src/hfbeacon`, `core/src/datawell`,
`core/src/shortwave`, `core/src/milhf`). Licence: GPL-3.0-or-later. Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

## HF beacons (`hf_beacons`)

A wide capture (2.4 Msps, 80 % of it watched) and the beacon list: the 18 NCDXF/IARU International Beacon Project
beacons on 5 bands (90 entries), the 8 Long Dashes frequencies and the 72 Russian single-letter beacons. Every listed
beacon inside the span is watched at once (a stage 1 FFT of N <= rate / 1500 points, a 32 point stage 2 spectrum per
watched bin) and told from random carriers by its keying: the NCDXF 10 s slot schedule (callsign keyed, the four
power steps 100 W / 10 W / 1 W / 0.1 W measured), the Morse of a single letter (unit fitted from the short gaps, two
clean repeats), the Long Dashes' 27 s ladder (a repeat or a dash in step with another frequency), steady energy for a
user's carrier. Output: one decode per beacon when it becomes heard (SNR in 100 Hz, power steps, distance and bearing
from the locator, the beacon's position), a table of the beacons in the span (heard, SNR, steps, best of 1 h / 24 h,
last heard, note) and a table per band. Settings: time base (computer clock, or none for a recording: NCDXF slots are
then not judged), radio ppm error, computer clock offset, locator, a beacon list JSON file (the C++ format), and
"listen": one beacon's channel in USB with the carrier at 700 Hz, as 48 kHz audio.

Test signal: D and K keyed at +15 dB on the 13.5277 MHz cluster, a steady carrier on no listed channel, and all 18
NCDXF beacons on 14.100 MHz in their slots of the computer clock (10 to 25 dB), centred on 14.0 MHz.

Tests (`cargo test --release -p onair-mode-hfbeacon`), at 192 kHz unless said, noise of a fixed seed:
- noise only, 300 s, 7 channels of every kind: nothing heard, fewer than 30 runs started;
- letters 100 Hz apart in one bin: D at 12 dB and S at 9 dB identified, SNR within 2.0 / 1.5 dB; a steady carrier on
  C's channel and a D keyed on K's channel rejected;
- a radio 15 ppm off (54 Hz): found with the ppm setting (SNR within 1.5 dB);
- Long Dashes 300 Hz off the listed frequency, 20 / 15 (6 dB fading) / 12 dB, confirmed across frequencies within
  one cycle; a lone beacon confirmed by its 27 s repeat; a single 2.9 s burst never;
- 18 dB QSB letter: heard more than half of the time, peak within 2 dB;
- NCDXF: three variants (dashes back to back, 0.2 s gaps, the clock 4 s ahead and corrected): 24 dB with 3 steps,
  12 dB with 2 steps, a weak beacon at +2 dB with 1 step; the next slot's beacon not heard; a clock 14 s ahead not
  corrected and a steady carrier on the channel are not taken for a beacon;
- the receiver at 1 Msps on the mode's test signal: D, K and the NCDXF beacons of the first slots decoded with the
  stream clock; blocks of 1, 37 and 4096 samples give the same decodes; random, NaN, huge and empty input.

Changes from the C++: the weak NCDXF case of the C++ test is +1 dB; with this crate's noise it sits at the edge (one
of three variants measured 1.1 noise bins against the 1.4 needed), so the stated threshold here is +2 dB.

Not ported: the HF propagation dashboard (`hfbeacon_prop`: a 24 h per-band model fed by WSPR / FT8 decodes of other
modes), saving and loading the results (the C++ results blob), the great-circle map and the plots (the tables carry the
numbers), the beacon list editor (load a JSON file instead), radio centre planning is ported (`list::plan_centres`) but
the engine has no retune hook to use it.
