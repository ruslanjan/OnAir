# rusty-air-sdr-mode-globalstar

Port of the C++ Globalstar activity monitor (`core/src/globalstar`).

## `globalstar` (Mobile & Data Satellites)

The L-band 1610 - 1626.5 MHz band is the Globalstar terminal **uplink** (mobile to satellite): 13 CDMA channels of
1.23 MHz. The signal is spread and encrypted, so, as in the C++ app, nothing of its content is decoded: this is an
activity monitor. Windowed FFT frames of the whole sampled band (10 Msps: 6 channels in view) are averaged into 10 ms
slots; each channel in view gets its power, a noise floor (0.2 s warm-up, floor of a busy channel capped over its
neighbours'), an on / off decision with hysteresis (0.8 / 0.4 dB, 3 / 10 slots), occupancy over the last minute and,
while on, its Doppler shift from the spectral centroid.

Output:
* one `Decode` per finished stretch of activity (channel, start, duration, peak SNR, Doppler at start and end),
* table `globalstar.channels` (state, power, floor, SNR, occupancy, Doppler, event count of all 13 channels), every 0.25 s,
* image `globalstar.doppler`: the Doppler track of the last 60 s, a colour per channel,
* status: lock = a channel active, the summary line of the C++ app, SNR of the strongest active channel.
* setting `local_floor_cap` (C++ `setLocalFloorCap`).

The dial is `center + offset` from `set_tuning` when it lies in 1.55 - 1.70 GHz, otherwise the band centre 1618.25 MHz.

Generator (`synth::GlobalstarGen`, port of `globalstar_gen.cpp`): a loop of band-limited noise (flat +-0.5 MHz, raised
cosine to +-0.615 MHz) per channel; scenarios pass (Doppler sweep +30 -> -30 kHz over 40 s on the channel nearest the
centre, 300 ms bursts every 800 ms on its neighbour), steady (constant Doppler) and silence; SNR in the channel bandwidth.

## Tests (`cargo test --release -p rusty-air-sdr-mode-globalstar`, ~5 s)

At 6 Msps, as the C++ test:
* steady channel, SNR 8 / 15 / 25 dB x Doppler -30, -9, 0, +14, +30 kHz: active, Doppler within 3.5 kHz, SNR within 3 dB, no other channel active;
* receiver clock off by +-100 ppm (Doppler 10 kHz, SNR 15 dB): within 4 kHz;
* white noise and the silent scenario: nothing active, no event, no track, no decode;
* a pass at 10x speed, SNR 14 dB: Doppler track rms error < 2.5 kHz, worst < 5 kHz;
* bursts at SNR 14 dB over 7 s: 6 - 9 events of 0.3 +- 0.08 s, one decode each;
* blocks of 1, 37 and 4096 samples give the same decodes; NaN / huge / random input and bad rates do not panic;
* at the mode rate (10 Msps) the default test signal is seen.

## Not ported

* The pass overlay from the pass planner's TLEs (the planner is not in this crate).
* Saving / loading the event log (`saveResults` / `loadResults`) and the wall-clock time of each event (the decode's
  own time is the wall clock).
* The C++ duty-cycle option (it was already fixed at 1, every frame transformed).
