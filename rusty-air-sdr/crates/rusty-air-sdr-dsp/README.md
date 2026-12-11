# rusty-air-sdr-dsp

DSP blocks of RustyAirSDR: spectrum, FIR design and filters,
decimator, arbitrary-ratio resampler, NCO / mixer, FM / AM / SSB
demodulators, de-emphasis, DC blocker, AGC, squelch, PLL, Goertzel,
Gardner clock recovery and RBJ biquads.

Rules every block follows:

- Streaming: state (filter history, oscillator phase, resampler phase) is kept
  across blocks; splitting the input differently gives the same output.
- `process(&mut self, input, out: &mut Vec<_>)` clears `out` and fills it.
  Reuse the `Vec`: no allocation per sample.
- No panics on any input (empty slices, NaN, infinity, huge values); a
  non-finite value resets the state it would poison. No `unsafe`.
- Frequencies passed to the design functions in `fir` are normalised
  (cycles per sample, 0 ..= 0.5); everything else takes Hz.

Quick start:

```rust
use rusty_air_sdr_dsp::{Complex32, Resampler, Mixer, FmDemod, Spectrum};

let mut mix = Mixer::new(2.4e6, -150e3);          // bring +150 kHz to DC
let mut rs: Resampler = Resampler::new(2.4e6, 240e3);
let mut fm = FmDemod::new(240e3, 75e3);
let mut spec = Spectrum::new(4096, 2.4e6, 25.0);
let (mut ch, mut audio) = (Vec::new(), Vec::new());
let mut iq = vec![Complex32::new(0.0, 0.0); 65536];
spec.push(&iq);
mix.process_in_place(&mut iq);
rs.process(&iq, &mut ch);
fm.process(&ch, &mut audio);
if let Some(db) = spec.take() { /* draw */ let _ = db; }
```

Tests: `cargo test -p rusty-air-sdr-dsp`.

Licence: GPL-3.0-or-later. Based on OnAir by Kristijonas Adomaitis - https://on-air.dev
