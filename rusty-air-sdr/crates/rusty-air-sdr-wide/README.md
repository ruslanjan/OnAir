# rusty-air-sdr-wide

Wideband: more receivers from one source, whole-span decoding, signal identification and DSP extras.

Platform package `wide` (number 10): see [docs/PLATFORM_PLAN.md](../../docs/PLATFORM_PLAN.md). The panels are in
`crates/rusty-air-sdr-app/src/panels/wide.rs` ("Wide receivers", "Signal identifier", "Wide search").

## What it does

```text
engine thread                worker thread ("rusty-air-sdr-wide")
-------------                ----------------------------------------------------------------
WideTap (IQ | STATE)  --->   bounded queue (blocks and samples; a full queue drops and counts)
                             -> Auto (optional): CarrierFinder -> sigid::identify -> channels
                             -> Bank: polyphase filter bank (pfb) -> per channel: mixer and
                                resampler -> a receiver of rusty_air_sdr_modes::registry
                             -> decodes, tagged with the channel -> DecodeInjector (engine)
```

* `worker`: `WideTap` copies source IQ into a bounded queue (buffers come from a pool). The tap copies nothing while the bank has no
  channel and the automatic search is off. `Wide` is the handle: add, remove and change channels, set the output and the station,
  read the status. The engine thread never waits.
* `bank`: N channels, each with a receiver of any registry mode. Narrow channels read a bin of the polyphase bank; wide channels use a
  direct path. A receiver that panics removes only its own channel (with a note). Retune requests of a receiver move only its channel.
* `pfb`: uniform polyphase analysis filter bank (two times oversampled, 70 dB prototype).
* `channel`: the path of one channel (bin or direct, then mixer and resampler).
* `auto`: whole-span decoding found automatically. New carriers on a raster get a mode from the known-channel list, from the
  identifier, from the modulation (AM / NFM) or from the air band; then a channel. A removed carrier removes its channel.
* `carrierfind`: carrier finder on a channel raster (noise floor per cell, hysteresis, debounce, hold, merge of split signals, drift
  tracking, line rejection, cap).
* `widespan`: the span decimator of whole-span decoding (span cap 250 kHz by default).
* `sigid`: signal identification (modulation, symbol rate, widths, bursts, OFDM) and the table of known signals (`sigid::known`).
  pi/4-DQPSK (TETRA) is told from QPSK by the two lines of x^4 one symbol rate apart. `sigid::verify` then runs the decoders of
  the best candidates on the capture: a decoder that reads frames from it, and none from the capture played backwards (meters
  and tone decoders report on anything), puts its mode first. Every headline gives the confidence of what it names.
* `capture`: the identifier's tap: copies IQ only when armed, then identifies on its own thread.
* `quality`: one reception quality figure from SNR margin and FEC block results.
* `transponders`: DVB-S / S2 transponders in the averaged spectrum of a wide capture.
* `notch`: manual IQ notch filters (RF-fixed or tuning-fixed), with the C++ stored text format.

## C++ code that it replaces

| C++ | Rust |
|---|---|
| `core/src/engine/engine_secondary.cpp`, `vfo.cpp`, `wide_modes.cpp`, `multitv.cpp`, `engine_multitv.cpp` | `bank`, `worker` (each is a channel with a registry receiver) |
| `core/src/engine/channelizer.cpp` | `pfb`, `channel` |
| `core/src/engine/wide_session.cpp` (narrowband part) | `auto` |
| `core/src/engine/widespan.cpp` | `widespan` |
| `core/src/engine/sig_ident.cpp`, `sig_known.cpp`, `sig_known_gen.cpp` | `sigid`, `sigid::known`, `capture` |
| `core/src/engine/quality.cpp` | `quality` |
| `core/src/engine/transponders.cpp` | `transponders` |
| `core/src/dsp/carrierfind.cpp` | `carrierfind` (its `Channelizer` is `channel::ChannelPath`) |
| `core/src/dsp/notch_bank.cpp` | `notch` |

## Tests

`cargo test -p rusty-air-sdr-wide` (no hardware, no network):

* Three test signals (POCSAG, APRS, AIS) at three offsets of one 1.2 Msps span give the decodes of all three, through the polyphase
  bank, with any block size, and through the tap and the worker thread.
* A full queue drops blocks and counts them (block and sample limits).
* A receiver that panics removes only its channel; an unknown mode is refused.
* In a real engine: the POCSAG test signal, a wide channel on it, the decodes come back through the engine's decode stream.
* Polyphase bank against a mixer + FIR + decimator; channel paths.
* Identifier: POCSAG and AIS test signals, a carrier, noise, OFDM symbol length, regions of a span, bad input (NaN, infinity, empty).
  TETRA at an offset in a 2 MHz span in noise (the strongest signal, its channel, a region far wider than it), the proof by
  the decoder (TETRA, DMR, P25, NXDN, POCSAG). `survey_all_modes` (ignored, minutes) runs every mode's test signal through the
  identifier and prints where its own mode lands.
* Automatic search: known channels (POCSAG and APRS get channels and decode), identification of a POCSAG carrier without a list, the
  search in the worker through the tap.
* Carrier finder: carriers on and off the raster, debounce, hold, cap, shift after a retune, line rejection, NaN input.
* Span decimator: rates, cap, pass band and stop band. Notches: null, loss near the notch, text round trip.
* Quality, transponders: known answers.

## Not ported

* The TV part of `wide_session.cpp` (span scanner of 7 / 8 MHz slots, `detectTv`, `MultiTv` per standard): a TV channel can be added by
  hand as a channel of the bank; the automatic search does not look for TV channels.
* The span decoders of `wide_session.cpp` (TETRA, Inmarsat: one receiver for all carriers of a system).
* The CPU budget guard of `wide_session.cpp` (cost per entry, drop and restore). The cap on carriers replaces it.
* The audio of the Multi-VFO bank (mix, solo, voice focus): the bank channels have no audio output.
* `wide_placed.cpp` (placed signals): the bank channels already keep absolute frequencies over a retune and are saved by the panel.
* `dsp/spur_notch.cpp`, `dsp/zoom_spectrum.cpp`, `dsp/clock_correct.cpp`, `dsp/exact_resampler.cpp`, `dsp/bandwidth.cpp`. The
  GPU code (`gpu_*`) is dropped. `dsp/direction.cpp` and `dsp/diversity.cpp` belong to the `tools` and `sdr` packages.
* The notch bank is a library only: the engine has no hook that changes IQ before the spectrum and the receivers (see the report).
* The identifier: the C++ sync search for formats other than POCSAG and AIS, and its per-standard deep checks.

## Licence

GPL-3.0-or-later. No new dependencies outside the workspace.
