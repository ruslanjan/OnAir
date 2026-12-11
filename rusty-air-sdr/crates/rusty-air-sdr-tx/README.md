# rusty-air-sdr-tx

Transmit: TX sessions, payloads, DTMF, voice, IQ file and network sinks, measurements, safety checks.

Platform package `tx` (number 9): see [docs/PLATFORM_PLAN.md](../../docs/PLATFORM_PLAN.md), section 5. The panel is
`crates/rusty-air-sdr-app/src/panels/tx.rs` (window "Transmit").

## Safety first

Transmitting on a radio needs a licence. The rules are in `src/safety.rs` and the session obeys them:

* The default output is a **dummy load** (the samples go nowhere, paced at the sample rate). An **IQ file** and the
  **network** are also outputs without RF. No mode transmits by default.
* **Radio output is off by default.** The panel never saves it as on: after a restart it is off again.
* A radio transmission needs a **licence class**, a valid **call sign**, a signal wholly **inside one band** of that
  class, a **power** at or below the band limit, a **duration** at or below the **time limit**, and room in the
  **duty-cycle** window. If one check fails, `start_checked` refuses and writes the reason in the audit log.
* The station **identifies** itself in CW at most every `id_interval_s` and at the end. A radio transmission cannot
  turn this off.
* The session **ends at the time limit**. The total length (with the last identification) never goes past it.
* **Stop always works**: `TxSession::stop`, `StopHandle::stop` and `stop_all` stop the sender thread before it writes the
  next part of a block, also while a full sink accepts no samples. Nothing starts again by itself.
* An **audit log** records each start, refusal and end (time, path, mode, frequency, length, call sign).

The rules are stricter than in the C++ app, where most of them were warnings only.

## Parts

| File | What it does | C++ source |
|---|---|---|
| `safety.rs` | Licence classes and band / power limits, call sign check, plan check, duty cycle, audit log | `ham/ham_safety.cpp`, the gate in `ham/ham.cpp`, `tx/tx_control.cpp` |
| `session.rs` | `TxSession`: sender thread, output stage (fades, trim, soft limiter), CW ID, time limit, stop, stats, tap | `tx/tx.cpp` (`TxSession`) |
| `payload.rs` | `Payload` trait, `ModePayload` (a mode's `ModeDef::generator`), carrier, silence, `Placed` (resample and offset), CW ID | `tx/tx_payload.cpp`, `tx/tx.cpp` |
| `voice.rs` | Voice TX from a WAV file or a tone: NFM, AM, USB, LSB; WAV read and write | `tx/tx_voice.cpp` |
| `dtmf.rs` | DTMF keys (ITU-T Q.23), key queue, sequencer | `tx/tx_dtmf.cpp` |
| `sink.rs` | `DummyLoad`, `IqFileSink` (cu8, cs8, cs16, cf32, SigMF, WAV IQ), `NetSink` (UDP or TCP IQ-stream packets) | `tx/tx_iqfile.cpp`, `tx/tx_netsink.cpp`, `tx/tx_iqstream.cpp` |
| `measure.rs` | Welch PSD, occupied bandwidth, PAPR, ACPR, spectral mask, soft limiter, level, loopback impairments | `tx/tx_measure.cpp`, level helpers of `tx/tx.cpp` |

All sinks are an `rusty_air_sdr_core::Sink`. A radio comes from `rusty_air_sdr_sdr::open_sink`.

## Tests

`cargo test -p rusty-air-sdr-tx`. Nothing needs hardware or the internet; the network tests use loopback only.

* Safety: dummy load and file need nothing; radio output off by default; unlicensed, out-of-band, too much power,
  too long and over the duty cycle are refused; call signs; audit log lines.
* Session: fades on a finite payload; stop always works (also on a paced endless payload); CW ID at the interval and
  at the end inside the time limit; the checked start refuses and logs.
* Payloads: Morse timing, CW ID length and level, `Placed` resampling and shift.
* Voice and DTMF: WAV round trip and bad input, NFM deviation, SSB sideband, DTMF tones, queue bounds.
* Sinks: each file format reads back through `rusty_air_sdr_source::IqFileSource`; bad settings; packet header; UDP and TCP
  loopback; the dummy load paces.
* Measurements: PSD power and centroid, noise bandwidth, PAPR, ACPR and mask with known signals, soft limiter.
* Round trip (`tests/roundtrip.rs`): the generators of POCSAG, APRS, AIS, ACARS, ADS-B, RTTY and PSK31 go through a
  session into a SigMF file at another rate and offset; the file is read back and decoded by the matching receiver
  and the decodes match the direct decodes. DTMF keys sent as NFM decode in the `tones` receiver. A WAV file sent as
  NFM gives the tone back. The time limit bounds the file length.

## Not ported

* `tx_params.cpp`: the per-mode TX parameter tables (DVB-T2 blocks, DVB-T, ISDB-T, DVB-C2, DVB-S, CTCSS / DCS and
  others). The Rust generators (`ModeDef::generator`) take no parameters; a mode sends its own test signal.
* The TX table of `tx.cpp` (`makeTxTable`, MPEG-TS file input, remux, vocoder notes): the mode list comes from
  `rusty_air_sdr_modes::registry` (each mode with a generator).
* `tx_studio.cpp` (batch render of test signals to files): use an `IqFileSink` with a `ModePayload`.
* Live microphone voice: the voice source is a WAV file or a tone. A sound-card source belongs with package `audio`.
* Radio claims (`txClaimRadio`) and the radio lists: the panel opens radios through `rusty_air_sdr_sdr::open_sink`.
* Mode-specific spectral masks (`maskForMode`): the C++ also gives only the generic shape.
