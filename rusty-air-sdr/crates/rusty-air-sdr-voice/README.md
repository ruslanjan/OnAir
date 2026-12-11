# rusty-air-sdr-voice

Voice channels: the voice monitor (calls, lists, recordings), audio clips,
live transcripts, conversations, speech codec registry and voice keys.

Platform package `audio`: see [docs/PLATFORM_PLAN.md](../../docs/PLATFORM_PLAN.md).

## What it replaces

| C++ folder | Rust module |
|---|---|
| `core/src/voice` | `monitor`, `conversation`, `clips`, `tap` |
| `core/src/transcribe` | `segmenter`, `callsign`, `transcribe` |
| `core/src/codec` | `codec` |
| `core/src/voicekeys` | `keys` |

## Modules

- `monitor`: the voice monitor of one mode. Allow, mute, priority and hold
  lists; labels; one call plays at a time; history; heard list; a WAV and a
  JSON file per call when recording is on.
- `tap`: `MonitorLink`, the engine tap of the monitor. It reads the decode
  fields of the voice receivers (`source`, `destination`/`talkgroup`, `slot`,
  `encrypted`, `cc`, `nac`, `alias`, `end`...) on a worker thread.
- `conversation`: groups calls into conversations; CSV and JSON export.
- `clips`: a ring of the last audio (up to 600 s); saves clips; keep and
  delete rules for the clip folder.
- `segmenter`: cuts voice audio into transmissions (level gate, music check).
- `callsign`: reads spoken ATC callsigns ("Speedbird 472" gives BAW472).
- `transcribe`: the transcription frame. `SpeechEngine` trait, an
  `ExternalEngine` that runs a speech program the user installed (for
  example the whisper.cpp command line program), hallucination filters, and
  the `Transcriber` with bounded queues.
- `codec`: list of the voice codecs, the legal notice, and `ProcessCodec`:
  a codec decoder in a separate program (`rusty-air-sdr-codec-<id>`) that talks over
  stdin and stdout.
- `keys`: the key store (only after the user accepts the legal notice),
  CSV import and export, RC4, DES-OFB, AES-OFB, Hytera Basic and Enhanced.

## Tests

`cargo test -p rusty-air-sdr-voice` (34 tests): segmenter (the signals and limits of
the C++ test), callsign reader, monitor lists and
verdicts, recordings, conversations, clips and keep rules, the transcriber
with a fake engine and with a shell script as the external program (Unix),
the codec program protocol with a shell script (Unix), RC4, DES and AES test
vectors, Hytera keystreams. No test downloads anything.

## Credits

- Hytera Basic and Enhanced privacy follow DSD-FME (ISC licence).
- AES and DES: RustCrypto `aes` and `des` crates (MIT or Apache-2.0).

## Not ported

- Whisper and Moonshine in the process: C/C++ libraries. Use `ExternalEngine`.
- Speech codec plug-ins as shared libraries (loading needs `unsafe`): replaced
  by codec programs. No codec decoder is included.
- `kaalvoice` (the KAAL voice codec 4, about 3 800 lines): not ported. Its
  only user is the KAAL voice link, which the `kaal` mode does not port. It
  can be a codec program (`rusty-air-sdr-codec-kaalvoice`) later.
- `ssbconv` (SSB conversation finder on a wide capture: scanner, voice
  analysis, conversation book, auto-listen, sweep planner): not ported. It
  needs a channeliser on a wide IQ capture; it fits the `wide` package.
- Dolby AC-4 and other broadcast audio decoders.
- Voice inversion (scrambler) search.
- Keys encrypted at rest: the keys stay in memory only.
- One monitor per mode in the app: the app panel uses one monitor for all voice modes.
