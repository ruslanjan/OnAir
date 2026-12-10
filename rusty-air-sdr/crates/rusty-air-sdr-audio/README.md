# rusty-air-sdr-audio

Audio output devices, the audio and IQ recorders, the time machine (IQ
rewind), the audio clean-up chain and the listen output.

Platform package `audio`: see [docs/PLATFORM_PLAN.md](../../docs/PLATFORM_PLAN.md).

## What it replaces

| C++ folder or file | Rust module |
|---|---|
| `core/src/audio` (output devices, WAV, recorder, audio clean-up) | `device`, `wav`, `recorder`, `cleanup`, `listen` |
| `core/src/source/iq_record*` | `iqrec` |
| `core/src/source/time_machine*` | `time_machine` |

## Modules

- `device`: lists the output devices (cpal, feature `device`, on by default)
  and opens one on its own thread with a bounded ring. Volume and mute are
  atomics.
- `wav`: WAV writer (16-bit PCM, header made correct each second, so a crash
  keeps a valid file) and reader (8/16/24/32-bit and float, extensible fmt).
- `recorder`: audio recorder tap. Gate with pre-roll and hang, one file per
  transmission, new file on a rate change or at 4 GB, optional clean-up.
- `iqrec`: IQ recorder tap (radio or channel IQ; cu8, cs8, cs16, cf32), with
  a SigMF `.sigmf-meta` file, file name patterns and a size limit.
- `time_machine`: keeps the last N seconds of radio IQ (8-bit, optional
  decimation) in a lock-free ring; saves "before + after" to a `.cs8` file
  with SigMF metadata on its own thread.
- `cleanup`: full port of the C++ audio clean-up: spectral noise reduction,
  automatic notch (up to 4 tones), manual notch, leveller and limiter, noise
  gate, voice band, de-esser, sub-audible high-pass, with profiles.
- `listen`: a second audio output on a device the user selects, through the
  clean-up chain (the engine plays only on the default device).
- `timefmt`: UTC time stamps without a time-zone library.

Engine taps only copy data into bounded queues or rings. Disk work, DSP and
device work run on own threads. Lost blocks are counted.

## Tests

`cargo test -p rusty-air-sdr-audio` (39 tests): WAV write/read round trips, gate and split
lengths, IQ file and SigMF contents, rate change and size limit, time
machine window and saves, clean-up (bit-exact when off, FFT, notches, noise
reduction, leveller, gate, block-size independence, bad input), rate changer.
No test opens a real audio device or downloads anything.

## Not ported

- RNNoise (neural noise reduction): a C library. The spectral noise reduction is used.
- FLAC and MP3 recording; BLUE (Midas) IQ files.
- The free-disk-space check before a recording.
- Session store and record rules (scheduled or per-frequency recording).
- Squelch, CTCSS and equaliser controls of `audio_control`.
- Video input.
