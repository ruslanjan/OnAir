# rusty-air-sdr-source

Sample sources of RustyAirSDR. Each one implements `rusty_air_sdr_core::Source`.

| Source | What it reads | Paced by |
|---|---|---|
| `IqFileSource` | raw `cu8`, `cs8`, `cs16`/`ci16`, `cu16`, `cf32`/`fc32`; two-channel WAV (8/16-bit PCM, 32-bit float); SigMF (`.sigmf-meta` or `.sigmf-data`) | the engine |
| `RtlTcpSource` | an rtl_tcp server (RTL-SDR, or another radio behind an rtl_tcp-compatible server) | the network |
| `RtlUsbSource` | an RTL-SDR dongle on USB (incl. RTL-SDR Blog V4), through `rust/rusty_air_sdr_usb` and `nusb`; no librtlsdr, no rtl_tcp | the dongle |
| `TestSignalSource` | a mode's `Generator`, with optional white noise | the engine |

`open(&SourceKind, &make_gen)` makes the right source. `IqWriter` writes recordings (all raw formats), and `write_sigmf_meta` writes the meta file.

## Files

- The format comes from the extension, a WAV header (also found by its `RIFF`/`WAVE` magic under another name) or the SigMF `core:datatype`.
- Sample rate and centre frequency come from, in this order: the caller (`FileOptions`), the file header (WAV `fmt `, WAV `auxi` chunk of SDR# / HDSDR, SigMF `core:sample_rate` and `captures[0].core:frequency`), the file name.
- File names that are understood: `..._2.4Msps_...`, `..._250ksps_...`, `..._100.000MHz_...`, SDR# / SDR++ `..._100000000Hz_...`, HDSDR `..._7100kHz_...`, gqrx `gqrx_<date>_<time>_<freq>_<rate>_fc.raw`, rtl_433 `g001_433.92M_250k.cu8`, AOR `iqdatIQ.bin`.
- SigMF: `core:header_bytes`, `core:trailing_bytes`, `captures[0].core:sample_start`, `core:dataset` and big-endian types are honoured. Real (`r...`) types are refused (they are not IQ).
- A part of a sample at the end of the file is dropped. A file that does not loop returns `Err(EndOfStream)` after its last sample; a looped file fills every read across the wrap.

## rtl_tcp

- A background thread reads the socket into a bounded queue. When it is full the oldest samples are dropped and counted (`dropped_samples()`). `read` never waits: it returns 0 when no samples are queued.
- When the connection drops, `read` returns `Error::Device` with the reason, and the thread reconnects with back-off (250 ms doubling to 5 s). Every setting (rate, frequency, gain, ppm, AGC, bias tee) is sent again after a reconnect, so a lost control call does not lose the tuning.
- A control call that fails is tried once more; the new value is kept for the next connection either way.

## RTL-SDR on USB

- `list_rtl_devices()` lists the dongles (librtlsdr's vendor / product ids), ordered by bus and port: index and a name like "RTL-SDR Blog V4 (SN 00000001)".
- Interface 0 is claimed (on Linux a DVB kernel driver is detached first). Windows needs the WinUSB driver on interface 0 (Zadig); Linux needs the udev rules or root.
- The `rusty-air-sdr-rtlusb` thread keeps 15 bulk transfers of 256 KiB queued on endpoint 0x81 and fills the same drop-oldest queue as rtl_tcp. Retune, gain and rate go to the driver from the caller's thread; a failed control call is tried once more.
- Unplugged, or no samples for 3 s: `read` returns `Error::Device`; the engine drops the source and opens it again (enumerating again).

## Licence

GPL-3.0-or-later, with the attribution term of `ADDITIONAL-TERMS.md` in the repository root.
