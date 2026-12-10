# rusty-air-sdr-mode-plugins

Port of the C++ **Plugins** row (`app/ui/mode_table.cpp`, group Plugins; C++ host `core/src/plugin`, SDK `sdk/`, docs
`docs/plugins.md`).

| Rust id | C++ row | What it does |
|---|---|---|
| `plugins` | Plugins | runs a plugin program, gives it the channel's IQ (or FM audio) and shows its decodes, tables, text, images and status |

> **For a new plugin, use the plugin system of [`docs/PLUGINS.md`](../../docs/PLUGINS.md)** (a WebAssembly module with
> a manifest). It adds modes to the mode list, speech codecs and rows of the signal identifier, and it runs on each
> system. The mode of this crate stays for experiments on a desktop computer with a program in a language of your choice.

## How the C++ does it

A C++ plugin is a **native shared library** plus `manifest.json`. OnAir `dlopen`s it, calls `onair_plugin_entry` for a C vtable
(`create`, `process_iq`, `on_event`, `tick`, `setting_changed`...) and gives it a host table (`table_define/row/clear`, `status`,
`plot`, `image`, `map_point`, `emit_event`, `audio_out`...). It runs in the program's process by default (a crash takes RustyAirSDR
down; a hang is abandoned, not killed) or, on request, in a helper (`rusty-air-sdr-plugin-host`) speaking a binary length-prefixed
protocol over pipes. Packages are zip files installed from a signed store.

## The Rust design: a plugin is a program speaking JSON lines

Loading native libraries would need `unsafe` and gives a plugin the whole process. Here **every plugin is a separate
program** (any language), started by the mode without a shell, with only `PATH`, `HOME` and `LANG` in its environment.
The host writes one JSON object per line to the plugin's **stdin** and reads one JSON object per line from its **stdout**;
the plugin's **stderr** is its log (the last 50 lines are kept, `PluginRx::plugin_log`).

* The radio thread never waits for the plugin: samples go to a writer thread through a bounded queue (32 messages of 50 ms);
  when the plugin falls behind, blocks are dropped and counted in the status. A reader thread parses the plugin's lines into a
  bounded queue that `process` drains (at most 2000 messages per call).
* A plugin that exits, crashes or breaks the protocol (a line over 8 MiB) is reported in the status and dropped. When the mode
  goes away, or the command changes, the plugin is sent `quit` and then killed: a plugin never outlives its mode.
* Everything a plugin reports is bounded and cleaned as in the C++ host: 8 tables, 24 columns, 2000 rows, 512-byte cells,
  32 fields per decode, 64 settings, 4 images of at most 4096 x 4096 and 4 MiB, control characters replaced, non-finite numbers
  dropped, positions only through `Decode::at` (checked).
* Why not WASM: no WASM runtime that is pure Rust, mature and small enough was worth the dependency for this; a process is
  simpler, works with any language and isolates crashes and hangs. Nothing in this design stops a plugin program from doing
  what any program the user runs can do: like the C++ host, install only plugins you trust (`docs/plugins.md` says
  the same). OS sandboxing (seccomp, macOS sandbox) is left for later.

### Protocol, version 1

All messages are JSON objects on one line with a `"type"`. Samples are base64 of little-endian `f32` (interleaved I, Q for IQ).

Host to plugin:

| type | fields |
|---|---|
| `init` | `protocol` (1), `mode`, `input` (`"iq"` or `"audio"`), `sample_rate` (48000), `center_hz`, `offset_hz` |
| `iq` | `seq` (counts every block, so a gap shows a drop), `t` (seconds of the stream), `n` (complex samples, 2400), `data` |
| `audio` | as `iq`, with `rate`; `n` real samples of the FM discriminator (1.0 = the set deviation) |
| `tuning` | `center_hz`, `offset_hz` |
| `setting` | `key`, `value` (text) |
| `reset` | the receiver was reset (after a retune) |
| `quit` | leave now |

Plugin to host:

| type | fields |
|---|---|
| `hello` | `protocol` (1), `name`, `version`, `settings`: a list of `{key, label, kind (bool, int, float, choice, text), value, min, max, options}`; they appear as the mode's settings `plugin.<key>` |
| `decode` | `summary`, `fields` (object or list of pairs), optional `lat`, `lon` |
| `table` | `key`, `title`, `columns`, `rows` (replaces the table) |
| `row` | `key`, `row` (added at the top of a table defined before) |
| `clear` | `key` |
| `status` | `text`, optional `locked`, `snr_db` |
| `text` | `channel`, `text` (running text) |
| `log` | `line` (shown in the text channel `log`) |
| `image` | `key`, `title`, `width`, `height`, `rgba` (base64), optional `partial` |
| `error` | `message` (shown in the status) |

Unknown types and lines that are not JSON objects are counted (`bad lines` in the status) and ignored, so newer plugins work.

`src/wire.rs` has the base64 and sample packing helpers for plugins written in Rust.

## The mode

The `command` setting is split into the program and its arguments at white space, without a shell. Put a part that
has a space between double or single quotes: `"C:\Program Files\My Plugin\plugin.exe" --fast`. A backslash is a
usual character.

Settings: `command` (the plugin program and its arguments; empty: no plugin), `input` (`iq` or `fm audio`), `fm_deviation`, plus
the plugin's own settings. Input rate 48 kHz (C++ plugins could ask for any rate; here the engine's resampler gives the mode
48 kHz). The generator makes tone bursts (60 ms every 200 ms at -6, +3 and +9 kHz) for the example plugin.

## Example plugin and tests

`src/bin/rusty-air-sdr-plugin-example.rs` (built with the crate) is a burst and tone finder: with IQ it reports every burst above the
noise floor with its length, level and frequency (mean phase step), with FM audio every tone with its frequency (zero
crossings); a table `bursts`, a status line and the setting `threshold_db`. `--hang`, `--slow`, `--exit` and `--garbage` make it
misbehave on purpose.

`cargo test --release -p rusty-air-sdr-mode-plugins` (about 2 s; `tests/plugin.rs`):

* Bursts with white noise (deterministic PRNG; SNR = burst power over the noise in 48 kHz) and an offset: 30 dB (frequency within
  5 Hz), 12 dB with +1234 Hz (within 30 Hz), 6 dB with -2500 Hz and the plugin's threshold set to 4 dB (within 60 Hz); 10 bursts
  each, one decode per burst, the table and the status.
* Blocks of 1, 37 and 4096 samples give the same decodes (the host always sends 2400-sample blocks).
* Settings: declared by the plugin, checked by the host, forwarded (the plugin logs it, and a 40 dB threshold stops the decodes).
* FM audio input: 1 kHz and 2.5 kHz tone bursts on an FM carrier, frequency within 30 Hz.
* Misbehaving plugins: one that never reads (20 s of signal handed over in under 5 s; blocks dropped and counted), one that is slow,
  one that exits (reported), one that writes non-JSON, unknown messages, a ragged table, an oversized image, a 5000-byte summary
  with a bad position and then an endless line (all ignored, cut or refused, then the plugin is dropped); a program that does not
  exist; NaN input. No plugin process is left after the tests.

## Not ported

* Native plugins: the C ABI (`sdk/include/rusty_air_sdr_plugin.h`), `dlopen` loading, the in-process watchdog and safe mode, and the
  binary helper protocol. C++ plugins do not run here; they need a small wrapper program speaking the protocol above.
* The manager screen: installed and bundled plugin list, `manifest.json` reading and validation, enable / disable, the
  permission prompt (network, filesystem, audio-out, record, spawn-process), `.onairplugin` zip packages, the signed Store,
  safe mode, one mode row per plugin mode (family numbers 1000+ in `plugins/state.json`). Here one mode runs one plugin
  command chosen as a setting.
* Action plugins (automation events `plugin.<type>`), `plot`, `map_point` without a decode, `audio_out`, `request_iq`
  (choosing the centre frequency and rate), `data_dir`, `tick`.
