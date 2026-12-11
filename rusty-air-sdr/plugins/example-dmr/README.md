# Example plugin: DMR

This plugin is the DMR receiver of the program (`rusty-air-sdr/modes/dmr`), built for WebAssembly. It adds the mode
"DMR (plugin)" (id `dmr_plugin`) and a signature for Identify. It is a test of the plugin system with a full digital
voice mode. The full description of the plugin system is in [`rusty-air-sdr/docs/PLUGINS.md`](../../docs/PLUGINS.md).

| File | Contents |
|---|---|
| `plugin.toml` | The manifest: the mode `dmr_plugin` and a signature |
| `src/lib.rs` | Says which receiver the plugin has |
| `src/bridge.rs` | Makes a plugin mode from each `rusty_air_sdr_core::Receiver`. Copy it to make a plugin from another mode crate. |

The voice frames are decoded by the speech codec `ambe2` of the program (a codec file that you built, or a codec of
another plugin). The plugin itself contains no speech codec.

## Result of the test

- On the DMR test signal and on a DMR recording (2.4 Msps, two channels), the plugin gives the same decodes, tables,
  status and voice samples as the built-in mode (`crates/rusty-air-sdr-plugin/tests/dmr.rs`).
- Speed, release build, x86-64, 12 s of signal: the built-in mode needs 0.14 s, the plugin 0.36 s with the JIT
  compiler (x86-64 and ARM64) and 5.0 s with the interpreter (the other targets). With the interpreter this plugin
  is too slow for real time on a small board: use the built-in mode there.

## Build and install

```
rustup target add wasm32-unknown-unknown
cargo build --release --target wasm32-unknown-unknown
```

Copy `plugin.toml` and `target/wasm32-unknown-unknown/release/example_dmr.wasm` into a folder `example_dmr` in the
plugins folder, then start the program again.
