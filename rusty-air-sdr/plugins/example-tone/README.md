# Example plugin: tone burst finder

This folder is a complete plugin for RustyAirSDR. Use it as the start of your plugin.
The full description of the plugin system is in [`rusty-air-sdr/docs/PLUGINS.md`](../../docs/PLUGINS.md).

| File | Contents |
|---|---|
| `plugin.toml` | The manifest: one mode, one speech codec, one signature |
| `src/lib.rs` | The mode `example_tone` |
| `src/ulaw.rs` | The codec `example_ulaw` (G.711 mu-law) |

## Build

```
rustup target add wasm32-unknown-unknown
cargo build --release --target wasm32-unknown-unknown
```

The result is `target/wasm32-unknown-unknown/release/example_tone.wasm`.

## Install

1. Make the folder `example_tone` in the plugins folder of the program
   (`rustyairsdr-cli --list-plugins` shows the plugins folders).
2. Copy `plugin.toml` and `example_tone.wasm` into that folder.
3. Start the program again. The mode "Example tone bursts" is in the group "Plugins".
