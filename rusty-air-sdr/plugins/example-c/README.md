# Example plugin in C

A plugin does not need Rust. This example uses only `sdk/c/rusty_air_sdr_plugin.h` and clang (version 11 or later).
No C library is necessary. The full description is in [`rusty-air-sdr/docs/PLUGINS.md`](../../docs/PLUGINS.md).

Build:

```
clang --target=wasm32 -O2 -nostdlib -I ../sdk/c -Wl,--no-entry -Wl,--export-dynamic -o example_c.wasm example_c.c
```

Install: copy `plugin.toml` and `example_c.wasm` into a folder `example_c` in the plugins folder, then start the program again.
