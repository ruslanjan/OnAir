# rusty_air_sdr_engine

Will hold: The engine threading core: lock-free ring buffer, worker threads, hand-off of sample blocks.
Status: skeleton (only `rusty_air_sdr_engine_version`). Plan and conventions: ../README.md.
C ABI: `src/ffi.rs`, header `core/include/dect2/rs/engine.h`, symbols prefixed `rusty_air_sdr_engine_`.
Shared CRC/bit/hex helpers come from `rusty_air_sdr_common`; keep protocol logic in safe modules and `unsafe` in `ffi.rs` only.
