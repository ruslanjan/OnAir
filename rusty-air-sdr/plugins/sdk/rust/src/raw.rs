// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The functions of the host as the plugin imports them (module `rusty_air_sdr`). The same list
//! is in `sdk/c/rusty_air_sdr_plugin.h` and in `docs/PLUGINS.md`. Text is UTF-8 with a length
//! (no zero at the end). Use the safe functions of the crate root.

#[link(wasm_import_module = "rusty_air_sdr")]
unsafe extern "C" {
    pub fn log(level: i32, line: *const u8, len: usize);
    pub fn status(text: *const u8, len: usize, locked: i32, snr_db: f32);
    pub fn decode_begin(summary: *const u8, len: usize);
    pub fn decode_field(key: *const u8, key_len: usize, value: *const u8, value_len: usize);
    pub fn decode_position(lat: f64, lon: f64);
    pub fn decode_end();
    pub fn text(channel: *const u8, channel_len: usize, text: *const u8, len: usize);
    pub fn audio(samples: *const f32, count: usize, rate: i32);
    pub fn table_define(
        key: *const u8,
        key_len: usize,
        title: *const u8,
        title_len: usize,
        columns: *const u8,
        columns_len: usize,
    );
    pub fn table_row(key: *const u8, key_len: usize, cells: *const u8, cells_len: usize);
    pub fn table_clear(key: *const u8, key_len: usize);
    pub fn image(
        key: *const u8,
        key_len: usize,
        title: *const u8,
        title_len: usize,
        width: i32,
        height: i32,
        rgba: *const u8,
        partial: i32,
    );
    pub fn codec_open(id: *const u8, len: usize) -> i32;
    pub fn codec_sample_rate(handle: i32) -> i32;
    pub fn codec_decode(
        handle: i32,
        coded: *const u8,
        len: usize,
        pcm: *mut i16,
        max_samples: usize,
    ) -> i32;
    pub fn codec_close(handle: i32);
}

/// The text that the program gave (a setting key or value). Not UTF-8: an empty text.
///
/// # Safety
/// `ptr` and `len` come from the program (a buffer from `rusty_air_sdr_alloc`).
pub unsafe fn str_of<'a>(ptr: *const u8, len: usize) -> &'a str {
    // SAFETY: see above.
    let bytes = unsafe { core::slice::from_raw_parts(ptr, len) };
    core::str::from_utf8(bytes).unwrap_or("")
}
