// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The SDK for RustyAirSDR plugins in Rust (plugin interface version 1).
//! Read `rusty-air-sdr/docs/PLUGINS.md` first.
//!
//! A plugin is a `cdylib` for the target `wasm32-unknown-unknown`. It
//! implements [`Mode`] and / or [`SpeechCodec`] and exports them with
//! [`export_mode!`] and [`export_codec!`]. The functions of this crate
//! report results to the program: [`decode`], [`status`], [`text`],
//! [`audio`], [`table_define`], [`table_row`], [`image`], [`log`].
//!
//! The program makes one instance of the plugin for each receiver and for
//! each speech decoder. Thus a plugin has one state, and no threads.

#![no_std]

pub mod raw;
mod slot;

pub use slot::Slot;

/// The plugin interface version of this SDK.
pub const ABI: i32 = 1;

/// One complex sample (I, Q), as the program gives it.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Iq {
    pub re: f32,
    pub im: f32,
}

/// A mode: the receiver of one channel.
pub trait Mode: Sized {
    /// Makes the receiver. `index` is the number of the `[[mode]]` table in `plugin.toml`
    /// (from 0); `sample_rate` is the rate of the samples, Hz. None: the mode cannot start.
    fn open(index: u32, sample_rate: f64) -> Option<Self>;
    /// The next samples of the channel (at most 4096 in one call). Do the work here and
    /// report the results. Do not keep the slice.
    fn process(&mut self, iq: &[Iq]);
    /// A setting of `[[mode.param]]` got a value. The program sends each setting after `open`
    /// and after each change. Return false to refuse the value.
    fn param(&mut self, _key: &str, _value: &str) -> bool {
        true
    }
    /// The centre frequency of the radio and the offset of the channel, Hz.
    fn tuning(&mut self, _center_hz: f64, _offset_hz: f64) {}
    /// The receiver was tuned to another signal: forget the state.
    fn reset(&mut self) {}
    /// The input ended (the end of a file): report what is still held back.
    fn flush(&mut self) {}
}

/// A speech codec: one coded frame in, PCM out.
pub trait SpeechCodec: Sized {
    /// Makes the decoder. `index` is the number of the `[[codec]]` table in `plugin.toml`.
    fn open(index: u32) -> Option<Self>;
    /// Decodes one coded frame into `pcm` (signed 16 bit, at the `sample_rate` of the
    /// manifest). Returns the count of samples written; 0 when the frame is bad.
    fn decode(&mut self, coded: &[u8], pcm: &mut [i16]) -> usize;
}

/// The importance of a log line.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Level {
    Error = 0,
    Warn = 1,
    Info = 2,
    Debug = 3,
}

/// Writes a line to the log of the program (at most 20 lines for each call of the plugin).
pub fn log(level: Level, line: &str) {
    // SAFETY: the pointer and the length are those of a live string.
    unsafe { raw::log(level as i32, line.as_ptr(), line.len()) }
}

/// Sets the status line of the receiver, the lock indicator and the SNR (None: not known).
pub fn status(text: &str, locked: bool, snr_db: Option<f32>) {
    // SAFETY: as in `log`.
    unsafe {
        raw::status(
            text.as_ptr(),
            text.len(),
            locked as i32,
            snr_db.unwrap_or(f32::NAN),
        )
    }
}

/// Starts a decode (one row of the decode table). Add fields, then call [`Decode::send`].
pub fn decode(summary: &str) -> Decode {
    // SAFETY: as in `log`.
    unsafe { raw::decode_begin(summary.as_ptr(), summary.len()) };
    Decode(())
}

/// A decode that is not sent yet.
#[must_use = "call send() to report the decode"]
pub struct Decode(());

impl Decode {
    /// Adds a field (at most 32 fields; the value is cut at 512 bytes).
    pub fn field(self, key: &str, value: &str) -> Decode {
        // SAFETY: as in `log`.
        unsafe { raw::decode_field(key.as_ptr(), key.len(), value.as_ptr(), value.len()) };
        self
    }
    /// Sets the position for the map, degrees.
    pub fn at(self, lat: f64, lon: f64) -> Decode {
        // SAFETY: no pointers.
        unsafe { raw::decode_position(lat, lon) };
        self
    }
    /// Reports the decode.
    pub fn send(self) {
        // SAFETY: no pointers.
        unsafe { raw::decode_end() }
    }
}

/// Adds running text to the text pane `channel` (new lines are kept).
pub fn text(channel: &str, text: &str) {
    // SAFETY: as in `log`.
    unsafe { raw::text(channel.as_ptr(), channel.len(), text.as_ptr(), text.len()) }
}

/// Gives mono audio (-1 to 1) at `rate` Hz. Set `audio = true` for the mode in the manifest.
pub fn audio(samples: &[f32], rate: u32) {
    // SAFETY: the pointer and the count are those of a live slice.
    unsafe { raw::audio(samples.as_ptr(), samples.len(), rate as i32) }
}

/// Makes or replaces a table. `columns` are the column titles with a tab between them ("Time\tLevel").
pub fn table_define(key: &str, title: &str, columns: &str) {
    // SAFETY: as in `log`.
    unsafe {
        raw::table_define(
            key.as_ptr(),
            key.len(),
            title.as_ptr(),
            title.len(),
            columns.as_ptr(),
            columns.len(),
        )
    }
}

/// Adds a row at the top of a table. `cells` are the cells with a tab between them.
pub fn table_row(key: &str, cells: &str) {
    // SAFETY: as in `log`.
    unsafe { raw::table_row(key.as_ptr(), key.len(), cells.as_ptr(), cells.len()) }
}

/// Removes the rows of a table.
pub fn table_clear(key: &str) {
    // SAFETY: as in `log`.
    unsafe { raw::table_clear(key.as_ptr(), key.len()) }
}

/// Shows a picture: `width * height` pixels of 4 bytes (R, G, B, A). False: the size is wrong.
pub fn image(key: &str, title: &str, width: u32, height: u32, rgba: &[u8], partial: bool) -> bool {
    if rgba.len() != width as usize * height as usize * 4 {
        return false;
    }
    // SAFETY: the pixel slice has the size that the host reads (checked above).
    unsafe {
        raw::image(
            key.as_ptr(),
            key.len(),
            title.as_ptr(),
            title.len(),
            width as i32,
            height as i32,
            rgba.as_ptr(),
            partial as i32,
        )
    };
    true
}

/// A speech codec of the program (a codec file of the user, or a codec of a plugin), for a
/// mode that receives coded voice frames. Closed when dropped.
pub struct HostCodec(i32);

impl HostCodec {
    /// Opens the codec `id` ("ambe2", "imbe"); None when it is not installed.
    pub fn open(id: &str) -> Option<HostCodec> {
        // SAFETY: as in `log`.
        let h = unsafe { raw::codec_open(id.as_ptr(), id.len()) };
        (h > 0).then_some(HostCodec(h))
    }
    /// The PCM rate of the codec, Hz.
    pub fn sample_rate(&self) -> u32 {
        // SAFETY: no pointers.
        unsafe { raw::codec_sample_rate(self.0) as u32 }
    }
    /// Decodes one frame into `pcm`; returns the count of samples.
    pub fn decode(&mut self, coded: &[u8], pcm: &mut [i16]) -> usize {
        // SAFETY: the host writes at most `pcm.len()` samples into `pcm`.
        let n = unsafe {
            raw::codec_decode(
                self.0,
                coded.as_ptr(),
                coded.len(),
                pcm.as_mut_ptr(),
                pcm.len(),
            )
        };
        (n.max(0) as usize).min(pcm.len())
    }
}

impl Drop for HostCodec {
    fn drop(&mut self) {
        // SAFETY: no pointers.
        unsafe { raw::codec_close(self.0) }
    }
}

/// The interface version, for the program.
#[unsafe(no_mangle)]
pub extern "C" fn rusty_air_sdr_abi() -> i32 {
    ABI
}

/// Gives the program a buffer of `size` bytes in the memory of the plugin. The program
/// writes its input there (samples, coded frames, settings). The memory comes from new
/// pages, so it does not disturb the allocator of the plugin. It is never given back: the
/// program asks for a small number of buffers for each instance.
#[unsafe(no_mangle)]
pub extern "C" fn rusty_air_sdr_alloc(size: usize) -> usize {
    const PAGE: usize = 65536;
    #[cfg(target_arch = "wasm32")]
    {
        let before = core::arch::wasm32::memory_grow(0, size.div_ceil(PAGE).max(1));
        if before == usize::MAX {
            0
        } else {
            before * PAGE
        }
    }
    #[cfg(not(target_arch = "wasm32"))]
    {
        let _ = (size, PAGE);
        0
    }
}

#[cfg(all(feature = "panic-handler", target_arch = "wasm32"))]
#[panic_handler]
fn panic(_: &core::panic::PanicInfo<'_>) -> ! {
    core::arch::wasm32::unreachable()
}

/// Exports a [`Mode`] type as the modes of the plugin.
#[macro_export]
macro_rules! export_mode {
    ($t:ty) => {
        static RUSTYAIRSDR_MODE: $crate::Slot<$t> = $crate::Slot::new();

        #[unsafe(no_mangle)]
        pub extern "C" fn rusty_air_sdr_mode_open(index: i32, sample_rate: f64) -> i32 {
            RUSTYAIRSDR_MODE.set(<$t as $crate::Mode>::open(index as u32, sample_rate))
        }
        /// # Safety
        /// The program gives `n` samples at `iq`, in a buffer from `rusty_air_sdr_alloc`.
        #[unsafe(no_mangle)]
        pub unsafe extern "C" fn rusty_air_sdr_mode_process(iq: *const $crate::Iq, n: usize) {
            // SAFETY: see above.
            let iq = unsafe { core::slice::from_raw_parts(iq, n) };
            RUSTYAIRSDR_MODE.with(|m| $crate::Mode::process(m, iq));
        }
        /// # Safety
        /// The program gives UTF-8 text in buffers from `rusty_air_sdr_alloc`.
        #[unsafe(no_mangle)]
        pub unsafe extern "C" fn rusty_air_sdr_mode_param(
            k: *const u8,
            kn: usize,
            v: *const u8,
            vn: usize,
        ) -> i32 {
            // SAFETY: see above.
            let (k, v) = unsafe { ($crate::raw::str_of(k, kn), $crate::raw::str_of(v, vn)) };
            RUSTYAIRSDR_MODE
                .with(|m| if $crate::Mode::param(m, k, v) { 0 } else { 1 })
                .unwrap_or(1)
        }
        #[unsafe(no_mangle)]
        pub extern "C" fn rusty_air_sdr_mode_tuning(center_hz: f64, offset_hz: f64) {
            RUSTYAIRSDR_MODE.with(|m| $crate::Mode::tuning(m, center_hz, offset_hz));
        }
        #[unsafe(no_mangle)]
        pub extern "C" fn rusty_air_sdr_mode_reset() {
            RUSTYAIRSDR_MODE.with(|m| $crate::Mode::reset(m));
        }
        #[unsafe(no_mangle)]
        pub extern "C" fn rusty_air_sdr_mode_flush() {
            RUSTYAIRSDR_MODE.with(|m| $crate::Mode::flush(m));
        }
    };
}

/// Exports a [`SpeechCodec`] type as the codecs of the plugin.
#[macro_export]
macro_rules! export_codec {
    ($t:ty) => {
        static RUSTYAIRSDR_CODEC: $crate::Slot<$t> = $crate::Slot::new();

        #[unsafe(no_mangle)]
        pub extern "C" fn rusty_air_sdr_codec_open(index: i32) -> i32 {
            RUSTYAIRSDR_CODEC.set(<$t as $crate::SpeechCodec>::open(index as u32))
        }
        /// # Safety
        /// The program gives `n` bytes at `coded` and room for `max` samples at `pcm`.
        #[unsafe(no_mangle)]
        pub unsafe extern "C" fn rusty_air_sdr_codec_decode(
            coded: *const u8,
            n: usize,
            pcm: *mut i16,
            max: usize,
        ) -> i32 {
            // SAFETY: see above; the two buffers are different buffers from `rusty_air_sdr_alloc`.
            let (coded, pcm) = unsafe {
                (
                    core::slice::from_raw_parts(coded, n),
                    core::slice::from_raw_parts_mut(pcm, max),
                )
            };
            RUSTYAIRSDR_CODEC
                .with(|c| $crate::SpeechCodec::decode(c, coded, pcm).min(max) as i32)
                .unwrap_or(0)
        }
    };
}
