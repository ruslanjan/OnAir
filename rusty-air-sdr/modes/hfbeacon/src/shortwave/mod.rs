// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Shortwave: the general receiver (AM / USB / LSB / CW listening on a channel) with a strip of one-click decoders on
//! the same channel, and "what is this station" from the user's own schedule file (port of core/src/shortwave and
//! core/src/general/sw_ident.cpp). The input is complex baseband centred on the tuned frequency; the channel marker
//! is an offset from it. Each running decoder is one of the workspace's receivers (RTTY, CW, PSK31, FT8, ...) fed the
//! capture shifted so its dial sits where the router (route.rs) puts it, so a retune moves every decoder.

pub mod ident;
pub mod route;
pub mod signal;

#[cfg(test)]
mod tests;

use crate::common::{clean, now_utc};
use ident::{IdentInput, IntervalDetector, SwIdent, band_at, parse_eibi};
use rusty_air_sdr_core::{
    AudioBlock, Complex32, Decode, Error, Generator, Hz, ModeDef, ModeId, Param, Receiver, Result,
    RxOutput, RxStatus, TableOut,
};
use rusty_air_sdr_dsp::{
    Agc, AmDemod, ComplexFir, Mixer, Resampler, Sideband, SsbDemod, fir::lowpass_taps,
};
use route::{Dec, Opts, Router};
use signal::{SwGen, SwGenConfig};

pub const ID: ModeId = ModeId("shortwave");
/// The input: +-48 kHz around the tuned frequency.
pub const RATE: f64 = 96_000.0;
pub const AUDIO_RATE: f64 = 48_000.0;
pub const DEFAULT_HZ: f64 = 10.0e6;
/// A retune this far means another signal: the decoder forgets the old one; less is tracking.
const RESET_HZ: f64 = 120.0;
const TEXT_KEEP: usize = 6000;
/// Schedule files larger than this are refused.
const MAX_FILE: u64 = 32 << 20;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Demod {
    Am,
    Usb,
    Lsb,
    Cw,
}

impl Demod {
    const NAMES: [&'static str; 4] = ["am", "usb", "lsb", "cw"];
    fn name(self) -> &'static str {
        Self::NAMES[self as usize]
    }
    fn parse(s: &str) -> Option<Demod> {
        [Demod::Am, Demod::Usb, Demod::Lsb, Demod::Cw]
            .into_iter()
            .find(|d| d.name() == s)
    }
    fn default_bw(self) -> f64 {
        match self {
            Demod::Am => 9000.0,
            Demod::Usb | Demod::Lsb => 2700.0,
            Demod::Cw => 500.0,
        }
    }
}

const CW_PITCH: f64 = 700.0;

/// The listening side: one channel, demodulated to 48 kHz audio.
pub struct Listener {
    demod: Demod,
    bw: f64,
    chan: f64,
    mix: Mixer,
    rs: Resampler,
    lp: ComplexFir,
    am: AmDemod,
    ssb: SsbDemod,
    agc: Agc,
    buf: Vec<Complex32>,
    low: Vec<Complex32>,
    filt: Vec<Complex32>,
    pub audio: Vec<f32>,
    pow: f64,
    npow: u64,
    pub level_db: f32,
}

impl Listener {
    pub fn new(demod: Demod, bw: f64) -> Listener {
        let mut l = Listener {
            demod,
            bw,
            chan: 0.0,
            mix: Mixer::new(RATE, 0.0),
            rs: Resampler::new(RATE, AUDIO_RATE),
            lp: ComplexFir::new(vec![1.0]),
            am: AmDemod::new(AUDIO_RATE as f32),
            ssb: SsbDemod::new(AUDIO_RATE as f32, Sideband::Upper, 300.0, 3000.0),
            agc: Agc::audio(AUDIO_RATE as f32),
            buf: Vec::new(),
            low: Vec::new(),
            filt: Vec::new(),
            audio: Vec::new(),
            pow: 0.0,
            npow: 0,
            level_db: -200.0,
        };
        l.rebuild();
        l
    }
    fn rebuild(&mut self) {
        let bw = self.bw.clamp(100.0, 20_000.0);
        let fs = AUDIO_RATE as f32;
        self.lp = ComplexFir::new(lowpass_taps((bw / 2.0) as f32 / fs, 500.0 / fs));
        self.ssb = match self.demod {
            Demod::Am => SsbDemod::new(fs, Sideband::Upper, 300.0, 3000.0),
            Demod::Usb => SsbDemod::new(fs, Sideband::Upper, 200.0, (200.0 + bw) as f32),
            Demod::Lsb => SsbDemod::new(fs, Sideband::Lower, 200.0, (200.0 + bw) as f32),
            Demod::Cw => SsbDemod::new(
                fs,
                Sideband::Upper,
                (CW_PITCH - bw / 2.0).max(50.0) as f32,
                (CW_PITCH + bw / 2.0) as f32,
            ),
        };
        self.am.reset();
        self.agc.reset();
        self.place();
    }
    fn place(&mut self) {
        let lo = if self.demod == Demod::Cw {
            self.chan - CW_PITCH
        } else {
            self.chan
        };
        self.mix.set_shift(-lo);
    }
    pub fn set_channel(&mut self, hz: f64) {
        if hz.is_finite() && hz != self.chan {
            self.chan = hz;
            self.place();
        }
    }
    pub fn channel(&self) -> f64 {
        self.chan
    }
    pub fn set_demod(&mut self, d: Demod, bw: f64) {
        self.demod = d;
        self.bw = bw;
        self.rebuild();
    }
    pub fn reset(&mut self) {
        self.rs.reset();
        self.lp.reset();
        self.am.reset();
        self.ssb.reset();
        self.agc.reset();
    }
    /// The audio of the block in `self.audio`.
    pub fn process(&mut self, iq: &[Complex32]) {
        self.buf.clear();
        self.buf.extend_from_slice(iq);
        self.mix.process_in_place(&mut self.buf);
        self.rs.process(&self.buf, &mut self.low);
        self.audio.clear();
        if self.demod == Demod::Am {
            self.lp.process(&self.low, &mut self.filt);
            for z in &self.filt {
                self.pow += z.norm_sqr() as f64;
            }
            self.npow += self.filt.len() as u64;
            self.am.process(&self.filt, &mut self.audio);
            self.audio.iter_mut().for_each(|a| *a *= 0.5);
        } else {
            self.ssb.process(&self.low, &mut self.audio);
            for a in &self.audio {
                self.pow += (*a as f64) * (*a as f64) * 2.0;
            }
            self.npow += self.audio.len() as u64;
            self.agc.process_in_place(&mut self.audio);
        }
        if self.npow >= 4800 {
            self.level_db = (10.0 * (self.pow / self.npow as f64 + 1e-20).log10()) as f32;
            self.pow = 0.0;
            self.npow = 0;
        }
    }
}

/// The decoder receivers this mode can run: the workspace's HF modes (and the local waveform identifier).
fn find_def(id: &str) -> Option<&'static ModeDef> {
    rusty_air_sdr_mode_cw::MODES
        .iter()
        .chain(rusty_air_sdr_mode_fldigi::MODES)
        .chain(rusty_air_sdr_mode_wsjt::MODES)
        .chain(crate::MODES)
        .find(|d| d.info.id.0 == id)
}

/// A decoder can run here when the table names a Rust receiver for it that exists.
pub fn available(d: Dec) -> bool {
    route::info(d).rust_id.and_then(find_def).is_some()
}

struct Slot {
    dec: Dec,
    rx: Box<dyn Receiver>,
    mix: Mixer,
    rs: Resampler,
    mirror: bool,
    off: f64,
    buf: Vec<Complex32>,
    low: Vec<Complex32>,
    out: RxOutput,
    /// The decoded text per channel of the decoder (a skimmer has one per signal), the newest part of each.
    text: std::collections::BTreeMap<String, String>,
    decodes: u64,
}

impl Slot {
    fn new(dec: Dec) -> Option<Slot> {
        let def = find_def(route::info(dec).rust_id?)?;
        let rate = def.info.sample_rate;
        if !(rate > 0.0 && rate <= RATE) {
            return None;
        }
        let mut rx = (def.receiver)();
        if dec == Dec::Cw {
            // the CW skimmer decodes the signal the marker is on (its dial is the channel)
            let _ = rx.set_param("single", "true");
            let _ = rx.set_param("focus", "0");
        }
        Some(Slot {
            dec,
            rx,
            mix: Mixer::new(RATE, 0.0),
            rs: Resampler::new(RATE, rate),
            mirror: false,
            off: f64::NAN,
            buf: Vec::new(),
            low: Vec::new(),
            out: RxOutput::default(),
            text: Default::default(),
            decodes: 0,
        })
    }
    fn place(&mut self, off: f64, mirror: bool, dial_hz: f64) {
        if off == self.off && mirror == self.mirror {
            return;
        }
        if self.off.is_finite() && ((off - self.off).abs() > RESET_HZ || mirror != self.mirror) {
            self.rx.reset();
            self.rs.reset();
        }
        self.off = off;
        self.mirror = mirror;
        self.mix.set_shift(-off);
        if dial_hz > 0.0 {
            let d = if mirror { dial_hz - off } else { dial_hz + off };
            self.rx.set_tuning(d, 0.0);
        }
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let name = route::info(self.dec).name;
        self.buf.clear();
        if self.mirror {
            self.buf.extend(iq.iter().map(|z| z.conj()));
        } else {
            self.buf.extend_from_slice(iq);
        }
        self.mix.process_in_place(&mut self.buf);
        self.rs.process(&self.buf, &mut self.low);
        self.out.clear();
        self.rx.process(&self.low, &mut self.out);
        for t in self.out.text.drain(..) {
            if self.text.len() < 64 || self.text.contains_key(&t.channel) {
                let k = self.text.entry(t.channel.clone()).or_default();
                k.push_str(&t.text);
                if k.len() > TEXT_KEEP {
                    let mut cut = k.len() - TEXT_KEEP;
                    while !k.is_char_boundary(cut) {
                        cut += 1;
                    }
                    k.drain(..cut);
                }
            }
            let channel = format!("{name} {}", t.channel);
            match out.text.iter_mut().find(|o| o.channel == channel) {
                Some(o) => o.text.push_str(&t.text),
                None => out.text.push(rusty_air_sdr_core::TextOut {
                    channel,
                    text: t.text,
                }),
            }
        }
        self.decodes += self.out.decodes.len() as u64;
        out.decodes.append(&mut self.out.decodes);
        for mut t in self.out.tables.drain(..) {
            t.key = format!("sw-{}/{}", route::info(self.dec).key, t.key);
            t.title = format!("{name}: {}", t.title);
            out.tables.push(t);
        }
        for mut i in self.out.images.drain(..) {
            i.key = format!("sw-{}/{}", route::info(self.dec).key, i.key);
            i.title = format!("{name}: {}", i.title);
            out.images.push(i);
        }
    }
}

pub struct ShortwaveReceiver {
    listen: Listener,
    demod: Demod,
    bw: f64,
    user_chan: f64,
    router: Router,
    slots: Vec<Slot>,
    applied_rev: u64,
    dial_hz: f64,
    ident: SwIdent,
    interval: IntervalDetector,
    sched_path: String,
    sched_note: String,
    fixed_time: Option<f64>,
    signal_sec: f64,
    next_table: f64,
    last_guess: String,
    decodes: u64,
    buf: Vec<Complex32>,
}

impl Default for ShortwaveReceiver {
    fn default() -> Self {
        Self::new()
    }
}

mod receiver;

pub use receiver::*;
