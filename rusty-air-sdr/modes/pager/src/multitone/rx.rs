// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Multitone paging detector (after core/src/multitone/multitone_rx.cpp): a detector, not a decoder, because the format is not public.
//!
//! Channel filter (+-10 kHz) and FM discriminator. The carrier is found from the power (10 ms blocks against a slowly rising noise floor);
//! each transmission's discriminator is kept (up to 6 s) and analysed when it ends: the FM deviation, the spectral lines of the audio, the
//! steady tones frame by frame, a repeating pattern (autocorrelation), and two-level FSK or audio FFSK (`proto`): the baud rate, the bits,
//! the 32-bit words that pass the POCSAG BCH(31,21) check, the POCSAG sync word, the 0x605A word. Everything is labelled unverified; no
//! message text is shown.

use super::proto::{Burst, analyse_bits, nearest_standard_baud, pct, slice_fsk};
use crate::util;
use rusty_air_sdr_core::{Complex32, Decode, ModeId, RxOutput, RxStatus, TableOut};
use rusty_air_sdr_dsp::{ComplexFir, fir};
use rustfft::{Fft, FftPlanner, num_complex::Complex};
use std::sync::Arc;

pub const RATE: f64 = 48_000.0;
const MAX_SEG: usize = (6.0 * RATE) as usize;
const AUD_DECIM: usize = 6;
const AUD_RATE: f64 = RATE / AUD_DECIM as f64;
const WIN: usize = 512;
const HOP: usize = 256;
const FFT_N: usize = 1024;
const LO_HZ: f64 = 60.0;
const HI_HZ: f64 = 3300.0;
const BLOCK: usize = 480;
const TONE_MAX: usize = 24;
const ROWS_MAX: usize = 50;

#[derive(Debug, Clone)]
struct Tone {
    hz: f64,
    count: u32,
    total_sec: f64,
    last_sec: f64,
}

struct ToneEv {
    hz: f64,
    start: f64,
    dur: f64,
}

/// What one transmission was found to be.
#[derive(Debug, Clone, Default)]
pub struct TxInfo {
    pub time_sec: f64,
    pub dur_sec: f64,
    pub snr_db: f64,
    pub dev_hz: f64,
    pub lines: Vec<(f64, f64)>,
    pub tones: String,
    pub tone_count: usize,
    pub period_ms: f64,
    pub period_strength: f64,
    pub kind: &'static str,
    pub burst: Option<Burst>,
}

pub struct MultitoneReceiver {
    id: ModeId,
    chan: ComplexFir,
    prev: Complex32,
    d1: f32,
    d2: f32,
    blk_pow: f64,
    blk_n: usize,
    floor: f64,
    have_floor: bool,
    snr_ema: f64,
    snr_peak: f64,
    sig_hold: u32,
    in_seg: bool,
    seg_start: u64,
    n: u64,
    seg: Vec<f32>,
    last_end: f64,
    fft: Arc<dyn Fft<f32>>,
    hann: Vec<f32>,
    tones: Vec<Tone>,
    tx_rows: Vec<Vec<String>>,
    burst_rows: Vec<Vec<String>>,
    tx_total: u64,
    burst_total: u64,
    words_ok: u64,
    words_bad: u64,
    last_kind: &'static str,
    power: f64,
    np: u64,
    level: f32,
    dirty: bool,
}

mod analyse;

impl MultitoneReceiver {
    pub fn new(id: ModeId) -> Self {
        let taps = fir::lowpass_taps(12_000.0 / RATE as f32, 4_000.0 / RATE as f32);
        MultitoneReceiver {
            id,
            chan: ComplexFir::new(taps),
            prev: Complex32::default(),
            d1: 0.0,
            d2: 0.0,
            blk_pow: 0.0,
            blk_n: 0,
            floor: 0.0,
            have_floor: false,
            snr_ema: 0.0,
            snr_peak: 0.0,
            sig_hold: 0,
            in_seg: false,
            seg_start: 0,
            n: 0,
            seg: Vec::new(),
            last_end: -1e9,
            fft: FftPlanner::new().plan_fft_forward(FFT_N),
            hann: (0..WIN)
                .map(|i| {
                    (0.5 - 0.5 * (std::f64::consts::TAU * (i as f64 + 0.5) / WIN as f64).cos())
                        as f32
                })
                .collect(),
            tones: Vec::new(),
            tx_rows: Vec::new(),
            burst_rows: Vec::new(),
            tx_total: 0,
            burst_total: 0,
            words_ok: 0,
            words_bad: 0,
            last_kind: "",
            power: 0.0,
            np: 0,
            level: -200.0,
            dirty: false,
        }
    }

    fn now(&self) -> f64 {
        self.n as f64 / RATE
    }

    pub fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &x in iq {
            let x = util::clean(x);
            self.power += f64::from(x.norm_sqr());
            self.np += 1;
            if self.np >= 12_000 {
                self.level = util::db(self.power / self.np as f64);
                self.power = 0.0;
                self.np = 0;
            }
            let z = self.chan.process_sample(x);
            self.on_sample(z, out);
        }
        if self.dirty {
            self.dirty = false;
            self.tables(out);
        }
    }

    fn on_sample(&mut self, z: Complex32, out: &mut RxOutput) {
        self.blk_pow += f64::from(z.norm_sqr());
        let d = z * self.prev.conj();
        self.prev = z;
        let f = if d.norm_sqr() > 1e-30 {
            d.im.atan2(d.re)
        } else {
            0.0
        };
        let f = if f.is_finite() { f } else { 0.0 };
        let sm = (f + self.d1 + self.d2) / 3.0;
        self.d2 = self.d1;
        self.d1 = f;
        self.n += 1;
        if self.in_seg {
            self.seg.push(sm);
            if self.seg.len() >= MAX_SEG {
                self.finish_seg(0.0, out);
                self.seg_start = self.n;
            }
        }
        self.blk_n += 1;
        if self.blk_n >= BLOCK {
            self.block_power(out);
        }
    }

    fn block_power(&mut self, out: &mut RxOutput) {
        let p = self.blk_pow / self.blk_n as f64;
        self.blk_pow = 0.0;
        self.blk_n = 0;
        if !p.is_finite() {
            return;
        }
        if !self.have_floor {
            self.floor = p;
            self.have_floor = true;
        } else {
            self.floor = p.min(self.floor * 1.0005);
        }
        if p > 2.0 * self.floor {
            self.sig_hold = 30;
            let s = 10.0 * ((p - self.floor).max(1e-20) / self.floor.max(1e-20)).log10();
            self.snr_ema = if self.snr_ema == 0.0 {
                s
            } else {
                0.9 * self.snr_ema + 0.1 * s
            };
            self.snr_peak = self.snr_peak.max(self.snr_ema);
        } else if self.sig_hold > 0 {
            self.sig_hold -= 1;
        }
        if self.sig_hold > 0 && !self.in_seg {
            self.in_seg = true;
            self.seg.clear();
            self.seg_start = self.n;
            self.snr_peak = self.snr_ema;
        } else if self.sig_hold == 0 && self.in_seg {
            self.in_seg = false;
            self.finish_seg(0.31, out);
            self.last_end = self.now();
            self.snr_ema = 0.0;
        }
    }

    fn add_tone(&mut self, hz: f64, dur: f64, at: f64) {
        if let Some(t) = self.tones.iter_mut().find(|t| (t.hz - hz).abs() < 6.0) {
            t.hz = (t.hz * f64::from(t.count) + hz) / f64::from(t.count + 1);
            t.count += 1;
            t.total_sec += dur;
            t.last_sec = at;
            return;
        }
        if self.tones.len() >= TONE_MAX
            && let Some(w) = (0..self.tones.len()).min_by_key(|&i| self.tones[i].count)
        {
            self.tones.remove(w);
        }
        self.tones.push(Tone {
            hz,
            count: 1,
            total_sec: dur,
            last_sec: at,
        });
    }

    /// Analyses the transmission in `seg` (without its last `trim` seconds: the hang time of the carrier detector).
    fn finish_seg(&mut self, trim: f64, out: &mut RxOutput) {
        let mut disc = std::mem::take(&mut self.seg);
        let tr = (trim * RATE) as usize;
        disc.truncate(disc.len().saturating_sub(tr));
        let dur = disc.len() as f64 / RATE;
        let start = self.seg_start as f64 / RATE;
        if dur < 0.2 {
            return;
        }
        let info = self.analyse(&disc, start, dur);
        self.report(info, out);
    }

    fn report(&mut self, tx: TxInfo, out: &mut RxOutput) {
        self.tx_total += 1;
        self.last_kind = tx.kind;
        self.dirty = true;
        let lines = tx
            .lines
            .iter()
            .map(|l| format!("{:.1} Hz ({:.0} dB)", l.0, l.1))
            .collect::<Vec<_>>()
            .join(", ");
        let summary = match &tx.burst {
            Some(b) => format!(
                "Multitone: {} {:.1} baud, {} bits, {} valid BCH words (best run {}), 0x605A x{}{} (unverified)",
                tx.kind,
                b.baud,
                b.n_bits,
                b.valid_words,
                b.best_run,
                b.sync_count,
                if b.sync_found { ", POCSAG sync" } else { "" }
            ),
            None => format!(
                "Multitone: {}, {:.1} s{}{} (unverified)",
                tx.kind,
                tx.dur_sec,
                if tx.tones.is_empty() { "" } else { ": " },
                tx.tones
            ),
        };
        let mut d = Decode::new(self.id, summary)
            .field("kind", tx.kind)
            .field("start s", format!("{:.2}", tx.time_sec))
            .field("duration s", format!("{:.2}", tx.dur_sec))
            .field("snr dB", format!("{:.1}", tx.snr_db))
            .field("deviation Hz", format!("{:.0}", tx.dev_hz))
            .field("tones", &tx.tones)
            .field("lines", &lines);
        if tx.period_ms > 0.0 {
            d = d.field(
                "period ms",
                format!("{:.1} ({:.2})", tx.period_ms, tx.period_strength),
            );
        }
        if let Some(b) = &tx.burst {
            let words = b
                .words
                .iter()
                .zip(&b.word_ok)
                .map(|(w, &ok)| format!("{w:08X}{}", if ok { "" } else { "?" }))
                .collect::<Vec<_>>()
                .join(" ");
            d = d
                .field("baud", format!("{:.1}", b.baud))
                .field("nearest standard baud", b.nearest_std)
                .field("coherence", format!("{:.2}", b.coherence))
                .field("bits", b.n_bits)
                .field("manchester", b.manchester)
                .field("valid words", b.valid_words)
                .field("words", b.total_words)
                .field("best run", b.best_run)
                .field("alignment", b.align)
                .field("pocsag sync", b.sync_found)
                .field("0x605A count", b.sync_count)
                .field("after 0x605A", &b.after_sync)
                .field("repeat bits", b.repeat_bits)
                .field("hex", &b.bits_hex)
                .field("code words", words)
                .field("verdict", &b.verdict);
            if b.ffsk {
                d = d.field(
                    "ffsk tones Hz",
                    format!("{:.1} / {:.1}", b.tone_lo_hz, b.tone_hi_hz),
                );
            }
        }
        self.tx_rows.insert(
            0,
            vec![
                format!("{:.2}", tx.time_sec),
                format!("{:.2}", tx.dur_sec),
                tx.kind.to_string(),
                format!("{:.1}", tx.snr_db),
                format!("{:.0}", tx.dev_hz),
                tx.tones.clone(),
                lines,
            ],
        );
        self.tx_rows.truncate(ROWS_MAX);
        out.decodes.push(d);
    }

    fn tables(&self, out: &mut RxOutput) {
        let cols = |c: &[&str]| c.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        out.tables.push(TableOut {
            key: "multitone_tx".into(),
            title: "Transmissions (unverified)".into(),
            columns: cols(&[
                "start s",
                "duration s",
                "kind",
                "SNR dB",
                "deviation Hz",
                "tones",
                "spectral lines",
            ]),
            rows: self.tx_rows.clone(),
        });
        let mut tones = self.tones.clone();
        tones.sort_by_key(|t| std::cmp::Reverse(t.count));
        out.tables.push(TableOut {
            key: "multitone_tones".into(),
            title: "Tones heard".into(),
            columns: cols(&["Hz", "count", "total s", "last s"]),
            rows: tones
                .iter()
                .map(|t| {
                    vec![
                        format!("{:.1}", t.hz),
                        t.count.to_string(),
                        format!("{:.2}", t.total_sec),
                        format!("{:.2}", t.last_sec),
                    ]
                })
                .collect(),
        });
        out.tables.push(TableOut {
            key: "multitone_bursts".into(),
            title: "FSK data (unverified)".into(),
            columns: cols(&[
                "start s",
                "duration s",
                "type",
                "baud",
                "standard",
                "bits",
                "valid words",
                "best run",
                "0x605A",
                "hex",
            ]),
            rows: self.burst_rows.clone(),
        });
    }

    pub fn status(&self) -> RxStatus {
        let signal = self.sig_hold > 0;
        RxStatus {
            locked: signal || self.now() - self.last_end < 2.0,
            level_db: self.level,
            snr_db: signal.then_some(self.snr_ema as f32),
            text: if self.tx_total == 0 {
                format!(
                    "Multitone: listening, level {:.1} dBFS (detector only: the format is not public)",
                    self.level
                )
            } else {
                format!(
                    "Multitone: {} transmissions, last: {}{}; BCH words {} valid / {} not (unverified)",
                    self.tx_total,
                    self.last_kind,
                    if self.burst_total > 0 {
                        ", FSK data seen"
                    } else {
                        ""
                    },
                    self.words_ok,
                    self.words_bad
                )
            },
            decodes: self.tx_total,
        }
    }
}
