// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The PSK demodulator mode (experimental), a port of core/src/pskdsp/pskdsp_rx.cpp: a general BPSK / QPSK / OQPSK / 8PSK
//! demodulator with a blind analyser, for PSK signals of any symbol rate the channel holds.
//!
//! The last seconds of the span are kept, and while nothing is locked the analyser looks at them twice a second: the signal
//! nearest the dial, its symbol rate, order, pulse shape and carrier (a narrow signal in a wide span is zoomed in on and looked at
//! over a longer time). Once it locks, a channel is cut around the carrier at about six samples per symbol and demodulated
//! continuously, starting from the analysed block so a burst is not lost; the carrier is followed through the Doppler of a pass.
//! The bits go through the chosen differential decoding / descrambler and a sync-word hunt; with a sync word, the bits between
//! two sync words are listed as a frame. When the constellation stays bad for a few seconds the receiver searches again.
//! Checked only against generated signals, as the C++ was.

use crate::pskd::*;
use onair_core::{
    Complex32 as Cf, Decode, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut,
};
use std::f64::consts::PI;

pub const ID: &str = "psk_demodulator_experimental";
/// The receiver's input rate (the span is 200 kHz of it).
pub const RATE: f64 = 250e3;

#[derive(Clone, Debug)]
pub struct Settings {
    pub order: Order,
    /// 0: found by the analyser.
    pub baud: f64,
    /// -2 automatic, -1 rectangular, 0..1 RRC.
    pub alpha: f64,
    /// 0: automatic (200 kHz or 80 % of the rate).
    pub span_hz: f64,
    pub snap: bool,
    pub diff: Diff,
    pub scr: Scrambler,
    pub sync: String,
    pub invert: bool,
    pub follow: bool,
}

impl Default for Settings {
    fn default() -> Self {
        Settings {
            order: Order::Auto,
            baud: 0.0,
            alpha: -2.0,
            span_hz: 0.0,
            snap: true,
            diff: Diff::None,
            scr: Scrambler::None,
            sync: "1ACFFC1D".into(),
            invert: false,
            follow: true,
        }
    }
}

/// A window of the newest samples.
#[derive(Default)]
struct Hist {
    v: Vec<Cf>,
    cap: usize,
}

impl Hist {
    fn push(&mut self, x: &[Cf]) {
        self.v.extend_from_slice(x);
        if self.cap > 0 && self.v.len() > self.cap + self.cap / 4 {
            let d = self.v.len() - self.cap;
            self.v.drain(..d);
        }
    }
    fn tail(&self) -> &[Cf] {
        let n = if self.cap > 0 {
            self.v.len().min(self.cap)
        } else {
            self.v.len()
        };
        &self.v[self.v.len() - n..]
    }
    fn clear(&mut self) {
        self.v.clear();
    }
}

pub struct PskReceiver {
    rate: f64,
    cfg: Settings,
    sync_bits: Bits,
    front: Option<Channeliser>,
    front_rate: f64,
    span: f64,
    hist_f: Hist,
    zoom_on: bool,
    zoom_misses: u32,
    zoom: Channeliser,
    zoom_rate: f64,
    zoom_offset: f64,
    zoom_pass: f64,
    hist_z: Hist,
    locked: bool,
    via_zoom: bool,
    chan: Channeliser,
    demod: Demod,
    bitdec: BitDecoder,
    order: Order,
    baud: f64,
    bad_checks: u32,
    n_in: u64,
    next_analyse: u64,
    next_track: u64,
    power: f64,
    n_power: u64,
    level_db: f32,
    next_tab: f64,
    // results
    state: u8,
    status: String,
    cfo_hz: f64,
    ebn0_db: f64,
    evm: f64,
    analyses: u64,
    last: Option<Analysis>,
    symbols: u64,
    bits_total: u64,
    syncs: u64,
    tail: Bits,
    frame: Option<Bits>,
    frames: u64,
    events: Vec<Decode>,
    budget: f64,
    budget_t: f64,
    s_f: Vec<Cf>,
    s_z: Vec<Cf>,
    s_c: Vec<Cf>,
}

impl PskReceiver {
    pub fn new(rate: f64) -> Self {
        Self::with(rate, Settings::default())
    }

    pub fn with(rate: f64, cfg: Settings) -> Self {
        let rate = if rate.is_finite() && rate > 0.0 {
            rate
        } else {
            RATE
        };
        let span = if cfg.span_hz > 0.0 {
            cfg.span_hz.min(rate * 0.9)
        } else {
            (200e3f64).min(rate * 0.8)
        };
        let front = (span < 0.75 * rate).then(|| Channeliser::new(rate, 0.0, span, 0.0));
        let front_rate = front.as_ref().map_or(rate, |f| f.out_rate());
        let sync_bits = parse_bits_or_hex(&cfg.sync);
        PskReceiver {
            rate,
            sync_bits,
            front,
            front_rate,
            span,
            hist_f: Hist {
                v: Vec::new(),
                cap: (2.0 * front_rate).min(2.5e6) as usize,
            },
            zoom_on: false,
            zoom_misses: 0,
            zoom: Channeliser::default(),
            zoom_rate: 0.0,
            zoom_offset: 0.0,
            zoom_pass: 0.0,
            hist_z: Hist::default(),
            locked: false,
            via_zoom: false,
            chan: Channeliser::default(),
            demod: Demod::default(),
            bitdec: BitDecoder::default(),
            order: Order::Bpsk,
            baud: 0.0,
            bad_checks: 0,
            n_in: 0,
            next_analyse: (0.4 * rate) as u64,
            next_track: 0,
            power: 0.0,
            n_power: 0,
            level_db: -200.0,
            next_tab: 0.0,
            state: 0,
            status: "searching for a signal".into(),
            cfo_hz: 0.0,
            ebn0_db: 0.0,
            evm: 0.0,
            analyses: 0,
            last: None,
            symbols: 0,
            bits_total: 0,
            syncs: 0,
            tail: Bits::new(),
            frame: None,
            frames: 0,
            events: Vec::new(),
            budget: 20.0,
            budget_t: 0.0,
            s_f: Vec::new(),
            s_z: Vec::new(),
            s_c: Vec::new(),
            cfg,
        }
    }

    pub fn locked(&self) -> bool {
        self.locked
    }
    pub fn order(&self) -> Order {
        self.order
    }
    pub fn baud(&self) -> f64 {
        self.baud
    }
    pub fn cfo_hz(&self) -> f64 {
        self.cfo_hz
    }
    pub fn syncs(&self) -> u64 {
        self.syncs
    }
    pub fn analysis(&self) -> Option<&Analysis> {
        self.last.as_ref()
    }

    fn now(&self) -> f64 {
        self.n_in as f64 / self.rate
    }

    fn unlock(&mut self, say: bool) {
        if self.locked && say {
            self.events
                .push(Decode::new(ModeId(ID), "Lock lost: searching again").field("event", "lost"));
        }
        if self.locked && self.via_zoom {
            self.zoom_on = false;
            self.hist_z.clear();
        }
        self.locked = false;
        self.via_zoom = false;
        self.bad_checks = 0;
        self.state = 0;
        self.frame = None;
    }

    fn options(&self, max_sec: f64, near_max: f64, band: f64) -> AnalyseOptions {
        AnalyseOptions {
            band_hz: band,
            force_order: self.cfg.order,
            force_baud: self.cfg.baud,
            force_alpha: self.cfg.alpha,
            snap_standard: self.cfg.snap,
            near_centre: true,
            near_max_hz: near_max,
            max_seconds: max_sec,
        }
    }

    fn analyse_now(&mut self) {
        if self.locked {
            return;
        }
        if self.zoom_on {
            let z = self.hist_z.tail();
            if (z.len() as f64) < 0.5 * self.zoom_rate {
                return;
            }
            let a = analyse(
                z,
                self.zoom_rate,
                &self.options(30.0, (0.25 * self.zoom_pass).max(200.0), self.zoom_pass),
            );
            self.analyses += 1;
            self.status = a.status.clone();
            if a.signal {
                self.cfo_hz = self.zoom_offset + a.carrier.offset_hz;
            }
            if a.locked {
                let c = a.carrier_hz;
                self.lock_on(a, c, true);
                return;
            }
            self.state = a.signal as u8;
            if !a.signal {
                self.zoom_misses += 1;
                if self.zoom_misses >= 4 {
                    self.zoom_on = false;
                    self.hist_z.clear();
                }
            }
            self.last = Some(a);
            return;
        }
        let f = self.hist_f.tail();
        if (f.len() as f64) < 0.25 * self.front_rate {
            return;
        }
        let a = analyse(
            f,
            self.front_rate,
            &self.options(2.0, self.span / 2.0, self.span),
        );
        self.analyses += 1;
        self.status = a.status.clone();
        if !a.signal {
            self.state = 0;
            self.last = Some(a);
            return;
        }
        self.state = 1;
        self.cfo_hz = a.carrier.offset_hz;
        if a.locked {
            let c = a.carrier_hz;
            self.lock_on(a, c, false);
            return;
        }
        let w = a
            .carrier
            .occ_hz
            .max(a.carrier.bw10_hz)
            .max(a.carrier.bw3_hz * 1.5);
        if w < self.span / 6.0 || !a.rate_found {
            let pass = (w * 2.5).max(a.carrier.bw3_hz * 4.0).max(400.0);
            if pass < self.front_rate * 0.5 {
                self.zoom_offset = a.carrier.offset_hz;
                self.zoom = Channeliser::new(self.front_rate, self.zoom_offset, pass, 0.0);
                self.zoom_pass = pass;
                self.zoom_rate = self.zoom.out_rate();
                self.hist_z = Hist {
                    v: Vec::new(),
                    cap: (30.0 * self.zoom_rate).min(4e6) as usize,
                };
                let mut z = Vec::new();
                let f = self.hist_f.tail().to_vec();
                self.zoom.process(&f, &mut z);
                self.hist_z.push(&z);
                self.zoom_on = true;
                self.zoom_misses = 0;
                log::debug!(
                    "PSK: narrow signal at {:+.1} Hz: zooming in ({pass:.0} Hz wide channel)",
                    self.zoom_offset
                );
            }
        }
        self.last = Some(a);
    }

    fn lock_on(&mut self, a: Analysis, carrier: f64, from_zoom: bool) {
        self.order = a.order;
        self.baud = a.baud;
        self.via_zoom = from_zoom;
        let carrier_front = if from_zoom { self.zoom_offset } else { 0.0 } + carrier;
        let occ = if a.rect {
            2.4 * self.baud
        } else {
            (1.0 + a.alpha) * self.baud * 1.25
        };
        let in_rate = if from_zoom {
            self.zoom_rate
        } else {
            self.front_rate
        };
        self.chan = Channeliser::new(in_rate, carrier, occ.max(self.baud * 1.3), 6.0 * self.baud);
        self.demod = Demod::new(DemodConfig {
            order: self.order,
            sps: self.chan.out_rate() / self.baud,
            alpha: if a.rect { 0.0 } else { a.alpha },
            ..Default::default()
        });
        self.bitdec = BitDecoder::new(
            self.order,
            BitOptions {
                diff: self.cfg.diff,
                scr: self.cfg.scr,
                sync: self.sync_bits.clone(),
                invert: self.cfg.invert,
                auto_ambiguity: true,
                ..Default::default()
            },
        );
        self.tail.clear();
        self.frame = None;
        self.locked = true;
        self.bad_checks = 0;
        self.evm = a.evm;
        self.ebn0_db = a.ebn0_db;
        self.state = 2;
        self.cfo_hz = carrier_front;
        self.events.push(
            Decode::new(
                ModeId(ID),
                format!(
                    "Locked: {} {:.2} Bd ({}) at {:+.1} Hz, Eb/N0 about {:.1} dB",
                    self.order.name(),
                    self.baud,
                    a.shape,
                    carrier_front,
                    a.ebn0_db
                ),
            )
            .field("event", "lock")
            .field("order", self.order.name())
            .field("baud", format!("{:.0}", self.baud))
            .field("shape", &a.shape),
        );
        let h = if from_zoom {
            self.hist_z.tail().to_vec()
        } else {
            self.hist_f.tail().to_vec()
        };
        let mut y = Vec::new();
        self.chan.process(&h, &mut y);
        self.demodulate(&y);
        if from_zoom {
            self.hist_z.clear();
        } else {
            self.zoom_on = false;
            self.hist_z.clear();
        }
        self.last = Some(a);
    }

    fn demodulate(&mut self, y: &[Cf]) {
        let mut syms = Vec::new();
        self.demod.process(y, &mut syms);
        if syms.is_empty() {
            return;
        }
        self.symbols += syms.len() as u64;
        let mut nb = Bits::new();
        self.bitdec.push(&syms, &mut nb);
        self.add_bits(&nb);
    }

    fn add_bits(&mut self, nb: &[u8]) {
        if nb.is_empty() {
            return;
        }
        self.bits_total += nb.len() as u64;
        if self.sync_bits.is_empty() {
            return;
        }
        let mut want = self.sync_bits.clone();
        if self.cfg.invert {
            want.iter_mut().for_each(|v| *v ^= 1);
        }
        let l = want.len();
        let mut w = std::mem::take(&mut self.tail);
        let old = w.len();
        w.extend_from_slice(nb);
        let mut from = old;
        for at in find_sync(&w, &want, l / 12) {
            if at <= old {
                continue;
            }
            // the bits before this sync word close the frame in progress
            if let Some(mut f) = self.frame.take() {
                let end = at - l;
                if end > from {
                    f.extend_from_slice(&w[from..end]);
                }
                if end < from {
                    f.truncate(f.len().saturating_sub(from - end));
                }
                self.emit_frame(f);
            }
            self.syncs += 1;
            self.frame = Some(Bits::new());
            from = at;
        }
        if let Some(f) = self.frame.as_mut() {
            f.extend_from_slice(&w[from.max(old)..]);
            if f.len() > 1 << 16 {
                let f = self.frame.take().unwrap_or_default();
                self.emit_frame(f);
            }
        }
        let keep = w.len().min(l.saturating_sub(1));
        self.tail = w[w.len() - keep..].to_vec();
    }

    fn emit_frame(&mut self, f: Bits) {
        if f.len() < 8 {
            return;
        }
        self.frames += 1;
        let now = self.now();
        self.budget = (self.budget + (now - self.budget_t) * 20.0).min(20.0);
        self.budget_t = now;
        if self.budget < 1.0 {
            return;
        }
        self.budget -= 1.0;
        let bytes = pack_bits(&f[..f.len() / 8 * 8]);
        let hex: String = bytes.iter().map(|b| format!("{b:02X}")).collect();
        let ascii: String = bytes
            .iter()
            .map(|&b| {
                if (32..127).contains(&b) {
                    b as char
                } else {
                    '.'
                }
            })
            .collect();
        let shown = &hex[..hex.len().min(64)];
        self.events.push(
            Decode::new(
                ModeId(ID),
                format!(
                    "Frame {}: {} bytes, {shown}{}",
                    self.frames,
                    bytes.len(),
                    if hex.len() > 64 { "..." } else { "" }
                ),
            )
            .field("frame", self.frames)
            .field("bits", f.len())
            .field("hex", &hex)
            .field("ascii", &ascii),
        );
    }

    fn track(&mut self) {
        if !self.locked {
            return;
        }
        let st = self.demod.stats();
        self.evm = st.evm;
        let mer = if st.evm > 0.0 {
            -20.0 * st.evm.log10()
        } else {
            60.0
        };
        self.ebn0_db = mer - 10.0 * (self.order.bits() as f64).log10();
        let f_hz = st.freq * self.chan.out_rate() / (2.0 * PI);
        self.cfo_hz =
            if self.via_zoom { self.zoom_offset } else { 0.0 } + self.chan.offset() + f_hz;
        if self.cfg.follow && f_hz.abs() > 0.01 * self.baud {
            let off = self.chan.offset() + f_hz;
            self.chan.set_offset(off);
            self.demod.add_freq(-st.freq);
        }
        if self.cfg.follow && self.via_zoom && self.chan.offset().abs() > 0.2 * self.zoom_pass {
            self.zoom_offset += self.chan.offset();
            self.zoom.set_offset(self.zoom_offset);
            self.chan.set_offset(0.0);
        }
        if st.symbols > 200 && st.evm > 1.4 * lock_evm(self.order) {
            self.bad_checks += 1;
        } else {
            self.bad_checks = 0;
        }
        let need = (400.0 / self.baud.max(1.0) / 0.1).max(20.0);
        if self.bad_checks as f64 > need {
            self.unlock(true);
            self.next_analyse = self.n_in;
            self.status = "signal lost, searching".into();
        }
    }

    fn chunk(&mut self, x: &[Cf]) {
        for v in x {
            if v.re.is_finite() && v.im.is_finite() {
                self.power += v.norm_sqr() as f64;
            }
        }
        self.n_power += x.len() as u64;
        self.s_f.clear();
        match &mut self.front {
            Some(f) => f.process(x, &mut self.s_f),
            None => self.s_f.extend(x.iter().map(|v| {
                if v.re.is_finite() && v.im.is_finite() {
                    *v
                } else {
                    Cf::default()
                }
            })),
        }
        let sf = std::mem::take(&mut self.s_f);
        self.hist_f.push(&sf);
        self.s_z.clear();
        if self.zoom_on {
            self.zoom.process(&sf, &mut self.s_z);
            if !self.locked {
                let z = std::mem::take(&mut self.s_z);
                self.hist_z.push(&z);
                self.s_z = z;
            }
        }
        if self.locked {
            self.s_c.clear();
            let src = if self.via_zoom {
                std::mem::take(&mut self.s_z)
            } else {
                sf.clone()
            };
            let mut c = std::mem::take(&mut self.s_c);
            self.chan.process(&src, &mut c);
            self.demodulate(&c);
            self.s_c = c;
            if self.via_zoom {
                self.s_z = src;
            }
        }
        self.s_f = sf;
        self.n_in += x.len() as u64;
        if self.locked && self.n_in >= self.next_track {
            self.next_track = self.n_in + (0.1 * self.rate) as u64;
            self.track();
        }
        if !self.locked && self.n_in >= self.next_analyse {
            self.next_analyse = self.n_in + (0.5 * self.rate) as u64;
            self.analyse_now();
        }
    }

    fn tables(&self, out: &mut RxOutput) {
        let Some(a) = &self.last else { return };
        let mut rows = vec![
            vec!["status".into(), self.status.clone()],
            vec!["carrier".into(), format!("{:+.1} Hz", self.cfo_hz)],
            vec![
                "-3 dB / 99 % width".into(),
                format!("{:.1} / {:.1} Hz", a.carrier.bw3_hz, a.carrier.occ_hz),
            ],
            vec![
                "lines".into(),
                format!(
                    "|x|^2 {:.1} dB, x^2 {:.1}, x^4 {:.1}, x^8 {:.1}",
                    a.line_env, a.line2, a.line4, a.line8
                ),
            ],
        ];
        if a.rate_found {
            rows.push(vec![
                "symbol rate".into(),
                format!(
                    "{:.2} Bd{}",
                    a.baud,
                    if a.baud_snapped { " (standard)" } else { "" }
                ),
            ]);
            rows.push(vec![
                "order".into(),
                format!("{} ({:.0} % sure)", a.order.name(), 100.0 * a.order_conf),
            ]);
            rows.push(vec!["pulse".into(), a.shape.clone()]);
            rows.push(vec![
                "Doppler".into(),
                format!("{:+.2} Hz/s", a.doppler_hz_per_sec),
            ]);
        }
        if self.locked {
            rows.push(vec![
                "EVM / Eb/N0".into(),
                format!("{:.0} % / {:.1} dB", 100.0 * self.evm, self.ebn0_db),
            ]);
            rows.push(vec![
                "symbols / bits".into(),
                format!("{} / {}", self.symbols, self.bits_total),
            ]);
            rows.push(vec!["sync words".into(), self.syncs.to_string()]);
            rows.push(vec![
                "phase ambiguity".into(),
                if self.bitdec.resolved() && !self.sync_bits.is_empty() {
                    format!(
                        "rotation {}, {}",
                        self.bitdec.rotation(),
                        if self.bitdec.conj() {
                            "inverted"
                        } else {
                            "upright"
                        }
                    )
                } else {
                    "not resolved".into()
                },
            ]);
        }
        out.tables.push(TableOut {
            key: "analysis".into(),
            title: "PSK analysis".into(),
            columns: vec!["item".into(), "value".into()],
            rows,
        });
        if !a.rates.is_empty() {
            out.tables.push(TableOut {
                key: "rates".into(),
                title: "Symbol rate candidates".into(),
                columns: vec!["Bd".into(), "confidence".into(), "from".into()],
                rows: a
                    .rates
                    .iter()
                    .take(5)
                    .map(|r| {
                        vec![
                            format!("{:.2}", r.baud),
                            format!("{:.2}", r.conf),
                            r.how.into(),
                        ]
                    })
                    .collect(),
            });
        }
    }
}

impl Receiver for PskReceiver {
    fn mode(&self) -> ModeId {
        ModeId(ID)
    }

    fn process(&mut self, iq: &[Cf], out: &mut RxOutput) {
        let analyses = self.analyses;
        let mut at = 0;
        while at < iq.len() {
            // chunks end at the analysis and tracking points: the same results for any block size
            let next = if self.locked {
                self.next_track
            } else {
                self.next_analyse
            };
            let left = next.saturating_sub(self.n_in).max(1) as usize;
            let c = (iq.len() - at).min(left).min(16384);
            self.chunk(&iq[at..at + c]);
            at += c;
        }
        if self.n_power > 0 {
            self.level_db = (10.0 * (self.power / self.n_power as f64 + 1e-20).log10()) as f32;
            self.power = 0.0;
            self.n_power = 0;
        }
        out.decodes.append(&mut self.events);
        if self.analyses != analyses || self.now() >= self.next_tab {
            self.next_tab = self.now() + 1.0;
            self.tables(out);
        }
    }

    fn status(&self) -> RxStatus {
        let text = match self.state {
            2 => format!(
                "PSK: {} {:.0} Bd, Eb/N0 {:.0} dB, {}",
                self.order.name(),
                self.baud,
                self.ebn0_db,
                if self.syncs > 0 {
                    format!("{} sync words", self.syncs)
                } else {
                    "locked".into()
                }
            ),
            1 => "PSK: signal found, analysing".into(),
            _ => "PSK: searching".into(),
        };
        RxStatus {
            locked: self.locked,
            level_db: self.level_db,
            snr_db: self
                .locked
                .then_some((self.ebn0_db + 10.0 * (self.order.bits() as f64).log10()) as f32),
            text,
            decodes: self.syncs,
        }
    }

    fn reset(&mut self) {
        let cfg = self.cfg.clone();
        *self = PskReceiver::with(self.rate, cfg);
    }

    fn params(&self) -> Vec<Param> {
        let c = &self.cfg;
        let order = match c.order {
            Order::Auto => "auto",
            o => o.name(),
        };
        let alpha = if c.alpha == -2.0 {
            "auto".to_string()
        } else if c.alpha == -1.0 {
            "rectangular".to_string()
        } else {
            format!("{:.2}", c.alpha)
        };
        vec![
            Param::choice(
                "order",
                "Modulation",
                order,
                &["auto", "BPSK", "QPSK", "OQPSK", "8PSK"],
            ),
            Param::float("baud", "Symbol rate (0: find it)", c.baud, 0.0, 5e6),
            Param::choice(
                "alpha",
                "Pulse shape",
                &alpha,
                &[
                    "auto",
                    "rectangular",
                    "0.20",
                    "0.25",
                    "0.35",
                    "0.50",
                    "0.80",
                ],
            ),
            Param::float(
                "span_khz",
                "Search span kHz (0: automatic)",
                c.span_hz / 1e3,
                0.0,
                10_000.0,
            ),
            Param::bool("snap", "Snap to standard rates", c.snap),
            Param::choice(
                "diff",
                "Differential",
                ["none", "DPSK", "NRZ-M", "NRZ-S"][c.diff as usize],
                &["none", "DPSK", "NRZ-M", "NRZ-S"],
            ),
            Param::choice(
                "scrambler",
                "Descrambler",
                ["none", "G3RUH", "CCSDS"][c.scr as usize],
                &["none", "G3RUH", "CCSDS"],
            ),
            Param::choice(
                "sync",
                "Sync word (bits or hex)",
                &c.sync,
                &["1ACFFC1D", "7E", ""],
            ),
            Param::bool("invert", "Invert bits", c.invert),
            Param::bool("follow", "Follow the Doppler", c.follow),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let bad = || Error::Format(format!("\"{value}\": not valid for {key}"));
        let v = value.trim();
        let mut c = self.cfg.clone();
        let flag = || match v {
            "true" | "1" | "on" => Ok(true),
            "false" | "0" | "off" => Ok(false),
            _ => Err(bad()),
        };
        match key {
            "order" => {
                c.order = match v {
                    "auto" => Order::Auto,
                    "BPSK" => Order::Bpsk,
                    "QPSK" => Order::Qpsk,
                    "OQPSK" => Order::Oqpsk,
                    "8PSK" => Order::Psk8,
                    _ => return Err(bad()),
                }
            }
            "baud" => {
                let b: f64 = v.parse().map_err(|_| bad())?;
                if !(0.0..=5e6).contains(&b) {
                    return Err(bad());
                }
                c.baud = b;
            }
            "alpha" => {
                c.alpha = match v {
                    "auto" => -2.0,
                    "rectangular" => -1.0,
                    _ => v
                        .parse::<f64>()
                        .ok()
                        .filter(|a| (0.0..=1.0).contains(a))
                        .ok_or_else(bad)?,
                }
            }
            "span_khz" => {
                let s: f64 = v.parse().map_err(|_| bad())?;
                if !(0.0..=1e4).contains(&s) {
                    return Err(bad());
                }
                c.span_hz = if s > 0.0 { (s * 1e3).max(100.0) } else { 0.0 };
            }
            "snap" => c.snap = flag()?,
            "diff" => {
                c.diff = match v {
                    "none" => Diff::None,
                    "DPSK" => Diff::Dpsk,
                    "NRZ-M" => Diff::NrzM,
                    "NRZ-S" => Diff::NrzS,
                    _ => return Err(bad()),
                }
            }
            "scrambler" => {
                c.scr = match v {
                    "none" => Scrambler::None,
                    "G3RUH" => Scrambler::G3ruh,
                    "CCSDS" => Scrambler::Ccsds,
                    _ => return Err(bad()),
                }
            }
            "sync" => {
                if !v.is_empty() && parse_bits_or_hex(v).is_empty() || v.len() > 256 {
                    return Err(bad());
                }
                c.sync = v.to_string();
            }
            "invert" => c.invert = flag()?,
            "follow" => c.follow = flag()?,
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        *self = PskReceiver::with(self.rate, c);
        Ok(())
    }
}

// ------------------------------------------------------------------ test signal

#[derive(Clone, Debug)]
pub struct PskGenCfg {
    pub order: Order,
    pub baud: f64,
    /// <= 0: rectangular.
    pub alpha: f64,
    pub diff: Diff,
    pub scr: Scrambler,
    /// Es/N0 in the symbol rate's bandwidth.
    pub snr_db: f64,
    pub cfo_hz: f64,
    /// Hz/s, a ramp from -60 s to +60 s and again.
    pub doppler: f64,
    pub clock_ppm: f64,
}

impl Default for PskGenCfg {
    fn default() -> Self {
        PskGenCfg {
            order: Order::Bpsk,
            baud: 1200.0,
            alpha: 0.35,
            diff: Diff::None,
            scr: Scrambler::None,
            snr_db: 20.0,
            cfo_hz: 0.0,
            doppler: 0.0,
            clock_ppm: 0.0,
        }
    }
}

/// Frames with the sync word 1ACFFC1D and a 960-bit payload, looped (about 3 s), at the dial.
pub struct PskGen {
    fs: f64,
    looped: Vec<Cf>,
    pub payloads: Vec<Bits>,
    step: f64,
    pos: f64,
    cfo: f64,
    dopp: f64,
    ph: f64,
    time: f64,
    sigma: f32,
    rng: onair_mode_wxsat::util::Rng,
}

impl PskGen {
    pub fn new(fs: f64, c: PskGenCfg) -> Self {
        let order = if c.order == Order::Auto {
            Order::Bpsk
        } else {
            c.order
        };
        let baud = if c.baud > 0.0 { c.baud } else { 1200.0 };
        let frames = ((3.0 * baud * order.bits() as f64 / 992.0).ceil() as usize).clamp(4, 4000);
        let g = GenSpec {
            order,
            fs: baud * 8.0,
            baud,
            esn0_db: 300.0,
            alpha: c.alpha.min(1.0),
            diff: c.diff,
            scr: c.scr,
            sync: parse_bits_or_hex("1ACFFC1D"),
            payload_bits: 960,
            frames,
            seed: 7,
            ..Default::default()
        };
        let (mut looped, payloads) = generate(&g);
        let p =
            looped.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / looped.len().max(1) as f64;
        let mut amp = 0.25;
        let mut sig = amp * (fs / baud).sqrt() / 10f64.powf(c.snr_db / 20.0) / 2f64.sqrt();
        if sig * 2f64.sqrt() > 0.3 {
            let s = 0.3 / (sig * 2f64.sqrt());
            amp *= s;
            sig *= s;
        }
        let k = if p > 0.0 {
            (amp / p.sqrt()) as f32
        } else {
            1.0
        };
        looped.iter_mut().for_each(|v| *v *= k);
        PskGen {
            fs,
            looped,
            payloads,
            step: g.fs / fs * (1.0 + c.clock_ppm * 1e-6),
            pos: 0.0,
            cfo: c.cfo_hz,
            dopp: c.doppler,
            ph: 0.0,
            time: 0.0,
            sigma: sig as f32,
            rng: onair_mode_wxsat::util::Rng::new(12345),
        }
    }
}

impl Generator for PskGen {
    fn mode(&self) -> ModeId {
        ModeId(ID)
    }

    fn generate(&mut self, out: &mut [Cf]) {
        let l = self.looped.len();
        for o in out.iter_mut() {
            let k = self.pos as usize;
            let mu = self.pos - k as f64;
            let v4 = [
                self.looped[(k + l - 1) % l],
                self.looped[k % l],
                self.looped[(k + 1) % l],
                self.looped[(k + 2) % l],
            ];
            let mut v = interp_cubic(&v4, mu);
            let f = self.cfo + self.dopp * self.time;
            v *= Cf::new(self.ph.cos() as f32, self.ph.sin() as f32);
            self.ph += 2.0 * PI * f / self.fs;
            if self.ph > PI {
                self.ph -= 2.0 * PI;
            } else if self.ph < -PI {
                self.ph += 2.0 * PI;
            }
            *o = v + self.rng.cgauss(self.sigma);
            self.pos += self.step;
            if self.pos >= l as f64 {
                self.pos -= l as f64;
            }
            self.time += 1.0 / self.fs;
            if self.dopp != 0.0 && self.time > 60.0 {
                self.time = -60.0;
            }
        }
    }
}
