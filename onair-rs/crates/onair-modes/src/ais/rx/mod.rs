// SPDX-License-Identifier: GPL-3.0-or-later
//! AIS receiver: both AIS channels from one 96 kHz stream centred between them.
//!
//! Port of the front end and burst detector of `core/src/ais/ais_rx.cpp`:
//! per channel, mix to 0 Hz, low-pass and decimate to 48 kHz (5 samples per
//! bit), channel filter; a power detector against a tracked noise floor finds
//! each burst, which is cut out of a ring of samples and decoded offline by
//! [`super::phy::decode_burst`]. Good frames go through the message layer of
//! `onair_proto` (FCS already checked by the HDLC layer, then the message
//! length and MMSI plausibility checks).

use super::phy::{self, WORK_RATE};
use onair_core::{Complex32, Decode, ModeId, Receiver, RxOutput, RxStatus};
use onair_dsp::fir::lowpass_taps;
use onair_dsp::{ComplexFir, FirDecimator, Mixer};
use onair_proto::mmsi::acceptable_ais;
use onair_proto::msg::{Msg, decode_message};
use onair_proto::nmea;
use std::collections::VecDeque;

const IN_RATE: f64 = 96_000.0;
const CHAN_HZ: f64 = 25_000.0;
const KW: usize = 24; // power smoothing: 0.5 ms
const RING: usize = 16_384;
const MAX_BURST: u64 = 7200; // 150 ms
const PRE: u64 = 480;
const POST: u64 = 120;
const BLOCK: usize = 960; // noise blocks of 20 ms
const BLOCKS: usize = 64;
const ON: f64 = 2.0; // burst starts 3 dB above the noise
const END_ABS: f64 = 1.5;
const END_REL: f64 = 0.08;
const LOCK_SAMPLES: u64 = 10 * 48_000;

#[derive(Clone, Copy)]
struct Pending {
    start: u64,
    end: u64,
    decode_at: u64,
}

struct Chan {
    letter: char,
    mixer: Mixer,
    dec: FirDecimator<Complex32>,
    filt: ComplexFir,
    ring: Vec<Complex32>,
    total: u64,
    delay: [f64; KW],
    sum_w: f64,
    blk_sum: f64,
    blk_n: usize,
    blk_taint: bool,
    blocks: VecDeque<f64>,
    nf: f64,
    nf_known: bool,
    active: bool,
    start: u64,
    peak: f64,
    low: u32,
    pend: VecDeque<Pending>,
    bursts: u64,
    good: u64,
}

impl Chan {
    fn new(letter: char, shift: f64, dec_taps: &[f32], chan_taps: &[f32]) -> Self {
        Chan {
            letter,
            mixer: Mixer::new(IN_RATE, shift),
            dec: FirDecimator::with_taps(2, dec_taps.to_vec()),
            filt: ComplexFir::new(chan_taps.to_vec()),
            ring: vec![Complex32::default(); RING],
            total: 0,
            delay: [0.0; KW],
            sum_w: 0.0,
            blk_sum: 0.0,
            blk_n: 0,
            blk_taint: false,
            blocks: VecDeque::with_capacity(BLOCKS + 1),
            nf: 0.0,
            nf_known: false,
            active: false,
            start: 0,
            peak: 0.0,
            low: 0,
            pend: VecDeque::new(),
            bursts: 0,
            good: 0,
        }
    }

    fn reset(&mut self) {
        let shift = self.mixer.shift();
        self.mixer = Mixer::new(IN_RATE, shift);
        self.dec.reset();
        self.filt.reset();
        self.ring.fill(Complex32::default());
        self.total = 0;
        self.delay = [0.0; KW];
        self.sum_w = 0.0;
        self.blk_sum = 0.0;
        self.blk_n = 0;
        self.blk_taint = false;
        self.blocks.clear();
        self.nf = 0.0;
        self.nf_known = false;
        self.active = false;
        self.start = 0;
        self.peak = 0.0;
        self.low = 0;
        self.pend.clear();
        self.bursts = 0;
        self.good = 0;
    }

    /// One channel sample; returns a burst that is ready to decode.
    fn sample(&mut self, x: Complex32) -> Option<Pending> {
        let idx = self.total;
        self.total += 1;
        self.ring[(idx % RING as u64) as usize] = x;
        let p = x.norm_sqr() as f64;
        let dl = &mut self.delay[(idx % KW as u64) as usize];
        self.sum_w += p - *dl;
        *dl = p;
        if idx.is_multiple_of(RING as u64) {
            self.sum_w = self.delay.iter().sum(); // no drift of the running sum
        }
        let s = self.sum_w.max(0.0) / KW as f64;
        self.blk_sum += p;
        self.blk_n += 1;
        if self.active {
            self.blk_taint = true;
        }
        if self.blk_n == BLOCK {
            let mean = self.blk_sum / BLOCK as f64;
            if !self.blk_taint {
                self.blocks.push_back(mean);
                if self.blocks.len() > BLOCKS {
                    self.blocks.pop_front();
                }
                if self.blocks.len() >= 3 {
                    let mut sorted: Vec<f64> = self.blocks.iter().copied().collect();
                    sorted.sort_by(f64::total_cmp);
                    self.nf = (sorted[sorted.len() / 5] * 1.03).max(1e-10);
                    self.nf_known = true;
                }
            }
            self.blk_sum = 0.0;
            self.blk_n = 0;
            self.blk_taint = false;
        }
        if !self.active {
            if self.nf_known && idx >= KW as u64 && s > ON * self.nf {
                self.active = true;
                self.start = idx - KW as u64 / 2;
                self.peak = s;
                self.low = 0;
                self.blk_taint = true;
            }
        } else {
            self.peak = self.peak.max(s);
            let thr = (END_ABS * self.nf).max(END_REL * self.peak);
            if s < thr {
                self.low += 1;
            } else {
                self.low = 0;
            }
            if self.low >= 12 || idx - self.start > MAX_BURST {
                let end = idx - self.low as u64;
                if end > self.start + 100 && self.pend.len() < 16 {
                    self.pend.push_back(Pending {
                        start: self.start,
                        end,
                        decode_at: idx + POST,
                    });
                }
                self.active = false;
            }
        }
        match self.pend.front() {
            Some(p) if p.decode_at <= idx => self.pend.pop_front(),
            _ => None,
        }
    }

    /// The samples of a burst: (segment, core start, core end, SNR dB).
    fn cut(&self, p: Pending) -> Option<(Vec<Complex32>, usize, usize, Option<f32>)> {
        let oldest = self.total.saturating_sub(RING as u64);
        let s0 = p.start.saturating_sub(PRE).max(oldest);
        let e0 = (p.end + POST).min(self.total);
        if e0 <= s0 + 200 {
            return None;
        }
        let seg: Vec<Complex32> = (s0..e0)
            .map(|i| self.ring[(i % RING as u64) as usize])
            .collect();
        let core0 = p.start.saturating_sub(s0) as usize;
        let core1 = (p.end.min(e0) - s0) as usize;
        let a = (core0 + KW).min(seg.len());
        let b = core1.saturating_sub(KW);
        let snr = if b > a + 10 && self.nf_known {
            let pw = seg[a..b].iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / (b - a) as f64;
            let sig = pw - self.nf;
            Some(if sig > 0.0 {
                (10.0 * (sig / self.nf).log10()) as f32
            } else {
                -10.0
            })
        } else {
            None
        };
        Some((seg, core0, core1, snr))
    }
}

/// The AIS receiver.
pub struct AisReceiver {
    ch: [Chan; 2],
    narrow: Vec<f32>,
    tmp: Vec<Complex32>,
    mixed: Vec<Complex32>,
    dec: Vec<Complex32>,
    level_db: f32,
    snr_ema: Option<f32>,
    decodes: u64,
    last_good: Option<u64>,
    nmea_seq: u32,
}

impl AisReceiver {
    pub fn new() -> Self {
        // 96 -> 48 kHz: pass the 9.6 kHz wide channel, reject the other one (50 kHz away)
        let dec_taps = lowpass_taps((20_000.0 / IN_RATE) as f32, (20_000.0 / IN_RATE) as f32);
        // channel filter at 48 kHz: pass 7.5 kHz, stop 15 kHz
        let chan_taps = lowpass_taps((11_250.0 / WORK_RATE) as f32, (7_500.0 / WORK_RATE) as f32);
        AisReceiver {
            ch: [
                Chan::new('A', CHAN_HZ, &dec_taps, &chan_taps),
                Chan::new('B', -CHAN_HZ, &dec_taps, &chan_taps),
            ],
            narrow: phy::narrow_taps(),
            tmp: Vec::new(),
            mixed: Vec::new(),
            dec: Vec::new(),
            level_db: -120.0,
            snr_ema: None,
            decodes: 0,
            last_good: None,
            nmea_seq: 0,
        }
    }

    fn now(&self) -> u64 {
        self.ch[0].total
    }

    fn on_frame(
        &mut self,
        letter: char,
        bits: &[u8],
        snr: Option<f32>,
        cfo: f64,
        out: &mut RxOutput,
    ) -> bool {
        let mut m = Msg::new();
        let decoded = decode_message(bits, &mut m);
        if !acceptable_ais(m.typ, m.valid != 0, m.mmsi, decoded) {
            return false;
        }
        let sentences = to_nmea(bits, letter, self.nmea_seq);
        if sentences.len() > 1 {
            self.nmea_seq = (self.nmea_seq + 1) % 10;
        }
        let mut d = describe(&m, bits).field("channel", letter);
        for s in sentences {
            d = d.field("nmea", s);
        }
        if let Some(s) = snr {
            d = d.field("snr_db", format!("{s:.1}"));
            self.snr_ema = Some(match self.snr_ema {
                Some(e) => 0.85 * e + 0.15 * s,
                None => s,
            });
        }
        d = d.field("cfo_hz", format!("{cfo:.0}"));
        out.decodes.push(d);
        self.decodes += 1;
        true
    }
}

impl Default for AisReceiver {
    fn default() -> Self {
        Self::new()
    }
}

fn text(b: &[u8]) -> String {
    String::from_utf8_lossy(b).trim().to_string()
}

fn ship_type_text(t: i32) -> &'static str {
    match t {
        20..=29 => "wing in ground",
        30 => "fishing",
        31 | 32 => "towing",
        33 => "dredging",
        34 => "diving",
        35 => "military",
        36 => "sailing",
        37 => "pleasure craft",
        40..=49 => "high speed craft",
        50 => "pilot vessel",
        51 => "search and rescue",
        52 => "tug",
        53 => "port tender",
        55 => "law enforcement",
        58 => "medical transport",
        60..=69 => "passenger",
        70..=79 => "cargo",
        80..=89 => "tanker",
        90..=99 => "other",
        _ => "",
    }
}

const NAV_STATUS: [&str; 16] = [
    "under way using engine",
    "at anchor",
    "not under command",
    "restricted manoeuvrability",
    "constrained by draught",
    "moored",
    "aground",
    "engaged in fishing",
    "under way sailing",
    "reserved (HSC)",
    "reserved (WIG)",
    "towing astern",
    "pushing ahead",
    "reserved",
    "AIS-SART",
    "not defined",
];

fn fmt_lat(v: f64) -> String {
    format!("{:.4}{}", v.abs(), if v < 0.0 { 'S' } else { 'N' })
}
fn fmt_lon(v: f64) -> String {
    format!("{:.4}{}", v.abs(), if v < 0.0 { 'W' } else { 'E' })
}

/// The table line and fields of a message.
fn describe(m: &Msg, bits: &[u8]) -> Decode {
    let name = text(&m.name[..(m.name_len as usize).min(m.name.len())]);
    let call = text(&m.callsign[..(m.callsign_len as usize).min(m.callsign.len())]);
    let dest = text(&m.destination[..(m.destination_len as usize).min(m.destination.len())]);
    let mut summary = format!("MMSI {}", m.mmsi);
    let mut d = Decode::new(crate::ais::ID, "");
    match m.typ {
        5 | 19 | 24 if !name.is_empty() || !call.is_empty() || m.ship_type >= 0 => {
            if m.typ == 24 {
                summary += &format!(" static {}", if m.part_no == 0 { "A" } else { "B" });
            } else if m.typ == 5 {
                summary += " static";
            }
            if !name.is_empty() {
                summary += &format!(": name {name}");
            } else {
                summary += ":";
            }
            if !call.is_empty() {
                summary += &format!(" call {call}");
            }
            if m.ship_type > 0 {
                let t = ship_type_text(m.ship_type);
                summary += &format!(
                    " type {}{}",
                    m.ship_type,
                    if t.is_empty() {
                        String::new()
                    } else {
                        format!(" ({t})")
                    }
                );
            }
            if !dest.is_empty() {
                summary += &format!(" to {dest}");
            }
        }
        _ => {}
    }
    if m.has_pos != 0 {
        summary += &format!(" pos {} {}", fmt_lat(m.lat), fmt_lon(m.lon));
        if m.sog >= 0.0 {
            summary += &format!(" {:.1} kn", m.sog);
        }
        if m.cog >= 0.0 {
            summary += &format!(" {:.0} deg", m.cog);
        }
        d = d.at(m.lat, m.lon);
    }
    if matches!(m.typ, 1..=3) && (0..16).contains(&m.nav_status) {
        summary += &format!(" ({})", NAV_STATUS[m.nav_status as usize]);
    }
    if !matches!(m.typ, 1..=3 | 5 | 18 | 19 | 24 | 27)
        || m.has_pos == 0 && !matches!(m.typ, 5 | 19 | 24)
    {
        summary += &format!(" type {}", m.typ);
    }
    d.summary = summary;
    d = d
        .field("type", m.typ)
        .field("mmsi", m.mmsi)
        .field("bits", bits.len());
    if m.has_pos != 0 {
        d = d
            .field("lat", format!("{:.5}", m.lat))
            .field("lon", format!("{:.5}", m.lon));
    }
    if m.sog >= 0.0 {
        d = d.field("sog_kn", format!("{:.1}", m.sog));
    }
    if m.cog >= 0.0 {
        d = d.field("cog_deg", format!("{:.1}", m.cog));
    }
    if m.heading >= 0 {
        d = d.field("heading_deg", m.heading);
    }
    if !name.is_empty() {
        d = d.field("name", name);
    }
    if !call.is_empty() {
        d = d.field("callsign", call);
    }
    if !dest.is_empty() {
        d = d.field("destination", dest);
    }
    if m.ship_type > 0 {
        d = d.field("ship_type", m.ship_type);
    }
    if m.imo != 0 {
        d = d.field("imo", m.imo);
    }
    d
}

/// The !AIVDM sentences of a payload (60 armoured characters per sentence).
pub(crate) fn to_nmea(bits: &[u8], ch: char, seq: u32) -> Vec<String> {
    let mut chars = vec![0u8; bits.len().div_ceil(6)];
    let Some((n, fill)) = nmea::armour(bits, &mut chars) else {
        return Vec::new();
    };
    let all = &chars[..n];
    let cnt = all.len().div_ceil(60).max(1);
    (0..cnt)
        .map(|i| {
            let part = &all[(i * 60).min(all.len())..((i + 1) * 60).min(all.len())];
            let f = if i + 1 == cnt { fill } else { 0 };
            let seq_s = if cnt > 1 {
                (seq % 10).to_string()
            } else {
                String::new()
            };
            let body = format!(
                "AIVDM,{},{},{},{},{},{}",
                cnt,
                i + 1,
                seq_s,
                ch,
                String::from_utf8_lossy(part),
                f
            );
            format!("!{}*{:02X}", body, nmea::checksum(body.as_bytes()))
        })
        .collect()
}

impl Receiver for AisReceiver {
    fn mode(&self) -> ModeId {
        crate::ais::ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        self.tmp.clear();
        self.tmp.extend(iq.iter().map(|&v| {
            if v.re.is_finite() && v.im.is_finite() && v.re.abs() < 1e4 && v.im.abs() < 1e4 {
                v
            } else {
                Complex32::default()
            }
        }));
        let p = self.tmp.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / self.tmp.len() as f64;
        let db = (10.0 * (p + 1e-20).log10()) as f32;
        let a = (iq.len() as f32 / 9600.0).min(1.0);
        self.level_db += a * (db.max(-120.0) - self.level_db);
        for c in 0..2 {
            let mut mixed = std::mem::take(&mut self.mixed);
            let mut dec = std::mem::take(&mut self.dec);
            self.ch[c].mixer.process(&self.tmp, &mut mixed);
            self.ch[c].dec.process(&mixed, &mut dec);
            self.ch[c].filt.process_in_place(&mut dec);
            for &x in &dec {
                if let Some(p) = self.ch[c].sample(x) {
                    self.ch[c].bursts += 1;
                    if let Some((seg, c0, c1, snr)) = self.ch[c].cut(p) {
                        let r = phy::decode_burst(&seg, c0, c1, &self.narrow);
                        let letter = self.ch[c].letter;
                        for f in &r.frames {
                            if self.on_frame(letter, f, snr, r.cfo_hz, out) {
                                self.ch[c].good += 1;
                                self.last_good = Some(self.ch[c].total);
                            }
                        }
                    }
                }
            }
            self.mixed = mixed;
            self.dec = dec;
        }
    }

    fn status(&self) -> RxStatus {
        let now = self.now();
        let locked = self
            .last_good
            .is_some_and(|t| now.saturating_sub(t) < LOCK_SAMPLES);
        let nf = |c: &Chan| {
            if c.nf_known {
                format!("{:.0} dB", 10.0 * c.nf.max(1e-20).log10())
            } else {
                "-".into()
            }
        };
        RxStatus {
            locked,
            level_db: self.level_db,
            snr_db: self.snr_ema,
            text: format!(
                "A: {} bursts, {} good, noise {}; B: {} bursts, {} good, noise {}",
                self.ch[0].bursts,
                self.ch[0].good,
                nf(&self.ch[0]),
                self.ch[1].bursts,
                self.ch[1].good,
                nf(&self.ch[1])
            ),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        for c in &mut self.ch {
            c.reset();
        }
        self.level_db = -120.0;
        self.snr_ema = None;
        self.decodes = 0;
        self.last_good = None;
        self.nmea_seq = 0;
    }
}
