// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! VDL Mode 4 receiver: every channel of a list at once (default: the six European VDL4 channels).
//!
//! Per channel (as the C++ receiver 4.1): mix to baseband, a linear-phase Gaussian channel filter (-3 dB at +-11 kHz) at 8 samples per
//! bit, a one-bit differential detector (the phase turned over one bit, from three neighbouring products), the carrier error taken out
//! as the angle of the summed products over the 24 training bits, a squelch on the in-channel power, the sync hunted at the tail of the
//! stream with up to 6 errors and the best fit within 5 bits, then the alignment refined to the sample over the ramp and the training
//! sequence before the bits are read. A burst heard on a neighbouring channel too counts once, on the channel where it is strongest.

use super::proto::*;
use crate::common::{Channelizer, channels_text, dist_nm, parse_channels, pos_plausible};
use onair_core::{Complex32, Decode, Param, Receiver, Result, RxOutput, RxStatus, TableOut};
use onair_dsp::fir::{Window, lowpass_taps_with};
use std::collections::{HashMap, VecDeque};
use std::f64::consts::PI;

pub const RATE: f64 = 614_400.0;
pub const DEFAULT_CENTER: f64 = 136.85e6;
/// Samples per bit of the demodulator.
const OSR: usize = 8;
/// The channel filter's rate (16 samples per bit).
const FS1: f64 = BIT_RATE * 16.0;
const FIR_HALF: usize = 12;
const FIR_LEN: usize = 2 * FIR_HALF + 1;
const CHAN_F3: f64 = 11_000.0;
/// Line bits kept after the sync.
const BURST_BITS: usize = 480;
const SYNC_SAMPLES: usize = OSR * SYNC_BITS;
const SYNC_ERR: usize = 6;
const LINE_MAX: usize = 4 * OSR * (BURST_BITS + 64);
const MAX_AIRCRAFT: usize = 500;

pub fn europe() -> Vec<f64> {
    vec![
        136.725e6, 136.775e6, 136.825e6, 136.875e6, 136.900e6, 136.975e6,
    ]
}

fn wrap_pi(a: f64) -> f64 {
    (a + PI).rem_euclid(2.0 * PI) - PI
}

struct Chan {
    freq: f64,
    in_band: bool,
    chz: Channelizer,
    buf: Vec<Complex32>,
    hist: [Complex32; 2 * FIR_LEN],
    hpos: usize,
    dec: usize,
    /// Samples at 8 per bit so far.
    n_out: u64,
    line: Vec<f32>,
    /// `line[0]` is sample `line_base` of the stream.
    line_base: u64,
    ch_pwr: f32,
    floor: f32,
    floor_n: u32,
    d8: [Complex32; OSR],
    d8pos: usize,
    z1: Complex32,
    z2: Complex32,
    zr: [Complex32; SYNC_SAMPLES],
    zr_pos: usize,
    z_sum: Complex32,
    z_recalc: u32,
    /// Bursts found and waiting for their data: (line index where the data is in, line index of the sync's end, power at the sync).
    pending: VecDeque<(usize, usize, f32)>,
    cool: usize,
    lock_left: usize,
    best_err: usize,
    best_n: usize,
    lock_pwr: f32,
    bursts: u64,
    good: u64,
    bad: u64,
    level_db: f32,
    last_heard: f64,
}

impl Chan {
    fn new(freq: f64, off: f64, in_band: bool) -> Chan {
        let taps = lowpass_taps_with(
            (24e3 / RATE) as f32,
            (40e3 / RATE) as f32,
            Window::Kaiser { atten_db: 60.0 },
        );
        Chan {
            freq,
            in_band,
            chz: Channelizer::new(RATE, FS1, off, Some(taps)),
            buf: Vec::new(),
            hist: [Complex32::default(); 2 * FIR_LEN],
            hpos: 0,
            dec: 0,
            n_out: 0,
            line: Vec::new(),
            line_base: 0,
            ch_pwr: 0.0,
            floor: 0.0,
            floor_n: 0,
            d8: [Complex32::default(); OSR],
            d8pos: 0,
            z1: Complex32::default(),
            z2: Complex32::default(),
            zr: [Complex32::default(); SYNC_SAMPLES],
            zr_pos: 0,
            z_sum: Complex32::default(),
            z_recalc: 0,
            pending: VecDeque::new(),
            cool: 0,
            lock_left: 0,
            best_err: 99,
            best_n: 0,
            lock_pwr: 0.0,
            bursts: 0,
            good: 0,
            bad: 0,
            level_db: -120.0,
            last_heard: -1e9,
        }
    }
}

/// A good frame as found on a channel.
struct Frame {
    t: f64,
    ch: usize,
    snr: f32,
    level: f32,
    cfo: f64,
    bytes: Vec<u8>,
}

#[derive(Clone, Debug, Default)]
struct Aircraft {
    addr: u32,
    src_type: u32,
    freq: f64,
    msgs: u32,
    last: f64,
    level: f32,
    pos: Option<(f64, f64, f64)>,
    alt_ft: Option<i32>,
    /// The last even and odd CPR reports: (lat, lon, time).
    cpr: [Option<(u32, u32, f64)>; 2],
    rejects: u32,
}

pub struct Vdl4Rx {
    center: f64,
    offset: f64,
    want: Vec<f64>,
    ch: Vec<Chan>,
    taps: [f32; FIR_LEN],
    rebuild: bool,
    samples: u64,
    held: Vec<Frame>,
    aircraft: HashMap<u32, Aircraft>,
    reference: Option<(f64, f64)>,
    expiry: f64,
    next_table: u64,
    decodes: u64,
    last_good: f64,
    last_snr: f32,
}

impl Default for Vdl4Rx {
    fn default() -> Self {
        Self::new()
    }
}

impl Vdl4Rx {
    pub fn new() -> Vdl4Rx {
        // Gaussian, -3 dB at CHAN_F3: sigma_t = sqrt(ln 2) / (2 pi f3)
        let sg = (2f64.ln()).sqrt() / (2.0 * PI * CHAN_F3) * FS1;
        let mut taps = [0f32; FIR_LEN];
        let mut sum = 0.0;
        for (i, t) in taps.iter_mut().enumerate() {
            let x = i as f64 - FIR_HALF as f64;
            let v = (-0.5 * x * x / (sg * sg)).exp();
            *t = v as f32;
            sum += v;
        }
        taps.iter_mut().for_each(|t| *t /= sum as f32);
        let mut r = Vdl4Rx {
            center: DEFAULT_CENTER,
            offset: 0.0,
            want: europe(),
            ch: Vec::new(),
            taps,
            rebuild: true,
            samples: 0,
            held: Vec::new(),
            aircraft: HashMap::new(),
            reference: None,
            expiry: 600.0,
            next_table: 0,
            decodes: 0,
            last_good: -1e9,
            last_snr: 0.0,
        };
        r.setup();
        r
    }

    fn setup(&mut self) {
        self.rebuild = false;
        let tuned = self.center + self.offset;
        self.ch = self
            .want
            .iter()
            .map(|&f| {
                let off = f - tuned;
                Chan::new(f, off, off.abs() < RATE * 0.45 - 12.5e3)
            })
            .collect();
        self.held.clear();
    }

    fn now(&self) -> f64 {
        self.samples as f64 / RATE
    }

    fn run_chan(
        c: &mut Chan,
        idx: usize,
        taps: &[f32; FIR_LEN],
        x: &[Complex32],
        frames: &mut Vec<Frame>,
    ) {
        let mut y = std::mem::take(&mut c.buf);
        c.chz.process(x, &mut y);
        for &d in &y {
            c.hist[c.hpos] = d;
            c.hist[c.hpos + FIR_LEN] = d;
            c.hpos = (c.hpos + 1) % FIR_LEN;
            c.dec += 1;
            if c.dec < 2 {
                continue;
            }
            c.dec = 0;
            let h = &c.hist[c.hpos..c.hpos + FIR_LEN];
            let mut f = Complex32::default();
            for k in 0..FIR_LEN {
                f += h[k] * taps[k];
            }
            if !(f.re.is_finite() && f.im.is_finite()) {
                f = Complex32::default();
                c.hist = [Complex32::default(); 2 * FIR_LEN];
            }
            c.ch_pwr += (f.norm_sqr() - c.ch_pwr) * (1.0 / SYNC_SAMPLES as f32);
            Self::demod_sample(c, idx, f, frames);
            c.n_out += 1;
        }
        c.buf = y;
    }

    fn demod_sample(c: &mut Chan, idx: usize, d: Complex32, frames: &mut Vec<Frame>) {
        let z = d * c.d8[c.d8pos].conj();
        c.d8[c.d8pos] = d;
        c.d8pos = (c.d8pos + 1) % OSR;
        let zs = z + c.z1 + c.z2;
        c.z2 = c.z1;
        c.z1 = z;
        c.line.push(if zs.re == 0.0 && zs.im == 0.0 {
            0.0
        } else {
            zs.im.atan2(zs.re)
        });
        c.z_sum += zs - c.zr[c.zr_pos];
        c.zr[c.zr_pos] = zs;
        c.zr_pos = (c.zr_pos + 1) % SYNC_SAMPLES;
        c.z_recalc += 1;
        if c.z_recalc >= 4096 || !(c.z_sum.re.is_finite() && c.z_sum.im.is_finite()) {
            c.z_recalc = 0;
            c.z_sum = c.zr.iter().sum();
        }
        let chp = c.ch_pwr;
        // the noise floor: the mean of the quiet stretches (slow, and only while the power is under twice it)
        if c.floor_n < 4096 {
            c.floor_n += 1;
            c.floor += (chp - c.floor) / c.floor_n as f32;
        } else {
            // over twice the floor is a burst: the floor only creeps up (15 % a second), whatever the burst's level
            if chp < c.floor {
                c.floor += 0.002 * (chp - c.floor);
            } else if chp < 2.0 * c.floor {
                c.floor += 0.0005 * (chp - c.floor);
            } else {
                c.floor *= 1.000_001;
            }
        }
        if !c.floor.is_finite() {
            c.floor = 0.0;
            c.floor_n = 0;
        }
        let n = c.line.len();
        while let Some(&(at, end, pwr)) = c.pending.front() {
            if n < at {
                break;
            }
            c.pending.pop_front();
            let snr = 10.0 * (pwr / c.floor.max(1e-12)).max(1e-6).log10();
            Self::decode_burst(c, idx, end, pwr, snr, frames);
        }
        // a burst that is waiting holds the hunt back, unless a stronger one starts (a channel's own burst can follow a neighbour's
        // that leaked through the filter)
        let busy = c.pending.iter().map(|p| p.2).fold(0.0f32, f32::max);
        c.cool += 1;
        if c.cool > 2 * OSR
            && n > (SYNC_BITS + 5) * OSR
            && (c.pending.is_empty() || chp > 4.0 * busy)
        {
            // 4 ramp ones then the 24 bit 0101 training sequence ending at the tail
            let th = if c.z_sum.re == 0.0 && c.z_sum.im == 0.0 {
                0.0
            } else {
                (c.z_sum.im as f64).atan2(c.z_sum.re as f64)
            };
            let mut err = 0;
            for j in 0..SYNC_BITS + 4 {
                if err > SYNC_ERR {
                    break;
                }
                let want = if j < SYNC_BITS {
                    SYNC_PATTERN[SYNC_BITS - 1 - j]
                } else {
                    1
                };
                let k = n - 1 - OSR * j;
                err += ((wrap_pi(c.line[k] as f64 - th) > 0.0) as u8 != want) as usize;
            }
            // squelch: noise alone must not start a lock
            if c.lock_left == 0 && err <= SYNC_ERR && chp > 2.5 * c.floor {
                c.lock_left = 5 * OSR;
                c.best_err = 99;
            }
        }
        if c.lock_left > 0 {
            if n > (SYNC_BITS + 5) * OSR {
                let th = if c.z_sum.re == 0.0 && c.z_sum.im == 0.0 {
                    0.0
                } else {
                    (c.z_sum.im as f64).atan2(c.z_sum.re as f64)
                };
                let mut err = 0;
                for j in 0..SYNC_BITS + 4 {
                    let want = if j < SYNC_BITS {
                        SYNC_PATTERN[SYNC_BITS - 1 - j]
                    } else {
                        1
                    };
                    err += ((wrap_pi(c.line[n - 1 - OSR * j] as f64 - th) > 0.0) as u8 != want)
                        as usize;
                }
                if err < c.best_err {
                    c.best_err = err;
                    c.best_n = n - 1;
                    c.lock_pwr = chp;
                }
            }
            c.lock_left -= 1;
            if c.lock_left == 0 {
                if c.pending.len() < 8 {
                    c.pending
                        .push_back((n + OSR + OSR * BURST_BITS, c.best_n, c.lock_pwr));
                }
                c.cool = 0;
            }
        }
        if c.line.len() > LINE_MAX {
            // trim the history, keep what a pending burst needs (the refinement looks back over the ramp, 6 bits before the fit)
            let keep = OSR * (SYNC_BITS + RAMP_BITS + 8);
            let oldest = c
                .pending
                .front()
                .map(|p| p.1)
                .or((c.lock_left > 0).then_some(c.best_n));
            let cut = match oldest {
                Some(e) => (c.line.len() / 2).min(e.saturating_sub(keep)),
                None => c.line.len().saturating_sub(keep + 5 * OSR),
            };
            if cut > 0 {
                c.line.drain(..cut);
                c.line_base += cut as u64;
                c.best_n = c.best_n.saturating_sub(cut);
                for p in c.pending.iter_mut() {
                    p.0 -= cut;
                    p.1 -= cut;
                }
            }
        }
    }

    fn decode_burst(
        c: &mut Chan,
        idx: usize,
        sync_end: usize,
        pwr: f32,
        snr: f32,
        frames: &mut Vec<Frame>,
    ) {
        let mut burst: Vec<u8> = vec![1; RAMP_BITS];
        burst.extend_from_slice(&SYNC_PATTERN);
        // where the training sequence ends, to the sample, within 6 bits either side of the hunter's fit
        let (mut centre, mut thr, mut best) = (sync_end, 0.0, f64::MIN);
        let lo = sync_end
            .saturating_sub(6 * OSR)
            .max(OSR * (SYNC_BITS + RAMP_BITS));
        let hi = (sync_end + 6 * OSR).min(c.line.len().saturating_sub(1 + OSR));
        for e in lo..=hi {
            let (mut cr, mut ci) = (0.0, 0.0);
            for j in 0..SYNC_BITS {
                let a = c.line[e - OSR * j] as f64;
                cr += a.cos();
                ci += a.sin();
            }
            let th = ci.atan2(cr);
            let mut score = 0.0;
            for j in 0..SYNC_BITS {
                let v = wrap_pi(c.line[e - OSR * j] as f64 - th);
                score += if SYNC_PATTERN[SYNC_BITS - 1 - j] != 0 {
                    v
                } else {
                    -v
                };
            }
            for j in 0..RAMP_BITS {
                score += wrap_pi(c.line[e - OSR * (SYNC_BITS + j)] as f64 - th);
            }
            if score > best {
                best = score;
                centre = e;
                thr = th;
            }
        }
        let mut k = centre + OSR;
        while k < c.line.len() && burst.len() < DATA_START_BIT + BURST_BITS {
            burst.push((wrap_pi(c.line[k] as f64 - thr) > 0.0) as u8);
            k += OSR;
        }
        let data = nrzi_decode(&burst[DATA_START_BIT..]);
        let level = 10.0 * pwr.max(1e-12).log10();
        let t = (c.line_base + centre as u64) as f64 / (BIT_RATE * OSR as f64);
        for fr in hdlc_frames(&data) {
            // the shortest burst: the 45 header bits, the FCS
            if fr.len() >= 8 && fcs_ok(&fr) {
                c.good += 1;
                frames.push(Frame {
                    t,
                    ch: idx,
                    snr,
                    level,
                    cfo: thr * BIT_RATE / (2.0 * PI),
                    bytes: fr,
                });
            } else {
                c.bad += 1;
            }
        }
        c.bursts += 1;
        c.level_db = level;
        c.last_heard = t;
    }

    fn handle(&mut self, f: Frame, out: &mut RxOutput) {
        let Some(b) = parse_burst(&f.bytes[..f.bytes.len() - 2]) else {
            return;
        };
        let freq = self.ch[f.ch].freq;
        let addr = b.src & 0xFFFFFF;
        let typ = b.src_type();
        self.last_good = f.t;
        self.last_snr = f.snr;
        let mut d = Decode::new(super::ID, "")
            .field("freq_mhz", format!("{:.3}", freq / 1e6))
            .field("src", format!("{addr:06X}"))
            .field("src_type", addr_type_name(typ))
            .field(
                "burst",
                if b.autonomous {
                    "autonomous"
                } else {
                    "directed"
                },
            )
            .field("msg", msg_id_name(b.msg_id))
            .field("msg_id", b.msg_id.to_string())
            .field("burst_id", b.burst_id.to_string())
            .field("level_db", format!("{:.1}", f.level))
            .field("snr_db", format!("{:.1}", f.snr))
            .field("cfo_hz", format!("{:.0}", f.cfo))
            .field("time_s", format!("{:.4}", f.t));
        let summary;
        if b.msg_id == 1
            && let Some(s) = parse_sync_info(&b.info)
        {
            let pos = self.position(addr, typ, freq, &s, f.t, f.level);
            let mut sm = format!("SYNC {addr:06X} ({})", addr_type_name(typ));
            if let Some(a) = s.alt_ft {
                d = d.field("alt_ft", a.to_string());
                sm += &format!(" {a} ft");
            }
            d = d.field("cpr", if s.odd { "odd" } else { "even" });
            if let Some((la, lo, how)) = pos {
                d = d.field("pos_kind", how).at(la, lo);
                sm += &format!(" {la:.4} {lo:.4}");
            }
            summary = sm;
        } else if b.msg_id == 3 && !b.info.is_empty() {
            let text: String = b
                .info
                .iter()
                .skip(2)
                .filter(|&&c| (32..127).contains(&c))
                .map(|&c| c as char)
                .collect();
            d = d.field("user_hex", crate::common::hex(&b.info));
            if !text.is_empty() {
                d = d.field("user_text", text.clone());
            }
            summary = if text.is_empty() {
                format!(
                    "DLS {addr:06X} {}",
                    crate::common::hex(&b.info[..b.info.len().min(12)])
                )
            } else {
                format!("DLS {addr:06X} \"{text}\"")
            };
            self.touch(addr, typ, freq, f.t, f.level);
        } else {
            summary = format!(
                "{} {addr:06X} {} octets",
                msg_id_name(b.msg_id),
                b.info.len()
            );
            self.touch(addr, typ, freq, f.t, f.level);
        }
        d.summary = summary;
        self.decodes += 1;
        out.decodes.push(d);
    }

    fn touch(
        &mut self,
        addr: u32,
        typ: u32,
        freq: f64,
        t: f64,
        level: f32,
    ) -> Option<&mut Aircraft> {
        if !self.aircraft.contains_key(&addr) && self.aircraft.len() >= MAX_AIRCRAFT {
            return None;
        }
        let a = self.aircraft.entry(addr).or_insert_with(|| Aircraft {
            addr,
            ..Aircraft::default()
        });
        a.src_type = typ;
        a.freq = freq;
        a.msgs += 1;
        a.last = t;
        a.level = level;
        Some(a)
    }

    /// A position from a sync burst: global from an even and an odd report of the last 10 s, else local near the aircraft's last
    /// position (30 min) or the reference; checked against the last position for an impossible speed.
    fn position(
        &mut self,
        addr: u32,
        typ: u32,
        freq: f64,
        s: &SyncInfo,
        t: f64,
        level: f32,
    ) -> Option<(f64, f64, &'static str)> {
        let reference = self.reference;
        let a = self.touch(addr, typ, freq, t, level)?;
        if s.alt_ft.is_some() {
            a.alt_ft = s.alt_ft;
        }
        a.cpr[s.odd as usize] = Some((s.lat_c, s.lon_c, t));
        let other = a.cpr[!s.odd as usize].filter(|o| t - o.2 <= 10.0);
        let mut got = None;
        if let Some(o) = other {
            let (e, od) = if s.odd {
                (o, (s.lat_c, s.lon_c, t))
            } else {
                ((s.lat_c, s.lon_c, t), o)
            };
            got = cpr_decode_global(e.0, e.1, od.0, od.1, s.odd)
                .map(|p| (p.0, p.1, "VDL4 sync CPR (global)"));
        }
        if got.is_none() {
            let near = a
                .pos
                .filter(|p| t - p.2 <= 1800.0)
                .map(|p| (p.0, p.1))
                .or(reference);
            if let Some((rl, ro)) = near {
                got = cpr_decode_local(s.lat_c, s.lon_c, s.odd, rl, ro)
                    .filter(|p| dist_nm(rl, ro, p.0, p.1) < 300.0)
                    .map(|p| (p.0, p.1, "VDL4 sync CPR (local)"));
            }
        }
        let (la, lo, how) = got?;
        if let Some((pl, po, pt)) = a.pos
            && !pos_plausible(pl, po, pt, la, lo, t)
        {
            // two bad decodes in a row are taken as a jump of the aircraft (or of the first fix)
            a.rejects += 1;
            if a.rejects < 3 {
                return None;
            }
        }
        a.rejects = 0;
        a.pos = Some((la, lo, t));
        Some((la, lo, how))
    }

    /// Frames are held for 0.1 s: a burst a neighbouring channel also decodes counts once, on the channel where it is strongest.
    fn flush(&mut self, now: f64, all: bool, out: &mut RxOutput) {
        self.held
            .sort_by(|a, b| a.t.total_cmp(&b.t).then(a.ch.cmp(&b.ch)));
        let mut keep = Vec::new();
        let held = std::mem::take(&mut self.held);
        let mut done = vec![false; held.len()];
        for i in 0..held.len() {
            if done[i] {
                continue;
            }
            if !all && now - held[i].t < 0.1 {
                continue;
            }
            // the copies: the same octets within 0.1 s
            let mut best = i;
            for j in i + 1..held.len() {
                if !done[j] && held[j].bytes == held[i].bytes && (held[j].t - held[i].t).abs() < 0.1
                {
                    done[j] = true;
                    if held[j].level > held[best].level {
                        best = j;
                    }
                }
            }
            done[i] = true;
            keep.push(best);
        }
        let mut rest = Vec::new();
        let mut emit = Vec::new();
        for (i, f) in held.into_iter().enumerate() {
            if keep.contains(&i) {
                emit.push(f);
            } else if !done[i] {
                rest.push(f);
            }
        }
        for f in emit {
            self.handle(f, out);
        }
        self.held = rest;
    }

    fn tables(&mut self, out: &mut RxOutput) {
        let now = self.now();
        let ex = self.expiry;
        self.aircraft.retain(|_, a| now - a.last <= ex);
        let mut v: Vec<&Aircraft> = self.aircraft.values().collect();
        v.sort_by(|a, b| b.last.total_cmp(&a.last));
        let rows = v
            .iter()
            .take(300)
            .map(|a| {
                vec![
                    format!("{:06X}", a.addr),
                    addr_type_name(a.src_type).to_string(),
                    format!("{:.3}", a.freq / 1e6),
                    a.pos.map(|p| format!("{:.4}", p.0)).unwrap_or_default(),
                    a.pos.map(|p| format!("{:.4}", p.1)).unwrap_or_default(),
                    a.alt_ft.map(|x| x.to_string()).unwrap_or_default(),
                    a.msgs.to_string(),
                    format!("{:.1}", a.level),
                    format!("{:.0}", now - a.last),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "vdl4_aircraft".into(),
            title: "VDL4 stations".into(),
            columns: [
                "Address", "Type", "MHz", "Lat", "Lon", "Alt ft", "Msgs", "dB", "Age s",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
        let rows = self
            .ch
            .iter()
            .map(|c| {
                vec![
                    format!("{:.3}", c.freq / 1e6),
                    if c.in_band {
                        "yes"
                    } else {
                        "outside the capture"
                    }
                    .to_string(),
                    format!("{:.1}", 10.0 * c.floor.max(1e-12).log10()),
                    c.bursts.to_string(),
                    c.good.to_string(),
                    c.bad.to_string(),
                    if now - c.last_heard < 2.0 {
                        "active".into()
                    } else {
                        String::new()
                    },
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "vdl4_channels".into(),
            title: "VDL4 channels".into(),
            columns: [
                "MHz",
                "In capture",
                "Noise dB",
                "Bursts",
                "Good",
                "Bad",
                "State",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
    }
}

impl Receiver for Vdl4Rx {
    fn mode(&self) -> onair_core::ModeId {
        super::ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if self.rebuild {
            self.setup();
        }
        for chunk in iq.chunks(32768) {
            let mut frames = Vec::new();
            let taps = self.taps;
            for (i, c) in self.ch.iter_mut().enumerate().filter(|(_, c)| c.in_band) {
                Self::run_chan(c, i, &taps, chunk, &mut frames);
            }
            self.samples += chunk.len() as u64;
            self.held.extend(frames);
            if self.held.len() > 256 {
                let n = self.held.len() - 256;
                self.held.drain(..n);
            }
            // a frame is final once every channel has passed 0.1 s beyond it
            let now = self
                .ch
                .iter()
                .filter(|c| c.in_band)
                .map(|c| c.n_out as f64 / (BIT_RATE * OSR as f64))
                .fold(f64::MAX, f64::min);
            if now < f64::MAX {
                self.flush(now, false, out);
            }
            if self.samples >= self.next_table {
                self.next_table = self.samples + RATE as u64;
                self.tables(out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let inb = self.ch.iter().filter(|c| c.in_band).count();
        RxStatus {
            locked: self.now() - self.last_good < 30.0,
            level_db: self
                .ch
                .iter()
                .filter(|c| c.floor > 0.0)
                .map(|c| 10.0 * c.floor.log10())
                .fold(-120.0, f32::max),
            snr_db: (self.decodes > 0).then_some(self.last_snr),
            text: format!(
                "{inb} of {} channels in the capture, {} stations, {} good, {} bad",
                self.ch.len(),
                self.aircraft.len(),
                self.ch.iter().map(|c| c.good).sum::<u64>(),
                self.ch.iter().map(|c| c.bad).sum::<u64>()
            ),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.rebuild = true;
        self.samples = 0;
        self.next_table = 0;
        self.last_good = -1e9;
        self.aircraft.clear();
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::text(
                "channels",
                "Channels (MHz, or europe)",
                &channels_text(&self.want),
            ),
            Param::text(
                "reference",
                "Receiver position \"lat, lon\" (for the first fix of an aircraft)",
                &self
                    .reference
                    .map(|(a, b)| format!("{a}, {b}"))
                    .unwrap_or_default(),
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let v = value.trim();
        let bad = |w: &str| Err(onair_core::Error::Format(format!("\"{value}\": {w}")));
        match key {
            "channels" => {
                let w = if v.eq_ignore_ascii_case("europe") {
                    europe()
                } else {
                    match parse_channels(v, 117.975, 137.0) {
                        Some(w) => w,
                        None => return bad("a list of frequencies between 118 and 137 MHz"),
                    }
                };
                if w != self.want {
                    self.want = w;
                    self.rebuild = true;
                }
            }
            "reference" => {
                if v.is_empty() {
                    self.reference = None;
                } else {
                    let p: Vec<f64> = v
                        .split([',', ' '])
                        .filter(|s| !s.is_empty())
                        .filter_map(|s| s.parse().ok())
                        .collect();
                    match p[..] {
                        [la, lo] if la.abs() <= 90.0 && lo.abs() <= 180.0 => {
                            self.reference = Some((la, lo))
                        }
                        _ => return bad("latitude, longitude in degrees"),
                    }
                }
            }
            _ => {
                return Err(onair_core::Error::Unsupported(format!(
                    "no setting \"{key}\""
                )));
            }
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: onair_core::Hz, offset: onair_core::Hz) {
        if center.is_finite()
            && offset.is_finite()
            && (center != self.center || offset != self.offset)
        {
            self.center = center;
            self.offset = offset;
            self.rebuild = true;
        }
    }
}
