// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! One voice carrier at 48 kHz (a port of `ChannelRx` in `chv_rx.cpp`) and one wireless microphone candidate at 192 kHz
//! (`MicRx`).
//!
//! FM: narrow-FM discriminator (+-5 kHz full scale), 300 - 3000 Hz voice band, optional 750 us de-emphasis, a quieting
//! squelch (voice band power against the noise above 5.5 kHz). AM: envelope over its 40 ms mean. USB / LSB: the sideband
//! selected by a complex filter around the channel frequency. Auto (CB): a constant envelope with a quiet discriminator is FM,
//! a strong carrier line with a varying envelope is AM, no carrier is SSB (the side the energy is on gives USB or LSB).

use super::ffsk::{FsyncDecoder, FsyncMessage, MdcDecoder, MdcPacket};
use super::plan::{Demod, Service};
use super::tones::{SubTone, SubToneReader};
use crate::common::{Bq, CLp, db};
use onair_core::Complex32;
use std::collections::VecDeque;
use std::f64::consts::PI;

pub const RATE: f64 = 48_000.0;
pub const BLOCK: usize = 480;
const LOOK_BLOCKS: usize = 3;
const HANG_FM: i32 = 15;
const HANG_ENV: i32 = 40;
const DEV_HZ: f64 = 5000.0;
const DEEMPH_TAU: f64 = 750e-6;
const DEEMPH_GAIN: f64 = 4.8;
/// A call ends after this long without signal.
const CALL_HANG_S: f64 = 1.0;

/// What a channel tells its owner.
#[derive(Clone, Debug)]
pub enum ChanEvent {
    /// A finished transmission.
    Call {
        start_s: f64,
        dur_s: f64,
        peak_db: f64,
        mean_db: f64,
        demod: Demod,
        tone: SubTone,
    },
    Mdc(MdcPacket),
    Fsync(FsyncMessage),
}

struct Blk {
    a: [f32; BLOCK],
    raw: [f32; BLOCK],
    gate: bool,
}

/// One narrow voice channel.
pub struct ChannelRx {
    svc: Service,
    plan: Demod,
    pub cur: Demod,
    auto_demod: Demod,
    hp300: Bq,
    lp3k: Bq,
    hp55: Bq,
    ehp: Bq,
    elp: Bq,
    sp: CLp,
    ssb_u: CLp,
    ssb_l: CLp,
    a_de: f64,
    de: f64,
    env_mean: f64,
    pub deemph: bool,
    env_only: bool,
    prev: (f64, f64),
    fm_b: [f32; BLOCK],
    am_b: [f32; BLOCK],
    ssb_b: [f32; BLOCK],
    raw_b: [f32; BLOCK],
    sblk: [(f32, f32); BLOCK],
    carrier_s: f64,
    q_inst_prev: f64,
    nb: usize,
    rot_n: usize,
    side: i32,
    pw: f64,
    plo: f64,
    phi: f64,
    qlo: f64,
    qhi: f64,
    sum_abs: f64,
    centroid: f64,
    cv_s: f64,
    centroid_acc: i32,
    votes: i32,
    init: bool,
    pub open: bool,
    first_open: bool,
    finder_active: bool,
    above: i32,
    hang: i32,
    agc_gain: f64,
    blocks: u64,
    pub level_db: f64,
    q: VecDeque<Blk>,
    tone: SubToneReader,
    call_tone: SubTone,
    mdc: Option<MdcDecoder>,
    fsync: Option<FsyncDecoder>,
    /// The squelch setting 0 .. 100.
    pub squelch: i32,
    /// Demodulator override (None: the plan's choice).
    pub demod_override: Option<Demod>,
    // the call log
    call: Option<(f64, f64, f64, f64, u32)>, // start, last active, peak, sum, n
    demod_votes: [u32; 6],
    pub events: Vec<ChanEvent>,
    /// The gated 48 kHz audio of the blocks finished in the last feed.
    pub audio: Vec<f32>,
    sin_tab: Vec<(f64, f64)>,
    dft: Vec<(f32, f32)>,
}

fn demod_idx(d: Demod) -> usize {
    match d {
        Demod::Nfm => 0,
        Demod::Am => 1,
        Demod::Usb => 2,
        Demod::Lsb => 3,
        Demod::Wfm => 4,
        Demod::Auto => 5,
    }
}
const DEMODS: [Demod; 6] = [
    Demod::Nfm,
    Demod::Am,
    Demod::Usb,
    Demod::Lsb,
    Demod::Wfm,
    Demod::Auto,
];

impl ChannelRx {
    pub fn new(svc: Service, chan_bw_hz: f64, plan: Demod) -> ChannelRx {
        let sin_tab = (0..480).map(|n| {
            let ph = 2.0 * PI * 1650.0 / RATE * n as f64;
            (ph.cos(), ph.sin())
        });
        // the table of the 51 lines (-2.5 .. +2.5 kHz, 100 Hz apart) for the carrier share
        let mut dft = Vec::with_capacity(51 * BLOCK);
        for k in 0..51 {
            for n in 0..BLOCK {
                let w = 2.0 * PI * (k as f64 - 25.0) * 100.0 * n as f64 / RATE;
                dft.push((w.cos() as f32, -w.sin() as f32));
            }
        }
        ChannelRx {
            svc,
            plan,
            cur: if plan == Demod::Auto {
                Demod::Nfm
            } else {
                plan
            },
            auto_demod: Demod::Nfm,
            hp300: Bq::new(true, 300.0, RATE, std::f64::consts::FRAC_1_SQRT_2),
            lp3k: Bq::new(false, 3000.0, RATE, std::f64::consts::FRAC_1_SQRT_2),
            hp55: Bq::new(true, 5500.0, RATE, std::f64::consts::FRAC_1_SQRT_2),
            ehp: Bq::new(true, 300.0, RATE, std::f64::consts::FRAC_1_SQRT_2),
            elp: Bq::new(false, 3000.0, RATE, std::f64::consts::FRAC_1_SQRT_2),
            sp: CLp::new(chan_bw_hz.max(3000.0), RATE),
            ssb_u: CLp::new(1350.0, RATE),
            ssb_l: CLp::new(1350.0, RATE),
            a_de: 1.0 - (-1.0 / (RATE * DEEMPH_TAU)).exp(),
            de: 0.0,
            env_mean: 0.01,
            deemph: true,
            env_only: svc == Service::HfVoice,
            prev: (1.0, 0.0),
            fm_b: [0.0; BLOCK],
            am_b: [0.0; BLOCK],
            ssb_b: [0.0; BLOCK],
            raw_b: [0.0; BLOCK],
            sblk: [(0.0, 0.0); BLOCK],
            carrier_s: 0.0,
            q_inst_prev: -30.0,
            nb: 0,
            rot_n: 0,
            side: 1,
            pw: 0.0,
            plo: 0.0,
            phi: 0.0,
            qlo: 0.0,
            qhi: 0.0,
            sum_abs: 0.0,
            centroid: 0.0,
            cv_s: 0.0,
            centroid_acc: 0,
            votes: 0,
            init: false,
            open: false,
            first_open: false,
            finder_active: false,
            above: 0,
            hang: 0,
            agc_gain: 1.0,
            blocks: 0,
            level_db: -200.0,
            q: VecDeque::new(),
            tone: SubToneReader::new(),
            call_tone: SubTone::default(),
            mdc: (svc == Service::Mdc).then(MdcDecoder::new),
            fsync: (svc == Service::Fsync).then(FsyncDecoder::new),
            squelch: 50,
            demod_override: None,
            call: None,
            demod_votes: [0; 6],
            events: Vec::new(),
            audio: Vec::new(),
            sin_tab: sin_tab.collect(),
            dft,
        }
    }

    /// The carrier finder's view of this channel (set before every feed).
    pub fn set_finder(&mut self, active: bool) {
        self.finder_active = active;
    }

    /// The tone heard now (FM channels).
    pub fn tone(&self) -> SubTone {
        self.tone.tone()
    }

    pub fn time_s(&self) -> f64 {
        self.blocks as f64 * BLOCK as f64 / RATE
    }

    /// Feed 48 kHz samples of the channel (centred on the channel frequency).
    pub fn feed(&mut self, x: &[Complex32]) {
        for &s in x {
            let (i, q) = self.sp.run(s.re as f64, s.im as f64);
            let mag2 = i * i + q * q;
            let mag = mag2.sqrt();
            self.pw += mag2;
            self.sum_abs += mag;
            // FM
            let (pi_, pq) = self.prev;
            let (dr, di) = (i * pi_ + q * pq, q * pi_ - i * pq);
            self.prev = (i, q);
            let f = di.atan2(dr) * (RATE / (2.0 * PI));
            let v = f / DEV_HZ;
            self.centroid += f * mag2;
            let lo = self.lp3k.run(self.hp300.run(v));
            let hi = self.hp55.run(v);
            self.plo += lo * lo;
            self.phi += hi * hi;
            self.de += self.a_de * (lo - self.de);
            let fm = (if self.deemph {
                self.de * DEEMPH_GAIN
            } else {
                lo
            }) * 0.5;
            // AM
            self.env_mean += (mag - self.env_mean) * 0.0005;
            let e = if self.env_mean > 1e-9 {
                mag / self.env_mean - 1.0
            } else {
                0.0
            };
            let am = self.elp.run(self.ehp.run(e)) * 0.5;
            // SSB around the channel frequency
            let (rc, rs) = self.sin_tab[self.rot_n];
            self.rot_n = (self.rot_n + 1) % 480;
            let ssb = if self.side >= 0 {
                // shift down by 1650, filter, shift back: the real part
                let (a, b) = self.ssb_u.run(i * rc + q * rs, q * rc - i * rs);
                a * rc - b * rs
            } else {
                let (a, b) = self.ssb_l.run(i * rc - q * rs, q * rc + i * rs);
                a * rc + b * rs
            };
            if self.svc != Service::HfVoice {
                self.tone.push48k(v.clamp(-1.0, 1.0) as f32);
            }
            let n = self.nb;
            self.sblk[n] = (i as f32, q as f32);
            self.fm_b[n] = fm as f32;
            self.am_b[n] = am as f32;
            self.ssb_b[n] = ssb as f32;
            self.raw_b[n] = lo as f32;
            self.nb += 1;
            if self.nb == BLOCK {
                self.block();
                self.nb = 0;
                self.pw = 0.0;
                self.plo = 0.0;
                self.phi = 0.0;
                self.sum_abs = 0.0;
                self.centroid = 0.0;
            }
        }
    }

    /// The share of the block's power (|f| < 2.5 kHz) in its strongest 100 Hz line.
    fn carrier_share(&self) -> f64 {
        let (mut best, mut tot) = (0f64, 0f64);
        for k in 0..51 {
            let t = &self.dft[k * BLOCK..(k + 1) * BLOCK];
            let (mut re, mut im) = (0f32, 0f32);
            for n in 0..BLOCK {
                let (c, sn) = t[n];
                let (x, y) = self.sblk[n];
                re += c * x - sn * y;
                im += c * y + sn * x;
            }
            let p = (re * re + im * im) as f64;
            best = best.max(p);
            tot += p;
        }
        if tot > 0.0 { best / tot } else { 0.0 }
    }

    fn decide(&self) -> Demod {
        match self.demod_override {
            Some(d) if d != Demod::Auto => d,
            _ if self.plan != Demod::Auto => self.plan,
            _ => self.auto_demod,
        }
    }

    fn block(&mut self) {
        let nb = BLOCK as f64;
        let lvl = db(self.pw / nb);
        self.level_db = lvl;
        let (lo, hi) = (self.plo / nb, self.phi / nb);
        if !self.init {
            self.qlo = lo;
            self.qhi = hi;
            self.init = true;
        } else {
            self.qlo += 0.4 * (lo - self.qlo);
            self.qhi += 0.4 * (hi - self.qhi);
        }
        let dead = self.pw / nb < 1e-12;
        let q_smooth = if dead {
            -30.0
        } else {
            10.0 * ((self.qlo + 1e-12) / (self.qhi + 1e-12)).log10()
        };
        let q_inst = 10.0 * ((lo + 1e-12) / (hi + 1e-12)).log10();
        let q_fast = q_inst.min(self.q_inst_prev) - 3.0;
        self.q_inst_prev = q_inst;
        let quiet = q_smooth.max(if dead { -30.0 } else { q_fast });
        let thr = 1.0 + 0.08 * self.squelch.clamp(0, 100) as f64;
        let m1 = self.sum_abs / nb;
        let m2 = self.pw / nb;
        let cv = if m1 > 1e-9 {
            (m2 - m1 * m1).max(0.0).sqrt() / m1
        } else {
            0.0
        };
        self.cv_s += 0.1 * (cv - self.cv_s);
        let auto_on =
            self.plan == Demod::Auto && matches!(self.demod_override, None | Some(Demod::Auto));
        if self.open && self.plan == Demod::Auto {
            self.carrier_s += 0.2 * (self.carrier_share() - self.carrier_s);
        }
        let want = self.decide();
        let env_allowed = auto_on || matches!(want, Demod::Am | Demod::Usb | Demod::Lsb);
        let fm_open = !self.env_only && quiet > thr;
        let mut rose = false;
        let env_sig = env_allowed
            && self.finder_active
            && (self.env_only || self.plan == Demod::Auto || want != Demod::Nfm);
        let sig = if self.open && self.cur == Demod::Nfm && !self.env_only {
            fm_open
        } else {
            fm_open || env_sig
        };
        if !self.open {
            if sig {
                self.above += 1;
                if self.above >= if fm_open { 2 } else { 1 } {
                    self.open = true;
                    rose = true;
                    self.hang = if fm_open { HANG_FM } else { HANG_ENV };
                    self.votes = 0;
                    self.centroid_acc = 0;
                    self.carrier_s = 1.0;
                    if self.plan == Demod::Auto {
                        self.auto_demod = if fm_open { Demod::Nfm } else { Demod::Am };
                    }
                    self.cur = self.decide();
                }
            } else {
                self.above = 0;
            }
        } else if sig {
            self.hang = if fm_open { HANG_FM } else { HANG_ENV };
        } else {
            self.hang -= 1;
            if self.hang <= 0 {
                self.open = false;
                self.above = 0;
            }
        }
        if auto_on && self.open {
            let vote = if quiet > 6.0 && self.cv_s < 0.35 {
                Demod::Nfm
            } else if self.carrier_s < 0.45 {
                if self.centroid_acc >= 0 {
                    Demod::Usb
                } else {
                    Demod::Lsb
                }
            } else {
                Demod::Am
            };
            self.centroid_acc += if self.centroid / self.pw.max(1e-12) > 0.0 {
                1
            } else {
                -1
            };
            self.centroid_acc = self.centroid_acc.clamp(-1000, 1000);
            let ssb = |d: Demod| matches!(d, Demod::Usb | Demod::Lsb);
            if vote == self.auto_demod || (ssb(vote) && ssb(self.auto_demod)) {
                self.votes = 0;
                self.auto_demod = vote;
            } else {
                self.votes += 1;
                if self.votes >= if rose || self.first_open { 1 } else { 6 } {
                    self.auto_demod = vote;
                    self.votes = 0;
                }
            }
            self.first_open = false;
            if ssb(self.auto_demod) {
                self.side = if self.auto_demod == Demod::Usb { 1 } else { -1 };
            }
        }
        if rose {
            self.first_open = true;
        }
        self.cur = self.decide();
        match self.cur {
            Demod::Usb => self.side = 1,
            Demod::Lsb => self.side = -1,
            _ => {}
        }
        self.blocks += 1;
        let now = self.time_s();
        // the call log
        let tn = self.tone.tone();
        if self.open {
            if self.call.is_none() {
                self.call = Some((now - nb / RATE, now, lvl, 0.0, 0));
                self.call_tone = SubTone::default();
                self.demod_votes = [0; 6];
            }
            if let Some(c) = &mut self.call {
                c.1 = now;
                c.2 = c.2.max(lvl);
                c.3 += lvl;
                c.4 += 1;
            }
            self.demod_votes[demod_idx(self.cur)] += 1;
            if tn.any() {
                self.call_tone = tn;
            }
        } else if let Some(c) = self.call
            && now - c.1 >= CALL_HANG_S
        {
            self.finish_call();
        }
        // the audio of the block
        let src = match self.cur {
            Demod::Am => &self.am_b,
            Demod::Usb | Demod::Lsb => &self.ssb_b,
            _ => &self.fm_b,
        };
        let mut g = 1.0;
        if self.cur != Demod::Nfm {
            let pk = src.iter().fold(0f64, |m, v| m.max(v.abs() as f64));
            if pk * self.agc_gain > 0.5 {
                self.agc_gain = 0.5 / pk.max(1e-9);
            } else {
                self.agc_gain =
                    (self.agc_gain * 1.003).min(if self.cur == Demod::Am { 3.0 } else { 4000.0 });
            }
            g = self.agc_gain;
        }
        let mut b = Blk {
            a: [0.0; BLOCK],
            raw: self.raw_b,
            gate: self.open,
        };
        for (o, &v) in b.a.iter_mut().zip(src.iter()) {
            *o = (v as f64 * g).clamp(-1.0, 1.0) as f32;
        }
        if rose {
            for q in &mut self.q {
                q.gate = true;
            }
        }
        self.q.push_back(b);
        if self.q.len() > LOOK_BLOCKS
            && let Some(b) = self.q.pop_front()
        {
            self.emit(&b);
        }
    }

    fn finish_call(&mut self) {
        if let Some((start, last, peak, sum, n)) = self.call.take() {
            let best = (0..6).max_by_key(|&i| self.demod_votes[i]).unwrap_or(0);
            self.events.push(ChanEvent::Call {
                start_s: start,
                dur_s: (last - start).max(0.0),
                peak_db: peak,
                mean_db: if n > 0 { sum / n as f64 } else { peak },
                demod: DEMODS[best],
                tone: self.call_tone,
            });
        }
    }

    fn emit(&mut self, b: &Blk) {
        // the data bursts are read whether the squelch is open or not (their CRC rejects noise): a burst at the very
        // start of a transmission comes before the squelch opens
        if let Some(m) = &mut self.mdc {
            self.events
                .extend(m.feed(&b.raw).into_iter().map(ChanEvent::Mdc));
        }
        if let Some(f) = &mut self.fsync {
            self.events
                .extend(f.feed(&b.raw).into_iter().map(ChanEvent::Fsync));
        }
        if b.gate {
            self.audio.extend_from_slice(&b.a);
        } else {
            self.audio.extend_from_slice(&[0.0; BLOCK]);
        }
    }

    /// The channel goes away (or the stream ended): the open call is closed.
    pub fn close(&mut self) {
        while let Some(b) = self.q.pop_front() {
            self.emit(&b);
        }
        self.finish_call();
    }
}

// ------------------------------------------------------------------------------------------------ microphones

pub const MIC_RATE: f64 = 192_000.0;

/// One wireless microphone candidate: wide FM at 192 kHz; measures the deviation and whether it is analog FM.
pub struct MicRx {
    lp: Bq,
    lp2: Bq,
    narrow: Option<[Bq; 4]>,
    prev: (f64, f64),
    sum_m: f64,
    sum_m2: f64,
    dev_acc: f64,
    pub mean_hz: f64,
    max_pw: f64,
    win: u32,
    cnt: u32,
    dec: u32,
    pub dev_khz: f64,
    pub fm_like: bool,
    pub active: bool,
    pub snr_db: f64,
    /// 48 kHz audio of the last feed.
    pub audio: Vec<f32>,
}

impl MicRx {
    pub fn new(narrow: bool) -> MicRx {
        let n = Bq::new(false, 24000.0, MIC_RATE, std::f64::consts::FRAC_1_SQRT_2);
        MicRx {
            lp: Bq::new(false, 15000.0, MIC_RATE, std::f64::consts::FRAC_1_SQRT_2),
            lp2: Bq::new(false, 15000.0, MIC_RATE, std::f64::consts::FRAC_1_SQRT_2),
            narrow: narrow.then_some([n; 4]),
            prev: (1.0, 0.0),
            sum_m: 0.0,
            sum_m2: 0.0,
            dev_acc: 0.0,
            mean_hz: 0.0,
            max_pw: 0.0,
            win: 0,
            cnt: 0,
            dec: 0,
            dev_khz: 0.0,
            fm_like: false,
            active: false,
            snr_db: 0.0,
            audio: Vec::new(),
        }
    }

    pub fn feed(&mut self, x: &[Complex32]) {
        self.audio.clear();
        for s in x {
            let (mut i, mut q) = (s.re as f64, s.im as f64);
            if let Some(n) = &mut self.narrow {
                let a = n[0].run(i);
                i = n[1].run(a);
                let b = n[2].run(q);
                q = n[3].run(b);
            }
            let mag = (i * i + q * q).sqrt();
            let (pi_, pq) = self.prev;
            let (dr, di) = (i * pi_ + q * pq, q * pi_ - i * pq);
            self.prev = (i, q);
            let f = di.atan2(dr) * (MIC_RATE / (2.0 * PI));
            self.sum_m += mag;
            self.sum_m2 += mag * mag;
            self.cnt += 1;
            self.mean_hz += (f - self.mean_hz) * 2e-5;
            let a = self.lp2.run(self.lp.run(f)) / 75000.0;
            self.dev_acc = self.dev_acc.max(a.abs() * 75000.0);
            self.dec += 1;
            if self.dec == 4 {
                self.dec = 0;
                self.audio.push((a * 3.0).clamp(-1.0, 1.0) as f32);
            }
            if self.cnt == 19200 {
                let m1 = self.sum_m / self.cnt as f64;
                let m2 = self.sum_m2 / self.cnt as f64;
                let cv = if m1 > 1e-9 {
                    (m2 - m1 * m1).max(0.0).sqrt() / m1
                } else {
                    1.0
                };
                self.max_pw = m2.max(self.max_pw * 0.97);
                self.win += 1;
                let sig =
                    self.active && self.snr_db > 6.0 && self.win > 2 && m2 > 0.7 * self.max_pw;
                if sig {
                    self.fm_like = cv < 0.35 && self.dev_acc > 3000.0;
                    let d = self.dev_acc / 1000.0;
                    self.dev_khz = if self.dev_khz == 0.0 {
                        d
                    } else {
                        0.7 * self.dev_khz + 0.3 * d
                    };
                }
                self.sum_m = 0.0;
                self.sum_m2 = 0.0;
                self.cnt = 0;
                self.dev_acc = 0.0;
            }
        }
    }
}
