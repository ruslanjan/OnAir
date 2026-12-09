// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! PACTOR-I monitor receiver (port of core/src/pactor/pactor_rx.cpp). Experimental, receive only.
//!
//! Complex baseband at 12 kHz (the dial at 0 Hz) becomes 8 kHz upper sideband audio. A 4096-point spectrum every
//! 2048 samples looks for two tones 200 Hz apart (anywhere 150 .. 3600 Hz); a stable pair is locked. The energy of
//! the two tones every millisecond gives the bursts. Every burst is walked from its start: at each position a packet
//! (100 baud, 96 bits, or 200 baud, 192 bits; timing offsets of +-30 ms in 1 ms steps; both tone polarities) is
//! accepted when its CRC-16 passes; otherwise a 12-bit control signal (CS1 .. CS4, one bit error allowed) is accepted
//! when the rest of the burst is a packet or nothing. Packets that fail are kept as soft bits and added to the next
//! copy (memory ARQ). Identical packets are marked as repeats.

use super::proto::{self, Packet};
use num_complex::Complex64 as Cd;
use onair_core::{Complex32, Decode, ModeId, Receiver, RxOutput, RxStatus, TableOut};
use onair_mode_fldigi::common::UsbFront;
use onair_mode_hfutil::common::{clean, level_db, push_text};
use rustfft::{Fft, FftPlanner};
use std::f64::consts::PI;
use std::sync::Arc;

pub const ID: ModeId = ModeId("pactor_i");
pub const RATE: f64 = 12_000.0;

const FS: f64 = 8000.0;
const RING_N: usize = 1 << 16;
const MASK: i64 = RING_N as i64 - 1;
const FFT_N: usize = 4096;
const FFT_HOP: i64 = 2048;
const HOP: i64 = 8;
const BIT_SLOW: i64 = 80;
const BIT_FAST: i64 = 40;
const PKT_SAMPLES: i64 = 7680;
const CS_SAMPLES: i64 = 960;
const SEARCH: i64 = 30;
const FRAMES_MAX: usize = 300;
const STATIONS_MAX: usize = 60;

fn looks_like_call(t: &str) -> bool {
    let b = t.as_bytes();
    if b.len() < 4 || b.len() > 8 {
        return false;
    }
    let mut i = 0;
    let mut pre = 0;
    while i < b.len() && (b[i].is_ascii_uppercase() || b[i].is_ascii_digit()) && pre < 3 {
        if b[i].is_ascii_digit() && pre > 0 {
            break;
        }
        i += 1;
        pre += 1;
    }
    if i == 0 || i >= b.len() || !b[i].is_ascii_digit() {
        return false;
    }
    i += 1;
    let mut suf = 0;
    while i < b.len() && b[i].is_ascii_uppercase() {
        i += 1;
        suf += 1;
    }
    i == b.len() && (1..=3).contains(&suf)
}

#[derive(Clone, Debug, Default)]
struct FrameLog {
    time_sec: f64,
    kind: String,
    baud: u32,
    header: Option<u8>,
    count: Option<u8>,
    huffman: bool,
    break_in: bool,
    crc_ok: bool,
    mem_arq: bool,
    repeat: bool,
    fec: bool,
    inverted: bool,
    sender: u8,
    text: String,
    hex: String,
    snr_db: f32,
}

#[derive(Clone, Debug)]
struct Station {
    call: String,
    count: u64,
    how: &'static str,
}

struct PktHit {
    p: Packet,
    pos: i64,
    fast: bool,
    inverted: bool,
    snr: f32,
}

#[derive(Default)]
struct CsHit {
    n: usize,
    dist: u32,
    pos: i64,
    inverted: bool,
}

pub struct Pactor1Receiver {
    usb: UsbFront,
    aud: Vec<f32>,
    fft: Arc<dyn Fft<f64>>,
    ring: Vec<f32>,
    win: Vec<f64>,
    na: i64,
    level: f32,
    // tone pair
    locked: bool,
    lock_low: f64,
    cand_low: f64,
    cand_cnt: u32,
    last_activity: i64,
    last_snr: f32,
    // envelope
    oh: Cd,
    ol: Cd,
    wh: Cd,
    wl: Cd,
    zh: Cd,
    zl: Cd,
    hist_h: [Cd; 4],
    hist_l: [Cd; 4],
    hist_n: usize,
    floor_e: f64,
    collect: Option<Vec<f64>>,
    on: bool,
    burst_start: i64,
    last_on: i64,
    off_cnt: u32,
    // region prefix sums
    r0: i64,
    ph: Vec<Cd>,
    pl: Vec<Cd>,
    // results
    frames: Vec<FrameLog>,
    stations: Vec<Station>,
    ok_pk: u64,
    bad_pk: u64,
    cs_count: u64,
    mem_saves: u64,
    repeats: u64,
    changeovers: u64,
    connects: u64,
    fec_mode: bool,
    sender: u8,
    last_text_sender: u8,
    last_frame_sec: f64,
    have_last: bool,
    last_key: Vec<u8>,
    last_pkt_time: f64,
    cs_since_last: bool,
    no_cs_run: u32,
    bad_soft: Vec<f32>,
    bad_time: f64,
    // pending output
    out_decodes: Vec<Decode>,
    out_text: String,
    changed: bool,
}

impl Default for Pactor1Receiver {
    fn default() -> Self {
        Self::new()
    }
}

impl Pactor1Receiver {
    pub fn new() -> Self {
        Pactor1Receiver {
            usb: UsbFront::new(),
            aud: Vec::new(),
            fft: FftPlanner::new().plan_fft_forward(FFT_N),
            ring: vec![0.0; RING_N],
            win: (0..FFT_N)
                .map(|i| 0.5 - 0.5 * (2.0 * PI * i as f64 / FFT_N as f64).cos())
                .collect(),
            na: 0,
            level: -200.0,
            locked: false,
            lock_low: 0.0,
            cand_low: 0.0,
            cand_cnt: 0,
            last_activity: 0,
            last_snr: 0.0,
            oh: Cd::new(1.0, 0.0),
            ol: Cd::new(1.0, 0.0),
            wh: Cd::new(1.0, 0.0),
            wl: Cd::new(1.0, 0.0),
            zh: Cd::default(),
            zl: Cd::default(),
            hist_h: [Cd::default(); 4],
            hist_l: [Cd::default(); 4],
            hist_n: 0,
            floor_e: 1.0,
            collect: None,
            on: false,
            burst_start: 0,
            last_on: 0,
            off_cnt: 0,
            r0: 0,
            ph: Vec::new(),
            pl: Vec::new(),
            frames: Vec::new(),
            stations: Vec::new(),
            ok_pk: 0,
            bad_pk: 0,
            cs_count: 0,
            mem_saves: 0,
            repeats: 0,
            changeovers: 0,
            connects: 0,
            fec_mode: false,
            sender: 1,
            last_text_sender: 0,
            last_frame_sec: -1e9,
            have_last: false,
            last_key: Vec::new(),
            last_pkt_time: -1e9,
            cs_since_last: true,
            no_cs_run: 0,
            bad_soft: Vec::new(),
            bad_time: -1e9,
            out_decodes: Vec::new(),
            out_text: String::new(),
            changed: false,
        }
    }

    fn time_of(s: i64) -> f64 {
        s as f64 / FS
    }

    fn audio(&mut self, x: &[f32]) {
        for &v in x {
            self.ring[(self.na & MASK) as usize] = v;
            self.na += 1;
            if self.locked {
                self.env_sample(v, self.na - 1);
            }
            if self.na >= FFT_N as i64 && self.na % FFT_HOP == 0 {
                self.pair_search();
            }
        }
    }

    // ------------------------------------------------------------ the tone pair
    fn pair_search(&mut self) {
        let mut a: Vec<Cd> = (0..FFT_N)
            .map(|i| {
                Cd::new(
                    self.ring[((self.na - FFT_N as i64 + i as i64) & MASK) as usize] as f64
                        * self.win[i],
                    0.0,
                )
            })
            .collect();
        self.fft.process(&mut a);
        let nb = FFT_N / 2;
        let p: Vec<f64> = a[..nb].iter().map(|v| v.norm_sqr()).collect();
        let mut tmp = p[154..1690].to_vec();
        let mid = tmp.len() / 2;
        tmp.select_nth_unstable_by(mid, |x, y| x.total_cmp(y));
        let med = tmp[mid] + 1e-18;
        let bin = FS / FFT_N as f64;
        let dk = (200.0 / bin).round() as usize;
        let mut best = 0.0;
        let (mut bk, mut bk2) = (0usize, 0usize);
        let mut found = false;
        for k in 77..1843 {
            if p[k] < p[k - 1] || p[k] < p[k + 1] || p[k] < 40.0 * med {
                continue;
            }
            let mut k2 = 0;
            let mut p2 = 0.0;
            for j in k + dk - 3..=k + dk + 3 {
                if j >= nb - 1 {
                    break;
                }
                if p[j] >= p[j - 1] && p[j] >= p[j + 1] && p[j] > p2 {
                    p2 = p[j];
                    k2 = j;
                }
            }
            if k2 == 0 || p2 < 40.0 * med {
                continue;
            }
            let sc = p[k].min(p2);
            if sc > best {
                best = sc;
                bk = k;
                bk2 = k2;
                found = true;
            }
        }
        if !found {
            self.cand_cnt = 0;
            if self.locked && self.na - self.last_activity > 8 * FS as i64 && !self.on {
                self.locked = false;
            }
            return;
        }
        let refine = |k: usize| {
            let l0 = (p[k - 1] + 1e-18).ln();
            let l1 = (p[k] + 1e-18).ln();
            let l2 = (p[k + 1] + 1e-18).ln();
            let den = l0 - 2.0 * l1 + l2;
            let d = if den < -1e-9 {
                0.5 * (l0 - l2) / den
            } else {
                0.0
            };
            (k as f64 + d.clamp(-0.5, 0.5)) * bin
        };
        let low = 0.5 * (refine(bk) + refine(bk2)) - 100.0;
        if self.cand_cnt > 0 && (low - self.cand_low).abs() < 6.0 {
            self.cand_cnt += 1;
            self.cand_low = 0.5 * (self.cand_low + low);
        } else {
            self.cand_cnt = 1;
            self.cand_low = low;
        }
        self.last_activity = self.last_activity.max(self.na);
        let sig2 = med / 0.69 / (FFT_N as f64 * 0.375);
        if self.cand_cnt >= 2
            && (!self.locked
                || ((self.cand_low - self.lock_low).abs() > 8.0 && self.cand_cnt >= 3 && !self.on))
        {
            self.lock_pair(self.cand_low, 64.0 * sig2);
        }
        self.last_snr = (10.0 * (best / med).max(1.0).log10()).min(40.0) as f32;
    }

    fn reset_env(&mut self, low: f64, start: i64) {
        self.oh = Cd::from_polar(1.0, -2.0 * PI * (low + 200.0) * start as f64 / FS);
        self.ol = Cd::from_polar(1.0, -2.0 * PI * low * start as f64 / FS);
        self.zh = Cd::default();
        self.zl = Cd::default();
        self.hist_n = 0;
    }

    fn lock_pair(&mut self, low: f64, noise_e: f64) {
        self.locked = true;
        self.lock_low = low;
        self.floor_e = noise_e.max(1e-12);
        self.wl = Cd::from_polar(1.0, -2.0 * PI * low / FS);
        self.wh = Cd::from_polar(1.0, -2.0 * PI * (low + 200.0) / FS);
        let start = ((self.na - 4 * FS as i64).max(0) / HOP) * HOP;
        self.on = false;
        self.off_cnt = 0;
        self.changed = true;
        // first pass: the noise level is the lower quartile of the energies (quartile / 0.38 for two exponentials)
        self.reset_env(low, start);
        self.collect = Some(Vec::new());
        for i in start..self.na {
            self.env_sample(self.ring[(i & MASK) as usize], i);
        }
        if let Some(mut es) = self.collect.take()
            && es.len() > 50
        {
            let q = es.len() / 4;
            es.select_nth_unstable_by(q, |x, y| x.total_cmp(y));
            self.floor_e = (es[q] / 0.38).max(1e-12);
        }
        self.reset_env(low, start);
        for i in start..self.na {
            self.env_sample(self.ring[(i & MASK) as usize], i);
        }
    }

    // ------------------------------------------------------------ bursts
    fn env_sample(&mut self, x: f32, idx: i64) {
        self.zh += self.oh * x as f64;
        self.zl += self.ol * x as f64;
        self.oh *= self.wh;
        self.ol *= self.wl;
        if idx % HOP != HOP - 1 {
            return;
        }
        self.oh /= self.oh.norm();
        self.ol /= self.ol.norm();
        self.hist_h[self.hist_n & 3] = self.zh;
        self.hist_l[self.hist_n & 3] = self.zl;
        self.hist_n += 1;
        self.zh = Cd::default();
        self.zl = Cd::default();
        if self.hist_n < 4 {
            return;
        }
        let e =
            self.hist_h.iter().sum::<Cd>().norm_sqr() + self.hist_l.iter().sum::<Cd>().norm_sqr();
        if let Some(c) = self.collect.as_mut() {
            c.push(e);
            return;
        }
        if !self.on {
            if e < 3.0 * self.floor_e {
                self.floor_e += (e - self.floor_e) * 0.01;
            }
            if e > 6.0 * self.floor_e {
                self.on = true;
                self.burst_start = idx - 32;
                self.last_on = idx;
                self.off_cnt = 0;
            }
        } else if e > 3.0 * self.floor_e {
            self.last_on = idx;
            self.off_cnt = 0;
        } else {
            self.off_cnt += 1;
            if self.off_cnt >= 24 {
                self.on = false;
                self.end_burst(self.burst_start, self.last_on);
            } else if idx - self.burst_start > 6 * FS as i64 {
                self.on = false;
                self.end_burst(self.burst_start, idx);
            }
        }
        if self.on && idx - self.burst_start > 6 * FS as i64 {
            self.on = false;
            self.end_burst(self.burst_start, idx);
        }
    }

    fn end_burst(&mut self, s: i64, e: i64) {
        if e - s < 560 {
            return;
        }
        self.last_activity = self.na;
        self.walk(s.max(0), e);
    }

    // ------------------------------------------------------------ the bits of a region
    fn prefix(&mut self, a: i64, b: i64) {
        self.r0 = a.max(0).max(self.na - RING_N as i64 + 8);
        let r1 = b.min(self.na);
        let l = (r1 - self.r0).max(0) as usize;
        self.ph.clear();
        self.pl.clear();
        self.ph.push(Cd::default());
        self.pl.push(Cd::default());
        let mut ph = Cd::from_polar(
            1.0,
            -2.0 * PI * (self.lock_low + 200.0) * self.r0 as f64 / FS,
        );
        let mut pl = Cd::from_polar(1.0, -2.0 * PI * self.lock_low * self.r0 as f64 / FS);
        for i in 0..l {
            let v = self.ring[((self.r0 + i as i64) & MASK) as usize] as f64;
            let nh = self.ph[i] + ph * v;
            let nl = self.pl[i] + pl * v;
            self.ph.push(nh);
            self.pl.push(nl);
            ph *= self.wh;
            pl *= self.wl;
            if i & 255 == 255 {
                ph /= ph.norm();
                pl /= pl.norm();
            }
        }
    }

    fn inside(&self, a: i64, b: i64) -> bool {
        a >= self.r0 && b < self.r0 + self.ph.len() as i64
    }

    /// Soft value of [a, b): +1 the upper tone, -1 the lower; and the two magnitudes.
    fn soft(&self, a: i64, b: i64) -> (f64, f64, f64) {
        let ia = (a - self.r0) as usize;
        let ib = (b - self.r0) as usize;
        let h = (self.ph[ib] - self.ph[ia]).norm();
        let l = (self.pl[ib] - self.pl[ia]).norm();
        ((h - l) / (h + l + 1e-12), h, l)
    }

    fn offsets() -> impl Iterator<Item = i64> {
        std::iter::once(0).chain((1..=SEARCH).flat_map(|o| [o * HOP, -o * HOP]))
    }

    fn try_packet(&self, pos: i64) -> Option<PktHit> {
        for off in Self::offsets() {
            for sp in 0..2 {
                let (bl, nb) = if sp == 1 {
                    (BIT_FAST, proto::BITS_FAST)
                } else {
                    (BIT_SLOW, proto::BITS_SLOW)
                };
                let a = pos + off;
                if !self.inside(a, a + bl * nb as i64) {
                    continue;
                }
                let mut s = vec![0.0; nb];
                let (mut eon, mut eoff) = (0.0, 0.0);
                for (i, si) in s.iter_mut().enumerate() {
                    let (v, mh, ml) = self.soft(a + i as i64 * bl, a + (i as i64 + 1) * bl);
                    *si = v;
                    eon += mh.max(ml).powi(2);
                    eoff += mh.min(ml).powi(2);
                }
                for pol in 0..2u8 {
                    let bits: Vec<u8> = s.iter().map(|&v| (v > 0.0) as u8 ^ pol).collect();
                    if let Some(r) = proto::packet_parse(&bits)
                        && r.header_err <= 1
                    {
                        return Some(PktHit {
                            p: r.packet,
                            pos: a,
                            fast: sp == 1,
                            inverted: pol == 1,
                            snr: (10.0 * ((eon + 1e-12) / (eoff + 1e-12)).log10()).min(40.0) as f32,
                        });
                    }
                }
            }
        }
        None
    }

    /// Best-guess soft bits of a packet that failed its CRC (see the C++ `bestSoft`).
    fn best_soft(&self, pos: i64, reference: Option<&[f32]>) -> (Vec<f32>, bool) {
        let (mut best_h, mut best_hdr, mut best_conf, mut best_r) = (-1.0, 0.0, 0.0, 0.0);
        let mut out_h = Vec::new();
        let mut out_r = Vec::new();
        for off in Self::offsets() {
            for sp in 0..2 {
                let (bl, nb) = if sp == 1 {
                    (BIT_FAST, proto::BITS_FAST)
                } else {
                    (BIT_SLOW, proto::BITS_SLOW)
                };
                let a = pos + off;
                if !self.inside(a, a + bl * nb as i64) {
                    continue;
                }
                let mut v = vec![0f32; nb];
                let (mut conf, mut hc) = (0.0, 0.0);
                for i in 0..nb {
                    v[i] = self.soft(a + i as i64 * bl, a + (i as i64 + 1) * bl).0 as f32;
                    conf += (v[i] as f64).abs();
                    if i < 8 {
                        hc += if i & 1 == 1 { -1.0 } else { 1.0 } * v[i] as f64;
                    }
                }
                conf /= nb as f64;
                hc = hc.abs() / 8.0;
                if let Some(r) = reference.filter(|r| r.len() == nb) {
                    let rc = (r.iter().zip(&v).map(|(x, y)| (x * y) as f64).sum::<f64>()).abs()
                        / nb as f64;
                    if rc > best_r {
                        best_r = rc;
                        out_r = v.clone();
                    }
                }
                if conf + hc > best_h {
                    best_h = conf + hc;
                    best_hdr = hc;
                    best_conf = conf;
                    out_h = v;
                }
            }
        }
        if best_r > 0.2 {
            return (out_r, true);
        }
        let ok = best_conf > 0.3 && best_hdr > 0.2;
        (out_h, ok)
    }

    fn try_cs(&self, pos: i64) -> Option<CsHit> {
        let mut hit = CsHit {
            dist: 99,
            ..CsHit::default()
        };
        for off in Self::offsets() {
            let a = pos + off;
            if !self.inside(a, a + 12 * BIT_SLOW) {
                continue;
            }
            let s: Vec<f64> = (0..12)
                .map(|i| self.soft(a + i * BIT_SLOW, a + (i + 1) * BIT_SLOW).0)
                .collect();
            for pol in 0..2u8 {
                let b: Vec<u8> = s.iter().map(|&v| (v > 0.0) as u8 ^ pol).collect();
                let (n, d) = proto::cs_match(&b);
                if n > 0 && d < hit.dist {
                    hit = CsHit {
                        n,
                        dist: d,
                        pos: a,
                        inverted: pol == 1,
                    };
                }
            }
        }
        (hit.n > 0 && hit.dist <= 1).then_some(hit)
    }

    // ------------------------------------------------------------ walking a burst
    fn walk(&mut self, s: i64, e: i64) {
        self.prefix(s - 400, e + 600);
        let mut pos = s;
        for _ in 0..12 {
            let rem = e - pos;
            if rem < 720 {
                break;
            }
            if rem >= 6400
                && let Some(hit) = self.try_packet(pos)
            {
                pos = hit.pos + PKT_SAMPLES;
                self.got_packet(hit, false);
                continue;
            }
            if let Some(cs) = self.try_cs(pos) {
                let next = cs.pos + CS_SAMPLES;
                let nrem = e - next;
                // a control signal and a packet in one burst: the packet may be damaged, the control signal is real
                if nrem < 720
                    || (nrem >= 6400 && self.try_packet(next).is_some())
                    || (7300..=8000).contains(&nrem)
                {
                    self.got_cs(&cs);
                    pos = next;
                    continue;
                }
            }
            if rem >= 6800 {
                let reference = (!self.bad_soft.is_empty()).then(|| self.bad_soft.clone());
                let (soft, ok) = self.best_soft(pos, reference.as_deref());
                self.got_bad(pos, ok.then_some(soft));
                pos += PKT_SAMPLES;
                continue;
            }
            break;
        }
    }

    fn add_frame(&mut self, f: FrameLog) {
        self.frames.insert(0, f);
        self.frames.truncate(FRAMES_MAX);
        self.changed = true;
    }

    fn add_station(&mut self, call: &str, how: &'static str) {
        if let Some(st) = self.stations.iter_mut().find(|s| s.call == call) {
            st.count += 1;
            if how.starts_with("called") {
                st.how = how;
            }
            return;
        }
        self.stations.insert(
            0,
            Station {
                call: call.to_owned(),
                count: 1,
                how,
            },
        );
        self.stations.truncate(STATIONS_MAX);
    }

    fn append_text(&mut self, t: &str) {
        if t.is_empty() {
            return;
        }
        if self.last_text_sender != self.sender {
            if self.last_text_sender != 0 {
                self.out_text.push('\n');
            }
            self.out_text.push_str(&format!("[{}] ", self.sender));
            self.last_text_sender = self.sender;
        }
        self.out_text.push_str(t);
    }

    fn got_packet(&mut self, h: PktHit, mem: bool) {
        let ts = Self::time_of(h.pos);
        let st = proto::status_parse(h.p.status);
        let mut f = FrameLog {
            time_sec: ts,
            baud: if h.fast { 200 } else { 100 },
            header: Some(h.p.header),
            count: Some(st.count),
            huffman: st.huffman,
            break_in: st.break_in,
            crc_ok: true,
            mem_arq: mem,
            inverted: h.inverted,
            snr_db: h.snr,
            sender: self.sender,
            hex: h
                .p
                .data
                .iter()
                .map(|b| format!("{b:02X}"))
                .collect::<Vec<_>>()
                .join(" "),
            ..FrameLog::default()
        };
        let mut key = h.p.data.clone();
        key.push(h.p.header);
        key.push(h.p.status);
        let same = self.have_last && key == self.last_key && ts - self.last_pkt_time < 12.0;
        let mut call = None;
        if let Some(c) =
            proto::call_parse(&h.p.data).filter(|_| h.p.header == proto::HEADER_A && !h.fast)
        {
            f.kind = if st.qrt { "QRT" } else { "connect" }.into();
            f.text = c.clone();
            if !same {
                self.connects += 1;
                self.add_station(&c, "called in a connect packet");
            }
            call = Some(c);
        } else {
            f.kind = if st.qrt { "QRT" } else { "data" }.into();
            f.text = if st.huffman {
                proto::huff_decode(&proto::bytes_to_bits(&h.p.data))
                    .trim_end()
                    .to_owned()
            } else {
                proto::ascii_text(&h.p.data)
                    .trim_end_matches([' ', '\0'])
                    .to_owned()
            };
        }
        if same {
            f.repeat = true;
            self.repeats += 1;
            f.fec = !self.cs_since_last;
        } else {
            if f.kind == "data" {
                self.append_text(&f.text.clone());
                let mut tok = String::new();
                for c in f.text.chars().chain(std::iter::once(' ')) {
                    if c.is_ascii_uppercase() || c.is_ascii_digit() {
                        tok.push(c);
                    } else {
                        if looks_like_call(&tok) {
                            self.add_station(&tok.clone(), "named in text");
                        }
                        tok.clear();
                    }
                }
            }
            let summary = match &call {
                Some(c) if !st.qrt => format!("connect: calling {c}"),
                _ if st.qrt => format!("QRT from station {}", self.sender),
                _ => format!("[{}] {}", self.sender, f.text),
            };
            self.out_decodes.push(
                Decode::new(ID, summary)
                    .field("kind", &f.kind)
                    .field("baud", f.baud)
                    .field("header", format!("{:02X}", h.p.header))
                    .field("count", st.count)
                    .field("huffman", st.huffman)
                    .field("break_in", st.break_in)
                    .field("qrt", st.qrt)
                    .field("sender", self.sender)
                    .field("memory_arq", mem)
                    .field("text", &f.text)
                    .field("call", call.as_deref().unwrap_or(""))
                    .field("data_hex", &f.hex)
                    .field("snr_db", format!("{:.1}", h.snr)),
            );
        }
        if !self.cs_since_last {
            self.no_cs_run += 1;
            if self.no_cs_run >= 3 {
                self.fec_mode = true;
            }
        } else {
            self.no_cs_run = 0;
        }
        self.ok_pk += 1;
        self.have_last = true;
        self.last_key = key;
        self.last_pkt_time = ts;
        self.cs_since_last = false;
        self.last_frame_sec = ts;
        self.bad_soft.clear();
        self.add_frame(f);
    }

    fn got_cs(&mut self, c: &CsHit) {
        const MEAN: [&str; 4] = ["acknowledge", "reject / busy", "changeover", "speed change"];
        let ts = Self::time_of(c.pos);
        let mut f = FrameLog {
            time_sec: ts,
            baud: 100,
            kind: format!("CS{}", c.n),
            crc_ok: c.dist == 0,
            inverted: c.inverted,
            sender: self.sender,
            text: MEAN[c.n - 1].to_owned(),
            ..FrameLog::default()
        };
        if c.n == 3 {
            self.changeovers += 1;
            self.sender = if self.sender == 1 { 2 } else { 1 };
            f.text.push_str(" (the other side sends next)");
        }
        self.cs_count += 1;
        self.cs_since_last = true;
        self.fec_mode = false;
        self.no_cs_run = 0;
        self.last_frame_sec = ts;
        self.add_frame(f);
    }

    fn got_bad(&mut self, pos: i64, soft: Option<Vec<f32>>) {
        let ts = Self::time_of(pos);
        let fast = soft.as_ref().is_some_and(|s| s.len() == proto::BITS_FAST);
        if let Some(s) = soft.as_ref()
            && !self.bad_soft.is_empty()
            && self.bad_soft.len() == s.len()
            && ts - self.bad_time < 8.0
        {
            let corr: f32 = (0..8).map(|i| self.bad_soft[i] * s[i]).sum();
            // the header decides how the two copies line up (the polarity swaps every cycle); both ways, the CRC decides
            let mut keep = Vec::new();
            for pass in 0..2 {
                let sg = if (pass == 0) == (corr > 0.0) {
                    1.0
                } else {
                    -1.0
                };
                let c: Vec<f32> = self
                    .bad_soft
                    .iter()
                    .zip(s)
                    .map(|(a, b)| a + sg * b)
                    .collect();
                for pol in 0..2u8 {
                    let bits: Vec<u8> = c.iter().map(|&v| (v > 0.0) as u8 ^ pol).collect();
                    if let Some(r) = proto::packet_parse(&bits)
                        && r.header_err <= 1
                    {
                        self.mem_saves += 1;
                        self.bad_time = -1e9;
                        self.got_packet(
                            PktHit {
                                p: r.packet,
                                pos,
                                fast: c.len() == proto::BITS_FAST,
                                inverted: false,
                                snr: 0.0,
                            },
                            true,
                        );
                        return;
                    }
                }
                if pass == 0 {
                    keep = c;
                }
            }
            self.bad_soft = keep;
            self.bad_time = ts;
        } else if let Some(s) = soft {
            self.bad_soft = s;
            self.bad_time = ts;
        } else {
            self.bad_soft.clear();
        }
        self.bad_pk += 1;
        let f = FrameLog {
            time_sec: ts,
            kind: "bad packet".into(),
            baud: if fast { 200 } else { 100 },
            sender: self.sender,
            ..FrameLog::default()
        };
        self.add_frame(f);
    }

    fn tables(&self, out: &mut RxOutput) {
        let rows = self
            .frames
            .iter()
            .map(|f| {
                let mut flags = Vec::new();
                if f.huffman {
                    flags.push("Huffman");
                }
                if f.break_in {
                    flags.push("break-in");
                }
                if f.mem_arq {
                    flags.push("memory ARQ");
                }
                if f.repeat {
                    flags.push(if f.fec { "FEC repeat" } else { "repeat" });
                }
                if f.inverted {
                    flags.push("inverted");
                }
                if !f.crc_ok && f.kind.starts_with("CS") {
                    flags.push("1 bit error");
                }
                vec![
                    format!("{:.2}", f.time_sec),
                    f.kind.clone(),
                    f.baud.to_string(),
                    f.header.map(|h| format!("{h:02X}")).unwrap_or_default(),
                    f.count.map(|c| c.to_string()).unwrap_or_default(),
                    f.sender.to_string(),
                    flags.join(", "),
                    f.text.clone(),
                    f.hex.clone(),
                    if f.kind.starts_with("CS") || f.kind == "bad packet" {
                        String::new()
                    } else {
                        format!("{:.1}", f.snr_db)
                    },
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "frames".into(),
            title: "PACTOR-I packets and control signals (newest first)".into(),
            columns: [
                "time s", "kind", "baud", "header", "count", "station", "flags", "text", "data",
                "SNR dB",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
        out.tables.push(TableOut {
            key: "stations".into(),
            title: "Stations".into(),
            columns: ["call", "count", "how"]
                .iter()
                .map(|s| s.to_string())
                .collect(),
            rows: self
                .stations
                .iter()
                .map(|s| vec![s.call.clone(), s.count.to_string(), s.how.to_owned()])
                .collect(),
        });
    }

    fn summary(&self) -> String {
        if self.ok_pk > 0 {
            format!(
                "PACTOR-I: {} packets, {}, {} control signals, {} memory ARQ, {} changeovers",
                self.ok_pk,
                if self.fec_mode {
                    "unproto / FEC"
                } else {
                    "ARQ"
                },
                self.cs_count,
                self.mem_saves,
                self.changeovers
            )
        } else if self.locked {
            format!(
                "PACTOR-I: tone pair {:.0} / {:.0} Hz, no packet yet",
                self.lock_low,
                self.lock_low + 200.0
            )
        } else {
            "PACTOR-I: no signal".into()
        }
    }
}

impl Receiver for Pactor1Receiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if !iq.is_empty() {
            self.level = level_db(iq);
        }
        let mut aud = std::mem::take(&mut self.aud);
        for chunk in iq.chunks(4096) {
            let c: Vec<Complex32> = chunk.iter().map(|v| clean(*v)).collect();
            aud.clear();
            self.usb.process(&c, &mut aud);
            self.audio(&aud);
        }
        self.aud = aud;
        out.decodes.append(&mut self.out_decodes);
        if !self.out_text.is_empty() {
            push_text(out, "rx", &std::mem::take(&mut self.out_text));
        }
        if self.changed {
            self.changed = false;
            self.tables(out);
        }
    }

    fn status(&self) -> RxStatus {
        let secs = self.na as f64 / FS;
        RxStatus {
            locked: secs - self.last_frame_sec < 30.0,
            level_db: self.level,
            snr_db: self.locked.then_some(self.last_snr),
            text: self.summary(),
            decodes: self.ok_pk,
        }
    }

    fn reset(&mut self) {
        // after a retune: the frames, stations and counters stay
        let keep = std::mem::take(self);
        *self = Pactor1Receiver {
            frames: keep.frames,
            stations: keep.stations,
            ok_pk: keep.ok_pk,
            bad_pk: keep.bad_pk,
            cs_count: keep.cs_count,
            mem_saves: keep.mem_saves,
            repeats: keep.repeats,
            changeovers: keep.changeovers,
            connects: keep.connects,
            ..Pactor1Receiver::new()
        };
    }
}
