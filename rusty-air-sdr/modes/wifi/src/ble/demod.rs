// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The LE 1M PHY demodulator (GFSK, BT 0.5, h 0.5, 1 Msym/s) of the Bluetooth LE modes, at 4 Msps (4 samples per bit). Port of the
//! demodulator of core/src/ble/ble_rx.cpp:
//!
//! low-pass (650 kHz), FM discriminator, smoothing over a bit; each of the four sample phases slices bits against a 40-bit running
//! mean and looks for an access address (one bit error allowed). The phase with the widest eye over the access address is taken, a
//! three-term model of the bit levels (DC, the bit, its neighbours' spill) is fitted on the preamble and access address, and a 4-state
//! Viterbi over that model reads the PDU. The caller dewhitens and checks the CRC (`Validate`); a good packet blocks the search until
//! its end. Several access addresses can be searched at once (the advertising one, and the periodic / isochronous ones of Auracast).

use rusty_air_sdr_core::Complex32;
use std::collections::VecDeque;

const SPS: i64 = 4;
const OUT: f64 = 4e6;
const MEAN: usize = 160;
pub const MAX_BYTES: usize = super::proto::MAX_PDU + 3;
const NEED: i64 = (MAX_BYTES as i64 * 8 + 2) * SPS + 8;
const HIST: i64 = 40 * SPS + 16;

/// What a candidate looks like to the caller: the raw (still whitened) bytes after the access address.
pub struct Burst<'a> {
    pub aa_idx: usize,
    pub raw: &'a [u8],
    pub errors: u32,
}

/// The caller's verdict on a burst: the dewhitened PDU (header + payload, no CRC), its whitening channel and the bytes it took on the
/// air (PDU and CRC).
pub struct Accepted {
    pub pdu: Vec<u8>,
    pub channel: i32,
    pub air_bytes: usize,
}

/// A good packet.
#[derive(Clone, Debug)]
pub struct Packet {
    pub aa_idx: usize,
    pub pdu: Vec<u8>,
    pub channel: i32,
    /// Sample index (4 Msps, since the start) of the first PDU bit.
    pub at: i64,
    pub rssi: f32,
    pub snr_db: f32,
    pub cfo_hz: f64,
    pub dev_hz: f32,
}

#[derive(Clone, Copy)]
struct Cand {
    at: i64,
    errs: u32,
    aa_idx: usize,
}

pub struct Demod {
    aas: Vec<u32>,
    taps: Vec<f32>,
    hist: Vec<Complex32>,
    hp: usize,
    prev: Complex32,
    boxv: [f32; 4],
    box_pos: usize,
    box_sum: f32,
    mean_buf: Vec<f32>,
    mean_pos: usize,
    mean_sum: f64,
    reg: [u32; 4],
    fb: Vec<f32>,
    pb: Vec<f32>,
    base: i64,
    g: i64,
    skip_until: i64,
    skip_until_pkt: i64,
    cands: VecDeque<Cand>,
    /// Access-address hits with no error whose CRC failed on every channel.
    pub bad: u64,
    pub aa_hits: u64,
}

impl Demod {
    pub fn new(aas: &[u32]) -> Self {
        let taps = crate::util::lowpass(27, 650e3 / OUT);
        let n = taps.len();
        Demod {
            aas: aas.to_vec(),
            taps,
            hist: vec![Complex32::default(); 2 * n],
            hp: 0,
            prev: Complex32::default(),
            boxv: [0.0; 4],
            box_pos: 0,
            box_sum: 0.0,
            mean_buf: vec![0.0; MEAN],
            mean_pos: 0,
            mean_sum: 0.0,
            reg: [0; 4],
            fb: Vec::new(),
            pb: Vec::new(),
            base: 0,
            g: -1,
            skip_until: 0,
            skip_until_pkt: 0,
            cands: VecDeque::new(),
            bad: 0,
            aa_hits: 0,
        }
    }

    /// Changes the access addresses searched (pending candidates stay).
    pub fn set_access(&mut self, aas: &[u32]) {
        self.aas = aas.to_vec();
    }

    /// Samples since the start.
    pub fn samples(&self) -> i64 {
        self.g + 1
    }

    /// 4 Msps samples in; good packets out.
    pub fn process<F>(&mut self, x: &[Complex32], validate: &mut F, out: &mut Vec<Packet>)
    where
        F: FnMut(&Burst) -> Option<Accepted>,
    {
        let n = self.taps.len();
        let kf = (OUT / (2.0 * std::f64::consts::PI)) as f32;
        for &v in x {
            let v = crate::util::finite(v);
            self.hist[self.hp] = v;
            self.hist[self.hp + n] = v;
            self.hp = if self.hp + 1 == n { 0 } else { self.hp + 1 };
            let w = &self.hist[self.hp..self.hp + n];
            let mut y = Complex32::default();
            for (t, s) in self.taps.iter().zip(w) {
                y += s * *t;
            }
            let z = y * self.prev.conj();
            self.prev = y;
            let f_hz = z.im.atan2(z.re) * kf;
            self.box_sum += f_hz - self.boxv[self.box_pos];
            self.boxv[self.box_pos] = f_hz;
            self.box_pos = (self.box_pos + 1) & 3;
            let sm = self.box_sum / SPS as f32;
            self.mean_sum += f64::from(sm - self.mean_buf[self.mean_pos]);
            self.mean_buf[self.mean_pos] = sm;
            self.mean_pos = (self.mean_pos + 1) % MEAN;
            self.fb.push(sm);
            self.pb.push(y.norm_sqr());
            self.g += 1;
            let ph = (self.g & 3) as usize;
            let bit = u32::from(sm > (self.mean_sum / MEAN as f64) as f32);
            self.reg[ph] = (self.reg[ph] >> 1) | bit << 31;
            if self.g >= self.skip_until {
                let level = (self.mean_sum / MEAN as f64) as f32;
                for (i, &aa) in self.aas.iter().enumerate() {
                    let mut e = (self.reg[ph] ^ aa).count_ones();
                    if (2..=8).contains(&e) {
                        // the early bits were sliced while the running mean still held the noise before the packet: slice the
                        // access address again against the level of now (preamble and access address)
                        let mut r = 0u32;
                        for k in 0..32 {
                            if self.at(self.g - (31 - k) * SPS) > level {
                                r |= 1 << k;
                            }
                        }
                        e = e.min((r ^ aa).count_ones());
                    }
                    if e <= 1 {
                        self.cands.push_back(Cand {
                            at: self.g,
                            errs: e,
                            aa_idx: i,
                        });
                        self.skip_until = self.g + SPS;
                        self.aa_hits += 1;
                        break;
                    }
                }
            }
            if let Some(c) = self.cands.front()
                && c.at + NEED < self.base + self.fb.len() as i64
            {
                self.run(validate, out);
            }
        }
        self.run(validate, out);
    }

    fn run<F>(&mut self, validate: &mut F, out: &mut Vec<Packet>)
    where
        F: FnMut(&Burst) -> Option<Accepted>,
    {
        let end = self.base + self.fb.len() as i64;
        while let Some(&c) = self.cands.front() {
            if c.at + NEED >= end {
                break;
            }
            self.cands.pop_front();
            if c.at < self.skip_until_pkt {
                continue;
            }
            self.decode(c, validate, out);
        }
        let keep_from = self.cands.front().map(|c| c.at).unwrap_or(end) - HIST;
        if keep_from - self.base > 65536 {
            let drop = (keep_from - self.base) as usize;
            self.fb.drain(..drop);
            self.pb.drain(..drop);
            self.base += drop as i64;
        }
    }

    fn at(&self, k: i64) -> f32 {
        let i = k - self.base;
        if i < 0 || i as usize >= self.fb.len() {
            0.0
        } else {
            self.fb[i as usize]
        }
    }

    fn decode<F>(&mut self, cd: Cand, validate: &mut F, out: &mut Vec<Packet>)
    where
        F: FnMut(&Burst) -> Option<Accepted>,
    {
        let aa = self.aas.get(cd.aa_idx).copied().unwrap_or(0);
        // the sample phase with the widest eye over the access address
        let mut best = -1i64;
        let mut best_eye = -1e30f64;
        for d in -1..SPS {
            let c = cd.at + d;
            if c - 31 * SPS < self.base {
                continue;
            }
            let (mut m1, mut m0, mut n1, mut n0) = (0f64, 0f64, 0, 0);
            for k in 0..32 {
                let v = f64::from(self.at(c - (31 - k) * SPS));
                if aa >> k & 1 != 0 {
                    m1 += v;
                    n1 += 1;
                } else {
                    m0 += v;
                    n0 += 1;
                }
            }
            if n1 == 0 || n0 == 0 {
                continue;
            }
            let eye = m1 / n1 as f64 - m0 / n0 as f64;
            if eye > best_eye {
                best_eye = eye;
                best = c;
            }
        }
        if best < 0 || best_eye < 2.0 * 60e3 {
            return;
        }
        // bit levels with the neighbours' spill: s = dc + c0 a(k) + c1 (a(k-1) + a(k+1)), fitted on preamble and access address
        let mut known = [0i32; 40];
        for k in 0..8 {
            known[k] = if aa & 1 != 0 {
                (0x55 >> k) & 1
            } else {
                (0xAA >> k) & 1
            };
        }
        for k in 0..32 {
            known[8 + k] = (aa >> k & 1) as i32;
        }
        let sg = |b: i32| if b != 0 { 1.0 } else { -1.0 };
        let mut a = [[0f64; 3]; 3];
        let mut bv = [0f64; 3];
        for k in 1..39 {
            let pos = best - (39 - k as i64) * SPS;
            if pos < self.base {
                continue;
            }
            let x = [1.0, sg(known[k]), sg(known[k - 1]) + sg(known[k + 1])];
            let v = f64::from(self.at(pos));
            for r in 0..3 {
                bv[r] += x[r] * v;
                for c in 0..3 {
                    a[r][c] += x[r] * x[c];
                }
            }
        }
        let mut cf = [0f64; 3];
        let mut ok = true;
        {
            let mut m = [[0f64; 4]; 3];
            for r in 0..3 {
                m[r][..3].copy_from_slice(&a[r]);
                m[r][3] = bv[r];
            }
            for c in 0..3 {
                let mut pv = c;
                for r in c + 1..3 {
                    if m[r][c].abs() > m[pv][c].abs() {
                        pv = r;
                    }
                }
                if m[pv][c].abs() < 1e-9 {
                    ok = false;
                    break;
                }
                m.swap(c, pv);
                for r in 0..3 {
                    if r != c {
                        let f = m[r][c] / m[c][c];
                        for k in 0..4 {
                            m[r][k] -= f * m[c][k];
                        }
                    }
                }
            }
            if ok {
                for r in 0..3 {
                    cf[r] = m[r][3] / m[r][r];
                }
            }
        }
        if !ok || !cf.iter().all(|v| v.is_finite()) || cf[1] < 30e3 {
            return;
        }
        let (thr, dev) = (cf[0], cf[1]);
        let mut var = 0f64;
        let mut nv = 0;
        for k in 1..39 {
            let pos = best - (39 - k as i64) * SPS;
            if pos < self.base {
                continue;
            }
            let m = cf[0] + cf[1] * sg(known[k]) + cf[2] * (sg(known[k - 1]) + sg(known[k + 1]));
            let e = f64::from(self.at(pos)) - m;
            var += e * e;
            nv += 1;
        }
        var /= nv.max(1) as f64;
        // 4-state Viterbi (state: the last two bits)
        const N: usize = MAX_BYTES * 8;
        let mut dec = vec![0u8; (N + 1) * 4];
        let mut met = [1e300f64; 4];
        let mut nm = [0f64; 4];
        met[(known[38] << 1 | known[39]) as usize] = 0.0;
        let mut lev = [0f64; 8];
        for (q, l) in lev.iter_mut().enumerate() {
            *l = cf[0]
                + cf[1] * sg((q >> 1 & 1) as i32)
                + cf[2] * (sg((q >> 2 & 1) as i32) + sg((q & 1) as i32));
        }
        for j in -1..(N as i64 - 1) {
            let v = f64::from(self.at(best + (j + 1) * SPS));
            nm.fill(1e300);
            let d = &mut dec[((j + 1) as usize) * 4..((j + 1) as usize) * 4 + 4];
            for st in 0..4 {
                if met[st] >= 1e299 {
                    continue;
                }
                for b in 0..2 {
                    let e = v - lev[st << 1 | b];
                    let m = met[st] + e * e;
                    let ns = (st << 1 | b) & 3;
                    if m < nm[ns] {
                        nm[ns] = m;
                        d[ns] = st as u8;
                    }
                }
            }
            met = nm;
        }
        let mut st = 0usize;
        for k in 1..4 {
            if met[k] < met[st] {
                st = k;
            }
        }
        let mut bits = vec![0u8; N];
        for j in (0..N).rev() {
            bits[j] = (st & 1) as u8;
            st = dec[j * 4 + st] as usize;
        }
        let mut raw = [0u8; MAX_BYTES];
        for (j, r) in raw.iter_mut().enumerate() {
            for b in 0..8 {
                *r |= bits[8 * j + b] << b;
            }
        }
        let burst = Burst {
            aa_idx: cd.aa_idx,
            raw: &raw,
            errors: cd.errs,
        };
        let Some(acc) = validate(&burst) else {
            if cd.errs == 0 {
                self.bad += 1;
            }
            return;
        };
        let p_end = best + (acc.air_bytes.min(MAX_BYTES) as i64) * 8 * SPS;
        self.skip_until_pkt = p_end;
        self.skip_until = self.skip_until.max(p_end);
        let mut pw = 0f64;
        let mut np = 0;
        let a0 = self.base.max(best - 32 * SPS);
        let a1 = p_end.min(self.base + self.pb.len() as i64);
        for k in a0..a1 {
            pw += f64::from(self.pb[(k - self.base) as usize]);
            np += 1;
        }
        let rssi = crate::util::db(pw / np.max(1) as f64);
        let snr = if var > 0.0 {
            10.0 * (dev * dev / var).log10()
        } else {
            40.0
        };
        out.push(Packet {
            aa_idx: cd.aa_idx,
            pdu: acc.pdu,
            channel: acc.channel,
            at: best + SPS,
            rssi,
            snr_db: snr as f32,
            cfo_hz: thr,
            dev_hz: dev as f32,
        });
    }
}

/// The advertising-channel validator: dewhitens for `order` (the channels tried, in turn), checks the CRC (init 0x555555) and that
/// the PDU parses.
pub fn adv_validate(b: &Burst, order: &[i32]) -> Option<Accepted> {
    validate_with(b, order, super::proto::ADV_CRC_INIT, |p| {
        super::proto::parse_pdu(p).is_some()
    })
}

/// Dewhitens for each channel of `order` in turn and checks the CRC with `crc_init`; `ok` gives the last word on the PDU.
pub fn validate_with(
    b: &Burst,
    order: &[i32],
    crc_init: u32,
    ok: impl Fn(&[u8]) -> bool,
) -> Option<Accepted> {
    for &ch in order {
        let mut h = [b.raw[0], b.raw[1]];
        super::proto::whiten(&mut h, ch);
        let len = h[1] as usize;
        let total = 2 + len + 3;
        if total > b.raw.len() {
            continue;
        }
        let mut p = b.raw[..total].to_vec();
        super::proto::whiten(&mut p, ch);
        let crc = super::proto::crc24(&p[..2 + len], crc_init);
        let got = u32::from(p[2 + len]) | u32::from(p[3 + len]) << 8 | u32::from(p[4 + len]) << 16;
        if crc != got {
            continue;
        }
        p.truncate(2 + len);
        if !ok(&p) {
            continue;
        }
        return Some(Accepted {
            pdu: p,
            channel: ch,
            air_bytes: total,
        });
    }
    None
}
