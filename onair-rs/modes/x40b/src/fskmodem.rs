// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Telephone-style FSK modems as audio tones in a single-sideband channel (port of `core/src/x40/x40_fskmodem.cpp` and
//! `fskmodem_cfg.h`): Bell 103 originate / answer and V.21 channels 1 / 2 (300 baud), V.23 mode 2 and Bell 202 (1200 baud),
//! or a custom baud rate and shift (setting). Bursts of tone energy (32 ms frames, 3 times the floor) are analysed: the
//! sideband from a Welch spectrum, each standard is tried with a dial error of ±40 Hz (10 Hz steps, then refined to 2 Hz);
//! a matched correlator per tone gives mark minus space, each start bit is found as a crossing, 8 data bits and the stop
//! bit are read at their centres. The standard with the most tone energy in valid bytes wins (at least 4 bytes, at most
//! 15 % framing errors). One row per burst with the bytes in hex and ASCII. The meaning of the bytes is not known.

use crate::common::*;
use onair_core::{Error, Generator, ModeId, Param, ParamKind, Receiver, Result};
use std::collections::VecDeque;
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("fsk_modem");
pub const RATE: f64 = 8_000.0;

const WORK: f64 = 8_000.0;
const CUT: f64 = 3_400.0;
const FRAME: usize = 256;

#[derive(Clone)]
struct Std {
    name: String,
    mark: f64,
    space: f64,
    baud: f64,
}

/// (name, mark Hz, space Hz, baud)
pub const STANDARDS: [(&str, f64, f64, f64); 6] = [
    ("Bell 103 originate, 300 baud", 1270.0, 1070.0, 300.0),
    ("Bell 103 answer, 300 baud", 2225.0, 2025.0, 300.0),
    ("V.21 channel 1, 300 baud", 980.0, 1180.0, 300.0),
    ("V.21 channel 2, 300 baud", 1650.0, 1850.0, 300.0),
    ("V.23 mode 2, 1200 baud", 1300.0, 2100.0, 1200.0),
    ("Bell 202, 1200 baud", 1200.0, 2200.0, 1200.0),
];

#[derive(Clone, Default)]
struct Res {
    ok: bool,
    negative: bool,
    std: String,
    mark: f64,
    space: f64,
    offset: f64,
    dur: f64,
    nbytes: usize,
    frame_err: i32,
}

#[derive(Default, Clone)]
struct Trial {
    bytes: Vec<u8>,
    ferr: i32,
    decisive: f64,
    cap: f64,
}

pub struct ModemDec {
    dec: Decimator,
    rate: f64,
    bin_hz: f64,
    n_msg: u32,
    on_cnt: u32,
    off_cnt: u32,
    skip: usize,
    have: bool,
    in_burst: bool,
    win: Vec<f32>,
    fr: Vec<C32>,
    burst: Vec<C32>,
    prev_fr: Vec<C32>,
    hist: VecDeque<f32>,
    res: Res,
    custom: bool,
    custom_baud: f64,
    custom_shift: f64,
}

impl Default for ModemDec {
    fn default() -> Self {
        ModemDec {
            dec: Decimator::default(),
            rate: 1.0,
            bin_hz: 1.0,
            n_msg: 0,
            on_cnt: 0,
            off_cnt: 0,
            skip: 0,
            have: false,
            in_burst: false,
            win: Vec::new(),
            fr: Vec::new(),
            burst: Vec::new(),
            prev_fr: Vec::new(),
            hist: VecDeque::new(),
            res: Res::default(),
            custom: false,
            custom_baud: 600.0,
            custom_shift: 400.0,
        }
    }
}

impl ModemDec {
    pub fn new() -> Self {
        ModemDec::default()
    }
    fn frame(&mut self, out: &mut Sink) {
        self.have = true;
        let mut a: Vec<C32> = self.fr.iter().zip(&self.win).map(|(v, w)| v * w).collect();
        fftx(&mut a);
        let mut pb = 0f64;
        for k in 0..FRAME {
            let f = (if k < FRAME / 2 {
                k as f64
            } else {
                k as f64 - FRAME as f64
            } * self.bin_hz)
                .abs();
            if (350.0..=2800.0).contains(&f) {
                pb += a[k].norm_sqr() as f64;
            }
        }
        self.hist.push_back(pb as f32);
        if self.hist.len() > (10.0 * self.rate / FRAME as f64) as usize {
            self.hist.pop_front();
        }
        let mut s: Vec<f32> = self.hist.iter().copied().collect();
        let k = s.len() / 5;
        s.select_nth_unstable_by(k, |a, b| a.total_cmp(b));
        let floor = (s[k] as f64).max(1e-12);
        let on = pb > 3.0 * floor;
        let off = pb < 1.8 * floor;
        if !self.in_burst {
            if on {
                self.on_cnt += 1;
                if self.on_cnt >= 3 {
                    self.in_burst = true;
                    self.burst.clear();
                    self.burst.extend_from_slice(&self.prev_fr);
                    self.off_cnt = 0;
                }
            } else {
                self.on_cnt = 0;
            }
        }
        if self.in_burst {
            self.burst.extend_from_slice(&self.fr);
            if off {
                self.off_cnt += 1;
                if self.off_cnt >= 6 {
                    self.end_burst(out);
                }
            } else {
                self.off_cnt = 0;
            }
            if self.burst.len() > (25.0 * self.rate) as usize {
                self.end_burst(out);
            }
        } else {
            self.prev_fr.extend_from_slice(&self.fr);
            if self.prev_fr.len() > 3 * FRAME {
                let d = self.prev_fr.len() - 3 * FRAME;
                self.prev_fr.drain(..d);
            }
            if off {
                out.energy();
            }
        }
    }
    fn end_burst(&mut self, out: &mut Sink) {
        self.in_burst = false;
        self.on_cnt = 0;
        self.off_cnt = 0;
        let b = std::mem::take(&mut self.burst);
        let dur = b.len() as f64 / self.rate;
        if dur < 0.2 {
            return;
        }
        self.analyse(&b, dur, out);
    }
    /// One trial: demodulate as one standard with a tone shift `off` Hz in one sideband.
    fn trial(&self, b: &[C32], st: &Std, off: f64, sgn: f64) -> Trial {
        let mut r = Trial::default();
        let n = b.len();
        let l = ((self.rate / st.baud).round() as usize).max(4);
        let t_bit = self.rate / st.baud;
        let mut d = vec![0f32; n];
        let mut e = vec![0f32; n];
        let wm = -2.0 * PI * sgn * (st.mark + off) / self.rate;
        let ws = -2.0 * PI * sgn * (st.space + off) / self.rate;
        let (sm1, ss1) = (
            C32::new(wm.cos() as f32, wm.sin() as f32),
            C32::new(ws.cos() as f32, ws.sin() as f32),
        );
        let (mut rm, mut rs) = (C32::new(1.0, 0.0), C32::new(1.0, 0.0));
        let mut pm = vec![C32::default(); n];
        let mut ps = vec![C32::default(); n];
        for i in 0..n {
            pm[i] = b[i] * rm;
            ps[i] = b[i] * rs;
            rm *= sm1;
            rs *= ss1;
            if i & 1023 == 1023 {
                rm /= rm.norm();
                rs /= rs.norm();
            }
        }
        let (mut sm, mut ss) = (C32::default(), C32::default());
        for i in 0..n {
            sm += pm[i];
            ss += ps[i];
            if i >= l {
                sm -= pm[i - l];
                ss -= ps[i - l];
            }
            let em = sm.norm_sqr();
            let es = ss.norm_sqr();
            d[i] = (em - es) / (em + es + 1e-20);
            e[i] = em.max(es);
        }
        let mut es2: Vec<f32> = e[n.min(2 * l)..].to_vec();
        let thr = if es2.is_empty() {
            0.0
        } else {
            let k = es2.len() * 8 / 10;
            es2.select_nth_unstable_by(k, |a, b| a.total_cmp(b));
            0.3 * es2[k]
        };
        let mut i = 2 * l;
        while i < n && d[i] < 0.5 {
            i += 1;
        }
        let (mut dsum, mut dn) = (0.0, 0);
        while i + 1 < n {
            if !(d[i - 1] >= 0.0 && d[i] < 0.0) || e[i] < thr {
                i += 1;
                continue;
            }
            let tc = (i - 1) as f64 + d[i - 1] as f64 / (d[i - 1] - d[i]) as f64;
            let mut ok = true;
            let mut v = 0u32;
            let (mut dd, mut cp) = (0.0, 0.0);
            for k in 0..=9 {
                let j = (tc + (k as f64 + 0.5) * t_bit).round() as usize;
                if j >= n || e[j] < thr {
                    ok = false;
                    break;
                }
                if k == 0 {
                    continue;
                }
                let mark = d[j] > 0.0;
                dd += d[j].abs() as f64;
                cp += e[j] as f64;
                if k <= 8 {
                    if mark {
                        v |= 1 << (k - 1);
                    }
                } else if !mark {
                    r.ferr += 1;
                    ok = false;
                }
            }
            if ok {
                r.bytes.push(v as u8);
                dsum += dd / 9.0;
                dn += 1;
                r.cap += cp;
                i = (tc + 9.0 * t_bit).round() as usize;
            } else {
                i = ((tc + t_bit).round() as usize).max(i + 1);
            }
        }
        r.decisive = if dn > 0 { dsum / dn as f64 } else { 0.0 };
        r
    }
    fn analyse(&mut self, b: &[C32], dur: f64, out: &mut Sink) {
        const N: usize = 1024;
        let bh = self.rate / N as f64;
        let mut psd = vec![0f64; N];
        let mut segs = 0;
        let mut a = vec![C32::default(); N];
        let mut o = 0;
        while o + N <= b.len() {
            for i in 0..N {
                a[i] = b[o + i] * (0.5 - 0.5 * (2.0 * PI * i as f64 / N as f64).cos()) as f32;
            }
            fftx(&mut a);
            for k in 0..N {
                psd[k] += a[k].norm_sqr() as f64;
            }
            segs += 1;
            o += N / 2;
        }
        if segs < 2 {
            return;
        }
        let fof = |k: usize| if k < N / 2 { k as f64 } else { k as f64 - N as f64 } * bh;
        let mut pw = [0f64; 2];
        let mut nbs = [0f64; 2];
        let mut nz = Vec::new();
        for k in 0..N {
            let f = fof(k);
            let af = f.abs();
            if (600.0..=2700.0).contains(&af) {
                let s = if f > 0.0 { 0 } else { 1 };
                pw[s] += psd[k];
                nbs[s] += 1.0;
            }
            if (3050.0..=3400.0).contains(&af) {
                nz.push(psd[k]);
            }
        }
        if nz.len() < 8 {
            return;
        }
        let m = nz.len() / 2;
        nz.select_nth_unstable_by(m, |a, b| a.total_cmp(b));
        let kk = (0.7 * segs as f64).max(1.0);
        let noise = (nz[m] / (1.0 - 1.0 / (9.0 * kk)).powi(3).max(0.5)).max(1e-30);
        let ex = [
            (pw[0] - noise * nbs[0]).max(0.0),
            (pw[1] - noise * nbs[1]).max(0.0),
        ];
        let in_band = pw[0] + pw[1];
        if ex[0] + ex[1] < 0.5 * noise * (2100.0 / bh) {
            return;
        }
        let pol = if ex[0] >= ex[1] { 0 } else { 1 };
        if ex[1 - pol] > 0.25 * ex[pol] {
            return;
        }
        let sgn = if pol == 0 { 1.0 } else { -1.0 };
        let stds: Vec<Std> = if self.custom {
            let baud = self.custom_baud.clamp(10.0, 9600.0);
            let shift = self.custom_shift.clamp(10.0, 2000.0);
            vec![Std {
                name: format!("Custom FSK, {baud:.0} baud, {shift:.0} Hz shift"),
                mark: 1700.0 - shift / 2.0,
                space: 1700.0 + shift / 2.0,
                baud,
            }]
        } else {
            STANDARDS
                .iter()
                .map(|s| Std {
                    name: s.0.into(),
                    mark: s.1,
                    space: s.2,
                    baud: s.3,
                })
                .collect()
        };
        let mut pick: Option<usize> = None;
        let (mut best_score, mut best_off) = (0.0, 0.0);
        let mut best_t = Trial::default();
        for (k, st) in stds.iter().enumerate() {
            let mut off = -40.0;
            while off <= 40.0 {
                let half_w = 0.5 * st.baud + 40.0;
                let (mut nm, mut nsp, mut bm, mut bsp) = (0.0, 0.0, 0.0, 0.0);
                for q in 0..N {
                    let f = sgn * fof(q);
                    if f > 0.0 {
                        if (f - (st.mark + off)).abs() < half_w {
                            nm += psd[q];
                            bm += 1.0;
                        }
                        if (f - (st.space + off)).abs() < half_w {
                            nsp += psd[q];
                            bsp += 1.0;
                        }
                    }
                }
                let nm = (nm - noise * bm).max(0.0);
                let nsp = (nsp - noise * bsp).max(0.0);
                if nm >= 0.06 * ex[pol] && nsp >= 0.06 * ex[pol] && nm + nsp >= 0.6 * ex[pol] {
                    let t = self.trial(b, st, off, sgn);
                    if t.bytes.len() >= 4
                        && t.ferr <= (0.15 * t.bytes.len() as f64) as i32
                        && t.decisive >= 0.45
                        && t.cap > best_score
                    {
                        best_score = t.cap;
                        pick = Some(k);
                        best_off = off;
                        best_t = t;
                    }
                }
                off += 10.0;
            }
        }
        let Some(pick) = pick else { return };
        let st = &stds[pick];
        let c0 = best_off;
        let mut off = c0 - 8.0;
        while off <= c0 + 8.0 {
            let t = self.trial(b, st, off, sgn);
            if t.bytes.len() >= best_t.bytes.len() && t.cap > best_score {
                best_score = t.cap;
                best_off = off;
                best_t = t;
            }
            off += 2.0;
        }
        let off = best_off;
        let bytes = &best_t.bytes;
        let r = Res {
            ok: true,
            negative: pol == 1,
            std: st.name.clone(),
            mark: st.mark + off,
            space: st.space + off,
            offset: off,
            dur,
            nbytes: bytes.len(),
            frame_err: best_t.ferr.max(0),
        };
        self.n_msg += 1;
        let mut hex = String::new();
        let mut asc = String::new();
        for &c in bytes.iter().take(48) {
            hex += &format!("{c:02X} ");
            asc.push(if (32..127).contains(&c) {
                c as char
            } else {
                '.'
            });
        }
        if bytes.len() > 48 {
            hex += "...";
            asc += "...";
        }
        let all_hex: String = bytes.iter().map(|c| format!("{c:02X}")).collect();
        out.good(0.0, off);
        out.row_with(
            "Message",
            st.name.clone(),
            format!(
                "{} bytes: {hex}| {asc} | tones {:.0} / {:.0} Hz ({} sideband, offset {off:+.0} Hz), {} framing errors, {dur:.1} s",
                bytes.len(),
                r.mark,
                r.space,
                if r.negative { "lower" } else { "upper" },
                r.frame_err
            ),
            to_db((in_band / noise / (2100.0 / bh)) as f32),
            vec![("bytes_hex".into(), all_hex)],
        );
        self.res = r;
    }
}

impl Decoder for ModemDec {
    fn configure(&mut self, fs: f64) -> bool {
        let d = ((fs / WORK).floor() as usize).max(1);
        if !self.dec.configure(fs, d, CUT.min(0.45 * fs / d as f64)) {
            return false;
        }
        self.rate = self.dec.out_rate();
        self.bin_hz = self.rate / FRAME as f64;
        self.win = (0..FRAME)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * i as f64 / FRAME as f64).cos()) as f32)
            .collect();
        self.reset();
        true
    }
    fn reset(&mut self) {
        self.dec.reset();
        self.fr.clear();
        self.hist.clear();
        self.in_burst = false;
        self.burst.clear();
        self.on_cnt = 0;
        self.off_cnt = 0;
        self.n_msg = 0;
        self.skip = (0.3 * self.rate) as usize;
        self.have = false;
        self.res = Res::default();
        self.prev_fr.clear();
    }
    fn feed(&mut self, x: &[C32], out: &mut Sink) {
        for &s in x {
            let Some(a) = self.dec.push(s) else { continue };
            if self.skip > 0 {
                self.skip -= 1;
                continue;
            }
            self.fr.push(a);
            if self.fr.len() >= FRAME {
                self.frame(out);
                self.fr.clear();
            }
        }
    }
    fn fill(&self, t: &mut Tel) {
        if !self.have {
            t.headline = "waiting for data".into();
            return;
        }
        let r = &self.res;
        if !r.ok {
            t.headline = if self.n_msg > 0 {
                format!("{} message(s) so far", self.n_msg)
            } else {
                "no FSK modem signal yet".into()
            };
            return;
        }
        t.headline = format!("{}: {} bytes", r.std, r.nbytes);
        t.fact("standard", r.std.clone());
        t.fact(
            "tones (mark / space)",
            format!(
                "{:.1} / {:.1} Hz, {} sideband, offset {:+.0} Hz",
                r.mark,
                r.space,
                if r.negative { "lower" } else { "upper" },
                r.offset
            ),
        );
        t.fact(
            "last message",
            format!(
                "{} bytes, {} framing errors, {:.1} s",
                r.nbytes, r.frame_err, r.dur
            ),
        );
        t.fact("messages", self.n_msg.to_string());
    }
    fn params(&self) -> Vec<Param> {
        vec![
            Param::new(
                "standard",
                "Standards tried",
                if self.custom { "custom" } else { "presets" },
                ParamKind::Choice(vec!["presets".into(), "custom".into()]),
            ),
            Param::new(
                "custom_baud",
                "Custom baud rate",
                self.custom_baud,
                ParamKind::Float {
                    min: 10.0,
                    max: 9600.0,
                },
            ),
            Param::new(
                "custom_shift",
                "Custom shift (Hz, tones around 1700 Hz)",
                self.custom_shift,
                ParamKind::Float {
                    min: 10.0,
                    max: 2000.0,
                },
            ),
        ]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let bad = || Error::Unsupported(format!("bad value \"{value}\" for \"{key}\""));
        match key {
            "standard" => {
                self.custom = match value.trim() {
                    "presets" => false,
                    "custom" => true,
                    _ => return Err(bad()),
                }
            }
            "custom_baud" | "custom_shift" => {
                let v: f64 = value.trim().parse().map_err(|_| bad())?;
                let (lo, hi) = if key == "custom_baud" {
                    (10.0, 9600.0)
                } else {
                    (10.0, 2000.0)
                };
                if !(lo..=hi).contains(&v) {
                    return Err(bad());
                }
                if key == "custom_baud" {
                    self.custom_baud = v;
                } else {
                    self.custom_shift = v;
                }
            }
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        Ok(())
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(X40Rx::new(
        ID,
        Kind::Decoder,
        RATE,
        Box::new(ModemDec::new()),
    ))
}

/// A burst: lead silence, idle mark, bytes (start, 8 data LSB first, stop bits), idle mark, tail. `dial`: tuning error Hz;
/// `lower`: the lower sideband; `ppm`: clock error; `gap`: extra idle bits; `baud_scale`: baud multiplier.
pub fn modem_burst(
    mark: f64,
    space: f64,
    baud: f64,
    bytes: &[u8],
    fs: f64,
    lead: f64,
    tail: f64,
    idle: f64,
    dial: f64,
    lower: bool,
    ppm: f64,
    stops: usize,
    gap: usize,
) -> Vec<C32> {
    let mut bits = Vec::new();
    for &b in bytes {
        bits.push(0u8);
        for k in 0..8 {
            bits.push((b >> k) & 1);
        }
        bits.extend(std::iter::repeat_n(1, stops + gap));
    }
    let t = fs / baud * (1.0 + ppm * 1e-6);
    let (lead, idle, tail) = (
        (lead * fs) as usize,
        (idle * fs) as usize,
        (tail * fs) as usize,
    );
    let body = (bits.len() as f64 * t) as usize + 2;
    let mut x = vec![C32::default(); lead + idle + body + idle + tail];
    let mut ph = 0f64;
    let sg = if lower { -1.0 } else { 1.0 };
    for i in lead..lead + idle + body + idle {
        let pos = i as f64 - (lead + idle) as f64;
        let bit = if pos >= 0.0 {
            bits.get((pos / t) as usize).copied().unwrap_or(1)
        } else {
            1
        };
        let f = sg * (if bit == 1 { mark } else { space } + dial);
        ph = (ph + 2.0 * PI * f / fs) % (2.0 * PI);
        x[i] = C32::new((0.5 * ph.cos()) as f32, (0.5 * ph.sin()) as f32);
    }
    x
}

/// Noise sigma per quadrature for a tone of amplitude 0.5 at `snr` dB over the noise in 3 kHz.
pub fn sigma_for(snr: f64, fs: f64) -> f64 {
    (10f64.powf(-snr / 10.0) * fs / 3000.0 * 0.25 / 2.0).sqrt()
}

pub fn generator() -> Box<dyn Generator> {
    let s = STANDARDS[1];
    let x = modem_burst(
        s.1,
        s.2,
        s.3,
        b"CHU OnAir test 0123456789",
        RATE,
        0.8,
        0.8,
        0.3,
        0.0,
        false,
        0.0,
        2,
        0,
    );
    Box::new(LoopGen::new(ID, x, sigma_for(25.0, RATE), 1))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::testutil::*;

    fn payload(seed: u64, n: usize) -> Vec<u8> {
        let mut r = Rng::new(seed);
        (0..n).map(|_| 32 + (r.next_u64() % 90) as u8).collect()
    }
    fn msgs(o: &onair_core::RxOutput) -> Vec<(String, Vec<u8>, String)> {
        o.decodes
            .iter()
            .map(|d| {
                let f = |k: &str| {
                    d.fields
                        .iter()
                        .find(|x| x.0 == k)
                        .map(|x| x.1.clone())
                        .unwrap_or_default()
                };
                let h = f("bytes_hex");
                let b = (0..h.len() / 2)
                    .map(|i| u8::from_str_radix(&h[2 * i..2 * i + 2], 16).unwrap())
                    .collect();
                (f("id"), b, f("text"))
            })
            .collect()
    }
    fn burst(
        s: usize,
        data: &[u8],
        dial: f64,
        lower: bool,
        ppm: f64,
        stops: usize,
        gap: usize,
        snr: f64,
        seed: u64,
    ) -> Vec<C32> {
        let st = STANDARDS[s];
        let mut x = modem_burst(
            st.1, st.2, st.3, data, RATE, 1.0, 1.0, 0.4, dial, lower, ppm, stops, gap,
        );
        add_noise(&mut x, sigma_for(snr, RATE), seed);
        x
    }

    #[test]
    fn every_standard_sideband_dial() {
        let data = payload(7, 24);
        for s in 0..6 {
            for (lower, dial) in [(false, 0.0), (true, 28.0), (false, -30.0), (true, 0.0)] {
                let stops = if (s + lower as usize) % 2 == 1 { 2 } else { 1 };
                let ppm = if dial > 0.0 {
                    10_000.0
                } else if dial < 0.0 {
                    -10_000.0
                } else {
                    0.0
                };
                let x = burst(
                    s,
                    &data,
                    dial,
                    lower,
                    ppm,
                    stops,
                    (dial != 0.0) as usize,
                    25.0,
                    3 + s as u64,
                );
                let m = msgs(&run(receiver().as_mut(), &x, 4096));
                assert_eq!(m.len(), 1, "{} {lower} {dial}", STANDARDS[s].0);
                assert_eq!(m[0].0, STANDARDS[s].0);
                assert_eq!(m[0].1, data, "{} {lower} {dial}", STANDARDS[s].0);
                assert!(m[0].2.contains(if lower {
                    "lower sideband"
                } else {
                    "upper sideband"
                }));
            }
        }
    }

    #[test]
    fn noise_and_false() {
        let data = payload(7, 24);
        // Bell 103 answer at 6 dB and Bell 202 at 14 dB in 3 kHz
        for (s, snr) in [(1, 6.0), (5, 14.0)] {
            for seed in 1..=3 {
                let m = msgs(&run(
                    receiver().as_mut(),
                    &burst(s, &data, 0.0, false, 0.0, 1, 0, snr, seed),
                    4096,
                ));
                assert_eq!(m.len(), 1, "{s} {snr}");
                let ok = m[0].1.iter().zip(&data).filter(|(a, b)| a == b).count();
                assert!(ok >= data.len() - 1, "{s} {snr}: {ok}");
            }
        }
        let mut z = vec![C32::default(); (RATE * 60.0) as usize];
        add_noise(&mut z, 0.07, 4);
        assert!(run(receiver().as_mut(), &z, 4096).decodes.is_empty());
        let mut fm = FmMod::default();
        let tone: Vec<C32> = (0..(RATE * 6.0) as usize)
            .map(|_| fm.step(1500.0, RATE) * 0.5)
            .collect();
        assert!(run(receiver().as_mut(), &tone, 4096).decodes.is_empty());
        // a 600 baud burst on the V.21 tones is not read as 300 baud
        let st = STANDARDS[2];
        let x = modem_burst(
            st.1, st.2, 600.0, &data, RATE, 1.0, 1.0, 0.4, 0.0, false, 0.0, 1, 0,
        );
        for m in msgs(&run(receiver().as_mut(), &x, 4096)) {
            assert!(m.1.iter().zip(&data).filter(|(a, b)| a == b).count() < 8);
        }
    }

    #[test]
    fn custom_and_blocks() {
        let d = payload(31, 24);
        let x = modem_burst(
            1500.0, 1900.0, 600.0, &d, RATE, 1.0, 1.0, 0.4, 0.0, false, 0.0, 1, 0,
        );
        let mut rx = receiver();
        rx.set_param("standard", "custom").unwrap();
        rx.set_param("custom_baud", "600").unwrap();
        rx.set_param("custom_shift", "400").unwrap();
        assert!(rx.set_param("custom_baud", "nan").is_err());
        let m = msgs(&run(rx.as_mut(), &x, 4096));
        assert_eq!(m.len(), 1);
        assert!(m[0].0.starts_with("Custom"));
        assert_eq!(m[0].1, d);
        let mut g = generator();
        let x = gen_samples(g.as_mut(), (RATE * 4.0) as usize);
        let a = run(receiver().as_mut(), &x, 1);
        let b = run(receiver().as_mut(), &x, 37);
        let c = run(receiver().as_mut(), &x, 4096);
        let s = |o: &onair_core::RxOutput| {
            o.decodes
                .iter()
                .map(|d| d.summary.clone())
                .collect::<Vec<_>>()
        };
        assert!(!a.decodes.is_empty());
        assert_eq!(s(&a), s(&b));
        assert_eq!(s(&a), s(&c));
        assert_eq!(msgs(&a)[0].1, b"CHU OnAir test 0123456789");
        robustness(receiver(), RATE);
    }
}
