// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Meteosat HRDCP receiver (port of `core/src/goesdcs/hrdcp_live.cpp`).
//!
//! * Scanner: averaged spectra (about 60 Hz bins); the 2 s carrier that opens every message is a line over the noise.
//! * Slot (up to 6): one message, mixed to 0 Hz and CIC-decimated to 9.6 kHz. The carrier frequency from the carrier (lag
//!   products on a 16-sample average), a root raised cosine matched filter, the preamble and marker found by correlation in six
//!   pieces (phase, frequency, level, timing), then offset QPSK with a carrier loop and a Gardner timing loop, soft Viterbi, the
//!   Reed-Solomon frames and the CRC. A message is output only with every frame decoded and the CRC good.

use super::ccsds::Viterbi;
use super::hrdcp_proto::{self as hp, Decoded};
use super::proto::{self, DcsMessage, Plan};
use crate::util::{Cic4, FftBox, nth, parabolic};
use onair_core::{
    Complex32, Decode, Hz, ModeId, Param, Receiver, Result, RxOutput, RxStatus, TableOut,
};
use std::f64::consts::PI;

type Cd = num_complex::Complex<f64>;

const SLOT_RATE: f64 = 9600.0;
const MAX_SLOTS: usize = 6;
const MF_SPAN: f64 = 5.0;
const NREF: usize = 192;
const CHUNKS: usize = 6;
const CHUNK: usize = NREF / CHUNKS;
const PLAT_MAX: usize = 300;
/// The longest message followed (s): 11 frames (a 7 kB report) are 70 s.
const MAX_MSG_SEC: f64 = 70.0;

struct Slot {
    freq: f64,
    ph: Complex32,
    rot: Complex32,
    renorm: u32,
    cic: Cic4,
    rs: f64,
    p: f64,
    snr: f32,
    zb: i64,
    z: Vec<Complex32>,
    y: Vec<Complex32>,
    y_next: i64,
    have_f: bool,
    f0: f64,
    dph: Complex32,
    drot: Complex32,
    state: u8,
    tries: u32,
    t: f64,
    pn: f64,
    theta: f64,
    omega: f64,
    amp: f32,
    prev_b: Complex32,
    prev_i: f32,
    prev_q: f32,
    have_prev: bool,
    nsym: u64,
    vit: Viterbi,
    hdr_done: bool,
    need_frames: usize,
    evm: f64,
    h: Vec<f32>,
    l: i64,
}

fn interp(y: &[Complex32], x: f64) -> Complex32 {
    let i = x.floor() as i64;
    let f = (x - i as f64) as f32;
    if i < 1 || i + 2 >= y.len() as i64 {
        return Complex32::default();
    }
    let i = i as usize;
    let (p0, p1, p2, p3) = (y[i - 1], y[i], y[i + 1], y[i + 2]);
    p1 + (p2 - p0 + (p0 * 2.0 - p1 * 5.0 + p2 * 4.0 - p3 + ((p1 - p2) * 3.0 + p3 - p0) * f) * f)
        * (0.5 * f)
}

fn pack_bits(bits: &[u8], nbytes: usize) -> Vec<u8> {
    (0..nbytes.min(bits.len() / 8))
        .map(|i| {
            bits[i * 8..i * 8 + 8]
                .iter()
                .fold(0u8, |v, &b| v << 1 | (b & 1))
        })
        .collect()
}

#[derive(Clone)]
struct Cand {
    f: f64,
    seen: u32,
    snr: f64,
}

#[derive(Clone, Debug)]
pub struct Platform {
    pub address: u32,
    pub count: u32,
    pub channel: i32,
    pub sequence: u16,
    pub snr_db: f32,
    pub last: String,
}

pub struct HrdcpReceiver {
    mode: ModeId,
    rate: f64,
    n: usize,
    m: u32,
    frames: u32,
    fft: FftBox,
    win: Vec<f32>,
    fr: Vec<Complex32>,
    fill: usize,
    acc: Vec<f64>,
    bin_hz: f64,
    cands: Vec<Cand>,
    ignore: Vec<(f64, f64)>,
    slots: Vec<Slot>,
    plats: Vec<Platform>,
    ok_n: u64,
    bad_n: u64,
    n_in: u64,
    time_sec: f64,
    noise_db: f32,
    centre: f64,
    thr_db: f64,
    last_text: String,
    dirty: bool,
}

impl HrdcpReceiver {
    pub fn new(mode: ModeId, rate: f64) -> Self {
        let n = 1usize << ((rate / 50.0).max(1.0).log2().round() as i32).clamp(9, 14);
        HrdcpReceiver {
            mode,
            rate,
            n,
            m: ((0.1 * rate / n as f64).round() as u32).max(1),
            frames: 0,
            fft: FftBox::new(n),
            win: (0..n)
                .map(|i| (0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / n as f64).cos()) as f32)
                .collect(),
            fr: vec![Complex32::default(); n],
            fill: 0,
            acc: vec![0.0; n],
            bin_hz: rate / n as f64,
            cands: Vec::new(),
            ignore: Vec::new(),
            slots: Vec::new(),
            plats: Vec::new(),
            ok_n: 0,
            bad_n: 0,
            n_in: 0,
            time_sec: 0.0,
            noise_db: -200.0,
            centre: 0.0,
            thr_db: 12.0,
            last_text: String::new(),
            dirty: false,
        }
    }

    fn spectrum_done(&mut self) {
        let n = self.n;
        let mut p = vec![0.0f64; n];
        for k in 0..n {
            p[(k + n / 2) % n] = self.acc[k] / self.m as f64;
        }
        self.acc.fill(0.0);
        let floorv = {
            let mut s: Vec<f32> = p.iter().map(|&v| v as f32).collect();
            let k = s.len() / 2;
            (nth(&mut s, k) as f64).max(1e-30)
        };
        self.noise_db = (10.0 * (floorv / (n as f64 * n as f64 * 0.375) + 1e-30).log10()) as f32;
        let thr = 10f64.powf(self.thr_db / 10.0);
        let mut found = Vec::new();
        for i in 4..n - 4 {
            if i.abs_diff(n / 2) <= 1 {
                continue;
            }
            let v = p[i];
            if !(v >= thr * floorv) || !v.is_finite() {
                continue;
            }
            if (i - 4..=i + 4).any(|j| p[j] > v || (j < i && p[j] == v)) {
                continue;
            }
            let d = parabolic(p[i - 1], v, p[i + 1], 0.5);
            found.push(Cand {
                f: ((i as f64 - (n / 2) as f64) + d) * self.bin_hz,
                seen: 1,
                snr: 10.0 * (v / floorv).log10(),
            });
        }
        let now = self.time_sec;
        let mut next = Vec::new();
        for f in found {
            let mut c = f.clone();
            if let Some(o) = self.cands.iter().find(|o| (o.f - f.f).abs() < 100.0) {
                c.seen = o.seen + 1;
            }
            next.push(c);
            for g in &mut self.ignore {
                if (g.0 - f.f).abs() < 300.0 {
                    g.1 = g.1.max(now + 1.5);
                }
            }
        }
        self.cands = next;
        self.ignore.retain(|g| g.1 >= now);
        let cands = self.cands.clone();
        for c in cands.iter().filter(|c| c.seen >= 2) {
            let have = self.slots.len() >= MAX_SLOTS
                || self.slots.iter().any(|s| (s.freq - c.f).abs() < 1200.0)
                || self.ignore.iter().any(|g| (g.0 - c.f).abs() < 300.0);
            if !have {
                self.spawn(c.f, c.snr as f32);
            }
        }
    }

    fn spawn(&mut self, f: f64, snr: f32) {
        let ds = (self.rate / SLOT_RATE).round().max(1.0);
        let rs = self.rate / ds;
        let p = rs / hp::SYMBOL_RATE;
        let l = (MF_SPAN * p).ceil() as i64;
        let mut h: Vec<f32> = (-l..=l)
            .map(|k| hp::rrc(k as f64 / p, 0.5) as f32)
            .collect();
        let e = h
            .iter()
            .map(|v| (*v as f64) * (*v as f64))
            .sum::<f64>()
            .sqrt();
        for v in &mut h {
            *v = (*v as f64 / e) as f32;
        }
        let w = -2.0 * PI * f / self.rate;
        self.slots.push(Slot {
            freq: f,
            ph: Complex32::new(1.0, 0.0),
            rot: Complex32::new(w.cos() as f32, w.sin() as f32),
            renorm: 0,
            cic: Cic4::new(ds as u32),
            rs,
            p,
            snr,
            zb: 0,
            z: Vec::with_capacity((rs * 5.0) as usize),
            y: Vec::new(),
            y_next: 0,
            have_f: false,
            f0: 0.0,
            dph: Complex32::new(1.0, 0.0),
            drot: Complex32::new(1.0, 0.0),
            state: 0,
            tries: 0,
            t: 0.0,
            pn: p,
            theta: 0.0,
            omega: 0.0,
            amp: 1.0,
            prev_b: Complex32::default(),
            prev_i: 0.0,
            prev_q: 0.0,
            have_prev: false,
            nsym: 0,
            vit: Viterbi::new(),
            hdr_done: false,
            need_frames: 1,
            evm: 0.0,
            h,
            l,
        });
    }

    fn fail(&mut self, si: usize, counted: bool) {
        if counted {
            self.bad_n += 1;
        }
        let s = &mut self.slots[si];
        s.state = 2;
        self.ignore.push((s.freq, self.time_sec + 1.5));
    }

    fn finish(&mut self, si: usize, d: &Decoded, out: &mut RxOutput) {
        let s = &mut self.slots[si];
        s.state = 2;
        if !d.header_ok || !d.complete || !d.crc_ok {
            self.bad_n += 1;
            return;
        }
        let rel = s.freq + s.f0;
        let mut m = DcsMessage {
            address: d.hdr.address,
            address_fixed: d.address_fixed,
            bps: 1200,
            freq_hz: if self.centre > 0.0 {
                self.centre + rel
            } else {
                rel
            },
            channel: if self.centre > 0.0 {
                proto::channel_of(self.centre + rel, Plan::Meteosat)
            } else {
                0
            },
            snr_db: s.snr,
            eot: true,
            raw: d.data.clone(),
            ..DcsMessage::default()
        };
        let text = !d.data.is_empty()
            && d.data
                .iter()
                .all(|&c| c < 0x80 && (c >= 0x20 || c == b'\r' || c == b'\n' || c == b'\t'));
        if text {
            proto::interpret(&mut m);
        } else {
            m.format = 2;
            m.text = d
                .data
                .iter()
                .take(512)
                .map(|b| format!("{b:02X}"))
                .collect::<Vec<_>>()
                .join(" ");
        }
        self.ok_n += 1;
        let addr = proto::address_hex(m.address);
        let one_line = m.text.replace('\n', " ").trim().to_string();
        let kind = if d.hdr.kind == 1 {
            "alert"
        } else {
            "self-timed"
        };
        self.last_text = format!("{addr} seq {}", d.hdr.sequence);
        let chan = if m.channel > 0 {
            format!(" ch {}", m.channel)
        } else {
            String::new()
        };
        out.decodes.push(
            Decode::new(
                self.mode,
                format!(
                    "HRDCP {addr}{chan} seq {} {kind}, {} bytes: {}",
                    d.hdr.sequence,
                    d.data.len(),
                    one_line.chars().take(100).collect::<String>()
                ),
            )
            .field("address", &addr)
            .field("address_bits_fixed", m.address_fixed)
            .field("channel", m.channel)
            .field("freq_hz", format!("{:.0}", m.freq_hz))
            .field("sequence", d.hdr.sequence)
            .field("type", kind)
            .field("health", hp::health_text(d.hdr.health))
            .field(
                "compression",
                match d.hdr.compression {
                    0 => "none",
                    1 => "gzip",
                    _ => "other",
                },
            )
            .field("bytes", d.data.len())
            .field("frames", d.frames)
            .field("rs_corrected", d.rs_corrected)
            .field("crc", "good")
            .field("snr_db", format!("{:.1}", m.snr_db))
            .field(
                "format",
                ["ASCII", "pseudo-binary", "binary"][m.format.clamp(0, 2) as usize],
            )
            .field("text", &one_line)
            .field("fields", m.fields.join("; ")),
        );
        match self.plats.iter().position(|p| p.address == m.address) {
            Some(i) => {
                let p = self.plats.remove(i);
                self.plats.insert(0, p);
            }
            None => self.plats.insert(
                0,
                Platform {
                    address: m.address,
                    count: 0,
                    channel: 0,
                    sequence: 0,
                    snr_db: 0.0,
                    last: String::new(),
                },
            ),
        }
        let p = &mut self.plats[0];
        p.count += 1;
        p.channel = m.channel;
        p.sequence = d.hdr.sequence;
        p.snr_db = m.snr_db;
        p.last = one_line.chars().take(80).collect();
        self.plats.truncate(PLAT_MAX);
        self.dirty = true;
    }

    fn estimate_carrier(s: &mut Slot) {
        let (a, b) = (
            (0.02 * s.rs) as usize,
            ((0.45 * s.rs) as usize).min(s.z.len()),
        );
        let mut w: Vec<Cd> = Vec::with_capacity(b.saturating_sub(a));
        let mut acc = Cd::new(0.0, 0.0);
        for n in a..b {
            let v = s.z[n];
            acc += Cd::new(v.re as f64, v.im as f64);
            if n >= a + 16 {
                let u = s.z[n - 16];
                acc -= Cd::new(u.re as f64, u.im as f64);
            }
            if n >= a + 15 {
                w.push(acc);
            }
        }
        let lag_est = |lag: usize, f: f64| {
            let mut r = Cd::new(0.0, 0.0);
            for n in 0..w.len().saturating_sub(lag) {
                r += w[n + lag] * w[n].conj();
            }
            r *= Cd::from_polar(1.0, -2.0 * PI * f * lag as f64 / s.rs);
            let f = f + r.arg() * s.rs / (2.0 * PI * lag as f64);
            if f.is_finite() { f } else { 0.0 }
        };
        let f1 = lag_est(16, 0.0);
        s.f0 = lag_est(128, f1);
        s.have_f = true;
        let w0 = -2.0 * PI * s.f0 / s.rs;
        s.drot = Complex32::new(w0.cos() as f32, w0.sin() as f32);
        let mut dph = Cd::new(1.0, 0.0);
        let dr = Cd::from_polar(1.0, w0);
        for v in &mut s.z {
            *v *= Complex32::new(dph.re as f32, dph.im as f32);
            dph *= dr;
        }
        dph /= dph.norm();
        s.dph = Complex32::new(dph.re as f32, dph.im as f32);
    }

    fn filter_to(s: &mut Slot) {
        let z_end = s.zb + s.z.len() as i64;
        while s.y_next + s.l < z_end {
            let c = s.y_next - s.zb;
            let mut v = Complex32::default();
            for k in -s.l..=s.l {
                let j = c + k;
                if j >= 0 {
                    v += s.z[j as usize] * s.h[(k + s.l) as usize];
                }
            }
            s.y.push(v);
            s.y_next += 1;
        }
    }

    fn find_marker(s: &mut Slot, r: &[i8]) -> bool {
        let off: Vec<usize> = (0..NREF)
            .map(|k| (k as f64 * s.p).round() as usize)
            .collect();
        let last = s.y.len() as i64 - off[NREF - 1] as i64 - 2;
        let (mut best, mut bi) = (0.0f64, -1i64);
        let mut bc = [Complex32::default(); CHUNKS];
        let mut i = (0.05 * s.rs) as i64;
        while i < last {
            let (mut m, mut mag) = (0.0f64, 0.0f64);
            let mut cc = [Complex32::default(); CHUNKS];
            for c in 0..CHUNKS {
                let mut a = Complex32::default();
                for k in c * CHUNK..(c + 1) * CHUNK {
                    let v = s.y[i as usize + off[k]];
                    a += v * r[k] as f32;
                    mag += v.norm() as f64;
                }
                cc[c] = a;
                m += a.norm() as f64;
            }
            let rho = m / (mag + 1e-20);
            if rho > best {
                best = rho;
                bi = i;
                bc = cc;
            }
            i += 1;
        }
        if bi < 0 || best < 0.5 {
            return false;
        }
        let mut ph = [0.0f64; CHUNKS];
        let mut xs = [0.0f64; CHUNKS];
        let mut sum_mag = 0.0;
        for c in 0..CHUNKS {
            ph[c] = bc[c].arg() as f64;
            xs[c] = (c * CHUNK) as f64 + 0.5 * (CHUNK - 1) as f64;
            sum_mag += bc[c].norm() as f64;
            if c > 0 {
                while ph[c] - ph[c - 1] > PI {
                    ph[c] -= 2.0 * PI;
                }
                while ph[c] - ph[c - 1] < -PI {
                    ph[c] += 2.0 * PI;
                }
            }
        }
        let mx = xs.iter().sum::<f64>() / CHUNKS as f64;
        let my = ph.iter().sum::<f64>() / CHUNKS as f64;
        let (mut sxy, mut sxx) = (0.0, 0.0);
        for c in 0..CHUNKS {
            sxy += (xs[c] - mx) * (ph[c] - my);
            sxx += (xs[c] - mx) * (xs[c] - mx);
        }
        let slope = if sxx > 0.0 { sxy / sxx } else { 0.0 };
        s.omega = slope;
        s.theta = my + slope * (NREF as f64 - mx) - PI / 4.0;
        s.amp = ((sum_mag / (NREF as f64 * 2f64.sqrt())) as f32).max(1e-12);
        s.t = bi as f64 + NREF as f64 * s.p;
        s.pn = s.p;
        s.state = 1;
        s.vit.reset();
        s.nsym = 0;
        s.hdr_done = false;
        s.need_frames = 1;
        s.have_prev = false;
        s.evm = 0.0;
        true
    }

    /// Some(decoded) when the message is complete, Err(()) on a failure.
    fn demod(s: &mut Slot) -> std::result::Result<Option<Decoded>, ()> {
        let (kp, ki) = (0.0055, 3.1e-5);
        let (tkp, tki) = (0.02, 0.0002);
        while s.t + s.pn * 0.5 + 3.0 < s.y.len() as f64 {
            let ra = Complex32::from_polar(1.0 / s.amp, -s.theta as f32);
            let rb = Complex32::from_polar(1.0 / s.amp, -(s.theta + 0.5 * s.omega) as f32);
            let a = interp(&s.y, s.t) * ra;
            let b = interp(&s.y, s.t + 0.5 * s.pn) * rb;
            let (i, q) = (a.re, b.im);
            let sg = |v: f32| if v >= 0.0 { 1.0 } else { -1.0 };
            let ep = sg(i) * a.im as f64 - sg(q) * b.re as f64;
            let ep = if ep.is_finite() { ep } else { 0.0 };
            s.omega += ki * ep;
            s.theta += s.omega + kp * ep;
            if s.theta > PI {
                s.theta -= 2.0 * PI;
            } else if s.theta < -PI {
                s.theta += 2.0 * PI;
            }
            if !s.theta.is_finite() || !s.omega.is_finite() {
                return Err(());
            }
            let mut et = 0.0f64;
            if s.have_prev {
                et = (s.prev_b.re * (s.prev_i - i) + a.im * (s.prev_q - q)) as f64;
            }
            let et = if et.is_finite() {
                et.clamp(-2.0, 2.0)
            } else {
                0.0
            };
            s.pn = (s.pn + tki * et).clamp(s.p * 0.998, s.p * 1.002);
            s.t += s.pn + tkp * et;
            s.prev_b = b;
            s.prev_i = i;
            s.prev_q = q;
            s.have_prev = true;
            s.evm += (((i.abs() - 1.0).powi(2) + (q.abs() - 1.0).powi(2)) as f64 - s.evm) * 0.002;
            let qz = |v: f32| (v * 32.0).round().clamp(-127.0, 127.0) as i32;
            s.vit.push(qz(-i), qz(q));
            s.nsym += 1;
            if !s.hdr_done && s.vit.out().len() >= hp::FRAME_CODED * 8 {
                let mut d = Decoded::default();
                hp::decode_message(&pack_bits(s.vit.out(), hp::FRAME_CODED), &mut d);
                if !d.header_ok {
                    return Err(());
                }
                s.hdr_done = true;
                s.need_frames =
                    hp::frames_for(hp::HEADER_BYTES + d.hdr.length as usize + hp::CRC_BYTES);
            }
            if s.hdr_done && s.nsym >= (s.need_frames * hp::FRAME_CODED * 8 + 8) as u64 {
                s.vit.flush();
                let mut d = Decoded::default();
                hp::decode_message(
                    &pack_bits(s.vit.out(), s.need_frames * hp::FRAME_CODED),
                    &mut d,
                );
                return Ok(Some(d));
            }
            if s.nsym as f64 > MAX_MSG_SEC * hp::SYMBOL_RATE {
                return Err(());
            }
        }
        let drop = s.t.floor() as i64 - 64;
        if drop > 40_000 {
            let d = drop as usize;
            s.z.drain(..d.min(s.z.len()));
            s.y.drain(..d.min(s.y.len()));
            s.zb += drop;
            s.t -= drop as f64;
        }
        Ok(None)
    }

    fn step_slot(&mut self, si: usize, r: &[i8], out: &mut RxOutput) {
        let s = &mut self.slots[si];
        if s.state == 2 {
            return;
        }
        if !s.have_f {
            if (s.z.len() as f64) < 0.46 * s.rs {
                return;
            }
            Self::estimate_carrier(s);
        }
        Self::filter_to(s);
        if s.state == 0 {
            let have = s.z.len() as f64 / s.rs;
            if (s.tries == 0 && have >= 2.6) || (s.tries == 1 && have >= 4.5) {
                s.tries += 1;
                if !Self::find_marker(s, r) && s.tries >= 2 {
                    self.fail(si, false);
                    return;
                }
            }
        }
        let s = &mut self.slots[si];
        if s.state == 1 {
            match Self::demod(s) {
                Ok(Some(d)) => self.finish(si, &d, out),
                Ok(None) => {}
                Err(()) => self.fail(si, true),
            }
        }
    }

    fn process_slots(&mut self, x: &[Complex32], r: &[i8], out: &mut RxOutput) {
        for si in 0..self.slots.len() {
            let s = &mut self.slots[si];
            if s.state == 2 {
                continue;
            }
            for &v in x {
                let y = v * s.ph;
                s.ph *= s.rot;
                s.renorm += 1;
                if s.renorm >= 2048 {
                    s.renorm = 0;
                    s.ph /= s.ph.norm();
                    s.dph /= s.dph.norm();
                }
                if let Some(mut zz) = s.cic.push(y) {
                    if s.have_f {
                        zz *= s.dph;
                        s.dph *= s.drot;
                    }
                    s.z.push(zz);
                }
            }
            self.step_slot(si, r, out);
        }
        self.slots.retain(|s| s.state != 2);
    }

    fn table(&self) -> TableOut {
        TableOut {
            key: "hrdcp_platforms".into(),
            title: "Meteosat HRDCP platforms".into(),
            columns: [
                "Address",
                "Messages",
                "Channel",
                "Sequence",
                "SNR dB",
                "Last message",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows: self
                .plats
                .iter()
                .map(|p| {
                    vec![
                        proto::address_hex(p.address),
                        p.count.to_string(),
                        if p.channel > 0 {
                            p.channel.to_string()
                        } else {
                            "-".into()
                        },
                        p.sequence.to_string(),
                        format!("{:.1}", p.snr_db),
                        p.last.clone(),
                    ]
                })
                .collect(),
        }
    }
}

impl Receiver for HrdcpReceiver {
    fn mode(&self) -> ModeId {
        self.mode
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let r = hp::ref_symbols();
        for chunk in iq.chunks(65536) {
            let x: Vec<Complex32> = chunk
                .iter()
                .map(|v| {
                    if v.re.is_finite() && v.im.is_finite() {
                        *v
                    } else {
                        Complex32::default()
                    }
                })
                .collect();
            for (i, &v) in x.iter().enumerate() {
                self.fr[self.fill] = v * self.win[self.fill];
                self.fill += 1;
                if self.fill == self.n {
                    self.fill = 0;
                    let mut t = self.fr.clone();
                    self.fft.forward(&mut t);
                    for (a, v) in self.acc.iter_mut().zip(&t) {
                        *a += v.norm_sqr() as f64;
                    }
                    self.frames += 1;
                    if self.frames >= self.m {
                        self.frames = 0;
                        self.time_sec = (self.n_in + i as u64 + 1) as f64 / self.rate;
                        self.spectrum_done();
                    }
                }
            }
            self.n_in += x.len() as u64;
            self.time_sec = self.n_in as f64 / self.rate;
            self.process_slots(&x, &r, out);
        }
        if self.dirty {
            self.dirty = false;
            out.tables.push(self.table());
        }
    }

    fn status(&self) -> RxStatus {
        let best = self
            .slots
            .iter()
            .map(|s| s.snr)
            .fold(None, |a: Option<f32>, v| Some(a.map_or(v, |a| a.max(v))));
        let text = if self.ok_n == 0 && self.slots.is_empty() {
            "Meteosat HRDCP: no platform heard".to_string()
        } else {
            let rx = self.slots.iter().filter(|s| s.state == 1).count();
            format!(
                "Meteosat HRDCP: {} messages from {} platforms, {} receiving{}",
                self.ok_n,
                self.plats.len(),
                rx,
                if self.last_text.is_empty() {
                    String::new()
                } else {
                    format!("; last {}", self.last_text)
                }
            )
        };
        RxStatus {
            locked: self.ok_n > 0,
            level_db: self.noise_db,
            snr_db: best,
            text,
            decodes: self.ok_n,
        }
    }

    fn reset(&mut self) {
        self.slots.clear();
        self.cands.clear();
        self.ignore.clear();
        self.fill = 0;
        self.frames = 0;
        self.acc.fill(0.0);
    }

    fn params(&self) -> Vec<Param> {
        vec![Param::float(
            "threshold_db",
            "Carrier threshold (dB)",
            self.thr_db,
            6.0,
            25.0,
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        if key != "threshold_db" {
            return Err(onair_core::Error::Unsupported(format!(
                "no setting \"{key}\""
            )));
        }
        let v: f64 = value
            .trim()
            .parse()
            .map_err(|_| onair_core::Error::Format(format!("\"{value}\": not a number")))?;
        if !v.is_finite() {
            return Err(onair_core::Error::Format(format!(
                "\"{value}\": not a number"
            )));
        }
        self.thr_db = v.clamp(6.0, 25.0);
        Ok(())
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        self.centre = center + offset;
    }
}
