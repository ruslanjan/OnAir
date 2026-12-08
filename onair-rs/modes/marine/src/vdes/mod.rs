// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! VDES (ITU-R M.2092): ASM messages on channels 2027 / 2028 (161.950 / 162.000 MHz, GMSK 9.6 kbit/s with the AIS
//! framing, CRC checked) decoded, AIS-like ones with their position; VDE-TER bursts on the 100 kHz channels of
//! 157.2 and 161.8 MHz detected with bandwidth (25 / 50 / 100 kHz from the 25 kHz sub-channels they occupy), level,
//! carrier offset and modulation class (pi/4-QPSK, 8PSK or 16QAM from the symbol statistics); VDE-TER content is
//! not decoded. Port of core/src/vdes (vdes_rx.cpp, vdes_gen.cpp); the ASM physical layer is the AIS one (gmsk.rs).
//!
//! Input: 480 kHz complex centred on the tuned frequency (161.9 MHz by default: the ASM channels at +50 and +100
//! kHz, the 161.8 MHz VDE-TER channel at -100 kHz). Channels outside the span are skipped.

pub mod gmsk;

#[cfg(test)]
mod tests;

use crate::util::Rng;
use onair_core::{
    Complex32, Decode, Generator, Hz, ModeId, Receiver, RxOutput, RxStatus, TableOut,
};
use onair_dsp::{FirDecimator, Mixer};
use onair_mode_cw::common::FftPlan;
use onair_proto::mmsi::acceptable_ais;
use onair_proto::msg::{Msg, decode_message};
use std::collections::VecDeque;
use std::f64::consts::PI;

pub const ID: ModeId = ModeId("vdes");
pub const RATE: f64 = 480_000.0;
pub const DEFAULT_DIAL: f64 = 161.9e6;
pub const ASM_HZ: [f64; 2] = [161.950e6, 162.000e6];
pub const VDE_BAND_HZ: [f64; 2] = [157.2e6, 161.8e6];
pub const SYM_RATE_25: f64 = 19_200.0;
pub const ROLLOFF: f64 = 0.3;

// ---- ASM
const KW: usize = 24;
const RING: usize = 1 << 15;
const NB_BLOCK: usize = 960;
const NB_BLOCKS: usize = 64;
const MAX_BURST: usize = 14_400;
const PRE: usize = 480;
const POST: usize = 120;

// ---- VDE-TER
const WORK: f64 = 240_000.0;
const NF: usize = 256;
const HOP: usize = 128;
const DF: f64 = WORK / NF as f64;
const VRING: usize = 1 << 17;
const WARM_FRAMES: usize = 300;
const ON_RATIO: f64 = 3.2;
const OFF_RATIO: f64 = 2.0;
const END_FRAMES: i32 = 4;
const MIN_FRAMES: i32 = 12;
const MAX_FRAMES: i32 = 900;

pub const MOD_NAMES: [&str; 4] = ["unknown", "pi/4-QPSK", "8PSK", "16QAM"];

/// One ASM channel: mixed to 0 Hz, 48 kHz, a power detector cutting bursts for the AIS physical layer.
struct AsmChan {
    letter: char,
    on: bool,
    mix: Mixer,
    dec: FirDecimator<Complex32>,
    buf: Vec<Complex32>,
    ring: Vec<Complex32>,
    total: usize,
    pw: VecDeque<f32>,
    pw_sum: f64,
    blk_sum: f64,
    blk_n: usize,
    blocks: VecDeque<f64>,
    nf: f64,
    burst: Option<usize>,
    pending: VecDeque<(usize, usize)>,
}

impl AsmChan {
    fn new(letter: char) -> AsmChan {
        AsmChan {
            letter,
            on: false,
            mix: Mixer::new(RATE, 0.0),
            dec: FirDecimator::new(10, 0.8),
            buf: Vec::new(),
            ring: vec![Complex32::default(); RING],
            total: 0,
            pw: VecDeque::new(),
            pw_sum: 0.0,
            blk_sum: 0.0,
            blk_n: 0,
            blocks: VecDeque::new(),
            nf: 0.0,
            burst: None,
            pending: VecDeque::new(),
        }
    }

    /// The samples in, the bursts out: (segment, core start, core end, SNR dB).
    fn process(&mut self, x: &[Complex32], cut: &mut Vec<(Vec<Complex32>, usize, usize, f64)>) {
        let mut m = std::mem::take(&mut self.buf);
        self.mix.process(x, &mut m);
        let mut y = Vec::new();
        self.dec.process(&m, &mut y);
        self.buf = m;
        for v in y {
            self.ring[self.total % RING] = v;
            self.total += 1;
            let p = v.norm_sqr();
            self.pw.push_back(p);
            self.pw_sum += f64::from(p);
            if self.pw.len() > KW {
                self.pw_sum -= f64::from(self.pw.pop_front().unwrap_or(0.0));
            }
            let ps = (self.pw_sum / KW as f64).max(0.0);
            self.blk_sum += f64::from(p);
            self.blk_n += 1;
            if self.blk_n == NB_BLOCK {
                self.blocks.push_back(self.blk_sum / NB_BLOCK as f64);
                if self.blocks.len() > NB_BLOCKS {
                    self.blocks.pop_front();
                }
                self.nf = self.blocks.iter().copied().fold(f64::INFINITY, f64::min);
                self.blk_sum = 0.0;
                self.blk_n = 0;
            }
            if self.blocks.is_empty() || !(self.nf > 0.0) {
                continue;
            }
            let i = self.total - 1;
            match self.burst {
                None => {
                    if ps > 5.0 * self.nf {
                        self.burst = Some(i.saturating_sub(KW));
                    }
                }
                Some(s) => {
                    if ps < 2.0 * self.nf || i - s > MAX_BURST {
                        self.pending.push_back((s, i));
                        self.burst = None;
                    }
                }
            }
            while let Some(&(s, e)) = self.pending.front() {
                if self.total < e + POST {
                    break;
                }
                self.pending.pop_front();
                if e < s + 40 {
                    continue;
                }
                let oldest = self.total.saturating_sub(RING);
                let s0 = s.saturating_sub(PRE).max(oldest);
                let e0 = (e + POST).min(self.total);
                if e0 <= s0 + 200 {
                    continue;
                }
                let seg: Vec<Complex32> = (s0..e0).map(|k| self.ring[k % RING]).collect();
                let (c0, c1) = (s - s0.min(s), e - s0);
                let a = (c0 + KW).min(seg.len());
                let b = c1.saturating_sub(KW).min(seg.len());
                let snr = if b > a + 10 {
                    let p = seg[a..b]
                        .iter()
                        .map(|v| f64::from(v.norm_sqr()))
                        .sum::<f64>()
                        / (b - a) as f64;
                    10.0 * ((p - self.nf).max(1e-12) / self.nf).log10()
                } else {
                    0.0
                };
                cut.push((seg, c0, c1, snr));
            }
        }
    }
}

/// A VDE-TER burst.
#[derive(Debug, Clone, PartialEq)]
pub struct VdeBurst {
    pub band: usize,
    pub time: f64,
    pub bw_khz: u32,
    pub centre_mhz: f64,
    pub cfo_hz: f64,
    pub rssi_db: f64,
    pub snr_db: f64,
    pub dur_ms: f64,
    /// Index into [`MOD_NAMES`].
    pub modulation: usize,
    pub cv: f64,
    pub psi: f64,
    pub n_sym: usize,
}

struct Band {
    on: bool,
    mix: Mixer,
    dec: FirDecimator<Complex32>,
    buf: Vec<Complex32>,
    ring: Vec<Complex32>,
    total: u64,
    pend: VecDeque<Complex32>,
    frame: u64,
    warm: [f64; 4],
    warm_n: usize,
    nf: [f64; 4],
    nf_known: bool,
    level: f64,
    sub_on: [bool; 4],
    burst: bool,
    b0: u64,
    quiet: i32,
    frames: i32,
    n_acc: i32,
    sum_p: [f64; 4],
    sum_n: [f64; 4],
    act: [i32; 4],
    bacc: Vec<f64>,
}

impl Band {
    fn new() -> Band {
        Band {
            on: false,
            mix: Mixer::new(RATE, 0.0),
            dec: FirDecimator::new(2, 0.8),
            buf: Vec::new(),
            ring: vec![Complex32::default(); VRING],
            total: 0,
            pend: VecDeque::new(),
            frame: 0,
            warm: [0.0; 4],
            warm_n: 0,
            nf: [0.0; 4],
            nf_known: false,
            level: 0.0,
            sub_on: [false; 4],
            burst: false,
            b0: 0,
            quiet: 0,
            frames: 0,
            n_acc: 0,
            sum_p: [0.0; 4],
            sum_n: [0.0; 4],
            act: [0; 4],
            bacc: vec![0.0; NF],
        }
    }
}

fn sub_of_bin(k: usize) -> Option<usize> {
    let f = if k < NF / 2 {
        k as f64
    } else {
        k as f64 - NF as f64
    } * DF;
    if !(-50_000.0..50_000.0).contains(&f) {
        return None;
    }
    Some(((f + 50_000.0) / 25_000.0).floor() as usize)
}

fn rrc(t: f64, b: f64) -> f64 {
    if t.abs() < 1e-9 {
        return 1.0 - b + 4.0 * b / PI;
    }
    if (t.abs() - 1.0 / (4.0 * b)).abs() < 1e-6 {
        return b / 2f64.sqrt()
            * ((1.0 + 2.0 / PI) * (PI / (4.0 * b)).sin()
                + (1.0 - 2.0 / PI) * (PI / (4.0 * b)).cos());
    }
    ((PI * t * (1.0 - b)).sin() + 4.0 * b * t * (PI * t * (1.0 + b)).cos())
        / (PI * t * (1.0 - 16.0 * b * b * t * t))
}

fn rrc_taps(sps: f64, beta: f64) -> Vec<f32> {
    let half = (6.0 * sps).round() as i64;
    let h: Vec<f64> = (-half..=half).map(|i| rrc(i as f64 / sps, beta)).collect();
    let e = h.iter().map(|v| v * v).sum::<f64>().sqrt();
    h.iter().map(|v| (v / e) as f32).collect()
}

/// The modulation class of a burst from its symbols: `cv` the spread of the magnitudes (16QAM), `psi` the mean of
/// cos(4 x the phase step) (-1 for pi/4-QPSK, about 0 for 8PSK).
pub fn classify_symbols(s: &[Complex32]) -> (usize, f64, f64) {
    if s.len() < 24 {
        return (0, 0.0, 0.0);
    }
    let mean = s.iter().map(|v| f64::from(v.norm())).sum::<f64>() / s.len() as f64;
    if !(mean > 0.0) {
        return (0, 0.0, 0.0);
    }
    let var = s
        .iter()
        .map(|v| (f64::from(v.norm()) / mean - 1.0).powi(2))
        .sum::<f64>();
    let cv = (var / s.len() as f64).sqrt();
    let mut psi = 0.0;
    for k in 1..s.len() {
        let d = s[k] * s[k - 1].conj();
        psi += (4.0 * f64::from(d.im).atan2(f64::from(d.re))).cos();
    }
    psi /= (s.len() - 1) as f64;
    let m = if cv > 0.18 {
        3
    } else if psi < -0.55 {
        1
    } else if psi.abs() < 0.45 {
        2
    } else {
        0
    };
    (m, cv, psi)
}

pub struct VdesReceiver {
    dial: Hz,
    asm: [AsmChan; 2],
    band: [Band; 2],
    taps: Vec<f32>,
    mf: [Vec<f32>; 3],
    fft: FftPlan,
    win: Vec<f32>,
    w_norm: f64,
    n_in: u64,
    level: f32,
    asm_ok: [u64; 2],
    asm_bad: u64,
    vde: u64,
    vde_by_mod: [u64; 4],
    bursts: VecDeque<VdeBurst>,
    asms: VecDeque<Vec<String>>,
    nmea_seq: u32,
    last_snr: Option<f64>,
}

impl Default for VdesReceiver {
    fn default() -> Self {
        Self::new()
    }
}

fn hex_of(bits: &[u8]) -> String {
    bits.chunks(8)
        .map(|c| {
            let v = c
                .iter()
                .enumerate()
                .fold(0u8, |a, (k, &b)| a | ((b & 1) << (7 - k)));
            format!("{v:02X}")
        })
        .collect()
}

fn to_nmea(bits: &[u8], ch: char, seq: u32) -> Vec<String> {
    use onair_proto::nmea;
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

impl VdesReceiver {
    pub fn new() -> VdesReceiver {
        let win: Vec<f32> = (0..NF)
            .map(|i| (0.5 - 0.5 * (2.0 * PI * (i as f64 + 0.5) / NF as f64).cos()) as f32)
            .collect();
        let w_norm = win.iter().map(|&w| f64::from(w * w)).sum();
        let mut r = VdesReceiver {
            dial: DEFAULT_DIAL,
            asm: [AsmChan::new('A'), AsmChan::new('B')],
            band: [Band::new(), Band::new()],
            taps: gmsk::narrow_taps(),
            mf: [0, 1, 2].map(|i| rrc_taps(WORK / (SYM_RATE_25 * f64::from(1 << i)), ROLLOFF)),
            fft: FftPlan::new(NF),
            win,
            w_norm,
            n_in: 0,
            level: -200.0,
            asm_ok: [0; 2],
            asm_bad: 0,
            vde: 0,
            vde_by_mod: [0; 4],
            bursts: VecDeque::new(),
            asms: VecDeque::new(),
            nmea_seq: 0,
            last_snr: None,
        };
        r.plan();
        r
    }

    fn plan(&mut self) {
        for (k, a) in self.asm.iter_mut().enumerate() {
            let f = ASM_HZ[k] - self.dial;
            a.on = f.abs() + 20_000.0 <= 0.46 * RATE;
            a.mix.set_shift(-f);
        }
        for (k, b) in self.band.iter_mut().enumerate() {
            let f = VDE_BAND_HZ[k] - self.dial;
            b.on = f.abs() + 62_000.0 <= 0.46 * RATE;
            b.mix.set_shift(-f);
        }
    }

    fn now(&self) -> f64 {
        self.n_in as f64 / RATE
    }

    fn on_asm(&mut self, ch: usize, bits: &[u8], snr: f64, cfo: f64, out: &mut RxOutput) {
        let letter = self.asm[ch].letter;
        let hex = hex_of(bits);
        let mut d = Decode::new(
            ID,
            format!(
                "ASM channel {} ({:.3} MHz): {} bits",
                letter,
                ASM_HZ[ch] / 1e6,
                bits.len()
            ),
        )
        .field("channel", letter)
        .field("bits", bits.len())
        .field("hex", &hex)
        .field("snr_db", format!("{snr:.1}"))
        .field("cfo_hz", format!("{cfo:+.0}"));
        let mut m = Msg::default();
        let decoded = decode_message(bits, &mut m);
        if acceptable_ais(m.typ, m.valid != 0, m.mmsi, decoded) {
            d.summary = format!(
                "ASM channel {letter}: AIS-like message {} from MMSI {:09}",
                m.typ, m.mmsi
            );
            d = d
                .field("ais_type", m.typ)
                .field("mmsi", format!("{:09}", m.mmsi));
            let s = to_nmea(bits, letter, self.nmea_seq);
            if s.len() > 1 {
                self.nmea_seq = (self.nmea_seq + 1) % 10;
            }
            for v in s {
                d = d.field("nmea", v);
            }
            if m.has_pos != 0
                && m.lat.is_finite()
                && m.lon.is_finite()
                && m.lat.abs() <= 90.0
                && m.lon.abs() <= 180.0
            {
                d = d
                    .field("sog_kn", format!("{:.1}", m.sog))
                    .field("cog", format!("{:.1}", m.cog))
                    .at(m.lat, m.lon);
            }
        }
        self.asm_ok[ch] += 1;
        self.last_snr = Some(snr);
        let row = vec![
            format!("{:.2}", self.now()),
            letter.to_string(),
            bits.len().to_string(),
            format!("{snr:.1}"),
            hex.chars().take(48).collect(),
        ];
        self.asms.push_front(row);
        self.asms.truncate(200);
        out.decodes.push(d);
        out.tables.push(TableOut {
            key: "vdes_asm".into(),
            title: "ASM frames".into(),
            columns: ["Time (s)", "Channel", "Bits", "SNR dB", "Data"]
                .iter()
                .map(|s| (*s).to_owned())
                .collect(),
            rows: self.asms.iter().cloned().collect(),
        });
    }

    fn on_frame(&mut self, b: usize, out: &mut RxOutput) {
        let per = 1.0 / (NF as f64 * self.w_norm);
        let mut w: Vec<Complex32> = {
            let bd = &self.band[b];
            bd.pend
                .iter()
                .take(NF)
                .zip(&self.win)
                .map(|(v, &h)| *v * h)
                .collect()
        };
        self.fft.run(&mut w);
        let mut p = [0.0f64; 4];
        let pk: Vec<f64> = w.iter().map(|v| f64::from(v.norm_sqr())).collect();
        for k in 0..NF {
            if let Some(s) = sub_of_bin(k) {
                p[s] += pk[k] * per;
            }
        }
        let bd = &mut self.band[b];
        bd.frame += 1;
        let tot: f64 = p.iter().sum();
        bd.level += 0.02 * (tot - bd.level);
        if !bd.nf_known {
            for s in 0..4 {
                bd.warm[s] += p[s];
            }
            bd.warm_n += 1;
            if bd.warm_n >= WARM_FRAMES {
                let mut mn = f64::INFINITY;
                for s in 0..4 {
                    bd.warm[s] /= bd.warm_n as f64;
                    mn = mn.min(bd.warm[s]);
                }
                for s in 0..4 {
                    bd.nf[s] = bd.warm[s].min(mn * 1.26).max(1e-30);
                }
                bd.nf_known = true;
            }
            return;
        }
        let mut any = false;
        for s in 0..4 {
            if p[s] < bd.nf[s] {
                bd.nf[s] += 0.2 * (p[s] - bd.nf[s]);
            } else if !bd.sub_on[s] && p[s] < 2.5 * bd.nf[s] {
                bd.nf[s] += 0.004 * (p[s] - bd.nf[s]);
            }
            bd.nf[s] = bd.nf[s].max(1e-30);
            if !bd.sub_on[s] && p[s] > ON_RATIO * bd.nf[s] {
                bd.sub_on[s] = true;
            } else if bd.sub_on[s] && p[s] < OFF_RATIO * bd.nf[s] {
                bd.sub_on[s] = false;
            }
            any |= bd.sub_on[s];
        }
        if any {
            if !bd.burst {
                bd.burst = true;
                bd.b0 = bd.frame - 1;
                bd.quiet = 0;
                bd.frames = 0;
                bd.n_acc = 0;
                bd.sum_p = [0.0; 4];
                bd.sum_n = [0.0; 4];
                bd.act = [0; 4];
                bd.bacc.iter_mut().for_each(|v| *v = 0.0);
            }
            bd.quiet = 0;
        } else if bd.burst {
            bd.quiet += 1;
        }
        if bd.burst {
            if any {
                bd.n_acc += 1;
                bd.frames = (bd.frame - bd.b0) as i32;
                for s in 0..4 {
                    bd.sum_p[s] += p[s];
                    bd.sum_n[s] += bd.nf[s];
                    if bd.sub_on[s] {
                        bd.act[s] += 1;
                    }
                }
                for k in 0..NF {
                    bd.bacc[k] += pk[k];
                }
            }
            if bd.quiet >= END_FRAMES || (bd.frame - bd.b0) as i32 >= MAX_FRAMES {
                self.end_burst(b, out);
            }
        }
    }

    fn end_burst(&mut self, b: usize, out: &mut RxOutput) {
        let bd = &mut self.band[b];
        let frames = bd.frames;
        let n_acc = bd.n_acc.max(1);
        bd.burst = false;
        if frames < MIN_FRAMES {
            return;
        }
        let need = 2.max((0.4 * f64::from(n_acc)) as i32);
        let occ: Vec<usize> = (0..4).filter(|&s| bd.act[s] >= need).collect();
        let (Some(&first), Some(&last)) = (occ.first(), occ.last()) else {
            return;
        };
        let span = last - first + 1;
        let bw: u32 = match span {
            1 => 25,
            2 => 50,
            _ => 100,
        };
        let centre = if bw == 100 {
            0.0
        } else {
            ((first + last) as f64 / 2.0 - 1.5) * 25_000.0
        };
        let (mut pp, mut nn) = (0.0, 0.0);
        for s in first..=last {
            pp += bd.sum_p[s];
            nn += bd.sum_n[s];
        }
        let act = f64::from(n_acc);
        let nb = (0..NF)
            .filter(|&k| sub_of_bin(k).is_some_and(|s| s >= first && s <= last))
            .count()
            .max(1);
        let nbin = nn / act / nb as f64;
        let lim = f64::from(bw) / 2.0 * 1000.0 * 1.15;
        let (mut sw, mut sx) = (0.0, 0.0);
        for k in 0..NF {
            let f = if k < NF / 2 {
                k as f64
            } else {
                k as f64 - NF as f64
            } * DF;
            if (f - centre).abs() > lim {
                continue;
            }
            let val = bd.bacc[k] / act / NF as f64 / self.w_norm - nbin;
            if val > 0.0 {
                sw += val;
                sx += val * (f - centre);
            }
        }
        let cfo = if sw > 0.0 { sx / sw } else { 0.0 };
        let mut v = VdeBurst {
            band: b,
            time: bd.b0 as f64 * HOP as f64 / WORK,
            bw_khz: bw,
            centre_mhz: (VDE_BAND_HZ[b] + centre + cfo) / 1e6,
            cfo_hz: cfo,
            rssi_db: 10.0 * (pp / act).max(1e-12).log10(),
            snr_db: if nn > 0.0 {
                10.0 * ((pp - nn) / nn).max(1e-3).log10()
            } else {
                0.0
            },
            dur_ms: f64::from(frames) * HOP as f64 / WORK * 1000.0,
            modulation: 0,
            cv: 0.0,
            psi: 0.0,
            n_sym: 0,
        };
        let s0 = bd.b0 * HOP as u64;
        let s1 = (bd.b0 + frames as u64) * HOP as u64 + NF as u64;
        self.classify(b, s0, s1, centre + cfo, bw, &mut v);
        self.vde += 1;
        self.vde_by_mod[v.modulation] += 1;
        let mut d = Decode::new(
            ID,
            format!(
                "VDE-TER burst {:.1} MHz: {} kHz, {}, {:.1} ms, SNR {:.1} dB",
                VDE_BAND_HZ[b] / 1e6,
                v.bw_khz,
                MOD_NAMES[v.modulation],
                v.dur_ms,
                v.snr_db
            ),
        )
        .field("kind", "VDE-TER burst")
        .field("band_mhz", format!("{:.1}", VDE_BAND_HZ[b] / 1e6))
        .field("bandwidth_khz", v.bw_khz)
        .field("modulation", MOD_NAMES[v.modulation])
        .field("centre_mhz", format!("{:.4}", v.centre_mhz))
        .field("cfo_hz", format!("{:+.0}", v.cfo_hz))
        .field("duration_ms", format!("{:.1}", v.dur_ms))
        .field("snr_db", format!("{:.1}", v.snr_db))
        .field("rssi_db", format!("{:.1}", v.rssi_db));
        d = d
            .field("symbols", v.n_sym)
            .field("cv", format!("{:.3}", v.cv))
            .field("psi", format!("{:.3}", v.psi));
        out.decodes.push(d);
        self.bursts.push_front(v);
        self.bursts.truncate(300);
        out.tables.push(TableOut {
            key: "vdes_vde".into(),
            title: "VDE-TER bursts".into(),
            columns: [
                "Time (s)",
                "MHz",
                "kHz",
                "Modulation",
                "ms",
                "SNR dB",
                "Offset Hz",
            ]
            .iter()
            .map(|s| (*s).to_owned())
            .collect(),
            rows: self
                .bursts
                .iter()
                .map(|v| {
                    vec![
                        format!("{:.2}", v.time),
                        format!("{:.4}", v.centre_mhz),
                        v.bw_khz.to_string(),
                        MOD_NAMES[v.modulation].into(),
                        format!("{:.1}", v.dur_ms),
                        format!("{:.1}", v.snr_db),
                        format!("{:+.0}", v.cfo_hz),
                    ]
                })
                .collect(),
        });
    }

    fn classify(&self, b: usize, s0: u64, s1: u64, centre_hz: f64, bw: u32, out: &mut VdeBurst) {
        let bd = &self.band[b];
        if s1 <= s0 + 64 || bd.total < s1 || bd.total - s0 > VRING as u64 {
            return;
        }
        let bi = match bw {
            25 => 0,
            50 => 1,
            _ => 2,
        };
        let sps = WORK / (SYM_RATE_25 * f64::from(1 << bi));
        let n = (s1 - s0) as usize;
        let w = -2.0 * PI * centre_hz / WORK;
        let x: Vec<Complex32> = (0..n)
            .map(|i| {
                let v = bd.ring[((s0 + i as u64) % VRING as u64) as usize];
                let a = w * i as f64;
                v * Complex32::new(a.cos() as f32, a.sin() as f32)
            })
            .collect();
        let h = &self.mf[bi];
        let nt = h.len();
        if n < nt + (8.0 * sps) as usize {
            return;
        }
        let y: Vec<Complex32> = (0..=n - nt)
            .map(|i| {
                let mut acc = Complex32::default();
                for k in 0..nt {
                    acc += x[i + k] * h[k];
                }
                acc
            })
            .collect();
        let mut lo = (2.0 * sps) as usize;
        let mut hi = y.len().saturating_sub((2.0 * sps) as usize);
        let wl = (4.0 * sps) as usize;
        if y.len() > 3 * wl {
            let mut sm = vec![0.0f64; y.len() - wl + 1];
            let mut acc: f64 = y[..wl].iter().map(|v| f64::from(v.norm_sqr())).sum();
            let mut pk = 0.0f64;
            for i in 0..sm.len() {
                sm[i] = acc;
                pk = pk.max(acc);
                if i + wl < y.len() {
                    acc += f64::from(y[i + wl].norm_sqr()) - f64::from(y[i].norm_sqr());
                }
            }
            let (mut f, mut l) = (0, sm.len() - 1);
            while f < l && sm[f] < 0.5 * pk {
                f += 1;
            }
            while l > f && sm[l] < 0.5 * pk {
                l -= 1;
            }
            lo = lo.max(f + wl);
            hi = hi.min(l);
        }
        if hi <= lo + (30.0 * sps) as usize {
            return;
        }
        let (mut er, mut ei) = (0.0f64, 0.0f64);
        for i in lo..hi {
            let p = f64::from(y[i].norm_sqr());
            let a = 2.0 * PI * i as f64 / sps;
            er += p * a.cos();
            ei -= p * a.sin();
        }
        let th = ei.atan2(er);
        let mut first = -th / (2.0 * PI) * sps;
        while first < 0.0 {
            first += sps;
        }
        while first < lo as f64 {
            first += sps;
        }
        let mut s = Vec::new();
        let mut pos = first;
        while pos + 2.0 < hi as f64 {
            let i0 = pos as usize;
            if i0 >= 1 && i0 + 2 < y.len() {
                let u = (pos - i0 as f64) as f32;
                let (p0, p1, p2, p3) = (y[i0 - 1], y[i0], y[i0 + 1], y[i0 + 2]);
                s.push(
                    p1 + ((p2 - p0)
                        + ((p0 * 2.0 - p1 * 5.0 + p2 * 4.0 - p3)
                            + ((p1 - p2) * 3.0 + p3 - p0) * u)
                            * u)
                        * (0.5 * u),
                );
            }
            pos += sps;
        }
        let (m, cv, psi) = classify_symbols(&s);
        out.modulation = m;
        out.cv = cv;
        out.psi = psi;
        out.n_sym = s.len();
    }

    fn feed_band(&mut self, b: usize, x: &[Complex32], out: &mut RxOutput) {
        {
            let bd = &mut self.band[b];
            let mut m = std::mem::take(&mut bd.buf);
            bd.mix.process(x, &mut m);
            let mut y = Vec::new();
            bd.dec.process(&m, &mut y);
            bd.buf = m;
            for v in y {
                bd.ring[(bd.total % VRING as u64) as usize] = v;
                bd.total += 1;
                bd.pend.push_back(v);
            }
        }
        while self.band[b].pend.len() >= NF {
            self.on_frame(b, out);
            self.band[b].pend.drain(..HOP);
        }
    }
}

impl Receiver for VdesReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let x: Vec<Complex32> = iq.iter().map(|v| crate::util::clean(*v)).collect();
        let p = x.iter().map(|v| f64::from(v.norm_sqr())).sum::<f64>() / x.len() as f64;
        self.level = crate::util::db(p) as f32;
        self.n_in += x.len() as u64;
        for ch in 0..2 {
            if !self.asm[ch].on {
                continue;
            }
            let mut cut = Vec::new();
            self.asm[ch].process(&x, &mut cut);
            for (seg, c0, c1, snr) in cut {
                let r = gmsk::decode_burst(&seg, c0, c1, &self.taps);
                self.asm_bad += r.bad.max(0) as u64;
                for f in r.frames {
                    self.on_asm(ch, &f, snr, r.cfo_hz, out);
                }
            }
        }
        for b in 0..2 {
            if self.band[b].on {
                self.feed_band(b, &x, out);
            }
        }
    }

    fn status(&self) -> RxStatus {
        let ok = self.asm_ok[0] + self.asm_ok[1];
        let bands: Vec<String> = (0..2)
            .filter(|&b| self.band[b].on)
            .map(|b| format!("{:.1}", VDE_BAND_HZ[b] / 1e6))
            .collect();
        RxStatus {
            locked: ok > 0,
            level_db: self.level,
            snr_db: self.last_snr.map(|v| v as f32),
            text: format!(
                "ASM {} on A, {} on B, {} failed the check; VDE-TER ({} MHz) {} bursts: {} pi/4-QPSK, {} 8PSK, {} 16QAM, {} unclassified",
                self.asm_ok[0],
                self.asm_ok[1],
                self.asm_bad,
                if bands.is_empty() {
                    "out of the span".to_owned()
                } else {
                    bands.join(", ")
                },
                self.vde,
                self.vde_by_mod[1],
                self.vde_by_mod[2],
                self.vde_by_mod[3],
                self.vde_by_mod[0]
            ),
            decodes: ok + self.vde,
        }
    }

    fn reset(&mut self) {
        let dial = self.dial;
        *self = VdesReceiver::new();
        self.dial = dial;
        self.plan();
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        let f = center + offset;
        if f.is_finite() && f > 0.0 && (f - self.dial).abs() > 1.0 {
            self.dial = f;
            let d = self.dial;
            *self = VdesReceiver::new();
            self.dial = d;
            self.plan();
        }
    }
}

// ---- test signal

/// A VDE-TER burst of the test signal.
#[derive(Debug, Clone, Copy)]
pub struct VdeSpec {
    pub band: usize,
    pub first_sub: usize,
    pub n_sub: usize,
    /// 1 pi/4-QPSK, 2 8PSK, 3 16QAM.
    pub modulation: usize,
    pub start: f64,
    pub dur: f64,
    pub seed: u64,
}

/// An ASM burst of the test signal: channel 0 (A) or 1 (B), the payload without FCS.
#[derive(Debug, Clone)]
pub struct AsmSpec {
    pub channel: usize,
    pub start: f64,
    pub payload: Vec<u8>,
}

/// Settings of a rendered signal.
#[derive(Debug, Clone, Copy)]
pub struct RenderCfg {
    pub duration: f64,
    pub dial: f64,
    /// A 25 kHz VDE-TER burst's power to the noise in 25 kHz; below -100 no noise.
    pub snr_db: f64,
    pub cfo_hz: f64,
    pub sro_ppm: f64,
    pub seed: u64,
}

impl Default for RenderCfg {
    fn default() -> Self {
        RenderCfg {
            duration: 1.0,
            dial: DEFAULT_DIAL,
            snr_db: 30.0,
            cfo_hz: 0.0,
            sro_ppm: 0.0,
            seed: 1,
        }
    }
}

const AMP: f64 = 0.3;
const TAB: usize = 64;
const SPAN: i64 = 8;

fn vde_symbols(modulation: usize, n: usize, seed: u64) -> Vec<Complex32> {
    let mut rng = Rng::new(seed);
    let mut ph = 0.0;
    (0..n)
        .map(|_| {
            let r = rng.next_u64();
            match modulation {
                1 => {
                    ph += (2.0 * (r & 3) as f64 + 1.0) * PI / 4.0;
                    Complex32::new(ph.cos() as f32, ph.sin() as f32)
                }
                2 => {
                    let p = (r & 7) as f64 * PI / 4.0;
                    Complex32::new(p.cos() as f32, p.sin() as f32)
                }
                _ => {
                    let s = 1.0 / 10f32.sqrt();
                    Complex32::new(
                        ((r & 3) as f32 * 2.0 - 3.0) * s,
                        (((r >> 2) & 3) as f32 * 2.0 - 3.0) * s,
                    )
                }
            }
        })
        .collect()
}

fn add_vde(out: &mut [Complex32], s: &VdeSpec, c: &RenderCfg) {
    let r = SYM_RATE_25 * s.n_sub as f64 * (1.0 + c.sro_ppm * 1e-6);
    let n_sym = ((s.dur * r).round() as usize).max(8);
    let a = vde_symbols(s.modulation, n_sym, s.seed);
    let tab: Vec<f32> = (0..(2 * SPAN as usize * TAB + 2))
        .map(|i| {
            rrc(
                (i as f64 - (SPAN as usize * TAB) as f64) / TAB as f64,
                ROLLOFF,
            ) as f32
        })
        .collect();
    let amp = (AMP * (s.n_sub as f64).sqrt()) as f32;
    let subc = (s.first_sub as f64 + (s.n_sub as f64 - 1.0) / 2.0 - 1.5) * 25_000.0;
    let f = VDE_BAND_HZ[s.band.min(1)] - c.dial + subc + c.cfo_hz;
    let w = 2.0 * PI * f / RATE;
    let i0 = ((s.start - SPAN as f64 / r) * RATE).floor().max(0.0) as usize;
    let i1 = (((s.start + (n_sym as f64 + SPAN as f64) / r) * RATE).ceil() as usize).min(out.len());
    for i in i0..i1 {
        let u = (i as f64 / RATE - s.start) * r;
        let k0 = u.floor() as i64;
        let mut v = Complex32::default();
        for k in (k0 - SPAN + 1)..=(k0 + SPAN) {
            if k < 0 || k >= n_sym as i64 {
                continue;
            }
            let pos = (u - k as f64 + SPAN as f64) * TAB as f64;
            let ip = pos as usize;
            if ip + 1 >= tab.len() {
                continue;
            }
            let fr = (pos - ip as f64) as f32;
            v += a[k as usize] * (tab[ip] + (tab[ip + 1] - tab[ip]) * fr);
        }
        let ph = w * i as f64;
        out[i] += v * amp * Complex32::new(ph.cos() as f32, ph.sin() as f32);
    }
}

/// ASM and VDE-TER bursts in one baseband at 480 kHz.
pub fn render(asm: &[AsmSpec], vde: &[VdeSpec], c: &RenderCfg) -> Vec<Complex32> {
    let mut out = vec![Complex32::default(); (c.duration * RATE) as usize];
    for (k, a) in asm.iter().enumerate() {
        let line = gmsk::burst_line_bits(&a.payload);
        let fc = ASM_HZ[a.channel.min(1)] - c.dial + c.cfo_hz;
        let start = (a.start * RATE) as usize;
        gmsk::add_burst(
            &mut out,
            start,
            &line,
            RATE,
            9600.0 * (1.0 + c.sro_ppm * 1e-6),
            fc,
            AMP as f32,
            k as f64 * 1.7,
        );
    }
    for v in vde {
        add_vde(&mut out, v, c);
    }
    if c.snr_db > -100.0 {
        let pn = AMP * AMP / 10f64.powf(c.snr_db / 10.0) * (RATE / 25_000.0);
        let sigma = (pn / 2.0).sqrt() as f32;
        crate::util::add_noise(&mut out, sigma, &mut Rng::new(c.seed));
    }
    out
}

/// An AIS position report (type 1) as payload bits: MMSI, position, speed and course.
pub fn ais_position_payload(mmsi: u32, lat: f64, lon: f64, sog_kn: f64, cog: f64) -> Vec<u8> {
    let mut b = vec![0u8; 168];
    let mut put = |pos: usize, len: usize, v: u64| {
        for i in 0..len {
            b[pos + i] = ((v >> (len - 1 - i)) & 1) as u8;
        }
    };
    put(0, 6, 1);
    put(8, 30, u64::from(mmsi));
    put(38, 4, 0);
    put(42, 8, 128);
    put(50, 10, (sog_kn * 10.0).round() as u64);
    put(60, 1, 1);
    put(
        61,
        28,
        ((lon * 600_000.0).round() as i64 as u64) & 0x0FFF_FFFF,
    );
    put(
        89,
        27,
        ((lat * 600_000.0).round() as i64 as u64) & 0x07FF_FFFF,
    );
    put(116, 12, (cog * 10.0).round() as u64);
    put(128, 9, cog.round() as u64);
    put(137, 6, 30);
    b
}

/// The demo bursts (as the C++ test signal): six ASM frames, one of them an AIS-like position report, and seven
/// VDE-TER bursts of each bandwidth and modulation on 161.8 MHz.
pub fn demo() -> (Vec<AsmSpec>, Vec<VdeSpec>) {
    let mut rng = Rng::new(5);
    let mut asm = Vec::new();
    for (k, (ch, t)) in [
        (0, 0.10),
        (1, 0.60),
        (0, 1.20),
        (1, 1.70),
        (0, 2.30),
        (1, 2.70),
    ]
    .into_iter()
    .enumerate()
    {
        let payload = if k == 2 {
            ais_position_payload(257_123_450, 59.91, 10.73, 12.3, 145.0)
        } else {
            let n = 96 + rng.below(120) as usize;
            let mut p: Vec<u8> = (0..n).map(|_| (rng.next_u64() & 1) as u8).collect();
            p[..6].fill(0); // message type 0: not an AIS message (the C++ cleared three bits, which left types 1 .. 7)
            p
        };
        asm.push(AsmSpec {
            channel: ch,
            start: t,
            payload,
        });
    }
    let v = |first_sub, n_sub, modulation, start, dur, seed| VdeSpec {
        band: 1,
        first_sub,
        n_sub,
        modulation,
        start,
        dur,
        seed,
    };
    let vde = vec![
        v(0, 1, 1, 0.30, 0.025, 100),
        v(3, 1, 2, 0.75, 0.025, 101),
        v(1, 2, 2, 0.90, 0.030, 102),
        v(0, 4, 3, 1.40, 0.030, 103),
        v(2, 1, 3, 1.90, 0.025, 104),
        v(2, 2, 1, 2.10, 0.030, 105),
        v(0, 4, 1, 2.50, 0.030, 106),
    ];
    (asm, vde)
}

/// The test signal: the demo cycle of 3 s, 25 dB SNR in 25 kHz, 300 Hz off, repeated.
pub struct VdesGen {
    cyc: Vec<Complex32>,
    pos: usize,
}

impl Default for VdesGen {
    fn default() -> Self {
        Self::new()
    }
}

impl VdesGen {
    pub fn new() -> VdesGen {
        let (a, v) = demo();
        let cyc = render(
            &a,
            &v,
            &RenderCfg {
                duration: 3.0,
                snr_db: 25.0,
                cfo_hz: 300.0,
                ..RenderCfg::default()
            },
        );
        VdesGen { cyc, pos: 0 }
    }
}

impl Generator for VdesGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        for o in out.iter_mut() {
            *o = self.cyc[self.pos];
            self.pos = (self.pos + 1) % self.cyc.len();
        }
    }
}
