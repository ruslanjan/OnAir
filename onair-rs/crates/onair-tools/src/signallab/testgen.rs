// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Synthetic "unknown" signals with a known truth, and the evaluation that
//! runs the pipeline on many of them and counts how often each stage gets the
//! truth back. None of the generated signals is a real protocol.

use super::Bits;
use super::checksum::{CHECK_ALGOS, checksum};
use super::classify::Mod;
use super::linecode::{LineCode, SCRAMBLERS, encode_line, invert, scramble};
use super::pipeline::{Options, analyse};
use super::recover::rrc;
use crate::util::{Cf, Rng};
use std::f64::consts::PI;

#[derive(Debug, Clone)]
pub struct GenSpec {
    pub modulation: Mod,
    pub order: usize,
    pub fs: f64,
    pub baud: f64,
    pub offset_hz: f64,
    pub snr_db: f64,
    /// FSK modulation index (tone spacing / baud); MSK / GMSK 0.5.
    pub h: f64,
    /// Symbol clock error of the transmitter.
    pub clock_ppm: f64,
    pub line: LineCode,
    pub scrambler: Option<usize>,
    pub preamble_bits: usize,
    pub sync: Bits,
    pub payload_bytes: usize,
    pub crc_algo: Option<usize>,
    pub frames: usize,
    /// Silence between frames (0: a continuous stream).
    pub gap_sec: f64,
    /// PSK / QAM root-raised-cosine roll-off.
    pub rolloff: f64,
    pub seed: u64,
}

impl Default for GenSpec {
    fn default() -> Self {
        GenSpec {
            modulation: Mod::Fsk,
            order: 2,
            fs: 250_000.0,
            baud: 9600.0,
            offset_hz: 0.0,
            snr_db: 25.0,
            h: 1.0,
            clock_ppm: 0.0,
            line: LineCode::Nrz,
            scrambler: None,
            preamble_bits: 32,
            sync: Vec::new(),
            payload_bytes: 12,
            crc_algo: None,
            frames: 12,
            gap_sec: 0.02,
            rolloff: 0.35,
            seed: 1,
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct GenTruth {
    pub payloads: Vec<Bits>,
    pub sync: Bits,
    pub frame_bits: usize,
}

fn gray_inv(mut g: usize) -> usize {
    let mut k = 0;
    while g != 0 {
        k ^= g;
        g >>= 1;
    }
    k
}

fn bits_per_sym(m: Mod, order: usize) -> usize {
    if m == Mod::Qam {
        return 4;
    }
    let mut n = 0;
    while (1 << n) < order {
        n += 1;
    }
    n.max(1)
}

fn erf(x: f64) -> f64 {
    // Abramowitz and Stegun 7.1.26 (error below 1.5e-7)
    let s = x.signum();
    let x = x.abs();
    let t = 1.0 / (1.0 + 0.327_591_1 * x);
    let y = 1.0
        - (((((1.061_405_429 * t - 1.453_152_027) * t) + 1.421_413_741) * t - 0.284_496_736) * t
            + 0.254_829_592)
            * t
            * (-x * x).exp();
    s * y
}

/// One burst (or the whole stream) of symbols to samples, unit power.
fn modulate(g: &GenSpec, sym: &[usize], rng: &mut Rng) -> Vec<Cf> {
    let t = (1.0 + g.clock_ppm * 1e-6) / g.baud;
    let sps = g.fs * t;
    let n = (sym.len() as f64 * sps).ceil() as usize;
    let mut y = vec![Cf::new(0.0, 0.0); n];
    if sym.is_empty() {
        return y;
    }
    let m = if g.modulation == Mod::Qam {
        16
    } else {
        g.order
    };
    let ph0 = 2.0 * PI * rng.u01();
    if g.modulation.is_fsk() {
        let h = if g.modulation == Mod::Fsk { g.h } else { 0.5 };
        let kappa = PI * 0.3 * (2.0 / 2f64.ln()).sqrt();
        let mut ph = ph0;
        for (i, yv) in y.iter_mut().enumerate() {
            let tau = i as f64 / sps;
            let mut lev = 0.0;
            if g.modulation == Mod::Gmsk {
                let k0 = tau.floor() as i64;
                for k in k0 - 3..=k0 + 3 {
                    if k < 0 || k >= sym.len() as i64 {
                        continue;
                    }
                    let d = tau - k as f64 - 0.5;
                    lev += (2.0 * sym[k as usize] as f64 - (m as f64 - 1.0))
                        * 0.5
                        * (erf(kappa * (d + 0.5)) - erf(kappa * (d - 0.5)));
                }
            } else {
                let k = (tau as usize).min(sym.len() - 1);
                lev = 2.0 * sym[k] as f64 - (m as f64 - 1.0);
            }
            ph += 2.0 * PI * lev * h * g.baud / 2.0 / g.fs;
            *yv = Cf::from_polar(1.0, (ph % (2.0 * PI)) as f32);
        }
    } else if matches!(g.modulation, Mod::Ook | Mod::Ask) {
        let a: Vec<f32> = (0..n)
            .map(|i| {
                let k = ((i as f64 / sps) as usize).min(sym.len() - 1);
                if g.modulation == Mod::Ook {
                    sym[k] as f32
                } else {
                    (0.4 + 0.6 * sym[k] as f64 / (m.max(2) - 1) as f64) as f32
                }
            })
            .collect();
        let l = ((0.1 * sps) as usize).max(1);
        let mut acc = 0.0f64;
        for i in 0..n {
            acc += a[i] as f64;
            if i >= l {
                acc -= a[i - l] as f64;
            }
            y[i] = Cf::from_polar((acc / l as f64) as f32, ph0 as f32);
        }
    } else {
        let pts: Vec<Cf> = sym
            .iter()
            .map(|&s| {
                if g.modulation == Mod::Qam {
                    Cf::new((2 * (s / 4)) as f32 - 3.0, (2 * (s % 4)) as f32 - 3.0) / 10f32.sqrt()
                } else {
                    let r = if m == 4 { PI / 4.0 } else { 0.0 };
                    Cf::from_polar(1.0, (r + 2.0 * PI * s as f64 / m as f64) as f32)
                }
            })
            .collect();
        let rot = Cf::from_polar(1.0, ph0 as f32);
        for (i, yv) in y.iter_mut().enumerate() {
            let tau = i as f64 / sps;
            let k0 = tau.round() as i64;
            let mut acc = Cf::new(0.0, 0.0);
            for k in k0 - 6..=k0 + 6 {
                if k >= 0 && k < sym.len() as i64 {
                    acc += pts[k as usize] * rrc(tau - k as f64, g.rolloff) as f32;
                }
            }
            *yv = acc * rot;
        }
        let p = y.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / n as f64;
        if p > 0.0 {
            let k = (1.0 / p.sqrt()) as f32;
            for v in y.iter_mut() {
                *v *= k;
            }
        }
    }
    y
}

fn bytes_to_bits(b: &[u8]) -> Bits {
    b.iter()
        .flat_map(|v| (0..8).rev().map(move |i| (v >> i) & 1))
        .collect()
}

/// The test signal and its truth.
pub fn generate(g: &GenSpec) -> (Vec<Cf>, GenTruth) {
    let mut rng = Rng::new(g.seed.wrapping_mul(2_654_435_761).wrapping_add(12345));
    let bps = bits_per_sym(g.modulation, g.order);
    let m = if g.modulation == Mod::Qam {
        16
    } else {
        g.order
    };
    let multi = g.scrambler.is_some_and(|k| !SCRAMBLERS[k].additive);
    // the data-level preamble that comes out alternating on the air
    let mut pre: Bits = Vec::new();
    if bps == 1 {
        for i in 0..g.preamble_bits {
            let mut b = ((i & 1) ^ 1) as u8;
            if !multi {
                match g.line {
                    LineCode::Nrzi | LineCode::Differential | LineCode::Miller => b = 1,
                    LineCode::Manchester | LineCode::DiffManchester => b = 0,
                    _ => {}
                }
            }
            pre.push(b);
        }
        if matches!(
            g.line,
            LineCode::Manchester | LineCode::DiffManchester | LineCode::Miller
        ) {
            pre.truncate(pre.len() / 2);
        }
    } else {
        let a = 0usize;
        let b = if g.modulation == Mod::Psk {
            m / 2
        } else {
            m - 1
        };
        let (ga, gb) = (a ^ (a >> 1), b ^ (b >> 1));
        for s in 0..g.preamble_bits / bps {
            let v = if s & 1 == 1 { gb } else { ga };
            for i in (0..bps).rev() {
                pre.push(((v >> i) & 1) as u8);
            }
        }
    }
    let mut t = GenTruth {
        sync: g.sync.clone(),
        ..Default::default()
    };
    let counter0 = rng.int(0, 255) as u8;
    let ident = rng.int(0, 255) as u8;
    let mut air: Vec<Bits> = Vec::new();
    for f in 0..g.frames {
        let mut pl = vec![0u8; g.payload_bytes.max(2)];
        pl[0] = counter0.wrapping_add(f as u8);
        pl[1] = ident;
        for v in pl.iter_mut().skip(2) {
            *v = rng.int(0, 255) as u8;
        }
        if let Some(ci) = g.crc_algo {
            let c = &CHECK_ALGOS[ci];
            let v = checksum(ci, &pl);
            let nb = (c.width / 8) as usize;
            for k in 0..nb {
                pl.push(if c.refout {
                    (v >> (8 * k)) as u8
                } else {
                    (v >> (8 * (nb - 1 - k))) as u8
                });
            }
        }
        let mut body = bytes_to_bits(&pl);
        t.payloads.push(body.clone());
        t.frame_bits = body.len();
        if let Some(k) = g.scrambler
            && SCRAMBLERS[k].additive
        {
            body = scramble(&body, &SCRAMBLERS[k], u32::MAX);
        }
        let mut data = pre.clone();
        data.extend_from_slice(&g.sync);
        data.extend_from_slice(&body);
        air.push(data);
    }
    let finish = |d: &[u8]| -> Vec<usize> {
        let mut b = if multi {
            scramble(d, &SCRAMBLERS[g.scrambler.unwrap_or(0)], u32::MAX)
        } else {
            d.to_vec()
        };
        b = encode_line(&b, g.line);
        for i in 0..4 * bps {
            b.push((i & 1) as u8);
        }
        let mut sym = Vec::new();
        let mut i = 0;
        while i + bps <= b.len() {
            let mut v = 0usize;
            for k in 0..bps {
                v = (v << 1) | b[i + k] as usize;
            }
            sym.push(if g.modulation == Mod::Qam {
                gray_inv(v >> 2) * 4 + gray_inv(v & 3)
            } else {
                gray_inv(v)
            });
            i += bps;
        }
        sym
    };
    let gap = (g.gap_sec * g.fs) as usize;
    let lead = (gap / 2).max((0.002 * g.fs) as usize);
    let mut out = vec![Cf::new(0.0, 0.0); lead];
    if g.gap_sec <= 0.0 {
        let all: Bits = air.concat();
        out.extend(modulate(g, &finish(&all), &mut rng));
    } else {
        for d in &air {
            out.extend(modulate(g, &finish(d), &mut rng));
            out.extend(std::iter::repeat_n(Cf::new(0.0, 0.0), gap));
        }
    }
    out.extend(std::iter::repeat_n(Cf::new(0.0, 0.0), lead));
    // carrier offset and noise (the SNR in a bandwidth equal to the symbol rate)
    let p = 10f64.powf(-g.snr_db / 10.0) * g.fs / g.baud;
    let w = 2.0 * PI * g.offset_hz / g.fs;
    for (i, v) in out.iter_mut().enumerate() {
        let n = rng.noise(p);
        *v = *v * Cf::from_polar(1.0, ((w * i as f64) % (2.0 * PI)) as f32) + n;
    }
    (out, t)
}

/// A random test case of the kind the evaluation uses.
pub fn random_spec(seed: u64) -> GenSpec {
    let mut r = Rng::new(seed.wrapping_mul(7919).wrapping_add(17));
    let mut g = GenSpec {
        seed,
        ..Default::default()
    };
    let pick = r.int(0, 99);
    (g.modulation, g.order) = match pick {
        0..=24 => (Mod::Fsk, 2),
        25..=34 => (Mod::Fsk, 4),
        35..=44 => (Mod::Gmsk, 2),
        45..=64 => (Mod::Ook, 2),
        65..=79 => (Mod::Psk, 2),
        80..=94 => (Mod::Psk, 4),
        _ => (Mod::Psk, 8),
    };
    g.h = match (g.modulation, g.order) {
        (Mod::Fsk, 2) => r.uniform(0.8, 2.0),
        (Mod::Fsk, _) => r.uniform(0.6, 1.0),
        _ => 0.5,
    };
    g.fs = [48_000.0, 250_000.0, 1_000_000.0][r.int(0, 2) as usize];
    g.baud = (g.fs / r.uniform(8.0, 32.0)).round();
    let bw = match g.modulation {
        Mod::Fsk => (g.order - 1) as f64 * g.h * g.baud + 2.0 * g.baud,
        Mod::Psk => 1.35 * g.baud,
        Mod::Ook => 3.0 * g.baud,
        _ => 1.5 * g.baud,
    };
    g.offset_hz = (r.uniform(-1.0, 1.0) * (g.fs / 2.0 - bw).max(0.0) * 0.6).round();
    g.snr_db = r.uniform(14.0, 28.0);
    g.clock_ppm = r.uniform(-50.0, 50.0);
    let lc = r.int(0, 99);
    g.line = if g.modulation == Mod::Ook {
        match lc {
            0..=39 => LineCode::Nrz,
            40..=79 => LineCode::Manchester,
            80..=89 => LineCode::Miller,
            _ => LineCode::DiffManchester,
        }
    } else if g.modulation == Mod::Psk && g.order == 2 {
        if lc < 60 {
            LineCode::Nrz
        } else {
            LineCode::Differential
        }
    } else if g.order == 2 {
        match lc {
            0..=49 => LineCode::Nrz,
            50..=74 => LineCode::Nrzi,
            _ => LineCode::Manchester,
        }
    } else {
        LineCode::Nrz
    };
    let sc = r.int(0, 99);
    g.scrambler = if g.order == 2
        && matches!(g.modulation, Mod::Fsk | Mod::Gmsk)
        && matches!(g.line, LineCode::Nrz | LineCode::Nrzi)
    {
        match sc {
            0..=14 => Some(0),
            15..=29 => Some(5),
            _ => None,
        }
    } else if sc < 10 {
        Some(5)
    } else {
        None
    };
    g.preamble_bits = 2 * r.int(12, 32) as usize;
    let sl = if r.int(0, 1) == 1 { 16 } else { 32 };
    g.sync = random_sync(&mut r, sl);
    g.payload_bytes = r.int(6, 24) as usize;
    g.crc_algo = if r.int(0, 99) < 85 {
        Some(r.int(0, CHECK_ALGOS.len() as i64 - 1) as usize)
    } else {
        None
    };
    g.frames = r.int(6, 14) as usize;
    g.gap_sec = if r.int(0, 99) < 20 {
        0.0
    } else {
        r.uniform(
            if g.modulation == Mod::Ook {
                0.015
            } else {
                0.008
            },
            0.03,
        )
    };
    g
}

/// A sync word that starts by breaking the alternation (so the preamble end
/// is clear) and has a fair number of transitions.
pub fn random_sync(r: &mut Rng, len: usize) -> Bits {
    loop {
        let s: Bits = (0..len).map(|_| r.int(0, 1) as u8).collect();
        let tr = s.windows(2).filter(|w| w[0] != w[1]).count();
        if tr >= len / 4 && tr <= len * 3 / 4 && s[0] == s[1] {
            return s;
        }
    }
}

pub struct EvalStage {
    pub name: &'static str,
    pub tested: usize,
    pub ok: usize,
}

pub struct EvalReport {
    pub stages: Vec<EvalStage>,
    pub cases: usize,
    pub text: String,
}

/// Run the pipeline on `cases` random signals and count the right answers
/// per stage.
pub fn evaluate(cases: usize, seed: u64) -> EvalReport {
    let names = [
        "bandwidth",
        "carrier offset",
        "bursts",
        "modulation family",
        "modulation order",
        "symbol rate (1 %)",
        "line code",
        "sync word",
        "frame length",
        "frames recovered (80 %)",
        "checksum algorithm",
        "no false checksum",
    ];
    let mut stages: Vec<EvalStage> = names
        .iter()
        .map(|n| EvalStage {
            name: n,
            tested: 0,
            ok: 0,
        })
        .collect();
    let mut log = String::new();
    for c in 0..cases {
        let g = random_spec(seed + c as u64);
        let (x, t) = generate(&g);
        let a = analyse(&x, g.fs, &Options::default());
        let ok = check_case(&g, &t, &a);
        for (i, v) in ok.iter().enumerate() {
            if let Some(v) = v {
                stages[i].tested += 1;
                stages[i].ok += *v as usize;
            }
        }
        log.push_str(&format!(
            "case {c:3} {}-{} {:.0} Bd fs {:.0} {} -> {}-{} {:.1} Bd {}\n",
            g.modulation.name(),
            g.order,
            g.baud,
            g.fs,
            g.line.name(),
            a.used_mod.name(),
            a.used_order,
            a.rate.baud,
            ok.iter()
                .map(|v| match v {
                    Some(true) => '+',
                    Some(false) => '-',
                    None => '.',
                })
                .collect::<String>()
        ));
    }
    log.push_str(&format!(
        "Signal Lab evaluation: {cases} synthetic signals (seed {seed})\n"
    ));
    for s in &stages {
        log.push_str(&format!(
            "  {:<26} {:4} / {:<4} {:5.1} %\n",
            s.name,
            s.ok,
            s.tested,
            if s.tested > 0 {
                100.0 * s.ok as f64 / s.tested as f64
            } else {
                0.0
            }
        ));
    }
    EvalReport {
        stages,
        cases,
        text: log,
    }
}

/// Per stage of the evaluation: right, wrong, or not tested.
pub fn check_case(g: &GenSpec, t: &GenTruth, a: &super::Analysis) -> [Option<bool>; 12] {
    let bw = match g.modulation {
        Mod::Fsk => (g.order - 1) as f64 * g.h * g.baud + g.baud,
        Mod::Psk => 1.35 * g.baud,
        Mod::Gmsk => g.baud,
        _ => 2.0 * g.baud,
    };
    let fam = |m: Mod| if m == Mod::Msk { Mod::Gmsk } else { m };
    let ok_mod = fam(a.used_mod) == fam(g.modulation);
    let ok_ord = if ok_mod && g.modulation != Mod::Ook && g.modulation != Mod::Gmsk {
        a.used_order == g.order
    } else {
        ok_mod
    };
    let lc = |l: LineCode| match l {
        LineCode::Differential => LineCode::Nrzi,
        LineCode::ManchesterInv => LineCode::Manchester,
        l => l,
    };
    let fsp = &a.frame.sync.pattern;
    let ends_with = |p: &[u8]| p.len() >= 8 && p.len() <= t.sync.len() && t.sync.ends_with(p);
    let ok_sync = ends_with(fsp) || ends_with(&invert(fsp));
    let found = t
        .payloads
        .iter()
        .filter(|p| a.frame.frames.iter().any(|f| f.starts_with(p)))
        .count();
    let ck = if let Some(ci) = g.crc_algo {
        let mut ok = a.checks.first().is_some_and(|h| h.algo == ci);
        if !ok && let Some(h) = a.checks.first() {
            let (x1, x2) = (h.algo(), &CHECK_ALGOS[ci]);
            ok = x1.check == x2.check && x1.width == x2.width;
        }
        (Some(ok), None)
    } else {
        (None, Some(a.checks.is_empty()))
    };
    [
        Some(a.channel.bw99_hz > 0.4 * bw && a.channel.bw99_hz < 2.5 * bw),
        Some((a.channel.offset_hz - g.offset_hz).abs() < 0.15 * bw),
        Some(if g.gap_sec <= 0.0 {
            a.channel.continuous
        } else {
            a.channel.bursts.len() == g.frames
        }),
        Some(ok_mod),
        Some(ok_ord),
        Some(a.rate.baud > 0.0 && (a.rate.baud / g.baud - 1.0).abs() < 0.01),
        Some(
            lc(a.line.code) == lc(g.line)
                && g.scrambler.is_none() == a.line.scrambler.is_none()
                && (g.scrambler.is_none() || a.line.scrambler == g.scrambler),
        ),
        Some(ok_sync),
        Some(a.frame.frame_bits == t.frame_bits),
        Some(found * 10 >= t.payloads.len() * 8),
        ck.0,
        ck.1,
    ]
}
