// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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
pub fn check_case(g: &GenSpec, t: &GenTruth, a: &super::super::Analysis) -> [Option<bool>; 12] {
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
