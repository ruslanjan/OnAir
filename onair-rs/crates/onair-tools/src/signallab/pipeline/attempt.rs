// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// Best agreement of `b` with `a` over `n` bits, `b` shifted by whole
/// symbols (`step` bits) up to 4 symbols either way.
fn agree_best(a: &[u8], b: &[u8], n: usize, step: i64) -> f64 {
    let mut best = 0.0f64;
    let mut d = -4 * step;
    while d <= 4 * step {
        let (mut ok, mut t) = (0usize, 0usize);
        for i in 0..n {
            let j = i as i64 + d;
            if i >= a.len() || j < 0 || j >= b.len() as i64 {
                continue;
            }
            t += 1;
            ok += (a[i] == b[j as usize]) as usize;
        }
        if t > 32 {
            best = best.max(ok as f64 / t as f64);
        }
        d += step;
    }
    best
}

pub(super) fn attempt(
    xc: &[Cf],
    fs: f64,
    ch: &ChannelInfo,
    modulation: Mod,
    order: usize,
    o: &Options,
) -> Attempt {
    let mut at = Attempt {
        modulation,
        order,
        score: -1.0,
        ..Default::default()
    };
    let mut segs = ch.bursts.clone();
    if segs.is_empty() {
        segs.push(Burst {
            start: 0,
            end: xc.len(),
        });
    }
    let bw = ch.bw99_hz.max(1.0);
    let linear = matches!(modulation, Mod::Psk | Mod::Qam);
    let mp = if modulation == Mod::Qam { 4 } else { order };
    let mut xr = xc.to_vec();
    if linear {
        let off = power_law_offset(xc, fs, mp, Some(&segs));
        xr = mix(xc, fs, -off);
        at.log
            .push(format!("  carrier from the x^{mp} line: {off:+.1} Hz"));
    }
    // stage 3a: the rate
    let mut ss: Vec<Vec<f32>> = Vec::new();
    let mut cs: Vec<Vec<Cf>> = Vec::new();
    let l = ((0.5 * fs / bw).round() as usize).max(1);
    for b in &segs {
        let seg = &xr[b.start..b.end];
        if !linear {
            ss.push(moving_average(&symbol_signal(seg, fs, modulation), l));
            continue;
        }
        // follow the carrier phase block by block (x^M) and put the points on the rails
        let rf = if mp == 4 { PI / 4.0 } else { 0.0 };
        let amb = 2.0 * PI / mp as f64;
        let bl = 256;
        let mut ii = vec![0f32; seg.len()];
        let mut qq = vec![0f32; seg.len()];
        let mut prev = 0.0;
        let mut first = true;
        let mut s0 = 0;
        while s0 < seg.len() {
            let e = seg.len().min(s0 + bl);
            let mut acc = Complex64::new(0.0, 0.0);
            for v in &seg[s0..e] {
                let z = c64(*v);
                let mut p = Complex64::new(1.0, 0.0);
                for _ in 0..mp {
                    p *= z;
                }
                acc += p / z.norm().powi(mp as i32 - 2).max(1e-12);
            }
            let mut ph = (acc.arg() - mp as f64 * rf) / mp as f64;
            if !first {
                ph += amb * ((prev - ph) / amb).round();
            }
            first = false;
            prev = ph;
            let rot = Cf::from_polar(1.0, -ph as f32);
            for i in s0..e {
                let z = seg[i] * rot;
                ii[i] = z.re;
                qq[i] = z.im;
            }
            s0 = e;
        }
        cs.push(seg.to_vec());
        ss.push(ii);
        if mp >= 4 {
            ss.push(qq);
        }
    }
    // the symbol rate is not far under the bandwidth (FSK with a high
    // index, OOK with sharp edges: about bw / 20)
    let min_baud = ch.bw99_hz / 40.0;
    let mut est: Vec<RateEstimate> = vec![
        rate_spectral_line(&ss, fs, min_baud),
        rate_zero_crossing(&ss, fs),
        rate_autocorr(&ss, fs, min_baud),
    ];
    if linear || matches!(modulation, Mod::Ook | Mod::Ask) {
        if !linear {
            for b in &segs {
                cs.push(xc[b.start..b.end].to_vec());
            }
        }
        est.push(rate_cyclo(&cs, fs, min_baud));
    }
    at.rate = combine_rates(&est);
    if o.force_baud > 0.0 {
        at.rate.baud = o.force_baud;
        at.rate.confidence = 1.0;
    }
    for e in &est {
        at.log.push(format!(
            "  rate by {}: {:.1} Bd (strength {:.2})",
            e.method.name(),
            e.baud,
            e.strength
        ));
    }
    if at.rate.baud <= 0.0 || fs / at.rate.baud < 1.8 {
        at.log.push("  no usable symbol rate".into());
        return at;
    }
    let baud = at.rate.baud;
    // stage 3b: the symbols of each burst
    let ord_used = if matches!(modulation, Mod::Msk | Mod::Gmsk) {
        2
    } else {
        order
    };
    for b in &segs {
        at.sym.push(recover_symbols(
            &xr[b.start..b.end],
            fs,
            baud,
            modulation,
            ord_used,
        ));
    }
    // FSK: tone spacing from the recovered levels; index 0.5 is MSK / GMSK
    if modulation.is_fsk() {
        let (mut span, mut evm, mut n) = (0.0f64, 0.0f64, 0usize);
        for s in &at.sym {
            if s.levels.len() >= 2 && s.sym.len() > 16 {
                span += (s.levels[s.levels.len() - 1] - s.levels[0]) as f64 * s.sym.len() as f64;
                evm += s.evm * s.sym.len() as f64;
                n += s.sym.len();
            }
        }
        if n > 0 {
            span /= n as f64;
            evm /= n as f64;
            let lv = if modulation == Mod::Fsk { order } else { 2 };
            at.spacing_hz = span / (lv.max(2) - 1) as f64;
            at.dev_hz = span / 2.0;
            at.mod_index = at.spacing_hz / baud;
            if modulation == Mod::Fsk
                && order == 2
                && o.force_mod == Mod::Unknown
                && at.mod_index > 0.25
                && at.mod_index < 0.65
            {
                at.modulation = if evm > 0.22 { Mod::Gmsk } else { Mod::Msk };
            }
        }
    }
    // PSK of 4 or more phases: line the bursts' phase ambiguity up with the
    // first, then try each overall rotation
    let m = match modulation {
        Mod::Qam => 4,
        Mod::Psk => order,
        _ => 1,
    };
    let step = if modulation == Mod::Qam {
        4
    } else if m == 8 {
        3
    } else {
        2
    };
    if m >= 4 && at.sym.len() > 1 {
        let rf = symbols_to_bits(&at.sym[0], modulation, o.gray);
        for i in 1..at.sym.len() {
            let mut best = -1.0;
            let mut br = 0;
            for r in 0..m {
                let a = agree_best(
                    &rf,
                    &symbols_to_bits(&rotate(&at.sym[i], modulation, r), modulation, o.gray),
                    160,
                    step,
                );
                if a > best {
                    best = a;
                    br = r;
                }
            }
            at.sym[i] = rotate(&at.sym[i], modulation, br);
        }
    }
    let mut best_score = -1.0;
    let mut best_r = 0;
    for r in 0..m.max(1) {
        let raw: Vec<Bits> = at
            .sym
            .iter()
            .map(|s| {
                if m >= 4 {
                    symbols_to_bits(&rotate(s, modulation, r), modulation, o.gray)
                } else {
                    symbols_to_bits(s, modulation, o.gray)
                }
            })
            .collect();
        let d = downstream(&raw);
        if d.score > best_score {
            best_score = d.score;
            best_r = r;
            at.down = d;
            at.raw = raw;
        }
    }
    if m >= 4 && best_r > 0 {
        for s in at.sym.iter_mut() {
            *s = rotate(s, modulation, best_r);
        }
        at.log
            .push(format!("  phase rotation {best_r}/{m} fits best"));
    }
    // how well the symbols sit on the constellation or levels
    let (mut evm, mut ns) = (0.0, 0usize);
    for s in &at.sym {
        evm += s.evm * s.sym.len() as f64;
        ns += s.sym.len();
    }
    let evm = if ns > 0 { evm / ns as f64 } else { 1.0 };
    at.score = best_score + 0.5 * at.rate.confidence + 0.5 * (1.0 - evm.min(1.0));
    // PSK has one ring, 16-QAM three: the spread of |z| tells them apart
    if linear {
        let (mut m1, mut m2, mut n) = (0.0f64, 0.0f64, 0usize);
        for s in &at.sym {
            for p in s.points.iter().skip(s.points.len() / 10) {
                let a = p.norm() as f64;
                m1 += a;
                m2 += a * a;
                n += 1;
            }
        }
        if n > 32 {
            m1 /= n as f64;
            m2 /= n as f64;
            let cv = if m1 > 0.0 {
                (m2 - m1 * m1).max(0.0).sqrt() / m1
            } else {
                0.0
            };
            if modulation == Mod::Qam && cv < 0.24 {
                at.score -= 100.0;
                at.log
                    .push(format!("  one amplitude ring (spread {cv:.2}): not QAM"));
            }
            if modulation == Mod::Psk && cv > 0.3 {
                at.score -= 100.0;
                at.log.push(format!(
                    "  several amplitude rings (spread {cv:.2}): not PSK"
                ));
            }
        }
        // QPSK read as 8PSK uses every other point only: the lower order is the signal
        if modulation == Mod::Psk && order >= 4 {
            let (mut ev, mut od) = (0.0f64, 0.0f64);
            for s in &at.sym {
                for k in s.sym.iter().skip(s.sym.len() / 10) {
                    if k % 2 == 1 {
                        od += 1.0;
                    } else {
                        ev += 1.0;
                    }
                }
            }
            let share = if ev + od > 0.0 {
                ev.min(od) / (ev + od)
            } else {
                0.0
            };
            if ev + od > 64.0 && share < 0.12 {
                at.score -= 100.0;
                at.log.push(format!(
                    "  only every other of the {order} phases is used ({:.0} %): fewer phases",
                    share * 100.0
                ));
            }
        }
    }
    at
}
