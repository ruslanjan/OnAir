// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// The blind analysis of a block: the signal, its symbol rate, order, pulse shape, carrier and quality.
pub fn analyse(x0: &[Cf], fs: f64, o: &AnalyseOptions) -> Analysis {
    let mut a = Analysis::default();
    let mut x = x0;
    if o.max_seconds > 0.0 && x.len() as f64 > o.max_seconds * fs {
        x = &x[x.len() - (o.max_seconds * fs) as usize..];
    }
    if x.len() < 256 || fs <= 0.0 {
        a.status = "waiting for samples".into();
        return a;
    }
    a.carrier = if o.near_centre {
        find_carrier(x, fs, true, 0.0, o.near_max_hz, o.band_hz)
    } else {
        find_carrier(x, fs, false, 0.0, 0.0, o.band_hz)
    };
    if !a.carrier.found {
        a.status = "searching for a signal".into();
        a.log.push("no signal above the noise".into());
        return a;
    }
    a.signal = true;
    let c = a.carrier;
    a.log.push(format!(
        "signal at {:+.1} Hz, -3 dB width {:.1} Hz, 99 % width {:.1} Hz, SNR {:.1} dB",
        c.offset_hz, c.bw3_hz, c.occ_hz, c.snr_db
    ));
    let mut pass = if o.force_baud > 0.0 {
        o.force_baud * 2.4
    } else {
        (c.bw3_hz * 2.4)
            .max(c.occ_hz.min(c.bw3_hz * 4.0) * 1.3)
            .max(8.0)
    };
    pass = pass.min(fs * 0.9);
    let (mut y, fsc) = channelise(x, fs, c.offset_hz, pass * 0.85);
    if y.len() > 1 << 20 {
        y.drain(..y.len() - (1 << 20));
    }
    a.fs_chan = fsc;
    let m = y.iter().map(|v| v.norm_sqr() as f64).sum::<f64>() / y.len().max(1) as f64;
    let g = if m > 0.0 { 1.0 / m.sqrt() } else { 1.0 };
    let mut env = Vec::with_capacity(y.len());
    let mut sq = Vec::with_capacity(y.len());
    let mut q4 = Vec::with_capacity(y.len());
    let mut q8 = Vec::with_capacity(y.len());
    for v in &y {
        let v = Cd::new(v.re as f64, v.im as f64) * g;
        env.push(Cd::new(v.norm_sqr() - 1.0, 0.0));
        let s2 = v * v;
        sq.push(s2);
        q4.push(s2 * s2);
        q8.push(s2 * s2 * s2 * s2);
    }
    let se = spectrum(&env);
    let s2 = spectrum(&sq);
    let s4 = spectrum(&q4);
    let s8 = spectrum(&q8);
    let ne = se.len();
    let bw_ref = if c.bw3_hz > 0.0 { c.bw3_hz } else { fsc / 8.0 };
    let lo = (0.45 * bw_ref).max(4.0 * fsc / ne as f64);
    let hi = (1.75 * bw_ref).min(fsc / 2.3);
    let w_of = |n: usize| ((n / 512) as i64).max(24);
    let pow_line = |s: &[f64]| {
        let n = s.len();
        let k = argmax_range(s, -(n as i64) / 2 + 1, n as i64 / 2 - 1);
        let hz = bin_hz(k as f64, n, fsc) + interp_peak(s, k) * fsc / n as f64;
        (line_db(s, k, w_of(n)), hz)
    };
    let (l2, mut c2) = pow_line(&s2);
    let (l4, c4) = pow_line(&s4);
    let (l8, c8) = pow_line(&s8);
    a.line2 = l2;
    a.line4 = l4;
    a.line8 = l8;
    let mut oq_hint = false;
    if o.force_baud > 0.0 {
        a.baud = o.force_baud;
        a.baud_conf = 1.0;
        a.rate_found = true;
        a.rates.push(RateCandidate {
            baud: o.force_baud,
            conf: 1.0,
            how: "set by hand",
        });
    } else if lo < hi {
        {
            let ka = (lo * ne as f64 / fsc).floor() as i64;
            let kb = (hi * ne as f64 / fsc).ceil() as i64;
            let k = argmax_range(&se, ka, kb);
            let db = line_db(&se, k, w_of(ne));
            a.rates.push(RateCandidate {
                baud: (k as f64 + interp_peak(&se, k)) * fsc / ne as f64,
                conf: db,
                how: "|x|^2 line",
            });
            a.line_env = db;
        }
        let side = |s: &[f64], c_hz: f64, how: &'static str| {
            let n = s.len();
            let kc = (c_hz * n as f64 / fsc).round() as i64;
            let ka = (lo * n as f64 / fsc).floor() as i64;
            let kb = (hi * n as f64 / fsc).ceil() as i64;
            let (mut best, mut bv) = (ka, -1.0);
            for d in ka..=kb {
                let v = at_wrap(s, kc + d) + at_wrap(s, kc - d);
                if v > bv {
                    bv = v;
                    best = d;
                }
            }
            let db = 0.5 * (line_db(s, kc + best, w_of(n)) + line_db(s, kc - best, w_of(n)));
            RateCandidate {
                baud: best as f64 * fsc / n as f64,
                conf: db,
                how,
            }
        };
        if a.line2 > 10.0 {
            a.rates.push(side(&s2, c2, "x^2 side lines"));
        }
        if a.line4 > 10.0 && a.line4 > a.line2 - 3.0 {
            a.rates.push(side(&s4, c4, "x^4 side lines"));
        }
        {
            let n2 = s2.len();
            let da = (lo * n2 as f64 / fsc).floor() as i64;
            let db = (hi * n2 as f64 / fsc).ceil() as i64;
            let cr = ((0.03 * bw_ref * n2 as f64 / fsc) as i64).max(2);
            let (mut bk, mut bd, mut bv) = (0i64, da, -1.0);
            for kc in -cr..=cr {
                for d in da.max(3)..=db {
                    let v = at_wrap(&s2, kc + d) + at_wrap(&s2, kc - d);
                    if v > bv {
                        bv = v;
                        bk = kc;
                        bd = d;
                    }
                }
            }
            let db2 = 0.5 * (line_db(&s2, bk + bd, w_of(n2)) + line_db(&s2, bk - bd, w_of(n2)));
            let mid = line_db(&s2, bk, w_of(n2));
            if db2 > 9.0 && mid < db2 - 6.0 {
                a.rates.push(RateCandidate {
                    baud: bd as f64 * fsc / n2 as f64,
                    conf: db2,
                    how: "x^2 line pair without a carrier line (offset QPSK)",
                });
                oq_hint = true;
                c2 = bin_hz(bk as f64, n2, fsc);
            }
        }
        if a.line4 > 10.0 {
            let l = ((64.0 * fsc / bw_ref.max(1.0)) as usize).clamp(64, 1 << 15);
            let mut rail = vec![Cd::default(); y.len()];
            let (mut prev, mut have) = (0.0, false);
            let mut st = 0;
            while st < y.len() {
                let e = y.len().min(st + l);
                let mut acc = Cd::default();
                for i in st..e {
                    acc += q4[i] * Cd::from_polar(1.0, -2.0 * PI * c4 * i as f64 / fsc);
                }
                let mut th = (acc.arg() - PI) / 4.0;
                if have {
                    while th - prev > PI / 4.0 {
                        th -= PI / 2.0;
                    }
                    while th - prev < -PI / 4.0 {
                        th += PI / 2.0;
                    }
                }
                prev = th;
                have = true;
                for i in st..e {
                    let z = Cd::new(y[i].re as f64, y[i].im as f64)
                        * Cd::from_polar(1.0, -th - 2.0 * PI * c4 / 4.0 * i as f64 / fsc);
                    rail[i] = Cd::new(z.re * z.re - z.im * z.im, 0.0);
                }
                st = e;
            }
            let sr = spectrum(&rail);
            let nr = sr.len();
            let ka = (lo * nr as f64 / fsc).floor() as i64;
            let kb = (hi * nr as f64 / fsc).ceil() as i64;
            let k = argmax_range(&sr, ka, kb);
            let db = line_db(&sr, k, w_of(nr));
            if db > a.line_env + 3.0 {
                a.rates.push(RateCandidate {
                    baud: (k as f64 + interp_peak(&sr, k)) * fsc / nr as f64,
                    conf: db,
                    how: "I^2 - Q^2 line after the x^4 carrier (offset QPSK)",
                });
                oq_hint = true;
            }
        }
        a.rates.sort_by(|p, q| q.conf.total_cmp(&p.conf));
        let best = a.rates[0].clone();
        let mut conf = best.conf;
        for r in &a.rates[1..] {
            if (r.baud - best.baud).abs() < 0.02 * best.baud {
                conf += 0.5 * r.conf;
            }
        }
        a.baud = best.baud;
        a.baud_conf = ((conf - 6.0) / 14.0).clamp(0.0, 1.0);
        a.rate_found = best.conf >= 7.5;
        for r in a.rates.iter_mut() {
            r.conf = ((r.conf - 6.0) / 14.0).clamp(0.0, 1.0);
        }
    }
    if !a.rate_found {
        a.log.push(format!(
            "lines: |x|^2 {:.1} dB, x^2 {:.1}, x^4 {:.1}, x^8 {:.1} dB; best rate candidate {:.1} Bd",
            a.line_env,
            a.line2,
            a.line4,
            a.line8,
            a.rates.first().map_or(0.0, |r| r.baud)
        ));
        a.status = "signal found, looking for its symbol rate".into();
        return a;
    }
    a.baud_raw = a.baud;
    if o.snap_standard
        && let Some(s) = snap_rate(a.baud, 0.02)
    {
        a.baud = s;
        a.baud_snapped = true;
    }
    a.log.push(format!(
        "symbol rate line at {:.2} Bd ({}){}",
        a.baud_raw,
        a.rates.first().map_or("", |r| r.how),
        if a.baud_snapped {
            ", near a standard rate"
        } else {
            ""
        }
    ));
    let init_for = |od: Order| -> f64 {
        if od == Order::Oqpsk && oq_hint {
            return c2 / 2.0;
        }
        match od {
            Order::Bpsk => {
                if a.line2 > 10.0 {
                    c2 / 2.0
                } else {
                    0.0
                }
            }
            Order::Psk8 => {
                if a.line8 > 10.0 {
                    c8 / 8.0
                } else {
                    0.0
                }
            }
            _ => {
                if a.line4 > 10.0 {
                    c4 / 4.0
                } else {
                    0.0
                }
            }
        }
    };
    let alpha0 = if o.force_alpha >= 0.0 {
        o.force_alpha
    } else if o.force_alpha == -1.0 {
        0.0
    } else {
        0.35
    };
    let orders: Vec<Order> = if o.force_order != Order::Auto {
        vec![o.force_order]
    } else {
        vec![Order::Bpsk, Order::Qpsk, Order::Oqpsk, Order::Psk8]
    };
    let max_t = (5000.0 * fsc / a.baud).max(2048.0) as usize;
    let yt: &[Cf] = if y.len() > max_t {
        &y[y.len() - max_t..]
    } else {
        &y
    };
    let mut tr = Vec::new();
    for &od in &orders {
        let t = trial(yt, fsc, a.baud, od, alpha0, init_for(od));
        a.order_evm.push((od, t.evm));
        tr.push(t);
    }
    let (mut best, bo);
    if orders.len() == 1 {
        best = tr[0].clone();
        bo = orders[0];
        a.order_conf = 1.0;
    } else {
        let spread = |t: &Trial| t.used_odd.min(1.0 - t.used_odd);
        let mut bi = 0;
        let qo = if oq_hint {
            tr[2].evm < tr[1].evm * 1.15
        } else {
            tr[2].evm < tr[1].evm * 0.85
        };
        let qo = if qo { 2 } else { 1 };
        if spread(&tr[qo]) > 0.25 && tr[qo].evm < tr[0].evm * 0.8 {
            bi = qo;
        }
        if tr[3].evm < 0.6 * tr[bi].evm && spread(&tr[3]) > 0.3 {
            bi = 3;
        }
        best = tr[bi].clone();
        bo = orders[bi];
        let second = (0..tr.len())
            .filter(|&i| i != bi)
            .map(|i| tr[i].evm)
            .fold(9.0, f64::min);
        a.order_conf = (1.0 - best.evm / second.max(1e-9)).clamp(0.0, 1.0);
    }
    a.order = bo;
    a.log.push(format!(
        "trial demodulation (EVM, odd points):{}",
        orders
            .iter()
            .zip(&tr)
            .map(|(o, t)| format!(" {} {:.0} % {:.2}", o.name(), 100.0 * t.evm, t.used_odd))
            .collect::<String>()
    ));
    if o.force_alpha == -2.0 {
        let (est, rect) = estimate_rolloff(&y, fsc, a.baud, pass);
        let (mut be, mut ba) = (best.evm, alpha0);
        for al in [-1.0, 0.2, 0.35, 0.5, 0.8] {
            if (al - alpha0).abs() < 1e-9 {
                continue;
            }
            let t = trial(
                yt,
                fsc,
                a.baud,
                bo,
                if al < 0.0 { 0.0 } else { al },
                init_for(bo),
            );
            let need = if al < 0.0 && !rect { 0.8 } else { 0.97 };
            if t.evm < be * need {
                be = t.evm;
                ba = al;
                best = t;
            }
        }
        a.rect = ba < 0.0;
        a.alpha = if a.rect { 0.0 } else { ba };
        a.log.push(format!(
            "pulse shape: {} (spectrum says {}, roll-off about {est:.2})",
            if a.rect {
                "rectangular"
            } else {
                "root-raised cosine"
            },
            if rect { "rectangular" } else { "shaped" }
        ));
    } else {
        a.rect = o.force_alpha == -1.0;
        a.alpha = if a.rect { 0.0 } else { alpha0 };
    }
    a.shape = if a.rect {
        "rectangular".into()
    } else {
        format!("RRC {:.2}", a.alpha)
    };
    a.evm = best.evm;
    if best.st.sps_now > 0.0 {
        let raw = fsc / best.st.sps_now;
        a.baud_raw = raw;
        if !a.baud_snapped || (raw - a.baud).abs() / a.baud > 0.006 {
            if o.force_baud <= 0.0 {
                a.baud = raw;
            }
            a.baud_snapped = false;
        }
    }
    a.carrier_hz = c.offset_hz + best.st.freq * fsc / (2.0 * PI);
    a.doppler_hz_per_sec = best.slope;
    a.mer_db = if best.evm > 0.0 {
        -20.0 * best.evm.log10()
    } else {
        60.0
    };
    a.esn0_db = a.mer_db;
    a.bit_rate = a.baud * bo.bits() as f64;
    a.ebn0_db = a.esn0_db - 10.0 * (bo.bits() as f64).log10();
    a.locked = best.evm < lock_evm(bo) && best.sym.len() >= 64;
    a.symbols = std::mem::take(&mut best.sym);
    a.log.push(format!(
        "{} {} at {:.2} Bd ({}), EVM {:.0} %, Eb/N0 about {:.1} dB, carrier {:+.1} Hz",
        if a.locked {
            "locked:"
        } else {
            "no clean lock:"
        },
        bo.name(),
        a.baud,
        a.shape,
        100.0 * a.evm,
        a.ebn0_db,
        a.carrier_hz
    ));
    a.status = if a.locked {
        format!(
            "locked at {:.0} baud {}, Eb/N0 {:.0} dB",
            a.baud,
            bo.name(),
            a.ebn0_db
        )
    } else {
        "signal and symbol rate found, the constellation does not settle".into()
    };
    a
}

/// The EVM under which a constellation counts as locked.
pub fn lock_evm(o: Order) -> f64 {
    match o {
        Order::Psk8 => 0.28,
        Order::Bpsk => 0.55,
        _ => 0.42,
    }
}

// ------------------------------------------------------------------ bits

/// Symbol index (counter-clockwise from decide) to bits, MSB first.
pub fn symbol_bits(idx: usize, o: Order, out: &mut [u8; 3]) {
    match o {
        Order::Bpsk => out[0] = (idx & 1) as u8,
        Order::Qpsk | Order::Oqpsk => {
            out[0] = (idx == 1 || idx == 2) as u8;
            out[1] = (idx == 2 || idx == 3) as u8;
        }
        Order::Psk8 => {
            let g = idx ^ (idx >> 1);
            out[0] = ((g >> 2) & 1) as u8;
            out[1] = ((g >> 1) & 1) as u8;
            out[2] = (g & 1) as u8;
        }
        Order::Auto => {}
    }
}

pub fn bits_symbol(b: &[u8], o: Order) -> usize {
    match o {
        Order::Bpsk => (b[0] & 1) as usize,
        Order::Qpsk | Order::Oqpsk => match (b[0] & 1 == 1, b[1] & 1 == 1) {
            (false, false) => 0,
            (false, true) => 3,
            (true, false) => 1,
            (true, true) => 2,
        },
        Order::Psk8 => {
            let mut g = ((b[0] & 1) << 2 | (b[1] & 1) << 1 | (b[2] & 1)) as usize;
            let mut k = 0;
            while g != 0 {
                k ^= g;
                g >>= 1;
            }
            k
        }
        Order::Auto => 0,
    }
}

/// The CCSDS pseudo-randomiser from all ones: FF 48 0E C0 9A ...
pub fn ccsds_sequence(n: usize) -> Bits {
    let mut s = [1u8; 8];
    (0..n)
        .map(|_| {
            let o = s[0];
            let fb = s[0] ^ s[3] ^ s[5] ^ s[7];
            s.copy_within(1.., 0);
            s[7] = fb;
            o
        })
        .collect()
}

pub fn g3ruh_scramble(b: &[u8]) -> Bits {
    let mut r = 0u32;
    b.iter()
        .map(|&v| {
            let o = v ^ ((r >> 11) & 1) as u8 ^ ((r >> 16) & 1) as u8;
            r = ((r << 1) | o as u32) & 0x1FFFF;
            o
        })
        .collect()
}
