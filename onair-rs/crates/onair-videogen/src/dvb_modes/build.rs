// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Builds the parameters and the modes of each DVB system from the standard tables.
// The loops follow the indexes of the standard tables, several tables at a time.
#![allow(clippy::needless_range_loop)]
use super::tables::*;
use super::{DvbMode, DvbSystem, MAX_MODE_PARAMS, ModeParam};
use crate::t2profile::{T2_LITE_MAX_PLP_BPS, t2_lite_fft, t2_mod_cod_allowed, t2_pilot_mask};
use std::collections::BTreeSet;

/// "19/256" -> 0.0742...; text after the denominator is ignored ("5/9-L").
fn fraction(s: &str) -> f64 {
    let Some((n, d)) = s.split_once('/') else {
        return 0.0;
    };
    let d: String = d.chars().take_while(|c| c.is_ascii_digit()).collect();
    match (n.trim().parse::<f64>(), d.parse::<f64>()) {
        (Ok(n), Ok(d)) if d > 0.0 => n / d,
        _ => 0.0,
    }
}

fn db(x: f64) -> f64 {
    10.0 * x.log10()
}

/// PLFRAME length in symbols: 90 per slot plus the 90 symbol header, and with pilots a 36 symbol block after every
/// 16 slots (EN 302 307-1 clause 5.5).
fn plframe(nldpc: i32, bits: i32, pilots: bool) -> i32 {
    let slots = (nldpc + 90 * bits - 1) / (90 * bits);
    90 * (slots + 1) + if pilots { 36 * ((slots - 1) / 16) } else { 0 }
}

fn strings(a: &[&str]) -> Vec<String> {
    a.iter().map(|s| s.to_string()).collect()
}

fn modcod_prefix(m: &str) -> &str {
    m.split(' ').next().unwrap_or(m)
}

fn modcod_rate(m: &str) -> &str {
    m.split_once(' ').map_or("", |x| x.1)
}

/// The S2X code rates, by value, the "-L" variant after the plain one.
fn s2x_rates() -> Vec<String> {
    let mut set: BTreeSet<(u64, bool, String)> = BTreeSet::new();
    for m in S2X.iter() {
        let r = modcod_rate(m.name);
        set.insert((fraction(r).to_bits(), r.ends_with("-L"), r.to_string()));
    }
    set.into_iter().map(|t| t.2).collect()
}

fn t2_first_bw(s: DvbSystem) -> usize {
    if s == DvbSystem::T2Narrow { 0 } else { 1 }
}

fn t2_num_bw(s: DvbSystem) -> usize {
    if s == DvbSystem::T2Narrow { 1 } else { 5 }
}

fn p(name: &'static str, values: Vec<String>) -> ModeParam {
    ModeParam { name, values }
}

pub fn params(s: DvbSystem) -> Vec<ModeParam> {
    match s {
        DvbSystem::T => vec![
            p("Channel", T_BW.iter().map(|b| b.name.to_string()).collect()),
            p("FFT", T_FFT.iter().map(|b| b.name.to_string()).collect()),
            p("Guard interval", strings(&T_GI)),
            p("Modulation", strings(&T_MOD)),
            p("Code rate", strings(&T_CR)),
        ],
        DvbSystem::T2 | DvbSystem::T2Narrow => vec![
            p(
                "Channel",
                T2_BW[t2_first_bw(s)..t2_first_bw(s) + t2_num_bw(s)]
                    .iter()
                    .map(|b| b.name.to_string())
                    .collect(),
            ),
            p("FFT", strings(&T2_FFT)),
            p("Carriers", strings(&T2_CARRIERS)),
            p("Guard interval", strings(&T2_GI)),
            p("Pilot pattern", strings(&T2_PP)),
            p("Modulation", strings(&T2_MOD)),
            p("Code rate", strings(&T2_CR)),
            p("FEC frame", strings(&T2_FRAME)),
            p("Profile", strings(&T2_PROFILE)),
        ],
        DvbSystem::S => vec![p("Code rate", strings(&S_CR))],
        DvbSystem::S2 => vec![
            p("Modulation", strings(&S2_MOD)),
            p("Code rate", strings(&S2_CR)),
            p("FEC frame", strings(&S2_FRAME)),
            p("Pilots", strings(&S2_PILOTS)),
            p("Roll-off", strings(&S2_ROLL_OFF)),
        ],
        DvbSystem::S2X => vec![
            p("Constellation", strings(&S2X_CONST)),
            p("Code rate", s2x_rates()),
            p("FEC frame", strings(&S2X_FRAME)),
            p("Pilots", strings(&S2X_PILOTS)),
            p("Roll-off", strings(&S2X_ROLL_OFF)),
        ],
    }
}

fn mode(system: DvbSystem, values: &[usize]) -> DvbMode {
    let mut value = [0i8; MAX_MODE_PARAMS];
    for (i, v) in values.iter().enumerate() {
        value[i] = *v as i8;
    }
    DvbMode {
        system,
        value,
        bw_mhz: 0.0,
        rate_mbps: 0.0,
        cn_db: 0.0,
        has_cn: true,
        cap_mbps: 0.0,
    }
}

fn build_t(out: &mut Vec<DvbMode>) {
    for b in 0..4 {
        for f in 0..2 {
            for g in 0..4 {
                for mo in 0..3 {
                    for c in 0..5 {
                        let mut m = mode(DvbSystem::T, &[b, f, g, mo, c]);
                        let tu = T_FFT[f].points as f64 * T_BW[b].t;
                        let ts = tu * (1.0 + fraction(T_GI[g]));
                        m.bw_mhz = T_FFT[f].k as f64 / tu;
                        m.rate_mbps = T_FFT[f].data as f64
                            * 2.0
                            * (mo as f64 + 1.0)
                            * fraction(T_CR[c])
                            * 188.0
                            / 204.0
                            / ts;
                        m.cn_db = T_CN[mo][c];
                        out.push(m);
                    }
                }
            }
        }
    }
}

/// T2-Base: every FFT, pilot pattern of table 58, 6 code rates, both FEC frames. T2-Lite (annex I): FFT 2K to 16K,
/// the pilot patterns of table I.5, 16 200 bit frames, the code rates 1/3, 2/5, 1/2 .. 3/4 without 256-QAM 2/3 and
/// 3/4, and at most 4 Mbit/s a PLP.
fn build_t2(out: &mut Vec<DvbMode>, sys: DvbSystem) {
    for lite in 0..2usize {
        for b in 0..t2_num_bw(sys) {
            for f in 0..6 {
                for e in 0..2 {
                    if T2_K[f][e] == 0 || (lite == 1 && !t2_lite_fft(T2_POINTS[f])) {
                        continue;
                    }
                    for g in 0..7 {
                        for pi in 0..8 {
                            if (t2_pilot_mask(T2_POINTS[f], T2_GI_L1[g], false, lite == 1) >> pi)
                                & 1
                                == 0
                            {
                                continue;
                            }
                            let Some(row) = T2_PP_TAB
                                .iter()
                                .find(|r| r.fft == f && r.ext == e && r.pp == pi)
                            else {
                                continue;
                            };
                            let tu = T2_POINTS[f] as f64 * T2_BW[t2_first_bw(sys) + b].t;
                            let ts = tu * (1.0 + fraction(T2_GI[g]));
                            for mo in 0..4 {
                                for c in 0..8 {
                                    for fr in lite..2 {
                                        if !t2_mod_cod_allowed(mo, c, lite == 1) {
                                            continue;
                                        }
                                        let mut m = mode(sys, &[b, f, e, g, pi, mo, c, fr, lite]);
                                        m.bw_mhz = T2_K[f][e] as f64 / tu;
                                        m.rate_mbps = row.cdata as f64
                                            * 2.0
                                            * (mo as f64 + 1.0)
                                            * (T2_KBCH[fr][c] - 80) as f64
                                            / T2_NLDPC[fr] as f64
                                            / ts;
                                        m.has_cn = c < 6;
                                        m.cn_db = if m.has_cn {
                                            T2_CN[fr][mo][c] + row.dbp
                                        } else {
                                            0.0
                                        };
                                        if lite == 1 {
                                            m.cap_mbps = T2_LITE_MAX_PLP_BPS / 1e6;
                                        }
                                        out.push(m);
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}

fn build_s(out: &mut Vec<DvbMode>) {
    for c in 0..5 {
        let mut m = mode(DvbSystem::S, &[c]);
        m.bw_mhz = 1.0 + S_ROLL_OFF;
        m.rate_mbps = 2.0 * fraction(S_CR[c]) * 188.0 / 204.0;
        m.cn_db = S_EBN0[c] + db(m.rate_mbps); // C/N = Eb/N0 + 10 log10(Rb / Rs)
        out.push(m);
    }
}

fn build_s2(out: &mut Vec<DvbMode>) {
    for fr in 0..2 {
        for mo in 0..4 {
            for c in 0..11 {
                if S2_ESN0[mo][c].is_nan() || S2_KBCH[fr][c] == 0 {
                    continue;
                }
                for pi in 0..2 {
                    for r in 0..3 {
                        let mut m = mode(DvbSystem::S2, &[mo, c, fr, pi, r]);
                        m.bw_mhz = 1.0 + ROLL_OFF[r];
                        m.rate_mbps = (S2_KBCH[fr][c] - 80) as f64
                            / plframe(if fr == 0 { 64800 } else { 16200 }, mo as i32 + 2, pi == 1)
                                as f64;
                        m.cn_db = S2_ESN0[mo][c];
                        m.has_cn = fr == 0; // table 13 is for normal frames only
                        out.push(m);
                    }
                }
            }
        }
    }
}

fn build_s2x(out: &mut Vec<DvbMode>, params: &[ModeParam]) {
    let index_of = |v: &[String], s: &str| v.iter().position(|x| x == s).unwrap_or(0);
    for mc in S2X.iter() {
        let con = index_of(&params[0].values, modcod_prefix(mc.name));
        let rate = index_of(&params[1].values, modcod_rate(mc.name));
        let vl = mc.plframe > 0;
        let pilots = if vl { 2..3 } else { 0..2 };
        for pi in pilots {
            for r in 0..6 {
                let mut m = mode(DvbSystem::S2X, &[con, rate, mc.frame, pi, r]);
                m.bw_mhz = 1.0 + ROLL_OFF[r];
                let frame = if vl {
                    mc.plframe
                } else {
                    plframe(mc.nldpc, mc.bits, pi == 1)
                };
                m.rate_mbps = (mc.kbch - 80) as f64 / frame as f64;
                m.cn_db = mc.esn0;
                out.push(m);
            }
        }
    }
}

pub fn modes(s: DvbSystem, params: &[ModeParam]) -> Vec<DvbMode> {
    let mut out = Vec::new();
    match s {
        DvbSystem::T => build_t(&mut out),
        DvbSystem::T2 | DvbSystem::T2Narrow => build_t2(&mut out, s),
        DvbSystem::S => build_s(&mut out),
        DvbSystem::S2 => build_s2(&mut out),
        DvbSystem::S2X => build_s2x(&mut out, params),
    }
    out
}
