// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// The link as complex baseband, amplitude 1 for the calling station (no noise).
pub fn gen_sitor_arq(cfg: &ArqGenCfg, text: &str) -> Vec<Complex32> {
    struct Burst {
        start_bit: f64,
        words: Vec<u8>,
        a: bool,
    }
    let mut bursts: Vec<Burst> = Vec::new();
    let mut cyc = cfg.lead_sec * cfg.baud;
    let cycle = |bursts: &mut Vec<Burst>, cyc: &mut f64, a: Vec<u8>, b: Vec<u8>| {
        let a_len = 7.0 * a.len() as f64;
        if !a.is_empty() {
            bursts.push(Burst {
                start_bit: *cyc,
                words: a,
                a: true,
            });
        }
        if !b.is_empty() {
            bursts.push(Burst {
                start_bit: *cyc + a_len + cfg.irs_delay_bits,
                words: b,
                a: false,
            });
        }
        *cyc += CYCLE_BITS as f64;
    };
    let code = |ch: u8| c::code_of(ch, false).unwrap_or(ARQ_BETA);
    let sc = cfg.selcall.as_bytes();
    if cfg.call && sc.len() >= 4 {
        let call1 = vec![code(sc[0]), ARQ_RQ, code(sc[1])];
        let call2 = vec![code(sc[2]), code(sc[3]), ARQ_RQ];
        for _ in 1..cfg.call_pairs.max(1) {
            cycle(&mut bursts, &mut cyc, call1.clone(), vec![]);
            cycle(&mut bursts, &mut cyc, call2.clone(), vec![]);
        }
        cycle(&mut bursts, &mut cyc, call1.clone(), vec![]);
        cycle(&mut bursts, &mut cyc, call2.clone(), vec![CS1]);
        cycle(&mut bursts, &mut cyc, call1, vec![CS1]);
    }
    let mut answer_b = vec![CS1];
    let send = |bursts: &mut Vec<Burst>,
                cyc: &mut f64,
                words: &[u8],
                a_sends: bool,
                answer_b: &mut Vec<u8>| {
        let mut want = 1;
        let mut n_blocks = 0;
        let mut i = 0;
        while i + 3 <= words.len() {
            let blk = words[i..i + 3].to_vec();
            n_blocks += 1;
            let mutilate = cfg.repeat_every > 0 && n_blocks % cfg.repeat_every == 0;
            let next = if mutilate {
                want
            } else if want == 1 {
                2
            } else {
                1
            };
            let cs = vec![if next == 1 { CS1 } else { CS2 }];
            if a_sends {
                cycle(bursts, cyc, blk, cs);
            } else {
                cycle(bursts, cyc, answer_b.clone(), blk);
                *answer_b = cs;
            }
            if !mutilate {
                i += 3;
                want = next;
            }
        }
    };
    let t1 = if cfg.change_over {
        format!("{text}+?")
    } else {
        text.to_string()
    };
    send(&mut bursts, &mut cyc, &arq_words(&t1), true, &mut answer_b);
    if cfg.change_over {
        cycle(&mut bursts, &mut cyc, vec![ARQ_BETA; 3], vec![CS3]);
        cycle(
            &mut bursts,
            &mut cyc,
            vec![ARQ_BETA, ARQ_ALPHA, ARQ_BETA],
            vec![],
        );
        cycle(&mut bursts, &mut cyc, vec![CS1], vec![ARQ_RQ; 3]);
        send(
            &mut bursts,
            &mut cyc,
            &arq_words(&cfg.text2),
            false,
            &mut answer_b,
        );
        if cfg.end_of_comm {
            cycle(&mut bursts, &mut cyc, answer_b.clone(), vec![ARQ_ALPHA; 3]);
        }
    } else if cfg.end_of_comm {
        cycle(&mut bursts, &mut cyc, vec![ARQ_ALPHA; 3], vec![CS1]);
    }
    let total_bits = cyc + cfg.tail_sec * cfg.baud;
    let spb = cfg.rate / cfg.baud;
    let mut out = vec![Complex32::default(); (total_bits * spb) as usize + 1];
    let (mut ph_a, mut ph_b) = (0f64, 0f64);
    let ramp = 0.001 * cfg.rate;
    for b in &bursts {
        let bits = c::codes_to_bits(&b.words);
        let amp = if b.a { 1.0 } else { cfg.irs_level };
        let off = if b.a { 0.0 } else { cfg.irs_offset_hz };
        let ph = if b.a { &mut ph_a } else { &mut ph_b };
        let s0 = b.start_bit * spb;
        let len = bits.len() as f64 * spb;
        let i0 = s0.ceil() as usize;
        let i1 = out.len().min((s0 + len) as usize);
        for i in i0..i1 {
            let k = (((i as f64 - s0) / spb) as usize).min(bits.len() - 1);
            let f = cfg.centre_hz + off + if bits[k] == 1 { 0.5 } else { -0.5 } * cfg.shift_hz;
            *ph = (*ph + 2.0 * PI * f / cfg.rate) % (2.0 * PI);
            let a = i as f64 - s0;
            let z = s0 + len - i as f64;
            let mut g = 1.0f64;
            if a < ramp {
                g = 0.5 - 0.5 * (PI * a / ramp).cos();
            }
            if z < ramp {
                g = g.min(0.5 - 0.5 * (PI * z / ramp).cos());
            }
            out[i] += Complex32::new((amp * g * ph.cos()) as f32, (amp * g * ph.sin()) as f32);
        }
    }
    out
}
