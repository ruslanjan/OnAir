// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! SITOR-A / AMTOR (ITU-R M.476-5 Annex 1, ARQ mode A) monitor and test signal (port of core/src/sitor/sitor_arq.cpp).
//! The information sending station sends a block of three characters (210 ms) every 450 ms, the receiving station
//! answers in the pause with one 70 ms control signal; a monitor hears both, so it tells a new block from a repeat.

use super::ccir476::{self as c, FIGS, LTRS};
use onair_core::Complex32;
use std::f64::consts::PI;

pub const CS1: u8 = 0x65;
pub const CS2: u8 = 0x6A;
pub const CS3: u8 = 0x59;
pub const ARQ_BETA: u8 = 0x33;
pub const ARQ_ALPHA: u8 = 0x0F;
pub const ARQ_RQ: u8 = 0x66;
pub const CYCLE_BITS: usize = 45;
pub const BLOCK_BITS: u64 = 21;

fn is_service(w: u8) -> bool {
    matches!(w, ARQ_ALPHA | ARQ_BETA | ARQ_RQ)
}
fn cs_index(w: u8) -> u8 {
    match w {
        CS1 => 1,
        CS2 => 2,
        CS3 => 3,
        _ => 0,
    }
}
fn letter_of(w: u8) -> char {
    match c::char_of(w, false) {
        0 => '?',
        x => x as char,
    }
}

#[derive(Debug, Clone, Default)]
pub struct ArqStats {
    pub locked: bool,
    pub blocks: u64,
    pub new_blocks: u64,
    pub repeats: u64,
    pub bad: u64,
    pub control_signals: u64,
    pub chars: u64,
    pub changes: u32,
}

#[derive(Debug, Clone)]
pub struct ArqMonitor {
    invert: bool,
    bits: [u8; 256],
    n: u64,
    hist: [u32; CYCLE_BITS],
    phase: i64,
    next_end: u64,
    miss_run: u32,
    cs_hist: [f32; 18],
    cs_off: i32,
    cs_prev: u8,
    cs_prev2: u8,
    pending_cs_end: u64,
    have_pending: bool,
    prev_valid: bool,
    prev_block: [u8; 3],
    call_a: [u8; 3],
    call_a_valid: bool,
    figs: bool,
    expect_turn: bool,
    tail: String,
    pub stats: ArqStats,
    pub selcall: String,
    /// Events and text since the last take.
    pub events: Vec<String>,
    pub text: String,
}

impl ArqMonitor {
    pub fn new(invert: bool) -> ArqMonitor {
        ArqMonitor {
            invert,
            bits: [0; 256],
            n: 0,
            hist: [0; CYCLE_BITS],
            phase: -1,
            next_end: 0,
            miss_run: 0,
            cs_hist: [0.0; 18],
            cs_off: -1,
            cs_prev: 0,
            cs_prev2: 0,
            pending_cs_end: 0,
            have_pending: false,
            prev_valid: false,
            prev_block: [0; 3],
            call_a: [0; 3],
            call_a_valid: false,
            figs: false,
            expect_turn: false,
            tail: String::new(),
            stats: ArqStats::default(),
            selcall: String::new(),
            events: Vec::new(),
            text: String::new(),
        }
    }

    fn word_at(&self, end: u64) -> Option<u8> {
        if end + 1 < 7 || end >= self.n || self.n - end > 200 {
            return None;
        }
        let v = (0..7).fold(0u8, |v, i| {
            v | (self.bits[((end - 6 + i as u64) & 255) as usize] << i)
        });
        c::valid(v).then_some(v)
    }

    fn block_at(&self, end: u64) -> Option<[u8; 3]> {
        if end + 1 < BLOCK_BITS {
            return None;
        }
        Some([
            self.word_at(end - 14)?,
            self.word_at(end - 7)?,
            self.word_at(end)?,
        ])
    }

    fn event(&mut self, s: &str) {
        self.events.push(s.to_string());
    }

    fn unlock(&mut self) {
        if self.stats.locked {
            self.event("SITOR-A: link lost");
        }
        self.stats.locked = false;
        self.phase = -1;
        self.miss_run = 0;
        self.have_pending = false;
        self.cs_prev = 0;
        self.cs_prev2 = 0;
        self.prev_valid = false;
        self.call_a_valid = false;
        self.expect_turn = false;
    }

    pub fn push_bit(&mut self, soft: f32) {
        let b = (soft > 0.0) as u8 ^ self.invert as u8;
        self.bits[(self.n & 255) as usize] = b;
        self.n += 1;
        let e = self.n - 1;
        let w = self.block_at(e);
        let ph = (e % CYCLE_BITS as u64) as usize;
        self.hist[ph] = (self.hist[ph] << 1) | w.is_some() as u32;
        if self.have_pending && e >= self.pending_cs_end + 24 {
            self.have_pending = false;
            self.scan_cs(self.pending_cs_end);
        }
        let cyc = CYCLE_BITS as u64;
        if !self.stats.locked {
            if let Some(w) = w
                && self.hist[ph] & 0xF == 0xF
            {
                self.stats.locked = true;
                self.phase = ph as i64;
                self.miss_run = 0;
                self.cs_prev = 0;
                self.cs_prev2 = 0;
                self.prev_valid = false;
                self.event("SITOR-A: link found (blocks every 450 ms)");
                for j in (1..=3u64).rev() {
                    let be = e.saturating_sub(j * cyc);
                    if let Some(pw) = self.block_at(be) {
                        self.on_block(pw, be);
                        self.have_pending = false;
                        self.scan_cs(be);
                    }
                }
                self.on_block(w, e);
                self.next_end = e + cyc;
            }
            return;
        }
        let dph = (ph as i64 - self.phase).abs();
        let turn = if self.expect_turn {
            self.hist[ph] & 1 == 1
        } else {
            self.miss_run >= 2 && self.hist[ph] & 3 == 3
        };
        if let Some(w) = w
            && turn
            && dph.min(CYCLE_BITS as i64 - dph) > 2
        {
            self.stats.changes += 1;
            self.event("SITOR-A: the other station is sending now");
            self.figs = false;
            self.expect_turn = false;
            self.phase = ph as i64;
            self.miss_run = 0;
            self.cs_off = -1;
            self.cs_hist = [0.0; 18];
            self.cs_prev = 0;
            self.cs_prev2 = 0;
            self.prev_valid = false;
            let be = e.saturating_sub(cyc);
            if self.hist[ph] & 2 != 0
                && let Some(pw) = self.block_at(be)
            {
                self.on_block(pw, be);
                self.have_pending = false;
                self.scan_cs(be);
            }
            self.on_block(w, e);
            self.next_end = e + cyc;
            return;
        }
        if e != self.next_end + 1 {
            return;
        }
        if self.expect_turn {
            self.next_end += cyc;
            self.miss_run += 1;
            if self.miss_run >= 24 {
                self.unlock();
            }
            return;
        }
        let mut got = None;
        for cand in [
            self.next_end,
            self.next_end.saturating_sub(1),
            self.next_end + 1,
        ] {
            if let Some(c) = self.block_at(cand) {
                got = Some((cand, c));
                break;
            }
        }
        match got {
            Some((g, c)) => {
                self.miss_run = 0;
                self.phase = (g % cyc) as i64;
                self.on_block(c, g);
                self.next_end = g + cyc;
            }
            None => {
                self.miss_run += 1;
                self.stats.bad += 1;
                self.prev_valid = false;
                self.pending_cs_end = self.next_end;
                self.have_pending = true;
                self.next_end += cyc;
                if self.miss_run >= 24 {
                    self.unlock();
                }
            }
        }
    }

    fn scan_cs(&mut self, end: u64) {
        for h in self.cs_hist.iter_mut() {
            *h *= 0.8;
        }
        for o in 0..=17u64 {
            if self.word_at(end + 7 + o).is_some_and(|w| cs_index(w) != 0) {
                self.cs_hist[o as usize] += 1.0;
            }
        }
        let (mut best, mut bv, mut second) = (-1i32, 0f32, 0f32);
        for o in 0..18 {
            if self.cs_hist[o] > bv {
                second = bv;
                bv = self.cs_hist[o];
                best = o as i32;
            } else if self.cs_hist[o] > second {
                second = self.cs_hist[o];
            }
        }
        self.cs_off = if best >= 0 && bv >= 2.0 && bv >= 1.4 * second {
            best
        } else {
            -1
        };
        let mut cs = 0;
        if self.cs_off >= 0
            && let Some(w) = self.word_at(end + 7 + self.cs_off as u64)
        {
            cs = cs_index(w);
        }
        if cs != 0 {
            self.stats.control_signals += 1;
        }
        if cs == 3 {
            self.stats.changes += 1;
            self.event("SITOR-A: CS3, the receiving station asks to change direction");
        }
        self.cs_prev2 = self.cs_prev;
        self.cs_prev = cs;
    }

    fn on_block(&mut self, w: [u8; 3], end: u64) {
        self.stats.blocks += 1;
        self.pending_cs_end = end;
        self.have_pending = true;
        if w.contains(&ARQ_RQ) {
            // call blocks: RQ in the second place, then RQ in the third place
            if w[1] == ARQ_RQ && w[0] != ARQ_RQ && w[2] != ARQ_RQ {
                self.call_a = w;
                self.call_a_valid = true;
            } else if w[2] == ARQ_RQ && w[0] != ARQ_RQ && w[1] != ARQ_RQ && self.call_a_valid {
                let call: String = [
                    letter_of(self.call_a[0]),
                    letter_of(self.call_a[2]),
                    letter_of(w[0]),
                    letter_of(w[1]),
                ]
                .iter()
                .collect();
                if call != self.selcall {
                    self.selcall = call.clone();
                    self.event(&format!("SITOR-A: call to {call}"));
                }
                self.call_a_valid = false;
            }
            self.cs_prev = 0;
            self.cs_prev2 = 0;
            self.prev_valid = false;
            return;
        }
        self.call_a_valid = false;
        let same = self.prev_valid && w == self.prev_block;
        let repeat =
            if self.cs_prev != 0 && self.cs_prev2 != 0 && self.cs_prev != 3 && self.cs_prev2 != 3 {
                self.cs_prev == self.cs_prev2 && same
            } else {
                same
            };
        self.prev_block = w;
        self.prev_valid = true;
        if repeat {
            self.stats.repeats += 1;
            return;
        }
        self.stats.new_blocks += 1;
        self.emit(w);
    }

    fn emit(&mut self, w: [u8; 3]) {
        if w == [ARQ_ALPHA; 3] {
            self.event("SITOR-A: end of communication");
            return;
        }
        if w == [ARQ_BETA, ARQ_ALPHA, ARQ_BETA] {
            self.event("SITOR-A: change-over acknowledged");
            self.expect_turn = true;
            return;
        }
        let mut out = String::new();
        for x in w {
            if is_service(x) {
                continue;
            }
            if x == LTRS {
                self.figs = false;
                continue;
            }
            if x == FIGS {
                self.figs = true;
                continue;
            }
            let ch = c::char_of(x, self.figs);
            if ch == 0 {
                continue;
            }
            out.push(ch as char);
            self.tail.push(ch as char);
            if self.tail.len() > 4 {
                self.tail.remove(0);
            }
            if self.figs && self.tail.ends_with("+?") {
                self.event("SITOR-A: \"+?\", the sending station hands over");
            }
        }
        if out.is_empty() {
            return;
        }
        self.stats.chars += out.len() as u64;
        self.text.push_str(&out);
    }
}

// ---- test signal ----------------------------------------------------------------------------------------------------

#[derive(Debug, Clone)]
pub struct ArqGenCfg {
    pub rate: f64,
    pub centre_hz: f64,
    pub shift_hz: f64,
    pub baud: f64,
    pub irs_level: f64,
    pub irs_delay_bits: f64,
    pub irs_offset_hz: f64,
    pub repeat_every: usize,
    pub call: bool,
    pub call_pairs: usize,
    pub selcall: String,
    pub change_over: bool,
    pub text2: String,
    pub end_of_comm: bool,
    pub lead_sec: f64,
    pub tail_sec: f64,
}

impl Default for ArqGenCfg {
    fn default() -> Self {
        ArqGenCfg {
            rate: 12_000.0,
            centre_hz: 1700.0,
            shift_hz: 170.0,
            baud: 100.0,
            irs_level: 0.5,
            irs_delay_bits: 8.4,
            irs_offset_hz: 4.0,
            repeat_every: 5,
            call: true,
            call_pairs: 4,
            selcall: "QCXT".into(),
            change_over: false,
            text2: String::new(),
            end_of_comm: true,
            lead_sec: 0.5,
            tail_sec: 0.5,
        }
    }
}

/// The blocks of a text (shifts added, padded with idle beta).
pub fn arq_words(text: &str) -> Vec<u8> {
    let mut w = c::encode(text);
    while !w.len().is_multiple_of(3) {
        w.push(ARQ_BETA);
    }
    w
}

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
