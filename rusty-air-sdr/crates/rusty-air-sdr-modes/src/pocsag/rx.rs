// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! POCSAG receiver (after core/src/pager/pager_rx.cpp, POCSAG part).
//!
//! Channel filter and FM discriminator (4.5 kHz = 1.0). The discriminator output is kept as a running sum,
//! so the mean frequency over any symbol window is one subtraction. Three searchers, one per baud rate
//! (512, 1200, 2400), look at every sample for the sync code word, in either polarity; the first that finds
//! it, at the sample where its match is best, locks on: the rate is detected by which searcher matched.
//! Locked, the receiver reads 16 code words, then looks for the next batch's sync word within a quarter of
//! a symbol of where it should be (this follows the symbol clock); when it is not there the transmission
//! has ended. The BCH(31,21) correction, word classes and text are `rusty_air_sdr_pager`.

use super::signal::SYNC;
use rusty_air_sdr_core::{Complex32, Decode, RxOutput, RxStatus};
use rusty_air_sdr_dsp::{ComplexFir, FmDemod, fir};
use rusty_air_sdr_pager::pocsag::{Word, classify};
use rusty_air_sdr_pager::text;

const RATE: f64 = 48_000.0;
const BAUDS: [u32; 3] = [512, 1200, 2400];
/// Smallest sync-word amplitude (mean distance of the symbols from their mean, in units of the deviation).
const MIN_AMP: f64 = 0.3;
/// Wrong bits allowed in the sync word that starts a lock, and in the sync words of the next batches.
const SYNC_ERR_FIRST: u32 = 2;
const SYNC_ERR_NEXT: u32 = 5;
/// History kept for the searchers (the 512 baud sync word is 3000 samples long).
const HISTORY: usize = 8192;

struct Pat {
    sps: f64,
    w: usize,
    off: [usize; 32],
}

impl Pat {
    fn new(baud: u32) -> Self {
        let sps = RATE / baud as f64;
        let mut off = [0usize; 32];
        for (k, o) in off.iter_mut().enumerate() {
            *o = ((31 - k) as f64 * sps).round() as usize;
        }
        Pat {
            sps,
            w: sps.round() as usize,
            off,
        }
    }
}

#[derive(Clone, Copy, Default)]
struct Hit {
    score: f64,
    mean: f64,
    pol: f64,
    at: u64,
}

struct Lock {
    h: usize,
    pol: f64,
    mean: f64,
    /// End (sample position) of the next symbol window.
    next_end: f64,
    word: u32,
    nbits: u32,
    /// Index of the next code word in the batch; 16 = the sync word.
    widx: usize,
    /// End of the sync word expected, once read: then the receiver waits for the samples after it.
    sync_check: Option<f64>,
    failed_in_batch: u32,
    amp: f64,
    var: f64,
}

struct Message {
    ric: u32,
    func: u32,
    bits: Vec<u8>,
    damaged: bool,
    /// Bits the BCH code corrected in the address word and in all the words.
    addr_fixed: i32,
    fixed: i32,
    words: i32,
}

pub struct PocsagReceiver {
    chan: ComplexFir,
    fm: FmDemod,
    /// Running sum of the discriminator output: cum[i] = sum of the samples before absolute index base + i.
    cum: Vec<f64>,
    base: u64,
    pats: [Pat; 3],
    search_peak: Option<(usize, Hit, i64)>,
    lock: Option<Lock>,
    msg: Option<Message>,
    // status
    power: f64,
    decodes: u64,
    dropped: u64,
    snr_db: Option<f32>,
    last_baud: u32,
}

impl Default for PocsagReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl PocsagReceiver {
    pub fn new() -> Self {
        // the signal is +-4.5 kHz plus half the 2400 baud rate; room for 1.5 kHz of tuning error
        let taps = fir::lowpass_taps(8_000.0 / RATE as f32, 4_000.0 / RATE as f32);
        PocsagReceiver {
            chan: ComplexFir::new(taps),
            fm: FmDemod::new(RATE as f32, super::signal::DEVIATION_HZ as f32),
            cum: vec![0.0],
            base: 0,
            pats: [Pat::new(BAUDS[0]), Pat::new(BAUDS[1]), Pat::new(BAUDS[2])],
            search_peak: None,
            lock: None,
            msg: None,
            power: 0.0,
            decodes: 0,
            dropped: 0,
            snr_db: None,
            last_baud: 0,
        }
    }

    /// Absolute index of the next sample.
    fn cur(&self) -> u64 {
        self.base + self.cum.len() as u64 - 1
    }

    /// Mean of the `w` samples ending (exclusive) at absolute index `end`.
    fn v(&self, end: u64, w: usize) -> f64 {
        let e = end.saturating_sub(self.base) as usize;
        if e < w || e >= self.cum.len() {
            return 0.0;
        }
        (self.cum[e] - self.cum[e - w]) / w as f64
    }

    /// The sync word at baud index `h` with its last symbol ending at `end`: (hit, wrong bits).
    fn eval_sync(&self, h: usize, end: u64, pol_fixed: Option<f64>) -> Option<(Hit, u32)> {
        let p = &self.pats[h];
        if end < self.base + (p.off[0] + p.w) as u64 {
            return None;
        }
        let mut x = [0f64; 32];
        let mut mean = 0.0;
        for (xk, &off) in x.iter_mut().zip(&p.off) {
            *xk = self.v(end - off as u64, p.w);
            mean += *xk;
        }
        mean /= 32.0;
        let mut word = 0u32;
        for &xk in &x {
            word = (word << 1) | (xk < mean) as u32;
        }
        let mism = (word ^ SYNC).count_ones();
        let pol = match pol_fixed {
            Some(p) => p,
            None if mism <= 16 => 1.0,
            None => -1.0,
        };
        let err = if pol > 0.0 { mism } else { 32 - mism };
        let mut score = 0.0;
        for (k, &xk) in x.iter().enumerate() {
            let s = if (SYNC >> (31 - k)) & 1 != 0 {
                -1.0
            } else {
                1.0
            };
            score += s * (xk - mean);
        }
        score *= pol / 32.0;
        Some((
            Hit {
                score,
                mean,
                pol,
                at: end,
            },
            err,
        ))
    }

    pub fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut p = 0.0f64;
        let mut np = 0usize;
        for &x in iq {
            let x = if x.re.is_finite() && x.im.is_finite() {
                x
            } else {
                Complex32::default()
            };
            let pw = x.norm_sqr() as f64;
            if pw.is_finite() {
                p += pw;
                np += 1;
            }
            let y = self.chan.process_sample(x);
            let f = self.fm.process_sample(y) as f64;
            let f = if f.is_finite() {
                f.clamp(-4.0, 4.0)
            } else {
                0.0
            };
            let last = self.cum.last().copied().unwrap_or(0.0);
            self.cum.push(last + f);
            self.step(out);
            if self.cum.len() > 8 * HISTORY {
                let drop = self.cum.len() - HISTORY;
                self.cum.drain(..drop);
                self.base += drop as u64;
            }
        }
        if np > 0 {
            let m = p / np as f64;
            self.power = if self.power > 0.0 {
                self.power + 0.1 * (m - self.power)
            } else {
                m
            };
        }
    }

    fn step(&mut self, out: &mut RxOutput) {
        if self.lock.is_some() {
            self.advance(out);
            return;
        }
        let cur = self.cur();
        if let Some((h, best, hold)) = self.search_peak {
            let mut best = best;
            if let Some((hit, err)) = self.eval_sync(h, cur, Some(best.pol))
                && err <= SYNC_ERR_FIRST
                && hit.score > best.score
            {
                best = hit;
            }
            if hold <= 1 {
                self.search_peak = None;
                self.start_lock(h, best);
            } else {
                self.search_peak = Some((h, best, hold - 1));
            }
            return;
        }
        for h in 0..3 {
            let Some((hit, err)) = self.eval_sync(h, cur, None) else {
                continue;
            };
            if err > SYNC_ERR_FIRST || hit.score < MIN_AMP {
                continue;
            }
            let hold = (self.pats[h].sps * 0.6).ceil() as i64;
            self.search_peak = Some((h, hit, hold));
            return;
        }
    }

    fn start_lock(&mut self, h: usize, hit: Hit) {
        self.last_baud = BAUDS[h];
        self.lock = Some(Lock {
            h,
            pol: hit.pol,
            mean: hit.mean,
            next_end: hit.at as f64 + self.pats[h].sps,
            word: 0,
            nbits: 0,
            widx: 0,
            sync_check: None,
            failed_in_batch: 0,
            amp: hit.score,
            var: 0.0,
        });
    }

    fn advance(&mut self, out: &mut RxOutput) {
        let cur = self.cur();
        let Some(mut lk) = self.lock.take() else {
            return;
        };
        let p = &self.pats[lk.h];
        let (sps, w) = (p.sps, p.w);
        if let Some(sync_end) = lk.sync_check {
            // wait for the samples a quarter symbol past it, then pick the best timing
            let d = (sps / 4.0).round().max(1.0) as i64;
            if (cur as f64) < sync_end.round() + d as f64 {
                self.lock = Some(lk);
                return;
            }
            let mut best: Option<(Hit, u32)> = None;
            for o in -d..=d {
                let end = (sync_end.round() as i64 + o).max(0) as u64;
                if let Some((hit, err)) = self.eval_sync(lk.h, end, Some(lk.pol))
                    && err <= SYNC_ERR_NEXT
                    && best.is_none_or(|b| hit.score > b.0.score)
                {
                    best = Some((hit, err));
                }
            }
            match best {
                Some((hit, _)) if hit.score > 0.5 * MIN_AMP => {
                    let shift = hit.at as f64 - sync_end.round();
                    lk.next_end = sync_end + shift + sps;
                    lk.mean = 0.7 * lk.mean + 0.3 * hit.mean;
                    lk.sync_check = None;
                    lk.widx = 0;
                    lk.failed_in_batch = 0;
                    self.lock = Some(lk);
                }
                _ => {
                    // the transmission has ended
                    self.finish(out);
                    self.update_snr(&lk);
                }
            }
            return;
        }
        while (cur as f64) >= lk.next_end.round() {
            let end = lk.next_end.round() as u64;
            let x = self.v(end, w);
            let dist = (x - lk.mean) * -lk.pol; // > 0 for a 1 (the lower frequency)
            let bit = dist > 0.0;
            lk.amp += 0.01 * (dist.abs() - lk.amp);
            lk.var += 0.01 * ((dist.abs() - lk.amp).powi(2) - lk.var);
            lk.word = (lk.word << 1) | bit as u32;
            lk.nbits += 1;
            lk.next_end += sps;
            if lk.nbits < 32 {
                continue;
            }
            let word = lk.word;
            lk.word = 0;
            lk.nbits = 0;
            if lk.widx == 16 {
                lk.sync_check = Some(lk.next_end - sps);
                self.lock = Some(lk);
                return;
            }
            let widx = lk.widx;
            lk.widx += 1;
            if !self.word(word, widx, lk.failed_in_batch, out) {
                lk.failed_in_batch += 1;
            }
        }
        self.lock = Some(lk);
    }

    fn update_snr(&mut self, lk: &Lock) {
        if lk.var > 0.0 && lk.amp > 0.0 {
            let snr = 10.0 * (lk.amp * lk.amp / lk.var).log10();
            if snr.is_finite() {
                self.snr_db = Some(snr as f32);
            }
        }
    }

    /// One code word at position `widx` of its batch (`failed` words of the batch were lost before it).
    /// Returns false when it could not be repaired.
    fn word(&mut self, raw: u32, widx: usize, failed: u32, out: &mut RxOutput) -> bool {
        let (w, _) = classify(raw);
        match w {
            Word::Failed => {
                if let Some(m) = &mut self.msg {
                    m.damaged = true;
                }
                false
            }
            Word::Idle => {
                self.finish(out);
                true
            }
            Word::Address { ric18, func, bits } => {
                self.finish(out);
                // a batch that already lost words is noise more than a signal: a random word is within two bits of
                // a code word one time in four
                self.msg = Some(Message {
                    ric: (ric18 << 3) | (widx as u32 / 2),
                    func,
                    bits: Vec::new(),
                    damaged: failed >= 2,
                    addr_fixed: bits,
                    fixed: bits,
                    words: 1,
                });
                true
            }
            Word::Data { data20, bits } => {
                if let Some(m) = &mut self.msg {
                    m.fixed += bits;
                    m.words += 1;
                    // a page longer than any real one is a run of noise that passed the checks
                    if m.bits.len() < 20 * 200 {
                        m.bits
                            .extend((0..20).rev().map(|i| ((data20 >> i) & 1) as u8));
                    } else {
                        m.damaged = true;
                    }
                }
                true
            }
        }
    }

    fn finish(&mut self, out: &mut RxOutput) {
        let Some(m) = self.msg.take() else { return };
        // Checks beyond the BCH code: an address that needed two corrections, a tone page (address alone) that
        // needed any, or more than one corrected bit a word on average, is more likely noise than a page.
        let suspect =
            m.addr_fixed >= 2 || (m.bits.is_empty() && m.addr_fixed > 0) || m.fixed > m.words;
        if m.damaged || suspect {
            self.dropped += 1;
            return;
        }
        let (kind, text) = if m.bits.is_empty() {
            ("tone", String::new())
        } else if text::looks_alpha(&m.bits) {
            let mut buf = vec![0u8; m.bits.len() / 7 + 1];
            let n = text::alpha_from_bits(&m.bits, &mut buf);
            ("alpha", String::from_utf8_lossy(&buf[..n]).into_owned())
        } else {
            let mut buf = vec![0u8; m.bits.len() / 4 + 1];
            let n = text::numeric_from_bits(&m.bits, text::NUM_POCSAG, false, &mut buf);
            ("numeric", String::from_utf8_lossy(&buf[..n]).into_owned())
        };
        let one_line: String = text
            .chars()
            .map(|c| if c.is_control() { ' ' } else { c })
            .collect();
        let summary = if kind == "tone" {
            format!("RIC {}/{} tone", m.ric, m.func)
        } else {
            format!("RIC {}/{} {kind}: {}", m.ric, m.func, one_line.trim_end())
        };
        self.decodes += 1;
        out.decodes.push(
            Decode::new(crate::pocsag::ID, summary)
                .field("ric", m.ric)
                .field("function", m.func)
                .field("type", kind)
                .field("baud", self.last_baud)
                .field("text", text)
                .field("corrected_bits", m.fixed),
        );
    }

    pub fn status(&self) -> RxStatus {
        let level_db = if self.power > 0.0 {
            10.0 * self.power.log10()
        } else {
            -200.0
        } as f32;
        let locked = self.lock.is_some();
        let text = match &self.lock {
            Some(lk) => format!("locked, {} baud", BAUDS[lk.h]),
            None if self.last_baud > 0 => format!(
                "searching (last {} baud, {} damaged pages dropped)",
                self.last_baud, self.dropped
            ),
            None => "searching".to_string(),
        };
        RxStatus {
            locked,
            level_db,
            snr_db: self.snr_db,
            text,
            decodes: self.decodes,
        }
    }
}
