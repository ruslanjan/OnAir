// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The LTR receiver (a port of `ltr_rx.cpp`): FM discriminator at 24 kHz with a 3.5 kHz channel filter, 150 Hz low-pass,
//! decimation to 2400 Hz (8 samples per bit), integrate-and-dump slicing at every phase and a search for the 9-bit sync
//! in both polarities. Neighbouring phases that hit the same word are merged (the middle one is used). A word is
//! accepted when every bit sits clearly on one side of the threshold, its check bits verify and its fields are plausible.

use super::ID;
use super::proto::*;
use crate::common::{Bq, CLp, Disc, clean};
use rusty_air_sdr_core::{Complex32, Decode, Receiver, RxOutput, RxStatus, TableOut};
use std::collections::BTreeMap;

pub const RATE: f64 = 24_000.0;
const DECIM: u32 = 10;
const SPS: u64 = 8;
const MIN_RANGE_HZ: f64 = 80.0;
const LOCK_SEC: f64 = 15.0;
/// A word identical to the last one is listed again only after this many seconds (repeaters send each word again and again).
const REPEAT_SEC: f64 = 2.0;

/// The peak envelope of the sliced data (fast attack, slow decay).
#[derive(Clone, Copy, Debug, Default)]
struct Env {
    hi: f64,
    lo: f64,
}

impl Env {
    fn push(&mut self, s: f64) {
        self.hi += if s > self.hi { 0.05 } else { 0.0005 } * (s - self.hi);
        self.lo += if s < self.lo { 0.05 } else { 0.0005 } * (s - self.lo);
    }
    fn mid(&self) -> f64 {
        0.5 * (self.hi + self.lo)
    }
    fn range(&self) -> f64 {
        self.hi - self.lo
    }
}

#[derive(Clone, Copy, Debug)]
struct Hit {
    n: u64,
    word: u64,
    inv: bool,
}

#[derive(Clone, Copy, Debug, Default)]
struct Rep {
    as_goto: u64,
    as_home: u64,
    as_free: u64,
    last: f64,
}

pub struct LtrRx {
    lp: CLp,
    disc: Disc,
    dlp: [Bq; 2],
    dcount: u32,
    env: Env,
    n: u64,
    ring: [f64; 512],
    reg: [u64; SPS as usize],
    hits: Vec<Hit>,
    suppress_until: u64,
    first_hit: u64,
    last_good: f64,
    last_word: Option<(Word, f64)>,
    rep: BTreeMap<u32, Rep>,
    area: Option<u32>,
    syncs: u64,
    good: u64,
    bad: u64,
    decodes: u64,
    level_db: f32,
    table_dirty: bool,
    last_table: f64,
    out: Vec<Decode>,
}

impl Default for LtrRx {
    fn default() -> Self {
        Self::new()
    }
}

impl LtrRx {
    pub fn new() -> LtrRx {
        LtrRx {
            lp: CLp::new(3500.0, RATE),
            disc: Disc::new(RATE),
            dlp: [
                Bq::lowpass(150.0, RATE, 0.5412),
                Bq::lowpass(150.0, RATE, 1.3066),
            ],
            dcount: 0,
            env: Env::default(),
            n: 0,
            ring: [0.0; 512],
            reg: [0; SPS as usize],
            hits: Vec::with_capacity(16),
            suppress_until: 0,
            first_hit: 0,
            last_good: -1e9,
            last_word: None,
            rep: BTreeMap::new(),
            area: None,
            syncs: 0,
            good: 0,
            bad: 0,
            decodes: 0,
            level_db: -200.0,
            table_dirty: false,
            last_table: -1e9,
            out: Vec::new(),
        }
    }

    fn time(&self) -> f64 {
        self.n as f64 / 2400.0
    }

    fn handle(&mut self, h: Hit) {
        let mask = (1u64 << 40) - 1;
        let w = if h.inv { !h.word & mask } else { h.word & mask };
        let Some(word) = Word::parse(w) else {
            return;
        };
        self.syncs += 1;
        if self.env.range() < MIN_RANGE_HZ {
            return;
        }
        // eye check: every bit, integrated over its 8 samples, must sit clearly on one side of the threshold
        let thr = self.env.mid();
        let half = 0.5 * self.env.range();
        for i in 0..WORD_BITS as u64 {
            let last =
                h.n.wrapping_sub(1)
                    .wrapping_sub((WORD_BITS as u64 - 1 - i) * SPS);
            let sum: f64 = (0..SPS)
                .map(|k| self.ring[(last.wrapping_sub(k) & 511) as usize])
                .sum();
            if (sum / SPS as f64 - thr).abs() < 0.15 * half {
                return;
            }
        }
        if !word.check_ok(h.inv) || !word.plausible() {
            self.bad += 1;
            return;
        }
        let t = self.time();
        self.good += 1;
        self.last_good = t;
        self.area = Some(word.area);
        for (ch, which) in [(word.goto_ch, 0), (word.home, 1), (word.free_ch, 2)] {
            if (1..=20).contains(&ch) {
                let r = self.rep.entry(ch).or_default();
                r.last = t;
                match which {
                    0 => r.as_goto += 1,
                    1 => r.as_home += 1,
                    _ => r.as_free += 1,
                }
            }
        }
        self.table_dirty = true;
        if let Some((lw, lt)) = self.last_word
            && lw == word
            && t - lt < REPEAT_SEC
        {
            return;
        }
        self.last_word = Some((word, t));
        let kind = kind_of(word.id);
        let tg = word.talkgroup();
        let s = format!(
            "LTR {tg}{}: go to {}, home {}, free {}",
            if kind.is_empty() {
                String::new()
            } else {
                format!(" ({kind})")
            },
            word.goto_ch,
            word.home,
            word.free_ch
        );
        // a user's word that sends it to a repeater: the trunking follower takes it as a voice grant
        let grant = kind.is_empty() && (1..=20).contains(&word.goto_ch);
        let d = Decode::new(ID, s)
            .field(
                "type",
                if grant {
                    "grant"
                } else if kind.is_empty() {
                    "word"
                } else {
                    kind
                },
            )
            .field("talkgroup", &tg)
            .field("lcn", word.goto_ch)
            .field("area", word.area)
            .field("goto", word.goto_ch)
            .field("home", word.home)
            .field("id", word.id)
            .field("free", word.free_ch)
            .field("kind", kind)
            .field("chk", format!("{:02X}", word.chk))
            .field("inverted", h.inv)
            .field("t", format!("{t:.2}"));
        self.decodes += 1;
        if self.out.len() < 256 {
            self.out.push(d);
        }
    }

    fn sample(&mut self, s: f64) {
        let n = self.n;
        self.ring[(n & 511) as usize] = s;
        self.env.push(s);
        let thr = self.env.mid();
        let sum: f64 = (0..SPS)
            .map(|k| self.ring[(n.wrapping_sub(k) & 511) as usize])
            .sum();
        let ph = (n % SPS) as usize;
        self.reg[ph] = (self.reg[ph] << 1) | u64::from(sum / SPS as f64 > thr);
        self.n += 1;
        let n = self.n;
        if n > 400 && n >= self.suppress_until {
            let top = ((self.reg[ph] >> 31) & 0x1FF) as u32;
            if top == SYNC || top == (!SYNC & 0x1FF) {
                if self.hits.is_empty() {
                    self.first_hit = n;
                }
                if self.hits.len() < 16 {
                    self.hits.push(Hit {
                        n,
                        word: self.reg[ph],
                        inv: top != SYNC,
                    });
                }
            }
        }
        if !self.hits.is_empty() && n >= self.first_hit + SPS / 2 {
            let h = self.hits[self.hits.len() / 2];
            self.hits.clear();
            self.suppress_until = n + 38 * SPS; // the next word is at least 40 bits away
            self.handle(h);
        }
    }

    fn table(&self) -> TableOut {
        TableOut {
            key: "repeaters".into(),
            title: "LTR repeaters".into(),
            columns: ["Repeater", "As go-to", "As home", "As free", "Last (s)"]
                .map(String::from)
                .to_vec(),
            rows: self
                .rep
                .iter()
                .map(|(ch, r)| {
                    vec![
                        ch.to_string(),
                        r.as_goto.to_string(),
                        r.as_home.to_string(),
                        r.as_free.to_string(),
                        format!("{:.1}", r.last),
                    ]
                })
                .collect(),
        }
    }
}

impl Receiver for LtrRx {
    fn mode(&self) -> rusty_air_sdr_core::ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        for &x in iq {
            let z = self.lp.run(clean(x));
            let d = f64::from(self.disc.push(z));
            let y0 = self.dlp[0].run(d);
            let y = self.dlp[1].run(y0);
            self.dcount += 1;
            if self.dcount == DECIM {
                self.dcount = 0;
                self.sample(y);
                if self.n.is_multiple_of(600)
                    && let Some(l) = self.disc.take_level_db()
                {
                    self.level_db = l;
                }
            }
        }
        out.decodes.append(&mut self.out);
        if self.table_dirty && self.time() - self.last_table >= 1.0 {
            self.last_table = self.time();
            self.table_dirty = false;
            out.tables.push(self.table());
        }
    }
    fn status(&self) -> RxStatus {
        let locked = self.time() - self.last_good < LOCK_SEC;
        let mut text = if locked {
            "locked".to_string()
        } else {
            "listening".to_string()
        };
        if let Some(a) = self.area {
            text += &format!(", area {a}");
        }
        text += &format!(
            ", {} words good, {} bad, {} repeaters, data swing {:.0} Hz",
            self.good,
            self.bad,
            self.rep.len(),
            self.env.range()
        );
        RxStatus {
            locked,
            level_db: self.level_db,
            snr_db: None,
            text,
            decodes: self.decodes,
        }
    }
    fn reset(&mut self) {
        *self = LtrRx::new();
    }
}
