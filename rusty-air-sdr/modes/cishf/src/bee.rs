// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! CIS-36-50 / CIS-50-50 (BEE, T600): 2-FSK, 36 / 50 Bd idle, 50 / 100 Bd traffic. Bit sync, the 44-bit start word (21 ones),
//! the 70-bit session key sent twice, 7-bit 3:4 characters (encrypted: shown as hex), end of message 0x77 sent three times.
//! Nothing is decrypted. The frame layout follows the notes in the Rivet decoder (Ian Wraith, GPL-3.0-or-later, CIS3650.java),
//! read as a description by the C++ (core/src/cishf/cishf_dsp.cpp); no code taken.

use crate::dsp::{Decoder, Sink, Status, kv};
use crate::fsk::FskFront;
use rusty_air_sdr_core::Complex32;
use std::collections::VecDeque;

/// End of message: 1110111, sent at least three times.
pub const BEE_EOM: u8 = 0x77;

/// The 7-bit 3:4 characters: three ones.
pub fn bee_valid(c: u8) -> bool {
    c < 128 && c.count_ones() == 3
}

const SEQ: usize = 184;
const WIN: usize = SEQ + 4;
/// Most characters kept for one message's decode.
const MSG_HEX_MAX: usize = 4000;

#[derive(Clone)]
struct BeeFramer {
    baud: f64,
    good: u64,
    bad: u64,
    messages: u64,
    /// 0 hunt, 1 message, 2 after the end of a message.
    state: i32,
    pol: u8,
    win: VecDeque<u8>,
    nb: u32,
    cur: u32,
    chars: u32,
    errs: u32,
    inv_run: u32,
    eom_run: u32,
    cand_score: i32,
    cand_lag: usize,
    cand_pol: u8,
    // the message being read, for its decode
    start_word: Option<u64>,
    key: String,
    hex: String,
}

impl BeeFramer {
    fn new(baud: f64) -> Self {
        BeeFramer {
            baud,
            good: 0,
            bad: 0,
            messages: 0,
            state: 0,
            pol: 0,
            win: VecDeque::with_capacity(WIN + 1),
            nb: 0,
            cur: 0,
            chars: 0,
            errs: 0,
            inv_run: 0,
            eom_run: 0,
            cand_score: -1,
            cand_lag: 0,
            cand_pol: 0,
            start_word: None,
            key: String::new(),
            hex: String::new(),
        }
    }

    fn bit(&mut self, b: u8, s: &mut Sink) {
        self.win.push_back(b & 1);
        if self.win.len() > WIN {
            self.win.pop_front();
        }
        if self.state == 0 {
            if self.win.len() == WIN {
                self.hunt(s);
            }
            return;
        }
        self.cur = (self.cur << 1) | ((b ^ self.pol) & 1) as u32;
        self.nb += 1;
        if self.nb < 7 {
            return;
        }
        let c = (self.cur & 0x7F) as u8;
        self.nb = 0;
        self.cur = 0;
        if self.state == 1 {
            self.in_message(c, s);
        } else {
            self.after_eom(c, s);
        }
    }

    /// The start sequence in the window that ends `lag` bits before the newest: None when it does not pass.
    fn score(&self, lag: usize, p: u8) -> Option<(i32, [u8; 10], u64)> {
        let o = (WIN - SEQ).checked_sub(lag)?;
        let w = &self.win;
        let mut ones = 0i32;
        for i in 0..44 {
            ones += (w[o + i] ^ p) as i32;
        }
        if !(20..=22).contains(&ones) {
            return None;
        }
        let mut diff = 0i32;
        for i in 0..70 {
            diff += i32::from(w[o + 44 + i] != w[o + 114 + i]);
        }
        if diff > 2 {
            return None;
        }
        let (mut valid, mut both) = (0, 0);
        let mut key = [0u8; 10];
        for k in 0..10 {
            let (mut x, mut y) = (0u8, 0u8);
            for j in 0..7 {
                x = (x << 1) | (w[o + 44 + 7 * k + j] ^ p);
                y = (y << 1) | (w[o + 114 + 7 * k + j] ^ p);
            }
            let (vx, vy) = (bee_valid(x), bee_valid(y));
            valid += i32::from(vx || vy);
            both += i32::from(vx) + i32::from(vy);
            key[k] = if vx { x } else { y };
        }
        if valid < 8 {
            return None;
        }
        let mut sw = 0u64;
        for i in 0..44 {
            sw = (sw << 1) | (w[o + i] ^ p) as u64;
        }
        Some((4 * both - 3 * diff - (ones - 21).abs(), key, sw))
    }

    /// A passing start is held for up to 3 more bits: a window one or two bits off can pass too (the key repeats).
    fn hunt(&mut self, s: &mut Sink) {
        if self.cand_score >= 0 {
            self.cand_lag += 1;
        }
        for p in 0..2u8 {
            if let Some((sc, _, _)) = self.score(0, p)
                && sc > self.cand_score
            {
                self.cand_score = sc;
                self.cand_lag = 0;
                self.cand_pol = p;
            }
        }
        if self.cand_score < 0 || self.cand_lag < 3 {
            return;
        }
        let (lag, p) = (self.cand_lag, self.cand_pol);
        self.cand_score = -1;
        self.cand_lag = 0;
        let Some((_, key, sw)) = self.score(lag, p) else {
            return;
        };
        self.pol = p;
        let k: Vec<String> = key
            .iter()
            .map(|&c| {
                if bee_valid(c) {
                    format!("{c:02X}")
                } else {
                    format!("[{c:02X}]")
                }
            })
            .collect();
        let k = k.join(" ");
        s.text(&format!("\n[start, key {k}] "));
        self.start_message();
        self.start_word = Some(sw);
        self.key = k;
        for i in WIN - lag..WIN {
            self.cur = (self.cur << 1) | ((self.win[i] ^ self.pol) & 1) as u32;
            self.nb += 1;
        }
    }

    fn start_message(&mut self) {
        self.state = 1;
        self.nb = 0;
        self.cur = 0;
        self.chars = 0;
        self.errs = 0;
        self.inv_run = 0;
        self.eom_run = 0;
        self.messages += 1;
        self.start_word = None;
        self.key.clear();
        self.hex.clear();
    }

    fn end_message(&mut self, why: &str, s: &mut Sink) {
        s.text("<EOM>\n");
        // a follow-on message (no start sequence) that did not end with an end of message is most often idle reversals
        // or noise read as 3:4 characters after the end of the last one (the C++ showed those as messages)
        if self.start_word.is_none() && why != "end of message" {
            let good = self.chars.saturating_sub(self.errs + 12);
            if good < 20 || self.errs * 10 > self.chars {
                return;
            }
        }
        let summary = format!(
            "BEE message at {:.0} Bd, {why}: {} characters, {} failed the 3:4 check",
            self.baud, self.chars, self.errs
        );
        let mut f = vec![
            kv("speed", format!("{:.0} Bd", self.baud)),
            kv("end", why),
            kv("characters", self.chars.to_string()),
            kv("failed 3:4", self.errs.to_string()),
            // the demodulator gives 1 for the higher tone; pol 1 inverts it (the C++ had these labels swapped)
            kv(
                "polarity",
                if self.pol == 1 {
                    "1 = lower tone"
                } else {
                    "1 = higher tone"
                },
            ),
        ];
        match self.start_word {
            Some(sw) => {
                f.push(kv("start word", format!("{sw:011X}")));
                f.push(kv("session key", self.key.clone()));
            }
            None => f.push(kv("start", "follow-on message (no start sequence)")),
        }
        f.push(kv("text (hex)", self.hex.trim_end().to_owned()));
        s.event_with(summary, f);
    }

    fn put_hex(&mut self, t: &str, s: &mut Sink) {
        s.text(t);
        if self.hex.len() < MSG_HEX_MAX {
            self.hex.push_str(t);
        }
    }

    fn in_message(&mut self, c: u8, s: &mut Sink) {
        if c == BEE_EOM {
            self.eom_run += 1;
            if self.eom_run >= 3 {
                self.end_message("end of message", s);
                self.state = 2;
                self.inv_run = 0;
            }
            return;
        }
        // a lone 0x77 followed by something else was a damaged character
        while self.eom_run > 0 {
            self.eom_run -= 1;
            self.chars += 1;
            self.errs += 1;
            self.bad += 1;
            self.put_hex("[77] ", s);
        }
        self.chars += 1;
        let t = if bee_valid(c) {
            self.good += 1;
            self.inv_run = 0;
            format!("{c:02X} ")
        } else {
            self.bad += 1;
            self.errs += 1;
            self.inv_run += 1;
            format!("[{c:02X}] ")
        };
        self.put_hex(&t, s);
        if self.inv_run >= 12 || self.chars > 20000 {
            self.end_message("signal lost", s);
            self.state = 0;
        }
    }

    fn after_eom(&mut self, c: u8, s: &mut Sink) {
        if c == BEE_EOM {
            self.inv_run = 0;
            return;
        }
        if bee_valid(c) {
            s.text("\n[next] ");
            self.start_message();
            self.in_message(c, s);
            return;
        }
        self.inv_run += 1;
        if self.inv_run >= 6 {
            self.state = 0;
        }
    }
}

pub struct BeeDecoder {
    front: FskFront,
    fr: Vec<BeeFramer>,
}

impl BeeDecoder {
    pub fn new() -> Self {
        let mut d = BeeDecoder {
            front: FskFront::new(&[36.0, 50.0, 75.0, 100.0, 150.0]),
            fr: Vec::new(),
        };
        d.build();
        d
    }
    fn build(&mut self) {
        self.fr = self
            .front
            .demods()
            .iter()
            .map(|d| BeeFramer::new(d.baud))
            .collect();
    }
}

impl Default for BeeDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl Decoder for BeeDecoder {
    fn reset(&mut self) {
        self.front.reset();
        self.build();
    }
    fn set_forced(&mut self, baud: f64, shift: f64) {
        self.front.set_forced(baud, shift);
        self.build();
    }
    fn push(&mut self, x: &[Complex32], s: &mut Sink) {
        if self.fr.len() != self.front.demods().len() {
            self.build();
        }
        let fr = &mut self.fr;
        self.front.push(x, |k, b| fr[k].bit(b, s));
    }
    fn status(&self) -> Status {
        let mut s = Status {
            snr_db: self.front.snr_db(),
            ..Default::default()
        };
        if !self.front.locked() {
            s.mode = "searching for a 2-FSK signal".into();
            return s;
        }
        s.state = 1;
        let active = self.fr.iter().rposition(|f| f.state != 0);
        let show = active.unwrap_or_else(|| self.front.best_demod());
        let baud = self.front.demods().get(show).map(|d| d.baud).unwrap_or(0.0);
        let mut msgs = 0;
        for f in &self.fr {
            s.good += f.good;
            s.bad += f.bad;
            msgs += f.messages;
        }
        let shift = self.front.shift();
        if active.is_some() {
            s.state = 2;
            s.mode = format!("{baud:.0} Bd, {shift:.0} Hz shift: reading a message");
        } else {
            s.mode = format!("{baud:.0} Bd, {shift:.0} Hz shift: waiting for a start of message");
        }
        s.params = vec![
            kv("speed", format!("{baud:.0} Bd")),
            kv("shift", format!("{shift:.0} Hz")),
            kv("centre", format!("{:.0} Hz", self.front.centre())),
            kv(
                "variant",
                if baud >= 99.0 {
                    "CIS-50-50 (100 Bd traffic)"
                } else {
                    "CIS-36-50 / CIS-50-50"
                },
            ),
            kv("messages", msgs.to_string()),
            kv(
                "polarity",
                match active {
                    Some(a) if self.fr[a].pol == 1 => "1 = lower tone",
                    Some(_) => "1 = higher tone",
                    None => "-",
                },
            ),
            kv("SNR", format!("{:.1} dB", self.front.snr_db())),
        ];
        s
    }
}
