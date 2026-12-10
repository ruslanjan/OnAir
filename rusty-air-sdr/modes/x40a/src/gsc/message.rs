// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The decoder: blocks, addresses, activation and message text.

use super::*;

impl GscDec {
    pub(super) fn locked_block(&mut self, out: &mut Sink) {
        let st = self.block_end - (BLOCK_BITS as i64 - 1);
        self.block_end += BLOCK_BITS as i64;
        let ct = self.comma_transitions(st);
        if ct >= 10 && self.sc_match(st, self.pol, 8) == Some(self.pol) {
            self.misses = 0;
            self.block_quality(st, out);
            self.on_start(out);
            return;
        }
        if self.pend.on
            && let Some(info) = self.data_block(st, self.pol)
        {
            self.misses = 0;
            self.block_quality(st, out);
            self.on_data(info, out);
            return;
        }
        if ct >= 20 {
            let a = self.address(st, self.pol, 3, 3, true);
            if a.ok {
                self.misses = 0;
                self.block_quality(st, out);
                self.on_address(a, out);
                return;
            }
        }
        if ct >= 16
            && let Some(word) = self.activation(st, self.pol, 6)
            && ((self.pend.on && self.pend.blocks.is_empty())
                || (self.voice_open && word == self.voice_word))
        {
            self.misses = 0;
            self.block_quality(st, out);
            self.on_activation(word, out);
            return;
        }
        self.finish(out);
        out.bad();
        self.misses += 1;
        if self.misses >= 2 {
            self.locked = false;
            self.misses = 0;
            self.n_lost += 1;
        }
    }

    pub(super) fn on_start(&mut self, out: &mut Sink) {
        self.finish(out);
        if self.pre_idx >= 0 && self.now() - self.pre_t < PREAMBLE_MEMORY {
            self.group = self.pre_idx;
            self.batch = self.pre_raw_inv != (self.pol < 0);
        } else {
            self.group = -1;
            self.batch = false;
        }
        self.pre_idx = -1;
    }
    pub(super) fn code_text(&self, a: &Addr) -> String {
        match code_of_words(a.w1, a.w2) {
            None => format!("W1 {:02} W2 {}", a.w1, a.w2),
            Some((g, ad)) => {
                if self.group >= 0 {
                    format!(
                        "{}{:05}",
                        (self.group - (g % 10) as i32 + 10) % 10,
                        g * 1000 + ad
                    )
                } else {
                    format!("N{:05}", g * 1000 + ad)
                }
            }
        }
    }
    pub(super) fn on_address(&mut self, a: Addr, out: &mut Sink) {
        self.finish(out);
        let mut where_ = if self.group >= 0 {
            format!(
                "preamble {}, {}",
                self.group,
                if self.batch { "batch" } else { "single call" }
            )
        } else {
            "no preamble seen".to_string()
        };
        if let Some((g, ad)) = code_of_words(a.w1, a.w2)
            && illegal_address(g, ad)
        {
            where_ += ", a code the plan forbids";
        }
        self.pend = Pending {
            on: true,
            id: self.code_text(&a),
            desc: format!(
                "address {} (W1{} W2{}), {}, {} bit(s) corrected",
                a.function,
                if a.function >= 3 { " inverted," } else { "," },
                if a.function == 2 || a.function == 4 {
                    " inverted"
                } else {
                    ""
                },
                where_,
                a.flips
            ),
            ..Pending::default()
        };
    }
    pub(super) fn on_data(&mut self, info: [u32; 8], out: &mut Sink) {
        if !self.pend.on {
            out.bad();
            return;
        }
        self.pend.blocks.push(info);
        let more = unpack_block(&info, 4).is_some_and(|(_, m)| m);
        self.pend.more = more;
        if !more || self.pend.blocks.len() >= 20 {
            self.finish(out);
        }
    }
    pub(super) fn on_activation(&mut self, word: u32, out: &mut Sink) {
        if self.pend.on && self.pend.blocks.is_empty() {
            let p = std::mem::take(&mut self.pend);
            self.emit(
                "Voice page",
                p.id,
                format!(
                    "tone and voice: alert, then analog voice on the channel (not decoded); activation word {word}; {}",
                    p.desc
                ),
                out,
            );
            self.voice += 1;
            self.voice_open = true;
            self.voice_t = self.now();
            self.voice_word = word;
            return;
        }
        self.finish(out);
        if self.voice_open && word == self.voice_word {
            let d = self.now() - self.voice_t;
            self.emit(
                "Voice end",
                String::new(),
                format!("activation word {word} again: the voice message ended after {d:.1} s"),
                out,
            );
            self.voice_open = false;
            self.locked = false;
        }
    }
    pub(super) fn numeric_text(bl: &[[u32; 8]]) -> (String, u32, u32) {
        let (mut s, mut good, mut total) = (String::new(), 0, 0);
        for blk in bl {
            let Some((sym, _)) = unpack_block(blk, 4) else {
                continue;
            };
            for v in sym {
                total += 1;
                match numeric_char(v) {
                    None => good += 1,
                    Some(c) => {
                        if c.is_ascii_digit() || c == ' ' || c == '-' {
                            good += 1;
                        }
                        s.push(c);
                    }
                }
            }
        }
        (s.trim_end_matches(' ').to_string(), good, total)
    }
    pub(super) fn alpha_text(bl: &[[u32; 8]]) -> (String, u32, u32) {
        let (mut s, mut good, mut total, mut ended) = (String::new(), 0, 0, false);
        for blk in bl {
            let Some((sym, _)) = unpack_block(blk, 6) else {
                continue;
            };
            for v in sym {
                total += 1;
                match alpha_char(v) {
                    Some(None) => {
                        good += 1;
                        ended = true;
                    }
                    None => {}
                    Some(Some(c)) => {
                        if ended {
                            s.push(' ');
                            ended = false;
                        }
                        if c.is_ascii_uppercase() || c.is_ascii_digit() || " .,?!\n-:/".contains(c)
                        {
                            good += 1;
                        }
                        s.push(if c == '\n' { '|' } else { c });
                    }
                }
            }
        }
        (s.trim_end_matches(' ').to_string(), good, total)
    }
    pub(super) fn finish(&mut self, out: &mut Sink) {
        if !self.pend.on {
            return;
        }
        let p = std::mem::take(&mut self.pend);
        if p.blocks.is_empty() {
            self.emit("Tone page", p.id, format!("tone only; {}", p.desc), out);
            self.tone += 1;
            return;
        }
        let (num, gn, tn) = Self::numeric_text(&p.blocks);
        let (al, ga, ta) = Self::alpha_text(&p.blocks);
        let qn = if tn > 0 { gn as f64 / tn as f64 } else { 0.0 };
        let qa = if ta > 0 { ga as f64 / ta as f64 } else { 0.0 };
        let is_num = qn >= qa;
        let tail = format!(
            "; {} block(s){}; {}",
            p.blocks.len(),
            if p.more {
                ", the last says more follow (cut short)"
            } else {
                ""
            },
            p.desc
        );
        let other = if (qn - qa).abs() < 0.15 {
            format!(
                " [read as {}: {}]",
                if is_num { "alphanumeric" } else { "numeric" },
                if is_num { &al } else { &num }
            )
        } else {
            String::new()
        };
        if is_num {
            self.emit("Numeric page", p.id, num + &other + &tail, out);
            self.numeric += 1;
        } else {
            self.emit("Alpha page", p.id, al + &other + &tail, out);
            self.alpha += 1;
        }
    }
    pub(super) fn emit(&mut self, kind: &str, id: String, text: String, out: &mut Sink) {
        if kind != "Voice end" {
            self.pages += 1;
        }
        self.last_kind = kind.into();
        self.last_what = id.clone();
        out.row(kind, id, text, self.snr);
    }
}
