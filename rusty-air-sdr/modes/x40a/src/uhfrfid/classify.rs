// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Frame classification: the reader commands.

use super::*;

impl UhfDec {
    pub(super) fn classify(&mut self, b: &[u8], has_trcal: bool, out: &mut Sink) {
        const BK: [&str; 4] = ["Reserved", "EPC", "TID", "User"];
        let n = b.len();
        if n < 4 {
            return self.fail(out);
        }
        let c2 = get(b, 0, 2);
        if n == 4 && c2 == 0 {
            let s = get(b, 2, 2);
            return self.emit(
                1,
                format!("session {s}"),
                format!("QueryRep, session S{s}"),
                out,
            );
        }
        if n == 18 && c2 == 1 {
            let rn = get(b, 2, 16);
            return self.emit(
                3,
                format!("{rn:04X}"),
                format!("ACK of the tag random number RN16 {rn:04X}"),
                out,
            );
        }
        if n == 22 && get(b, 0, 4) == 8 && has_trcal {
            if !crc5_ok(b) {
                return self.fail(out);
            }
            let (dr, m, trext, sel, sess, tgt, q) = (
                b[4],
                get(b, 5, 2),
                b[7],
                get(b, 8, 2),
                get(b, 10, 2),
                b[12],
                get(b, 13, 4),
            );
            const MN: [&str; 4] = ["FM0", "Miller 2", "Miller 4", "Miller 8"];
            const SN: [&str; 4] = ["all", "all", "~SL", "SL"];
            return self.emit(
                0,
                format!("Q={q} S{sess}"),
                format!(
                    "Query: {} slots (Q={q}), session S{sess}, target {}, select {}, tag coding {}{}, DR {}",
                    1u32 << q,
                    if tgt != 0 { 'B' } else { 'A' },
                    SN[sel as usize],
                    MN[m as usize],
                    if trext != 0 { " with pilot tone" } else { "" },
                    if dr != 0 { "64/3" } else { "8" }
                ),
                out,
            );
        }
        if n == 9 && get(b, 0, 4) == 9 {
            let u = get(b, 6, 3);
            let s = get(b, 4, 2);
            let q = match u {
                6 => "+1",
                3 => "-1",
                0 => "unchanged",
                _ => "reserved",
            };
            return self.emit(
                2,
                format!("S{s}"),
                format!("QueryAdjust, session S{s}, Q {q}"),
                out,
            );
        }
        if n == 8 && get(b, 0, 8) == 0xC0 {
            return self.emit(
                4,
                String::new(),
                "NAK: the tag goes back to arbitrate".into(),
                out,
            );
        }
        if n >= 8 {
            let cmd = get(b, 0, 8);
            if cmd == 0xC1 && n == 40 && crc16_ok(b) {
                let rn = get(b, 8, 16);
                return self.emit(
                    6,
                    format!("{rn:04X}"),
                    format!("Req_RN for handle or RN16 {rn:04X}"),
                    out,
                );
            }
            if cmd == 0xC2 && n >= 58 && crc16_ok(b) {
                let (ptr, o) = ebv(b, 10);
                if o + 40 == n {
                    let bank = BK[get(b, 8, 2) as usize];
                    return self.emit(
                        7,
                        format!("{bank} word {ptr}"),
                        format!(
                            "Read {} words from {bank} memory at word {ptr}, handle {:04X}",
                            get(b, o, 8),
                            get(b, o + 8, 16)
                        ),
                        out,
                    );
                }
            }
            if cmd == 0xC3 && n == 8 + 2 + 8 + 16 + 16 + 16 && crc16_ok(b) {
                let bank = BK[get(b, 8, 2) as usize];
                return self.emit(
                    8,
                    bank.into(),
                    format!("Write of one word to {bank} memory"),
                    out,
                );
            }
            if cmd == 0xC4 && n == 8 + 16 + 3 + 16 + 16 && crc16_ok(b) {
                return self.emit(9, String::new(), "Kill (password phase)".into(), out);
            }
            if cmd == 0xC5 && n == 8 + 20 + 16 + 16 && crc16_ok(b) {
                let v = get(b, 8, 20);
                return self.emit(
                    10,
                    format!("{v:05X}"),
                    format!("Lock, mask and action {v:05X}"),
                    out,
                );
            }
            if cmd == 0xC6 && n == 8 + 16 + 16 + 16 && crc16_ok(b) {
                return self.emit(11, String::new(), "Access (password phase)".into(), out);
            }
        }
        if n >= 4 + 3 + 3 + 2 + 8 + 8 + 1 + 16 && get(b, 0, 4) == 10 && crc16_ok(b) {
            let (tgt, act, bank) = (get(b, 4, 3), get(b, 7, 3), get(b, 10, 2));
            let (ptr, o) = ebv(b, 12);
            if o + 8 <= n {
                let len = get(b, o, 8) as usize;
                if o + 8 + len + 1 + 16 == n {
                    const BS: [&str; 4] = ["RFU", "EPC", "TID", "User"];
                    const TG: [&str; 8] = ["S0", "S1", "S2", "S3", "SL", "RFU", "RFU", "RFU"];
                    let m: String = b[o + 8..o + 8 + len.min(96)]
                        .iter()
                        .map(|&x| if x != 0 { '1' } else { '0' })
                        .collect();
                    let bk = BS[bank as usize];
                    return self.emit(
                        5,
                        format!("{bk} bit {ptr}, {len} bits"),
                        format!(
                            "Select {}, action {act}, {bk} memory from bit {ptr}, mask {m}{}",
                            TG[tgt as usize],
                            if b[o + 8 + len] != 0 {
                                ", truncate"
                            } else {
                                ""
                            }
                        ),
                        out,
                    );
                }
            }
        }
        self.fail(out)
    }
}
