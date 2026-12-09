// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Ported from Rivet (FSK2001000.java, F06a.java, CRC.java):
//   Rivet Copyright (C) 2011 Ian Wraith, GNU General Public License v3 or later, <https://github.com/priyom/Rivet>
//   This program comes with ABSOLUTELY NO WARRANTY.

//! One block: the CRC check, the figure groups, ASCII and file traffic.

use super::*;

impl F06 {
    pub(super) fn block(&mut self, inv: bool, sync_err: u32, c: &Ctx, out: &mut Sink) {
        let mut f = [0u8; 36];
        for i in 0..BLOCK_BITS {
            if self.bit(i) ^ inv as u8 != 0 {
                f[i >> 3] |= 0x80 >> (i & 7);
            }
        }
        let mut b = unpack(&f);
        let mut fixed_one = false;
        if !b.divider && b.crc != b.calc {
            // one wrong bit among the 144 of bytes 6 - 23 (data and CRC): try them, weakest first
            let mut order: Vec<usize> = (48..192).collect();
            order.sort_by(|&a, &z| self.soft_at(a).total_cmp(&self.soft_at(z)));
            for i in order {
                f[i >> 3] ^= 0x80 >> (i & 7);
                let t = unpack(&f);
                if t.crc == t.calc && !t.divider {
                    b = t;
                    fixed_one = true;
                    break;
                }
                f[i >> 3] ^= 0x80 >> (i & 7);
            }
        }
        let ok = b.divider || b.crc == b.calc;
        if !ok && sync_err > 1 {
            // a loose sync match is kept only when the CRC confirms it
            return;
        }
        self.hold = BLOCK_BITS - 40;
        // the 11-bit block number is outside the CRC: a block a whole number of blocks after the last good one takes its
        // number from that one (only from a confirmed reference: two good blocks whose numbers agreed with their distance)
        let mut renumbered = false;
        if ok && !b.divider {
            let dist = self.nbits - self.last_bits;
            let pred_ok = self.last_idx >= 0
                && dist > 0
                && dist % BLOCK_BITS as i64 == 0
                && dist / BLOCK_BITS as i64 <= 64;
            let pred = if pred_ok {
                self.last_idx + (dist / BLOCK_BITS as i64) as i32
            } else {
                -1
            };
            if pred_ok && b.index == pred {
                self.confirmed = true;
            } else if pred_ok && self.confirmed {
                b.index = pred;
                renumbered = true;
            } else {
                self.confirmed = false;
            }
            self.last_idx = b.index;
            self.last_bits = self.nbits;
            // the same block again (a sender repeats blocks): shown once
            if self.recent.contains(&b.index) {
                return;
            }
            self.recent.push(b.index);
            if self.recent.len() > 8 {
                self.recent.remove(0);
            }
        }
        self.inverted = inv;
        let s = c.snr_db();
        if b.divider {
            out.row("Divider", "", "divider block", s);
            return;
        }
        self.blocks += 1;
        if ok {
            self.good += 1;
            if fixed_one {
                self.fixed += 1;
            }
            out.good(s, c.df);
        } else {
            self.bad += 1;
            out.bad();
        }
        let crc_txt = if !ok {
            "CRC error"
        } else if fixed_one {
            "CRC OK (one bit corrected)"
        } else if renumbered {
            "CRC OK (block number from the one before)"
        } else {
            "CRC OK"
        };
        let d = b.data;
        let id = format!("#{}", b.index);
        if b.index % 16 == 0 {
            let frame_count = ((d[0] as i32) << 3) | (d[1] as i32 >> 5);
            let message_count = d[1] as i32 & 0x1f;
            let hv = ok && message_count <= 7; // there cannot be more than 7 messages
            let mut msg = format!(
                "{frame_count} blocks, {message_count} message(s) | {}",
                if hv { crc_txt } else { "CRC error" }
            );
            if hv {
                self.pos8 = [0; 8];
                let mut list = Vec::new();
                for i in 0..7 {
                    self.pos8[i] = ((d[2 + 2 * i] as i32) << 3) | (d[3 + 2 * i] as i32 >> 5);
                    if self.pos8[i] == 0 {
                        break;
                    }
                    list.push(format!("Message {} at block #{}", i + 1, self.pos8[i]));
                }
                if !list.is_empty() {
                    msg += " | ";
                    msg += &list.join(", ");
                }
            }
            out.row("Header", id, msg, s);
            return;
        }
        // which traffic this is (Rivet: block 1 tells; an F06 block with impossible figures means F06a)
        if b.index == 1 && d[0] == 0x34 && d[1] == 0x36 {
            self.tx = 1;
        } else if b.index == 1 && d[0] == 0x1b {
            self.tx = 0;
        } else if self.tx == 0
            && ((b.index == 1 && d[0] == 0 && d[1] == 0)
                || (b.index > 1 && ok && !figures_valid(&d)))
        {
            self.tx = 2;
            self.ascii = true;
        }
        match self.tx {
            0 => {
                let g = figures(&d);
                let mut t: String = g[..12].iter().map(|v| format!("{v:03}")).collect();
                t += &format!("{}{} | {crc_txt}", g[12], g[13]);
                out.row("Block", id, t, s);
            }
            1 => {
                let t: String = d
                    .iter()
                    .map(|&v| {
                        if (32..127).contains(&v) {
                            v as char
                        } else {
                            '.'
                        }
                    })
                    .collect();
                out.row("Block", id, format!("{t} | {crc_txt}"), s);
            }
            _ => {
                if self.is_header(b.index) {
                    let mut name = String::new();
                    for &v in &d[4..16] {
                        if v == 0 {
                            continue;
                        }
                        if !(32..127).contains(&v) {
                            name += &format!("[0x{v:02x}]");
                        } else {
                            name.push(v as char);
                        }
                    }
                    let size = u32::from_be_bytes([d[0], d[1], d[2], d[3]]);
                    out.row(
                        "File",
                        id,
                        format!("file named {name}, size {size} bytes | {crc_txt}"),
                        s,
                    );
                    return;
                }
                let mut from = 0;
                if self.is_header(b.index - 1) {
                    out.row(
                        "File",
                        id.clone(),
                        format!(
                            "CRC of the file contents 0x{:02x}{:02x}{:02x}{:02x} | {crc_txt}",
                            d[0], d[1], d[2], d[3]
                        ),
                        s,
                    );
                    from = 4;
                }
                let mut t = String::new();
                let mut non_print = 0;
                for &v in &d[from..] {
                    if !self.ascii {
                        t += &format!("{v:02x}");
                        continue;
                    }
                    if v == 0 && ok {
                        t += "<EOF>";
                        break;
                    }
                    if v == 13 && ok {
                        t += "<CR>";
                    } else if v == 10 && ok {
                        t += "<LF>";
                    } else if !(32..127).contains(&v) {
                        t += &format!("[0x{v:02x}]");
                        non_print += 1;
                    } else {
                        t.push(v as char);
                    }
                }
                if self.ascii && non_print > 10 && ok {
                    // Rivet: not an ASCII file, show the rest as hex
                    self.ascii = false;
                }
                out.row("Block", id, format!("{t} | {crc_txt}"), s);
            }
        }
    }
}
