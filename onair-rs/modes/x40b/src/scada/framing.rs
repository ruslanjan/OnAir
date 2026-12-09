// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! One demodulator chain: UART and HDLC framing.

use super::*;

impl Chain {
    pub(super) fn uart_bit(&mut self, i: usize, b: i32, t: f64) {
        let (locked, ls) = (self.locked, self.locked_syms);
        let u = &mut self.uart[i];
        match u.state {
            0 => {
                if b != 0 {
                    u.state = 1;
                    u.idle = 1;
                }
            }
            1 => {
                if b != 0 {
                    u.idle += 1;
                    if u.idle == GAP_BITS && !u.buf.is_empty() {
                        self.flush_uart(i);
                    }
                } else {
                    u.state = 2;
                    u.nbit = 0;
                    u.data = 0;
                    u.ones = 0;
                    u.gap = u.idle;
                }
            }
            _ => {
                u.nbit += 1;
                if u.nbit <= 8 {
                    u.data |= (b as u16) << (u.nbit - 1);
                    u.ones += b;
                    return;
                }
                if u.parity != 0 && u.nbit == 9 {
                    u.ones += b;
                    return;
                }
                let err = b == 0
                    || (u.parity == 1 && u.ones & 1 != 0)
                    || (u.parity == 2 && u.ones & 1 == 0);
                u.buf.push(ByteRec {
                    b: u.data as u8,
                    err,
                    locked,
                    t,
                    gap: u.gap,
                    locked_syms: ls,
                });
                if b != 0 {
                    u.state = 1;
                    u.idle = 0;
                } else {
                    u.state = 0;
                }
                let full = u.buf.len() >= MAX_BURST;
                if full {
                    self.flush_uart(i);
                }
            }
        }
    }

    pub(super) fn flush_uart(&mut self, i: usize) {
        let buf = std::mem::take(&mut self.uart[i].buf);
        let (parity, inv) = (self.uart[i].parity, self.uart[i].inv);
        if buf.is_empty() {
            return;
        }
        if buf[0].locked_syms == self.locked_syms && !self.locked {
            // the chain was never locked since these bytes began
            return;
        }
        let by: Vec<u8> = buf.iter().map(|r| r.b).collect();
        let mut used = 0;
        let mut found = find_frames(&by);
        if found.is_empty() {
            // no valid frame: look for a damaged one in each stretch between idle gaps of 1.5 characters or more
            let mut s0 = 0;
            for k in 1..=by.len() {
                if k < by.len() && buf[k].gap < 14 {
                    continue;
                }
                for mut f in find_frames(&by[s0..k]) {
                    if !f.crc_ok && f.proto == Proto::Modbus {
                        f.start += s0;
                        found.push(f);
                    }
                }
                s0 = k;
            }
        }
        for f in &found {
            let r = &buf[f.start..f.start + f.len];
            let errs = r.iter().filter(|x| x.err).count();
            let lk = r.iter().filter(|x| x.locked).count();
            used = f.start + f.len;
            if f.crc_ok && errs > 0 {
                // a valid CRC read through framing or parity errors: another framer has these bytes right
                continue;
            }
            if lk == 0 && buf[f.start].locked_syms == self.locked_syms {
                continue;
            }
            if !f.crc_ok && lk < f.len {
                // damaged frames only from a fully locked stretch
                continue;
            }
            let par = match parity {
                1 => "8E1",
                2 => "8O1",
                _ => "8N1",
            };
            let framing = format!("{par}{}", if inv { ", inverted" } else { "" });
            let t = r[r.len() - 1].t;
            self.accept(&framing, if parity != 0 { 2 } else { 1 }, f, &by, t);
        }
        if buf.len() >= MAX_BURST && used < buf.len() {
            // a frame may straddle the cut
            let keep = 300.min(buf.len() - used);
            self.uart[i].buf = buf[buf.len() - keep..].to_vec();
        }
    }

    pub(super) fn hdlc_bit(&mut self, i: usize, raw: i32, t: f64) {
        let hd = &mut self.hdlc[i];
        let mut d = raw;
        if hd.nrzi {
            d = (raw == hd.prev) as i32;
            hd.prev = raw;
        }
        hd.sr = (hd.sr >> 1) | ((d as u8) << 7);
        if hd.sr == 0x7E {
            let complete = hd.inside && hd.nb == 7 && hd.fr.len() >= 6;
            let fr = std::mem::take(&mut hd.fr);
            hd.inside = true;
            hd.nb = 0;
            hd.cur = 0;
            hd.ones = 0;
            if complete {
                let (nrzi, inv) = (hd.nrzi, hd.inv);
                self.hdlc_frame(nrzi, inv, &fr, t);
            }
            return;
        }
        if !hd.inside {
            return;
        }
        if d != 0 {
            hd.ones += 1;
            if hd.ones >= 7 {
                hd.inside = false;
                return;
            }
        } else {
            if hd.ones == 5 {
                hd.ones = 0;
                return;
            }
            hd.ones = 0;
        }
        hd.cur |= (d as u8) << hd.nb;
        hd.nb += 1;
        if hd.nb == 8 {
            hd.fr.push(hd.cur);
            hd.cur = 0;
            hd.nb = 0;
            if hd.fr.len() > 600 {
                hd.inside = false;
            }
        }
    }

    pub(super) fn hdlc_frame(&mut self, nrzi: bool, inv: bool, fr: &[u8], t: f64) {
        let n = fr.len();
        if crc_hdlc(&fr[..n - 2]) != (fr[n - 2] as u16 | (fr[n - 1] as u16) << 8) || !self.locked {
            return;
        }
        let lab = format!(
            "{}{}",
            if nrzi { "HDLC NRZI" } else { "HDLC" },
            if inv { ", inverted" } else { "" }
        );
        let fs = find_frames(&fr[..n - 2]);
        if fs.is_empty() {
            let f = Frame {
                time_sec: t,
                link: format!("{}, {lab}", self.name()),
                proto: Some(Proto::Unknown),
                bytes: fr[..n - 2].to_vec(),
                note: "HDLC frame with a valid FCS whose content is neither Modbus RTU nor DNP3"
                    .into(),
                ..Default::default()
            };
            self.out.push(Out {
                f,
                rank: 3,
                valid: true,
            });
            return;
        }
        for f in &fs {
            self.accept(&lab, 3, f, fr, t);
        }
    }

    pub(super) fn accept(&mut self, framing: &str, rank: i32, fd: &Found, p: &[u8], t: f64) {
        let f = Frame {
            time_sec: t,
            proto: Some(fd.proto),
            crc_ok: fd.crc_ok,
            bad_block: fd.bad_block,
            bytes: p[fd.start..fd.start + fd.len].to_vec(),
            link: format!("{}, {framing}", self.name()),
            note: String::new(),
        };
        if self.out.len() < 256 {
            self.out.push(Out {
                f,
                rank,
                valid: true,
            });
        }
    }

    pub(super) fn phy_line(&self, af: &AfMeter) -> String {
        let mut s = self.name();
        let both = self.have_hi && self.have_lo;
        if self.kind == 0 {
            if both {
                s += &format!(
                    ", tones {:.0} / {:.0} Hz",
                    AFSK_CENTRE + self.steady_lo,
                    AFSK_CENTRE + self.steady_hi
                );
            }
            s += &format!(
                ", FM deviation about {:.1} kHz, carrier offset {:+.0} Hz",
                (2.0 * af.pow.max(0.0)).sqrt() / 1000.0,
                af.dc
            );
        } else {
            let dev = if both {
                0.5 * (self.steady_hi - self.steady_lo)
            } else {
                self.good_h
            };
            let cen = if both {
                0.5 * (self.steady_hi + self.steady_lo)
            } else {
                self.good_c
            };
            s += &format!(
                ", deviation {}{:.1} kHz, carrier offset {:+.0} Hz",
                if self.kind == 2 { "(outer) " } else { "" },
                dev / 1000.0,
                cen
            );
        }
        s + &format!(", eye error {:.2}", self.good_evm)
    }
}
