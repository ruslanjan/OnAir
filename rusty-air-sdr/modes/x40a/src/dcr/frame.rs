// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! One channel: frame decoding, calls and messages.

use super::*;

impl DcrChan {
    pub(super) fn decode_frame(&mut self, out: &mut Sink) -> bool {
        let mut v = [0f32; FRAME_SYM];
        let mut lv = [0i32; FRAME_SYM];
        {
            let c = &self.chain;
            for k in 0..FSW_SYM {
                v[k] = c.at(c.fs - (FSW_SYM - 1 - k) as i64 * SPS);
                lv[k] = FSW[k];
            }
            for k in 0..PAYLOAD_SYM {
                v[FSW_SYM + k] = c.at(c.fs + (k + 1) as i64 * SPS);
            }
            for k in FSW_SYM..FRAME_SYM {
                lv[k] = nearest_level((v[k] as f64 - c.d) / c.g);
            }
        }
        let (g, d) = ls_fit(&v, &lv);
        let c = &mut self.chain;
        if g * c.g > 0.0 && g.abs() > 0.5 * c.g.abs() && g.abs() < 2.0 * c.g.abs() {
            c.g = g;
            c.d = d;
        }
        let mut mse = 0.0;
        let mut s = [0f32; PAYLOAD_SYM];
        let mut pn = [0u8; PAYLOAD_SYM];
        nxdn::pn9(&mut pn);
        for k in 0..PAYLOAD_SYM {
            let x = (v[FSW_SYM + k] as f64 - c.d) / c.g;
            let e = x - nearest_level(x) as f64;
            mse += e * e;
            s[k] = (if pn[k] != 0 { -x } else { x }) as f32;
        }
        mse /= PAYLOAD_SYM as f64;
        let snr = 10.0 * (5.0 / mse.max(1e-4)).log10();
        self.st.frames += 1;

        // RICH: F, two reserved bits, M (3), D, even parity; a 0 is +3 / +1, a 1 is -1 / -3
        let mut lb = (0..8).fold(0u8, |b, k| b << 1 | (s[k] < 0.0) as u8);
        let parity_ok = |b: u8| b.count_ones().is_multiple_of(2);
        let mut rich_ok = parity_ok(lb);
        if !rich_ok {
            let mut wk = 0;
            for k in 1..8 {
                if s[k].abs() < s[wk].abs() {
                    wk = k;
                }
            }
            if s[wk].abs() < 1.0 {
                lb ^= 0x80 >> wk;
                rich_ok = parity_ok(lb);
            }
        }
        if rich_ok {
            self.rich = lb;
            self.have_rich = true;
        } else {
            self.st.rich_bad += 1;
            if !self.have_rich {
                return false;
            }
        }
        let f = (self.rich >> 7) & 1;
        let m = (self.rich >> 2) & 7;

        let mut sb = [0f32; 348];
        for k in 0..174 {
            let x = s[8 + k];
            sb[2 * k] = (-x).clamp(-3.0, 3.0);
            sb[2 * k + 1] = (x.abs() - 2.0).clamp(-1.0, 1.0) * 2.0;
        }
        let (mut any, mut sacch_ok) = (false, false);
        let mut info = [0u8; 26];
        if let Some(e) = nxdn::decode(Ch::Sacch, &sb[..60], &mut info) {
            self.st.sacch_ok += 1;
            any = true;
            sacch_ok = true;
            self.add_ber(e, 60);
            self.sacch_unit(&info, out);
        } else {
            self.st.sacch_bad += 1;
        }
        if f == 0 {
            let mut pich = [0u8; 80];
            if let Some(e) = nxdn::decode(Ch::Facch1, &sb[60..204], &mut pich) {
                self.st.pich_ok += 1;
                any = true;
                self.add_ber(e, 144);
                self.call_sign(&pich, out);
            }
            self.st.bursts += 1;
        } else if m != 5 && m != 6 && m != 7 {
            for h in 0..2 {
                let hb = &sb[60 + 144 * h..204 + 144 * h];
                let audio = m == 3 || (m == 1 && h == 1) || (m == 2 && h == 0);
                let coded = m == 4 || (m == 1 && h == 0) || (m == 2 && h == 1);
                if audio {
                    if sacch_ok {
                        self.st.voice_frames += 2;
                        if self.call.active {
                            self.call.voice += 2;
                        }
                    }
                } else if coded {
                    let mut di = [0u8; 80];
                    if let Some(e) = nxdn::decode(Ch::Facch1, hb, &mut di) {
                        self.st.data_ok += 1;
                        any = true;
                        self.add_ber(e, 144);
                        self.data_block(&di, h, out);
                    } else {
                        self.st.data_bad += 1;
                    }
                }
            }
        }
        let (cd, cg) = (self.chain.d, self.chain.g);
        if any {
            self.last_good = self.now();
            self.st.snr_db = if self.st.snr_db == 0.0 {
                snr
            } else {
                0.8 * self.st.snr_db + 0.2 * snr
            };
            self.st.cfo_hz = cd + self.afc_hz;
            self.st.dev_hz = 3.0 * cg.abs();
            self.st.inverted = cg < 0.0;
            out.good(self.st.snr_db as f32, cd + self.afc_hz);
        } else {
            out.bad();
        }
        if self.call.active && self.last_good > self.call.last {
            self.call.last = self.last_good;
        }
        if any && cd.abs() > 250.0 {
            self.afc(0.6 * cd);
        }
        any
    }

    pub(super) fn add_ber(&mut self, e: u32, n: u32) {
        self.err_bits += e as f64;
        self.all_bits += n as f64;
        self.st.ber_pct = if self.all_bits > 0.0 {
            100.0 * self.err_bits / self.all_bits
        } else {
            0.0
        };
        if self.call.active {
            self.call.err_bits += e as f64;
            self.call.all_bits += n as f64;
        }
    }

    pub(super) fn sacch_unit(&mut self, info: &[u8; 26], out: &mut Sink) {
        let lead = info[0];
        let wr = (info[1] << 1 | info[2]) as u32;
        let ty = info[3..8].iter().fold(0u32, |t, &b| t << 1 | b as u32);
        let pl = &info[8..26];
        if lead != 0 {
            self.asm_type = ty;
            self.asm_got = 1;
            self.asm_rem = wr;
            self.asm_bits = [0; 72];
            self.asm_bits[..18].copy_from_slice(pl);
            self.asm_on = true;
        } else if self.asm_on
            && ty == self.asm_type
            && self.asm_rem > 0
            && wr == self.asm_rem - 1
            && self.asm_got < 4
        {
            self.asm_bits[18 * self.asm_got..18 * self.asm_got + 18].copy_from_slice(pl);
            self.asm_got += 1;
            self.asm_rem = wr;
        } else {
            self.asm_on = false;
            return;
        }
        if self.asm_rem != 0 {
            return;
        }
        self.asm_on = false;
        let b = self.asm_bits;
        let comm = (b[0] << 1 | b[1]) as u32;
        let uc = b[2..11].iter().fold(0u32, |v, &x| v << 1 | x as u32);
        let mfr = b[11..18].iter().fold(0u32, |v, &x| v << 1 | x as u32);
        let n_extra = 18 * (self.asm_got - 1);
        self.message(self.asm_type, comm, uc, mfr, &b[18..18 + n_extra], out);
    }

    pub(super) fn comm_name(c: u32) -> &'static str {
        match c {
            0 => "normal",
            1 => "privacy scrambled",
            _ => "reserved",
        }
    }

    /// The CRC-6 of the SACCH passes noise once in 64: a message counts when the same one comes twice in a row.
    pub(super) fn confirm(&mut self, key: String) -> bool {
        let t = self.now();
        let same = key == self.conf_key && t - self.conf_sec < 1.0;
        self.conf_key = key;
        self.conf_sec = t;
        same
    }

    pub(super) fn message(
        &mut self,
        ty: u32,
        comm: u32,
        uc: u32,
        mfr: u32,
        extra: &[u8],
        out: &mut Sink,
    ) {
        let who = format!("{uc}:{mfr}:{comm}");
        let now = self.now();
        if ty == 1 {
            let c = &mut self.call;
            if c.active && c.uc == uc && c.mfr == mfr && c.comm == comm {
                c.frames += 1;
                c.last = now;
                self.conf_key = format!("v{who}");
                self.conf_sec = now;
                return;
            }
            if !self.confirm(format!("v{who}")) {
                return;
            }
            self.touch_call(comm, uc, mfr, out);
        } else if ty == 0 {
            if !self.confirm(format!("i{who}")) || self.call.active {
                return;
            }
            if now - self.last_idle_sec > 10.0 {
                self.post(
                    "Idle",
                    &format!("UC {uc}"),
                    format!("idle, user code {uc}"),
                    out,
                );
                self.last_idle_sec = now;
            }
        } else if ty == 30 {
            if self.call.active && self.call.uc == uc && self.call.mfr == mfr {
                self.end_call(true, out);
            }
        } else if (2..=19).contains(&ty) {
            let hx = hex_of(extra);
            let key = format!("{ty}:{who}:{hx}");
            if !self.confirm(format!("m{key}")) {
                return;
            }
            if key == self.last_mfr_key && now - self.last_mfr_sec < 5.0 {
                self.last_mfr_sec = now;
                return;
            }
            self.last_mfr_key = key;
            self.last_mfr_sec = now;
            let n = extra.len();
            self.post(
                "Manufacturer message",
                &format!("UC {uc}"),
                format!(
                    "manufacturer format {}, manufacturer {mfr}, user code {uc}, {n} extra bits{}{}",
                    ty - 1,
                    if n > 0 { ": " } else { "" },
                    hx
                ),
                out,
            );
        } else {
            if !self.confirm(format!("r{ty}:{who}")) {
                return;
            }
            self.post(
                "Unknown message",
                &format!("UC {uc}"),
                format!("reserved message type {ty}, user code {uc}"),
                out,
            );
        }
    }

    pub(super) fn touch_call(&mut self, comm: u32, uc: u32, mfr: u32, out: &mut Sink) {
        self.last_uc = uc as i64;
        let now = self.now();
        if self.call.active {
            self.end_call(false, out);
        }
        self.call = Call {
            active: true,
            uc,
            mfr,
            comm,
            start: now,
            last: now,
            frames: 1,
            csm: self.pending_csm.clone(),
            ..Call::default()
        };
        self.st.calls += 1;
        let text = format!(
            "user code {uc}{}, manufacturer {mfr}{}, {}{}{}",
            if uc == 0 { " (any)" } else { "" },
            if mfr == 0 { " (common)" } else { "" },
            Self::comm_name(comm),
            if comm == 1 {
                " (privacy key needed for the voice)"
            } else {
                ""
            },
            if self.call.csm.is_empty() {
                String::new()
            } else {
                format!(", call sign {}", self.call.csm)
            }
        );
        self.post("Call", &format!("UC {uc}"), text, out);
    }

    pub(super) fn end_call(&mut self, released: bool, out: &mut Sink) {
        if !self.call.active {
            return;
        }
        self.call.active = false;
        let c = &self.call;
        let text = format!(
            "user code {}, {:.1} s, {} frames, {} voice frames, bit errors {:.1} %, {}",
            c.uc,
            c.last - c.start,
            c.frames,
            c.voice,
            if c.all_bits > 0.0 {
                100.0 * c.err_bits / c.all_bits
            } else {
                0.0
            },
            if released {
                "end-of-communication message"
            } else {
                "signal lost"
            }
        );
        let id = format!("UC {}", c.uc);
        self.post("Call end", &id, text, out);
        self.pending_csm.clear();
    }

    pub(super) fn call_sign(&mut self, pich: &[u8; 80], out: &mut Sink) {
        let mut s = String::new();
        for i in 0..9 {
            let d = pich[4 * i..4 * i + 4]
                .iter()
                .fold(0u32, |v, &b| v << 1 | b as u32);
            if d > 9 {
                return;
            }
            s.push(char::from(b'0' + d as u8));
        }
        self.pending_csm = s.clone();
        self.last_csm = s.clone();
        if self.call.active {
            self.call.csm = s.clone();
        }
        let now = self.now();
        if s == self.shown_csm && now - self.shown_csm_sec < 10.0 {
            return;
        }
        self.shown_csm = s.clone();
        self.shown_csm_sec = now;
        self.post(
            "Call sign",
            &s,
            format!("call sign {s} (9-digit BCD, licence or registration number)"),
            out,
        );
    }

    pub(super) fn data_block(&mut self, bits: &[u8; 80], half: usize, out: &mut Sink) {
        let hx = hex_of(bits);
        let now = self.now();
        if hx == self.last_data && now - self.last_data_sec < 5.0 {
            self.last_data_sec = now;
            return;
        }
        self.last_data = hx.clone();
        self.last_data_sec = now;
        self.post(
            "Data",
            &format!("TCH{}", half + 1),
            format!("80-bit data block (CRC-12 good): {hx}"),
            out,
        );
    }

    pub(super) fn lost(&mut self, out: &mut Sink) {
        self.end_call(false, out);
        self.have_rich = false;
        self.asm_on = false;
    }
}
