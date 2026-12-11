// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub fn parse_acars_block(u: &[u8]) -> Option<AcarsBlock> {
    let n = u.len();
    if n < 19 || u[0] != 0xff || u[1] != 0xff || u[2] != SOH {
        return None;
    }
    let at15 = u[15];
    if at15 != STX && at15 != 0x83 && at15 != 0x97 {
        return None;
    }
    let endc = u[n - 4] & 0x7f;
    if endc != ETX && endc != ETB {
        return None;
    }
    if at15 != STX && n != 19 {
        return None;
    }
    let mut b = AcarsBlock {
        has_text: at15 == STX,
        more: endc == ETB,
        ..Default::default()
    };
    b.parity_ok = u[3..=n - 4].iter().all(|&c| rusty_air_sdr_acars::crc::parity_ok(c));
    b.crc_ok = acars_crc(&u[3..n - 3]) == u16::from_le_bytes([u[n - 3], u[n - 2]]);
    b.mode = printable(u[3] & 0x7f).to_string();
    b.registration = u[4..11].iter().map(|&c| printable(c & 0x7f)).collect();
    b.tak = u[11] & 0x7f;
    b.label = u[12..14]
        .iter()
        .map(|&c| {
            if c & 0x7f == DEL {
                'd'
            } else {
                printable(c & 0x7f)
            }
        })
        .collect();
    b.block_id = u[14] & 0x7f;
    if b.has_text {
        for &c in &u[16..n - 4] {
            let c = c & 0x7f;
            if c == DEL {
                b.text.push_str("<DEL>");
            } else if c >= 0x20 || c == b'\r' || c == b'\n' {
                b.text.push(c as char);
            } else {
                b.text.push('?');
            }
        }
    }
    Some(b)
}

pub fn build_acars_block(b: &AcarsBlock) -> Vec<u8> {
    let mut u = vec![0xff, 0xff, SOH];
    let start = u.len();
    u.push(add_odd_parity(*b.mode.as_bytes().first().unwrap_or(&b'2')));
    let mut reg: Vec<u8> = b.registration.bytes().take(7).collect();
    while reg.len() < 7 {
        reg.insert(0, b'.');
    }
    u.extend(reg.iter().map(|&c| add_odd_parity(c)));
    u.push(add_odd_parity(if b.tak == 0 { 0x15 } else { b.tak }));
    let mut lab: Vec<u8> = b.label.bytes().take(2).collect();
    lab.resize(2, b' ');
    u.push(add_odd_parity(lab[0]));
    u.push(add_odd_parity(if lab == b"_d" { DEL } else { lab[1] }));
    u.push(add_odd_parity(if b.block_id != 0 {
        b.block_id
    } else {
        b'0'
    }));
    if b.has_text || !b.text.is_empty() {
        u.push(add_odd_parity(STX));
        u.extend(b.text.bytes().take(220).map(add_odd_parity));
    }
    u.push(add_odd_parity(if b.more { ETB } else { ETX }));
    let bcs = acars_crc(&u[start..]).to_le_bytes();
    u.extend_from_slice(&bcs);
    u.push(DEL);
    u
}

pub(super) fn next_block_id(b: u8) -> u8 {
    match b {
        b'0'..=b'9' => b'0' + (b - b'0' + 1) % 10,
        b'A'..=b'Z' => b'A' + (b - b'A' + 1) % 26,
        _ => b.wrapping_add(1),
    }
}

/// An ACARS message as the SUs that carry it (ISU 0x71 + SSUs), with explicit queue and reference numbers.
pub fn acars_to_sus_with(m: &Acars, qno: u8, refno: u8) -> Vec<Su> {
    let mut out = Vec::new();
    let prefix = if m.uplink { 0 } else { 10 };
    let chunk = 220 - prefix;
    let all: Vec<char> = m.text.chars().collect();
    let mut bi = m
        .block_id
        .bytes()
        .next()
        .unwrap_or(if m.uplink { b'A' } else { b'0' });
    let mut pos = 0;
    let mut block_no = 0u8;
    loop {
        let n = chunk.min(all.len() - pos);
        let mut text: String = all[pos..pos + n].iter().collect();
        if !m.uplink && block_no == 0 {
            let mut mn: String = if m.msg_no.is_empty() {
                "M01A".into()
            } else {
                m.msg_no.chars().take(4).collect()
            };
            while mn.len() < 4 {
                mn.push(' ');
            }
            let fl = format!("{:<6}", m.flight.chars().take(6).collect::<String>());
            text = mn + &fl + &text;
        }
        let blk = AcarsBlock {
            mode: if m.mode.is_empty() {
                "2".into()
            } else {
                m.mode.chars().take(1).collect()
            },
            registration: m.registration.clone(),
            tak: 0x15,
            label: if m.label.is_empty() {
                "H1".into()
            } else {
                m.label.clone()
            },
            block_id: bi,
            has_text: !text.is_empty(),
            more: pos + n < all.len(),
            text,
            ..Default::default()
        };
        let ud = build_acars_block(&blk);
        let rf = (refno + block_no) & 0x0f;
        let rest = ud.len() - 2;
        let n_ssu = rest.div_ceil(8);
        let last_n = rest - 8 * (n_ssu - 1);
        let mut head = Su::new(USER_ISU);
        head.put_aes_ges(m.aes_id, m.ges_id);
        head.bytes[5] = ((qno & 0x0f) << 4) | rf;
        head.bytes[6] = (n_ssu & 0x3f) as u8;
        head.bytes[7] = (last_n << 4) as u8;
        head.bytes[8] = ud[0];
        head.bytes[9] = ud[1];
        out.push(head.finish());
        for j in 0..n_ssu {
            let mut s = Su::new(0xC0 | (n_ssu - 1 - j) as u8);
            s.bytes[1] = ((qno & 0x0f) << 4) | rf;
            let take = if j + 1 == n_ssu { last_n } else { 8 };
            s.bytes[2..2 + take].copy_from_slice(&ud[2 + 8 * j..2 + 8 * j + take]);
            out.push(s.finish());
        }
        pos += n;
        bi = next_block_id(bi);
        block_no += 1;
        if pos >= all.len() {
            break;
        }
    }
    out
}

/// The same with a reference number that depends on the message only.
pub fn acars_to_sus(m: &Acars) -> Vec<Su> {
    let mut h: u32 = 2_166_136_261;
    let mut mix = |c: u8| h = (h ^ c as u32).wrapping_mul(16_777_619);
    for c in [
        m.aes_id as u8,
        (m.aes_id >> 8) as u8,
        (m.aes_id >> 16) as u8,
    ] {
        mix(c);
    }
    m.label.bytes().for_each(&mut mix);
    m.text.bytes().for_each(&mut mix);
    acars_to_sus_with(m, 0, ((h >> 24) & 0x0f) as u8)
}

pub(super) fn strip_dots(r: &str) -> String {
    r.trim_start_matches('.').trim_end_matches(' ').to_string()
}

impl SuDecoder {
    pub fn reset(&mut self) {
        self.isus.clear();
        self.frags.clear();
    }

    pub fn feed(&mut self, su: &Su, t: f64, acars: &mut Vec<Acars>, logons: &mut Vec<Logon>) {
        if !su.crc_ok {
            return;
        }
        self.isus.retain(|i| t - i.t <= 60.0);
        self.frags.retain(|f| t - f.t <= 120.0);
        let kind = su.kind();
        if kind == LOGON_CONFIRM || kind == LOGOFF_REQ {
            logons.push(Logon {
                aes_id: su.aes_id(),
                ges_id: su.ges_id(),
                logon: kind == LOGON_CONFIRM,
            });
            return;
        }
        if kind == USER_ISU {
            let b = &su.bytes;
            let i = Isu {
                aes: su.aes_id(),
                ges: su.ges_id(),
                qno: (b[5] >> 4) & 0x0f,
                refno: b[5] & 0x0f,
                remaining: b[6] & 0x3f,
                last_octets: ((b[7] >> 4) & 0x0f) as usize,
                data: b[8..10].to_vec(),
                t,
            };
            if i.last_octets > 8 || i.remaining == 0 {
                return;
            }
            if let Some(k) = self.isus.iter().position(|o| {
                o.aes == i.aes && o.ges == i.ges && o.qno == i.qno && o.refno == i.refno
            }) {
                self.isus.remove(k);
            }
            if self.isus.len() >= 16 {
                self.isus.pop_front();
            }
            self.isus.push_back(i);
            return;
        }
        if kind & 0xC0 != 0xC0 {
            return;
        }
        let seq = kind & 0x3f;
        let (qno, rf) = ((su.bytes[1] >> 4) & 0x0f, su.bytes[1] & 0x0f);
        let Some(k) = self
            .isus
            .iter()
            .rposition(|i| i.qno == qno && i.refno == rf && i.remaining as u16 == seq as u16 + 1)
        else {
            return;
        };
        let i = &mut self.isus[k];
        i.remaining -= 1;
        i.t = t;
        if i.remaining > 0 {
            i.data.extend_from_slice(&su.bytes[2..10]);
            return;
        }
        let n = i.last_octets;
        i.data.extend_from_slice(&su.bytes[2..2 + n]);
        let Some(done) = self.isus.remove(k) else {
            return;
        };
        self.complete(done, t, acars);
    }

    pub(super) fn complete(&mut self, done: Isu, t: f64, acars: &mut Vec<Acars>) {
        let Some(blk) = parse_acars_block(&done.data) else {
            acars.push(Acars {
                aes_id: done.aes,
                ges_id: done.ges,
                text: hex(&done.data),
                crc_ok: true,
                non_acars: true,
                ..Default::default()
            });
            return;
        };
        let uplink = !blk.block_id.is_ascii_digit();
        let reg = strip_dots(&blk.registration);
        if let Some(k) = self.frags.iter().position(|f| {
            f.msg.aes_id == done.aes
                && f.msg.ges_id == done.ges
                && f.msg.label == blk.label
                && f.msg.mode == blk.mode
                && f.tak == blk.tak
                && f.msg.registration == reg
                && next_block_id(f.last_bi) == blk.block_id
        }) {
            let f = &mut self.frags[k];
            f.msg.text.push_str(&blk.text);
            f.msg.crc_ok = f.msg.crc_ok && blk.crc_ok && blk.parity_ok;
            f.last_bi = blk.block_id;
            f.t = t;
            if !blk.more {
                f.msg.block_id = (blk.block_id as char).to_string();
                if let Some(f) = self.frags.remove(k) {
                    acars.push(f.msg);
                }
            }
            return;
        }
        let mut m = Acars {
            aes_id: done.aes,
            ges_id: done.ges,
            uplink,
            mode: blk.mode.clone(),
            registration: reg,
            label: blk.label.clone(),
            block_id: (blk.block_id as char).to_string(),
            text: blk.text.clone(),
            crc_ok: blk.crc_ok && blk.parity_ok,
            ..Default::default()
        };
        if !uplink && blk.has_text && m.text.len() >= 10 && m.text.is_char_boundary(10) {
            m.msg_no = m.text[..4].to_string();
            m.flight = m.text[4..10].trim_end().to_string();
            m.text = m.text[10..].to_string();
        }
        if blk.more {
            if self.frags.len() >= 16 {
                self.frags.pop_front();
            }
            self.frags.push_back(Frag {
                msg: m,
                tak: blk.tak,
                last_bi: blk.block_id,
                t,
            });
            return;
        }
        acars.push(m);
    }
}
