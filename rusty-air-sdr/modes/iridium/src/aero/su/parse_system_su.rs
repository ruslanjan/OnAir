// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub fn type_name(t: u8) -> &'static str {
    match t {
        0x00 => "Reserved 0",
        0x01 => "Fill-in",
        0x05 => "System table: GES channels",
        0x07 => "System table: GES beam support",
        0x0A => "System table: index",
        0x0C => "System table: satellite",
        0x10 => "Log-on request",
        0x11 => "Log-on confirm",
        0x12 => "Log-off request",
        0x13 => "Log-on reject",
        0x14 => "Log-on interrogation",
        0x15 => "Log-on/off acknowledge",
        0x16 => "Log-on prompt",
        0x17 => "Data channel reassignment",
        0x18 | 0x19 | 0x26 => "Reserved",
        0x21 => "Call announcement",
        0x28 => "EIRP table",
        0x30 => "Call progress",
        0x31 => "C channel assignment (distress)",
        0x32 => "C channel assignment (flight safety)",
        0x33 => "C channel assignment (other safety)",
        0x34 => "C channel assignment (non-safety)",
        0x40 => "P/R channel control",
        0x41 => "T channel control",
        0x51 => "T channel assignment",
        0x61 => "Request for acknowledgement",
        0x62 => "Acknowledgement",
        0x71 => "User data ISU",
        0x74 => "User data 3-octet LSDU",
        0x76 => "User data 4-octet LSDU",
        t if t & 0xC0 == 0xC0 => "User data SSU",
        _ => "Unknown",
    }
}

/// types whose octets 1..3 are the AES id and octet 4 the GES id
pub(super) fn has_aes_ges(t: u8) -> bool {
    matches!(t, 0x10..=0x17 | 0x21 | 0x30..=0x34 | 0x71)
}

impl Su {
    pub fn kind(&self) -> u8 {
        self.bytes[0]
    }
    pub fn aes_id(&self) -> u32 {
        if has_aes_ges(self.kind()) {
            u32::from_be_bytes([0, self.bytes[1], self.bytes[2], self.bytes[3]])
        } else {
            0
        }
    }
    pub fn ges_id(&self) -> i32 {
        match self.kind() {
            t if has_aes_ges(t) => self.bytes[4] as i32,
            SYS_GES_CHAN => self.bytes[3] as i32,
            PR_CONTROL => self.bytes[4] as i32,
            _ => -1,
        }
    }
    pub fn name(&self) -> &'static str {
        if self.crc_ok {
            type_name(self.kind())
        } else {
            "Bad CRC"
        }
    }
    pub(super) fn new(kind: u8) -> Su {
        let mut bytes = [0u8; 12];
        bytes[0] = kind;
        Su {
            bytes,
            crc_ok: false,
        }
    }
    pub(super) fn finish(mut self) -> Su {
        let c = crc16(&self.bytes[..10]).to_le_bytes();
        self.bytes[10] = c[0];
        self.bytes[11] = c[1];
        self.crc_ok = true;
        self
    }
    pub(super) fn put_aes_ges(&mut self, aes: u32, ges: i32) {
        self.bytes[1] = (aes >> 16) as u8;
        self.bytes[2] = (aes >> 8) as u8;
        self.bytes[3] = aes as u8;
        self.bytes[4] = ges.max(0) as u8;
    }
}

pub fn block_bytes(bit_rate: u32) -> usize {
    match bit_rate {
        600 => 24,
        1200 => 36,
        10500 => 312,
        _ => 0,
    }
}

pub fn split_sus(block: &[u8]) -> Vec<Su> {
    block
        .chunks_exact(12)
        .map(|c| {
            let mut bytes = [0u8; 12];
            bytes.copy_from_slice(c);
            Su {
                crc_ok: su_crc_ok(&bytes),
                bytes,
            }
        })
        .collect()
}

pub(super) fn chan_to_mhz(ch: i32) -> f64 {
    ch as f64 * 0.0025 + 1510.0
}

pub(super) fn mhz_to_chan(f: f64) -> i32 {
    ((f - 1510.0) / 0.0025).round() as i32
}

pub(super) fn bit_rate_of_code(c: u8) -> u32 {
    match c {
        0 => 600,
        1 => 1200,
        2 => 2400,
        3 => 4800,
        4 => 6000,
        5 => 5250,
        6 => 10500,
        7 => 8400,
        9 => 21000,
        _ => 0,
    }
}

pub(super) fn code_of_bit_rate(r: u32) -> u8 {
    match r {
        600 => 0,
        1200 => 1,
        2400 => 2,
        4800 => 3,
        6000 => 4,
        5250 => 5,
        10500 => 6,
        8400 => 7,
        21000 => 9,
        _ => 15,
    }
}

pub fn parse_system_su(su: &Su) -> SysInfo {
    let mut r = SysInfo {
        ges_id: -1,
        sat_id: -1,
        ..Default::default()
    };
    if !su.crc_ok {
        return r;
    }
    let b = &su.bytes;
    let be16 = |i: usize| ((b[i] as i32) << 8) | b[i + 1] as i32;
    match su.kind() {
        SYS_GES_CHAN => {
            r.kind = 1;
            r.ges_id = b[3] as i32;
            r.seq = (b[2] >> 2) & 0x3f;
            r.lsu = b[2] & 3;
            for i in 0..3 {
                r.freq_mhz[i] = chan_to_mhz(be16(4 + 2 * i));
            }
            if r.lsu <= 1 {
                r.freq_mhz[1] += 101.5;
                r.freq_mhz[2] += 101.5;
                r.names = "Psmc Rsmc0 Rsmc1";
            } else {
                for f in r.freq_mhz.iter_mut() {
                    *f += 101.5;
                }
                r.names = if r.lsu == 2 {
                    "Rsmc2 Rsmc3 Rsmc4"
                } else {
                    "Rsmc5 Rsmc6 Rsmc7"
                };
            }
        }
        SYS_SAT => {
            r.kind = 2;
            r.seq = (b[2] >> 2) & 0x3f;
            r.sat_id = (((b[2] << 4) & 0x30) | ((b[3] >> 4) & 0x0f)) as i32;
            let lon = b[5] as f64 * 1.5;
            r.lon_deg = if lon > 180.0 { lon - 360.0 } else { lon };
            r.freq_mhz[0] = chan_to_mhz((((b[6] & 0x7f) as i32) << 8) | b[7] as i32);
            let ch2 = (((b[8] & 0x7f) as i32) << 8) | b[9] as i32;
            r.freq_mhz[1] = if ch2 != 0 { chan_to_mhz(ch2) } else { 0.0 };
            r.spot_beam = b[6] & 0x80 != 0;
        }
        PR_CONTROL => {
            r.kind = 3;
            r.ges_id = b[4] as i32;
            r.bit_rate = bit_rate_of_code((b[7] >> 4) & 0x0f);
            r.freq_mhz[0] = chan_to_mhz((((b[8] & 0x7f) as i32) << 8) | b[9] as i32);
            r.spot_beam = b[8] & 0x80 != 0;
        }
        _ => {}
    }
    r
}

// ---- builders ----

pub fn fill_su() -> Su {
    Su::new(FILL).finish()
}

pub fn logon_su(aes: u32, ges: i32, logon: bool) -> Su {
    let mut s = Su::new(if logon { LOGON_CONFIRM } else { LOGOFF_REQ });
    s.put_aes_ges(aes, ges);
    s.finish()
}

pub fn satellite_id_su(sat_id: i32, lon_east: f64, psmc1: f64, psmc2: f64, seq: u8) -> Su {
    let mut s = Su::new(SYS_SAT);
    let lon = lon_east.rem_euclid(360.0);
    s.bytes[2] = ((seq & 0x3f) << 2) | ((sat_id >> 4) & 3) as u8;
    s.bytes[3] = ((sat_id & 0x0f) << 4) as u8;
    s.bytes[5] = ((lon / 1.5).round() as i64 & 0xff) as u8;
    let c1 = mhz_to_chan(psmc1);
    s.bytes[6] = ((c1 >> 8) & 0x7f) as u8;
    s.bytes[7] = c1 as u8;
    if psmc2 > 0.0 {
        let c2 = mhz_to_chan(psmc2);
        s.bytes[8] = ((c2 >> 8) & 0x7f) as u8;
        s.bytes[9] = c2 as u8;
    }
    s.finish()
}

pub fn channel_control_su(ges: i32, bit_rate: u32, p_mhz: f64, spot: bool) -> Su {
    let mut s = Su::new(PR_CONTROL);
    s.bytes[4] = ges as u8;
    s.bytes[7] = (code_of_bit_rate(bit_rate) & 0x0f) << 4;
    let c = mhz_to_chan(p_mhz);
    s.bytes[8] = ((c >> 8) & 0x7f) as u8 | if spot { 0x80 } else { 0 };
    s.bytes[9] = c as u8;
    s.finish()
}

/// part 0..3: GES channel SU with lsu = part; 4: satellite id; 5: P/R channel control (synthetic frequencies in the real bands)
pub fn system_table_su(ges: i32, part: i32) -> Su {
    let p_mhz = 1545.0 + 0.0125 * (ges & 0x0f) as f64;
    if part == 4 {
        return satellite_id_su(ges & 0x3f, 64.5, p_mhz, 0.0, 0);
    }
    if part == 5 {
        return channel_control_su(ges, 10500, p_mhz, false);
    }
    let lsu = (part & 3) as u8;
    let seq = ((part >> 2) & 0x3f) as u8;
    let mut s = Su::new(SYS_GES_CHAN);
    s.bytes[2] = (seq << 2) | lsu;
    s.bytes[3] = ges as u8;
    let r = |f: f64| ((f - 1611.5) / 0.0025).round() as i32;
    let ch: [i32; 3] = if lsu <= 1 {
        [
            mhz_to_chan(p_mhz),
            r(1626.5 + 0.05 * lsu as f64),
            r(1627.0 + 0.05 * lsu as f64),
        ]
    } else {
        [0, 1, 2].map(|i| r(1628.0 + 0.5 * lsu as f64 + 0.05 * i as f64))
    };
    for i in 0..3 {
        s.bytes[4 + 2 * i] = (ch[i] >> 8) as u8;
        s.bytes[5 + 2 * i] = ch[i] as u8;
    }
    s.finish()
}

pub fn build_block(sus: &[Su], bit_rate: u32) -> Vec<u8> {
    let n = block_bytes(bit_rate) / 12;
    let fill = fill_su();
    let mut out = Vec::with_capacity(n * 12);
    for i in 0..n {
        out.extend_from_slice(&sus.get(i).unwrap_or(&fill).bytes);
    }
    out
}

/// CRC-16/KERMIT, the ACARS block check (from rusty_air_sdr_acars)
pub fn acars_crc(p: &[u8]) -> u16 {
    rusty_air_sdr_acars::crc::crc(p, 0)
}

pub fn add_odd_parity(c: u8) -> u8 {
    let c = c & 0x7f;
    if c.count_ones() & 1 == 1 { c } else { c | 0x80 }
}

pub(super) fn printable(c: u8) -> char {
    if (0x20..0x7f).contains(&c) {
        c as char
    } else {
        '?'
    }
}
