// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Davis Vantage Pro2 / Vue, KeeLoq HCS200 / HCS300, io-homecontrol, Somfy RTS and Security+ 2.0. Receive only: nothing is
//! decrypted or replayed.
//!
//! Sources (facts only, the code is our own):
//! * Davis: the DavisRFM69 project (<https://github.com/dekay/DavisRFM69>), wiki "Message Protocol" and DavisRFM69.cpp / .h.
//! * KeeLoq: rtl_433 src/devices/hcs200.c, GPL-2.0-or-later, Copyright (C) 2019 667bdrm.
//! * io-homecontrol: Velocet/iown-homecontrol (CC0-1.0) docs/radio.md and docs/linklayer.md; laberning/home_io_control (MIT).
//! * Somfy RTS: rtl_433 src/devices/somfy_rts.c (GPL-2.0-or-later, Matthias Schulz and contributors) and the Pushstack
//!   "Somfy RTS protocol" write-up.
//! * Security+ 2.0: rtl_433 src/devices/secplus_v2.c (GPL-2.0-or-later, Copyright (C) 2020 Peter Shipley, based on Clayton
//!   Smith's work) and argilo/secplus secplus.py (GPL-3.0, Copyright 2016, 2020-2024 Clayton Smith).
//!
//! Port of core/src/ism/ism_dec_davis.cpp, ism_dec_keeloq.cpp, ism_dec_iohome.cpp, ism_dec_somfy.cpp, ism_dec_secplus.cpp.

use super::bits::*;
use super::proto::{Ctx, Out, Reading};

/// Davis Vantage Pro2 / Vue ISS: sync CB 89, 10 bytes LSB first, CRC-16/CCITT init 0 over bytes 0 to 5.
pub fn davis(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    const PRE: [u8; 3] = [0xAA, 0xCB, 0x89];
    for row in 0..b.rows() {
        let s = b.search(row, 0, &PRE, 24);
        if s >= b.n[row] || b.n[row] - s < 24 + 64 {
            continue;
        }
        let mut m = [0u8; 10];
        let nb = 10.min((b.n[row] - s - 24) / 8);
        b.extract(row, s + 24, &mut m, nb * 8);
        for v in m[..8].iter_mut() {
            *v = reverse8(*v);
        }
        if crc16(&m[..6], 0x1021, 0) != ((m[6] as u16) << 8 | m[7] as u16) {
            continue;
        }
        let ty = m[0] >> 4;
        let mut rd = Reading::new(
            "Davis-VantagePro2",
            "Weather",
            ((m[0] & 7) + 1).to_string(),
            "CRC",
        );
        rd.battery = i32::from(m[0] & 0x08 == 0);
        rd.add("Wind speed", m[1] as f64 * 1.609344, "km/h", 1);
        rd.add("Wind direction", m[2] as f64 * 360.0 / 255.0, "deg", 0);
        let v16 = ((m[3] as u32) << 8) | m[4] as u32;
        match ty {
            0x8 => {
                let tf = ((v16 as u16 as i16) >> 4) as f64 / 10.0;
                rd.add("Temperature", (tf - 32.0) / 1.8, "C", 1);
                rd.add("Temperature (F)", tf, "F", 1);
            }
            0xA => rd.add(
                "Humidity",
                ((((m[4] >> 4) as u32) << 8) | m[3] as u32) as f64 / 10.0,
                "%",
                1,
            ),
            0x9 => rd.add("Wind gust", m[3] as f64 * 1.609344, "km/h", 1),
            0xE => {
                rd.add("Rain clicks", m[3] as f64, "", 0);
                rd.add("Rain", m[3] as f64 * 0.254, "mm", 1);
            }
            0x5 => {
                if m[3] != 0xFF {
                    rd.add("Rain rate", m[3] as f64 * 0.254, "mm/h", 1);
                }
            }
            0x6 => rd.add("Solar radiation", (v16 >> 6) as f64 * 1.757936, "W/m2", 0),
            0x4 => rd.add("UV index", (v16 >> 6) as f64 / 50.0, "", 1),
            _ => {}
        }
        out.push(rd);
        return;
    }
}

/// hcs200.c: KeeLoq HCS200 / HCS300, 66 bits LSB first after 12 short warm-up pulses. No check value: the hopping code is shown,
/// never decrypted.
pub fn keeloq(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    for row in 1..b.rows() {
        if b.n[row] != 66 || b.n[row - 1] != 12 || (0..12).any(|k| b.bit(row - 1, k) == 0) {
            continue;
        }
        let rb = |k: usize| b.bit(row, k) as u32;
        let hop = (0..32).fold(0u32, |a, k| a | (rb(k) << k));
        let serial = (0..28).fold(0u32, |a, j| a | (rb(32 + j) << j));
        let btn = (rb(60) << 3) | (rb(63) << 2) | (rb(62) << 1) | rb(61);
        let mut rd = Reading::new(
            "KeeLoq-HCS200",
            "Remote",
            hex_upper(serial as u64, 7),
            "REPEAT",
        );
        rd.battery = i32::from(rb(64) == 0);
        rd.add("Button", btn as f64, "", 0);
        rd.add("Repeat", rb(65) as f64, "", 0);
        rd.add_text("Hopping code", hex_upper(hop as u64, 8));
        out.push(rd);
        return;
    }
}

/// CRC-16/KERMIT: reflected 0x8408, init 0, no final XOR.
pub fn crc_kermit(m: &[u8]) -> u16 {
    let mut c = 0u16;
    for &x in m {
        c ^= x as u16;
        for _ in 0..8 {
            c = if c & 1 != 0 {
                (c >> 1) ^ 0x8408
            } else {
                c >> 1
            };
        }
    }
    c
}

fn uart_byte(b: &Bits, row: usize, pos: usize, n: usize) -> Option<u8> {
    if pos + 10 > n || b.bit(row, pos) != 0 || b.bit(row, pos + 9) != 1 {
        return None;
    }
    Some((0..8).fold(0u8, |v, i| v | (b.bit(row, pos + 1 + i) << i)))
}

/// io-homecontrol (868 MHz, 38.4 kbit/s, UART 8N1 bytes after FF 33): the clear header; the data is shown as hex.
pub fn iohome(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    const SYNC: [u8; 20] = [0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 0, 1, 1, 0, 0, 1, 1, 0, 0, 1];
    for row in 0..b.rows() {
        let n = b.n[row];
        let mut s = 0;
        while s + 20 + 10 * 11 <= n {
            if (0..20).any(|i| b.bit(row, s + i) != SYNC[i]) {
                s += 1;
                continue;
            }
            let p0 = s + 20;
            let mut f = [0u8; 32];
            let Some(f0) = uart_byte(b, row, p0, n) else {
                s += 1;
                continue;
            };
            f[0] = f0;
            let total = (f[0] & 0x1F) as usize + 3;
            let mut ok = (11..=32).contains(&total);
            for k in 1..total {
                if !ok {
                    break;
                }
                match uart_byte(b, row, p0 + 10 * k, n) {
                    Some(v) => f[k] = v,
                    None => ok = false,
                }
            }
            if !ok
                || crc_kermit(&f[..total - 2]) != (f[total - 2] as u16 | (f[total - 1] as u16) << 8)
            {
                s += 1;
                continue;
            }
            let data_len = total - 11;
            let mut rd = Reading::new("io-homecontrol", "Remote", bytes_hex(&f[5..8]), "CRC");
            rd.add_text("Control 0", bytes_hex(&f[..1]));
            rd.add_text(
                "Protocol mode",
                if f[0] & 0x20 != 0 {
                    "one-way"
                } else {
                    "two-way"
                },
            );
            rd.add("Order", ((f[0] >> 6) & 3) as f64, "", 0);
            rd.add("Size", (f[0] & 0x1F) as f64, "", 0);
            rd.add_text("Control 1", bytes_hex(&f[1..2]));
            rd.add("Beacon", ((f[1] >> 7) & 1) as f64, "", 0);
            rd.add("Routed", ((f[1] >> 6) & 1) as f64, "", 0);
            rd.add("Power save", ((f[1] >> 5) & 1) as f64, "", 0);
            rd.add("Ack capable", ((f[1] >> 4) & 1) as f64, "", 0);
            rd.add("Protocol version", (f[1] & 3) as f64, "", 0);
            rd.add_text("Destination", bytes_hex(&f[2..5]));
            rd.add_text("Source", bytes_hex(&f[5..8]));
            rd.add_text("Command", bytes_hex(&f[8..9]));
            rd.add_text(
                "Data (encrypted or authenticated, not decrypted)",
                if data_len != 0 {
                    bytes_hex(&f[9..9 + data_len])
                } else {
                    "none".to_owned()
                },
            );
            out.push(rd);
            s = p0 + 10 * total; // the next frame in this row starts after this one
        }
    }
}

const SOMFY_CONTROL: [&str; 16] = [
    "?",
    "My",
    "Up",
    "My + Up",
    "Down",
    "My + Down",
    "Up + Down",
    "My + Up + Down",
    "Prog",
    "Sun + Flag",
    "Flag",
    "?",
    "?",
    "?",
    "?",
    "?",
];
const SOMFY_SEED_BUTTON: [&str; 16] = [
    "?", "?", "?", "?", "?", "Stop", "Up", "?", "Down", "?", "?", "?", "Prog", "?", "?", "?",
];

/// somfy_rts.c: Somfy RTS (433.42 MHz OOK, 604 us, 56 Manchester data bits, scrambled, nibble XOR checksum).
pub fn somfy_rts(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    const LONG: [u8; 7] = [0xF0, 0xF0, 0xF0, 0xF0, 0xF0, 0xFF, 0x00];
    const RATE: [u8; 7] = [0xF0, 0xF0, 0xF0, 0xF0, 0xF0, 0xFE, 0x00];
    const FIRST: [u8; 4] = [0xF0, 0xF0, 0xFF, 0x00];
    let pres: [(&[u8], usize); 3] = [(&LONG, 49), (&RATE, 48), (&FIRST, 25)];
    for row in 0..b.rows() {
        for &(p, plen) in &pres {
            let mut pos = 0;
            loop {
                let s = b.search(row, pos, p, plen);
                if s >= b.n[row] {
                    break;
                }
                pos = s + 1;
                let bp = s + plen;
                if bp + 56 * 2 > b.n[row] {
                    continue;
                }
                let mut d = Bits::new();
                manchester(b, row, bp, &mut d, 56);
                if d.n[0] < 56 {
                    continue;
                }
                let mut m = [0u8; 7];
                d.extract(0, 0, &mut m, 56);
                for i in (1..7).rev() {
                    m[i] ^= m[i - 1];
                }
                let x = xor_bytes(&m);
                if (x & 0xF) ^ (x >> 4) != 0 {
                    continue;
                }
                let seed = m[0];
                let control = (m[1] >> 4) as usize;
                let counter = ((m[2] as u32) << 8) | m[3] as u32;
                let address = ((m[6] as u64) << 16) | ((m[5] as u64) << 8) | m[4] as u64;
                let button = if control == 0xF {
                    SOMFY_SEED_BUTTON[(seed & 0xF) as usize]
                } else {
                    SOMFY_CONTROL[control]
                };
                let mut rd = Reading::new("Somfy-RTS", "Remote", hex_upper(address, 6), "CHECKSUM");
                rd.add_text("Control", button);
                rd.add_text("Seed", hex_lower(seed as u64, 2));
                rd.add("Counter", counter as f64, "", 0);
                rd.add("Retransmission", if plen > 30 { 1.0 } else { 0.0 }, "", 0);
                out.push(rd);
            }
        }
    }
}

const SP_O: [[i8; 3]; 16] = [
    [0, 2, 1],
    [2, 0, 1],
    [0, 1, 2],
    [-1, -1, -1],
    [1, 2, 0],
    [1, 0, 2],
    [2, 1, 0],
    [-1, -1, -1],
    [1, 2, 0],
    [2, 1, 0],
    [0, 1, 2],
    [-1, -1, -1],
    [-1, -1, -1],
    [-1, -1, -1],
    [-1, -1, -1],
    [-1, -1, -1],
];
const SP_I: [[i8; 3]; 16] = [
    [1, 1, 0],
    [0, 1, 0],
    [0, 0, 1],
    [-1, -1, -1],
    [1, 1, 1],
    [1, 0, 1],
    [0, 1, 1],
    [-1, -1, -1],
    [1, 0, 0],
    [0, 0, 0],
    [1, 0, 1],
    [-1, -1, -1],
    [-1, -1, -1],
    [-1, -1, -1],
    [-1, -1, -1],
    [-1, -1, -1],
];

/// The order and invert tables of a Security+ 2.0 indicator.
pub fn secplus_tables(oi: usize, ii: usize) -> Option<([usize; 3], [u8; 3])> {
    if SP_O[oi][0] < 0 || SP_I[ii][0] < 0 {
        return None;
    }
    Some((SP_O[oi].map(|v| v as usize), SP_I[ii].map(|v| v as u8)))
}

/// One half (40 data bits) to the 20 fixed bits and the 9 rolling digits.
fn secplus_half(c: &[u8], digits: &mut [u8; 9]) -> Option<u32> {
    if c[0] != 0 || c[1] != 0 {
        return None;
    }
    let oi = ((c[2] << 3) | (c[3] << 2) | (c[4] << 1) | c[5]) as usize;
    let ii = ((c[6] << 3) | (c[7] << 2) | (c[8] << 1) | c[9]) as usize;
    let (ord, inv) = secplus_tables(oi, ii)?;
    let p = &c[10..40];
    let mut parts = [[0u8; 10]; 3];
    for k in 0..3 {
        for j in 0..10 {
            parts[ord[k]][j] = p[3 * j + k] ^ inv[k];
        }
    }
    for i in 0..4 {
        digits[i] = (c[2 + 2 * i] << 1) | c[3 + 2 * i];
    }
    for j in 0..5 {
        digits[4 + j] = (parts[2][2 * j] << 1) | parts[2][2 * j + 1];
    }
    if digits.contains(&3) {
        return None;
    }
    let mut f = 0u32;
    for j in 0..10 {
        f = (f << 1) | parts[0][j] as u32;
    }
    for j in 0..10 {
        f = (f << 1) | parts[1][j] as u32;
    }
    Some(f)
}

pub fn reverse28(mut n: u32) -> u32 {
    let mut r = 0;
    for _ in 0..28 {
        r = (r << 1) | (n & 1);
        n >>= 1;
    }
    r
}

/// The order of the 18 ternary digits (index into half 0 digits as 0..9, half 1 digits as 9..18).
pub const SECPLUS_DIGIT_ORDER: [usize; 18] =
    [17, 8, 13, 14, 15, 16, 4, 5, 6, 7, 9, 10, 11, 12, 0, 1, 2, 3];

/// secplus_v2.c: Security+ 2.0 (OOK 230 us chips, Manchester bits; two halves, the fixed and rolling codes).
pub fn secplus_v2(b: &mut Bits, _: &mut Ctx, out: &mut Out) {
    let mut pat = [0u8; 5];
    let mut k = 0;
    for i in 0..20 {
        let one = i >= 16;
        for c in [!one, one] {
            if c {
                pat[k >> 3] |= 0x80 >> (k & 7);
            }
            k += 1;
        }
    }
    let mut fixed20 = [0u32; 2];
    let mut digits = [[0u8; 9]; 2];
    let mut got = [false; 2];
    for row in 0..b.rows() {
        let mut from = 0;
        while from < b.n[row] {
            let s = b.search(row, from, &pat, 40);
            if s >= b.n[row] {
                break;
            }
            from = s + 1;
            if b.n[row] < s + 40 + 84 {
                break;
            }
            let mut d = [0u8; 42];
            let mut ok = true;
            for (i, v) in d.iter_mut().enumerate() {
                let x = b.bit(row, s + 40 + 2 * i);
                let y = b.bit(row, s + 40 + 2 * i + 1);
                if x == y {
                    ok = false;
                    break;
                }
                *v = 1 - x;
            }
            if !ok || d[0] != 0 {
                continue;
            }
            let h = d[1] as usize;
            if got[h] {
                continue;
            }
            if let Some(f) = secplus_half(&d[2..], &mut digits[h]) {
                fixed20[h] = f;
                got[h] = true;
            }
        }
    }
    if !got[0] || !got[1] {
        return;
    }
    let all: Vec<u8> = digits[0].iter().chain(digits[1].iter()).copied().collect();
    let mut v: u64 = 0;
    for &i in &SECPLUS_DIGIT_ORDER {
        v = v * 3 + all[i] as u64;
    }
    if v >= 1 << 28 {
        return;
    }
    let rolling = reverse28(v as u32);
    let fixed = ((fixed20[0] as u64) << 20) | fixed20[1] as u64;
    let remote = (fixed & 0xFFFF_FFFF) as u32;
    let button = ((fixed >> 32) & 0xFF) as u32;
    let mut rd = Reading::new("Secplus-v2", "Remote", remote.to_string(), "");
    rd.add("Button", button as f64, "", 0);
    rd.add_both("Remote ID", remote as f64, format!("0x{remote:08X}"));
    rd.add_both("Fixed code", 0.0, format!("0x{fixed:010X}"));
    rd.add_both(
        "Rolling code (as received)",
        0.0,
        format!("0x{rolling:07X}"),
    );
    out.push(rd);
}
