// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Flipper Zero Sub-GHz chat radio format and message layer. Port of core/src/esubghz/esubghz_proto.cpp (written for OnAir
//! from the app's and the firmware's sources, no code copied).
//!
//! Radio: GFSK 9.99 kbaud, deviation 19.04 kHz, BT 0.5; preamble 0xAA, sync 0x46 0x4C, a length octet, the payload (at most 60
//! octets), CRC-16 (0x8005, start 0xFFFF, over length and payload, high octet first); MSB first, a 1 is the upper frequency.
//! Message (packets joined until 0.5 s pass without one, at most 1024 octets): plain "<name>: <text>\r\n", or encrypted
//! run_id (8) | counter (4, big endian) | IV (12) | tag (16) | ciphertext, AES-256-GCM with the 12 header octets as additional
//! data; key: 32 octets typed as hex, or SHA-256 of a password. A replay guard drops counters that do not go up.

use aes::Aes256;
use aes::cipher::{BlockCipherEncrypt, KeyInit};
use sha2::{Digest, Sha256};
use std::collections::HashMap;

pub const XTAL_HZ: f64 = 26e6;
pub const BAUD: f64 = XTAL_HZ * (256.0 + 0x93 as f64) * 256.0 / 268_435_456.0;
pub const DEVIATION_HZ: f64 = XTAL_HZ / 131_072.0 * 12.0 * 8.0;
pub const GAUSS_BT: f64 = 0.5;
pub const DEFAULT_HZ: f64 = 433.92e6;
pub const SYNC: [u8; 2] = [0x46, 0x4C];
pub const TX_PREAMBLE_OCTETS: usize = 8;
pub const MAX_CHUNK: usize = 60;
pub const MAX_MESSAGE: usize = 1024;
pub const CHUNK_GAP_SEC: f64 = 0.02;
pub const MESSAGE_GAP_SEC: f64 = 0.5;
pub const HEADER: usize = 12;
pub const IV: usize = 12;
pub const TAG: usize = 16;
pub const OVERHEAD: usize = HEADER + IV + TAG;

pub fn crc16(p: &[u8]) -> u16 {
    let mut c: u16 = 0xFFFF;
    for &b in p {
        c ^= (b as u16) << 8;
        for _ in 0..8 {
            c = if c & 0x8000 != 0 {
                (c << 1) ^ 0x8005
            } else {
                c << 1
            };
        }
    }
    c
}

/// Preamble, sync word, length, payload, CRC.
pub fn packet_octets(payload: &[u8], preamble: usize) -> Vec<u8> {
    let mut o = vec![0xAA; preamble];
    o.extend_from_slice(&SYNC);
    let body = o.len();
    o.push(payload.len() as u8);
    o.extend_from_slice(payload);
    let c = crc16(&o[body..]);
    o.extend_from_slice(&c.to_be_bytes());
    o
}

pub fn split_message(m: &[u8]) -> Vec<Vec<u8>> {
    m.chunks(MAX_CHUNK).map(|c| c.to_vec()).collect()
}

pub type Key = [u8; 32];

pub fn key_from_password(p: &str) -> Key {
    let h = Sha256::digest(p.as_bytes());
    let mut k = [0u8; 32];
    k.copy_from_slice(&h);
    k
}

/// 64 hex digits; spaces, ':' and '-' ignored.
pub fn key_from_hex(s: &str) -> Option<Key> {
    let h: Vec<u8> = s
        .bytes()
        .filter(|c| !matches!(c, b' ' | b':' | b'-' | b'\t'))
        .collect();
    if h.len() != 64 {
        return None;
    }
    let mut k = [0u8; 32];
    for i in 0..32 {
        let d = |c: u8| (c as char).to_digit(16);
        k[i] = (d(h[2 * i])? * 16 + d(h[2 * i + 1])?) as u8;
    }
    Some(k)
}

// ---------------------------------------------------------------- AES-256-GCM (SP 800-38D, 96-bit IV)

fn gmul(x: u128, y: u128) -> u128 {
    let mut z = 0u128;
    let mut v = y;
    for i in 0..128 {
        if x >> (127 - i) & 1 != 0 {
            z ^= v;
        }
        let lsb = v & 1;
        v >>= 1;
        if lsb != 0 {
            v ^= 0xE1 << 120;
        }
    }
    z
}

fn enc(aes: &Aes256, b: [u8; 16]) -> [u8; 16] {
    let mut blk = aes::Block::from(b);
    aes.encrypt_block(&mut blk);
    blk.into()
}

fn ghash(h: u128, aad: &[u8], c: &[u8]) -> u128 {
    let mut s = 0u128;
    for part in [aad, c] {
        for ch in part.chunks(16) {
            let mut b = [0u8; 16];
            b[..ch.len()].copy_from_slice(ch);
            s = gmul(s ^ u128::from_be_bytes(b), h);
        }
    }
    gmul(
        s ^ (((aad.len() as u128 * 8) << 64) | (c.len() as u128 * 8)),
        h,
    )
}

fn ctr(aes: &Aes256, iv: &[u8; 12], data: &mut [u8]) {
    let mut c: u32 = 2;
    for ch in data.chunks_mut(16) {
        let mut b = [0u8; 16];
        b[..12].copy_from_slice(iv);
        b[12..].copy_from_slice(&c.to_be_bytes());
        let ks = enc(aes, b);
        for (x, k) in ch.iter_mut().zip(ks) {
            *x ^= k;
        }
        c = c.wrapping_add(1);
    }
}

fn tag(aes: &Aes256, iv: &[u8; 12], aad: &[u8], c: &[u8]) -> [u8; 16] {
    let h = u128::from_be_bytes(enc(aes, [0; 16]));
    let s = ghash(h, aad, c);
    let mut j0 = [0u8; 16];
    j0[..12].copy_from_slice(iv);
    j0[15] = 1;
    (u128::from_be_bytes(enc(aes, j0)) ^ s).to_be_bytes()
}

/// Encrypt in place; returns the tag.
pub fn gcm_encrypt(key: &Key, iv: &[u8; 12], aad: &[u8], data: &mut [u8]) -> [u8; 16] {
    let aes = Aes256::new(key.into());
    ctr(&aes, iv, data);
    tag(&aes, iv, aad, data)
}

/// Check the tag and decrypt; None when the tag does not match.
pub fn gcm_decrypt(key: &Key, iv: &[u8; 12], aad: &[u8], data: &[u8], t: &[u8]) -> Option<Vec<u8>> {
    let aes = Aes256::new(key.into());
    let want = tag(&aes, iv, aad, data);
    if want.iter().zip(t).fold(0u8, |d, (a, b)| d | (a ^ b)) != 0 || t.len() != 16 {
        return None;
    }
    let mut out = data.to_vec();
    ctr(&aes, iv, &mut out);
    Some(out)
}

// ---------------------------------------------------------------- messages

pub fn encode_plain(line: &str) -> Vec<u8> {
    let mut m = line.as_bytes().to_vec();
    m.extend_from_slice(b"\r\n");
    m
}

pub fn encode_encrypted(
    key: &Key,
    run_id: u64,
    counter: u32,
    iv: &[u8; 12],
    line: &str,
) -> Vec<u8> {
    let mut m = Vec::with_capacity(OVERHEAD + line.len());
    m.extend_from_slice(&run_id.to_le_bytes());
    m.extend_from_slice(&counter.to_be_bytes());
    m.extend_from_slice(iv);
    let mut c = line.as_bytes().to_vec();
    let t = gcm_encrypt(key, iv, &m[..HEADER], &mut c);
    m.extend_from_slice(&t);
    m.extend(c);
    m
}

#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Message {
    pub ok: bool,
    pub encrypted: bool,
    pub looks_encrypted: bool,
    pub text: String,
    pub run_id: u64,
    pub counter: u32,
}

/// The UTF-8 text check of the C++: no control characters other than tab, CR and LF.
pub fn is_text(p: &[u8]) -> bool {
    match std::str::from_utf8(p) {
        Ok(s) => s
            .chars()
            .all(|c| !(c.is_control() && !matches!(c, '\t' | '\r' | '\n')) || (c as u32) >= 0x80),
        Err(_) => false,
    }
}

fn trim_eol(s: &str) -> String {
    s.trim_end_matches(['\r', '\n']).to_string()
}

/// The key (when set) is tried first; a message that does not decrypt is taken as plain text when it is text.
pub fn decode_message(key: Option<&Key>, p: &[u8]) -> Message {
    let mut m = Message::default();
    if p.is_empty() {
        return m;
    }
    if let Some(k) = key
        && p.len() > OVERHEAD
    {
        let mut iv = [0u8; 12];
        iv.copy_from_slice(&p[HEADER..HEADER + IV]);
        if let Some(out) = gcm_decrypt(
            k,
            &iv,
            &p[..HEADER],
            &p[OVERHEAD..],
            &p[HEADER + IV..OVERHEAD],
        ) {
            m.ok = true;
            m.encrypted = true;
            m.run_id = u64::from_le_bytes(p[..8].try_into().unwrap_or([0; 8]));
            m.counter = u32::from_be_bytes([p[8], p[9], p[10], p[11]]);
            m.text = trim_eol(&String::from_utf8_lossy(&out));
            return m;
        }
    }
    if is_text(p) {
        m.ok = true;
        m.text = trim_eol(&String::from_utf8_lossy(p));
        return m;
    }
    m.looks_encrypted = p.len() > OVERHEAD;
    m
}

/// The receiver's replay guard.
#[derive(Default, Debug, Clone)]
pub struct ReplayGuard {
    last: HashMap<u64, u32>,
}

impl ReplayGuard {
    pub fn accept(&mut self, run_id: u64, counter: u32) -> bool {
        if self.last.get(&run_id).is_some_and(|&c| c >= counter) {
            return false;
        }
        if self.last.len() > 10_000 {
            self.last.clear();
        }
        self.last.insert(run_id, counter);
        true
    }
}

/// A printable form: control characters become '?'.
pub fn display_text(s: &str) -> String {
    s.chars()
        .map(|c| {
            if c == '\t' {
                ' '
            } else if c.is_control() {
                '?'
            } else {
                c
            }
        })
        .collect()
}
