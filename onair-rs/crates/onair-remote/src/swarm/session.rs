// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The control channel between paired nodes: the frames, the commands and
//! the text formats of their bodies. Pure logic.
//!
//! Session setup (both sides hold the token after pairing; it is never sent
//! again):
//!
//! ```text
//! C: OACTL1 HELLO <keyId 16 hex> <nonceC 32 hex>\n     S: OACTL1 CHAL <nonceS 32 hex>\n  (or OACTL1 ERR <reason>\n)
//! ```
//!
//! Keys: HMAC-SHA256(token, label | nonceC | nonceS) with the labels
//! "enc c2s", "mac c2s", "enc s2c", "mac s2c" (a key per direction).
//!
//! Frame (both directions): u32 big-endian length N | u64 seq | ciphertext |
//! tag(32). ciphertext = AES-256-CTR(encKey, iv = seq (8 bytes big-endian) |
//! 8 zero bytes); tag = HMAC-SHA256(macKey, seq | ciphertext). The sequence
//! starts at 0 and must be exactly the next number: a replayed, reordered or
//! dropped frame ends the session. A frame that fails the tag is never
//! decrypted.

use super::pool::{Mem, Msg, mem_valid};
use super::{control_allowed, ct_eq, hmac256, parse_double};
use aes::cipher::{KeyIvInit, StreamCipher};

/// The largest plain text of one frame.
pub const MAX_PLAIN: usize = 65536;
/// The most bytes of a reply body.
const REPLY_BUDGET: usize = 60_000;

fn derive(token: &str, label: &str, nc: &str, ns: &str) -> [u8; 32] {
    hmac256(token.as_bytes(), format!("{label}|{nc}|{ns}").as_bytes())
}

fn aes_ctr(key: &[u8; 32], seq: u64, data: &mut [u8]) {
    let mut iv = [0u8; 16];
    iv[..8].copy_from_slice(&seq.to_be_bytes());
    if let Ok(mut c) = ctr::Ctr128BE::<aes::Aes256>::new_from_slices(key, &iv) {
        c.apply_keystream(data);
    }
}

/// One direction pair of keys and the two sequence counters.
pub struct ControlSession {
    enc_out: [u8; 32],
    mac_out: [u8; 32],
    enc_in: [u8; 32],
    mac_in: [u8; 32],
    send_seq: u64,
    recv_seq: u64,
}

impl ControlSession {
    pub fn new(token: &str, nonce_c: &str, nonce_s: &str, is_client: bool) -> ControlSession {
        let c = (
            derive(token, "enc c2s", nonce_c, nonce_s),
            derive(token, "mac c2s", nonce_c, nonce_s),
        );
        let s = (
            derive(token, "enc s2c", nonce_c, nonce_s),
            derive(token, "mac s2c", nonce_c, nonce_s),
        );
        let (out, inp) = if is_client { (c, s) } else { (s, c) };
        ControlSession {
            enc_out: out.0,
            mac_out: out.1,
            enc_in: inp.0,
            mac_in: inp.1,
            send_seq: 0,
            recv_seq: 0,
        }
    }

    /// The frame bytes (without the 4 length bytes). None when `plain` is too big.
    pub fn seal(&mut self, plain: &[u8]) -> Option<Vec<u8>> {
        if plain.len() > MAX_PLAIN {
            return None;
        }
        let mut f = Vec::with_capacity(40 + plain.len());
        f.extend_from_slice(&self.send_seq.to_be_bytes());
        f.extend_from_slice(plain);
        aes_ctr(&self.enc_out, self.send_seq, &mut f[8..]);
        let tag = hmac256(&self.mac_out, &f);
        f.extend_from_slice(&tag);
        self.send_seq += 1;
        Some(f)
    }

    /// The plain text of a frame. None for a bad length, tag or sequence: the
    /// session must end.
    pub fn open(&mut self, f: &[u8]) -> Option<Vec<u8>> {
        if f.len() < 40 || f.len() > 40 + MAX_PLAIN {
            return None;
        }
        let n = f.len() - 40;
        // The tag is checked before anything is decrypted.
        if !ct_eq(&hmac256(&self.mac_in, &f[..8 + n]), &f[8 + n..]) {
            return None;
        }
        let seq = u64::from_be_bytes(f[..8].try_into().ok()?);
        if seq != self.recv_seq {
            return None;
        }
        let mut p = f[8..8 + n].to_vec();
        aes_ctr(&self.enc_in, seq, &mut p);
        self.recv_seq += 1;
        Some(p)
    }
}

/// The frame with its 4 length bytes.
pub fn frame_with_length(frame: &[u8]) -> Vec<u8> {
    let mut s = (frame.len() as u32).to_be_bytes().to_vec();
    s.extend_from_slice(frame);
    s
}

/// The length that a reader accepts before it allocates.
pub fn frame_length_ok(n: u32) -> bool {
    (40..=40 + MAX_PLAIN as u32).contains(&n)
}

/// One request: "name arg arg ...\n<body>".
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Command {
    pub name: String,
    pub args: Vec<String>,
    /// Everything after the first newline (can be empty).
    pub body: String,
}

/// The control commands plus the read-only and sync names. Never transmit,
/// keys, settings or tokens.
pub fn command_allowed(name: &str) -> bool {
    control_allowed(name)
        || matches!(
            name,
            "nodeinfo" | "results" | "tracks" | "scan_slices" | "mem_get" | "mem_put"
        )
}

pub fn parse_command(plain: &str) -> Result<Command, &'static str> {
    if plain.is_empty() || plain.len() > MAX_PLAIN {
        return Err("size");
    }
    let (head, body) = plain.split_once('\n').unwrap_or((plain, ""));
    if head.len() > 512 {
        return Err("line too long");
    }
    if head.bytes().any(|c| c < 0x20 || c == 0x7f) {
        return Err("control character");
    }
    let w: Vec<&str> = head.split(' ').filter(|t| !t.is_empty()).collect();
    if w.is_empty() || w.len() > 12 {
        return Err("words");
    }
    if w[0].len() > 24 || !w[0].bytes().all(|c| c.is_ascii_lowercase() || c == b'_') {
        return Err("name");
    }
    if w[1..].iter().any(|a| a.len() > 64) {
        return Err("argument too long");
    }
    Ok(Command {
        name: w[0].to_string(),
        args: w[1..].iter().map(|s| s.to_string()).collect(),
        body: body.to_string(),
    })
}

fn tab_clean(s: &str) -> String {
    s.replace(['\t', '\n', '\r'], " ")
}

pub(crate) fn parse_u64(s: &str) -> Option<u64> {
    if s.is_empty() || s.len() > 19 || !s.bytes().all(|c| c.is_ascii_digit()) {
        return None;
    }
    s.parse().ok()
}

fn parse_i64(s: &str) -> Option<i64> {
    parse_u64(s).and_then(|u| i64::try_from(u).ok())
}

/// Join lines while the text stays inside the reply budget.
fn budget(lines: impl Iterator<Item = String>) -> String {
    let mut o = String::new();
    for l in lines {
        if o.len() + l.len() > REPLY_BUDGET {
            break;
        }
        o.push_str(&l);
    }
    o
}

/// A message with its sequence number on the node that decoded it.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct SeqMsg {
    pub seq: u64,
    pub m: Msg,
}

/// "seq\tkind\ttimeMs\ttext\n" per message.
pub fn serialize_msgs(v: &[SeqMsg]) -> String {
    budget(v.iter().map(|s| {
        format!(
            "{}\t{}\t{}\t{}\n",
            s.seq,
            s.m.kind,
            s.m.time_ms,
            tab_clean(&s.m.text)
        )
    }))
}

/// Bad lines are dropped.
pub fn parse_msgs(s: &str, node_id: &str, max_lines: usize) -> Vec<SeqMsg> {
    let mut out = Vec::new();
    for l in s.split('\n').take(max_lines) {
        let f: Vec<&str> = l.split('\t').collect();
        if f.len() != 4 {
            continue;
        }
        let (Some(seq), Some(time_ms)) = (parse_u64(f[0]), parse_i64(f[2])) else {
            continue;
        };
        if f[3].is_empty()
            || f[3].len() > 512
            || f[1].is_empty()
            || f[1].len() > 16
            || f[3].bytes().any(|c| c < 0x20 || c == 0x7f)
        {
            continue;
        }
        out.push(SeqMsg {
            seq,
            m: Msg {
                kind: f[1].into(),
                text: f[3].into(),
                node_id: node_id.into(),
                time_ms,
            },
        });
    }
    out
}

/// "key\tname\tmode\tfreqHz\tnote\tmodifiedMs\tdeleted\n" per memory.
pub fn serialize_mems(v: &[Mem]) -> String {
    budget(v.iter().map(|m| {
        format!(
            "{}\t{}\t{}\t{:.0}\t{}\t{}\t{}\n",
            tab_clean(&m.key),
            tab_clean(&m.name),
            tab_clean(&m.mode),
            m.freq_hz,
            tab_clean(&m.note),
            m.modified_ms,
            m.deleted as u8
        )
    }))
}

/// Lines that do not validate are dropped.
pub fn parse_mems(s: &str, max_lines: usize) -> Vec<Mem> {
    let mut out = Vec::new();
    for l in s.split('\n').take(max_lines) {
        let f: Vec<&str> = l.split('\t').collect();
        if f.len() != 7 || (f[6] != "0" && f[6] != "1") {
            continue;
        }
        let (Some(hz), Some(modified_ms)) = (parse_double(f[3]), parse_i64(f[5])) else {
            continue;
        };
        let m = Mem {
            key: f[0].into(),
            name: f[1].into(),
            mode: f[2].into(),
            freq_hz: hz,
            note: f[4].into(),
            modified_ms,
            deleted: f[6] == "1",
        };
        if mem_valid(&m) {
            out.push(m);
        }
    }
    out
}

/// A position of an aircraft or a vessel that a node heard.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct TrackRow {
    pub kind: String,
    pub id: String,
    pub lat: f64,
    pub lon: f64,
    pub time_ms: i64,
}

/// "kind\tid\tlatE6\tlonE6\ttimeMs\n" (positions in micro-degrees).
pub fn serialize_tracks(v: &[TrackRow]) -> String {
    budget(v.iter().map(|t| {
        format!(
            "{}\t{}\t{}\t{}\t{}\n",
            tab_clean(&t.kind),
            tab_clean(&t.id),
            (t.lat * 1e6).round() as i64,
            (t.lon * 1e6).round() as i64,
            t.time_ms
        )
    }))
}

/// The track board validates the ranges and the characters.
pub fn parse_tracks(s: &str, max_lines: usize) -> Vec<TrackRow> {
    let mut out = Vec::new();
    for l in s.split('\n').take(max_lines) {
        let f: Vec<&str> = l.split('\t').collect();
        if f.len() != 5 || f[0].is_empty() || f[0].len() > 16 || f[1].is_empty() || f[1].len() > 16
        {
            continue;
        }
        let (Some(la), Some(lo), Some(time_ms)) =
            (parse_double(f[2]), parse_double(f[3]), parse_i64(f[4]))
        else {
            continue;
        };
        out.push(TrackRow {
            kind: f[0].into(),
            id: f[1].into(),
            lat: la / 1e6,
            lon: lo / 1e6,
            time_ms,
        });
    }
    out
}

/// "freqHz\tlevel\n" per hit.
pub fn serialize_hits(v: &[(f64, f64)]) -> String {
    budget(v.iter().map(|h| format!("{:.0}\t{:.2}\n", h.0, h.1)))
}

pub fn parse_hits(s: &str, max_lines: usize) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    for l in s.split('\n').take(max_lines) {
        let f: Vec<&str> = l.split('\t').collect();
        if f.len() == 2
            && let (Some(hz), Some(lv)) = (parse_double(f[0]), parse_double(f[1]))
            && hz > 0.0
            && hz <= 1e12
        {
            out.push((hz, lv));
        }
    }
    out
}
