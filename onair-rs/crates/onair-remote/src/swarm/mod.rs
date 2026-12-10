// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! LAN swarm: several programs on one private network cooperate. Port of
//! `core/src/net/swarm*.cpp`; the wire formats are the same, so a C++ node and
//! a Rust node see each other.
//!
//! Rules (see `docs/LAN-SWARM.md`):
//! * Off by default. Nothing is opened until the user switches it on.
//! * Never carries IQ or audio. Never reaches past the local subnet: the
//!   announces use TTL 1 and an announce from another subnet is dropped.
//! * Remote control needs a paired token and a whitelist of commands. No
//!   command reaches transmit, the voice keys, the settings or the tokens.
//!
//! | File | What it does |
//! |---|---|
//! | `announce.rs` | The discovery packet and the node table |
//! | `pool.rs` | Merged decoded messages, the track board, memory sync |
//! | `scan.rs` | Range splitting for a coordinated scan, hit merging |
//! | `pair.rs` | The one-time pairing handshake, tokens, the rate limiter |
//! | `session.rs` | The encrypted control frames, commands and their text formats |
//! | `host.rs` | What a node offers to paired peers, and the three cooperative jobs |
//! | `link.rs` | The TCP server (pairing and control) and the client |
//! | `discovery.rs` | UDP multicast discovery on the private interfaces |

pub mod announce;
pub mod discovery;
pub mod host;
pub mod link;
pub mod pair;
pub mod pool;
pub mod scan;
pub mod session;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod tests_link;

pub use announce::{
    Announce, Node, NodeTable, TableResult, announce_preview, encode_announce, is_private_ipv4,
    on_local_subnet, parse_announce,
};
pub use discovery::{GROUP, IfaceAddr, NetStats, PORT, SwarmNet, private_interfaces};
pub use host::{
    Requester, ScanOutcome, SwarmHost, coordinate_scan, pull_results, pull_tracks, run_command,
    sync_memories,
};
pub use link::{CTL_PORT, CtlServerStatus, SwarmClient, SwarmCtlServer, swarm_pair};
pub use pair::{
    PairInitiator, PairResponder, PairState, RandFn, RateLimiter, TokenBook, control_allowed,
    key_id_of, new_pairing_code, normalise_pairing_code, system_random,
};
pub use pool::{
    Mem, MemMergeStats, MergeResult, MergedRow, MessageMerger, Msg, Track, TrackBoard, mem_valid,
    merge_memories,
};
pub use scan::{Cap, Hit, MergedHit, Slice, SplitResult, merge_hits, split_range};
pub use session::{
    Command, ControlSession, MAX_PLAIN, SeqMsg, TrackRow, command_allowed, parse_command,
};

use hmac::{Hmac, KeyInit, Mac};
use sha2::Sha256;

/// HMAC-SHA256.
pub(crate) fn hmac256(key: &[u8], msg: &[u8]) -> [u8; 32] {
    let mut o = [0u8; 32];
    if let Ok(mut m) = <Hmac<Sha256> as KeyInit>::new_from_slice(key) {
        m.update(msg);
        o.copy_from_slice(&m.finalize().into_bytes());
    }
    o
}

pub(crate) fn to_hex(p: &[u8]) -> String {
    const H: &[u8; 16] = b"0123456789abcdef";
    let mut s = String::with_capacity(p.len() * 2);
    for b in p {
        s.push(H[(b >> 4) as usize] as char);
        s.push(H[(b & 15) as usize] as char);
    }
    s
}

/// `want` bytes from exactly `2 * want` hexadecimal characters.
pub(crate) fn from_hex(s: &str, want: usize) -> Option<Vec<u8>> {
    let b = s.as_bytes();
    if b.len() != want * 2 {
        return None;
    }
    let v = |c: u8| (c as char).to_digit(16);
    b.chunks(2)
        .map(|p| Some((v(p[0])? * 16 + v(p[1])?) as u8))
        .collect()
}

/// `n` lowercase hexadecimal characters.
pub(crate) fn is_hex_lower(s: &str, n: usize) -> bool {
    s.len() == n
        && s.bytes()
            .all(|c| c.is_ascii_digit() || (b'a'..=b'f').contains(&c))
}

/// Constant-time compare of two byte strings (the length is not secret).
pub(crate) fn ct_eq(a: &[u8], b: &[u8]) -> bool {
    let n = a.len().max(b.len());
    let mut d = (a.len() != b.len()) as u8;
    for i in 0..n {
        d |= a.get(i).copied().unwrap_or(0) ^ b.get(i).copied().unwrap_or(0);
    }
    d == 0
}

/// No control characters, at most `max_len` bytes.
pub(crate) fn printable(s: &str, max_len: usize, allow_empty: bool) -> bool {
    s.len() <= max_len
        && (allow_empty || !s.is_empty())
        && s.bytes().all(|c| c >= 0x20 && c != 0x7f)
}

/// 1..16 of a-z 0-9 _ -.
pub(crate) fn valid_kind(k: &str) -> bool {
    !k.is_empty()
        && k.len() <= 16
        && k.bytes()
            .all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == b'_' || c == b'-')
}

/// A time within one day of ours.
pub(crate) fn sane_time(t: i64, now: i64) -> bool {
    t >= 0 && t >= now - 86_400_000 && t <= now + 86_400_000
}

/// Add a node tag (at most 16, no duplicates).
pub(crate) fn add_node(v: &mut Vec<String>, n: &str) {
    if v.len() < 16 && !v.iter().any(|x| x == n) {
        v.push(n.to_string());
    }
}

/// A plain decimal number, finite (the same letters as the C++ `strtod` guard).
pub fn parse_double(s: &str) -> Option<f64> {
    if s.is_empty()
        || s.len() > 24
        || !s
            .bytes()
            .all(|c| c.is_ascii_digit() || matches!(c, b'.' | b'-' | b'e' | b'E' | b'+'))
    {
        return None;
    }
    s.parse::<f64>().ok().filter(|v| v.is_finite())
}
