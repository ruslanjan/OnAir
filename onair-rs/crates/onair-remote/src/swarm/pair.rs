// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Pairing, tokens and the rate limiter.
//!
//! The pairing secret is 20 random bytes (160 bits) as 32 base32 characters
//! (A-Z, 2-7). It is not a short PIN: a short code could be guessed offline
//! from one recorded exchange. The user carries it to the other node by copy
//! and paste, or types the 32 characters.
//!
//! Responder = the node that will be controlled. Lines (ASCII, at most 200
//! bytes):
//!
//! ```text
//! C: OAPAIR1 HELLO <32 hex nonce>      S: OAPAIR1 CHAL <32 hex nonce>
//! C: OAPAIR1 PROOF <64 hex>            S: OAPAIR1 OK <64 hex server proof> <48 hex wrapped token>
//!                                      or OAPAIR1 ERR <reason>
//! ```
//!
//! proof = HMAC-SHA256(code, "C" nonceC nonceS). The code is never sent. A
//! wrong proof counts; three wrong proofs lock the offer. The code works once.
//! The initiator checks the server proof, so a node that does not know the
//! code cannot pass as the responder.

use super::{ct_eq, from_hex, hmac256, to_hex};

/// Fills a buffer with random bytes.
pub type RandFn = Box<dyn FnMut(&mut [u8]) + Send>;

/// The operating system's random generator.
pub fn system_random() -> RandFn {
    Box::new(|p: &mut [u8]| {
        if getrandom::fill(p).is_err() {
            // No system generator: the std hasher keys are seeded by the system too.
            use std::hash::{BuildHasher, Hasher};
            for c in p.chunks_mut(8) {
                let v = std::collections::hash_map::RandomState::new()
                    .build_hasher()
                    .finish()
                    .to_le_bytes();
                c.copy_from_slice(&v[..c.len()]);
            }
        }
    })
}

/// A new pairing code: 32 base32 characters.
pub fn new_pairing_code(rnd: &mut RandFn) -> String {
    const B32: &[u8; 32] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZ234567";
    let mut b = [0u8; 20];
    rnd(&mut b);
    let mut s = String::with_capacity(32);
    let (mut acc, mut bits) = (0u32, 0u32);
    for x in b {
        acc = (acc << 8) | x as u32;
        bits += 8;
        while bits >= 5 {
            s.push(B32[((acc >> (bits - 5)) & 31) as usize] as char);
            bits -= 5;
        }
    }
    s
}

/// Removes spaces and dashes and makes upper case. Empty when the result is
/// not 32 valid base32 characters.
pub fn normalise_pairing_code(typed: &str) -> String {
    let mut o = String::new();
    for c in typed.chars() {
        if c == ' ' || c == '-' {
            continue;
        }
        let c = c.to_ascii_uppercase();
        if !(c.is_ascii_uppercase() || ('2'..='7').contains(&c)) || o.len() >= 32 {
            return String::new();
        }
        o.push(c);
    }
    if o.len() == 32 { o } else { String::new() }
}

const PROTO: &str = "OAPAIR1 ";

fn err(why: &str) -> String {
    format!("{PROTO}ERR {why}")
}

/// The words of a pairing line; None when the line is not well formed.
fn split_line(line: &str) -> Option<Vec<&str>> {
    if line.len() > 200 || !line.bytes().all(|c| (0x20..=0x7e).contains(&c)) {
        return None;
    }
    let w: Vec<&str> = line.split(' ').collect();
    if w.iter().any(|x| x.is_empty()) || w.len() > 4 || w[0] != "OAPAIR1" {
        return None;
    }
    Some(w)
}

fn mac(code: &str, label: &str, parts: &[&str]) -> [u8; 32] {
    let mut m = label.to_string();
    for p in parts {
        m.push_str(p);
    }
    hmac256(code.as_bytes(), m.as_bytes())
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PairState {
    Idle,
    Offered,
    Challenged,
    Locked,
    Done,
}

/// The node that shows the code.
pub struct PairResponder {
    rnd: RandFn,
    st: PairState,
    code: String,
    peer: String,
    nc: String,
    ns: String,
    token: String,
    done_peer: String,
    expires: i64,
    challenge_at: i64,
    fails: u32,
    taken: bool,
}

impl Default for PairResponder {
    fn default() -> Self {
        PairResponder::new(system_random())
    }
}

impl PairResponder {
    pub fn new(rnd: RandFn) -> PairResponder {
        PairResponder {
            rnd,
            st: PairState::Idle,
            code: String::new(),
            peer: String::new(),
            nc: String::new(),
            ns: String::new(),
            token: String::new(),
            done_peer: String::new(),
            expires: 0,
            challenge_at: 0,
            fails: 0,
            taken: true,
        }
    }

    /// The user asked for a pairing code. Replaces an earlier offer. False
    /// unless the code came from [`new_pairing_code`] or
    /// [`normalise_pairing_code`].
    pub fn offer(&mut self, code: &str, now: i64, ttl_ms: i64) -> bool {
        if code.len() != 32 || normalise_pairing_code(code) != code {
            return false;
        }
        self.st = PairState::Offered;
        self.code = code.to_string();
        self.expires = now + ttl_ms;
        self.fails = 0;
        self.clear_exchange();
        true
    }

    fn clear_exchange(&mut self) {
        self.peer.clear();
        self.nc.clear();
        self.ns.clear();
    }

    pub fn cancel(&mut self) {
        self.st = PairState::Idle;
        self.code.clear();
        self.clear_exchange();
    }

    pub fn state(&mut self, now: i64) -> PairState {
        if matches!(self.st, PairState::Offered | PairState::Challenged) && now >= self.expires {
            self.cancel();
        }
        if self.st == PairState::Challenged && now - self.challenge_at > 10_000 {
            self.st = PairState::Offered;
            self.clear_exchange();
        }
        self.st
    }

    /// The token and the peer, once, after a good pairing.
    pub fn take_paired(&mut self) -> Option<(String, String)> {
        if self.taken {
            return None;
        }
        self.taken = true;
        Some((std::mem::take(&mut self.token), self.done_peer.clone()))
    }

    /// The reply to a line of `peer_key`; never empty.
    pub fn handle(&mut self, line: &str, peer_key: &str, now: i64) -> String {
        let s = self.state(now);
        match s {
            PairState::Idle | PairState::Done => return err("not pairing"),
            PairState::Locked => return err("locked"),
            _ => {}
        }
        let Some(w) = split_line(line).filter(|w| w.len() == 3) else {
            return err("syntax");
        };
        match w[1] {
            "HELLO" => {
                if s == PairState::Challenged && peer_key != self.peer {
                    return err("busy");
                }
                if from_hex(w[2], 16).is_none() {
                    return err("syntax");
                }
                self.nc = w[2].to_string();
                let mut r = [0u8; 16];
                (self.rnd)(&mut r);
                self.ns = to_hex(&r);
                self.peer = peer_key.to_string();
                self.st = PairState::Challenged;
                self.challenge_at = now;
                format!("{PROTO}CHAL {}", self.ns)
            }
            "PROOF" => {
                if s != PairState::Challenged || peer_key != self.peer {
                    return err("no challenge");
                }
                let Some(got) = from_hex(w[2], 32) else {
                    return err("syntax");
                };
                let want = mac(&self.code, "C", &[&self.nc, &self.ns]);
                if !ct_eq(&got, &want) {
                    self.fails += 1;
                    self.clear_exchange();
                    if self.fails >= 3 {
                        self.st = PairState::Locked;
                        self.code.clear();
                    } else {
                        self.st = PairState::Offered;
                    }
                    return err("bad proof");
                }
                let mut r = [0u8; 12];
                (self.rnd)(&mut r);
                self.token = to_hex(&r); // 24 hexadecimal characters
                let ks = mac(&self.code, "T", &[&self.nc, &self.ns]);
                let sp = mac(&self.code, "S", &[&self.nc, &self.ns, &self.token]);
                let wrapped: Vec<u8> = self.token.bytes().zip(ks).map(|(t, k)| t ^ k).collect();
                let reply = format!("{PROTO}OK {} {}", to_hex(&sp), to_hex(&wrapped));
                self.done_peer = peer_key.to_string();
                self.taken = false;
                self.code.clear();
                self.clear_exchange();
                self.st = PairState::Done;
                reply
            }
            _ => err("syntax"),
        }
    }
}

/// The node that types the code.
pub struct PairInitiator {
    rnd: RandFn,
    nc: String,
    ns: String,
    token: String,
    ok: bool,
    failed: bool,
    sent_proof: bool,
}

impl Default for PairInitiator {
    fn default() -> Self {
        PairInitiator::new(system_random())
    }
}

impl PairInitiator {
    pub fn new(rnd: RandFn) -> PairInitiator {
        PairInitiator {
            rnd,
            nc: String::new(),
            ns: String::new(),
            token: String::new(),
            ok: false,
            failed: false,
            sent_proof: false,
        }
    }

    /// The first line.
    pub fn hello(&mut self) -> String {
        let mut r = [0u8; 16];
        (self.rnd)(&mut r);
        self.nc = to_hex(&r);
        self.ns.clear();
        self.ok = false;
        self.failed = false;
        self.sent_proof = false;
        format!("{PROTO}HELLO {}", self.nc)
    }

    /// The reply to CHAL (the proof), or empty. After OK, [`Self::token`] is set.
    pub fn handle(&mut self, line: &str, code: &str) -> String {
        if self.nc.is_empty() || self.ok || self.failed {
            if !self.ok {
                self.failed = true;
            }
            return String::new();
        }
        let Some(w) = split_line(line).filter(|w| w.len() >= 2) else {
            self.failed = true;
            return String::new();
        };
        if w[1] == "CHAL" && w.len() == 3 && !self.sent_proof && from_hex(w[2], 16).is_some() {
            self.ns = w[2].to_string();
            self.sent_proof = true;
            return format!(
                "{PROTO}PROOF {}",
                to_hex(&mac(code, "C", &[&self.nc, &self.ns]))
            );
        }
        if w[1] == "OK"
            && w.len() == 4
            && self.sent_proof
            && let (Some(sp), Some(wr)) = (from_hex(w[2], 32), from_hex(w[3], 24))
        {
            let ks = mac(code, "T", &[&self.nc, &self.ns]);
            let tok: Vec<u8> = wr.iter().zip(ks).map(|(a, k)| a ^ k).collect();
            // The token is hexadecimal text, so a wrong key gives bytes that fail here or at the proof.
            if let Ok(tok) = String::from_utf8(tok)
                && super::is_hex_lower(&tok, 24)
                && ct_eq(&sp, &mac(code, "S", &[&self.nc, &self.ns, &tok]))
            {
                self.token = tok;
                self.ok = true;
                return String::new();
            }
        }
        self.failed = true;
        String::new()
    }

    pub fn paired(&self) -> bool {
        self.ok
    }

    pub fn failed(&self) -> bool {
        self.failed
    }

    pub fn token(&self) -> &str {
        &self.token
    }
}

/// The paired tokens with their labels. Revocable.
#[derive(Debug, Clone, Default)]
pub struct TokenBook {
    t: Vec<(String, String)>,
}

impl TokenBook {
    /// Add a token; a token with the same label is replaced. At most 32.
    pub fn add(&mut self, token: &str, label: &str) {
        if token.len() < 16 || label.is_empty() {
            return;
        }
        if let Some(e) = self.t.iter_mut().find(|e| e.1 == label) {
            e.0 = token.to_string();
        } else if self.t.len() < 32 {
            self.t.push((token.to_string(), label.to_string()));
        }
    }

    pub fn revoke(&mut self, label: &str) -> bool {
        let n = self.t.len();
        if let Some(i) = self.t.iter().position(|e| e.1 == label) {
            self.t.remove(i);
        }
        self.t.len() != n
    }

    /// The label of a token. Each entry is compared in constant time.
    pub fn authorise(&self, token: &str) -> Option<&str> {
        let mut found = None;
        for e in &self.t {
            if ct_eq(e.0.as_bytes(), token.as_bytes()) && token.len() >= 16 && found.is_none() {
                found = Some(e.1.as_str());
            }
        }
        found
    }

    /// The control channel names its key without sending it (see [`key_id_of`]).
    pub fn find_by_key_id(&self, key_id: &str) -> Option<(&str, &str)> {
        let mut found = None;
        for e in &self.t {
            if found.is_none() && ct_eq(key_id_of(&e.0).as_bytes(), key_id.as_bytes()) {
                found = Some((e.0.as_str(), e.1.as_str()));
            }
        }
        found
    }

    /// (token, label) pairs, to save.
    pub fn entries(&self) -> &[(String, String)] {
        &self.t
    }

    pub fn len(&self) -> usize {
        self.t.len()
    }

    pub fn is_empty(&self) -> bool {
        self.t.is_empty()
    }
}

/// 16 hexadecimal characters of HMAC-SHA256(token, "OACTL1 id").
pub fn key_id_of(token: &str) -> String {
    to_hex(&hmac256(token.as_bytes(), b"OACTL1 id")[..8])
}

/// What a paired peer may ask for: tune, mode, start and stop, gain, rate, a
/// scan slice, the status. Never transmit, keys, credentials or settings.
pub fn control_allowed(command: &str) -> bool {
    matches!(
        command,
        "status"
            | "start"
            | "stop"
            | "set_frequency"
            | "set_mode"
            | "set_gain"
            | "set_rate"
            | "scan_slice"
    )
}

/// A token bucket for one peer.
#[derive(Debug, Clone)]
pub struct RateLimiter {
    rate: f64,
    burst: f64,
    tokens: f64,
    last: i64,
    started: bool,
}

impl Default for RateLimiter {
    fn default() -> Self {
        RateLimiter::new(5.0, 10.0)
    }
}

impl RateLimiter {
    pub fn new(per_second: f64, burst: f64) -> RateLimiter {
        RateLimiter {
            rate: per_second,
            burst,
            tokens: burst,
            last: 0,
            started: false,
        }
    }

    /// False when the peer is too fast.
    pub fn allow(&mut self, now: i64) -> bool {
        if !self.started {
            self.started = true;
            self.last = now;
        }
        let dt = ((now - self.last) as f64).max(0.0);
        self.last = self.last.max(now);
        self.tokens = (self.tokens + dt * self.rate / 1000.0).min(self.burst);
        if self.tokens >= 1.0 {
            self.tokens -= 1.0;
            true
        } else {
            false
        }
    }
}
