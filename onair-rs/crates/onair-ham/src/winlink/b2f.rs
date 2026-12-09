// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Winlink B2F session. Ported from the OnAir C++ `core/src/winlink/b2f.cpp`, after the public B2F protocol notes and wl2k-go's fbb
// package (Copyright 2015-2016 Martin Hebnes Pedersen LA5NTA, MIT licence; see THIRD_PARTY.md).
//
// Parts ported from wl2k-go (https://github.com/la5nta/wl2k-go), under this notice:
//
// The MIT License (MIT)
// Copyright (c) 2014-2017 Martin Hebnes Pedersen (LA5NTA)
// Permission is hereby granted, free of charge, to any person obtaining a copy of this software and associated documentation files (the
// "Software"), to deal in the Software without restriction, including without limitation the rights to use, copy, modify, merge, publish,
// distribute, sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is furnished to do so, subject to
// the following conditions:
// The above copyright notice and this permission notice shall be included in all copies or substantial portions of the Software.
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
// MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY
// CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE
// SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

//! Winlink B2F (FBB compressed forwarding, version 2) over any reliable byte stream.
//!
//! The handshake (SID, ;FW, the ;PQ / ;PR secure login), turns of proposals ("FC EM <mid> <size> <compressed size> 0", "F> <checksum>"),
//! answers ("FS +-="), the compressed blocks (SOH title offset, STX data, EOT checksum), and the end ("FF" no more messages, "FQ"
//! quit). A message that was cut off can continue (the answer "!offset").
//!
//! Two roles: [`Role::Client`] (OnAir calls a gateway) and [`Role::Gateway`] (the answering side, for the fake CMS of the tests and
//! for peer-to-peer sessions). The session is byte driven: give it received bytes with [`B2fSession::on_bytes`]; it sends through
//! [`B2fHooks::send`]. It has no threads and no timers.

use super::b2msg::{
    B2Message, encode_message, parse_message, q_decode_title, q_encode_title, secure_login_response,
};
use super::lzhuf;
use std::collections::HashSet;

const SOH: u8 = 1;
const STX: u8 = 2;
const EOT: u8 = 4;
const MAX_BLOCK: usize = 5;
const MAX_CHUNK: usize = 125;
const MAX_IN: usize = 4 << 20;

/// One proposal.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct B2Proposal {
    /// 'C': B2 (LZHUF). 'D' (gzip) is only recognised and deferred.
    pub code: char,
    /// "EM" encapsulated message, "CM" CMS internal.
    pub kind: String,
    pub mid: String,
    pub size: usize,
    pub csize: usize,
    pub title: String,
    /// Resume point.
    pub offset: usize,
    /// '+' accept, '-' reject, '=' defer, '\0' not answered.
    pub answer: char,
    pub cdata: Vec<u8>,
}

impl Default for B2Proposal {
    fn default() -> Self {
        B2Proposal {
            code: 'C',
            kind: "EM".into(),
            mid: String::new(),
            size: 0,
            csize: 0,
            title: String::new(),
            offset: 0,
            answer: '\0',
            cdata: Vec::new(),
        }
    }
}

/// A proposal for a message: encoded and LZHUF-compressed.
pub fn make_proposal(m: &B2Message) -> B2Proposal {
    let raw = encode_message(m);
    let cdata = lzhuf::compress(&raw, true);
    let mut title = m.subject();
    if title.is_empty() {
        title = "No title".into();
    }
    B2Proposal {
        mid: m.mid().to_string(),
        size: raw.len(),
        csize: cdata.len(),
        cdata,
        title,
        ..Default::default()
    }
}

/// The line of a proposal, for example "FC EM MID 1234 567 0".
pub fn proposal_line(p: &B2Proposal) -> String {
    format!("F{} {} {} {} {} 0", p.code, p.kind, p.mid, p.size, p.csize)
}

/// The checksum of a block of proposal lines.
pub fn proposal_checksum<S: AsRef<str>>(lines: &[S]) -> u8 {
    let sum: u32 = lines
        .iter()
        .map(|l| l.as_ref().bytes().map(u32::from).sum::<u32>() + 13)
        .fold(0u32, u32::wrapping_add);
    (sum.wrapping_neg() & 0xFF) as u8
}

/// Parses "FC EM MID size csize 0". None when it is not a B2 proposal.
pub fn parse_proposal_line(line: &str) -> Option<B2Proposal> {
    let b = line.as_bytes();
    if b.len() < 4 || b[0] != b'F' || (b[1] != b'C' && b[1] != b'D') {
        return None;
    }
    let parts: Vec<&str> = line[3..].split(' ').collect();
    if parts.len() < 5
        || parts.len() > 6
        || (parts[0] != "EM" && parts[0] != "CM")
        || parts[1].is_empty()
        || parts[1].len() > 12
    {
        return None;
    }
    let size = crate::util::atoi(parts[2]);
    let csize = crate::util::atoi(parts[3]);
    if size < 0 || csize < 0 {
        return None;
    }
    Some(B2Proposal {
        code: b[1] as char,
        kind: parts[0].into(),
        mid: parts[1].into(),
        size: size as usize,
        csize: csize as usize,
        ..Default::default()
    })
}

/// Which side of the session we are.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Role {
    Client,
    Gateway,
}

/// Session settings.
#[derive(Clone, Debug)]
pub struct B2fConfig {
    pub role: Role,
    pub mycall: String,
    pub target_call: String,
    pub locator: String,
    /// Client: the Winlink password for the secure login.
    pub password: String,
    pub app_name: String,
    pub app_version: String,
    /// Gateway: the ";PQ" challenge (empty: none).
    pub challenge: String,
    /// Gateway: the password the caller must prove (empty: all are accepted).
    pub expect_password: String,
    pub motd: Vec<String>,
    /// Gateway role for another station: our own SID, no ;PQ.
    pub p2p: bool,
}

impl Default for B2fConfig {
    fn default() -> Self {
        B2fConfig {
            role: Role::Client,
            mycall: String::new(),
            target_call: String::new(),
            locator: String::new(),
            password: String::new(),
            app_name: "OnAir".into(),
            app_version: env!("CARGO_PKG_VERSION").into(),
            challenge: String::new(),
            expect_password: String::new(),
            motd: Vec::new(),
            p2p: false,
        }
    }
}

/// What the session asks of its owner.
pub trait B2fHooks {
    /// Bytes to the link.
    fn send(&mut self, d: &[u8]);
    /// Our turn: what we offer now (at most 5 are used).
    fn outbound(&mut self) -> Vec<B2Proposal> {
        Vec::new()
    }
    /// '+', '-' or '='.
    fn inbound_answer(&mut self, _p: &B2Proposal) -> char {
        '+'
    }
    fn received(&mut self, _m: B2Message, _p: &B2Proposal) {}
    /// Delivered, or refused as a duplicate by the other side.
    fn sent(&mut self, _mid: &str, _rejected: bool) {}
    /// Protocol trace ("<" received, ">" sent, "!" event).
    fn log(&mut self, _line: &str) {}
    /// The compressed bytes already held of an accepted proposal (from an earlier session that was cut off). Empty: none.
    fn resume_data(&mut self, _p: &B2Proposal) -> Vec<u8> {
        Vec::new()
    }
    /// A message cut off part way: the bytes held so far. Empty: the held data was bad, drop it.
    fn partial(&mut self, _p: &B2Proposal, _held: &[u8]) {}
}

/// Session state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum B2fState {
    Idle,
    Handshake,
    OurTurn,
    WaitAnswer,
    TheirTurn,
    Receiving,
    Done,
    Failed,
}

/// One B2F session.
pub struct B2fSession<H: B2fHooks> {
    cfg: B2fConfig,
    pub hooks: H,
    st: B2fState,
    err: String,
    remote_sid: String,
    challenge_seen: String,
    login_ok: bool,
    inb: Vec<u8>,
    in_pos: usize,
    remote_no_msgs: bool,
    tx_props: Vec<B2Proposal>,
    rx_props: Vec<B2Proposal>,
    pending_sent: Vec<(String, bool)>,
    rx_sum: u32,
    cur_idx: usize,
    data_buf: Vec<u8>,
    data_sum: u8,
    have_header: bool,
    bytes_in: u64,
    bytes_out: u64,
    n_rx: usize,
    n_tx: usize,
}

impl<H: B2fHooks> B2fSession<H> {
    pub fn new(cfg: B2fConfig, hooks: H) -> Self {
        B2fSession {
            cfg,
            hooks,
            st: B2fState::Idle,
            err: String::new(),
            remote_sid: String::new(),
            challenge_seen: String::new(),
            login_ok: false,
            inb: Vec::new(),
            in_pos: 0,
            remote_no_msgs: false,
            tx_props: Vec::new(),
            rx_props: Vec::new(),
            pending_sent: Vec::new(),
            rx_sum: 0,
            cur_idx: 0,
            data_buf: Vec::new(),
            data_sum: 0,
            have_header: false,
            bytes_in: 0,
            bytes_out: 0,
            n_rx: 0,
            n_tx: 0,
        }
    }

    pub fn state(&self) -> B2fState {
        self.st
    }
    pub fn done(&self) -> bool {
        self.st == B2fState::Done
    }
    pub fn failed(&self) -> bool {
        self.st == B2fState::Failed
    }
    pub fn error(&self) -> &str {
        &self.err
    }
    pub fn remote_sid(&self) -> &str {
        &self.remote_sid
    }
    pub fn challenge_seen(&self) -> &str {
        &self.challenge_seen
    }
    /// Gateway: the ;PR answer matched (or none was necessary).
    pub fn login_ok(&self) -> bool {
        self.login_ok
    }
    pub fn bytes_in(&self) -> u64 {
        self.bytes_in
    }
    pub fn bytes_out(&self) -> u64 {
        self.bytes_out
    }
    pub fn messages_received(&self) -> usize {
        self.n_rx
    }
    pub fn messages_sent(&self) -> usize {
        self.n_tx
    }
    /// Progress of the message that comes in: (bytes, total).
    pub fn rx_progress(&self) -> (usize, usize) {
        match self.rx_props.get(self.cur_idx) {
            Some(p) if self.st == B2fState::Receiving => (p.offset + self.data_buf.len(), p.csize),
            _ => (0, 0),
        }
    }

    fn our_sid(&self) -> String {
        format!("[{}-{}-B2FHM$]", self.cfg.app_name, self.cfg.app_version)
    }

    fn trace(&mut self, dir: char, s: &str) {
        self.hooks.log(&format!("{dir}{s}"));
    }

    fn send_raw(&mut self, d: &[u8]) {
        self.bytes_out += d.len() as u64;
        self.hooks.send(d);
    }

    fn send_line(&mut self, s: &str) {
        self.trace('>', s);
        let mut v = s.as_bytes().to_vec();
        v.push(b'\r');
        self.send_raw(&v);
    }

    fn fail(&mut self, why: &str) {
        if matches!(self.st, B2fState::Done | B2fState::Failed) {
            return;
        }
        self.err = why.to_string();
        self.st = B2fState::Failed;
        self.trace('!', why);
    }

    /// Client: waits for the greeting. Gateway: sends the greeting.
    pub fn start(&mut self) {
        if self.st != B2fState::Idle {
            return;
        }
        self.st = B2fState::Handshake;
        if self.cfg.role == Role::Gateway {
            for l in self.cfg.motd.clone() {
                self.send_line(&l);
            }
            let sid = if self.cfg.p2p {
                self.our_sid()
            } else {
                "[WL2K-5.0-B2FWIHJM$]".to_string()
            };
            self.send_line(&sid);
            if !self.cfg.challenge.is_empty() {
                let l = format!(";PQ: {}", self.cfg.challenge);
                self.send_line(&l);
            }
            let prompt = format!(
                "{}>",
                if self.cfg.mycall.is_empty() {
                    "CMS"
                } else {
                    &self.cfg.mycall
                }
            );
            self.send_line(&prompt);
            self.login_ok = self.cfg.expect_password.is_empty();
        }
        self.process();
    }

    /// The connection ended: Failed unless the session ended before.
    pub fn link_closed(&mut self) {
        if matches!(self.st, B2fState::Done | B2fState::Failed) {
            return;
        }
        if self.st == B2fState::Receiving && self.have_header && self.cur_idx < self.rx_props.len()
        {
            let p = self.rx_props[self.cur_idx].clone();
            let h = self.held(&p);
            if !h.is_empty() && h.len() < p.csize {
                self.hooks.partial(&p, &h);
                self.trace(
                    '!',
                    &format!(
                        "kept {} of {} bytes of {} to resume next time",
                        h.len(),
                        p.csize,
                        p.mid
                    ),
                );
            }
        }
        self.fail("the connection ended before the session did");
    }

    /// Received bytes.
    pub fn on_bytes(&mut self, d: &[u8]) {
        if matches!(self.st, B2fState::Done | B2fState::Failed) {
            return;
        }
        self.bytes_in += d.len() as u64;
        self.inb.extend_from_slice(d);
        if self.inb.len() - self.in_pos > MAX_IN {
            self.fail("too much data without a protocol line");
            return;
        }
        self.process();
    }

    fn take_line(&mut self) -> Option<String> {
        let i = self.inb[self.in_pos..]
            .iter()
            .position(|&c| c == b'\r' || c == b'\n')?
            + self.in_pos;
        let line = String::from_utf8_lossy(&self.inb[self.in_pos..i]).into_owned();
        self.in_pos = i + 1;
        Some(line)
    }

    fn process(&mut self) {
        loop {
            if self.st == B2fState::Receiving {
                if !self.receive_binary() {
                    break;
                }
                continue;
            }
            if !matches!(
                self.st,
                B2fState::Handshake | B2fState::WaitAnswer | B2fState::TheirTurn
            ) {
                break;
            }
            let Some(line) = self.take_line() else { break };
            if line.is_empty() {
                continue;
            }
            self.trace('<', &line);
            if let Some(rest) = line.strip_prefix("***") {
                self.fail(&format!("the other side says: {rest}"));
                break;
            }
            match self.st {
                B2fState::Handshake => self.handshake_line(&line),
                B2fState::WaitAnswer => self.answer_line(&line),
                _ => self.their_line(&line),
            }
        }
        if self.in_pos > 0 && (self.in_pos > 4096 || self.in_pos == self.inb.len()) {
            self.inb.drain(..self.in_pos);
            self.in_pos = 0;
        }
    }

    fn handshake_line(&mut self, line: &str) {
        if line.starts_with('[') && line.ends_with(']') {
            self.remote_sid = match line.rfind('-') {
                Some(dash) if dash + 1 < line.len() => {
                    line[dash + 1..line.len() - 1].to_ascii_uppercase()
                }
                _ => String::new(),
            };
            if !self.remote_sid.contains("B2") {
                self.fail(&format!("the other side does not offer B2F (SID {line})"));
            }
            return;
        }
        if self.cfg.role == Role::Client {
            if let Some(c) = line.strip_prefix(";PQ:") {
                self.challenge_seen = c.trim_start().to_string();
                return;
            }
            if line.ends_with('>') {
                if self.remote_sid.is_empty() {
                    self.fail("the gateway sent no SID");
                    return;
                }
                if !self.challenge_seen.is_empty() && self.cfg.password.is_empty() {
                    self.fail("the gateway asks for the Winlink password (secure login): enter it in the Winlink settings");
                    return;
                }
                self.send_client_handshake();
                self.our_turn();
            }
            return;
        }
        if let Some(r) = line.strip_prefix(";PR:") {
            let r = r.trim_start();
            if !self.cfg.expect_password.is_empty() && !self.cfg.challenge.is_empty() {
                self.login_ok =
                    r == secure_login_response(&self.cfg.challenge, &self.cfg.expect_password);
            }
            return;
        }
        if line.starts_with(';') {
            return;
        }
        if line.starts_with('F') {
            if self.remote_sid.is_empty() {
                self.fail("the caller sent no SID");
                return;
            }
            if !self.login_ok {
                self.send_line(
                    "*** Secure login failed - account password does not match. - Disconnecting",
                );
                self.fail("secure login failed");
                return;
            }
            self.st = B2fState::TheirTurn;
            self.their_line(line);
        }
    }

    fn send_client_handshake(&mut self) {
        let call = self.cfg.mycall.to_ascii_uppercase();
        self.send_line(&format!(";FW: {call}"));
        let sid = self.our_sid();
        self.send_line(&sid);
        if !self.challenge_seen.is_empty() {
            let r = secure_login_response(&self.challenge_seen, &self.cfg.password);
            self.send_line(&format!(";PR: {r}"));
        }
        let l = format!(
            "; {} DE {} ({})",
            self.cfg.target_call.to_ascii_uppercase(),
            call,
            self.cfg.locator
        );
        self.send_line(&l);
        self.login_ok = true;
    }

    fn our_turn(&mut self) {
        self.st = B2fState::OurTurn;
        self.tx_props.clear();
        let mut seen = HashSet::new();
        for p in self.hooks.outbound() {
            if self.tx_props.len() >= MAX_BLOCK {
                break;
            }
            if p.csize < 6
                || p.cdata.len() != p.csize
                || p.mid.is_empty()
                || p.code != 'C'
                || !seen.insert(p.mid.clone())
            {
                continue;
            }
            self.tx_props.push(p);
        }
        if self.tx_props.is_empty() {
            if self.remote_no_msgs {
                self.send_line("FQ");
                self.st = B2fState::Done;
                return;
            }
            self.send_line("FF");
            self.st = B2fState::TheirTurn;
            return;
        }
        let lines: Vec<String> = self.tx_props.iter().map(proposal_line).collect();
        for l in &lines {
            self.send_line(l);
        }
        self.send_line(&format!("F> {:02X}", proposal_checksum(&lines)));
        self.st = B2fState::WaitAnswer;
    }

    fn answer_line(&mut self, line: &str) {
        if line.starts_with(';') {
            return;
        }
        let Some(s) = line.strip_prefix("FS ") else {
            self.fail(&format!(
                "expected the answer to our proposals, got: {line}"
            ));
            return;
        };
        let s = s.as_bytes();
        let mut i = 0;
        let mut k = 0;
        while k < s.len() {
            if i >= self.tx_props.len() {
                self.fail("answer for more proposals than were sent");
                return;
            }
            let c = s[k];
            match c {
                b'Y' | b'y' | b'+' => self.tx_props[i].answer = '+',
                b'N' | b'n' | b'R' | b'r' | b'-' => self.tx_props[i].answer = '-',
                b'L' | b'l' | b'=' | b'H' | b'h' => self.tx_props[i].answer = '=',
                b'A' | b'a' | b'!' => {
                    let mut e = k + 1;
                    while e < s.len() && s[e].is_ascii_digit() {
                        e += 1;
                    }
                    if e == k + 1 {
                        self.fail("offset answer without an offset");
                        return;
                    }
                    let off: usize = std::str::from_utf8(&s[k + 1..e])
                        .ok()
                        .and_then(|x| x.parse().ok())
                        .unwrap_or(0);
                    let p = &mut self.tx_props[i];
                    p.answer = '+';
                    p.offset = if off > 999_999 || off >= p.csize {
                        0
                    } else {
                        off
                    };
                    k = e - 1;
                }
                _ => {
                    self.fail(&format!("bad character in the answer: {}", c as char));
                    return;
                }
            }
            i += 1;
            k += 1;
        }
        if i != self.tx_props.len() {
            self.fail("answer for fewer proposals than were sent");
            return;
        }
        for p in std::mem::take(&mut self.tx_props) {
            if p.answer == '+' {
                self.send_block(&p);
                self.pending_sent.push((p.mid.clone(), false));
            } else if p.answer == '-' {
                self.pending_sent.push((p.mid.clone(), true));
            }
        }
        self.st = B2fState::TheirTurn;
    }

    fn send_block(&mut self, p: &B2Proposal) {
        let mut title = q_encode_title(&p.title);
        title.truncate(80);
        if title.is_empty() {
            title = "No title".into();
        }
        let off = p.offset.to_string();
        let mut h = vec![SOH, (title.len() + off.len() + 2) as u8];
        h.extend_from_slice(title.as_bytes());
        h.push(0);
        h.extend_from_slice(off.as_bytes());
        h.push(0);
        self.trace(
            '>',
            &format!("[message {}, {} bytes]", p.mid, p.csize - p.offset),
        );
        self.send_raw(&h);
        let mut sum: u32 = 0;
        for chunk in p.cdata[p.offset.min(p.cdata.len())..].chunks(MAX_CHUNK) {
            let mut c = vec![STX, chunk.len() as u8];
            c.extend_from_slice(chunk);
            sum = chunk.iter().fold(sum, |s, &b| s.wrapping_add(b as u32));
            self.send_raw(&c);
        }
        self.send_raw(&[EOT, (sum.wrapping_neg() & 0xFF) as u8]);
    }

    fn commit_sent(&mut self) {
        for (mid, rejected) in std::mem::take(&mut self.pending_sent) {
            if !rejected {
                self.n_tx += 1;
            }
            self.hooks.sent(&mid, rejected);
        }
    }

    fn their_line(&mut self, line: &str) {
        if line.starts_with(';') {
            self.commit_sent();
            return;
        }
        if line.len() < 2 || !line.starts_with('F') {
            self.fail(&format!("unexpected protocol line: {line}"));
            return;
        }
        self.commit_sent();
        let cmd = &line[..2];
        match cmd {
            "FA" | "FB" | "FC" | "FD" => {
                self.rx_sum = line
                    .bytes()
                    .fold(self.rx_sum, |s, c| s.wrapping_add(c as u32))
                    .wrapping_add(13);
                let p = match parse_proposal_line(line) {
                    Some(p) => p,
                    None if cmd == "FC" || cmd == "FD" => {
                        self.fail(&format!("bad proposal: {line}"));
                        return;
                    }
                    None => B2Proposal {
                        code: line.as_bytes()[1] as char,
                        mid: "?".into(),
                        ..Default::default()
                    },
                };
                self.rx_props.push(p);
            }
            "FF" => {
                self.remote_no_msgs = true;
                self.rx_props.clear();
                self.rx_sum = 0;
                self.our_turn();
            }
            "FQ" => self.st = B2fState::Done,
            "F>" => self.their_proposals_end(line),
            _ => self.fail(&format!("unknown protocol command: {line}")),
        }
    }

    fn their_proposals_end(&mut self, line: &str) {
        let ours = (self.rx_sum.wrapping_neg() & 0xFF) as u8;
        self.rx_sum = 0;
        let theirs = u8::from_str_radix(line.get(3..).unwrap_or("").trim(), 16).ok();
        if theirs != Some(ours) {
            self.fail("proposal checksum error");
            return;
        }
        if self.rx_props.is_empty() {
            self.remote_no_msgs = true;
            self.our_turn();
            return;
        }
        self.remote_no_msgs = false;
        let mut seen = HashSet::new();
        let mut ans = String::new();
        let mut props = std::mem::take(&mut self.rx_props);
        for p in props.iter_mut() {
            p.answer = if seen.contains(&p.mid) || p.code != 'C' {
                '='
            } else {
                self.hooks.inbound_answer(p)
            };
            if !matches!(p.answer, '+' | '-' | '=') {
                p.answer = '=';
            }
            seen.insert(p.mid.clone());
            if p.answer == '+' {
                let have = self.hooks.resume_data(p);
                if !have.is_empty() && have.len() < p.csize && have.len() <= 999_999 {
                    p.offset = have.len();
                    p.cdata = have;
                    ans += &format!("!{}", p.offset);
                    let t = format!("resuming {} from byte {} of {}", p.mid, p.offset, p.csize);
                    self.trace('!', &t);
                    continue;
                }
            }
            ans.push(p.answer);
        }
        self.rx_props = props;
        self.send_line(&format!("FS {ans}"));
        self.cur_idx = 0;
        self.next_accepted();
    }

    /// Moves to the next accepted proposal, or ends their turn.
    fn next_accepted(&mut self) {
        while self.cur_idx < self.rx_props.len() && self.rx_props[self.cur_idx].answer != '+' {
            self.cur_idx += 1;
        }
        self.have_header = false;
        self.data_buf.clear();
        self.data_sum = 0;
        if self.cur_idx >= self.rx_props.len() {
            self.rx_props.clear();
            self.our_turn();
        } else {
            self.st = B2fState::Receiving;
        }
    }

    /// The whole compressed message from the held part and what arrived. A resumed transfer carries the bytes from the offset on;
    /// FBB version 1 senders send the 6 header bytes again first, which is also recognised.
    fn assemble(&self, p: &B2Proposal) -> Option<Vec<u8>> {
        if p.offset == 0 {
            return (self.data_buf.len() == p.csize).then(|| self.data_buf.clone());
        }
        let need = p.csize - p.offset;
        if p.cdata.len() < p.offset {
            return None;
        }
        let mut full = p.cdata[..p.offset].to_vec();
        if self.data_buf.len() == need {
            full.extend_from_slice(&self.data_buf);
            return Some(full);
        }
        if p.offset >= 6 && self.data_buf.len() == need + 6 && self.data_buf[..6] == p.cdata[..6] {
            full.extend_from_slice(&self.data_buf[6..]);
            return Some(full);
        }
        None
    }

    fn held(&self, p: &B2Proposal) -> Vec<u8> {
        if p.offset == 0 {
            return self.data_buf.clone();
        }
        let mut h = p.cdata[..p.cdata.len().min(p.offset)].to_vec();
        if p.offset >= 6 && self.data_buf.len() >= 6 && self.data_buf[..6] == p.cdata[..6] {
            h.extend_from_slice(&self.data_buf[6..]);
        } else if self.data_buf.len() >= 6 {
            h.extend_from_slice(&self.data_buf);
        }
        h
    }

    fn receive_binary(&mut self) -> bool {
        let avail = self.inb.len() - self.in_pos;
        if avail < 1 {
            return false;
        }
        let d0 = self.inb[self.in_pos];
        let idx = self.cur_idx;
        if !self.have_header {
            if d0 == b'*' {
                if let Some(l) = self.take_line() {
                    self.fail(&format!("the other side says: {l}"));
                }
                return false;
            }
            if d0 != SOH {
                self.fail("expected the start of a message block");
                return false;
            }
            if avail < 2 {
                return false;
            }
            let d = &self.inb[self.in_pos..];
            let hl = d[1] as usize;
            let Some(n1) = d[2..].iter().position(|&c| c == 0).map(|x| x + 2) else {
                if avail > 300 {
                    self.fail("message header too long");
                }
                return false;
            };
            let Some(n2) = d[n1 + 1..].iter().position(|&c| c == 0).map(|x| x + n1 + 1) else {
                if avail > 300 {
                    self.fail("message header too long");
                }
                return false;
            };
            let title = String::from_utf8_lossy(&d[2..n1]).into_owned();
            let off = String::from_utf8_lossy(&d[n1 + 1..n2]).into_owned();
            if title.len() + off.len() + 2 != hl {
                self.fail("message header length mismatch");
                return false;
            }
            if crate::util::atoi(&off) != self.rx_props[idx].offset as i64 {
                self.fail("unexpected offset in the message header");
                return false;
            }
            self.rx_props[idx].title = q_decode_title(&title);
            self.in_pos += n2 + 1;
            self.have_header = true;
            let t = format!(
                "[message {} \"{}\"]",
                self.rx_props[idx].mid, self.rx_props[idx].title
            );
            self.trace('<', &t);
            return true;
        }
        match d0 {
            STX => {
                if avail < 2 {
                    return false;
                }
                let len = match self.inb[self.in_pos + 1] {
                    0 => 256,
                    n => n as usize,
                };
                if avail < 2 + len {
                    return false;
                }
                let chunk = &self.inb[self.in_pos + 2..self.in_pos + 2 + len];
                self.data_sum = chunk.iter().fold(self.data_sum, |s, &b| s.wrapping_add(b));
                self.data_buf.extend_from_slice(chunk);
                self.in_pos += 2 + len;
                if self.data_buf.len() > self.rx_props[idx].csize + 256 {
                    self.fail("message longer than proposed");
                    return false;
                }
                true
            }
            EOT => {
                if avail < 2 {
                    return false;
                }
                self.data_sum = self.data_sum.wrapping_add(self.inb[self.in_pos + 1]);
                self.in_pos += 2;
                if self.data_sum != 0 {
                    self.fail("message checksum error");
                    return false;
                }
                let p = self.rx_props[idx].clone();
                let Some(full) = self.assemble(&p) else {
                    if p.offset > 0 {
                        self.hooks.partial(&p, &[]);
                    }
                    self.fail("message length differs from the proposal");
                    return false;
                };
                let raw = match lzhuf::decompress(&full, true, lzhuf::DEFAULT_MAX_LEN) {
                    Ok(r) => r,
                    Err(e) => {
                        if p.offset > 0 {
                            self.hooks.partial(&p, &[]);
                            self.fail(&format!(
                                "the resumed message does not decompress ({e}): the held part was dropped and it will come whole next time"
                            ));
                        } else {
                            self.fail(&format!("message does not decompress: {e}"));
                        }
                        return false;
                    }
                };
                let m = match parse_message(&raw) {
                    Ok(m) => m,
                    Err(e) => {
                        self.fail(&format!("message does not parse: {e}"));
                        return false;
                    }
                };
                self.rx_props[idx].cdata = full;
                self.n_rx += 1;
                let p = self.rx_props[idx].clone();
                self.hooks.received(m, &p);
                self.cur_idx += 1;
                self.next_accepted();
                true
            }
            _ => {
                self.fail("unexpected byte in the message stream");
                false
            }
        }
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::winlink::b2msg::make_message;
    use std::cell::RefCell;
    use std::collections::VecDeque;
    use std::rc::Rc;

    /// A test station: a queue of messages to send, the messages received, the wire out, and held parts.
    #[derive(Default)]
    pub struct TestHooks {
        pub wire: Rc<RefCell<VecDeque<u8>>>,
        pub outbox: Vec<B2Message>,
        pub got: Vec<B2Message>,
        pub sent: Vec<(String, bool)>,
        pub have: Vec<String>,
        pub resume: Option<Vec<u8>>,
        pub partial: Option<Vec<u8>>,
        pub log: Vec<String>,
    }

    impl B2fHooks for TestHooks {
        fn send(&mut self, d: &[u8]) {
            self.wire.borrow_mut().extend(d.iter().copied());
        }
        fn outbound(&mut self) -> Vec<B2Proposal> {
            self.outbox
                .iter()
                .filter(|m| !self.sent.iter().any(|s| s.0 == m.mid()))
                .map(make_proposal)
                .collect()
        }
        fn inbound_answer(&mut self, p: &B2Proposal) -> char {
            if self.have.contains(&p.mid) { '-' } else { '+' }
        }
        fn received(&mut self, m: B2Message, _p: &B2Proposal) {
            self.got.push(m);
        }
        fn sent(&mut self, mid: &str, rejected: bool) {
            self.sent.push((mid.to_string(), rejected));
        }
        fn log(&mut self, line: &str) {
            self.log.push(line.to_string());
        }
        fn resume_data(&mut self, _p: &B2Proposal) -> Vec<u8> {
            self.resume.take().unwrap_or_default()
        }
        fn partial(&mut self, _p: &B2Proposal, held: &[u8]) {
            self.partial = Some(held.to_vec());
        }
    }

    pub fn msg(from: &str, to: &str, subject: &str, body: &str, t: i64) -> B2Message {
        make_message(from, &[to], &[], subject, body, Vec::new(), t)
    }

    type S = B2fSession<TestHooks>;

    fn pair(client_pw: &str, gw_pw: &str) -> (S, S) {
        let c = B2fConfig {
            mycall: "LY1ABC".into(),
            target_call: "LY2GW-10".into(),
            locator: "KO24".into(),
            password: client_pw.into(),
            ..Default::default()
        };
        let g = B2fConfig {
            role: Role::Gateway,
            challenge: "23753528".into(),
            expect_password: gw_pw.into(),
            ..Default::default()
        };
        (
            B2fSession::new(c, TestHooks::default()),
            B2fSession::new(g, TestHooks::default()),
        )
    }

    /// Moves bytes both ways until nothing moves. `limit` cuts the gateway-to-client stream after that many bytes.
    fn run(c: &mut S, g: &mut S, mut limit: Option<usize>) {
        g.start();
        c.start();
        for _ in 0..10_000 {
            let a: Vec<u8> = g.hooks.wire.borrow_mut().drain(..).collect();
            let b: Vec<u8> = c.hooks.wire.borrow_mut().drain(..).collect();
            if a.is_empty() && b.is_empty() {
                break;
            }
            let a = match limit.as_mut() {
                Some(l) => {
                    let n = a.len().min(*l);
                    *l -= n;
                    if *l == 0 {
                        c.on_bytes(&a[..n]);
                        c.link_closed();
                        g.link_closed();
                        return;
                    }
                    a
                }
                None => a,
            };
            c.on_bytes(&a);
            g.on_bytes(&b);
        }
    }

    #[test]
    fn proposal_lines() {
        let m = msg("LY1ABC", "LY2XYZ", "Hi", "Hello", 1_700_000_000);
        let p = make_proposal(&m);
        let l = proposal_line(&p);
        assert!(l.starts_with("FC EM ") && l.ends_with(" 0"));
        let q = parse_proposal_line(&l).expect("parses");
        assert_eq!(
            (q.mid.as_str(), q.size, q.csize),
            (p.mid.as_str(), p.size, p.csize)
        );
        assert!(parse_proposal_line("FC XX A 1 2 0").is_none());
        assert!(parse_proposal_line("FC EM ABCDEFGHIJKLM 1 2 0").is_none());
        // the checksum makes the byte sum of the lines (with CR) and the checksum zero
        let s = proposal_checksum(&[l.as_str()]);
        let total = l.bytes().map(u32::from).sum::<u32>() + 13 + s as u32;
        assert_eq!(total & 0xFF, 0);
    }

    #[test]
    fn full_session_both_ways_with_secure_login() {
        let (mut c, mut g) = pair("SECRET", "SECRET");
        c.hooks.outbox.push(msg(
            "LY1ABC",
            "x@example.com",
            "to the CMS",
            "body one",
            1_700_000_000,
        ));
        c.hooks.outbox.push(msg(
            "LY1ABC",
            "LY3Q",
            "Labas ė",
            &"long text ".repeat(500),
            1_700_000_001,
        ));
        g.hooks
            .outbox
            .push(msg("LY2GW", "LY1ABC", "to you", "body two", 1_700_000_002));
        let dup = msg("LY2GW", "LY1ABC", "dup", "seen", 1_700_000_003);
        c.hooks.have.push(dup.mid().to_string());
        g.hooks.outbox.push(dup);
        run(&mut c, &mut g, None);
        assert!(c.done(), "client: {}", c.error());
        assert!(
            g.done() || g.state() == B2fState::TheirTurn,
            "gateway: {:?} {}",
            g.state(),
            g.error()
        );
        assert!(g.login_ok());
        assert_eq!(c.challenge_seen(), "23753528");
        assert_eq!(g.hooks.got.len(), 2);
        assert_eq!(g.hooks.got[1].subject(), "Labas ė");
        assert_eq!(g.hooks.got[1].body_text(), "long text ".repeat(500));
        assert_eq!(c.hooks.got.len(), 1);
        assert_eq!(c.hooks.got[0].subject(), "to you");
        assert_eq!(c.messages_sent(), 2);
        assert_eq!(
            g.hooks.sent.iter().filter(|s| s.1).count(),
            1,
            "the duplicate is refused"
        );
    }

    #[test]
    fn wrong_password_is_refused() {
        let (mut c, mut g) = pair("WRONG", "SECRET");
        c.hooks
            .outbox
            .push(msg("LY1ABC", "x@example.com", "s", "b", 1_700_000_000));
        run(&mut c, &mut g, None);
        assert!(g.failed() && !g.login_ok());
        assert!(
            c.failed() && c.error().contains("Secure login failed"),
            "{}",
            c.error()
        );
        assert!(g.hooks.got.is_empty());
        let (mut c, mut g) = pair("", "SECRET");
        run(&mut c, &mut g, None);
        assert!(c.failed() && c.error().contains("password"));
    }

    #[test]
    fn cut_off_message_resumes() {
        let big = msg(
            "LY2GW",
            "LY1ABC",
            "big",
            &"0123456789abcdefghij".repeat(800),
            1_700_000_000,
        );
        let total = make_proposal(&big).csize;
        // first session: cut in the middle of the message
        let (mut c, mut g) = pair("PW", "PW");
        g.hooks.outbox.push(big.clone());
        g.start();
        c.start();
        let mut moved_to_client = 0;
        let mut cut = false;
        for _ in 0..1000 {
            let a: Vec<u8> = g.hooks.wire.borrow_mut().drain(..).collect();
            let b: Vec<u8> = c.hooks.wire.borrow_mut().drain(..).collect();
            if a.is_empty() && b.is_empty() {
                break;
            }
            for &x in &a {
                c.on_bytes(&[x]);
                moved_to_client += 1;
                let (rx, _) = c.rx_progress();
                if rx > total / 2 {
                    cut = true;
                    break;
                }
            }
            if cut {
                break;
            }
            g.on_bytes(&b);
        }
        assert!(cut && moved_to_client > 0);
        c.link_closed();
        let held = c.hooks.partial.clone().expect("a part is kept");
        assert!(held.len() > total / 2 && held.len() < total);
        // second session: resume from the held part
        let (mut c, mut g) = pair("PW", "PW");
        g.hooks.outbox.push(big.clone());
        c.hooks.resume = Some(held.clone());
        run(&mut c, &mut g, None);
        assert!(c.done(), "{}", c.error());
        assert_eq!(c.hooks.got.len(), 1);
        assert_eq!(c.hooks.got[0].body, big.body);
        assert!(c.hooks.log.iter().any(|l| l.starts_with("!resuming")));
        // a bad held part is dropped
        let (mut c, mut g) = pair("PW", "PW");
        g.hooks.outbox.push(big.clone());
        let mut bad = held;
        bad[10] ^= 0xFF;
        c.hooks.resume = Some(bad);
        run(&mut c, &mut g, None);
        assert!(c.failed());
        assert_eq!(c.hooks.partial.as_deref(), Some(&[][..]));
    }

    #[test]
    fn checksum_error_and_garbage_fail() {
        let (mut c, _) = pair("PW", "PW");
        c.start();
        c.on_bytes(b"[WL2K-5.0-B2FWIHJM$]\r;PQ: 1\rCMS>\r");
        assert_eq!(c.state(), B2fState::TheirTurn);
        c.on_bytes(b"FC EM ABC 10 20 0\rF> 00\r");
        assert!(c.failed() && c.error().contains("checksum"));
        let (mut c, _) = pair("PW", "PW");
        c.start();
        c.on_bytes(b"[FOO-1.0-H$]\r");
        assert!(c.failed());
    }

    #[test]
    fn cut_link_fails() {
        let (mut c, mut g) = pair("PW", "PW");
        run(&mut c, &mut g, Some(10));
        assert!(c.failed() && g.failed());
    }
}
