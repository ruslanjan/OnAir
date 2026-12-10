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

use super::*;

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

impl Default for B2fConfig {
    fn default() -> Self {
        B2fConfig {
            role: Role::Client,
            mycall: String::new(),
            target_call: String::new(),
            locator: String::new(),
            password: String::new(),
            app_name: "RustyAirSDR".into(),
            app_version: env!("CARGO_PKG_VERSION").into(),
            challenge: String::new(),
            expect_password: String::new(),
            motd: Vec::new(),
            p2p: false,
        }
    }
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
    pub(super) fn trace(&mut self, dir: char, s: &str) {
        self.hooks.log(&format!("{dir}{s}"));
    }
    pub(super) fn send_raw(&mut self, d: &[u8]) {
        self.bytes_out += d.len() as u64;
        self.hooks.send(d);
    }
    pub(super) fn send_line(&mut self, s: &str) {
        self.trace('>', s);
        let mut v = s.as_bytes().to_vec();
        v.push(b'\r');
        self.send_raw(&v);
    }
    pub(super) fn fail(&mut self, why: &str) {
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
    pub(super) fn take_line(&mut self) -> Option<String> {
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
}
