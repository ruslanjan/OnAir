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

impl<H: B2fHooks> B2fSession<H> {
    pub(super) fn our_turn(&mut self) {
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
    pub(super) fn answer_line(&mut self, line: &str) {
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
    pub(super) fn their_line(&mut self, line: &str) {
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
    pub(super) fn held(&self, p: &B2Proposal) -> Vec<u8> {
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
    pub(super) fn receive_binary(&mut self) -> bool {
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
