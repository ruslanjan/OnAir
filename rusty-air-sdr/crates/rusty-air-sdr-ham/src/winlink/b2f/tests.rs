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
