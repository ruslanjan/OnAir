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
//! Two roles: [`Role::Client`] (RustyAirSDR calls a gateway) and [`Role::Gateway`] (the answering side, for the fake CMS of the tests and
//! for peer-to-peer sessions). The session is byte driven: give it received bytes with [`B2fSession::on_bytes`]; it sends through
//! [`B2fHooks::send`]. It has no threads and no timers.

use super::b2msg::{
    B2Message, encode_message, parse_message, q_decode_title, q_encode_title, secure_login_response,
};
use super::lzhuf;
use std::collections::HashSet;

mod proposal;
mod session;

pub use proposal::{make_proposal, parse_proposal_line, proposal_checksum, proposal_line};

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

#[cfg(test)]
pub(crate) mod tests;
