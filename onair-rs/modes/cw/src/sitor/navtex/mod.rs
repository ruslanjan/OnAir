// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! SITOR-B (FEC mode B) decoder (port of NavtexDecoder in core/src/marine/marine_navtex.cpp): the bit phase found from
//! valid 4-of-7 words, the phasing signals and the text repeated five places later; the DX / RX parity; time diversity
//! (both copies combined by soft decision); bit slips repaired; the characters as they come, and the NAVTEX messages
//! (ZCZC .. NNNN) put together.

use super::ccir476::{self as c, ALPHA, BETA, FIGS, LTRS, REP};
use std::collections::VecDeque;

const HOLD: u64 = 16;

#[derive(Debug, Clone, Copy, Default)]
struct Slot {
    code: u8,
    valid: bool,
    bit: [u8; 7],
    conf: [f32; 7],
    end_bit: u64,
}

/// A NAVTEX message.
#[derive(Debug, Clone, Default)]
pub struct NavtexMessage {
    pub header: String,
    pub text: String,
    pub complete: bool,
    pub errors: u32,
}

impl NavtexMessage {
    pub fn station(&self) -> char {
        self.header
            .chars()
            .next()
            .filter(|&c| c != '*')
            .unwrap_or('?')
    }
    pub fn subject(&self) -> char {
        self.header
            .chars()
            .nth(1)
            .filter(|&c| c != '*')
            .unwrap_or('?')
    }
}

pub fn subject_name(b2: char) -> &'static str {
    match b2 {
        'A' => "Navigational warning",
        'B' => "Meteorological warning",
        'C' => "Ice report",
        'D' => "Search and rescue information, piracy warning",
        'E' => "Meteorological forecast",
        'F' => "Pilot service message",
        'G' => "AIS message",
        'H' => "LORAN message",
        'I' => "Spare",
        'J' => "Satellite navigation system message",
        'K' => "Other electronic navaid message",
        'L' => "Navigational warning (additional to A)",
        'V' | 'W' | 'X' | 'Y' => "Special service",
        'Z' => "No messages on hand",
        _ => "Unknown",
    }
}

fn match_word(tail: &[u8], w: &[u8; 4]) -> bool {
    if tail.len() < 4 {
        return false;
    }
    let t = &tail[tail.len() - 4..];
    let ok = (0..4).filter(|&i| t[i] == w[i]).count();
    let star = (0..4).filter(|&i| t[i] != w[i] && t[i] == b'*').count();
    ok >= 3 && ok + star == 4
}

#[derive(Debug, Clone)]
pub struct FecDecoder {
    invert: bool,
    reg: [u8; 7],
    reg_conf: [f32; 7],
    bit_count: u64,
    valid_run: [i32; 7],
    hcode: [[u8; 32]; 7],
    hvalid: [[bool; 32]; 7],
    hconf: [[f32; 32]; 7],
    hpos: [usize; 7],
    locked: bool,
    lock_phase: usize,
    slots: VecDeque<Slot>,
    slot_base: u64,
    slot_next: u64,
    recent_mask: u32,
    evid: [i32; 2],
    parity: Option<usize>,
    next_dx: u64,
    figs: bool,
    pub chars_out: u64,
    pub valid_chars: u64,
    pub bad_chars: u64,
    since_char: u64,
    mstate: u8,
    tail: Vec<u8>,
    hdr: String,
    body: String,
    /// Characters since the last take (b'*' unreadable).
    pub chars: Vec<u8>,
    pub messages: Vec<NavtexMessage>,
}

mod fec_decoder;
