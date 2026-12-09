// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The CW keyer: paddles or a straight key to key-down / key-up edges, keyed audio with soft edges, text to edges, and edges back to
//! text with a CW timing decoder. Port of `core/src/ham/ham_keyer.cpp` and the code table and timing decoder of
//! `core/src/cw/cw_morse.cpp`.
//!
//! Modes (the usual definitions of the Curtis 8044 keyer chip and its successors):
//! - Straight: the key is the key-down.
//! - Iambic A: each paddle makes its element while held, both squeezed alternate; releasing both stops after the element.
//! - Iambic B: as A, with dit and dah memories, and a squeeze released during an element adds one more opposite element.
//! - Ultimatic: both held: the paddle pressed last repeats.
//! - Bug: dits automatic from the dit paddle, the dah paddle keys straight.
//!
//! Timing: dot = 1200 / wpm ms, dash = 3 dots, a gap of 1 dot inside the character; the weight moves the mark / space ratio
//! (50 = 1 : 1). Pure logic with a clock from the caller (milliseconds). Nothing here transmits: a transmitter takes the edges or the
//! audio through its own safety checks.

use serde::{Deserialize, Serialize};

mod keyer_impl;
mod timing;

pub use keyer_impl::{keyer_audio, keyer_decode, keyer_text};
pub use timing::{decode_symbol, encode_symbol, tokenize};

// ---------------------------------------------------------------- code table

/// ITU-R M.1677-1 letters, figures and punctuation, and the usual prosigns.
const TABLE: &[(&str, &str)] = &[
    (".-", "A"),
    ("-...", "B"),
    ("-.-.", "C"),
    ("-..", "D"),
    (".", "E"),
    ("..-.", "F"),
    ("--.", "G"),
    ("....", "H"),
    ("..", "I"),
    (".---", "J"),
    ("-.-", "K"),
    (".-..", "L"),
    ("--", "M"),
    ("-.", "N"),
    ("---", "O"),
    (".--.", "P"),
    ("--.-", "Q"),
    (".-.", "R"),
    ("...", "S"),
    ("-", "T"),
    ("..-", "U"),
    ("...-", "V"),
    (".--", "W"),
    ("-..-", "X"),
    ("-.--", "Y"),
    ("--..", "Z"),
    ("-----", "0"),
    (".----", "1"),
    ("..---", "2"),
    ("...--", "3"),
    ("....-", "4"),
    (".....", "5"),
    ("-....", "6"),
    ("--...", "7"),
    ("---..", "8"),
    ("----.", "9"),
    (".-.-.-", "."),
    ("--..--", ","),
    ("..--..", "?"),
    ("-..-.", "/"),
    (".----.", "'"),
    ("-.-.--", "!"),
    ("-.--.-", ")"),
    ("---...", ":"),
    ("-.-.-.", ";"),
    ("-....-", "-"),
    ("..--.-", "_"),
    (".-..-.", "\""),
    ("...-..-", "$"),
    (".--.-.", "@"),
    (".-.-.", "<AR>"),
    ("...-.-", "<SK>"),
    ("-...-", "<BT>"),
    ("-.--.", "<KN>"),
    (".-...", "<AS>"),
    ("........", "<HH>"),
    ("...---...", "<SOS>"),
    ("-.-.-", "<KA>"),
    ("...-.", "<VE>"),
];

// ---------------------------------------------------------------- timing decoder

#[derive(Clone, Copy)]
struct Ev {
    on: bool,
    ms: f64,
}

/// Key-down and key-up lengths to text; follows the speed. The marks of the last characters make two clusters (dots and dashes); a
/// gap shorter than 2 dots is inside a character, longer ends it, and a word space starts at about 5 dots (more with Farnsworth
/// spacing). Spikes and drop-outs shorter than a third of a dot are merged away.
pub struct Timing {
    cur: Vec<Ev>,
    backlog: Vec<Ev>,
    replaying: bool,
    marks: Vec<f64>,
    dot: f64,
    dash: f64,
    gaps: Vec<f64>,
    char_gap: f64,
    spaced: bool,
    char_open: bool,
    out: String,
    chars: u64,
    unknown: u64,
}

// ---------------------------------------------------------------- keyer

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum KeyerMode {
    Straight,
    IambicA,
    #[default]
    IambicB,
    Ultimatic,
    Bug,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct KeyerCfg {
    pub mode: KeyerMode,
    /// 5 .. 60
    pub wpm: f64,
    /// 25 .. 75: the mark's share of a mark + space pair, %
    pub weight: f64,
    /// Left and right paddle swapped.
    pub swap: bool,
    /// 2.5 .. 4.5
    pub dash_ratio: f64,
}

/// A key-down (`down`) or key-up at `ms`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct KeyEdge {
    pub ms: f64,
    pub down: bool,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum El {
    None,
    Dit,
    Dah,
}

/// The keyer. Give it the paddle or key changes at their times (nondecreasing ms), call [`CwKeyer::run`] often, and take the edges.
pub struct CwKeyer {
    c: KeyerCfg,
    dit: bool,
    dah: bool,
    dit_mem: bool,
    dah_mem: bool,
    squeeze_seen: bool,
    cur: El,
    last_pressed: El,
    el_end: f64,
    sp_end: f64,
    in_el: bool,
    now: f64,
    key: bool,
    edges: Vec<KeyEdge>,
}

#[cfg(test)]
mod tests;
