// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//! Morse code table (ITU-R M.1677-1 and the usual prosigns), the callsign pattern, and the timing decoder that follows
//! the speed (port of core/src/cw/cw_morse.cpp).
//!
//! Timing: the marks of the last characters are split into two clusters (dots and dashes, a 2-means on their lengths);
//! the dot length gives the speed (WPM = 1200 / dot ms, 5 to 50 WPM). A gap shorter than 2 dots is inside a character,
//! longer ends it, and a gap past the word threshold (from the learned character gap, so Farnsworth spacing reads as
//! sent) is a word space. Spikes and drop-outs shorter than a third of a dot are merged away.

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

/// ".-" -> "A"; None when not in the table.
pub fn decode_symbol(code: &str) -> Option<&'static str> {
    TABLE.iter().find(|(c, _)| *c == code).map(|(_, t)| *t)
}

/// The code of a character or prosign token ("A", "<AR>", also "+", "=", "(", "&"); None when unknown.
pub fn encode_symbol(tok: &str) -> Option<&'static str> {
    let t = tok.to_ascii_uppercase();
    let t = match t.as_str() {
        "+" => "<AR>",
        "=" => "<BT>",
        "(" => "<KN>",
        "&" => "<AS>",
        s => s,
    };
    TABLE.iter().find(|(_, x)| *x == t).map(|(c, _)| *c)
}

/// A text cut into tokens: characters, "<XX>" prosigns and " " for a word space.
pub fn tokenize(text: &str) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    let b: Vec<char> = text.chars().collect();
    let mut i = 0;
    while i < b.len() {
        let c = b[i];
        if c.is_whitespace() {
            if out.last().is_some_and(|s| s != " ") {
                out.push(" ".into());
            }
            i += 1;
            continue;
        }
        if c == '<'
            && let Some(e) = b[i..].iter().position(|&x| x == '>')
        {
            out.push(b[i..=i + e].iter().collect::<String>().to_ascii_uppercase());
            i += e + 1;
            continue;
        }
        out.push(c.to_ascii_uppercase().to_string());
        i += 1;
    }
    out
}

/// A word shaped like an amateur callsign: an optional "XX/" part, a prefix (one or two letters, a figure and a
/// letter, or a letter and a figure), one or two figures, one to four letters, an optional "/P" part.
pub fn is_callsign(word: &str) -> bool {
    if word.len() < 3 || word.len() > 14 || !word.is_ascii() {
        return false;
    }
    let parts: Vec<&str> = word.split('/').collect();
    let alnum = |s: &str| {
        !s.is_empty()
            && s.len() <= 4
            && s.bytes()
                .all(|c| c.is_ascii_uppercase() || c.is_ascii_digit())
    };
    let core = match parts.len() {
        1 => parts[0],
        2 => {
            // either "PRE/CALL" or "CALL/P"
            if base_call(parts[1]) && alnum(parts[0]) {
                parts[1]
            } else if alnum(parts[1]) {
                parts[0]
            } else {
                return false;
            }
        }
        3 if alnum(parts[0]) && alnum(parts[2]) => parts[1],
        _ => return false,
    };
    base_call(core)
}

fn base_call(w: &str) -> bool {
    let b = w.as_bytes();
    let up = |c: u8| c.is_ascii_uppercase();
    let dg = |c: u8| c.is_ascii_digit();
    // the prefix forms, then 1-2 figures, then 1-4 letters
    let rest_ok = |r: &[u8]| {
        let nd = r.iter().take_while(|&&c| dg(c)).count();
        let tail = &r[nd..];
        (1..=2).contains(&nd) && (1..=4).contains(&tail.len()) && tail.iter().all(|&c| up(c))
    };
    let mut ok = false;
    // one or two letters
    for k in 1..=2 {
        if b.len() > k && b[..k].iter().all(|&c| up(c)) && rest_ok(&b[k..]) {
            ok = true;
        }
    }
    // figure + letter, letter + figure
    if b.len() > 2 && ((dg(b[0]) && up(b[1])) || (up(b[0]) && dg(b[1]))) && rest_ok(&b[2..]) {
        ok = true;
    }
    ok
}

/// The callsigns in a text, first seen first, each once.
pub fn callsigns(text: &str) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    for w in text.split(' ') {
        if is_callsign(w) && !out.iter().any(|x| x == w) {
            out.push(w.to_owned());
        }
    }
    out
}

#[derive(Debug, Clone, Copy)]
struct Ev {
    on: bool,
    ms: f64,
}

/// The clustering timing decoder (cw_morse.h `Timing`).
#[derive(Debug, Clone, Default)]
pub struct Timing {
    cur: Vec<Ev>,
    backlog: Vec<Ev>,
    replaying: bool,
    marks: Vec<f64>,
    dot: f64,
    dash: f64,
    gaps: Vec<f64>,
    char_gap: f64,
    unspaced: bool,
    char_open: bool,
    out: String,
    pub chars: u64,
    pub unknown: u64,
}

mod timing;

pub use timing::*;

#[cfg(test)]
mod tests;
